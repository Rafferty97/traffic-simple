//! Multi-lane car following, as `docs/multilane-car-following.md` has it:
//! how vehicles on lanes that overlap, merge and diverge, and changing lanes
//! between them, find every vehicle that could be in their way, and pass only
//! those they can prove they won't hit.
//!
//! Here, the occupancy records. Each lane keeps a list of its occupants,
//! sorted by `s`. A vehicle joins a lane when it advances onto it (its rear
//! axle passes the end of the previous lane) or changes lanes into it. It
//! leaves once both rear corners are outside the lane: past its end, or beside
//! it. In between, its record's `s` is the smaller of its rear corners' `s`. A
//! vehicle has at most one record on a lane, since no lane is its own
//! successor (see [`SimNetwork::validate`](crate::SimNetwork::validate)).
//!
//! A vehicle indicating a lane change also has a ghost record in the target
//! lane's list. Ghosts are kept up to date like any record but are only removed
//! explicitly, when the intent is cancelled or carried out.
//!
//! The rest is in the submodules, one for each part of the design doc:
//! [`overlaps`](mod@overlaps) (Overlaps), [`classify`](mod@classify) (Records),
//! [`join`] (joining lanes, invariant 1), [`leaders`] (the leader search and Old-lane search), and [`pass`] (Pass
//! check).

mod classify;
mod join;
mod leaders;
mod overlaps;
mod pass;

pub(crate) use classify::{around, classify, record};
pub(crate) use join::{advance, join_overlaps, reclassify, remove_ghost};
pub(crate) use leaders::{Ahead, Along, Found, find_leaders, for_each_leader};
pub(crate) use overlaps::{Overlaps, overlaps, update_overlaps};
pub(crate) use pass::body;
pub use pass::passing_allowance;
pub(crate) use pass::{MIN_PASSING_CLEARANCE, PassCheck};

use slotmap::SlotMap;

use crate::network::geometry::LanePos;
use crate::network::{LaneId, Side, SimNetwork};
use crate::vehicle::{Vehicle, VehicleId};

/// Each lane's occupants, sorted along it.
pub(crate) type Occupants = crate::network::PerLane<Vec<Occupant>>;

/// A vehicle's record in one lane's occupant list.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Occupant {
    /// The vehicle it is a record of.
    pub id: VehicleId,
    /// Lane coordinates of the vehicle's rearmost corner on this lane: the
    /// record's position, and a hint for the next projection.
    pub(crate) hint: LanePos,
    /// Whether the vehicle is in this lane, converging on it, diverging from it
    /// or indicating into it.
    pub lateral: Lateral,
    /// How long, in seconds, the vehicle has been in this lane's traffic: since
    /// it changed lanes into it, entered a merge onto it or joined it from
    /// beside. Advancing from one lane to the next carries it over, and an
    /// inserted vehicle starts settled.
    /// Leader terms relax with it (see the longitudinal model's `relaxation`).
    #[cfg_attr(feature = "serde", serde(default = "settled"))]
    pub age: f64,
}

/// The age of a record from before records had one: long settled.
#[cfg(feature = "serde")]
fn settled() -> f64 {
    crate::models::acceleration::SETTLED
}

impl Occupant {
    /// The smaller of the vehicle's rear corners' `s` on this lane.
    pub fn s(&self) -> f64 {
        self.hint.s
    }

    /// Whether this is the ghost of a vehicle indicating a change into this lane.
    pub fn is_ghost(&self) -> bool {
        self.lateral == Lateral::Ghost
    }

    /// Whether this is `id`'s record, not its ghost.
    pub fn is_record_of(&self, id: VehicleId) -> bool {
        self.id == id && !self.is_ghost()
    }
}

/// How a vehicle relates to a lane it has a record on, as followers there see it
/// (see `docs/multilane-car-following.md`).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Lateral {
    /// In the lane: following it, settled, or lingering past the end of it
    /// after advancing.
    InLane,
    /// Its course may bring it into the lane: changing lanes into it, merging
    /// into it from a lane that leads into the same one, or on a course it
    /// doesn't yet know.
    Converging,
    /// Bound away from the lane: at no moment after any other is its body
    /// more than `back` nearer the lane's centreline than it was then, while
    /// its record's `s` is at most `until`; and from then on, it is in a lane
    /// of its own, outside this one (see `following::classify`). Each is
    /// finite, so snapshots serialize.
    Diverging {
        /// The side it is bound toward.
        side: Side,
        /// The most its body comes back toward the lane's centreline, in
        /// meters, after any moment.
        back: f64,
        /// How far along the lane its record is at most, in meters, while it
        /// is still on the lane.
        until: f64,
    },
    /// The ghost of a vehicle indicating a change into the lane.
    Ghost,
}

impl Lateral {
    /// Whether it is [`Lateral::Converging`].
    pub fn is_converging(self) -> bool {
        matches!(self, Self::Converging)
    }

    /// Whether it is [`Lateral::Diverging`].
    pub fn is_diverging(self) -> bool {
        matches!(self, Self::Diverging { .. })
    }
}

impl Occupant {
    /// Projects a vehicle's rear corners onto `lane`, searching from `hint`, for a
    /// record that is `lateral` to it. A record's lateral status is fixed when it
    /// is made, from how the lanes lie, not from where the vehicle is: on a lane
    /// it is joining sideways, its corners start out level with the centerline,
    /// where their side says nothing.
    pub fn new(
        network: &SimNetwork,
        lane: LaneId,
        id: VehicleId,
        vehicle: &Vehicle,
        hint: LanePos,
        lateral: Lateral,
    ) -> Self {
        Self::project(network, lane, id, vehicle, hint, lateral).0
    }

    /// As [`Occupant::new`], as the ghost of a vehicle indicating a change into `lane`.
    pub fn ghost(
        network: &SimNetwork,
        lane: LaneId,
        id: VehicleId,
        vehicle: &Vehicle,
        hint: LanePos,
    ) -> Self {
        Self::project(network, lane, id, vehicle, hint, Lateral::Ghost).0
    }

    /// As [`Occupant::new`] or [`Occupant::ghost`], also saying where each rear
    /// corner is relative to the lane.
    fn project(
        network: &SimNetwork,
        lane_id: LaneId,
        id: VehicleId,
        vehicle: &Vehicle,
        hint: LanePos,
        lateral: Lateral,
    ) -> (Self, [Corner; 2]) {
        let geometry = network.lane(lane_id).geometry();
        let [rear_left, rear_right, ..] = vehicle.corners();
        let left = geometry.world_to_lane_near(rear_left, hint);
        let right = geometry.world_to_lane_near(rear_right, hint);
        let corner = |p: LanePos| Corner {
            past_end: p.s >= geometry.length(),
            beside: !geometry.between_edges(p),
        };
        let hint = if left.s <= right.s { left } else { right };
        let occupant = Self { id, hint, lateral, age: 0.0 };
        (occupant, [corner(left), corner(right)])
    }
}

/// Whether `p` is on `geometry`'s lane, between its ends and its edges.
/// Whether a body, its `corners`, diverging from a lane of `geometry` as
/// `lateral` says, with `hint` near its rear, is out of the lane for good: a
/// body in a lane of its own, past where its record is bound to (see
/// [`Lateral::Diverging`]), once none of it is in the lane; short of there,
/// once it is further than `back` beyond the lane's widest, so that none of it
/// comes back into the lane. Its whole body, not its corners alone: where the
/// lane bends toward it, a vehicle leaving it points back across it, and its
/// front can still be in the lane after its rear has left; and where the lane
/// bends away from it, the middle of its side can be in the lane after its
/// corners have left.
pub(crate) fn gone(
    geometry: &crate::network::geometry::LaneGeometry,
    corners: [glam::DVec2; 4],
    hint: LanePos,
    lateral: Lateral,
) -> bool {
    let Lateral::Diverging { side, back, until } = lateral else {
        return false;
    };
    let (mut lo, mut hi, mut inside) = (f64::INFINITY, f64::NEG_INFINITY, false);
    let [rear_left, rear_right, ..] = geometry.each_body_point(corners, hint, |p| {
        (lo, hi) = (lo.min(p.t), hi.max(p.t));
        inside |= within(geometry, p);
    });
    if rear_left.s.min(rear_right.s) > until {
        return !inside;
    }
    let (_, widest) = geometry.half_width_range(0.0, geometry.length(), side);
    match side {
        Side::Left => lo - back >= widest,
        Side::Right => -hi - back >= widest,
    }
}

pub(crate) fn within(geometry: &crate::network::geometry::LaneGeometry, p: LanePos) -> bool {
    p.s >= 0.0 && p.s < geometry.length() && geometry.between_edges(p)
}

/// Where a rear corner is relative to a lane.
#[derive(Clone, Copy, Debug)]
struct Corner {
    past_end: bool,
    /// Outside the lane's edges, where it is along the lane.
    beside: bool,
}

/// Refreshes every occupant's `s`, drops those whose rear corners are both
/// outside their lane, and restores the order.
///
/// - Ghosts are refreshed but never dropped here.
/// - A record on the lane a vehicle follows is in the lane, or converging while
///   it changes lanes.
/// - Only a diverging record is dropped for being beside its lane, once its
///   body is clear of it for good (see [`gone`]). Any record is dropped once
///   both rear corners are past the lane's end.
/// - Vehicles that lose a record on a lane they aren't following, by its end or
///   its side, have their ids pushed to `departed`, so their old side can be
///   checked once every list is up to date.
pub(crate) fn update(
    network: &SimNetwork,
    vehicles: &SlotMap<VehicleId, Vehicle>,
    occupants: &mut Occupants,
    departed: &mut Vec<VehicleId>,
    dt: f64,
) {
    for (lane_id, list) in occupants.iter_mut() {
        list.retain_mut(|occupant| {
            occupant.age += dt;
            let vehicle = &vehicles[occupant.id];
            let Occupant { id, hint, lateral, .. } = *occupant;
            let (updated, corners) =
                Occupant::project(network, lane_id, id, vehicle, hint, lateral);
            occupant.hint = updated.hint;
            let following = vehicle.path[0] == lane_id;
            match occupant.lateral {
                Lateral::Ghost => return true,
                _ if following => {
                    occupant.lateral = match vehicle.lane_change {
                        Some(_) => Lateral::Converging,
                        None => Lateral::InLane,
                    };
                }
                _ => {}
            }
            // Only a vehicle diverging from the lane is ever dropped for being
            // beside it: one converging may yet come back.
            let diverging = occupant.lateral.is_diverging();
            let outside = |c: &Corner| c.past_end || (c.beside && diverging);
            if !corners.iter().all(outside) {
                return true;
            }
            // Beside the lane, the whole body must be clear of it for good.
            if diverging && !corners.iter().all(|c| c.past_end) {
                let geometry = network.lane(lane_id).geometry();
                if !gone(geometry, vehicle.corners(), occupant.hint, occupant.lateral) {
                    return true;
                }
            }
            if !following {
                departed.push(occupant.id);
            }
            false
        });
        insertion_sort(list);
    }
}

/// Sorts by `s`. Linear on input that is already sorted, which it nearly always
/// is: vehicles rarely pass each other within a lane between steps.
fn insertion_sort(list: &mut [Occupant]) {
    for i in 1..list.len() {
        let mut j = i;
        while j > 0 && list[j - 1].s() > list[j].s() {
            list.swap(j - 1, j);
            j -= 1;
        }
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::network::Lane;

    #[test]
    fn insertion_sort_orders_by_s() {
        let mut ids = SlotMap::<VehicleId, ()>::with_key();
        let lane = Lane::new(
            &[glam::DVec2::ZERO, glam::DVec2::X * 10.0],
            3.5,
            14.0,
            crate::simulation::test::alone(),
        )
        .unwrap();
        let mut list: Vec<_> = [3.0, 1.0, 2.0, 0.5]
            .into_iter()
            .map(|s| Occupant {
                id: ids.insert(()),
                hint: lane.geometry().lane_pos(s, 0.0),
                lateral: Lateral::InLane,
                age: 0.0,
            })
            .collect();
        insertion_sort(&mut list);
        let order: Vec<_> = list.iter().map(|o| o.s()).collect();
        assert_eq!(order, [0.5, 1.0, 2.0, 3.0]);
    }
}
