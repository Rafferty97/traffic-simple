//! What a lane change would do, measured by the core at a lane-change update
//! for the drivers whose intent asks for it, so the lane-change model can judge
//! it without searching the network itself.

use std::ops::ControlFlow;

use arrayvec::ArrayVec;

use crate::following::{Ahead, Along, Found, find_leaders, for_each_leader};
use crate::merge::{self, Merges};
use crate::models::acceleration;
use crate::motion::lateral::{change_reach, halfway, halfway_from_rest};
use crate::network::PerLane;
use crate::network::{LaneId, Side, SimNetwork};
use crate::query::{axle_beside, find_follower, record_index, speed_of};
use crate::simulation::SimState;
use crate::vehicle::{LaneChangeIntent, Vehicle, VehicleId, VehicleSpec};

/// What a change to one side would do, as the core measured it for a driver
/// whose intent asked.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Prospect {
    /// The side measured.
    pub side: Side,
    /// Its nearest leader in the target lane that isn't leaving it, if one is
    /// in reach, and the gap to it: measured for every driver indicating, which
    /// synchronises with it.
    pub leader: Option<(VehicleId, f64)>,
    /// The gap, measured only when the driver means to check it.
    pub gap: Option<Gap>,
}

/// The gap for a lane change, as the core measured it, judging time headways
/// at the share the driver asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Gap {
    /// Its own acceleration in the target lane, as if already settled there,
    /// level with where it is, against its leaders and any ghost ahead there.
    /// A speed cap holds it back in any lane, so it does after changing too.
    pub own_after: f64,
    /// The acceleration of the follower it would cut in front of, if one is in
    /// reach, with it as a leader.
    pub new_follower: Option<f64>,
    /// Whether it would be at least halfway through the change before it had
    /// to stop behind its leader in its own lane. Otherwise it would be left
    /// straddling both lanes, blocking them.
    pub room: bool,
}

/// The side to measure for `vehicle`, if its intent asks for a measurement,
/// and the share of time headways to judge its gap at, if it asks for that:
/// indicating, it always has its leader there measured.
pub(crate) fn asked(vehicle: &Vehicle) -> Option<(Side, Option<f64>)> {
    match vehicle.intent {
        LaneChangeIntent::Indicating { side, check, .. } => Some((side, check)),
        LaneChangeIntent::Desire { side, check } => check.map(|headway| (side, Some(headway))),
        LaneChangeIntent::None => None,
    }
}

/// Measures a change to `side` for `vehicle`: its leader in the target lane,
/// and, with `check`, the gap, its own time headway and its new follower's
/// shortened to that share. `None` if its lane has no neighbour that way.
/// `through` must be exact enough for the follower search (see
/// [`find_follower`]).
///
/// Where the change runs on into a merge, the merge's lanes are one lane for
/// it: it finds its gap among every vehicle approaching the merge, by distance
/// to the merge point, as the merge orders them (see [`into_merge`]).
pub(crate) fn measure(
    state: &SimState,
    through: &PerLane<f64>,
    merges: &Merges,
    id: VehicleId,
    vehicle: &Vehicle,
    side: Side,
    check: Option<f64>,
) -> Option<Prospect> {
    let target = state.network.lane(vehicle.path[0]).adj(side)?;
    // Whether a vehicle ahead in the target lane is bound away from it, as one
    // turning off it or changing out of it is: nobody to fall in behind. Its
    // gap is judged against it all the same, its body being there still.
    let leaving = |other: VehicleId| {
        let mut lanes = (0..).map_while(|k| Along::Into(side).lane(&state.network, vehicle, k));
        let record =
            lanes.find_map(|lane| state.occupants[lane].iter().find(|o| o.is_record_of(other)));
        record.is_some_and(|o| o.lateral.is_diverging())
    };
    let Some(headway) = check else {
        // Its leader alone: the nearest vehicle ahead in the target lane.
        let leader = find_leaders(
            state,
            vehicle,
            Along::Into(side),
            0.0,
            |found| match found {
                Found::Ahead(Ahead::Vehicle(leader), gap, _)
                    if leader != id && !leaving(leader) =>
                {
                    ControlFlow::Break((leader, gap))
                }
                _ => ControlFlow::Continue(()),
            },
        )
        .break_value();
        return Some(Prospect { side, leader, gap: None });
    };
    let SimState { network, vehicles, .. } = state;
    let cap = state.caps.iter().find(|&&(capped, _)| capped == id);
    let cap = cap.map_or(f64::INFINITY, |&(_, max_speed)| {
        acceleration::capped(vehicle.speed, max_speed)
    });

    // In the target lane: against the free road there, its leaders and the end
    // of its path, ghosts leading, since a vehicle already indicating into the
    // gap goes first; its own ghost passed over.
    let along = Along::Into(side);
    let lane = along.lane(network, vehicle, 0).unwrap_or(vehicle.path[0]);
    let desired = state.drivers.desired_speed(id, &vehicle.spec, network.lane(lane).speed_limit());
    let mut own_after = acceleration::free_road(&vehicle.spec, vehicle.speed, desired);
    let mut leader = None;
    for_each_leader(state, vehicle, along, 0.0, |found| match found {
        Found::Ahead(Ahead::Ghost(owner), ..) if owner == id => {}
        Found::Ahead(ahead, gap, relaxed) => {
            let speed = speed_of(vehicles, ahead);
            if let (None, Ahead::Vehicle(other)) = (leader, ahead)
                && other != id
                && !leaving(other)
            {
                leader = Some((other, gap));
            }
            let share = relaxed.min(headway);
            let term = acceleration::relaxed(&vehicle.spec, vehicle.speed, gap, speed, share);
            own_after = own_after.min(term);
        }
        Found::Pass(..) => {}
    });
    let mut own_after = own_after.min(cap);

    // The new follower, behind it in the target lane: the lane is split at its
    // rear there, as its search there splits it.
    let rear = axle_beside(network, vehicle, target.lane) - vehicle.spec.rear_axle;
    let mut new_follower =
        find_follower(state, through, target.lane, rear, id).map(|(follower, gap)| {
            let f = &vehicles[follower];
            acceleration::relaxed(&f.spec, f.speed, gap, vehicle.speed, headway)
        });

    // Running on into a merge, against the vehicles approaching it on its other
    // lanes, as if on the target lane, as far from the merge point.
    if let Some(merging) = into_merge(state, merges, id, vehicle, side) {
        if let Some((leader, gap)) = merging.leader {
            let l = &vehicles[leader];
            let term = acceleration::relaxed(&vehicle.spec, vehicle.speed, gap, l.speed, headway);
            own_after = own_after.min(term);
        }
        if let Some((follower, gap)) = merging.follower {
            let f = &vehicles[follower];
            let term = acceleration::relaxed(&f.spec, f.speed, gap, vehicle.speed, headway);
            new_follower = Some(new_follower.map_or(term, |a| a.min(term)));
        }
    }

    // Halfway through before it would have to stop behind its leader. Wanting
    // to change, it keeps room to, and looks that far.
    let own = record_index(state, vehicle.path[0], id);
    let mut stop = f64::INFINITY;
    let reach = vehicle.spec.min_gap + halfway_from_rest(network, vehicle);
    let _ = find_leaders(
        state,
        vehicle,
        Along::Path(own),
        reach,
        |found| match found {
            Found::Ahead(Ahead::Vehicle(leader), gap, _) if leader != id => {
                stop = room_to_stop(&vehicle.spec, gap, &vehicles[leader]);
                ControlFlow::Break(())
            }
            Found::Ahead(Ahead::PathEnd, gap, _) => {
                stop = gap - vehicle.spec.min_gap;
                ControlFlow::Break(())
            }
            _ => ControlFlow::Continue(()),
        },
    );
    let room = stop >= halfway(network, vehicle);
    let gap = Gap { own_after, new_follower, room };
    Some(Prospect { side, leader, gap: Some(gap) })
}

/// The vehicles approaching a merge that a change runs on into, beside the one
/// changing, measured as the merge measures them.
struct Merging {
    /// The nearest ahead of it, by its rear's distance to the merge point, and
    /// the gap from its front to that rear, as if on one lane: negative if they
    /// overlap along it.
    leader: Option<(VehicleId, f64)>,
    /// The nearest behind it, and the gap from that one's front to its rear.
    follower: Option<(VehicleId, f64)>,
}

/// The vehicles approaching a merge on other lanes than the target lane's, if
/// `vehicle`'s change to `side` would run on into it: if the lanes beside its
/// path reach a merge's lane before its whole body would be in the target lane
/// (see [`change_reach`]). Merging lanes are one lane there, so a change that
/// runs into the merge takes its gap among all of them. Measured from where
/// the merge orders vehicles, the merge point, so a vehicle level with it on
/// the other lane is in its way, however the lanes run.
///
/// Changes that end before the merge point leave it to the merge to order the
/// vehicle once it is on the target lane, and one already on a merge's lane
/// finds the other lanes' vehicles through their records there.
fn into_merge(
    state: &SimState,
    merges: &Merges,
    id: VehicleId,
    vehicle: &Vehicle,
    side: Side,
) -> Option<Merging> {
    let network = &state.network;
    let along = Along::Into(side);
    // From its rear axle, along the lanes beside its path, to the first that is
    // a merge's: the target lane's way to the merge, whose vehicles its own
    // searches find.
    let reach = change_reach(network, vehicle);
    let mut way = ArrayVec::<LaneId, 8>::new();
    let mut start = -axle_beside(network, vehicle, along.lane(network, vehicle, 0)?);
    let mut merge = None;
    for k in 0.. {
        let lane = along.lane(network, vehicle, k)?;
        if let Some(m) = merges.of(lane) {
            merge = (k > 0).then_some(m);
            break;
        }
        if way.try_push(lane).is_err() || start > reach {
            return None;
        }
        start += lane_length(network, lane);
    }
    let merge = merge?;
    if start > reach {
        return None;
    }
    // Its rear's and front's distances to the merge point.
    let spec = &vehicle.spec;
    let (rear, front) = (
        start + spec.rear_axle,
        start - (spec.length - spec.rear_axle),
    );
    let vehicles = &state.vehicles;
    let (mut leader, mut follower) = (None, None);
    merge::order(network, merges, vehicles, &state.occupants, merge, |m| {
        let other = &vehicles[m.id()];
        if m.id() == id || way.contains(&other.path[0]) {
            return;
        }
        // Nearest the merge point first, by the rear.
        let other_rear = m.front() + other.spec.length;
        if other_rear < rear {
            leader = Some((m.id(), front - other_rear));
        } else if follower.is_none() {
            follower = Some((m.id(), m.front() - rear));
        }
    });
    Some(Merging { leader, follower })
}

fn lane_length(network: &SimNetwork, lane: LaneId) -> f64 {
    network.lane(lane).geometry().length()
}

/// How far a vehicle with `spec` could go before it had to stop behind
/// `leader`, `gap` ahead: to its minimum gap behind where the leader would
/// stop, braking comfortably from now.
fn room_to_stop(spec: &VehicleSpec, gap: f64, leader: &Vehicle) -> f64 {
    gap - spec.min_gap + leader.comfortable_stop()
}

#[cfg(test)]
mod test {
    use glam::DVec2;

    use super::*;
    use crate::models::acceleration::SAFE_BRAKING;
    use crate::network::lane_id;
    use crate::network::{Lane, SimNetwork};
    use crate::simulation::test::{LIMIT, WIDTH, alone, at, car, driver, new_sim};

    /// Two lanes, the left one an acceleration lane, merging over 100 m from
    /// 200 m along, where it eases in over the right one, as a lane drop's
    /// taper does; and a third, beside the right one on its right, all along.
    /// The lanes, from 0: before the taper, the right one, the acceleration
    /// lane and the third; along it, the same; then the right one and the third
    /// going on.
    fn taper() -> SimNetwork {
        let lane = |points: Vec<DVec2>| Lane::new(&points, WIDTH, LIMIT, alone()).unwrap();
        let straight =
            |y: f64, from: f64, to: f64| lane(vec![DVec2::new(from, y), DVec2::new(to, y)]);
        let easing = (0..=10)
            .map(|k| {
                let x = k as f64 / 10.0;
                let ease = x * x * (3.0 - 2.0 * x);
                DVec2::new(200.0 + 100.0 * x, 1.5 * WIDTH - WIDTH * ease)
            })
            .collect();
        let half = 0.5 * WIDTH;
        let mut net = SimNetwork::new();
        net.add_lanes(
            vec![
                straight(half, 0.0, 200.0),
                straight(3.0 * half, 0.0, 200.0),
                straight(-half, 0.0, 200.0),
                straight(half, 200.0, 300.0),
                lane(easing),
                straight(-half, 200.0, 300.0),
                straight(half, 300.0, 400.0),
                straight(-half, 300.0, 400.0),
            ]
            .into_iter(),
        );
        for (from, to) in [(0, 3), (1, 4), (2, 5), (3, 6), (4, 6), (5, 7)] {
            net.connect(lane_id(from), lane_id(to));
        }
        for (left, right) in [(0, 2), (3, 5), (6, 7)] {
            net.set_adjacent(lane_id(left), lane_id(right), true, true);
        }
        net
    }

    /// Measures, for a car on the third lane `behind` meters behind one on the
    /// acceleration lane 185 m along, both at 10 m/s, a change left into the
    /// right lane, which runs on into the taper: its own acceleration after and
    /// its new follower's.
    fn changing_beside(behind: f64) -> (f64, Option<f64>) {
        let mut sim = new_sim(taper());
        sim.insert(car(), driver(), at(1, 185.0, 10.0));
        let id = sim.insert(car(), driver(), at(2, 185.0 - behind, 10.0));
        let state = sim.state();
        let vehicle = &state.vehicles[id];
        let measured = measure(
            state,
            sim.through(),
            sim.merges(),
            id,
            vehicle,
            Side::Left,
            Some(1.0),
        );
        let gap = measured.expect("a lane to its left").gap.expect("its gap");
        (gap.own_after, gap.new_follower)
    }

    #[test]
    fn a_change_that_runs_into_a_merge_finds_its_gap_among_every_lane_merging_there() {
        // Level with the car on the acceleration lane, or nearly, there is no
        // room beside it where the lanes become one: the car on it would be its
        // leader or its follower with no gap at all. Its target lane alone is
        // empty.
        for behind in [-3.0, -1.0, 0.0, 1.0, 3.0] {
            let (own, follower) = changing_beside(behind);
            let unsafe_ = own < -SAFE_BRAKING || follower.is_some_and(|a| a < -SAFE_BRAKING);
            assert!(unsafe_, "{behind} m behind: {own:.2}, {follower:?}");
        }
        // Well behind it, there is room.
        let (own, follower) = changing_beside(25.0);
        assert!(own > -1.0 && follower.is_none(), "{own:.2}, {follower:?}");
    }
}
