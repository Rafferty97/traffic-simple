//! The pass check: whether a vehicle may pass another it finds ahead, from
//! where it plans to be as its front reaches the other's rear.

use glam::DVec2;

use super::leaders::Along;
use super::{Lateral, Occupant, inside};
use crate::debug::PassCheck;
use crate::motion::kinematics;
use crate::motion::lateral::LaneChange;
use crate::network::{LaneId, Side, SimNetwork};
use crate::simulation::SimState;
use crate::vehicle::Vehicle;

/// The room, in meters, beside a vehicle that another is given to pass it, as
/// connectors are sized: it passes with less, more slowly (see
/// [`MIN_PASSING_CLEARANCE`]).
pub const PASSING_CLEARANCE: f64 = 0.5;

/// The least room, in meters, beside another vehicle's rear corners that a
/// vehicle passes it with, as its nose reaches the other's rear: its own room,
/// above the most its tail swings (see `following::classify`) and what is left
/// of where it plans to be (see [`Along::reach`]). How it goes by with the
/// room it has above that is the longitudinal model's (see
/// [`crate::models::acceleration::passing`]).
pub const MIN_PASSING_CLEARANCE: f64 = 0.3;

/// How many steps its rear axle trails its front in, planning where it will be
/// as its nose reaches another vehicle's rear (see [`Along::reach`]).
const REACH_STEPS: usize = 3;

/// The pass check (see "Pass check" in `docs/multilane-car-following.md`):
/// whether `vehicle`, searching `along` some lanes with its rear axle at
/// `axle_s` along the lanes it follows and its pose `now`, may pass the vehicle
/// whose record `o` it found `at` along the lanes searched, on `lane`, the `k`th
/// of them, where it is itself `mine` to that lane. `None` where no check is
/// made, and the other vehicle is simply followed.
///
/// A pair [`passing_side`] lets through is checked: the gap across the lane
/// between how far each can reach for the rest of the pass (see
/// [`lane_clearance`]) must be at least [`MIN_PASSING_CLEARANCE`], and how it
/// goes by with the room it has above that is the longitudinal model's, which
/// is the caller's to ask. A follower diverging from the lane passes any record
/// its body will be wholly out of the lane by the time it gets there, where it
/// plans to be as its front reaches the other's rear (see [`Along::reach`]),
/// freely, since it never comes back, so it is checked against every leader, on
/// the side it leaves toward.
///
/// The clearance needs no pose predicted, so it holds however long the pass
/// takes and wherever the lanes bend. It used to take the follower's predicted
/// pose as its front reached the other's rear, and see how far the other's rear
/// corners were beside it driving straight on from there: where the lane bent
/// toward the other after that point, the follower turned into it, and in a
/// busy grid a car passing one stopped on the tighter of two turns into a
/// road's two lanes ran into its side.
#[allow(clippy::too_many_arguments)]
pub(super) fn check(
    state: &SimState,
    vehicle: &Vehicle,
    along: Along,
    axle_s: f64,
    now: (DVec2, DVec2),
    k: usize,
    lane: LaneId,
    at: f64,
    o: &Occupant,
    mine: Lateral,
) -> Option<PassCheck> {
    let (side, by_table) = match (passing_side(mine, o.lateral), mine) {
        (Some(side), _) => (side, true),
        (None, Lateral::Diverging(side)) => (side, false),
        _ => return None,
    };
    let network = &state.network;
    let other = &state.vehicles[o.id];
    let geometry = network.lane(lane).geometry();
    let (clearance, corner) =
        lane_clearance(network, [vehicle, other], [mine, o.lateral], lane, o, side);
    // Only a follower diverging from the lane is driven to where it will be,
    // to see whether it has left the lane by then.
    let (pos, tangent) = match mine.is_diverging() {
        true => {
            // The record sits at the other vehicle's rearmost corner.
            let rearmost = geometry.lane_to_world(o.hint);
            let (pos, tangent, _) =
                along.reach(network, vehicle, axle_s, k, lane, at, rearmost, o.s(), now);
            (pos, tangent)
        }
        false => now,
    };
    let gone = mine.is_diverging() && {
        let body = body(&vehicle.spec, pos, tangent);
        !body.iter().any(|&c| inside(geometry, c, o.hint))
    };
    let passed = gone || (by_table && clearance >= MIN_PASSING_CLEARANCE);
    Some(PassCheck {
        leader: o.id,
        pos,
        tangent,
        side,
        corner,
        clearance,
        gone,
        passed,
    })
}

/// The side of a vehicle ahead a follower might pass it on, or `None` if it may
/// never pass it, from how each relates to the lane searched: `own` the
/// follower, `leader` the vehicle ahead.
///
/// The check bounds how far across the lane each can reach for the rest of the
/// pass, which is only sound when neither can move toward the other sideways:
/// one in the lane is confined to it, and one diverging only moves away from
/// it. So only a diverging leader passed by a follower in the lane, a diverging
/// follower passing a leader in the lane, and two diverging to opposite sides
/// are checked; every other pair follows.
fn passing_side(own: Lateral, leader: Lateral) -> Option<Side> {
    match (own, leader) {
        (Lateral::InLane, Lateral::Diverging(side)) => Some(side.opposite()),
        (Lateral::Diverging(side), Lateral::InLane) => Some(side),
        (Lateral::Diverging(a), Lateral::Diverging(b)) if a != b => Some(a),
        _ => None,
    }
}

/// The corners of a body of `spec`'s size with its rear axle at `pos`, heading
/// along `tangent`: rear left, rear right, front right, front left.
pub(crate) fn body(spec: &crate::vehicle::VehicleSpec, pos: DVec2, tangent: DVec2) -> [DVec2; 4] {
    let left = 0.5 * spec.width * tangent.perp();
    let rear = pos - spec.rear_axle * tangent;
    let front = rear + spec.length * tangent;
    [rear + left, rear - left, front - left, front + left]
}

/// How much room a follower would have passing a vehicle ahead, `vehicles`
/// follower then leader, each related to `lane` as `laterals` says, the
/// leader's record `o` on it, on `side` of it: in `lane`'s coordinates, the gap
/// between how far across the lane each can reach for as long as it is on it,
/// and the leader's nearest corner. Negative if they overlap.
///
/// Classification has proven a diverging vehicle only moves away from the lane
/// from here on, but for its tail's swing (see `classify`), so it is never
/// nearer than its corners are now. One in the lane is confined to it, its
/// front axle on its centreline, its body straying from it on a bend, its rear
/// cutting inside and its corners swinging out, by no more than the lane's
/// sharpest bend over the pass allows (see [`stray`]). Neither needs a pose
/// predicted, so the gap holds for the whole pass, however long it takes.
fn lane_clearance(
    network: &SimNetwork,
    vehicles: [&Vehicle; 2],
    laterals: [Lateral; 2],
    lane: LaneId,
    o: &Occupant,
    side: Side,
) -> (f64, DVec2) {
    let geometry = network.lane(lane).geometry();
    let across = |p: DVec2| geometry.world_to_lane_near(p, o.hint).t;
    // The stretch of the lane the pass is over: from the follower behind the
    // leader's rear to the follower past the leader's front.
    let [follower, leader] = vehicles;
    let from = o.hint.s - follower.spec.length;
    let to = o.hint.s + leader.spec.length + follower.spec.length;
    let curvature = geometry.peak_curvature(from, to);
    // How far across the lane each reaches, least and greatest.
    let reach = |vehicle: &Vehicle, lateral: Lateral| match lateral {
        Lateral::Diverging(_) => vehicle
            .corners()
            .map(across)
            .into_iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), t| {
                (lo.min(t), hi.max(t))
            }),
        _ => {
            let half = 0.5 * vehicle.spec.width + stray(&vehicle.spec, curvature);
            (-half, half)
        }
    };
    let ([f_lo, f_hi], [l_lo, l_hi]) = (
        reach(follower, laterals[0]).into(),
        reach(leader, laterals[1]).into(),
    );
    let gap = match side {
        // Passing on its left, so it is to the follower's right.
        Side::Left => f_lo - l_hi,
        Side::Right => l_lo - f_hi,
    };
    // Its nearest corner, for the debug view.
    let corners = leader.corners();
    let nearest = corners.into_iter().fold(corners[0], |a, b| match side {
        Side::Left if across(b) > across(a) => b,
        Side::Right if across(b) < across(a) => b,
        _ => a,
    });
    (gap, nearest)
}

/// How much room the pass check asks for beside a vehicle of `spec` confined
/// to a lane bending at most `curvature`, beyond its half-width: the least
/// clearance it passes with, [`MIN_PASSING_CLEARANCE`], and how far its body
/// can stray from the lane's centreline there (see [`stray`]). Nothing more on
/// a straight lane.
pub fn passing_allowance(spec: &crate::vehicle::VehicleSpec, curvature: f64) -> f64 {
    MIN_PASSING_CLEARANCE + stray(spec, curvature)
}

/// How far a body of `spec` driven along a centreline bending at most
/// `curvature` strays beyond half its width from it, at most: its rear axle
/// trails inside the bend by `R − √(R² − L²)` for a wheelbase `L`, as a
/// tractrix does, its rear corner a little further for its rear overhang, and
/// its front corners swing out by up to its front overhang times `L·κ`, the
/// sine of how far its body turns from the centreline. Exact for a straight
/// lane, and generous on a bend. Infinite for a bend tighter than its
/// wheelbase can follow.
fn stray(spec: &crate::vehicle::VehicleSpec, curvature: f64) -> f64 {
    let wheelbase = spec.wheelbase();
    let turn = wheelbase * curvature;
    if turn >= 1.0 {
        return f64::INFINITY;
    }
    let inside = wheelbase * turn / (1.0 + (1.0 - turn * turn).sqrt()) + spec.rear_axle * turn;
    let outside = (spec.length - spec.front_axle) * turn;
    inside.max(outside)
}

impl Along {
    /// The lane change it follows: its own on its path, and none settled beside it.
    fn change(self, vehicle: &Vehicle) -> Option<LaneChange> {
        match self {
            Along::Path(_) | Along::Leaving(..) | Along::Inserting => vehicle.lane_change,
            Along::Into(_) => None,
        }
    }

    /// Its front axle's course, at `s` along the lanes it follows: its path, with
    /// its lane change's quintic, its corners rounded as it drives them, or,
    /// settled beside it, the centerlines there.
    fn course(self, network: &SimNetwork, vehicle: &Vehicle, s: f64) -> DVec2 {
        let change = self.change(vehicle);
        let offset = |s: f64| change.map_or(0.0, |c| c.offset_at(s));
        match self {
            Along::Into(_) => {
                let lanes = (0..).map_while(|k| self.lane(network, vehicle, k));
                network.pose_along(lanes, s, 0.0, 0.0).0
            }
            _ => network.smooth_point_along(&vehicle.path, s, offset),
        }
    }

    /// Its rear axle's position and heading, as a unit tangent, where it plans
    /// to be with its front axle `front_s` along the lanes it follows (see
    /// [`Along::course`]), with no pose to start from: its front axle on its
    /// course, heading toward its course a wheelbase behind that, as a body on
    /// rails would, its rear axle a wheelbase behind its front along that
    /// heading. A rear axle trailing its front cuts inside a bend, which this
    /// leaves out: at most about 15 cm by its nose across a lane change from
    /// rest, and under 1 cm at speed.
    pub(crate) fn pose(
        self,
        network: &SimNetwork,
        vehicle: &Vehicle,
        front_s: f64,
    ) -> (DVec2, DVec2) {
        let wheelbase = vehicle.spec.wheelbase();
        let front = self.course(network, vehicle, front_s);
        let tangent = (front - self.course(network, vehicle, front_s - wheelbase))
            .try_normalize()
            .unwrap_or(vehicle.dir);
        (front - wheelbase * tangent, tangent)
    }

    /// Its front axle's `s` along the lanes it follows: its own on its path, and,
    /// settled beside it, a wheelbase ahead of its rear axle there, at `axle_s`.
    pub(crate) fn front_s(self, vehicle: &Vehicle, axle_s: f64) -> f64 {
        match self {
            Along::Into(_) => axle_s + vehicle.spec.wheelbase(),
            _ => vehicle.front_s,
        }
    }

    /// Where it will be, as its rear axle's position and heading, when its nose
    /// reaches `point`, another vehicle's rearmost corner, `at` along the lanes
    /// searched, at `s` on `lane`, the `k`th of them, with its rear axle at
    /// `axle_s` along the lanes it follows and its pose `now`; and how far its
    /// front axle has to go to get there, along its course (see
    /// [`Along::course`]), to its front overhang short of the corner.
    ///
    /// Along the lanes it follows, `at` is where the corner is. Leaving the lanes
    /// searched, distances there differ from its own, so `point` is projected
    /// onto its own `k`th lane instead.
    ///
    /// It drives there from `now`, its front axle along its course, its rear axle
    /// trailing it as it moves, in [`REACH_STEPS`] equal steps: rough far
    /// ahead, where its heading hardly bends meanwhile, and closer to how it
    /// will go as it gets there, until where it plans to be is where it is. By
    /// its nose, across a lane change from rest, that is out by under 2 cm with
    /// 5 m to go, 5 cm with 10 m and about 12 cm with 15 m. If its front axle
    /// is already there, it is where it is now.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn reach(
        self,
        network: &SimNetwork,
        vehicle: &Vehicle,
        axle_s: f64,
        k: usize,
        lane: LaneId,
        at: f64,
        point: DVec2,
        s: f64,
        now: (DVec2, DVec2),
    ) -> (DVec2, DVec2, f64) {
        let overhang = vehicle.spec.length - vehicle.spec.front_axle;
        let at = match (self, vehicle.path.get(k)) {
            (Along::Leaving(..), Some(&own)) => {
                let (own_lane, searched) = (network.lane(own), network.lane(lane));
                let before: f64 =
                    vehicle.path[..k].iter().map(|&l| network.lane(l).geometry().length()).sum();
                // Adjacent lanes start and end together, so the same fraction is a good hint.
                let hint = own_lane.geometry().lane_pos(
                    s / searched.geometry().length() * own_lane.geometry().length(),
                    0.0,
                );
                before + own_lane.geometry().world_to_lane_near(point, hint).s
            }
            _ => at,
        };
        let from = self.front_s(vehicle, axle_s);
        let ahead = (at - overhang - from).max(0.0);
        let (rear, dir) = self.drive(network, vehicle, from, ahead, now);
        (rear, dir, ahead)
    }

    /// Where it will be, as its rear axle's position and heading, once its front
    /// axle has gone `ahead` further along its course from `from`, from its
    /// pose `now`: driven there in [`REACH_STEPS`] equal steps, its rear axle
    /// trailing (see [`Along::reach`]). Where it is now, if it goes nowhere.
    pub(crate) fn drive(
        self,
        network: &SimNetwork,
        vehicle: &Vehicle,
        from: f64,
        ahead: f64,
        now: (DVec2, DVec2),
    ) -> (DVec2, DVec2) {
        let wheelbase = vehicle.spec.wheelbase();
        let (mut rear, mut dir) = now;
        if ahead > 0.0 {
            for i in 1..=REACH_STEPS {
                let front = self.course(
                    network,
                    vehicle,
                    from + ahead * i as f64 / REACH_STEPS as f64,
                );
                (rear, dir) = kinematics::trail(rear, dir, front, wheelbase);
            }
        }
        (rear, dir)
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::network::Lane;
    use crate::query::axle_beside;
    use crate::vehicle::{Placement, VehicleSpec};

    #[test]
    fn only_pairs_that_move_apart_sideways_are_checked() {
        use Lateral::{Diverging, InLane};
        const CONVERGING: Lateral = Lateral::CONVERGING;
        use Side::{Left, Right};
        // Neither diverging: never.
        for (own, leader) in [(InLane, InLane), (InLane, CONVERGING), (CONVERGING, InLane)] {
            assert_eq!(passing_side(own, leader), None);
        }
        // A converging follower never passes, and a converging leader is never
        // passed.
        assert_eq!(passing_side(CONVERGING, Diverging(Left)), None);
        assert_eq!(passing_side(Diverging(Left), CONVERGING), None);
        // A diverging leader is passed on the side it is leaving.
        assert_eq!(passing_side(InLane, Diverging(Left)), Some(Right));
        // A diverging follower passes on the side it is leaving toward.
        assert_eq!(passing_side(Diverging(Right), InLane), Some(Right));
        // Diverging apart, yes; the same way, never.
        assert_eq!(passing_side(Diverging(Left), Diverging(Right)), Some(Left));
        assert_eq!(passing_side(Diverging(Left), Diverging(Left)), None);
    }

    #[test]
    fn a_body_strays_nowhere_on_a_straight_lane_and_more_the_sharper_the_bend() {
        let car = VehicleSpec::PASSENGER_CAR;
        assert_eq!(stray(&car, 0.0), 0.0);
        let [gentle, sharp] = [1.0 / 50.0, 1.0 / 8.0].map(|k| stray(&car, k));
        assert!(0.0 < gentle && gentle < sharp, "{gentle} then {sharp}");
        // On a bend of radius 8 m, its rear axle alone cuts inside by
        // R − √(R² − L²): the stray is at least that.
        let (r, l) = (8.0, car.wheelbase());
        assert!(sharp >= r - (r * r - l * l).sqrt());
        // Tighter than its wheelbase can follow, it can't pass at all.
        assert_eq!(stray(&car, 1.0 / (0.9 * l)), f64::INFINITY);
    }

    /// A car with its rear axle `s` along `lane` of `network`, not changing lanes.
    fn car_at(network: &SimNetwork, lane: u32, s: f64) -> Vehicle {
        let spec = VehicleSpec {
            length: 4.6,
            width: 1.9,
            max_speed: 30.0,
            max_accel: 1.0,
            comfy_decel: 1.5,
            time_headway: 1.0,
            min_gap: 1.5,
            rear_axle: 1.0,
            front_axle: 3.7,
            class: crate::VehicleClass::Car,
        };
        let mut sim = crate::simulation::test::new_sim(network.clone());
        let id = sim.insert(
            spec,
            crate::simulation::test::driver(),
            Placement {
                lane: LaneId(lane),
                s,
                speed: 10.0,
                route: crate::models::routing::Route::default(),
            },
        );
        sim.get(id).unwrap().clone()
    }

    #[test]
    fn a_vehicle_plans_its_front_axle_along_its_quintic() {
        // Straight along x, changing from 3.5 m left of the centerline back onto
        // it, from rest, as sharply as it can steer: with its front axle halfway,
        // that is 1.75 m left, heading right of x, its rear axle a wheelbase
        // behind.
        let lane = Lane::new(
            &[DVec2::ZERO, DVec2::new(100.0, 0.0)],
            3.5,
            14.0,
            crate::simulation::test::alone(),
        )
        .unwrap();
        let network = SimNetwork::new(vec![lane]);
        let mut vehicle = car_at(&network, 0, 0.0);
        let change = LaneChange::new(0.0, 3.5, 0.0, 0.0);
        vehicle.lane_change = Some(change);
        let along = Along::Path(0);
        let wheelbase = vehicle.spec.wheelbase();
        let half = 0.5 * change.length;
        let (pos, tangent) = along.pose(&network, &vehicle, half);
        let front = pos + wheelbase * tangent;
        assert!(
            (front - DVec2::new(half, 1.75)).length() < 1e-9,
            "at {front}"
        );
        assert!(tangent.y < -0.2, "heading {tangent}");
        // Not changing, it heads straight along the centerline.
        vehicle.lane_change = None;
        let (pos, tangent) = along.pose(&network, &vehicle, 7.5 + wheelbase);
        assert!((pos - DVec2::new(7.5, 0.0)).length() < 1e-9);
        assert!((tangent - DVec2::X).length() < 1e-9);
    }

    #[test]
    fn settled_into_the_lane_beside_it_plans_to_follow_its_centerline() {
        // On lane 1 of the bend, weighing up lane 0 on its left: as if already
        // there, its front axle on lane 0's centerline a wheelbase ahead of its
        // rear axle, with no quintic and not moving across, and its rear axle
        // within the chord's sagitta of it, under a centimetre.
        let network = bend();
        let vehicle = car_at(&network, 1, 10.0);
        let along = Along::Into(Side::Left);
        assert_eq!(along.lane(&network, &vehicle, 0), Some(LaneId(0)));
        let axle_s = axle_beside(&network, &vehicle, LaneId(0));
        let wheelbase = vehicle.spec.wheelbase();
        let (pos, tangent) = along.pose(&network, &vehicle, axle_s + wheelbase + 20.0);
        let inside = network.lane(LaneId(0)).geometry();
        let front = pos + wheelbase * tangent;
        let s = axle_s + wheelbase + 20.0;
        let on = inside.world_to_lane_near(front, inside.lane_pos(s, 0.0));
        assert!(on.t.abs() < 1e-6, "{on:?}");
        assert!((on.s - s).abs() < 1e-6, "{on:?}");
        let on = inside.world_to_lane_near(pos, inside.lane_pos(axle_s + 20.0, 0.0));
        assert!(on.t.abs() < 0.01, "{on:?}");
    }

    /// Two concentric half-circle lanes, curving left: lane 0 inside, of radius
    /// 150 m, and lane 1 outside it.
    fn bend() -> SimNetwork {
        let arc = |radius: f64| {
            let points: Vec<_> = (0..=400)
                .map(|i| {
                    let a = std::f64::consts::PI * i as f64 / 400.0 - std::f64::consts::FRAC_PI_2;
                    radius * DVec2::new(a.cos(), a.sin())
                })
                .collect();
            Lane::new(&points, 3.5, 14.0, crate::simulation::test::alone()).unwrap()
        };
        let mut network = SimNetwork::new(vec![arc(150.0), arc(153.5)]);
        network.set_adjacent(LaneId(0), LaneId(1), true, true);
        network
    }

    /// Where a predicted rear axle at `pos`, heading along `tangent`, puts its
    /// nose, `nose` ahead, as `s` along `lane`.
    fn nose_along(
        network: &SimNetwork,
        lane: LaneId,
        pos: DVec2,
        tangent: DVec2,
        nose: f64,
        near: f64,
    ) -> f64 {
        let lane = network.lane(lane);
        lane.geometry()
            .world_to_lane_near(pos + tangent * nose, lane.geometry().lane_pos(near, 0.0))
            .s
    }

    /// The test car's nose, ahead of its rear axle.
    const NOSE: f64 = 3.6;

    #[test]
    fn on_its_own_lane_the_nose_stops_just_short_of_the_other_rear() {
        let network = bend();
        let vehicle = car_at(&network, 1, 10.0);
        let lane = network.lane(LaneId(1));
        // A rear corner 60 m along, off the centerline.
        let corner = lane.geometry().lane_to_world(lane.geometry().lane_pos(60.0, -0.9));
        let (pos, tangent, _) = Along::Path(0).reach(
            &network,
            &vehicle,
            10.0,
            0,
            LaneId(1),
            60.0,
            corner,
            60.0,
            (vehicle.pos, vehicle.dir),
        );
        let nose = nose_along(&network, LaneId(1), pos, tangent, NOSE, 60.0);
        assert!((nose - 60.0).abs() < 0.02, "nose at {nose}");
    }

    #[test]
    fn on_the_old_side_the_other_rear_is_projected_onto_its_own_lane() {
        // Leaving lane 0 for lane 1: lane 0 is shorter round the bend, so its
        // distances aren't lane 1's, and where it is along lane 0 is ignored.
        let network = bend();
        let vehicle = car_at(&network, 1, 10.0);
        let beside = network.lane(LaneId(0));
        let corner = beside.geometry().lane_to_world(beside.geometry().lane_pos(58.0, -1.2));
        let along = Along::Leaving(Side::Left, 0);
        let (pos, tangent, _) = along.reach(
            &network,
            &vehicle,
            10.0,
            0,
            LaneId(0),
            999.0,
            corner,
            58.0,
            (vehicle.pos, vehicle.dir),
        );
        let own = network.lane(LaneId(1));
        let target =
            own.geometry().world_to_lane_near(corner, own.geometry().lane_pos(58.0, 0.0)).s;
        let nose = nose_along(&network, LaneId(1), pos, tangent, NOSE, target);
        assert!(
            (nose - target).abs() < 0.02,
            "nose at {nose}, corner at {target}"
        );
    }

    #[test]
    fn mid_change_the_nose_still_stops_short() {
        // Changing onto lane 1 from lane 0, so heading across the lane: the nose,
        // ahead along that heading, falls a little short, never past.
        let network = bend();
        let mut vehicle = car_at(&network, 1, 10.0);
        vehicle.lane_change = Some(LaneChange::new(10.0, 3.5, 0.0, 0.0));
        let lane = network.lane(LaneId(1));
        let corner = lane.geometry().lane_to_world(lane.geometry().lane_pos(25.0, 0.0));
        let (pos, tangent, _) = Along::Path(0).reach(
            &network,
            &vehicle,
            10.0,
            0,
            LaneId(1),
            25.0,
            corner,
            25.0,
            (vehicle.pos, vehicle.dir),
        );
        let nose = nose_along(&network, LaneId(1), pos, tangent, NOSE, 25.0);
        assert!(nose <= 25.0 + 1e-9 && nose > 25.0 - 0.3, "nose at {nose}");
    }

    #[test]
    fn already_alongside_it_is_checked_where_it_is_now() {
        let network = bend();
        let vehicle = car_at(&network, 1, 10.0);
        let lane = network.lane(LaneId(1));
        let now = (DVec2::new(1.0, 2.0), DVec2::Y);
        // The other rear is behind its nose already, or level with it.
        for s in [11.0, 13.0, 10.0 + NOSE] {
            let corner = lane.geometry().lane_to_world(lane.geometry().lane_pos(s, 0.0));
            let reached =
                Along::Path(0).reach(&network, &vehicle, 10.0, 0, LaneId(1), s, corner, s, now);
            assert_eq!(reached, (now.0, now.1, 0.0), "rear at {s}");
        }
    }
}
