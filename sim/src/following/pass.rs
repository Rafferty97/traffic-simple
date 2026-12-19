//! The pass check: whether a vehicle may pass another it finds ahead, from
//! where it plans to be as its front reaches the other's rear.

use glam::DVec2;

use super::leaders::Along;
use super::{Lateral, Occupant, gone};
use crate::debug::{Field, Fields};
use crate::motion::Course;
use crate::network::{LaneId, Side, SimNetwork};
use crate::simulation::SimState;
use crate::vehicle::{Vehicle, VehicleId, VehicleSpec};

/// The least room, in meters, between two vehicles that one passes the other
/// with, as far as each can reach across the lane for the rest of the pass. How
/// it goes by with the room it has above that is the longitudinal model's (see
/// [`crate::models::acceleration::passing`]).
pub(crate) const MIN_PASSING_CLEARANCE: f64 = 0.3;

/// Whether a vehicle can pass another ahead of it on a lane: whether it will
/// be gone from the lane by the time its front reaches the other's rear, if it
/// is diverging, and the clearance between how far across the lane each can
/// reach for the rest of the pass, as their classifications bound them (see
/// `docs/multilane-car-following.md`, Pass check).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PassCheck {
    /// The vehicle that might be passed.
    pub leader: VehicleId,
    /// Where the searching vehicle's rear axle is predicted to be as its front
    /// reaches the other's rear, if it is diverging, for the gone check, or
    /// otherwise where it is.
    pub pos: DVec2,
    /// Its heading there, as a unit vector.
    pub tangent: DVec2,
    /// The side of the other vehicle it would pass on.
    pub side: Side,
    /// The other vehicle's corner nearest that side.
    pub corner: DVec2,
    /// Room between how far across the lane each vehicle can reach for the
    /// rest of the pass, in meters: negative if those overlap.
    pub clearance: f64,
    /// Whether it will be wholly out of the other vehicle's lane by then, so it
    /// passes it freely, however little room it has.
    pub gone: bool,
    /// Whether it may pass: gone, or with at least [`MIN_PASSING_CLEARANCE`],
    /// going by no faster than the room lets it.
    pub passed: bool,
}

impl PassCheck {
    /// The check as named fields, for the debug view, made by a vehicle of
    /// `spec`: with its predicted pose, and a segment from the other vehicle's
    /// corner straight across to the near edge of its body there.
    pub(crate) fn fields(&self, spec: &VehicleSpec) -> Fields {
        let (u, n) = (self.tangent, self.tangent.perp());
        let edge = match self.side {
            Side::Left => -0.5 * spec.width,
            Side::Right => 0.5 * spec.width,
        };
        let foot = self.pos + u * (self.corner - self.pos).dot(u) + n * edge;
        let side = match self.side {
            Side::Left => "left",
            Side::Right => "right",
        };
        Fields::from([
            ("vehicle", self.leader.into()),
            ("side", side.into()),
            ("clearance", Field::length(self.clearance)),
            ("gone", self.gone.into()),
            ("passed", self.passed.into()),
            ("predicted", Field::Pose(self.pos, self.tangent)),
            ("corner", Field::Point(self.corner)),
            ("across", Field::Segment(self.corner, foot)),
        ])
    }
}

/// The pass check (see "Pass check" in `docs/multilane-car-following.md`):
/// whether `vehicle`, searching `along` some lanes from its pose `now`, may
/// pass the vehicle whose record `o` it found `at` along the lanes searched, on
/// `lane`, the `k`th of them, where it is itself `mine` to that lane. `None`
/// where no check is made, and the other vehicle is simply followed.
///
/// A pair [`passing_side`] lets through is checked: the gap across the lane
/// between how far each can reach for the rest of the pass (see
/// [`lane_clearance`]) must be at least [`MIN_PASSING_CLEARANCE`], and how it
/// goes by with the room it has above that is the longitudinal model's, which
/// is the caller's to ask. A follower diverging from the lane passes any record
/// freely if its body will be out of the lane for good by the time it gets
/// there, where it plans to be as its front reaches the other's rear (see
/// [`Along::reach`] and [`gone`]), so it is checked against every leader, on the
/// side it leaves toward.
///
/// The clearance needs no pose predicted, so it holds however long the pass
/// takes and wherever the lanes bend. It used to take the follower's predicted
/// pose as its front reached the other's rear, and see how far the other's rear
/// corners were beside it driving straight on from there: where the lane bent
/// toward the other after that point, the follower turned into it, and in a
/// busy grid a car passing one stopped on the tighter of two turns into a
/// road's two lanes ran into its side.
#[expect(
    clippy::too_many_arguments,
    reason = "each is a separate input; a struct bundling them would serve this function alone"
)]
pub(super) fn check(
    state: &SimState,
    vehicle: &Vehicle,
    along: Along,
    now: (DVec2, DVec2),
    k: usize,
    lane: LaneId,
    at: f64,
    o: &Occupant,
    mine: Lateral,
) -> Option<PassCheck> {
    let (side, by_table) = match (passing_side(mine, o.lateral), mine) {
        (Some(side), _) => (side, true),
        (None, Lateral::Diverging { side, .. }) => (side, false),
        _ => return None,
    };
    // Settled beside its path, it is converging on every lane it searches, so
    // it never gets here, and has no course of its own to be driven along.
    debug_assert!(
        !matches!(along, Along::Into(_)),
        "a pass weighing up a change"
    );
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
            let (pos, tangent, _) = along.reach(network, vehicle, k, lane, at, rearmost, o.s());
            (pos, tangent)
        }
        false => now,
    };
    let gone = gone(geometry, body(&vehicle.spec, pos, tangent), o.hint, mine);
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
        (Lateral::InLane, Lateral::Diverging { side, .. }) => Some(side.opposite()),
        (Lateral::Diverging { side, .. }, Lateral::InLane) => Some(side),
        (Lateral::Diverging { side: a, .. }, Lateral::Diverging { side: b, .. }) if a != b => {
            Some(a)
        }
        _ => None,
    }
}

/// The corners of a body of `spec`'s size with its rear axle at `pos`, heading
/// along `tangent`: rear left, rear right, front right, front left.
pub(crate) fn body(spec: &VehicleSpec, pos: DVec2, tangent: DVec2) -> [DVec2; 4] {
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
/// Classification has bounded how far a diverging vehicle comes back toward the
/// lane, `back`, while its record is short of `until`, and from there on it is
/// outside the lane (see [`Lateral::Diverging`]), so it is never nearer than
/// its body now, `back` nearer, or than the lane's edge. One in the lane is
/// confined to it, its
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
        Lateral::Diverging { side, back, until } => {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let [rear_left, rear_right, ..] =
                geometry.each_body_point(vehicle.corners(), o.hint, |p| {
                    (lo, hi) = (lo.min(p.t), hi.max(p.t));
                });
            let back = match rear_left.s.min(rear_right.s) > until {
                true => 0.0,
                false => back,
            };
            let (edge, _) = geometry.half_width_range(from, to, side);
            match side {
                Side::Left => ((lo - back).min(edge), hi),
                Side::Right => (lo, (hi + back).max(-edge)),
            }
        }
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
/// clearance it passes with, `MIN_PASSING_CLEARANCE`, 0.3 m, and how far its
/// body can stray from the lane's centreline there. Nothing more on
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
    /// Where it will be, as its rear axle's position and heading, when its nose
    /// reaches `point`, another vehicle's rearmost corner, `at` along the lanes
    /// searched, at `s` on `lane`, the `k`th of them; and how far its front
    /// axle has to go to get there, along its course (see [`Course`]), to its
    /// front overhang short of the corner.
    ///
    /// Along its own path, `at` is where the corner is. Leaving the lanes
    /// searched, distances there differ from its own, so `point` is projected
    /// onto its own `k`th lane instead. Settled beside its path, it never
    /// passes anything (see [`check`]), so is never driven anywhere.
    ///
    /// Its rear axle trails along its course from its trail (see
    /// [`Trail`](crate::motion::Trail)), so it is where it will be with its
    /// front axle there, if its path goes on as it knows it. If its front
    /// axle is already there, it is where it is now.
    #[expect(
        clippy::too_many_arguments,
        reason = "each is a separate input; a struct bundling them would serve this function alone"
    )]
    pub(crate) fn reach(
        self,
        network: &SimNetwork,
        vehicle: &Vehicle,
        k: usize,
        lane: LaneId,
        at: f64,
        point: DVec2,
        s: f64,
    ) -> (DVec2, DVec2, f64) {
        let overhang = vehicle.spec.length - vehicle.spec.front_axle;
        let at = match (self, vehicle.path.get(k)) {
            (Along::Leaving(..), Some(&own)) => {
                let (own_lane, searched) = (network.lane(own), network.lane(lane));
                let before = network.start_of(&vehicle.path, k);
                // Adjacent lanes start and end together, so the same fraction is a good hint.
                let hint = own_lane.geometry().lane_pos(
                    s / searched.geometry().length() * own_lane.geometry().length(),
                    0.0,
                );
                before + own_lane.geometry().world_to_lane_near(point, hint).s
            }
            _ => at,
        };
        let ahead = (at - overhang - vehicle.front_s).max(0.0);
        let mut hint = vehicle.front_hint;
        let (_, pose) =
            Course::of(vehicle).pose(network, vehicle.trail, vehicle.front_s + ahead, &mut hint);
        (pose.rear, pose.dir, ahead)
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::motion::lateral::{LaneChange, Quintic};
    use crate::network::lane_id;
    use crate::network::{Lane, SegHint};
    use crate::vehicle::{Placement, VehicleSpec};

    #[test]
    fn only_pairs_that_move_apart_sideways_are_checked() {
        use Lateral::InLane;
        const CONVERGING: Lateral = Lateral::Converging;
        #[expect(
            non_snake_case,
            reason = "named as the variant it builds, to read as one"
        )]
        let Diverging = |side| Lateral::Diverging { side, back: 0.0, until: 0.0 };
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

    #[test]
    fn a_body_driving_a_lane_strays_no_further_than_its_bend_allows() {
        // Kinks between long segments, and bends sampled finely and coarsely:
        // driving each, a car's corners never stray further beyond half its
        // width from the centreline than the lane's sharpest bend allows. By
        // measurement alone, since its front axle follows the polyline's
        // kinks, which no curvature bounds (see `LaneGeometry::derive_curvature`).
        let kink = |degrees: f64| {
            let a = degrees.to_radians();
            vec![
                DVec2::new(-30.0, 0.0),
                DVec2::ZERO,
                50.0 * DVec2::from_angle(a),
            ]
        };
        let bend = |radius: f64, sagitta: f64| {
            let chord = (8.0 * radius * sagitta).sqrt();
            let n = (radius * std::f64::consts::FRAC_PI_2 / chord).ceil() as usize;
            let mut points = vec![DVec2::new(-30.0, 0.0)];
            points.extend((0..=n).map(|i| {
                let a = std::f64::consts::FRAC_PI_2 * i as f64 / n as f64;
                radius * DVec2::new(a.sin(), 1.0 - a.cos())
            }));
            points.push(DVec2::new(radius, radius + 30.0));
            points
        };
        let mut lanes = vec![];
        for degrees in [2.0, 5.0, 10.0, 20.0] {
            lanes.push((format!("a kink of {degrees}°"), kink(degrees)));
        }
        for radius in [8.0, 22.0, 100.0] {
            for sagitta in [0.01, 0.1] {
                lanes.push((
                    format!("a bend of {radius} m, {sagitta} m sagitta"),
                    bend(radius, sagitta),
                ));
            }
        }
        for (name, points) in lanes {
            let lane = Lane::new(&points, 3.5, 14.0, crate::simulation::test::alone()).unwrap();
            let mut network = SimNetwork::new();
            network.add_lanes(vec![lane].into_iter());
            let geometry = network.lane(lane_id(0)).geometry();
            let mut vehicle = car_at(&network, 0, 5.0);
            let allowed = stray(
                &vehicle.spec,
                geometry.peak_curvature(0.0, geometry.length()),
            );
            let mut worst: f64 = 0.0;
            while vehicle.front_s < geometry.length() - 1.0 {
                crate::motion::drive(&network, &mut vehicle, 1.0 / 30.0);
                for corner in vehicle.corners() {
                    let t = geometry.world_to_lane(corner).t;
                    worst = worst.max(t.abs() - 0.5 * vehicle.spec.width);
                }
            }
            assert!(
                worst <= allowed,
                "{name}: strays {worst} m, allowed {allowed} m"
            );
        }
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
                lane: lane_id(lane),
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
        // that is 1.75 m left.
        let lane = Lane::new(
            &[DVec2::ZERO, DVec2::new(100.0, 0.0)],
            3.5,
            14.0,
            crate::simulation::test::alone(),
        )
        .unwrap();
        let mut network = SimNetwork::new();
        network.add_lanes(vec![lane].into_iter());
        let mut vehicle = car_at(&network, 0, 0.0);
        let change = LaneChange::laid(&network, &vehicle.path, Quintic::new(0.0, 3.5, 0.0, 0.0));
        vehicle.lane_change = Some(Box::new(change.clone()));
        let wheelbase = vehicle.spec.wheelbase();
        let half = 0.5 * change.length();
        let mut hint = SegHint::default();
        let front = Course::of(&vehicle).point(&network, half, &mut hint);
        assert!(
            (front - DVec2::new(half, 1.75)).length() < 1e-9,
            "at {front}"
        );
        // Not changing, its rear axle trails straight along the centerline.
        vehicle.lane_change = None;
        let (_, pose) =
            Course::of(&vehicle).pose(&network, vehicle.trail, 7.5 + wheelbase, &mut hint);
        assert!((pose.rear - DVec2::new(7.5, 0.0)).length() < 1e-9);
        assert!((pose.dir - DVec2::X).length() < 1e-9);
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
        let mut network = SimNetwork::new();
        network.add_lanes(vec![arc(150.0), arc(153.5)].into_iter());
        network.set_adjacent(lane_id(0), lane_id(1), true, true);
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
        let lane = network.lane(lane_id(1));
        // A rear corner 60 m along, off the centerline.
        let corner = lane.geometry().lane_to_world(lane.geometry().lane_pos(60.0, -0.9));
        let (pos, tangent, _) =
            Along::Path(0).reach(&network, &vehicle, 0, lane_id(1), 60.0, corner, 60.0);
        let nose = nose_along(&network, lane_id(1), pos, tangent, NOSE, 60.0);
        assert!((nose - 60.0).abs() < 0.02, "nose at {nose}");
    }

    #[test]
    fn on_the_old_side_the_other_rear_is_projected_onto_its_own_lane() {
        // Leaving lane 0 for lane 1: lane 0 is shorter round the bend, so its
        // distances aren't lane 1's, and where it is along lane 0 is ignored.
        let network = bend();
        let vehicle = car_at(&network, 1, 10.0);
        let beside = network.lane(lane_id(0));
        let corner = beside.geometry().lane_to_world(beside.geometry().lane_pos(58.0, -1.2));
        let along = Along::Leaving(Side::Left, 0);
        let (pos, tangent, _) = along.reach(&network, &vehicle, 0, lane_id(0), 999.0, corner, 58.0);
        let own = network.lane(lane_id(1));
        let target =
            own.geometry().world_to_lane_near(corner, own.geometry().lane_pos(58.0, 0.0)).s;
        let nose = nose_along(&network, lane_id(1), pos, tangent, NOSE, target);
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
        let quintic = Quintic::new(10.0, 3.5, 0.0, 0.0);
        vehicle.lane_change = Some(Box::new(LaneChange::laid(&network, &vehicle.path, quintic)));
        let lane = network.lane(lane_id(1));
        let corner = lane.geometry().lane_to_world(lane.geometry().lane_pos(25.0, 0.0));
        let (pos, tangent, _) =
            Along::Path(0).reach(&network, &vehicle, 0, lane_id(1), 25.0, corner, 25.0);
        let nose = nose_along(&network, lane_id(1), pos, tangent, NOSE, 25.0);
        assert!(nose <= 25.0 + 1e-9 && nose > 25.0 - 0.3, "nose at {nose}");
    }

    #[test]
    fn already_alongside_it_is_checked_where_it_is_now() {
        let network = bend();
        let vehicle = car_at(&network, 1, 10.0);
        let lane = network.lane(lane_id(1));
        // The other rear is behind its nose already, or level with it.
        for s in [11.0, 13.0, 10.0 + NOSE] {
            let corner = lane.geometry().lane_to_world(lane.geometry().lane_pos(s, 0.0));
            let reached = Along::Path(0).reach(&network, &vehicle, 0, lane_id(1), s, corner, s);
            assert_eq!(reached, (vehicle.pos, vehicle.dir, 0.0), "rear at {s}");
        }
    }
}
