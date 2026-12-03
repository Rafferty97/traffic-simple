//! Moving one vehicle along its course: the front axle along its path, the
//! rear axle trailing it, the quintic across a lane change, and how far ahead
//! its path reaches.

pub(crate) mod extent;
pub mod kinematics;
pub mod lateral;
pub(crate) mod path;

use glam::DVec2;

use crate::motion::lateral::LaneChange;
use crate::network::{LaneId, SegHint, SimNetwork};
use crate::vehicle::Vehicle;

/// How far apart, in meters along its course, are the points of a vehicle's
/// front axle at which its rear axle is pulled after it (see [`Trail`]): its
/// rear axle keeps within about a millimetre of the exact tractrix round a
/// bend of radius 6 m, and closer on gentler ones.
pub(crate) const TRAIL_GRID: f64 = 0.5;

/// Where a vehicle's rear axle was when its front axle was last at a point of
/// its grid: every [`TRAIL_GRID`] along its course, wherever its steps fall.
/// Its rear axle is pulled after its front from one point of the grid to the
/// next, and to where its front is now from the last, so how it trails
/// depends on its course alone, not on its speed or the timestep, and a
/// prediction stepping the same grid has it where it will be.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Trail {
    /// How far along its path its front axle was, as `Vehicle::front_s`.
    pub s: f64,
    /// Its rear axle's position then.
    pub pos: DVec2,
    /// Its heading then, a unit vector.
    pub dir: DVec2,
}

/// A vehicle's axles and heading.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pose {
    /// The midpoint of its front axle.
    pub front: DVec2,
    /// The midpoint of its rear axle.
    pub rear: DVec2,
    /// Its heading, a unit vector from its rear axle toward its front.
    pub dir: DVec2,
}

/// The course a vehicle's front axle follows: along its path, with each
/// corner rounded, at its lane change's offset, if it is changing lanes.
#[derive(Clone, Copy)]
pub(crate) struct Course<'a> {
    path: &'a [LaneId],
    change: Option<LaneChange>,
    wheelbase: f64,
    on_rails: bool,
}

impl<'a> Course<'a> {
    /// The course `vehicle`'s front axle follows now.
    pub(crate) fn of(vehicle: &'a Vehicle) -> Self {
        Self {
            path: &vehicle.path,
            change: vehicle.lane_change,
            wheelbase: vehicle.spec.wheelbase(),
            on_rails: vehicle.spec.on_rails(),
        }
    }

    /// The point `s` along it, as `Vehicle::front_s` measures it, found from
    /// `hint` (see [`SegHint`]).
    pub(crate) fn point(&self, network: &SimNetwork, s: f64, hint: &mut SegHint) -> DVec2 {
        let change = self.change;
        let offset = |s: f64| change.map_or(0.0, |change| change.offset_at(s));
        network.smooth_point_along(self.path, s, offset, hint)
    }

    /// Its pose with its front axle at `s` along it, from its trail at a point of its grid at or before `s`; and
    /// its trail at the last point of its grid at or before `s`.
    ///
    /// The rear axle trails from the trail's point of the grid on to each
    /// next, then to `s`. On rails, the rear bogie is on the track a wheelbase
    /// behind instead, a rigid body between its bogies, as a single tram's is,
    /// and the trail is simply where it is now.
    pub(crate) fn pose(
        &self,
        network: &SimNetwork,
        mut trail: Trail,
        s: f64,
        hint: &mut SegHint,
    ) -> (Trail, Pose) {
        if self.on_rails {
            let front = self.point(network, s, hint);
            let rear = self.point(network, s - self.wheelbase, &mut SegHint::default());
            let dir = (front - rear).normalize_or(trail.dir);
            return (Trail { s, pos: rear, dir }, Pose { front, rear, dir });
        }
        // Each point of the grid as one more step from the last, as every
        // caller steps it, so all arrive at the same points.
        while trail.s + TRAIL_GRID <= s {
            let next = trail.s + TRAIL_GRID;
            let front = self.point(network, next, hint);
            (trail.pos, trail.dir) = kinematics::trail(trail.pos, trail.dir, front, self.wheelbase);
            trail.s = next;
        }
        let front = self.point(network, s, hint);
        let (rear, dir) = kinematics::trail(trail.pos, trail.dir, front, self.wheelbase);
        (trail, Pose { front, rear, dir })
    }
}

/// Moves `vehicle` on by `dt` seconds at its held acceleration: its speed, its
/// front axle along its course, a lane change's offset included, and its rear
/// axle trailing it (see [`Trail`]), which sets its pose and the curvature of
/// its path. Returns where its front axle now is. Where it is on its lanes is
/// the caller's to work out.
pub(crate) fn drive(network: &SimNetwork, vehicle: &mut Vehicle, dt: f64) -> DVec2 {
    // Trapezoidal distance is exact for constant acceleration, unless the
    // vehicle stopped during the step.
    let speed = (vehicle.speed + vehicle.accel * dt).max(0.0);
    let dist = 0.5 * (vehicle.speed + speed) * dt;
    vehicle.speed = speed;
    // The front axle moves along its path, the rear axle trailing it.
    // Changing lanes, its course runs across the lane as well as along
    // it, so it goes less far along for the same distance travelled:
    // by its slope there, exactly on a straight lane.
    vehicle.front_s += match vehicle.lane_change {
        Some(change) => {
            let slope = change.slope_at(vehicle.front_s);
            dist / (1.0 + slope * slope).sqrt()
        }
        None => dist,
    };
    let course = Course::of(vehicle);
    let mut hint = vehicle.front_hint;
    let (trail, pose) = course.pose(network, vehicle.trail, vehicle.front_s, &mut hint);
    // The curvature of its path, for the inspector: the turn, small, over
    // the distance moved.
    if dist > 0.0 {
        vehicle.curvature = vehicle.dir.perp_dot(pose.dir) / dist;
    }
    vehicle.front_hint = hint;
    vehicle.trail = trail;
    vehicle.pos = pose.rear;
    vehicle.dir = pose.dir;
    pose.front
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn on_its_grid_the_rear_axle_keeps_within_a_millimetre_and_a_half_of_the_tractrix() {
        // Straight on, a quarter turn of radius 6 m, the tightest a car's
        // course takes, and straight on again: its rear axle pulled after its
        // front every `TRAIL_GRID`, against every millimetre, all but exact.
        let radius = 6.0;
        let arc = radius * std::f64::consts::FRAC_PI_2;
        let course = |s: f64| match s {
            s if s < 10.0 => DVec2::new(s, 0.0),
            s if s < 10.0 + arc => {
                let a = (s - 10.0) / radius;
                DVec2::new(10.0 + radius * a.sin(), radius * (1.0 - a.cos()))
            }
            s => DVec2::new(10.0 + radius, radius + s - 10.0 - arc),
        };
        let wheelbase = 2.7;
        let drive = |step: f64, to: f64| {
            let (mut rear, mut dir, mut s) = (DVec2::new(-wheelbase, 0.0), DVec2::X, 0.0);
            while s + step <= to {
                s += step;
                (rear, dir) = kinematics::trail(rear, dir, course(s), wheelbase);
            }
            rear
        };
        let mut worst: f64 = 0.0;
        for i in 1..=60 {
            let to = i as f64 * TRAIL_GRID;
            worst = worst.max(drive(TRAIL_GRID, to).distance(drive(0.001, to)));
        }
        assert!(worst < 0.0015, "out by {worst}");
    }
}
