//! A vehicle's course across its lanes: the quintic its front axle follows
//! across a lane change, how sharp one may be, and how far one reaches. Part of
//! the core: outside a lane change, vehicles follow their lanes' centrelines.

use glam::DVec2;

use crate::network::geometry::LanePos;
use crate::network::geometry::SAME_POINT;
use crate::network::{LaneId, SegHint, Side, SimNetwork};
use crate::vehicle::Vehicle;

/// The tightest bend a lane change is planned with, as a radius, in meters, at
/// `CHANGE_SPEED` and above: so the shortest change across a 3.5 m lane is
/// about 12 m. Nothing else limits how sharply a vehicle turns: its front axle
/// follows its course, however tight.
pub const CHANGE_RADIUS: f64 = 7.0;
/// The tightest bend a lane change is planned with from rest, as a radius, in
/// meters: about a car's at full lock, as drivers steer hard at walking pace,
/// so the shortest change across a 3.5 m lane is about 9 m, and a car stopped
/// a few metres behind another can still pull out around it.
pub(crate) const REST_CHANGE_RADIUS: f64 = 4.0;
/// The speed by which a lane change's tightest bend has eased from
/// [`REST_CHANGE_RADIUS`] to [`CHANGE_RADIUS`], in m/s.
const CHANGE_SPEED: f64 = 2.5;

/// How long a lane change takes, in seconds. Peak lateral acceleration is about
/// `5.8 · offset / T²`: about 1.3 m/s² across a 3.5 m lane.
const LANE_CHANGE_TIME: f64 = 4.0;

/// How a lane change is planned. The front axle's offset from the new lane's
/// centerline follows a quintic in `u = s − s0`, from the old path's offset and
/// slope at the start to zero offset and slope at `u = length`, with no
/// curvature of its own at either end, so steering eases in and out rather than
/// starting with a jolt, as path planners for automated vehicles do. It starts
/// where the front axle is, so its course doesn't jump. A change in progress
/// follows a polyline laid out from it (see [`LaneChange`]).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Quintic {
    /// Where the change starts, as `s` along the vehicle's current lane.
    pub s0: f64,
    /// Distance over which the offset returns to zero, in meters.
    pub length: f64,
    /// Lateral offset at the start, in meters, positive to the left.
    pub offset: f64,
    /// Rate of change of the offset at the start, dt/ds.
    pub slope: f64,
}

impl Quintic {
    /// A change starting at `s0`, `offset` from the new lane's centerline with
    /// `slope`, by a vehicle at `speed`.
    pub(crate) fn new(s0: f64, offset: f64, slope: f64, speed: f64) -> Self {
        Self { s0, length: change_length(speed, offset), offset, slope }
    }

    /// As [`Quintic::new`], over `length`, fitted to the room there is (see
    /// [`fitted_change`]).
    pub(crate) fn over(s0: f64, offset: f64, slope: f64, length: f64) -> Self {
        Self { s0, length, offset, slope }
    }

    /// The offset at `s`. With `x = (s − s0) / length`, clamped to [0, 1]:
    /// `offset · (1 − 10x³ + 15x⁴ − 6x⁵) + length · slope · (x − 6x³ + 8x⁴ − 3x⁵)`,
    /// the quintic Hermite basis for a start's value and slope.
    pub(crate) fn offset_at(&self, s: f64) -> f64 {
        let x = ((s - self.s0) / self.length).clamp(0.0, 1.0);
        let (x3, x4, x5) = (x * x * x, x * x * x * x, x * x * x * x * x);
        self.offset * (1.0 - 10.0 * x3 + 15.0 * x4 - 6.0 * x5)
            + self.length * self.slope * (x - 6.0 * x3 + 8.0 * x4 - 3.0 * x5)
    }

    /// The offset's rate of change, dt/ds, at `s`: the derivative of
    /// [`Quintic::offset_at`], zero outside the change.
    #[cfg(test)]
    pub(crate) fn slope_at(&self, s: f64) -> f64 {
        let x = (s - self.s0) / self.length;
        if !(0.0..1.0).contains(&x) {
            return 0.0;
        }
        let (x2, x3, x4) = (x * x, x * x * x, x * x * x * x);
        self.offset * (-30.0 * x2 + 60.0 * x3 - 30.0 * x4) / self.length
            + self.slope * (1.0 - 18.0 * x2 + 32.0 * x3 - 15.0 * x4)
    }

    /// Where the change is complete, as `s` along the vehicle's current lane.
    pub(crate) fn end(&self) -> f64 {
        self.s0 + self.length
    }

    /// The most its offset bends, `|t''|`: at most about `(5.8·|offset| +
    /// 3.9·|length·slope|) / length²`, rounded up.
    fn bend(&self) -> f64 {
        (6.0 * self.offset.abs() + 4.0 * (self.length * self.slope).abs())
            / (self.length * self.length)
    }
}

/// A lane change in progress: the polyline its front axle follows, laid out
/// once as it starts, from where the front axle is onto the new lane's
/// centreline where the change ends. Its vertices are at stations evenly
/// spaced along the lane, each on the quintic it was planned as (see
/// `Quintic`), as few as keep each chord within [`SAME_POINT`] of the
/// quintic's offset from lanes however they bend between: the lanes' own
/// vertices play no part, so its course is its chords alone until it ends.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct LaneChange {
    /// Where the change started, as `s` along the vehicle's current lane.
    pub s0: f64,
    /// How far apart along the lane its vertices are, in meters.
    pub spacing: f64,
    /// The side of the new lane it started from, where its old lane is.
    pub from: Side,
    /// Its vertices, from where the front axle was as it started to where it
    /// ends, on the new lane's centreline.
    points: Box<[DVec2]>,
}

impl LaneChange {
    /// `quintic` laid out along `path`, from `front`, where the front axle is,
    /// started `from` that side of the new lane. Straight lines `h` apart along a lane stray at most `h²·|x''| / 8` from
    /// a curve `x(s)`; offset `t` from a lane bending by `κ`, `x = c + t·n`, so
    /// `|x''| ≤ κ + |t''| + 2|t'|·κ + |t|·κ²`, the lane's curvature changing
    /// only at its rounded corners.
    pub(crate) fn lay(
        network: &SimNetwork,
        path: &[LaneId],
        front: DVec2,
        quintic: Quintic,
        from: Side,
    ) -> Self {
        let Quintic { s0, length, offset, .. } = quintic;
        let mut lanes = 0.0_f64;
        let mut base = 0.0;
        for &lane in path {
            let geometry = network.lane(lane).geometry();
            if base < quintic.end() && base + geometry.length() > s0 {
                lanes = lanes.max(geometry.peak_curvature(s0 - base, quintic.end() - base));
            }
            base += geometry.length();
        }
        let most = offset.abs() + (length * quintic.slope).abs();
        let steepest = 2.0 * offset.abs() / length + quintic.slope.abs();
        let bend = quintic.bend() + lanes * (1.0 + 2.0 * steepest + most * lanes);
        let step = (8.0 * SAME_POINT / bend).sqrt();
        let n = (length / step).ceil().max(1.0) as u32;
        let spacing = length / f64::from(n);
        let mut hint = SegHint::default();
        let points = (0..=n)
            .map(|i| {
                let s = s0 + spacing * f64::from(i);
                match i {
                    0 => front,
                    // On the new lane's centreline, however its end rounds.
                    i if i == n => network.point_along(path, s, |_| 0.0, &mut hint),
                    _ => network.point_along(path, s, |s| quintic.offset_at(s), &mut hint),
                }
            })
            .collect();
        Self { s0, spacing, from, points }
    }

    /// `quintic` laid out along `path` from where it starts, for tests: from
    /// the side its offset is on.
    #[cfg(test)]
    pub(crate) fn laid(network: &SimNetwork, path: &[LaneId], quintic: Quintic) -> Self {
        let offset = |s: f64| quintic.offset_at(s);
        let front = network.point_along(path, quintic.s0, offset, &mut SegHint::default());
        let from = if quintic.offset > 0.0 {
            Side::Left
        } else {
            Side::Right
        };
        Self::lay(network, path, front, quintic, from)
    }

    /// How far along the lane it runs, in meters.
    pub fn length(&self) -> f64 {
        self.spacing * f64::from(self.chords())
    }

    /// Where the change is complete, as `s` along the vehicle's current lane:
    /// its last vertex's station.
    pub fn end(&self) -> f64 {
        self.station(self.chords())
    }

    /// How many chords it is laid out as.
    pub(crate) fn chords(&self) -> u32 {
        self.points.len() as u32 - 1
    }

    /// Where along the lane its `i`th vertex is.
    pub(crate) fn station(&self, i: u32) -> f64 {
        self.s0 + self.spacing * f64::from(i)
    }

    /// Its `i`th vertex.
    pub(crate) fn point(&self, i: u32) -> DVec2 {
        self.points[i as usize]
    }

    /// Its vertices, from where the front axle was as it started to where it
    /// ends.
    pub fn points(&self) -> &[DVec2] {
        &self.points
    }

    /// Its point `s` along the lane, if it hasn't ended by then.
    pub fn point_at(&self, s: f64) -> Option<DVec2> {
        (s < self.end()).then(|| {
            let i = self.chord_at(s);
            let (a, b) = (self.station(i), self.station(i + 1));
            let (p, q) = (self.point(i), self.point(i + 1));
            p + (q - p) * ((s - a).max(0.0) / (b - a))
        })
    }

    /// Which chord `s` is on, by its index: the first before it starts, the
    /// last after it ends.
    pub(crate) fn chord_at(&self, s: f64) -> u32 {
        let n = self.chords();
        let mut i = ((s - self.s0) / self.spacing).floor().clamp(0.0, f64::from(n - 1)) as u32;
        // As `station` places them, whatever the rounding.
        while i > 0 && self.station(i) > s {
            i -= 1;
        }
        while i + 1 < n && self.station(i + 1) <= s {
            i += 1;
        }
        i
    }
}

/// How far a lane change across `offset`, started at `speed`, runs, in meters:
/// [`LANE_CHANGE_TIME`] at its speed, or, slower, the shortest it may be (see
/// [`min_change_length`]).
pub(crate) fn change_length(speed: f64, offset: f64) -> f64 {
    (speed * LANE_CHANGE_TIME).max(min_change_length(offset, speed))
}

/// The shortest lane change across `offset`, started at `speed`, in meters: the
/// quintic's sharpest curvature, about `5.8 · offset / length²` a fifth of the
/// way from each end, rounded up to 6, bending no tighter than the radius
/// eased from [`REST_CHANGE_RADIUS`] at rest to [`CHANGE_RADIUS`] by
/// [`CHANGE_SPEED`]. From about 9 m to about 12 m across a 3.5 m lane. The
/// slope a change starts with, usually small, is left out.
pub(crate) fn min_change_length(offset: f64, speed: f64) -> f64 {
    let ease = (speed / CHANGE_SPEED).clamp(0.0, 1.0);
    let radius = REST_CHANGE_RADIUS + ease * (CHANGE_RADIUS - REST_CHANGE_RADIUS);
    (6.0 * offset.abs() * radius).sqrt()
}

/// How far a vehicle's rear axle must go to be halfway through a lane change
/// started now: the change starts at its front axle, a wheelbase ahead, and
/// runs its length.
pub(crate) fn halfway(network: &SimNetwork, vehicle: &Vehicle) -> f64 {
    let width = lane_width(network, vehicle);
    vehicle.spec.wheelbase() + 0.5 * change_length(vehicle.speed, width)
}

/// As [`halfway`], for a change started from rest: as sharp as it can steer.
/// The room a vehicle that wants to change lanes keeps so it isn't boxed in:
/// at speed, its leader's stopping distance covers it.
pub(crate) fn halfway_from_rest(network: &SimNetwork, vehicle: &Vehicle) -> f64 {
    let width = lane_width(network, vehicle);
    vehicle.spec.wheelbase() + 0.5 * min_change_length(width, 0.0)
}

/// How far ahead of its front a vehicle at rest needs to be from where the
/// lanes beside run out to change out of its lane, its whole body in the new
/// lane before then: the room it keeps before a dead end (see
/// [`crate::network::Lane::exits`]).
pub(crate) fn whole_from_rest(network: &SimNetwork, vehicle: &Vehicle) -> f64 {
    // A change from rest reaches `wheelbase + length + change` beyond its rear
    // axle, which is `length − rear_axle` behind its front.
    vehicle.spec.front_axle + min_change_length(lane_width(network, vehicle), 0.0)
}

/// How far beyond its rear axle a lane change a vehicle started now reaches
/// before its whole body is in the new lane: the change starts at its front
/// axle, a wheelbase ahead, and the body trails the axle.
pub(crate) fn change_reach(network: &SimNetwork, vehicle: &Vehicle) -> f64 {
    vehicle.spec.wheelbase()
        + change_length(vehicle.speed, lane_width(network, vehicle))
        + vehicle.spec.length
}

/// The width of the lane a vehicle follows, where it is: about how far across
/// a change into the lane beside it goes.
pub(crate) fn lane_width(network: &SimNetwork, vehicle: &Vehicle) -> f64 {
    let geometry = network.lane(vehicle.path[0]).geometry();
    geometry.half_width(vehicle.lane_pos, Side::Left)
        + geometry.half_width(vehicle.lane_pos, Side::Right)
}

/// How a vehicle not already changing lanes would change into `target`, a lane
/// beside the one it is on: its rear axle's position on `target`, and the
/// quintic its course would be laid out from onto `target`'s centerline, as
/// [`crate::Simulation::change_lane`] carries it out.
///
/// The quintic starts where the front axle is on the vehicle's current path,
/// with that path's offset and slope relative to `target`, so the target point
/// carries on smoothly instead of jumping.
pub(crate) fn plan_change(
    network: &SimNetwork,
    vehicle: &Vehicle,
    target: LaneId,
    length: Option<f64>,
) -> (LanePos, Quintic) {
    let current = network.lane(vehicle.path[0]);
    let lane = network.lane(target);
    // Adjacent lanes start and end together, so the same fraction is a good hint.
    let hint = lane.geometry().lane_pos(
        vehicle.lane_pos.s / current.geometry().length() * lane.geometry().length(),
        0.0,
    );
    let lane_pos = lane.geometry().world_to_lane_near(vehicle.pos, hint);
    // From the front axle, where it is on its path, and the way its course runs
    // on from there, so the front axle's course doesn't kink.
    let aim = network.point_along(
        &vehicle.path,
        vehicle.front_s,
        |_| 0.0,
        &mut SegHint::default(),
    );
    let heading = network.direction_along(&vehicle.path, vehicle.front_s);
    let (lane_pos, quintic) =
        plan_change_onto(network, target, lane_pos, aim, heading, vehicle.speed);
    // Over the length fitted to the room it has, if that is given.
    let quintic = match length {
        Some(length) => Quintic::over(quintic.s0, quintic.offset, quintic.slope, length),
        None => quintic,
    };
    (lane_pos, quintic)
}

/// As [`plan_change`], for a vehicle whose rear axle is at `lane_pos` on
/// `target` and whose front axle's course is at `aim`, heading `heading`, at
/// `speed`, wherever that course was: a vehicle whose lane an edit removed
/// glides onto its new one so.
pub(crate) fn plan_change_onto(
    network: &SimNetwork,
    target: LaneId,
    lane_pos: LanePos,
    aim: DVec2,
    heading: DVec2,
    speed: f64,
) -> (LanePos, Quintic) {
    let geometry = network.lane(target).geometry();
    // Where on the new lane, and how far across it, the front axle is, in the
    // segment its course there will be placed by, and how its offset must
    // change for that course to head where the front axle heads.
    let start = geometry.world_to_lane_near(aim, lane_pos);
    let start = geometry.lane_pos(start.s, start.t);
    let slope = geometry.slope_toward(start, heading);
    (lane_pos, Quintic::new(start.s, start.t, slope, speed))
}

/// How far beyond a vehicle's rear axle the lanes beside its path on `side`
/// run before they run out, in meters, or `enough` or more once they run that
/// far, as it looks no further: a change to `side` must be over by there, its
/// whole body in the new lane. They run out where there is no neighbor, and
/// where the neighbor stops running beside it, as at a skewed stop line.
///
/// Through a junction they run on where the network gives its lanes
/// neighbors, unless a barrier is ahead of the vehicle before it, on its own
/// lanes or those beside: a change forgets the barriers a vehicle had
/// committed to, as those ahead are then others, so one that ran on past a
/// stop line or a light would have it decide again with no room to stop.
/// Then they run out where the junction starts, and inside one, at the
/// first barrier. And only along `after`, the way it would take from the
/// lane beside it (see [`crate::motion::path::way_beside`]): where that
/// turns off through the junction, the lanes beside its path now are none
/// the change could be finished on. Whether the junction takes a change that runs into it is
/// its own to say (see `junction::accept_change`). SUMO allows no lane
/// changes on a junction's internal lanes.
pub(crate) fn room_beside(
    network: &SimNetwork,
    vehicle: &Vehicle,
    side: Side,
    enough: f64,
    after: &[LaneId],
) -> f64 {
    let mut room = -vehicle.lane_pos.s;
    let in_junction = |lane: LaneId| network.lane(lane).junction().is_some();
    // Whether a barrier is ahead of it on a lane so far, its own or beside.
    let mut barred = false;
    for (k, &lane) in vehicle.path.iter().enumerate() {
        if room >= enough {
            return room;
        }
        let Some(beside) = network.lane(lane).adj(side) else {
            return room.max(0.0);
        };
        // Beside it only from part way along: not yet, on the lane it is on, or
        // not where the change would run onto it, on one after.
        let starts_late = match k {
            0 => vehicle.lane_pos.s < beside.from,
            _ => beside.from > SAME_POINT,
        };
        if starts_late {
            return if k == 0 { 0.0 } else { room };
        }
        let length = network.lane(lane).geometry().length();
        // The first barrier ahead of it on this lane or the one beside, as
        // far along this one: lanes side by side run level.
        let level = network.lane(beside.lane).geometry().length() / length;
        let from = if k == 0 {
            vehicle.lane_pos.s
        } else {
            f64::NEG_INFINITY
        };
        let ahead = |lane: LaneId, scale: f64| {
            let barriers = network.lane(lane).barriers().iter().map(move |b| b.s / scale);
            barriers.filter(|&s| s > from).fold(f64::INFINITY, f64::min)
        };
        let barrier = ahead(lane, 1.0).min(ahead(beside.lane, level));
        if in_junction(lane) || in_junction(beside.lane) {
            // Into a junction only along the way it would then take, with
            // no barrier before it, and in it as far as the first.
            if barred || after.get(k) != Some(&beside.lane) {
                return room.max(0.0);
            }
            if barrier < beside.until {
                return (room + barrier).max(0.0);
            }
        }
        barred |= barrier.is_finite();
        room += beside.until;
        if beside.until < length - SAME_POINT {
            return room;
        }
        room += length - beside.until;
    }
    room
}

/// How long a change to `side` that a vehicle started now would be, fitted
/// to the room the lanes beside its path leave it: its unhurried one where
/// that fits (see [`change_length`]), or as long as fits, down to the
/// shortest it may be at its speed, which takes it `hurried` seconds at
/// least, or is the shortest it can steer ([`min_change_length`]). `None`
/// where not even that fits: it is going too fast for the room left, or
/// there is none.
pub(crate) fn fitted_change(
    network: &SimNetwork,
    vehicle: &Vehicle,
    side: Side,
    hurried: f64,
    after: &[LaneId],
) -> Option<f64> {
    let width = lane_width(network, vehicle);
    let body = vehicle.spec.wheelbase() + vehicle.spec.length;
    let unhurried = change_length(vehicle.speed, width);
    let least = min_change_length(width, vehicle.speed)
        .max(vehicle.speed * hurried)
        .min(unhurried);
    let fits = room_beside(network, vehicle, side, body + unhurried, after) - body;
    (fits >= least).then(|| fits.min(unhurried))
}

/// The room beyond its rear axle a vehicle needs for a lane change into a
/// lane where traffic goes at `speed`, which it has to match to make it: the
/// shortest it may be at that speed (see [`fitted_change`]), and its body.
pub(crate) fn hurried_reach(
    network: &SimNetwork,
    vehicle: &Vehicle,
    speed: f64,
    hurried: f64,
) -> f64 {
    let width = lane_width(network, vehicle);
    vehicle.spec.wheelbase()
        + min_change_length(width, speed).max(speed * hurried)
        + vehicle.spec.length
}

/// As [`hurried_reach`], from rest: the least room any change takes.
pub(crate) fn reach_from_rest(network: &SimNetwork, vehicle: &Vehicle) -> f64 {
    hurried_reach(network, vehicle, 0.0, 0.0)
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::network::lane_id;

    #[test]
    fn slope_is_the_derivative_of_the_offset() {
        let change = Quintic::new(10.0, 3.5, 0.05, 14.0);
        let h = 1e-6;
        for k in 0..=20 {
            let s = 5.0 + 3.0 * k as f64;
            let diff = (change.offset_at(s + h) - change.offset_at(s - h)) / (2.0 * h);
            assert!(
                (change.slope_at(s) - diff).abs() < 1e-6,
                "at {s}: {} vs {diff}",
                change.slope_at(s)
            );
        }
    }

    #[test]
    fn its_chords_keep_within_a_hair_of_its_quintic_round_bends_and_end_on_its_lane() {
        // Laid out round an S-bend, from changes of every kind: each chord is
        // within `SAME_POINT` of the quintic offset from the lanes, sampled
        // finely, but where it cuts a corner of theirs, by as much as they cut
        // the curve they are sampled from; and it ends on the new lane's
        // centreline.
        const LANE_SAGITTA: f64 = 0.01;
        use crate::simulation::test::s_bend;
        let sim = s_bend();
        let network = sim.network();
        let path = [lane_id(1), lane_id(3)];
        for (offset, slope, speed) in [
            (3.5, 0.0, 25.0),
            (-3.5, 0.1, 3.0),
            (3.2, -0.05, 0.0),
            (0.0, 0.0, 10.0),
        ] {
            let quintic = Quintic::new(77.05695314549143, offset, slope, speed);
            let curve = |s: f64| {
                network.point_along(&path, s, |s| quintic.offset_at(s), &mut SegHint::default())
            };
            let change = LaneChange::laid(network, &path, quintic);
            let n = change.chords();
            assert_eq!(change.point(0), curve(quintic.s0));
            assert_eq!(change.station(0), change.s0);
            assert!((change.end() - quintic.end()).abs() < 1e-12);
            let centreline =
                |s: f64| network.point_along(&path, s, |_| 0.0, &mut SegHint::default());
            assert_eq!(change.point(n), centreline(change.end()));
            for i in 0..n {
                let (a, b) = (change.station(i), change.station(i + 1));
                let (p, q) = (change.point(i), change.point(i + 1));
                for k in 1..100 {
                    let x = f64::from(k) / 100.0;
                    // How far the curve is from the chord, across it.
                    let c = curve(a + x * (b - a));
                    let along = ((c - p).dot(q - p) / (q - p).length_squared()).clamp(0.0, 1.0);
                    let off = c.distance(p + along * (q - p));
                    assert!(
                        off <= SAME_POINT + LANE_SAGITTA,
                        "{off} off on chord {i} of {n}, case {offset}, {slope}, {speed}"
                    );
                }
            }
        }
    }

    #[test]
    fn lane_change_offset_meets_its_ends() {
        let change = Quintic::new(10.0, 3.5, 0.05, 14.0);
        assert_eq!(change.length, 56.0);
        assert!((change.offset_at(10.0) - 3.5).abs() < 1e-12);
        assert!(change.offset_at(change.end()).abs() < 1e-12);
        assert_eq!(change.offset_at(change.end() + 5.0), 0.0);
        // Slopes by finite differences: the given slope at the start, flat at the end.
        let h = 1e-6;
        let start_slope = (change.offset_at(10.0 + h) - change.offset_at(10.0)) / h;
        let end_slope = (change.offset_at(change.end()) - change.offset_at(change.end() - h)) / h;
        assert!((start_slope - 0.05).abs() < 1e-5);
        assert!(end_slope.abs() < 1e-5);
    }

    #[test]
    fn slow_lane_changes_are_as_short_as_they_may_be() {
        // From rest, about 9 m; moving off, about 12 m.
        let moving = Quintic::new(0.0, 3.5, 0.0, 2.5);
        assert!((11.5..12.5).contains(&moving.length), "{}", moving.length);
        let change = Quintic::new(0.0, 3.5, 0.0, 0.0);
        assert_eq!(change.length, min_change_length(3.5, 0.0));
        assert!((8.5..9.5).contains(&change.length), "{}", change.length);
        // At its sharpest, the quintic bends nearly as tightly as it may, no
        // more; at its ends, not at all.
        let h = 1e-3;
        let second = |s: f64| {
            (change.offset_at(s + h) - 2.0 * change.offset_at(s) + change.offset_at(s - h))
                / (h * h)
        };
        let lock = 1.0 / REST_CHANGE_RADIUS;
        let sharpest = (1..100)
            .map(|i| second(change.length * i as f64 / 100.0).abs())
            .fold(0.0, f64::max);
        assert!(sharpest <= lock && sharpest > 0.95 * lock, "{sharpest}");
        assert!(second(2.0 * h).abs() < 1e-2, "{}", second(2.0 * h));
    }
}
