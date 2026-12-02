//! A hook turn's two lanes through, as in Melbourne, keeping turning traffic
//! out of tram tracks in the middle of the road (see `Intersection::hook`).
//!
//! The first leg, the connection's lane through, slides from its lane in
//! toward the near side into its bay: a quintic heading the way its lane in
//! runs at both ends, clear of the lane in's other connections by its end, so
//! car following keeps their vehicles apart where they fork. Its movement's
//! signal is at its start, as any connection's is.
//!
//! The second leg runs up the bay to where a waiting car's front axle stands,
//! its nose a driver's mean gap short of the bay's line; then, as the car
//! crawls forward steering to lock, turns tightly, an arc as tight as its
//! width allows without folding; then round the circle that lock steers,
//! `wheelbase / sin(lock)` in radius, until it comes onto its lane out's
//! centreline heading along it, and on to the lane out's start. The lock is
//! the least that comes onto the centreline, at most [`FULL_LOCK`]; where the
//! centreline is nearer than full lock reaches, the turn goes on past it and
//! unwinds back onto it. It is widened on the inside round the circle by as
//! far as a car's rear axle cuts inside it there. Its signal is the movement
//! it waits for, on the bay's line. Its dimensions are the car preset's and
//! the default driver's.
//!
//! A hook turn crosses no oncoming traffic, so gives way to none on its way
//! in, and nothing in the simulation treats it otherwise: its crossings and
//! its merge with the near-side road's traffic are the junction's, and a
//! turner waiting at its line goes first as that road's light turns green,
//! being nearer the conflict. Opposing turners slide into their bays together,
//! each across where the other will turn out, which the other's bay light
//! holds it short of (see `docs/DESIGN.md`, Conflicts, merging and junctions,
//! Held by a light). A bay holds as many turners clear of the traffic going
//! straight on as its length does.

use glam::DVec2;
use traffic_sim::{Driver, Side, VehicleSpec};

use super::{Bay, connections, meetings};
use crate::compile::{CompileError, LANE_TOLERANCE};
use crate::path::sample_bezier;
use crate::{Network, Path};

/// The most a car steers, its front wheels' angle from its body, in radians:
/// with the car preset's wheelbase, its front axle turns no tighter than about
/// 4.5 m, a kerb-to-kerb turning circle of about 11 m.
const FULL_LOCK: f64 = 37.0 * std::f64::consts::PI / 180.0;
/// How far a car crawls forward from rest as it steers to lock, in meters.
const CRAWL: f64 = 1.3;
/// The least least radius the course turns at as the car steers to lock, by
/// how much it is over the lane's half-width on the inside: a lane folds where
/// that half-width reaches the radius.
const STEER_MARGIN: f64 = 1.1;
/// The radius a turner that overshoots its lane out unwinds back onto it at,
/// in meters.
const UNWIND: f64 = 3.0;
/// The least lock tried, in radians: the course is no gentler than this.
const LEAST_LOCK: f64 = 3.0 * std::f64::consts::PI / 180.0;

/// The car the geometry is built for: the car preset, and the default
/// driver's gap to a line.
const CAR: VehicleSpec = VehicleSpec::PASSENGER_CAR;

fn wheelbase() -> f64 {
    CAR.front_axle - CAR.rear_axle
}

/// From a car's front axle to its nose.
fn front_overhang() -> f64 {
    CAR.length - CAR.front_axle
}

/// Where a hook turn's lane in ends, on its stop line, and the way the
/// approach runs there, straight on past the stop line.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Approach {
    pub start: DVec2,
    pub dir: DVec2,
    /// Toward the near side, square to `dir`.
    pub near: DVec2,
    pub half_widths: [f64; 2],
}

impl Approach {
    pub fn new(start: DVec2, dir: DVec2, half_widths: [f64; 2], drives_on: Side) -> Self {
        let near = match drives_on {
            Side::Left => dir.perp(),
            Side::Right => -dir.perp(),
        };
        Self { start, dir, near, half_widths }
    }

    /// The point `along` the approach from its stop line and `over` toward the
    /// near side.
    fn at(&self, along: f64, over: f64) -> DVec2 {
        self.start + along * self.dir + over * self.near
    }

    /// The bay's line, where a waiting car's nose stops short of: its middle.
    pub fn bay_line(&self, bay: &Bay) -> DVec2 {
        self.at(bay.to, bay.over)
    }
}

/// Intersection `x`'s hook turns, from its description: each one's approach,
/// its lane in where its centre crosses its stop line, and its bay. As the
/// compiled lanes have it, from the lane in's end, but for drawing, which
/// doesn't compile.
pub(crate) fn described(net: &Network, x: usize) -> Result<Vec<(Approach, Bay)>, CompileError> {
    let intersection = &net.intersections()[x];
    if intersection.hooks.is_empty() {
        return Ok(Vec::new());
    }
    let (connections, meetings) = (connections(net, x)?, meetings(net, x)?);
    let road_ends = crate::ends::road_ends(net)?;
    let mut out = Vec::new();
    for hooks in &intersection.hooks {
        for &c in &hooks.turns {
            let Some(&((road_id, lane), _)) = connections.get(c.0 as usize) else {
                return Err(super::no_connection(x, connections.len(), c));
            };
            let meeting = meetings.iter().find(|m| m.road == road_id).expect("one of its roads");
            let road = &net.roads()[road_id.index()];
            let length = road.path.length();
            let end = road_ends[road_id.index()][usize::from(meeting.at_end)].as_ref();
            let set_back = end.expect("it meets the intersection there").set_back;
            let stop = crate::ends::end_line(road, meeting.at_end, set_back);
            let line_s = if meeting.at_end {
                length - set_back
            } else {
                set_back
            };
            let described = road.lanes().nth(lane).expect("it has the lane").0;
            // Where its centre crosses the stop line, along the reference line.
            let s = (line_s + stop.along(described.at(line_s).offset)).clamp(0.0, length);
            let Some((point, dir)) = road.path.pose(s) else {
                continue;
            };
            let station = described.at(s);
            let inward = if meeting.at_end { dir } else { -dir };
            let start = point + station.offset * dir.perp();
            let approach =
                Approach::new(start, inward, [station.left, station.right], net.drives_on);
            out.push((approach, hooks.hook.bay));
        }
    }
    Ok(out)
}

/// A leg's centreline and its half-widths at each vertex, left then right as
/// it runs.
pub(crate) type Leg = (Vec<DVec2>, Vec<[f64; 2]>);

/// The first leg: from the stop line, a quintic sliding `over` toward the near
/// side by `from`, heading the way the approach runs at both ends, with no
/// curvature at either, as wide as the lane in.
pub(crate) fn first_leg(approach: &Approach, bay: &Bay) -> Leg {
    let (a, b) = (approach.start, approach.at(bay.from, bay.over));
    let step = 0.2 * bay.from * approach.dir;
    let control = vec![a, a + step, a + 2.0 * step, b - 2.0 * step, b - step, b];
    let (points, _) = sample_bezier(control, LANE_TOLERANCE);
    let widths = vec![approach.half_widths; points.len()];
    (points, widths)
}

/// Where the second leg's turn is going: its lane out's start and the way it
/// runs there, and its half-widths there.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Out {
    pub start: DVec2,
    pub dir: DVec2,
    pub half_widths: [f64; 2],
}

/// Why a hook turn's second leg can't be built.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum LegError {
    /// The bay is too short for a car to wait in: its line is too near its
    /// start.
    TooShort,
    /// The lane out turns away from the far side, or by no more than full
    /// lock, or back on itself.
    WrongWay,
    /// No turn from the bay reaches the lane out's centreline.
    Unreachable,
    /// The turn reaches the lane out's centreline only past its start.
    PastStart,
}

impl std::fmt::Display for LegError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(match self {
            LegError::TooShort => "its bay is too short for a car to wait in before its line",
            LegError::WrongWay => "its lane out doesn't turn far enough toward the far side",
            LegError::Unreachable => "no turn from its bay reaches its lane out",
            LegError::PastStart => "its turn reaches its lane out only past where the lane starts",
        })
    }
}

/// The second leg, and how far along it a waiting car's front axle stands:
/// from the bay's start, straight up the bay to where a car waiting with its
/// nose a driver's gap short of the bay's line has its front axle; then, as the
/// car crawls forward steering to lock, an arc turning by the lock, no tighter
/// than a lane its width folds on, with a margin; then round the circle that
/// lock steers, `wheelbase / sin(lock)` in radius, until it heads along its
/// lane out, onto whose centreline it comes, then straight on along that to
/// the lane out's start. The lock is the least that comes onto the centreline,
/// at most full lock; where the centreline is nearer than full lock reaches,
/// the turn goes on past heading along it by as much as it then unwinds,
/// curving back the other way, at [`UNWIND`]. It is as wide as the lane in up
/// the bay and round the steering arc, as wide as its lane out at its end, and
/// round the circle wider on the inside, by as far as a car's rear axle cuts
/// inside its front's course there, and half its body.
pub(crate) fn second_leg(
    approach: &Approach,
    bay: &Bay,
    out: &Out,
    drives_on: Side,
) -> Result<(Leg, f64), LegError> {
    let start = approach.at(bay.from, bay.over);
    let waits = bay.to - front_overhang() - Driver::DEFAULT.line_gap;
    if waits <= bay.from {
        return Err(LegError::TooShort);
    }
    let at = approach.at(waits, bay.over);
    // Turning toward the far side: clockwise, driving on the left.
    let sign = match drives_on {
        Side::Left => -1.0,
        Side::Right => 1.0,
    };
    // How far the lane out turns from the approach, the far side's way.
    let turn = sign * approach.dir.angle_to(out.dir);
    if !(turn > FULL_LOCK && turn < std::f64::consts::PI) {
        return Err(LegError::WrongWay);
    }
    let inside = match drives_on {
        Side::Left => approach.half_widths[1],
        Side::Right => approach.half_widths[0],
    };
    let tightest = STEER_MARGIN * inside;
    // The way across the lane out's line, away from the bay: how far a point
    // is past the line.
    let mut across = out.dir.perp();
    if (at - out.start).dot(across) > 0.0 {
        across = -across;
    }
    let past = |p: DVec2| (p - out.start).dot(across);
    let course = |lock: f64, overshoot: f64| {
        Course::new(at, approach.dir, sign, lock, tightest, turn, overshoot)
    };
    // The least lock that comes onto the line, gentler turns reaching
    // further; or, where full lock already goes past it, full lock, and how
    // far past heading along it to go before unwinding back onto it, the
    // further the more it overshoots.
    let short = |c: Course| past(c.end) <= 0.0;
    let course = if short(course(FULL_LOCK, 0.0)) {
        if short(course(LEAST_LOCK, 0.0)) {
            return Err(LegError::Unreachable);
        }
        course(
            bisect(LEAST_LOCK, FULL_LOCK, |lock| short(course(lock, 0.0))),
            0.0,
        )
    } else {
        let most = std::f64::consts::FRAC_PI_2;
        if !short(course(FULL_LOCK, most)) {
            return Err(LegError::Unreachable);
        }
        course(
            FULL_LOCK,
            bisect(0.0, most, |o| short(course(FULL_LOCK, o))),
        )
    };
    // On along the lane out's centreline to its start.
    let on = (out.start - course.end).dot(out.dir);
    if on < -LANE_TOLERANCE {
        return Err(LegError::PastStart);
    }
    let mut path = Path::new(start).line_to(at);
    for arc in &course.arcs {
        path = path.arc_to(arc.centre, arc.sweep);
    }
    if on > LANE_TOLERANCE {
        path = path.line_to(out.start);
    }
    let line = path.sample(LANE_TOLERANCE, &[]).expect("a leg is longer than a sliver");
    // Its half-widths by how far along it each vertex is: widened on the
    // inside round the circle, and easing to its lane out's over the run on.
    let up = waits - bay.from;
    let steered = up + course.arcs[0].length();
    let circled = steered + course.arcs[1].length();
    let total = *line.s.last().expect("a leg has its ends");
    let cut = course.radius - (course.radius.powi(2) - wheelbase().powi(2)).max(0.0).sqrt();
    let wide = inside.max(cut + 0.5 * CAR.width);
    let side = usize::from(drives_on == Side::Left);
    let widths = (line.s.iter())
        .map(|&s| {
            let mut widths = approach.half_widths;
            if s > steered {
                // Past the steering arc: wide on the inside, then easing from
                // the end of the circle to the lane out's widths.
                let x = match total > circled {
                    true => ((s - circled) / (total - circled)).clamp(0.0, 1.0),
                    false => 1.0,
                };
                for e in 0..2 {
                    let from = if e == side {
                        wide
                    } else {
                        approach.half_widths[e]
                    };
                    widths[e] = from + (out.half_widths[e] - from) * x * x * (3.0 - 2.0 * x);
                }
            }
            widths
        })
        .collect();
    Ok(((line.points, widths), up))
}

/// One arc of a course: its centre, and how far round it turns, in radians,
/// counterclockwise if positive.
#[derive(Clone, Copy, Debug)]
struct Arc {
    centre: DVec2,
    sweep: f64,
    radius: f64,
}

impl Arc {
    fn length(&self) -> f64 {
        self.radius * self.sweep.abs()
    }
}

/// The turning part of a second leg's course, from where a car waits: the arc
/// as it steers to lock, round the circle that lock steers, and, if it
/// overshoots, the arc unwinding back.
struct Course {
    arcs: Vec<Arc>,
    radius: f64,
    end: DVec2,
}

impl Course {
    fn new(
        at: DVec2,
        dir: DVec2,
        sign: f64,
        lock: f64,
        tightest: f64,
        turn: f64,
        overshoot: f64,
    ) -> Self {
        let mut arcs = Vec::new();
        let (mut point, mut heading) = (at, dir);
        let mut go = |radius: f64, sweep: f64, point: &mut DVec2, heading: &mut DVec2| {
            // The centre `radius` to the side it turns toward.
            let toward = sweep.signum() * heading.perp();
            let centre = *point + radius * toward;
            let rotate = DVec2::from_angle(sweep);
            *point = centre + rotate.rotate(*point - centre);
            *heading = rotate.rotate(*heading);
            arcs.push(Arc { centre, sweep, radius });
        };
        let bend = (CRAWL / lock).max(tightest);
        go(bend, sign * lock, &mut point, &mut heading);
        let radius = wheelbase() / lock.sin();
        go(
            radius,
            sign * (turn + overshoot - lock),
            &mut point,
            &mut heading,
        );
        if overshoot > 0.0 {
            go(UNWIND, -sign * overshoot, &mut point, &mut heading);
        }
        Self { arcs, radius, end: point }
    }
}

/// Where between `lo` and `hi` `reached` turns from false to true, to a
/// nanometre or so: `reached(lo)` false and `reached(hi)` true, or the
/// other way round.
fn bisect(mut lo: f64, mut hi: f64, reached: impl Fn(f64) -> bool) -> f64 {
    let rising = reached(hi);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if reached(mid) == rising {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}

#[cfg(test)]
mod test {
    use super::*;

    fn approach() -> Approach {
        // North up to the origin, driving on the left: the near side west.
        Approach::new(DVec2::ZERO, DVec2::Y, [1.75; 2], Side::Left)
    }

    const BAY: Bay = Bay { over: 5.5, from: 10.0, to: 21.5 };

    #[test]
    fn the_first_leg_slides_into_the_bay_heading_on() {
        let (points, widths) = first_leg(&approach(), &BAY);
        assert!(points[0].distance(DVec2::ZERO) < 1e-9);
        let end = *points.last().unwrap();
        assert!(end.distance(DVec2::new(-5.5, 10.0)) < 1e-9, "{end}");
        let n = points.len();
        // Within a degree, its last chord being off its end's tangent, as
        // any lane through's is (see `docs/known-issues.md`).
        let last = (points[n - 1] - points[n - 2]).normalize();
        let off = last.angle_to(DVec2::Y).abs().to_degrees();
        assert!(off < 1.0, "it ends heading {off}° off on");
        assert!(widths.iter().all(|w| *w == [1.75; 2]));
    }

    #[test]
    fn the_second_leg_steers_to_the_least_lock_that_brings_it_onto_the_lane_out() {
        // The lane out runs east, its centreline 2.1 m past where a waiting
        // car's nose is, starting 30 m east.
        let waits = BAY.to - front_overhang() - Driver::DEFAULT.line_gap;
        let y = waits + front_overhang() + 2.1;
        let out = Out {
            start: DVec2::new(30.0, y),
            dir: DVec2::X,
            half_widths: [1.75; 2],
        };
        let ((points, widths), up) = second_leg(&approach(), &BAY, &out, Side::Left).unwrap();
        assert!((up - (waits - BAY.from)).abs() < 1e-9);
        // It never goes past the centreline, comes onto it heading east, and
        // ends where the lane out starts.
        let most = points.iter().map(|p| p.y).fold(f64::MIN, f64::max);
        assert!(most < y + 0.02, "{most} past {y}");
        assert!(points.last().unwrap().distance(out.start) < 1e-6);
        // Wider on the inside round the circle than the lane.
        let widest = widths.iter().map(|w| w[1]).fold(0.0, f64::max);
        assert!(widest > 1.8, "{widest}");
        assert_eq!(widths[0], [1.75; 2]);
        assert_eq!(*widths.last().unwrap(), [1.75; 2]);
    }

    #[test]
    fn a_lane_out_nearer_than_full_lock_reaches_is_overshot_and_come_back_to() {
        let waits = BAY.to - front_overhang() - Driver::DEFAULT.line_gap;
        let y = waits + 0.5;
        let out = Out {
            start: DVec2::new(30.0, y),
            dir: DVec2::X,
            half_widths: [1.75; 2],
        };
        let ((points, _), _) = second_leg(&approach(), &BAY, &out, Side::Left).unwrap();
        let most = points.iter().map(|p| p.y).fold(f64::MIN, f64::max);
        assert!(most > y + 0.5, "it overshoots");
        assert!(points.last().unwrap().distance(out.start) < 1e-6);
    }

    #[test]
    fn a_bay_too_short_to_wait_in_or_a_lane_out_the_wrong_way_fails() {
        let out = Out {
            start: DVec2::new(30.0, 25.0),
            dir: DVec2::X,
            half_widths: [1.75; 2],
        };
        let short = Bay { to: 11.5, ..BAY };
        assert_eq!(
            second_leg(&approach(), &short, &out, Side::Left).err(),
            Some(LegError::TooShort)
        );
        let west = Out { dir: -DVec2::X, start: DVec2::new(-30.0, 25.0), ..out };
        assert_eq!(
            second_leg(&approach(), &BAY, &west, Side::Left).err(),
            Some(LegError::WrongWay)
        );
        let behind = Out { start: DVec2::new(-10.0, 25.0), ..out };
        assert_eq!(
            second_leg(&approach(), &BAY, &behind, Side::Left).err(),
            Some(LegError::PastStart)
        );
    }
}
