//! Classifying a vehicle's record on a lane it isn't following as converging
//! or diverging, from the course it will drive.

use glam::DVec2;

use super::{Lateral, Occupant, Overlaps, body};
use crate::motion::{Course, Pose};
use crate::network::geometry::{LaneGeometry, LanePos, SAME_POINT};
use crate::network::{LaneId, Side, SimNetwork};
use crate::vehicle::Vehicle;

/// The most stretches classification measures a course in. A course that
/// needs more stays converging until the vehicle next advances.
const TRACE_STRETCHES: usize = 512;

/// What a body sweeps across a lane over one stretch of its course, in the
/// lane's coordinates: the least and greatest `t` any of it reaches, a bound
/// above on the least `t` of its body at any moment and below on the greatest,
/// a bound above on its record's `s`, and the most its least `t` and its
/// greatest come back, toward lesser and greater, within the stretch.
#[derive(Clone, Copy, Debug)]
struct Sweep {
    lo: f64,
    hi: f64,
    nearest_lo: f64,
    nearest_hi: f64,
    record: f64,
    back_lo: f64,
    back_hi: f64,
}

/// Classifies `vehicle`'s record `o` on `lane`.
///
/// - On the lane it follows: in the lane, or converging while it changes lanes.
/// - On the lane before, lingering past its end: likewise.
/// - Where the lane merges with the one it follows: converging, always.
/// - Otherwise, its course is driven until its lane change, if any, has ended
///   and it is past the lanes' diverge point, if they overlap: from there its
///   body is in its own lane, which doesn't overlap this one. It is diverging
///   toward the side its body ends up on, and comes back toward the lane by
///   at most how much nearer than it is at any moment its body is at any
///   moment after, measured exactly over the course, while its record is
///   short of where the course ends (see [`Lateral::Diverging`]).
pub fn classify(
    network: &SimNetwork,
    overlaps: &Overlaps,
    vehicle: &Vehicle,
    lane: LaneId,
    o: &mut Occupant,
) {
    o.lateral = lateral(network, overlaps, vehicle, lane, o);
}

fn lateral(
    network: &SimNetwork,
    overlaps: &Overlaps,
    vehicle: &Vehicle,
    lane: LaneId,
    o: &Occupant,
) -> Lateral {
    let own = vehicle.path[0];
    let changing = vehicle.lane_change.is_some();
    if lane == own || network.lane(lane).successors().contains(&own) {
        return if changing {
            Lateral::Converging
        } else {
            Lateral::InLane
        };
    }
    let diverge = overlaps[own.0 as usize].iter().find(|p| p.lane == lane).map(|p| p.diverge);
    if diverge == Some(f64::INFINITY) {
        return Lateral::Converging;
    }
    let geometry = network.lane(lane).geometry();
    let Some((sweeps, last)) = drive(network, geometry, vehicle, o.hint, diverge) else {
        // Its course runs beyond what it knows, or is too long to measure:
        // until it advances.
        return Lateral::Converging;
    };

    // Which side of the lane it ends up on: where its body is at the end of
    // the course, from where it is confined to its lane, beside this one.
    let side = match 0.5 * (last.0 + last.1) {
        t if t >= SAME_POINT => Side::Left,
        t if t <= -SAME_POINT => Side::Right,
        // Level with the centerline: away from where its change started.
        _ => match vehicle.lane_change().map(|c| c.offset) {
            Some(o) if o > 0.0 => Side::Right,
            _ => Side::Left,
        },
    };
    // How far its body is from the lane's centreline toward that side: the
    // least it is over each stretch, the most it is at its nearest moment,
    // and the most it comes back within the stretch.
    let away = |w: &Sweep| match side {
        Side::Left => (w.lo, w.nearest_lo, w.back_lo),
        Side::Right => (-w.hi, -w.nearest_hi, w.back_hi),
    };
    // The most its body comes back: over every moment, how much nearer it
    // comes at any moment after than it is then, within its stretch or in
    // any after.
    let (mut floor, mut back, mut until) = (f64::INFINITY, 0.0_f64, f64::MIN);
    for w in sweeps.iter().rev() {
        let (least, most, within) = away(w);
        back = back.max(most - floor).max(within);
        floor = floor.min(least);
        until = until.max(w.record);
    }
    Lateral::Diverging { side, back, until }
}

/// Drives `vehicle`'s course on from where it is until its lane change, if
/// any, has ended and both its rear corners are past `diverge` along the lane
/// it follows, if the lanes overlap, and measures what its body sweeps across
/// `geometry` over each stretch of it, from `hint`; and the least and greatest
/// `t` of its body at the end. `None` if that needs more than
/// [`TRACE_STRETCHES`], or more of its path than it knows. Each stretch ends
/// at its course's next vertex, or short of it, so it always gets on.
///
/// Each stretch lies along one straight of its course, so its front axle runs
/// straight along it, and its body turns one way only, toward it (see
/// `motion::kinematics::trail`). Each point of its body then strays from the
/// straight line between where it is at either end of the stretch by no more
/// than `r·|d₀ − d₁|`, `r` how far it is from the front axle and `d₀` and `d₁`
/// the headings at either end, nor than `h²·√2·r·|sin φ| / 8L²`, for `h` the
/// length of the stretch, `L` the wheelbase and `φ` the body's angle to the
/// straight at its start: the bound on how far a curve strays from its chord by
/// its second derivative, `r·(|sin φ cos φ| + sin² φ) / L²` here. A long
/// stretch the body turns along is cut shorter, to where the bound is about
/// [`SAME_POINT`], its body turning no faster further on: whatever the bound,
/// it is allowed for, so it is only kept small. Its whole body then sweeps no
/// further than the convex hull
/// of its bodies at either end, widened by that bound, whose least and greatest
/// `t` are at its outline's points (see `LaneGeometry::each_outline_point`).
fn drive(
    network: &SimNetwork,
    geometry: &LaneGeometry,
    vehicle: &Vehicle,
    mut hint: LanePos,
    diverge: Option<f64>,
) -> Option<(arrayvec::ArrayVec<Sweep, TRACE_STRETCHES>, (f64, f64))> {
    let spec = &vehicle.spec;
    let wheelbase = spec.wheelbase();
    // How far the furthest point of its body is from its front axle.
    let reach = (spec.length - spec.front_axle).max(spec.front_axle).hypot(0.5 * spec.width);
    let course = Course::of(vehicle);
    let mut seg = vehicle.front_hint;
    // Its trail with the end of the straight it is on found.
    let (mut trail, _) = course.pose(network, vehicle.trail, vehicle.front_s, &mut seg);
    let change_end = vehicle.lane_change().map(|c| c.end());
    let own = network.lane(vehicle.path[0]).geometry();
    let mut own_hint = vehicle.lane_pos;
    let mut past = |corners: &[DVec2; 4]| {
        diverge.is_none_or(|d| {
            corners[..2].iter().all(|&c| {
                own_hint = own.world_to_lane_near(c, own_hint);
                own_hint.s >= d
            })
        })
    };
    let mut at = vehicle.front_s;
    let mut pose = Pose {
        front: vehicle.pos + wheelbase * vehicle.dir,
        rear: vehicle.pos,
        dir: vehicle.dir,
    };
    let mut corners = vehicle.corners();
    let mut sweeps = arrayvec::ArrayVec::<Sweep, TRACE_STRETCHES>::new();
    while change_end.is_some_and(|end| at < end) || !past(&corners) {
        // To the end of the straight it is on, which a lane change's end is,
        // unless that is past the path it knows.
        let mut to = trail.next?.s;
        let mut cut = false;
        let (next_trail, next, bound) = loop {
            let mut tried = seg;
            let (next_trail, next) = course.pose(network, trail, to, &mut tried);
            let h = next.front.distance(pose.front);
            let turned = reach * (pose.dir - next.dir).length();
            let sin = match h > 0.0 {
                true => pose.dir.perp_dot((next.front - pose.front) / h).abs(),
                false => 0.0,
            };
            let curve =
                h * h * std::f64::consts::SQRT_2 * reach * sin / (8.0 * wheelbase * wheelbase);
            let bound = turned.min(curve);
            // The bound is allowed for whatever it is: a stretch is cut shorter
            // only to keep it near `SAME_POINT`, once, to where the curve's
            // bound is that, its body turning no faster further on.
            let shorter = at + (to - at) * (SAME_POINT / curve).sqrt();
            if bound <= SAME_POINT || cut || shorter <= at {
                seg = tried;
                break (next_trail, next, bound);
            }
            (to, cut) = (shorter, true);
        };
        let next_corners = body(spec, next.rear, next.dir);
        let ends = [(pose.rear, pose.dir), (next.rear, next.dir)];
        sweeps
            .try_push(sweep(
                geometry,
                ends,
                [corners, next_corners],
                &mut hint,
                bound,
            ))
            .ok()?;
        (trail, pose, corners, at) = (next_trail, next, next_corners, to);
    }
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    geometry.each_body_point(corners, hint, |p| (lo, hi) = (lo.min(p.t), hi.max(p.t)));
    Some((sweeps, (lo, hi)))
}

/// What a body sweeps across `geometry` over a stretch, its rear axle and
/// heading at either end `ends`, its corners `corners`, each point of it within
/// `bound` of the straight line between where it is at either end (see
/// [`drive`]), projected from `hint`, which follows it.
fn sweep(
    geometry: &LaneGeometry,
    ends: [(DVec2, DVec2); 2],
    [from, to]: [[DVec2; 4]; 2],
    hint: &mut LanePos,
    bound: f64,
) -> Sweep {
    // The convex hull of both bodies, which holds every straight line between
    // where a point of the body is at either end.
    let hull = hull(&[from, to].concat());
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut least_s, mut most_s) = (f64::INFINITY, f64::NEG_INFINITY);
    geometry.each_outline_point(&hull, *hint, |p| {
        (lo, hi) = (lo.min(p.t), hi.max(p.t));
        (least_s, most_s) = (least_s.min(p.s), most_s.max(p.s));
    });
    // Heading within a right angle of each segment of the lane the hull is
    // over, at either end and so throughout, as it turns less than half a
    // turn, the least `t` of its body is on its right side, and the greatest
    // on its left: across it, `t` runs one way in every segment. Heading away
    // from the lane's centreline in every segment, toward greater `t`, at
    // either end and so throughout, it is least at its right rear corner, and
    // toward lesser, greatest at its left rear corner, as along the side, too,
    // `t` runs one way. A body's least `t` comes back by no more than that of
    // the point it is least at later, so by no more than any point's of
    // where it can be least does. Each point of the body moves along a
    // straight line, within `bound`, by an amount affine in where it is, and
    // its `t` changes in each segment it crosses by the share of the line in
    // it times how far the line runs across it there: so a point of a side
    // comes back by no more than the most either corner of the side runs back
    // across any one segment.
    let heading = |corners: &[DVec2; 4]| corners[3] - corners[0];
    let segments = geometry.seg_index(least_s)..=geometry.seg_index(most_s);
    // The hull is over every segment from the one at its least `s` to the one
    // at its greatest, as `s` runs on unbroken across it.
    let normals = || segments.clone().map(|seg| geometry.segment_normal(seg));
    let square = normals().all(|n| {
        let along = -n.perp();
        along.dot(heading(&from)) > 0.0 && along.dot(heading(&to)) > 0.0
    });
    let toward = |sign: f64| {
        normals().all(|n| sign * n.dot(heading(&from)) >= 0.0 && sign * n.dot(heading(&to)) >= 0.0)
    };
    // The most a point of any of `corners`' sides comes back toward `sign`.
    let comes_back = |corners: &[usize], sign: f64| {
        normals().fold(0.0_f64, |most, n| {
            corners.iter().fold(most, |most, &k| most.max(-sign * n.dot(to[k] - from[k])))
        }) + 2.0 * bound
    };
    let (back_lo, back_hi) = match square {
        true => (
            comes_back(if toward(1.0) { &[1] } else { &[1, 2] }, 1.0),
            comes_back(if toward(-1.0) { &[0] } else { &[0, 3] }, -1.0),
        ),
        false => (f64::INFINITY, f64::INFINITY),
    };
    // The body's least `t` at any moment is no greater than that of any
    // point of it then: of where it is least at either end, or of a corner,
    // each along its line, within `bound`. Its record's `s` likewise, its
    // rear corners'.
    let line = |a: DVec2, b: DVec2, hint: LanePos| {
        let (pa, pb) = (
            geometry.world_to_lane_near(a, hint),
            geometry.world_to_lane_near(b, hint),
        );
        let (mut lo, mut hi, mut s) = (pa.t.min(pb.t), pa.t.max(pb.t), pa.s.max(pb.s));
        geometry.each_crossing((a, pa), (b, pb), |p| {
            (lo, hi, s) = (lo.min(p.t), hi.max(p.t), s.max(p.s))
        });
        (lo, hi, s, pa)
    };
    // Where a point of the body at `p` at end `i` is at the other end.
    let other = |p: DVec2, i: usize| {
        let ((rear, dir), (to_rear, to_dir)) = (ends[i], ends[1 - i]);
        let local = DVec2::new(dir.dot(p - rear), dir.perp_dot(p - rear));
        to_rear + local.x * to_dir + local.y * to_dir.perp()
    };
    let (mut nearest_lo, mut nearest_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for (i, corners) in [from, to].iter().enumerate() {
        let (mut least, mut most) = (*hint, *hint);
        let mut first = true;
        geometry.each_body_point(*corners, *hint, |p| {
            if first || p.t < least.t {
                least = p;
            }
            if first || p.t > most.t {
                most = p;
            }
            first = false;
        });
        for (p, lowest) in [(least, true), (most, false)] {
            let p = geometry.lane_to_world(p);
            let (lo, hi, ..) = line(p, other(p, i), *hint);
            match lowest {
                true => nearest_lo = nearest_lo.min(hi),
                false => nearest_hi = nearest_hi.max(lo),
            }
        }
    }
    let mut record = f64::INFINITY;
    let mut last = *hint;
    for k in 0..4 {
        let (lo, hi, s, pa) = line(from[k], to[k], last);
        last = pa;
        nearest_lo = nearest_lo.min(hi);
        nearest_hi = nearest_hi.max(lo);
        if k < 2 {
            record = record.min(s);
        }
    }
    *hint = geometry.world_to_lane_near(to[0], *hint);
    Sweep {
        lo: lo - bound,
        hi: hi + bound,
        nearest_lo: nearest_lo + bound,
        nearest_hi: nearest_hi - bound,
        record: record + bound,
        back_lo: back_lo.min(nearest_lo - lo + 2.0 * bound),
        back_hi: back_hi.min(hi - nearest_hi + 2.0 * bound),
    }
}

/// The convex hull of `points`, at most eight, in order round it: Andrew's
/// monotone chain.
fn hull(points: &[DVec2]) -> arrayvec::ArrayVec<DVec2, 16> {
    let mut sorted = arrayvec::ArrayVec::<DVec2, 8>::new();
    sorted.extend(points.iter().copied());
    sorted.sort_unstable_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let mut hull = arrayvec::ArrayVec::<DVec2, 16>::new();
    let add = |hull: &mut arrayvec::ArrayVec<DVec2, 16>, least: usize, p: DVec2| {
        while hull.len() >= least {
            let (a, b) = (hull[hull.len() - 2], hull[hull.len() - 1]);
            if (b - a).perp_dot(p - a) > 0.0 {
                break;
            }
            hull.pop();
        }
        hull.push(p);
    };
    // The lower chain, then the upper, back from the second last.
    for &p in &sorted {
        add(&mut hull, 2, p);
    }
    let least = hull.len() + 1;
    for &p in sorted.iter().rev().skip(1) {
        add(&mut hull, least, p);
    }
    hull.pop();
    hull
}

/// The most lanes [`around`] gives.
pub const AROUND: usize = 64;

/// The lanes a vehicle around `lane` can have records on: it, the lanes before
/// it, and every lane overlapping any of them.
pub fn around(
    network: &SimNetwork,
    overlaps: &Overlaps,
    lane: LaneId,
) -> arrayvec::ArrayVec<LaneId, AROUND> {
    let mut lanes = arrayvec::ArrayVec::<LaneId, AROUND>::new();
    lanes.push(lane);
    lanes.extend(network.lane(lane).predecessors().iter().copied());
    for i in 0..lanes.len() {
        for p in &overlaps[lanes[i].0 as usize] {
            if !lanes.contains(&p.lane) {
                lanes.push(p.lane);
            }
        }
    }
    lanes
}

/// A record for `vehicle` on `lane`, from where it is, classified.
pub fn record(
    network: &SimNetwork,
    overlaps: &Overlaps,
    lane: LaneId,
    id: crate::vehicle::VehicleId,
    vehicle: &Vehicle,
) -> Occupant {
    let geometry = network.lane(lane).geometry();
    let hint: LanePos = geometry.world_to_lane(vehicle.pos);
    let mut o = Occupant::new(network, lane, id, vehicle, hint, Lateral::Converging);
    classify(network, overlaps, vehicle, lane, &mut o);
    o
}
