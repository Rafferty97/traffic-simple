//! How roads end: each end's line, square across the road or skewed, where
//! its lanes end; where an intersection's stop line is set back from it; and
//! how far into each lane going out its lanes through run out. Shared by
//! compilation and render geometry, so the lanes and what is drawn agree.

use std::collections::HashMap;

use glam::DVec2;
use traffic_sim::Line;

use crate::compile::CompileError;
use crate::intersection::{connections, leads, meetings};
use crate::{Network, Road, RoadId};

/// The most a road's end may be skewed from square, in radians: 80°, short
/// of running along the road.
const MOST_SKEW: f64 = 80.0 * std::f64::consts::PI / 180.0;

/// A line across a road, `point` on its reference line, where the line runs
/// `tangent` along: its normal pointing into the road, toward the vehicles
/// coming up to its end.
#[derive(Clone, Copy, Debug)]
pub(crate) struct EndLine {
    pub line: Line,
    pub point: DVec2,
    pub tangent: DVec2,
}

impl EndLine {
    /// Where it crosses the line `t` to the left of the reference line, as
    /// the reference line runs there.
    pub fn at(&self, t: f64) -> DVec2 {
        let left = self.point + t * self.tangent.perp();
        let along = self.tangent.dot(self.line.normal);
        left - self.line.short_of(left) / along * self.tangent
    }

    /// How far along the reference line it crosses `t` to the left of it,
    /// from where it crosses the reference line itself.
    pub fn along(&self, t: f64) -> f64 {
        (self.at(t) - self.point).dot(self.tangent)
    }
}

/// The line across `road` `back` meters in from its end (`at_end`) or start,
/// along its reference line, at the end's skew.
pub(crate) fn end_line(road: &Road, at_end: bool, back: f64) -> EndLine {
    let length = road.path.length();
    let s = if at_end { length - back } else { back };
    let (point, tangent) = road.path.pose(s.clamp(0.0, length)).expect("along it");
    let skew = if at_end {
        road.skew.end
    } else {
        road.skew.start
    };
    let (sin, cos) = skew.sin_cos();
    let along = tangent.perp() * cos - tangent * sin;
    let into = if at_end { -tangent } else { tangent };
    let normal = along.perp();
    let normal = if normal.dot(into) >= 0.0 {
        normal
    } else {
        -normal
    };
    EndLine { line: Line { point, normal }, point, tangent }
}

/// Why `road`, `id`, can't have its ends skewed as they are: by too much, or
/// not a number.
pub(crate) fn check_skew(road: &Road, id: RoadId) -> Result<(), CompileError> {
    for skew in [road.skew.start, road.skew.end] {
        if skew.is_nan() || skew.abs() > MOST_SKEW {
            let problem = format!("its end's skew of {skew} isn't within 80° of square");
            return Err(CompileError::Road { road: id, problem });
        }
    }
    Ok(())
}

/// A road's end at an intersection: how far back its stop line is, and how
/// far back from that the lines between its lanes coming in run solid, if it
/// has a line across them (see [`crate::Intersection::solid_lines`]).
#[derive(Clone, Debug)]
pub(crate) struct RoadEnd {
    pub set_back: f64,
    pub solid: f64,
}

/// Each road's ends, start then end, and how each meets an intersection, if
/// it does; or why not: an end meeting two, or a set back that isn't along
/// its road.
pub(crate) fn road_ends(net: &Network) -> Result<Vec<[Option<RoadEnd>; 2]>, CompileError> {
    let mut ends: Vec<[Option<RoadEnd>; 2]> = vec![[None, None]; net.roads().len()];
    for (x, intersection) in net.intersections().iter().enumerate() {
        let fail = |problem: String| CompileError::Intersection {
            intersection: crate::IntersectionId(x as u32),
            problem,
        };
        for set_back in &intersection.set_backs {
            if !intersection.roads.contains(&set_back.road) {
                let road = set_back.road.index();
                return Err(fail(format!(
                    "road {road} isn't one of its roads, to set its stop line back"
                )));
            }
        }
        for solid in &intersection.solid_lines {
            let road = solid.road.index();
            if !intersection.roads.contains(&solid.road) {
                return Err(fail(format!(
                    "road {road} isn't one of its roads, to paint its lines solid"
                )));
            }
            if solid.meters.is_nan() || solid.meters < 0.0 {
                return Err(fail(format!(
                    "road {road}'s lines can't run solid for {} m",
                    solid.meters
                )));
            }
        }
        for meeting in meetings(net, x)? {
            let r = meeting.road.index();
            let road = &net.roads()[r];
            let set_back = (intersection.set_backs.iter().rev())
                .find(|s| s.road == meeting.road)
                .map_or(0.0, |s| s.meters);
            if !(0.0..road.path.length()).contains(&set_back) {
                return Err(fail(format!(
                    "road {r}'s stop line set back {set_back} m isn't along its {} m",
                    road.path.length()
                )));
            }
            let end = &mut ends[r][usize::from(meeting.at_end)];
            if end.is_some() {
                return Err(fail(format!(
                    "road {r} meets another intersection at the same end"
                )));
            }
            let solid = (intersection.solid_lines.iter().rev())
                .find(|s| s.road == meeting.road)
                .map_or(crate::SOLID_LINES, |s| s.meters);
            *end = Some(RoadEnd { set_back, solid });
        }
    }
    Ok(ends)
}

/// How far each lane going out of an intersection runs out from where it
/// would start, by road and lane: the furthest any lane through into it does.
pub(crate) fn run_outs(net: &Network) -> Result<HashMap<(usize, usize), f64>, CompileError> {
    let mut out: HashMap<(usize, usize), f64> = HashMap::new();
    for x in 0..net.intersections().len() {
        for ((_, (road, lane)), leads) in connections(net, x)?.into_iter().zip(leads(net, x)?) {
            if leads.run_out.is_nan() || leads.run_out < 0.0 || leads.run_out.is_infinite() {
                let problem = format!("a run out of {} m", leads.run_out);
                return Err(CompileError::Intersection {
                    intersection: crate::IntersectionId(x as u32),
                    problem,
                });
            }
            let most = out.entry((road.index(), lane)).or_insert(0.0);
            *most = most.max(leads.run_out);
        }
    }
    Ok(out)
}

/// How far along `points` it meets `line`, coming to it from inside: at its
/// end (`at_end`), the last place it crosses from inside the line to over it,
/// or, if its end is still inside, beyond its end, along its last segment;
/// at its start, as at its end with the polyline reversed, a distance before
/// its start being negative.
pub(crate) fn meet(points: &[DVec2], line: &Line, at_end: bool) -> f64 {
    let n = points.len();
    let lengths = arc_lengths(points);
    let short: Vec<f64> = points.iter().map(|&p| line.short_of(p)).collect();
    match at_end {
        true => {
            if short[n - 1] > 0.0 {
                let dir = (points[n - 1] - points[n - 2]).normalize();
                return lengths[n - 1] + short[n - 1] / (-dir.dot(line.normal)).max(1e-6);
            }
            for k in (0..n - 1).rev() {
                if short[k] > 0.0 {
                    let f = short[k] / (short[k] - short[k + 1]);
                    return lengths[k] + f * (lengths[k + 1] - lengths[k]);
                }
            }
            0.0
        }
        false => {
            if short[0] > 0.0 {
                let dir = (points[1] - points[0]).normalize();
                return -short[0] / dir.dot(line.normal).max(1e-6);
            }
            for k in 1..n {
                if short[k] > 0.0 {
                    let f = short[k - 1] / (short[k - 1] - short[k]);
                    return lengths[k - 1] + f * (lengths[k] - lengths[k - 1]);
                }
            }
            lengths[n - 1]
        }
    }
}

/// The stretch of `points` from `from` to `to` along it, and `values` at
/// each of its vertices, interpolated where it is cut: before its start and
/// beyond its end, straight on along its first and last segments, the
/// values held.
pub(crate) fn slice<T: Copy + Lerp>(
    points: &[DVec2],
    values: &[T],
    from: f64,
    to: f64,
) -> (Vec<DVec2>, Vec<T>) {
    let n = points.len();
    let lengths = arc_lengths(points);
    let at = |s: f64| -> (DVec2, T) {
        if s <= 0.0 {
            let dir = (points[1] - points[0]).normalize();
            return (points[0] + s * dir, values[0]);
        }
        if s >= lengths[n - 1] {
            let dir = (points[n - 1] - points[n - 2]).normalize();
            return (points[n - 1] + (s - lengths[n - 1]) * dir, values[n - 1]);
        }
        let k = lengths.partition_point(|&l| l <= s).clamp(1, n - 1) - 1;
        let f = (s - lengths[k]) / (lengths[k + 1] - lengths[k]);
        (
            points[k].lerp(points[k + 1], f),
            values[k].lerp(values[k + 1], f),
        )
    };
    let (first, first_value) = at(from);
    let mut out = vec![first];
    let mut out_values = vec![first_value];
    for k in 0..n {
        if from < lengths[k] && lengths[k] < to {
            out.push(points[k]);
            out_values.push(values[k]);
        }
    }
    let (last, last_value) = at(to);
    out.push(last);
    out_values.push(last_value);
    (out, out_values)
}

/// What can be interpolated between, as half-widths are.
pub(crate) trait Lerp {
    fn lerp(self, other: Self, f: f64) -> Self;
}

impl Lerp for [f64; 2] {
    fn lerp(self, other: Self, f: f64) -> Self {
        [0, 1].map(|e| self[e] + f * (other[e] - self[e]))
    }
}

impl Lerp for () {
    fn lerp(self, _: Self, _: f64) -> Self {}
}

/// How far along a polyline each of its vertices is.
pub(crate) fn arc_lengths(points: &[DVec2]) -> Vec<f64> {
    let mut s = vec![0.0];
    for w in points.windows(2) {
        s.push(s[s.len() - 1] + w[0].distance(w[1]));
    }
    s
}

/// `points` brought to `line` at its end (`at_end`) or start, vertex for
/// vertex, so a strip of them keeps its pairs: those over it moved back onto
/// it where it crosses, and, if it falls short and `extend`, its last on
/// along its last segment to it.
pub(crate) fn reach(points: &mut [DVec2], line: &Line, at_end: bool, extend: bool) {
    let n = points.len();
    if n < 2 {
        return;
    }
    // Run from the end in toward the start, or the other way.
    let order: Vec<usize> = match at_end {
        true => (0..n).rev().collect(),
        false => (0..n).collect(),
    };
    let short = |p: DVec2| line.short_of(p);
    let (end, next) = (order[0], order[1]);
    if short(points[end]) > 0.0 {
        if extend {
            let dir = (points[end] - points[next]).normalize();
            let closing = -dir.dot(line.normal);
            if closing > 1e-6 {
                points[end] += short(points[end]) / closing * dir;
            }
        }
        return;
    }
    // The first vertex in from the end that is inside, and where the segment
    // out from it crosses.
    let Some(k) = order.iter().position(|&i| short(points[i]) > 0.0) else {
        return;
    };
    let (inside, over) = (points[order[k]], points[order[k - 1]]);
    let f = short(inside) / (short(inside) - short(over));
    let crossing = inside.lerp(over, f);
    for &i in &order[..k] {
        points[i] = crossing;
    }
}
