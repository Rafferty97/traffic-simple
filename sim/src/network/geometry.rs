//! A lane's geometry: its centerline as a polyline, its edges, and the mapping
//! between world positions and lane coordinates.

use std::f64::consts::TAU;
use std::ops::Range;

use arrayvec::ArrayVec;

use glam::DVec2;

use crate::network::Side;

/// The sharpest turn allowed at a single vertex: 1/16 of a revolution.
const MAX_TURN: f64 = TAU / 16.0;

/// A lane's shape: a polyline centerline, and how far its edges lie to either
/// side of it at each vertex. The centerline needn't be centered: each side's
/// half-width is its own, and varies linearly in `s` between vertices.
///
/// Positions are expressed in lane coordinates `(s, t)`: `s` is the distance in
/// meters along the centerline and `t` is the lateral offset in meters, positive
/// to the left. The mapping is continuous across vertices, so a vehicle can move
/// along the lane without `s` jumping.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct LaneGeometry {
    /// The segments comprising the lane.
    segs: Vec<Segment>,
    /// How far the left and right edges lie from the centerline at each vertex,
    /// in meters: one more than there are segments.
    half_widths: Vec<[f64; 2]>,
    /// Length of the lane in meters.
    length: f64,
    /// How sharply its centreline bends, for bounding how far a body following
    /// it strays from it (see [`LaneGeometry::derive_curvature`]): points `(s,
    /// curvature)` with straight lines between. Derived from its segments, so
    /// not saved, but worked out again on restoring.
    #[cfg_attr(feature = "serde", serde(skip))]
    curvature: Vec<(f64, f64)>,
}

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
struct Segment {
    /// Position of the centerline at the start of the segment.
    start: DVec2,
    /// Unit direction vector of the segment.
    dir: DVec2,
    /// Cumulative length of the lane at the start of the segment.
    cum_s: f64,
    /// Adjustment factors, -tan(θ₀/2) and (t0 - t1) / len.
    adj: (f64, f64),
}

/// A position in lane coordinates.
///
/// Besides `s` and `t`, this carries a private cache of the segment the point was
/// found in, which [`LaneGeometry::world_to_lane_near`] uses to make the next query
/// cheap. The cache is only ever a hint: a stale one (even from a different lane)
/// makes a query slower, never wrong.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct LanePos {
    /// Longitudinal position along the centerline in meters.
    pub s: f64,
    /// Lateral offset from the centerline in meters, positive to the left.
    pub t: f64,
    seg: u32,
}

/// Why a lane's geometry can't be built.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum LaneError {
    /// Fewer than two of its points are more than [`SAME_POINT`] apart.
    #[error("a lane needs at least two distinct points")]
    TooFewPoints,
    /// It turns more sharply at a vertex than the allowed maximum.
    #[error("turn at vertex {vertex} is sharper than the allowed maximum")]
    TurnTooSharp {
        /// Which vertex, counting the points after those [`SAME_POINT`] as
        /// the one before have been removed.
        vertex: usize,
    },
    /// It turns too sharply for its width, so its outline folds over itself.
    #[error("lane folds at segment {segment}: turn too sharp for its width")]
    Folds {
        /// Which segment.
        segment: usize,
    },
}

impl LaneGeometry {
    /// Builds a lane's geometry from its centerline polyline and, at each point,
    /// how far its left and right edges lie from it, in meters.
    ///
    /// A point within [`SAME_POINT`] of the one before is the same point, and is
    /// removed with its half-widths, but for the last, which is kept in place
    /// of the one before it, so the lane ends where it was asked to.
    pub(crate) fn new(points: &[DVec2], half_widths: &[[f64; 2]]) -> Result<Self, LaneError> {
        assert_eq!(
            points.len(),
            half_widths.len(),
            "a half-width pair per point"
        );
        let max_tan_half = (0.5 * MAX_TURN).tan();

        let mut vertices: Vec<(DVec2, [f64; 2])> = Vec::with_capacity(points.len());
        for (i, (&p, &w)) in points.iter().zip(half_widths).enumerate() {
            let kept = vertices.len();
            match vertices.last_mut() {
                Some(last) if last.0.distance(p) < SAME_POINT => {
                    if i == points.len() - 1 && kept > 1 {
                        *last = (p, w);
                    }
                }
                _ => vertices.push((p, w)),
            }
        }
        if vertices.len() < 2 {
            return Err(LaneError::TooFewPoints);
        }
        let (points, half_widths): (Vec<DVec2>, Vec<[f64; 2]>) = vertices.into_iter().unzip();

        let lens: Vec<f64> = points.windows(2).map(|w| w[0].distance(w[1])).collect();
        let dirs: Vec<DVec2> = points.windows(2).map(|w| (w[1] - w[0]).normalize()).collect();

        let n = dirs.len();
        let mut tan_half = vec![0.0; n + 1];
        for i in 1..n {
            let (a, b) = (dirs[i - 1], dirs[i]);
            let th = a.perp_dot(b) / (1.0 + a.dot(b));
            // NaN means a full reversal (1 + a·b = 0).
            if th.is_nan() || th.abs() > max_tan_half {
                return Err(LaneError::TurnTooSharp { vertex: i });
            }
            tan_half[i] = th;
        }

        let mut cum_s = 0.0;
        let mut segs = Vec::with_capacity(n);
        for i in 0..n {
            let t0 = -tan_half[i];
            let t1 = tan_half[i + 1];
            let k = (t0 - t1) / lens[i];
            // The mapping stretches by 1 + t·k across the segment, which mustn't
            // reach zero anywhere between its edges, on either side.
            let [left, right] = [0, 1].map(|e| half_widths[i][e].max(half_widths[i + 1][e]));
            if 1.0 + left * k <= 0.0 || 1.0 - right * k <= 0.0 {
                return Err(LaneError::Folds { segment: i });
            }
            segs.push(Segment { start: points[i], dir: dirs[i], cum_s, adj: (t0, k) });
            cum_s += lens[i];
        }
        let mut geometry = Self { segs, half_widths, length: cum_s, curvature: Vec::new() };
        geometry.derive_curvature();
        Ok(geometry)
    }

    /// Works out how sharply it bends (see [`LaneGeometry::curvature`]): at
    /// each corner, as if it were rounded by a symmetric quadratic Bézier over
    /// `d` either side (see [`rounding`]), the sharper of that rounding's
    /// peak, `tan(θ/2) / (d·cos(θ/2))` for a turn `θ`, and the turn over the
    /// mean of the segments either side, held flat across the rounding, and
    /// nothing along each segment's straight run between, stepping up and down
    /// at the rounding's ends. Runs of equal points are one.
    ///
    /// Vehicles drive the polyline itself, kinks and all, which no curvature
    /// bounds, so that how far a body strays from it stays within what this
    /// allows rests on measurement alone (see `docs/known-issues.md`).
    ///
    /// How far a corner beside one of its ends is rounded depends on how
    /// sharply the path turns there, into the lane before or after, which a
    /// lane doesn't know: it is taken to turn as the corner beside it does,
    /// which holds where lanes meet along a straight or a steady curve, and
    /// falls short where they meet at a kink (see `docs/known-issues.md`).
    pub(crate) fn derive_curvature(&mut self) {
        let mut points = vec![(0.0, 0.0)];
        let dir = |i: usize| self.segs[i].dir;
        let turn = |i: usize| turn(dir(i - 1), dir(i));
        for i in 1..self.segs.len() {
            let (before, after) = (self.segment_span(i - 1), self.segment_span(i));
            let (a, b) = (before.1 - before.0, after.1 - after.0);
            let here = turn(i);
            if here == 0.0 {
                continue;
            }
            let start = if i > 1 { turn(i - 1) } else { here };
            let end = if i + 1 < self.segs.len() {
                turn(i + 1)
            } else {
                here
            };
            let d = rounding(a, b, [start, here, end]);
            let turn = dir(i - 1).angle_to(dir(i)).abs();
            let half = 0.5 * turn;
            let rounded = half.tan() / (d * half.cos());
            let peak = rounded.max(turn / (0.5 * (a + b)));
            let at = self.segs[i].cum_s;
            // Nothing along the straight run since the last corner's rounding,
            // stepping up to this one's across its own.
            points.extend([(at - d, 0.0), (at - d, peak), (at + d, peak), (at + d, 0.0)]);
        }
        points.push((self.length, 0.0));
        // A point between two of the same curvature as it is adds nothing.
        let mut kept: Vec<(f64, f64)> = Vec::with_capacity(points.len());
        for (k, &p) in points.iter().enumerate() {
            let flat =
                k > 0 && k + 1 < points.len() && points[k - 1].1 == p.1 && points[k + 1].1 == p.1;
            if !flat {
                kept.push(p);
            }
        }
        self.curvature = kept;
    }

    /// Its curvature's upper bound's points, `(s, curvature)`: a bound on how
    /// sharply it bends, its corners taken as rounded.
    pub fn curvature(&self) -> &[(f64, f64)] {
        &self.curvature
    }

    /// Its least and greatest half-width on `side` anywhere from `from` to `to`
    /// along it: at either end, or at a vertex between, as half-widths run
    /// straight between vertices.
    pub fn half_width_range(&self, from: f64, to: f64, side: Side) -> (f64, f64) {
        let (from, to) = (
            from.clamp(0.0, self.length),
            to.clamp(from.clamp(0.0, self.length), self.length),
        );
        let e = match side {
            Side::Left => 0,
            Side::Right => 1,
        };
        let at = |s: f64| self.half_width(self.lane_pos(s, 0.0), side);
        let (mut least, mut most) = (at(from).min(at(to)), at(from).max(at(to)));
        let first = self.segs.partition_point(|g| g.cum_s <= from);
        for (seg, widths) in self.segs.iter().zip(&self.half_widths).skip(first) {
            if seg.cum_s >= to {
                break;
            }
            (least, most) = (least.min(widths[e]), most.max(widths[e]));
        }
        (least, most)
    }

    /// The most its centreline bends anywhere from `from` to `to` along it, at
    /// most: the greatest of its curvature bound's points between them and the
    /// bound at either end, as the bound is straight between its points.
    pub fn peak_curvature(&self, from: f64, to: f64) -> f64 {
        let (from, to) = (from.clamp(0.0, self.length), to.clamp(0.0, self.length));
        let points = &self.curvature;
        let at = |s: f64| {
            let i = points.partition_point(|&(x, _)| x <= s);
            match i {
                0 => points[0].1,
                i if i == points.len() => points[i - 1].1,
                i => {
                    let ((s0, k0), (s1, k1)) = (points[i - 1], points[i]);
                    if s1 > s0 {
                        k0 + (k1 - k0) * (s - s0) / (s1 - s0)
                    } else {
                        k0.max(k1)
                    }
                }
            }
        };
        let first = points.partition_point(|&(x, _)| x < from);
        let inside = points[first..].iter().take_while(|&&(x, _)| x <= to).map(|&(_, k)| k);
        inside.fold(at(from).max(at(to)), f64::max)
    }

    /// Length of the centerline in meters.
    pub fn length(&self) -> f64 {
        self.length
    }

    /// How far the edge on `side` lies from the centerline at `pos`, in meters:
    /// interpolated linearly in `s` between the vertices either side of it.
    pub fn half_width(&self, pos: LanePos, side: Side) -> f64 {
        let i = pos.seg as usize;
        let s0 = self.segs[i].cum_s;
        let s1 = self.segs.get(i + 1).map_or(self.length, |seg| seg.cum_s);
        let u = ((pos.s - s0) / (s1 - s0)).clamp(0.0, 1.0);
        let e = match side {
            Side::Left => 0,
            Side::Right => 1,
        };
        let (a, b) = (self.half_widths[i][e], self.half_widths[i + 1][e]);
        a + u * (b - a)
    }

    /// Whether `pos` lies between the lane's edges, at its `s`.
    pub fn between_edges(&self, pos: LanePos) -> bool {
        pos.t <= self.half_width(pos, Side::Left) && -pos.t <= self.half_width(pos, Side::Right)
    }

    /// Creates a new `LanePos` for the given `s` and `t`.
    pub fn lane_pos(&self, s: f64, t: f64) -> LanePos {
        LanePos { s, t, seg: self.seg_for_s(s) as u32 }
    }

    /// Converts lane coordinates to a world position.
    pub fn lane_to_world(&self, pos: LanePos) -> DVec2 {
        self.segs[pos.seg as usize].lane_to_world(pos.s, pos.t)
    }

    /// Unit direction of the centerline at `s`.
    ///
    /// The centerline is piecewise straight, so this jumps at vertices.
    pub fn tangent_at(&self, pos: LanePos) -> DVec2 {
        self.segs[pos.seg as usize].dir
    }

    /// Unit direction, in world space, of the curve through `pos` whose offset
    /// changes by `slope` (dt/ds) along the lane. With no slope it follows the
    /// line of constant `t` through `pos`, which is the centerline's direction
    /// only on the centerline. Exact: within a segment, lane coordinates map to
    /// world space by a fixed bilinear map.
    pub fn direction_at(&self, pos: LanePos, slope: f64) -> DVec2 {
        self.segs[pos.seg as usize].direction(pos.s, pos.t, slope)
    }

    /// The slope, dt/ds, at `pos` of a curve heading along `dir` in world space:
    /// the inverse of [`LaneGeometry::direction_at`].
    pub fn slope_toward(&self, pos: LanePos, dir: DVec2) -> f64 {
        self.segs[pos.seg as usize].slope(pos.s, pos.t, dir)
    }

    /// Converts a world position to lane coordinates, searching the whole lane.
    ///
    /// Use this for the first query; afterwards prefer
    /// [`LaneGeometry::world_to_lane_near`]. The result is only meaningful for
    /// points within roughly the lane's width of the centerline, since the lines
    /// of constant `s` can cross further out.
    pub fn world_to_lane(&self, pos: DVec2) -> LanePos {
        let seg = self.nearest_start(pos);
        self.world_to_lane_near(pos, LanePos { s: 0.0, t: 0.0, seg: seg as u32 })
    }

    /// Converts a world position to lane coordinates, starting the search from the
    /// segment of a previous result. Cheap when the point has moved only a little.
    pub fn world_to_lane_near(&self, pos: DVec2, hint: LanePos) -> LanePos {
        let seg = self.find_segment_with_hint(pos, hint.seg as usize);
        let (s, t) = self.segs[seg].world_to_lane(pos);
        LanePos { s, t, seg: seg as u32 }
    }

    /// The points of a body's outline, its `corners` in order round it, that
    /// bound it in this lane's coordinates, each passed to `f`: its corners,
    /// and where its edges cross a line across the lane at a vertex, the
    /// mitre that `s` steps along. Between them `s` and `t` run straight along
    /// each edge, so their least and greatest across the body, and whether
    /// any of it is between the lane's edges, are found at them: where the
    /// lane bends away from a body, the middle of its side is nearer than its
    /// corners, by up to the sagitta of the side across the bend. Projects the
    /// first corner from `hint` and each next one from the last, and returns
    /// the corners projected.
    pub fn each_body_point(
        &self,
        corners: [DVec2; 4],
        hint: LanePos,
        mut f: impl FnMut(LanePos),
    ) -> [LanePos; 4] {
        let mut last = hint;
        let projected = corners.map(|c| {
            last = self.world_to_lane_near(c, last);
            last
        });
        projected.iter().copied().for_each(&mut f);
        for i in 0..4 {
            let j = (i + 1) % 4;
            self.each_crossing(
                (corners[i], projected[i]),
                (corners[j], projected[j]),
                &mut f,
            );
        }
        projected
    }

    /// As [`LaneGeometry::each_body_point`], for any polygon, `points` in order
    /// round it, convex or not: its least and greatest `s` and `t` are found at
    /// the points passed to `f`. Returns the last point projected.
    pub fn each_outline_point(
        &self,
        points: &[DVec2],
        hint: LanePos,
        mut f: impl FnMut(LanePos),
    ) -> LanePos {
        let first = self.world_to_lane_near(points[0], hint);
        let mut last = (points[0], first);
        f(first);
        for &p in &points[1..] {
            let next = (p, self.world_to_lane_near(p, last.1));
            f(next.1);
            self.each_crossing(last, next, &mut f);
            last = next;
        }
        self.each_crossing(last, (points[0], first), &mut f);
        last.1
    }

    /// Where the straight line from `a` to `b`, each given with its
    /// projection, crosses the mitres between them, each passed to `f`: with
    /// its ends, the points along it at which `s` and `t` are least and
    /// greatest, since between them both run straight.
    pub fn each_crossing(
        &self,
        (a, pa): (DVec2, LanePos),
        (b, pb): (DVec2, LanePos),
        mut f: impl FnMut(LanePos),
    ) {
        let (from, to) = (pa.s.min(pb.s), pa.s.max(pb.s));
        let first = self.segs.partition_point(|g| g.cum_s <= from).max(1);
        for (k, seg) in self.segs.iter().enumerate().skip(first) {
            if seg.cum_s >= to {
                break;
            }
            let along = |p: DVec2| {
                let p = p - seg.start;
                seg.dir.dot(p) + seg.dir.perp_dot(p) * seg.adj.0
            };
            let (ga, gb) = (along(a), along(b));
            if (ga < 0.0) == (gb < 0.0) {
                continue;
            }
            let crossing = a + ga / (ga - gb) * (b - a);
            let t = seg.dir.perp_dot(crossing - seg.start);
            f(LanePos { s: seg.cum_s, t, seg: k as u32 });
        }
    }

    /// Where `line` crosses the lane `t` to the left of its centreline, in `s`:
    /// where a point there first comes over it, straight on before the lane's
    /// start or past its end if it crosses there; or none if it never does.
    pub fn crossing_at(&self, line: &crate::network::Line, t: f64) -> Option<f64> {
        let last = self.segs.len() - 1;
        for (i, seg) in self.segs.iter().enumerate() {
            let s1 = if i == last {
                self.length
            } else {
                self.segs[i + 1].cum_s
            };
            let s0 = seg.cum_s;
            let (a, b) = (
                line.short_of(seg.lane_to_world(s0, t)),
                line.short_of(seg.lane_to_world(s1, t)),
            );
            // Over it by the segment's end, or on past the lane's end toward it.
            let crosses = b <= 0.0 && (a > 0.0 || i == 0);
            let beyond = i == last && b > 0.0 && b < a;
            if (crosses || beyond) && a != b {
                // Within rounding of the line at the segment's start, there.
                if a.abs() <= 1e-9 {
                    return Some(s0);
                }
                return Some(s0 + (s1 - s0) * a / (a - b));
            }
        }
        None
    }

    /// `line` as the lane sees it, `s = s_c + k·t`: where it crosses the
    /// centreline and how far along it moves per meter to the left, fitted
    /// across the lane's width where it crosses, so that it is nowhere across
    /// the lane later than the line itself, and exact for a straight lane and
    /// line. None if the line doesn't cross the lane.
    pub fn slanted(&self, line: &crate::network::Line) -> Option<(f64, f64)> {
        let centre = self.crossing_at(line, 0.0)?;
        let pos = self.lane_pos(centre.clamp(0.0, self.length), 0.0);
        let (left, right) = (
            self.half_width(pos, Side::Left),
            -self.half_width(pos, Side::Right),
        );
        let samples: Vec<(f64, f64)> = [right, 0.5 * right, 0.0, 0.5 * left, left]
            .into_iter()
            .filter_map(|t| Some((t, self.crossing_at(line, t)?)))
            .collect();
        let (s_c, k) = fit_before(&samples);
        // Within rounding of the lane's start, as where a lane starts on it.
        Some((if s_c.abs() <= 1e-9 { 0.0 } else { s_c }, k))
    }

    /// Whether `point` is inside the lane's outline: in the quadrilateral of
    /// one of its segments, either way round. [`Outline::contains`] is the
    /// same answer, quicker for many points.
    #[cfg(test)]
    pub(crate) fn contains(&self, point: DVec2) -> bool {
        (0..self.segs.len()).any(|i| in_quad(&self.quad(i), point))
    }

    /// The most a point at most `t` to either side moves per meter along
    /// the lane: each segment's map stretches by `1 + t·k` across it, and
    /// meets the next's on the mitre between them, unless the lane doubles
    /// straight back on itself (see `docs/known-issues.md`).
    pub(crate) fn max_stretch(&self, t: f64) -> f64 {
        self.segs.iter().map(|seg| 1.0 + t.abs() * seg.adj.1.abs()).fold(1.0, f64::max)
    }

    /// Its outline, built once to test many points and outlines against.
    pub(crate) fn pieces_outline(&self) -> Outline<'_> {
        Outline::new(self)
    }

    /// The corners of the quadrilaterals its outline is the union of, one for
    /// each segment (see [`LaneGeometry::contains`]): where its boundary may
    /// bend.
    #[cfg(test)]
    pub(crate) fn quad_corners(&self) -> impl Iterator<Item = DVec2> + '_ {
        (0..self.segs.len()).flat_map(|i| self.quad(i))
    }

    /// How far the left and right edges lie from the centerline at each vertex,
    /// in meters, in the order of [`LaneGeometry::centerline`].
    pub fn half_widths(&self) -> &[[f64; 2]] {
        &self.half_widths
    }

    /// Each vertex's `s`, from the start: where the lane's geometry, piecewise
    /// linear, may change direction or width.
    pub fn vertex_s(&self) -> impl Iterator<Item = f64> + '_ {
        self.segs.iter().map(|s| s.cum_s).chain(std::iter::once(self.length))
    }

    /// The centerline's vertices, as in [`LaneGeometry::vertex_s`].
    pub fn centerline(&self) -> impl Iterator<Item = DVec2> + '_ {
        let seg = (self.segs.len() - 1) as u32;
        let end = self.lane_to_world(LanePos { seg, s: self.length, t: 0.0 });
        self.segs.iter().map(|s| s.start).chain(std::iter::once(end))
    }

    /// The closed outline of the lane: the left edge forwards, then the right edge
    /// backwards, through each vertex's own half-widths.
    pub fn outline(&self) -> impl Iterator<Item = DVec2> + '_ {
        let last = self.segs.len() - 1;
        // The vertices' `s`, and the segment that each lies on, the last one's end
        // on the last segment.
        let vertex = move |i: usize| match i {
            i if i <= last => (i, self.segs[i].cum_s),
            _ => (last, self.length),
        };
        let edge = move |i: usize, e: usize, sign: f64| {
            let (seg, s) = vertex(i);
            self.segs[seg].lane_to_world(s, sign * self.half_widths[i][e])
        };
        let left = (0..=last + 1).map(move |i| edge(i, 0, 1.0));
        let right = (0..=last + 1).rev().map(move |i| edge(i, 1, -1.0));
        left.chain(right)
    }

    /// Where this lane's outline overlaps `other`'s: the stretch of each, in `s`,
    /// from the first overlap to the last, or `None` if they don't overlap. Two
    /// lanes that overlap in several places get the union.
    ///
    /// Each segment's piece of the outline, between its ribs, is a convex
    /// quadrilateral, so every pair of pieces is clipped one against the other.
    /// Pieces that only touch, as neighboring lanes' do along their shared edge,
    /// leave a sliver no thicker than rounding and don't count: an overlap
    /// counts only if it is, on average, at least [`SAME_POINT`] thick. It compares every
    /// pair of segments, so it is for building networks, not for hot paths.
    pub fn overlap(&self, other: &LaneGeometry) -> Option<[Range<f64>; 2]> {
        self.pieces_outline().overlap(&other.pieces_outline()).0
    }

    /// Whether this lane and `other` overlap from where both start until they
    /// part, and never again, as a fork's branches do, or pieces of them cut
    /// where they still overlap: their overlap starts at both starts, and on
    /// each the pieces of its outline overlapping the other's are one unbroken
    /// run from its start. Touching along an edge isn't overlapping, so lanes
    /// from neighbouring lanes, which only touch where they start, aren't; nor,
    /// if they cross, as one turning across the other, is their overlap from
    /// where both start, the turning one taking a little way to cut into the
    /// other.
    pub fn part_from_start(&self, other: &LaneGeometry) -> bool {
        self.pieces_outline().overlap(&other.pieces_outline()).1
    }

    /// Segment `i`'s piece of the outline, between its ribs, counterclockwise from
    /// its rear left corner.
    /// Each segment's piece of its outline, with that piece's bounds.
    fn pieces(&self) -> Vec<Piece> {
        (0..self.segs.len())
            .map(|i| {
                let quad = self.quad(i);
                (quad, bounds(&quad))
            })
            .collect()
    }

    fn quad(&self, i: usize) -> [DVec2; 4] {
        let seg = &self.segs[i];
        let end = self.segs.get(i + 1).map_or(self.length, |next| next.cum_s);
        let corner = |s: f64, vertex: usize, side: Side| {
            let [left, right] = self.half_widths[vertex];
            let t = match side {
                Side::Left => left,
                Side::Right => -right,
            };
            seg.lane_to_world(s, t)
        };
        [
            corner(seg.cum_s, i, Side::Left),
            corner(seg.cum_s, i, Side::Right),
            corner(end, i + 1, Side::Right),
            corner(end, i + 1, Side::Left),
        ]
    }

    /// Where the `i`th segment starts and ends, in `s`.
    /// Which way `t` grows in segment `i`: square across it, to the left.
    pub(crate) fn segment_normal(&self, i: usize) -> DVec2 {
        self.segs[i].dir.perp()
    }

    pub(crate) fn segment_span(&self, i: usize) -> (f64, f64) {
        let end = self.segs.get(i + 1).map_or(self.length, |next| next.cum_s);
        (self.segs[i].cum_s, end)
    }

    /// Its polyline's `i`th vertex, as it was given: its segments' starts,
    /// then its end.
    pub(crate) fn vertex(&self, i: usize) -> DVec2 {
        match self.segs.get(i) {
            Some(seg) => seg.start,
            None => self.centerline().last().expect("a lane has an end"),
        }
    }

    /// How many segments its polyline has.
    pub(crate) fn segment_count(&self) -> usize {
        self.segs.len()
    }

    /// The point `s` along the lane and `t` left of it, on the `i`th segment's
    /// map, extended beyond it if `s` is.
    pub(crate) fn segment_point(&self, i: usize, s: f64, t: f64) -> DVec2 {
        self.segs[i].lane_to_world(s, t)
    }

    /// The last segment whose start is at or before `s`.
    pub(crate) fn seg_index(&self, s: f64) -> usize {
        self.seg_for_s(s)
    }

    /// As [`LaneGeometry::seg_index`], walking from segment `from`: the same
    /// answer, quicker for an `s` near it.
    pub(crate) fn seg_index_from(&self, s: f64, from: usize) -> usize {
        let last = self.segs.len() - 1;
        let mut i = from.min(last);
        while i > 0 && self.segs[i].cum_s > s {
            i -= 1;
        }
        while i < last && self.segs[i + 1].cum_s <= s {
            i += 1;
        }
        i
    }

    /// The last segment whose start is at or before `s`.
    fn seg_for_s(&self, s: f64) -> usize {
        self.segs.partition_point(|g| g.cum_s <= s).saturating_sub(1)
    }

    /// The segment whose start point is closest to `pos`; a starting guess for the walk.
    fn nearest_start(&self, pos: DVec2) -> usize {
        self.segs
            .iter()
            .enumerate()
            .map(|(i, seg)| (i, (pos - seg.start).length_squared()))
            .filter(|(_, d)| !d.is_nan())
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map_or(0, |(i, _)| i)
    }

    /// Walks from `hint` to the segment containing `pos`. Any `hint` is safe.
    fn find_segment_with_hint(&self, pos: DVec2, hint: usize) -> usize {
        let last = self.segs.len() - 1;
        let mut idx = hint.min(last);
        while idx > 0 && !self.segs[idx].test_point(pos) {
            idx -= 1;
        }
        while idx < last && self.segs[idx + 1].test_point(pos) {
            idx += 1;
        }
        idx
    }
}

/// [`LaneGeometry::overlap`] and [`LaneGeometry::part_from_start`] as they
/// were before they shared one pass over pieces built once, culled by runs:
/// what they must still give, bit for bit.
#[cfg(test)]
impl LaneGeometry {
    /// As [`LaneGeometry::overlap`].
    pub(crate) fn overlap_reference(&self, other: &LaneGeometry) -> Option<[Range<f64>; 2]> {
        let mut ranges: Option<[Range<f64>; 2]> = None;
        self.each_overlap_reference(other, |_, s| {
            let ranges = ranges.get_or_insert([s[0]..s[0], s[1]..s[1]]);
            for (range, s) in ranges.iter_mut().zip(s) {
                range.start = range.start.min(s);
                range.end = range.end.max(s);
            }
        });
        ranges
    }

    /// As [`LaneGeometry::part_from_start`].
    pub(crate) fn part_from_start_reference(&self, other: &LaneGeometry) -> bool {
        let (mut mine, mut theirs) = (vec![false; self.segs.len()], vec![false; other.segs.len()]);
        let mut starts = [f64::INFINITY; 2];
        self.each_overlap_reference(other, |[i, j], s| {
            (mine[i], theirs[j]) = (true, true);
            starts = [starts[0].min(s[0]), starts[1].min(s[1])];
        });
        let from_start = |pieces: &[bool]| {
            pieces[0] && pieces.iter().skip_while(|&&overlaps| overlaps).all(|&overlaps| !overlaps)
        };
        starts.iter().all(|&s| s < SAME_POINT) && from_start(&mine) && from_start(&theirs)
    }

    /// As [`Outline::each_overlap`], without culling by runs.
    fn each_overlap_reference(
        &self,
        other: &LaneGeometry,
        mut f: impl FnMut([usize; 2], [f64; 2]),
    ) {
        // Each lane's pieces and their bounds, built once, and the bounds of
        // the whole lane: lanes whose bounds don't touch can't overlap.
        let (mine, theirs) = (self.pieces(), other.pieces());
        let (lo, hi) = enclosing(&mine);
        let (other_lo, other_hi) = enclosing(&theirs);
        if lo.cmpgt(other_hi).any() || other_lo.cmpgt(hi).any() {
            return;
        }
        for (i, (mine, (lo, hi))) in mine.iter().enumerate() {
            for (j, (theirs, (other_lo, other_hi))) in theirs.iter().enumerate() {
                if lo.cmpgt(*other_hi).any() || other_lo.cmpgt(*hi).any() {
                    continue;
                }
                let clipped = clip(mine, theirs);
                // An empty clip has neither area nor perimeter: it doesn't count.
                if area(&clipped) <= SAME_POINT * 0.5 * perimeter(&clipped) {
                    continue;
                }
                for &p in &clipped {
                    let s = [
                        self.segs[i].world_to_lane(p).0.clamp(0.0, self.length),
                        other.segs[j].world_to_lane(p).0.clamp(0.0, other.length),
                    ];
                    f([i, j], s);
                }
            }
        }
    }
}

/// The most a corner is taken to be rounded either side of its vertex, in
/// meters, in bounding how sharply a lane bends (see
/// [`LaneGeometry::derive_curvature`]).
const ROUNDING: f64 = 2.0;

/// How sharply a polyline turns from direction `a` to `b`, both unit vectors:
/// the tangent of half the angle between them, as lanes measure their turns.
fn turn(a: DVec2, b: DVec2) -> f64 {
    a.perp_dot(b).abs() / (1.0 + a.dot(b))
}

/// How far either side of a vertex its corner is taken to be rounded (see
/// [`LaneGeometry::derive_curvature`]), with segments `before` and `after`
/// long either side of it, and `turns` the turns (see [`turn`]) at the
/// segment before's start, at the vertex and at the segment after's end. Each
/// segment is shared between the corners at its ends by how sharply each
/// turns, so neither's rounding runs into the other's, and a corner beside one
/// that doesn't turn, as where a straight is cut in two, takes the whole
/// segment: corners turning alike take half each. At most [`ROUNDING`], and
/// nothing for a corner that doesn't turn.
fn rounding(before: f64, after: f64, turns: [f64; 3]) -> f64 {
    let [start, here, end] = turns;
    if here == 0.0 {
        return 0.0;
    }
    let share = |length: f64, other: f64| length * here / (here + other);
    share(before, start).min(share(after, end)).min(ROUNDING)
}

/// How far apart, in meters, two points can be and still be one: 1 mm. That is
/// far more than floating-point rounding leaves between two computations of
/// one point, as where one lane's end meets another's start, and far less than
/// anyone would see, so comparing against it needs no other tolerance.
pub const SAME_POINT: f64 = 0.001;

/// The length of a polygon's boundary. A sliver's half of it is about its
/// length, so area over that is about its thickness.
fn perimeter(points: &[DVec2]) -> f64 {
    let n = points.len();
    (0..n).map(|i| points[i].distance(points[(i + 1) % n])).sum()
}

/// The corners of the box around a polygon.
/// A segment's piece of a lane's outline, a convex quadrilateral, and its
/// bounds, lowest and highest corner.
type Piece = ([DVec2; 4], (DVec2, DVec2));

/// The bounds enclosing all of `pieces`.
fn enclosing(pieces: &[Piece]) -> (DVec2, DVec2) {
    pieces.iter().fold(
        (DVec2::INFINITY, DVec2::NEG_INFINITY),
        |(lo, hi), (_, (l, h))| (lo.min(*l), hi.max(*h)),
    )
}

fn bounds(points: &[DVec2]) -> (DVec2, DVec2) {
    points.iter().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), &p| {
        (lo.min(p), hi.max(p))
    })
}

/// How far outside an edge, in meters, a point can be and still be on it, for
/// clipping: far more than rounding leaves, as where neighbouring lanes' pieces
/// share an edge, computed for each, and far less than anything else.
const ON_EDGE: f64 = 1e-9;

/// The part of `subject` inside `clip`, a convex polygon wound counterclockwise:
/// Sutherland–Hodgman clipping, one edge of `clip` at a time. A point within
/// [`ON_EDGE`] of an edge is on it, so rounding either side of the edge doesn't
/// make crossings that aren't there.
fn clip(subject: &[DVec2; 4], clip: &[DVec2; 4]) -> ArrayVec<DVec2, 8> {
    let mut out: ArrayVec<DVec2, 8> = subject.iter().copied().collect();
    for (k, &a) in clip.iter().enumerate() {
        let edge = clip[(k + 1) % clip.len()] - a;
        let length = edge.length();
        if length == 0.0 {
            continue;
        }
        // How far inside the edge, in meters.
        let inside = |p: DVec2| edge.perp_dot(p - a) / length;
        let input = std::mem::take(&mut out);
        for (m, &p) in input.iter().enumerate() {
            let q = input[(m + 1) % input.len()];
            let (dp, dq) = (inside(p), inside(q));
            let (p_in, q_in) = (dp >= -ON_EDGE, dq >= -ON_EDGE);
            if p_in {
                out.push(p);
            }
            // Only across the edge from well inside to well outside or back.
            if p_in != q_in && (dp > ON_EDGE || dq > ON_EDGE) {
                out.push(p + (q - p) * (dp / (dp - dq)));
            }
        }
        if out.is_empty() {
            break;
        }
    }
    out
}

/// A polygon's area, by the shoelace formula; positive if wound counterclockwise.
/// Taken about its first point, not the origin, so a tiny polygon far from the
/// origin, as where two pieces' corners meet, isn't given an area of rounding.
fn area(points: &[DVec2]) -> f64 {
    let Some(&o) = points.first() else {
        return 0.0;
    };
    let n = points.len();
    0.5 * (1..n).map(|i| (points[i] - o).perp_dot(points[(i + 1) % n] - o)).sum::<f64>()
}

impl Segment {
    /// Returns `true` if the point lies in front of the start of the segment.
    fn test_point(&self, pos: DVec2) -> bool {
        let Self { start, dir, adj, .. } = *self;
        let x = dir.dot(pos - start);
        let y = dir.perp_dot(pos - start);
        (x + y * adj.0) >= 0.0
    }

    fn world_to_lane(&self, pos: DVec2) -> (f64, f64) {
        let Self { start, dir, cum_s, adj } = *self;
        let x = dir.dot(pos - start);
        let y = dir.perp_dot(pos - start);
        let s = cum_s + (x + y * adj.0) / (1.0 + y * adj.1);
        let t = y;
        (s, t)
    }

    fn lane_to_world(&self, s: f64, t: f64) -> DVec2 {
        let Self { start, dir, cum_s, adj } = *self;
        let y = t;
        let x = (s - cum_s) * (1.0 + y * adj.1) - y * adj.0;
        start + x * dir + y * dir.perp()
    }

    /// The derivative of [`Segment::lane_to_world`] along `s`, with `t`
    /// changing by `slope`, normalized.
    fn direction(&self, s: f64, t: f64, slope: f64) -> DVec2 {
        let Self { dir, cum_s, adj, .. } = *self;
        let dx = (1.0 + t * adj.1) + ((s - cum_s) * adj.1 - adj.0) * slope;
        (dx * dir + slope * dir.perp()).normalize()
    }

    /// The `slope` for which [`Segment::direction`] is `heading`.
    fn slope(&self, s: f64, t: f64, heading: DVec2) -> f64 {
        let Self { dir, cum_s, adj, .. } = *self;
        let (dx, dy) = (dir.dot(heading), dir.perp_dot(heading));
        // dx = ds·(1 + t·k) + dt·((s − c)·k − a₀), and dy = dt.
        let ds = (dx - dy * ((s - cum_s) * adj.1 - adj.0)) / (1.0 + t * adj.1);
        dy / ds
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use proptest::prelude::*;
    use proptest::sample::Index;

    const WIDTH: f64 = 3.5;
    const EPS: f64 = 1e-9;

    /// A lane `WIDTH` wide, centered on `points`.
    fn lane(points: &[DVec2]) -> Result<LaneGeometry, LaneError> {
        LaneGeometry::new(points, &vec![[0.5 * WIDTH; 2]; points.len()])
    }

    #[test]
    fn a_body_s_outline_points_bound_it_exactly_where_corners_alone_do_not() {
        // A quarter turn left of 30 m radius, sampled to 1 cm of sagitta, and
        // a kink of 20° between long segments; bodies of a car and a bus beside
        // and across each, square to it and turned a little either way.
        let arc: Vec<DVec2> = (0..=31)
            .map(|i| {
                let a = std::f64::consts::FRAC_PI_2 * i as f64 / 31.0;
                30.0 * DVec2::new(a.sin(), 1.0 - a.cos())
            })
            .collect();
        let kink = [
            DVec2::new(-30.0, 0.0),
            DVec2::ZERO,
            30.0 * DVec2::from_angle(0.35),
        ];
        let mut bulge: f64 = 0.0;
        for points in [&arc[..], &kink[..]] {
            let lane = lane(points).unwrap();
            for (length, width) in [(4.6, 1.9), (12.0, 2.5)] {
                for s in [8.0, 15.0, 22.0] {
                    for t in [-4.0, -2.4, 0.0, 2.4, 4.0] {
                        for turn in [-0.1, 0.0, 0.1] {
                            let at = lane.lane_pos(s, t);
                            let centre = lane.lane_to_world(at);
                            let along = lane.tangent_at(at).rotate(DVec2::from_angle(turn));
                            let (half, side) = (0.5 * length * along, 0.5 * width * along.perp());
                            let corners = [
                                centre - half + side,
                                centre - half - side,
                                centre + half - side,
                                centre + half + side,
                            ];
                            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                            let projected = lane.each_body_point(corners, at, |p| {
                                (lo, hi) = (lo.min(p.t), hi.max(p.t));
                            });
                            // Every millimetre of every edge, which can't be
                            // nearer or further than the points found, and
                            // comes within a millimetre of them.
                            let (mut dense_lo, mut dense_hi) = (f64::INFINITY, f64::NEG_INFINITY);
                            let mut hint = at;
                            for k in 0..4 {
                                let (a, b) = (corners[k], corners[(k + 1) % 4]);
                                let n = (a.distance(b) / 1e-3).ceil() as usize;
                                for j in 0..=n {
                                    hint = lane
                                        .world_to_lane_near(a.lerp(b, j as f64 / n as f64), hint);
                                    (dense_lo, dense_hi) =
                                        (dense_lo.min(hint.t), dense_hi.max(hint.t));
                                }
                            }
                            let case = format!("{length} m at {s}, {t} across, turned {turn}");
                            assert!(
                                lo <= dense_lo + EPS && dense_lo <= lo + 1e-3,
                                "{case}: least {lo} against {dense_lo}"
                            );
                            assert!(
                                hi >= dense_hi - EPS && dense_hi >= hi - 1e-3,
                                "{case}: greatest {hi} against {dense_hi}"
                            );
                            // Both bends turn left, so their outside is on the
                            // right, where the nearest point has the greatest `t`.
                            let corner_hi =
                                projected.iter().fold(f64::NEG_INFINITY, |m, p| m.max(p.t));
                            if t < 0.0 {
                                bulge = bulge.max(hi - corner_hi);
                            }
                        }
                    }
                }
            }
        }
        // The bus's side beside the outside of the bend, its middle nearer
        // than its corners by about the sagitta of 12 m across 30 m.
        assert!(bulge > 0.5, "the middle came no nearer than {bulge} m");
    }

    #[test]
    fn lanes_part_from_their_start_only_where_they_start_together_and_never_meet_again() {
        let p = DVec2::new;
        let straight = lane(&[p(0.0, 0.0), p(0.0, 50.0)]).unwrap();
        let parts = |other: &LaneGeometry| {
            let (one, other_way) = (
                straight.part_from_start(other),
                other.part_from_start(&straight),
            );
            assert_eq!(one, other_way, "either way round");
            one
        };
        // A fork's branch, bearing away.
        assert!(parts(&lane(&[p(0.0, 0.0), p(-5.5, 20.0)]).unwrap()));
        // One bearing 5 m away, then coming back to run on a lane's width
        // beside it: its centreline closes in again, but it only touches.
        let beside = [
            (0.0, 0.0),
            (-2.0, 8.0),
            (-4.5, 16.0),
            (-5.0, 22.0),
            (-4.0, 30.0),
            (-3.5, 38.0),
            (-3.5, 50.0),
        ];
        assert!(parts(&lane(&beside.map(|(x, y)| p(x, y))).unwrap()));
        // One bearing away, then turning back across it.
        let mut across: Vec<DVec2> = [(0.0, 0.0), (-2.0, 8.0), (-4.5, 16.0), (-5.0, 22.0)]
            .map(|(x, y)| p(x, y))
            .to_vec();
        across.extend((1..=9).map(|i| {
            let angle = std::f64::consts::PI - std::f64::consts::FRAC_PI_2 * i as f64 / 9.0;
            p(0.0, 22.0) + 5.0 * DVec2::from_angle(angle)
        }));
        across.push(p(20.0, 27.0));
        assert!(!parts(&lane(&across).unwrap()));
        // One crossing it partway along, starting elsewhere.
        assert!(!parts(&lane(&[p(-20.0, 20.0), p(20.0, 20.0)]).unwrap()));
        // One from a start beside it, touching it there, turning across it.
        let mut turning = vec![p(-3.5, 0.0)];
        turning.extend((1..=9).map(|i| {
            let angle = std::f64::consts::PI - std::f64::consts::FRAC_PI_2 * i as f64 / 9.0;
            p(6.5, 0.0) + 10.0 * DVec2::from_angle(angle)
        }));
        turning.push(p(30.0, 10.0));
        assert!(!parts(&lane(&turning).unwrap()));
        // Pieces of a lane splitting in two, cut where the two still overlap:
        // they start partly overlapping, and part.
        let left = lane(&[p(-0.5, 0.0), p(-1.75, 10.0), p(-1.75, 20.0)]).unwrap();
        let right = lane(&[p(0.5, 0.0), p(1.75, 10.0), p(1.75, 20.0)]).unwrap();
        assert!(left.part_from_start(&right) && right.part_from_start(&left));
    }

    fn arb_lane() -> impl Strategy<Value = LaneGeometry> {
        prop::collection::vec((0.5f64..5.0, -0.5f64..0.5), 1..20).prop_filter_map(
            "lane folds",
            |steps| {
                let mut p = DVec2::new(100.0, -50.0);
                let mut heading = 0.3f64;
                let mut pts = vec![p];
                for (len, turn) in steps {
                    heading += turn;
                    p += len * DVec2::from_angle(heading);
                    pts.push(p);
                }
                lane(&pts).ok()
            },
        )
    }

    /// A lane position inside segment `i`, from unit parameters.
    fn pos_in(lane: &LaneGeometry, i: usize, u: f64, v: f64) -> LanePos {
        let s0 = lane.segs[i].cum_s;
        let s1 = lane.segs.get(i + 1).map_or(lane.length, |s| s.cum_s);
        LanePos { s: s0 + u * (s1 - s0), t: v * 0.5 * WIDTH, seg: i as u32 }
    }

    proptest! {
        #[test]
        fn direction_is_the_derivative_of_position(
            lane in arb_lane(), seg in any::<Index>(), u in 0.01f64..0.99, v in -1.0f64..1.0,
            slope in -0.2f64..0.2,
        ) {
            let i = seg.index(lane.segs.len());
            let at = pos_in(&lane, i, u, v);
            let h = 1e-6;
            let ahead = LanePos { s: at.s + h, t: at.t + slope * h, seg: at.seg };
            let diff = (lane.lane_to_world(ahead) - lane.lane_to_world(at)) / h;
            let dir = lane.direction_at(at, slope);
            prop_assert!((dir - diff.normalize()).length() < 1e-6, "{dir} vs {diff}");
            prop_assert!((lane.slope_toward(at, dir) - slope).abs() < 1e-9);
        }

        #[test]
        fn round_trip(lane in arb_lane(), seg in any::<Index>(), u in 0.0f64..1.0, v in -1.0f64..1.0) {
            let i = seg.index(lane.segs.len());
            let c = pos_in(&lane, i, u, v);
            let (s, t) = lane.segs[i].world_to_lane(lane.segs[i].lane_to_world(c.s, c.t));
            prop_assert!((s - c.s).abs() < EPS && (t - c.t).abs() < EPS);
        }

        #[test]
        fn public_lane_to_world_picks_the_right_segment(
            lane in arb_lane(), seg in any::<Index>(), u in 0.0f64..1.0, v in -1.0f64..1.0,
        ) {
            let i = seg.index(lane.segs.len());
            let c = pos_in(&lane, i, u, v);
            let expected = lane.segs[i].lane_to_world(c.s, c.t);
            prop_assert!(lane.lane_to_world(lane.lane_pos(c.s, c.t)).distance(expected) < EPS);
        }

        #[test]
        fn ribs_are_continuous(lane in arb_lane(), rib in any::<Index>(), v in -1.0f64..1.0) {
            prop_assume!(lane.segs.len() > 1);
            let i = 1 + rib.index(lane.segs.len() - 1);
            let (s, t) = (lane.segs[i].cum_s, v * 0.5 * WIDTH);
            let a = lane.segs[i - 1].lane_to_world(s, t);
            let b = lane.segs[i].lane_to_world(s, t);
            prop_assert!(a.distance(b) < EPS);
        }

        #[test]
        fn near_query_is_consistent_for_any_hint(
            lane in arb_lane(), seg in any::<Index>(), offset in -2i64..=2,
            u in 0.0f64..1.0, v in -1.0f64..1.0,
        ) {
            let i = seg.index(lane.segs.len());
            let c = pos_in(&lane, i, u, v);
            let p = lane.segs[i].lane_to_world(c.s, c.t);
            let hint = LanePos { s: 0.0, t: 0.0, seg: (i as i64 + offset).max(0) as u32 };
            let got = lane.world_to_lane_near(p, hint);
            prop_assert!((got.s - c.s).abs() < EPS && (got.t - c.t).abs() < EPS);
        }

        #[test]
        fn full_search_agrees_with_hinted_search(
            lane in arb_lane(), seg in any::<Index>(), u in 0.0f64..1.0, v in -1.0f64..1.0,
        ) {
            let i = seg.index(lane.segs.len());
            let c = pos_in(&lane, i, u, v);
            let p = lane.segs[i].lane_to_world(c.s, c.t);
            let got = lane.world_to_lane(p);
            prop_assert!((got.s - c.s).abs() < EPS && (got.t - c.t).abs() < EPS);
        }
    }

    #[test]
    fn centerline_s_is_arc_length() {
        let pts = [DVec2::ZERO, DVec2::new(8.0, 0.0), DVec2::new(16.0, 0.5)];
        let lane = lane(&pts).unwrap();
        let p = DVec2::new(12.0, 0.25); // midway along the second chord
        let c = lane.world_to_lane(p);
        let expected_s = 8.0 + DVec2::new(4.0, 0.25).length();
        assert!((c.s - expected_s).abs() < EPS);
        assert!(c.t.abs() < EPS);
    }

    #[test]
    fn centerline_iterator_matches_input() {
        let pts = [DVec2::ZERO, DVec2::new(8.0, 0.0), DVec2::new(16.0, 0.5)];
        let lane = lane(&pts).unwrap();
        let got: Vec<_> = lane.centerline().collect();
        assert_eq!(got.len(), pts.len());
        for (a, b) in got.iter().zip(pts) {
            assert!(a.distance(b) < EPS);
        }
        assert!((lane.length() - (8.0 + DVec2::new(8.0, 0.5).length())).abs() < EPS);
    }

    #[test]
    fn tangent_follows_segments() {
        // A bend of about 0.3 rad (~17°), within MAX_TURN.
        let step = DVec2::new(7.642, 2.364);
        let bend = step.normalize();
        let pts = [
            DVec2::ZERO,
            DVec2::new(8.0, 0.0),
            DVec2::new(8.0, 0.0) + step,
        ];
        let lane = lane(&pts).unwrap();
        assert!(lane.tangent_at(lane.lane_pos(4.0, 0.0)).distance(DVec2::X) < EPS);
        assert!(lane.tangent_at(lane.lane_pos(12.0, 0.0)).distance(bend) < EPS);
    }

    #[test]
    fn errors_report_where() {
        assert_eq!(
            lane(&[DVec2::ZERO, DVec2::ZERO]).unwrap_err(),
            LaneError::TooFewPoints
        );
        let hairpin = [DVec2::ZERO, DVec2::new(5.0, 0.0), DVec2::new(5.0, 5.0)];
        assert_eq!(
            lane(&hairpin).unwrap_err(),
            LaneError::TurnTooSharp { vertex: 1 }
        );
    }

    #[test]
    fn each_side_has_its_own_half_width_varying_along_the_lane() {
        // 10 m straight: 1 m to the left and 2 m to the right at the start, 3 m
        // and 4 m at the end.
        let pts = [DVec2::ZERO, DVec2::new(10.0, 0.0)];
        let lane = LaneGeometry::new(&pts, &[[1.0, 2.0], [3.0, 4.0]]).unwrap();
        let pos = lane.lane_pos(5.0, 0.0);
        assert!((lane.half_width(pos, Side::Left) - 2.0).abs() < EPS);
        assert!((lane.half_width(pos, Side::Right) - 3.0).abs() < EPS);
        assert!(lane.between_edges(lane.lane_pos(5.0, 1.9)));
        assert!(!lane.between_edges(lane.lane_pos(5.0, 2.1)));
        assert!(lane.between_edges(lane.lane_pos(5.0, -2.9)));
        assert!(!lane.between_edges(lane.lane_pos(5.0, -3.1)));
        let outline: Vec<_> = lane.outline().collect();
        let expected = [(0.0, 1.0), (10.0, 3.0), (10.0, -4.0), (0.0, -2.0)];
        assert_eq!(outline.len(), expected.len());
        for (got, (x, y)) in outline.iter().zip(expected) {
            assert!(got.distance(DVec2::new(x, y)) < EPS, "{got}");
        }
    }

    #[test]
    fn a_lane_too_wide_on_the_inside_of_a_bend_folds() {
        // A 0.3 rad bend to the left over 2 m segments: lines of constant `s` meet
        // about 13 m inside it, so a lane that wide on the left folds, however
        // narrow on the right, and one that wide on the right doesn't.
        let bend = DVec2::from_angle(0.3);
        let pts = [
            DVec2::ZERO,
            DVec2::new(2.0, 0.0),
            DVec2::new(2.0, 0.0) + 2.0 * bend,
        ];
        assert!(LaneGeometry::new(&pts, &[[0.1, 14.0]; 3]).is_ok());
        assert_eq!(
            LaneGeometry::new(&pts, &[[14.0, 0.1]; 3]).unwrap_err(),
            LaneError::Folds { segment: 0 }
        );
    }

    /// Everything about a lane's geometry, as raw bits.
    #[cfg(feature = "serde")]
    fn bits(lane: &LaneGeometry) -> Vec<u64> {
        let mut out = vec![lane.length.to_bits()];
        for seg in &lane.segs {
            let Segment { start, dir, cum_s, adj } = *seg;
            out.extend([start.x, start.y, dir.x, dir.y, cum_s, adj.0, adj.1].map(f64::to_bits));
        }
        out.extend(lane.half_widths.iter().flatten().map(|w| w.to_bits()));
        out
    }

    #[test]
    fn points_as_good_as_the_same_are_one_and_the_lane_ends_where_asked() {
        let lane = LaneGeometry::new(
            &[
                DVec2::ZERO,
                DVec2::new(0.5 * SAME_POINT, 0.0),
                DVec2::new(10.0, 0.0),
                DVec2::new(20.0 - 0.5 * SAME_POINT, 0.0),
                DVec2::new(20.0, 0.0),
            ],
            &[[1.75; 2], [1.0; 2], [1.75; 2], [1.0; 2], [2.0; 2]],
        )
        .unwrap();
        let points: Vec<_> = lane.centerline().collect();
        assert_eq!(points.len(), 3);
        assert_eq!(points[0], DVec2::ZERO);
        assert!(points[2].distance(DVec2::new(20.0, 0.0)) < EPS);
        assert_eq!(lane.half_widths(), [[1.75; 2], [1.75; 2], [2.0; 2]]);
    }

    #[cfg(feature = "serde")]
    proptest! {
        #[test]
        fn it_reads_back_exactly(lane in arb_lane()) {
            let json = serde_json::to_string(&lane).unwrap();
            let read: LaneGeometry = serde_json::from_str(&json).unwrap();
            prop_assert_eq!(bits(&read), bits(&lane));
        }
    }
}

/// A line `s = s_c + k·t` through `samples`, each `(t, s)`, fitted through
/// the outermost two and moved back until none is before it: `(s_c, k)`.
pub(crate) fn fit_before(samples: &[(f64, f64)]) -> (f64, f64) {
    let k = slope_through(samples);
    let s_c = samples.iter().map(|&(t, s)| s - k * t).fold(f64::INFINITY, f64::min);
    (s_c, k)
}

/// As [`fit_before`], moved on until none is after it.
pub(crate) fn fit_after(samples: &[(f64, f64)]) -> (f64, f64) {
    let k = slope_through(samples);
    let s_c = samples.iter().map(|&(t, s)| s - k * t).fold(f64::NEG_INFINITY, f64::max);
    (s_c, k)
}

/// The slope through the outermost two of `samples`, each `(t, s)`, at most
/// [`STEEPEST`]: 0 with fewer than two.
fn slope_through(samples: &[(f64, f64)]) -> f64 {
    let lo = samples.iter().copied().reduce(|a, b| if b.0 < a.0 { b } else { a });
    let hi = samples.iter().copied().reduce(|a, b| if b.0 > a.0 { b } else { a });
    match (lo, hi) {
        (Some(lo), Some(hi)) if hi.0 - lo.0 > 1e-9 => {
            ((hi.1 - lo.1) / (hi.0 - lo.0)).clamp(-STEEPEST, STEEPEST)
        }
        _ => 0.0,
    }
}

/// The steepest a slanted line may be, in meters along a lane per meter
/// across: about 80° from square.
const STEEPEST: f64 = 5.7;

/// A lane's outline as the union of its segments' quadrilaterals, each with
/// its bounds, and the bounds of each run of [`Outline::RUN`] of them, built
/// once to test against many times (see [`LaneGeometry::pieces_outline`]).
pub(crate) struct Outline<'a> {
    lane: &'a LaneGeometry,
    pieces: Vec<Piece>,
    runs: Vec<(DVec2, DVec2)>,
}

impl<'a> Outline<'a> {
    /// How many pieces a run has, but for the last.
    const RUN: usize = 8;

    /// How far beyond a piece's bounds a point is still tested against it.
    const MARGIN: f64 = SAME_POINT;

    fn new(lane: &'a LaneGeometry) -> Self {
        let pieces = lane.pieces();
        let runs = pieces.chunks(Self::RUN).map(enclosing).collect();
        Self { lane, pieces, runs }
    }

    /// The lane it is the outline of.
    pub(crate) fn lane(&self) -> &'a LaneGeometry {
        self.lane
    }

    /// The corners of its pieces, as [`LaneGeometry::quad_corners`] gives
    /// them.
    pub(crate) fn corners(&self) -> impl Iterator<Item = DVec2> + '_ {
        self.pieces.iter().flat_map(|(quad, _)| *quad)
    }

    /// Where it overlaps `other`, as [`LaneGeometry::overlap`] tells it, and
    /// whether they part from their start, as
    /// [`LaneGeometry::part_from_start`] does, from one pass over the pairs
    /// of their pieces.
    pub(crate) fn overlap(&self, other: &Outline) -> (Option<[Range<f64>; 2]>, bool) {
        let mut ranges: Option<[Range<f64>; 2]> = None;
        let (mut mine, mut theirs) = (
            vec![false; self.pieces.len()],
            vec![false; other.pieces.len()],
        );
        self.each_overlap(other, |[i, j], s| {
            (mine[i], theirs[j]) = (true, true);
            let ranges = ranges.get_or_insert([s[0]..s[0], s[1]..s[1]]);
            for (range, s) in ranges.iter_mut().zip(s) {
                range.start = range.start.min(s);
                range.end = range.end.max(s);
            }
        });
        let from_start = |pieces: &[bool]| {
            pieces[0] && pieces.iter().skip_while(|&&overlaps| overlaps).all(|&overlaps| !overlaps)
        };
        let parts = ranges
            .as_ref()
            .is_some_and(|[a, b]| a.start < SAME_POINT && b.start < SAME_POINT)
            && from_start(&mine)
            && from_start(&theirs);
        (ranges, parts)
    }

    /// Calls `f` with each point of each overlap between one of its pieces
    /// and one of `other`'s, in order of its pieces, then of `other`'s: the
    /// two pieces' indices, and the point's `s` along each lane. An overlap
    /// thinner on average than [`SAME_POINT`] doesn't count. Pieces whose
    /// bounds, or whose runs' bounds, don't touch can't overlap.
    fn each_overlap(&self, other: &Outline, mut f: impl FnMut([usize; 2], [f64; 2])) {
        let (lane, other_lane) = (self.lane, other.lane);
        let apart = |(lo, hi): &(DVec2, DVec2), (other_lo, other_hi): &(DVec2, DVec2)| {
            lo.cmpgt(*other_hi).any() || other_lo.cmpgt(*hi).any()
        };
        for (i, (mine, bounds)) in self.pieces.iter().enumerate() {
            let runs = other.runs.iter().zip(other.pieces.chunks(Self::RUN));
            for (k, (run, theirs)) in runs.enumerate() {
                if apart(bounds, run) {
                    continue;
                }
                for (j, (theirs, other_bounds)) in theirs.iter().enumerate() {
                    if apart(bounds, other_bounds) {
                        continue;
                    }
                    let clipped = clip(mine, theirs);
                    // An empty clip has neither area nor perimeter: it doesn't count.
                    if area(&clipped) <= SAME_POINT * 0.5 * perimeter(&clipped) {
                        continue;
                    }
                    let j = k * Self::RUN + j;
                    for &p in &clipped {
                        let s = [
                            lane.segs[i].world_to_lane(p).0.clamp(0.0, lane.length),
                            other_lane.segs[j].world_to_lane(p).0.clamp(0.0, other_lane.length),
                        ];
                        f([i, j], s);
                    }
                }
            }
        }
    }

    /// Whether `point` is inside the outline, as [`LaneGeometry::contains`]
    /// tells it, bit for bit, testing only the pieces whose bounds, and their
    /// run's, widened by [`Outline::MARGIN`], hold it. A piece of a lane is
    /// convex and as wide as the lane, so a point further than that outside
    /// its bounds is outside one of its edges and inside another by far more
    /// than rounding, and [`in_quad`] finds it outside too: skipping it
    /// changes nothing.
    pub(crate) fn contains(&self, point: DVec2) -> bool {
        let margin = DVec2::splat(Self::MARGIN);
        let near = |(lo, hi): &(DVec2, DVec2)| {
            point.cmpge(*lo - margin).all() && point.cmple(*hi + margin).all()
        };
        self.runs.iter().zip(self.pieces.chunks(Self::RUN)).any(|(run, pieces)| {
            near(run) && pieces.iter().any(|(quad, bounds)| near(bounds) && in_quad(quad, point))
        })
    }

    /// Its pieces whose bounds, widened as [`Outline::contains`] widens
    /// them, come within `radius` of `point`: for any point that near it,
    /// [`Outline::contains`] gives the same answer as for the whole outline.
    pub(crate) fn around(&self, point: DVec2, radius: f64) -> Outline<'a> {
        let pieces: Vec<Piece> = self
            .pieces
            .iter()
            .filter(|(_, bounds)| distance(point, bounds) <= radius)
            .copied()
            .collect();
        let runs = pieces.chunks(Self::RUN).map(enclosing).collect();
        Outline { lane: self.lane, pieces, runs }
    }

    /// How far `point` is from the nearest piece's bounds, widened as
    /// [`Outline::contains`] widens them: 0 within them. Any point nearer
    /// `point` than this is outside the outline.
    pub(crate) fn clearance(&self, point: DVec2) -> f64 {
        let mut nearest = f64::INFINITY;
        for (run, pieces) in self.runs.iter().zip(self.pieces.chunks(Self::RUN)) {
            // No piece is nearer than its run.
            if distance(point, run) < nearest {
                for (_, bounds) in pieces {
                    nearest = nearest.min(distance(point, bounds));
                }
            }
        }
        nearest
    }
}

/// How far `point` is from `bounds`, widened by [`Outline::MARGIN`]: 0
/// within them.
fn distance(point: DVec2, (lo, hi): &(DVec2, DVec2)) -> f64 {
    let margin = DVec2::splat(Outline::MARGIN);
    (*lo - margin - point).max(point - *hi - margin).max(DVec2::ZERO).length()
}

/// Whether `point` is inside the convex quadrilateral `quad`, either way round.
fn in_quad(quad: &[DVec2; 4], point: DVec2) -> bool {
    let sides = (0..4).map(|k| (quad[(k + 1) % 4] - quad[k]).perp_dot(point - quad[k]));
    let (mut pos, mut neg) = (false, false);
    for side in sides {
        pos |= side > 0.0;
        neg |= side < 0.0;
    }
    !(pos && neg)
}

#[cfg(test)]
mod slanted_test {
    use super::*;
    use crate::network::{Lane, Line, RoadId};

    /// A line through `point` at `skew` from square across a lane running east.
    fn line(point: DVec2, skew: f64) -> Line {
        Line { point, normal: -DVec2::from_angle(skew) }
    }

    #[test]
    fn a_skewed_line_across_a_straight_lane_is_exact() {
        let lane = Lane::new(&[DVec2::ZERO, DVec2::new(100.0, 0.0)], 3.5, 10.0, RoadId(0)).unwrap();
        let skew = 30f64.to_radians();
        let (s, k) = lane.geometry().slanted(&line(DVec2::new(50.0, 0.0), skew)).unwrap();
        // Crossing the centreline 50 m along, and `t` to the left, `t · tan 30°`
        // sooner.
        assert!(
            (s - 50.0).abs() < 1e-9 && (k + skew.tan()).abs() < 1e-9,
            "{s}, {k}"
        );
        let beside = Line { point: DVec2::new(0.0, 10.0), normal: DVec2::new(0.0, -1.0) };
        assert_eq!(lane.geometry().slanted(&beside), None);
    }

    #[test]
    fn a_line_across_a_curved_lane_is_nowhere_later_than_the_line() {
        // A quarter circle of radius 20 m, 3.5 m wide, and a line across it at
        // 20° from square, through its centreline halfway round.
        let points: Vec<DVec2> = (0..=40)
            .map(|i| 20.0 * DVec2::from_angle(i as f64 / 40.0 * std::f64::consts::FRAC_PI_2))
            .collect();
        let lane = Lane::new(&points, 3.5, 10.0, RoadId(0)).unwrap();
        let geometry = lane.geometry();
        let mid = geometry.lane_pos(0.5 * geometry.length(), 0.0);
        let normal = -DVec2::from_angle(20f64.to_radians()).rotate(geometry.tangent_at(mid));
        let across = Line { point: geometry.lane_to_world(mid), normal };
        let (s, k) = geometry.slanted(&across).unwrap();
        for i in 0..=20 {
            let t = -1.75 + 3.5 * i as f64 / 20.0;
            let actual = geometry.crossing_at(&across, t).unwrap();
            assert!(
                s + k * t <= actual + 1e-9,
                "{} after {actual} at {t}",
                s + k * t
            );
        }
    }
}
