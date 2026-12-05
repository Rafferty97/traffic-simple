//! What to draw for a road network: road and intersection surfaces, and lane
//! markings.
//!
//! Drawn from the network's description, sampled at a tolerance of the
//! caller's choosing, not from the simulation's lanes, so how finely roads are
//! drawn is independent of how finely they are simulated.

use glam::DVec2;
use traffic_sim::{SAME_POINT, Side};

use crate::ends::{self, end_line};
use crate::intersection::{Meeting, Resolved, Sign, arrows, hook, per_connection};
use crate::path::sample_bezier;
use crate::{Buffer, CompileError, Network, RoadId, RoadLane, cuts};

/// A road network's drawable geometry, in world meters.
#[derive(Clone, Debug)]
pub struct RenderGeometry {
    /// Each carriageway's surface, between the outermost edges of a run of
    /// lanes side by side.
    pub roads: Vec<Strip>,
    /// Each intersection's surface, counterclockwise: the mouths of the roads
    /// that meet there, joined by curbs. Not convex, but every point of it can
    /// see its centroid, so it can be drawn as a fan from there.
    pub intersections: Vec<Vec<DVec2>>,
    /// Every painted line.
    pub markings: Vec<Marking>,
    /// Every turn arrow.
    pub arrows: Vec<Arrow>,
    /// Which side traffic keeps to, which way its U-turn arrows turn back.
    pub drives_on: Side,
    /// How its [`MarkingStyle::Centre`] lines are painted.
    pub centre_lines: CentreLines,
}

/// How the lines between lanes running opposite ways side by side are
/// painted (see [`Network::centre_lines`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum CentreLines {
    /// One line.
    #[default]
    Single,
    /// Two solid lines side by side, either side of where the lanes meet, as
    /// Australia paints a centre line not to be crossed.
    Double,
}

/// Nothing to draw, for traffic keeping left.
impl Default for RenderGeometry {
    fn default() -> Self {
        Self {
            roads: Vec::new(),
            intersections: Vec::new(),
            markings: Vec::new(),
            arrows: Vec::new(),
            drives_on: Side::Left,
            centre_lines: CentreLines::Single,
        }
    }
}

/// A surface between two edges, vertex for vertex: drawn as quads between
/// consecutive pairs.
#[derive(Clone, Debug, Default)]
pub struct Strip {
    /// Its left edge.
    pub left: Vec<DVec2>,
    /// Its right edge, a vertex for each of the left's.
    pub right: Vec<DVec2>,
}

/// A painted line.
#[derive(Clone, Debug)]
pub struct Marking {
    /// Along its middle.
    pub points: Vec<DVec2>,
    /// How it is painted.
    pub style: MarkingStyle,
    /// For a line across a lane, a stop line or a give-way line, the way the
    /// lane runs there, a unit vector, toward the line: its ends are painted
    /// along it, as the lane's edges run, so a line skewed across its lane is
    /// a parallelogram, not a rectangle. `None` for any other line.
    pub heading: Option<DVec2>,
}

/// A turn arrow painted on a lane coming into an intersection, saying which
/// ways it goes on: at least one of them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arrow {
    /// Where its lane's centre crosses its stop line, where the lane comes
    /// in: the arrow is painted back from there, a road end's arrows with
    /// their bases lined up, which is how far back is for whatever draws
    /// them, as it knows how long each glyph is.
    pub pos: DVec2,
    /// The road end it is on: the same for every arrow there, so they can
    /// be lined up.
    pub end: u32,
    /// The way the lane runs there, in radians counterclockwise from +x.
    pub heading: f64,
    /// Turning left.
    pub left: bool,
    /// Going straight on.
    pub straight: bool,
    /// Turning right.
    pub right: bool,
    /// Turning back, to the far side: the right, driving on the left, as
    /// [`RenderGeometry::drives_on`] says.
    pub u_turn: bool,
}

/// How a painted line is painted, and so what it means.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MarkingStyle {
    /// Between lanes going the same way: changing lanes is allowed.
    Dashed,
    /// Between lanes going the same way, approaching the line across them
    /// where they come into an intersection: changing lanes is discouraged.
    Solid,
    /// A road's outer edge, or an intersection's curb.
    Edge,
    /// Between lanes going opposite ways.
    Centre,
    /// Across a lane where it comes into an intersection: a stop line, or a
    /// signal's, its points along where vehicles stop, running so that they
    /// come to it from its right, where it is painted, its far edge on them.
    Stop,
    /// Across a lane where it comes into an intersection: a give-way line,
    /// dashed, its points as a stop line's.
    GiveWay,
    /// A keep-clear zone's outline, closed, or one of its diagonal hatches.
    KeepClear,
    /// A solid line with flat ends, as a hook turn's box's sides are, their
    /// ends on its stop line's far edge.
    Box,
}

/// How far inside a related road's surface a marking has to be for it to be
/// left out, in meters: lines along its edge, as two roads' outer edges are
/// once they have merged, stay.
const INSIDE: f64 = 0.05;

/// How far short of a line across the lanes coming into an intersection, a
/// stop line, a give-way line or a signal's, the lines along those lanes end,
/// in meters: so their square ends don't stick out beyond a line skewed
/// across them, nor their painted width beyond its edge.
const SHORT_OF_LINES: f64 = 0.05;

/// How far, in meters, the edge of a lane overlapping a marked one, beyond
/// the marked lane's own edge, must be from it before the marked lane's
/// dashes are drawn there: so where a bay eases out of the lane, they start
/// once it is clear of the bay's edge line, and where a lane eases in over
/// it, stop before they run along that lane's edge line, rather than the two
/// lines lying over each other.
const CLEARANCE: f64 = 0.5;

/// What to draw for `net`, its curves sampled to within `tolerance` meters.
/// Where roads on the same ground overlap, as where they merge or fork, each
/// road's markings stop where they run onto the other's surface, as a merge's
/// inner edge lines end where the roads meet; roads at other grades keep
/// theirs. What is wrong with the network is drawn as it is compiled, what is
/// at fault left out or as by default, and [`compile`](crate::compile) warns of
/// it.
pub fn render(net: &Network, tolerance: f64) -> Result<RenderGeometry, CompileError> {
    // Each road's surfaces, one for each lane, and markings.
    let mut roads: Vec<(Vec<Strip>, Vec<Marking>)> = Vec::new();
    // Each road's keep-clear zones, drawn over its markings and never joined
    // with them.
    let mut zones: Vec<Marking> = Vec::new();
    let resolved = Resolved::new(net, &mut Vec::new())?;
    // Whether each road's start and end have lines across their lanes coming in.
    let mut lined_ends = vec![[false; 2]; net.roads().len()];
    for x in 0..net.intersections().len() {
        for ((road, _), _) in lined(net, &resolved, x) {
            let meeting =
                resolved.meetings[x].iter().find(|m| m.road == road).expect("one of its roads");
            lined_ends[road.index()][usize::from(meeting.at_end)] = true;
        }
    }
    for (r, road) in net.roads().iter().enumerate() {
        // Each end's line, start then end, where its lanes end, and the lanes
        // coming in's stop lines, where they are set back from it.
        let end_lines = [false, true].map(|at_end| end_line(road, at_end, 0.0).line);
        let stop_lines = [false, true].map(|at_end| {
            resolved.road_ends[r][usize::from(at_end)]
                .as_ref()
                .filter(|end| end.set_back > 0.0)
                .map(|end| end_line(road, at_end, end.set_back).line)
        });
        // Brings `points`, along the reference line, to its ends' lines.
        let to_ends = |points: &mut Vec<DVec2>, from_start: bool, to_end: bool| {
            if from_start {
                ends::reach(points, &end_lines[0], false, true);
            }
            if to_end {
                ends::reach(points, &end_lines[1], true, true);
            }
        };
        // Its buffers that can be drawn: compiling warns of the rest.
        let buffers: Vec<&Buffer> = road.buffers.iter().filter(|b| b.is_valid()).collect();
        let eases: Vec<f64> = (road.lanes().flat_map(|(lane, _)| lane.vertices(tolerance)))
            .chain(buffers.iter().flat_map(|buffer| buffer.vertices(tolerance)))
            .chain(crate::keep_clear::vertices(net, r))
            .collect();
        let line = road
            .path
            .sample(tolerance, &eases)
            .map_err(|error| CompileError::Path { road: net.road_at(r), error })?;
        let lanes: Vec<(&RoadLane, bool)> = road.lanes().collect();
        // Each lane's edges at each vertex, right then left of the path.
        let edges: Vec<Vec<[f64; 2]>> = lanes
            .iter()
            .map(|&(lane, reverse)| line.s.iter().map(|&s| lane.edges(s, reverse)).collect())
            .collect();
        let edge =
            |i: usize, side: usize| -> Vec<f64> { edges[i].iter().map(|e| e[side]).collect() };
        // Each buffer's edges at each vertex, as the lanes'.
        let buffer_edges: Vec<Vec<[f64; 2]>> = buffers
            .iter()
            .map(|buffer| line.s.iter().map(|&s| buffer.edges(s)).collect())
            .collect();
        let strip = |edges: &[[f64; 2]]| {
            let [mut left, mut right] =
                [1, 0].map(|side| line.offset(&edges.iter().map(|e| e[side]).collect::<Vec<_>>()));
            to_ends(&mut left, true, true);
            to_ends(&mut right, true, true);
            Strip { left, right }
        };
        let strips = edges.iter().chain(&buffer_edges).map(|edges| strip(edges)).collect();
        let mut markings = Vec::new();
        for i in 0..lanes.len() {
            for side in [0, 1] {
                // Each segment's line, if it has one, by its middle.
                let styles: Vec<Option<MarkingStyle>> = (0..line.points.len() - 1)
                    .map(|k| {
                        let mid = |j: usize| -> [f64; 2] {
                            let [a, b] = [edges[j][k], edges[j][k + 1]];
                            [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]
                        };
                        let at = mid(i)[side];
                        let others = (0..lanes.len()).filter(|&j| j != i);
                        let others = others.map(|j| (j, mid(j), lanes[j].1, lanes[j].0.marked));
                        // Beside a buffer, solid along it.
                        let buffered = buffer_edges.iter().any(|edges| {
                            let [a, b] = [edges[k], edges[k + 1]];
                            (0.5 * (a[1 - side] + b[1 - side]) - at).abs() < SAME_POINT
                        });
                        match buffered {
                            true => Some(MarkingStyle::Solid),
                            false => style(at, side, lanes[i].1, lanes[i].0.marked, i, others),
                        }
                    })
                    .collect();
                let offsets = edge(i, side);
                let points = line.offset(&offsets);
                let mut k = 0;
                while k < styles.len() {
                    let Some(style) = styles[k] else {
                        k += 1;
                        continue;
                    };
                    let end = (k..styles.len())
                        .find(|&j| styles[j] != Some(style))
                        .unwrap_or(styles.len());
                    let mut marked = points[k..=end].to_vec();
                    to_ends(&mut marked, k == 0, end == styles.len());
                    // Between lanes coming in, and between them and those going
                    // out, only as far as their stop line.
                    let reverse = lanes[i].1;
                    let stops = |e: usize| match style {
                        MarkingStyle::Dashed => reverse != (e == 1),
                        MarkingStyle::Centre => true,
                        _ => false,
                    };
                    for (e, stop) in stop_lines.iter().enumerate() {
                        if let (Some(stop), true) = (stop, stops(e)) {
                            ends::reach(&mut marked, stop, e == 1, false);
                        }
                    }
                    // Pulled back from a line across the lanes coming in, so
                    // its end doesn't stick out beyond it.
                    let reaches = [k == 0, end == styles.len()];
                    for e in (0..2).filter(|&e| reaches[e] && lined_ends[r][e] && stops(e)) {
                        let length = polyline_length(&marked);
                        marked = match e {
                            0 => cut_at(&marked, SHORT_OF_LINES).1,
                            _ => cut_at(&marked, length - SHORT_OF_LINES).0,
                        };
                    }
                    // Between lanes coming in, solid for a stretch before the
                    // line across them, where there is one and it runs to it.
                    let solid = (style == MarkingStyle::Dashed)
                        .then(|| {
                            (0..2).find(|&e| reverse != (e == 1) && lined_ends[r][e] && reaches[e])
                        })
                        .flatten()
                        .and_then(|e| Some((e, resolved.road_ends[r][e].as_ref()?.solid)));
                    match solid {
                        Some((e, meters)) if meters > 0.0 => {
                            let length = polyline_length(&marked);
                            let pieces = match e {
                                0 => {
                                    let (solid, dashed) = cut_at(&marked, meters);
                                    [(solid, MarkingStyle::Solid), (dashed, style)]
                                }
                                _ => {
                                    let (dashed, solid) = cut_at(&marked, length - meters);
                                    [(dashed, style), (solid, MarkingStyle::Solid)]
                                }
                            };
                            let pieces =
                                pieces.into_iter().filter(|(p, _)| polyline_length(p) > 0.0);
                            markings.extend(pieces.map(|(points, style)| Marking {
                                points,
                                style,
                                heading: None,
                            }));
                        }
                        _ => markings.push(Marking { points: marked, style, heading: None }),
                    }
                    k = end;
                }
            }
        }
        // Each buffer's edges where no lane is beside it, as the road's edge.
        for buffer in &buffer_edges {
            for side in [0, 1] {
                let mid =
                    |e: &[[f64; 2]], k: usize, side: usize| 0.5 * (e[k][side] + e[k + 1][side]);
                let bare: Vec<bool> = (0..line.points.len() - 1)
                    .map(|k| {
                        let at = mid(buffer, k, side);
                        !edges.iter().any(|lane| (mid(lane, k, 1 - side) - at).abs() < SAME_POINT)
                    })
                    .collect();
                let points = line.offset(&buffer.iter().map(|e| e[side]).collect::<Vec<_>>());
                let mut k = 0;
                while k < bare.len() {
                    if !bare[k] {
                        k += 1;
                        continue;
                    }
                    let end = (k..bare.len()).find(|&j| !bare[j]).unwrap_or(bare.len());
                    let mut marked = points[k..=end].to_vec();
                    to_ends(&mut marked, k == 0, end == bare.len());
                    let style = MarkingStyle::Edge;
                    markings.push(Marking { points: marked, style, heading: None });
                    k = end;
                }
            }
        }
        zones.extend(crate::keep_clear::markings(net, r, &line));
        roads.push((strips, markings));
    }
    // Each road's markings, but where they are on a related road's surface.
    let mut out = RenderGeometry {
        drives_on: net.drives_on,
        centre_lines: net.centre_lines,
        ..RenderGeometry::default()
    };
    let related = cuts::related(net);
    let others = |r: usize| {
        related
            .iter()
            .filter_map(move |&[a, b]| match (a == r, b == r) {
                (true, false) => Some(b),
                (false, true) => Some(a),
                _ => None,
            })
            .filter(|&q| q < roads.len())
    };
    for (r, (_, markings)) in roads.iter().enumerate() {
        for marking in markings {
            let mut pieces = vec![marking.points.clone()];
            for q in others(r) {
                for strip in &roads[q].0 {
                    let area: Vec<DVec2> =
                        strip.left.iter().chain(strip.right.iter().rev()).copied().collect();
                    pieces = pieces.iter().flat_map(|line| outside(line, &area)).collect();
                }
            }
            let style = marking.style;
            out.markings.extend(pieces.into_iter().map(|points| Marking {
                points,
                style,
                heading: None,
            }));
        }
    }
    out.markings = joined(std::mem::take(&mut out.markings));
    out.markings.extend(zones);
    out.roads = roads.into_iter().flat_map(|(strips, _)| strips).collect();
    for (x, meetings) in resolved.meetings.iter().enumerate() {
        // Nothing, where no roads meet.
        if meetings.is_empty() {
            continue;
        }
        let (surface, curbs) = intersection_surface(net, meetings, tolerance);
        out.intersections.push(surface);
        out.markings.extend(curbs.into_iter().map(|points| Marking {
            points,
            style: MarkingStyle::Edge,
            heading: None,
        }));
        out.markings.extend(lines(net, &resolved, x));
        out.arrows.extend(arrows(net, &resolved, x, &mut Vec::new()));
        hook_boxes(net, &resolved, x, &mut out);
    }
    Ok(out)
}

/// How wide a hook turn's box is, in meters: a little narrower than a lane.
const HOOK_BOX_WIDTH: f64 = 3.2;
/// How far back from its line a hook turn's box's sides run, in meters.
const HOOK_BOX_LENGTH: f64 = 7.0;

/// Intersection `x`'s hook turns' boxes, as Melbourne's are painted: a stop
/// line across each bay on its line, two lines back from it either side, and
/// a turn arrow inside toward the far side, its tip short of the line as an
/// approach lane's is, on an end of its own, not lined up with any road's.
fn hook_boxes(net: &Network, resolved: &Resolved, x: usize, out: &mut RenderGeometry) {
    let far = net.drives_on.opposite();
    for (k, (approach, bay)) in hook::described(net, resolved, x).iter().enumerate() {
        let (at, dir) = (approach.bay_line(bay), approach.dir);
        let side = 0.5 * HOOK_BOX_WIDTH * dir.perp();
        // Traffic comes to it from its right.
        out.markings.push(Marking {
            points: vec![at + side, at - side],
            style: MarkingStyle::Stop,
            heading: Some(dir),
        });
        for edge in [side, -side] {
            let points = vec![at + edge, at + edge - HOOK_BOX_LENGTH * dir];
            out.markings.push(Marking { points, style: MarkingStyle::Box, heading: None });
        }
        out.arrows.push(Arrow {
            pos: at,
            end: u32::MAX - (1000 * x + k) as u32,
            heading: dir.to_angle(),
            left: far == Side::Left,
            straight: false,
            right: far == Side::Right,
            u_turn: false,
        });
    }
}

/// The lines across intersection `x`'s lanes coming in, at their ends, where
/// their connections have signs or signals: a give-way line where all of
/// them have give-way signs, and a solid line where any has a stop sign or a
/// signal. Each is along its road's stop line, running so that traffic comes
/// to it from its right, the side it is painted on.
fn lines(net: &Network, resolved: &Resolved, x: usize) -> Vec<Marking> {
    let mut out = Vec::new();
    for ((road, lane), sign) in lined(net, resolved, x) {
        let meeting =
            resolved.meetings[x].iter().find(|m| m.road == road).expect("one of its roads");
        let description = &net.roads()[road.index()];
        let end = resolved.road_ends[road.index()][usize::from(meeting.at_end)].as_ref();
        let set_back = end.expect("it meets the intersection there").set_back;
        // Along its stop line, across the lane there.
        let stop = end_line(description, meeting.at_end, set_back);
        let (road_lane, reverse) = description.lanes().nth(lane).expect("it has the lane");
        let length = description.path.length();
        let s = if meeting.at_end {
            length - set_back
        } else {
            set_back
        };
        let mut points = road_lane.edges(s, reverse).map(|t| stop.at(t)).to_vec();
        // Its normal points back, toward the traffic coming in.
        if (points[points.len() - 1] - points[0]).perp().dot(stop.line.normal) > 0.0 {
            points.reverse();
        }
        let style = match sign {
            Sign::GiveWay => MarkingStyle::GiveWay,
            Sign::Stop => MarkingStyle::Stop,
        };
        // Its lane comes in along its road's way at its end, or back against it
        // at its start.
        let heading = if meeting.at_end {
            stop.tangent
        } else {
            -stop.tangent
        };
        out.push(Marking { points, style, heading: Some(heading) });
    }
    out
}

/// A lane coming into an intersection: its road, and its index there.
type LaneIn = (RoadId, usize);

/// Intersection `x`'s lanes coming in with a line across them, each by its
/// road and index there, and the line: a stop line where any of its
/// connections has a stop sign or a signal, and otherwise a give-way line.
fn lined(net: &Network, resolved: &Resolved, x: usize) -> Vec<(LaneIn, Sign)> {
    let intersection = &net.intersections()[x];
    let connections = &resolved.connections[x];
    // Compiling warns of connections it hasn't.
    let unheard = &mut Vec::new();
    let signs = intersection.signs.iter().map(|s| (&s.connections[..], Some(s.sign)));
    let mut signs = per_connection(connections.len(), None, signs, x, unheard);
    // A signal's line is drawn as a stop line is.
    let signals = intersection.movements.iter().map(|m| (&m.connections[..], true));
    let signalled = per_connection(connections.len(), false, signals, x, unheard);
    for (sign, signalled) in signs.iter_mut().zip(signalled) {
        if signalled {
            *sign = Some(Sign::Stop);
        }
    }
    // Each lane coming in with a sign, and the strongest of its signs.
    let mut lanes: Vec<(LaneIn, Sign)> = Vec::new();
    for (connection, sign) in connections.iter().zip(signs) {
        let (Some((from, _)), Some(sign)) = (*connection, sign) else {
            continue;
        };
        match lanes.iter_mut().find(|(lane, _)| *lane == from) {
            Some((_, strongest)) => {
                if sign == Sign::Stop {
                    *strongest = Sign::Stop;
                }
            }
            None => lanes.push((from, sign)),
        }
    }
    lanes
}

/// Where a road meets an intersection: its corners, left and right as seen
/// facing into the intersection, and that direction.
struct Mouth {
    left: DVec2,
    right: DVec2,
    inward: DVec2,
}

/// The surface of an intersection, its roads meeting it as `meetings` has
/// them, and its edge lines, its curves sampled to
/// within `tolerance`: around the mouths of the roads that meet there,
/// counterclockwise, joined corner to corner by cubic Béziers that carry on
/// along each road's outer edge and turn out along the next one's; and across
/// each gap between a road's lanes at its mouth, as a median's, joining the
/// edge lines either side of it.
fn intersection_surface(
    net: &Network,
    meetings: &[Meeting],
    tolerance: f64,
) -> (Vec<DVec2>, Vec<Vec<DVec2>>) {
    let mut lines = Vec::new();
    let mut mouths: Vec<Mouth> = meetings
        .iter()
        .map(|meeting| {
            let road = &net.roads()[meeting.road.index()];
            let s = if meeting.at_end {
                road.path.length()
            } else {
                0.0
            };
            let (_, dir) = road.path.pose(s).expect("its ends are along it");
            let end = end_line(road, meeting.at_end, 0.0);
            let across = |t: f64| end.at(t);
            // Its lanes' and its buffers' edges there, right then left of its
            // path, from right to left: a line across each gap between them.
            let buffers = road.buffers.iter().filter(|b| b.is_valid()).map(|b| b.edges(s));
            let mut edges: Vec<[f64; 2]> =
                road.lanes().map(|(lane, rev)| lane.edges(s, rev)).chain(buffers).collect();
            edges.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let mut reach = edges[0][1];
            for &[right, left] in &edges[1..] {
                if right > reach + SAME_POINT {
                    lines.push(vec![across(reach), across(right)]);
                }
                reach = reach.max(left);
            }
            // Its outermost edges.
            let [right, left] = [edges[0][0], reach].map(across);
            match meeting.at_end {
                true => Mouth { left, right, inward: dir },
                false => Mouth { left: right, right: left, inward: -dir },
            }
        })
        .collect();
    let centre = mouths.iter().map(|m| m.left + m.right).sum::<DVec2>() / (2 * mouths.len()) as f64;
    let angle = |m: &Mouth| (0.5 * (m.left + m.right) - centre).to_angle();
    mouths.sort_by(|a, b| angle(a).total_cmp(&angle(b)));
    let mut surface = Vec::new();
    for (i, mouth) in mouths.iter().enumerate() {
        let next = &mouths[(i + 1) % mouths.len()];
        surface.extend([mouth.left, mouth.right]);
        let (p0, p3) = (mouth.right, next.left);
        let reach = p0.distance(p3) / 3.0;
        let (curb, _) = sample_bezier(
            vec![p0, p0 + reach * mouth.inward, p3 + reach * next.inward, p3],
            tolerance,
        );
        surface.extend(&curb[1..curb.len() - 1]);
        lines.push(curb);
    }
    (surface, lines)
}

/// How long `points` is, along it.
fn polyline_length(points: &[DVec2]) -> f64 {
    points.windows(2).map(|w| w[0].distance(w[1])).sum()
}

/// `points` cut `d` meters along it: the stretch before and the stretch after,
/// each empty where there is none.
fn cut_at(points: &[DVec2], d: f64) -> (Vec<DVec2>, Vec<DVec2>) {
    if d <= 0.0 {
        return (Vec::new(), points.to_vec());
    }
    let mut along = 0.0;
    for (k, w) in points.windows(2).enumerate() {
        let length = w[0].distance(w[1]);
        if along + length > d {
            let at = w[0].lerp(w[1], (d - along) / length);
            let before = points[..=k].iter().copied().chain([at]).collect();
            let after = [at].into_iter().chain(points[k + 1..].iter().copied()).collect();
            return (before, after);
        }
        along += length;
    }
    (points.to_vec(), Vec::new())
}

/// `markings` with each that ends where just one other of its style starts,
/// that one starting nowhere else's end, joined into one: as one road's lines
/// run on into the next's across a join, so dashes keep their step there
/// rather than starting again. Where lines fork or meet, they stay apart, and
/// a line that would join itself, round a ring, stays open.
fn joined(markings: Vec<Marking>) -> Vec<Marking> {
    let first = |m: &Marking| m.points[0];
    let last = |m: &Marking| m.points[m.points.len() - 1];
    let n = markings.len();
    let meets = |a: usize, b: usize| {
        a != b
            && markings[a].style == markings[b].style
            && last(&markings[a]).distance(first(&markings[b])) < SAME_POINT
    };
    // What each runs on into, if just one, and that one from just it.
    let next: Vec<Option<usize>> = (0..n)
        .map(|a| {
            let mut onto = (0..n).filter(|&b| meets(a, b));
            let (Some(b), None) = (onto.next(), onto.next()) else {
                return None;
            };
            let from_just_a = (0..n).filter(|&c| meets(c, b)).count() == 1;
            from_just_a.then_some(b)
        })
        .collect();
    let mut has_previous = vec![false; n];
    for &b in next.iter().flatten() {
        has_previous[b] = true;
    }
    // Each chain from where it starts, or, round a loop, from its lowest.
    let mut used = vec![false; n];
    let mut out = Vec::new();
    let starts = (0..n).filter(|&a| !has_previous[a]).chain(0..n);
    for start in starts {
        if used[start] {
            continue;
        }
        let mut chain = markings[start].clone();
        used[start] = true;
        let mut at = start;
        while let Some(b) = next[at] {
            if used[b] {
                break;
            }
            chain.points.extend(&markings[b].points[1..]);
            used[b] = true;
            at = b;
        }
        out.push(chain);
    }
    out
}

/// The line along a lane's edge `at`, an offset from the road's path, on its
/// right (`side` 0) or left (1), on a lane running in `reverse` or not, and
/// `marked` or not, the `i`th of its road, beside its road's other lanes, each
/// with its index, its edges, whether it runs in reverse and whether it is
/// marked. Where it is inside another lane, as where two converge, none, as
/// at a zipper, unless it is marked, when it is dashed, as between lanes side
/// by side, so the other lane reads as ending or as a bay opening off it, but
/// for where the other's edge beyond it is within [`CLEARANCE`] of it; a
/// line between them where it touches another beside it, dashed between lanes
/// running the same way and a centre line between opposite ones, drawn by the
/// lane on the right, or by the marked one if only one is, so that it runs on
/// into the marked lane's line along where they overlap; and an edge line
/// elsewhere, drawn once where two lanes' edges coincide.
fn style(
    at: f64,
    side: usize,
    reverse: bool,
    marked: bool,
    i: usize,
    others: impl Iterator<Item = (usize, [f64; 2], bool, bool)>,
) -> Option<MarkingStyle> {
    let mut edge = Some(MarkingStyle::Edge);
    let mut inside = false;
    // Whether an edge beyond it, of a lane it is inside, is too near it.
    let mut crowded = false;
    for (j, [right, left], other_reverse, other_marked) in others {
        if right + SAME_POINT < at && at < left - SAME_POINT {
            inside = true;
            let beyond = match side {
                0 => at - right,
                _ => left - at,
            };
            crowded |= beyond < CLEARANCE;
            continue;
        }
        // Touching it, it beyond the edge.
        let beyond = match side {
            0 => (left - at).abs() < SAME_POINT && right < at - SAME_POINT,
            _ => (right - at).abs() < SAME_POINT && left > at + SAME_POINT,
        };
        if beyond {
            // Drawn by the lane on the right, this one if it's on the left
            // side of the other, or by the marked one if only one is.
            let draws = match (marked, other_marked) {
                (true, false) => true,
                (false, true) => false,
                _ => side == 1,
            };
            return match (draws, reverse == other_reverse) {
                (false, _) => None,
                (true, true) => Some(MarkingStyle::Dashed),
                (true, false) => Some(MarkingStyle::Centre),
            };
        }
        // The same edge as one before it.
        if j < i && ([right, left][side] - at).abs() < SAME_POINT {
            edge = None;
        }
    }
    match (inside, marked && !crowded) {
        (true, true) => Some(MarkingStyle::Dashed),
        (true, false) => None,
        (false, _) => edge,
    }
}

/// The stretches of `line` not inside the polygon `area` by more than
/// [`INSIDE`]: it is split wherever it crosses the polygon's edges, and each
/// piece kept or left out by its middle. A stretch along the polygon's edge,
/// within [`INSIDE`] of it, goes as the stretch before it did, or at the
/// line's start as the stretch after it: so the outer edges of two roads
/// merging run on to where they meet, and of two forking start where they
/// part, while an inner edge that goes inside the other road doesn't reappear
/// along its far side.
fn outside(line: &[DVec2], area: &[DVec2]) -> Vec<Vec<DVec2>> {
    let edges = || area.iter().zip(area.iter().cycle().skip(1));
    // Each piece, and whether it is kept, if it isn't along the edge.
    let mut pieces: Vec<(DVec2, DVec2, Option<bool>)> = Vec::new();
    for w in line.windows(2) {
        let (p, d) = (w[0], w[1] - w[0]);
        // Where along it it crosses the polygon's edges.
        let mut ts = vec![0.0, 1.0];
        for (&a, &b) in edges() {
            let e = b - a;
            let denom = d.perp_dot(e);
            if denom.abs() < 1e-12 {
                continue;
            }
            let t = (a - p).perp_dot(e) / denom;
            let u = (a - p).perp_dot(d) / denom;
            if (0.0..=1.0).contains(&u) && t > 0.0 && t < 1.0 {
                ts.push(t);
            }
        }
        ts.sort_by(f64::total_cmp);
        for t in ts.windows(2) {
            let (from, to) = (p + t[0] * d, p + t[1] * d);
            let mid = 0.5 * (from + to);
            let kept = match boundary_distance(area, mid) <= INSIDE {
                true => None,
                false => Some(!contains(area, mid)),
            };
            pieces.push((from, to, kept));
        }
    }
    let first = pieces.iter().find_map(|p| p.2).unwrap_or(true);
    let mut out: Vec<Vec<DVec2>> = Vec::new();
    let mut run: Vec<DVec2> = Vec::new();
    let mut last = first;
    for (from, to, kept) in pieces {
        last = kept.unwrap_or(last);
        match last {
            true => {
                if run.is_empty() {
                    run.push(from);
                }
                run.push(to);
            }
            false => {
                if run.len() > 1 {
                    out.push(std::mem::take(&mut run));
                }
                run.clear();
            }
        }
    }
    if run.len() > 1 {
        out.push(run);
    }
    out
}

/// Whether `point` is inside the polygon `area`, by the even-odd rule.
fn contains(area: &[DVec2], point: DVec2) -> bool {
    let mut inside = false;
    for (&a, &b) in area.iter().zip(area.iter().cycle().skip(1)) {
        if (a.y > point.y) != (b.y > point.y) {
            let x = a.x + (point.y - a.y) / (b.y - a.y) * (b.x - a.x);
            if point.x < x {
                inside = !inside;
            }
        }
    }
    inside
}

/// How far `point` is from the polygon `area`'s edges.
fn boundary_distance(area: &[DVec2], point: DVec2) -> f64 {
    area.iter()
        .zip(area.iter().cycle().skip(1))
        .map(|(&a, &b)| {
            let e = b - a;
            let t = ((point - a).dot(e) / e.length_squared().max(1e-18)).clamp(0.0, 1.0);
            point.distance(a + t * e)
        })
        .fold(f64::MAX, f64::min)
}

#[cfg(test)]
mod test {
    use glam::DVec2;
    use traffic_sim::Side;

    use super::*;
    use crate::{Path, Road, Station, kmh};

    fn lane(offset: f64) -> RoadLane {
        RoadLane::new(offset, 3.5)
    }

    /// How many lines of each style it has: centre, dashed and edge.
    fn styles(geometry: &RenderGeometry) -> [usize; 3] {
        let count = |style| geometry.markings.iter().filter(|m| m.style == style).count();
        [
            count(MarkingStyle::Centre),
            count(MarkingStyle::Dashed),
            count(MarkingStyle::Edge),
        ]
    }

    #[test]
    fn a_two_way_road_has_a_centre_line_and_dashes_between_lanes_the_same_way() {
        let mut net = Network::new(Side::Left);
        net.add_road(Road {
            path: Path::new(DVec2::ZERO).line_to(DVec2::new(100.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-1.75), lane(-5.25)],
            reverse: vec![lane(1.75)],
        });
        let geometry = render(&net, 0.01).unwrap();
        // A surface for each lane, together from 3.5 m left of the path to
        // 7 m right of it.
        assert_eq!(geometry.roads.len(), 3);
        let ys = geometry.roads.iter().flat_map(|r| r.left.iter().chain(&r.right)).map(|p| p.y);
        let (lo, hi) = ys.fold((f64::MAX, f64::MIN), |(lo, hi), y| (lo.min(y), hi.max(y)));
        assert_eq!((lo, hi), (-7.0, 3.5));
        assert_eq!(styles(&geometry), [1, 1, 2]);
        let line = |style| geometry.markings.iter().find(|m| m.style == style).unwrap();
        assert_eq!(line(MarkingStyle::Centre).points[0].y, 0.0);
        assert_eq!(line(MarkingStyle::Dashed).points[0].y, -3.5);
    }

    #[test]
    fn lanes_apart_are_carriageways_of_their_own() {
        let mut net = Network::new(Side::Left);
        net.add_road(Road {
            path: Path::new(DVec2::ZERO).line_to(DVec2::new(100.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-3.0)],
            reverse: vec![lane(3.0)],
        });
        let geometry = render(&net, 0.01).unwrap();
        assert_eq!(geometry.roads.len(), 2);
        assert_eq!(styles(&geometry), [0, 0, 4]);
    }

    /// A road whose outer lane eases in over its inner one, from 100 m to
    /// 180 m along, until the two are one, the inner one `marked` or not.
    fn converging_with(marked: bool) -> Network {
        easing(marked, [-5.25, -1.75])
    }

    /// A road whose outer lane eases from offset `from` to `to` from 100 m to
    /// 180 m along, beside its inner one at -1.75, that one `marked` or not.
    fn easing(marked: bool, [from, to]: [f64; 2]) -> Network {
        let mut net = Network::new(Side::Left);
        let easing = RoadLane::through(vec![
            Station::new(100.0, from, 3.5),
            Station::new(180.0, to, 3.5),
        ]);
        let inner = RoadLane { marked, ..lane(-1.75) };
        net.add_road(Road {
            path: Path::new(DVec2::ZERO).line_to(DVec2::new(200.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![inner, easing],
            reverse: vec![],
        });
        net
    }

    fn converging() -> Network {
        converging_with(false)
    }

    #[test]
    fn a_marked_lane_keeps_its_line_where_another_eases_over_it() {
        let geometry = render(&converging_with(true), 0.005).unwrap();
        // Dashed along the inner lane's edge, one line from the road's start,
        // where the two are side by side, nearly to where the outer one covers
        // it: the outer lane reads as ending.
        let dashed: Vec<_> =
            geometry.markings.iter().filter(|m| m.style == MarkingStyle::Dashed).collect();
        assert_eq!(dashed.len(), 1);
        let line = &dashed[0].points;
        assert!(line.iter().all(|p| p.y == -3.5), "{line:?}");
        let (start, end) = (line[0].x, line[line.len() - 1].x);
        // Up to where the other's outer edge, the road's edge line, comes
        // within the clearance of it: past 7/8 of the way across, smoothstep's
        // 0.857 at 78% of the taper's length.
        assert!(
            start == 0.0 && (end - 162.5).abs() < 1.0,
            "{start} to {end}"
        );
    }

    #[test]
    fn a_marked_lane_s_line_starts_once_a_lane_easing_out_of_it_is_clear() {
        // As a bay: easing out of the inner lane, from on it to beside it.
        let geometry = render(&easing(true, [-1.75, -5.25]), 0.005).unwrap();
        let dashed: Vec<_> =
            geometry.markings.iter().filter(|m| m.style == MarkingStyle::Dashed).collect();
        assert_eq!(dashed.len(), 1);
        let line = &dashed[0].points;
        let (start, end) = (line[0].x, line[line.len() - 1].x);
        // From where the bay's outer edge is clear of it, as above the other way
        // round, to the road's end beside it.
        assert!(
            (start - 117.5).abs() < 1.0 && end == 200.0,
            "{start} to {end}"
        );
    }

    #[test]
    fn lanes_converging_in_a_road_have_no_line_between_them_where_they_overlap() {
        let geometry = render(&converging(), 0.005).unwrap();
        for marking in &geometry.markings {
            assert!(!runs_inside(&geometry, marking), "{:?}", marking.points);
        }
        // Dashed between them while they are side by side, and no more.
        let dashed: Vec<_> =
            geometry.markings.iter().filter(|m| m.style == MarkingStyle::Dashed).collect();
        assert_eq!(dashed.len(), 1);
        let end = dashed[0].points.last().unwrap();
        assert!((end.x - 100.0).abs() < 1.0 && end.y == -3.5, "{end}");
        // The edges either side run all the way.
        let reach = |y: f64| {
            geometry
                .markings
                .iter()
                .any(|m| m.style == MarkingStyle::Edge && m.points[0].y == y)
        };
        assert!(reach(0.0) && reach(-7.0));
    }

    /// Two one-lane roads curving together from 60 m apart to meet end on,
    /// joined to a third: related, as they join a road in common.
    fn merging(joined: bool) -> Network {
        let mut net = Network::new(Side::Left);
        let p = DVec2::new;
        let one_lane = |path| Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0)],
            reverse: vec![],
        };
        let curve_in =
            |y: f64| Path::new(p(0.0, y)).cubic_to(p(75.0, y), p(75.0, 0.0), p(150.0, 0.0));
        let north = net.add_road(one_lane(curve_in(30.0)));
        let south = net.add_road(one_lane(curve_in(-30.0)));
        let merged = net.add_road(one_lane(Path::new(p(150.0, 0.0)).line_to(p(250.0, 0.0))));
        if joined {
            net.join(north, merged);
            net.join(south, merged);
        }
        net
    }

    /// Whether a line drawn is somewhere well inside a road's surface.
    fn runs_inside(geometry: &RenderGeometry, marking: &Marking) -> bool {
        geometry.roads.iter().any(|strip| {
            let area: Vec<DVec2> =
                strip.left.iter().chain(strip.right.iter().rev()).copied().collect();
            marking.points.windows(2).any(|w| {
                let mid = 0.5 * (w[0] + w[1]);
                contains(&area, mid) && boundary_distance(&area, mid) > 2.0 * INSIDE
            })
        })
    }

    #[test]
    fn a_road_s_lines_run_on_unbroken_into_the_next_s_across_a_join() {
        // One path, sliced into two roads of two lanes, joined.
        let p = DVec2::new;
        let path = Path::new(p(0.0, 0.0)).line_to(p(100.0, 0.0)).cubic_to(
            p(150.0, 0.0),
            p(200.0, 50.0),
            p(200.0, 100.0),
        );
        let mut net = Network::new(Side::Left);
        let mut road = |path: Path| {
            net.add_road(Road {
                path,
                speed_limit: kmh(60.0),
                skew: Default::default(),
                buffers: vec![],
                forward: vec![lane(-1.75), lane(-5.25)],
                reverse: vec![],
            })
        };
        let (a, b) = (
            road(path.slice(0.0, 130.0)),
            road(path.slice(130.0, path.length())),
        );
        net.join(a, b);
        let geometry = render(&net, 0.005).unwrap();
        // One dashed line between the lanes, and an edge either side, each the
        // whole way.
        assert_eq!(styles(&geometry), [0, 1, 2]);
        let end = path.pose(path.length()).unwrap().0;
        for marking in &geometry.markings {
            assert!(marking.points[0].x.abs() < 1e-9, "{:?}", marking.points[0]);
            let last = *marking.points.last().unwrap();
            assert!((last.x - end.x).abs() < 7.5 && last.y > 99.9, "{last}");
        }
    }

    #[test]
    fn where_roads_merge_their_inner_edges_end_where_they_meet() {
        let geometry = render(&merging(true), 0.005).unwrap();
        assert_eq!(
            geometry.markings.len(),
            4,
            "the outer edges run on into the merged road's, the inner ones shortened"
        );
        for marking in &geometry.markings {
            assert!(!runs_inside(&geometry, marking), "{:?}", marking.points);
        }
        // The outer edges run on unbroken through where the roads meet to the
        // merged road's end, the inner ones stop short, at the gore.
        let ends: Vec<DVec2> =
            geometry.markings.iter().map(|m| *m.points.last().unwrap()).collect();
        let at = |y: f64| ends.iter().any(|e| e.distance(DVec2::new(250.0, y)) < 1e-6);
        assert!(at(1.75) && at(-1.75), "{ends:?}");
        assert!(ends.iter().filter(|e| e.x < 140.0).count() == 2, "{ends:?}");
    }

    #[test]
    fn where_roads_fork_their_inner_edges_start_where_they_part() {
        // The merge the other way round: one road forking into two.
        let mut net = Network::new(Side::Left);
        let p = DVec2::new;
        let one_lane = |path| Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0)],
            reverse: vec![],
        };
        let branch =
            |y: f64| Path::new(p(100.0, 0.0)).cubic_to(p(175.0, 0.0), p(175.0, y), p(250.0, y));
        let before = net.add_road(one_lane(Path::new(p(0.0, 0.0)).line_to(p(100.0, 0.0))));
        for y in [30.0, -30.0] {
            let to = net.add_road(one_lane(branch(y)));
            net.join(before, to);
        }
        let geometry = render(&net, 0.005).unwrap();
        // The road's edges run on unbroken into the branches' outer ones.
        assert_eq!(geometry.markings.len(), 4);
        for marking in &geometry.markings {
            assert!(!runs_inside(&geometry, marking), "{:?}", marking.points);
        }
        let starts: Vec<DVec2> = geometry.markings.iter().map(|m| m.points[0]).collect();
        let at = |y: f64| starts.iter().any(|e| e.distance(DVec2::new(0.0, y)) < 1e-6);
        assert!(at(1.75) && at(-1.75), "{starts:?}");
        assert!(
            starts.iter().filter(|e| e.x > 110.0).count() == 2,
            "{starts:?}"
        );
    }

    #[test]
    fn roads_unrelated_where_they_overlap_keep_their_lines() {
        let geometry = render(&merging(false), 0.005).unwrap();
        assert_eq!(geometry.markings.len(), 6);
        // Each runs on over the other.
        let inside = geometry.markings.iter().filter(|m| runs_inside(&geometry, m)).count();
        assert_eq!(inside, 2);
    }

    #[test]
    fn drawing_is_sampled_at_its_own_tolerance() {
        let mut net = Network::new(Side::Left);
        let k = 0.5523 * 50.0;
        let path = Path::new(DVec2::ZERO).cubic_to(
            DVec2::new(k, 0.0),
            DVec2::new(50.0, 50.0 - k),
            DVec2::new(50.0, 50.0),
        );
        net.add_road(Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0)],
            reverse: vec![],
        });
        let vertices = |tolerance| render(&net, tolerance).unwrap().roads[0].left.len();
        assert!(vertices(0.001) > 2 * vertices(0.01));
    }
}
