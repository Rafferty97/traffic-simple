//! Building an intersection's lanes through for the simulation.

use traffic_sim::{Lane, LaneId, Line, RoadId as SimRoadId, Side};

use super::{Leads, Resolved, control, hook, per_connection};
use crate::compile::{Compiled, LANE_TOLERANCE, Stretch, Warning};
use crate::ends::{arc_lengths, end_line, slice};
use crate::path::{miters, sample_bezier, sample_bezier_offset};
use glam::DVec2;
use traffic_sim::SAME_POINT;

/// Builds each intersection's lanes through, linking each from its lane in
/// to its lane out, makes each intersection's lanes one junction, and gives
/// them their barriers (see [`control::add`]). Each lane through is shaped as
/// [`connector`] has it, and left out if it can't be one. Each way from one
/// road into another is a road for routing, numbered from `next_way`; returns
/// the next.
pub(crate) fn build(
    compiled: &mut Compiled,
    resolved: &Resolved,
    mut next_way: u32,
    warnings: &mut Vec<Warning>,
) -> u32 {
    let net = compiled.network().clone();
    for x in 0..net.intersections().len() {
        let warn = |problem: String| Warning::intersection(x, problem);
        let (meetings, connections) = (&resolved.meetings[x], &resolved.connections[x]);
        let leads = &resolved.leads[x];
        // Each connection's stop line: its road's end's, set back as it is,
        // or, where its lane in was left whole rather than cut there, square
        // across it at its end.
        let stop_lines: Vec<Option<Line>> = (connections.iter())
            .map(|connection| {
                let ((road, lane), _) = (*connection)?;
                let meeting = meetings.iter().find(|m| m.road == road).expect("one of its roads");
                let end = resolved.road_ends[road.index()][usize::from(meeting.at_end)].as_ref();
                let set_back = end.expect("it meets the intersection there").set_back;
                let line = end_line(&net.roads()[road.index()], meeting.at_end, set_back).line;
                let [_, lane_in] = compiled.ends(road, lane);
                let geometry = compiled.sim_network().lane(lane_in).geometry();
                let end = geometry.centerline().last().expect("a lane has its ends");
                let dir = geometry.tangent_at(geometry.lane_pos(geometry.length(), 0.0));
                Some(match line.short_of(end).abs() < SAME_POINT {
                    true => line,
                    false => Line { point: end, normal: -dir },
                })
            })
            .collect();
        // Each way from one road into another, a road for routing.
        let mut ways: Vec<([usize; 2], SimRoadId)> = Vec::new();
        let hooks = per_connection(
            connections.len(),
            None,
            net.intersections()[x].hooks.iter().map(|h| (&h.turns[..], Some(h.hook))),
            x,
            warnings,
        );
        let shapes = shapes(compiled, meetings, connections, leads, &hooks);
        // Each hook turn's second leg, and where on it a waiting car's front
        // axle stands, by connection.
        let mut seconds: Vec<Option<control::Second>> = vec![None; connections.len()];
        let mut through: Vec<Option<LaneId>> = vec![None; connections.len()];
        for (c, connection) in connections.iter().copied().enumerate() {
            let Some((from, to)) = connection else {
                continue;
            };
            let [_, lane_in] = compiled.ends(from.0, from.1);
            let [lane_out, _] = compiled.ends(to.0, to.1);
            let key = [from.0.index(), to.0.index()];
            let way = match ways.iter().find(|(k, _)| *k == key) {
                Some(&(_, way)) => way,
                None => {
                    ways.push((key, SimRoadId(next_way)));
                    next_way += 1;
                    SimRoadId(next_way - 1)
                }
            };
            let limit = net.roads()[from.0.index()]
                .speed_limit
                .min(net.roads()[to.0.index()].speed_limit);
            // The classes that may use both its lanes may use it.
            let allows = |lane: LaneId| compiled.sim_network().lane(lane).allows();
            let allowed = allows(lane_in).and(allows(lane_out));
            if allowed.is_empty() {
                let (a, b) = (from.0.index(), to.0.index());
                warnings.push(warn(format!(
                    "road {a}, lane {} into road {b}, lane {}: no class may use both",
                    from.1, to.1
                )));
                continue;
            }
            let what = |problem: String| {
                let (a, b) = (from.0.index(), to.0.index());
                warn(format!(
                    "road {a}, lane {} into road {b}, lane {}: {problem}",
                    from.1, to.1
                ))
            };
            let Some(hook) = hooks[c] else {
                let (points, widths) = shapes[c].as_ref().expect("all but hook turns are shaped");
                let lane = match Lane::with_half_widths(points, widths, limit, way) {
                    Ok(lane) => lane.with_allows(allowed),
                    Err(error) => {
                        warnings.push(what(error.to_string()));
                        continue;
                    }
                };
                let id = compiled.sim_mut().add_lane(lane);
                compiled.sim_mut().connect(lane_in, id);
                compiled.sim_mut().connect(id, lane_out);
                through[c] = Some(id);
                continue;
            };
            // A hook turn: its two legs, split at the bay's start.
            let sim = compiled.sim_network();
            let (a, b) = (sim.lane(lane_in).geometry(), sim.lane(lane_out).geometry());
            let approach = hook::Approach::new(
                a.centerline().last().expect("a lane has its ends"),
                a.tangent_at(a.lane_pos(a.length(), 0.0)),
                *a.half_widths().last().expect("a lane has its ends"),
                net.drives_on,
            );
            let out = hook::Out {
                start: b.centerline().next().expect("a lane has its ends"),
                dir: b.tangent_at(b.lane_pos(0.0, 0.0)),
                half_widths: b.half_widths()[0],
            };
            let legs = || -> Result<[Lane; 2], String> {
                let lane = |(points, widths): hook::Leg, leg: &str| {
                    let lane = Lane::with_half_widths(&points, &widths, limit, way);
                    let lane = lane.map_err(|error| format!("its hook turn's {leg} leg: {error}"));
                    Ok::<_, String>(lane?.with_allows(allowed))
                };
                let (second, _) = hook::second_leg(&approach, &hook.bay, &out, net.drives_on)
                    .map_err(|error| format!("its hook turn: {error}"))?;
                let first = hook::first_leg(&approach, &hook.bay);
                Ok([lane(first, "first")?, lane(second, "second")?])
            };
            let [first, second] = match legs() {
                Ok(legs) => legs,
                Err(problem) => {
                    warnings.push(what(problem));
                    continue;
                }
            };
            // Its line across the bay, its normal back down it, where the leg
            // crosses it as it turns, slanting across it as the line does. The
            // line is all but parallel to the leg's run on along its lane out,
            // which its edges may cross far from the bay, so it is fitted by
            // where the leg crosses it half a metre either side of its centre.
            let line = Line { point: approach.bay_line(&hook.bay), normal: -approach.dir };
            let near = |t: f64| second.geometry().crossing_at(&line, t);
            let (Some(left), Some(waits), Some(right)) = (near(0.5), near(0.0), near(-0.5)) else {
                warnings.push(what("its hook turn's line misses its second leg".into()));
                continue;
            };
            let slope = left - right;
            let sim = compiled.sim_mut();
            let (first, second) = (sim.add_lane(first), sim.add_lane(second));
            sim.connect(lane_in, first);
            sim.connect(first, second);
            sim.connect(second, lane_out);
            through[c] = Some(first);
            seconds[c] = Some(control::Second { lane: second, waits, slope, hook });
        }
        // A hook turn's first leg must be clear of the other connections from
        // its lane in by its end, the bay beside them, so car following keeps
        // their vehicles apart where they fork, and the junction where its
        // second leg crosses them.
        for (c, second) in seconds.iter().enumerate() {
            let (Some(_), Some(first)) = (second, through[c]) else {
                continue;
            };
            let sim = compiled.sim_network();
            let first = sim.lane(first).geometry();
            let from = |c: usize| connections[c].map(|(from, _)| from);
            for (o, other) in through.iter().enumerate() {
                let Some(other) = other.filter(|_| o != c && from(o) == from(c)) else {
                    continue;
                };
                let reaches_end = first
                    .overlap(sim.lane(other).geometry())
                    .is_some_and(|[mine, _]| mine.end > first.length() - LANE_TOLERANCE);
                if reaches_end {
                    warnings.push(warn(format!(
                        "connection {c}'s hook turn's bay overlaps connection {o}, from the same lane in"
                    )));
                }
            }
        }
        // Lanes through that nothing holds vehicles at, from lanes side by side
        // to lanes side by side, the same way round, are side by side
        // themselves, where vehicles may change between the lanes in: as on a
        // road with priority. Settled before control, whose lines are placed
        // by where the lanes conflict, which neighbours share.
        let ends = |c: usize| {
            let controlled = net.intersections()[x].controls(super::ConnectionId(c as u32));
            let lane = through[c].filter(|_| !controlled)?;
            let (from, to) = connections[c]?;
            let [_, lane_in] = compiled.ends(from.0, from.1);
            let [lane_out, _] = compiled.ends(to.0, to.1);
            Some((lane, lane_in, lane_out))
        };
        let free: Vec<_> = (0..connections.len()).filter_map(ends).collect();
        let sim = compiled.sim_network();
        let mut pairs = Vec::new();
        for &(left, left_in, left_out) in &free {
            for &(right, right_in, right_out) in &free {
                let to_right = sim.lane(left_in).adj(Side::Right).filter(|n| n.lane == right_in);
                let to_left = sim.lane(right_in).adj(Side::Left).filter(|n| n.lane == left_in);
                let out = sim.lane(left_out).adj(Side::Right).filter(|n| n.lane == right_out);
                if let (Some(to_right), Some(to_left), Some(_)) = (to_right, to_left, out)
                    && (to_right.can_change || to_left.can_change)
                {
                    let over = crate::compile::side_by_side(sim, left, right);
                    pairs.push((left, right, to_right.can_change, to_left.can_change, over));
                }
            }
        }
        for (left, right, rightward, leftward, over) in pairs {
            compiled.sim_mut().set_adjacent_over(left, right, rightward, leftward, over);
        }
        let lanes: Vec<LaneId> = through
            .iter()
            .flatten()
            .copied()
            .chain(seconds.iter().flatten().map(|s| s.lane))
            .collect();
        let junction = (!lanes.is_empty()).then(|| compiled.sim_mut().add_junction(&lanes));
        // Kept clear, so a vehicle joins the junction's queue once it can no
        // longer stop before it, not only before its first conflict.
        for &lane in &lanes {
            compiled.sim_mut().set_keep_clear(lane, true);
        }
        let first = control::add(
            compiled,
            resolved,
            x,
            junction,
            &through,
            &seconds,
            &stop_lines,
            warnings,
        );
        compiled.signals.push(first);
        compiled.through.push(through);
    }
    next_way
}

/// A lane through's centreline and its half-widths, right then left, at each
/// vertex.
type Shaped = (Vec<DVec2>, Vec<[f64; 2]>);

/// Each of `connections`' lanes through, as [`connector`] shapes one on its
/// own, or, where lanes through side by side run from neighbouring lanes in
/// into neighbouring lanes out of the same roads, in the same order, with the
/// same `leads`, as [`bundle`] shapes them together, if it can; but none for
/// one left out, or a hook turn, which takes a way of its own. A lane in's other connections,
/// forking from one side by side, take their own way, as one turning into
/// each of a road's lanes does.
fn shapes(
    compiled: &Compiled,
    meetings: &[super::Meeting],
    connections: &[Option<super::Connection>],
    leads: &[Leads],
    hooks: &[Option<super::Hook>],
) -> Vec<Option<Shaped>> {
    let stretch = |(road, lane): (crate::RoadId, usize), e: usize| {
        compiled.stretches.get(&(road.index(), lane)).and_then(|s| s[e].as_ref())
    };
    let ends: Vec<Option<Ends>> = (connections.iter().zip(leads).zip(hooks))
        .map(|((connection, lead), hook)| {
            let (from, to) = connection.filter(|_| hook.is_none())?;
            let [_, lane_in] = compiled.ends(from.0, from.1);
            let [lane_out, _] = compiled.ends(to.0, to.1);
            let stretches = [stretch(from, 1), stretch(to, 0)];
            Some(Ends::new(
                compiled,
                [lane_in, lane_out],
                stretches,
                lead.run_out,
            ))
        })
        .collect();
    // The lane beside `lane` of `road`, on the side away from its kerb, among
    // its lanes coming in or going out.
    let next = |(road, lane): (crate::RoadId, usize), coming_in: bool| {
        let meeting = meetings.iter().find(|m| m.road == road).expect("one of its roads");
        let lanes = if coming_in {
            &meeting.lanes_in
        } else {
            &meeting.lanes_out
        };
        let k = lanes.iter().position(|&l| l == lane).expect("one of its lanes");
        lanes.get(k + 1).map(|&l| (road, l))
    };
    // Each connection's, from the lane beside its lane in into the lane
    // beside its lane out, shaped alike.
    let beside: Vec<Option<usize>> = (0..connections.len())
        .map(|c| {
            ends[c].as_ref()?;
            let (from, to) = connections[c]?;
            let wanted = Some((next(from, true)?, next(to, false)?));
            (0..connections.len())
                .find(|&o| connections[o] == wanted && ends[o].is_some() && leads[o] == leads[c])
        })
        .collect();
    let mut shapes: Vec<Option<Shaped>> = vec![None; connections.len()];
    let has_kerb_side = |c: usize| beside.contains(&Some(c));
    for c in 0..connections.len() {
        if ends[c].is_none() || has_kerb_side(c) {
            continue;
        }
        // From its kerb side out, each beside the one before.
        let together: Vec<usize> = std::iter::successors(Some(c), |&o| beside[o]).collect();
        let each: Vec<&Ends> =
            together.iter().map(|&o| ends[o].as_ref().expect("shaped")).collect();
        let bundled = (together.len() > 1).then(|| bundle(&each, leads[c])).flatten();
        match bundled {
            Some(bundled) => {
                for (&o, shaped) in together.iter().zip(bundled) {
                    shapes[o] = Some(shaped);
                }
            }
            None => {
                for (&o, ends) in together.iter().zip(each) {
                    shapes[o] = Some(connector(ends, leads[o]));
                }
            }
        }
    }
    shapes
}

/// Where a lane through from the end of `from` to the start of `to` starts and
/// ends its way across, between the stretches it takes on from its lanes: first
/// along the stretch of `from` beyond its stop line, `tail`, if it has one, to
/// its road's end, where it starts across; and into where it joins its lane
/// out, as far along the stretch of `to` before its start, `head`, as it runs
/// out, and on along that stretch's centreline to where `to` starts.
struct Ends {
    /// Its stretch before it starts across, ending where it does.
    before: Shaped,
    /// Where it starts across, which way, and how wide.
    start: (DVec2, DVec2, [f64; 2]),
    /// Where it joins its lane out, which way, and how wide.
    end: (DVec2, DVec2, [f64; 2]),
    /// Its stretch after it joins its lane out, from there, if any.
    after: Option<Shaped>,
}

impl Ends {
    fn new(
        compiled: &Compiled,
        [from, to]: [LaneId; 2],
        [tail, head]: [Option<&Stretch>; 2],
        run_out: f64,
    ) -> Self {
        let (a, b) = (
            compiled.sim_network().lane(from).geometry(),
            compiled.sim_network().lane(to).geometry(),
        );
        let before = match tail {
            Some(tail) => (tail.points.clone(), tail.widths.clone()),
            None => (
                vec![a.centerline().last().expect("a lane has its ends")],
                vec![*a.half_widths().last().expect("a lane has its ends")],
            ),
        };
        let start_dir = match tail {
            Some(tail) => tail.pose(tail.length() - 0.01).1,
            None => a.tangent_at(a.lane_pos(a.length(), 0.0)),
        };
        let start = (
            before.0[before.0.len() - 1],
            start_dir,
            before.1[before.1.len() - 1],
        );
        let (end, after) = match head {
            Some(head) => {
                let after = (run_out < head.length() - 1e-6)
                    .then(|| slice(&head.points, &head.widths, run_out, head.length()));
                (head.pose(run_out), after)
            }
            None => {
                let start = b.centerline().next().expect("a lane has its ends");
                let dir = b.tangent_at(b.lane_pos(0.0, 0.0));
                ((start, dir, b.half_widths()[0]), None)
            }
        };
        Ends { before, start, end, after }
    }

    /// The lane through, its way across `middle`, from where it starts across
    /// to where it joins its lane out, its width running linearly between,
    /// by distance along it, from the one's to the other's.
    fn shaped(&self, middle: &[DVec2]) -> Shaped {
        let (mut points, mut widths) = self.before.clone();
        let (start, end) = (self.start.2, self.end.2);
        let s = arc_lengths(middle);
        let length = s[s.len() - 1];
        for (k, &point) in middle.iter().enumerate().skip(1) {
            let x = s[k] / length;
            points.push(point);
            widths.push([0, 1].map(|e| start[e] + (end[e] - start[e]) * x));
        }
        if let Some((after, after_widths)) = &self.after {
            points.extend(&after[1..]);
            widths.extend(&after_widths[1..]);
        }
        (points, widths)
    }
}

/// The quintic Bézier a lane through takes across from `from`, heading
/// `from_dir`, to `to`, heading `to_dir`, its control points as far along
/// its ends' directions as `reach` has them.
///
/// The quintic has its first two control points on from its start along its
/// way and its last two back from its end, so it has no curvature at either
/// end, as the cubic with its control points a third of the way across
/// would be, raised to a quintic, with the next ones moved onto its ends'
/// lines: gentler than that cubic at its sharpest, and a few percent longer.
fn quintic(from: DVec2, from_dir: DVec2, to: DVec2, to_dir: DVec2, reach: f64) -> Vec<DVec2> {
    let reach = reach * from.distance(to) / 3.0;
    vec![
        from,
        from + 0.6 * reach * from_dir,
        from + 1.2 * reach * from_dir,
        to - 1.2 * reach * to_dir,
        to - 0.6 * reach * to_dir,
        to,
    ]
}

/// Where a curve from `from`, heading `from_dir`, to `to`, heading `to_dir`,
/// starts and ends, as far from where their lines meet as each other: so
/// where one end is further from there, as a turn out of a wide street into a
/// narrow one is from the narrow one's line, the curve is symmetric between
/// the nearer distance either side, and runs straight on to it, or from it,
/// for the rest, as road design fits a curve between two tangents. A
/// [`quintic`] fitted by distance alone between ends unequally far would
/// reach past the nearer one's line, and overshoot it. Unmoved where the
/// lines don't meet ahead of both, as a lane's straight on do.
fn balance(from: DVec2, from_dir: DVec2, to: DVec2, to_dir: DVec2) -> (DVec2, DVec2) {
    match meeting(from, from_dir, to, to_dir) {
        Some([a, b]) if a > b => (from + (a - b) * from_dir, to),
        Some([a, b]) => (from, to - (b - a) * to_dir),
        None => (from, to),
    }
}

/// How far on from `from` along `from_dir`, and back from `to` along
/// `to_dir`, their lines meet, if they meet ahead of both: not where they
/// are parallel, or meet behind either.
fn meeting(from: DVec2, from_dir: DVec2, to: DVec2, to_dir: DVec2) -> Option<[f64; 2]> {
    let cross = from_dir.perp_dot(to_dir);
    if cross.abs() < 1e-9 {
        return None;
    }
    let gap = to - from;
    let [a, b] = [
        gap.perp_dot(to_dir) / cross,
        -gap.perp_dot(from_dir) / cross,
    ];
    (a > SAME_POINT && b > SAME_POINT).then_some([a, b])
}

/// A lane through on its own, across between its `ends`: straight on from
/// where it starts across for its lead-in; a [`quintic`] on; and straight on
/// for its lead-out into where it joins its lane out.
fn connector(ends: &Ends, leads: Leads) -> Shaped {
    let Leads { lead_in, lead_out, reach, .. } = leads;
    let ((start, start_dir, _), (end, end_dir, _)) = (ends.start, ends.end);
    let (from_curve, to_curve) = (start + lead_in * start_dir, end - lead_out * end_dir);
    let (from_curve, to_curve) = balance(from_curve, start_dir, to_curve, end_dir);
    let control = quintic(from_curve, start_dir, to_curve, end_dir, reach);
    let (curve, _) = sample_bezier(control, LANE_TOLERANCE);
    // The curve and its straight runs, exactly from where it starts to where
    // it joins its lane out.
    let runs = [from_curve.distance(start), to_curve.distance(end)].map(|d| d > SAME_POINT);
    let mut middle = vec![start];
    middle.extend(&curve[usize::from(!runs[0])..curve.len() - usize::from(!runs[1])]);
    middle.push(end);
    ends.shaped(&middle)
}

/// Lanes through from one road into another, side by side, between their
/// `ends`, shaped alike by `leads`: each offset from one curve, so two never
/// come closer than they are at either end, and lanes side by side at both
/// ends stay so all the way across, as turn lanes side by side are laid out
/// rather than each turning on its own curve, when two turns of different
/// sizes can't keep apart. `None` where their lanes in don't all end heading
/// one way, or their lanes out start heading another, or an offset would
/// fold, too far inside a tight turn.
///
/// The curve is the [`quintic`] from the middle of their lanes in, on the line
/// square across them through the furthest of their ends along the way they
/// head, a lead-in on, to the middle of their lanes out, on the line square
/// across them through the nearest of their starts, a lead-out back. Each
/// runs straight on from where it starts across to the curve, as far as its
/// end is short of that line and its lead-in; along the curve, offset from
/// it to the left by an amount easing from how far left of the middle its
/// lane in is to how far left its lane out is, by smootherstep, so its
/// curvature stays nothing at either end; and straight on into where it joins
/// its lane out. Lanes in the same order at both ends never cross, and a
/// lane's turn runs as its lane in's and lane out's directions do, as one
/// turn on its own does.
fn bundle(ends: &[&Ends], leads: Leads) -> Option<Vec<Shaped>> {
    let Leads { lead_in, lead_out, reach, .. } = leads;
    let (start_dir, end_dir) = (ends[0].start.1, ends[0].end.1);
    let parallel = |a: DVec2, b: DVec2| a.dot(b) > 1.0 - 1e-9;
    if !ends
        .iter()
        .all(|e| parallel(e.start.1, start_dir) && parallel(e.end.1, end_dir))
    {
        return None;
    }
    // Each one's ends, along and to the left of the ways they head.
    let along = |p: DVec2, dir: DVec2| [p.dot(dir), p.dot(dir.perp())];
    let starts: Vec<[f64; 2]> = ends.iter().map(|e| along(e.start.0, start_dir)).collect();
    let stops: Vec<[f64; 2]> = ends.iter().map(|e| along(e.end.0, end_dir)).collect();
    let extent = |values: &mut dyn Iterator<Item = f64>| {
        values.fold([f64::MAX, f64::MIN], |[lo, hi], v| [lo.min(v), hi.max(v)])
    };
    let furthest = extent(&mut starts.iter().map(|p| p[0]))[1];
    let nearest = extent(&mut stops.iter().map(|p| p[0]))[0];
    let [lo, hi] = extent(&mut starts.iter().map(|p| p[1]));
    let middle_in = 0.5 * (lo + hi);
    // Where the curve ends across its lanes out: shifted from where it starts
    // across its lanes in as most of them are, the median, so that lanes side
    // by side at both ends, as they usually are, keep the same offset all the
    // way, exactly parallel, and only those forking from them or merging
    // into them ease across.
    let mut shifts: Vec<f64> = starts.iter().zip(&stops).map(|(a, b)| b[1] - a[1]).collect();
    shifts.sort_by(f64::total_cmp);
    let middle_out = middle_in + shifts[(shifts.len() - 1) / 2];
    let point = |[a, l]: [f64; 2], dir: DVec2| a * dir + l * dir.perp();
    let from_curve = point([furthest + lead_in, middle_in], start_dir);
    let to_curve = point([nearest - lead_out, middle_out], end_dir);
    let (from_curve, to_curve) = balance(from_curve, start_dir, to_curve, end_dir);
    // How far left of the curve each one is, at its start and at its end.
    let offsets: Vec<[f64; 2]> = starts
        .iter()
        .zip(&stops)
        .map(|(a, b)| [a[1] - middle_in, b[1] - middle_out])
        .collect();
    let most = offsets.iter().flatten().fold(0.0f64, |m, o| m.max(o.abs()));
    let control = quintic(from_curve, start_dir, to_curve, end_dir, reach);
    let (points, s) = sample_bezier_offset(control, LANE_TOLERANCE, most);
    // Offset by the polyline's miters, as a road's lanes are from its
    // reference line, so lanes a constant offset apart are exactly parallel,
    // their edges where they touch one line; square across its ends.
    let mut miters = miters(&points);
    let last = miters.len() - 1;
    (miters[0], miters[last]) = (start_dir.perp(), end_dir.perp());
    let length = s[s.len() - 1];
    let mut out = Vec::with_capacity(ends.len());
    for ((e, [t_in, t_out]), (a, b)) in ends.iter().zip(&offsets).zip(starts.iter().zip(&stops)) {
        let curve = points.iter().zip(&miters).zip(&s).map(|((&p, &miter), &s)| {
            let x = s / length;
            let ease = x * x * x * (x * (6.0 * x - 15.0) + 10.0);
            p + (t_in + (t_out - t_in) * ease) * miter
        });
        let curve: Vec<DVec2> = curve.collect();
        // Straight on to the curve and from it, where it doesn't start or
        // end right there.
        let straight_in = furthest + lead_in - a[0] >= SAME_POINT;
        let straight_out = b[0] - (nearest - lead_out) >= SAME_POINT;
        let mut middle = vec![e.start.0];
        middle.extend(&curve[usize::from(!straight_in)..curve.len() - usize::from(!straight_out)]);
        middle.push(e.end.0);
        let shaped = e.shaped(&middle);
        // Folded, too far inside a tight turn, it is no lane.
        Lane::with_half_widths(&shaped.0, &shaped.1, 1.0, SimRoadId(0)).ok()?;
        out.push(shaped);
    }
    Some(out)
}

#[cfg(test)]
mod test {
    use super::*;

    /// The curve from `from`, heading `from_dir`, to `to`, heading `to_dir`,
    /// balanced and sampled, with where it starts and ends.
    fn curve(from: DVec2, from_dir: DVec2, to: DVec2, to_dir: DVec2) -> (Vec<DVec2>, DVec2, DVec2) {
        let (a, b) = balance(from, from_dir, to, to_dir);
        (
            sample_bezier(quintic(a, from_dir, b, to_dir, 1.0), 0.001).0,
            a,
            b,
        )
    }

    #[test]
    fn a_turn_much_nearer_one_line_than_the_other_turns_symmetrically_then_runs_on() {
        // A right turn 3 m on from heading east into a lane 20 m to the
        // south, heading south: it turns between points 3 m either side of
        // where the lines meet, then runs straight on, never going east of
        // the lane's line.
        let (points, a, b) = curve(DVec2::ZERO, DVec2::X, DVec2::new(3.0, -20.0), -DVec2::Y);
        assert_eq!(a, DVec2::ZERO);
        assert!(b.distance(DVec2::new(3.0, -3.0)) < 1e-9, "{b}");
        let furthest = points.iter().map(|p| p.x).fold(f64::MIN, f64::max);
        assert!(furthest <= 3.0 + 1e-9, "{furthest}");
        // And the other way round, straight on first.
        let (_, a, b) = curve(DVec2::ZERO, DVec2::X, DVec2::new(20.0, -3.0), -DVec2::Y);
        assert!(a.distance(DVec2::new(17.0, 0.0)) < 1e-9, "{a}");
        assert_eq!(b, DVec2::new(20.0, -3.0));
    }

    #[test]
    fn ends_whose_lines_don_t_meet_ahead_of_both_aren_t_moved() {
        // Straight on, shifted across: the lines are parallel.
        let (from, to) = (DVec2::ZERO, DVec2::new(30.0, -3.5));
        assert_eq!(balance(from, DVec2::X, to, DVec2::X), (from, to));
        // An S-bend, the lines meeting behind the start.
        let to_dir = DVec2::new(1.0, 1.0).normalize();
        assert_eq!(balance(from, DVec2::X, to, to_dir), (from, to));
    }
}
