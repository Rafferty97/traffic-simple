//! Building an intersection's lanes through for the simulation.

use traffic_sim::{Lane, LaneId, Line, RoadId as SimRoadId};

use super::{Leads, connections, control, leads, meetings};
use crate::compile::{CompileError, Compiled, LANE_TOLERANCE, Stretch};
use crate::ends::{arc_lengths, end_line, road_ends, slice};
use crate::path::sample_bezier;

/// Builds each intersection's lanes through, linking each from its lane in
/// to its lane out, makes each intersection's lanes one junction, and gives
/// them their barriers (see [`control::add`]). Each lane through is shaped as
/// [`connector`] has it. Each way from one road into another is a road for
/// routing, numbered from `next_way`; returns the next.
pub(crate) fn build(compiled: &mut Compiled, mut next_way: u32) -> Result<u32, CompileError> {
    let net = compiled.network().clone();
    let road_ends = road_ends(&net)?;
    for x in 0..net.intersections().len() {
        let fail = |problem: String| CompileError::Intersection {
            intersection: crate::IntersectionId(x as u32),
            problem,
        };
        let connections = connections(&net, x)?;
        let leads = leads(&net, x)?;
        // Each connection's stop line: its road's end's, set back as it is.
        let meetings = meetings(&net, x)?;
        let stop_lines: Vec<Line> = (connections.iter())
            .map(|&((road, _), _)| {
                let meeting = meetings.iter().find(|m| m.road == road).expect("one of its roads");
                let end = road_ends[road.index()][usize::from(meeting.at_end)].as_ref();
                let set_back = end.expect("it meets the intersection there").set_back;
                end_line(&net.roads()[road.index()], meeting.at_end, set_back).line
            })
            .collect();
        // Each way from one road into another, a road for routing.
        let mut ways: Vec<([usize; 2], SimRoadId)> = Vec::new();
        let mut through = Vec::new();
        for ((from, to), lead) in connections.into_iter().zip(leads) {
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
            let stretch = |road: crate::RoadId, lane: usize, e: usize| {
                compiled.stretches.get(&(road.index(), lane)).and_then(|s| s[e].as_ref())
            };
            let (tail, head) = (stretch(from.0, from.1, 1), stretch(to.0, to.1, 0));
            // The classes that may use both its lanes may use it.
            let allows = |lane: LaneId| compiled.sim_network().lane(lane).allows();
            let allowed = allows(lane_in).and(allows(lane_out));
            if allowed.is_empty() {
                let (a, b) = (from.0.index(), to.0.index());
                return Err(fail(format!(
                    "road {a}, lane {} into road {b}, lane {}: no class may use both",
                    from.1, to.1
                )));
            }
            let lane = connector(
                compiled,
                [lane_in, lane_out],
                [tail, head],
                lead,
                limit,
                way,
            )
            .map_err(|error| {
                let (a, b) = (from.0.index(), to.0.index());
                fail(format!(
                    "road {a}, lane {} into road {b}, lane {}: {error}",
                    from.1, to.1
                ))
            })?
            .with_allows(allowed);
            let id = compiled.sim_mut().add_lane(lane);
            compiled.sim_mut().connect(lane_in, id);
            compiled.sim_mut().connect(id, lane_out);
            through.push(id);
        }
        if !through.is_empty() {
            compiled.sim_mut().add_junction(&through);
        }
        // Kept clear, so a vehicle joins the junction's queue once it can no
        // longer stop before it, not only before its first conflict.
        for &lane in &through {
            compiled.sim_mut().set_keep_clear(lane, true);
        }
        let first = control::add(compiled, x, &through, &stop_lines)?;
        compiled.signals.push(first);
        compiled.through.push(through);
    }
    Ok(next_way)
}

/// A lane through from the end of `from` to the start of `to`, `lanes`: first
/// along the stretch of `from` beyond its stop line, `tail`, if it has one, to
/// its road's end; straight on from there for its lead-in; a quintic Bézier,
/// its control points as far along its ends' directions as its reach has
/// them; straight on for its lead-out into where it joins its lane out, as
/// far along the stretch of `to` before its start, `head`, as it runs out;
/// and along that stretch's centreline to where `to` starts.
///
/// The quintic has its first two control points on from its start along its
/// way and its last two back from its end, so it has no curvature at either
/// end, as the cubic with its control points a third of the way across
/// would be, raised to a quintic, with the next ones moved onto its ends'
/// lines: gentler than that cubic at its sharpest, and a few percent longer.
/// Along `tail` and `head` it is as wide as they are, and between, its width
/// runs linearly, by distance along it, from the one's to the other's.
fn connector(
    compiled: &Compiled,
    [from, to]: [LaneId; 2],
    [tail, head]: [Option<&Stretch>; 2],
    leads: Leads,
    speed_limit: f64,
    road: SimRoadId,
) -> Result<Lane, traffic_sim::LaneError> {
    let Leads { lead_in, lead_out, reach, run_out } = leads;
    let (a, b) = (
        compiled.sim_network().lane(from).geometry(),
        compiled.sim_network().lane(to).geometry(),
    );
    // Where it starts its curve, which way, and how wide, and the stretch
    // before.
    let (mut points, mut widths) = match tail {
        Some(tail) => (tail.points.clone(), tail.widths.clone()),
        None => (
            vec![a.centerline().last().expect("a lane has its ends")],
            vec![*a.half_widths().last().expect("a lane has its ends")],
        ),
    };
    let start = points[points.len() - 1];
    let start_dir = match tail {
        Some(tail) => tail.pose(tail.length() - 0.01).1,
        None => a.tangent_at(a.lane_pos(a.length(), 0.0)),
    };
    let start_widths = widths[widths.len() - 1];
    // Where it joins its lane out, which way, and how wide, and the stretch
    // after.
    let (end, end_dir, end_widths, after) = match head {
        Some(head) => {
            let (point, dir, widths) = head.pose(run_out);
            let after = (run_out < head.length() - 1e-6)
                .then(|| slice(&head.points, &head.widths, run_out, head.length()));
            (point, dir, widths, after)
        }
        None => {
            let start = b.centerline().next().expect("a lane has its ends");
            let dir = b.tangent_at(b.lane_pos(0.0, 0.0));
            (start, dir, b.half_widths()[0], None)
        }
    };
    let (from_curve, to_curve) = (start + lead_in * start_dir, end - lead_out * end_dir);
    let reach = reach * from_curve.distance(to_curve) / 3.0;
    let control = vec![
        from_curve,
        from_curve + 0.6 * reach * start_dir,
        from_curve + 1.2 * reach * start_dir,
        to_curve - 1.2 * reach * end_dir,
        to_curve - 0.6 * reach * end_dir,
        to_curve,
    ];
    let (curve, _) = sample_bezier(control, LANE_TOLERANCE);
    // The curve and its straight runs, exactly from where it starts to where
    // it joins its lane out.
    let mut middle = vec![start];
    middle.extend(&curve[usize::from(lead_in <= 0.0)..curve.len() - usize::from(lead_out <= 0.0)]);
    middle.push(end);
    let s = arc_lengths(&middle);
    let length = s[s.len() - 1];
    for (k, &point) in middle.iter().enumerate().skip(1) {
        let x = s[k] / length;
        points.push(point);
        widths.push([0, 1].map(|e| start_widths[e] + (end_widths[e] - start_widths[e]) * x));
    }
    if let Some((after, after_widths)) = after {
        points.extend(&after[1..]);
        widths.extend(&after_widths[1..]);
    }
    Lane::with_half_widths(&points, &widths, speed_limit, road)
}
