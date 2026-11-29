//! Building an intersection's lanes through for the simulation.

use glam::DVec2;
use traffic_sim::{Lane, LaneId, RoadId as SimRoadId};

use super::{connections, control, per_connection};
use crate::compile::{CompileError, Compiled, LANE_TOLERANCE};
use crate::path::sample_bezier;

/// Builds each intersection's lanes through, linking each from its lane in
/// to its lane out, makes each intersection's lanes one junction, and gives
/// them their barriers (see [`control::add`]). Each lane through is a quintic Bézier, with no curvature at
/// either end, narrowing or widening linearly from its lane in's width to its
/// lane out's. Each way from one road into another is a road for routing,
/// numbered from `next_way`; returns the next.
pub(crate) fn build(compiled: &mut Compiled, mut next_way: u32) -> Result<u32, CompileError> {
    let net = compiled.network().clone();
    for (x, intersection) in net.intersections().iter().enumerate() {
        let fail = |problem: String| CompileError::Intersection { intersection: x, problem };
        let connections = connections(&net, x)?;
        let shapes = intersection
            .shapes
            .iter()
            .map(|s| (&s.connections[..], [s.lead_in, s.lead_out, s.reach]));
        let leads = per_connection(connections.len(), [0.0, 0.0, 1.0], shapes, x)?;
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
            let lane =
                connector(compiled, lane_in, lane_out, lead, limit, way).map_err(|error| {
                    let (a, b) = (from.0.index(), to.0.index());
                    fail(format!(
                        "road {a}, lane {} into road {b}, lane {}: {error}",
                        from.1, to.1
                    ))
                })?;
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
        let first = control::add(compiled, x, &through)?;
        compiled.signals.push(first);
    }
    Ok(next_way)
}

/// A lane through from the end of `from` to the start of `to`: straight on
/// from `from` for the first of `leads`, a quintic Bézier, its control points
/// as far along its ends' directions as the third has them, 1 by default, and
/// straight on into `to` for the second. The quintic has its first two control points on
/// from its start along its way and its last two back from its end, so it has
/// no curvature at either end, as the cubic with its control points a third of
/// the way across would be, raised to a quintic, with the next ones moved onto
/// its ends' lines: gentler than that cubic at its sharpest, and a few percent
/// longer. Its width runs linearly, by distance along it, from `from`'s at its
/// end to `to`'s at its start.
fn connector(
    compiled: &Compiled,
    from: LaneId,
    to: LaneId,
    [lead_in, lead_out, reach]: [f64; 3],
    speed_limit: f64,
    road: SimRoadId,
) -> Result<Lane, traffic_sim::LaneError> {
    let (a, b) = (
        compiled.sim_network().lane(from).geometry(),
        compiled.sim_network().lane(to).geometry(),
    );
    let start = a.centerline().last().expect("a lane has its ends");
    let end = b.centerline().next().expect("a lane has its ends");
    let start_dir = a.tangent_at(a.lane_pos(a.length(), 0.0));
    let end_dir = b.tangent_at(b.lane_pos(0.0, 0.0));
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
    // Exactly where the lanes it links end and start, and the straight runs
    // on from and into them.
    let mut points = vec![start];
    points.extend(&curve[usize::from(lead_in <= 0.0)..curve.len() - usize::from(lead_out <= 0.0)]);
    points.push(end);
    let s = arc_lengths(&points);
    let n = points.len();
    let from_widths = *a.half_widths().last().expect("a lane has its ends");
    let to_widths = b.half_widths()[0];
    let length = s[n - 1];
    let half_widths: Vec<[f64; 2]> = s
        .iter()
        .map(|&s| {
            let x = s / length;
            [0, 1].map(|e| from_widths[e] + (to_widths[e] - from_widths[e]) * x)
        })
        .collect();
    Lane::with_half_widths(&points, &half_widths, speed_limit, road)
}

/// How far along a polyline each of its vertices is.
fn arc_lengths(points: &[DVec2]) -> Vec<f64> {
    let mut s = vec![0.0];
    for w in points.windows(2) {
        s.push(s[s.len() - 1] + w[0].distance(w[1]));
    }
    s
}
