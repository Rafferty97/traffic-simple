//! What the network tests share. Each test file uses only some of it.
#![allow(
    dead_code,
    reason = "shared by several test and benchmark crates, each using some of it"
)]

pub(crate) mod junctions;
pub(crate) mod traffic;

use glam::DVec2;
use traffic_network::{Compiled, Network, Path, Road, RoadId, RoadLane, compile, kmh};
use traffic_sim::{ConflictKind, LaneId, Side, SimNetwork, Simulation, Vehicle};

/// `net` compiled, with nothing wrong with it.
pub(crate) fn compiled(net: &Network) -> Compiled {
    assert_eq!(warnings(net), "");
    compile(net).unwrap()
}

/// What compiling `net` warns of, a line each.
pub(crate) fn warnings(net: &Network) -> String {
    let c = compile(net).unwrap_or_else(|error| panic!("{error}"));
    let lines: Vec<String> = c.warnings().iter().map(|w| w.to_string()).collect();
    lines.join("\n")
}

/// Steps `sim` for `seconds`, panicking if two bodies ever overlap.
pub(crate) fn run(sim: &mut Simulation, seconds: f64) {
    for step in 0..(seconds * 30.0) as usize {
        sim.step();
        let bodies: Vec<_> = sim.vehicles().map(|(id, v)| (id, v.corners())).collect();
        for (i, (a, ca)) in bodies.iter().enumerate() {
            for (b, cb) in &bodies[i + 1..] {
                assert!(!overlap(*ca, *cb), "{a:?} and {b:?} overlap at step {step}");
            }
        }
    }
}

/// Whether two convex bodies, given by their corners, overlap: by the
/// separating axis theorem, along the edges of each.
pub(crate) fn overlap(a: [DVec2; 4], b: [DVec2; 4]) -> bool {
    let separated = |axis: DVec2| {
        let span = |c: [DVec2; 4]| {
            let dots = c.map(|q| axis.dot(q));
            (
                dots.into_iter().fold(f64::MAX, f64::min),
                dots.into_iter().fold(f64::MIN, f64::max),
            )
        };
        let ((a0, a1), (b0, b1)) = (span(a), span(b));
        a1 < b0 || b1 < a0
    };
    let axes = [a[1] - a[0], a[2] - a[1], b[1] - b[0], b[2] - b[1]];
    !axes.iter().any(|&axis| separated(axis.perp()))
}

/// The way out along arm `k` of a crossroads: east, north, west, south.
pub(crate) fn out(k: usize) -> DVec2 {
    DVec2::from_angle(k as f64 * std::f64::consts::FRAC_PI_2)
}

/// A crossroads of four roads, each 100 m out from 10 m off its centre, one
/// lane each way of `width`, a `median` wide between them, traffic keeping
/// left: each road's forward lane going out, on its left, and its reverse lane
/// coming in. Each lane coming in connects to the other three roads' lanes
/// going out, but no U-turns.
pub(crate) fn crossroads(widths: [f64; 4], median: f64) -> (Network, [RoadId; 4]) {
    let mut net = Network::new(Side::Left);
    let roads = [0, 1, 2, 3].map(|k| {
        let w = widths[k];
        net.add_road(Road {
            path: Path::new(10.0 * out(k)).line_to(110.0 * out(k)),
            speed_limit: kmh(50.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![RoadLane::new(0.5 * (median + w), w)],
            reverse: vec![RoadLane::new(-0.5 * (median + w), w)],
        })
    });
    let x = net.add_intersection(roads.to_vec());
    // From each road, its exits are the left road's lane out, then straight
    // on's, then the right's, then its own, the U-turn.
    for &road in &roads {
        net.intersection_mut(x).add_lanes(road, vec![vec![0, 1, 2]]);
    }
    (net, roads)
}

/// The lane through from `from`'s lane coming in to `to`'s lane going out.
pub(crate) fn through(c: &Compiled, from: RoadId, to: RoadId) -> LaneId {
    let sim = c.sim_network();
    let lane_in = c.lanes(from, 1)[0];
    let lane_out = c.lanes(to, 0)[0];
    let mut found = sim.lane(lane_in).successors().iter().copied();
    found.find(|&t| sim.lane(t).successors() == [lane_out]).expect("a lane through")
}

/// A vehicle's corners as a junction measures them, front then rear, each
/// `(s, t)`: how far along its path from the start of its first lane, and how
/// far left of the centreline. Its front corners are projected onto the lane
/// its front axle is on, its rear corners onto its first lane, as the core's
/// `Extent` does, so a corner has reached a line at `s` slanting `k` across
/// its lane once `s - k·t` is past it.
fn extent(net: &SimNetwork, v: &Vehicle) -> [[(f64, f64); 2]; 2] {
    let [rear_left, rear_right, front_right, front_left] = v.corners();
    let (mut start, mut on) = (0.0, v.path()[0]);
    for &lane in v.path() {
        let length = net.lane(lane).geometry().length();
        on = lane;
        if v.front_s() < start + length {
            break;
        }
        start += length;
    }
    let geometry = net.lane(on).geometry();
    let hint = geometry.lane_pos((v.front_s() - start).max(0.0), 0.0);
    let front = [front_right, front_left].map(|corner| {
        let at = geometry.world_to_lane_near(corner, hint);
        (start + at.s, at.t)
    });
    let first = net.lane(v.path()[0]).geometry();
    let rear = [rear_left, rear_right].map(|corner| {
        let at = first.world_to_lane_near(corner, v.lane_pos());
        (at.s, at.t)
    });
    [front, rear]
}

/// How far along `v`'s path its `k`th lane starts.
fn start_of(net: &SimNetwork, v: &Vehicle, k: usize) -> f64 {
    v.path()[..k].iter().map(|&l| net.lane(l).geometry().length()).sum()
}

/// The first of the junctions' queue invariants that doesn't hold, if any (see
/// `docs/DESIGN.md`, Queue invariants), described:
///
/// 1. Of two queued vehicles following one lane, the one ahead is queued first.
/// 2. No queued vehicle has a front corner in a crossing conflict with one
///    queued above it that has reached it and hasn't cleared it, unless
///    following it the same general way, as the junction lets it, measured as
///    the junction measures them, with no margin.
///
/// A cycle shows as a lockup.
pub(crate) fn queue_violation(sim: &Simulation) -> Option<String> {
    let net = sim.network();
    for (junction, _) in net.junctions() {
        let queue = sim.queue(junction);
        let place = |id| queue.iter().position(|&q| q == id);
        // 1.
        for (lane, _) in net.lanes() {
            let mut on: Vec<_> = sim
                .occupants(lane)
                .iter()
                .filter(|o| !o.is_ghost())
                .filter(|o| sim.get(o.id).is_some_and(|v| v.lane() == lane))
                .filter_map(|o| place(o.id).map(|p| (o.s(), o.id, p)))
                .collect();
            on.sort_by(|a, b| a.0.total_cmp(&b.0));
            for pair in on.windows(2) {
                let ((_, behind, p_behind), (_, ahead, p_ahead)) = (pair[0], pair[1]);
                if p_behind < p_ahead {
                    return Some(format!(
                        "{behind:?} is queued before {ahead:?}, ahead of it on {lane:?}"
                    ));
                }
            }
        }
        // 2.
        let queued: Vec<_> = queue
            .iter()
            .enumerate()
            .filter_map(|(p, &id)| sim.get(id).map(|v| (p, id, v)))
            .collect();
        for &(p_b, b, vb) in &queued {
            for &(p_a, a, va) in &queued {
                if p_a >= p_b {
                    continue;
                }
                let ([front_b, rear_b], [front_a, rear_a]) = (extent(net, vb), extent(net, va));
                // How far past a line at `s`, slanting `k`, the furthest of
                // `corners` is, or the nearest if not `furthest`.
                let past = |corners: [(f64, f64); 2], s: f64, k: f64, furthest: bool| {
                    let [x, y] = corners.map(|(cs, t)| cs - k * t - s);
                    if furthest { x.max(y) } else { x.min(y) }
                };
                let inside = |l: LaneId| net.lane(l).junction() == Some(junction);
                for (i, &mine) in vb.path().iter().enumerate().filter(|(_, l)| inside(**l)) {
                    for (j, &theirs) in va.path().iter().enumerate().filter(|(_, l)| inside(**l)) {
                        let Some(conflict) = sim.conflict_between(mine, theirs) else {
                            continue;
                        };
                        if conflict.kind != ConflictKind::Cross {
                            continue;
                        }
                        let [[mine_start, mine_end], [their_start, their_end]] = conflict.slopes;
                        let (at_b, at_a) = (start_of(net, vb, i), start_of(net, va, j));
                        let entered = past(front_b, at_b + conflict.mine.start, mine_start, true)
                            > 0.0
                            && past(rear_b, at_b + conflict.mine.end, mine_end, false) < 0.0;
                        // One in a conflict the one above hasn't reached is
                        // let through ahead of it, the one above giving way.
                        let reached =
                            past(front_a, at_a + conflict.theirs.start, their_start, true) > 0.0;
                        let cleared =
                            past(rear_a, at_a + conflict.theirs.end, their_end, false) >= 0.0;
                        let geometry = net.lane(mine).geometry();
                        let along =
                            geometry.tangent_at(geometry.lane_pos(conflict.mine.start, 0.0));
                        let same_way = DVec2::from_angle(va.heading()).dot(along) > 0.0;
                        if entered && reached && !cleared && !same_way {
                            let into = past(front_b, at_b + conflict.mine.start, mine_start, true);
                            return Some(format!(
                                "{b:?} is {into:.3} m into its conflict with {a:?}, queued above it, before it has cleared: {b:?} on {mine:?} in {:?}, {a:?} on {theirs:?} of {:?}; queue {queue:?}",
                                conflict.mine, conflict.theirs,
                            ));
                        }
                    }
                }
            }
        }
    }
    None
}

/// Two vehicles whose bodies overlap, if any: of those whose spans along one
/// axis do, as in a sweep and prune, since bodies apart along any axis are
/// apart. The axis is at an angle to roads running east, north or between,
/// so cars queued on one are spread out along it.
pub(crate) fn collision(sim: &Simulation) -> Option<String> {
    let axis = DVec2::from_angle(std::f64::consts::FRAC_PI_6);
    let mut bodies: Vec<_> = (sim.vehicles())
        .map(|(id, v)| {
            let along = v.corners().map(|corner| axis.dot(corner));
            let from = along.into_iter().fold(f64::MAX, f64::min);
            let to = along.into_iter().fold(f64::MIN, f64::max);
            (from, to, id, v.corners())
        })
        .collect();
    bodies.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (i, &(_, to, a, body_a)) in bodies.iter().enumerate() {
        for &(_, _, b, body_b) in bodies[i + 1..].iter().take_while(|other| other.0 <= to) {
            if overlap(body_a, body_b) {
                return Some(format!("{a:?} and {b:?} collide"));
            }
        }
    }
    None
}

/// A vehicle whose body is well inside a lane outside junctions that it has no
/// record on, if any, other than lanes on its path and those its nose pokes
/// into past the end of a lane it is on: each vehicle has a record on every
/// lane it intersects (see `docs/multilane-car-following.md`).
pub(crate) fn uncovered(sim: &Simulation) -> Option<String> {
    const INSIDE: f64 = 0.05;
    let net = sim.network();
    let on = |lane, id| sim.occupants(lane).iter().any(|o| o.is_record_of(id));
    for (id, v) in sim.vehicles() {
        for (lane_id, lane) in net.lanes() {
            if lane.junction().is_some() || v.path().contains(&lane_id) || on(lane_id, id) {
                continue;
            }
            if lane.predecessors().iter().any(|&p| on(p, id)) {
                continue;
            }
            let g = lane.geometry();
            let inside = v.corners().iter().any(|&c| {
                let p = g.world_to_lane(c);
                p.s > INSIDE
                    && p.s < g.length() - INSIDE
                    && p.t < g.half_width(p, Side::Left) - INSIDE
                    && -p.t < g.half_width(p, Side::Right) - INSIDE
                    && g.lane_to_world(p).distance(c) < 0.01
            });
            if inside {
                return Some(format!("{id:?} on {:?} is in {lane_id:?}", v.lane()));
            }
        }
    }
    None
}
