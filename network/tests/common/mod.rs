//! What the network tests share. Each test file uses only some of it.
#![allow(dead_code)]

pub mod junctions;
pub mod traffic;

use glam::DVec2;
use traffic_network::{Compiled, Network, Path, Road, RoadId, RoadLane, compile, kmh};
use traffic_sim::{ConflictKind, LaneId, Side, Simulation};

/// `net` compiled, with nothing wrong with it.
pub fn compiled(net: &Network) -> Compiled {
    assert_eq!(warnings(net), "");
    compile(net).unwrap()
}

/// What compiling `net` warns of, a line each.
pub fn warnings(net: &Network) -> String {
    let c = compile(net).unwrap_or_else(|error| panic!("{error}"));
    let lines: Vec<String> = c.warnings().iter().map(|w| w.to_string()).collect();
    lines.join("\n")
}

/// Steps `sim` for `seconds`, panicking if two bodies ever overlap.
pub fn run(sim: &mut Simulation, seconds: f64) {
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
pub fn overlap(a: [DVec2; 4], b: [DVec2; 4]) -> bool {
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
pub fn out(k: usize) -> DVec2 {
    DVec2::from_angle(k as f64 * std::f64::consts::FRAC_PI_2)
}

/// A crossroads of four roads, each 100 m out from 10 m off its centre, one
/// lane each way of `width`, a `median` wide between them, traffic keeping
/// left: each road's forward lane going out, on its left, and its reverse lane
/// coming in. Each lane coming in connects to the other three roads' lanes
/// going out, but no U-turns.
pub fn crossroads(widths: [f64; 4], median: f64) -> (Network, [RoadId; 4]) {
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
pub fn through(c: &Compiled, from: RoadId, to: RoadId) -> LaneId {
    let sim = c.sim_network();
    let lane_in = c.lanes(from, 1)[0];
    let lane_out = c.lanes(to, 0)[0];
    let mut found = sim.lane(lane_in).successors().iter().copied();
    found.find(|&t| sim.lane(t).successors() == [lane_out]).expect("a lane through")
}

/// How far a vehicle's front may be into a conflict it shouldn't have entered,
/// in meters, before it counts: the backstop's margin lets one committing just
/// as another does stop a little way in.
const ENTERED: f64 = 0.5;

/// The first of the junctions' queue invariants that doesn't hold, if any (see
/// `docs/DESIGN.md`, Queue invariants), described:
///
/// 1. Of two queued vehicles following one lane, the one ahead is queued first.
/// 2. No queued vehicle is well into a crossing conflict with one queued above
///    it that hasn't cleared it, unless following it the same general way, as
///    the junction lets it.
///
/// A cycle shows as a lockup.
pub fn queue_violation(sim: &Simulation) -> Option<String> {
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
                let (mine, theirs) = (vb.lane(), va.lane());
                let Some(conflict) = net.conflict_between(mine, theirs) else {
                    continue;
                };
                if conflict.kind != ConflictKind::Cross {
                    continue;
                }
                let front = vb.lane_pos().s - vb.spec().rear_axle + vb.spec().length;
                let rear = va.lane_pos().s - va.spec().rear_axle;
                let entered = front > conflict.mine.start + ENTERED
                    && front - vb.spec().length < conflict.mine.end;
                let cleared = rear >= conflict.theirs.end;
                // One in a conflict the one above hasn't reached
                // is let through ahead of it, the one above giving way.
                let reached = rear + va.spec().length > conflict.theirs.start;
                let geometry = net.lane(mine).geometry();
                let along = geometry.tangent_at(geometry.lane_pos(conflict.mine.start, 0.0));
                let same_way = DVec2::from_angle(va.heading()).dot(along) > 0.0;
                if entered && reached && !cleared && !same_way {
                    return Some(format!(
                        "{b:?} is in its conflict with {a:?}, queued above it, before it has cleared: {b:?} on {mine:?} front {front:.2} in {:?}, {a:?} on {theirs:?} rear {rear:.2} of {:?}; queue {queue:?}",
                        conflict.mine, conflict.theirs,
                    ));
                }
            }
        }
    }
    None
}

/// Two vehicles whose bodies overlap, if any.
pub fn collision(sim: &Simulation) -> Option<String> {
    let bodies: Vec<_> = sim.vehicles().map(|(id, v)| (id, v.corners())).collect();
    for (i, &(a, body_a)) in bodies.iter().enumerate() {
        for &(b, body_b) in &bodies[i + 1..] {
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
pub fn uncovered(sim: &Simulation) -> Option<String> {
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
