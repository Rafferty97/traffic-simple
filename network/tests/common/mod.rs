//! What the network tests share. Each test file uses only some of it.
#![allow(dead_code)]

use glam::DVec2;
use traffic_network::{Compiled, Network, Path, Road, RoadId, RoadLane, kmh};
use traffic_sim::{LaneId, Side, Simulation};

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
fn overlap(a: [DVec2; 4], b: [DVec2; 4]) -> bool {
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
