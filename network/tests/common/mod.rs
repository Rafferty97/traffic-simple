//! What the network tests share.

use glam::DVec2;
use traffic_sim::Simulation;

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
