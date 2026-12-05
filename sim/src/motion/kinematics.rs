//! The kinematic bicycle model, driven by the front axle's course.

use glam::DVec2;

/// The heading of a body, `dir` now, once its front axle has gone `distance`
/// straight on along `along`, with its rear axle `wheelbase` behind it: exact.
///
/// A rear axle can't slide sideways, so it moves along the body, and the path
/// it traces is the tractrix of the front axle's: the kinematic bicycle model
/// driven by the front axle's path rather than by a steering angle. With `φ` the
/// angle from the body to the way its front axle goes, `dφ/ds = −sin φ / L`
/// along a straight, so `tan(φ/2)` falls as `e^{−s/L}`: one exponential, and no
/// trigonometry, `tan(φ/2)` being `(dir × along) / (1 + dir · along)`. Its rear
/// axle is `wheelbase` behind its front, along the heading.
pub(crate) fn trail(dir: DVec2, along: DVec2, distance: f64, wheelbase: f64) -> DVec2 {
    let half = dir.perp_dot(along) / (1.0 + dir.dot(along));
    let half = half * (-distance / wheelbase).exp();
    let (cos, sin) = ((1.0 - half * half), 2.0 * half);
    // `along` turned back by `φ`, over `1 + tan²(φ/2)`.
    let turned = DVec2::new(cos * along.x + sin * along.y, cos * along.y - sin * along.x);
    turned / (1.0 + half * half)
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn straight_on_the_body_keeps_its_heading() {
        let dir = trail(DVec2::X, DVec2::X, 3.7, 2.7);
        assert!(dir.distance(DVec2::X) < 1e-15);
        let dir = trail(DVec2::X, DVec2::Y, 0.0, 2.7);
        assert!(dir.distance(DVec2::X) < 1e-15);
    }

    #[test]
    fn its_heading_is_the_tractrix_s() {
        // From square across the way it goes, against the tractrix's heading
        // integrated in micrometre steps.
        let wheelbase = 2.7;
        for (start, distance) in [
            (DVec2::Y, 1.0),
            (DVec2::from_angle(0.3), 5.0),
            (DVec2::from_angle(-1.2), 0.4),
        ] {
            let exact = trail(start, DVec2::X, distance, wheelbase);
            let mut angle = start.to_angle();
            let steps = (distance / 1e-6) as usize;
            for _ in 0..steps {
                // dθ/ds = sin(φ) / L, φ the angle from the body to the way on.
                angle += (-angle).sin() / wheelbase * (distance / steps as f64);
            }
            assert!(
                exact.distance(DVec2::from_angle(angle)) < 1e-6,
                "{exact} against {angle}"
            );
            assert!((exact.length() - 1.0).abs() < 1e-15);
        }
    }

    #[test]
    fn round_a_circle_the_rear_axle_runs_inside_the_front() {
        // The front axle on a circle of radius r, as a polyline of short
        // chords: the rear settles at about √(r² − L²) from its centre.
        let (r, wheelbase) = (10.0, 2.7);
        let on = |a: f64| r * DVec2::new(a.sin(), 1.0 - a.cos());
        let (mut front, mut dir) = (DVec2::ZERO, DVec2::X);
        for i in 1..=4000 {
            let next = on(i as f64 * 0.003);
            dir = trail(
                dir,
                (next - front).normalize(),
                next.distance(front),
                wheelbase,
            );
            front = next;
        }
        let inside = (r * r - wheelbase * wheelbase).sqrt();
        let rear = front - wheelbase * dir;
        assert!((rear.distance(DVec2::new(0.0, r)) - inside).abs() < 1e-4);
    }
}
