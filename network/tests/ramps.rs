//! A freeway with an on-ramp, whose acceleration lane is dropped, and an
//! off-ramp: traffic keeps moving, and every body has a record on each lane
//! it is in.

use traffic_network::compile;
use traffic_sim::{Driver, Placement, Route, Side, VehicleSpec};

mod common;
use common::traffic::{self, Flowing, Uniform, steps};

/// Runs the ramps for `seconds` at `flow` vehicles an hour into each entry,
/// drivers varied, going at random at the fork, asserting that traffic keeps
/// leaving and that every body has a record on each lane it is in.
fn ramps_traffic(flow: f64, seconds: f64) {
    let mut sim = compile(&traffic::ramps().0).unwrap().simulate();
    let entries = traffic::entries(&sim);
    let mut uniform = Uniform::new(1);
    let mut flowing = Flowing::default();
    let mut credit = 0.0;
    for step in 1..=steps(seconds) {
        sim.step();
        if step % 5 == 0
            && let Some(what) = common::uncovered(&sim)
        {
            panic!("{what} with no record there at {:.2} s", sim.time());
        }
        let n = entries.len() as f64;
        credit = f64::min(credit + flow / 3600.0 * n / 30.0, n);
        if credit >= 1.0 {
            let lane = entries[uniform.pick(entries.len())];
            let seed = (uniform.draw() * 1e9) as u64;
            let driver = uniform.driver(seed);
            if traffic::try_car(&mut sim, lane, driver, Route::random(seed)).is_some() {
                credit -= 1.0;
                flowing.entered();
            }
        }
        flowing.check(&sim, step, 0, "ramps");
    }
}

/// At a light 300 vehicles an hour into each entry, traffic on the freeway
/// keeps moving.
#[test]
fn a_freeway_with_ramps_in_light_traffic_never_locks_up() {
    ramps_traffic(300.0, 600.0);
}

/// In freely flowing traffic, drivers varied and changing lanes, every vehicle
/// has a record on each lane its body is in: around the lane drop, where the
/// acceleration lane bends in toward a lane vehicles are leaving, and where the
/// off-ramp parts.
#[test]
fn a_freeway_with_ramps_keeps_a_record_on_every_lane_a_body_is_in() {
    ramps_traffic(900.0, 180.0);
}

/// A car on the acceleration lane's taper and one changing into the left lane
/// beside it there, level with it, both crawling: one goes ahead of the other,
/// and both get through. Changing into the merge's stretch, the one changing
/// isn't ordered by the merge, and measured along each one's own lane, angled
/// a little apart there, each found the other's rear ahead of its own and
/// followed it, and both stopped for good (see `docs/known-issues.md`).
#[test]
#[ignore = "known issue: a lane change into a merge's stretch can deadlock"]
fn two_cars_level_in_a_lane_drop_s_taper_both_get_through() {
    let (net, [_, beside, ..]) = traffic::ramps();
    let c = compile(&net).unwrap();
    for ahead in [-1.0, -0.5, -0.2, 0.0, 0.2, 0.5, 1.0] {
        let mut sim = c.simulate();
        let place = |lane: usize, s: f64| Placement {
            route: Route::random(1),
            ..c.place(beside, lane, s, 2.0).unwrap()
        };
        let car = VehicleSpec::passenger_car();
        let tapering = sim.insert(car, Driver::default(), place(0, 240.0));
        let changing = sim.insert(car, Driver::default(), place(2, 240.0 + ahead));
        sim.change_lane(changing, Side::Left).unwrap();
        for _ in 0..steps(60.0) {
            sim.step();
        }
        for id in [tapering, changing] {
            assert!(
                sim.get(id).is_none(),
                "{ahead} m ahead: {id:?} is still there"
            );
        }
    }
}
