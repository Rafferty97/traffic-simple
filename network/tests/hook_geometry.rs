//! A hook turn's two legs built as roads, as a scenario once built them to
//! show their shape: the second leg's tight turn merging into the near-side
//! road's lane.

use std::f64::consts::FRAC_PI_2;

use glam::DVec2;
use traffic_network::{Network, Path, Road, RoadId, RoadLane, Station, kmh};
use traffic_sim::{Route, Side};

mod common;
use common::compiled;
use common::traffic::{Uniform, steps, try_car};

const WIDTH: f64 = 3.5;

fn road(path: Path, lanes: Vec<RoadLane>) -> Road {
    Road {
        path,
        speed_limit: kmh(50.0),
        skew: Default::default(),
        buffers: vec![],
        forward: lanes,
        reverse: vec![],
    }
}

/// The scenario's network: an approach north to the origin forking straight
/// on and into a bay 5.5 m left over 10 m, 9.5 m long; from the bay's top, a
/// second leg 0.3 m straight, then turning right by 37° over 1.3 m, then
/// round a circle of a wheelbase over sin 37° until heading east on the
/// near-side lane's line, 2.1 m past the waiting nose; that lane, and the
/// road out east, both joined into it.
fn network() -> (Network, RoadId) {
    let mut net = Network::new(Side::Left);
    let lane = || RoadLane::new(0.0, WIDTH);
    let (over, slide, bay) = (5.5, 10.0, 9.5);
    let top = slide + bay;
    let approach = net.add_road(road(
        Path::new(DVec2::new(0.0, -100.0)).line_to(DVec2::ZERO),
        vec![lane()],
    ));
    let straight = net.add_road(road(
        Path::new(DVec2::ZERO).line_to(DVec2::new(0.0, 60.0)),
        vec![lane()],
    ));
    let first = net.add_road(road(
        Path::new(DVec2::ZERO).line_to(DVec2::new(0.0, top)),
        vec![RoadLane::through(vec![
            Station::new(0.0, 0.0, WIDTH),
            Station::new(slide, over, WIDTH),
        ])],
    ));
    // The second leg, as the scenario solves it at its defaults: full lock.
    let (wheelbase, lock, stub) = (2.7_f64, 37.0_f64.to_radians(), 0.3);
    let bend = 1.9_f64.max(1.3 / lock);
    let radius = wheelbase / lock.sin();
    let at = DVec2::new(
        -over + bend * (1.0 - lock.cos()),
        top + stub + bend * lock.sin(),
    );
    let centre = at + radius * DVec2::new(lock.cos(), -lock.sin());
    let sweep = FRAC_PI_2 - lock;
    let to = (at - centre).to_angle() - sweep;
    let landed = centre + radius * DVec2::from_angle(to);
    let path = Path::new(DVec2::new(-over, top))
        .line_to(DVec2::new(-over, top + stub))
        .arc_to(DVec2::new(-over + bend, top + stub), -lock)
        .arc_to(centre, -sweep);
    let second = net.add_road(road(path, vec![lane()]));
    let near_side = net.add_road(road(
        Path::new(DVec2::new(-60.0, landed.y)).line_to(landed),
        vec![lane()],
    ));
    let out = net.add_road(road(
        Path::new(landed).line_to(landed + DVec2::new(60.0, 0.0)),
        vec![lane()],
    ));
    net.join(approach, straight);
    net.join(approach, first);
    net.join(first, second);
    net.join(second, out);
    net.join(near_side, out);
    (net, approach)
}

#[test]
fn cars_through_a_hook_turn_s_tight_merging_turn_keep_a_record_on_the_lane_they_follow() {
    // The merge cuts the second leg where it starts to overlap the near-side
    // lane, leaving a piece of it under a metre long, which a body turned
    // across it overhangs; each step checks, in a debug build, that every
    // vehicle has a record on the lane it follows.
    let (net, approach) = network();
    let compiled = compiled(&net);
    let mut sim = compiled.simulate();
    let entry = compiled.lanes(approach, 0)[0];
    let mut uniform = Uniform::new(1);
    let mut inserted = 0;
    for step in 0..steps(120.0) {
        if step.is_multiple_of(steps(4.0))
            && try_car(&mut sim, entry, uniform.driver(step), Route::random(step)).is_some()
        {
            inserted += 1;
        }
        sim.step();
    }
    let left = inserted - sim.vehicles().count();
    assert!(left > inserted / 2, "{left} of {inserted} left");
}
