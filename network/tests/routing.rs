//! Vehicles routed to destinations: each takes the lane changes and turns its
//! route needs, and leaves the network where it was sent.

use std::collections::HashMap;

use traffic_network::{Network, Sign, compile};
use traffic_sim::{Driver, LaneId, Placement, Route, VehicleClass, VehicleSpec};

mod common;
use common::junctions;
use common::traffic::{self, Uniform, steps};

const SPEED: f64 = 50.0 / 3.6;

/// Sends a car alone from every entry lane to every exit it has a way to, one
/// after another, and checks each leaves by its exit. Returns how many it
/// sent.
fn every_car_leaves_by_its_exit(net: &Network) -> usize {
    let mut sim = compile(net).unwrap().simulate();
    let exits = traffic::exits(&mut sim);
    let mut sent = 0;
    for entry in traffic::entries(&sim) {
        for &exit in &exits {
            if sim.time_to(exit, VehicleClass::Car, entry).is_none() {
                continue;
            }
            let at = Placement { lane: entry, s: 5.0, speed: SPEED, route: Route::to(exit) };
            let driver = Driver { seed: 1, ..Driver::default() };
            let id = sim.insert(VehicleSpec::passenger_car(), driver, at);
            let mut last = entry;
            // Long enough to wait at every red light on the way.
            for _ in 0..steps(600.0) {
                match sim.get(id) {
                    Some(v) => last = v.lane(),
                    None => break,
                }
                sim.step();
            }
            assert!(
                sim.get(id).is_none(),
                "{entry:?} to {exit:?}: still going on {last:?}"
            );
            assert!(
                sim.destination(exit).contains(&last),
                "{entry:?} to {exit:?} ({:?}) left by {last:?}",
                sim.destination(exit)
            );
            sent += 1;
        }
    }
    sent
}

#[test]
fn a_car_sent_to_each_exit_of_a_crossroads_leaves_by_it() {
    for lanes in 1..=3 {
        // From every lane in, to each of the three roads out but its own.
        let sent = every_car_leaves_by_its_exit(&junctions::signalised_crossroads(lanes));
        assert_eq!(sent, 4 * lanes * 3, "{lanes} lanes");
        let priority = junctions::priority_crossroads([lanes, lanes], Sign::GiveWay);
        assert_eq!(every_car_leaves_by_its_exit(&priority), 4 * lanes * 3);
    }
}

#[test]
fn a_car_sent_to_each_exit_of_a_hook_turn_crossroads_leaves_by_it() {
    // From each road's lane in, to each of the other three roads, the one on
    // its right by a hook turn.
    assert_eq!(
        every_car_leaves_by_its_exit(&junctions::hook_crossroads().0),
        4 * 3
    );
}

#[test]
fn a_car_sent_to_each_exit_of_a_grid_leaves_by_it() {
    let sent = every_car_leaves_by_its_exit(&junctions::grid(3, 3, 2, 100.0));
    // From each of the twelve roads in from the edge, two lanes each, to each
    // road out, its own too, round a block.
    assert_eq!(sent, 12 * 2 * 12);
}

#[test]
fn a_car_sent_off_the_freeway_takes_the_off_ramp() {
    // From both freeway lanes and the on-ramp, to the freeway's end and the
    // off-ramp.
    assert_eq!(
        every_car_leaves_by_its_exit(&common::traffic::ramps().0),
        3 * 2
    );
}

/// Sends cars into `net` for a quarter of an hour, one every 1.5 s into a
/// random entry lane, each to a random exit it has a way to: how many left by
/// their exit, and how many by another.
fn busy(net: &Network) -> (usize, usize) {
    let mut sim = compile(net).unwrap().simulate();
    let exits = traffic::exits(&mut sim);
    let entries = traffic::entries(&sim);
    let mut uniform = Uniform::new(1);
    let mut sent = HashMap::new();
    let (mut right, mut wrong) = (0, 0);
    let mut lanes: Vec<(traffic_sim::VehicleId, LaneId)> = Vec::new();
    for step in 0..steps(900.0) {
        if step.is_multiple_of(steps(1.5)) {
            let entry = entries[uniform.pick(entries.len())];
            let ways: Vec<_> = (exits.iter())
                .filter(|&&e| sim.time_to(e, VehicleClass::Car, entry).is_some())
                .collect();
            let exit = *ways[uniform.pick(ways.len())];
            let driver = Driver { seed: step, ..Driver::default() };
            if let Some(id) = traffic::try_car(&mut sim, entry, driver, Route::to(exit)) {
                sent.insert(id, exit);
            }
        }
        lanes.clear();
        lanes.extend(sim.vehicles().map(|(id, v)| (id, v.lane())));
        sim.step();
        for &(id, lane) in &lanes {
            if sim.get(id).is_none() {
                match sim.destination(sent[&id]).contains(&lane) {
                    true => right += 1,
                    false => wrong += 1,
                }
            }
        }
    }
    (right, wrong)
}

#[test]
fn in_busy_traffic_nearly_every_car_leaves_by_its_exit() {
    for net in [
        junctions::grid(4, 4, 2, 100.0),
        junctions::signalised_crossroads(3),
    ] {
        // Those that miss a lane change in traffic take the best way from where
        // they are, which may lead elsewhere.
        let (right, wrong) = busy(&net);
        assert!(
            right > 400 && wrong * 100 <= right,
            "{right} right, {wrong} wrong"
        );
    }
}
