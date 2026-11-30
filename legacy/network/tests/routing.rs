//! Vehicles routed to destinations through a hook-turn crossroads, which the
//! rebuilt network doesn't have until slice 5: each leaves where it was sent.
//! The rebuilt network's routing tests cover the rest.

use traffic_network_legacy::{compile, scenarios};
use traffic_sim::{
    DestinationId, Driver, LaneId, Placement, Route, Simulation, VehicleClass, VehicleSpec,
};

mod common;

const SPEED: f64 = 50.0 / 3.6;

/// Each exit of the network, the lanes leading nowhere grouped by road,
/// registered as a destination.
fn exits(sim: &mut Simulation) -> Vec<DestinationId> {
    let mut roads: Vec<(traffic_sim::RoadId, Vec<LaneId>)> = Vec::new();
    for (id, lane) in sim.network().lanes() {
        if lane.successors().is_empty() {
            match roads.iter_mut().find(|(road, _)| *road == lane.road()) {
                Some((_, lanes)) => lanes.push(id),
                None => roads.push((lane.road(), vec![id])),
            }
        }
    }
    let roads: Vec<Vec<LaneId>> = roads.into_iter().map(|(_, lanes)| lanes).collect();
    roads.iter().map(|lanes| sim.add_destination(lanes)).collect()
}

/// Sends a car alone from every entry lane to every exit it has a way to, one
/// after another, and checks each leaves by its exit. Returns how many it sent.
fn every_car_leaves_by_its_exit(net: &traffic_network_legacy::RoadNetwork) -> usize {
    let mut sim = common::sim(compile(net).unwrap().sim);
    let exits = exits(&mut sim);
    let entries: Vec<LaneId> = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    let mut sent = 0;
    for &entry in &entries {
        for &exit in &exits {
            if sim.time_to(exit, VehicleClass::Car, entry).is_none() {
                continue;
            }
            let at = Placement { lane: entry, s: 5.0, speed: SPEED, route: Route::to(exit) };
            let id = sim.insert(
                VehicleSpec::passenger_car(),
                Driver { seed: 1, ..Driver::default() },
                at,
            );
            let mut last = entry;
            // Long enough to wait at every red light on the way.
            for _ in 0..(600.0 / common::DT) as usize {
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
fn a_car_sent_to_each_exit_of_a_hook_turn_crossroads_leaves_by_it() {
    let sent = every_car_leaves_by_its_exit(&scenarios::hook_turn_crossroads(SPEED));
    // From each of the four lanes in, to each of the three roads out but its
    // own; none from the tram tracks in, which cars may not use.
    assert_eq!(sent, 4 * 3);
}
