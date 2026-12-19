use glam::DVec2;
use traffic_sim::{Lane, RoadId, SimNetwork, VehicleId};

use super::*;

/// A straight lane `length` long at 50 km/h, its far end leaving the network,
/// and its id, the same for every one built.
fn straight(length: f64) -> (Simulation, LaneId) {
    let points = [DVec2::ZERO, DVec2::new(length, 0.0)];
    let lane = Lane::new(&points, 3.5, 50.0 / 3.6, RoadId(0)).unwrap();
    let mut network = SimNetwork::new();
    let id = network.add_lane(lane);
    (Simulation::new(network), id)
}

/// Runs `sim` and `demand` for `seconds`, returning every vehicle inserted, by
/// when it was first seen.
fn run(sim: &mut Simulation, demand: &mut Demand, seconds: f64) -> Vec<(f64, VehicleId)> {
    let mut seen = std::collections::HashSet::new();
    let mut inserted = Vec::new();
    while sim.time() < seconds {
        sim.step();
        demand.step(sim);
        for (id, _) in sim.vehicles() {
            if seen.insert(id) {
                inserted.push((sim.time(), id));
            }
        }
    }
    inserted
}

#[test]
fn a_flow_inserts_about_as_many_vehicles_as_it_says() {
    let (mut sim, lane) = straight(1000.0);
    let mut demand = Demand::new(1);
    demand.flow(Flow { lane, per_hour: 1200.0, to: None });
    let inserted = run(&mut sim, &mut demand, 600.0);
    // 200 expected, Poisson's deviation about 14.
    assert!((160..=240).contains(&inserted.len()), "{}", inserted.len());
    assert!(demand.waiting() < 5, "{} waiting", demand.waiting());
    // Not in step: some headways are short, some long.
    let gaps: Vec<f64> = inserted.windows(2).map(|w| w[1].0 - w[0].0).collect();
    let (shortest, longest) =
        gaps.iter().fold((f64::MAX, 0.0f64), |(a, b), &g| (a.min(g), b.max(g)));
    assert!(shortest < 1.5 && longest > 8.0, "{shortest} to {longest}");
}

#[test]
fn more_than_a_lane_can_take_waits_at_its_entry_rather_than_vanishing() {
    let (mut sim, lane) = straight(1000.0);
    let mut demand = Demand::new(2);
    demand.flow(Flow { lane, per_hour: 6000.0, to: None });
    let inserted = run(&mut sim, &mut demand, 300.0);
    // About 500 arrive, more than a lane carries.
    assert!(inserted.len() < 300, "{} inserted", inserted.len());
    let arrived = inserted.len() as u32 + demand.waiting();
    assert!((420..=580).contains(&arrived), "{arrived} arrived");
}

#[test]
fn the_same_seed_gives_the_same_vehicles_and_a_clone_starts_again() {
    // When each vehicle came in, and how fast.
    let trace = |demand: &mut Demand| {
        let (mut sim, _) = straight(1000.0);
        let inserted = run(&mut sim, demand, 120.0);
        let at =
            |&(t, id): &(f64, VehicleId)| (t.to_bits(), sim.get(id).map(|v| v.speed().to_bits()));
        inserted.iter().map(at).collect::<Vec<_>>()
    };
    let (_, lane) = straight(1000.0);
    let mut demand = Demand::new(3);
    demand.flow(Flow { lane, per_hour: 900.0, to: None });
    let start = demand.clone();
    let first = trace(&mut demand);
    assert!(first.len() > 10);
    assert_eq!(trace(&mut start.clone()), first);
    let mut other = Demand::new(4);
    other.flow(Flow { lane, per_hour: 900.0, to: None });
    assert_ne!(trace(&mut other), first);
}

#[test]
fn a_flow_bound_somewhere_routes_its_vehicles_there() {
    let (mut sim, lane) = straight(1000.0);
    let end = sim.add_destination(&[lane]);
    let mut demand = Demand::new(5);
    demand.flow(Flow { lane, per_hour: 1800.0, to: Some(end) });
    let inserted = run(&mut sim, &mut demand, 30.0);
    assert!(!inserted.is_empty());
    for (_, id) in inserted {
        if sim.get(id).is_some() {
            assert_eq!(sim.route(id), Some(Route::to(end)));
        }
    }
}

#[test]
fn a_flow_s_rate_can_change_as_it_runs() {
    let (mut sim, lane) = straight(1000.0);
    let mut demand = Demand::new(6);
    let flow = demand.flow(Flow { lane, per_hour: 0.0, to: None });
    assert!(
        run(&mut sim, &mut demand, 60.0).is_empty(),
        "none at no rate"
    );
    demand.set_rate(flow, 1800.0);
    let inserted = run(&mut sim, &mut demand, 180.0);
    // 60 expected over the two minutes, Poisson's deviation about 8.
    assert!((40..=80).contains(&inserted.len()), "{}", inserted.len());
}
