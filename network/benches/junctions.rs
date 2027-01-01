//! Headless benchmark: one simulation step of compiled networks with junctions
//! and merges, with the no-op debug sink. Cars keep arriving at every entry
//! lane, more than get through, so queues build up as it runs: each step
//! measured is of the same minute of traffic after two to settle (see
//! `support`). The
//! networks are the network tests' (see `tests/common`).

use std::f64::consts::FRAC_PI_2;

use criterion::{Criterion, criterion_group, criterion_main};
use traffic_network::{Network, compile};
use traffic_sim::{Config, Driver, LaneId, Placement, Route, Simulation, VehicleSpec};

#[path = "../tests/common/junctions.rs"]
mod junctions;
mod support;
#[path = "../tests/common/traffic.rs"]
mod traffic;

/// The length of a step, in seconds: 30 Hz.
const DT: f64 = 1.0 / 30.0;

/// A simulation of `net`, stepping at 30 Hz with the slower updates at 10 Hz,
/// and its entry lanes.
fn build(net: &Network) -> (Simulation, Vec<LaneId>) {
    let network = compile(net).unwrap().sim_network().clone();
    let sim = Simulation::with_config(
        network,
        Config {
            dt: DT,
            macro_step: 3,
            lane_change: traffic_sim::LaneChangeParams::DEFAULT,
        },
    );
    let entries = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    (sim, entries)
}

/// How many steps take `seconds`.
fn steps(seconds: f64) -> u64 {
    (seconds / DT).round() as u64
}

/// One step, after trying a car every `every` steps at the entries in turn.
fn step(sim: &mut Simulation, entries: &[LaneId], every: u64, n: &mut u64) {
    if n.is_multiple_of(every) {
        let lane = entries[(*n / every) as usize % entries.len()];
        let speed = sim.network().lane(lane).speed_limit();
        let at = Placement { lane, s: 5.0, speed, route: Route::random(*n) };
        let _ = sim.try_insert(
            VehicleSpec::passenger_car(),
            Driver { seed: *n, ..Driver::default() },
            at,
        );
    }
    *n += 1;
    sim.step();
}

fn junctions(c: &mut Criterion) {
    let mut group = c.benchmark_group("junction_step");
    let crossroads = |control| junctions::junction([2; 2], FRAC_PI_2, [true; 4], control).0;
    let cases = [
        // More than it can take, so queues build up on every way in. With no
        // control but the junction itself, then signalised.
        (
            "crossroads_2",
            crossroads(junctions::Control::None),
            steps(1.0 / 3.0),
        ),
        (
            "signals_2",
            junctions::signalised_crossroads(2),
            steps(1.0 / 3.0),
        ),
        ("ramps", traffic::ramps().0, steps(0.5)),
    ];
    for (name, net, every) in cases {
        let (mut sim, entries) = build(&net);
        let mut n = 0;
        // Into steady traffic before measuring.
        for _ in 0..(120.0 / DT) as usize {
            step(&mut sim, &entries, every, &mut n);
        }
        // The same minute of traffic each time (see `support`).
        let fresh = || (Simulation::restore(sim.state().clone()), n);
        group.bench_function(name, |b| {
            support::windowed(b, fresh, |(sim, n)| step(sim, &entries, every, n))
        });
    }
    group.finish();
}

criterion_group!(benches, junctions);
criterion_main!(benches);
