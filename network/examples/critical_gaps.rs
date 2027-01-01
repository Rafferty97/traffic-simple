//! The shortest lag a car at rest at a give-way line goes ahead of, by the way
//! it turns, on the priority crossroads with one lane each way at 50 km/h, the
//! network tests' (see `tests/common/junctions.rs`): one car on the major road
//! coming at the limit, its lag the time it would take to reach the junction's
//! centre. Compare the Highway Capacity Manual's critical gaps, about 6.5 s
//! straight across a two-lane road, 7 s turning across it and 6 s turning into
//! it.
//!
//! `cargo run --release -p traffic-network --example critical_gaps`

use std::f64::consts::FRAC_PI_2;

use traffic_network::{Compiled, Sign, compile};
use traffic_sim::{Config, Driver, LaneId, Placement, Route, Simulation, VehicleId, VehicleSpec};

#[path = "../tests/common/junctions.rs"]
mod junctions;
#[path = "../tests/common/traffic.rs"]
mod traffic;

use traffic::Turn;

/// The length of a step, in seconds: 30 Hz.
const DT: f64 = 1.0 / 30.0;

/// How far a road's end, where its lanes come in, is from the crossroads'
/// centre, in meters: a lane's width and the builder's room beyond it, the
/// roads crossing square.
const TO_CENTRE: f64 = 3.5 + 6.0;

fn main() {
    let control = junctions::Control::Priority(Sign::GiveWay);
    let (net, roads) = junctions::junction([1, 1], FRAC_PI_2, [true; 4], control);
    let compiled = compile(&net).unwrap();
    // The arms east, north, west and south, the east–west road having
    // priority; each road's forward lane comes in.
    let lane_in = |k: usize| *compiled.lanes(roads[k].unwrap(), 0).last().unwrap();
    let through = traffic::lanes_through(&compiled);
    // From `from`'s lane in, the lane through turning `turn`.
    let way = |from: LaneId, turn: Turn| {
        let sim = compiled.sim_network();
        (through.iter())
            .find(|&&(lane, t)| t == turn && sim.lane(lane).predecessors() == [from])
            .map(|&(lane, _)| lane)
            .unwrap()
    };
    let (east, west, south) = (lane_in(0), lane_in(2), lane_in(3));
    let spec = VehicleSpec::passenger_car();
    let limit = junctions::SPEED;
    for turn in [Turn::Straight, Turn::Right, Turn::Left] {
        let minor_way = way(south, turn);
        // Turning near-side, it merges with traffic from the far side.
        let major_in = if turn == Turn::Left { east } else { west };
        let major_way = way(major_in, Turn::Straight);
        let mut accepted = None;
        for tenths in (20..140).rev() {
            let lag = f64::from(tenths) / 10.0;
            let mut sim = sim(&compiled);
            let length = sim.network().lane(south).geometry().length();
            let s = length - (spec.length - spec.rear_axle) - Driver::default().line_gap;
            let minor = insert(&mut sim, south, s, 0.0, minor_way);
            // Its front `lag` from the junction's centre, going straight on.
            let length = sim.network().lane(major_in).geometry().length();
            let front = (length + TO_CENTRE - limit * lag).max(0.0);
            let s = front - (spec.length - spec.rear_axle);
            let major = insert(&mut sim, major_in, s, limit, major_way);
            let (first, hardest) = race(&mut sim, minor, major, minor_way);
            if !first {
                break;
            }
            accepted = Some((lag, hardest));
        }
        match accepted {
            Some((lag, hardest)) => println!(
                "{turn:?}: goes ahead of lags down to {lag:.1} s, the major car then braking at most {:.2} m/s²",
                -hardest
            ),
            None => println!("{turn:?}: never goes ahead"),
        }
    }
}

/// A simulation of `compiled`, stepping at 30 Hz with the slower updates at
/// 10 Hz.
fn sim(compiled: &Compiled) -> Simulation {
    let network = compiled.sim_network().clone();
    Simulation::with_config(
        network,
        Config {
            dt: DT,
            macro_step: 3,
            lane_change: traffic_sim::LaneChangeParams::DEFAULT,
        },
    )
}

/// A default car on `lane` at `s` and `speed`, bound for the lane `through`
/// leads into.
fn insert(sim: &mut Simulation, lane: LaneId, s: f64, speed: f64, through: LaneId) -> VehicleId {
    let out = sim.network().lane(through).successors()[0];
    let to = sim.add_destination(&[out]);
    let at = Placement { lane, s, speed, route: Route::to(to) };
    sim.insert(VehicleSpec::passenger_car(), Driver::default(), at)
}

/// Runs for 20 s: whether the minor car reaches its lane through before the
/// major car is in the junction, and the major car's hardest acceleration.
fn race(sim: &mut Simulation, minor: VehicleId, major: VehicleId, through: LaneId) -> (bool, f64) {
    let mut first = None;
    let mut hardest = 0.0f64;
    for _ in 0..(20.0 / DT) as u32 {
        sim.step();
        if let Some(v) = sim.get(major) {
            hardest = hardest.min(v.accel());
            if first.is_none() && sim.network().lane(v.path()[0]).junction().is_some() {
                first = Some(false);
            }
        }
        if first.is_none() && sim.get(minor).is_some_and(|v| v.path()[0] == through) {
            first = Some(true);
        }
    }
    (first == Some(true), hardest)
}
