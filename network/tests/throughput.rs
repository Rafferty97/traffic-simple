//! How much traffic busy intersections and grids get through, measured rather
//! than checked: each scenario runs for 10 minutes over [`SEEDS`] seeds, a car
//! tried at a random entry every second (every half second on the grids),
//! drivers varied as in the stress test. It prints how many cars got through,
//! and how many vehicle-seconds were spent at rest: waiting at a line, any
//! vehicle, queued at a junction or not, as a car waits at a stop line or a
//! turner inside for a gap; or stuck in a junction's queue, short of nothing it
//! waits at. A turner waiting just inside has its rear axle, and so its lane,
//! still on the road it came in by, so the queue says who is in a junction.
//! None has a reference to pass or fail against: run it before and after a
//! change to compare,
//! `cargo test --release -p traffic-network --test throughput -- --ignored --nocapture`.
//! A change that alters one decision alters every run from there on, and a
//! few long episodes, gridlocks above all, make up much of the time stuck, so
//! over [`SEEDS`] seeds it can move by tens of percent from noise alone: widen
//! the seeds before reading much into a change of that size.

use traffic_network::{Network, Sign, compile};
use traffic_sim::{Route, SimNetwork, Vehicle};

mod common;
use common::junctions;
use common::traffic::{self, Uniform, steps};

/// How many seeds each scenario runs over.
const SEEDS: u64 = 10;

/// How near, in meters, a vehicle's front is to the next barrier it hasn't
/// committed to when it waits at it: its gap to lines, their spread, and how
/// far back it may come to rest, with room to spare.
const AT_LINE: f64 = 3.0;

/// Whether `vehicle` is waiting at a line: its front within [`AT_LINE`] of the
/// next barrier on its path it hasn't committed to, where the barrier's line
/// is nearest it across its lane, as a line slanting across it reaches a
/// corner first.
fn at_a_line(net: &SimNetwork, vehicle: &Vehicle) -> bool {
    let axle = vehicle.lane_pos().s;
    let front = axle - vehicle.spec().rear_axle + vehicle.spec().length;
    let (mut start, mut rank) = (0.0, 0);
    for (j, &lane) in vehicle.path().iter().enumerate() {
        for barrier in net.lane(lane).barriers() {
            if j == 0 && barrier.s <= axle {
                continue;
            }
            if rank == usize::from(vehicle.committed()) {
                let half = 0.5 * vehicle.spec().width;
                return start + barrier.s - barrier.slope.abs() * half - front < AT_LINE;
            }
            rank += 1;
        }
        start += net.lane(lane).geometry().length();
        if start - front > AT_LINE {
            return false;
        }
    }
    false
}

/// How a run went: how many cars got through, and how many vehicle-seconds
/// were spent at rest, waiting at a line, queued or not, and stuck in a
/// junction's queue short of any line.
#[derive(Default)]
struct Totals {
    through: usize,
    waiting: f64,
    stuck: f64,
}

/// Runs `net` for `minutes`, a car tried every `every` seconds at a random
/// entry, its driver and route from `seed`.
fn run(net: &Network, seed: u64, every: f64, minutes: f64) -> Totals {
    let mut sim = compile(net).unwrap().simulate();
    let entries = traffic::entries(&sim);
    let mut uniform = Uniform::new(seed);
    let mut inserted = Vec::new();
    let mut totals = Totals::default();
    let dt = sim.config().dt;
    for step in 0..steps(minutes * 60.0) {
        if step.is_multiple_of(steps(every)) {
            let lane = entries[uniform.pick(entries.len())];
            let driver = uniform.driver(step ^ seed);
            if let Some(id) = traffic::try_car(&mut sim, lane, driver, Route::random(step ^ seed)) {
                inserted.push(id);
            }
        }
        sim.step();
        let net = sim.network();
        let queued = |id| net.junctions().any(|(j, _)| sim.queue(j).contains(&id));
        for (id, v) in sim.vehicles().filter(|(_, v)| v.speed() < 0.05) {
            if at_a_line(net, v) {
                totals.waiting += dt;
            } else if queued(id) {
                totals.stuck += dt;
            }
        }
    }
    totals.through = inserted.iter().filter(|&&id| sim.get(id).is_none()).count();
    totals
}

#[test]
#[ignore = "a measurement, not a check: slow, and prints its results"]
fn busy_intersections_and_grids_get_traffic_through() {
    let nets = [
        ("signals, 1 lane", junctions::signalised_crossroads(1)),
        ("signals, 2 lanes", junctions::signalised_crossroads(2)),
        ("signals, 3 lanes", junctions::signalised_crossroads(3)),
        (
            "turn on red, 2 lanes",
            junctions::signalised_crossroads_turn_on_red(2),
        ),
        (
            "keep clear, 2 lanes",
            junctions::signalised_crossroads_keep_clear(2),
        ),
        (
            "give way, 1 lane",
            junctions::priority_crossroads([1, 1], Sign::GiveWay),
        ),
        (
            "give way, 2 lanes",
            junctions::priority_crossroads([2, 2], Sign::GiveWay),
        ),
        (
            "T, stop",
            junctions::priority_t_junction([1, 1], Sign::Stop),
        ),
        ("all-way, 1 lane", junctions::all_way_stop_crossroads(1)),
        ("all-way, 2 lanes", junctions::all_way_stop_crossroads(2)),
        ("grid, 1 lane", junctions::grid(4, 4, 1, 100.0)),
        ("grid, 2 lanes", junctions::grid(4, 4, 2, 100.0)),
    ];
    for (name, net) in &nets {
        let every = if name.starts_with("grid") { 0.5 } else { 1.0 };
        let mut sum = Totals::default();
        for seed in 1..=SEEDS {
            let run = run(net, seed, every, 10.0);
            sum.through += run.through;
            sum.waiting += run.waiting;
            sum.stuck += run.stuck;
        }
        let Totals { through, waiting, stuck } = sum;
        println!(
            "{name}: {through} through; at rest, {waiting:.0} vehicle-seconds waiting at a \
             line and {stuck:.0} stuck in a junction"
        );
    }
}
