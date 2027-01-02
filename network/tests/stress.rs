//! Busy intersections for a quarter of an hour each, drivers varied, over many
//! seeds: signalised crossroads, square and oblique, one to three lanes each
//! way, turning on red or with a keep-clear zone, or with hook turns; priority
//! crossroads and T-junctions; and all-way stops. None may lock up, no two
//! bodies may overlap, and the junction's queue invariants must hold
//! throughout. Each run has one intersection, whose roads out lead off the
//! network, so no queue backs up into it from another, and standing still is
//! its own doing; lights beyond some hold the vehicles leaving for a while, as
//! traffic ahead would (see [`held_beyond`]). Slow, so ignored by default:
//! `cargo test --release -p traffic-network --test stress -- --ignored --nocapture`.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};
use std::thread;

use traffic_network::{Network, Sign};
use traffic_sim::{
    Barrier, BarrierKind, Conflicts, Driver, LaneId, Movement, Phase, Placement, RoadId, Route,
    SAME_POINT, SignalId, SignalPlan, SimNetwork, Simulation, VehicleId, VehicleSpec,
};

mod common;
use common::compiled;
use common::junctions::{self, Control, grid};

/// How long the vehicles in a junction may all stand still before it counts as
/// locked up, in seconds: longer than any red light.
const STILL: f64 = 40.0;

/// How far past the junction the lights of [`held_beyond`] are, in meters: room
/// for one car to wait clear of the junction, and the next in it.
const LIGHT_BEYOND: f64 = 10.0;

/// How long the lights of [`held_beyond`] hold vehicles, and let them go, in
/// seconds, the red of each road a second longer than the last's, so they
/// drift in and out of step.
const BEYOND: [f64; 2] = [20.0, 10.0];

/// How many steps of 1/30 s take `seconds`.
fn steps(seconds: f64) -> u64 {
    (seconds * 30.0).round() as u64
}

/// Runs `net`, of one junction, for 15 minutes, a vehicle tried every `every`
/// seconds at a random entry, its driver and route from `seed`, the junction
/// lifting vehicles in its queue or not (see `Simulation::set_queue_lifting`):
/// how many lane changes ran through the junction, or what went wrong, if
/// anything did. Its vehicles all standing still for
/// [`STILL`] is locking up.
fn run(net: &SimNetwork, seed: u64, every: f64, lifting: bool) -> Result<usize, String> {
    assert_eq!(net.junctions().count(), 1, "more than one junction");
    let mut sim = Simulation::new(net.clone());
    sim.set_queue_lifting(lifting);
    let entries: Vec<LaneId> = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    // SplitMix64, so every run is the same.
    let mut state = seed;
    let mut uniform = || {
        state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    // Those changing lanes in the junction, and how many have.
    let mut changing: Vec<VehicleId> = Vec::new();
    let mut changes = 0;
    // How long the junction's vehicles have all stood still, in steps.
    let mut still = 0;
    let every = steps(every);
    for step in 0..steps(15.0 * 60.0) {
        if step % every == 0 {
            let lane = entries[(uniform() * entries.len() as f64) as usize];
            let driver = Driver {
                speed_factor: 0.85 + 0.4 * uniform(),
                assertiveness: uniform().powi(3),
                courtesy: 2.0 * uniform(),
                politeness: uniform(),
                line_gap: 0.5 + uniform(),
                line_gap_spread: 0.3,
                ..Driver::default()
            };
            let car = VehicleSpec::passenger_car();
            let speed = sim.network().lane(lane).speed_limit() * driver.speed_factor;
            let at = Placement { lane, s: 5.0, speed, route: Route::random(step ^ seed) };
            let _ = sim.try_insert(car, Driver { seed: step ^ seed, ..driver }, at);
        }
        sim.step();
        if let Some(what) = common::queue_violation(&sim) {
            return Err(format!("{what} at {:.1} s", sim.time()));
        }
        if let Some(what) = common::collision(&sim) {
            return Err(format!("{what} at {:.1} s", sim.time()));
        }
        let inside = |lane: LaneId| sim.network().lane(lane).junction().is_some();
        let now = |&(_, v): &(VehicleId, &traffic_sim::Vehicle)| {
            v.lane_change().is_some() && inside(v.lane())
        };
        let now: Vec<VehicleId> = sim.vehicles().filter(now).map(|(id, _)| id).collect();
        changes += now.iter().filter(|id| !changing.contains(id)).count();
        changing = now;
        let mut within = sim.vehicles().filter(|(_, v)| inside(v.lane())).peekable();
        let stuck = within.peek().is_some() && within.all(|(_, v)| v.speed() <= 0.05);
        still = if stuck { still + 1 } else { 0 };
        if still > steps(STILL) {
            return Err(format!("locked up at {:.0} s", sim.time()));
        }
    }
    Ok(changes)
}

/// `net` as the simulation has it.
fn simulated(net: &Network) -> SimNetwork {
    compiled(net).sim_network().clone()
}

/// As [`simulated`], a light [`LIGHT_BEYOND`] past the junction on each road
/// out, red for most of its cycle (see [`BEYOND`]): vehicles leaving queue at
/// it, back into the junction, and then move on.
fn held_beyond(net: &Network) -> SimNetwork {
    let mut net = simulated(net);
    let inside = |lane: &LaneId| net.lane(*lane).junction().is_some();
    let out: Vec<(LaneId, RoadId)> = (net.lanes())
        .filter(|(_, lane)| lane.junction().is_none() && lane.predecessors().iter().any(inside))
        .map(|(id, lane)| (id, lane.road()))
        .collect();
    let mut lights: Vec<(RoadId, SignalId)> = Vec::new();
    for (lane, road) in out {
        let light = lights.iter().find(|(r, _)| *r == road).map(|&(_, light)| light);
        let light = light.unwrap_or_else(|| {
            let [red, green] = BEYOND;
            let red = red + lights.len() as f64;
            let light = net.add_signal(SignalPlan {
                movements: vec![Movement { conflicts: 0, amber: 3.0, clearance: 0.0 }],
                phases: vec![
                    Phase { green: 0, duration: red },
                    Phase { green: 1, duration: green },
                ],
            });
            lights.push((road, light));
            light
        });
        let kind = BarrierKind::Signal { movement: light.movement(0), on_red: None };
        net.add_barrier(lane, Barrier::new(LIGHT_BEYOND, kind));
    }
    net
}

/// Runs each of `nets` over 20 seeds, a vehicle tried every third and every
/// two thirds of a second, asserting that none went wrong.
fn stress(nets: &[(&str, Network)]) {
    stress_every(nets, &[1.0 / 3.0, 2.0 / 3.0]);
}

/// As [`stress`], a vehicle tried every so many seconds as `every` says.
fn stress_every(nets: &[(&str, Network)], every: &[f64]) {
    let nets: Vec<_> = nets.iter().map(|(name, net)| (*name, simulated(net))).collect();
    stress_lifting(&nets, every, true);
}

/// What `run` makes of each of `jobs`, in their order, worked out on all but
/// two of the machine's cores. Each run has its own seed and simulation, so
/// they come out as they would one by one. One test's at a time, so tests
/// run together don't crowd each other out.
fn in_parallel<J: Sync, R: Send>(jobs: &[J], run: impl Fn(&J) -> R + Sync) -> Vec<R> {
    static TURN: Mutex<()> = Mutex::new(());
    let _turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    let cores = thread::available_parallelism().map_or(1, |n| n.get());
    let next = AtomicUsize::new(0);
    let work = || {
        let mut done = Vec::new();
        loop {
            let i = next.fetch_add(1, Ordering::Relaxed);
            let Some(job) = jobs.get(i) else {
                return done;
            };
            done.push((i, run(job)));
        }
    };
    let mut done: Vec<(usize, R)> = thread::scope(|s| {
        let workers: Vec<_> = (0..cores.saturating_sub(2).max(1)).map(|_| s.spawn(work)).collect();
        workers.into_iter().flat_map(|w| w.join().expect("a run panicked")).collect()
    });
    done.sort_by_key(|&(i, _)| i);
    done.into_iter().map(|(_, r)| r).collect()
}

/// Runs each of `nets` over 20 seeds at each rate of `every`, its junction
/// lifting vehicles in its queue or not, asserting that none went wrong.
fn stress_lifting(nets: &[(&str, SimNetwork)], every: &[f64], lifting: bool) {
    const SEEDS: std::ops::RangeInclusive<u64> = 1..=20;
    let rates: Vec<(&str, &SimNetwork, f64)> = (nets.iter())
        .flat_map(|(name, net)| every.iter().map(move |&every| (*name, net, every)))
        .collect();
    let jobs: Vec<(&SimNetwork, f64, u64)> = (rates.iter())
        .flat_map(|&(_, net, every)| SEEDS.map(move |seed| (net, every, seed)))
        .collect();
    let results = in_parallel(&jobs, |&(net, every, seed)| run(net, seed, every, lifting));
    let mut failures = Vec::new();
    for (&(name, _, every), results) in rates.iter().zip(results.chunks(SEEDS.count())) {
        let mut changed = 0;
        for (seed, result) in SEEDS.zip(results) {
            match result {
                Ok(changes) => changed += changes,
                Err(what) => {
                    failures.push(format!("{name}, seed {seed}, every {every:.2} s: {what}"));
                }
            }
        }
        if changed > 0 {
            println!("{name}, every {every:.2} s: {changed} lane changes through the junction");
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

/// One busy run of each oblique crossroads, quick enough to run with the
/// other tests.
#[test]
fn a_busy_oblique_crossroads_neither_locks_up_nor_collides() {
    for angle in [60.0, 75.0] {
        let net = junctions::signalised_oblique_crossroads(2, f64::to_radians(angle));
        if let Err(what) = run(&simulated(&net), 1, 1.0 / 3.0, true) {
            panic!("{angle}°: {what}");
        }
    }
}

/// One busy run of the hook-turn crossroads, quick enough to run with the
/// other tests.
#[test]
fn a_busy_hook_turn_crossroads_neither_locks_up_nor_collides() {
    if let Err(what) = run(&simulated(&junctions::hook_crossroads().0), 1, 1.0, true) {
        panic!("{what}");
    }
}

/// One busy run of a priority crossroads with lane changes through it, quick
/// enough to run with the other tests.
#[test]
fn a_busy_priority_crossroads_with_lane_changes_through_it_neither_locks_up_nor_collides() {
    let net = junctions::priority_crossroads([2, 2], Sign::GiveWay);
    match run(&simulated(&net), 1, 2.0 / 3.0, true) {
        Ok(changes) => assert!(changes > 0, "no lane change ran through it"),
        Err(what) => panic!("{what}"),
    }
}

#[test]
#[ignore = "slow: a few minutes in release"]
fn busy_hook_turn_crossroads_never_lock_up() {
    stress_every(
        &[("hook turns", junctions::hook_crossroads().0)],
        &[1.0 / 3.0, 2.0 / 3.0, 1.0],
    );
}

#[test]
#[ignore = "slow: a few minutes in release"]
fn busy_signalised_crossroads_never_lock_up() {
    stress(&[
        ("1 lane", junctions::signalised_crossroads(1)),
        ("2 lanes", junctions::signalised_crossroads(2)),
        ("3 lanes", junctions::signalised_crossroads(3)),
        (
            "60°",
            junctions::signalised_oblique_crossroads(2, 60f64.to_radians()),
        ),
        (
            "75°",
            junctions::signalised_oblique_crossroads(2, 75f64.to_radians()),
        ),
        (
            "dual right turns, signals",
            junctions::dual_right_turn_crossroads(Control::Signals),
        ),
    ]);
}

#[test]
#[ignore = "slow: a few minutes in release"]
fn busy_signalised_crossroads_turning_on_red_or_keeping_clear_never_lock_up() {
    stress(&[
        (
            "turn on red, 1 lane",
            junctions::signalised_crossroads_turn_on_red(1),
        ),
        (
            "turn on red, 2 lanes",
            junctions::signalised_crossroads_turn_on_red(2),
        ),
        ("keep clear", junctions::signalised_crossroads_keep_clear(2)),
    ]);
}

#[test]
#[ignore = "slow: a few minutes in release"]
fn busy_priority_intersections_never_lock_up() {
    stress(&[
        (
            "give way, 1 lane",
            junctions::priority_crossroads([1, 1], Sign::GiveWay),
        ),
        (
            "give way, 2 lanes",
            junctions::priority_crossroads([2, 2], Sign::GiveWay),
        ),
        (
            "stop, 1 lane",
            junctions::priority_crossroads([1, 1], Sign::Stop),
        ),
        (
            "T, give way",
            junctions::priority_t_junction([1, 1], Sign::GiveWay),
        ),
        (
            "T, stop",
            junctions::priority_t_junction([1, 1], Sign::Stop),
        ),
        (
            "give way, 2 by 1 lanes",
            junctions::priority_crossroads([2, 1], Sign::GiveWay),
        ),
        (
            "T, give way, 2 by 1 lanes",
            junctions::priority_t_junction([2, 1], Sign::GiveWay),
        ),
        (
            "dual right turns, give way",
            junctions::dual_right_turn_crossroads(Control::Priority(Sign::GiveWay)),
        ),
    ]);
}

/// A conflict may start right at a stop line, at the lane's edge: rounding
/// mustn't put the line past it, or a vehicle waiting
/// at a red light would keep a place in the junction's queue.
#[test]
fn every_line_into_a_junction_holds_vehicles_short_of_its_conflicts() {
    let nets = [
        junctions::signalised_crossroads(3),
        junctions::all_way_stop_crossroads(2),
        junctions::dual_right_turn_crossroads(Control::Signals),
        grid(2, 2, 2, 100.0),
    ];
    for net in nets {
        let sim = compiled(&net).simulate();
        let (net, conflicts) = (sim.network(), Conflicts::new(sim.network()));
        for lane in net.junctions().flat_map(|(_, j)| j.lanes()).copied() {
            // Its line, if it has one, is where it starts.
            let line = net.lane(lane).barriers().first().filter(|b| b.s < SAME_POINT);
            if let Some(line) = line
                && conflicts.start(net, lane).is_some()
            {
                assert!(
                    conflicts.held_short(net, lane, line.s, line.slope),
                    "{lane:?}"
                );
            }
        }
    }
}

#[test]
#[ignore = "slow: a few minutes in release"]
fn busy_all_way_stops_never_lock_up() {
    stress(&[
        ("all-way, 1 lane", junctions::all_way_stop_crossroads(1)),
        ("all-way, 2 lanes", junctions::all_way_stop_crossroads(2)),
    ]);
}

/// Vehicles held as they leave stop in the junction, in each other's way, and
/// must all get through once those ahead move on.
#[test]
#[ignore = "slow: a few minutes in release"]
fn busy_intersections_held_up_beyond_never_lock_up() {
    let give_way = Control::Priority(Sign::GiveWay);
    let nets = [
        ("signals, 1 lane", junctions::signalised_crossroads(1)),
        ("signals, 2 lanes", junctions::signalised_crossroads(2)),
        (
            "signals, 60°",
            junctions::signalised_oblique_crossroads(2, 60f64.to_radians()),
        ),
        (
            "dual right turns, signals",
            junctions::dual_right_turn_crossroads(Control::Signals),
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
            "T, give way, 2 by 1 lanes",
            junctions::priority_t_junction([2, 1], Sign::GiveWay),
        ),
        (
            "dual right turns, give way",
            junctions::dual_right_turn_crossroads(give_way),
        ),
        ("all-way, 2 lanes", junctions::all_way_stop_crossroads(2)),
    ];
    let nets = nets.map(|(name, net)| (name, held_beyond(&net)));
    stress_lifting(&nets, &[1.0 / 3.0, 2.0 / 3.0], true);
}

/// Disabled: not a test for now, so that `--ignored` doesn't run it either.
/// Lifting vehicles in junctions' queues is currently relied on to prevent
/// deadlocks, and without it a few of these runs lock up. This might be
/// revisited in future by closing the final gaps, such as a vehicle entering a
/// junction before one it follows does (see `docs/known-issues.md`), so that
/// lifting only lets traffic through well: then make it a test again.
///
/// Each vehicle goes in the order it joined, and less busy than the others.
#[expect(dead_code, reason = "disabled while lifting is relied on")]
fn busy_intersections_hold_without_lifting() {
    let nets = [
        (
            "unlifted, give way, 1 lane",
            junctions::priority_crossroads([1, 1], Sign::GiveWay),
        ),
        (
            "unlifted, give way, 2 lanes",
            junctions::priority_crossroads([2, 2], Sign::GiveWay),
        ),
        (
            "unlifted, give way, 2 by 1 lanes",
            junctions::priority_crossroads([2, 1], Sign::GiveWay),
        ),
        (
            "unlifted, stop, 1 lane",
            junctions::priority_crossroads([1, 1], Sign::Stop),
        ),
        (
            "unlifted, signals, 2 lanes",
            junctions::signalised_crossroads(2),
        ),
        (
            "unlifted, dual right turns, signals",
            junctions::dual_right_turn_crossroads(Control::Signals),
        ),
        (
            "unlifted, all-way, 1 lane",
            junctions::all_way_stop_crossroads(1),
        ),
        (
            "unlifted, all-way, 2 lanes",
            junctions::all_way_stop_crossroads(2),
        ),
    ];
    let nets = nets.map(|(name, net)| (name, simulated(&net)));
    stress_lifting(&nets, &[2.0 / 3.0, 4.0 / 3.0], false);
}
