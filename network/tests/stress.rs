//! Busy intersections for a quarter of an hour each, drivers varied, over many
//! seeds: signalised crossroads, square and oblique, one to three lanes each
//! way, turning on red or with a keep-clear zone, or with hook turns; priority crossroads and
//! T-junctions; all-way stops; and grids of signalised and priority crossroads
//! joined by short roads. None may lock up, no two bodies may overlap, and the
//! junction's queue invariants must hold throughout. A grid may gridlock, as a
//! queue backs up from one crossroads through the next and round to the first,
//! which the design allows: that is counted and printed, not failed. Slow, so
//! ignored by default:
//! `cargo test --release -p traffic-network --test stress -- --ignored --nocapture`.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};
use std::thread;

use traffic_network::{Network, Sign};
use traffic_sim::{
    Conflicts, Driver, JunctionId, LaneId, Placement, Route, SAME_POINT, Simulation, VehicleSpec,
};

mod common;
use common::compiled;
use common::junctions::{self, Control, grid};

/// How long the vehicles in a junction may all stand still before it counts as
/// locked up, in seconds: longer than any red light.
const STILL: f64 = 40.0;

/// How many steps of 1/30 s take `seconds`.
fn steps(seconds: f64) -> u64 {
    (seconds * 30.0).round() as u64
}

/// Runs `net` for 15 minutes, a vehicle tried every `every` seconds at a random
/// entry, its driver and route from `seed`: how many times it gridlocked, or
/// what went wrong.
///
/// A junction whose vehicles all stand still for [`STILL`] is locked up,
/// unless meanwhile one of them has had nowhere to go: the lane it leaves the
/// junction by has had a vehicle stopped too near its start to leave room for
/// it. That is gridlock, a queue backed up from beyond, and counts as one; the
/// junction is then watched afresh.
fn run(net: &Network, seed: u64, every: f64) -> Result<usize, String> {
    run_lifting(net, seed, every, true)
}

/// As [`run`], the junctions lifting vehicles in their queues or not (see
/// `Simulation::set_queue_lifting`).
fn run_lifting(net: &Network, seed: u64, every: f64, lifting: bool) -> Result<usize, String> {
    let mut sim = compiled(net).simulate();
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
    let mut gridlocks = 0;
    // How long each junction's vehicles have all stood still, in steps, and
    // whether a queue has backed up into it from beyond meanwhile.
    let junctions: Vec<JunctionId> = sim.network().junctions().map(|(id, _)| id).collect();
    let mut still = vec![0u64; junctions.len()];
    let mut backed = vec![false; still.len()];
    let (every, check) = (steps(every), 1);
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
        if step % check != 0 {
            continue;
        }
        if let Some(what) = common::queue_violation(&sim) {
            return Err(format!("{what} at {:.1} s", sim.time()));
        }
        if let Some(what) = common::collision(&sim) {
            return Err(format!("{what} at {:.1} s", sim.time()));
        }
        // Each junction's vehicles, whether any is moving.
        let net = sim.network();
        let mut any = vec![false; still.len()];
        let mut moving = vec![false; still.len()];
        for (_, v) in sim.vehicles() {
            if let Some(j) = net.lane(v.lane()).junction() {
                let j = junctions.iter().position(|&k| k == j).expect("a junction of the network");
                any[j] = true;
                moving[j] |= v.speed() > 0.05;
            }
        }
        for j in 0..still.len() {
            if !any[j] || moving[j] {
                (still[j], backed[j]) = (0, false);
                continue;
            }
            still[j] += check;
            backed[j] = backed[j] || backed_up(&sim, junctions[j]);
            if steps(STILL) < still[j] {
                if !backed[j] {
                    return Err(format!("junction {j} locked up at {:.0} s", sim.time()));
                }
                gridlocks += 1;
                (still[j], backed[j]) = (0, false);
            }
        }
    }
    Ok(gridlocks)
}

/// Whether a vehicle stopped in junction `j`, or queued for it, has no room on
/// the lane it leaves it by: a vehicle there is stopped short of a car's length
/// and minimum gap from its start. Or one in its queue has stopped on its way out, its rear
/// axle past the junction's lanes, so it waits on traffic beyond.
fn backed_up(sim: &Simulation, junction: JunctionId) -> bool {
    let net = sim.network();
    // On its way out, its path's lanes in the junction behind it, not ahead.
    let stuck_leaving = sim.queue(junction).iter().any(|&id| {
        sim.get(id).is_some_and(|v| {
            let ahead = v.path().iter().any(|&l| net.lane(l).junction() == Some(junction));
            v.speed() <= 0.05 && net.lane(v.lane()).junction().is_none() && !ahead
        })
    });
    if stuck_leaving {
        return true;
    }
    let inside = |l: LaneId| net.lane(l).junction() == Some(junction);
    // Stopped in the junction, or queued for it at its mouth, its stop line
    // at its road's end, and nowhere to go on the lane it leaves by: the
    // first past the junction's on its path.
    let queued = sim.queue(junction);
    sim.vehicles()
        .filter(|&(id, v)| (inside(v.lane()) || queued.contains(&id)) && v.speed() <= 0.05)
        .any(|(_, v)| {
            let after = v.path().iter().skip_while(|&&l| !inside(l));
            let Some(&exit) = after.into_iter().find(|&&l| !inside(l)) else {
                return false;
            };
            let room = v.spec().length + v.spec().min_gap;
            sim.occupants(exit)
                .iter()
                .filter(|o| !o.is_ghost())
                .any(|o| o.s() < room && sim.get(o.id).is_some_and(|w| w.speed() <= 0.05))
        })
}

/// Runs each of `nets` over 20 seeds, a vehicle tried every third and every
/// two thirds of a second, asserting that none went wrong.
fn stress(nets: &[(&str, Network)]) {
    stress_every(nets, &[1.0 / 3.0, 2.0 / 3.0]);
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

/// As [`stress`], a vehicle tried every so many seconds as `every` says, and
/// printing how many runs of each network gridlocked.
fn stress_every(nets: &[(&str, Network)], every: &[f64]) {
    stress_lifting(nets, every, true);
}

/// As [`stress_every`], the junctions lifting vehicles in their queues or not
/// (see [`run_lifting`]).
fn stress_lifting(nets: &[(&str, Network)], every: &[f64], lifting: bool) {
    const SEEDS: std::ops::RangeInclusive<u64> = 1..=20;
    let rates: Vec<(&str, &Network, f64)> = (nets.iter())
        .flat_map(|(name, net)| every.iter().map(move |&every| (*name, net, every)))
        .collect();
    let jobs: Vec<(&Network, f64, u64)> = (rates.iter())
        .flat_map(|&(_, net, every)| SEEDS.map(move |seed| (net, every, seed)))
        .collect();
    let results = in_parallel(&jobs, |&(net, every, seed)| {
        run_lifting(net, seed, every, lifting)
    });
    let mut failures = Vec::new();
    for (&(name, _, every), results) in rates.iter().zip(results.chunks(SEEDS.count())) {
        let mut gridlocked = 0;
        for (seed, result) in SEEDS.zip(results) {
            match result {
                Ok(gridlocks) => gridlocked += usize::from(*gridlocks > 0),
                Err(what) => {
                    failures.push(format!("{name}, seed {seed}, every {every:.2} s: {what}"))
                }
            }
        }
        if gridlocked > 0 {
            println!("{name}, every {every:.2} s: {gridlocked} of 20 runs gridlocked");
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
        if let Err(what) = run(&net, 1, 1.0 / 3.0) {
            panic!("{angle}°: {what}");
        }
    }
}

/// One busy run of the hook-turn crossroads, quick enough to run with the
/// other tests.
#[test]
fn a_busy_hook_turn_crossroads_neither_locks_up_nor_collides() {
    if let Err(what) = run(&junctions::hook_crossroads().0, 1, 1.0) {
        panic!("{what}");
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

#[test]
#[ignore = "slow: a few minutes in release"]
fn busy_grids_never_lock_up() {
    stress_every(
        &[
            ("grid, 1 lane", grid(4, 4, 1, 100.0)),
            ("grid, 2 lanes", grid(4, 4, 2, 100.0)),
        ],
        &[1.0 / 3.0, 2.0 / 3.0, 4.0 / 3.0],
    );
}

/// Junctions shouldn't need lifting to keep from locking up, only to let
/// traffic through well, so each vehicle goes in the order it joined, and
/// less busy.
#[test]
#[ignore = "slow: a few minutes in release"]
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
        ("unlifted, grid, 2 lanes", grid(4, 4, 2, 100.0)),
    ];
    stress_lifting(&nets, &[2.0 / 3.0, 4.0 / 3.0], false);
}
