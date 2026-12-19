//! Dead ends: lanes with no successors that vehicles don't leave the network
//! by, as a lane dropped too abruptly to follow its taper is. Drivers on random
//! routes change out of them in good time, stop short of the end with room to
//! change out where they can't, and never take one at a fork.

use std::collections::HashMap;

use glam::DVec2;
use traffic_sim::{Driver, Lane, LaneId, Placement, Route, SimNetwork, Simulation, VehicleId};

mod common;
use common::{car, driver, lane_id, steps};

const LIMIT: f64 = 14.0;
const WIDTH: f64 = 3.5;

/// Two lanes side by side for 300 m, lane 0 on the left, then lane 0 alone
/// for 300 m more: lane 1 ends at 300 m, a dead end, and lane 2 runs on from
/// lane 0.
fn dropped() -> SimNetwork {
    let road = common::alone();
    let lane = |x0: f64, x1: f64, y: f64| {
        Lane::new(&[DVec2::new(x0, y), DVec2::new(x1, y)], WIDTH, LIMIT, road).unwrap()
    };
    let mut net = common::network_of(vec![
        lane(0.0, 300.0, 0.0),
        lane(0.0, 300.0, -WIDTH).with_exits(false),
        lane(300.0, 600.0, 0.0).with_road(common::alone()),
    ]);
    net.set_adjacent(lane_id(0), lane_id(1), true, true);
    net.connect(lane_id(0), lane_id(2));
    net.validate().unwrap();
    net
}

fn at(lane: u32, s: f64, speed: f64, seed: u64) -> Placement {
    Placement { lane: lane_id(lane), s, speed, route: Route::random(seed) }
}

fn random_driver(seed: u64) -> Driver {
    Driver { seed, ..driver() }
}

#[test]
fn a_lane_with_no_successors_exits_unless_it_is_a_dead_end() {
    let net = dropped();
    assert!(net.lane(lane_id(2)).exits());
    assert!(!net.lane(lane_id(1)).exits() && net.lane(lane_id(1)).dead_end());
    // One with successors neither exits nor is a dead end, whatever its flag.
    assert!(!net.lane(lane_id(0)).exits() && !net.lane(lane_id(0)).dead_end());
}

#[test]
fn drivers_change_out_of_a_dead_end_and_leave_only_where_the_network_ends() {
    let mut sim = common::sim(dropped());
    // Last seen on each lane, by vehicle.
    let mut last: HashMap<VehicleId, LaneId> = HashMap::new();
    let (mut seed, mut into_dead_end, mut left) = (0, 0, 0);
    for step in 0..steps(240.0) {
        // A car into each lane every 6 s, where there is room.
        if step % steps(6.0) == 0 {
            for lane in [0, 1] {
                seed += 1;
                let placed =
                    sim.try_insert(car(), random_driver(seed), at(lane, 10.0, LIMIT, seed));
                into_dead_end += u32::from(lane == 1 && placed.is_ok());
            }
        }
        sim.step();
        let now: HashMap<VehicleId, LaneId> =
            sim.vehicles().map(|(id, v)| (id, v.lane())).collect();
        for (id, lane) in &last {
            if !now.contains_key(id) {
                left += 1;
                assert_eq!(*lane, lane_id(2), "{id:?} left the network from {lane:?}");
            }
        }
        last = now;
    }
    // Nobody is stuck at the dead end.
    for (id, v) in sim.vehicles() {
        assert!(
            v.lane() != lane_id(1) || v.speed() > 1.0 || v.lane_pos().s < 250.0,
            "{id:?}"
        );
    }
    assert!(into_dead_end > 30 && left > 60, "{into_dead_end} {left}");
}

#[test]
fn boxed_in_a_driver_waits_on_a_dead_end_and_changes_out_once_it_can() {
    let mut sim = common::sim(dropped());
    // A queue held beside the dead end's last 100 m, with no gap to change
    // into, and a car coming up the dead end beside it.
    let queue: Vec<VehicleId> = (0..15)
        .map(|k| {
            let blocker = sim.insert(car(), driver(), at(0, 296.0 - 7.0 * k as f64, 0.0, 0));
            sim.hold(blocker);
            blocker
        })
        .collect();
    let id = sim.insert(car(), random_driver(1), at(1, 220.0, 8.0, 1));
    run(&mut sim, 30.0);
    let v = sim.get(id).expect("it doesn't leave by the dead end");
    assert_eq!(v.lane(), lane_id(1));
    assert!(
        v.speed() < 0.1 && v.intent().wants_change(),
        "{} {:?}",
        v.speed(),
        v.intent()
    );
    // Let go, the queue moves off, and it changes out and leaves along lane 2.
    for blocker in queue {
        sim.release(blocker);
    }
    let mut changed = false;
    for _ in 0..steps(60.0) {
        sim.step();
        match sim.get(id) {
            Some(v) => changed |= v.lane() != lane_id(1),
            None => break,
        }
    }
    assert!(
        changed && sim.get(id).is_none(),
        "{:?}",
        sim.get(id).map(|v| v.lane())
    );
}

#[test]
fn random_routes_never_take_a_branch_that_is_a_dead_end() {
    // Lane 0 forking at 100 m into lane 1, a dead end with no lane beside, and
    // lane 2, which leads on.
    let lane = |points: &[DVec2]| Lane::new(points, WIDTH, LIMIT, common::alone()).unwrap();
    let mut net = common::network_of(vec![
        lane(&[DVec2::new(0.0, 0.0), DVec2::new(100.0, 0.0)]),
        lane(&[DVec2::new(100.0, 0.0), DVec2::new(160.0, 10.0)]).with_exits(false),
        lane(&[DVec2::new(100.0, 0.0), DVec2::new(160.0, -10.0)]),
    ]);
    net.connect(lane_id(0), lane_id(1));
    net.connect(lane_id(0), lane_id(2));
    net.validate().unwrap();
    let mut sim = common::sim(net);
    for seed in 0..40 {
        let id = sim.insert(
            car(),
            random_driver(seed),
            at(0, 50.0 + seed as f64, LIMIT, seed),
        );
        assert_eq!(sim.get(id).unwrap().path()[1], lane_id(2), "seed {seed}");
    }
}

fn run(sim: &mut Simulation, seconds: f64) {
    for _ in 0..steps(seconds) {
        sim.step();
    }
}
