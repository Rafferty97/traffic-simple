//! Lane-change decisions under LMRS, through intents and ghost records.

use glam::DVec2;
use std::collections::HashMap;

use traffic_sim::{
    DebugEvent, Group, Lane, LaneChangeIntent, Placement, Route, SimNetwork, VehicleId,
};

mod common;
use common::lane_id;
use common::{Terms, car};

use common::{DT, SAFE_BRAKING};
const SPEED_LIMIT: f64 = 14.0;
/// The least time a driver indicates before changing lanes, in seconds, as
/// the simulation has it.
const MIN_INDICATING: f64 = 0.5;

type Sim = common::Watched<Terms>;

/// Two straight 500 m lanes, lane 0 on the left of lane 1, with changes allowed
/// both ways.
fn two_lanes() -> Sim {
    two_lanes_with(Terms::default())
}

fn two_lanes_with<C: common::Collect>(sink: C) -> common::Watched<C> {
    let lane = |y: f64| {
        let points = [DVec2::new(0.0, y), DVec2::new(500.0, y)];
        Lane::new(&points, 3.5, SPEED_LIMIT, common::alone()).unwrap()
    };
    let mut network = SimNetwork::new();
    network.add_lanes(vec![lane(3.5), lane(0.0)].into_iter());
    network.set_adjacent(lane_id(0), lane_id(1), true, true);
    common::watched(network, sink)
}

fn place(lane: u32, s: f64, speed: f64) -> Placement {
    Placement { lane: lane_id(lane), s, speed, route: Route::default() }
}

fn run(sim: &mut Sim, seconds: f64, mut each: impl FnMut(&Sim)) {
    for _ in 0..(seconds / DT) as usize {
        sim.step();
        each(sim);
    }
}

#[test]
fn overtakes_a_stopped_car_after_indicating() {
    let mut sim = two_lanes();
    let blocker = sim.insert(car(), common::driver(), place(1, 100.0, 0.0));
    sim.hold(blocker);
    let id = sim.insert(car(), common::driver(), place(1, 20.0, 10.0));

    let (mut indicated_at, mut changed_at, mut time) = (None, None, 0.0);
    run(&mut sim, 15.0, |sim| {
        time += DT;
        let v = sim.get(id).unwrap();
        if let LaneChangeIntent::Indicating { since, .. } = v.intent() {
            indicated_at.get_or_insert(since);
        }
        if v.lane() == lane_id(0) {
            changed_at.get_or_insert(time);
        }
    });
    let indicated = indicated_at.expect("never indicated");
    let changed = changed_at.expect("never changed lanes");
    assert!(
        changed - indicated >= MIN_INDICATING,
        "indicated for only {} s",
        changed - indicated
    );
    // It passed the stopped car.
    assert!(sim.get(id).unwrap().lane_pos().s > 110.0);
}

#[test]
fn waits_for_a_fast_car_in_the_target_lane() {
    let mut sim = two_lanes();
    let blocker = sim.insert(car(), common::driver(), place(1, 150.0, 0.0));
    sim.hold(blocker);
    // Closing on the stopped car, so it has every reason to change at once and
    // politeness alone won't hold it back.
    let id = sim.insert(car(), common::driver(), place(1, 85.0, 8.0));
    // A fast car in the free lane, just behind: changing now would cut it off.
    let fast = sim.insert(car(), common::driver(), place(0, 70.0, SPEED_LIMIT));

    let mut hardest = 0.0f64;
    let mut changed_behind_fast = None;
    run(&mut sim, 20.0, |sim| {
        hardest = hardest.min(sim.get(fast).unwrap().accel());
        let v = sim.get(id).unwrap();
        if v.lane() == lane_id(0) && changed_behind_fast.is_none() {
            let f = sim.get(fast).unwrap();
            changed_behind_fast = Some(f.lane_pos().s > v.lane_pos().s);
        }
    });
    assert_eq!(
        changed_behind_fast,
        Some(true),
        "should change once the fast car is past"
    );
    // With room to, it passes the stopped car.
    assert!(sim.get(id).unwrap().lane_pos().s > 160.0, "it got stuck");
    assert!(
        hardest >= -SAFE_BRAKING,
        "the fast car braked at {hardest} m/s²"
    );
}

#[test]
fn ghosts_brake_nobody() {
    let mut sim = two_lanes();
    let blocker = sim.insert(car(), common::driver(), place(1, 100.0, 0.0));
    sim.hold(blocker);
    let id = sim.insert(car(), common::driver(), place(1, 40.0, 6.0));
    // Close behind in the target lane, so the change waits and the ghost stays.
    let follower = sim.insert(car(), common::driver(), place(0, 30.0, 8.0));

    let mut indicating_frames = 0;
    run(&mut sim, 6.0, |sim| {
        if sim.get(id).unwrap().intent().indicating().is_none() {
            return;
        }
        indicating_frames += 1;
        let reacts_to_ghost = sim.sink().leader(follower).is_some_and(|(l, _)| l == id);
        assert!(!reacts_to_ghost, "the follower braked for a ghost");
    });
    assert!(indicating_frames > 0, "never indicated");
}

/// Counts each vehicle's lane-change decisions.
#[derive(Default)]
struct Decisions(HashMap<VehicleId, usize>);

impl common::Collect for Decisions {
    fn collect(&mut self, event: DebugEvent) {
        if let DebugEvent::Reset(Group::Decision(vehicle)) = event {
            *self.0.entry(vehicle).or_default() += 1;
        }
    }
}

#[test]
fn every_vehicle_measures_its_lane_change_incentives_ten_times_a_second() {
    let mut sim = two_lanes_with(Decisions::default());
    let ids: Vec<VehicleId> = (0..7)
        .map(|i| sim.insert(car(), common::driver(), place(i % 2, 50.0 * i as f64, 0.0)))
        .collect();
    for _ in 0..(10.0 / DT) as usize {
        sim.step();
    }
    for id in ids {
        let count = sim.sink().0[&id];
        // With the longitudinal model, every third step: its desire follows
        // them every step, and it checks gaps only once it wants to.
        assert_eq!(count, 100, "{id:?} measured {count} times in 10 s");
    }
}

#[test]
fn a_car_far_behind_in_the_target_lane_doesnt_hold_up_a_change() {
    // A car held 300 m back in lane 0, beyond the reach of its leader search, so
    // it never replies to the ghost; and it is too far back to be affected.
    let mut sim = two_lanes();
    let far = sim.insert(car(), common::driver(), place(0, 50.0, 0.0));
    sim.hold(far);
    // A stopped car ahead in lane 1 makes changing left worth it.
    let blocker = sim.insert(car(), common::driver(), place(1, 420.0, 0.0));
    sim.hold(blocker);
    let id = sim.insert(car(), common::driver(), place(1, 350.0, 10.0));
    let mut changed = false;
    run(&mut sim, 5.0, |sim| {
        changed |= sim.get(id).unwrap().lane() == lane_id(0)
    });
    assert!(changed, "it waited for a reply that could never come");
}

#[test]
fn never_changes_into_a_car_alongside() {
    // Stopped behind a held car, with a held car beside it in lane 0 at offsets
    // within a car length either way: that car is always either its leader or its
    // follower there, so the change is never safe.
    for tenths in -40..=40 {
        let mut sim = two_lanes();
        let blocker = sim.insert(car(), common::driver(), place(1, 108.0, 0.0));
        sim.hold(blocker);
        let id = sim.insert(car(), common::driver(), place(1, 100.0, 0.0));
        let s = 100.0 + tenths as f64 / 10.0;
        let beside = sim.insert(car(), common::driver(), place(0, s, 0.0));
        sim.hold(beside);
        let mut changed = false;
        run(&mut sim, 5.0, |sim| {
            changed |= sim.get(id).unwrap().lane() == lane_id(0)
        });
        assert!(
            !changed,
            "changed lanes with a car alongside, its rear axle {:+.1} m from its own",
            s - 100.0
        );
    }
}
