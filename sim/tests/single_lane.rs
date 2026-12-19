//! One vehicle drives the length of a single lane from rest.

use glam::DVec2;
use traffic_sim::{Lane, Placement, Route, SimNetwork, Simulation};

mod common;
use common::car;
use common::lane_id;

const SPEED_LIMIT: f64 = 14.0;
use common::DT;
/// How much room a vehicle at rest must have before it moves off, in meters,
/// as the simulation has it.
const MOVING_OFF_ROOM: f64 = 1.5;

/// 100 m straight, then `turn` radians of bend at 5 m chords, then 100 m straight.
fn lane(turn: f64) -> Lane {
    let steps = 20;
    let mut p = DVec2::new(100.0, 0.0);
    let mut pts = vec![DVec2::ZERO, p];
    for i in 0..steps {
        p += 5.0 * DVec2::from_angle(turn * (i as f64 + 0.5) / steps as f64);
        pts.push(p);
    }
    pts.push(p + 100.0 * DVec2::from_angle(turn));
    Lane::new(&pts, 3.5, SPEED_LIMIT, common::alone()).unwrap()
}

/// Runs a vehicle from rest at the start of the lane until it is removed.
/// Returns the time taken and the largest |t| seen.
fn drive(lane: Lane) -> (f64, f64) {
    let length = lane.geometry().length();
    let mut network = SimNetwork::new();
    network.add_lane(lane);
    let mut sim = common::sim(network);
    let at = Placement {
        lane: lane_id(0),
        s: 0.0,
        speed: 0.0,
        route: Route::default(),
    };
    let id = sim.insert(car(), common::driver(), at);

    let (mut time, mut max_t, mut last_s) = (0.0, 0.0f64, 0.0);
    while let Some(v) = sim.get(id) {
        let pos = v.lane_pos();
        assert!(
            v.speed() <= SPEED_LIMIT + 1e-9,
            "speed {} over the limit",
            v.speed()
        );
        assert!(pos.s >= last_s, "went backwards at s = {}", pos.s);
        if pos.s < length {
            max_t = max_t.max(pos.t.abs());
        }
        last_s = pos.s;
        sim.step();
        time += DT;
        assert!(time < 120.0, "never reached the end of the lane");
    }
    (time, max_t)
}

#[test]
fn straight_lane_is_driven_end_to_end() {
    let (time, max_t) = drive(lane(0.0));
    // Lower bound: the whole lane at the speed limit.
    assert!(time > lane(0.0).geometry().length() / SPEED_LIMIT);
    assert!(max_t < 1e-9, "drifted {max_t} m off the centerline");
}

#[test]
fn bent_lane_is_tracked_closely() {
    let (_, max_t) = drive(lane(1.0));
    assert!(max_t < 0.1, "drifted {max_t} m off the centerline");
}

/// A car slows ahead of a bend tighter than its limit allows, to the speed
/// that turns it at 3.5 m/s² sideways, and holds that round it, braking no
/// harder than twice comfortably.
#[test]
fn a_car_slows_ahead_of_a_tight_bend_and_takes_it_at_its_speed() {
    // Half a turn over 100 m of bend: a radius of about 32 m, for about
    // 10.6 m/s, under the 14 m/s limit.
    let lane = lane(std::f64::consts::PI);
    let radius = 100.0 / std::f64::consts::PI;
    let bend_speed = (3.5 * radius).sqrt();
    let mut network = SimNetwork::new();
    network.add_lane(lane);
    let mut sim = common::sim(network);
    let at = Placement {
        lane: lane_id(0),
        s: 0.0,
        speed: SPEED_LIMIT,
        route: Route::default(),
    };
    let id = sim.insert(car(), common::driver(), at);
    let spec = car();
    let mut hardest = 0.0f64;
    while let Some(v) = sim.get(id) {
        let front = v.lane_pos().s - spec.rear_axle + spec.length;
        if front > 200.0 {
            break;
        }
        hardest = hardest.min(v.accel());
        // Into the bend, past its first few metres, it is down to its speed.
        if (110.0..190.0).contains(&front) {
            assert!(
                v.speed() < bend_speed + 0.5,
                "{:.2} m/s at {front:.0} m, over the bend's {bend_speed:.2}",
                v.speed()
            );
        }
        sim.step();
    }
    assert!(
        hardest >= -2.0 * spec.comfy_decel - 1e-9,
        "it braked at {hardest:.2} m/s²"
    );
}

#[test]
fn drivers_settle_at_their_share_of_the_limit() {
    for factor in [0.8, 1.2] {
        // Alone on a ring, so nothing gets in the way, big enough that it
        // needn't slow for the bend.
        let mut sim = common::sim(common::ring(1000.0, SPEED_LIMIT));
        let at = Placement {
            lane: lane_id(0),
            s: 0.0,
            speed: 0.0,
            route: Route::default(),
        };
        let id = sim.insert(
            car(),
            traffic_sim::Driver { speed_factor: factor, ..common::driver() },
            at,
        );
        for _ in 0..(40.0 / DT) as usize {
            sim.step();
        }
        // Free-road IDM approaches the desired speed from below.
        let speed = sim.get(id).unwrap().speed();
        assert!(
            (speed - factor * SPEED_LIMIT).abs() < 0.2,
            "factor {factor}: {speed} m/s"
        );
    }
}

#[test]
fn a_capped_car_slows_to_its_cap_and_goes_on_once_released() {
    // A lone car on a long straight lane, so nothing but the cap holds it back.
    let points: Vec<_> = (0..=10).map(|i| DVec2::new(100.0 * i as f64, 0.0)).collect();
    let lane = Lane::new(&points, 3.5, SPEED_LIMIT, common::alone()).unwrap();
    let mut network = SimNetwork::new();
    network.add_lane(lane);
    let mut sim = common::sim(network);
    let id = sim.insert(
        car(),
        common::driver(),
        Placement {
            lane: lane_id(0),
            s: 0.0,
            speed: SPEED_LIMIT,
            route: Route::default(),
        },
    );
    let cap = 20.0 / 3.6;
    sim.cap_speed(id, cap);
    assert_eq!(sim.speed_cap(id), Some(cap));
    assert!(!sim.is_held(id));
    for _ in 0..(10.0 / DT) as usize {
        sim.step();
    }
    let speed = sim.get(id).unwrap().speed();
    assert!(
        (speed - cap).abs() < 0.05,
        "at {speed} m/s, capped at {cap}"
    );
    sim.release(id);
    assert_eq!(sim.speed_cap(id), None);
    for _ in 0..(5.0 / DT) as usize {
        sim.step();
    }
    assert!(
        sim.get(id).unwrap().speed() > cap + 2.0,
        "it should speed up again"
    );
}

#[test]
fn a_queue_comes_to_rest_at_the_minimum_gap() {
    // Two cars arrive at a stopped one. Each keeps its leader in view all the way
    // in, so none creeps closer than the minimum gap, and they come to rest there.
    let lane = Lane::new(
        &[DVec2::ZERO, DVec2::new(1000.0, 0.0)],
        3.5,
        SPEED_LIMIT,
        common::alone(),
    )
    .unwrap();
    let mut network = SimNetwork::new();
    network.add_lane(lane);
    let mut sim = common::sim(network);
    let spec = car();
    let at = |s, speed| Placement { lane: lane_id(0), s, speed, route: Route::default() };
    let stopped = sim.insert(spec, common::driver(), at(500.0, 0.0));
    sim.hold(stopped);
    let a = sim.insert(spec, common::driver(), at(300.0, SPEED_LIMIT));
    let b = sim.insert(spec, common::driver(), at(250.0, SPEED_LIMIT));
    // Bumper to bumper: the cars' rear axles are a car length plus the gap apart.
    let gap = |sim: &Simulation, follower, leader| {
        let s = |id| sim.get(id).unwrap().lane_pos().s;
        s(leader) - s(follower) - spec.length
    };
    for _ in 0..(60.0 / DT) as usize {
        sim.step();
        for (follower, leader) in [(a, stopped), (b, a)] {
            let gap = gap(&sim, follower, leader);
            assert!(gap > spec.min_gap - 0.05, "closed to {gap} m");
        }
    }
    for (follower, leader) in [(a, stopped), (b, a)] {
        assert!(sim.get(follower).unwrap().speed() < 1e-3);
        let gap = gap(&sim, follower, leader);
        // Finishing its stop, braking firmly at walking pace, leaves it a few
        // centimetres further back than IDM alone would.
        assert!(gap < spec.min_gap + 0.2, "stopped {gap} m behind");
    }
}

#[test]
fn a_vehicle_slows_for_a_lower_limit_ahead_before_it_reaches_it() {
    // 500 m at 100 km/h, then 300 m at 50 km/h.
    let (fast, slow) = (100.0 / 3.6, 50.0 / 3.6);
    let lanes = vec![
        Lane::new(
            &[DVec2::ZERO, DVec2::new(500.0, 0.0)],
            3.5,
            fast,
            common::alone(),
        )
        .unwrap(),
        Lane::new(
            &[DVec2::new(500.0, 0.0), DVec2::new(800.0, 0.0)],
            3.5,
            slow,
            common::alone(),
        )
        .unwrap(),
    ];
    let mut network = SimNetwork::new();
    network.add_lanes(lanes.into_iter());
    network.connect(lane_id(0), lane_id(1));
    let mut sim = common::sim(network);
    let spec = car();
    let at = Placement {
        lane: lane_id(0),
        s: 0.0,
        speed: fast,
        route: Route::default(),
    };
    let id = sim.insert(spec, common::driver(), at);
    let mut hardest: f64 = 0.0;
    loop {
        let v = sim.get(id).unwrap();
        let front = v.lane_pos().s + spec.length - spec.rear_axle;
        if v.lane() == lane_id(0) && front < 150.0 {
            // Far from the limit, it hasn't begun to slow.
            assert!(v.speed() > 0.95 * fast, "{} m/s at {front} m", v.speed());
        }
        if v.lane() == lane_id(1) || front >= 500.0 {
            // Down to about the limit as its front reaches the slower lane.
            let limit = common::driver().desired_speed(&spec, slow);
            assert!(v.speed() < limit + 1.0, "{} m/s against {limit}", v.speed());
            break;
        }
        hardest = hardest.min(v.accel());
        sim.step();
    }
    // About comfortably, never harder than twice that.
    assert!(hardest > -2.0 * spec.comfy_decel - 0.5, "{hardest} m/s²");
}

#[test]
fn a_car_at_rest_waits_until_its_leader_has_pulled_away_to_move_off() {
    let lane = Lane::new(
        &[DVec2::ZERO, DVec2::new(1000.0, 0.0)],
        3.5,
        SPEED_LIMIT,
        common::alone(),
    )
    .unwrap();
    let mut sim = common::sim(common::network_of(vec![lane]));
    let spec = car();
    let at = |s, speed| Placement { lane: lane_id(0), s, speed, route: Route::default() };
    let leader = sim.insert(spec, common::driver(), at(500.0, 0.0));
    sim.hold(leader);
    // At rest its minimum gap behind.
    let id = sim.insert(
        spec,
        common::driver(),
        at(500.0 - spec.length - spec.min_gap, 0.0),
    );
    let s = |sim: &Simulation, id| sim.get(id).unwrap().lane_pos().s;
    let rested = s(&sim, id);
    // The leader edges forward less than the room it takes to move off: it
    // stays put.
    sim.release(leader);
    while s(&sim, leader) < 500.8 {
        sim.step();
    }
    sim.hold(leader);
    for _ in 0..(10.0 / DT) as usize {
        sim.step();
        assert_eq!(
            s(&sim, id),
            rested,
            "it crept after a leader edging forward"
        );
    }
    let edged = s(&sim, leader) - 500.0;
    assert!(edged < MOVING_OFF_ROOM, "the leader edged {edged} m");
    // Pulling away, it goes once there is room enough, and not before.
    sim.release(leader);
    while sim.get(id).unwrap().speed() == 0.0 {
        sim.step();
        assert!(sim.time() < 30.0, "it never moved off");
    }
    let pulled = s(&sim, leader) - 500.0;
    let room = MOVING_OFF_ROOM;
    assert!(
        (room..room + 0.5).contains(&pulled),
        "it moved off with its leader {pulled} m on"
    );
}

#[test]
fn a_queue_at_rest_moves_off_as_a_wave_at_about_15_kmh() {
    let lane = Lane::new(
        &[DVec2::ZERO, DVec2::new(1000.0, 0.0)],
        3.5,
        SPEED_LIMIT,
        common::alone(),
    )
    .unwrap();
    let mut sim = common::sim(common::network_of(vec![lane]));
    let spec = car();
    let at = |s, speed| Placement { lane: lane_id(0), s, speed, route: Route::default() };
    // Ten cars at rest, each its minimum gap behind the one before.
    let spacing = spec.length + spec.min_gap;
    let ids: Vec<_> = (0..10)
        .map(|i| sim.insert(spec, common::driver(), at(500.0 - spacing * i as f64, 0.0)))
        .collect();
    let mut moved: Vec<Option<f64>> = vec![None; ids.len()];
    while moved.iter().any(Option::is_none) {
        sim.step();
        for (moved, &id) in moved.iter_mut().zip(&ids) {
            if moved.is_none() && sim.get(id).unwrap().speed() > 0.0 {
                *moved = Some(sim.time());
            }
        }
        assert!(sim.time() < 60.0, "the queue never all moved off");
    }
    // Back from the second, so the head's free start doesn't count.
    let (first, last) = (moved[1].unwrap(), moved[9].unwrap());
    let wave = 8.0 * spacing / (last - first) * 3.6;
    // Treiber and Kesting: start waves run back at about 15 km/h.
    assert!(
        (12.0..20.0).contains(&wave),
        "the wave ran back at {wave:.1} km/h"
    );
}
