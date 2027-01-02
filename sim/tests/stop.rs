//! Stop lines: a vehicle always comes to rest at its line, then goes once there
//! is a gap in the traffic with priority, as at a give-way line.

use glam::DVec2;
use traffic_sim::{
    Barrier, BarrierKind, Conflicts, Lane, Placement, Route, SimNetwork, Simulation, VehicleId,
};

mod common;
use common::car;
use common::lane_id;

const LIMIT: f64 = 14.0;

fn p(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

/// A crossroads: lane 0 comes from the west and lane 1 from the south, each to
/// the junction 10 m from the origin; connectors 2 and 3 cross it to lanes 4
/// and 5. Connector 3, from the south, starts with a stop line giving way to
/// connector 2.
fn stop() -> SimNetwork {
    stop_from(10.0)
}

/// [`stop`], its roads meeting the junction `near` m from the origin rather
/// than 10.
fn stop_from(near: f64) -> SimNetwork {
    let mut net = crossing(near);
    let yields = Some(net.add_yields(&[lane_id(2)]));
    net.add_barrier(
        lane_id(3),
        Barrier { yields, ..Barrier::new(0.0, BarrierKind::Stop) },
    );
    net
}

/// [`stop_from`] with no lines.
fn crossing(near: f64) -> SimNetwork {
    let lane = |points: &[DVec2]| Lane::new(points, 3.5, LIMIT, common::alone()).unwrap();
    let lanes = vec![
        lane(&[p(-90.0 - near, 0.0), p(-near, 0.0)]),
        lane(&[p(0.0, -90.0 - near), p(0.0, -near)]),
        lane(&[p(-near, 0.0), p(near, 0.0)]),
        lane(&[p(0.0, -near), p(0.0, near)]),
        lane(&[p(near, 0.0), p(near + 90.0, 0.0)]),
        lane(&[p(0.0, near), p(0.0, near + 90.0)]),
    ];
    let mut net = SimNetwork::new();
    net.add_lanes(lanes.into_iter());
    for (from, to) in [(0, 2), (1, 3), (2, 4), (3, 5)] {
        net.connect(lane_id(from), lane_id(to));
    }
    net.add_junction(&[lane_id(2), lane_id(3)]);
    net
}

fn at(lane: u32, s: f64, speed: f64) -> Placement {
    Placement { lane: lane_id(lane), s, speed, route: Route::random(0) }
}

/// At rest, from the south, where a car stops for its line.
fn at_line() -> Placement {
    let spec = car();
    at(
        1,
        90.0 - (spec.length - spec.rear_axle) - common::driver().line_gap,
        0.0,
    )
}

/// How far north the front of the car from the south is: past its line at
/// `y > -10`.
fn front_y(sim: &Simulation, id: VehicleId) -> f64 {
    let v = sim.get(id).unwrap();
    let spec = v.spec();
    (v.pos() + (spec.length - spec.rear_axle) * DVec2::from_angle(v.heading())).y
}

#[test]
fn a_car_comes_to_rest_at_a_clear_stop_line_then_goes() {
    let mut sim = common::sim(stop());
    let car_id = sim.insert(car(), common::driver(), at(1, 20.0, LIMIT));
    let mut came_to_rest = false;
    let mut crossed = None;
    while sim.time() < 30.0 {
        sim.step();
        let Some(v) = sim.get(car_id) else { break };
        if front_y(&sim, car_id) <= -10.0 {
            came_to_rest |= v.speed() == 0.0;
        } else if crossed.is_none() {
            crossed = Some(sim.time());
            assert!(came_to_rest, "it crossed without coming to rest");
        }
    }
    assert!(crossed.is_some(), "it never went");
}

#[test]
fn a_car_at_a_stop_line_waits_for_traffic_with_priority_then_goes() {
    let mut sim = common::sim(stop());
    let yielding = sim.insert(car(), common::driver(), at_line());
    // About 5 s away: too close to go ahead of.
    let priority = sim.insert(car(), common::driver(), at(0, 30.0, LIMIT));
    let mut waited = true;
    let mut slowest = f64::INFINITY;
    while sim.time() < 30.0 {
        sim.step();
        if let Some(v) = sim.get(priority) {
            slowest = slowest.min(v.speed());
        }
        // It may go behind the car with priority, but not reach their crossing
        // before that car's rear has cleared it.
        let across = sim.get(priority).is_none_or(|v| v.pos().x - v.spec().rear_axle > 1.75);
        if !across && sim.get(yielding).is_some() && front_y(&sim, yielding) > -1.75 {
            waited = false;
        }
    }
    assert!(waited, "it went ahead of the car with priority");
    assert!(
        slowest > LIMIT - 0.5,
        "the car with priority slowed to {slowest:.2} m/s"
    );
    let gone = sim.get(yielding).is_none_or(|_| front_y(&sim, yielding) > 10.0);
    assert!(gone, "it never went once the way was clear");
}

#[test]
fn a_car_at_rest_at_a_stop_line_goes_through_a_wide_gap() {
    let mut sim = common::sim(stop());
    let yielding = sim.insert(car(), common::driver(), at_line());
    // Far off: about 90 m from their crossing at 10 m/s, 9 s.
    let _far = sim.insert(car(), common::driver(), at(0, 5.0, 10.0));
    while sim.time() < 4.0 {
        sim.step();
    }
    assert!(
        front_y(&sim, yielding) > -5.0,
        "it waited for a car far off"
    );
}

#[test]
fn a_car_at_a_line_waits_for_nobody_on_a_lane_it_doesnt_give_way_to() {
    // Its line gives way to nobody. A car crawls toward their crossing, from
    // well back and with no line before it, which the junction keeps it clear
    // of if they ever meet.
    let mut net = crossing(10.0);
    net.add_barrier(lane_id(3), Barrier::new(0.0, BarrierKind::GiveWay));
    let mut sim = common::sim(net);
    let id = sim.insert(car(), common::driver(), at_line());
    let crawling = sim.insert(car(), common::driver(), at(0, 50.0, 1.0));
    sim.cap_speed(crawling, 1.0);
    while sim.time() < 10.0 {
        sim.step();
    }
    assert!(
        sim.get(crawling).unwrap().speed() > 0.5,
        "it should crawl on"
    );
    let gone = sim.get(id).is_none_or(|_| front_y(&sim, id) > 10.0);
    assert!(gone, "it waited for the other car");
}

#[test]
fn a_car_arriving_at_a_stop_line_records_when_it_came_to_rest() {
    let mut sim = common::sim(stop());
    let car_id = sim.insert(car(), common::driver(), at(1, 60.0, LIMIT));
    // A car with priority keeps it waiting after it comes to rest.
    let _priority = sim.insert(car(), common::driver(), at(0, 0.0, 6.0));
    let mut recorded = false;
    while sim.time() < 12.0 && !recorded {
        // Judged from where it was before the step: it may move off in the same
        // step, if its line is a little further on than it stopped.
        let speed = sim.get(car_id).unwrap().speed();
        sim.step();
        let v = sim.get(car_id).unwrap();
        if let Some(step) = v.stopped_at() {
            assert_eq!(speed, 0.0, "it came to rest when recorded at step {step}");
            recorded = true;
        }
    }
    assert!(recorded, "it never recorded coming to rest");
}

/// A driver kept waiting grows impatient, and in time cuts in front of a car
/// with priority that has stopped short of the junction.
#[test]
fn a_car_kept_waiting_in_time_goes_ahead_of_a_stopped_car_with_priority() {
    let mut sim = common::sim(stop());
    let yielding = sim.insert(car(), common::driver(), at_line());
    // At rest 5 m short of the junction, held there.
    let spec = car();
    let priority = sim.insert(
        spec,
        common::driver(),
        at(0, 85.0 - (spec.length - spec.rear_axle), 0.0),
    );
    sim.hold(priority);
    while sim.time() < 3.0 {
        sim.step();
    }
    assert!(front_y(&sim, yielding) < -10.0, "it went at once");
    while sim.time() < 40.0 {
        sim.step();
    }
    assert!(
        sim.get(yielding).is_none_or(|_| front_y(&sim, yielding) > 10.0),
        "it never went"
    );
}

/// A car that commits at its line but is stopped before it crosses gives its
/// commitment back, and its place in the junction's queue with it: kept, it
/// could be above a car its line makes it give way to.
#[test]
fn a_car_released_from_its_stop_line_leaves_the_junction_s_queue_until_it_goes() {
    // The crossing starts just past the line, so the car is queued as soon as
    // it commits.
    let mut sim = common::sim(stop_from(3.0));
    let junction = sim.network().junctions().next().expect("a junction").0;
    let id = sim.insert(car(), common::driver(), at_line());
    let queued = |sim: &Simulation| sim.queue(junction).contains(&id);
    while !queued(&sim) {
        assert!(sim.time() < 10.0, "the car never queued");
        sim.step();
    }
    sim.hold(id);
    let then = sim.time() + 2.0;
    while sim.time() < then {
        sim.step();
    }
    assert!(front_y(&sim, id) < -3.0, "it was stopped past its line");
    assert_eq!(sim.get(id).unwrap().committed(), 0, "it wasn't released");
    assert!(!queued(&sim), "released, it kept its place");
    // Free to go, it commits and queues again, and crosses.
    sim.release(id);
    let (then, mut again) = (sim.time() + 15.0, false);
    while sim.time() < then {
        sim.step();
        again |= queued(&sim);
    }
    assert!(again, "it never queued again");
    assert!(
        sim.get(id).is_none_or(|_| front_y(&sim, id) > 3.0),
        "it never went"
    );
}

/// Whether a car's line holds its body clear of a crossing is one question, and
/// whether it has committed to cross another: one yet to commit isn't coming,
/// however its line slants, so a car that needn't give way to it goes.
#[test]
fn a_car_with_priority_waits_for_nobody_yet_to_commit_however_their_line_slants() {
    let mut net = crossing(10.0);
    // The car from the west gives way to the one from the south. Its line is
    // before the crossing along its centerline but past its start at an edge.
    let yields = Some(net.add_yields(&[lane_id(3)]));
    net.add_barrier(
        lane_id(2),
        Barrier {
            yields,
            slope: 3.0,
            ..Barrier::new(6.0, BarrierKind::GiveWay)
        },
    );
    net.add_barrier(lane_id(3), Barrier::new(0.0, BarrierKind::GiveWay));
    let conflicts = Conflicts::new(&net);
    assert!(!conflicts.held_short(&net, lane_id(2), 6.0, 3.0));
    let mut sim = common::sim(net);
    // The one from the west can still stop, so isn't queued.
    let first = sim.insert(car(), common::driver(), at_line());
    let yielding = sim.insert(car(), common::driver(), at(0, 50.0, 0.5 * LIMIT));
    sim.step();
    assert_eq!(sim.get(yielding).unwrap().committed(), 0);
    assert_eq!(
        sim.get(first).unwrap().committed(),
        1,
        "it waits for a car yet to commit"
    );
}

/// A car put down across a line has crossed it, so it drives on, and its count
/// is right for the next line on the lane, where it stops.
#[test]
fn a_car_inserted_across_a_line_has_crossed_it_and_stops_at_the_next() {
    for speed in [0.0, LIMIT] {
        let mut net = crossing(10.0);
        net.add_barrier(lane_id(1), Barrier::new(20.0, BarrierKind::GiveWay));
        net.add_barrier(lane_id(1), Barrier::new(80.0, BarrierKind::Stop));
        let mut sim = common::sim(net);
        let id = sim.insert(car(), common::driver(), at(1, 18.5, speed));
        assert_eq!(sim.get(id).unwrap().committed(), 1, "at {speed} m/s");
        // Until it stops short of the second line, or is past it.
        let stopped = (0..30 * 30).any(|_| {
            sim.step();
            let v = sim.get(id).unwrap();
            let front = v.lane_pos().s - v.spec().rear_axle + v.spec().length;
            assert!(
                v.lane() == lane_id(1) && front < 80.0,
                "it ran the line from {speed} m/s"
            );
            v.speed() == 0.0 && front > 70.0
        });
        assert!(stopped, "it never reached the line from {speed} m/s");
    }
}
