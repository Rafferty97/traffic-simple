//! Lane changes through a junction whose lanes the network made neighbors,
//! commanded directly with `change_lane`: until the change is done the vehicle
//! belongs to both lanes, and the junction holds it to the conflicts of both.

use glam::DVec2;
use traffic_sim::{
    JunctionId, Lane, LaneChangeError, Placement, Route, Side, SimNetwork, Simulation, VehicleId,
};

mod common;
use common::{DT, car, lane_id, overlap};

const WIDTH: f64 = 3.5;
const SPEED_LIMIT: f64 = 14.0;

/// Two lanes east side by side, lane 0 on the left of lane 1, 100 m long, on
/// through a junction as lanes 2 and 3, 30 m long and neighbors too, and out as
/// lanes 4 and 5. Lane 6 crosses both northward 15 m into the junction, 40 m
/// from its start: lane 3, on the right, first.
fn crossed() -> (SimNetwork, JunctionId) {
    let lane = |from: DVec2, to: DVec2| {
        Lane::new(&[from, to], WIDTH, SPEED_LIMIT, common::alone()).unwrap()
    };
    let p = DVec2::new;
    let mut network = common::network_of(vec![
        lane(p(0.0, 0.0), p(100.0, 0.0)),
        lane(p(0.0, -WIDTH), p(100.0, -WIDTH)),
        lane(p(100.0, 0.0), p(130.0, 0.0)),
        lane(p(100.0, -WIDTH), p(130.0, -WIDTH)),
        lane(p(130.0, 0.0), p(230.0, 0.0)),
        lane(p(130.0, -WIDTH), p(230.0, -WIDTH)),
        lane(p(115.0, -40.0), p(115.0, 40.0)),
    ]);
    for (left, right) in [(0, 1), (2, 3), (4, 5)] {
        network.set_adjacent(lane_id(left), lane_id(right), true, true);
    }
    for (from, to) in [(0, 2), (2, 4), (1, 3), (3, 5)] {
        network.connect(lane_id(from), lane_id(to));
    }
    let junction = network.add_junction(&[lane_id(2), lane_id(3), lane_id(6)]);
    (network, junction)
}

fn insert(sim: &mut Simulation, lane: u32, s: f64, speed: f64) -> VehicleId {
    let at = Placement { lane: lane_id(lane), s, speed, route: Route::default() };
    sim.insert(car(), common::driver(), at)
}

/// A car held on lane 6, its front between the two lanes it crosses: across
/// lane 3, short of lane 2, as one giving way to a car on lane 2 waits.
fn held_across_the_right_lane(sim: &mut Simulation) -> VehicleId {
    let spec = car();
    // Its front 0.9 m past lane 3's centerline, so 0.85 m short of lane 2's
    // edge.
    let front = 40.0 - WIDTH + 0.9;
    let id = insert(sim, 6, front + spec.rear_axle - spec.length, 0.0);
    sim.hold(id);
    id
}

/// Steps `sim` until its junctions have next brought their queues up to date.
fn queue_up(sim: &mut Simulation) {
    for _ in 0..sim.config().macro_step {
        sim.step();
    }
}

/// Runs `sim` for `seconds`, panicking if any two vehicles' bodies overlap.
fn run_apart(sim: &mut Simulation, seconds: f64) {
    for _ in 0..(seconds / DT) as usize {
        sim.step();
        let bodies: Vec<_> = sim.vehicles().map(|(id, v)| (id, v.corners())).collect();
        for (i, &(a, body_a)) in bodies.iter().enumerate() {
            for &(b, body_b) in &bodies[i + 1..] {
                assert!(
                    !overlap(body_a, body_b),
                    "{a:?} and {b:?} collide at {:.2} s",
                    sim.time()
                );
            }
        }
    }
}

#[test]
fn a_car_in_a_junction_changes_into_the_lane_beside_it_and_keeps_its_place() {
    let (network, junction) = crossed();
    let mut sim = common::sim(network);
    // Its front past where lane 6 starts to cross its lane.
    let id = insert(&mut sim, 2, 11.0, 8.0);
    sim.step();
    assert_eq!(sim.queue(junction), [id]);
    sim.change_lane(id, Side::Right).unwrap();
    let v = sim.get(id).unwrap();
    assert_eq!(v.lane(), lane_id(3));
    assert_eq!(v.old_side(), Some(Side::Left));
    assert_eq!(sim.queue(junction), [id], "it is in lane 6's way still");
    sim.step();
    assert_eq!(sim.queue(junction), [id]);
    run_apart(&mut sim, 6.0);
    let v = sim.get(id).unwrap();
    assert_eq!(v.lane(), lane_id(5));
    assert_eq!(v.old_side(), None);
}

#[test]
fn a_change_onto_a_lane_whose_crossing_it_could_not_give_way_at_is_refused() {
    let (network, junction) = crossed();
    let mut sim = common::sim(network);
    // Across the right lane, short of the left.
    let across = held_across_the_right_lane(&mut sim);
    sim.step();
    assert_eq!(sim.queue(junction), [across]);
    // On the left lane, its front level with the car across the right one.
    let spec = car();
    let id = insert(&mut sim, 2, 13.5 + spec.rear_axle - spec.length, 0.0);
    sim.hold(id);
    queue_up(&mut sim);
    let order = [id, across];
    assert_eq!(
        sim.queue(junction),
        order,
        "it is in the left lane's crossing, the other not"
    );
    // On the right lane, both would be in its crossing, and neither could
    // give way: no order has each before the other.
    assert_eq!(
        sim.change_lane(id, Side::Right),
        Err(LaneChangeError::Junction)
    );
    assert_eq!(sim.get(id).unwrap().lane(), lane_id(2), "nothing changed");
    assert_eq!(sim.queue(junction), order);
}

#[test]
fn a_change_in_front_of_a_car_queued_first_is_made_way_for() {
    let (network, junction) = crossed();
    let mut sim = common::sim(network);
    // Too fast to stop, it is queued well before the junction.
    let behind = insert(&mut sim, 1, 70.0, SPEED_LIMIT);
    sim.step();
    assert_eq!(sim.queue(junction), [behind]);
    // Ahead of it in the lane beside, and behind it in the queue, which is
    // nothing to either, their ways being apart.
    let id = insert(&mut sim, 2, 9.0, 10.0);
    queue_up(&mut sim);
    assert_eq!(sim.queue(junction), [behind, id]);
    // Until it changes lanes in front of it, to be followed by it.
    sim.change_lane(id, Side::Right).unwrap();
    assert_eq!(sim.queue(junction), [id, behind]);
    run_apart(&mut sim, 10.0);
}

#[test]
fn a_car_partway_through_a_change_holds_the_conflicts_of_both_lanes() {
    let (network, junction) = crossed();
    let mut sim = common::sim(network);
    // Out of the right lane, and stopped with its front where lane 6 crosses,
    // partly on each lane.
    let id = insert(&mut sim, 1, 97.0, 5.0);
    sim.step();
    sim.change_lane(id, Side::Left).unwrap();
    while sim.get(id).is_none_or(|v| v.lane() != lane_id(2) || v.front_s() < 9.0) {
        sim.step();
    }
    sim.hold(id);
    run_apart(&mut sim, 3.0);
    let v = sim.get(id).unwrap();
    assert!(v.lane_change().is_some() && v.speed() == 0.0);
    let front = v.front_s();
    assert!((13.25..16.75).contains(&front), "stopped at {front}");
    // A car on lane 6 comes to the right lane first: it stops short of that
    // one, not only of the left.
    let other = insert(&mut sim, 6, 15.0, 6.0);
    run_apart(&mut sim, 10.0);
    assert_eq!(sim.queue(junction)[0], id);
    let front = sim.get(other).unwrap().front_s();
    assert!(front < 40.0 - 1.5 * WIDTH, "at {front}");
}

#[test]
fn a_car_across_one_lane_leaves_the_lane_beside_it_free() {
    let (network, _) = crossed();
    let mut sim = common::sim(network);
    // Across the right lane, its front its minimum gap short of the left.
    let spec = car();
    let front = 40.0 - 0.5 * WIDTH - spec.min_gap - 0.1;
    let across = insert(&mut sim, 6, front + spec.rear_axle - spec.length, 0.0);
    sim.hold(across);
    sim.step();
    // Short of the left lane, and nobody is changing lanes: it goes by.
    let id = insert(&mut sim, 0, 60.0, 8.0);
    run_apart(&mut sim, 12.0);
    assert!(sim.get(id).is_none_or(|v| v.lane() == lane_id(4)));
    assert!(sim.is_held(across));
}

#[test]
fn a_change_that_runs_into_a_junction_stops_short_of_a_car_across_its_new_lane() {
    let (network, junction) = crossed();
    let mut sim = common::sim(network);
    let across = held_across_the_right_lane(&mut sim);
    sim.step();
    // Slow enough to stop short of the held car, and near enough that the
    // change runs on into the junction.
    let id = insert(&mut sim, 0, 80.0, 5.0);
    sim.step();
    sim.change_lane(id, Side::Right).unwrap();
    // It stops short of the held car, in its new lane, below it in the queue.
    run_apart(&mut sim, 12.0);
    let v = sim.get(id).unwrap();
    assert_eq!(v.lane(), lane_id(3));
    assert!(v.speed() < 0.1, "at {} m/s", v.speed());
    let place = |v: VehicleId| sim.queue(junction).iter().position(|&q| q == v);
    if let Some(mine) = place(id) {
        assert!(place(across).is_some_and(|theirs| theirs < mine));
    }
    // And goes on once it is out of the way.
    sim.release(across);
    run_apart(&mut sim, 15.0);
    assert!(sim.get(id).is_none_or(|v| v.lane() == lane_id(5)));
}

#[test]
fn no_change_runs_into_a_junction_past_a_barrier() {
    use traffic_sim::{Barrier, BarrierKind};
    let (mut network, _) = crossed();
    network.add_barrier(lane_id(1), Barrier::new(99.0, BarrierKind::GiveWay));
    let mut sim = common::sim(network);
    // A change from here is 56 m long: into the junction, past the line on
    // the lane beside, which it would never have decided about.
    let id = insert(&mut sim, 0, 80.0, SPEED_LIMIT);
    sim.step();
    assert_eq!(
        sim.change_lane(id, Side::Right),
        Err(LaneChangeError::Junction)
    );
    // One that is over before the junction is as ever.
    let id = insert(&mut sim, 0, 10.0, SPEED_LIMIT);
    sim.step();
    sim.change_lane(id, Side::Right).unwrap();
}

/// Runs a car changing from the right lane to the left, coming up fast behind a
/// slow one on `lane`, until it is queued, panicking if it is before that one.
fn queued_after_its_leader(lane: u32) {
    let (network, junction) = crossed();
    let mut sim = common::sim(network);
    let leader = insert(&mut sim, lane, 98.0, 4.0);
    let id = insert(&mut sim, 1, 80.0, 12.0);
    sim.change_lane(id, Side::Left).unwrap();
    for _ in 0..(20.0 / DT) as usize {
        run_apart(&mut sim, 1.5 * DT);
        let place = |v: VehicleId| sim.queue(junction).iter().position(|&q| q == v);
        if let Some(mine) = place(id) {
            assert!(sim.get(id).unwrap().lane_change().is_some());
            assert!(
                place(leader).is_some_and(|theirs| theirs < mine),
                "queued before its leader at {:.2} s",
                sim.time()
            );
            return;
        }
    }
    panic!("never queued");
}

#[test]
fn a_car_changing_lanes_is_queued_after_its_leader_on_its_new_lane() {
    queued_after_its_leader(0);
}

#[test]
fn a_car_changing_lanes_is_queued_after_its_leader_on_its_old_lane() {
    queued_after_its_leader(1);
}
