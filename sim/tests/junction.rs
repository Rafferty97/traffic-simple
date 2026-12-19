//! Junctions: where their lanes conflict, and how their queues keep vehicles on
//! conflicting lanes apart.

use glam::DVec2;
use traffic_sim::{
    ConflictKind, JunctionId, Lane, Placement, Route, Side, SimNetwork, Simulation, VehicleId,
};

mod common;
use common::{car, overlap, queued};
use common::{lane_id, lane_index};

use common::{DT, SAFE_BRAKING};
const WIDTH: f64 = 3.5;

fn lane(points: &[DVec2]) -> Lane {
    Lane::new(points, WIDTH, 14.0, common::alone()).unwrap()
}

fn p(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

/// Two roads crossing at right angles at the origin. Lane 0 approaches from the
/// west and lane 1 from the south; lanes 2 and 3 cross the junction, 20 m long
/// each, centred on the origin; lanes 4 and 5 leave it. Lanes 2 and 3 are the
/// junction.
fn crossroads() -> (SimNetwork, JunctionId) {
    let mut net = SimNetwork::new();
    net.add_lanes(
        vec![
            lane(&[p(-100.0, 0.0), p(-10.0, 0.0)]),
            lane(&[p(0.0, -100.0), p(0.0, -10.0)]),
            lane(&[p(-10.0, 0.0), p(10.0, 0.0)]),
            lane(&[p(0.0, -10.0), p(0.0, 10.0)]),
            lane(&[p(10.0, 0.0), p(100.0, 0.0)]),
            lane(&[p(0.0, 10.0), p(0.0, 100.0)]),
        ]
        .into_iter(),
    );
    for (from, to) in [(0, 2), (1, 3), (2, 4), (3, 5)] {
        net.connect(lane_id(from), lane_id(to));
    }
    let junction = net.add_junction(&[lane_id(2), lane_id(3)]);
    (net, junction)
}

/// Two neighbouring lanes, 0 on the left and 1 on the right, each into its own
/// 30 m connector, 2 and 3, which meet at the origin and both lead into lane 4.
/// The connectors are the junction.
fn merge() -> (SimNetwork, JunctionId) {
    let mut net = SimNetwork::new();
    net.add_lanes(
        vec![
            lane(&[p(-130.0, 0.0), p(-30.0, 0.0)]),
            lane(&[p(-130.0, -WIDTH), p(-30.0, -WIDTH)]),
            lane(&[p(-30.0, 0.0), p(0.0, 0.0)]),
            lane(&[p(-30.0, -WIDTH), p(0.0, 0.0)]),
            lane(&[p(0.0, 0.0), p(300.0, 0.0)]),
        ]
        .into_iter(),
    );
    for (from, to) in [(0, 2), (1, 3), (2, 4), (3, 4)] {
        net.connect(lane_id(from), lane_id(to));
    }
    net.set_adjacent(lane_id(0), lane_id(1), true, true);
    let junction = net.add_junction(&[lane_id(2), lane_id(3)]);
    (net, junction)
}

fn at(lane: u32, s: f64, speed: f64) -> Placement {
    Placement { lane: lane_id(lane), s, speed, route: Route::default() }
}

/// Steps until every vehicle has left, checking after each step that no two
/// bodies overlap. Panics if they take longer than `limit` seconds.
fn run_clear(sim: &mut Simulation, limit: f64) {
    let mut time = 0.0;
    while sim.vehicles().next().is_some() {
        sim.step();
        time += DT;
        assert!(
            time < limit,
            "vehicles still in the network after {limit} s"
        );
        let bodies: Vec<(VehicleId, [DVec2; 4])> =
            sim.vehicles().map(|(id, v)| (id, v.corners())).collect();
        for (i, &(a, body_a)) in bodies.iter().enumerate() {
            for &(b, body_b) in &bodies[i + 1..] {
                assert!(
                    !overlap(body_a, body_b),
                    "{a:?} and {b:?} overlap at {time:.2} s"
                );
            }
        }
    }
}

#[test]
fn crossing_lanes_conflict_where_their_outlines_overlap() {
    let (net, junction) = crossroads();
    let sim = common::sim(net);
    let conflict = sim.conflict_between(lane_id(2), lane_id(3)).unwrap();
    assert_eq!(conflict.kind, ConflictKind::Cross);
    // Each lane is 3.5 m wide and crosses the other 10 m along it.
    for range in [&conflict.mine, &conflict.theirs] {
        assert!((range.start - 8.25).abs() < 1e-9, "{range:?}");
        assert!((range.end - 11.75).abs() < 1e-9, "{range:?}");
    }
    let net = sim.network();
    assert_eq!(net.lane(lane_id(2)).junction(), Some(junction));
    assert_eq!(net.lane(lane_id(0)).junction(), None);
    // Not in the junction, so not looked at.
    assert!(sim.conflict_between(lane_id(4), lane_id(5)).is_none());
}

#[test]
fn lanes_into_the_same_lane_merge() {
    let (net, _) = merge();
    let sim = common::sim(net);
    let conflict = sim.conflict_between(lane_id(3), lane_id(2)).unwrap();
    assert_eq!(conflict.kind, ConflictKind::Merge);
    assert!(conflict.mine.end > 29.9 && conflict.theirs.end > 29.9);
}

#[test]
fn neighbours_branches_of_a_fork_and_successive_lanes_dont_conflict() {
    // Lane 0 forks into 1 and 2, which overlap where they part; lane 3 is
    // beside lane 0 and touches it along an edge; lane 4 follows lane 1.
    // The branches set off straight, so they square off where lane 3 ends.
    let mut net = SimNetwork::new();
    net.add_lanes(
        vec![
            lane(&[p(0.0, 0.0), p(20.0, 0.0)]),
            lane(&[p(20.0, 0.0), p(25.0, 0.0), p(45.0, 4.0)]),
            lane(&[p(20.0, 0.0), p(25.0, 0.0), p(45.0, -4.0)]),
            lane(&[p(0.0, -WIDTH), p(20.0, -WIDTH)]),
            lane(&[p(45.0, 4.0), p(65.0, 4.0)]),
        ]
        .into_iter(),
    );
    net.connect(lane_id(0), lane_id(1));
    net.connect(lane_id(0), lane_id(2));
    net.connect(lane_id(1), lane_id(4));
    net.set_adjacent(lane_id(0), lane_id(3), true, true);
    net.add_junction(&[0, 1, 2, 3, 4].map(lane_id));
    let sim = common::sim(net);
    for a in 0..5 {
        for b in 0..5 {
            assert!(
                sim.conflict_between(lane_id(a), lane_id(b)).is_none(),
                "{a} and {b}"
            );
        }
    }
}

/// Points round an arc about `centre` of `radius`, from `from` radians to
/// `to`, every 10° at most.
fn arc(centre: DVec2, radius: f64, from: f64, to: f64) -> Vec<DVec2> {
    let n = ((to - from).abs() / 10f64.to_radians()).ceil() as usize;
    (0..=n)
        .map(|i| centre + radius * DVec2::from_angle(from + (to - from) * i as f64 / n as f64))
        .collect()
}

#[test]
fn a_run_of_lanes_turning_back_across_a_branch_of_its_fork_crosses_it() {
    // Lane 0 comes north to the origin and forks: lane 1 straight on, and a
    // run of two lanes, as a hook turn's legs: lane 2 sliding away to the
    // left, clear of lane 1 by its end, and lane 3 on north from there, then
    // turning right across lane 1 and running on east.
    let mut second = vec![p(-5.5, 20.0)];
    second.extend(arc(
        p(-0.5, 26.0),
        5.0,
        std::f64::consts::PI,
        std::f64::consts::FRAC_PI_2,
    ));
    second.push(p(20.0, 31.0));
    let mut net = SimNetwork::new();
    net.add_lanes(
        vec![
            lane(&[p(0.0, -50.0), p(0.0, 0.0)]),
            lane(&[p(0.0, 0.0), p(0.0, 50.0)]),
            lane(&[p(0.0, 0.0), p(-5.5, 20.0)]),
            lane(&second),
        ]
        .into_iter(),
    );
    for (from, to) in [(0, 1), (0, 2), (2, 3)] {
        net.connect(lane_id(from), lane_id(to));
    }
    net.add_junction(&[1, 2, 3].map(lane_id));
    let (straight, first, second) = (lane_id(1), lane_id(2), lane_id(3));
    let sim = common::sim(net);
    // The first leg only draws away from the way straight on, as a fork's
    // branch: car following keeps them apart.
    assert!(sim.conflict_between(first, straight).is_none());
    // The second turns back across it.
    let crossing = sim.conflict_between(second, straight).expect("they cross");
    assert_eq!(crossing.kind, ConflictKind::Cross);
    // And the run's own lanes, one after the other, only touch.
    assert!(sim.conflict_between(first, second).is_none());
}

#[test]
#[should_panic(expected = "at most one junction")]
fn a_lane_belongs_to_at_most_one_junction() {
    let (mut net, _) = crossroads();
    net.add_junction(&[lane_id(2)]);
}

#[test]
fn the_second_to_commit_waits_for_the_first_to_clear_the_crossing() {
    let (net, junction) = crossroads();
    let mut sim = common::sim(net);
    // Level with each other, 30 m out, at the same speed.
    let a = sim.insert(car(), common::driver(), at(0, 60.0, 10.0));
    let b = sim.insert(car(), common::driver(), at(1, 60.0, 10.0));
    // The overlap is 8.25 m to 11.75 m along each lane through the junction.
    let spec = car();
    let (front, rear) = (spec.length - spec.rear_axle, spec.rear_axle);
    let mut both = false;
    let mut b_slowest = f64::INFINITY;
    for _ in 0..(20.0 / DT) as usize {
        sim.step();
        if queued(&sim, junction) == [a, b] {
            both = true;
        }
        if let (Some(va), Some(vb)) = (sim.get(a), sim.get(b)) {
            b_slowest = b_slowest.min(vb.speed());
            let a_in = va.lane() == lane_id(0)
                || (va.lane() == lane_id(2) && va.lane_pos().s - rear < 11.75);
            let b_in = vb.lane() == lane_id(3) && vb.lane_pos().s + front > 8.25;
            assert!(
                !(a_in && b_in),
                "the second enters before the first has cleared"
            );
        }
    }
    assert!(both, "both commit, the one on the lower lane first");
    assert!(b_slowest < 5.0, "the second slows to let the first through");
    assert!(
        sim.get(a).is_none() && sim.get(b).is_none(),
        "both get through"
    );
    assert!(queued(&sim, junction).is_empty(), "and leave the queue");
}

#[test]
fn streams_from_both_sides_of_a_crossing_get_through_without_touching() {
    let (net, _) = crossroads();
    let mut sim = common::sim(net);
    for i in 0..4 {
        sim.insert(car(), common::driver(), at(0, 70.0 - 12.0 * i as f64, 8.0));
        sim.insert(car(), common::driver(), at(1, 75.0 - 12.0 * i as f64, 8.0));
    }
    run_clear(&mut sim, 60.0);
}

#[test]
fn streams_from_both_lanes_of_a_merge_take_turns_without_touching() {
    let (net, _) = merge();
    let mut sim = common::sim(net);
    for i in 0..5 {
        sim.insert(car(), common::driver(), at(0, 90.0 - 15.0 * i as f64, 10.0));
        sim.insert(car(), common::driver(), at(1, 85.0 - 15.0 * i as f64, 10.0));
    }
    run_clear(&mut sim, 60.0);
}

/// Steps for `seconds`, checking after each step that no two bodies overlap,
/// and returns the lowest speed `id` drops to.
fn slowest(sim: &mut Simulation, id: VehicleId, seconds: f64) -> f64 {
    let mut slowest = f64::INFINITY;
    for _ in 0..(seconds / DT) as usize {
        sim.step();
        if let Some(v) = sim.get(id) {
            slowest = slowest.min(v.speed());
        }
        let bodies: Vec<_> = sim.vehicles().map(|(_, v)| v.corners()).collect();
        for (i, &a) in bodies.iter().enumerate() {
            for &b in &bodies[i + 1..] {
                assert!(!overlap(a, b), "bodies overlap at {:.2} s", sim.time());
            }
        }
    }
    slowest
}

#[test]
fn a_vehicle_crossing_behind_another_times_its_arrival_rather_than_stopping() {
    let (net, _) = crossroads();
    let mut sim = common::sim(net);
    // The first will have cleared the crossing just before the second reaches
    // it, so the second, following its progress, needn't slow for it.
    sim.insert(car(), common::driver(), at(1, 65.0, 10.0));
    let second = sim.insert(car(), common::driver(), at(0, 45.0, 10.0));
    let slowest = slowest(&mut sim, second, 12.0);
    assert!(slowest > 9.5, "it slows to {slowest:.2} m/s");
}

#[test]
fn a_vehicle_merging_behind_another_follows_it_through_the_merge() {
    let (net, _) = merge();
    let mut sim = common::sim(net);
    // The first is ahead, going the same way, so the second follows it through
    // the merge, rather than waiting for it to be through.
    sim.insert(car(), common::driver(), at(1, 85.0, 10.0));
    let second = sim.insert(car(), common::driver(), at(0, 70.0, 10.0));
    let slowest = slowest(&mut sim, second, 12.0);
    assert!(slowest > 9.0, "it slows to {slowest:.2} m/s");
}

#[test]
fn a_fast_follower_commits_only_after_the_slow_vehicle_ahead_of_it() {
    let (net, junction) = crossroads();
    let mut sim = common::sim(net);
    // The follower closes fast on its slow leader, 10 m short of the crossing:
    // it needs 24.5 m to stop at safe braking, but is under 24 m from the
    // crossing, while the leader could still stop.
    let leader = sim.insert(car(), common::driver(), at(0, 84.0, 2.0));
    let follower = sim.insert(car(), common::driver(), at(0, 71.0, 14.0));
    let spec = car();
    // From its front to the start of the overlap, 8.25 m along lane 2, which
    // follows lane 0, 90 m long.
    let to_conflict = |sim: &Simulation, id| {
        let v = sim.get(id).unwrap();
        let front = v.lane_pos().s - spec.rear_axle + spec.length;
        8.25 - front + if v.lane() == lane_id(0) { 90.0 } else { 0.0 }
    };
    let mut ready_first = false;
    let mut order = Vec::new();
    for _ in 0..(10.0 / DT) as usize {
        sim.step();
        commit_order(&sim, junction, &mut order);
        if sim.get(leader).is_some() && !order.contains(&leader) {
            let v = sim.get(follower).unwrap();
            let stop = v.speed() * v.speed() / (2.0 * SAFE_BRAKING);
            ready_first |= stop >= to_conflict(&sim, follower);
        }
    }
    assert!(ready_first, "the follower could no longer stop first");
    assert_eq!(order, [leader, follower], "but the leader commits first");
}

/// Adds the vehicles newly committed at a junction to `order`, in the order
/// they committed.
fn commit_order(sim: &Simulation, junction: JunctionId, order: &mut Vec<VehicleId>) {
    for id in queued(sim, junction) {
        if !order.contains(&id) {
            order.push(id);
        }
    }
}

#[test]
fn a_vehicle_that_cuts_in_ahead_commits_first() {
    let (net, junction) = merge();
    let mut sim = common::sim(net);
    // Both arrive as they are inserted, but the one on lane 1 is ahead, and
    // changes into lane 0.
    let behind = sim.insert(car(), common::driver(), at(0, 85.0, 5.0));
    let ahead = sim.insert(car(), common::driver(), at(1, 92.0, 5.0));
    assert!(queued(&sim, junction).is_empty());
    assert_eq!(sim.approaching(junction), [0, 1, 2, 3].map(lane_id));
    sim.change_lane(ahead, Side::Left).unwrap();
    let mut order = Vec::new();
    for _ in 0..(10.0 / DT) as usize {
        sim.step();
        commit_order(&sim, junction, &mut order);
    }
    assert_eq!(order, [ahead, behind], "both commit, the one ahead first");
}

#[test]
fn a_vehicle_stops_gently_for_a_queued_one_in_its_way() {
    let (net, junction) = crossroads();
    let mut sim = common::sim(net);
    // Its front past the start of the overlap, 8.25 m along lane 3, so it
    // commits, and held there.
    let blocker = sim.insert(car(), common::driver(), at(3, 6.0, 0.0));
    sim.hold(blocker);
    // 85 m short of the overlap, 8.25 m along lane 2, which follows lane 0.
    let id = sim.insert(car(), common::driver(), at(0, 10.0, 14.0));
    let spec = car();
    let mut hardest = 0.0f64;
    for _ in 0..(20.0 / DT) as usize {
        sim.step();
        assert_eq!(
            queued(&sim, junction)[0],
            blocker,
            "the blocker stays first"
        );
        let v = sim.get(id).unwrap();
        hardest = hardest.min(v.accel());
        let front = v.lane_pos().s - spec.rear_axle + spec.length;
        let to_overlap = 8.25 - front + if v.lane() == lane_id(0) { 90.0 } else { 0.0 };
        assert!(to_overlap > 0.0, "it stops short of the overlap");
    }
    assert!(sim.get(id).unwrap().speed() < 0.1, "it stops");
    assert!(
        hardest > -2.0 * spec.comfy_decel,
        "it brakes gently: {hardest:.2} m/s²"
    );
}

#[test]
fn a_car_cutting_in_ahead_of_a_queued_one_takes_it_out_of_the_queue_until_it_joins_behind() {
    let (net, junction) = merge();
    let mut sim = common::sim(net);
    // At 14 m/s, 24.4 m short of the merge, it can no longer stop comfortably,
    // so it joins the queue. Then a slower car cuts in ahead of it: it leaves
    // the queue, as it is now behind a car changing lanes, and joins again
    // once it can no longer stop, below that one, and the two never overlap.
    let held = sim.insert(car(), common::driver(), at(0, 72.0, 14.0));
    let slow = sim.insert(car(), common::driver(), at(1, 82.0, 6.0));
    sim.step();
    assert_eq!(queued(&sim, junction), [held]);
    sim.change_lane(slow, Side::Left).unwrap();
    assert!(queued(&sim, junction).is_empty(), "it stayed queued");
    let mut again = false;
    for _ in 0..(5.0 / DT) as usize {
        sim.step();
        let queue = queued(&sim, junction);
        let place = |id| queue.iter().position(|&q| q == id);
        if let Some(p) = place(held) {
            again = true;
            assert!(
                place(slow).is_some_and(|s| s < p),
                "it joined again above the car ahead of it: {queue:?}"
            );
        }
        let bodies: Vec<_> = sim.vehicles().map(|(_, v)| v.corners()).collect();
        if let [x, y] = bodies[..] {
            assert!(!overlap(x, y), "they overlap");
        }
    }
    assert!(again, "it never joined again");
}

#[test]
fn a_queued_car_changing_lanes_behind_one_not_yet_queued_joins_again_below_it() {
    let (net, junction) = merge();
    let mut sim = common::sim(net);
    // At rest 8.4 m short of the merge, held there, it can stop: not queued.
    let ahead = sim.insert(car(), common::driver(), at(0, 88.0, 0.0));
    sim.hold(ahead);
    // At 10 m/s, 24.4 m short of the merge, it can no longer stop comfortably,
    // so it is queued; then it changes lanes in behind the one at rest, and
    // leaves the queue, which would otherwise have it above the car it now
    // follows.
    let id = sim.insert(car(), common::driver(), at(1, 72.0, 10.0));
    sim.step();
    assert_eq!(queued(&sim, junction), [id]);
    sim.change_lane(id, Side::Left).unwrap();
    assert!(queued(&sim, junction).is_empty(), "it stayed queued");
    for _ in 0..(5.0 / DT) as usize {
        sim.step();
    }
    sim.release(ahead);
    let mut again = false;
    for _ in 0..(10.0 / DT) as usize {
        sim.step();
        let queue = queued(&sim, junction);
        let place = |id| queue.iter().position(|&q| q == id);
        let ahead_in = sim.get(ahead).is_some_and(|v| v.lane() != lane_id(4));
        if let Some(p) = place(id) {
            again = true;
            assert!(
                !ahead_in || place(ahead).is_some_and(|a| a < p),
                "it is queued above the car ahead of it: {queue:?}"
            );
        }
        let bodies: Vec<_> = sim.vehicles().map(|(_, v)| v.corners()).collect();
        if let [x, y] = bodies[..] {
            assert!(!overlap(x, y), "they overlap");
        }
    }
    assert!(again, "it never joined again");
}

#[test]
fn it_arrives_at_the_next_junction_only_once_it_has_entered_the_one_before() {
    // A road through two junctions 20 m apart, each a 20 m lane crossed halfway
    // along: lanes 1 and 5 are the first junction, and lanes 3 and 6 the
    // second.
    let mut net = SimNetwork::new();
    net.add_lanes(
        vec![
            lane(&[p(-100.0, 0.0), p(-10.0, 0.0)]),
            lane(&[p(-10.0, 0.0), p(10.0, 0.0)]),
            lane(&[p(10.0, 0.0), p(30.0, 0.0)]),
            lane(&[p(30.0, 0.0), p(50.0, 0.0)]),
            lane(&[p(50.0, 0.0), p(150.0, 0.0)]),
            lane(&[p(0.0, -20.0), p(0.0, 20.0)]),
            lane(&[p(40.0, -20.0), p(40.0, 20.0)]),
        ]
        .into_iter(),
    );
    for i in 0..4 {
        net.connect(lane_id(i), lane_id(i + 1));
    }
    let first = net.add_junction(&[lane_id(1), lane_id(5)]);
    let second = net.add_junction(&[lane_id(3), lane_id(6)]);
    let mut sim = common::sim(net);
    // Both junctions are on its path from the start.
    let id = sim.insert(car(), common::driver(), at(0, 70.0, 14.0));
    assert_eq!(sim.approaching(first), [lane_id(0), lane_id(1)]);
    assert!(sim.approaching(second).is_empty());
    let mut arrived = false;
    for _ in 0..(8.0 / DT) as usize {
        sim.step();
        let Some(v) = sim.get(id) else {
            break;
        };
        // On the first junction's lane or beyond: its rear axle has entered it.
        let at_second = !sim.approaching(second).is_empty() || queued(&sim, second) == [id];
        assert!(
            !at_second || lane_index(v.lane()) >= 1,
            "it arrives at the second before entering the first"
        );
        arrived |= at_second && queued(&sim, first) == [id];
    }
    assert!(
        arrived,
        "it arrives at the second while still committed at the first"
    );
}

/// Two runs of lanes, each crossing the other twice, in opposite orders, as
/// opposing hook turns do. Lane 0 approaches from the west into the first
/// run, 1 then 2 east along the x axis, out by lane 3. Lane 4 approaches from
/// the north into the second run: lane 5 down x = 10, across lane 2, and west
/// along y = -10, then lane 6 on west and back up x = -10, across lane 1, out
/// by lane 7. Lanes 1, 2, 5 and 6 are the junction.
fn crossing_twice() -> (SimNetwork, JunctionId) {
    // Down x = 10, round to west along y = -10, and on to x = 0; and on west,
    // round to north up x = -10, each corner a quarter circle of 5 m.
    let mut down = vec![p(10.0, 20.0)];
    down.extend(arc(p(5.0, -5.0), 5.0, 0.0, -std::f64::consts::FRAC_PI_2));
    down.push(p(0.0, -10.0));
    let mut up = vec![p(0.0, -10.0)];
    up.extend(arc(
        p(-5.0, -5.0),
        5.0,
        -std::f64::consts::FRAC_PI_2,
        -std::f64::consts::PI,
    ));
    up.push(p(-10.0, 20.0));
    let mut net = SimNetwork::new();
    net.add_lanes(
        vec![
            lane(&[p(-100.0, 0.0), p(-30.0, 0.0)]),
            lane(&[p(-30.0, 0.0), p(0.0, 0.0)]),
            lane(&[p(0.0, 0.0), p(30.0, 0.0)]),
            lane(&[p(30.0, 0.0), p(100.0, 0.0)]),
            lane(&[p(10.0, 100.0), p(10.0, 20.0)]),
            lane(&down),
            lane(&up),
            lane(&[p(-10.0, 20.0), p(-10.0, 100.0)]),
        ]
        .into_iter(),
    );
    for (from, to) in [(0, 1), (1, 2), (2, 3), (4, 5), (5, 6), (6, 7)] {
        net.connect(lane_id(from), lane_id(to));
    }
    let lanes = [1, 2, 5, 6].map(lane_id);
    let junction = net.add_junction(&lanes);
    (net, junction)
}

#[test]
fn a_vehicle_past_one_conflict_can_still_give_way_at_the_next() {
    let (net, junction) = crossing_twice();
    let mut sim = common::sim(net);
    let spec = car();
    // Crawling at 2 m/s, it clears its crossing of lane 6, 18.25 to 21.75 m
    // along lane 1, alone, by 6.5 s, its rear axle still on lane 1 until 10 s.
    let crawler = sim.insert(car(), common::driver(), at(1, 10.0, 2.0));
    sim.cap_speed(crawler, 2.0);
    // At 10 m/s from the start of lane 4, it can no longer stop comfortably
    // short of its crossing of lane 2, 98.25 m on, from about 7 s, while the
    // crawler, which could, is 10 m short of it.
    let fast = sim.insert(car(), common::driver(), at(4, 1.0, 10.0));
    sim.cap_speed(fast, 10.0);
    let (mut hardest, mut slowest, mut first) = (0.0f64, f64::INFINITY, false);
    for _ in 0..(12.0 / DT) as usize {
        sim.step();
        let queue = queued(&sim, junction);
        let place = |id| queue.iter().position(|&q| q == id);
        if let (Some(f), Some(c)) = (place(fast), place(crawler)) {
            first |= f < c;
        }
        let v = sim.get(crawler).unwrap();
        hardest = hardest.min(v.accel());
        let f = sim.get(fast).unwrap();
        if f.lane() == lane_id(4) {
            slowest = slowest.min(f.speed());
        }
    }
    // The crawler's crossing behind it, which the fast one has yet to reach,
    // doesn't count: it can give way to the fast one ahead, gently, and the
    // fast one goes first, without slowing.
    assert!(first, "the fast one goes first");
    assert!(slowest > 9.5, "the fast one doesn't slow: {slowest:.2} m/s");
    assert!(
        hardest > -spec.comfy_decel,
        "the crawler brakes gently: {hardest:.2} m/s²"
    );
}
