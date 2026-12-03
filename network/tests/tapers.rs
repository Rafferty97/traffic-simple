//! Tapers: a lane opening out of another at its road's start, as a turn bay
//! does, or easing in over one at its end, as a dropped lane does. Gentle
//! enough to follow, a taper is a fork or a merge; too sharp, the lane is held
//! at full width across it in the simulation, as SUMO's lanes appear and end,
//! a bay one that vehicles change into, a dropped lane a dead end that they
//! change out of. Either way it is drawn as described.

use std::collections::HashMap;

use glam::DVec2;
use traffic_network::{Network, Path, Road, RoadId, RoadLane, Station, kmh, render};
use traffic_sim::{Driver, LaneId, Placement, Route, Side, Simulation, VehicleId, VehicleSpec};

mod common;
use common::{compiled, run, warnings};

const WIDTH: f64 = 3.5;

fn p(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

fn road(net: &mut Network, from: f64, to: f64, forward: Vec<RoadLane>) -> RoadId {
    net.add_road(Road {
        path: Path::new(p(from, 0.0)).line_to(p(to, 0.0)),
        speed_limit: kmh(50.0),
        skew: Default::default(),
        buffers: vec![],
        forward,
        reverse: vec![],
    })
}

/// A two-lane road 250 m long whose outer lane eases in over the inner over
/// its last `taper` metres, the two running on as one lane for 200 m: the
/// network, and the two roads.
fn dropped(taper: f64) -> (Network, RoadId, RoadId) {
    let mut net = Network::new(Side::Left);
    let outer = RoadLane::through(vec![
        Station::new(250.0 - taper, -1.5 * WIDTH, WIDTH),
        Station::new(250.0, -0.5 * WIDTH, WIDTH),
    ]);
    let two = road(
        &mut net,
        0.0,
        250.0,
        vec![RoadLane::new(-0.5 * WIDTH, WIDTH), outer],
    );
    let one = road(
        &mut net,
        250.0,
        450.0,
        vec![RoadLane::new(-0.5 * WIDTH, WIDTH)],
    );
    net.join(two, one);
    (net, two, one)
}

/// A one-lane road 200 m long, then a two-lane road 100 m long whose outer
/// lane opens out of the inner over its first `taper` metres: the network,
/// and the two roads.
fn bay(taper: f64) -> (Network, RoadId, RoadId) {
    let mut net = Network::new(Side::Left);
    let one = road(
        &mut net,
        0.0,
        200.0,
        vec![RoadLane::new(-0.5 * WIDTH, WIDTH)],
    );
    let outer = RoadLane::through(vec![
        Station::new(0.0, -0.5 * WIDTH, WIDTH),
        Station::new(taper, -1.5 * WIDTH, WIDTH),
    ]);
    let two = road(
        &mut net,
        200.0,
        300.0,
        vec![RoadLane::new(-0.5 * WIDTH, WIDTH), outer],
    );
    net.join(one, two);
    (net, one, two)
}

/// Random cars into `lane` of `road` every few seconds for `seconds`, each
/// that leaves seen last on a lane `exits` says it may leave by; and how many
/// left.
fn stream(
    compiled: &traffic_network::Compiled,
    road: RoadId,
    lanes: &[usize],
    seconds: f64,
    mut seen: impl FnMut(&Simulation, VehicleId, LaneId),
) -> (Simulation, usize) {
    let mut sim = compiled.simulate();
    let mut last: HashMap<VehicleId, LaneId> = HashMap::new();
    let (mut seed, mut left) = (0, 0);
    for step in 0..(seconds * 30.0) as u64 {
        if step % 120 == 0 {
            for &lane in lanes {
                seed += 1;
                let mut at = compiled.place(road, lane, 10.0, kmh(40.0)).unwrap();
                at.route = Route::random(seed);
                let driver = Driver { seed, ..Driver::DEFAULT };
                let _ = sim.try_insert(VehicleSpec::PASSENGER_CAR, driver, at);
            }
        }
        sim.step();
        let now: HashMap<VehicleId, LaneId> =
            sim.vehicles().map(|(id, v)| (id, v.lane())).collect();
        for (&id, &lane) in &last {
            match now.get(&id) {
                Some(_) => seen(&sim, id, lane),
                None => {
                    assert!(
                        sim.network().lane(lane).exits(),
                        "{id:?} left from {lane:?}"
                    );
                    left += 1;
                }
            }
        }
        last = now;
    }
    (sim, left)
}

#[test]
fn a_lane_dropped_gently_enough_to_follow_merges() {
    let (net, two, one) = dropped(80.0);
    let compiled = compiled(&net);
    let last = *compiled.lanes(two, 1).last().unwrap();
    let sim = compiled.sim_network();
    assert_eq!(sim.lane(last).successors(), &compiled.lanes(one, 0)[..1]);
}

#[test]
fn a_lane_dropped_too_sharply_to_follow_is_a_dead_end_drivers_change_out_of() {
    let (net, two, _) = dropped(5.0);
    let compiled = compiled(&net);
    let lanes = compiled.lanes(two, 1);
    let sim = compiled.sim_network();
    // Held beside the inner lane to the road's end, with nothing after it.
    let last = sim.lane(*lanes.last().unwrap());
    assert!(last.dead_end() && !last.exits());
    let end = last.geometry().centerline().last().unwrap();
    assert!((end.y + 1.5 * WIDTH).abs() < 1e-6, "{end}");
    // Drawn as described, easing in: one lane wide at the road's end.
    let drawn = render(&net, 0.01).unwrap();
    let edges = drawn.roads.iter().flat_map(|strip| strip.left.iter().chain(&strip.right));
    let at_end = edges.filter(|q| q.x > 249.9 && q.x < 250.1);
    assert!(at_end.clone().count() > 0 && at_end.clone().all(|q| q.y > -WIDTH - 1e-6));
    // Everybody changes out of it and leaves along the road after, none
    // waiting on it for long.
    let dead_end = *lanes.last().unwrap();
    let mut waiting: HashMap<VehicleId, f64> = HashMap::new();
    let (_, left) = stream(&compiled, two, &[0, 1], 300.0, |sim, id, lane| {
        let at_rest = lane == dead_end && sim.get(id).unwrap().speed() < 0.1;
        match at_rest {
            true => {
                let since = *waiting.entry(id).or_insert(sim.time());
                assert!(sim.time() - since < 60.0, "{id:?} waits at the dead end");
            }
            false => _ = waiting.remove(&id),
        }
    });
    assert!(left > 100, "{left}");
}

#[test]
fn a_bay_opening_gently_enough_to_follow_forks() {
    let (net, one, two) = bay(30.0);
    let compiled = compiled(&net);
    let first = compiled.lanes(two, 1)[0];
    let sim = compiled.sim_network();
    assert!(sim.lane(compiled.lanes(one, 0)[0]).successors().contains(&first));
}

#[test]
fn a_bay_opening_too_sharply_to_follow_appears_beside_its_lane_and_drivers_change_into_it() {
    let (net, one, two) = bay(2.0);
    let compiled = compiled(&net);
    let [inner, outer] = [0, 1].map(|lane| compiled.lanes(two, lane)[0]);
    let sim = compiled.sim_network();
    // At full width from the road's start, with nothing before it, beside the
    // lane it opens out of all along, which vehicles may change into it from.
    assert!(sim.lane(outer).predecessors().is_empty());
    let start = sim.lane(outer).geometry().centerline().next().unwrap();
    assert!((start.y + 1.5 * WIDTH).abs() < 1e-6, "{start}");
    let beside = sim.lane(inner).adj(Side::Right).expect("a neighbour");
    assert!(beside.lane == outer && beside.can_change && beside.from == 0.0);
    // Drivers bound for the bay's end change into it, nobody overlapping
    // anybody, and leave.
    let mut sim = compiled.simulate();
    let destination = sim.add_destination(&compiled.lanes(two, 1));
    for s in [20.0, 60.0, 100.0] {
        let at = compiled.place(one, 0, s, kmh(40.0)).unwrap();
        let at = Placement { route: Route::to(destination), ..at };
        sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
    }
    let mut into = 0;
    for _ in 0..40 {
        run(&mut sim, 1.0);
        into = into.max(sim.vehicles().filter(|(_, v)| v.lane() == outer).count());
    }
    assert!(into > 0);
    assert_eq!(
        sim.vehicles().count(),
        0,
        "everybody gets into the bay and leaves"
    );
}

#[test]
fn a_lane_meeting_nothing_across_a_join_is_a_dead_end() {
    // Two lanes joined to one lane, the outer meeting nothing.
    let mut net = Network::new(Side::Left);
    let lanes = vec![
        RoadLane::new(-0.5 * WIDTH, WIDTH),
        RoadLane::new(-1.5 * WIDTH, WIDTH),
    ];
    let two = road(&mut net, 0.0, 200.0, lanes);
    let one = road(
        &mut net,
        200.0,
        400.0,
        vec![RoadLane::new(-0.5 * WIDTH, WIDTH)],
    );
    net.join(two, one);
    assert_eq!(
        warnings(&net),
        "road 0, lane 1: its end meets no lane across the join there"
    );
    let compiled = traffic_network::compile(&net).unwrap();
    let last = *compiled.lanes(two, 1).last().unwrap();
    assert!(compiled.sim_network().lane(last).dead_end());
}
