//! Editing the network under running traffic.

mod common;

use common::sim;
use glam::DVec2;
use traffic_sim::{
    Driver, Lane, LaneId, Placement, RoadId, Route, SimNetwork, Simulation, VehicleSpec,
};

const LIMIT: f64 = 14.0;

/// A straight lane from `(0, y)` east for 400 m.
fn lane(y: f64, road: u32) -> Lane {
    let points = [DVec2::new(0.0, y), DVec2::new(400.0, y)];
    Lane::new(&points, 3.3, LIMIT, RoadId(road)).unwrap()
}

/// Two lanes side by side, at `y` and `y - 3.3`, as one road's.
fn two_lanes(network: &mut SimNetwork, y: f64, road: u32) -> [LaneId; 2] {
    let left = network.add_lane(lane(y, road));
    let right = network.add_lane(lane(y - 3.3, road));
    network.set_adjacent(left, right, true, true);
    [left, right]
}

/// Road A, two lanes at y = 0, and road B, two lanes at y = 50, with cars
/// every 30 m on each lane, run for 10 s.
fn city() -> (Simulation, [LaneId; 2], [LaneId; 2]) {
    let mut network = SimNetwork::new();
    let a = two_lanes(&mut network, 0.0, 0);
    let b = two_lanes(&mut network, 50.0, 1);
    network.validate().unwrap();
    let mut sim = sim(network);
    let mut seed = 0;
    for lane in a.into_iter().chain(b) {
        for k in 0..10 {
            let at = Placement {
                lane,
                s: 20.0 + 30.0 * k as f64,
                speed: 10.0,
                route: Route::random(seed),
            };
            sim.insert(
                VehicleSpec::PASSENGER_CAR,
                Driver { seed, ..Driver::DEFAULT },
                at,
            );
            seed += 1;
        }
    }
    run(&mut sim, 10.0);
    (sim, a, b)
}

fn run(sim: &mut Simulation, seconds: f64) {
    for _ in 0..(seconds * 30.0) as usize {
        sim.step();
    }
}

/// Whether any two cars' bodies overlap, by the separating axis test.
fn any_overlap(sim: &Simulation) -> bool {
    let spec = VehicleSpec::PASSENGER_CAR;
    let half = DVec2::new(0.5 * spec.length, 0.5 * spec.width);
    let cars: Vec<_> =
        sim.vehicles().map(|(_, v)| (v.pos(), DVec2::from_angle(v.heading()))).collect();
    let middle = |(pos, u): (DVec2, DVec2)| pos + (half.x - spec.rear_axle) * u;
    cars.iter().enumerate().any(|(i, &a)| {
        cars[..i].iter().any(|&b| {
            let apart = middle(b) - middle(a);
            [a.1, b.1].iter().flat_map(|u| [*u, u.perp()]).all(|axis| {
                let reach =
                    |u: DVec2| half.x * u.dot(axis).abs() + half.y * u.perp().dot(axis).abs();
                apart.dot(axis).abs() < reach(a.1) + reach(b.1)
            })
        })
    })
}

/// Removes `old` and adds road B's lanes, shifted a metre to the left,
/// returning them.
fn shift_b(sim: &mut Simulation, old: [LaneId; 2]) -> (traffic_sim::Edited, [LaneId; 2]) {
    let mut new = [LaneId::default(); 2];
    let edited = sim.edit_network(|network| {
        for lane in old {
            network.remove_lane(lane);
        }
        new = two_lanes(network, 51.0, 1);
    });
    (edited, new)
}

#[test]
fn cars_on_other_roads_carry_on_exactly_as_they_would_have() {
    let (mut edited, a, b) = city();
    let mut control = Simulation::restore(edited.state().clone());
    let on_b = edited.vehicles().filter(|(_, v)| b.contains(&v.lane())).count();
    let (replaced, new) = shift_b(&mut edited, b);
    assert_eq!(replaced.lanes, new);
    // New lanes, under new ids; the old ids are never valid again.
    for id in new {
        assert!(edited.network().contains_lane(id) && !b.contains(&id));
    }
    assert!(!b.iter().any(|&l| edited.network().contains_lane(l)));
    assert_eq!(replaced.moved.len(), on_b);
    assert!(replaced.removed.is_empty());
    run(&mut edited, 20.0);
    run(&mut control, 20.0);
    for (id, v) in control.vehicles().filter(|(_, v)| a.contains(&v.lane())) {
        let w = edited.get(id).expect("still there");
        assert!(
            (v.pos() - w.pos()).length() < 1e-9,
            "{id:?} moved differently"
        );
        assert!((v.speed() - w.speed()).abs() < 1e-9);
    }
}

#[test]
fn cars_on_a_shifted_road_glide_onto_its_new_lanes() {
    let (mut sim, _, b) = city();
    let (replaced, _) = shift_b(&mut sim, b);
    let mut worst_turn: f64 = 0.0;
    let headings: Vec<_> =
        replaced.moved.iter().map(|&id| sim.get(id).unwrap().heading()).collect();
    run(&mut sim, 0.5);
    for (&id, h) in replaced.moved.iter().zip(headings) {
        // The turn between headings, whichever way round they wrap.
        let turn = DVec2::from_angle(h).angle_to(DVec2::from_angle(sim.get(id).unwrap().heading()));
        worst_turn = worst_turn.max(turn.abs());
    }
    assert!(worst_turn < 0.2, "a car swerved by {worst_turn} rad");
    run(&mut sim, 10.0);
    assert!(!any_overlap(&sim));
    for &id in &replaced.moved {
        let Some(v) = sim.get(id) else { continue };
        let t = (v.pos().y - 51.0).abs().min((v.pos().y - 47.7).abs());
        assert!(t < 0.05, "{id:?} still {t} m off its lane's centerline");
    }
}

#[test]
fn a_lane_taken_away_takes_its_cars_with_it() {
    let (mut sim, _, b) = city();
    let before = sim.vehicles().count();
    // Road B keeps its left lane, at y = 50; the right one, at 46.7, goes.
    let under_left = |y: f64| (y - 50.0).abs() <= 3.3 / 2.0;
    let on_b: Vec<_> = (sim.vehicles())
        .filter(|(_, v)| b.contains(&v.lane()))
        .map(|(id, v)| (id, under_left(v.pos().y)))
        .collect();
    let replaced = sim.edit_network(|network| {
        for lane in b {
            network.remove_lane(lane);
        }
        network.add_lane(lane(50.0, 1));
    });
    // Cars over the lane that stays are moved onto it; the rest go, none
    // sliding over into the lane beside.
    for (id, kept) in on_b {
        assert_eq!(replaced.moved.contains(&id), kept, "{id:?}");
        assert_eq!(replaced.removed.contains(&id), !kept, "{id:?}");
    }
    assert!(!replaced.moved.is_empty() && !replaced.removed.is_empty());
    assert_eq!(sim.vehicles().count(), before - replaced.removed.len());
    assert!(!b.iter().any(|&l| sim.network().contains_lane(l)));
    for _ in 0..(20.0 * 30.0) as usize {
        sim.step();
        assert!(!any_overlap(&sim));
    }
}

/// A lane 200 m long that forks, straight on and off to the right, returning
/// it and the two it leads to.
fn fork(network: &mut SimNetwork) -> [LaneId; 3] {
    let lane = |points: &[DVec2], road| Lane::new(points, 3.3, LIMIT, RoadId(road)).unwrap();
    let start = DVec2::new(200.0, 0.0);
    let off: Vec<DVec2> = (0..=40)
        .map(|k| f64::from(k) / 40.0)
        .map(|t| start + DVec2::new(100.0 * t, -20.0 * t * t * (3.0 - 2.0 * t)))
        .collect();
    let to = network.add_lane(lane(&[DVec2::ZERO, start], 0));
    let on = network.add_lane(lane(&[start, start + DVec2::new(100.0, 0.0)], 1));
    let off = network.add_lane(lane(&off, 2));
    network.connect(to, on);
    network.connect(to, off);
    [to, on, off]
}

/// Every lane replaced, a destination's with them: cars bound for it still
/// are, and those on their way there find the way to where it is now.
#[test]
fn cars_find_their_way_to_a_destination_whose_lanes_are_replaced() {
    let mut network = SimNetwork::new();
    let old = fork(&mut network);
    let mut sim = sim(network);
    let there = sim.add_destination(&[old[1]]);
    let cars: Vec<_> = (0..5)
        .map(|k| {
            let at = Placement {
                lane: old[0],
                s: 20.0 + 25.0 * f64::from(k),
                speed: 10.0,
                route: Route::to(there),
            };
            sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at)
        })
        .collect();
    run(&mut sim, 1.0);
    let ways = |sim: &Simulation| -> Vec<LaneId> {
        cars.iter().filter_map(|&id| sim.get(id)?.path().last().copied()).collect()
    };
    assert!(ways(&sim).contains(&old[1]) && !ways(&sim).contains(&old[2]));

    let mut new = old;
    let edited = sim.edit_network_and_destinations(|network, destinations| {
        old.iter().for_each(|&lane| _ = network.remove_lane(lane));
        new = fork(network);
        destinations[there.0 as usize] = vec![new[2]];
    });
    assert_eq!(edited.moved.len(), cars.len());
    assert_eq!(sim.destination(there), [new[2]]);
    assert!(cars.iter().all(|&id| sim.route(id) == Some(Route::to(there))));
    let time = |lane| sim.time_to(there, VehicleSpec::PASSENGER_CAR.class, lane);
    assert!(time(new[0]).is_some() && time(new[1]).is_none());
    let mut reached = Vec::new();
    for _ in 0..30 * 40 {
        sim.step();
        let on = |lane| sim.vehicles().filter(move |(_, v)| v.lane() == lane).map(|(id, _)| id);
        assert_eq!(on(new[1]).count(), 0, "one went the old way");
        reached.extend(on(new[2]));
    }
    assert!(cars.iter().all(|id| reached.contains(id)));
}

#[test]
#[should_panic(expected = "a destination has a lane that isn't in the network")]
fn an_edit_cant_leave_a_destination_a_removed_lane() {
    let (mut sim, _, b) = city();
    sim.add_destination(&b);
    shift_b(&mut sim, b);
}
