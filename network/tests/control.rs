//! How intersections are controlled: priorities, signs and unprotected
//! turns, each named explicitly, compiled to barriers on the lanes through.

use glam::DVec2;
use traffic_network::{
    Compiled, ConnectionId, IntersectionId, MarkingStyle, Network, RoadId, Sign, compile, kmh,
    render,
};
use traffic_sim::{Barrier, BarrierKind, Driver, LaneId, Placement, Route, VehicleSpec};

mod common;
use common::{crossroads, run, through};

/// The connections from road `k` of the test crossroads, its left turn,
/// straight on and right turn.
fn from(k: u32) -> [ConnectionId; 3] {
    [0, 1, 2].map(|i| ConnectionId(3 * k + i))
}

/// The test crossroads controlled by priority: the east–west road has it,
/// the north road a stop sign and the south road a give-way sign, and turns
/// right off the main road, across its oncoming traffic, wait inside for a
/// gap in it.
fn priority_crossroads() -> (Network, [RoadId; 4]) {
    let (mut net, roads) = crossroads([3.5; 4], 0.0);
    let x = net.intersection_mut(IntersectionId(0));
    let [east, north, west, south] = [0, 1, 2, 3].map(from);
    x.priority([east, west].concat(), 1);
    x.sign(north.to_vec(), Sign::Stop);
    x.sign(south.to_vec(), Sign::GiveWay);
    // Each turn right waits for the oncoming road's left turn and straight on.
    x.unprotected(vec![east[2]], vec![west[0], west[1]]);
    x.unprotected(vec![west[2]], vec![east[0], east[1]]);
    (net, roads)
}

/// The barriers on the lane through from `from` to `to`.
fn barriers(c: &Compiled, from: RoadId, to: RoadId) -> Vec<Barrier> {
    c.sim_network().lane(through(c, from, to)).barriers().to_vec()
}

#[test]
fn a_sign_gives_way_to_higher_levels_and_takes_turns_with_its_equals() {
    let (net, [east, north, west, south]) = priority_crossroads();
    let c = compile(&net).unwrap();
    let sim = c.sim_network();
    // From the north, straight on: a stop line at its start, giving way to
    // the main road both ways, and taking turns with the south road.
    let [line] = &barriers(&c, north, south)[..] else {
        panic!("one barrier")
    };
    assert_eq!((line.s, line.kind), (0.0, BarrierKind::Stop));
    let yields = sim.yields(line);
    assert!(yields.contains(&through(&c, east, west)) && yields.contains(&through(&c, west, east)));
    let main: Vec<LaneId> = [(east, west), (west, east), (east, north), (west, south)]
        .map(|(a, b)| through(&c, a, b))
        .to_vec();
    let ties = sim.ties(line);
    assert!(
        !ties.is_empty() && ties.iter().all(|t| !main.contains(t)),
        "{ties:?}"
    );
    assert!(
        ties.contains(&through(&c, south, east)),
        "the south road's right turn"
    );
    // From the south, give way; along the main road, nothing at the line.
    assert_eq!(barriers(&c, south, north)[0].kind, BarrierKind::GiveWay);
    assert!(barriers(&c, east, west).is_empty());
}

#[test]
fn an_unprotected_turn_waits_at_its_first_conflict_with_its_oncoming_traffic() {
    let (net, [east, north, west, _]) = priority_crossroads();
    let c = compile(&net).unwrap();
    let sim = c.sim_network();
    let turn = through(&c, east, north);
    let [wait] = &barriers(&c, east, north)[..] else {
        panic!("one barrier")
    };
    assert_eq!(wait.kind, BarrierKind::GiveWay);
    let oncoming = through(&c, west, east);
    let conflict = sim.conflict_between(turn, oncoming).expect("it crosses straight on");
    assert_eq!(wait.s, conflict.mine.start);
    assert!(wait.s > 0.0, "inside the junction");
    let yields = sim.yields(wait);
    assert_eq!(yields.len(), 2);
    assert!(yields.contains(&oncoming));
}

#[test]
fn an_unprotected_turn_that_crosses_none_of_its_oncoming_traffic_is_refused() {
    let (mut net, _) = crossroads([3.5; 4], 0.0);
    // Turning left from the east, the near side, crosses nothing coming the
    // other way turning left.
    let [east, _, west, _] = [0, 1, 2, 3].map(from);
    net.intersection_mut(IntersectionId(0))
        .unprotected(vec![east[0]], vec![west[0]]);
    let error = compile(&net).expect_err("it crosses none").to_string();
    assert!(error.contains("conflicts with none"), "{error}");
    // Nor may a connection it hasn't be named.
    let (mut net, _) = crossroads([3.5; 4], 0.0);
    net.intersection_mut(IntersectionId(0)).sign(vec![ConnectionId(12)], Sign::Stop);
    let error = compile(&net).expect_err("there's no 13th").to_string();
    assert!(error.contains("12 connections"), "{error}");
}

#[test]
fn traffic_gets_through_a_priority_crossroads_from_every_way_without_overlapping() {
    let (net, roads) = priority_crossroads();
    let c = compile(&net).unwrap();
    let mut sim = c.simulate();
    for (k, &road) in roads.iter().enumerate() {
        for i in 0..4 {
            let at = c.place(road, 1, 95.0 - 20.0 * i as f64, kmh(40.0)).unwrap();
            let at = Placement { route: Route::random((4 * k + i) as u64), ..at };
            sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        }
    }
    run(&mut sim, 120.0);
    assert_eq!(
        sim.vehicles().count(),
        0,
        "everybody gets through and leaves"
    );
}

#[test]
fn signs_are_drawn_across_their_lanes_coming_in_give_way_dashed_and_stop_solid() {
    let (net, _) = priority_crossroads();
    let drawn = render(&net, 0.01).unwrap();
    let of = |style| drawn.markings.iter().filter(move |m| m.style == style);
    // The north road's lane coming in, west of its path, from 3.5 m to 0 m
    // across, set back half the line's width from where the road meets the
    // crossroads, 10 m out.
    let [stop] = &of(MarkingStyle::Stop).collect::<Vec<_>>()[..] else {
        panic!("one stop line")
    };
    let ends = [stop.points[0], stop.points[stop.points.len() - 1]];
    for (end, x) in ends.iter().zip([3.5, 0.0]) {
        assert!(end.distance(DVec2::new(x, 10.15)) < 1e-9, "{end}");
    }
    let [give_way] = &of(MarkingStyle::GiveWay).collect::<Vec<_>>()[..] else {
        panic!("one give-way line")
    };
    assert!(
        give_way.points.iter().all(|p| (p.y + 10.15).abs() < 1e-9),
        "{:?}",
        give_way.points
    );
}
