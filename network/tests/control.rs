//! How intersections are controlled: priorities, signs, unprotected turns and
//! signals, each named explicitly, compiled to barriers on the lanes through.

use glam::DVec2;
use traffic_network::{
    Compiled, ConnectionId, IntersectionId, Leads, MarkingStyle, MovementId, Network, Phase,
    RoadId, Sign, Timing, compile, kmh, render,
};
use traffic_sim::{Barrier, BarrierKind, Driver, LaneId, Light, Placement, Route, VehicleSpec};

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
    // On the start of their conflict, the oncoming lane's near edge, slanting
    // across the turn as it does.
    assert_eq!(
        (wait.s, wait.slope),
        (conflict.mine.start, conflict.slopes[0][0])
    );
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
    // across, so traffic from the north comes to it from its right, where
    // the road meets the crossroads, 10 m out.
    let [stop] = &of(MarkingStyle::Stop).collect::<Vec<_>>()[..] else {
        panic!("one stop line")
    };
    let ends = [stop.points[0], stop.points[stop.points.len() - 1]];
    for (end, x) in ends.iter().zip([3.5, 0.0]) {
        assert!(end.distance(DVec2::new(x, 10.0)) < 1e-9, "{end}");
    }
    let [give_way] = &of(MarkingStyle::GiveWay).collect::<Vec<_>>()[..] else {
        panic!("one give-way line")
    };
    assert!(
        give_way.points.iter().all(|p| (p.y + 10.0).abs() < 1e-9),
        "{:?}",
        give_way.points
    );
}

/// The test crossroads at signals, `"auto"` times all round: each way, the
/// left turns and straight on from both roads one movement, and the turns
/// right, across the oncoming traffic, a filter movement green with it,
/// waiting for a gap. North–south, then east–west.
fn signal_crossroads() -> (Network, [RoadId; 4]) {
    let (mut net, roads) = crossroads([3.5; 4], 0.0);
    let x = net.intersection_mut(IntersectionId(0));
    let [east, north, west, south] = [0, 1, 2, 3].map(from);
    let auto = Timing::AUTO;
    let mut way = |a: [ConnectionId; 3], b: [ConnectionId; 3]| {
        x.unprotected(vec![a[2]], vec![b[0], b[1]]);
        x.unprotected(vec![b[2]], vec![a[0], a[1]]);
        let through = x.movement(vec![a[0], a[1], b[0], b[1]], auto, auto);
        let filter = x.movement(vec![a[2], b[2]], auto, auto);
        Phase { green: vec![through, filter], duration: 20.0 }
    };
    let phases = vec![way(north, south), way(east, west)];
    x.signals(phases);
    (net, roads)
}

#[test]
fn each_movement_s_connections_start_with_its_signal_and_filter_turns_wait_inside() {
    let (net, [east, north, west, south]) = signal_crossroads();
    let c = compile(&net).unwrap();
    let signal = |from, to| barriers(&c, from, to)[0].kind;
    let movement = |kind| match kind {
        BarrierKind::Signal { movement, .. } => movement.0,
        other => panic!("{other:?} isn't a signal"),
    };
    // North–south straight on and its left turns one movement, east–west
    // another, and the filter turns each their own.
    assert_eq!(
        movement(signal(north, south)),
        movement(signal(south, west))
    );
    assert_ne!(movement(signal(north, south)), movement(signal(east, west)));
    assert_ne!(
        movement(signal(north, south)),
        movement(signal(north, west))
    );
    // A filter turn: its signal at its start, then its wait inside.
    let filter = barriers(&c, north, west);
    assert_eq!(filter.len(), 2);
    assert_eq!((filter[0].s, filter[1].kind), (0.0, BarrierKind::GiveWay));
    assert!(filter[1].s > 0.0);
    // Straight on north–south conflicts with east–west, but not with the
    // filter turns that give way to it.
    let (plan, _) = c.sim_network().signals().next().expect("a plan");
    let [ns, ns_filter, ew, _] = [0, 1, 2, 3].map(|m| plan.movements[m]);
    assert_ne!(ns.conflicts & (1 << 2), 0);
    assert_eq!(ns.conflicts & (1 << 1), 0, "{:b}", ns.conflicts);
    assert_eq!(ns_filter.conflicts & 1, 0);
    assert_ne!(ew.conflicts & 1, 0);
    // Amber, ITE's at 50 km/h, and a clearance to cross the crossroads.
    assert!(
        (ns.amber - (1.0 + kmh(50.0) / 6.0)).abs() < 1e-9,
        "{}",
        ns.amber
    );
    assert!(ns.clearance > 1.5 && ns.clearance < 4.0, "{}", ns.clearance);
}

#[test]
fn a_phase_making_two_conflicting_movements_green_is_refused() {
    let (mut net, _) = signal_crossroads();
    let x = net.intersection_mut(IntersectionId(0));
    x.signals(vec![Phase {
        green: vec![MovementId(0), MovementId(2)],
        duration: 20.0,
    }]);
    let error = compile(&net).expect_err("they cross").to_string();
    assert!(error.contains("movements 0 and 2 conflict"), "{error}");
    // Nor may a connection be in two movements, or have a sign and a signal.
    let (mut net, _) = signal_crossroads();
    let x = net.intersection_mut(IntersectionId(0));
    x.movement(vec![ConnectionId(1)], Timing::AUTO, Timing::AUTO);
    let error = compile(&net).expect_err("it's in two").to_string();
    assert!(error.contains("connection 1 is in movements"), "{error}");
    let (mut net, _) = signal_crossroads();
    net.intersection_mut(IntersectionId(0))
        .sign(vec![ConnectionId(1)], Sign::GiveWay);
    let error = compile(&net).expect_err("it has both").to_string();
    assert!(error.contains("both a sign and a signal"), "{error}");
}

#[test]
fn traffic_gets_through_a_signalised_crossroads_from_every_way_without_overlapping() {
    let (net, roads) = signal_crossroads();
    let c = compile(&net).unwrap();
    let mut sim = c.simulate();
    for (k, &road) in roads.iter().enumerate() {
        for i in 0..4 {
            let at = c.place(road, 1, 95.0 - 20.0 * i as f64, kmh(40.0)).unwrap();
            let at = Placement { route: Route::random((4 * k + i) as u64), ..at };
            sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        }
    }
    run(&mut sim, 150.0);
    assert_eq!(
        sim.vehicles().count(),
        0,
        "everybody gets through and leaves"
    );
    // And each lane coming in has its signal's line, solid.
    let drawn = render(&net, 0.01).unwrap();
    let stops = drawn.markings.iter().filter(|m| m.style == MarkingStyle::Stop).count();
    assert_eq!(stops, 4);
}

#[test]
fn traffic_let_in_by_a_green_gives_way_to_a_turner_still_inside() {
    // A turner from the north, turning right into the west road, goes in on
    // north–south's green, and is held inside until east–west turns green, as
    // one waiting for a gap that never came would be. Then a car from the east
    // going straight on into the west road, 28 m short of its line at 12 m/s,
    // too near to stop comfortably, is let in by the new green, and crosses
    // the turner's way on. The turner was already in, so it goes first.
    let (net, [east, north, west, _]) = signal_crossroads();
    let c = compile(&net).unwrap();
    let light = |from, to| match barriers(&c, from, to)[0].kind {
        BarrierKind::Signal { movement, .. } => movement,
        _ => panic!("a signal at its start"),
    };
    let (turning, crossing) = (light(north, west), light(east, west));
    let mut sim = c.simulate();
    let out = sim.add_destination(&c.lanes(west, 0));
    while sim.light(turning).light != Light::Green {
        sim.step();
    }
    let at = c.place(north, 1, 6.0, 0.0).unwrap();
    let turner = sim.insert(
        VehicleSpec::PASSENGER_CAR,
        Driver::DEFAULT,
        Placement { route: Route::to(out), ..at },
    );
    let lane = through(&c, north, west);
    while sim.get(turner).unwrap().lane() != lane {
        sim.step();
    }
    sim.hold(turner);
    while sim.light(crossing).light != Light::Green {
        sim.step();
    }
    sim.release(turner);
    let at = c.place(east, 1, 28.0, 12.0).unwrap();
    let car = sim.insert(
        VehicleSpec::PASSENGER_CAR,
        Driver::DEFAULT,
        Placement { route: Route::to(out), ..at },
    );
    let exit = c.lanes(west, 0)[0];
    let mut first = None;
    for _ in 0..(20.0 * 30.0) as usize {
        sim.step();
        // On the west road's lane out, or gone beyond it.
        let out = |id| sim.get(id).is_none_or(|v| v.lane() == exit);
        if first.is_none() {
            let both = [(turner, "the turner"), (car, "the car")];
            first = both.into_iter().find(|&(id, _)| out(id)).map(|(_, who)| who);
        }
    }
    assert_eq!(first, Some("the turner"), "the turner goes first");
}

#[test]
fn a_connection_turning_on_red_stops_then_gives_way_to_every_connection_it_conflicts_with() {
    let (mut net, [east, north, west, _]) = signal_crossroads();
    // The north road's turn left, into the east road.
    let [_, from_north, ..] = [0, 1, 2, 3].map(from);
    net.intersection_mut(IntersectionId(0)).turn_on_red(vec![from_north[0]]);
    let c = compile(&net).unwrap();
    let sim = c.sim_network();
    let BarrierKind::Signal { on_red: Some(on_red), .. } = barriers(&c, north, east)[0].kind else {
        panic!("a signal turning on red")
    };
    let gives_way = &sim.yields(&Barrier { yields: Some(on_red), ..barriers(&c, north, east)[0] });
    // It merges with straight on from the west, into the east road.
    assert!(
        gives_way.contains(&through(&c, west, east)),
        "{gives_way:?}"
    );
    // And traffic gets through all the same.
    let mut sim = c.simulate();
    for (k, &road) in [east, north, west].iter().enumerate() {
        for i in 0..3 {
            let at = c.place(road, 1, 95.0 - 20.0 * i as f64, kmh(40.0)).unwrap();
            let at = Placement { route: Route::random((3 * k + i) as u64), ..at };
            sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        }
    }
    run(&mut sim, 150.0);
    assert_eq!(sim.vehicles().count(), 0);
    // A connection with no signal can't turn on red.
    let (mut net, _) = priority_crossroads();
    net.intersection_mut(IntersectionId(0)).turn_on_red(vec![ConnectionId(3)]);
    let error = compile(&net).expect_err("it has no signal").to_string();
    assert!(error.contains("turns on red but has no signal"), "{error}");
}

/// A road east and west from a median opening, two lanes each way either side
/// of a median, as the `u-turns` scenario has it, but no bays: each way's
/// inner lane coming in right beside the median, as the scenario's bays are.
/// From the east, the inner lane goes straight on or turns back, tightly, into
/// the kerb lane east, waiting for a gap in the traffic from the west going
/// straight on.
fn median_opening() -> (Network, [RoadId; 2], ConnectionId, [ConnectionId; 2]) {
    let mut net = Network::new(traffic_sim::Side::Left);
    let lane = |quarters: f64| traffic_network::RoadLane::new(quarters * 3.5 / 4.0, 3.5);
    let roads = [1.0, -1.0].map(|x: f64| {
        net.add_road(traffic_network::Road {
            path: traffic_network::Path::new(DVec2::new(8.0 * x, 0.0))
                .line_to(DVec2::new(158.0 * x, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            forward: vec![lane(6.0), lane(10.0)],
            reverse: vec![lane(-2.0), lane(-6.0)],
        })
    });
    let x = net.add_intersection(roads.to_vec());
    let opening = net.intersection_mut(x);
    // Exits from the left: the other road's kerb and inner lanes out, then
    // its own.
    let east = opening.add_lanes(roads[0], vec![vec![0], vec![1, 2]]);
    let west = opening.add_lanes(roads[1], vec![vec![0], vec![1]]);
    let (u_turn, oncoming) = (east[1][1], [west[0][0], west[1][0]]);
    opening.unprotected(vec![u_turn], oncoming.to_vec());
    (net, roads, u_turn, oncoming)
}

#[test]
fn a_turner_waiting_for_a_gap_keeps_its_body_out_of_the_traffic_it_gives_way_to() {
    let (net, [east, west], u_turn, oncoming) = median_opening();
    let c = compile(&net).unwrap();
    let mut sim = c.simulate();
    let net_sim = c.sim_network();
    // The lanes through: the turn, and the oncoming traffic's.
    let lane_of = |connection: ConnectionId| {
        let (_, junction) = net_sim.junctions().next().unwrap();
        junction.lanes()[connection.0 as usize]
    };
    let turn = lane_of(u_turn);
    let wait = net_sim.lane(turn).barriers().iter().find(|b| b.s > 0.0).unwrap().s;
    let others: Vec<_> = oncoming.iter().map(|&c| net_sim.lane(lane_of(c)).geometry()).collect();
    // Steady traffic from the west, and from the east every car on the inner
    // lane turning back.
    let destination = sim.add_destination(&c.lanes(east, 1));
    let mut worst = 0.0f64;
    for step in 0..30 * 120 {
        if step % 60 == 0 {
            for lane in [2, 3] {
                let at = c.place(west, lane, 140.0, kmh(50.0)).unwrap();
                let _ = sim.try_insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
            }
        }
        if step % 150 == 0 {
            let at = c.place(east, 2, 120.0, kmh(40.0)).unwrap();
            let at = Placement { route: Route::to(destination), ..at };
            let _ = sim.try_insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        }
        sim.step();
        // Each turner on its way to its waiting line, not yet past it, nor
        // committed to crossing it: how far into the oncoming lanes its body
        // reaches.
        for (_, v) in sim.vehicles() {
            let front = v.lane_pos().s - v.spec().rear_axle + v.spec().length;
            if v.lane() != turn || front > wait || v.committed() > 0 {
                continue;
            }
            for corner in v.corners() {
                for other in &others {
                    let at = other.world_to_lane(corner);
                    if (0.0..other.length()).contains(&at.s) && other.between_edges(at) {
                        let left = other.half_width(at, traffic_sim::Side::Left) - at.t;
                        let right = other.half_width(at, traffic_sim::Side::Right) + at.t;
                        worst = worst.max(left.min(right));
                    }
                }
            }
        }
    }
    assert!(
        worst <= 0.0,
        "a waiting turner's corner {worst:.2} m into an oncoming lane"
    );
}

#[test]
fn a_turn_beside_its_oncoming_traffic_at_the_mouth_waits_where_it_turns_across_it() {
    // Each turn right running straight on 3 m before it curves across the
    // oncoming lane, which it runs beside, edge to edge, from the mouth.
    let (mut net, [east, north, ..]) = signal_crossroads();
    let rights: Vec<ConnectionId> = [0, 1, 2, 3].map(|k| from(k)[2]).to_vec();
    net.intersection_mut(IntersectionId(0))
        .shape(rights, Leads { lead_in: 3.0, ..Leads::default() });
    let c = compile(&net).unwrap();
    let wait = barriers(&c, east, north)
        .iter()
        .find(|b| b.kind == BarrierKind::GiveWay)
        .unwrap()
        .s;
    // Not along its lead-in, where it runs beside the oncoming lane.
    assert!(wait > 3.0, "waits {wait} m in, along its lead-in");
}
