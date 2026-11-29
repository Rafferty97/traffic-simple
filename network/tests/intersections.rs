//! Intersections: roads meeting, lanes through from each lane coming in to the
//! exits it connects to, one junction of them, and traffic crossing it.

use glam::DVec2;
use traffic_network::{
    Compiled, ConnectionId, IntersectionId, Network, Path, Road, RoadId, RoadLane, compile, kmh,
    render,
};
use traffic_sim::{ConflictKind, Driver, LaneId, Placement, Route, Side, VehicleSpec};

mod common;
use common::run;

/// The way out along arm `k` of a crossroads: east, north, west, south.
fn out(k: usize) -> DVec2 {
    DVec2::from_angle(k as f64 * std::f64::consts::FRAC_PI_2)
}

/// A crossroads of four roads, each 100 m out from 10 m off its centre, one
/// lane each way of `width`, a `median` wide between them, traffic keeping
/// left: each road's forward lane going out, on its left, and its reverse lane
/// coming in. Each lane coming in connects to the other three roads' lanes
/// going out, but no U-turns.
fn crossroads(widths: [f64; 4], median: f64) -> (Network, [RoadId; 4]) {
    let mut net = Network::new(Side::Left);
    let roads = [0, 1, 2, 3].map(|k| {
        let w = widths[k];
        net.add_road(Road {
            path: Path::new(10.0 * out(k)).line_to(110.0 * out(k)),
            speed_limit: kmh(50.0),
            forward: vec![RoadLane::new(0.5 * (median + w), w)],
            reverse: vec![RoadLane::new(-0.5 * (median + w), w)],
        })
    });
    let x = net.add_intersection(roads.to_vec());
    // From each road, its exits are the left road's lane out, then straight
    // on's, then the right's, then its own, the U-turn.
    for &road in &roads {
        net.intersection_mut(x).add_lanes(road, vec![vec![0, 1, 2]]);
    }
    (net, roads)
}

/// The lane through from `from`'s lane coming in to `to`'s lane going out.
fn through(c: &Compiled, from: RoadId, to: RoadId) -> LaneId {
    let sim = c.sim_network();
    let lane_in = c.lanes(from, 1)[0];
    let lane_out = c.lanes(to, 0)[0];
    let mut found = sim.lane(lane_in).successors().iter().copied();
    found.find(|&t| sim.lane(t).successors() == [lane_out]).expect("a lane through")
}

#[test]
fn each_lane_coming_in_runs_through_to_the_exits_it_connects_to_as_one_junction() {
    let (net, roads) = crossroads([3.5; 4], 0.0);
    let c = compile(&net).unwrap();
    let sim = c.sim_network();
    for &road in &roads {
        assert_eq!(sim.lane(c.lanes(road, 1)[0]).successors().len(), 3);
    }
    let [east, north, west, south] = roads;
    let lanes: Vec<_> = [north, west, south].map(|to| through(&c, east, to)).to_vec();
    // One junction of all twelve, which they start and end exactly at.
    let (_, junction) = sim.junctions().next().expect("a junction");
    assert_eq!(sim.junctions().count(), 1);
    assert_eq!(junction.lanes().len(), 12);
    for &lane in &lanes {
        assert!(junction.lanes().contains(&lane));
        let geometry = sim.lane(lane).geometry();
        let before = sim.lane(sim.lane(lane).predecessors()[0]).geometry();
        let after = sim.lane(sim.lane(lane).successors()[0]).geometry();
        let near = |a: Option<DVec2>, b: Option<DVec2>| a.unwrap().distance(b.unwrap()) < 1e-9;
        assert!(near(
            geometry.centerline().next(),
            before.centerline().last()
        ));
        assert!(near(
            geometry.centerline().last(),
            after.centerline().next()
        ));
    }
    // Going straight on from the east crosses the turn right from the south,
    // and merges with the turn left from the north, into the west road.
    let [_, straight, _] = [lanes[0], lanes[1], lanes[2]];
    let conflict = |a, b| sim.conflict_between(a, b).map(|c| c.kind);
    assert_eq!(
        conflict(straight, through(&c, south, north)),
        Some(ConflictKind::Cross)
    );
    assert_eq!(
        conflict(straight, through(&c, north, west)),
        Some(ConflictKind::Merge)
    );
    // Turning left from the east, the near side, crosses nobody coming the
    // other way going straight on.
    assert_eq!(conflict(lanes[2], through(&c, west, east)), None);
}

#[test]
fn exits_are_numbered_from_the_kerb_side_round_and_lanes_in_from_the_kerb() {
    for side in [Side::Left, Side::Right] {
        // Keeping to `side`, two lanes each way, given out of kerb order: each
        // road's kerb lane out, its inner lane out, then its inner lane in and
        // its kerb lane in. Driving on the left, lanes out are on the left of
        // the way out, positive offsets.
        let sign = match side {
            Side::Left => 1.0,
            Side::Right => -1.0,
        };
        let mut net = Network::new(side);
        let roads = [0, 1, 2, 3].map(|k| {
            net.add_road(Road {
                path: Path::new(12.0 * out(k)).line_to(112.0 * out(k)),
                speed_limit: kmh(50.0),
                forward: vec![
                    RoadLane::new(sign * 5.25, 3.5),
                    RoadLane::new(sign * 1.75, 3.5),
                ],
                reverse: vec![
                    RoadLane::new(-sign * 1.75, 3.5),
                    RoadLane::new(-sign * 5.25, 3.5),
                ],
            })
        });
        let x = net.add_intersection(roads.to_vec());
        // From each road, its kerb lane in to the first exit, the near-side
        // road's kerb lane out, and its inner lane in to the sixth, the
        // far-side road's inner lane out: the near and far sides as `side`
        // has them.
        for &road in &roads {
            net.intersection_mut(x).add_lanes(road, vec![vec![0], vec![5]]);
        }
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        let onto = |road: RoadId, lane: usize| {
            let through = sim.lane(c.lanes(road, lane)[0]).successors();
            let [through] = through else {
                panic!("one lane through")
            };
            sim.lane(*through).successors()[0]
        };
        let [east, north, _, south] = roads;
        let (near, far) = match side {
            Side::Left => (south, north),
            Side::Right => (north, south),
        };
        assert_eq!(
            onto(east, 3),
            c.lanes(near, 0)[0],
            "{side:?}: the kerb lane turns near side"
        );
        assert_eq!(
            onto(east, 2),
            c.lanes(far, 1)[0],
            "{side:?}: the inner lane turns far side"
        );
        // Eight exits, the U-turns last.
        net.intersection_mut(x).add_lanes(east, vec![vec![8]]);
        let error = compile(&net).expect_err("there's no ninth").to_string();
        assert!(error.contains("8 exits"), "{error}");
    }
}

#[test]
fn add_lanes_returns_its_connections_numbered_across_the_intersection() {
    let mut net = Network::new(Side::Left);
    let (crossroads, roads) = crossroads([3.5; 4], 0.0);
    for road in crossroads.roads() {
        net.add_road(road.clone());
    }
    let x = net.add_intersection(roads.to_vec());
    let made: Vec<_> = roads
        .iter()
        .map(|&road| net.intersection_mut(x).add_lanes(road, vec![vec![0, 1, 2]]))
        .collect();
    let id = |c: u32| ConnectionId(c);
    assert_eq!(made[0], [vec![id(0), id(1), id(2)]]);
    assert_eq!(made[3], [vec![id(9), id(10), id(11)]]);
    assert_eq!(net.intersections()[0].connection_count(), 12);
}

#[test]
fn a_lane_through_runs_straight_on_for_its_lead_in_and_lead_out() {
    let (mut net, [east, north, ..]) = crossroads([3.5; 4], 0.0);
    // East's turn right, into the north road: its third connection.
    let x = IntersectionId(0);
    net.intersection_mut(x).shape(vec![ConnectionId(2)], 3.0, 2.0);
    let c = compile(&net).unwrap();
    let geometry = c.sim_network().lane(through(&c, east, north)).geometry();
    let points: Vec<DVec2> = geometry.centerline().collect();
    let n = points.len();
    // Coming in westward along its lane, 1.75 m south of the road's path, and
    // going out northward, 1.75 m west of the north road's.
    let (start, end) = (DVec2::new(10.0, -1.75), DVec2::new(-1.75, 10.0));
    assert!(points[0].distance(start) < 1e-9 && points[n - 1].distance(end) < 1e-9);
    assert!(
        points[1].distance(start + DVec2::new(-3.0, 0.0)) < 1e-9,
        "{:?}",
        points[1]
    );
    assert!(
        points[n - 2].distance(end - DVec2::new(0.0, 2.0)) < 1e-9,
        "{:?}",
        points[n - 2]
    );
    // And a connection it doesn't have is refused.
    net.intersection_mut(x).shape(vec![ConnectionId(12)], 1.0, 0.0);
    let error = compile(&net).expect_err("there's no 13th").to_string();
    assert!(error.contains("12 connections"), "{error}");
}

#[test]
fn a_lane_through_tapers_from_its_lane_in_s_width_to_its_lane_out_s() {
    let (net, [east, _, west, _]) = crossroads([3.0, 3.5, 4.0, 3.5], 0.0);
    let c = compile(&net).unwrap();
    let geometry = c.sim_network().lane(through(&c, east, west)).geometry();
    let widths = geometry.half_widths();
    assert_eq!(widths[0], [1.5, 1.5]);
    assert_eq!(widths[widths.len() - 1], [2.0, 2.0]);
    // Linearly between, by distance along it: along the curve, which its
    // chords' lengths differ from by a little.
    let s: Vec<f64> = geometry.vertex_s().collect();
    let middle = s.partition_point(|&s| s < 0.5 * geometry.length());
    let expected = 1.5 + 0.5 * s[middle] / geometry.length();
    assert!(
        (widths[middle][0] - expected).abs() < 1e-4,
        "{:?}",
        widths[middle]
    );
}

#[test]
fn traffic_crosses_a_crossroads_from_every_way_without_anyone_overlapping() {
    let (net, roads) = crossroads([3.5; 4], 0.0);
    let c = compile(&net).unwrap();
    let mut sim = c.simulate();
    for (k, &road) in roads.iter().enumerate() {
        for i in 0..4 {
            // Coming in, at random at the crossroads.
            let at = c.place(road, 1, 95.0 - 20.0 * i as f64, kmh(40.0)).unwrap();
            let at = Placement { route: Route::random((4 * k + i) as u64), ..at };
            sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        }
    }
    run(&mut sim, 60.0);
    assert_eq!(
        sim.vehicles().count(),
        0,
        "everybody gets through and leaves"
    );
}

#[test]
fn an_intersection_is_drawn_as_its_roads_mouths_joined_by_curbs() {
    let (net, _) = crossroads([3.5; 4], 0.0);
    let drawn = render(&net, 0.01).unwrap();
    let [surface] = &drawn.intersections[..] else {
        panic!("one intersection")
    };
    // Around the four mouths, each 7 m across 10 m out, and the curbs
    // between, all within the square they span, and the curbs, within the
    // mouths' corners' distance from the centre.
    assert!(surface.len() > 8);
    assert!(surface.iter().all(|p| p.x.abs() <= 10.0 + 1e-9 && p.y.abs() <= 10.0 + 1e-9));
    for corner in [DVec2::new(10.0, 3.5), DVec2::new(-3.5, -10.0)] {
        assert!(
            surface.iter().any(|p| p.distance(corner) < 1e-9),
            "{corner}"
        );
    }
    let curbs = drawn.markings.iter().filter(|m| {
        m.style == traffic_network::MarkingStyle::Edge && m.points.iter().all(|p| p.length() < 10.7)
    });
    assert_eq!(curbs.count(), 4);
}

#[test]
fn a_gap_between_a_road_s_lanes_is_closed_across_its_mouth() {
    let (net, _) = crossroads([3.5; 4], 2.0);
    let drawn = render(&net, 0.01).unwrap();
    // Across each mouth, from one lane's inner edge to the other's.
    let across: Vec<_> = drawn
        .markings
        .iter()
        .filter(|m| m.style == traffic_network::MarkingStyle::Edge && m.points.len() == 2)
        .filter(|m| m.points.iter().all(|p| (p.length() - 10.0).abs() < 0.1))
        .collect();
    assert_eq!(across.len(), 4);
    for line in across {
        assert!((line.points[0].distance(line.points[1]) - 2.0).abs() < 1e-9);
    }
    // And none where the lanes touch.
    let (net, _) = crossroads([3.5; 4], 0.0);
    let drawn = render(&net, 0.01).unwrap();
    let short = drawn
        .markings
        .iter()
        .filter(|m| m.points.len() == 2 && m.points.iter().all(|p| p.length() < 10.1));
    assert_eq!(short.count(), 0);
}

#[test]
fn an_intersection_that_can_t_be_built_says_why() {
    // What the error says, and how the intersection is built.
    type Case = (&'static str, fn(&mut Network, [RoadId; 4]));
    let cases: [Case; 4] = [
        ("isn't one of its roads", |net, [a, b, c, _]| {
            let x = net.add_intersection(vec![a, b]);
            net.intersection_mut(x).add_lanes(c, vec![vec![0]]);
        }),
        ("lanes coming in", |net, [a, b, ..]| {
            let x = net.add_intersection(vec![a, b]);
            net.intersection_mut(x).add_lanes(a, vec![vec![1], vec![1]]);
        }),
        ("exits", |net, [a, b, ..]| {
            let x = net.add_intersection(vec![a, b]);
            net.intersection_mut(x).add_lanes(a, vec![vec![2]]);
        }),
        ("goes nowhere", |net, [a, b, ..]| {
            let x = net.add_intersection(vec![a, b]);
            net.intersection_mut(x).add_lanes(a, vec![vec![1]]);
        }),
    ];
    for (expected, build) in cases {
        // Four roads out from the centre, as at a crossroads, but no
        // intersection yet.
        let (crossroads, roads) = crossroads([3.5; 4], 0.0);
        let mut net = Network::new(Side::Left);
        for road in crossroads.roads() {
            net.add_road(road.clone());
        }
        build(&mut net, roads);
        let error = compile(&net).expect_err("it fails").to_string();
        assert!(error.contains(expected), "{expected}: {error}");
    }
    // A road with both ends about as near the others'.
    let mut net = Network::new(Side::Left);
    let road = |net: &mut Network, from: DVec2, to: DVec2| {
        net.add_road(Road {
            path: Path::new(from).line_to(to),
            speed_limit: kmh(50.0),
            forward: vec![RoadLane::new(0.0, 3.5)],
            reverse: vec![],
        })
    };
    let a = road(&mut net, DVec2::new(0.0, 0.0), DVec2::new(100.0, 0.0));
    let b = road(&mut net, DVec2::new(50.0, 10.0), DVec2::new(50.0, 100.0));
    net.add_intersection(vec![a, b]);
    let error = compile(&net).expect_err("it fails").to_string();
    assert!(error.contains("neither end"), "{error}");
}
