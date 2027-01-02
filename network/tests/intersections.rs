//! Intersections: roads meeting, lanes through from each lane coming in to the
//! exits it connects to, one junction of them, and traffic crossing it.

use glam::DVec2;
use traffic_network::{
    ConnectionId, IntersectionId, Leads, Network, Path, Road, RoadId, RoadLane, Sign, kmh, render,
};
use traffic_sim::{ConflictKind, Conflicts, Driver, Placement, Route, Side, VehicleSpec};

mod common;
use common::{compiled, crossroads, out, run, through, warnings};

#[test]
fn each_lane_coming_in_runs_through_to_the_exits_it_connects_to_as_one_junction() {
    let (net, roads) = crossroads([3.5; 4], 0.0);
    let c = compiled(&net);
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
    let conflicts = Conflicts::new(sim);
    let conflict = |a, b| conflicts.between(sim, a, b).map(|c| c.kind);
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
                skew: Default::default(),
                buffers: vec![],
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
        let c = compiled(&net);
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
        let error = warnings(&net);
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
    net.intersection_mut(x).shape(
        vec![ConnectionId(2)],
        Leads { lead_in: 3.0, lead_out: 2.0, ..Leads::default() },
    );
    let c = compiled(&net);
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
    // Its lead-out, and a metre more: the curve then starts and ends 8.75 m
    // from where its lines meet, as a curve between two tangents does.
    assert!(
        points[n - 2].distance(end - DVec2::new(0.0, 3.0)) < 1e-9,
        "{:?}",
        points[n - 2]
    );
    // And a connection it doesn't have is warned of.
    net.intersection_mut(x).shape(
        vec![ConnectionId(12)],
        Leads { lead_in: 1.0, ..Leads::default() },
    );
    let error = warnings(&net);
    assert!(error.contains("12 connections"), "{error}");
}

#[test]
fn a_lane_through_tapers_from_its_lane_in_s_width_to_its_lane_out_s() {
    let (net, [east, _, west, _]) = crossroads([3.0, 3.5, 4.0, 3.5], 0.0);
    let c = compiled(&net);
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
fn turns_side_by_side_are_offsets_of_one_curve_and_never_overlap() {
    // Two lanes north into a road of three lanes east, turning right side by
    // side into its middle and inner lanes, and the kerb lane forking into
    // its kerb lane too. Each turn on its own curve, the outer one sweeps
    // wider and closes in on the inner one across the turn, overlapping it;
    // offsets of one curve, they stay a lane apart all the way.
    let mut net = Network::new(Side::Left);
    let road = |from: DVec2, to: DVec2, offsets: &[f64]| Road {
        path: Path::new(from).line_to(to),
        speed_limit: kmh(50.0),
        skew: Default::default(),
        buffers: vec![],
        forward: offsets.iter().map(|&t| RoadLane::new(t, 3.5)).collect(),
        reverse: vec![],
    };
    let p = DVec2::new;
    let south = net.add_road(road(p(0.0, -100.0), p(0.0, -12.0), &[3.5, 0.0]));
    let east = net.add_road(road(p(12.0, 0.0), p(100.0, 0.0), &[3.5, 0.0, -3.5]));
    let x = net.add_intersection(vec![south, east]);
    // Kerb lane into the kerb and middle lanes, the inner lane into the inner.
    let made = net.intersection_mut(x).add_lanes(south, vec![vec![0, 1], vec![2]]);
    let c = compiled(&net);
    let sim = c.sim_network();
    let lane = |id| c.connection(IntersectionId(0), id).unwrap();
    let (fork, outer, inner) = (lane(made[0][0]), lane(made[0][1]), lane(made[1][0]));
    let conflicts = Conflicts::new(sim);
    assert_eq!(conflicts.between(sim, outer, inner), None);
    assert_eq!(conflicts.between(sim, fork, inner), None);
    // A lane apart all the way across, to within the curves' sampling.
    let (a, b) = (sim.lane(outer).geometry(), sim.lane(inner).geometry());
    for i in 0..=100 {
        let point = a.lane_to_world(a.lane_pos(a.length() * f64::from(i) / 100.0, 0.0));
        let on = b.world_to_lane(point);
        assert!((on.t - 3.5).abs() < 1e-3, "{:.4} apart at {point}", on.t);
    }
}

#[test]
fn traffic_crosses_a_crossroads_from_every_way_without_anyone_overlapping() {
    let (net, roads) = crossroads([3.5; 4], 0.0);
    let c = compiled(&net);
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
fn an_intersection_that_can_t_be_built_as_described_says_why() {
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
        let error = warnings(&net);
        assert!(error.contains(expected), "{expected}: {error}");
    }
    // Roads only 3 m long, their two ends about as near the others', still
    // meet it at the end they run out of toward them.
    let mut net = Network::new(Side::Left);
    let roads = [0, 1, 2, 3].map(|k| {
        net.add_road(Road {
            path: Path::new(10.0 * out(k)).line_to(13.0 * out(k)),
            speed_limit: kmh(50.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![RoadLane::new(1.75, 3.5)],
            reverse: vec![RoadLane::new(-1.75, 3.5)],
        })
    });
    let x = net.add_intersection(roads.to_vec());
    for &road in &roads {
        net.intersection_mut(x).add_lanes(road, vec![vec![0, 1, 2]]);
    }
    compiled(&net);
    // A road with both ends about as near the others'.
    let mut net = Network::new(Side::Left);
    let road = |net: &mut Network, from: DVec2, to: DVec2| {
        net.add_road(Road {
            path: Path::new(from).line_to(to),
            speed_limit: kmh(50.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![RoadLane::new(0.0, 3.5)],
            reverse: vec![],
        })
    };
    let a = road(&mut net, DVec2::new(0.0, 0.0), DVec2::new(100.0, 0.0));
    let b = road(&mut net, DVec2::new(50.0, 10.0), DVec2::new(50.0, 100.0));
    net.add_intersection(vec![a, b]);
    let error = warnings(&net);
    assert!(error.contains("neither end"), "{error}");
}

/// Each vehicle's body stays within its lanes: barriers, the junction and the
/// pass check all rely on it, and the rebuilt network sizes nothing by swept
/// path, so the lanes through of the junctions the tests build must be shaped
/// generously enough for it. A car alone takes each lane through, briskly and
/// slowly, and each of its corners stays within the lane through, or the lane
/// it comes from or goes on to, or just beyond an end, where a curve's square
/// end leaves a sliver between it and the lane it meets.
#[test]
fn a_car_keeps_its_body_within_every_lane_through_it_takes() {
    keeps_within_lanes_through(90.0);
}

/// As [`a_car_keeps_its_body_within_every_lane_through_it_takes`], on the
/// stress tests' oblique crossroads, whose sharpest turns, at two and three
/// lanes each way, a body leaves by up to 0.18 m (see `docs/known-issues.md`).
#[test]
#[ignore = "known issue: bodies leave the oblique crossroads' sharpest turns"]
fn a_car_keeps_its_body_within_every_lane_through_it_takes_at_an_oblique_crossroads() {
    keeps_within_lanes_through(60.0);
    keeps_within_lanes_through(120.0);
}

/// Drives a car alone through each lane through of a signalised crossroads of
/// one to three lanes each way, its roads crossing at `degrees`, checking
/// that its body stays within its lanes.
fn keeps_within_lanes_through(degrees: f64) {
    use common::junctions::{Control, junction};
    const SEAM: f64 = 0.1;
    let car = VehicleSpec::passenger_car();
    for lanes in [1, 2, 3] {
        let angle = degrees.to_radians();
        let (net, _) = junction([lanes; 2], angle, [true; 4], Control::Signals);
        let c = compiled(&net);
        let sim_net = c.sim_network();
        let within = |lane: traffic_sim::LaneId, point: DVec2| {
            let geometry = sim_net.lane(lane).geometry();
            let pos = geometry.world_to_lane(point);
            (-SEAM..=geometry.length() + SEAM).contains(&pos.s) && geometry.between_edges(pos)
        };
        for (through, _) in common::traffic::lanes_through(&c) {
            let lane = sim_net.lane(through);
            let (before, after) = (lane.predecessors()[0], lane.successors()[0]);
            for speed in [lane.speed_limit(), 2.0] {
                let mut sim = c.simulate();
                let at = Placement { lane: through, s: 0.0, speed, route: Route::random(0) };
                let id = sim.insert(car, Driver::default(), at);
                sim.cap_speed(id, speed);
                while sim.get(id).is_some_and(|v| v.lane() == through) {
                    sim.step();
                    let Some(v) = sim.get(id) else { break };
                    for corner in v.corners() {
                        assert!(
                            [before, through, after].iter().any(|&l| within(l, corner)),
                            "{lanes} lanes at {:.0}°: on {through:?} at {speed:.1} m/s, a corner at \
                             {corner:?} is outside its lanes, {:.2} m along",
                            angle.to_degrees(),
                            v.lane_pos().s,
                        );
                    }
                }
            }
        }
    }
}

/// Lanes through side by side are neighbours where nothing holds vehicles on
/// them, as on a road with priority, and the lanes in let vehicles change
/// between them: not at lights or stop lines, nor where a driver waits to turn.
#[test]
fn lanes_through_side_by_side_are_neighbours_where_nothing_holds_vehicles_on_them() {
    use common::junctions::{all_way_stop_crossroads, priority_crossroads, signalised_crossroads};
    // How many of an intersection's lanes have a neighbour on their right,
    // none of a pair having a line.
    let pairs = |net: &Network| {
        let c = compiled(net);
        let sim = c.sim_network();
        let lanes = sim.junctions().flat_map(|(_, j)| j.lanes());
        let pairs = lanes.filter_map(|&l| Some([l, sim.lane(l).adj(Side::Right)?.lane]));
        pairs
            .inspect(|pair| assert!(pair.iter().all(|&l| sim.lane(l).barriers().is_empty())))
            .count()
    };
    let priority = priority_crossroads([2, 2], Sign::GiveWay);
    // Straight across, one pair each way along the road with priority.
    assert_eq!(pairs(&priority), 2);
    assert_eq!(pairs(&priority_crossroads([1, 1], Sign::GiveWay)), 0);
    assert_eq!(pairs(&signalised_crossroads(2)), 0);
    assert_eq!(pairs(&all_way_stop_crossroads(2)), 0);
    // Two lanes straight on, which vehicles may change between or may not.
    let straight = |change: bool| {
        let mut net = Network::new(Side::Left);
        let road = |from: f64, to: f64| Road {
            path: Path::new(DVec2::new(from, 0.0)).line_to(DVec2::new(to, 0.0)),
            speed_limit: kmh(50.0),
            skew: Default::default(),
            buffers: vec![],
            forward: [3.5, 0.0].map(|t| RoadLane::new(t, 3.5).changing(change, change)).into(),
            reverse: vec![],
        };
        let (west, east) = (
            net.add_road(road(-100.0, -12.0)),
            net.add_road(road(12.0, 100.0)),
        );
        let x = net.add_intersection(vec![west, east]);
        net.intersection_mut(x).add_lanes(west, vec![vec![0], vec![1]]);
        net
    };
    assert_eq!(pairs(&straight(true)), 1);
    assert_eq!(pairs(&straight(false)), 0);
}
