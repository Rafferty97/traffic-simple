//! Where roads end and intersections take them over: ends skewed from
//! square, stop lines set back from them, and lanes through running out into
//! the lanes they join.

use glam::DVec2;
use traffic_network::{
    CentreLines, ConnectionId, IntersectionId, Leads, MarkingStyle, Network, Path, Road, RoadId,
    RoadLane, Sign, Skew, kmh, render,
};
use traffic_sim::{BarrierKind, Driver, Placement, Route, Side, VehicleSpec};

mod common;
use common::{compiled, crossroads, out, run, through, warnings};

/// A road's connections from crossroads arm `k`: left, straight on and right.
fn from(k: u32) -> [ConnectionId; 3] {
    [0, 1, 2].map(|i| ConnectionId(3 * k + i))
}

fn near(a: DVec2, b: DVec2) -> bool {
    a.distance(b) < 1e-6
}

#[test]
fn a_skewed_end_ends_each_lane_where_its_line_crosses_the_lane_s_centre() {
    // East from the origin, two lanes forward and one back, its end skewed
    // 30° counterclockwise: the line through (100, 0) running (-sin, cos).
    let skew = 30f64.to_radians();
    let mut net = Network::new(Side::Left);
    let road = net.add_road(Road {
        path: Path::new(DVec2::ZERO).line_to(DVec2::new(100.0, 0.0)),
        speed_limit: kmh(50.0),
        skew: Skew { start: 0.0, end: skew },
        buffers: vec![],
        forward: vec![RoadLane::new(1.75, 3.5), RoadLane::new(5.25, 3.5)],
        reverse: vec![RoadLane::new(-1.75, 3.5)],
    });
    let c = compiled(&net);
    let sim = c.sim_network();
    let geometry = |lane: usize| sim.lane(c.lanes(road, lane)[0]).geometry();
    let crossing = |t: f64| DVec2::new(100.0 - t * skew.tan(), t);
    // Each forward lane ends where the line crosses its centre, the left one
    // further back; the reverse lane starts beyond the path's end, run on to
    // the line.
    for (lane, t) in [(0, 1.75), (1, 5.25)] {
        let end = geometry(lane).centerline().last().unwrap();
        assert!(near(end, crossing(t)), "lane {lane} ends at {end}");
    }
    let start = geometry(2).centerline().next().unwrap();
    assert!(
        near(start, crossing(-1.75)),
        "the reverse lane starts at {start}"
    );
    // The forward lanes are side by side until the left one ends.
    let beside = sim.lane(c.lanes(road, 0)[0]).adj(Side::Left).unwrap();
    assert!(
        (beside.until - crossing(5.25).x).abs() < 1e-6,
        "{}",
        beside.until
    );
}

#[test]
fn a_stop_line_set_back_ends_the_lanes_coming_in_there_and_starts_their_lanes_through() {
    let (mut net, [east, _, west, _]) = crossroads([3.5; 4], 0.0);
    let x = net.intersection_mut(IntersectionId(0));
    x.set_back(east, 5.0);
    x.sign(from(0).to_vec(), Sign::Stop);
    let c = compiled(&net);
    let sim = c.sim_network();
    // The east road starts 10 m east of the centre, its lane coming in on its
    // south side: it now ends 5 m further out.
    let lane_in = *c.lanes(east, 1).last().unwrap();
    let end = sim.lane(lane_in).geometry().centerline().last().unwrap();
    assert!(near(end, DVec2::new(15.0, -1.75)), "it ends at {end}");
    // The lane through straight on starts there, runs along the lane's line
    // to the road's end, and has the stop line at its start.
    let straight = sim.lane(through(&c, east, west));
    let points: Vec<DVec2> = straight.geometry().centerline().collect();
    assert!(near(points[0], DVec2::new(15.0, -1.75)));
    assert!(
        points.iter().any(|&p| near(p, DVec2::new(10.0, -1.75))),
        "{points:?}"
    );
    let [stop] = straight.barriers() else {
        panic!("one barrier")
    };
    assert_eq!((stop.s, stop.kind), (0.0, BarrierKind::Stop));
    // The lane going out still starts at the road's end.
    let lane_out = c.lanes(east, 0)[0];
    let start = sim.lane(lane_out).geometry().centerline().next().unwrap();
    assert!(near(start, DVec2::new(10.0, 1.75)));
    // The stop line is given along the line, traffic from the east coming to
    // it from its right, where it is painted.
    let drawn = render(&net, 0.01).unwrap();
    let line = drawn
        .markings
        .iter()
        .find(|m| m.style == MarkingStyle::Stop && m.points[0].x > 10.0)
        .expect("the east road's stop line");
    assert!(
        line.points.iter().all(|p| (p.x - 15.0).abs() < 1e-9),
        "{:?}",
        line.points
    );
    let along = line.points[line.points.len() - 1] - line.points[0];
    assert!(along.perp().x < 0.0, "traffic comes from its right");
}

#[test]
fn lanes_through_run_out_into_their_lane_out_which_starts_at_the_furthest() {
    // Into the east road's lane going out: the north road's left turn, the
    // west road's straight on and the south road's right turn, running out
    // 2 m, 6 m and not at all.
    let (mut net, [east, north, west, south]) = crossroads([3.5; 4], 0.0);
    let x = net.intersection_mut(IntersectionId(0));
    let run = |run_out: f64| Leads { run_out, ..Leads::default() };
    x.shape(vec![from(1)[0]], run(2.0));
    x.shape(vec![from(2)[1]], run(6.0));
    let c = compiled(&net);
    let sim = c.sim_network();
    let lane_out = c.lanes(east, 0)[0];
    let start = sim.lane(lane_out).geometry().centerline().next().unwrap();
    assert!(near(start, DVec2::new(16.0, 1.75)), "it starts at {start}");
    // Each joins it where it runs out to, and goes on along its line to where
    // it starts.
    for (from, joins) in [(north, 12.0), (west, 16.0), (south, 10.0)] {
        let points: Vec<DVec2> =
            sim.lane(through(&c, from, east)).geometry().centerline().collect();
        assert!(near(*points.last().unwrap(), start));
        assert!(
            points.iter().any(|&p| near(p, DVec2::new(joins, 1.75))),
            "{points:?}"
        );
        let along: Vec<_> = points.iter().filter(|p| p.x >= joins - 1e-9).collect();
        assert!(along.iter().all(|p| (p.y - 1.75).abs() < 1e-9), "{along:?}");
    }
}

/// The test crossroads (see [`crossroads`]), its east road's start skewed
/// `skew`.
fn skewed_crossroads(skew: f64) -> (Network, [RoadId; 4]) {
    let mut net = Network::new(Side::Left);
    let roads = [0, 1, 2, 3].map(|k| {
        net.add_road(Road {
            path: Path::new(10.0 * out(k)).line_to(110.0 * out(k)),
            speed_limit: kmh(50.0),
            skew: Skew { start: if k == 0 { skew } else { 0.0 }, end: 0.0 },
            buffers: vec![],
            forward: vec![RoadLane::new(1.75, 3.5)],
            reverse: vec![RoadLane::new(-1.75, 3.5)],
        })
    });
    let x = net.add_intersection(roads.to_vec());
    for &road in &roads {
        net.intersection_mut(x).add_lanes(road, vec![vec![0, 1, 2]]);
    }
    (net, roads)
}

#[test]
fn a_skewed_stop_line_is_its_barriers_line_and_drawn_along_it() {
    // The east road's start skewed 20°, its stop line set back 3 m: lines
    // running (-sin, cos) at 20°, through (13, 0).
    let skew = 20f64.to_radians();
    let (mut net, roads) = skewed_crossroads(skew);
    let [east, _, west, _] = roads;
    let x = net.intersection_mut(IntersectionId(0));
    x.set_back(east, 3.0);
    x.sign(from(0).to_vec(), Sign::GiveWay);
    let c = compiled(&net);
    let sim = c.sim_network();
    let normal = DVec2::new(skew.cos(), skew.sin());
    let short_of = |p: DVec2, through: DVec2| (p - through).dot(normal);
    let at_line = DVec2::new(13.0, 0.0);
    // The lane coming in ends on the line, and each of its lanes through has
    // the line for its barrier's.
    let lane_in = *c.lanes(east, 1).last().unwrap();
    let end = sim.lane(lane_in).geometry().centerline().last().unwrap();
    assert!(short_of(end, at_line).abs() < 1e-6, "it ends at {end}");
    let barrier = sim.lane(through(&c, east, west)).barriers()[0];
    let line = barrier.line.expect("its line");
    assert!(near(line.normal, normal) && short_of(line.point, at_line).abs() < 1e-9);
    // It is along the line, traffic coming to it from its right, where it is
    // painted; the road's mouth lies along its end's line, through (10, 0).
    let drawn = render(&net, 0.01).unwrap();
    let painted = (drawn.markings.iter())
        .find(|m| m.style == MarkingStyle::GiveWay && m.points[0].x > 10.0)
        .expect("the east road's give-way line");
    assert!(painted.points.iter().all(|&p| short_of(p, at_line).abs() < 1e-9));
    let along = painted.points[painted.points.len() - 1] - painted.points[0];
    assert!(
        along.perp().dot(normal) < 0.0,
        "traffic comes from its right"
    );
    // Its lane comes in heading west, along which its ends are painted.
    let heading = painted.heading.expect("a line across a lane has its heading");
    assert!(near(heading, DVec2::new(-1.0, 0.0)), "{heading}");
    let mouth = DVec2::new(10.0, 0.0);
    let on_mouth = drawn.intersections[0].iter().filter(|&&p| short_of(p, mouth).abs() < 1e-9);
    assert!(on_mouth.count() >= 2, "its mouth's corners");
    // And traffic gets through it.
    let mut sim = c.simulate();
    for (k, &road) in roads.iter().enumerate() {
        let at = c.place(road, 1, 60.0 + k as f64, kmh(40.0)).unwrap();
        let at = Placement { route: Route::random(k as u64), ..at };
        sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
    }
    run(&mut sim, 40.0);
    assert_eq!(sim.vehicles().count(), 0, "every car through and away");
}

#[test]
fn the_lines_between_lanes_coming_in_stop_at_their_stop_line_and_the_edges_run_on() {
    // Two roads of two lanes east, a gap between, the first's stop line set
    // back 5 m from its end at x = 100.
    let mut net = Network::new(Side::Left);
    let two = || vec![RoadLane::new(-1.75, 3.5), RoadLane::new(1.75, 3.5)];
    let road = |net: &mut Network, from: f64| {
        net.add_road(Road {
            path: Path::new(DVec2::new(from, 0.0)).line_to(DVec2::new(from + 100.0, 0.0)),
            speed_limit: kmh(50.0),
            skew: Skew::default(),
            buffers: vec![],
            forward: two(),
            reverse: Vec::new(),
        })
    };
    let (a, b) = (road(&mut net, 0.0), road(&mut net, 110.0));
    let x = net.add_intersection(vec![a, b]);
    net.intersection_mut(x).add_lanes(a, vec![vec![0], vec![1]]);
    net.intersection_mut(x).set_back(a, 5.0);
    let drawn = render(&net, 0.01).unwrap();
    let furthest = |style: MarkingStyle| {
        (drawn.markings.iter())
            .filter(|m| m.style == style && m.points.iter().all(|p| p.x <= 100.0 + 1e-9))
            .flat_map(|m| m.points.iter().map(|p| p.x))
            .fold(f64::MIN, f64::max)
    };
    assert!((furthest(MarkingStyle::Dashed) - 95.0).abs() < 1e-9);
    assert!((furthest(MarkingStyle::Edge) - 100.0).abs() < 1e-9);
}

#[test]
fn the_lines_between_lanes_coming_in_run_solid_before_the_line_across_them() {
    // Two roads of two lanes each way, a gap between them from x = 100 to
    // 110, every connection giving way: the lines between the lanes coming in
    // run solid for 10 m before the give-way lines by default, east into the
    // first road's end and west into the second's start; as far as asked; and
    // dashed all the way where it is 0, or where there is no line.
    let build = |signed: bool, solid: Option<f64>| {
        let mut net = Network::new(Side::Left);
        let lanes = |offsets: [f64; 2]| offsets.map(|t| RoadLane::new(t, 3.5)).to_vec();
        let road = |net: &mut Network, from: f64| {
            net.add_road(Road {
                path: Path::new(DVec2::new(from, 0.0)).line_to(DVec2::new(from + 100.0, 0.0)),
                speed_limit: kmh(50.0),
                skew: Skew::default(),
                buffers: vec![],
                forward: lanes([5.25, 1.75]),
                reverse: lanes([-5.25, -1.75]),
            })
        };
        let (a, b) = (road(&mut net, 0.0), road(&mut net, 110.0));
        let x = net.add_intersection(vec![a, b]);
        let mut connections = net.intersection_mut(x).add_lanes(a, vec![vec![0], vec![1]]);
        connections.extend(net.intersection_mut(x).add_lanes(b, vec![vec![0], vec![1]]));
        if signed {
            net.intersection_mut(x).sign(connections.concat(), Sign::GiveWay);
        }
        if let Some(meters) = solid {
            net.intersection_mut(x).solid_lines(a, meters);
            net.intersection_mut(x).solid_lines(b, meters);
        }
        render(&net, 0.01).unwrap()
    };
    // Along the line between the lanes coming in going `east`, on the first
    // road, or west, on the second, how far each style runs, as the least and
    // most x.
    let span = |drawn: &traffic_network::RenderGeometry, east: bool, style: MarkingStyle| {
        let (y, road) = if east {
            (3.5, 0.0..=100.0)
        } else {
            (-3.5, 110.0..=210.0)
        };
        let on = |p: &DVec2| (p.y - y).abs() < 1e-9 && road.contains(&p.x);
        let xs: Vec<f64> = (drawn.markings.iter())
            .filter(|m| m.style == style && m.points.iter().all(on))
            .flat_map(|m| m.points.iter().map(|p| p.x))
            .collect();
        (!xs.is_empty()).then(|| {
            (
                xs.iter().copied().fold(f64::MAX, f64::min),
                xs.iter().copied().fold(f64::MIN, f64::max),
            )
        })
    };
    let close = |a: Option<(f64, f64)>, b: (f64, f64)| {
        a.is_some_and(|(a0, a1)| (a0 - b.0).abs() < 1e-9 && (a1 - b.1).abs() < 1e-9)
    };
    // Each ends 5 cm short of its give-way line, at x = 100 or 110.
    let (east_end, west_end) = (100.0 - 0.05, 110.0 + 0.05);
    for (solid, meters) in [(None, 10.0), (Some(25.0), 25.0)] {
        let drawn = build(true, solid);
        // East: dashed from the first road's start, solid up to its end.
        assert!(close(
            span(&drawn, true, MarkingStyle::Solid),
            (east_end - meters, east_end)
        ));
        let dashed = span(&drawn, true, MarkingStyle::Dashed).unwrap();
        assert!((dashed.1 - (east_end - meters)).abs() < 1e-9, "{dashed:?}");
        // West: solid from the second road's start, where they come in.
        assert!(close(
            span(&drawn, false, MarkingStyle::Solid),
            (west_end, west_end + meters)
        ));
        let dashed = span(&drawn, false, MarkingStyle::Dashed).unwrap();
        assert!((dashed.0 - (west_end + meters)).abs() < 1e-9, "{dashed:?}");
    }
    // Dashed to the line, short of it where there is one.
    for (drawn, end) in [
        (build(true, Some(0.0)), east_end),
        (build(false, None), 100.0),
    ] {
        for east in [true, false] {
            assert_eq!(span(&drawn, east, MarkingStyle::Solid), None);
        }
        assert!(close(span(&drawn, true, MarkingStyle::Dashed), (0.0, end)));
    }
}

#[test]
fn a_centre_line_beside_a_line_across_the_lanes_coming_in_ends_just_short_of_it() {
    // The test crossroads, the east road's lane coming in giving way, its
    // stop line set back 5 m: the centre line beside it ends 5 cm short of
    // it, 15.05 m out, as it does nowhere else; and it is painted as the
    // network says centre lines are, two lines where asked.
    let (mut net, [east, ..]) = crossroads([3.5; 4], 0.0);
    let x = net.intersection_mut(IntersectionId(0));
    x.set_back(east, 5.0);
    x.sign(from(0).to_vec(), Sign::GiveWay);
    let drawn = render(&net, 0.01).unwrap();
    let nearest = |y: f64| {
        (drawn.markings.iter())
            .filter(|m| m.style == MarkingStyle::Centre)
            .flat_map(|m| m.points.iter().copied())
            .filter(|p| (p.y - y).abs() < 1e-9 && p.x > 0.0)
            .map(|p| p.x)
            .fold(f64::MAX, f64::min)
    };
    assert!((nearest(0.0) - 15.05).abs() < 1e-9, "{}", nearest(0.0));
    assert_eq!(drawn.centre_lines, CentreLines::Single);
    net.centre_lines(CentreLines::Double);
    assert_eq!(
        render(&net, 0.01).unwrap().centre_lines,
        CentreLines::Double
    );
}

#[test]
fn lines_run_solid_for_no_negative_length() {
    let (mut net, [east, ..]) = crossroads([3.5; 4], 0.0);
    net.intersection_mut(IntersectionId(0)).solid_lines(east, -1.0);
    let error = warnings(&net);
    assert!(error.contains("can't run solid for -1 m"), "{error}");
}

#[test]
fn a_centre_line_stops_at_the_stop_line_beside_it() {
    // The test crossroads, the east road's stop line set back 5 m: its centre
    // line, from 10 m out, starts 15 m out.
    let (mut net, [east, ..]) = crossroads([3.5; 4], 0.0);
    net.intersection_mut(IntersectionId(0)).set_back(east, 5.0);
    let drawn = render(&net, 0.01).unwrap();
    let nearest = (drawn.markings.iter())
        .filter(|m| m.style == MarkingStyle::Centre && m.points.iter().all(|p| p.y.abs() < 1e-9))
        .flat_map(|m| m.points.iter().map(|p| p.x))
        .filter(|&x| x > 0.0)
        .fold(f64::MAX, f64::min);
    assert!((nearest - 15.0).abs() < 1e-9, "{nearest}");
}

/// A car changing lanes as it comes up to a skewed stop line at red, as late
/// as it may: off its new lane's centreline, turning, so only its corners,
/// measured across the lane, keep it short of the line. None ever crosses it,
/// and it stops close to it.
#[test]
fn a_car_changing_lanes_up_to_a_skewed_stop_line_keeps_every_corner_short_of_it() {
    use traffic_network::{Phase, Timing};
    use traffic_sim::Light;
    // The east road brings two lanes in, the kerb lane on the inner one's
    // left as they run west, to a stop line skewed 25°, through the mouth at
    // (10, 0): the line running (-sin, cos), traffic coming to it from +x.
    let skew = 25f64.to_radians();
    let mut net = Network::new(Side::Left);
    let roads = [0, 1, 2, 3].map(|k| {
        let reverse = match k {
            0 => vec![RoadLane::new(-1.75, 3.5), RoadLane::new(-5.25, 3.5)],
            _ => vec![RoadLane::new(-1.75, 3.5)],
        };
        net.add_road(Road {
            path: Path::new(10.0 * out(k)).line_to(110.0 * out(k)),
            speed_limit: kmh(50.0),
            skew: Skew { start: if k == 0 { skew } else { 0.0 }, end: 0.0 },
            buffers: vec![],
            forward: vec![RoadLane::new(1.75, 3.5)],
            reverse,
        })
    });
    let east = roads[0];
    let x = net.add_intersection(roads.to_vec());
    let crossroads = net.intersection_mut(x);
    // From its kerb lane, left or straight on; from its inner lane, straight
    // on or right.
    let made = crossroads.add_lanes(east, vec![vec![0, 1], vec![1, 2]]);
    for &road in &roads[1..] {
        crossroads.add_lanes(road, vec![vec![0, 1, 2]]);
    }
    let auto = Timing::AUTO;
    let m = crossroads.movement(made.concat(), auto, auto);
    crossroads.signals(vec![Phase { green: vec![m], duration: 30.0 }]);
    let c = compiled(&net);
    let signal = c.movement(x, m).unwrap();
    let normal = DVec2::new(skew.cos(), skew.sin());
    let short_of = |p: DVec2| (p - DVec2::new(10.0, 0.0)).dot(normal);
    let (kerb, inner) = (2, 1);
    let mut changed = 0;
    for (from, side) in [(inner, Side::Left), (kerb, Side::Right)] {
        for k in 0..30 {
            // Its rear axle `s` along the road from the mouth, at 8 m/s.
            let s = 12.0 + 1.0 * k as f64;
            let mut sim = c.simulate();
            sim.set_light(signal, Light::Red);
            let at = c.place(east, from, s, 8.0).unwrap();
            let at = Placement { route: Route::random(1), ..at };
            let id = sim.insert(VehicleSpec::passenger_car(), Driver::default(), at);
            if sim.change_lane(id, side).is_err() {
                continue;
            }
            changed += 1;
            let mut nearest = f64::INFINITY;
            for _ in 0..30 * 20 {
                sim.step();
                let v = sim.get(id).expect("held at the line");
                let corner = v.corners().map(short_of).into_iter().fold(f64::INFINITY, f64::min);
                assert!(
                    corner >= -1e-6,
                    "from lane {from}, {s} m out: a corner {:.3} m past the line at {:.2} s",
                    -corner,
                    sim.time()
                );
                nearest = corner;
            }
            assert!(
                sim.get(id).unwrap().speed() < 0.01 && nearest < 3.0,
                "from lane {from}, {s} m out: stopped {nearest:.2} m short"
            );
        }
    }
    assert!(changed > 20, "only {changed} changes could be made");
}
