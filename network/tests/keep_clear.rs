//! Keep-clear zones: stretches of a road its traffic going one way, or both,
//! keeps clear, crossing in only once there is room beyond.

use glam::DVec2;
use traffic_network::{
    Compiled, Direction, MarkingStyle, Network, Path, Road, RoadId, RoadLane, compile, kmh, render,
};
use traffic_sim::{BarrierKind, Driver, Side, VehicleSpec};

mod common;
use common::warnings;

/// A straight 300 m road east, `forward` lanes east and `reverse` west, each
/// 3.5 m wide, traffic keeping left.
fn road(forward: usize, reverse: usize) -> (Network, RoadId) {
    let mut net = Network::new(Side::Left);
    let lane = |k: usize, sign: f64| RoadLane::new(sign * (1.75 + 3.5 * k as f64), 3.5);
    let road = net.add_road(Road {
        path: Path::new(DVec2::ZERO).line_to(DVec2::new(300.0, 0.0)),
        speed_limit: kmh(50.0),
        skew: Default::default(),
        buffers: vec![],
        forward: (0..forward).map(|k| lane(k, 1.0)).collect(),
        reverse: (0..reverse).map(|k| lane(k, -1.0)).collect(),
    });
    (net, road)
}

/// The keep-clear barriers on `road`'s `lane`th lane: where each is, and how
/// long its zone.
fn zones(c: &Compiled, road: RoadId, lane: usize) -> Vec<(f64, f64)> {
    let sim = c.sim_network();
    (c.lanes(road, lane).iter())
        .flat_map(|&l| sim.lane(l).barriers())
        .filter_map(|b| match b.kind {
            BarrierKind::KeepClear { length } => Some((b.s, length)),
            _ => None,
        })
        .collect()
}

#[test]
fn each_lane_going_a_zone_s_way_starts_it_with_a_barrier_as_long_as_it() {
    let (mut net, east) = road(2, 1);
    net.keep_clear(east, 100.0, 120.0, Direction::Forward);
    let c = compile(&net).unwrap();
    let near = |(s, length): (f64, f64), want: (f64, f64)| {
        (s - want.0).abs() < 1e-6 && (length - want.1).abs() < 1e-6
    };
    for lane in [0, 1] {
        let [zone] = zones(&c, east, lane)[..] else {
            panic!("one zone")
        };
        assert!(near(zone, (100.0, 20.0)), "{zone:?}");
    }
    assert!(zones(&c, east, 2).is_empty(), "not for the way back");
    // Both ways: the lane back meets it 300 − 120 m along.
    let (mut net, east) = road(1, 1);
    net.keep_clear(east, 100.0, 120.0, Direction::Both);
    let c = compile(&net).unwrap();
    let [zone] = zones(&c, east, 1)[..] else {
        panic!("one zone")
    };
    assert!(near(zone, (180.0, 20.0)), "{zone:?}");
    // Square across the road: each lane has a vertex at each end.
    let geometry = c.sim_network().lane(c.lanes(east, 0)[0]).geometry();
    let vertices: Vec<f64> = geometry.vertex_s().collect();
    for end in [100.0, 120.0] {
        assert!(
            vertices.iter().any(|&s| (s - end).abs() < 1e-6),
            "{vertices:?}"
        );
    }
}

#[test]
fn a_zone_off_its_road_is_left_out() {
    let (mut net, east) = road(1, 0);
    net.keep_clear(east, 290.0, 310.0, Direction::Forward);
    let warned = warnings(&net);
    assert!(warned.contains("isn't along its"), "{warned}");
    assert!(
        compile(&net)
            .unwrap()
            .sim_network()
            .lanes()
            .all(|(_, l)| l.barriers().is_empty())
    );
    let marks = render(&net, 0.01).unwrap().markings;
    assert!(marks.iter().all(|m| m.style != MarkingStyle::KeepClear));
}

#[test]
fn a_zone_is_drawn_as_a_hatched_box_across_its_lanes() {
    let (mut net, east) = road(2, 1);
    net.keep_clear(east, 100.0, 120.0, Direction::Forward);
    let drawn = render(&net, 0.01).unwrap();
    let marks: Vec<_> =
        drawn.markings.iter().filter(|m| m.style == MarkingStyle::KeepClear).collect();
    // Its outline, closed round its two lanes, 0 to 7 m north, and its
    // hatches.
    let outline = marks.iter().find(|m| m.points.len() > 2).expect("an outline");
    assert_eq!(outline.points.first(), outline.points.last());
    for corner in [DVec2::new(100.0, 7.0), DVec2::new(120.0, 0.0)] {
        assert!(
            outline.points.iter().any(|p| p.distance(corner) < 1e-9),
            "{corner}"
        );
    }
    assert!(marks.len() > 5, "hatched");
}

#[test]
fn traffic_waits_short_of_a_zone_rather_than_stopping_in_it() {
    let (mut net, east) = road(1, 0);
    net.keep_clear(east, 100.0, 120.0, Direction::Forward);
    let c = compile(&net).unwrap();
    let mut sim = c.simulate();
    // A car stopped just past the zone, and others coming up behind it.
    let car = |s: f64, speed: f64| c.place(east, 0, s, speed).unwrap();
    let held = sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, car(126.0, 0.0));
    sim.hold(held);
    for s in [80.0, 60.0, 40.0, 20.0] {
        sim.insert(
            VehicleSpec::PASSENGER_CAR,
            Driver::DEFAULT,
            car(s, kmh(40.0)),
        );
    }
    for _ in 0..30 * 60 {
        sim.step();
    }
    // Nobody's body in the zone, though one would fit only partly.
    let lane = c.sim_network().lane(c.lanes(east, 0)[0]).geometry();
    for (id, v) in sim.vehicles().filter(|&(id, _)| id != held) {
        for corner in v.corners() {
            let s = lane.world_to_lane(corner).s;
            assert!(!(100.0..120.0).contains(&s), "{id:?} at {s}");
        }
    }
}
