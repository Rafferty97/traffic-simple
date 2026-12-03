//! Traffic across joins and where roads overlap: round a ring of two roads,
//! through two roads merging into one and forking again, nobody overlapping
//! anybody, and across a road at another grade, as if it weren't there.

use glam::DVec2;
use traffic_network::{Compiled, Network, Path, Road, RoadId, RoadLane, Station, compile, kmh};
use traffic_sim::{Driver, Side, Simulation, VehicleSpec};

mod common;
use common::{compiled, run};

fn p(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

fn one_lane(net: &mut Network, path: Path) -> RoadId {
    net.add_road(Road {
        path,
        speed_limit: kmh(60.0),
        skew: Default::default(),
        buffers: vec![],
        forward: vec![RoadLane::new(0.0, 3.5)],
        reverse: vec![],
    })
}

fn insert(sim: &mut Simulation, compiled: &Compiled, road: RoadId, s: f64) {
    let at = compiled.place(road, 0, s, kmh(50.0)).unwrap();
    sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
}

#[test]
fn traffic_goes_round_a_ring_of_two_roads() {
    // Half a turn clockwise from the east, and half from the west, of radius
    // 80: a loop needs at least two lanes.
    let half = |from: DVec2| Path::new(from).arc_to(DVec2::ZERO, -std::f64::consts::PI);
    let mut net = Network::new(Side::Left);
    let east = one_lane(&mut net, half(p(80.0, 0.0)));
    let west = one_lane(&mut net, half(p(-80.0, 0.0)));
    net.join(east, west);
    net.join(west, east);
    let compiled = compiled(&net);
    let mut sim = compiled.simulate();
    let length = 80.0 * std::f64::consts::PI;
    for i in 0..20 {
        let s = 25.0 * i as f64;
        match s < length {
            true => insert(&mut sim, &compiled, east, s),
            false => insert(&mut sim, &compiled, west, s - length),
        }
    }
    run(&mut sim, 60.0);
    assert_eq!(sim.vehicles().count(), 20, "nobody leaves a ring");
    assert!(
        sim.vehicles().all(|(_, v)| v.speed() > 1.0),
        "and everybody keeps going"
    );
}

#[test]
fn two_lanes_split_anywhere_along_a_curve_still_start_and_end_side_by_side() {
    let lanes = || vec![RoadLane::new(-1.75, 3.5), RoadLane::new(-5.25, 3.5)];
    for r in [100.0, 20.0, 10.0] {
        // A quarter turn of radius `r`, near enough, between two straights.
        let k = 0.5523 * r;
        let path = Path::new(p(0.0, 0.0))
            .line_to(p(100.0, 0.0))
            .cubic_to(p(100.0 + k, 0.0), p(100.0 + r, r - k), p(100.0 + r, r))
            .line_to(p(100.0 + r, 100.0 + r));
        // From a metre before the curve to past its end, 2,000 splits, some
        // falling just past where it starts, and some just short of where the
        // whole path would be sampled.
        let (from, to) = (99.0, 101.0 + 1.6 * r);
        for i in 0..2000 {
            let split = from + (to - from) * i as f64 / 2000.0;
            let mut net = Network::new(Side::Left);
            let mut road = |path: Path| {
                net.add_road(Road {
                    path,
                    speed_limit: kmh(60.0),
                    skew: Default::default(),
                    buffers: vec![],
                    forward: lanes(),
                    reverse: vec![],
                })
            };
            let first = road(path.slice(0.0, split));
            let second = road(path.slice(split, path.length()));
            net.join(first, second);
            if let Err(error) = compile(&net) {
                panic!("radius {r} m, split at {split} m: {error}");
            }
        }
    }
}

/// Two one-lane roads 60 m apart, curving together over 150 m to meet end on
/// and merge into one, which forks again 200 m on: the roads joining one in
/// common, and the branches forking from it, are cut where their lanes start
/// or stop overlapping.
fn merging_and_forking() -> (Network, [RoadId; 4]) {
    let mut net = Network::new(Side::Left);
    // North of the merged road, `side` 1, or south, -1.
    let approach = |side: f64| Path::new(p(0.0, 30.0 * side)).line_to(p(150.0, 30.0 * side));
    let curve_in = |side: f64| {
        let out = 30.0 * side;
        Path::new(p(150.0, out)).cubic_to(p(225.0, out), p(225.0, 0.0), p(300.0, 0.0))
    };
    let branch = |side: f64| {
        let out = 30.0 * side;
        Path::new(p(500.0, 0.0)).cubic_to(p(575.0, 0.0), p(625.0, out), p(700.0, out))
    };
    let north = one_lane(&mut net, approach(1.0));
    let south = one_lane(&mut net, approach(-1.0));
    let north_in = one_lane(&mut net, curve_in(1.0));
    let south_in = one_lane(&mut net, curve_in(-1.0));
    let merged = one_lane(&mut net, Path::new(p(300.0, 0.0)).line_to(p(500.0, 0.0)));
    let left = one_lane(&mut net, branch(1.0));
    let right = one_lane(&mut net, branch(-1.0));
    net.join(north, north_in);
    net.join(south, south_in);
    net.join(north_in, merged);
    net.join(south_in, merged);
    net.join(merged, left);
    net.join(merged, right);
    (net, [north, south, north_in, left])
}

#[test]
fn roads_merging_are_cut_where_their_lanes_start_to_overlap() {
    let (net, [_, _, north_in, left]) = merging_and_forking();
    let compiled = compiled(&net);
    let sim = compiled.sim_network();
    let geometry = |lane| sim.lane(lane).geometry();
    let pieces = compiled.lanes(north_in, 0);
    assert_eq!(pieces.len(), 2, "cut once, where it starts to overlap");
    let south_in = net.road_id(3).unwrap();
    let theirs = compiled.lanes(south_in, 0);
    assert_eq!(theirs.len(), 2);
    // The first pieces are apart, and the second overlap from about their
    // starts.
    for &other in &theirs {
        assert_eq!(geometry(pieces[0]).overlap(geometry(other)), None);
    }
    let [on_mine, _] = geometry(pieces[1]).overlap(geometry(theirs[1])).unwrap();
    assert!(
        on_mine.start < 0.5,
        "overlapping from {} m in",
        on_mine.start
    );
    // The branches of the fork are cut where they part.
    let branch = compiled.lanes(left, 0);
    assert_eq!(branch.len(), 2, "cut once, where it stops overlapping");
    let right = net.road_id(6).unwrap();
    for &other in &compiled.lanes(right, 0) {
        assert_eq!(geometry(branch[1]).overlap(geometry(other)), None);
    }
}

#[test]
fn traffic_merges_from_two_roads_and_forks_again() {
    let (net, [north, south, ..]) = merging_and_forking();
    let compiled = compiled(&net);
    let mut sim = compiled.simulate();
    // Arriving side by side, so they have to take turns.
    for i in 0..6 {
        insert(&mut sim, &compiled, north, 10.0 + 20.0 * i as f64);
        insert(&mut sim, &compiled, south, 10.0 + 20.0 * i as f64);
    }
    run(&mut sim, 90.0);
    assert_eq!(
        sim.vehicles().count(),
        0,
        "everybody gets through and leaves"
    );
}

#[test]
fn traffic_crosses_a_road_at_another_grade_as_if_it_werent_there() {
    // A road east, and one north over it, as a bridge, neither joined to the
    // other or to anything in common.
    let mut net = Network::new(Side::Left);
    let east = one_lane(&mut net, Path::new(p(0.0, 0.0)).line_to(p(200.0, 0.0)));
    let north = one_lane(
        &mut net,
        Path::new(p(100.0, -100.0)).line_to(p(100.0, 100.0)),
    );
    let compiled = compiled(&net);
    assert_eq!(compiled.lanes(east, 0).len(), 1, "not cut");
    assert!(compiled.sim_network().declared_overlaps().is_empty());
    let mut sim = compiled.simulate();
    // Timed to reach the crossing together.
    insert(&mut sim, &compiled, east, 40.0);
    insert(&mut sim, &compiled, north, 40.0);
    for _ in 0..30 * 10 {
        sim.step();
        for (id, v) in sim.vehicles() {
            assert!(v.speed() > kmh(45.0), "{id:?} slowed to {} m/s", v.speed());
        }
    }
}

#[test]
fn roads_declared_to_overlap_are_cut_and_related_where_they_do() {
    // A road east, and beside it another that swerves in over its lane and
    // back out, joined to nothing in common.
    let roads = |declared: bool| {
        let mut net = Network::new(Side::Left);
        let east = one_lane(&mut net, Path::new(p(0.0, 0.0)).line_to(p(300.0, 0.0)));
        let swerve = Path::new(p(0.0, -6.0))
            .line_to(p(50.0, -6.0))
            .cubic_to(p(100.0, -6.0), p(100.0, -2.0), p(150.0, -2.0))
            .cubic_to(p(200.0, -2.0), p(200.0, -6.0), p(250.0, -6.0))
            .line_to(p(300.0, -6.0));
        let beside = one_lane(&mut net, swerve);
        if declared {
            net.overlap(east, beside);
        }
        (compiled(&net), east, beside)
    };
    let (apart, east, _) = roads(false);
    assert_eq!(apart.lanes(east, 0).len(), 1);
    assert!(apart.sim_network().declared_overlaps().is_empty());

    let (related, east, beside) = roads(true);
    let (mine, theirs) = (related.lanes(east, 0), related.lanes(beside, 0));
    assert_eq!((mine.len(), theirs.len()), (3, 3), "cut in and out");
    let declared = related.sim_network().declared_overlaps();
    let pair = |a, b| declared.contains(&[a, b]) || declared.contains(&[b, a]);
    assert!(pair(mine[1], theirs[1]), "{declared:?}");
}

/// A two-lane road whose outer lane eases in over the inner from 150 m to
/// 230 m, the two running on as one lane: the road and the one after.
fn two_into_one(dropped: bool) -> (Network, RoadId, RoadId) {
    let mut net = Network::new(Side::Left);
    let outer = RoadLane {
        dropped,
        ..RoadLane::through(vec![
            Station::new(150.0, -5.25, 3.5),
            Station::new(230.0, -1.75, 3.5),
        ])
    };
    let two = net.add_road(Road {
        path: Path::new(p(0.0, 0.0)).line_to(p(250.0, 0.0)),
        speed_limit: kmh(60.0),
        skew: Default::default(),
        buffers: vec![],
        forward: vec![RoadLane::new(-1.75, 3.5), outer],
        reverse: vec![],
    });
    let one = net.add_road(Road {
        path: Path::new(p(250.0, 0.0)).line_to(p(450.0, 0.0)),
        speed_limit: kmh(60.0),
        skew: Default::default(),
        buffers: vec![],
        forward: vec![RoadLane::new(-1.75, 3.5)],
        reverse: vec![],
    });
    net.join(two, one);
    (net, two, one)
}

#[test]
fn traffic_zips_from_two_lanes_into_one_where_one_eases_in_over_the_other() {
    let (net, two, _) = two_into_one(false);
    let compiled = compiled(&net);
    let mut sim = compiled.simulate();
    // Side by side, so they have to take turns.
    for i in 0..7 {
        for lane in [0, 1] {
            let at = compiled.place(two, lane, 10.0 + 20.0 * i as f64, kmh(50.0)).unwrap();
            sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        }
    }
    run(&mut sim, 90.0);
    assert_eq!(
        sim.vehicles().count(),
        0,
        "everybody gets through and leaves"
    );
}

#[test]
fn drivers_on_a_dropped_lane_change_out_of_it_before_its_taper() {
    let (net, two, one) = two_into_one(true);
    let compiled = compiled(&net);
    let mut sim = compiled.simulate();
    let destination = sim.add_destination(&compiled.lanes(one, 0));
    // In the lane that drops, all with room to change out of it but the
    // last, 40 m short of the taper, where a change at 50 km/h takes 55 m.
    let mut insert = |s: f64| {
        let mut at = compiled.place(two, 1, s, kmh(50.0)).unwrap();
        at.route = traffic_sim::Route::to(destination);
        sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at)
    };
    for i in 0..4 {
        insert(10.0 + 20.0 * i as f64);
    }
    let late = insert(110.0);
    let taper = compiled.lanes(two, 1)[1];
    let mut through = false;
    for _ in 0..30 * 40 {
        sim.step();
        for (id, v) in sim.vehicles() {
            match id == late {
                true => through |= v.lane() == taper,
                false => assert_ne!(v.lane(), taper, "{id:?} went into the taper"),
            }
        }
    }
    assert!(through, "too late to change, it goes through the taper");
    assert_eq!(
        sim.vehicles().count(),
        0,
        "everybody gets through and leaves"
    );
}

#[test]
fn each_lane_says_whether_vehicles_may_change_into_its_neighbours() {
    // Two lanes each way. Forward, the inner lane (left of the path) may not
    // change right into the outer one; in reverse, where left and right are
    // as those lanes run, the outer lane may not change left into the inner.
    let mut net = Network::new(Side::Right);
    let road = net.add_road(Road {
        path: Path::new(p(0.0, 0.0)).line_to(p(200.0, 0.0)),
        speed_limit: kmh(60.0),
        skew: Default::default(),
        buffers: vec![],
        forward: vec![
            RoadLane::new(-1.75, 3.5).changing(true, false),
            RoadLane::new(-5.25, 3.5),
        ],
        reverse: vec![
            RoadLane::new(1.75, 3.5),
            RoadLane::new(5.25, 3.5).changing(false, true),
        ],
    });
    let c = compiled(&net);
    let sim = c.sim_network();
    let lane = |i: usize| sim.lane(c.lanes(road, i)[0]);
    let may = |i: usize, side: Side| lane(i).adj(side).map(|n| n.can_change);
    // Forward, the inner lane is on the outer one's left as they run.
    assert_eq!(may(0, Side::Right), Some(false));
    assert_eq!(may(1, Side::Left), Some(true));
    // In reverse, the outer lane is on the inner one's right as they run.
    assert_eq!(may(3, Side::Left), Some(false));
    assert_eq!(may(2, Side::Right), Some(true));
}

#[test]
fn drivers_keep_to_the_side_they_drive_on_only_on_roads_faster_than_the_network_says() {
    use traffic_sim::Keep;
    for (side, kept) in [(Side::Left, Keep::Left), (Side::Right, Keep::Right)] {
        let mut net = Network::new(side);
        let road = |net: &mut Network, y: f64, limit: f64| {
            net.add_road(Road {
                path: Path::new(p(0.0, y)).line_to(p(200.0, y)),
                speed_limit: kmh(limit),
                skew: Default::default(),
                buffers: vec![],
                forward: vec![RoadLane::new(0.0, 3.5)],
                reverse: vec![],
            })
        };
        let (fast, at, slow) = (
            road(&mut net, 0.0, 100.0),
            road(&mut net, 50.0, 80.0),
            road(&mut net, 100.0, 60.0),
        );
        let keep = |net: &Network, road: RoadId| {
            let c = compiled(net);
            c.sim_network().lane(c.lanes(road, 0)[0]).keep()
        };
        // Keeping to neither side, until the network says.
        assert_eq!(keep(&net, fast), Keep::NoPreference);
        net.keep_side_above(kmh(80.0));
        assert_eq!(keep(&net, fast), kept);
        // Above the limit only: not at it.
        assert_eq!(keep(&net, at), Keep::NoPreference);
        assert_eq!(keep(&net, slow), Keep::NoPreference);
    }
}
