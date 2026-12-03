//! Turn arrows on an intersection's lanes coming in: given, or inferred from
//! their connections, on every lane or only where they differ from the
//! default.

use glam::DVec2;
use traffic_network::{
    Arrow, IntersectionId, Network, Path, Road, RoadId, RoadLane, Ways, kmh, render,
};
use traffic_sim::Side;

mod common;
use common::{crossroads, out};

/// What `net` draws for arrows.
fn arrows(net: &Network) -> Vec<Arrow> {
    render(net, 0.01).unwrap().arrows
}

fn ways(arrow: &Arrow) -> (bool, bool, bool) {
    assert!(!arrow.u_turn, "no U-turn");
    (arrow.left, arrow.straight, arrow.right)
}

#[test]
fn a_lane_going_every_way_has_no_arrow_but_when_all_are_asked_for() {
    // One lane each way, each going left, straight on and right: the default
    // for a lane both left-most and right-most.
    let (mut net, _) = crossroads([3.5; 4], 0.0);
    net.intersection_mut(IntersectionId(0)).infer_all_arrows(false);
    assert!(arrows(&net).is_empty());
    net.intersection_mut(IntersectionId(0)).infer_all_arrows(true);
    let drawn = arrows(&net);
    assert_eq!(drawn.len(), 4);
    assert!(drawn.iter().all(|a| ways(a) == (true, true, true)));
    // Where each lane comes in, on its centre, heading in: the east road's
    // coming in westward, 1.75 m south of its path, its road's start 10 m
    // east of the centre.
    let east = drawn.iter().find(|a| a.pos.x > 9.0).unwrap();
    assert!(
        east.pos.distance(DVec2::new(10.0, -1.75)) < 1e-9,
        "{}",
        east.pos
    );
    // Each road end's arrows are told apart.
    let ends: std::collections::HashSet<u32> = drawn.iter().map(|a| a.end).collect();
    assert_eq!(ends.len(), 4);
    assert!((east.heading.abs() - std::f64::consts::PI).abs() < 1e-9);
}

#[test]
fn a_lane_going_fewer_ways_than_the_default_has_its_arrow() {
    let mut net = Network::new(Side::Left);
    let (crossroads, roads) = crossroads([3.5; 4], 0.0);
    for road in crossroads.roads() {
        net.add_road(road.clone());
    }
    let x = net.add_intersection(roads.to_vec());
    // The east road's lane only goes straight on; the others every way.
    for (k, &road) in roads.iter().enumerate() {
        let to = if k == 0 { vec![1] } else { vec![0, 1, 2] };
        net.intersection_mut(x).add_lanes(road, vec![to]);
    }
    net.intersection_mut(x).infer_all_arrows(false);
    let [arrow] = &arrows(&net)[..] else {
        panic!("one arrow")
    };
    assert_eq!(ways(arrow), (false, true, false));
    assert!(arrow.pos.x > 9.0);
}

#[test]
fn the_default_leaves_out_ways_no_road_goes() {
    // A T-junction: east, north and west, but no south. Driving on the left,
    // from the east, straight on is west and right is north; there is no
    // left.
    let (full, roads) = crossroads([3.5; 4], 0.0);
    let mut net = Network::new(Side::Left);
    for road in &full.roads()[..3] {
        net.add_road(road.clone());
    }
    let x = net.add_intersection(roads[..3].to_vec());
    let [east, north, west] = [roads[0], roads[1], roads[2]];
    // Exits from the left round: from the east, west then north; from the
    // north, east then west; from the west, north then east.
    net.intersection_mut(x).add_lanes(east, vec![vec![0, 1]]);
    net.intersection_mut(x).add_lanes(north, vec![vec![0, 1]]);
    net.intersection_mut(x).add_lanes(west, vec![vec![0, 1]]);
    net.intersection_mut(x).infer_arrows(east, false);
    assert!(
        arrows(&net).is_empty(),
        "straight on and right is the default from the east"
    );
    net.intersection_mut(x).infer_arrows(east, true);
    let [arrow] = &arrows(&net)[..] else {
        panic!("one arrow")
    };
    assert_eq!(ways(arrow), (false, true, true));
}

/// A crossroads keeping to `side`, two lanes each way, each road's kerb lane
/// in going to the near side or straight on, and its inner lane straight on
/// or to the far side: the default, either way.
fn two_lanes(side: Side) -> (Network, [RoadId; 4]) {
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
                RoadLane::new(sign * 1.75, 3.5),
                RoadLane::new(sign * 5.25, 3.5),
            ],
            reverse: vec![
                RoadLane::new(-sign * 1.75, 3.5),
                RoadLane::new(-sign * 5.25, 3.5),
            ],
        })
    });
    let x = net.add_intersection(roads.to_vec());
    for &road in &roads {
        net.intersection_mut(x).add_lanes(road, vec![vec![0, 2], vec![3, 5]]);
    }
    (net, roads)
}

#[test]
fn kerb_and_inner_lanes_turning_their_own_ways_are_the_default_either_side() {
    for side in [Side::Left, Side::Right] {
        let (mut net, _) = two_lanes(side);
        net.intersection_mut(IntersectionId(0)).infer_all_arrows(false);
        assert!(arrows(&net).is_empty(), "{side:?}");
        net.intersection_mut(IntersectionId(0)).infer_all_arrows(true);
        let drawn = arrows(&net);
        assert_eq!(drawn.len(), 8, "{side:?}");
        // On the east road, the kerb lane's arrow and the inner lane's: the
        // kerb lane turning to the near side.
        let east: Vec<&Arrow> = drawn.iter().filter(|a| a.pos.x > 11.0).collect();
        let kerb = east.iter().find(|a| a.pos.y.abs() > 3.5).unwrap();
        let inner = east.iter().find(|a| a.pos.y.abs() < 3.5).unwrap();
        let (near, far) = match side {
            Side::Left => ((true, true, false), (false, true, true)),
            Side::Right => ((false, true, true), (true, true, false)),
        };
        assert_eq!((ways(kerb), ways(inner)), (near, far), "{side:?}");
    }
}

#[test]
fn arrows_given_are_painted_as_given_over_those_inferred() {
    let (mut net, [east, ..]) = crossroads([3.5; 4], 0.0);
    let x = net.intersection_mut(IntersectionId(0));
    x.infer_all_arrows(true);
    x.arrows(east, vec![Some(Ways { straight: true, ..Ways::default() })]);
    let drawn = arrows(&net);
    assert_eq!(drawn.len(), 4);
    let given = drawn.iter().find(|a| a.pos.x > 9.0).unwrap();
    assert_eq!(ways(given), (false, true, false));
    // None given is none painted.
    net.intersection_mut(IntersectionId(0)).arrows(east, vec![None]);
    assert_eq!(arrows(&net).len(), 3);
}

#[test]
fn a_road_shorter_than_two_arrows_back_has_none() {
    let mut net = Network::new(Side::Left);
    let roads = [0, 1, 2, 3].map(|k| {
        net.add_road(Road {
            path: Path::new(10.0 * out(k)).line_to(24.0 * out(k)),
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
    net.intersection_mut(x).infer_all_arrows(true);
    assert!(arrows(&net).is_empty());
}

#[test]
fn a_lane_that_turns_back_has_its_arrow_its_u_turn_never_the_default() {
    let mut net = Network::new(Side::Left);
    let (crossroads, roads) = crossroads([3.5; 4], 0.0);
    for road in crossroads.roads() {
        net.add_road(road.clone());
    }
    let x = net.add_intersection(roads.to_vec());
    // The east road's lane goes every way, and back: exit 3, its own.
    for (k, &road) in roads.iter().enumerate() {
        let to = if k == 0 {
            vec![0, 1, 2, 3]
        } else {
            vec![0, 1, 2]
        };
        net.intersection_mut(x).add_lanes(road, vec![to]);
    }
    net.intersection_mut(x).infer_all_arrows(false);
    let drawn = render(&net, 0.01).unwrap();
    let [arrow] = &drawn.arrows[..] else {
        panic!("one arrow")
    };
    assert!(arrow.u_turn && arrow.left && arrow.straight && arrow.right);
    assert_eq!(drawn.drives_on, Side::Left);
}

#[test]
fn a_one_way_road_leaving_has_no_arrows_of_its_own() {
    // One way from west to east, straight through: the east road only leaves
    // the intersection, so it has no lanes coming in to mark.
    let mut net = Network::new(Side::Left);
    let road = |from: (f64, f64), to: (f64, f64)| Road {
        path: Path::new(DVec2::new(from.0, from.1)).line_to(DVec2::new(to.0, to.1)),
        speed_limit: kmh(50.0),
        skew: Default::default(),
        buffers: vec![],
        forward: vec![RoadLane::new(0.0, 3.5)],
        reverse: vec![],
    };
    let west = net.add_road(road((-100.0, 0.0), (-10.0, 0.0)));
    let east = net.add_road(road((10.0, 0.0), (100.0, 0.0)));
    let x = net.add_intersection(vec![west, east]);
    net.intersection_mut(x).add_lanes(west, vec![vec![0]]);
    net.intersection_mut(x).infer_all_arrows(true);
    let [arrow] = &arrows(&net)[..] else {
        panic!("one arrow")
    };
    assert_eq!(ways(arrow), (false, true, false));
    assert!(arrow.pos.x < 0.0, "on the west road, at {}", arrow.pos);
}

#[test]
fn a_lane_going_straight_beside_a_one_way_road_coming_in_has_its_arrow() {
    // West to east, straight through, with a one-way road coming in from the
    // north, on the left: nothing turns into it, but driving on the left the
    // left-most lane's default would turn left there, so the lane's arrow says
    // straight on only, telling drivers not to. Without that road, no arrow.
    let road = |from: (f64, f64), to: (f64, f64)| Road {
        path: Path::new(DVec2::new(from.0, from.1)).line_to(DVec2::new(to.0, to.1)),
        speed_limit: kmh(50.0),
        skew: Default::default(),
        buffers: vec![],
        forward: vec![RoadLane::new(0.0, 3.5)],
        reverse: vec![],
    };
    for one_way in [true, false] {
        let mut net = Network::new(Side::Left);
        let west = net.add_road(road((-100.0, 0.0), (-10.0, 0.0)));
        let east = net.add_road(road((10.0, 0.0), (100.0, 0.0)));
        let mut roads = vec![west, east];
        if one_way {
            roads.push(net.add_road(road((0.0, 100.0), (0.0, 10.0))));
        }
        let x = net.add_intersection(roads.clone());
        net.intersection_mut(x).add_lanes(west, vec![vec![0]]);
        if one_way {
            // Straight across, so it goes somewhere.
            net.intersection_mut(x).add_lanes(roads[2], vec![vec![0]]);
        }
        net.intersection_mut(x).infer_arrows(west, false);
        let drawn = arrows(&net);
        match one_way {
            true => {
                let [arrow] = &drawn[..] else {
                    panic!("one arrow")
                };
                assert_eq!(ways(arrow), (false, true, false));
            }
            false => assert!(drawn.is_empty(), "{} arrows", drawn.len()),
        }
    }
}
