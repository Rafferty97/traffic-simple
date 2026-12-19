//! Networks with something wrong with them, as while they are being built:
//! each compiles with a warning, is drawn, and carries traffic all the same.

use traffic_network::{
    Bay, ConnectionId, Hook, IntersectionId, Leads, MovementId, Network, Path, Phase, Road, RoadId,
    RoadLane, Sign, Skew, Timing, Ways, compile, kmh, render,
};
use traffic_sim::{Driver, Placement, Route, VehicleSpec};

mod common;
use common::{crossroads, out, warnings};

/// The test crossroads' only intersection.
const X: IntersectionId = IntersectionId(0);

/// Drives cars at random into every lane nothing leads into, for a minute.
fn drive(net: &Network) {
    let mut sim = compile(net).unwrap().simulate();
    // Each entry lane, with its place among the network's lanes for a seed.
    let lanes: Vec<_> = (sim.network().lanes().zip(0u64..))
        .filter(|((_, lane), _)| lane.predecessors().is_empty())
        .map(|((id, _), i)| (id, i))
        .collect();
    for step in 0..60 * 30 {
        if step % 90 == 0 {
            for &(lane, i) in &lanes {
                let route = Route::random(step + i);
                let at = Placement { lane, s: 0.0, speed: 5.0, route };
                let _ = sim.try_insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
            }
        }
        sim.step();
    }
}

/// A road from `from` to `to` meters out along arm `k`, a lane each way.
fn arm(net: &mut Network, k: usize, from: f64, to: f64) -> RoadId {
    net.add_road(Road {
        path: Path::new(from * out(k)).line_to(to * out(k)),
        speed_limit: kmh(50.0),
        skew: Skew::default(),
        buffers: vec![],
        forward: vec![RoadLane::new(1.75, 3.5)],
        reverse: vec![RoadLane::new(-1.75, 3.5)],
    })
}

/// Its every connection in a movement with `0` to `5`, or `6` to `11`.
fn two_movements(net: &mut Network) {
    let x = net.intersection_mut(X);
    for m in 0..2 {
        let connections = (6 * m..6 * m + 6).map(ConnectionId).collect();
        x.movement(connections, Timing::AUTO, Timing::AUTO);
    }
}

#[test]
fn what_is_wrong_is_warned_of_and_the_rest_drawn_and_driven_on() {
    // What the warning says, and what is done wrong to the crossroads.
    type Case = (&'static str, fn(&mut Network, [RoadId; 4]));
    let cases: &[Case] = &[
        ("goes nowhere", |net, _| {
            net.intersection_mut(X).lanes.remove(0);
        }),
        ("fewer than two roads", |net, [east, ..]| {
            net.add_intersection(vec![east]);
        }),
        ("at the same end", |net, [east, north, ..]| {
            let x = net.add_intersection(vec![east, north]);
            net.intersection_mut(x).add_lanes(east, vec![vec![0]]);
            net.intersection_mut(x).add_lanes(north, vec![vec![0]]);
        }),
        ("is cut away", |net, _| {
            // A road 8 m long between two intersections, both running 6 m out
            // into it, and one's stop line 4 m back along it.
            let (a, b) = (arm(net, 0, 130.0, 138.0), arm(net, 0, 150.0, 200.0));
            let east = net.road_id(0).unwrap();
            let x = net.add_intersection(vec![east, a]);
            let intersection = net.intersection_mut(x);
            let made = intersection.add_lanes(east, vec![vec![0]]);
            intersection.add_lanes(a, vec![vec![0]]);
            let run_out = Leads { run_out: 6.0, ..Leads::default() };
            intersection.shape(made[0].clone(), run_out);
            let x = net.add_intersection(vec![a, b]);
            let intersection = net.intersection_mut(x);
            intersection.add_lanes(a, vec![vec![0]]);
            let made = intersection.add_lanes(b, vec![vec![0]]);
            intersection.set_back(a, 4.0);
            intersection.sign(vec![ConnectionId(0)], Sign::Stop);
            intersection.shape(made[0].clone(), run_out);
        }),
        ("within 80° of square", |net, _| {
            let road = net.roads()[0].clone();
            let id = net.add_road(Road { skew: Skew { start: 1.5, end: f64::NAN }, ..road });
            net.keep_clear(id, 10.0, 20.0, traffic_network::Direction::Both);
        }),
        ("set back 500 m", |net, [east, ..]| {
            net.intersection_mut(X).set_back(east, 500.0);
        }),
        ("a run out of -1 m", |net, _| {
            let leads = Leads { run_out: -1.0, ..Leads::default() };
            net.intersection_mut(X).shape(vec![ConnectionId(0)], leads);
        }),
        ("conflicts with none", |net, _| {
            let left = vec![ConnectionId(0)];
            net.intersection_mut(X).unprotected(left, vec![ConnectionId(6)]);
        }),
        ("no phases", |net, _| two_movements(net)),
        ("movements 0 and 1 conflict", |net, _| {
            two_movements(net);
            let green = vec![MovementId(0), MovementId(1)];
            net.intersection_mut(X).signals(vec![Phase { green, duration: 20.0 }]);
        }),
        ("it has 2 movements, not 3", |net, _| {
            two_movements(net);
            let phase = |m| Phase { green: vec![MovementId(m)], duration: 20.0 };
            net.intersection_mut(X).signals(vec![phase(0), phase(1), phase(2)]);
        }),
        ("waits for movement 2", |net, _| {
            two_movements(net);
            let phase = |m| Phase { green: vec![MovementId(m)], duration: 20.0 };
            let x = net.intersection_mut(X);
            x.signals(vec![phase(0), phase(1)]);
            let bay = Bay { over: 3.6, from: 6.0, to: 13.0 };
            let turn = vec![ConnectionId(2)];
            x.hook(turn, Hook { wait_for: MovementId(2), bay });
        }),
        ("lanes coming in, not 2, for arrows", |net, [east, ..]| {
            let ahead = Some(Ways { straight: true, ..Ways::default() });
            net.intersection_mut(X).arrows(east, vec![ahead, ahead]);
        }),
        ("12 connections, not 13", |net, _| {
            net.intersection_mut(X).sign(vec![ConnectionId(12)], Sign::Stop);
            net.intersection_mut(X).turn_on_red(vec![ConnectionId(12)]);
            net.intersection_mut(X).unprotected(vec![ConnectionId(12)], vec![]);
        }),
    ];
    for (expected, spoil) in cases {
        let (mut net, roads) = crossroads([3.5; 4], 0.0);
        spoil(&mut net, roads);
        let warned = warnings(&net);
        assert!(warned.contains(expected), "{expected}: {warned:?}");
        render(&net, 0.01).unwrap();
        drive(&net);
    }
}

#[test]
fn movements_in_conflict_but_green_together_go_green() {
    let (mut net, _) = crossroads([3.5; 4], 0.0);
    two_movements(&mut net);
    let green = vec![MovementId(0), MovementId(1)];
    net.intersection_mut(X).signals(vec![Phase { green, duration: 20.0 }]);
    let c = compile(&net).unwrap();
    let mut sim = c.simulate();
    sim.step();
    for m in [0, 1] {
        let movement = c.movement(X, MovementId(m)).unwrap();
        assert_eq!(sim.light(movement).light, traffic_sim::Light::Green);
    }
}
