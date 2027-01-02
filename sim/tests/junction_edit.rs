//! Editing a junction under running traffic: its lanes replaced as an
//! island, as a road's are, keeping its id, its queue and its signals.

use glam::DVec2;
use traffic_sim::{
    Barrier, BarrierKind, JunctionId, Lane, LaneId, Light, Movement, MovementId, Phase, Placement,
    Route, SignalId, SignalPlan, SimNetwork, Simulation, VehicleId,
};

mod common;
use common::{DT, SAFE_BRAKING, car, overlap};

const LIMIT: f64 = 14.0;

fn p(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

/// What holds a movement at its line into the junction: nothing, its light or a
/// stop sign.
type Line = fn(MovementId) -> Option<BarrierKind>;
const OPEN: Line = |_| None;
const LIGHT: Line = |movement| Some(BarrierKind::Signal { movement, on_red: None });
const STOP: Line = |_| Some(BarrierKind::Stop);

/// A crossroads, as in `signals.rs`: lane 0 comes from the west and lane 1
/// from the south, each to a `line` at the junction 10 m from the origin;
/// connectors 2 and 3 cross it to lanes 4 and 5. Movement 0, west to east, is
/// green first, for 20 s, then movement 1; each has 4 s of amber and 2 s of
/// clearance.
///
/// Its connectors go in `junction` and its signals show `signal`'s movements,
/// where given, as an edit building it again keeps them; otherwise both are
/// new. Returns the lanes, the plan and the junction.
fn crossroads(
    net: &mut SimNetwork,
    signal: Option<SignalId>,
    junction: Option<JunctionId>,
    line: Line,
) -> (Vec<LaneId>, SignalId, JunctionId) {
    let lane = |points: &[DVec2]| Lane::new(points, 3.5, LIMIT, common::alone()).unwrap();
    let ids = net.add_lanes(
        vec![
            lane(&[p(-100.0, 0.0), p(-10.0, 0.0)]),
            lane(&[p(0.0, -100.0), p(0.0, -10.0)]),
            lane(&[p(-10.0, 0.0), p(10.0, 0.0)]),
            lane(&[p(0.0, -10.0), p(0.0, 10.0)]),
            lane(&[p(10.0, 0.0), p(100.0, 0.0)]),
            lane(&[p(0.0, 10.0), p(0.0, 100.0)]),
        ]
        .into_iter(),
    );
    for (from, to) in [(0, 2), (1, 3), (2, 4), (3, 5)] {
        net.connect(ids[from], ids[to]);
    }
    let connectors = [ids[2], ids[3]];
    let junction = match junction {
        Some(junction) => {
            net.set_junction(junction, &connectors);
            junction
        }
        None => net.add_junction(&connectors),
    };
    let signal = signal.unwrap_or_else(|| {
        let movement = |conflicts| Movement { conflicts, amber: 4.0, clearance: 2.0 };
        net.add_signal(SignalPlan {
            movements: vec![movement(0b10), movement(0b01)],
            phases: vec![
                Phase { green: 0b01, duration: 20.0 },
                Phase { green: 0b10, duration: 20.0 },
            ],
        })
    });
    for (lane, i) in [(2, 0), (3, 1)] {
        if let Some(kind) = line(signal.movement(i)) {
            net.add_barrier(ids[lane], Barrier::new(0.0, kind));
        }
    }
    (ids, signal, junction)
}

/// Builds the crossroads again under its traffic, in the same place, keeping
/// its junction and its plan, each way in to a `line`, and returns its new
/// lanes.
fn rebuild(
    sim: &mut Simulation,
    old: &[LaneId],
    signal: SignalId,
    junction: JunctionId,
    line: Line,
) -> Vec<LaneId> {
    let mut new = Vec::new();
    let edited = sim.edit_network(|net| {
        for &lane in old {
            net.remove_lane(lane);
        }
        new = crossroads(net, Some(signal), Some(junction), line).0;
    });
    assert!(edited.removed.is_empty(), "taken out: {:?}", edited.removed);
    new
}

fn at(lane: LaneId, s: f64, speed: f64) -> Placement {
    Placement { lane, s, speed, route: Route::random(0) }
}

/// How far a vehicle's front is along its heading.
fn front(sim: &Simulation, id: VehicleId) -> DVec2 {
    let v = sim.get(id).unwrap();
    let spec = v.spec();
    v.pos() + (spec.length - spec.rear_axle) * DVec2::from_angle(v.heading())
}

/// Steps to `time`, asserting that no two cars overlap, and returns the
/// hardest any car braked, in m/s².
fn run_until(sim: &mut Simulation, time: f64) -> f64 {
    let mut hardest: f64 = 0.0;
    while sim.time() < time {
        let before: Vec<(VehicleId, f64)> = sim.vehicles().map(|(id, v)| (id, v.speed())).collect();
        sim.step();
        for (id, speed) in before {
            if let Some(v) = sim.get(id) {
                hardest = hardest.max((speed - v.speed()) / DT);
            }
        }
        let bodies: Vec<_> = sim.vehicles().map(|(id, v)| (id, v.corners())).collect();
        for (i, &(a, body_a)) in bodies.iter().enumerate() {
            for &(b, body_b) in &bodies[i + 1..] {
                assert!(
                    !overlap(body_a, body_b),
                    "{a:?} and {b:?} overlap at {:.2} s",
                    sim.time()
                );
            }
        }
    }
    hardest
}

#[test]
fn a_junction_built_again_under_its_traffic_keeps_its_queue_and_its_lights() {
    let mut net = SimNetwork::new();
    let (ids, signal, junction) = crossroads(&mut net, None, None, LIGHT);
    let mut sim = common::sim(net);
    run_until(&mut sim, 15.0);
    // From the west, on green: one in the junction, one about to reach it.
    // From the south, on red: two queued at the line.
    let west = [
        sim.insert(car(), common::driver(), at(ids[2], 4.0, LIMIT)),
        sim.insert(car(), common::driver(), at(ids[0], 78.0, LIMIT)),
    ];
    let south = [
        sim.insert(car(), common::driver(), at(ids[1], 86.0, 0.0)),
        sim.insert(car(), common::driver(), at(ids[1], 78.0, 0.0)),
    ];
    run_until(&mut sim, 15.5);
    let queue = sim.queue(junction).to_vec();
    assert!(
        queue.contains(&west[0]),
        "the one in the junction is queued"
    );
    let lights = [0, 1].map(|i| sim.light(signal.movement(i)));

    let new = rebuild(&mut sim, &ids, signal, junction, LIGHT);

    // The same junction and plan, carrying on where they were.
    assert_eq!(sim.queue(junction), queue);
    assert_eq!([0, 1].map(|i| sim.light(signal.movement(i))), lights);
    assert_eq!(sim.network().lane(new[2]).junction(), Some(junction));
    assert!(sim.conflict_between(new[2], new[3]).is_some());
    // And the traffic goes on as before: west through on green, south
    // through on its own green, nobody braking hard, nobody overlapping.
    let hardest = run_until(&mut sim, 60.0);
    assert!(hardest < 4.5, "a car braked at {hardest:.1} m/s²");
    for id in west {
        assert!(
            sim.get(id).is_none_or(|_| front(&sim, id).x > 10.0),
            "{id:?} is stuck"
        );
    }
    for id in south {
        assert!(
            sim.get(id).is_none_or(|_| front(&sim, id).y > 10.0),
            "{id:?} is stuck"
        );
    }
}

#[test]
fn a_car_committed_on_green_stays_committed_to_its_junction_built_again_on_amber() {
    let mut net = SimNetwork::new();
    let (ids, signal, junction) = crossroads(&mut net, None, None, LIGHT);
    let mut sim = common::sim(net);
    // As in `signals.rs`: about 16 m short of its line as movement 0 turns
    // amber, too close to stop comfortably, so committed while it was green.
    run_until(&mut sim, 20.5);
    let near = sim.insert(car(), common::driver(), at(ids[0], 49.0, LIMIT));
    run_until(&mut sim, 22.2);
    assert_eq!(sim.light(signal.movement(0)).light, Light::Amber);
    assert!(sim.get(near).unwrap().committed() > 0);

    rebuild(&mut sim, &ids, signal, junction, LIGHT);

    assert!(
        sim.get(near).unwrap().committed() > 0,
        "it forgot it had committed"
    );
    let hardest = run_until(&mut sim, 25.0);
    assert!(hardest < 4.5, "it braked at {hardest:.1} m/s²");
    assert!(
        sim.get(near).is_none_or(|_| front(&sim, near).x > -10.0),
        "it didn't go through"
    );
}

#[test]
fn a_car_commits_to_a_line_an_edit_adds_too_close_to_stop_for() {
    for line in [LIGHT, STOP] {
        // From 5 m short of the line to 45 m, where it needs 24.5 m to stop.
        for short in (5..45).map(f64::from) {
            let mut net = SimNetwork::new();
            let (ids, signal, junction) = crossroads(&mut net, None, None, OPEN);
            let mut sim = common::sim(net);
            let id = sim.insert(car(), common::driver(), at(ids[1], 80.0 - short, LIMIT));
            let gap = -10.0 - front(&sim, id).y;
            let stops = LIMIT * LIMIT / (2.0 * SAFE_BRAKING) < gap;

            rebuild(&mut sim, &ids, signal, junction, line);

            let committed = sim.get(id).unwrap().committed();
            assert_eq!(committed, u8::from(!stops), "{gap:.1} m short");
            // Red for 20 s: it waits there, or is long through, its rear too.
            run_until(&mut sim, 5.0);
            let through = sim.get(id).is_none_or(|_| front(&sim, id).y > -10.0);
            assert_eq!(through, !stops, "{gap:.1} m short");
        }
    }
}

#[test]
fn a_car_running_a_light_an_edit_adds_is_given_way_to() {
    // From the south, too close to stop as the edit puts a red light there;
    // from the west, on green, further and further back. Both are on their way
    // for 3 s first, so the junction has them in order.
    for from in (0..34).map(|i| 30.0 - 0.8 * f64::from(i)) {
        let mut net = SimNetwork::new();
        let (ids, signal, junction) = crossroads(&mut net, None, None, OPEN);
        let mut sim = common::sim(net);
        let south = sim.insert(car(), common::driver(), at(ids[1], 37.5, LIMIT));
        let west = sim.insert(car(), common::driver(), at(ids[0], from, LIMIT));
        run_until(&mut sim, 3.0);
        rebuild(&mut sim, &ids, signal, junction, LIGHT);
        assert_eq!(sim.light(signal.movement(1)).light, Light::Red);
        let gap = -10.0 - front(&sim, south).y;
        let speed = sim.get(south).unwrap().speed();
        assert!(
            0.0 < gap && gap < speed * speed / (2.0 * SAFE_BRAKING),
            "{gap:.1} m short"
        );
        // Nobody overlapping, and both go through.
        run_until(&mut sim, 15.0);
        for id in [south, west] {
            assert!(
                sim.get(id).is_none_or(|_| front(&sim, id).max_element() > 10.0),
                "{id:?} didn't go through, the other from {from:.1} m"
            );
        }
    }
}

#[test]
fn a_junction_and_its_signals_taken_away_with_their_lanes_leave_nothing_behind() {
    let mut net = SimNetwork::new();
    let (ids, signal, junction) = crossroads(&mut net, None, None, LIGHT);
    let mut sim = common::sim(net);
    let car_id = sim.insert(car(), common::driver(), at(ids[2], 4.0, LIMIT));
    run_until(&mut sim, 1.0);
    let edited = sim.edit_network(|net| {
        net.remove_junction(junction);
        for &lane in &ids {
            net.remove_lane(lane);
        }
        net.remove_signal(signal);
    });
    assert_eq!(edited.removed, [car_id]);
    assert!(!sim.network().contains_junction(junction));
    assert!(!sim.network().contains_signal(signal));
    assert_eq!(sim.vehicles().count(), 0);
    run_until(&mut sim, 2.0);
}

#[test]
#[should_panic(expected = "can only control lanes it adds")]
fn an_edit_cant_add_barriers_to_lanes_it_keeps() {
    let mut net = SimNetwork::new();
    let (ids, signal, _) = crossroads(&mut net, None, None, LIGHT);
    let mut sim = common::sim(net);
    sim.edit_network(|net| {
        let kind = BarrierKind::Signal { movement: signal.movement(0), on_red: None };
        net.add_barrier(ids[0], Barrier::new(50.0, kind));
    });
}

#[test]
#[should_panic(expected = "a signal plan the network doesn't have")]
fn an_edit_cant_take_away_a_signal_plan_still_shown() {
    let mut net = SimNetwork::new();
    let (_, signal, _) = crossroads(&mut net, None, None, LIGHT);
    let mut sim = common::sim(net);
    sim.edit_network(|net| {
        net.remove_signal(signal);
    });
}
