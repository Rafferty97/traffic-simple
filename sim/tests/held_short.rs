//! Whether a barrier holds a vehicle short of its lane's conflicts in a
//! junction, so that the junction needn't queue it: by its corners, as a
//! conflict's start may slant across the lane more than the barrier's line.

use glam::DVec2;
use traffic_sim::{
    Barrier, BarrierKind, Conflicts, JunctionId, Lane, Movement, Phase, Placement, Route,
    SAME_POINT, SignalPlan, SimNetwork, Simulation,
};

mod common;
use common::{DT, car, lane_id};

const WIDTH: f64 = 3.5;

/// Lane 0 east along the x axis for 60 m, and lane 1 crossing it 20° off it
/// 30 m along, in a junction: so lane 1's edge slants steeply across lane 0,
/// some 2.7 m along for each across. Lane 2 leads into lane 0.
fn crossed_at_a_slant() -> (SimNetwork, JunctionId) {
    let lane = |a: DVec2, b: DVec2| Lane::new(&[a, b], WIDTH, 14.0, common::alone()).unwrap();
    let p = DVec2::new;
    let along = 28.0 * DVec2::from_angle(20f64.to_radians());
    let mut network = common::network_of(vec![
        lane(p(0.0, 0.0), p(60.0, 0.0)),
        lane(p(30.0, 0.0) - along, p(30.0, 0.0) + along),
        lane(p(-40.0, 0.0), p(0.0, 0.0)),
    ]);
    network.connect(lane_id(2), lane_id(0));
    let junction = network.add_junction(&[lane_id(0), lane_id(1)]);
    (network, junction)
}

/// Where lane 0's conflict with lane 1 starts along its centerline, and how
/// steeply that slants.
fn start(network: &SimNetwork) -> (f64, f64) {
    let sim = Simulation::new(network.clone());
    let conflict = sim.conflict_between(lane_id(0), lane_id(1)).unwrap();
    (conflict.mine.start, conflict.slopes[0][0].abs())
}

/// Whether the junction has queued a car at rest on lane 0 with its front at
/// a red light's square line `line` m along it.
fn queued_at(line: f64) -> bool {
    let (mut network, junction) = crossed_at_a_slant();
    // Lane 0's light is never green.
    let movement = |conflicts| Movement { conflicts, amber: 3.0, clearance: 0.0 };
    let signal = network.add_signal(SignalPlan {
        movements: vec![movement(0b10), movement(0b01)],
        phases: vec![Phase { green: 0b10, duration: 1e6 }],
    });
    let kind = BarrierKind::Signal { movement: signal.movement(0), on_red: None };
    network.add_barrier(lane_id(0), Barrier::new(line, kind));
    let mut sim = Simulation::new(network);
    let spec = car();
    let at = Placement {
        lane: lane_id(0),
        s: line - 1e-3 + spec.rear_axle - spec.length,
        speed: 0.0,
        route: Route::default(),
    };
    let id = sim.insert(spec, common::driver(), at);
    sim.hold(id);
    for _ in 0..(2.0 / DT) as usize {
        sim.step();
    }
    sim.queue(junction).contains(&id)
}

#[test]
fn a_car_at_a_square_line_before_a_slanted_conflict_isnt_held_short_of_it() {
    let (at, slope) = start(&crossed_at_a_slant().0);
    assert!(slope > 2.0, "the conflict's start slants steeply: {slope}");
    // The line is short of the conflict along the centerline, but a front
    // corner of a car at it is past where lane 1's edge crosses: the car is
    // in the conflict, so the junction queues it.
    assert!(queued_at(at - 0.5));
}

#[test]
fn a_line_holds_short_just_where_it_is_nowhere_across_the_lane_past_the_conflict() {
    let (network, _) = crossed_at_a_slant();
    let conflicts = Conflicts::new(&network);
    let conflict = conflicts.between(&network, lane_id(0), lane_id(1)).unwrap();
    let (at, slope) = (conflict.mine.start, conflict.slopes[0][0]);
    // Two places less than `SAME_POINT` apart are one: a line that near past
    // the start is at it.
    let (near, past) = (SAME_POINT - 1e-9, SAME_POINT + 1e-9);
    // A square line: where the conflict first reaches the lane, at an edge.
    let first = at - slope.abs() * 0.5 * WIDTH;
    assert!(conflicts.held_short(&network, lane_id(0), first + near, 0.0));
    assert!(!conflicts.held_short(&network, lane_id(0), first + past, 0.0));
    // Slanted as the conflict is, the line may be right where it starts.
    assert!(conflicts.held_short(&network, lane_id(0), at, slope));
    assert!(!conflicts.held_short(&network, lane_id(0), at + past, slope));
    // Slanted the other way, it is past it at one edge by twice as much.
    let first = at - 2.0 * slope.abs() * 0.5 * WIDTH;
    assert!(conflicts.held_short(&network, lane_id(0), first + near, -slope));
    assert!(!conflicts.held_short(&network, lane_id(0), first + past, -slope));
    // A lane with no conflicts holds nothing short of any.
    assert!(!conflicts.held_short(&network, lane_id(2), 0.0, 0.0));
}
