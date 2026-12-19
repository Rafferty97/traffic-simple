//! Passing checks, made as the follower's nose reaches the other vehicle's rear.
//! Where the nose is put is checked by snapshot tests of `Course::reach`, in
//! `occupancy`.

use traffic_sim::{DebugEvent, Field, Lane, Note, Placement, Route, Side, SimNetwork};

mod common;
use common::car;
use common::lane_id;

use common::DT;
const SPEED_LIMIT: f64 = 14.0;

/// Keeps every passing check made.
#[derive(Default)]
struct Checks(Vec<Note>);

impl common::Collect for Checks {
    fn collect(&mut self, event: DebugEvent) {
        match event {
            DebugEvent::Note(note) if note.name == "pass check" => self.0.push(note),
            _ => {}
        }
    }
}

/// A car held in lane 1, `ahead` meters ahead of another moving at 10 m/s that
/// changes into lane 0, its change taking 40 m. Returns how many passing checks
/// the changer makes against the held car while straddling.
fn checks_against_a_held_car(ahead: f64) -> usize {
    let lane = |y: f64| {
        let points = [glam::DVec2::new(0.0, y), glam::DVec2::new(600.0, y)];
        Lane::new(&points, 3.5, SPEED_LIMIT, common::alone()).unwrap()
    };
    // Lane 0 is on the left of lane 1.
    let mut network = SimNetwork::new();
    network.add_lanes(vec![lane(3.5), lane(0.0)].into_iter());
    network.set_adjacent(lane_id(0), lane_id(1), true, true);
    let mut sim = common::watched(network, Checks::default());
    let changer = sim.insert(
        car(),
        common::driver(),
        Placement {
            lane: lane_id(1),
            s: 100.0,
            speed: 10.0,
            route: Route::default(),
        },
    );
    let held = sim.insert(
        car(),
        common::driver(),
        Placement {
            lane: lane_id(1),
            s: 100.0 + ahead,
            speed: 0.0,
            route: Route::default(),
        },
    );
    sim.hold(held);
    sim.change_lane(changer, Side::Left).unwrap();
    for _ in 0..(10.0 / DT) as usize {
        sim.step();
    }
    let held = Some(Field::Vehicle(held));
    sim.sink()
        .0
        .iter()
        .filter(|c| c.vehicle == changer && c.fields.get("vehicle") == held)
        .count()
}

#[test]
fn a_straddling_car_ignores_old_lane_cars_beyond_its_lane_change() {
    // The change ends about 40 m on: a car 100 m ahead on the old lane can't be
    // reached before then, so it isn't even checked.
    assert_eq!(checks_against_a_held_car(100.0), 0);
    // One 20 m ahead can, so it is.
    assert!(checks_against_a_held_car(20.0) > 0);
}
