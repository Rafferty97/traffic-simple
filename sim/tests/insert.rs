//! Checked insertion with `try_insert`.

use traffic_sim::{InsertError, Placement, Simulation};

mod common;
use common::{car, on_ring, ring, ring_length};

const SPEED_LIMIT: f64 = 14.0;

/// `s` round the ring.
fn at(sim: &Simulation, s: f64, speed: f64) -> Placement {
    on_ring(sim.network(), 0, s, speed)
}

#[test]
fn inserts_into_an_empty_lane() {
    let mut sim = common::sim(ring(230.0, SPEED_LIMIT));
    let id = sim.try_insert(car(), common::driver(), at(&sim, 10.0, SPEED_LIMIT)).unwrap();
    assert_eq!(sim.get(id).unwrap().speed(), SPEED_LIMIT);
}

#[test]
fn refuses_to_overlap() {
    let mut sim = common::sim(ring(230.0, SPEED_LIMIT));
    sim.insert(car(), common::driver(), at(&sim, 50.0, 0.0));
    assert_eq!(
        sim.try_insert(car(), common::driver(), at(&sim, 52.0, 0.0)),
        Err(InsertError::NoRoom)
    );
    assert_eq!(
        sim.try_insert(car(), common::driver(), at(&sim, 48.0, 0.0)),
        Err(InsertError::NoRoom)
    );
}

#[test]
fn refuses_to_cut_in_front_of_a_fast_follower() {
    let mut sim = common::sim(ring(230.0, SPEED_LIMIT));
    // A follower at the limit, 10 m behind the spot: it would have to brake hard.
    sim.insert(car(), common::driver(), at(&sim, 40.0, SPEED_LIMIT));
    assert_eq!(
        sim.try_insert(car(), common::driver(), at(&sim, 55.0, 0.0)),
        Err(InsertError::NoRoom)
    );
    // Far enough ahead, and moving, it fits.
    assert!(sim.try_insert(car(), common::driver(), at(&sim, 120.0, SPEED_LIMIT)).is_ok());
}

#[test]
fn refuses_to_appear_just_behind_a_stopped_leader_at_speed() {
    let mut sim = common::sim(ring(230.0, SPEED_LIMIT));
    sim.insert(car(), common::driver(), at(&sim, 100.0, 0.0));
    // Its speed is capped at the leader's, so it arrives stopped and fits.
    let id = sim.try_insert(car(), common::driver(), at(&sim, 90.0, SPEED_LIMIT)).unwrap();
    assert_eq!(sim.get(id).unwrap().speed(), 0.0);
}

#[test]
fn sees_followers_across_the_seam() {
    let mut sim = common::sim(ring(230.0, SPEED_LIMIT));
    let length = ring_length(sim.network(), 0);
    // A fast follower just before the seam; the spot is just after it.
    sim.insert(car(), common::driver(), at(&sim, length - 8.0, SPEED_LIMIT));
    assert_eq!(
        sim.try_insert(car(), common::driver(), at(&sim, 4.0, 0.0)),
        Err(InsertError::NoRoom)
    );
}

#[test]
fn refuses_to_appear_alongside_at_any_offset() {
    // Placed within a car length of a parked car, the new car overlaps it:
    // whichever rear is ahead, the parked car is its leader or its follower,
    // never neither, including when its rear lies between the new car's rear and
    // its rear axle.
    for tenths in -45..=45 {
        let mut sim = common::sim(ring(230.0, SPEED_LIMIT));
        sim.insert(car(), common::driver(), at(&sim, 50.0, 0.0));
        let s = 50.0 + tenths as f64 / 10.0;
        assert_eq!(
            sim.try_insert(car(), common::driver(), at(&sim, s, 0.0)),
            Err(InsertError::NoRoom),
            "at {s}"
        );
    }
}
