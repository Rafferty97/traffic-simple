//! Snapshots: a simulation's whole state, through JSON and back. Needs the
//! `serde` feature.

use rand::rngs::Xoshiro256PlusPlus;
use rand::{RngExt, SeedableRng};
use traffic_sim::{Lateral, Placement, Route, Side, SimState, Simulation, VehicleId};

mod common;
use common::{car, ring_road};

const SPEED_LIMIT: f64 = 50.0 / 3.6;

/// Every vehicle's state and every lane's records, as raw bits.
fn state(sim: &Simulation) -> Vec<u64> {
    let mut out = vec![sim.time().to_bits()];
    for (id, v) in sim.vehicles() {
        out.extend(format!("{id:?}").bytes().map(u64::from));
        out.extend(
            [
                v.pos().x,
                v.pos().y,
                v.heading(),
                v.speed(),
                v.accel(),
                v.curvature(),
            ]
            .map(f64::to_bits),
        );
        out.extend(v.path().iter().map(|l| l.0 as u64));
        out.push(v.intent().indicating().is_some() as u64);
        out.push(v.lane_change().is_some() as u64);
    }
    for (lane, _) in sim.network().lanes() {
        for o in sim.occupants(lane) {
            out.extend(format!("{:?}", o.id).bytes().map(u64::from));
            out.push(o.s().to_bits());
            out.push(match o.lateral {
                Lateral::InLane => 0,
                Lateral::Diverging(Side::Left) => 1,
                Lateral::Diverging(Side::Right) => 2,
                Lateral::Converging { turn, side } => turn.to_bits() ^ (3 + side as u64),
                Lateral::Ghost => 4,
            });
        }
    }
    out
}

/// A busy three-lane ring after a minute of seeded insertions and removals, so
/// the vehicle store has freed slots, lane changes are under way and some
/// vehicles are indicating.
fn busy() -> Simulation {
    let mut sim = common::sim(ring_road(600.0, 3, SPEED_LIMIT));
    let mut rng = Xoshiro256PlusPlus::seed_from_u64(3);
    while sim.time() < 60.0 {
        for _ in 0..rng.random_range(0..2) {
            sim.step();
        }
        let roll = rng.random::<f64>();
        if roll < 0.05 {
            let speed_factor = 0.8 + 0.4 * rng.random::<f64>();
            let driver = traffic_sim::Driver { speed_factor, ..common::driver() };
            let at = Placement {
                lane: traffic_sim::LaneId(2),
                s: 600.0 * roll * 20.0,
                speed: 12.0,
                route: Route::default(),
            };
            let _ = sim.try_insert(car(), driver, at);
        } else if roll < 0.06 {
            let id = sim.vehicles().nth(rng.random_range(0..8)).map(|(id, _)| id);
            if let Some(id) = id {
                sim.remove(id);
            }
        }
    }
    sim
}

/// Steps `sim` for 30 s with seeded frame lengths, holds, releases, lane changes
/// and removals, but no insertions, returning its state after every frame.
fn continue_for_30_s(sim: &mut Simulation) -> Vec<u64> {
    let mut rng = Xoshiro256PlusPlus::seed_from_u64(9);
    let mut out = Vec::new();
    let end = sim.time() + 30.0;
    while sim.time() < end {
        for _ in 0..rng.random_range(0..2) {
            sim.step();
        }
        let roll = rng.random::<f64>();
        let pick = rng.random_range(0..20);
        let id: Option<VehicleId> = sim.vehicles().nth(pick).map(|(id, _)| id);
        if let Some(id) = id {
            match roll {
                r if r < 0.01 => sim.hold(id),
                r if r < 0.02 => sim.release(id),
                r if r < 0.025 => drop(sim.change_lane(id, Side::Left)),
                r if r < 0.03 => drop(sim.remove(id)),
                _ => {}
            }
        }
        out.extend(state(sim));
    }
    out
}

#[test]
fn a_restored_snapshot_continues_exactly_like_the_original() {
    let mut original = busy();
    let json = serde_json::to_string(original.state()).unwrap();
    let snapshot: SimState = serde_json::from_str(&json).unwrap();
    let mut restored = Simulation::restore(snapshot);
    assert!(original.vehicles().count() > 20, "the run should be busy");
    assert!(state(&original) == state(&restored), "restored differently");
    let (a, b) = (
        continue_for_30_s(&mut original),
        continue_for_30_s(&mut restored),
    );
    let diverged = a.iter().zip(&b).position(|(x, y)| x != y);
    assert_eq!(diverged, None, "diverged at word {diverged:?}");
    assert_eq!(a.len(), b.len());
}

/// Two lanes crossing at the origin, each 400 m in and 100 m out, their
/// crossing a junction: long enough in that a car's path reaches the junction
/// only on the way.
fn crossing() -> traffic_sim::SimNetwork {
    use glam::DVec2;
    use traffic_sim::{Lane, LaneId, SimNetwork};
    let lane = |a: DVec2, b: DVec2| Lane::new(&[a, b], 3.5, SPEED_LIMIT, common::alone()).unwrap();
    let p = DVec2::new;
    let mut net = SimNetwork::new(vec![
        lane(p(-400.0, 0.0), p(-10.0, 0.0)),
        lane(p(0.0, -400.0), p(0.0, -10.0)),
        lane(p(-10.0, 0.0), p(10.0, 0.0)),
        lane(p(0.0, -10.0), p(0.0, 10.0)),
        lane(p(10.0, 0.0), p(100.0, 0.0)),
        lane(p(0.0, 10.0), p(0.0, 100.0)),
    ]);
    for (from, to) in [(0, 2), (1, 3), (2, 4), (3, 5)] {
        net.connect(LaneId(from), LaneId(to));
    }
    net.add_junction(&[LaneId(2), LaneId(3)]);
    net
}

#[test]
fn a_snapshot_between_macro_steps_continues_exactly_like_the_original() {
    use traffic_sim::{JunctionId, LaneId};
    // A car toward the crossing from each way.
    let start = || {
        let mut sim = common::sim(crossing());
        for lane in [0, 1] {
            let at = Placement {
                lane: LaneId(lane),
                s: 0.0,
                speed: SPEED_LIMIT,
                route: Route::default(),
            };
            sim.insert(car(), common::driver(), at);
        }
        sim
    };
    // A snapshot at every step of the approach, each continued beside the
    // original, from the same start.
    for steps in 0..(35.0 / common::DT) as usize {
        let mut original = start();
        for _ in 0..steps {
            original.step();
        }
        let json = serde_json::to_string(original.state()).unwrap();
        let mut restored = Simulation::restore(serde_json::from_str(&json).unwrap());
        for step in 0..(20.0 / common::DT) as usize {
            original.step();
            restored.step();
            assert!(
                state(&original) == state(&restored)
                    && original.queue(JunctionId(0)) == restored.queue(JunctionId(0)),
                "restored after {steps} steps diverged {step} steps on"
            );
        }
    }
}
