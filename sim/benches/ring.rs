//! Headless benchmarks, without debug events: one simulation step of a ring
//! at Sugiyama's density (22 cars per 230 m), and of two rings side by side
//! where nearly every car is always changing lanes, each at several sizes.

use criterion::{BenchmarkId, Criterion, criterion_group, criterion_main};
#[path = "../tests/common/mod.rs"]
mod common;

use common::DT;
use traffic_sim::{Side, Simulation, VehicleId};
const METERS_PER_CAR: f64 = 230.0 / 22.0;

fn ring_step(c: &mut Criterion) {
    let mut group = c.benchmark_group("ring_step");
    for cars in [100, 1_000, 10_000] {
        let network = common::ring(cars as f64 * METERS_PER_CAR, 50.0 / 3.6);
        let mut sim = common::sim(network);
        common::fill_ring(&mut sim, cars);
        // Settle into moving traffic before measuring.
        for _ in 0..(20.0 / DT) as usize {
            sim.step();
        }
        group.bench_with_input(BenchmarkId::from_parameter(cars), &cars, |b, _| {
            b.iter(|| sim.step())
        });
    }
    group.finish();
}

/// How far apart cars are round each of the two rings, in meters: each well
/// clear of the next, so changing lanes doesn't stop it.
const CHANGING_SPACING: f64 = 40.0;

/// Two rings side by side, half the cars on each, those on one halfway between
/// those on the other, each sent across to the other ring whenever it isn't
/// already changing lanes: nearly all of them are changing at any moment, so
/// this isolates what changing lanes costs, unlike real traffic.
fn changing_step(c: &mut Criterion) {
    let mut group = c.benchmark_group("changing_step");
    for cars in [100, 1_000, 10_000] {
        let per_ring = cars / 2;
        let network = common::ring_road(per_ring as f64 * CHANGING_SPACING, 2, 50.0 / 3.6);
        let mut sim = common::sim(network);
        for ring in 0..2 {
            let length = common::ring_length(sim.network(), ring);
            for i in 0..per_ring {
                let s = length * (i as f64 + 0.5 * ring as f64) / per_ring as f64;
                let at = common::on_ring(sim.network(), ring, s, 50.0 / 3.6);
                sim.insert(common::car(), common::driver(), at);
            }
        }
        let mut idle = Vec::with_capacity(cars);
        // Sends across every car not changing lanes whose turn has come, by
        // its index: all of them, once they are spread out.
        let step = |sim: &mut Simulation, idle: &mut Vec<(VehicleId, Side)>, turn: u32| {
            sim.step();
            idle.clear();
            idle.extend(
                sim.vehicles()
                    .filter(|(id, v)| v.lane_change().is_none() && id.index() < turn)
                    .map(|(id, v)| {
                        // Ring 0 is on the left of ring 1, and its lanes even.
                        (
                            id,
                            if common::lane_index(v.lane()).is_multiple_of(2) {
                                Side::Right
                            } else {
                                Side::Left
                            },
                        )
                    }),
            );
            for &(id, side) in idle.iter() {
                let _ = sim.change_lane(id, side);
            }
        };
        // Their first changes spread over as long as one takes, about 4 s at
        // speed, so as many end each step, as each takes as long.
        let spread = (4.0 / DT) as usize;
        for i in 0..spread + (20.0 / DT) as usize {
            step(&mut sim, &mut idle, (cars * (i + 1) / spread) as u32);
        }
        let changing = sim.vehicles().filter(|(_, v)| v.lane_change().is_some()).count();
        assert!(
            changing * 10 >= cars * 9,
            "only {changing} of {cars} changing"
        );
        group.bench_with_input(BenchmarkId::from_parameter(cars), &cars, |b, _| {
            b.iter(|| step(&mut sim, &mut idle, u32::MAX))
        });
    }
    group.finish();
}

criterion_group!(benches, ring_step, changing_step);
criterion_main!(benches);
