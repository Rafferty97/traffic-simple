//! Shared helpers for tests and benchmarks.
#![allow(
    dead_code,
    reason = "shared by several test and benchmark crates, each using some of it"
)]

use std::f64::consts::TAU;

use glam::DVec2;
use traffic_sim::{
    Config, DebugEvent, Field, Group, Lane, LaneId, Placement, Route, SimNetwork, Simulation, Term,
    VehicleSpec,
};

/// The id the `i`th lane of a network built in order, none removed, has:
/// lane ids are slot map keys, handed out in order.
pub(crate) fn lane_id<I: TryInto<u32>>(i: I) -> LaneId
where
    I::Error: std::fmt::Debug,
{
    let i = i.try_into().expect("a lane index");
    slotmap::KeyData::from_ffi((1 << 32) | (u64::from(i) + 1)).into()
}

/// A network of `lanes`, added in order, for tests that build one whole.
pub(crate) fn network_of(lanes: Vec<Lane>) -> SimNetwork {
    let mut network = SimNetwork::new();
    network.add_lanes(lanes.into_iter());
    network
}

/// The inverse of [`lane_id`]: which lane, counting from 0, `id` is.
pub(crate) fn lane_index(id: LaneId) -> u32 {
    use slotmap::Key;
    (id.data().as_ffi() & u64::from(u32::MAX)) as u32 - 1
}

/// A road no other lane is part of, for a lane that stands alone: each call
/// gives another.
pub(crate) fn alone() -> traffic_sim::RoadId {
    thread_local! {
        static NEXT: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
    }
    NEXT.with(|next| {
        next.set(next.get() + 1);
        traffic_sim::RoadId(next.get() - 1)
    })
}

/// The length of a step in the tests' standard simulation, in seconds: 30 Hz.
pub(crate) const DT: f64 = 1.0 / 30.0;
/// The hardest braking, in m/s², a driver accepts being forced into by
/// another's maneuver, as the simulation has it: MOBIL's `b_safe`.
pub(crate) const SAFE_BRAKING: f64 = 4.0;

/// The tests' standard stepping: 30 Hz steps, with the slower updates every
/// third, at 10 Hz.
pub(crate) const CONFIG: Config = Config {
    dt: DT,
    macro_step: 3,
    lane_change: traffic_sim::LaneChangeParams::DEFAULT,
};

/// A simulation of `network` stepping by [`CONFIG`].
pub(crate) fn sim(network: SimNetwork) -> Simulation {
    Simulation::with_config(network, CONFIG)
}

/// What a test collects from a simulation's debug events, as they come.
pub(crate) trait Collect {
    fn collect(&mut self, event: DebugEvent);
}

/// A simulation stepped with its debug events, each handed to `sink` as it
/// comes. It derefs to the simulation, so it reads and changes like one.
pub(crate) struct Watched<C> {
    sim: Simulation,
    sink: C,
    events: Vec<DebugEvent>,
}

impl<C: Collect> Watched<C> {
    pub(crate) fn new(sim: Simulation, sink: C) -> Self {
        Self { sim, sink, events: Vec::new() }
    }

    /// One step, as [`Simulation::step`], collecting its events.
    pub(crate) fn step(&mut self) {
        self.sim.step_debug(&mut self.events);
        self.drain();
    }

    /// What it has collected.
    pub(crate) fn sink(&self) -> &C {
        &self.sink
    }

    fn drain(&mut self) {
        for event in self.events.drain(..) {
            self.sink.collect(event);
        }
    }
}

impl<C> std::ops::Deref for Watched<C> {
    type Target = Simulation;

    fn deref(&self) -> &Simulation {
        &self.sim
    }
}

impl<C> std::ops::DerefMut for Watched<C> {
    fn deref_mut(&mut self) -> &mut Simulation {
        &mut self.sim
    }
}

/// A simulation of `network` stepping by [`CONFIG`], watched by `sink`.
pub(crate) fn watched<C: Collect>(network: SimNetwork, sink: C) -> Watched<C> {
    Watched::new(sim(network), sink)
}

/// How many standard steps take `seconds`.
pub(crate) fn steps(seconds: f64) -> u64 {
    (seconds / DT).round() as u64
}

pub(crate) fn car() -> VehicleSpec {
    VehicleSpec {
        length: 4.6,
        width: 1.9,
        max_speed: 30.0,
        max_accel: 1.5,
        comfy_decel: 2.0,
        time_headway: 1.2,
        min_gap: 2.0,
        rear_axle: 1.0,
        front_axle: 3.7,
        class: traffic_sim::VehicleClass::Car,
    }
}

/// The tests' driver: at the limit exactly, holding its speed without
/// dawdling, and stopping exactly a metre short of lines, so runs are
/// deterministic and easy to reason about.
pub(crate) fn driver() -> traffic_sim::Driver {
    traffic_sim::Driver {
        speed_factor: 1.0,
        accel_noise: 0.0,
        line_gap: 1.0,
        line_gap_spread: 0.0,
        courtesy: 1.0,
        politeness: 0.2,
        assertiveness: 0.0,
        seed: 0,
    }
}

/// A circular single-lane ring of the given circumference (see [`ring_road`]).
pub(crate) fn ring(circumference: f64, speed_limit: f64) -> SimNetwork {
    ring_road(circumference, 1, speed_limit)
}

/// A ring road of `rings` concentric rings, with lane changes allowed both
/// ways between neighbors. Ring 0 is the innermost, with the given
/// circumference. Travel is counterclockwise, so ring `i` is on the left of
/// ring `i + 1`.
///
/// A loop is at least two lanes, so each ring is two semicircles, lane `i`
/// from angle 0 and lane `rings + i` from angle π, each the other's successor:
/// place vehicles by distance round a ring with [`on_ring`].
///
/// Chords are sized for at most 1 cm of sagitta. The lanes start and end at
/// the midpoints of chords, at angles 0 and π, so there is no kink where they
/// meet and the rings' lanes start and end together, square across them.
pub(crate) fn ring_road(circumference: f64, rings: usize, speed_limit: f64) -> SimNetwork {
    const WIDTH: f64 = 3.5;
    let halves = |radius: f64| {
        let max_chord = (8.0 * radius * 0.01).sqrt();
        // Even, so a chord's midpoint is at angle π.
        let n = 2 * (TAU * radius / max_chord / 2.0).ceil() as usize;
        let vertex = |i: usize| radius * DVec2::from_angle(TAU * (i as f64 + 0.5) / n as f64);
        let middle = |i: usize| 0.5 * (vertex(i + n - 1) + vertex(i));
        let half = |from: usize| {
            let mut points = vec![middle(from)];
            points.extend((from..from + n / 2).map(vertex));
            points.push(middle(from + n / 2));
            Lane::new(&points, WIDTH, speed_limit, alone()).unwrap()
        };
        [half(0), half(n / 2)]
    };
    let inner = circumference / TAU;
    let [first, second]: [Vec<Lane>; 2] = {
        let rings: Vec<_> = (0..rings).map(|i| halves(inner + WIDTH * i as f64)).collect();
        [0, 1].map(|h| rings.iter().map(|r| r[h].clone()).collect())
    };
    let mut network = SimNetwork::new();
    network.add_lanes(first.into_iter().chain(second));
    let n = rings as u32;
    for i in 0..n {
        network.connect(lane_id(i), lane_id(n + i));
        network.connect(lane_id(n + i), lane_id(i));
        if i > 0 {
            network.set_adjacent(lane_id(i - 1), lane_id(i), true, true);
            network.set_adjacent(lane_id(n + i - 1), lane_id(n + i), true, true);
        }
    }
    network.validate().expect("ring road is a valid network");
    network
}

/// The lanes of ring `ring` of a [`ring_road`] with `rings` rings, in order round it.
pub(crate) fn ring_lanes(rings: usize, ring: usize) -> [LaneId; 2] {
    [lane_id(ring as u32), lane_id((rings + ring) as u32)]
}

/// How far round ring `ring` of a [`ring_road`] is.
pub(crate) fn ring_length(network: &SimNetwork, ring: usize) -> f64 {
    let rings = network.lanes().count() / 2;
    ring_lanes(rings, ring)
        .iter()
        .map(|&l| network.lane(l).geometry().length())
        .sum()
}

/// A placement `s` round ring `ring` of a [`ring_road`], from angle 0, taken
/// round the ring as often as it goes past it either way.
pub(crate) fn on_ring(network: &SimNetwork, ring: usize, s: f64, speed: f64) -> Placement {
    let rings = network.lanes().count() / 2;
    let [first, second] = ring_lanes(rings, ring);
    let s = s.rem_euclid(ring_length(network, ring));
    let half = network.lane(first).geometry().length();
    let (lane, s) = match s < half {
        true => (first, s),
        false => (second, s - half),
    };
    Placement { lane, s, speed, route: Route::default() }
}

/// Inserts `count` cars at rest, evenly spaced round ring 0 of a ring road.
pub(crate) fn fill_ring(sim: &mut Simulation, count: usize) {
    fill_ring_lane(sim, 0, count);
}

/// Inserts `count` cars at rest, evenly spaced round ring `ring` of a ring road.
pub(crate) fn fill_ring_lane(sim: &mut Simulation, ring: usize, count: usize) {
    let length = ring_length(sim.network(), ring);
    for i in 0..count {
        let at = on_ring(sim.network(), ring, length * i as f64 / count as f64, 0.0);
        sim.insert(car(), driver(), at);
    }
}

/// A collector that keeps the last longitudinal update's acceleration terms.
#[derive(Default)]
pub(crate) struct Terms(pub Vec<Term>);

impl Collect for Terms {
    fn collect(&mut self, event: DebugEvent) {
        match event {
            DebugEvent::Reset(Group::Accels) => self.0.clear(),
            DebugEvent::Term(term) => self.0.push(term),
            _ => {}
        }
    }
}

impl Terms {
    /// The leader a vehicle reacted to in the last longitudinal update, and the gap.
    pub(crate) fn leader(
        &self,
        id: traffic_sim::VehicleId,
    ) -> Option<(traffic_sim::VehicleId, f64)> {
        let term = self.0.iter().find(|t| t.vehicle == id && t.name == "leader")?;
        let leader = term.fields.get("vehicle").and_then(Field::vehicle)?;
        Some((leader, term.fields.get("gap").and_then(Field::num)?))
    }
}

/// Whether two convex bodies, given by their corners, overlap: by the separating
/// axis theorem, along the edges of each.
pub(crate) fn overlap(a: [glam::DVec2; 4], b: [glam::DVec2; 4]) -> bool {
    let separated = |axis: glam::DVec2| {
        let span = |c: [glam::DVec2; 4]| {
            c.iter()
                .map(|&q| axis.dot(q))
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), d| {
                    (lo.min(d), hi.max(d))
                })
        };
        let ((a0, a1), (b0, b1)) = (span(a), span(b));
        a1 < b0 || b1 < a0
    };
    let axes = [a[1] - a[0], a[2] - a[1], b[1] - b[0], b[2] - b[1]];
    !axes.iter().any(|&axis| separated(axis.perp()))
}

/// The vehicles in a junction's queue, an entry for each stretch it was handed
/// over for.
pub(crate) fn queued(
    sim: &Simulation,
    junction: traffic_sim::JunctionId,
) -> Vec<traffic_sim::VehicleId> {
    sim.queue(junction).to_vec()
}
