//! Traffic for the tests: seeded draws, drivers varied as the UI's demand
//! varies them, entries and exits, the ways lanes through turn, and the ramps.
#![allow(
    dead_code,
    reason = "shared by several test and benchmark crates, each using some of it"
)]

use glam::DVec2;
use traffic_network::{
    Compiled, ConnectionId, IntersectionId, Network, Path, Road, RoadId, RoadLane, Station, kmh,
};
use traffic_sim::{
    DestinationId, Driver, LaneId, Placement, Route, Side, Simulation, VehicleId, VehicleSpec,
};

/// How many steps of 1/30 s take `seconds`.
pub(crate) fn steps(seconds: f64) -> u64 {
    (seconds * 30.0).round() as u64
}

/// Uniform draws from 0 to 1 by SplitMix64, the same every run for a seed.
pub(crate) struct Uniform(u64);

impl Uniform {
    pub(crate) fn new(seed: u64) -> Self {
        Self(seed)
    }

    pub(crate) fn draw(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    /// One of `n`, each as likely.
    pub(crate) fn pick(&mut self, n: usize) -> usize {
        ((self.draw() * n as f64) as usize).min(n - 1)
    }

    /// A driver varied as the stress test varies them, its seed `seed`.
    pub(crate) fn driver(&mut self, seed: u64) -> Driver {
        Driver {
            speed_factor: 0.85 + 0.4 * self.draw(),
            assertiveness: self.draw().powi(3),
            courtesy: 2.0 * self.draw(),
            politeness: self.draw(),
            line_gap: 0.5 + self.draw(),
            line_gap_spread: 0.3,
            seed,
            ..Driver::default()
        }
    }
}

/// The lanes vehicles enter the network by: those nothing leads into.
pub(crate) fn entries(sim: &Simulation) -> Vec<LaneId> {
    let lanes = sim.network().lanes();
    lanes
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect()
}

/// Each exit of the network, the lanes vehicles leave it by grouped by road,
/// registered as a destination.
pub(crate) fn exits(sim: &mut Simulation) -> Vec<DestinationId> {
    let mut roads: Vec<(traffic_sim::RoadId, Vec<LaneId>)> = Vec::new();
    for (id, lane) in sim.network().lanes() {
        if lane.exits() {
            match roads.iter_mut().find(|(road, _)| *road == lane.road()) {
                Some((_, lanes)) => lanes.push(id),
                None => roads.push((lane.road(), vec![id])),
            }
        }
    }
    roads.into_iter().map(|(_, lanes)| sim.add_destination(&lanes)).collect()
}

/// Tries a car on `lane` 5 m in, at its driver's speed there, going `route`:
/// its id, if there was room.
pub(crate) fn try_car(
    sim: &mut Simulation,
    lane: LaneId,
    driver: Driver,
    route: Route,
) -> Option<VehicleId> {
    let speed = sim.network().lane(lane).speed_limit() * driver.speed_factor;
    let at = Placement { lane, s: 5.0, speed, route };
    sim.try_insert(VehicleSpec::passenger_car(), driver, at).ok()
}

/// Counts vehicles in and out, to check that traffic keeps flowing: that
/// more than a few leave every minute.
#[derive(Default)]
pub(crate) struct Flowing {
    entered: usize,
    left_before: usize,
}

impl Flowing {
    pub(crate) fn entered(&mut self) {
        self.entered += 1;
    }

    /// Asserts, at each minute after the first, that more than `least`
    /// vehicles have left since the last.
    pub(crate) fn check(&mut self, sim: &Simulation, step: u64, least: usize, what: &str) {
        if !step.is_multiple_of(steps(60.0)) || step <= steps(60.0) {
            return;
        }
        let left = self.entered - sim.vehicles().count();
        assert!(
            left > self.left_before + least,
            "{what}: {} left in the minute to {:.0} s",
            left - self.left_before,
            sim.time()
        );
        self.left_before = left;
    }
}

/// Which way a lane through turns, from the way it comes in to the way it
/// leaves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Turn {
    Left,
    Straight,
    Right,
    Back,
}

/// Every intersection's lanes through, each with which way it turns, as SUMO
/// classes a link's direction: straight on within 30° either way, back beyond
/// 150°, and otherwise left, counterclockwise, or right.
pub(crate) fn lanes_through(c: &Compiled) -> Vec<(LaneId, Turn)> {
    let mut out = Vec::new();
    for x in 0..c.network().intersections().len() {
        let x = IntersectionId(x as u32);
        for lane in (0..).map_while(|k| c.connection(x, ConnectionId(k))) {
            let points: Vec<DVec2> = c.sim_network().lane(lane).geometry().centerline().collect();
            let n = points.len();
            let (into, out_of) = (points[1] - points[0], points[n - 1] - points[n - 2]);
            let angle = into.angle_to(out_of).to_degrees();
            let turn = match angle {
                a if a.abs() < 30.0 => Turn::Straight,
                a if a.abs() > 150.0 => Turn::Back,
                a if a > 0.0 => Turn::Left,
                _ => Turn::Right,
            };
            out.push((lane, turn));
        }
    }
    out
}

/// A two-lane freeway, driving on the left, at 100 km/h, with an on-ramp and
/// then an off-ramp, both on the left, at 60 km/h, as the `ramps` scenario
/// has them: the on-ramp runs on as an acceleration lane beside the freeway
/// for 200 m, which nobody changes into from it, and which is dropped, easing
/// in over the left lane over 90 m; 400 m
/// on, the left lane forks, on along the freeway or up the off-ramp. Its roads:
/// the freeway coming in, the stretch beside the acceleration lane, the one up
/// to the fork, the one after it, the on-ramp and the off-ramp.
pub(crate) fn ramps() -> (Network, [RoadId; 6]) {
    const WIDTH: f64 = 3.5;
    let mut net = Network::new(Side::Left);
    // Keeping left above 80 km/h, as Australian drivers do.
    net.keep_side_above(kmh(80.0));
    let lane = |offset: f64| RoadLane::new(offset, WIDTH);
    let through = || vec![lane(0.5 * WIDTH), lane(-0.5 * WIDTH)];
    let p = DVec2::new;
    let mut freeway = |from: f64, to: f64, forward: Vec<RoadLane>| {
        net.add_road(Road {
            path: Path::new(p(from, 0.0)).line_to(p(to, 0.0)),
            speed_limit: kmh(100.0),
            skew: Default::default(),
            buffers: vec![],
            forward,
            reverse: vec![],
        })
    };
    let accel = 1.5 * WIDTH;
    let approach = freeway(-400.0, 0.0, through());
    let beside = freeway(
        0.0,
        300.0,
        vec![
            RoadLane::through(vec![
                Station::new(200.0, accel, WIDTH),
                Station::new(290.0, 0.5 * WIDTH, WIDTH),
            ])
            .dropped(),
            // Nobody changes from the freeway into the acceleration lane.
            lane(0.5 * WIDTH).marked().changing(false, true),
            lane(-0.5 * WIDTH),
        ],
    );
    let middle = freeway(300.0, 700.0, through());
    let after = freeway(700.0, 1100.0, through());
    let mut ramp = |path: Path| {
        net.add_road(Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0)],
            reverse: vec![],
        })
    };
    let on_ramp = ramp(
        Path::new(p(-260.0, 50.0)).line_to(p(-160.0, 50.0)).cubic_to(
            p(-80.0, 50.0),
            p(-80.0, accel),
            p(0.0, accel),
        ),
    );
    let off_ramp = ramp(
        Path::new(p(700.0, 0.5 * WIDTH))
            .cubic_to(p(800.0, 0.5 * WIDTH), p(850.0, 25.0), p(950.0, 45.0))
            .line_to(p(1050.0, 65.0)),
    );
    for (from, to) in [
        (approach, beside),
        (on_ramp, beside),
        (beside, middle),
        (middle, after),
        (middle, off_ramp),
    ] {
        net.join(from, to);
    }
    (net, [approach, beside, middle, after, on_ramp, off_ramp])
}
