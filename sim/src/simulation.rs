//! The [`Simulation`] and its public API: making, stepping, inserting,
//! reading and changing vehicles, signals and destinations, and snapshots.
//! The update pipeline is in `step`, one phase after another, each reading the
//! state, working out what every vehicle decides and applying it; how one
//! vehicle's acceleration is put together from its terms is in `accel`; and
//! the state, and what is derived from it, in `state`.

mod accel;
mod edit;
mod state;
mod step;

use accel::AccelUpdate;
pub use edit::Edited;
pub use state::{Config, SimState};

use std::ops::ControlFlow;

use arrayvec::ArrayVec;
use glam::DVec2;
use slotmap::{Key, SlotMap};

use crate::barrier;
use crate::class::VehicleClass;
use crate::debug::{DebugEvent, DebugSink};
use crate::following::{self, Ahead, Along, Found, Lateral, Occupant, Overlaps, find_leaders};
use crate::junction::{Changed, accept_change, arrive, leave_on_change};
use crate::merge::{self, Merges};
use crate::models::driver::Driver;
use crate::models::lane_change;
use crate::models::lane_change::Params as LaneChangeParams;
use crate::models::routing::{DestinationId, Route, Routes, Step, Way};
use crate::models::signal::{Light, MovementLight};
use crate::models::{acceleration, routing};
use crate::motion::lateral::{LaneChange, fitted_change, plan_change};
use crate::motion::path::{
    Through, extend_path, raise_through, reach, recompute_through, way_beside,
};
use crate::motion::{Course, Trail};
use crate::network::{
    Conflict, Conflicts, JunctionId, LaneId, MovementId, PerLane, SegHint, Side, SimNetwork,
};
use crate::query::Prospect;
use crate::query::find_follower;
use crate::query::{LaneSpeeds, speed_of};
use crate::vehicle::{HeldUp, LaneChangeIntent, Placement, Vehicle, VehicleId, VehicleSpec};

/// The traffic simulation.
pub struct Simulation {
    state: SimState,
    /// Each lane's overlapping lanes outside junctions, from the network.
    overlaps: Overlaps,
    /// Which merge each lane belongs to, from the network and the overlaps.
    merges: Merges,
    /// How far beyond each lane's end the paths through it reach (see [`Through`]).
    through: Through,
    /// Each destination's route table, by destination.
    routes: routing::Tables,
    /// Each lane's speed profile, its limit lowered for its bends, from the
    /// network.
    profiles: acceleration::Profiles,
    /// Where each junction's lanes conflict, from the network.
    conflicts: Conflicts,
    /// Scratch space for the longitudinal update's decisions, reused between
    /// updates.
    decisions: Vec<AccelUpdate>,
    /// Scratch space for the longitudinal update: each vehicle held up by a
    /// leader, by that leader, before the leader keeps the one it holds up most.
    held: Vec<(VehicleId, HeldUp)>,
    /// Scratch space for vehicles whose path grew, that entered a junction or
    /// that committed past or were released from a barrier in a step, which
    /// may arrive at junctions: emptied as the step ends.
    arrivals: Vec<VehicleId>,
    /// Vehicles to remove: those that left the network in a step's motion,
    /// removed at its end, and those [`Simulation::remove`] queued, removed
    /// first thing in the next step. Not part of the state, so a snapshot
    /// taken between a removal asked for and the next step doesn't carry it.
    removals: Vec<VehicleId>,
    /// Scratch space for a junction's scans: the lanes they found no one on, or
    /// beyond, and those they found someone on, or beyond. Reused.
    scan_empty: Vec<LaneId>,
    scan_kept: Vec<LaneId>,
    /// Scratch space for the junctions' updates. Reused.
    junction_scratch: crate::junction::Scratch,
    /// Scratch space for a lane change: the path of the vehicle as it would
    /// be. Reused.
    spare_path: Vec<LaneId>,
    /// Scratch space for vehicles that lost a record on a lane they had left.
    departed: Vec<VehicleId>,
    /// Scratch space for lane-change decisions, reused between steps: each
    /// vehicle's lane-change state afterwards, and what it decided.
    lane_decisions: Vec<lane_change::Decided>,
    /// Scratch space: the gaps asked for in a step, by the driver's place in
    /// `lane_decisions`, with its incentive to change that way.
    asks: Vec<(usize, Side, lane_change::Incentives)>,
    /// Scratch space: each lane's speeds, for averages over stretches ahead.
    lane_speeds: PerLane<LaneSpeeds>,
    /// Scratch space: what a lane change would do, for each vehicle whose
    /// intent asks, sorted by vehicle, measured at a lane-change update for the
    /// lane-change model to judge then, and for its terms at the longitudinal
    /// update after.
    prospects: Vec<(VehicleId, Prospect)>,
}

/// Why [`Simulation::try_insert`] refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum InsertError {
    /// Its leader or follower there would have to brake harder than safely.
    #[error("no safe room at that position")]
    NoRoom,
    /// Its class may not use the lane.
    #[error("its class may not use that lane")]
    NotAllowed,
}

/// How many records a lane change may gain a vehicle, on its new lane and those
/// overlapping it: more is unheard of, and refused.
const MAX_GAINS: usize = 16;

/// Why [`Simulation::change_lane`] refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum LaneChangeError {
    /// The vehicle isn't in the simulation.
    #[error("no such vehicle")]
    NoVehicle,
    /// It is already changing lanes.
    #[error("a lane change is already in progress")]
    InProgress,
    /// Its lane has no neighbour on that side.
    #[error("no lane on that side")]
    NoNeighbor,
    /// The network doesn't permit changing into the neighbour, its class may
    /// not use it, or the vehicle runs on rails.
    #[error("changing into that lane isn't permitted, or the vehicle is on rails")]
    NotPermitted,
    /// The change would run into a junction, or be made in one, that can't
    /// take it as its vehicles are now: another that can no longer give way
    /// is in the way of the lane it would be on.
    #[error("a junction can't take the change for now")]
    Junction,
    /// No change fits before the lanes beside its path run out. Only a
    /// driver's own change is refused for it: one asked for with
    /// [`Simulation::change_lane`] is made at its unhurried length
    /// regardless.
    #[error("no change fits in the room left")]
    NoRoom,
}

impl Simulation {
    /// Creates a simulation of `network` with default configuration: steps of
    /// 1/30 s, which halves the cost of a second of traffic against 1/60 s and
    /// still moves a vehicle at 50 km/h under half a metre a step, and the
    /// decisions every third step, at 10 Hz.
    pub fn new(network: SimNetwork) -> Self {
        let config = Config {
            dt: 1.0 / 30.0,
            macro_step: 3,
            lane_change: LaneChangeParams::DEFAULT,
        };
        Self::with_config(network, config)
    }

    /// Creates a simulation of `network`: an empty simulation, with the
    /// network added to it in one edit (see [`Simulation::edit_network`]).
    pub fn with_config(network: SimNetwork, config: Config) -> Self {
        let state = SimState {
            network: SimNetwork::new(),
            vehicles: SlotMap::with_key(),
            drivers: Default::default(),
            longitudinal: Default::default(),
            lane_changing: Default::default(),
            routing: Default::default(),
            occupants: PerLane::new(),
            queues: Default::default(),
            caps: Vec::new(),
            config,
            frame: 0,
            signals: Default::default(),
            destinations: Vec::new(),
        };
        let mut sim = Self::restore(state);
        sim.edit_network(|empty| {
            *empty = network;
            empty.changed_from_nothing();
        });
        sim
    }

    /// The current state of the simulation, which can be serialized and restored.
    pub fn state(&self) -> &SimState {
        &self.state
    }

    /// A simulation exactly as it was in `state`.
    pub fn restore(mut state: SimState) -> Self {
        assert!(
            state.config.dt > 0.0 && state.config.macro_step > 0,
            "{:?}",
            state.config
        );

        // What a saved network leaves out, worked out again, and what it
        // tracked while being built forgotten: this simulation starts from it.
        state.network.take_changes();
        state.network.derive_curvatures();

        // A freeze frame from before its network had signals starts them
        // afresh, and every junction has a queue.
        state.signals.sync(&state.network);
        for (junction, _) in state.network.junctions() {
            state.queues.entry(junction).expect("a junction of the network").or_default();
        }

        // Compute derived state.
        let network = &state.network;
        let overlaps = following::overlaps(network);
        let merges = merge::merges(network, &overlaps);
        let mut through = network.per_lane(0.0);
        let paths = state.vehicles.values().map(|v| v.path.as_slice());
        recompute_through(network, &mut through, paths);
        let routes = routing::Tables::new(network, &state.destinations);
        let profiles = acceleration::Profiles::new(network);
        let conflicts = Conflicts::new(network);

        Self {
            state,
            overlaps,
            merges,
            through,
            routes,
            profiles,
            conflicts,
            // Scratch space, cleared before every use.
            decisions: Vec::new(),
            held: Vec::new(),
            arrivals: Vec::new(),
            removals: Vec::new(),
            scan_empty: Vec::new(),
            scan_kept: Vec::new(),
            junction_scratch: Default::default(),
            spare_path: Vec::new(),
            departed: Vec::new(),
            lane_decisions: Vec::new(),
            asks: Vec::new(),
            lane_speeds: PerLane::new(),
            prospects: Vec::new(),
        }
    }

    /// A signal movement's light now, and for how many steps it has shown it.
    ///
    /// Panics if the movement's plan isn't the network's.
    pub fn light(&self, movement: MovementId) -> MovementLight {
        self.state.light(movement)
    }

    /// Sets a signal movement's light to `light` at the next step, and holds
    /// it there, its plan's say no longer counting, until it is released
    /// ([`Simulation::release_light`]). While one of a phase's movements is
    /// set, the phase lasts its duration from when it began, not from when
    /// its movements are all green. Setting conflicting movements green
    /// together is the caller's business: the junction still keeps vehicles
    /// apart.
    ///
    /// Panics if the movement's plan isn't the network's.
    pub fn set_light(&mut self, movement: MovementId, light: Light) {
        self.state.signals.set_light(movement, Some(light));
    }

    /// Hands a signal movement's light back to its plan, which takes it on
    /// from where it is: a green the plan doesn't want turns amber, then red,
    /// and a red it wants turns green once its conflicts have cleared.
    ///
    /// Panics if the movement's plan isn't the network's.
    pub fn release_light(&mut self, movement: MovementId) {
        self.state.signals.set_light(movement, None);
    }

    /// The light a signal movement is set to, if it is (see
    /// [`Simulation::set_light`]).
    pub fn set_light_of(&self, movement: MovementId) -> Option<Light> {
        self.state.signals.set_light_of(movement)
    }

    /// Where two lanes in the same junction conflict, seen from `mine`, if they
    /// do, as the simulation works it out from the network.
    pub fn conflict_between(&self, mine: LaneId, theirs: LaneId) -> Option<&Conflict> {
        self.conflicts.between(&self.state.network, mine, theirs)
    }

    /// Sets whether junctions lift vehicles in their queues, which they do
    /// unless told not to. Without it every vehicle goes through in the order
    /// it joined: slower, and unlike drivers, since nobody filters through a
    /// gap, but as safe. For tests that show the queue's invariants and a
    /// junction's freedom from deadlock don't rest on lifting; not part of
    /// a simulation's state, so not saved with it.
    pub fn set_queue_lifting(&mut self, lifting: bool) {
        self.junction_scratch.unlifted = !lifting;
    }

    /// Where a lane's first conflict with the rest of its junction starts along
    /// it, if it is in one and has one.
    pub fn conflict_start(&self, lane: LaneId) -> Option<f64> {
        self.conflicts.start(&self.state.network, lane)
    }

    /// The network being simulated.
    pub fn network(&self) -> &SimNetwork {
        &self.state.network
    }

    /// Simulated time since the simulation was created, in seconds.
    pub fn time(&self) -> f64 {
        self.state.time()
    }

    /// Inserts a vehicle on the centerline of a lane, facing along it, without
    /// checking for room. See [`Simulation::try_insert`] for a checked insert.
    ///
    /// It starts with zero acceleration, which it holds until the next longitudinal model update.
    pub fn insert(&mut self, spec: VehicleSpec, driver: Driver, at: Placement) -> VehicleId {
        let built = self.build_vehicle(spec, driver, at);
        self.register(built)
    }

    /// Inserts a vehicle as [`Simulation::insert`] does, but only where there is
    /// safe room for it.
    ///
    /// Its speed is `at.speed`, capped at its new leader's speed. It is refused if
    /// it would overlap another vehicle, or if it or its new follower would have to
    /// brake harder than `SAFE_BRAKING`, 4 m/s², because of it. Its follower is the nearest vehicle behind it on its lane, or
    /// at the end of a lane leading into it.
    pub fn try_insert(
        &mut self,
        spec: VehicleSpec,
        driver: Driver,
        at: Placement,
    ) -> Result<VehicleId, InsertError> {
        if !self.state.network.lane(at.lane).allows().contains(spec.class) {
            return Err(InsertError::NotAllowed);
        }
        let (mut vehicle, route, driver, seed) = self.build_vehicle(spec, driver, at);
        // Leader and follower split the lane at its rear, so any vehicle alongside
        // is one or the other, with no gap, and refuses the insertion.
        let rear = vehicle.lane_pos.s - spec.rear_axle;
        // No faster than the nearest leader, and braking gently enough for all,
        // ghosts and the stop line at the end of its path included. The search
        // goes nearest first, so the speed is capped before anything is checked,
        // and it stops at the first that refuses.
        let mut speed = vehicle.speed;
        let mut nearest = true;
        find_leaders(&self.state, &vehicle, Along::Inserting, 0.0, |found| {
            let Found::Ahead(ahead, gap, _) = found else {
                return ControlFlow::Continue(());
            };
            let leader_speed = speed_of(&self.state.vehicles, ahead);
            if nearest && !matches!(ahead, Ahead::PathEnd | Ahead::Barrier { .. }) {
                speed = speed.min(leader_speed);
            }
            nearest = false;
            let accel = acceleration::interaction(&spec, speed, gap, leader_speed);
            match gap <= 0.0 || accel < -acceleration::SAFE_BRAKING {
                true => ControlFlow::Break(InsertError::NoRoom),
                false => ControlFlow::Continue(()),
            }
        })
        .continue_ok()?;
        vehicle.speed = speed;

        // A key that matches no vehicle, since this one isn't inserted yet.
        let follower = find_follower(&self.state, &self.through, at.lane, rear, VehicleId::null());
        if let Some((follower, gap)) = follower {
            let f = &self.state.vehicles[follower];
            let accel = acceleration::interaction(&f.spec, f.speed, gap, vehicle.speed);
            if gap <= 0.0 || accel < -acceleration::SAFE_BRAKING {
                return Err(InsertError::NoRoom);
            }
        }

        Ok(self.register((vehicle, route, driver, seed)))
    }

    /// A vehicle placed on a lane's centerline, facing along it, not yet in the simulation.
    fn build_vehicle(
        &self,
        spec: VehicleSpec,
        driver: Driver,
        at: Placement,
    ) -> (Vehicle, Route, Driver, u64) {
        let lane = self.state.network.lane(at.lane);
        let lane_pos = lane.geometry().lane_pos(at.s, 0.0);
        let (pos, dir) = (
            lane.geometry().lane_to_world(lane_pos),
            lane.geometry().tangent_at(lane_pos),
        );
        let front_s = at.s + spec.wheelbase();
        let mut vehicle = Vehicle {
            spec,
            pos,
            dir,
            speed: at.speed,
            accel: 0.0,
            front_s,
            front_hint: Default::default(),
            // Set once its path is known, below.
            trail: Trail::new(front_s, pos + spec.wheelbase() * dir, dir),
            path: vec![at.lane],
            path_reach: Default::default(),
            lane_pos,
            old_side: None,
            lane_change: None,
            intent: LaneChangeIntent::None,
            // Counted once its path is known, below.
            committed: 0,
            stopped_at: None,
            held_up: None,
        };
        // Its driver's own generator, from its seed and where it starts, so
        // drivers don't wander in step: its lane by its slot, without the
        // slot's version, which for a network built in one go counts its lanes
        // from 1.
        let slot = slotmap::Key::data(&at.lane).as_ffi() & u64::from(u32::MAX);
        let seed = driver.seed ^ (at.s.to_bits()).rotate_left(17) ^ (slot - 1);
        if let Route::Destination(destination) = at.route {
            assert!(
                (destination.0 as usize) < self.state.destinations.len(),
                "no {destination:?}"
            );
        }
        let needed = reach(&vehicle, at.s, None);
        let mut route = at.route;
        vehicle.path_reach = extend_path(
            &self.state.network,
            &mut vehicle.path,
            &mut route,
            &self.routes,
            vehicle.spec.class,
            at.s,
            needed,
        );
        // Its front axle a wheelbase along the lane, its body pointing at it from
        // its rear axle's point on the lane, and its rear axle a wheelbase
        // behind its front: on a bend, a little nearer the front than that
        // point. It trails from there (see `Trail`).
        let mut hint = SegHint::default();
        let front = Course::of(&vehicle).point(&self.state.network, front_s, &mut hint);
        let dir = (front - pos).normalize();
        vehicle.trail = Trail::new(front_s, front, dir);
        // Its pose as its trail has it, as every prediction from it will.
        let (_, pose) =
            Course::of(&vehicle).pose(&self.state.network, vehicle.trail, front_s, &mut hint);
        vehicle.front_hint = hint;
        vehicle.pos = pose.rear;
        vehicle.dir = pose.dir;
        vehicle.lane_pos = lane.geometry().world_to_lane_near(pose.rear, lane_pos);
        vehicle.committed = barrier::crossed(&self.state.network, &vehicle);
        (vehicle, route, driver, seed)
    }

    /// Adds a built vehicle to the simulation and to its lane's occupants.
    fn register(&mut self, built: (Vehicle, Route, Driver, u64)) -> VehicleId {
        let (vehicle, route, driver, seed) = built;
        raise_through(&self.state.network, &mut self.through, &vehicle.path);
        let lane_id = vehicle.path[0];
        let lane_pos = vehicle.lane_pos;
        let speed = vehicle.speed;
        let id = self.state.vehicles.insert(vehicle);
        self.state.drivers.insert(id, driver, seed);
        self.state.longitudinal.insert(id, speed);
        self.state.lane_changing.insert(id, &driver);
        self.state.routing.insert(id, route);
        let occupant = Occupant::new(
            &self.state.network,
            lane_id,
            id,
            &self.state.vehicles[id],
            lane_pos,
            Lateral::InLane,
        );
        // Inserted with room to spare, not cutting in: settled.
        let occupant = Occupant { age: acceleration::SETTLED, ..occupant };
        let list = &mut self.state.occupants[lane_id];
        let index = list.partition_point(|o| o.s() <= occupant.s());
        list.insert(index, occupant);
        let SimState { network, vehicles, occupants, queues, .. } = &mut self.state;
        let overlaps = &self.overlaps;
        following::join_overlaps(network, overlaps, occupants, id, &vehicles[id], lane_id);
        arrive(
            network,
            &self.conflicts,
            occupants,
            queues,
            id,
            &vehicles[id],
        );
        id
    }

    /// Queues a vehicle for removal, which the next step carries out first, as
    /// it removes vehicles that leave the network. Until then it is still in
    /// the simulation. Returns whether there is such a vehicle.
    pub fn remove(&mut self, id: VehicleId) -> bool {
        let exists = self.state.vehicles.contains_key(id);
        if exists && !self.removals.contains(&id) {
            self.removals.push(id);
        }
        exists
    }

    /// Removes the vehicles queued for removal (see [`Simulation::remove`]),
    /// each with a [`DebugEvent::VehicleRemoved`].
    fn apply_removals<S: DebugSink>(&mut self, sink: &mut S) {
        let mut removals = std::mem::take(&mut self.removals);
        for &id in &removals {
            self.remove_now(id, sink);
        }
        removals.clear();
        self.removals = removals;
    }

    /// Removes a vehicle now, and every record of it. Scans every lane's
    /// occupants, so it is not for hot paths.
    fn remove_now<S: DebugSink>(&mut self, id: VehicleId, sink: &mut S) {
        if !self.state.vehicles.contains_key(id) {
            return;
        }
        for list in self.state.occupants.values_mut() {
            list.retain(|o| o.id != id);
        }
        for queue in self.state.queues.values_mut() {
            queue.order.retain(|&q| q != id);
        }
        self.forget(id, sink);
    }

    /// Removes a vehicle that no lane or junction has a record of any more,
    /// with the models' state for it.
    fn forget<S: DebugSink>(&mut self, id: VehicleId, sink: &mut S) {
        self.state.caps.retain(|&(c, _)| c != id);
        self.state.drivers.remove(id);
        self.state.longitudinal.remove(id);
        self.state.lane_changing.remove(id);
        self.state.routing.remove(id);
        sink.record(|| DebugEvent::VehicleRemoved(id));
        self.state.vehicles.remove(id);
    }

    /// Whether a vehicle is finishing a stop, or staying at rest until it can
    /// move off properly.
    pub fn stopping(&self, id: VehicleId) -> bool {
        self.state.vehicles.contains_key(id) && self.state.longitudinal.stopping(id)
    }

    /// How far short of the barrier it is heading for a vehicle will stop, in
    /// meters.
    pub fn line_gap(&self, id: VehicleId) -> Option<f64> {
        self.state.vehicles.contains_key(id).then(|| self.state.drivers.line_gap(id))
    }

    /// A vehicle's driver's traits.
    pub fn driver(&self, id: VehicleId) -> Option<&Driver> {
        self.state.drivers.get(id)
    }

    /// How a vehicle chooses its way at forks, as it is now.
    pub fn route(&self, id: VehicleId) -> Option<Route> {
        self.state.routing.get(id)
    }

    /// Registers a destination, a set of lanes that vehicles may be routed to
    /// (see [`Route::to`]), and returns its id. Its route table is worked out
    /// now, so this is for setting up, not for every frame.
    pub fn add_destination(&mut self, lanes: &[LaneId]) -> DestinationId {
        let routes = Routes::build(&self.state.network, lanes);
        self.state.destinations.push(lanes.to_vec());
        self.routes.push(routes);
        DestinationId(self.state.destinations.len() as u32 - 1)
    }

    /// Each destination's route table, for tests that measure incentives.
    #[cfg(test)]
    pub(crate) fn routes(&self) -> &crate::models::routing::Tables {
        &self.routes
    }

    /// A destination's lanes.
    pub fn destination(&self, id: DestinationId) -> &[LaneId] {
        &self.state.destinations[id.0 as usize]
    }

    /// How long a vehicle of `class` takes from the start of `lane` to
    /// `destination` at the speed limits, each road counted once, in seconds,
    /// and how many lane changes it needs from there: `None` if there is no way
    /// on lanes it may use.
    pub fn time_to(
        &self,
        destination: DestinationId,
        class: VehicleClass,
        lane: LaneId,
    ) -> Option<(f64, u32)> {
        let entry = self.routes.destination(destination).get(class).get(lane);
        entry.way().then(|| (f64::from(entry.time), entry.changes()))
    }

    /// The way a vehicle of `class` has from the start of `lane` to
    /// `destination`, as the route table has it: its time, the deadlines of
    /// the lane changes it needs, and its fallback's time. `None` if there is
    /// no way on lanes it may use.
    pub fn way(
        &self,
        destination: DestinationId,
        class: VehicleClass,
        lane: LaneId,
    ) -> Option<Way> {
        let entry = self.routes.destination(destination).get(class).get(lane);
        entry.way().then(|| Way::from(entry))
    }

    /// The steps of a vehicle's way ahead, from `from` meters along the first
    /// lane of its path, such as its front axle, [`Vehicle::front_s`]: along
    /// the lanes of its path, then, toward a destination, on by the lanes it
    /// would choose at each fork to a lane of its destination, crossing to
    /// the lane beside for each lane change its way needs. On a random
    /// route, along its path alone, as its choices past that aren't made.
    ///
    /// It is what the vehicle would do if it kept to its way and made each
    /// lane change at the last: over `room` meters, done by its deadline
    /// with as much left for each change after it, or where the lanes part
    /// if that is sooner; and over less, down to `least`, where it is nearly
    /// there. One it has less than that left for is missed, and the way goes
    /// on by its fallback. A vehicle may make a change anywhere before.
    ///
    /// `None` if there is no such vehicle. For drawing a route and for
    /// looking into one, not for every vehicle every step: it walks the whole
    /// way.
    pub fn way_ahead(&self, id: VehicleId, from: f64, room: f64, least: f64) -> Option<Vec<Step>> {
        let vehicle = self.state.vehicles.get(id)?;
        let route = self.state.routing.get(id)?;
        let ends = match route {
            Route::Destination(to) => &self.state.destinations[to.0 as usize][..],
            Route::Random { .. } => &[],
        };
        Some(routing::ahead(
            &self.state.network,
            &self.routes,
            route,
            vehicle.spec.class,
            ends,
            (vehicle.path(), from),
            [room, least],
        ))
    }

    /// A vehicle, if it is still in the simulation.
    pub fn get(&self, id: VehicleId) -> Option<&Vehicle> {
        self.state.vehicles.get(id)
    }

    /// Every vehicle in the simulation.
    pub fn vehicles(&self) -> impl Iterator<Item = (VehicleId, &Vehicle)> {
        self.state.vehicles.iter()
    }

    /// A lane's occupants, sorted by `s`.
    pub fn occupants(&self, lane: LaneId) -> &[Occupant] {
        &self.state.occupants[lane]
    }

    /// The vehicles in a junction's queue, those that can no longer stop
    /// comfortably short of their first conflict there, highest first: of two
    /// whose ways conflict, once either can't stop comfortably short of it, the
    /// lower gives way to the higher.
    pub fn queue(&self, junction: JunctionId) -> &[VehicleId] {
        &self.state.queues[junction].order
    }

    /// The lanes of a junction that vehicles not yet committed may be
    /// approaching, in the order they were first approached.
    pub fn approaching(&self, junction: JunctionId) -> &[LaneId] {
        &self.state.queues[junction].approaching
    }

    /// The vehicle whose body is nearest to `point`, if any is within `tolerance`.
    ///
    /// If the point is inside several bodies, the one whose center is nearest wins.
    pub fn vehicle_at(&self, point: DVec2, tolerance: f64) -> Option<VehicleId> {
        self.state
            .vehicles
            .iter()
            .map(|(id, v)| (id, v.distance_to(point), v.center().distance(point)))
            .filter(|&(_, dist, _)| dist <= tolerance)
            .min_by(|a, b| a.1.total_cmp(&b.1).then(a.2.total_cmp(&b.2)))
            .map(|(id, ..)| id)
    }

    /// Imposes a maximum speed on a vehicle, in m/s, until
    /// [`Simulation::release`], replacing any it had. Above it, the vehicle brakes
    /// at its comfortable deceleration; nearing it from below, it eases up to it.
    /// A cap of 0 brakes it to a stop and holds it there.
    pub fn cap_speed(&mut self, id: VehicleId, max_speed: f64) {
        if !self.state.vehicles.contains_key(id) {
            return;
        }
        match self.state.caps.iter_mut().find(|(c, _)| *c == id) {
            Some(cap) => cap.1 = max_speed.max(0.0),
            None => self.state.caps.push((id, max_speed.max(0.0))),
        }
    }

    /// The maximum speed imposed on a vehicle, if any.
    pub fn speed_cap(&self, id: VehicleId) -> Option<f64> {
        self.state.caps.iter().find(|(c, _)| *c == id).map(|&(_, max)| max)
    }

    /// Makes a vehicle brake to a stop and wait, until [`Simulation::release`]: a
    /// speed cap of 0.
    pub fn hold(&mut self, id: VehicleId) {
        self.cap_speed(id, 0.0);
    }

    /// Lifts any speed cap on a vehicle, held or not.
    pub fn release(&mut self, id: VehicleId) {
        self.state.caps.retain(|&(c, _)| c != id);
    }

    /// Whether a vehicle is held to a stop: capped at 0.
    pub fn is_held(&self, id: VehicleId) -> bool {
        self.speed_cap(id) == Some(0.0)
    }

    /// Changes a vehicle into the lane beside it on `side`, if permitted.
    ///
    /// The vehicle's lane switches at once and it joins the new lane's occupants.
    /// Its pose doesn't move: it is now off-center on its new lane, and path
    /// tracking steers it onto the centerline along a cubic. It stays on its old
    /// lane's occupants until its rear has left that lane.
    ///
    /// If the vehicle was indicating a change to this side, its ghost becomes its
    /// record on the new lane. An intent to the other side is cancelled.
    pub fn change_lane(&mut self, id: VehicleId, side: Side) -> Result<(), LaneChangeError> {
        self.change_lane_if(id, side, false)
    }

    /// As [`Simulation::change_lane`], and if `fitting`, only where a change
    /// fits before the lanes beside the vehicle's path run out, along the way
    /// it would take from the lane beside it (see
    /// [`crate::motion::lateral::fitted_change`]), as a driver's own change
    /// is made.
    pub(crate) fn change_lane_if(
        &mut self,
        id: VehicleId,
        side: Side,
        fitting: bool,
    ) -> Result<(), LaneChangeError> {
        let indicating = self.state.vehicles.get(id).and_then(|v| v.intent.indicating());
        if indicating.is_some_and(|s| s != side) {
            self.cancel_intent(id);
        }
        let vehicle = self.state.vehicles.get_mut(id).ok_or(LaneChangeError::NoVehicle)?;
        if vehicle.lane_change.is_some() {
            return Err(LaneChangeError::InProgress);
        }
        let neighbor = self
            .state
            .network
            .lane(vehicle.path[0])
            .adj(side)
            .ok_or(LaneChangeError::NoNeighbor)?;
        if !vehicle.may_change_into(&self.state.network, &neighbor) {
            return Err(LaneChangeError::NotPermitted);
        }

        // As long as fits before the lanes beside run out, if its unhurried
        // one doesn't.
        let hurried = self.state.config.lane_change.hurried_time;
        let route = self.state.routing.get(id);
        let after = way_beside(
            &self.state.network,
            &self.routes,
            route,
            vehicle.spec.class,
            neighbor.lane,
            vehicle.path.len(),
        );
        let length = fitted_change(&self.state.network, vehicle, side, hurried, &after);
        // A driver's own change is only one that fits: the room it judged
        // by may have been along another way than it would now take.
        if fitting && length.is_none() {
            return Err(LaneChangeError::NoRoom);
        }
        let (lane_pos, change) = plan_change(&self.state.network, vehicle, neighbor.lane, length);
        let old_lane = vehicle.path[0];
        // The vehicle as the change would leave it, and its route: worked
        // out apart, so that nothing has changed should a junction not take
        // it.
        // Its path copied into the spare, kept for the purpose, a copy takes no
        // memory of its own.
        let path = std::mem::take(&mut vehicle.path);
        let mut after = vehicle.clone();
        after.path = std::mem::take(&mut self.spare_path);
        after.path.clone_from(&path);
        vehicle.path = path;
        let mut route = self.state.routing.get(id);
        {
            let vehicle = &mut after;
            // The front axle carries on from where it is, at the quintic's
            // start, and trails from there along its new course: where its
            // course placed it, not rebuilt from its rear axle and heading,
            // which can round differently.
            let mut hint = vehicle.front_hint;
            let (_, now) = Course::of(vehicle).pose(
                &self.state.network,
                vehicle.trail,
                vehicle.front_s,
                &mut hint,
            );
            let front = now.front;
            vehicle.trail = Trail::new(change.s0, front, vehicle.dir);
            vehicle.front_s = change.s0;
            vehicle.path.clear();
            vehicle.path.push(neighbor.lane);
            vehicle.lane_pos = lane_pos;
            vehicle.old_side = Some(side.opposite());
            vehicle.intent = LaneChangeIntent::None;
            // Its barriers are now others, counted once its path is known, below.
            vehicle.stopped_at = None;
            let needed = reach(vehicle, lane_pos.s, Some(change.end()));
            if let Some(route) = route.as_mut() {
                vehicle.path_reach = extend_path(
                    &self.state.network,
                    &mut vehicle.path,
                    route,
                    &self.routes,
                    vehicle.spec.class,
                    lane_pos.s,
                    needed,
                );
            }
            vehicle.committed = barrier::crossed(&self.state.network, vehicle);
            // Its course across, laid out along the path it would know.
            let from = side.opposite();
            let course = LaneChange::lay(&self.state.network, &vehicle.path, front, change, from);
            vehicle.lane_change = Some(Box::new(course));
            // Its pose as its trail has it, as every prediction from it
            // will: where it was, to within rounding.
            let mut hint = SegHint::default();
            let (_, pose) =
                Course::of(vehicle).pose(&self.state.network, vehicle.trail, change.s0, &mut hint);
            (vehicle.pos, vehicle.dir, vehicle.front_hint) = (pose.rear, pose.dir, hint);
        }
        // The records it would gain: on its new lane, and on every lane
        // overlapping that one that it isn't on yet, as below.
        let has = |lane: LaneId| self.state.occupants[lane].iter().any(|o| o.is_record_of(id));
        let mut gains = ArrayVec::<(LaneId, f64), MAX_GAINS>::new();
        let on = Occupant::new(
            &self.state.network,
            neighbor.lane,
            id,
            &after,
            lane_pos,
            Lateral::Converging,
        );
        gains.push((neighbor.lane, on.s()));
        for p in self.overlaps[neighbor.lane].iter().filter(|p| !has(p.lane)) {
            let on = following::record(&self.state.network, &self.overlaps, p.lane, id, &after);
            if gains.try_push((p.lane, on.s())).is_err() {
                self.spare_path = after.path;
                return Err(LaneChangeError::Junction);
            }
        }
        // A junction it runs into, or is made in, makes way for it as it would
        // then be, or it isn't made.
        let body = after.spec.wheelbase() + after.spec.length;
        let changed = Changed {
            id,
            vehicle: &after,
            gains: &gains,
            reach: body + change.length,
        };
        let scratch = &mut self.junction_scratch;
        let Some(keeps) = accept_change(&mut self.state, scratch, &self.conflicts, changed) else {
            self.spare_path = after.path;
            return Err(LaneChangeError::Junction);
        };
        self.spare_path = std::mem::replace(&mut self.state.vehicles[id], after).path;
        if let Some(route) = route {
            *self.state.routing.route_mut(id) = route;
        }
        self.state.drivers.new_barrier(id);
        raise_through(
            &self.state.network,
            &mut self.through,
            &self.state.vehicles[id].path,
        );

        let list = &mut self.state.occupants[neighbor.lane];
        if let Some(ghost) = list.iter_mut().find(|o| o.id == id && o.is_ghost()) {
            ghost.lateral = Lateral::Converging;
            ghost.age = 0.0;
        } else {
            let occupant = Occupant::new(
                &self.state.network,
                neighbor.lane,
                id,
                &self.state.vehicles[id],
                lane_pos,
                Lateral::Converging,
            );
            let index = list.partition_point(|o| o.s() <= occupant.s());
            list.insert(index, occupant);
        }
        let SimState { network, vehicles, occupants, queues, .. } = &mut self.state;
        let overlaps = &self.overlaps;
        let vehicle = &vehicles[id];
        // Its course has changed, so every other record it has is classified
        // afresh, set here rather than left to the next occupancy update, so
        // searches before then see it.
        following::reclassify(network, overlaps, occupants, id, vehicle, old_lane, false);
        following::join_overlaps(network, overlaps, occupants, id, vehicle, neighbor.lane);
        let conflicts = &self.conflicts;
        leave_on_change(network, conflicts, vehicles, occupants, queues, id, &keeps);
        arrive(network, conflicts, occupants, queues, id, vehicle);
        Ok(())
    }

    /// Starts a vehicle indicating a change to `side`: it gets a ghost record in
    /// the target lane's occupants.
    pub(crate) fn indicate(&mut self, id: VehicleId, side: Side) {
        let vehicle = &self.state.vehicles[id];
        let current = self.state.network.lane(vehicle.path[0]);
        let Some(neighbor) = current.adj(side) else {
            return;
        };
        let target = self.state.network.lane(neighbor.lane);
        let hint = target.geometry().lane_pos(
            vehicle.lane_pos.s / current.geometry().length() * target.geometry().length(),
            0.0,
        );
        let ghost = Occupant::ghost(&self.state.network, neighbor.lane, id, vehicle, hint);
        let list = &mut self.state.occupants[neighbor.lane];
        let index = list.partition_point(|o| o.s() <= ghost.s());
        list.insert(index, ghost);
        // Its gap measured at its whole time headway, until the lane-change model
        // asks for the share it judges at.
        let since = self.time();
        let check = Some(1.0);
        self.state.vehicles[id].intent = LaneChangeIntent::Indicating { side, since, check };
    }

    /// Stops a vehicle indicating, removing its ghost.
    pub(crate) fn cancel_intent(&mut self, id: VehicleId) {
        let Some(vehicle) = self.state.vehicles.get_mut(id) else {
            return;
        };
        let Some(side) = vehicle.intent.indicating() else {
            return;
        };
        vehicle.intent = LaneChangeIntent::None;
        if let Some(neighbor) = self.state.network.lane(vehicle.path[0]).adj(side) {
            following::remove_ghost(&mut self.state.occupants, neighbor.lane, id);
        }
    }

    /// How the simulation steps.
    pub fn config(&self) -> Config {
        self.state.config
    }
}

#[cfg(test)]
pub(crate) mod test;
