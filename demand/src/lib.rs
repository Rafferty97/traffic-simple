//! Demand, outside the core: vehicles placed in a simulation through its
//! public API, which knows nothing of where they come from.
//!
//! A [`Demand`] is stepped beside the simulation, once after each of its
//! steps: `sim.step(); demand.step(&mut sim);`. For now it holds flows, each a
//! steady stream of vehicles into one lane, as SUMO's flows are: arrivals at
//! exponential headways (Poisson arrivals) from a seeded generator, each
//! vehicle waiting at its entry, in order, until there is room to insert it,
//! as SUMO's insertion backlog does, so demand above capacity queues outside
//! the network rather than vanishing.

use traffic_sim::{DestinationId, Driver, LaneId, Placement, Route, Simulation, VehicleSpec};

mod random;

use random::SplitMix64;

/// A steady stream of vehicles into a lane.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub struct Flow {
    /// The lane its vehicles enter by, each placed with its rear bumper at the
    /// lane's start.
    pub lane: LaneId,
    /// How many vehicles arrive, on average, in vehicles per hour.
    pub per_hour: f64,
    /// Where its vehicles are bound, or, if nowhere, which way they go at
    /// forks is random.
    #[cfg_attr(feature = "serde", serde(default))]
    pub to: Option<DestinationId>,
}

/// A flow of a [`Demand`], by the order it was added in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FlowId(pub u32);

/// A flow, and the vehicles that have arrived at its entry but aren't yet in.
#[derive(Clone, Debug)]
struct Entry {
    flow: Flow,
    /// Its own generator, so one flow's draws don't move another's.
    rng: SplitMix64,
    /// When the next vehicle arrives, in the simulation's time: drawn at the
    /// flow's first step.
    next: Option<f64>,
    /// The first vehicle waiting, drawn when it arrived, and how many more
    /// are waiting behind it.
    head: Option<(Driver, Route)>,
    behind: u32,
}

/// The vehicles a simulation is given: flows, for now. Cloned, it starts
/// again from where it was, as a simulation's state is.
#[derive(Clone, Debug)]
pub struct Demand {
    seed: u64,
    entries: Vec<Entry>,
}

impl Demand {
    /// Demand with nothing in it yet, its flows' generators seeded from
    /// `seed`.
    pub fn new(seed: u64) -> Self {
        Self { seed, entries: Vec::new() }
    }

    /// Adds a flow, its first vehicle arriving a headway after its first step.
    pub fn flow(&mut self, flow: Flow) -> FlowId {
        let index = self.entries.len() as u64;
        let rng = SplitMix64::new(self.seed ^ index.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        self.entries.push(Entry { flow, rng, next: None, head: None, behind: 0 });
        FlowId(index as u32)
    }

    /// Changes `flow`'s rate to `per_hour`, its next arrival drawn afresh at
    /// the next step, as arrivals at exponential headways have no memory of
    /// the last. The vehicles waiting at its entry go on waiting. Panics if it
    /// isn't one of its flows.
    pub fn set_rate(&mut self, flow: FlowId, per_hour: f64) {
        let entry = &mut self.entries[flow.0 as usize];
        entry.flow.per_hour = per_hour;
        entry.next = None;
    }

    /// Its flows, in the order they were added.
    pub fn flows(&self) -> impl Iterator<Item = &Flow> {
        self.entries.iter().map(|e| &e.flow)
    }

    /// How many vehicles are waiting at entries for room, in all.
    pub fn waiting(&self) -> u32 {
        self.entries.iter().map(|e| u32::from(e.head.is_some()) + e.behind).sum()
    }

    /// Brings arrivals up to the simulation's time, then inserts the first
    /// vehicle waiting at each entry if there is room for it: at most one an
    /// entry each step. A lane its class may not use refuses it for good, so
    /// it waits there for ever.
    pub fn step(&mut self, sim: &mut Simulation) {
        let now = sim.time();
        for entry in &mut self.entries {
            let per_hour = entry.flow.per_hour;
            let next = entry.next.get_or_insert_with(|| now + headway(&mut entry.rng, per_hour));
            while *next <= now {
                match entry.head {
                    None => entry.head = Some(arrival(&mut entry.rng, entry.flow.to)),
                    Some(_) => entry.behind += 1,
                }
                *next += headway(&mut entry.rng, per_hour);
            }
            let Some((driver, route)) = entry.head else {
                continue;
            };
            let spec = VehicleSpec::PASSENGER_CAR;
            let lane = entry.flow.lane;
            let limit = sim.network().lane(lane).speed_limit();
            let speed = driver.desired_speed(&spec, limit);
            let at = Placement { lane, s: spec.rear_axle, speed, route };
            if sim.try_insert(spec, driver, at).is_ok() {
                entry.head = match entry.behind {
                    0 => None,
                    _ => {
                        entry.behind -= 1;
                        Some(arrival(&mut entry.rng, entry.flow.to))
                    }
                };
            }
        }
    }
}

/// The time to the next arrival, in seconds, for `per_hour` vehicles an hour
/// on average: exponential, or never for none.
fn headway(rng: &mut SplitMix64, per_hour: f64) -> f64 {
    match per_hour > 0.0 {
        true => -(1.0 - rng.uniform()).ln() * 3600.0 / per_hour,
        false => f64::INFINITY,
    }
}

/// A vehicle arriving: its driver, drawn as the design's vehicle mix has
/// them, and its route, to `to` or random.
fn arrival(rng: &mut SplitMix64, to: Option<DestinationId>) -> (Driver, Route) {
    let driver = Driver {
        // Normal, with mean 1 and deviation 0.05, clamped: nearly every driver
        // on a 50 km/h road wants 45 to 55 km/h.
        speed_factor: (1.0 + 0.05 * rng.normal()).clamp(0.85, 1.15),
        // Uniform, about the defaults.
        courtesy: 2.0 * rng.uniform(),
        politeness: 0.4 * rng.uniform(),
        // Uniform, cubed: most drivers patient, a few not.
        assertiveness: rng.uniform().powi(3),
        seed: rng.next(),
        ..Driver::DEFAULT
    };
    let route = match to {
        Some(destination) => Route::to(destination),
        None => Route::random(rng.next()),
    };
    (driver, route)
}

#[cfg(test)]
mod test;
