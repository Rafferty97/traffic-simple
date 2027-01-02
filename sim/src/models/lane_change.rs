//! LMRS, the Lane-change Model with Relaxation and Synchronization (Schakel,
//! Knoop and van Arem, 2012): whether a driver wants to change lanes, from
//! desires for its route, for speed and for keeping to one side, and whether
//! the gap lets it.
//!
//! At each update, each driver's desire for each side is worked out cheaply, from
//! how fast traffic goes in each lane ahead, and smoothed over time. Only once
//! it reaches the threshold for a free lane change does the driver check the
//! gap, which takes searches of the network; a check that fails waits a few
//! updates before the next. With enough desire it indicates and synchronises
//! with the target lane, and with more, followers there make room for it. It
//! never indicates while it has no room ahead to change, gap or not.
//!
//! The whole model lives here; the rest of the simulation sees only each
//! vehicle's intent and the model's own state, opaque to it. At each
//! lane-change update, [`decide`] measures each driver's incentives cheaply
//! (`measure`) and judges the gaps the core has just measured for the drivers
//! whose intent asked at the update before (see `query::Prospect`), and returns what
//! each decided for the simulation to carry out: indicating, cancelling, or
//! changing lanes, and whether it wants to change and to have a gap measured.
//! So a driver first asks for a gap, and judges it an update later, on what it
//! sees then. At each longitudinal update, [`terms`] adds synchronisation and
//! making room to a driver's acceleration.

mod measure;
mod update;

#[cfg(test)]
pub(crate) use measure::incentives;
pub(crate) use update::{Decided, View, decide, terms};

use slotmap::SecondaryMap;

use crate::debug::{Field, Fields};
use crate::models::acceleration::SAFE_BRAKING;
use crate::models::routing::Need;
use crate::network::Side;
use crate::query::Gap;
use crate::vehicle::{LaneChangeIntent, VehicleId, VehicleSpec};

/// Desire at which a driver changes lanes if the gap lets it, after indicating
/// for [`MIN_INDICATING`].
pub(crate) const D_FREE: f64 = 0.365;
/// Desire at which a driver indicates even without a gap, and adjusts its
/// speed to the target lane's: synchronisation.
pub(crate) const D_SYNC: f64 = 0.577;
/// Desire at which followers in the target lane make room for the driver.
pub(crate) const D_COOP: f64 = 0.788;
/// The least speed of a leader in the target lane that a driver synchronises
/// with, in m/s. Falling in behind one at a crawl means all but stopping, and
/// behind one stopped alongside, waiting for a gap only it can open: a wait
/// nothing ends if it is waiting in turn, as in a junction, on vehicles waiting
/// on this one. So the driver goes on, and looks for a gap further along; one
/// whose route can't do without the change stops where it must be made by (see
/// `routing::must_change_within`). OpenTrafficSim has drivers under 9 km/h
/// creep rather than synchronise, though not where the leader is as slow, and
/// SUMO's pass a leader that has waited 5 s.
pub(crate) const SYNC_SPEED: f64 = 3.0;
/// The speed difference, in m/s, that makes a full desire to change lanes for
/// speed: 69.6 km/h.
pub(crate) const V_GAIN: f64 = 69.6 / 3.6;
/// The lane-change model's parameters that a simulation may set (see
/// [`Config`](crate::Config)).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Params {
    /// The seconds a route loses by missing a lane change at which a driver
    /// wants the change in full. Its route desire is weighed by how much of
    /// this missing would lose, so a driver doesn't press into a queue to
    /// save a little, and one with no other way wants it in full.
    pub route_loss: f64,
    /// The share of its route desire a driver keeps for a change that
    /// missing would lose nothing by, rising to all of it at
    /// [`Params::route_loss`]. Enough that it takes a gap that is there
    /// (a desire of 0.365), or a driver alone on the road would miss every
    /// change that loses it little and never arrive; not enough that it
    /// indicates without one and slows beside a queue for it (0.577).
    pub route_least: f64,
    /// The least seconds a lane change takes, where the lanes beside leave
    /// no room for an unhurried one: a driver starts one only where it fits
    /// at its speed, so one going too fast for the room left has to slow
    /// first. At 2.5 s, its sideways acceleration peaks at about 3 m/s²
    /// across a 3.5 m lane.
    #[cfg_attr(feature = "serde", serde(default = "hurried_time"))]
    pub hurried_time: f64,
}

#[cfg(feature = "serde")]
fn hurried_time() -> f64 {
    Params::DEFAULT.hurried_time
}

impl Params {
    /// Full desire by half a minute lost, and half way between taking a gap
    /// and pressing for one where nothing is.
    pub const DEFAULT: Params = Params {
        route_loss: 30.0,
        route_least: 0.5 * (D_FREE + D_SYNC),
        hurried_time: 2.5,
    };
}

impl Default for Params {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// How far ahead, in meters, a lane's end makes a driver want to leave it,
/// per lane change still to make: its route desire rises linearly from zero
/// this far out to one at the end.
pub(crate) const ROUTE_DISTANCE: f64 = 295.0;
/// As [`ROUTE_DISTANCE`], in seconds at the driver's speed.
pub(crate) const ROUTE_TIME: f64 = 43.0;
/// How long, in seconds, desire takes to follow its incentives: their changes
/// are smoothed over about this long, so a fleeting gain doesn't make a driver
/// change lanes.
pub(crate) const DESIRE_TIME: f64 = 1.0;
/// The least time a driver indicates before changing lanes, in seconds.
pub(crate) const MIN_INDICATING: f64 = 0.5;
/// How long a driver waits after a gap it checked was refused, before it checks
/// again, at a politeness of 0, in seconds. More polite drivers wait longer,
/// and more assertive ones less, so drivers' checks don't fall in step.
pub(crate) const COOLDOWN: f64 = 0.2;
/// How much an assertive driver lowers its thresholds: at an assertiveness of
/// 1, to this share less, so it changes for smaller gains, as SUMO's
/// `lcSpeedGain` makes a driver more eager.
pub(crate) const ASSERTIVE: f64 = 0.5;

/// What this model keeps for each driver, beside its vehicle.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
struct Driver {
    pub lc: State,
}

/// The lane-change model's state for every vehicle, which it owns.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(transparent))]
pub(crate) struct Model {
    drivers: SecondaryMap<VehicleId, Driver>,
}

impl Model {
    /// Takes on a vehicle just inserted, with no desire to change lanes, and
    /// the traits of its driver this model reads, copied from `driver`.
    pub(crate) fn insert(&mut self, id: VehicleId, driver: &crate::models::driver::Driver) {
        let traits = Traits {
            courtesy: driver.courtesy,
            politeness: driver.politeness,
            assertiveness: driver.assertiveness,
        };
        self.drivers.insert(id, Driver { lc: State { traits, ..State::default() } });
    }

    /// Lets go of a vehicle removed.
    pub(crate) fn remove(&mut self, id: VehicleId) {
        self.drivers.remove(id);
    }

    /// The vehicle's lane-change state.
    pub(crate) fn state(&self, id: VehicleId) -> State {
        self.drivers[id].lc
    }

    /// Sets the vehicle's lane-change state, as [`decide`] left it.
    pub(crate) fn set_state(&mut self, id: VehicleId, state: State) {
        self.drivers[id].lc = state;
    }

    /// Records whom the vehicle is making room for, as [`terms`] chose.
    pub(crate) fn set_yielding(&mut self, id: VehicleId, yielding: Option<VehicleId>) {
        self.drivers[id].lc.set_yielding(yielding);
    }

    #[cfg(test)]
    pub(crate) fn state_mut(&mut self, id: VehicleId) -> &mut State {
        &mut self.drivers[id].lc
    }
}

/// A driver's lane-change state, owned by this model.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct State {
    /// Desire to change left and right, from -1 to 1, smoothed over time (see
    /// [`DESIRE_TIME`]).
    #[cfg_attr(feature = "serde", serde(default))]
    desire: [f64; 2],
    /// The desire its incentives make for each side, which its desire follows:
    /// `None` where it may not change (see [`aim`]).
    #[cfg_attr(feature = "serde", serde(default))]
    target: [Option<f64>; 2],
    /// Steps until it may check a gap again, after one was refused.
    #[cfg_attr(feature = "serde", serde(default))]
    cooldown: u16,
    /// The vehicle whose ghost it has chosen to make room for, if any. Kept so the
    /// choice sticks rather than flickering on and off.
    yielding: Option<VehicleId>,
    /// The driver's traits this model reads, copied from the driver model when
    /// the vehicle was inserted.
    #[cfg_attr(feature = "serde", serde(default))]
    pub traits: Traits,
}

/// The traits of a driver the lane-change model reads (see
/// [`Driver`](crate::models::driver::Driver)): copied once, so the model reads
/// them from its own state.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Traits {
    pub courtesy: f64,
    pub politeness: f64,
    pub assertiveness: f64,
}

impl State {
    /// Records whom the driver is making room for, as [`make_room`] chose.
    pub(crate) fn set_yielding(&mut self, yielding: Option<VehicleId>) {
        self.yielding = yielding;
    }

    /// Whether there is nothing for a step to do: no side it may change to, no
    /// desire left to fade, and no cooldown. Most vehicles on a road with no
    /// lanes beside them, which the simulation then skips.
    pub(crate) fn idle(&self) -> bool {
        self.target == [None, None] && self.desire == [0.0, 0.0] && self.cooldown == 0
    }

    /// Its desire to change to `side`.
    pub(crate) fn desire(&self, side: Side) -> f64 {
        self.desire[index(side)]
    }

    /// The side the driver wants to change to, if any: the side whose desire is
    /// stronger, once it has reached half its threshold for changing, a lower
    /// bar, so the wish doesn't flicker.
    pub(crate) fn wants(&self) -> Option<Side> {
        let [left, right] = self.desire;
        let (side, d) = if left >= right {
            (Side::Left, left)
        } else {
            (Side::Right, right)
        };
        (d >= 0.5 * free(self.traits.assertiveness)).then_some(side)
    }
}

#[cfg(test)]
impl State {
    pub(crate) fn yielding(&self) -> Option<VehicleId> {
        self.yielding
    }

    pub(crate) fn set_desire(&mut self, desire: [f64; 2]) {
        self.desire = desire;
    }

    pub(crate) fn cooldown(&self) -> u16 {
        self.cooldown
    }
}

/// The index of a side in a driver's desires.
pub(crate) fn index(side: Side) -> usize {
    match side {
        Side::Left => 0,
        Side::Right => 1,
    }
}

/// A driver's threshold for a free lane change, lowered by its assertiveness.
pub(crate) fn free(assertiveness: f64) -> f64 {
    D_FREE * (1.0 - ASSERTIVE * assertiveness.clamp(0.0, 1.0))
}

/// What makes a driver want to change to one side, as the simulation measured
/// it, each in units of desire.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Incentives {
    /// Its route: positive toward a lane it must reach, negative away from it.
    pub route: f64,
    /// Speed: how much faster traffic goes in that lane ahead than in its own,
    /// over `V_GAIN`, 69.6 km/h.
    pub speed: f64,
    /// Keeping to one side: [`D_FREE`] toward the side the lane says to keep to.
    pub keep: f64,
    /// Courtesy: letting by the follower it holds up, its gain weighed by the
    /// driver's politeness.
    pub courtesy: f64,
}

impl Incentives {
    /// The total desire, LMRS's `d = d_r + θ · (d_s + d_b + d_c)`: the
    /// voluntary incentives count fully unless they work against the route,
    /// and not at all once the route's desire is strong enough to cooperate.
    pub(crate) fn desire(&self) -> f64 {
        let voluntary = self.speed + self.keep + self.courtesy;
        let route = self.route.abs();
        let theta = if self.route * voluntary >= 0.0 || route <= D_SYNC {
            1.0
        } else if route >= D_COOP {
            0.0
        } else {
            (D_COOP - route) / (D_COOP - D_SYNC)
        };
        (self.route + theta * voluntary).clamp(-1.0, 1.0)
    }
}

/// LMRS's route desire to leave a lane that ends `distance` ahead, at
/// `speed`, with `changes` lane changes to make before then: rising linearly
/// to one at the end, by distance or by time, whichever is the higher.
pub(crate) fn route_desire(distance: f64, speed: f64, changes: u32) -> f64 {
    let n = f64::from(changes.max(1));
    let by_distance = 1.0 - distance / (n * ROUTE_DISTANCE);
    let by_time = 1.0 - distance / speed.max(0.1) / (n * ROUTE_TIME);
    by_distance.max(by_time).clamp(0.0, 1.0)
}

/// LMRS's route incentive to change from a lane from which a route needs
/// `here` to the lane beside it, from which it needs `there`, each `None` where
/// it has no way, at `speed`: toward a lane it needs fewer changes from, by
/// how soon it must have made them from here, and away from one it needs more
/// from, by how soon it would have to make them from there, as LMRS weighs
/// leaving a lane against staying (Schakel, Knoop and van Arem, 2012). Away
/// from one with no way at all, wholly; with no way from here, nothing. Each
/// weighed by what missing the changes would lose, as `params` has it
/// ([`Params::route_loss`], [`Params::route_least`]).
/// Without the push away, drivers already in the lane they needed changed out
/// of it for speed and couldn't get back: a fifth of the cars at a busy
/// three-lane crossroads left by the wrong road.
pub(crate) fn route_incentive(
    here: Option<Need>,
    there: Option<Need>,
    speed: f64,
    params: &Params,
) -> f64 {
    // A loss of nothing against a full loss of nothing counts in full.
    let weight = |need: Need| {
        let share = match need.loss >= params.route_loss {
            true => 1.0,
            false => (need.loss / params.route_loss).clamp(0.0, 1.0),
        };
        params.route_least + (1.0 - params.route_least) * share
    };
    match (here, there) {
        (Some(here), Some(there)) if there.changes < here.changes => {
            weight(here) * route_desire(here.distance, speed, here.changes)
        }
        (Some(here), Some(there)) if there.changes > here.changes => {
            -weight(there) * route_desire(there.distance, speed, there.changes)
        }
        (Some(_), None) => -1.0,
        _ => 0.0,
    }
}

/// What a step of the model asks of the simulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Ask {
    Nothing,
    /// Check the gap for a change to this side, and [`resolve`] it.
    Check(Side),
    /// Stop indicating.
    Cancel,
}

/// What a lane-change decision asks the simulation to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Decision {
    Nothing,
    /// Start indicating to this side.
    Indicate(Side),
    /// Stop indicating.
    Cancel,
    /// Change lanes to this side, now.
    Change(Side),
}

/// A driver's desire after `dt` seconds following `target`: smoothed, so it
/// moves `dt / DESIRE_TIME` of the way there.
fn smooth(desire: f64, target: f64, dt: f64) -> f64 {
    desire + (target - desire) * (dt / DESIRE_TIME).min(1.0)
}

/// Sets what a driver's desire follows from its incentives for each side,
/// `None` where it may not change.
pub(crate) fn aim(state: &mut State, incentives: [Option<Incentives>; 2]) {
    state.target = incentives.map(|i| i.map(|i| i.desire()));
}

/// One update of a driver's lane-change model, `dt` seconds after the last:
/// cheap, so it runs for every vehicle, as often as the longitudinal model. Its desires follow what its
/// incentives last made them (see [`aim`]). Updates its desires and cooldown,
/// and returns whether it wants a gap checked.
///
/// - Indicating: it cancels once its desire for that side falls below half its
///   threshold, or the side is no longer permitted; otherwise, once it has
///   indicated long enough and isn't cooling down, it asks for the gap.
/// - Not indicating: once its desire for a side reaches its threshold, the
///   stronger side if both, and it isn't cooling down, it asks for the gap.
pub(crate) fn step(state: &mut State, intent: LaneChangeIntent, now: f64, dt: f64) -> Ask {
    let permitted = state.target.map(|t| t.is_some());
    for i in 0..2 {
        state.desire[i] = smooth(state.desire[i], state.target[i].unwrap_or(0.0), dt);
    }
    let threshold = free(state.traits.assertiveness);
    let waiting = state.cooldown > 0;
    state.cooldown = state.cooldown.saturating_sub(1);
    match intent {
        LaneChangeIntent::Indicating { side, since, .. } => {
            let i = index(side);
            if !permitted[i] || state.desire[i] < 0.5 * threshold {
                return Ask::Cancel;
            }
            if waiting || now - since < MIN_INDICATING {
                return Ask::Nothing;
            }
            Ask::Check(side)
        }
        LaneChangeIntent::None | LaneChangeIntent::Desire { .. } => {
            let [left, right] = state.desire;
            let (side, d) = if left >= right {
                (Side::Left, left)
            } else {
                (Side::Right, right)
            };
            if !permitted[index(side)] || d < threshold || waiting {
                return Ask::Nothing;
            }
            Ask::Check(side)
        }
    }
}

/// The share of their time headways a driver and the follower it cuts in front
/// of accept with this desire: LMRS shortens the headway with desire, from the
/// whole of it to [`RELAXED_HEADWAY`](crate::models::acceleration::RELAXED_HEADWAY)
/// of it, `T_min / T_max`, at a desire of one.
pub(crate) fn headway(desire: f64) -> f64 {
    let relaxed = crate::models::acceleration::RELAXED_HEADWAY;
    1.0 - desire.clamp(0.0, 1.0) * (1.0 - relaxed)
}

/// The hardest braking, positive, a driver accepts from a change at this
/// desire, for itself and its new follower: LMRS's desire times its
/// comfortable deceleration, raised toward [`SAFE_BRAKING`] by its
/// assertiveness, as SUMO's `lcAssertive` accepts smaller gaps.
pub(crate) fn accepted_braking(spec: &VehicleSpec, traits: &Traits, desire: f64) -> f64 {
    let desire = desire.clamp(0.0, 1.0);
    let comfy = desire * spec.comfy_decel;
    comfy + (SAFE_BRAKING - comfy).max(0.0) * traits.assertiveness.clamp(0.0, 1.0) * desire
}

/// How a vehicle weighed up changing lanes to one side.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LaneChangeEval {
    pub side: Side,
    /// What made it want to change that way.
    pub incentives: Incentives,
    /// Its desire for that side, smoothed.
    pub desire: f64,
    /// The gap, if it was checked: its own acceleration there, and its new
    /// follower's.
    pub own_after: Option<f64>,
    pub new_follower: Option<f64>,
    /// The hardest braking it accepts from the change, at its desire.
    pub accepted_braking: f64,
    /// Whether it and its new follower would brake gently enough.
    pub safe: bool,
    /// Whether it would be halfway through the change before it had to stop
    /// behind its leader (see `query::Gap::room`).
    pub room: bool,
    pub outcome: Outcome,
}

impl LaneChangeEval {
    /// The evaluation as named fields, for the debug view: `traits` the
    /// driver's, for its threshold.
    pub(crate) fn fields(&self, traits: &Traits) -> Fields {
        let side = match self.side {
            Side::Left => "left",
            Side::Right => "right",
        };
        let checked = self.own_after.is_some();
        let i = self.incentives;
        Fields::from([
            ("side", side.into()),
            ("outcome", self.outcome.name().into()),
            ("desire", self.desire.into()),
            ("threshold", free(traits.assertiveness).into()),
            ("route", i.route.into()),
            ("speed", i.speed.into()),
            ("keep", i.keep.into()),
            ("courtesy", i.courtesy.into()),
            ("own accel after", self.own_after.map(Field::accel).into()),
            (
                "follower's accel",
                checked.then_some(self.new_follower).flatten().map(Field::accel).into(),
            ),
            (
                "braking accepted",
                checked.then_some(self.accepted_braking).map(Field::accel).into(),
            ),
            ("safe", checked.then_some(self.safe).into()),
            ("room to finish", checked.then_some(self.room).into()),
        ])
    }
}

/// What a vehicle decided about changing to one side, this step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Outcome {
    /// Not enough desire.
    NotWorthIt,
    /// Enough desire, but it, or the follower it would cut in front of, would
    /// brake too hard, or it would be left straddling.
    Unsafe,
    /// Not this side: the other has more desire, or it is indicating the other
    /// way.
    OtherSide,
    /// Started indicating.
    Indicate,
    /// Started indicating without a gap, its desire strong enough to
    /// synchronise and ask for room.
    Request,
    /// It means to check the gap, which the simulation measures for its next
    /// update.
    Measuring,
    /// Still indicating, waiting for a gap.
    Wait,
    /// Changing lanes now.
    Change,
    /// Stopped indicating.
    Cancel,
}

impl Outcome {
    /// Its name, for the debug view.
    pub(crate) fn name(self) -> &'static str {
        match self {
            Outcome::NotWorthIt => "not worth it",
            Outcome::Unsafe => "unsafe",
            Outcome::OtherSide => "other side",
            Outcome::Indicate => "indicate",
            Outcome::Request => "request",
            Outcome::Measuring => "measuring",
            Outcome::Wait => "wait",
            Outcome::Change => "change",
            Outcome::Cancel => "cancel",
        }
    }
}

/// How a driver weighed up a side it didn't check the gap for this step.
pub(crate) fn unchecked(
    side: Side,
    incentives: Incentives,
    desire: f64,
    outcome: Outcome,
) -> LaneChangeEval {
    LaneChangeEval {
        side,
        incentives,
        desire,
        own_after: None,
        new_follower: None,
        accepted_braking: 0.0,
        safe: false,
        room: false,
        outcome,
    }
}

/// Resolves a gap check for a change to `side`, measured as `prospect`, and
/// returns what to do, with how it was weighed up.
///
/// - Without room to get halfway before it had to stop behind its leader, it
///   doesn't indicate, and stops if it was, however much it wants to change. To
///   change would leave it stopped partway, blocking both lanes, and to indicate
///   would have followers stop to make a gap it can't use. As its leader moves
///   off it holds back until it has room (see [`acceleration::kept_room`]).
/// - Not indicating: if the gap is safe, it starts indicating; if not, it starts
///   all the same once its desire reaches [`D_SYNC`], asking followers to make
///   room; otherwise it waits a few steps before checking again.
/// - Indicating: it changes if the gap is safe; otherwise it waits a few steps.
///
/// A change starts its desires afresh.
pub(crate) fn resolve(
    state: &mut State,
    intent: LaneChangeIntent,
    spec: &VehicleSpec,
    side: Side,
    incentives: Incentives,
    gap: Gap,
    dt: f64,
) -> (Decision, LaneChangeEval) {
    let desire = state.desire[index(side)];
    let accepted = accepted_braking(spec, &state.traits, desire);
    let safe = gap.own_after >= -accepted && gap.new_follower.is_none_or(|a| a >= -accepted);
    let indicating = intent.indicating().is_some();
    let (decision, outcome) = match indicating {
        false if !gap.room => (Decision::Nothing, Outcome::Unsafe),
        true if !gap.room => (Decision::Cancel, Outcome::Cancel),
        false if safe => (Decision::Indicate(side), Outcome::Indicate),
        false if desire >= D_SYNC => (Decision::Indicate(side), Outcome::Request),
        false => (Decision::Nothing, Outcome::Unsafe),
        true if safe => (Decision::Change(side), Outcome::Change),
        true => (Decision::Nothing, Outcome::Wait),
    };
    match decision {
        Decision::Change(_) => {
            let (yielding, traits) = (state.yielding, state.traits);
            *state = State { yielding, traits, ..State::default() };
        }
        Decision::Nothing | Decision::Cancel => state.cooldown = cooldown(&state.traits, dt),
        Decision::Indicate(_) => {}
    }
    let eval = LaneChangeEval {
        side,
        incentives,
        desire,
        own_after: Some(gap.own_after),
        new_follower: gap.new_follower,
        accepted_braking: accepted,
        safe,
        room: gap.room,
        outcome,
    };
    (decision, eval)
}

/// How many updates, `dt` seconds apart, a driver waits after a refused gap:
/// [`COOLDOWN`], longer for a more polite driver and shorter for a more
/// assertive one, so drivers don't check in step. At least one.
pub(crate) fn cooldown(traits: &Traits, dt: f64) -> u16 {
    let scale = 1.0 + traits.politeness - 0.5 * traits.assertiveness;
    (COOLDOWN * scale / dt).round().clamp(1.0, f64::from(u16::MAX)) as u16
}

/// Whom a follower makes room for, if anyone: a vehicle indicating into its lane
/// ahead, whose ghost it then treats as a leader, if that vehicle's desire is
/// at least [`D_COOP`], LMRS's cooperation. `ghost` is the first ghost its
/// search met before any leader, with its owner's desire and the acceleration
/// following it would take. A follower that has already chosen a ghost keeps
/// making room for it up to [`SAFE_BRAKING`]; otherwise it starts only if that
/// takes no more braking than its courtesy, so nearer followers often drive on
/// and a later one, further back or more courteous, opens the gap. This is
/// Hidas's (2002, 2005) cooperative lane changing, and SUMO's `lcCooperative`.
pub(crate) fn make_room(state: &State, ghost: Option<(VehicleId, f64, f64)>) -> Option<VehicleId> {
    let (owner, desire, accel) = ghost?;
    let chosen = state.yielding == Some(owner);
    if !chosen && desire < D_COOP {
        return None;
    }
    let courtesy = state.traits.courtesy;
    let courteous = courtesy > 0.0;
    let limit = if chosen { SAFE_BRAKING } else { courtesy };
    ((chosen || courteous) && accel >= -limit).then_some(owner)
}

#[cfg(test)]
mod test;
