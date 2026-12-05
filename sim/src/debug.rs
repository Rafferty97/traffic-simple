//! What the simulation's algorithms are doing, for the debug view and tests,
//! described as named fields of a few plain kinds, so the view can show and
//! draw any of it knowing nothing of what produced it.

use glam::DVec2;

use crate::network::LaneId;
use crate::vehicle::VehicleId;

/// Receives debug events from the simulation.
///
/// Events are built inside a closure, so a sink that ignores them costs nothing.
///
/// Events are grouped by the update that produces them. Each update first records
/// its group's [`DebugEvent::Reset`], then that group's events, so a sink that
/// accumulates events and clears a group on its reset always holds what the last
/// update of that group used.
pub(crate) trait DebugSink {
    fn record(&mut self, event: impl FnOnce() -> DebugEvent);
}

/// The update a debug event comes from, which its next reset makes stale.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Group {
    /// The longitudinal update: every [`Term`], and notes such as pass checks
    /// and barrier decisions.
    Accels,
    /// One vehicle's lane-change decision. Decisions are staggered across
    /// vehicles, so each has its own group, which
    /// [`DebugEvent::VehicleRemoved`] ends.
    Decision(VehicleId),
}

/// What the simulation's algorithms are doing, for the debug view.
#[derive(Clone, Debug, PartialEq)]
pub enum DebugEvent {
    /// An update is starting: the group's earlier events are stale.
    Reset(Group),
    /// A vehicle has left the simulation: its decision group's events go.
    VehicleRemoved(VehicleId),
    /// One input to a vehicle's acceleration, in [`Group::Accels`].
    Term(Term),
    /// Something else an update weighed up or did for a vehicle.
    Note(Note),
}

impl DebugEvent {
    /// A term for `vehicle`, named `name`, of `accel` m/s².
    pub(crate) fn term(
        vehicle: VehicleId,
        name: &'static str,
        accel: f64,
        fields: impl Into<Fields>,
    ) -> Self {
        DebugEvent::Term(Term { vehicle, name, accel, fields: fields.into() })
    }

    /// A note in `group` for `vehicle`, named `name`.
    pub(crate) fn note(
        group: Group,
        vehicle: VehicleId,
        name: &'static str,
        fields: impl Into<Fields>,
    ) -> Self {
        DebugEvent::Note(Note { group, vehicle, name, fields: fields.into() })
    }
}

/// One input to a vehicle's acceleration. The vehicle's acceleration is the
/// minimum of its terms, so the binding one equals it.
#[derive(Clone, Debug, PartialEq)]
pub struct Term {
    /// The vehicle it is an input to.
    pub vehicle: VehicleId,
    /// What it reacts to, as the debug view shows it, such as `"leader"`.
    pub name: &'static str,
    /// In m/s².
    pub accel: f64,
    /// What it reacts to, described.
    pub fields: Fields,
}

/// Something an update weighed up or did for a vehicle, such as one side the
/// lane-change model weighed up a change to, or a barrier decision.
#[derive(Clone, Debug, PartialEq)]
pub struct Note {
    /// The update it comes from.
    pub group: Group,
    /// The vehicle it is for.
    pub vehicle: VehicleId,
    /// What it is, as the debug view shows it, such as `"lane change"`.
    pub name: &'static str,
    /// What was weighed up or done, described.
    pub fields: Fields,
}

/// Named fields, in order, fixed once made.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Fields(pub Box<[(&'static str, Field)]>);

impl Fields {
    /// The field named `name`, if there is one.
    pub fn get(&self, name: &str) -> Option<Field> {
        self.0.iter().find(|f| f.0 == name).map(|f| f.1)
    }

    /// Each field, its name and value, in order.
    pub fn iter(&self) -> impl Iterator<Item = (&'static str, Field)> + '_ {
        self.0.iter().copied()
    }
}

impl<const N: usize> From<[(&'static str, Field); N]> for Fields {
    fn from(fields: [(&'static str, Field); N]) -> Self {
        Fields(fields.into())
    }
}

/// The value of a field of a [`Term`] or a [`Note`]. Vehicles and lanes are
/// linked to and points drawn, so the debug view shows them all alike.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Field {
    /// A number, in its unit.
    Num(f64, Unit),
    /// Yes or no.
    Flag(bool),
    /// A word or phrase, such as an outcome's name.
    Text(&'static str),
    /// Nothing there: not measured, say.
    None,
    /// A vehicle, such as the leader a term follows.
    Vehicle(VehicleId),
    /// A lane, such as a barrier's.
    Lane(LaneId),
    /// A point in world space.
    Point(DVec2),
    /// A line between two points in world space.
    Segment(DVec2, DVec2),
    /// Where the vehicle the event is for would be: its rear axle, and its
    /// heading as a unit vector.
    Pose(DVec2, DVec2),
}

/// What a [`Field::Num`] measures, for showing it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// A plain number, such as a ratio.
    Plain,
    /// A whole number, such as an index.
    Count,
    /// Meters.
    Length,
    /// Meters a second.
    Speed,
    /// Meters a second squared.
    Accel,
}

impl Field {
    /// A length, in meters.
    pub fn length(x: f64) -> Self {
        Field::Num(x, Unit::Length)
    }

    /// A speed, in m/s.
    pub fn speed(x: f64) -> Self {
        Field::Num(x, Unit::Speed)
    }

    /// An acceleration, in m/s².
    pub fn accel(x: f64) -> Self {
        Field::Num(x, Unit::Accel)
    }

    /// A count or an index.
    pub fn count(n: usize) -> Self {
        Field::Num(n as f64, Unit::Count)
    }

    /// Its number, whatever its unit.
    pub fn num(self) -> Option<f64> {
        match self {
            Field::Num(x, _) => Some(x),
            _ => None,
        }
    }

    /// Its flag, if it is one.
    pub fn flag(self) -> Option<bool> {
        match self {
            Field::Flag(b) => Some(b),
            _ => None,
        }
    }

    /// Its text, if it is some.
    pub fn text(self) -> Option<&'static str> {
        match self {
            Field::Text(t) => Some(t),
            _ => None,
        }
    }

    /// Its vehicle, if it is one.
    pub fn vehicle(self) -> Option<VehicleId> {
        match self {
            Field::Vehicle(v) => Some(v),
            _ => None,
        }
    }
}

impl From<f64> for Field {
    fn from(x: f64) -> Self {
        Field::Num(x, Unit::Plain)
    }
}

impl From<bool> for Field {
    fn from(b: bool) -> Self {
        Field::Flag(b)
    }
}

impl From<&'static str> for Field {
    fn from(s: &'static str) -> Self {
        Field::Text(s)
    }
}

impl From<VehicleId> for Field {
    fn from(v: VehicleId) -> Self {
        Field::Vehicle(v)
    }
}

impl From<LaneId> for Field {
    fn from(lane: LaneId) -> Self {
        Field::Lane(lane)
    }
}

impl<T: Into<Field>> From<Option<T>> for Field {
    fn from(x: Option<T>) -> Self {
        x.map_or(Field::None, Into::into)
    }
}

/// A sink that discards everything: the simulation's own, outside a debug step.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct NoopSink;

impl DebugSink for NoopSink {
    #[inline(always)]
    fn record(&mut self, _event: impl FnOnce() -> DebugEvent) {}
}

/// The sink a debug step collects into, for its caller.
impl DebugSink for Vec<DebugEvent> {
    #[inline]
    fn record(&mut self, event: impl FnOnce() -> DebugEvent) {
        self.push(event());
    }
}
