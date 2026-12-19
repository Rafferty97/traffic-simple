//! How lanes are controlled: barriers, and the signal plans that drive them.

use glam::DVec2;

/// A point on a lane that vehicles stop at until they commit to crossing it (see
/// `docs/DESIGN.md`, Barriers and signals).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Barrier {
    /// Where it is along its lane, in meters: the order barriers are met in,
    /// and where one is passed. With a line, where the lane first reaches it,
    /// its centreline or either edge, as [`SimNetwork::add_barrier`](super::SimNetwork::add_barrier)
    /// sets it, so no vehicle within its lane reaches the line sooner.
    pub s: f64,
    /// What it is.
    pub kind: BarrierKind,
    /// Its line in world space, if it isn't square across the lane at `s`
    /// (see [`Barrier::on_line`]): vehicles stop by how far they can go before
    /// their body touches it.
    #[cfg_attr(feature = "serde", serde(default))]
    pub line: Option<Line>,
    /// How its line slants in its lane's coordinates: it is `s + slope·t`
    /// along the lane `t` to the left of the centreline, fitted from its line
    /// when it is added to its lane (see [`LaneGeometry::slanted`](super::geometry::LaneGeometry::slanted)), so a
    /// vehicle reaches it when a front corner does, however skewed.
    #[cfg_attr(feature = "serde", serde(default))]
    pub slope: f64,
    /// The lanes it gives way to, if any (see [`SimNetwork::yields`](super::SimNetwork::yields)): a
    /// give-way line's gap is judged against vehicles on them, and a signal's
    /// lists the turners' next stretches it lets go first.
    #[cfg_attr(feature = "serde", serde(default))]
    pub yields: Option<YieldsId>,
    /// The lanes of equal priority it takes turns with, if any, a set as
    /// [`yields`](Self::yields) is: conflicting lanes beyond other lines,
    /// neither giving way to the other, whose vehicles it gives way to unless it
    /// came to rest at its line before them.
    #[cfg_attr(feature = "serde", serde(default))]
    pub ties: Option<YieldsId>,
}

impl Barrier {
    /// A barrier square across its lane at `s`, giving way to nothing.
    pub fn new(s: f64, kind: BarrierKind) -> Self {
        Barrier { s, kind, line: None, slope: 0.0, yields: None, ties: None }
    }

    /// A barrier on `line`, giving way to nothing: its `s` and slope fitted
    /// from the line when it is added to its lane
    /// ([`SimNetwork::add_barrier`](super::SimNetwork::add_barrier)).
    pub fn on_line(line: Line, kind: BarrierKind) -> Self {
        Barrier {
            s: f64::NAN,
            slope: 0.0,
            kind,
            line: Some(line),
            yields: None,
            ties: None,
        }
    }
}

slotmap::new_key_type! {
    /// Identifies a set of lanes barriers give way to: a key the network hands
    /// out, never naming another set once its own is removed.
    pub struct YieldsId;
}

/// A line in world space, as a half plane: the side `normal` points to is
/// short of it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Line {
    /// A point on it.
    pub point: DVec2,
    /// Its unit normal, pointing back toward the vehicles coming up to it.
    pub normal: DVec2,
}

impl Line {
    /// How far `point` is short of the line, negative once over it.
    pub fn short_of(&self, point: DVec2) -> f64 {
        (point - self.point).dot(self.normal)
    }
}

/// What a barrier is, and so when a vehicle commits to crossing it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum BarrierKind {
    /// A signal for a movement: crossed once a vehicle can no longer stop
    /// comfortably before it, while the light is green. With `on_red`, the
    /// lanes it gives way to turning on red, it is a stop line on red: crossed
    /// once the vehicle has come to rest there and there is a gap in the
    /// traffic on them.
    Signal {
        /// The movement whose light it is.
        movement: MovementId,
        /// The lanes it gives way to turning on red, if it may.
        #[cfg_attr(feature = "serde", serde(default))]
        on_red: Option<YieldsId>,
    },
    /// A give-way line: crossed once there is a gap in the traffic with
    /// priority, and in the traffic of equal priority that came to rest at
    /// its lines first.
    GiveWay,
    /// A stop line: crossed as a give-way line is, once the vehicle has come to
    /// rest there. An all-way stop is stop lines with nothing of higher
    /// priority, taking turns with every other.
    Stop,
    /// The start of a keep-clear zone `length` meters long, in meters along
    /// the vehicle's way: crossed once there is room beyond its far end, and
    /// it can no longer stop comfortably before it.
    KeepClear {
        /// How long the zone is, in meters along the vehicle's way.
        length: f64,
    },
}

slotmap::new_key_type! {
    /// Identifies a signal plan, a controller: a key the network hands out,
    /// never naming another plan once its own is removed.
    pub struct SignalId;
}

impl SignalId {
    /// The plan's `index`th movement.
    pub fn movement(self, index: usize) -> MovementId {
        let index = u8::try_from(index).expect("a signal plan has at most 64 movements");
        MovementId { signal: self, index }
    }
}

/// Identifies a signal movement: its plan, and its index among that plan's
/// movements, as SUMO names a connection by its traffic light and link index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MovementId {
    /// Its signal plan.
    pub signal: SignalId,
    /// Its index among the plan's movements.
    pub index: u8,
}

/// A fixed-time signal plan (see `docs/models/signals.md`).
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SignalPlan {
    /// At most 64, so that a mask of them fits a `u64`.
    pub movements: Vec<Movement>,
    /// Run in turn, round and round.
    pub phases: Vec<Phase>,
}

/// A group of lanes whose signals go and stop together.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Movement {
    /// The movements of its plan it conflicts with, by bit.
    pub conflicts: u64,
    /// How long it shows amber, in seconds.
    pub amber: f64,
    /// How long it must have been red before a movement it conflicts with turns
    /// green, in seconds: time for its traffic to clear.
    pub clearance: f64,
}

/// One phase of a signal plan.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Phase {
    /// The movements green in it, by bit.
    pub green: u64,
    /// How long it lasts once they are all green, in seconds.
    pub duration: f64,
}
