//! Core traffic simulation.
//!
//! See `docs/DESIGN.md` for the design. This crate depends on nothing else in
//! the workspace.

mod barrier;
mod class;
mod debug;
mod following;
mod junction;
mod merge;
mod models;
mod motion;
mod network;
mod query;
mod simulation;
mod vehicle;

pub use class::{Classes, VehicleClass};
pub use debug::{DebugEvent, Field, Fields, Group, Note, Term, Unit};
pub use following::{Lateral, Occupant, passing_allowance};
pub use models::driver::Driver;
pub use models::lane_change::Params as LaneChangeParams;
pub use models::routing::{DestinationId, Route, Step, Way};
pub use models::signal::{Light, MovementLight};
pub use motion::lateral::{CHANGE_RADIUS, LaneChange};
pub use network::geometry::{LaneError, LaneGeometry, LanePos, SAME_POINT};
pub use network::{
    Barrier, BarrierKind, Conflict, ConflictKind, Conflicts, End, Junction, JunctionId, Keep, Lane,
    LaneId, Line, Movement, MovementId, Neighbor, NetworkError, Phase, RoadId, Side, SignalId,
    SignalPlan, SimNetwork, YieldsId,
};
pub use simulation::{Config, Edited, InsertError, LaneChangeError, SimState, Simulation};
pub use vehicle::{LaneChangeIntent, Placement, Vehicle, VehicleId, VehicleSpec};
