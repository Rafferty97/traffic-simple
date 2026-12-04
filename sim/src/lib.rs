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

pub use barrier::{AMBER_DECEL, Decision as BarrierDecision};
pub use class::{Classes, VehicleClass};
pub use debug::{AccelSource, DebugEvent, Field, PassCheck};
pub use following::{Lateral, MIN_PASSING_CLEARANCE, Occupant, passing_allowance};
pub use models::acceleration::{MOVING_OFF_ROOM, SAFE_BRAKING, STOPPING_DECEL, STOPPING_SPEED};
pub use models::driver::Driver;
pub use models::lane_change::MIN_INDICATING;
pub use models::routing::{DestinationId, Route};
pub use models::signal::{Light, MovementLight};
pub use motion::kinematics::trail;
pub use motion::lateral::{CHANGE_RADIUS, LaneChange, Quintic};
pub use network::geometry::{LaneError, LaneGeometry, LanePos, SAME_POINT};
pub use network::{
    Barrier, BarrierKind, Conflict, ConflictKind, End, Junction, JunctionId, Keep, Lane, LaneId,
    Line, MAX_PREDECESSORS, MAX_SUCCESSORS, Movement, MovementId, Neighbor, NetworkError, Phase,
    RoadId, Side, SignalPlan, SimNetwork, YieldsId,
};
pub use simulation::{Config, InsertError, LaneChangeError, SimState, Simulation};
pub use vehicle::{LaneChangeIntent, Placement, Vehicle, VehicleId, VehicleSpec};
