//! Road networks described at road level, compiled to a
//! [`SimNetwork`](traffic_sim::SimNetwork) for the
//! simulation, and drawn as [`RenderGeometry`], each sampled at its own
//! tolerance.
//!
//! A network is roads, each laid along a [`Path`] with lanes beside it, going
//! forward along the path or in reverse, and joins, each one road's end running
//! on into another's start, their lanes connecting where they meet. Roads are
//! unrelated where they overlap, as at different grades, unless they join a
//! road in common or are declared to overlap: then their lanes are cut where
//! they start or stop overlapping, and vehicles on them keep apart. Roads may
//! also meet at intersections, lanes through them connecting lanes coming in
//! to lanes going out. The simulation sees only the lanes.

mod abrupt;
mod compile;
mod cuts;
mod ends;
mod intersection;
mod keep_clear;
mod lane;
mod path;
mod render;

use traffic_sim::Side;

pub use compile::{CompileError, Compiled, DROPPED_COST, PlaceError, Warning, compile};
pub use intersection::{
    Arrows, Auto, Bay, ConnectionId, Hook, HookTurns, Intersection, IntersectionId, Lanes, Leads,
    Movement, MovementId, Phase, Priority, SOLID_LINES, SetBack, Shape, Sign, Signed, SolidLines,
    Timing, Unprotected, Ways,
};
pub use keep_clear::{Direction, KeepClear};
pub use lane::{Buffer, RoadLane, Station};
pub use path::{MIN_LENGTH, Path, PathError, Segment};
pub use render::{Arrow, CentreLines, Marking, MarkingStyle, RenderGeometry, Strip, render};

/// A road network.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub struct Network {
    /// Which side of the road traffic drives on.
    pub drives_on: Side,
    roads: Vec<Road>,
    /// Each the end of one road running on into the start of another (see
    /// [`Network::join`]).
    #[cfg_attr(feature = "serde", serde(default))]
    joins: Vec<[RoadId; 2]>,
    /// Pairs of roads declared to overlap (see [`Network::overlap`]).
    #[cfg_attr(feature = "serde", serde(default))]
    overlaps: Vec<[RoadId; 2]>,
    #[cfg_attr(feature = "serde", serde(default))]
    intersections: Vec<Intersection>,
    /// Its keep-clear zones (see [`Network::keep_clear`]).
    #[cfg_attr(feature = "serde", serde(default))]
    keep_clear: Vec<KeepClear>,
    /// The speed limit above which drivers keep to the side they drive on,
    /// if they do anywhere, in meters per second (see
    /// [`Network::keep_side_above`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub(crate) keep_side_above: Option<f64>,
    /// How the lines between lanes running opposite ways side by side are
    /// painted (see [`Network::centre_lines`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub centre_lines: CentreLines,
}

impl Network {
    /// An empty network, its traffic driving on `drives_on`.
    pub fn new(drives_on: Side) -> Self {
        Self {
            drives_on,
            roads: Vec::new(),
            joins: Vec::new(),
            overlaps: Vec::new(),
            intersections: Vec::new(),
            keep_clear: Vec::new(),
            keep_side_above: None,
            centre_lines: CentreLines::default(),
        }
    }

    /// Paints the lines between lanes running opposite ways side by side as
    /// `lines` says: one line, as by default, or two solid lines side by side,
    /// as Australia paints a centre line not to be crossed. Drawing alone: a
    /// later call over an earlier.
    pub fn centre_lines(&mut self, lines: CentreLines) {
        self.centre_lines = lines;
    }

    /// Has drivers keep to the side they drive on, on roads whose speed limit
    /// is above `speed`, in meters per second, as Australia's road rules have
    /// them keep left above 80 km/h: their lanes say so, and the lane-change
    /// model draws drivers toward that side there. Elsewhere they keep to
    /// neither. A later call over an earlier.
    pub fn keep_side_above(&mut self, speed: f64) {
        self.keep_side_above = Some(speed);
    }

    /// Adds a road, and returns its id.
    pub fn add_road(&mut self, road: Road) -> RoadId {
        self.roads.push(road);
        self.road_id(self.roads.len() - 1).expect("it was just added")
    }

    /// Joins the end of `from` to the start of `to`, which should start where
    /// `from` ends: `from`'s forward lanes run on into `to`'s, and `to`'s
    /// reverse lanes into `from`'s. Lanes connect wherever one ends where
    /// another starts, so two lanes meeting one merge, and one meeting two
    /// diverge. A ring is two roads at least, each joined to the next:
    /// compiling leaves out, with a warning, a lane's join to itself, as a road
    /// joined to itself would make.
    ///
    /// Compiling warns if a lane at the join meets none across it.
    pub fn join(&mut self, from: RoadId, to: RoadId) {
        self.joins.push([from, to]);
    }

    /// Declares that `a` and `b` overlap where their lanes' outlines do, on
    /// the same ground, so vehicles on them keep apart there: as where a road's
    /// lanes squeeze in beside another's. Otherwise roads are unrelated where
    /// they overlap, as at different grades, unless they join a road in
    /// common, as two roads merging into one or forking from one do; for
    /// those, declaring it changes nothing.
    pub fn overlap(&mut self, a: RoadId, b: RoadId) {
        self.overlaps.push([a, b]);
    }

    /// Adds an intersection where `roads` meet, each at the end it runs out
    /// of toward the others' ends, or, if neither or both, at the end clearly
    /// the nearer them (compiling warns if neither is), with no lanes through
    /// it yet (see [`Intersection::add_lanes`]).
    pub fn add_intersection(&mut self, roads: Vec<RoadId>) -> IntersectionId {
        self.intersections.push(Intersection::new(roads));
        IntersectionId(self.intersections.len() as u32 - 1)
    }

    /// Its intersection `id`, to add lanes through.
    ///
    /// Panics if it isn't the network's.
    pub fn intersection_mut(&mut self, id: IntersectionId) -> &mut Intersection {
        &mut self.intersections[id.0 as usize]
    }

    /// Its intersections, in the order they were added.
    pub fn intersections(&self) -> &[Intersection] {
        &self.intersections
    }

    /// Keeps `road` clear from `from` to `to` meters along its reference line
    /// for its traffic going `direction`: each of its lanes going that way
    /// gets a barrier at the zone's start, crossed only once there is room
    /// beyond its far end, and the zone is painted as a yellow box across
    /// them, hatched. Compiling warns, leaving the zone out, if the stretch isn't
    /// along the road.
    pub fn keep_clear(&mut self, road: RoadId, from: f64, to: f64, direction: Direction) {
        self.keep_clear.push(KeepClear { road, from, to, direction });
    }

    /// Its keep-clear zones, in the order they were added.
    pub fn keep_clear_zones(&self) -> &[KeepClear] {
        &self.keep_clear
    }

    /// Its roads, in the order they were added.
    pub fn roads(&self) -> &[Road] {
        &self.roads
    }

    /// Its roads, to change.
    pub(crate) fn roads_mut(&mut self) -> &mut [Road] {
        &mut self.roads
    }

    /// Its joins, each from one road's end to another's start, in the order
    /// they were made.
    pub fn joins(&self) -> &[[RoadId; 2]] {
        &self.joins
    }

    /// Its declared overlaps, in the order they were made.
    pub fn overlaps(&self) -> &[[RoadId; 2]] {
        &self.overlaps
    }

    /// The id of its `index`th road, if it has one.
    pub fn road_id(&self, index: usize) -> Option<RoadId> {
        let road = self.roads.get(index)?;
        Some(RoadId { index: index as u32, lanes: road.lane_count() as u32 })
    }

    /// The id of its road at `index`, which it has.
    pub(crate) fn road_at(&self, index: usize) -> RoadId {
        self.road_id(index).expect("one of its roads")
    }
}

/// A road: a path, lanes beside it, and a speed limit.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub struct Road {
    /// The line the road is laid along, which its lanes are offset from.
    pub path: Path,
    /// In meters per second (see [`kmh`] and [`mph`]).
    pub speed_limit: f64,
    /// The lanes running the way the path does.
    pub forward: Vec<RoadLane>,
    /// The lanes running the other way, if any.
    #[cfg_attr(feature = "serde", serde(default))]
    pub reverse: Vec<RoadLane>,
    /// How its ends are cut across it, if not square (see [`Skew`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub skew: Skew,
    /// Its painted buffers between lanes, if any (see [`Buffer`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub buffers: Vec<Buffer>,
}

/// How a road's ends are cut across it: each end's line at an angle from
/// square across its path there, in radians, counterclockwise, as where it
/// meets a road crossing at an angle. Each of its lanes ends where the line
/// crosses its centreline, square across itself, so lanes side by side end
/// apart; one that would end beyond its path's end runs on straight to it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, deny_unknown_fields))]
pub struct Skew {
    /// At its start, in radians.
    pub start: f64,
    /// At its end, in radians.
    pub end: f64,
}

impl Road {
    fn lane_count(&self) -> usize {
        self.forward.len() + self.reverse.len()
    }

    /// Its lanes, forward ones first, each with whether it runs in reverse.
    pub(crate) fn lanes(&self) -> impl Iterator<Item = (&RoadLane, bool)> {
        let forward = self.forward.iter().map(|l| (l, false));
        forward.chain(self.reverse.iter().map(|l| (l, true)))
    }

    /// Its lane `i`, numbered as [`Road::lanes`] numbers them, to change.
    pub(crate) fn lane_mut(&mut self, i: usize) -> &mut RoadLane {
        match i.checked_sub(self.forward.len()) {
            None => &mut self.forward[i],
            Some(k) => &mut self.reverse[k],
        }
    }
}

/// Identifies a road of a [`Network`]. Its lanes are numbered forward lanes
/// first, in the order they were given, then reverse ones; where they are in
/// the simulation, [`Compiled`] says.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RoadId {
    index: u32,
    lanes: u32,
}

/// Its index among the network's roads, as errors name it.
impl std::fmt::Display for RoadId {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{}", self.index)
    }
}

impl RoadId {
    /// How many lanes it has.
    pub fn lane_count(self) -> usize {
        self.lanes as usize
    }

    /// Its index among the network's roads.
    pub fn index(self) -> usize {
        self.index as usize
    }
}

/// A speed in km/h, in meters per second.
pub fn kmh(speed: f64) -> f64 {
    speed / 3.6
}

/// A speed in mph, in meters per second.
pub fn mph(speed: f64) -> f64 {
    speed * 0.44704
}
