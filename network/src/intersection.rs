//! Intersections: where roads meet and lanes cross, merge and diverge freely,
//! each connection a lane from one road's lane coming in to another's going
//! out.

mod arrows;
mod build;
mod control;
pub(crate) mod hook;

use glam::DVec2;
use traffic_sim::Side;

use crate::compile::CompileError;
use crate::{Network, RoadId};

pub(crate) use arrows::arrows;
pub(crate) use build::build;

/// Identifies an intersection of a [`Network`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct IntersectionId(pub u32);

/// Its index among the network's intersections, as errors name it.
impl std::fmt::Display for IntersectionId {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// Roads meeting, each at whichever of its ends is the nearer the others',
/// and the lanes through, its connections: each from a lane of one road
/// coming in to a lane of one going out. Lanes through side by side, from
/// neighbouring lanes in into neighbouring lanes out in the same order,
/// shaped alike, are offsets of one curve, so they never overlap.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub struct Intersection {
    pub roads: Vec<RoadId>,
    /// Each road's lanes coming in, and the exits each connects to (see
    /// [`Intersection::add_lanes`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub lanes: Vec<Lanes>,
    /// How its lanes through are shaped, where not as by default (see
    /// [`Intersection::shape`]), a later one over an earlier.
    #[cfg_attr(feature = "serde", serde(default))]
    pub shapes: Vec<Shape>,
    /// How far back from its roads' ends their stop lines are, where not at
    /// them (see [`Intersection::set_back`]), a later one over an earlier.
    #[cfg_attr(feature = "serde", serde(default))]
    pub set_backs: Vec<SetBack>,
    /// Its connections' priority levels, where not 0 (see
    /// [`Intersection::priority`]), a later one over an earlier.
    #[cfg_attr(feature = "serde", serde(default))]
    pub priorities: Vec<Priority>,
    /// The signs at its connections' starts (see [`Intersection::sign`]), a
    /// later one over an earlier.
    #[cfg_attr(feature = "serde", serde(default))]
    pub signs: Vec<Signed>,
    /// Its unprotected turns (see [`Intersection::unprotected`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub unprotected: Vec<Unprotected>,
    /// Its hook turns (see [`Intersection::hook`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub hooks: Vec<HookTurns>,
    /// Its signals' movements (see [`Intersection::movement`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub movements: Vec<Movement>,
    /// Its signals' phases, run in turn (see [`Intersection::signals`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub phases: Vec<Phase>,
    /// Its connections that may turn on red (see
    /// [`Intersection::turn_on_red`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub turn_on_red: Vec<ConnectionId>,
    /// Its lanes coming in's turn arrows, given or inferred, in order, a later
    /// one over an earlier for a road (see [`Intersection::arrows`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub arrows: Vec<Arrows>,
    /// How far back from its roads' lines across their lanes coming in the
    /// lines between those lanes run solid, where not [`SOLID_LINES`] (see
    /// [`Intersection::solid_lines`]), a later one over an earlier.
    #[cfg_attr(feature = "serde", serde(default))]
    pub solid_lines: Vec<SolidLines>,
}

/// How far back from a road's line across its lanes coming in, where it meets
/// an intersection, the lines between those lanes run solid, in meters, unless
/// it says otherwise (see [`Intersection::solid_lines`]).
pub const SOLID_LINES: f64 = 10.0;

/// The ways a turn arrow points.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, rename_all = "camelCase"))]
pub struct Ways {
    pub left: bool,
    pub straight: bool,
    pub right: bool,
    /// Turning back, into the road it came from.
    pub u_turn: bool,
}

/// Turn arrows for a road's lanes coming in, or all roads'.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Arrows {
    /// Given: for each of `road`'s lanes coming in, from its kerb lane, its
    /// arrow's ways, or none.
    Given { road: RoadId, lanes: Vec<Option<Ways>> },
    /// Inferred from the lanes' connections (see
    /// [`Intersection::infer_arrows`]): `road`'s, or, with none, every
    /// road's; all of them if `all`, or only those differing from the default.
    Inferred { road: Option<RoadId>, all: bool },
}

/// A movement of an intersection's signals, by the order it was made in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MovementId(pub u32);

/// Connections whose signals go and stop together, and how long they show
/// amber, and must have been red before a movement they conflict with turns
/// green.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Movement {
    pub connections: Vec<ConnectionId>,
    pub amber: Timing,
    pub clearance: Timing,
}

/// How long a signal shows something, in seconds, or worked out from the
/// intersection: an amber time, ITE's, a second's reaction and
/// `v / (2 · 3 m/s²)` at its approach's limit; a clearance, the time to
/// cross the movement's longest lane through and a car's length at that
/// limit. In its serde form, a number or `"auto"`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(untagged))]
pub enum Timing {
    Seconds(f64),
    Auto(Auto),
}

/// `"auto"`, for [`Timing::Auto`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Auto {
    #[cfg_attr(feature = "serde", serde(rename = "auto"))]
    Auto,
}

impl Timing {
    /// Worked out from the intersection.
    pub const AUTO: Timing = Timing::Auto(Auto::Auto);
}

/// A phase of an intersection's signals: the movements green in it, and how
/// long for once they are all green, in seconds.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Phase {
    pub green: Vec<MovementId>,
    pub duration: f64,
}

/// Some of an intersection's connections' priority level, the higher going
/// first: 0 by default.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Priority {
    pub connections: Vec<ConnectionId>,
    pub level: i32,
}

/// A sign at the start of a connection: a line its vehicles give way at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Sign {
    /// Give way, taking a gap.
    GiveWay,
    /// Stop, then take a gap.
    Stop,
}

/// Some of an intersection's connections with a sign at their starts.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Signed {
    pub connections: Vec<ConnectionId>,
    pub sign: Sign,
}

/// Turns that wait inside an intersection for a gap in `oncoming`, at each
/// one's first conflict with them.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Unprotected {
    pub turns: Vec<ConnectionId>,
    pub oncoming: Vec<ConnectionId>,
}

/// Turns made as hook turns (see [`Intersection::hook`]).
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HookTurns {
    pub turns: Vec<ConnectionId>,
    pub hook: Hook,
}

/// How a hook turn is made: the movement whose green lets it turn, and the bay
/// it waits in.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(rename_all = "camelCase", deny_unknown_fields)
)]
pub struct Hook {
    /// The near-side road's traffic going straight on into the road turned
    /// into, which it turns ahead of.
    pub wait_for: MovementId,
    pub bay: Bay,
}

/// A hook turn's bay, in meters, relative to its lane in: `over` toward the
/// near side, and from `from` to `to` along the way the lane in runs, from its
/// stop line. `to` is the bay's line, which a waiting car's nose stops short
/// of.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Bay {
    pub over: f64,
    pub from: f64,
    pub to: f64,
}

/// A connection of an intersection, a lane through it: numbered across the
/// intersection in the order [`Intersection::add_lanes`] made them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ConnectionId(pub u32);

/// How some of an intersection's lanes through are shaped (see [`Leads`]).
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub struct Shape {
    pub connections: Vec<ConnectionId>,
    pub leads: Leads,
}

/// How a lane through is shaped: a straight run `lead_in` meters long on from
/// its lane in, and one `lead_out` long on into where it joins its lane out,
/// the quintic fitted between, reaching `reach` times as far along its ends'
/// directions as by default before it turns; and where it joins its lane out,
/// `run_out` meters along it, from where the lane out would start, the lane
/// out's stretch before then the intersection's, so a turn into a far lane
/// can drift across to it there, as drivers do. A lane out starts at the
/// furthest any lane through into it runs out, and one that runs out less
/// goes on along its centreline to there.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(default, rename_all = "camelCase", deny_unknown_fields)
)]
pub struct Leads {
    pub lead_in: f64,
    pub lead_out: f64,
    pub reach: f64,
    pub run_out: f64,
}

impl Default for Leads {
    /// No straight runs, no run out, and the quintic's reach as by default.
    fn default() -> Self {
        Leads { lead_in: 0.0, lead_out: 0.0, reach: 1.0, run_out: 0.0 }
    }
}

/// How far back from a road's end, along its reference line, its stop line
/// at an intersection is (see [`Intersection::set_back`]).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SetBack {
    pub road: RoadId,
    pub meters: f64,
}

/// How far back from a road's line across its lanes coming in the lines
/// between them run solid (see [`Intersection::solid_lines`]).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SolidLines {
    pub road: RoadId,
    pub meters: f64,
}

/// The lanes through an intersection from one road.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub struct Lanes {
    pub from: RoadId,
    /// For each of its lanes coming in, in its lane order, the exits it
    /// connects to.
    pub to: Vec<Vec<usize>>,
}

impl Intersection {
    /// Roads meeting, with no lanes through yet.
    pub fn new(roads: Vec<RoadId>) -> Self {
        Self { roads, ..Self::default() }
    }

    /// Connects `from`'s lanes coming in to exits: one list for each of them,
    /// from its kerb lane in, of the exits it connects to. The exits are the
    /// lanes going out, numbered as a driver coming in from `from` sees them,
    /// from the kerb side round: driving on the left, from the left-most
    /// exit lane round clockwise, and on the right from the right-most round
    /// anticlockwise, road by road, each road's from its kerb lane out, and
    /// `from`'s own, the U-turns, last. So each road of a symmetric
    /// intersection connects the same way. Compiling fails if `from` isn't one
    /// of its roads, it has fewer lanes coming in, or an exit isn't one.
    ///
    /// Returns the connections made, in the shape of `to`.
    pub fn add_lanes(&mut self, from: RoadId, to: Vec<Vec<usize>>) -> Vec<Vec<ConnectionId>> {
        let mut next = self.connection_count() as u32;
        let ids = (to.iter())
            .map(|exits| {
                let ids = (next..next + exits.len() as u32).map(ConnectionId).collect();
                next += exits.len() as u32;
                ids
            })
            .collect();
        self.lanes.push(Lanes { from, to });
        ids
    }

    /// Shapes `connections`' lanes through by `leads` (see [`Leads`]), where
    /// by default each runs from its lane in's end to its lane out's start, a
    /// quintic reaching a third of the way across along its ends' directions
    /// before it turns. Compiling fails if a connection isn't one of its own.
    pub fn shape(&mut self, connections: Vec<ConnectionId>, leads: Leads) {
        self.shapes.push(Shape { connections, leads });
    }

    /// Sets `road`'s stop line back `meters` from its end, along its
    /// reference line, parallel to the end, skewed as it is: its lanes coming
    /// in end where the line crosses their centres, and their stretches
    /// beyond, to the road's end, are the intersection's, the first of each of
    /// their lanes through. A later one over an earlier. Compiling fails if
    /// `road` isn't one of its roads, or the line isn't along it.
    pub fn set_back(&mut self, road: RoadId, meters: f64) {
        self.set_backs.push(SetBack { road, meters });
    }

    /// Paints the lines between `road`'s lanes coming in solid for `meters`
    /// before the line across them, where it has one, a stop line, a
    /// give-way line or a signal's: [`SOLID_LINES`] by default, and none for
    /// 0. As lane lines run solid into an intersection, telling drivers to
    /// have changed lanes by then; drawing alone, as where vehicles may change
    /// lanes is the lanes'. A later one over an earlier. Compiling fails if
    /// `road` isn't one of its roads, or `meters` is negative.
    pub fn solid_lines(&mut self, road: RoadId, meters: f64) {
        self.solid_lines.push(SolidLines { road, meters });
    }

    /// Gives `connections` priority `level`, the higher going first: 0 by
    /// default. A sign gives way to the connections of a higher level whose
    /// lanes through conflict with its own (see [`Intersection::sign`]).
    pub fn priority(&mut self, connections: Vec<ConnectionId>, level: i32) {
        self.priorities.push(Priority { connections, level });
    }

    /// Puts `sign` at the start of each of `connections`: a line its vehicles
    /// give way at, giving way to every connection of a higher level whose
    /// lane through conflicts with its own, and taking turns with those of
    /// the same level with a sign, as drivers do who came to rest at their
    /// lines first.
    pub fn sign(&mut self, connections: Vec<ConnectionId>, sign: Sign) {
        self.signs.push(Signed { connections, sign });
    }

    /// Makes `turns` unprotected: each waits inside the intersection at its
    /// first conflict with `oncoming`, for a gap in their traffic, as drivers
    /// turning across oncoming traffic pull in to wait. Compiling fails if a
    /// turn conflicts with none of them.
    pub fn unprotected(&mut self, turns: Vec<ConnectionId>, oncoming: Vec<ConnectionId>) {
        self.unprotected.push(Unprotected { turns, oncoming });
    }

    /// Makes `turns` hook turns, as in Melbourne, at signals: each, a
    /// far-side turn, slides from its lane in toward the near side into its
    /// bay, waits there for `hook.wait_for` to go green, the near-side road's
    /// traffic going straight on into the road it turns into, and turns ahead
    /// of that traffic, as a car turns from rest. It is two lanes through,
    /// split at the bay's start: the connection's lane through is the first,
    /// the slide into the bay, and the second its only successor. Compiling
    /// fails if `wait_for` isn't one of its movements, is ever green with a
    /// turn's own movement, or crosses none of its second leg; if the first
    /// leg's end overlaps another connection from its lane in, as a bay set
    /// over by less than a lane's width would; if the bay is too short for a
    /// car to wait in; or if the turn can't come onto its lane out before the
    /// lane out starts. A turn is assumed to run on straight past its stop
    /// line.
    pub fn hook(&mut self, turns: Vec<ConnectionId>, hook: Hook) {
        self.hooks.push(HookTurns { turns, hook });
    }

    /// Makes `connections` a movement of its signals, going and stopping
    /// together: each gets a signal at its start. Compiling fails if a
    /// connection is in more than one movement, or has a sign too.
    pub fn movement(
        &mut self,
        connections: Vec<ConnectionId>,
        amber: Timing,
        clearance: Timing,
    ) -> MovementId {
        self.movements.push(Movement { connections, amber, clearance });
        MovementId(self.movements.len() as u32 - 1)
    }

    /// Runs its signals' movements through `phases`, in turn, round and
    /// round. Two movements conflict if any of their lanes through do, but
    /// for those an unprotected turn gives way to; compiling fails if a phase
    /// makes two that conflict green together, or there are movements but no
    /// phases.
    pub fn signals(&mut self, phases: Vec<Phase>) {
        self.phases = phases;
    }

    /// Lets `connections` turn on red: on red, each one's signal is a stop
    /// line, its vehicles coming to rest there, then taking a gap in every
    /// connection it conflicts with. Compiling fails if one has no signal.
    pub fn turn_on_red(&mut self, connections: Vec<ConnectionId>) {
        self.turn_on_red.extend(connections);
    }

    /// Paints turn arrows on `road`'s lanes coming in: for each, from its
    /// kerb lane, its arrow's ways, or none. Each is given where its lane's
    /// centre crosses the stop line, and the UI paints it back from there;
    /// none on a road shorter than 15 m before its line. Over any arrows given
    /// or inferred for the road before.
    pub fn arrows(&mut self, road: RoadId, lanes: Vec<Option<Ways>>) {
        self.arrows.push(Arrows::Given { road, lanes });
    }

    /// Paints turn arrows on `road`'s lanes coming in, inferred from each
    /// one's connections, by the ways they turn: straight on within 30° either
    /// way, otherwise left or right, and back into its own road a U-turn.
    /// With `all`, on every lane; otherwise only where a lane's ways differ
    /// from the default: straight on for every lane, left too for the
    /// left-most and right for the right-most, but for ways no road at the
    /// intersection goes, and never a U-turn. A one-way road coming in is a
    /// way it goes, so a lane beside it that only goes straight on gets its
    /// arrow, telling drivers not to turn into it, as Australian roads do. Over any arrows given or
    /// inferred for the road before.
    pub fn infer_arrows(&mut self, road: RoadId, all: bool) {
        self.arrows.push(Arrows::Inferred { road: Some(road), all });
    }

    /// As [`Intersection::infer_arrows`], for every road.
    pub fn infer_all_arrows(&mut self, all: bool) {
        self.arrows.push(Arrows::Inferred { road: None, all });
    }

    /// How many connections it has.
    pub fn connection_count(&self) -> usize {
        self.lanes.iter().flat_map(|l| &l.to).map(Vec::len).sum()
    }
}

/// How much nearer the other roads' ends a road's end must be than its other
/// end for the road to meet an intersection there, where the way it runs out
/// of its ends doesn't settle it: no more than this share of the other's
/// distance.
const CLEARLY_NEARER: f64 = 0.5;

/// How a road meets an intersection: its end, if not its start, where its
/// path is there, and its lanes coming in and going out there, by their
/// indices in its lanes, each from its kerb lane.
pub(crate) struct Meeting {
    pub road: RoadId,
    pub at_end: bool,
    pub point: DVec2,
    pub lanes_in: Vec<usize>,
    pub lanes_out: Vec<usize>,
}

/// How each of intersection `x`'s roads meets it, in the order they were
/// given: at the one end it runs out of toward the nearest of the other
/// roads' ends; or, if neither or both, at the one nearer those ends, no more
/// than [`CLEARLY_NEARER`] of the other's distance.
pub(crate) fn meetings(net: &Network, x: usize) -> Result<Vec<Meeting>, CompileError> {
    let intersection = &net.intersections()[x];
    for &road in &intersection.roads {
        if net.road_id(road.index()) != Some(road) {
            return Err(CompileError::NoSuchRoad { road });
        }
    }
    if intersection.roads.len() < 2 {
        return Err(CompileError::Intersection {
            intersection: IntersectionId(x as u32),
            problem: "has fewer than two roads".into(),
        });
    }
    // Each road's ends, and the way it runs out of each: back along its
    // path at its start, on along it at its end.
    let ends = |road: RoadId| {
        let path = &net.roads()[road.index()].path;
        let pose = |s: f64| path.pose(s).expect("its ends are along it");
        let [(start, start_dir), (end, end_dir)] = [pose(0.0), pose(path.length())];
        [(start, -start_dir), (end, end_dir)]
    };
    let mut meetings = Vec::new();
    for (i, &road) in intersection.roads.iter().enumerate() {
        let others: Vec<DVec2> = (intersection.roads.iter().enumerate())
            .filter(|&(j, _)| j != i)
            .flat_map(|(_, &other)| ends(other).map(|(p, _)| p))
            .collect();
        // How far each end is from the nearest of the others' ends, and
        // whether the road runs out of it toward that one.
        let near = |(p, out): (DVec2, DVec2)| {
            let nearest =
                others.iter().copied().min_by(|a, b| p.distance(*a).total_cmp(&p.distance(*b)));
            let nearest = nearest.expect("it has other roads");
            (p.distance(nearest), out.dot(nearest - p) > 0.0)
        };
        let [(start, start_faces), (end, end_faces)] = ends(road).map(near);
        // The one end it runs out of toward the others, or else the clearly
        // nearer.
        let at_end = match (start_faces, end_faces) {
            (true, false) => false,
            (false, true) => true,
            _ if start.min(end) <= CLEARLY_NEARER * start.max(end) => end < start,
            _ => {
                let problem = format!(
                    "road {}: neither end is clearly the one meeting it",
                    road.index()
                );
                return Err(CompileError::Intersection {
                    intersection: crate::IntersectionId(x as u32),
                    problem,
                });
            }
        };
        let description = &net.roads()[road.index()];
        let s = if at_end {
            description.path.length()
        } else {
            0.0
        };
        let point = description.path.pose(s).expect("its ends are along it").0;
        let forward = description.forward.len();
        let (mut forward, mut reverse): (Vec<usize>, Vec<usize>) = (
            (0..forward).collect(),
            (forward..road.lane_count()).collect(),
        );
        // Each from its kerb lane: how far left of the way it runs each lane
        // is there, the most first driving on the left, the least on the right.
        let lanes: Vec<_> = description.lanes().collect();
        let left_of_its_way = |&i: &usize| {
            let (lane, reverse) = lanes[i];
            let offset = lane.at(s).offset;
            if reverse { -offset } else { offset }
        };
        for lanes in [&mut forward, &mut reverse] {
            lanes.sort_by(|a, b| {
                let order = left_of_its_way(b).total_cmp(&left_of_its_way(a));
                match net.drives_on {
                    Side::Left => order,
                    Side::Right => order.reverse(),
                }
            });
        }
        let (lanes_in, lanes_out) = match at_end {
            true => (forward, reverse),
            false => (reverse, forward),
        };
        meetings.push(Meeting { road, at_end, point, lanes_in, lanes_out });
    }
    Ok(meetings)
}

/// The exits from `meetings[from]`, as [`Intersection::add_lanes`] numbers
/// them: road by road from the kerb side round, driving on the left
/// clockwise and on the right anticlockwise about the roads' mouths' centre,
/// each road's lanes out from its kerb lane, `from`'s own last.
fn exits(meetings: &[Meeting], from: usize, drives_on: Side) -> Vec<(RoadId, usize)> {
    let centre = meetings.iter().map(|m| m.point).sum::<DVec2>() / meetings.len() as f64;
    let angle = |m: &Meeting| (m.point - centre).to_angle();
    let tau = std::f64::consts::TAU;
    // How far round from `from` each road is, the way the exits are numbered:
    // `from` itself, a whole turn.
    let round = |m: &Meeting| {
        let turn = match drives_on {
            Side::Left => angle(&meetings[from]) - angle(m),
            Side::Right => angle(m) - angle(&meetings[from]),
        };
        let turn = turn.rem_euclid(tau);
        if turn == 0.0 { tau } else { turn }
    };
    let mut order: Vec<&Meeting> = meetings.iter().collect();
    order.sort_by(|a, b| round(a).total_cmp(&round(b)));
    order
        .iter()
        .flat_map(|m| m.lanes_out.iter().map(move |&lane| (m.road, lane)))
        .collect()
}

/// A connection of an intersection: the road and lane it comes in from, and
/// the road and lane it goes out to, each lane by its index in its road's.
pub(crate) type Connection = ((RoadId, usize), (RoadId, usize));

/// Intersection `x`'s connections, in order, or why they can't be made: a
/// road that isn't one of its own, lanes coming in or exits it hasn't, or a
/// lane coming in going nowhere.
pub(crate) fn connections(net: &Network, x: usize) -> Result<Vec<Connection>, CompileError> {
    let intersection = &net.intersections()[x];
    let meetings = meetings(net, x)?;
    let fail = |problem: String| CompileError::Intersection {
        intersection: crate::IntersectionId(x as u32),
        problem,
    };
    let mut connections = Vec::new();
    // Whether each lane coming in has a connection.
    let mut connected: Vec<Vec<bool>> =
        meetings.iter().map(|m| vec![false; m.lanes_in.len()]).collect();
    for lanes in &intersection.lanes {
        let Some(m) = meetings.iter().position(|m| m.road == lanes.from) else {
            return Err(fail(format!(
                "road {} isn't one of its roads",
                lanes.from.index()
            )));
        };
        let meeting = &meetings[m];
        if lanes.to.len() > meeting.lanes_in.len() {
            let (road, count) = (lanes.from.index(), meeting.lanes_in.len());
            let problem = format!(
                "road {road} has {count} lanes coming in, not {}",
                lanes.to.len()
            );
            return Err(fail(problem));
        }
        let exits = exits(&meetings, m, net.drives_on);
        for (k, exits_to) in lanes.to.iter().enumerate() {
            for &exit in exits_to {
                let Some(&to) = exits.get(exit) else {
                    return Err(fail(format!(
                        "it has {} exits, not {}",
                        exits.len(),
                        exit + 1
                    )));
                };
                connected[m][k] = true;
                connections.push(((lanes.from, meeting.lanes_in[k]), to));
            }
        }
    }
    for (meeting, connected) in meetings.iter().zip(&connected) {
        if let Some(k) = connected.iter().position(|&c| !c) {
            let (road, lane) = (meeting.road.index(), meeting.lanes_in[k]);
            return Err(fail(format!(
                "road {road}, lane {lane}: it comes in but goes nowhere"
            )));
        }
    }
    Ok(connections)
}

/// How each of intersection `x`'s connections' lanes through is shaped, in
/// order (see [`Intersection::shape`]).
pub(crate) fn leads(net: &Network, x: usize) -> Result<Vec<Leads>, CompileError> {
    let intersection = &net.intersections()[x];
    let shapes = intersection.shapes.iter().map(|s| (&s.connections[..], s.leads));
    per_connection(intersection.connection_count(), Leads::default(), shapes, x)
}

/// A setting for each of intersection `x`'s `count` connections: `default`,
/// but for those `given` name, the last naming a connection the one that
/// counts; or, if one names a connection it hasn't, why not.
pub(crate) fn per_connection<'a, T: Clone + 'a>(
    count: usize,
    default: T,
    given: impl IntoIterator<Item = (&'a [ConnectionId], T)>,
    x: usize,
) -> Result<Vec<T>, CompileError> {
    let mut out = vec![default; count];
    for (connections, value) in given {
        for &c in connections {
            *out.get_mut(c.0 as usize).ok_or_else(|| no_connection(x, count, c))? = value.clone();
        }
    }
    Ok(out)
}

/// That intersection `x` has `count` connections, so not `c`.
pub(crate) fn no_connection(x: usize, count: usize, c: ConnectionId) -> CompileError {
    let problem = format!("it has {count} connections, not {}", c.0 + 1);
    CompileError::Intersection { intersection: crate::IntersectionId(x as u32), problem }
}
