//! Compiling a network to the simulation's lanes.

use std::fmt;

use glam::DVec2;
use traffic_sim::{
    End, Keep, Lane, LaneError, LaneId, NetworkError, Placement, Route, SAME_POINT, Side,
    SimNetwork, Simulation,
};

use std::collections::HashMap;

use crate::abrupt::{self, Abrupt};
use crate::ends::{self, RoadEnd, end_line};
use crate::intersection::Resolved;
use crate::path::PathError;
use crate::{Network, RoadId, cuts, intersection};

/// How far a simulated lane's centreline strays from its curve at most, in
/// meters: vehicles' rear axles trail smoothly behind the polyline's kinks, so
/// the tolerance sets only how closely they follow the curve.
pub(crate) const LANE_TOLERANCE: f64 = 0.01;

/// What driving a dropped lane's taper costs routing, in seconds, beyond its
/// time: enough that changing out of it wins over small differences in time
/// between ways (see [`RoadLane::dropped`](crate::RoadLane::dropped)).
pub const DROPPED_COST: f64 = 10.0;

/// Why a network can't be compiled at all (see [`Warning`] for what it can be
/// despite).
#[derive(Clone, Debug, PartialEq)]
pub enum CompileError {
    /// A road's path can't be sampled.
    Path {
        /// The road.
        road: RoadId,
        /// Why not.
        error: PathError,
    },
    /// A road's lane isn't a valid lane.
    Lane {
        /// The road.
        road: RoadId,
        /// Which of its lanes, its forward lanes counted first.
        lane: usize,
        /// Why not.
        error: LaneError,
    },
    /// A road's lane has no stations, or one that isn't finite, or they don't
    /// run forward along the path.
    Profile {
        /// The road.
        road: RoadId,
        /// Which of its lanes, its forward lanes counted first.
        lane: usize,
    },
    /// A join, an overlap, an intersection or a keep-clear zone names a road
    /// the network doesn't have.
    NoSuchRoad {
        /// The road named.
        road: RoadId,
    },
    /// The lanes don't make a valid simulation network.
    Network(NetworkError),
}

impl fmt::Display for CompileError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            CompileError::Path { road, error } => write!(f, "road {road}: {error}"),
            CompileError::Lane { road, lane, error } => {
                write!(f, "road {road}, lane {lane}: {error}")
            }
            CompileError::Profile { road, lane } => {
                write!(
                    f,
                    "road {road}, lane {lane}: its stations are missing, not finite, or not in order along the road"
                )
            }
            CompileError::NoSuchRoad { road } => {
                write!(
                    f,
                    "a join or overlap names road {road}, which isn't the network's"
                )
            }
            CompileError::Network(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for CompileError {}

/// What is wrong with a network that compiles all the same, so it can be seen
/// as it is built: whatever is at fault is left out, or as by default.
#[derive(Clone, Debug, PartialEq)]
pub enum Warning {
    /// A road's lane meets no lane across the join at one of its ends: it
    /// ends there, vehicles leaving the network, or starts there, none coming
    /// in.
    Unjoined {
        /// The road.
        road: RoadId,
        /// Which of its lanes, its forward lanes counted first.
        lane: usize,
        /// The end that meets nothing.
        end: End,
    },
    /// A road isn't as it is described, and why.
    Road {
        /// The road.
        road: RoadId,
        /// What is wrong.
        problem: String,
    },
    /// An intersection isn't as it is described, and why.
    Intersection {
        /// The intersection.
        intersection: crate::IntersectionId,
        /// What is wrong.
        problem: String,
    },
}

impl Warning {
    /// Of intersection `x`'s `problem`.
    pub(crate) fn intersection(x: usize, problem: impl Into<String>) -> Self {
        Warning::Intersection {
            intersection: crate::IntersectionId(x as u32),
            problem: problem.into(),
        }
    }
}

impl fmt::Display for Warning {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Warning::Unjoined { road, lane, end } => {
                let end = match end {
                    End::Start => "start",
                    End::End => "end",
                };
                write!(
                    f,
                    "road {road}, lane {lane}: its {end} meets no lane across the join there"
                )
            }
            Warning::Road { road, problem } => write!(f, "road {road}: {problem}"),
            Warning::Intersection { intersection, problem } => {
                write!(f, "intersection {intersection}: {problem}")
            }
        }
    }
}

/// Why a vehicle can't be placed where it was asked to be.
#[derive(Clone, Debug, PartialEq)]
pub enum PlaceError {
    /// The road isn't the network's.
    NoSuchRoad {
        /// The road.
        road: RoadId,
    },
    /// The road has fewer lanes.
    NoSuchLane {
        /// The road.
        road: RoadId,
        /// The lane asked for.
        lane: usize,
        /// How many lanes it has.
        lanes: usize,
    },
    /// The distance isn't along the road.
    OffRoad {
        /// The road.
        road: RoadId,
        /// The distance asked for, along its reference line, in meters.
        s: f64,
        /// How long its reference line is, in meters.
        length: f64,
    },
}

impl fmt::Display for PlaceError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match *self {
            PlaceError::NoSuchRoad { road } => write!(f, "road {road} isn't the network's"),
            PlaceError::NoSuchLane { road, lane, lanes } => {
                write!(f, "road {road} has {lanes} lanes, not {}", lane + 1)
            }
            PlaceError::OffRoad { road, s, length } => {
                write!(f, "road {road} is {length} m long, so {s} m isn't along it")
            }
        }
    }
}

impl std::error::Error for PlaceError {}

/// A network compiled for the simulation: its lanes, and which of them are
/// each road's.
#[derive(Clone, Debug)]
pub struct Compiled {
    network: Network,
    sim: SimNetwork,
    /// Each road's lanes in the simulation, by road.
    layouts: Vec<Layout>,
    /// The roads' lanes in the simulation, in the order they were added,
    /// which the layouts index.
    ids: Vec<LaneId>,
    /// Where each lane is in `ids`.
    positions: HashMap<LaneId, usize>,
    /// Each intersection's first signal movement in the simulation, if it
    /// has signals: its others follow in order.
    pub(crate) signals: Vec<Option<traffic_sim::SignalId>>,
    /// Each intersection's lanes through, one for each of its connections, in
    /// order, none for one left out.
    pub(crate) through: Vec<Vec<Option<LaneId>>>,
    /// The stretches of each road's lanes an intersection takes, by road and
    /// lane: before its start, as far as it runs out, and after its end, from
    /// its stop line, each as it runs.
    pub(crate) stretches: HashMap<(usize, usize), [Option<Stretch>; 2]>,
    warnings: Vec<Warning>,
}

/// A stretch of a lane: its centreline, and its half-widths at each vertex.
#[derive(Clone, Debug)]
pub(crate) struct Stretch {
    pub points: Vec<DVec2>,
    pub widths: Vec<[f64; 2]>,
}

impl Stretch {
    /// Where it is, and which way it runs, `s` along it, from its start.
    pub(crate) fn pose(&self, s: f64) -> (DVec2, DVec2, [f64; 2]) {
        let (points, widths) = ends::slice(&self.points, &self.widths, s, s + 0.01);
        (
            points[0],
            (points[points.len() - 1] - points[0]).normalize(),
            widths[0],
        )
    }

    /// How long it is.
    pub(crate) fn length(&self) -> f64 {
        *ends::arc_lengths(&self.points).last().expect("a stretch has its ends")
    }
}

/// Where a road's lanes are in the simulation: a lane for each of its lanes
/// on each piece between its cuts, piece by piece, forward lanes first on
/// each.
#[derive(Clone, Debug)]
struct Layout {
    /// Where its lanes start in [`Compiled`]'s ids.
    first: usize,
    /// Where along its reference line each piece starts, and the last ends.
    bounds: Vec<f64>,
}

impl Compiled {
    /// The network compiled.
    pub fn network(&self) -> &Network {
        &self.network
    }

    /// What is wrong with it that it was compiled despite.
    pub fn warnings(&self) -> &[Warning] {
        &self.warnings
    }

    /// Its lanes, for the simulation.
    pub fn sim_network(&self) -> &SimNetwork {
        &self.sim
    }

    /// The simulation's signal movement for intersection `x`'s movement `m`,
    /// to read or set its light; none if it hasn't such a movement.
    pub fn movement(
        &self,
        x: crate::IntersectionId,
        m: crate::MovementId,
    ) -> Option<traffic_sim::MovementId> {
        let signal = (*self.signals.get(x.0 as usize)?)?;
        let count = self.network.intersections()[x.0 as usize].movements.len() as u32;
        (m.0 < count).then(|| signal.movement(m.0 as usize))
    }

    /// The simulation's lane through for intersection `x`'s connection `c`;
    /// none if it hasn't such a connection, or it was left out (see
    /// [`Compiled::warnings`]).
    pub fn connection(&self, x: crate::IntersectionId, c: crate::ConnectionId) -> Option<LaneId> {
        *self.through.get(x.0 as usize)?.get(c.0 as usize)?
    }

    /// The lanes for the simulation, to add to as it is compiled.
    pub(crate) fn sim_mut(&mut self) -> &mut SimNetwork {
        &mut self.sim
    }

    /// A simulation of it, with no vehicles yet.
    pub fn simulate(&self) -> Simulation {
        Simulation::new(self.sim.clone())
    }

    /// The simulation's lanes that are `road`'s `lane`th, in the order it runs
    /// along them: one for each piece the road is cut into.
    ///
    /// Panics if the road isn't the network's or has no such lane, as indexing
    /// a slice does.
    pub fn lanes(&self, road: RoadId, lane: usize) -> Vec<LaneId> {
        assert!(
            self.network.road_id(road.index()) == Some(road),
            "road {} isn't the network's",
            road.index()
        );
        assert!(
            lane < road.lane_count(),
            "road {} has {} lanes, not {}",
            road.index(),
            road.lane_count(),
            lane + 1
        );
        let pieces = self.layouts[road.index()].bounds.len() - 1;
        let mut lanes: Vec<LaneId> =
            (0..pieces).map(|k| self.lane_id(road.index(), k, lane)).collect();
        if lane >= self.network.roads()[road.index()].forward.len() {
            lanes.reverse();
        }
        lanes
    }

    /// Where a vehicle goes to be `s` meters along `road`'s reference line,
    /// from its start, on its `lane`th lane, at `speed`, for
    /// [`Simulation::insert`]: on the piece of the lane there, its rear axle
    /// square across the road from that point. Reverse lanes are measured
    /// along the reference line too, from the road's start.
    pub fn place(
        &self,
        road: RoadId,
        lane: usize,
        s: f64,
        speed: f64,
    ) -> Result<Placement, PlaceError> {
        let r = road.index();
        if self.network.road_id(r) != Some(road) {
            return Err(PlaceError::NoSuchRoad { road });
        }
        if lane >= road.lane_count() {
            return Err(PlaceError::NoSuchLane { road, lane, lanes: road.lane_count() });
        }
        let description = &self.network.roads()[r];
        let length = description.path.length();
        let off = PlaceError::OffRoad { road, s, length };
        let (point, dir) = description.path.pose(s).ok_or(off)?;
        let (road_lane, _) = description.lanes().nth(lane).expect("it has the lane");
        let at = point + road_lane.at(s).offset * dir.perp();
        let bounds = &self.layouts[r].bounds;
        let piece = bounds[1..].partition_point(|&b| b <= s).min(bounds.len() - 2);
        let id = self.lane_id(r, piece, lane);
        let geometry = self.sim.lane(id).geometry();
        let s = geometry.world_to_lane(at).s.clamp(0.0, geometry.length());
        Ok(Placement { lane: id, s, speed, route: Route::default() })
    }

    /// The simulation's lane for `road`'s `lane`th lane on its `piece`th
    /// piece.
    fn lane_id(&self, road: usize, piece: usize, lane: usize) -> LaneId {
        let layout = &self.layouts[road];
        let lanes = self.network.roads()[road].lane_count();
        self.ids[layout.first + piece * lanes + lane]
    }

    /// The road, and which of its lanes, that the simulation's `lane`, one of a
    /// road's, is of.
    fn road_lane(&self, lane: LaneId) -> (RoadId, usize) {
        let at = self.position(lane);
        let r = self.layouts.partition_point(|layout| layout.first <= at) - 1;
        let road = self.network.road_at(r);
        (road, (at - self.layouts[r].first) % road.lane_count())
    }

    /// Where the simulation's `lane`, one of a road's, is among the roads'
    /// lanes, in the order they were added.
    fn position(&self, lane: LaneId) -> usize {
        self.positions[&lane]
    }

    /// The lane `road`'s `lane`th starts on, and the one it ends on.
    pub(crate) fn ends(&self, road: RoadId, lane: usize) -> [LaneId; 2] {
        let lanes = self.lanes(road, lane);
        [lanes[0], lanes[lanes.len() - 1]]
    }
}

/// A stretch of a road between cuts, sampled, with its lanes built.
pub(crate) struct Piece {
    /// Where along the road's reference line it starts.
    from: f64,
    /// How far along the road's reference line each vertex is.
    s: Vec<f64>,
    /// Its lanes, forward ones first, each with how far along it each of its
    /// vertices is.
    pub lanes: Vec<(Lane, Vec<f64>)>,
    /// Whether each lane runs in reverse.
    reverse: Vec<bool>,
    /// Each two of its lanes running the same way side by side all along it,
    /// their edges touching: the second on the first's left, as it runs.
    neighbours: Vec<[usize; 2]>,
    /// The stretches of each of its lanes an intersection takes, before its
    /// start and after its end, as it runs.
    stretches: Vec<[Option<Stretch>; 2]>,
}

impl Piece {
    /// How far along the road's reference line its lane `lane` is, `s` along
    /// the lane: from the vertices either side, as lanes are offset from the
    /// reference line vertex for vertex, so only on a piece whose lanes aren't
    /// cut at its road's ends.
    pub(crate) fn reference_s(&self, lane: usize, s: f64) -> f64 {
        let along = &self.lanes[lane].1;
        let k = along.partition_point(|&x| x <= s).clamp(1, along.len() - 1) - 1;
        let f = ((s - along[k]) / (along[k + 1] - along[k])).clamp(0.0, 1.0);
        let n = self.s.len();
        let [i, j] = match self.reverse[lane] {
            false => [k, k + 1],
            true => [n - 1 - k, n - 2 - k],
        };
        self.s[i] + f * (self.s[j] - self.s[i])
    }

    /// How long its reference line is.
    pub(crate) fn length(&self) -> f64 {
        self.s[self.s.len() - 1] - self.s[0]
    }
}

/// The network's lanes, for the simulation. Each road is cut wherever one of
/// its lanes starts or stops overlapping a lane of a road related to it, and
/// becomes a lane for each of its lanes on each piece; the pieces of one lane
/// run on into each other, and are one road for routing, as each way along a
/// road is.
///
/// What is wrong with the network that it can be compiled despite, its
/// [`Compiled::warnings`] say.
pub fn compile(net: &Network) -> Result<Compiled, CompileError> {
    let mut warnings = Vec::new();
    let resolved = Resolved::new(net, &mut warnings)?;
    for (r, road) in net.roads().iter().enumerate() {
        ends::check_skew(road, net.road_at(r), &mut warnings);
        // Its buffers are drawn alone: one that can't be is left out.
        for (k, buffer) in road.buffers.iter().enumerate() {
            if !buffer.is_valid() {
                let problem = format!(
                    "its buffer {k}'s stations are missing, not finite, or not in order along the road"
                );
                warnings.push(Warning::Road { road: net.road_at(r), problem });
            }
        }
    }
    let run_outs = ends::run_outs(&resolved);
    // Any lane whose taper is too sharp to follow held at full width across
    // it, as the simulation sees it; then each road whole, to find where to
    // cut it, then cut there.
    let (flat, abrupt) = abrupt::abrupt(net);
    let whole = (0..flat.roads().len())
        .map(|r| Ok(pieces(&flat, r, &[], None, &mut warnings)?.remove(0)))
        .collect::<Result<Vec<_>, CompileError>>()?;
    let related = cuts::related(net);
    let cuts = cuts::cuts(&related, &whole);
    let mut lanes = Vec::new();
    let mut layouts = Vec::new();
    let mut neighbours = Vec::new();
    let mut stretches = HashMap::new();
    // Each way along a road is a road for routing, and so is each dropped
    // lane's taper.
    let mut next_way = 2 * net.roads().len() as u32;
    for (r, cuts) in cuts.iter().enumerate() {
        let trim = Some((&resolved.road_ends[r], &run_outs));
        let mut pieces = pieces(&flat, r, cuts, trim, &mut warnings)?;
        for (i, (lane, _)) in net.roads()[r].lanes().enumerate() {
            if lane.dropped {
                taper(&mut pieces, i, traffic_sim::RoadId(next_way));
                next_way += 1;
            }
        }
        let mut bounds: Vec<f64> = pieces.iter().map(|p| p.from).collect();
        bounds.push(net.roads()[r].path.length());
        layouts.push(Layout { first: lanes.len(), bounds });
        for (k, piece) in pieces.iter_mut().enumerate() {
            neighbours.extend(piece.neighbours.iter().map(|&[a, b]| (r, k, a, b)));
            for (i, cut) in std::mem::take(&mut piece.stretches).into_iter().enumerate() {
                let entry: &mut [Option<Stretch>; 2] = stretches.entry((r, i)).or_default();
                for (e, stretch) in cut.into_iter().enumerate() {
                    if stretch.is_some() {
                        entry[e] = stretch;
                    }
                }
            }
        }
        lanes.extend(pieces.into_iter().flat_map(|p| p.lanes).map(|(lane, _)| lane));
    }
    let mut sim = SimNetwork::new();
    let ids = sim.add_lanes(lanes.into_iter());
    let positions = ids.iter().enumerate().map(|(i, &id)| (id, i)).collect();
    let mut compiled = Compiled {
        network: net.clone(),
        sim,
        layouts,
        ids,
        positions,
        signals: Vec::new(),
        through: Vec::new(),
        stretches,
        warnings: Vec::new(),
    };
    // Vehicles may change between neighbours where they are beside each
    // other, from each into the other as each lane allows: the left one into
    // its right neighbour, the right one into its left.
    for (r, k, a, b) in neighbours {
        let (left, right) = (compiled.lane_id(r, k, b), compiled.lane_id(r, k, a));
        let beside = side_by_side(&compiled.sim, left, right);
        let lane = |i: usize| net.roads()[r].lanes().nth(i).expect("a lane of its road").0;
        let (rightward, leftward) = (lane(b).change_right, lane(a).change_left);
        compiled.sim.set_adjacent_over(left, right, rightward, leftward, beside);
    }
    for road in (0..net.roads().len()).filter_map(|r| net.road_id(r)) {
        for lane in 0..road.lane_count() {
            for pair in compiled.lanes(road, lane).windows(2) {
                compiled.sim.connect(pair[0], pair[1]);
            }
        }
    }
    let joined = join(&mut compiled, &abrupt, &mut warnings);
    intersection::build(&mut compiled, &resolved, next_way, &mut warnings);
    dead_ends(&mut compiled, &resolved, &joined, &abrupt);
    crate::keep_clear::add(&mut compiled, &mut warnings);
    // Only drawn, but warned of here, with the rest.
    for x in 0..net.intersections().len() {
        intersection::arrows(net, &resolved, x, &mut warnings);
    }
    declare_overlaps(&mut compiled, &related);
    part_neighbours(&mut compiled, &mut warnings)?;
    compiled.warnings = warnings;
    Ok(compiled)
}

/// Checks the lanes make a valid simulation network, parting neighbours that
/// don't line up with each other or with the lanes before them, as where a join
/// meets one and not the other: vehicles don't change between them. Of an
/// intersection's lanes, which nobody asked to be neighbours, without a word.
fn part_neighbours(
    compiled: &mut Compiled,
    warnings: &mut Vec<Warning>,
) -> Result<(), CompileError> {
    while let Err(error) = compiled.sim.validate() {
        let (lane, neighbour) = match error {
            NetworkError::OneWayNeighbor { lane, neighbor, .. }
            | NetworkError::NotAligned { lane, neighbor, .. } => (lane, neighbor),
            NetworkError::SectionMismatch { successor, beside, .. } => (successor, beside),
            error => return Err(CompileError::Network(error)),
        };
        compiled.sim.part(lane, neighbour);
        if !compiled.positions.contains_key(&lane) {
            continue;
        }
        let ((road, a), (_, b)) = (compiled.road_lane(lane), compiled.road_lane(neighbour));
        let problem = format!("its lanes {a} and {b} aren't beside each other: {error}");
        warnings.push(Warning::Road { road, problem });
    }
    Ok(())
}

/// Makes the pieces of lane `i` that overlap another lane of their road its
/// taper: a road for routing of their own, `way`, costing
/// [`DROPPED_COST`] more, so drivers change out of the lane before it, where
/// they can, and go through it where they can't.
fn taper(pieces: &mut [Piece], i: usize, way: traffic_sim::RoadId) {
    for piece in pieces {
        let geometry = piece.lanes[i].0.geometry();
        let overlaps = piece
            .lanes
            .iter()
            .enumerate()
            .any(|(j, (other, _))| j != i && geometry.overlap(other.geometry()).is_some());
        if overlaps {
            let lane = &mut piece.lanes[i].0;
            *lane = lane.clone().with_road(way).with_cost(DROPPED_COST);
        }
    }
}

/// Where along each of two lanes of a road, side by side the same way, the two
/// run beside each other: from where the later of them starts to where the
/// first of them ends, each found along the other, where they are square across
/// both. Lanes at a skewed end, or cut back for an intersection, start or end
/// apart.
pub(crate) fn side_by_side(sim: &SimNetwork, a: LaneId, b: LaneId) -> [std::ops::Range<f64>; 2] {
    let [ga, gb] = [a, b].map(|l| sim.lane(l).geometry());
    let [la, lb] = [ga.length(), gb.length()];
    let point = |g: &traffic_sim::LaneGeometry, s: f64| g.lane_to_world(g.lane_pos(s, 0.0));
    // Where `s` along `from` is along `onto`.
    let along =
        |from: &traffic_sim::LaneGeometry, s: f64, onto: &traffic_sim::LaneGeometry, near: f64| {
            onto.world_to_lane_near(point(from, s), onto.lane_pos(near, 0.0)).s
        };
    // The later start, and the earlier end, or theirs where they start or end
    // together.
    let (from_a, from_b) = match along(gb, 0.0, ga, 0.0) {
        s if s > SAME_POINT => (s, 0.0),
        _ => match along(ga, 0.0, gb, 0.0) {
            s if s > SAME_POINT => (0.0, s),
            _ => (0.0, 0.0),
        },
    };
    let (until_a, until_b) = match along(gb, lb, ga, la) {
        s if s < la - SAME_POINT => (s, lb),
        _ => match along(ga, la, gb, lb) {
            s if s < lb - SAME_POINT => (la, s),
            _ => (la, lb),
        },
    };
    [from_a..until_a, from_b..until_b]
}

/// What cutting a road's lanes at its ends needs: how it meets
/// intersections, at its start and its end, and how far each lane going out
/// of one runs out, by road and lane.
type Trim<'a> = (&'a [Option<RoadEnd>; 2], &'a HashMap<(usize, usize), f64>);

/// Road `r`'s pieces between `cuts`, distances along its reference line, each
/// sampled as a slice of it, so that its lanes end square across the road
/// where it is cut, as at its ends. With `trim`, each lane of its first and
/// last pieces is cut where its road's end's line crosses it, skewed or not,
/// and back from there where an intersection takes a stretch of it: a lane
/// coming in, at its stop line, and one going out, as far as it runs out; or
/// left whole, if nothing of it would be left.
fn pieces(
    net: &Network,
    r: usize,
    cuts: &[f64],
    trim: Option<Trim>,
    warnings: &mut Vec<Warning>,
) -> Result<Vec<Piece>, CompileError> {
    let road = &net.roads()[r];
    let length = road.path.length();
    for (i, (lane, _)) in road.lanes().enumerate() {
        if !lane.is_valid() {
            return Err(CompileError::Profile { road: net.road_at(r), lane: i });
        }
    }
    // Where its lanes ease, along the road, and where its keep-clear zones
    // start and end.
    let eases: Vec<f64> = (road.lanes().flat_map(|(lane, _)| lane.vertices(LANE_TOLERANCE)))
        .chain(crate::keep_clear::vertices(net, r))
        .collect();
    let bounds: Vec<f64> =
        std::iter::once(0.0).chain(cuts.iter().copied()).chain([length]).collect();
    let mut out = Vec::new();
    for w in bounds.windows(2) {
        let path = match cuts.is_empty() {
            true => road.path.clone(),
            false => road.path.slice(w[0], w[1]),
        };
        let extra: Vec<f64> = eases.iter().map(|s| s - w[0]).collect();
        let line = path
            .sample(LANE_TOLERANCE, &extra)
            .map_err(|error| CompileError::Path { road: net.road_at(r), error })?;
        // Each vertex's distance along the road.
        let along: Vec<f64> = line.s.iter().map(|s| w[0] + s).collect();
        let mut lanes = Vec::new();
        let mut reverses = Vec::new();
        let mut stretches = Vec::new();
        let (first, last) = (w[0] == 0.0, w[1] == length);
        for (i, (lane, reverse)) in road.lanes().enumerate() {
            let offsets: Vec<f64> = along.iter().map(|&s| lane.at(s).offset).collect();
            let mut points = line.offset(&offsets);
            let mut half_widths: Vec<[f64; 2]> = along
                .iter()
                .map(|&s| {
                    let at = lane.at(s);
                    [at.left, at.right]
                })
                .collect();
            // Its widths across itself, as the simulation measures them: the
            // road gives them across its reference line, so where the lane
            // runs at an angle to that, as where it eases across the road,
            // they are narrower by its cosine, and lanes easing side by side
            // still only touch rather than overlap.
            for (widths, cos) in half_widths.iter_mut().zip(slants(&line.points, &points)) {
                *widths = widths.map(|w| w * cos);
            }
            // Before its start and after its end, along the reference line.
            let mut cut: [Option<Stretch>; 2] = [None, None];
            if let Some((road_ends, run_outs)) = trim {
                let total = *ends::arc_lengths(&points).last().expect("a lane has its ends");
                let mut bounds = [0.0, total];
                for (e, at_end) in [(0, false), (1, true)] {
                    if !(if at_end { last } else { first }) {
                        continue;
                    }
                    let end = ends::meet(&points, &end_line(road, at_end, 0.0).line, at_end);
                    bounds[e] = end;
                    let Some(meets) = &road_ends[e] else {
                        continue;
                    };
                    // Coming in at its road's end, or start, at its stop line;
                    // going out, as far as it runs out.
                    let coming_in = reverse != at_end;
                    let within = match coming_in {
                        true => {
                            let stop = end_line(road, at_end, meets.set_back).line;
                            ends::meet(&points, &stop, at_end)
                        }
                        false => {
                            let run_out = run_outs.get(&(r, i)).copied().unwrap_or(0.0);
                            if at_end { end - run_out } else { end + run_out }
                        }
                    };
                    if (within - end).abs() > SAME_POINT {
                        let (from, to) = if at_end { (within, end) } else { (end, within) };
                        let (points, widths) = ends::slice(&points, &half_widths, from, to);
                        cut[e] = Some(Stretch { points, widths });
                        bounds[e] = within;
                    }
                }
                if bounds[1] - bounds[0] < SAME_POINT {
                    let problem = format!("its lane {i} is cut away by its ends");
                    warnings.push(Warning::Road { road: net.road_at(r), problem });
                    (cut, bounds) = ([None, None], [0.0, total]);
                }
                (points, half_widths) = ends::slice(&points, &half_widths, bounds[0], bounds[1]);
            }
            if reverse {
                points.reverse();
                half_widths.reverse();
                cut.reverse();
                for stretch in cut.iter_mut().flatten() {
                    stretch.points.reverse();
                    stretch.widths.reverse();
                }
            }
            stretches.push(cut);
            let way = traffic_sim::RoadId(2 * r as u32 + u32::from(reverse));
            let built = Lane::with_half_widths(&points, &half_widths, road.speed_limit, way)
                .map_err(|error| CompileError::Lane { road: net.road_at(r), lane: i, error })?
                .with_allows(lane.allows);
            // Drivers keep to the side they drive on, on roads faster than the
            // network says.
            let keeping = net.keep_side_above.is_some_and(|above| road.speed_limit > above);
            let built = match (keeping, net.drives_on) {
                (false, _) => built,
                (true, Side::Left) => built.with_keep(Keep::Left),
                (true, Side::Right) => built.with_keep(Keep::Right),
            };
            lanes.push((built, arc_lengths(&points)));
            reverses.push(reverse);
        }
        // `b` is on `a`'s left, as `a` runs, if its edge on the right touches
        // `a`'s edge on the left at every vertex.
        let mut neighbours = Vec::new();
        let described: Vec<_> = road.lanes().collect();
        for (a, &(lane_a, reverse_a)) in described.iter().enumerate() {
            for (b, &(lane_b, reverse_b)) in described.iter().enumerate() {
                if a == b || reverse_a != reverse_b {
                    continue;
                }
                let touches = along.iter().all(|&s| {
                    let [a_right, a_left] = lane_a.edges(s, reverse_a);
                    let [b_right, b_left] = lane_b.edges(s, reverse_b);
                    match reverse_a {
                        false => (b_right - a_left).abs() < SAME_POINT,
                        true => (b_left - a_right).abs() < SAME_POINT,
                    }
                });
                if touches {
                    neighbours.push([a, b]);
                }
            }
        }
        out.push(Piece {
            from: w[0],
            s: along,
            lanes,
            reverse: reverses,
            neighbours,
            stretches,
        });
    }
    Ok(out)
}

/// How far along a polyline each of its vertices is.
fn arc_lengths(points: &[DVec2]) -> Vec<f64> {
    let mut s = vec![0.0];
    for w in points.windows(2) {
        s.push(s[s.len() - 1] + w[0].distance(w[1]));
    }
    s
}

/// Connects the lanes at each join wherever one ends where another starts:
/// the first road's forward lanes into the second's, and the second's reverse
/// lanes into the first's. Every lane at a join should meet one across it, from
/// one of the joins at its road's end: two roads may each join one lane of a
/// road of two.
fn join(compiled: &mut Compiled, abrupt: &[Abrupt], warnings: &mut Vec<Warning>) -> Vec<LaneId> {
    // For each lane, its start and its end: whether it is at a join, and
    // whether it meets a lane across one.
    let mut ends = vec![[(false, false); 2]; compiled.ids.len()];
    let net = compiled.network.clone();
    for &[from, to] in net.joins() {
        // A road's lanes one way, by the lanes they start and end on.
        let lanes = |id: RoadId, reverse: bool| {
            let forward = net.roads()[id.index()].forward.len();
            let range = match reverse {
                false => 0..forward,
                true => forward..id.lane_count(),
            };
            range.map(|i| compiled.ends(id, i)).collect::<Vec<_>>()
        };
        for (ending, starting) in [
            (lanes(from, false), lanes(to, false)),
            (lanes(to, true), lanes(from, true)),
        ] {
            for &[_, a] in &ending {
                ends[compiled.position(a)][End::End as usize].0 = true;
            }
            for &[b, _] in &starting {
                ends[compiled.position(b)][End::Start as usize].0 = true;
            }
            for &[_, a] in &ending {
                let centerline = |id: LaneId| compiled.sim.lane(id).geometry().centerline();
                let end = centerline(a).last().expect("a lane has its ends");
                for &[b, _] in &starting {
                    let centerline = |id: LaneId| compiled.sim.lane(id).geometry().centerline();
                    let start = centerline(b).next().expect("a lane has its ends");
                    if end.distance(start) >= SAME_POINT {
                        continue;
                    }
                    ends[compiled.position(a)][End::End as usize].1 = true;
                    ends[compiled.position(b)][End::Start as usize].1 = true;
                    if a == b {
                        let problem = "it joins itself, so a lane would be its own successor: \
                                       a ring is two roads at least";
                        let problem = problem.to_string();
                        warnings.push(Warning::Road { road: from, problem });
                        continue;
                    }
                    // Once, if the join is made twice.
                    if !compiled.sim.lane(a).successors().contains(&b) {
                        compiled.sim.connect(a, b);
                    }
                }
            }
        }
    }
    for road in (0..net.roads().len()).filter_map(|r| net.road_id(r)) {
        for lane in 0..road.lane_count() {
            let [first, last] = compiled.ends(road, lane);
            for (end, id) in [(End::Start, first), (End::End, last)] {
                let meant = Abrupt { road: road.index(), lane, end };
                if ends[compiled.position(id)][end as usize] == (true, false)
                    && !abrupt.contains(&meant)
                {
                    warnings.push(Warning::Unjoined { road, lane, end });
                }
            }
        }
    }
    let at_join =
        |(lane, ends): (usize, &[(bool, bool); 2])| ends[1].0.then_some(compiled.ids[lane]);
    ends.iter().enumerate().filter_map(at_join).collect()
}

/// Makes dead ends of the lanes that lead nowhere but where a road goes on:
/// those ending at a join, or coming into an intersection, with no lane
/// after them, and those dropped too abruptly to follow their tapers, so that
/// vehicles leave the network only at its edges. `joined` are the lanes that
/// end at a join.
fn dead_ends(compiled: &mut Compiled, resolved: &Resolved, joined: &[LaneId], abrupt: &[Abrupt]) {
    let net = compiled.network.clone();
    let mut ends: Vec<LaneId> = joined.to_vec();
    for road in (0..net.roads().len()).filter_map(|r| net.road_id(r)) {
        let forward = net.roads()[road.index()].forward.len();
        for lane in 0..road.lane_count() {
            // Coming into an intersection at its road's end, running forward,
            // or at its start, in reverse.
            let at = usize::from(lane < forward);
            let into = resolved.road_ends[road.index()][at].is_some();
            let dropped = abrupt.contains(&Abrupt { road: road.index(), lane, end: End::End });
            if into || dropped {
                ends.push(compiled.ends(road, lane)[1]);
            }
        }
    }
    for lane in ends {
        if compiled.sim.lane(lane).successors().is_empty() {
            compiled.sim.set_exits(lane, false);
        }
    }
}

/// Tells the simulation which lanes may overlap: every two of related roads,
/// on every piece, but those of one lane, which follow one another. Those
/// whose outlines don't overlap, and neighbours, which only touch, it passes
/// over.
fn declare_overlaps(compiled: &mut Compiled, related: &[[usize; 2]]) {
    let net = compiled.network.clone();
    for &[r1, r2] in related {
        let (a, b) = (
            net.road_id(r1).expect("a road"),
            net.road_id(r2).expect("a road"),
        );
        for i in 0..a.lane_count() {
            for j in 0..b.lane_count() {
                if r1 == r2 && i >= j {
                    continue;
                }
                for x in compiled.lanes(a, i) {
                    for y in compiled.lanes(b, j) {
                        compiled.sim.declare_overlap(x, y);
                    }
                }
            }
        }
    }
}

/// At each vertex of `lane`, a polyline offset from `line` vertex for vertex,
/// the cosine of the angle between them there: the lesser of the segments'
/// either side, as the simulation sets out a lane's outline across each of its
/// segments from the half-widths at its ends, so a lane narrowed by it is no
/// wider across either segment than it should be.
fn slants(line: &[DVec2], lane: &[DVec2]) -> Vec<f64> {
    let cos = |k: usize| match (
        (line[k + 1] - line[k]).try_normalize(),
        (lane[k + 1] - lane[k]).try_normalize(),
    ) {
        (Some(a), Some(b)) => a.dot(b).clamp(0.0, 1.0),
        _ => 1.0,
    };
    let segments: Vec<f64> = (0..lane.len().saturating_sub(1)).map(cos).collect();
    (0..lane.len())
        .map(|k| {
            let before = k.checked_sub(1).map_or(1.0, |k| segments[k]);
            let after = segments.get(k).copied().unwrap_or(1.0);
            before.min(after)
        })
        .collect()
}

#[cfg(test)]
mod test {
    use glam::DVec2;
    use traffic_sim::Side;

    use super::*;
    use crate::{Path, Road, RoadLane, Station, kmh};

    /// The simulation's lane for a road's `i`th lane, which isn't cut.
    fn only(c: &Compiled, road: RoadId, i: usize) -> LaneId {
        let lanes = c.lanes(road, i);
        assert_eq!(lanes.len(), 1, "road {}, lane {i} is cut", road.index());
        lanes[0]
    }

    /// The lane a road's `i`th lane starts on.
    fn first(c: &Compiled, road: RoadId, i: usize) -> LaneId {
        c.lanes(road, i)[0]
    }

    /// The lane a road's `i`th lane ends on.
    fn last(c: &Compiled, road: RoadId, i: usize) -> LaneId {
        *c.lanes(road, i).last().unwrap()
    }

    fn lane(offset: f64) -> RoadLane {
        RoadLane::new(offset, 3.5)
    }

    /// A straight 100 m road with two lanes each way.
    fn two_by_two() -> (Network, crate::RoadId) {
        let mut net = Network::new(Side::Left);
        let road = net.add_road(Road {
            path: Path::new(DVec2::ZERO).line_to(DVec2::new(100.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-1.75), lane(-5.25)],
            reverse: vec![lane(1.75), lane(5.25)],
        });
        (net, road)
    }

    #[test]
    fn lanes_easing_across_the_road_side_by_side_only_touch() {
        // Two lanes easing 2.5 m across the road side by side, gently and
        // steeply: as wide across themselves as they are apart, so neither
        // overlaps the other, and the road isn't cut where they would.
        for over in [40.0, 10.0] {
            let mut net = Network::new(Side::Left);
            let lane = |from: f64, to: f64| {
                RoadLane::through(vec![
                    Station::new(20.0, from, 3.5),
                    Station::new(20.0 + over, to, 3.5),
                ])
            };
            net.add_road(Road {
                path: Path::new(DVec2::ZERO).line_to(DVec2::new(100.0, 0.0)),
                speed_limit: kmh(50.0),
                skew: Default::default(),
                buffers: vec![],
                forward: vec![lane(-1.75, -4.25), lane(-5.25, -7.75)],
                reverse: vec![],
            });
            let compiled = compile(&net).unwrap();
            assert!(
                compiled.warnings().is_empty(),
                "{over}: {:?}",
                compiled.warnings()
            );
            let sim = compiled.sim_network();
            assert_eq!(sim.lanes().count(), 2, "{over}");
            let [a, b] = [0, 1].map(|i| sim.lane(compiled.ids[i]).geometry());
            assert!(a.overlap(b).is_none(), "{over}");
        }
    }

    #[test]
    fn forward_lanes_come_first_and_reverse_lanes_run_backward() {
        let (net, road) = two_by_two();
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        let start = |i| sim.lane(only(&c, road, i)).geometry().centerline().next().unwrap();
        assert_eq!(start(0), DVec2::new(0.0, -1.75));
        assert_eq!(start(1), DVec2::new(0.0, -5.25));
        assert_eq!(start(2), DVec2::new(100.0, 1.75));
        assert_eq!(start(3), DVec2::new(100.0, 5.25));
        assert_eq!(sim.lane(only(&c, road, 0)).speed_limit(), kmh(60.0));
    }

    #[test]
    fn lanes_side_by_side_the_same_way_are_neighbours() {
        let (net, road) = two_by_two();
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        let neighbour = |i, side| sim.lane(only(&c, road, i)).adj(side).map(|n| n.lane);
        // Forward, lane 1 is to the right of lane 0, the inner one.
        assert_eq!(neighbour(0, Side::Right), Some(only(&c, road, 1)));
        assert_eq!(neighbour(1, Side::Left), Some(only(&c, road, 0)));
        assert_eq!(
            neighbour(0, Side::Left),
            None,
            "the opposite way is no neighbour"
        );
        // In reverse, lane 3 is to the right of lane 2, its inner one.
        assert_eq!(neighbour(2, Side::Right), Some(only(&c, road, 3)));
        assert_eq!(neighbour(3, Side::Left), Some(only(&c, road, 2)));
        assert_eq!(neighbour(2, Side::Left), None);
    }

    #[test]
    fn lanes_apart_are_no_neighbours() {
        let mut net = Network::new(Side::Left);
        let road = net.add_road(Road {
            path: Path::new(DVec2::ZERO).line_to(DVec2::new(100.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0), lane(-4.0)],
            reverse: vec![],
        });
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        assert_eq!(sim.lane(only(&c, road, 0)).adj(Side::Right), None);
    }

    /// A road of one lane forward along `path`.
    fn one_lane(path: Path) -> Road {
        Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0)],
            reverse: vec![],
        }
    }

    fn line(from: (f64, f64), to: (f64, f64)) -> Path {
        Path::new(DVec2::new(from.0, from.1)).line_to(DVec2::new(to.0, to.1))
    }

    #[test]
    fn a_join_runs_forward_lanes_on_and_reverse_lanes_back() {
        let mut net = Network::new(Side::Left);
        let road = |path| Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-1.75), lane(-5.25)],
            reverse: vec![lane(1.75), lane(5.25)],
        };
        let a = net.add_road(road(line((0.0, 0.0), (50.0, 0.0))));
        let b = net.add_road(road(line((50.0, 0.0), (100.0, 0.0))));
        net.join(a, b);
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        let successors = |road: crate::RoadId, i| sim.lane(only(&c, road, i)).successors().to_vec();
        assert_eq!(successors(a, 0), [only(&c, b, 0)]);
        assert_eq!(successors(a, 1), [only(&c, b, 1)]);
        assert_eq!(successors(b, 2), [only(&c, a, 2)]);
        assert_eq!(successors(b, 3), [only(&c, a, 3)]);
        assert_eq!(successors(b, 0), [], "the network ends there");
    }

    #[test]
    fn a_ring_is_two_roads_not_one_joined_to_itself() {
        // A circle of radius 50, near enough, from four cubics: as one road
        // joined to itself, and as two halves joined each to the other.
        let (r, k) = (50.0, 0.5523 * 50.0);
        let p = DVec2::new;
        let road = |path: Path| Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0), lane(3.5)],
            reverse: vec![],
        };
        let south = || {
            Path::new(p(r, 0.0)).cubic_to(p(r, -k), p(k, -r), p(0.0, -r)).cubic_to(
                p(-k, -r),
                p(-r, -k),
                p(-r, 0.0),
            )
        };
        let mut net = Network::new(Side::Left);
        let ring = net.add_road(road(
            south()
                .cubic_to(p(-r, k), p(-k, r), p(0.0, r))
                .cubic_to(p(k, r), p(r, k), p(r, 0.0)),
        ));
        net.join(ring, ring);
        let c = compile(&net).unwrap();
        let warned = c.warnings()[0].to_string();
        assert!(warned.contains("its own successor"), "{warned}");
        assert!(c.sim_network().lane(only(&c, ring, 0)).successors().is_empty());

        let mut net = Network::new(Side::Left);
        let north = Path::new(p(-r, 0.0)).cubic_to(p(-r, k), p(-k, r), p(0.0, r)).cubic_to(
            p(k, r),
            p(r, k),
            p(r, 0.0),
        );
        let (a, b) = (net.add_road(road(south())), net.add_road(road(north)));
        net.join(a, b);
        net.join(b, a);
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        for i in 0..2 {
            assert_eq!(sim.lane(only(&c, a, i)).successors(), [only(&c, b, i)]);
            assert_eq!(sim.lane(only(&c, b, i)).successors(), [only(&c, a, i)]);
        }
    }

    #[test]
    fn two_lanes_meeting_one_merge_and_one_meeting_two_diverge() {
        let mut net = Network::new(Side::Left);
        let p = DVec2::new;
        let main = net.add_road(one_lane(line((0.0, 0.0), (100.0, 0.0))));
        // Curving in from the left to meet it end on.
        let ramp = net.add_road(one_lane(Path::new(p(0.0, 20.0)).cubic_to(
            p(50.0, 20.0),
            p(60.0, 0.0),
            p(100.0, 0.0),
        )));
        let on = net.add_road(one_lane(line((100.0, 0.0), (200.0, 0.0))));
        // And on, or curving away to the right.
        let ahead = net.add_road(one_lane(line((200.0, 0.0), (300.0, 0.0))));
        let away = net.add_road(one_lane(Path::new(p(200.0, 0.0)).cubic_to(
            p(240.0, 0.0),
            p(250.0, -20.0),
            p(300.0, -20.0),
        )));
        for (from, to) in [(main, on), (ramp, on), (on, ahead), (on, away)] {
            net.join(from, to);
        }
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        assert_eq!(
            sim.lane(only(&c, on, 0)).predecessors(),
            [last(&c, main, 0), last(&c, ramp, 0)]
        );
        // Successors go from left to right.
        assert_eq!(
            sim.lane(only(&c, on, 0)).successors(),
            [first(&c, ahead, 0), first(&c, away, 0)]
        );
    }

    #[test]
    fn a_placement_is_along_the_reference_line_whichever_way_its_lane_runs() {
        let (net, road) = two_by_two();
        let c = compile(&net).unwrap();
        let ahead = c.place(road, 0, 30.0, 10.0).unwrap();
        assert_eq!((ahead.lane, ahead.speed), (only(&c, road, 0), 10.0));
        assert!((ahead.s - 30.0).abs() < 1e-6, "{}", ahead.s);
        // A reverse lane runs back from the road's end.
        let back = c.place(road, 2, 30.0, 10.0).unwrap();
        assert_eq!(back.lane, only(&c, road, 2));
        assert!((back.s - 70.0).abs() < 1e-6, "{}", back.s);
        assert_eq!(
            c.place(road, 4, 30.0, 10.0).err(),
            Some(PlaceError::NoSuchLane { road, lane: 4, lanes: 4 })
        );
        assert!(matches!(
            c.place(road, 0, 101.0, 10.0),
            Err(PlaceError::OffRoad { road: r, .. }) if r == road
        ));
    }

    #[test]
    fn a_placement_on_a_road_cut_in_pieces_is_on_the_piece_there() {
        let mut net = Network::new(Side::Left);
        let p = DVec2::new;
        let main = net.add_road(one_lane(line((0.0, 0.0), (100.0, 0.0))));
        let ramp = net.add_road(one_lane(Path::new(p(0.0, 20.0)).cubic_to(
            p(50.0, 20.0),
            p(60.0, 0.0),
            p(100.0, 0.0),
        )));
        let on = net.add_road(one_lane(line((100.0, 0.0), (200.0, 0.0))));
        net.join(main, on);
        net.join(ramp, on);
        let c = compile(&net).unwrap();
        let pieces = c.lanes(main, 0);
        assert_eq!(pieces.len(), 2, "cut where the ramp comes in over it");
        let cut = 100.0 - c.sim_network().lane(pieces[1]).geometry().length();
        let before = c.place(main, 0, cut - 1.0, 10.0).unwrap();
        assert_eq!(before.lane, pieces[0]);
        assert!((before.s - (cut - 1.0)).abs() < 1e-6);
        let after = c.place(main, 0, cut + 1.0, 10.0).unwrap();
        assert_eq!(after.lane, pieces[1]);
        assert!((after.s - 1.0).abs() < 1e-6, "{}", after.s);
    }

    #[test]
    fn a_lane_follows_its_profile_and_has_neighbours_only_where_it_touches_them() {
        // The outer lane eases in over the inner one from 100 m to 180 m.
        let mut net = Network::new(Side::Left);
        let easing = RoadLane::through(vec![
            Station::new(100.0, -5.25, 3.5),
            Station::new(180.0, -1.75, 3.5),
        ]);
        let road = net.add_road(Road {
            path: line((0.0, 0.0), (200.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-1.75), easing.clone()],
            reverse: vec![],
        });
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        // Cut where they start to overlap.
        let (inner, outer) = (c.lanes(road, 0), c.lanes(road, 1));
        assert_eq!((inner.len(), outer.len()), (2, 2));
        // Each vertex exactly where the ease puts it: offset from a straight
        // reference line, it is at its station's offset straight across, and
        // the cut falls where the offset is constant.
        for &piece in &outer {
            for p in sim.lane(piece).geometry().centerline() {
                assert_eq!(p.y, easing.at(p.x).offset, "{p}");
            }
        }
        // Side by side until then, and not where they ease together.
        let right = |lane: LaneId| sim.lane(lane).adj(Side::Right).map(|n| n.lane);
        assert_eq!(right(inner[0]), Some(outer[0]));
        assert_eq!(right(inner[1]), None);
    }

    #[test]
    fn a_dropped_lane_s_taper_is_a_road_of_its_own_for_routing_costing_more() {
        let mut net = Network::new(Side::Left);
        let dropped = RoadLane::through(vec![
            Station::new(100.0, -5.25, 3.5),
            Station::new(180.0, -1.75, 3.5),
        ])
        .dropped();
        let road = net.add_road(Road {
            path: line((0.0, 0.0), (200.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-1.75), dropped],
            reverse: vec![],
        });
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        let (inner, outer) = (c.lanes(road, 0), c.lanes(road, 1));
        let [before, taper] = [outer[0], outer[1]].map(|l| sim.lane(l));
        assert_eq!((before.cost(), taper.cost()), (0.0, DROPPED_COST));
        assert_eq!(before.road(), sim.lane(inner[0]).road());
        assert_ne!(taper.road(), before.road());
        assert_ne!(taper.road(), sim.lane(inner[1]).road());
        assert_eq!(sim.lane(inner[1]).cost(), 0.0);
    }

    #[test]
    fn a_lane_narrowing_beside_its_neighbour_stays_its_neighbour() {
        // The outer lane narrows to half its width, its edge against the inner
        // lane's staying put.
        let mut net = Network::new(Side::Left);
        let narrowing = RoadLane::through(vec![
            Station::new(50.0, -5.25, 3.5),
            Station::new(150.0, -4.375, 1.75),
        ]);
        let road = net.add_road(Road {
            path: line((0.0, 0.0), (200.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-1.75), narrowing],
            reverse: vec![],
        });
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        let neighbour = sim.lane(only(&c, road, 0)).adj(Side::Right).map(|n| n.lane);
        assert_eq!(neighbour, Some(only(&c, road, 1)));
        let half_widths = sim.lane(only(&c, road, 1)).geometry().half_widths();
        assert_eq!(half_widths.last(), Some(&[0.875, 0.875]));
    }

    #[test]
    fn a_profile_running_backward_fails_to_compile() {
        let mut net = Network::new(Side::Left);
        let backward = RoadLane::through(vec![
            Station::new(80.0, 0.0, 3.5),
            Station::new(20.0, 1.0, 3.5),
        ]);
        let road = net.add_road(Road {
            path: line((0.0, 0.0), (100.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![backward],
            reverse: vec![],
        });
        assert_eq!(
            compile(&net).err(),
            Some(CompileError::Profile { road, lane: 0 })
        );
    }

    #[test]
    fn a_lane_compiles_on_a_curve_nearly_as_tight_as_its_half_width_from_end_to_end() {
        // A lane 3.5 m wide round a quarter turn of 2 m radius, starting and
        // ending on it: its end segments run along its tangents and bend more
        // sharply than the curve, but not so much as to fold it.
        let mut net = Network::new(Side::Left);
        let path =
            Path::new(DVec2::ZERO).arc_to(DVec2::new(2.0, 0.0), -std::f64::consts::FRAC_PI_2);
        net.add_road(one_lane(path));
        compile(&net).unwrap();
    }

    #[test]
    fn a_lane_meeting_nothing_across_a_join_is_warned_of() {
        let mut net = Network::new(Side::Left);
        let two = net.add_road(Road {
            path: line((0.0, 0.0), (50.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(-1.75), lane(-5.25)],
            reverse: vec![],
        });
        let one = net.add_road(one_lane(line((50.0, 0.0), (100.0, 0.0))));
        net.join(two, one);
        // Neither of the first road's lanes is on the second's centreline.
        assert_eq!(
            compile(&net).unwrap().warnings(),
            [
                Warning::Unjoined { road: two, lane: 0, end: End::End },
                Warning::Unjoined { road: two, lane: 1, end: End::End },
                Warning::Unjoined { road: one, lane: 0, end: End::Start },
            ]
        );

        // As is one starting at a join from nothing.
        let mut net = Network::new(Side::Left);
        let one = net.add_road(one_lane(line((0.0, 0.0), (50.0, 0.0))));
        let two = net.add_road(Road {
            path: line((50.0, 0.0), (100.0, 0.0)),
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0), lane(-3.5)],
            reverse: vec![],
        });
        net.join(one, two);
        assert_eq!(
            compile(&net).unwrap().warnings(),
            [Warning::Unjoined { road: two, lane: 1, end: End::Start }]
        );
    }

    #[test]
    fn neighbours_one_of_which_meets_nothing_across_a_join_are_parted_beyond_it() {
        let mut net = Network::new(Side::Left);
        let two = |net: &mut Network, path, lanes: [f64; 2]| {
            net.add_road(Road {
                path,
                speed_limit: kmh(60.0),
                skew: Default::default(),
                buffers: vec![],
                forward: lanes.map(lane).to_vec(),
                reverse: vec![],
            })
        };
        let before = two(&mut net, line((0.0, 0.0), (50.0, 0.0)), [0.0, -3.5]);
        let after = two(&mut net, line((50.0, 0.0), (100.0, 0.0)), [0.0, -3.5]);
        // Its outer lane a little narrower, so it starts beside the first's
        // end.
        let outer = RoadLane::new(-3.4, 3.3);
        net.roads[after.index()].forward[1] = outer;
        net.join(before, after);
        let c = compile(&net).unwrap();
        assert_eq!(c.sim_network().validate(), Ok(()));
        let [unjoined @ .., parted] = c.warnings() else {
            panic!("warnings");
        };
        assert_eq!(
            unjoined,
            [
                Warning::Unjoined { road: before, lane: 1, end: End::End },
                Warning::Unjoined { road: after, lane: 1, end: End::Start },
            ]
        );
        let parted = parted.to_string();
        assert!(parted.contains("aren't beside each other"), "{parted}");
        let neighbours = |road| {
            let lane = c.sim_network().lane(only(&c, road, 0));
            (lane.adj_left().is_some(), lane.adj_right().is_some())
        };
        assert_eq!(neighbours(before), (false, true));
        assert_eq!(neighbours(after), (false, false));
    }

    #[test]
    fn roads_side_by_side_may_each_join_a_lane_of_one_road() {
        let mut net = Network::new(Side::Left);
        let two_lanes = |path| Road {
            path,
            speed_limit: kmh(60.0),
            skew: Default::default(),
            buffers: vec![],
            forward: vec![lane(0.0), lane(-3.5)],
            reverse: vec![],
        };
        let inner = net.add_road(one_lane(line((0.0, 0.0), (50.0, 0.0))));
        let outer = net.add_road(one_lane(line((0.0, -3.5), (50.0, -3.5))));
        let both = net.add_road(two_lanes(line((50.0, 0.0), (100.0, 0.0))));
        let inner_out = net.add_road(one_lane(line((100.0, 0.0), (150.0, 0.0))));
        let outer_out = net.add_road(one_lane(line((100.0, -3.5), (150.0, -3.5))));
        for (from, to) in [
            (inner, both),
            (outer, both),
            (both, inner_out),
            (both, outer_out),
        ] {
            net.join(from, to);
        }
        // Twice, to no effect.
        net.join(inner, both);
        let c = compile(&net).unwrap();
        let sim = c.sim_network();
        assert_eq!(
            sim.lane(only(&c, both, 0)).predecessors(),
            [only(&c, inner, 0)]
        );
        assert_eq!(
            sim.lane(only(&c, both, 1)).predecessors(),
            [only(&c, outer, 0)]
        );
        assert_eq!(
            sim.lane(only(&c, both, 0)).successors(),
            [only(&c, inner_out, 0)]
        );
        assert_eq!(
            sim.lane(only(&c, both, 1)).successors(),
            [only(&c, outer_out, 0)]
        );
    }

    #[test]
    fn a_join_naming_another_network_s_road_fails_to_compile() {
        let mut other = Network::new(Side::Left);
        other.add_road(one_lane(line((0.0, 0.0), (50.0, 0.0))));
        let stranger = other.add_road(one_lane(line((50.0, 0.0), (100.0, 0.0))));
        let mut net = Network::new(Side::Left);
        let road = net.add_road(one_lane(line((0.0, 0.0), (50.0, 0.0))));
        net.join(road, stranger);
        assert_eq!(
            compile(&net).err(),
            Some(CompileError::NoSuchRoad { road: stranger })
        );
    }

    #[test]
    #[should_panic(expected = "has 4 lanes")]
    fn a_lane_beyond_the_road_s_panics() {
        let (net, road) = two_by_two();
        compile(&net).unwrap().lanes(road, 4);
    }
}
