//! Intersections: where roads meet and lanes cross, merge and diverge freely,
//! each connection a lane from one road's lane coming in to another's going
//! out.

use glam::DVec2;
use traffic_sim::{Lane, LaneId, RoadId as SimRoadId};

use crate::compile::{CompileError, Compiled, LANE_TOLERANCE};
use crate::path::sample_bezier;
use crate::{Network, RoadId};

/// Identifies an intersection of a [`Network`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct IntersectionId(pub u32);

/// Roads meeting, each at whichever of its ends is the nearer the others',
/// and the lanes through: each from a lane of one road coming in to a lane of
/// one going out.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub struct Intersection {
    pub roads: Vec<RoadId>,
    /// Each road's lanes coming in, and the exits each connects to (see
    /// [`Intersection::add_lanes`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub lanes: Vec<Lanes>,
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
        Self { roads, lanes: Vec::new() }
    }

    /// Connects `from`'s lanes coming in to exits: one list for each of them,
    /// in its lane order, of the exits it connects to. The exits are the
    /// lanes going out, numbered across the intersection road by road, in
    /// the order its roads were given, `from` among them, each road's in its
    /// lane order. Compiling fails if `from` isn't one of its roads, it has
    /// fewer lanes coming in, or an exit isn't one.
    pub fn add_lanes(&mut self, from: RoadId, to: Vec<Vec<usize>>) {
        self.lanes.push(Lanes { from, to });
    }
}

/// How a road meets an intersection: its end, if not its start, and its lanes
/// coming in and going out there, by their indices in its lanes.
pub(crate) struct Meeting {
    pub road: RoadId,
    pub at_end: bool,
    pub lanes_in: Vec<usize>,
    pub lanes_out: Vec<usize>,
}

/// How each of intersection `x`'s roads meets it, in the order they were
/// given: at whichever of its ends is the nearer the other roads' ends, by
/// half at least.
pub(crate) fn meetings(net: &Network, x: usize) -> Result<Vec<Meeting>, CompileError> {
    let intersection = &net.intersections()[x];
    for &road in &intersection.roads {
        if net.road_id(road.index()) != Some(road) {
            return Err(CompileError::NoSuchRoad { road: road.index() });
        }
    }
    if intersection.roads.len() < 2 {
        return Err(CompileError::Intersection {
            intersection: x,
            problem: "has fewer than two roads".into(),
        });
    }
    let ends = |road: RoadId| {
        let path = &net.roads()[road.index()].path;
        let pose = |s: f64| path.pose(s).expect("its ends are along it").0;
        [pose(0.0), pose(path.length())]
    };
    let mut meetings = Vec::new();
    for (i, &road) in intersection.roads.iter().enumerate() {
        let others: Vec<DVec2> = (intersection.roads.iter().enumerate())
            .filter(|&(j, _)| j != i)
            .flat_map(|(_, &other)| ends(other))
            .collect();
        let near = |p: DVec2| others.iter().map(|q| p.distance(*q)).fold(f64::MAX, f64::min);
        let [start, end] = ends(road).map(near);
        if start.min(end) * 2.0 > start.max(end) {
            let problem = format!(
                "road {}: neither end is clearly the nearer the others'",
                road.index()
            );
            return Err(CompileError::Intersection { intersection: x, problem });
        }
        let at_end = end < start;
        let forward = net.roads()[road.index()].forward.len();
        let (forward, reverse) = (
            (0..forward).collect(),
            (forward..road.lane_count()).collect(),
        );
        let (lanes_in, lanes_out) = match at_end {
            true => (forward, reverse),
            false => (reverse, forward),
        };
        meetings.push(Meeting { road, at_end, lanes_in, lanes_out });
    }
    Ok(meetings)
}

/// Builds each intersection's lanes through, linking each from its lane in
/// to its lane out, and makes each intersection's lanes one junction, with no
/// barriers. Each lane through is a quintic Bézier, with no curvature at
/// either end, narrowing or widening linearly from its lane in's width to its
/// lane out's. Each way from one road into another is a road for routing,
/// numbered from `next_way`; returns the next.
pub(crate) fn build(compiled: &mut Compiled, mut next_way: u32) -> Result<u32, CompileError> {
    let net = compiled.network().clone();
    for (x, intersection) in net.intersections().iter().enumerate() {
        let meetings = meetings(&net, x)?;
        let exits: Vec<(RoadId, usize)> = meetings
            .iter()
            .flat_map(|m| m.lanes_out.iter().map(move |&lane| (m.road, lane)))
            .collect();
        let fail = |problem: String| CompileError::Intersection { intersection: x, problem };
        // Each connection, with whether each lane in has one.
        let mut connections: Vec<((RoadId, usize), (RoadId, usize))> = Vec::new();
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
                return Err(fail(format!(
                    "road {road} has {count} lanes coming in, not {}",
                    lanes.to.len()
                )));
            }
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
        // Each way from one road into another, a road for routing.
        let mut ways: Vec<([usize; 2], SimRoadId)> = Vec::new();
        let mut through = Vec::new();
        for (from, to) in connections {
            let [_, lane_in] = compiled.ends(from.0, from.1);
            let [lane_out, _] = compiled.ends(to.0, to.1);
            let key = [from.0.index(), to.0.index()];
            let way = match ways.iter().find(|(k, _)| *k == key) {
                Some(&(_, way)) => way,
                None => {
                    ways.push((key, SimRoadId(next_way)));
                    next_way += 1;
                    SimRoadId(next_way - 1)
                }
            };
            let limit = net.roads()[from.0.index()]
                .speed_limit
                .min(net.roads()[to.0.index()].speed_limit);
            let lane = connector(compiled, lane_in, lane_out, limit, way).map_err(|error| {
                let (a, b) = (from.0.index(), to.0.index());
                fail(format!(
                    "road {a}, lane {} into road {b}, lane {}: {error}",
                    from.1, to.1
                ))
            })?;
            let id = compiled.sim_mut().add_lane(lane);
            compiled.sim_mut().connect(lane_in, id);
            compiled.sim_mut().connect(id, lane_out);
            through.push(id);
        }
        if !through.is_empty() {
            compiled.sim_mut().add_junction(&through);
        }
    }
    Ok(next_way)
}

/// A lane through from the end of `from` to the start of `to`: a quintic
/// Bézier, its first two control points on from its start along its way and
/// its last two back from its end, so it has no curvature at either end, as
/// the cubic with its control points a third of the way across would be,
/// raised to a quintic, with the next ones moved onto its ends' lines: gentler
/// than that cubic at its sharpest, and a few percent longer. Its width runs
/// linearly from `from`'s at its end to `to`'s at its start.
fn connector(
    compiled: &Compiled,
    from: LaneId,
    to: LaneId,
    speed_limit: f64,
    road: SimRoadId,
) -> Result<Lane, traffic_sim::LaneError> {
    let (a, b) = (
        compiled.sim_network().lane(from).geometry(),
        compiled.sim_network().lane(to).geometry(),
    );
    let start = a.centerline().last().expect("a lane has its ends");
    let end = b.centerline().next().expect("a lane has its ends");
    let start_dir = a.tangent_at(a.lane_pos(a.length(), 0.0));
    let end_dir = b.tangent_at(b.lane_pos(0.0, 0.0));
    let reach = start.distance(end) / 3.0;
    let control = vec![
        start,
        start + 0.6 * reach * start_dir,
        start + 1.2 * reach * start_dir,
        end - 1.2 * reach * end_dir,
        end - 0.6 * reach * end_dir,
        end,
    ];
    let (mut points, s) = sample_bezier(control, LANE_TOLERANCE);
    // Exactly where the lanes it links end and start.
    let n = points.len();
    (points[0], points[n - 1]) = (start, end);
    let from_widths = *a.half_widths().last().expect("a lane has its ends");
    let to_widths = b.half_widths()[0];
    let length = s[n - 1];
    let half_widths: Vec<[f64; 2]> = s
        .iter()
        .map(|&s| {
            let x = s / length;
            [0, 1].map(|e| from_widths[e] + (to_widths[e] - from_widths[e]) * x)
        })
        .collect();
    Lane::with_half_widths(&points, &half_widths, speed_limit, road)
}
