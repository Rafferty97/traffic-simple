//! Turn arrows on an intersection's lanes coming in, given or inferred from
//! their connections.

use traffic_sim::Side;

use super::{Arrows, Meeting, Ways, connections, meetings};
use crate::{Arrow, CompileError, Network};

/// How far a connection may turn either way and still go straight on, in
/// radians: 30°, as SUMO classes a link's direction.
const STRAIGHT_ON: f64 = std::f64::consts::PI / 6.0;

/// How far back from where its lane comes in an arrow's tail is painted, in
/// meters, every arrow's the same, so their bases line up across a road.
pub const ARROW_TAIL: f64 = 13.0;

/// The shortest road painted with arrows, in meters: room for their tails.
const SHORTEST: f64 = 15.0;

/// Intersection `x`'s turn arrows, given or inferred, a later word on a road's
/// over an earlier (see [`Intersection::arrows`](super::Intersection::arrows)).
pub(crate) fn arrows(net: &Network, x: usize) -> Result<Vec<Arrow>, CompileError> {
    let intersection = &net.intersections()[x];
    if intersection.arrows.is_empty() {
        return Ok(Vec::new());
    }
    let meetings = meetings(net, x)?;
    let connections = connections(net, x)?;
    let fail = |problem: String| CompileError::Intersection { intersection: x, problem };
    // Each road's arrows, by meeting, lane by lane from its kerb lane.
    let mut chosen: Vec<Option<Vec<Option<Ways>>>> = vec![None; meetings.len()];
    for given in &intersection.arrows {
        match given {
            Arrows::Given { road, lanes } => {
                let Some(m) = meetings.iter().position(|m| m.road == *road) else {
                    return Err(fail(format!(
                        "road {} isn't one of its roads",
                        road.index()
                    )));
                };
                let count = meetings[m].lanes_in.len();
                if lanes.len() > count {
                    let problem = format!(
                        "road {} has {count} lanes coming in, not {}, for arrows",
                        road.index(),
                        lanes.len()
                    );
                    return Err(fail(problem));
                }
                let mut lanes = lanes.clone();
                lanes.resize(count, None);
                chosen[m] = Some(lanes);
            }
            Arrows::Inferred { road, all } => {
                for m in 0..meetings.len() {
                    if road.is_none_or(|road| road == meetings[m].road) {
                        chosen[m] = Some(infer(net, &meetings, &connections, m, *all));
                    }
                }
            }
        }
    }
    let road_ends = crate::ends::road_ends(net)?;
    let mut out = Vec::new();
    for (meeting, lanes) in meetings.iter().zip(chosen) {
        let Some(lanes) = lanes else {
            continue;
        };
        let road = &net.roads()[meeting.road.index()];
        let length = road.path.length();
        let end = road_ends[meeting.road.index()][usize::from(meeting.at_end)].as_ref();
        let set_back = end.expect("it meets the intersection there").set_back;
        // Each lane's tail back from where its centre crosses its stop line,
        // along the reference line, so a skewed line's arrows lie along it.
        let stop = crate::ends::end_line(road, meeting.at_end, set_back);
        let line_s = if meeting.at_end {
            length - set_back
        } else {
            set_back
        };
        let before = if meeting.at_end {
            line_s
        } else {
            length - line_s
        };
        if before < SHORTEST {
            continue;
        }
        let described: Vec<_> = road.lanes().collect();
        for (&lane, ways) in meeting.lanes_in.iter().zip(lanes) {
            let Some(Ways { left, straight, right, u_turn }) = ways else {
                continue;
            };
            let crosses = line_s + stop.along(described[lane].0.at(line_s).offset);
            let s = match meeting.at_end {
                true => crosses - ARROW_TAIL,
                false => crosses + ARROW_TAIL,
            };
            let Some((point, dir)) = road.path.pose(s.clamp(0.0, length)) else {
                continue;
            };
            let inward = if meeting.at_end { dir } else { -dir };
            let pos = point + described[lane].0.at(s).offset * dir.perp();
            out.push(Arrow {
                pos,
                heading: inward.to_angle(),
                left,
                straight,
                right,
                u_turn,
            });
        }
    }
    Ok(out)
}

/// The arrows for `meetings[m]`'s lanes coming in, from its kerb lane, from
/// the ways their connections turn: on each if `all`, otherwise only where
/// its ways differ from the default, straight on, left too for the left-most
/// lane and right for the right-most, but for ways no road goes from it.
fn infer(
    net: &Network,
    meetings: &[Meeting],
    connections: &[super::Connection],
    m: usize,
    all: bool,
) -> Vec<Option<Ways>> {
    let inward = |meeting: &Meeting| {
        let road = &net.roads()[meeting.road.index()];
        let s = if meeting.at_end {
            road.path.length()
        } else {
            0.0
        };
        let dir = road.path.pose(s).expect("its ends are along it").1;
        if meeting.at_end { dir } else { -dir }
    };
    // The way from `meetings[m]` onto `to`'s road, as its lanes out run: back
    // into its own, a U-turn.
    let way = |to: &Meeting| {
        if to.road == meetings[m].road {
            return Ways { u_turn: true, ..Ways::default() };
        }
        let turn = inward(&meetings[m]).angle_to(-inward(to));
        match turn {
            t if t.abs() <= STRAIGHT_ON => Ways { straight: true, ..Ways::default() },
            t if t > 0.0 => Ways { left: true, ..Ways::default() },
            _ => Ways { right: true, ..Ways::default() },
        }
    };
    let or = |a: Ways, b: Ways| Ways {
        left: a.left || b.left,
        straight: a.straight || b.straight,
        right: a.right || b.right,
        u_turn: a.u_turn || b.u_turn,
    };
    // The ways any road goes from it, its own but for U-turns.
    let available = (meetings.iter().enumerate())
        .filter(|&(o, _)| o != m)
        .map(|(_, other)| way(other))
        .fold(Ways::default(), or);
    let meeting = &meetings[m];
    let last = meeting.lanes_in.len() - 1;
    (meeting.lanes_in.iter().enumerate())
        .map(|(k, &lane)| {
            let ways = (connections.iter())
                .filter(|((road, from), _)| *road == meeting.road && *from == lane)
                .map(|(_, (to, _))| way(meetings.iter().find(|o| o.road == *to).expect("its road")))
                .fold(Ways::default(), or);
            // From the kerb: driving on the left, the kerb lane is the
            // left-most; on the right, the right-most.
            let (leftmost, rightmost) = match net.drives_on {
                Side::Left => (k == 0, k == last),
                Side::Right => (k == last, k == 0),
            };
            let default = Ways {
                left: leftmost && available.left,
                straight: available.straight,
                right: rightmost && available.right,
                u_turn: false,
            };
            (all || ways != default).then_some(ways)
        })
        .collect()
}
