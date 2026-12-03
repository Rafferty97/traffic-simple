//! Lanes that open out of another lane of their road at its start, as a turn
//! bay does, or ease in over one at its end, as a dropped lane does, more
//! sharply than a vehicle could follow. They are drawn as their road describes
//! them, tapers and all, but simulated held at full width across the taper: a
//! bay appears at its road's start, beside the lane it opens out of, and
//! vehicles change into it; a dropped lane runs on to its road's end, a dead
//! end that vehicles change out of. SUMO's lanes appear and end so, with no
//! geometry; a taper gentle enough to follow is a fork or a merge, as
//! OpenDRIVE's lanes widening from nothing are.

use traffic_sim::{CHANGE_RADIUS, End, SAME_POINT};

use crate::Network;
use crate::lane::{RoadLane, Station};

/// A lane simulated without its taper: road `road`'s lane `lane`, at its
/// start, as it runs, if it opens out of another lane, or at its end if it
/// eases in over one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Abrupt {
    pub road: usize,
    pub lane: usize,
    pub end: End,
}

/// `net` with each lane whose taper is too sharp to follow held at full width
/// across it, as the simulation sees it, and which lanes those are.
///
/// A lane tapers at one of its ends where it overlaps another lane of its road
/// running the same way, and eases away from there: the taper is its first
/// ease from that end, between two stations. It is too sharp where its
/// centreline, easing by smoothstep, would bend more tightly than the
/// tightest lane change, `6·Δoffset / Δs²` at most, so a vehicle couldn't
/// follow it as it changes lanes; or where it is so sharp its outline would
/// fold. Only one easing out of or into a lane that doesn't taper sharply
/// there itself, so two lanes zipping together aren't both cut off.
pub(crate) fn abrupt(net: &Network) -> (Network, Vec<Abrupt>) {
    let mut flat = net.clone();
    let mut found = Vec::new();
    for (r, road) in net.roads().iter().enumerate() {
        let length = road.path.length();
        let lanes: Vec<(&RoadLane, bool)> = road.lanes().collect();
        for end in [End::Start, End::End] {
            // Whether this end of a lane running `reverse` is at the start of
            // the road's reference line, and where along it that is.
            let low = |reverse: bool| (end == End::Start) != reverse;
            let at = |reverse: bool| if low(reverse) { 0.0 } else { length };
            let tapers: Vec<Option<f64>> =
                lanes.iter().map(|&(lane, reverse)| sharp(lane, low(reverse))).collect();
            for (i, &(lane, reverse)) in lanes.iter().enumerate() {
                let Some(edge) = tapers[i] else {
                    continue;
                };
                let s = at(reverse);
                let out_of = lanes.iter().enumerate().any(|(j, &(other, other_reverse))| {
                    j != i
                        && other_reverse == reverse
                        && tapers[j].is_none()
                        && overlap(lane.at(s), other.at(s)) > SAME_POINT
                });
                if out_of {
                    *flat.roads_mut()[r].lane_mut(i) = held(lane, edge, low(reverse));
                    found.push(Abrupt { road: r, lane: i, end });
                }
            }
        }
    }
    (flat, found)
}

/// Where `lane`'s first ease from one end of its road's reference line, its
/// start if `low`, eases out to, if it is too sharp to follow.
fn sharp(lane: &RoadLane, low: bool) -> Option<f64> {
    let stations: Vec<Station> = match low {
        true => lane.profile.clone(),
        false => lane.profile.iter().rev().copied().collect(),
    };
    let k = (1..stations.len())
        .find(|&k| (stations[k].offset - stations[k - 1].offset).abs() > SAME_POINT)?;
    let (a, b) = (stations[k - 1], stations[k]);
    let (offset, along) = ((b.offset - a.offset).abs(), (b.s - a.s).abs());
    let too_sharp = along < SAME_POINT || 6.0 * offset / (along * along) > 1.0 / CHANGE_RADIUS;
    too_sharp.then_some(b.s)
}

/// How far two lanes' profiles overlap across their road.
fn overlap(a: Station, b: Station) -> f64 {
    let span = |st: Station| {
        (
            st.offset - st.right.max(st.left),
            st.offset + st.right.max(st.left),
        )
    };
    let (a, b) = (span(a), span(b));
    a.1.min(b.1) - a.0.max(b.0)
}

/// `lane` held across a taper on one side of `edge`, along its road's
/// reference line, below it if `low`, at its profile where the taper eases out
/// to.
fn held(lane: &RoadLane, edge: f64, low: bool) -> RoadLane {
    let kept: Vec<Station> = match low {
        true => lane.profile.iter().filter(|st| st.s >= edge - SAME_POINT).copied().collect(),
        false => lane.profile.iter().filter(|st| st.s <= edge + SAME_POINT).copied().collect(),
    };
    RoadLane { profile: kept, ..lane.clone() }
}
