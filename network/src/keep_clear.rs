//! Keep-clear zones: stretches of a road kept clear for its traffic going
//! one way or both, as a box is painted across a side road's mouth.

use glam::DVec2;
use traffic_sim::{Barrier, BarrierKind, LaneId};

use crate::compile::{Compiled, Warning};
use crate::path::Polyline;
use crate::render::{Marking, MarkingStyle};
use crate::{Network, RoadId};

/// A stretch of a road, by distance along its reference line, its traffic
/// going `direction` to keep clear: each vehicle crosses into it only once
/// there is room beyond its far end.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct KeepClear {
    /// The road.
    pub road: RoadId,
    /// Where it starts, along the road's reference line, in meters.
    pub from: f64,
    /// Where it ends, along the road's reference line, in meters.
    pub to: f64,
    /// Whose traffic keeps it clear.
    pub direction: Direction,
}

/// The ways along a road a keep-clear zone is for: its forward lanes', its
/// reverse lanes', or both.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "lowercase"))]
pub enum Direction {
    /// The road's forward lanes'.
    Forward,
    /// Its reverse lanes'.
    Reverse,
    /// Both ways'.
    Both,
}

impl Direction {
    /// Whether a lane running in `reverse` or not goes this way.
    fn includes(self, reverse: bool) -> bool {
        match self {
            Direction::Forward => !reverse,
            Direction::Reverse => reverse,
            Direction::Both => true,
        }
    }
}

/// How far apart a zone's hatches are, along the road, in meters.
const HATCH_SPACING: f64 = 2.0;

/// Where road `r`'s lanes need vertices for its keep-clear zones: at each
/// zone's ends, so each is square across the road.
pub(crate) fn vertices(net: &Network, r: usize) -> impl Iterator<Item = f64> + '_ {
    zones(net, r).flat_map(|zone| [zone.from, zone.to])
}

/// Road `r`'s keep-clear zones, but for those that aren't along it.
fn zones(net: &Network, r: usize) -> impl Iterator<Item = &KeepClear> {
    let zones = net.keep_clear_zones().iter();
    zones.filter(move |zone| zone.road.index() == r && is_along(net, zone))
}

/// Whether `zone` is along its road, one of the network's.
fn is_along(net: &Network, zone: &KeepClear) -> bool {
    let length = net.roads()[zone.road.index()].path.length();
    0.0 <= zone.from && zone.from < zone.to && zone.to <= length
}

/// Gives each keep-clear zone's lanes, each going its way, a barrier at the
/// zone's start, its length along the lane the zone's: a zone that isn't along
/// its road is left out.
pub(crate) fn add(compiled: &mut Compiled, warnings: &mut Vec<Warning>) {
    let net = compiled.network().clone();
    for zone in net.keep_clear_zones() {
        if !is_along(&net, zone) {
            let problem = format!(
                "its keep-clear zone from {} m to {} m isn't along its {} m",
                zone.from,
                zone.to,
                net.roads()[zone.road.index()].path.length()
            );
            warnings.push(Warning::Road { road: zone.road, problem });
            continue;
        }
        let road = &net.roads()[zone.road.index()];
        for (i, (_, reverse)) in road.lanes().enumerate() {
            if !zone.direction.includes(reverse) {
                continue;
            }
            // Where it starts and ends, as the lane runs.
            let (start, end) = match reverse {
                false => (zone.from, zone.to),
                true => (zone.to, zone.from),
            };
            let at = |s: f64| {
                let placed = compiled.place(zone.road, i, s, 0.0).expect("it's along the road");
                (placed.lane, placed.s)
            };
            let ((first, a), (last, b)) = (at(start), at(end));
            // Along the lane's pieces from the one to the other.
            let lanes = compiled.lanes(zone.road, i);
            let length_of = |lane: LaneId| compiled.sim_network().lane(lane).geometry().length();
            let k = lanes.iter().position(|&l| l == first).expect("one of its pieces");
            let j = lanes.iter().position(|&l| l == last).expect("one of its pieces");
            let length = match k == j {
                true => b - a,
                false => {
                    length_of(first) - a
                        + lanes[k + 1..j].iter().map(|&l| length_of(l)).sum::<f64>()
                        + b
                }
            };
            let barrier = Barrier::new(a, BarrierKind::KeepClear { length });
            compiled.sim_mut().add_barrier(first, barrier);
        }
    }
}

/// What to draw for road `r`'s keep-clear zones, its reference line sampled
/// as `line` with vertices at their ends: a yellow box across its lanes
/// going each zone's way, hatched at 45°.
pub(crate) fn markings(net: &Network, r: usize, line: &Polyline) -> Vec<Marking> {
    let road = &net.roads()[r];
    let mut out = Vec::new();
    for zone in zones(net, r) {
        let lanes: Vec<_> = road.lanes().filter(|&(_, rev)| zone.direction.includes(rev)).collect();
        if lanes.is_empty() {
            continue;
        }
        // Its edges, by offset from the reference line, at `s`.
        let edges = |s: f64| {
            lanes
                .iter()
                .map(|&(lane, rev)| lane.edges(s, rev))
                .fold([f64::MAX, f64::MIN], |[right, left], [r, l]| {
                    [right.min(r), left.max(l)]
                })
        };
        // The point offset `t` from the reference line at `s`, between its
        // vertices.
        let at = |s: f64, t: f64| {
            let i = line.s.partition_point(|&x| x <= s).clamp(1, line.s.len() - 1);
            let u = ((s - line.s[i - 1]) / (line.s[i] - line.s[i - 1])).clamp(0.0, 1.0);
            let point = line.points[i - 1].lerp(line.points[i], u);
            let miter = line.miters[i - 1].lerp(line.miters[i], u);
            point + t * miter
        };
        let inside = line.s.iter().copied().filter(|&s| s > zone.from && s < zone.to);
        let stations: Vec<f64> = std::iter::once(zone.from)
            .chain(inside)
            .chain(std::iter::once(zone.to))
            .collect();
        let mut outline: Vec<DVec2> = stations.iter().map(|&s| at(s, edges(s)[1])).collect();
        outline.extend(stations.iter().rev().map(|&s| at(s, edges(s)[0])));
        outline.push(outline[0]);
        out.push(Marking {
            points: outline,
            style: MarkingStyle::KeepClear,
            heading: None,
        });
        // Each hatch from its right edge forward to its left, as far along as
        // the zone is wide, clipped to the zone.
        let [right, left] = edges(zone.from);
        let width = left - right;
        let mut s0 = zone.from - width;
        while s0 < zone.to {
            let (a, b) = (s0.max(zone.from), (s0 + width).min(zone.to));
            if b > a {
                let t = |s: f64| {
                    let [right, left] = edges(s);
                    right + (s - s0) / width * (left - right)
                };
                out.push(Marking {
                    points: vec![at(a, t(a)), at(b, t(b))],
                    style: MarkingStyle::KeepClear,
                    heading: None,
                });
            }
            s0 += HATCH_SPACING;
        }
    }
    out
}
