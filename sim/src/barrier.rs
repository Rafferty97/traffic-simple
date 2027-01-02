//! Barriers: stop lines, give-way lines and signals that vehicles stop at until
//! they commit to crossing (see `docs/DESIGN.md`, Barriers and signals).
//!
//! A vehicle's commitment is a count, of the barriers ahead of its rear axle on
//! its path it has committed to, in path order. Here are the rules for
//! counting them, for passing and release, and the term that holds a vehicle
//! at a line. When a head commits, what it gives way to and the room it needs
//! beyond, are the gap-acceptance model's (`models::gap_acceptance`).

use crate::models::acceleration;
use crate::models::signal::{Light, Signals};
use crate::motion::extent::Extent;
use crate::network::geometry::SAME_POINT;
use crate::network::{Barrier, BarrierKind, JunctionId, Lane, LaneId, SimNetwork};
use crate::simulation::SimState;
use crate::vehicle::Vehicle;

/// How many of `lane`'s barriers lie after `from` and at or before `to`, along it.
pub(crate) fn between(lane: &Lane, from: f64, to: f64) -> usize {
    let barriers = lane.barriers();
    let lo = barriers.partition_point(|b| b.s <= from);
    let hi = barriers.partition_point(|b| b.s <= to);
    hi.saturating_sub(lo)
}

/// The barriers on `vehicle`'s path ahead of its rear axle, in path order, each
/// with its lane's place on the path and its lane: the `n`th is the barrier
/// it ranks `n`th among those ahead of it.
fn ahead<'a>(
    network: &'a SimNetwork,
    vehicle: &'a Vehicle,
) -> impl Iterator<Item = (usize, LaneId, Barrier)> + 'a {
    vehicle.path.iter().enumerate().flat_map(move |(k, &lane)| {
        let from = if k == 0 {
            vehicle.lane_pos.s
        } else {
            f64::NEG_INFINITY
        };
        let barriers = network.lane(lane).barriers();
        barriers.iter().filter(move |b| b.s > from).map(move |&b| (k, lane, b))
    })
}

/// The barriers [`ahead`] of `vehicle` before `s` on its `k`th lane, or at
/// `s` too if `inclusive`.
fn ahead_of<'a>(
    network: &'a SimNetwork,
    vehicle: &'a Vehicle,
    k: usize,
    s: f64,
    inclusive: bool,
) -> impl Iterator<Item = (usize, LaneId, Barrier)> + 'a {
    ahead(network, vehicle)
        .take_while(move |&(j, _, b)| j < k || j == k && (b.s < s || inclusive && b.s == s))
}

/// How many barriers lie on `vehicle`'s path ahead of its rear axle and before
/// `s` on its `k`th lane, or at `s` too if `inclusive`: so a barrier's rank
/// among those ahead of it, counting from 0.
pub(crate) fn rank(
    network: &SimNetwork,
    vehicle: &Vehicle,
    k: usize,
    s: f64,
    inclusive: bool,
) -> usize {
    ahead_of(network, vehicle, k, s, inclusive).count()
}

/// Whether `vehicle` won't stop at the barrier at `s` on `lane`: it has
/// committed to it, it being ahead of its rear axle on its path among the first
/// of its count, or it isn't ahead of it at all, as one its rear axle has passed
/// but its tail hasn't, or one on a lane its path doesn't take.
pub(crate) fn committed_to(network: &SimNetwork, vehicle: &Vehicle, lane: LaneId, s: f64) -> bool {
    let ahead = |k: usize| vehicle.path[k] == lane && (k > 0 || s > vehicle.lane_pos.s);
    match (0..vehicle.path.len()).find(|&k| ahead(k)) {
        Some(k) => rank(network, vehicle, k, s, false) < vehicle.committed as usize,
        None => true,
    }
}

/// The barrier `rank`th ahead of `vehicle`'s rear axle on its path, and its
/// lane, if there is one.
pub(crate) fn nth(
    network: &SimNetwork,
    vehicle: &Vehicle,
    rank: usize,
) -> Option<(LaneId, Barrier)> {
    ahead(network, vehicle).nth(rank).map(|(_, lane, b)| (lane, b))
}

/// Whether a line across a lane at `at` along it, slanting `slope`, is short
/// of another at `s`, slanting `other`, everywhere within `half` of its
/// centerline: nowhere across the lane past it. Each is its `s` plus its
/// slope times how far left of the centerline (see `Barrier::slope`), so
/// they are furthest apart, one way or the other, at an edge.
pub(crate) fn line_short_of(at: f64, slope: f64, s: f64, other: f64, half: f64) -> bool {
    at + (other - slope).abs() * half <= s
}

/// Whether a barrier's line holds what stops at it short of where a conflict
/// starts, each as [`line_short_of`] has them: nowhere across the lane past it,
/// two within [`SAME_POINT`] of each other being in the same place. A conflict
/// may start right at a line, as where the two meet at the lane's edge, and
/// rounding would otherwise say which is past the other.
pub(crate) fn holds_short(at: f64, slope: f64, s: f64, other: f64, half: f64) -> bool {
    line_short_of(at, slope, s + SAME_POINT, other, half)
}

/// The furthest an edge of `lane` is from its centerline.
pub(crate) fn half_width(network: &SimNetwork, lane: LaneId) -> f64 {
    let widths = network.lane(lane).geometry().half_widths();
    widths.iter().flatten().copied().fold(0.0, f64::max)
}

/// Where the barrier on `vehicle`'s `j`th lane is along its `k`th, before
/// its start if `j` is less, its lanes taken to run straight on one into the
/// next: none if it is on a lane after.
fn along(
    network: &SimNetwork,
    vehicle: &Vehicle,
    j: usize,
    barrier: &Barrier,
    k: usize,
) -> Option<f64> {
    let between = |lanes: &[LaneId]| -> f64 {
        lanes.iter().map(|&l| network.lane(l).geometry().length()).sum()
    };
    (j <= k).then(|| barrier.s - between(&vehicle.path[j..k]))
}

/// Whether the barrier on `vehicle`'s `j`th lane holds it short of a line at
/// `s` on its `k`th lane that slants `slope` across it, as a conflict's start
/// does (see `Conflict::slopes`): the barrier's line is nowhere across the
/// lane past it (see [`holds_short`]). No part of a vehicle is past the
/// line of a barrier it hasn't committed to, so then no part of it is past
/// that line either, however it is posed.
fn short_of(
    network: &SimNetwork,
    vehicle: &Vehicle,
    (j, barrier): (usize, Barrier),
    (k, s, slope): (usize, f64, f64),
) -> bool {
    along(network, vehicle, j, &barrier, k).is_some_and(|at| {
        let half = half_width(network, vehicle.path[k]);
        holds_short(at, barrier.slope, s, slope, half)
    })
}

/// Whether `vehicle` has yet to commit to a barrier before `s` on its `k`th
/// lane, or at it: then it isn't on its way to `s`, however the barrier's line
/// slants, which decides whether its body is clear of what starts there as it
/// waits (see [`holds_before`]).
pub(crate) fn uncommitted_before(
    network: &SimNetwork,
    vehicle: &Vehicle,
    k: usize,
    s: f64,
) -> bool {
    rank(network, vehicle, k, s, true) > usize::from(vehicle.committed)
}

/// The first barrier `vehicle` hasn't committed to, where it will stop: where
/// it is along its `k`th lane (see [`along`]) and how its line slants. None
/// if there is none, or it is on a lane after.
pub(crate) fn next(network: &SimNetwork, vehicle: &Vehicle, k: usize) -> Option<(f64, f64)> {
    let (j, _, barrier) = ahead(network, vehicle).nth(vehicle.committed as usize)?;
    along(network, vehicle, j, &barrier, k).map(|at| (at, barrier.slope))
}

/// Whether a barrier ahead holds `vehicle` back short of a line at `s` on its
/// `k`th lane that slants `slope` across it, as a conflict's start does: the
/// first barrier it hasn't committed to, where it will stop, is nowhere
/// across the lane past the line (see [`short_of`]). One that is, is no
/// fault: the vehicle isn't held short, that is all.
pub(crate) fn holds_before(
    network: &SimNetwork,
    vehicle: &Vehicle,
    k: usize,
    s: f64,
    slope: f64,
) -> bool {
    ahead(network, vehicle)
        .nth(vehicle.committed as usize)
        .is_some_and(|(j, _, barrier)| short_of(network, vehicle, (j, barrier), (k, s, slope)))
}

/// Whether a light holds `vehicle` short of a line at `s` on its `k`th lane
/// that slants `slope` across it: a signal nowhere across the lane past it
/// (see [`short_of`]), that it hasn't committed to, on amber, or on red
/// unless it may turn on red. Under `models::gap_acceptance::decide`, nothing commits to one then, so
/// it will surely stop there. One at a green light, or a give-way line, or a
/// red light it may turn on, it hasn't committed to may yet go.
pub(crate) fn held_by_light(
    state: &SimState,
    vehicle: &Vehicle,
    k: usize,
    s: f64,
    slope: f64,
) -> bool {
    held_by(&state.network, &state.signals, vehicle, k, s, slope)
}

/// [`held_by_light`], from the network and the lights alone.
pub(crate) fn held_by(
    network: &SimNetwork,
    lights: &Signals,
    vehicle: &Vehicle,
    k: usize,
    s: f64,
    slope: f64,
) -> bool {
    // Turning on red, it may go after stopping, as at a stop line.
    let holds = |barrier: Barrier| match barrier.kind {
        BarrierKind::Signal { movement, on_red } => match lights.light(movement).light {
            Light::Green => false,
            Light::Amber => true,
            Light::Red => on_red.is_none(),
        },
        BarrierKind::GiveWay | BarrierKind::Stop | BarrierKind::KeepClear { .. } => false,
    };
    ahead(network, vehicle).skip(vehicle.committed as usize).any(|(j, _, barrier)| {
        holds(barrier) && short_of(network, vehicle, (j, barrier), (k, s, slope))
    })
}

/// The junction a barrier on `path[k]` leads into, if any, and the index on the
/// path of its first lane there: `path[k]` itself, a barrier into a junction
/// being at the start of its first lane there.
pub(crate) fn into_junction(
    network: &SimNetwork,
    path: &[LaneId],
    k: usize,
) -> Option<(JunctionId, usize)> {
    network.lane(path[k]).junction().map(|junction| (junction, k))
}

/// How much further back than its gap to lines a vehicle at rest may be and
/// still have come to rest at a line, in meters: as far back as it may stay
/// at rest rather than move up to the line, too little room to move off, and
/// half a metre more (see `models::acceleration::stopping`). Otherwise one
/// stopped short of its line, behind a leader that has since gone on, would
/// never arrive there: never taking a gap at a stop line, and never growing
/// impatient, which is what breaks a wait on a vehicle stuck behind it.
pub(crate) const AT_LINE: f64 = acceleration::MOVING_OFF_ROOM + 0.5;

/// What a barrier of `kind` is, as the debug view names it.
pub(crate) fn name(kind: BarrierKind) -> &'static str {
    match kind {
        BarrierKind::Signal { .. } => "traffic light",
        BarrierKind::GiveWay => "give way",
        BarrierKind::Stop => "stop",
        BarrierKind::KeepClear { .. } => "keep clear",
    }
}

/// How far `vehicle`, its body at `extent`, is short of `barrier`, `at` along
/// its path from the start of its first lane: how much further its leading
/// front corner can go before it reaches the barrier's line, slanted across
/// the lane as the barrier's slope has it.
pub(crate) fn gap_to(extent: &Extent, barrier: &Barrier, at: f64) -> f64 {
    at - extent.front(barrier.slope)
}

/// Whether `vehicle`, `id`, committed to `barrier` on `lane`, `gap` ahead of
/// its front, is released from it, to decide afresh: at a red light, it can
/// still stop before the line without braking harder than
/// [`acceleration::SAFE_BRAKING`], having been slowed short of it by traffic
/// ahead or a junction, as a driver who could stop does, unless it may turn on
/// red, when it is released as at a stop line; at a give-way or stop
/// line, or a keep-clear zone, it has come to rest short of the line, so the
/// gap it took, or the room it saw beyond the zone, is stale. On amber,
/// a committed vehicle goes on, one caught in the dilemma zone, or a turner
/// waiting past its line for a gap, which comes as the oncoming traffic stops,
/// unless it has come to rest short of the line, held there by traffic ahead,
/// when it is released as at a stop line: a driver standing at the line
/// doesn't move off into an amber light.
pub(crate) fn released(state: &SimState, vehicle: &Vehicle, barrier: Barrier, gap: f64) -> bool {
    let speed = vehicle.speed;
    gap > 0.0
        && match barrier.kind {
            // Turning on red, once it has come to rest, as at a stop line: a
            // vehicle that has committed to turn moves off slowly enough to
            // stop, so isn't released otherwise.
            BarrierKind::Signal { movement, on_red } => {
                match (state.light(movement).light, on_red) {
                    (Light::Red, None) => speed * speed / (2.0 * acceleration::SAFE_BRAKING) <= gap,
                    (Light::Red, Some(_)) | (Light::Amber, _) => speed == 0.0,
                    (Light::Green, _) => false,
                }
            }
            BarrierKind::GiveWay | BarrierKind::Stop | BarrierKind::KeepClear { .. } => {
                speed == 0.0
            }
        }
}
