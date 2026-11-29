//! Barriers: stop lines, give-way lines and signals that vehicles stop at until
//! they commit to crossing (see `docs/DESIGN.md`, Barriers and signals).
//!
//! A vehicle's commitment is a count, of the barriers ahead of its rear axle on
//! its path it has committed to, in path order. Here are the rules for
//! counting them, for passing and release, and the term that holds a vehicle
//! at a line. When a head commits, what it gives way to and the room it needs
//! beyond, are the gap-acceptance model's (`models::gap_acceptance`), which
//! returns a [`Decision`].

use crate::following::Along;
use crate::models::acceleration;
use crate::models::signal::{Light, MovementLight};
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
    let mut count = 0;
    for (j, &lane) in vehicle.path.iter().enumerate().take(k + 1) {
        let lane = network.lane(lane);
        let from = if j == 0 {
            vehicle.lane_pos.s
        } else {
            f64::NEG_INFINITY
        };
        let to = match (j == k, inclusive) {
            (false, _) => f64::INFINITY,
            (true, true) => s,
            // Just short of `s`: the last barrier before it.
            (true, false) => s.next_down(),
        };
        count += between(lane, from, to);
    }
    count
}

/// Whether `vehicle` has committed to the barrier at `s` on `lane`: it is ahead
/// of its rear axle on its path, among the first of its count.
pub(crate) fn committed_to(network: &SimNetwork, vehicle: &Vehicle, lane: LaneId, s: f64) -> bool {
    let ahead = |k: usize| vehicle.path[k] == lane && (k > 0 || s > vehicle.lane_pos.s);
    match (0..vehicle.path.len()).find(|&k| ahead(k)) {
        Some(k) => rank(network, vehicle, k, s, false) < vehicle.committed as usize,
        None => false,
    }
}

/// The barrier `rank`th ahead of `vehicle`'s rear axle on its path, and its
/// lane, if there is one.
pub(crate) fn nth(
    network: &SimNetwork,
    vehicle: &Vehicle,
    rank: usize,
) -> Option<(LaneId, Barrier)> {
    let mut count = 0;
    for (j, &lane) in vehicle.path.iter().enumerate() {
        let from = if j == 0 {
            vehicle.lane_pos.s
        } else {
            f64::NEG_INFINITY
        };
        for &barrier in network.lane(lane).barriers().iter().filter(|b| b.s > from) {
            if count == rank {
                return Some((lane, barrier));
            }
            count += 1;
        }
    }
    None
}

/// Whether a barrier ahead holds `vehicle` back from the point `s` on its `k`th
/// lane: one at or before it that it hasn't committed to.
pub(crate) fn holds_before(network: &SimNetwork, vehicle: &Vehicle, k: usize, s: f64) -> bool {
    rank(network, vehicle, k, s, true) > vehicle.committed as usize
}

/// Whether a light holds `vehicle` short of the point `s` on its `k`th lane: a
/// signal at or before it, that it hasn't committed to, on amber, or on red
/// unless it may turn on red. Under `models::gap_acceptance::decide`, nothing commits to one then, so
/// it will surely stop there. One at a green light, or a give-way line, or a
/// red light it may turn on, it hasn't committed to may yet go.
pub(crate) fn held_by_light(state: &SimState, vehicle: &Vehicle, k: usize, s: f64) -> bool {
    held_by(&state.network, &state.lights, vehicle, k, s)
}

/// [`held_by_light`], from the network and the lights alone.
pub(crate) fn held_by(
    network: &SimNetwork,
    lights: &[MovementLight],
    vehicle: &Vehicle,
    k: usize,
    s: f64,
) -> bool {
    let mut rank = 0;
    for (j, &lane) in vehicle.path.iter().enumerate().take(k + 1) {
        let from = if j == 0 {
            vehicle.lane_pos.s
        } else {
            f64::NEG_INFINITY
        };
        let to = if j == k { s } else { f64::INFINITY };
        for barrier in network.lane(lane).barriers().iter().filter(|b| b.s > from && b.s <= to) {
            let holds = match barrier.kind {
                // Turning on red, it may go after stopping, as at a stop line.
                BarrierKind::Signal { movement, on_red } => {
                    match lights[movement.0 as usize].light {
                        Light::Green => false,
                        Light::Amber => true,
                        Light::Red => on_red.is_none(),
                    }
                }
                BarrierKind::GiveWay | BarrierKind::Stop | BarrierKind::KeepClear { .. } => false,
            };
            if rank >= vehicle.committed as usize && holds {
                return true;
            }
            rank += 1;
        }
    }
    false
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
/// still have come to rest at a line, in meters: finishing a stop leaves it a
/// few centimetres further back (see `models::acceleration::stopping`).
pub(crate) const AT_LINE: f64 = 0.5;

/// The deceleration that amber times are set for a driver to stop at, in m/s²,
/// as ITE's change interval has it.
pub const AMBER_DECEL: f64 = 3.0;

/// What the head on its way to a barrier does about it at a longitudinal update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Decision {
    /// It commits to crossing: from now on, the barrier isn't there for it.
    Commit,
    /// It isn't committed yet, but nothing holds it back: a green light it can
    /// still stop for.
    Pass,
    /// It is held back, stopping a line gap short: this is its term.
    Hold(f64),
}

/// How far `vehicle`'s front axle can go along its course before its body
/// reaches `barrier`'s line, on `lane`, given its front is `along` short of the
/// barrier's `s` along the lanes.
///
/// It is driven to where `along` says its front reaches the barrier, its rear
/// axle trailing (see [`Along::drive`]), and there its nearest corner's
/// distance short of the line, negative if over it, is turned into distance
/// along its course by how fast the corner closes on the line as the front
/// axle goes: one Newton step from `along`. Far off, the drive is rough, and
/// near, it is where the vehicle is, so the gap is all but exact by the time
/// it stops. On a straight lane square to the line, it is `along`.
pub(crate) fn gap_to(
    network: &SimNetwork,
    vehicle: &Vehicle,
    lane: LaneId,
    barrier: &Barrier,
    along: f64,
) -> f64 {
    let line = barrier.line_on(network.lane(lane).geometry());
    let path = Along::Path(0);
    let from = vehicle.front_s;
    let wheelbase = vehicle.spec.wheelbase();
    let ahead = along.max(0.0);
    let (rear, dir) = path.drive(network, vehicle, from, ahead, (vehicle.pos, vehicle.dir));
    let (short, corner) = vehicle
        .spec
        .corners(rear, dir)
        .map(|c| (line.short_of(c), c))
        .into_iter()
        .fold((f64::INFINITY, rear), |a, b| if b.0 < a.0 { b } else { a });
    // Per meter its front axle goes, its rear axle goes along the body and the
    // body turns about it, so the corner moves...
    let tangent = path.tangent(network, vehicle, from + ahead);
    let turn = tangent.dot(dir.perp()) / wheelbase;
    let moves = tangent.dot(dir) * dir + turn * (corner - rear).perp();
    // ...closing on the line this fast, as slow as it closes, taken as no
    // slower than [`SLOWEST_CLOSING`].
    let closing = (-moves.dot(line.normal)).max(SLOWEST_CLOSING);
    ahead + short / closing
}

/// The slowest a vehicle's nearest corner is taken to close on a barrier's
/// line, per meter its front axle goes, so that one going along the line
/// rather than toward it isn't taken as never reaching it, nor as far over it.
const SLOWEST_CLOSING: f64 = 0.2;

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
                match (state.lights[movement.0 as usize].light, on_red) {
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
