//! How an intersection is controlled: the barriers on its lanes through, from
//! its connections' priorities, signs and unprotected turns.

use traffic_sim::{Barrier, BarrierKind, LaneId};

use super::{Sign, no_connection, per_connection};
use crate::compile::{CompileError, Compiled};

/// Gives intersection `x`'s lanes through, `through`, by connection, their
/// barriers:
///
/// - Each connection with a sign gets a line at its start, giving way to
///   every connection of a higher level whose lane through conflicts with
///   its own, and taking turns with those of the same level with a sign.
/// - Each unprotected turn gets a give-way line at its first conflict with
///   the connections it gives way to, giving way to them.
pub(crate) fn add(
    compiled: &mut Compiled,
    x: usize,
    through: &[LaneId],
) -> Result<(), CompileError> {
    let intersection = compiled.network().intersections()[x].clone();
    let n = through.len();
    let levels = per_connection(
        n,
        0,
        intersection.priorities.iter().map(|p| (&p.connections[..], p.level)),
        x,
    )?;
    let signs = per_connection(
        n,
        None,
        intersection.signs.iter().map(|s| (&s.connections[..], Some(s.sign))),
        x,
    )?;
    // Each sign's barrier, with the lanes it gives way to and takes turns
    // with, worked out before any is added.
    let sim = compiled.sim_network();
    let conflicts =
        |a: usize, b: usize| a != b && sim.conflict_between(through[a], through[b]).is_some();
    let mut lines = Vec::new();
    for (c, sign) in signs.iter().enumerate() {
        let Some(sign) = sign else {
            continue;
        };
        let priority: Vec<LaneId> = (0..n)
            .filter(|&o| levels[o] > levels[c] && conflicts(c, o))
            .map(|o| through[o])
            .collect();
        let equal: Vec<LaneId> = (0..n)
            .filter(|&o| levels[o] == levels[c] && signs[o].is_some() && conflicts(c, o))
            .map(|o| through[o])
            .collect();
        let kind = match sign {
            Sign::GiveWay => BarrierKind::GiveWay,
            Sign::Stop => BarrierKind::Stop,
        };
        lines.push((through[c], kind, priority, equal));
    }
    let sim = compiled.sim_mut();
    for (lane, kind, priority, equal) in lines {
        let yields = (!priority.is_empty()).then(|| sim.add_yields(&priority));
        let ties = (!equal.is_empty()).then(|| sim.add_yields(&equal));
        sim.add_barrier(lane, Barrier { yields, ties, ..Barrier::new(0.0, kind) });
    }
    for unprotected in &intersection.unprotected {
        let lane = |c: super::ConnectionId| {
            through.get(c.0 as usize).copied().ok_or_else(|| no_connection(x, n, c))
        };
        let oncoming =
            unprotected.oncoming.iter().map(|&c| lane(c)).collect::<Result<Vec<_>, _>>()?;
        for &turn in &unprotected.turns {
            let lane = lane(turn)?;
            let sim = compiled.sim_mut();
            let waits = oncoming
                .iter()
                .filter_map(|&other| sim.conflict_between(lane, other))
                .map(|conflict| conflict.mine.start)
                .fold(f64::INFINITY, f64::min);
            if !waits.is_finite() {
                let problem = format!(
                    "unprotected turn {} conflicts with none of the connections it gives way to",
                    turn.0
                );
                return Err(CompileError::Intersection { intersection: x, problem });
            }
            let yields = Some(sim.add_yields(&oncoming));
            sim.add_barrier(
                lane,
                Barrier { yields, ..Barrier::new(waits, BarrierKind::GiveWay) },
            );
        }
    }
    Ok(())
}
