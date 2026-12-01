//! How an intersection is controlled: the barriers on its lanes through, from
//! its connections' priorities, signs and unprotected turns.

use traffic_sim::{
    AMBER_DECEL, Barrier, BarrierKind, LaneId, Line, Movement as SimMovement,
    MovementId as SimMovementId, Phase as SimPhase, SignalPlan, VehicleSpec,
};

use super::{Hook, Sign, Timing, connections, no_connection, per_connection};
use crate::compile::{CompileError, Compiled};

/// Gives intersection `x`'s lanes through, `through`, by connection, their
/// barriers:
///
/// - Each connection with a sign gets a line at its start, giving way to
///   every connection of a higher level whose lane through conflicts with
///   its own, and taking turns with those of the same level with a sign.
/// - Each unprotected turn gets a give-way line at its first conflict with
///   the connections it gives way to, giving way to them.
/// - Each connection of a movement gets a signal at its start, for its
///   movement in the intersection's signal plan (see [`add_signals`]).
///
/// - Each hook turn's second leg gets a signal on its bay's line, for the
///   movement it waits for.
///
/// Returns the intersection's first signal movement in the simulation, if it
/// has signals.
pub(crate) fn add(
    compiled: &mut Compiled,
    x: usize,
    through: &[LaneId],
    seconds: &[Option<Second>],
    stop_lines: &[Line],
) -> Result<Option<SimMovementId>, CompileError> {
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
        lines.push((c, kind, priority, equal));
    }
    let sim = compiled.sim_mut();
    for (c, kind, priority, equal) in lines {
        let yields = (!priority.is_empty()).then(|| sim.add_yields(&priority));
        let ties = (!equal.is_empty()).then(|| sim.add_yields(&equal));
        let line = Barrier::on_line(stop_lines[c], kind);
        sim.add_barrier(through[c], Barrier { yields, ties, ..line });
    }
    // Where each unprotected turn waits, along its lane through.
    let mut waits_at: Vec<Option<f64>> = vec![None; n];
    for unprotected in &intersection.unprotected {
        let lane = |c: super::ConnectionId| {
            through.get(c.0 as usize).copied().ok_or_else(|| no_connection(x, n, c))
        };
        let oncoming =
            unprotected.oncoming.iter().map(|&c| lane(c)).collect::<Result<Vec<_>, _>>()?;
        for &turn in &unprotected.turns {
            let lane = lane(turn)?;
            let sim = compiled.sim_mut();
            // Its first conflict with them, and which of them it is with.
            let (waits, first) = oncoming
                .iter()
                .filter_map(|&other| Some((sim.conflict_between(lane, other)?.mine.start, other)))
                .fold((f64::INFINITY, None), |(at, first), (s, other)| {
                    match s < at {
                        true => (s, Some(other)),
                        false => (at, first),
                    }
                });
            let Some(first) = first else {
                let problem = format!(
                    "unprotected turn {} conflicts with none of the connections it gives way to",
                    turn.0
                );
                return Err(CompileError::Intersection {
                    intersection: crate::IntersectionId(x as u32),
                    problem,
                });
            };
            // On the start of that conflict, the oncoming lane's near edge,
            // slanting across the turn as it does, so the junction sees the
            // turner held back up to where the conflict begins.
            let slope = sim.conflict_between(lane, first).expect("it conflicts").slopes[0][0];
            let yields = Some(sim.add_yields(&oncoming));
            let wait = Barrier { yields, slope, ..Barrier::new(waits, BarrierKind::GiveWay) };
            sim.add_barrier(lane, wait);
            let at = &mut waits_at[turn.0 as usize];
            *at = Some(at.map_or(waits, |w: f64| w.min(waits)));
        }
    }
    add_signals(compiled, x, through, seconds, stop_lines, &signs, &waits_at)
}

/// A hook turn's second leg: its lane, where its bay's line crosses its
/// centreline and how it slants across it there, and how the turn is made.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Second {
    pub lane: LaneId,
    pub waits: f64,
    pub slope: f64,
    pub hook: Hook,
}

/// Intersection `x`'s signal plan, if it has movements: each movement's
/// connections, `through`, given a signal at their starts, and each hook
/// turn's second leg, of `seconds`, one on its bay's line for the movement it
/// waits for. A movement's lanes are its connections' lanes through, and the
/// second legs of the hook turns waiting for it, which turn on its green, not
/// their own movement's. Two movements conflict if any of their lanes do, but
/// for those an unprotected turn gives way to; a phase may not make two that
/// conflict green together. A hook turn's own movement may never be green with
/// the one it waits for, and that one's lanes must conflict with its second
/// leg.
/// Amber and clearance times worked out from the intersection are ITE's (see
/// [`Timing`]). Fails if a connection is in two movements or has a sign,
/// `signs`, too, a phase names a movement it hasn't, or a connection turning
/// on red isn't in one.
///
/// Each signal gives way, as drivers give way to vehicles in an
/// intersection, to the unprotected turns, waiting at `waits`, and the hook
/// turns, waiting in their bays, on movements never green with its own whose
/// way on from their waiting lines crosses its lane through: so once a turner's light is red, the traffic now green waits
/// at its line until the turner has taken its gap. And a connection turning
/// on red has a stop line on red, giving way to every connection it
/// conflicts with.
fn add_signals(
    compiled: &mut Compiled,
    x: usize,
    through: &[LaneId],
    seconds: &[Option<Second>],
    stop_lines: &[Line],
    signs: &[Option<Sign>],
    waits: &[Option<f64>],
) -> Result<Option<SimMovementId>, CompileError> {
    let net = compiled.network().clone();
    let intersection = &net.intersections()[x];
    let fail = |problem: String| CompileError::Intersection {
        intersection: crate::IntersectionId(x as u32),
        problem,
    };
    if intersection.movements.is_empty() {
        if let Some(c) = seconds.iter().position(Option::is_some) {
            return Err(fail(format!(
                "connection {c} is a hook turn but has no signal"
            )));
        }
        return match intersection.turn_on_red.first() {
            Some(c) => Err(fail(format!(
                "connection {} turns on red but has no signal",
                c.0
            ))),
            None => Ok(None),
        };
    }
    let n = through.len();
    // Each connection's movement.
    let mut of: Vec<Option<usize>> = vec![None; n];
    for (m, movement) in intersection.movements.iter().enumerate() {
        for &c in &movement.connections {
            let slot = of.get_mut(c.0 as usize).ok_or_else(|| no_connection(x, n, c))?;
            if let Some(other) = slot.replace(m) {
                return Err(fail(format!(
                    "connection {} is in movements {other} and {m}",
                    c.0
                )));
            }
            if signs[c.0 as usize].is_some() {
                return Err(fail(format!(
                    "connection {} has both a sign and a signal",
                    c.0
                )));
            }
        }
    }
    if intersection.phases.is_empty() {
        return Err(fail("it has signal movements but no phases".into()));
    }
    // The connections each unprotected turn gives way to.
    let unprotected: Vec<(u32, u32)> = (intersection.unprotected.iter())
        .flat_map(|u| u.turns.iter().flat_map(|t| u.oncoming.iter().map(|o| (t.0, o.0))))
        .collect();
    let sim = compiled.sim_network();
    let count = intersection.movements.len();
    for (c, second) in seconds.iter().enumerate() {
        let Some(second) = second else {
            continue;
        };
        if of[c].is_none() {
            return Err(fail(format!(
                "connection {c} is a hook turn but has no signal"
            )));
        }
        let waits_for = second.hook.wait_for.0 as usize;
        if waits_for >= count {
            return Err(fail(format!(
                "connection {c}'s hook turn waits for movement {waits_for}, but it has {count}"
            )));
        }
    }
    let of_ref = &of;
    let members = |m: usize| (0..n).filter(move |&c| of_ref[c] == Some(m));
    // Each movement's lanes, with the connection each is of: its connections'
    // lanes through, and the second legs of the hook turns waiting for it.
    let lanes_of = |m: usize| -> Vec<(usize, LaneId)> {
        let waiting = (seconds.iter().enumerate()).filter_map(|(c, s)| {
            s.filter(|s| s.hook.wait_for.0 as usize == m).map(|s| (c, s.lane))
        });
        members(m).map(|c| (c, through[c])).chain(waiting).collect()
    };
    let lanes: Vec<Vec<(usize, LaneId)>> = (0..count).map(lanes_of).collect();
    let crosses = |(a, la): (usize, LaneId), (b, lb): (usize, LaneId)| {
        let given_way = |a: usize, b: usize| unprotected.contains(&(a as u32, b as u32));
        sim.conflict_between(la, lb).is_some() && !given_way(a, b) && !given_way(b, a)
    };
    let conflicts: Vec<u64> = (0..count)
        .map(|i| {
            (0..count)
                .filter(|&j| {
                    j != i && lanes[i].iter().any(|&a| lanes[j].iter().any(|&b| crosses(a, b)))
                })
                .fold(0, |mask, j| mask | (1 << j))
        })
        .collect();
    let mut phases = Vec::new();
    for (p, phase) in intersection.phases.iter().enumerate() {
        let mut green = 0u64;
        for &m in &phase.green {
            if m.0 as usize >= count {
                return Err(fail(format!(
                    "phase {p}: it has {count} movements, not {}",
                    m.0 + 1
                )));
            }
            green |= 1 << m.0;
        }
        for (i, &conflicts) in conflicts.iter().enumerate() {
            if green & (1 << i) != 0 && conflicts & green != 0 {
                let j = (conflicts & green).trailing_zeros();
                return Err(fail(format!("phase {p}: movements {i} and {j} conflict")));
            }
        }
        phases.push(SimPhase { green, duration: phase.duration });
    }
    let connections = connections(&net, x)?;
    let car = VehicleSpec::PASSENGER_CAR.length;
    let movements = (intersection.movements.iter().enumerate())
        .map(|(m, movement)| {
            // Its approaches' fastest limit.
            let speed = members(m)
                .map(|c| net.roads()[connections[c].0.0.index()].speed_limit)
                .fold(0.0, f64::max);
            let longest = (lanes[m].iter())
                .map(|&(_, lane)| sim.lane(lane).geometry().length())
                .fold(0.0, f64::max);
            let seconds = |timing: Timing, auto: f64| match timing {
                Timing::Seconds(seconds) => seconds,
                Timing::Auto(_) => auto,
            };
            SimMovement {
                conflicts: conflicts[m],
                amber: seconds(movement.amber, 1.0 + speed / (2.0 * AMBER_DECEL)),
                clearance: seconds(movement.clearance, (longest + car) / speed.max(1.0)),
            }
        })
        .collect();
    let sim = compiled.sim_mut();
    // Whether two movements are ever green together.
    let masks: Vec<u64> = phases.iter().map(|p: &SimPhase| p.green).collect();
    let together = |i: usize, j: usize| {
        let both = (1u64 << i) | (1u64 << j);
        masks.iter().any(|&m| m & both == both)
    };
    // Each hook turn's own movement never green with the one it waits for,
    // whose lanes cross or merge with its second leg.
    for (c, second) in seconds.iter().enumerate() {
        let Some(second) = second else {
            continue;
        };
        let (own, waits_for) = (
            of[c].expect("checked above"),
            second.hook.wait_for.0 as usize,
        );
        if own == waits_for || together(own, waits_for) {
            return Err(fail(format!(
                "connection {c}'s hook turn is green with movement {waits_for}, which it waits for"
            )));
        }
        let meets =
            members(waits_for).any(|o| sim.conflict_between(second.lane, through[o]).is_some());
        if !meets {
            return Err(fail(format!(
                "connection {c}'s hook turn waits for movement {waits_for}, none of whose \
                 connections its second leg meets"
            )));
        }
    }
    let red = per_connection(n, false, [(&intersection.turn_on_red[..], true)], x)?;
    // Each signal's turners to wait for, and lanes to give way to on red.
    let mut signals = Vec::new();
    for c in 0..n {
        let Some(m) = of[c] else {
            if red[c] {
                return Err(fail(format!(
                    "connection {c} turns on red but has no signal"
                )));
            }
            continue;
        };
        // Turners waiting inside: unprotected turns at their waiting lines,
        // and hook turns in their bays, each on its own way on.
        let waiting = (0..n).flat_map(|t| {
            let unprotected = waits[t].map(|wait| (through[t], wait));
            let hook = seconds[t].map(|s| (s.lane, s.waits));
            unprotected.into_iter().chain(hook).map(move |(lane, wait)| (t, lane, wait))
        });
        let inside: Vec<LaneId> = waiting
            .filter(|&(t, lane, wait)| {
                let Some(tm) = of[t] else {
                    return false;
                };
                let conflict = sim.conflict_between(through[c], lane);
                tm != m && !together(m, tm) && conflict.is_some_and(|k| k.theirs.end > wait)
            })
            .map(|(_, lane, _)| lane)
            .collect();
        let on_red: Vec<LaneId> = match red[c] {
            true => (0..n)
                .filter(|&o| o != c && sim.conflict_between(through[c], through[o]).is_some())
                .map(|o| through[o])
                .collect(),
            false => Vec::new(),
        };
        signals.push((c, m, inside, red[c].then_some(on_red)));
    }
    let sim = compiled.sim_mut();
    let first = sim.add_signal(SignalPlan { movements, phases });
    for (c, m, inside, on_red) in signals {
        let movement = SimMovementId(first.0 + m as u32);
        let on_red = on_red.map(|lanes| sim.add_yields(&lanes));
        let yields = (!inside.is_empty()).then(|| sim.add_yields(&inside));
        let kind = BarrierKind::Signal { movement, on_red };
        sim.add_barrier(
            through[c],
            Barrier { yields, ..Barrier::on_line(stop_lines[c], kind) },
        );
    }
    // Each hook turn's signal on its bay's line, for the movement it waits for.
    for second in seconds.iter().flatten() {
        let movement = SimMovementId(first.0 + second.hook.wait_for.0);
        let kind = BarrierKind::Signal { movement, on_red: None };
        let barrier = Barrier { slope: second.slope, ..Barrier::new(second.waits, kind) };
        sim.add_barrier(second.lane, barrier);
    }
    Ok(Some(first))
}
