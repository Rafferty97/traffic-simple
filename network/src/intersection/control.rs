//! How an intersection is controlled: the barriers on its lanes through, from
//! its connections' priorities, signs and unprotected turns.

use traffic_sim::{
    Barrier, BarrierKind, Conflicts, JunctionId, LaneId, Line, Movement as SimMovement,
    Phase as SimPhase, SignalId, SignalPlan, VehicleSpec,
};

use super::{Hook, Resolved, Sign, Timing, no_connection, per_connection};
use crate::compile::{Compiled, Warning};

/// The deceleration that amber times are set for a driver to stop at, in m/s²,
/// as ITE's change interval has it.
pub(super) const AMBER_DECEL: f64 = 3.0;

/// Gives intersection `x`'s lanes through, `through`, by connection, none for
/// one left out, their barriers:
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
#[expect(
    clippy::too_many_arguments,
    reason = "each is a separate input; a struct bundling them would serve this function alone"
)]
pub(crate) fn add(
    compiled: &mut Compiled,
    resolved: &Resolved,
    x: usize,
    junction: Option<JunctionId>,
    through: &[Option<LaneId>],
    seconds: &[Option<Second>],
    stop_lines: &[Option<Line>],
    warnings: &mut Vec<Warning>,
) -> Option<SignalId> {
    // Where its lanes through conflict, as the simulation will work it out.
    let mut table = Conflicts::default();
    table.update(compiled.sim_network(), junction.as_slice());
    let intersection = compiled.network().intersections()[x].clone();
    let n = through.len();
    let levels = per_connection(
        n,
        0,
        intersection.priorities.iter().map(|p| (&p.connections[..], p.level)),
        x,
        warnings,
    );
    let mut signs = per_connection(
        n,
        None,
        intersection.signs.iter().map(|s| (&s.connections[..], Some(s.sign))),
        x,
        warnings,
    );
    // A signal's connections have no signs.
    for c in intersection.movements.iter().flat_map(|m| &m.connections) {
        if signs.get_mut(c.0 as usize).is_some_and(|sign| sign.take().is_some()) {
            let problem = format!("connection {} has both a sign and a signal", c.0);
            warnings.push(Warning::intersection(x, problem));
        }
    }
    // Each sign's barrier, with the lanes it gives way to and takes turns
    // with, worked out before any is added.
    let sim = compiled.sim_network();
    let conflicts = |a: usize, b: usize| match (through[a], through[b]) {
        (Some(la), Some(lb)) => a != b && table.between(sim, la, lb).is_some(),
        _ => false,
    };
    let mut lines = Vec::new();
    for (c, sign) in signs.iter().enumerate() {
        let Some(sign) = sign else {
            continue;
        };
        let priority: Vec<LaneId> = (0..n)
            .filter(|&o| levels[o] > levels[c] && conflicts(c, o))
            .filter_map(|o| through[o])
            .collect();
        let equal: Vec<LaneId> = (0..n)
            .filter(|&o| levels[o] == levels[c] && signs[o].is_some() && conflicts(c, o))
            .filter_map(|o| through[o])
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
        let (Some(lane), Some(line)) = (through[c], stop_lines[c]) else {
            continue;
        };
        let line = Barrier::on_line(line, kind);
        sim.add_barrier(lane, Barrier { yields, ties, ..line });
    }
    for unprotected in &intersection.unprotected {
        for &c in unprotected.turns.iter().chain(&unprotected.oncoming) {
            if c.0 as usize >= n {
                warnings.push(no_connection(x, n, c));
            }
        }
        let lane = |c: &super::ConnectionId| through.get(c.0 as usize).copied().flatten();
        let oncoming: Vec<LaneId> = unprotected.oncoming.iter().filter_map(lane).collect();
        for turn in &unprotected.turns {
            let Some(lane) = lane(turn) else {
                continue;
            };
            let sim = compiled.sim_mut();
            // Its first conflict with them, and which of them it is with.
            let (waits, first) = oncoming
                .iter()
                .filter_map(|&other| Some((table.between(sim, lane, other)?.mine.start, other)))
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
                warnings.push(Warning::intersection(x, problem));
                continue;
            };
            // On the start of that conflict, the oncoming lane's near edge,
            // slanting across the turn as it does, so the junction sees the
            // turner held back up to where the conflict begins.
            let slope = table.between(sim, lane, first).expect("it conflicts").slopes[0][0];
            let yields = Some(sim.add_yields(&oncoming));
            let wait = Barrier { yields, slope, ..Barrier::new(waits, BarrierKind::GiveWay) };
            sim.add_barrier(lane, wait);
        }
    }
    add_signals(
        compiled, resolved, x, &table, through, seconds, stop_lines, warnings,
    )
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
/// conflict green together, or they don't conflict after all. A hook turn's
/// own movement should never be green with the one it waits for, and that
/// one's lanes should conflict with its second leg.
/// Amber and clearance times worked out from the intersection are ITE's (see
/// [`Timing`]). A connection is in the first movement to name it, and what
/// names a movement it hasn't is ignored; with no phases, it has no signals.
///
/// A connection turning on red has a stop line on red, giving way to every
/// connection it conflicts with.
#[expect(
    clippy::too_many_arguments,
    reason = "each is a separate input; a struct bundling them would serve this function alone"
)]
fn add_signals(
    compiled: &mut Compiled,
    resolved: &Resolved,
    x: usize,
    table: &Conflicts,
    through: &[Option<LaneId>],
    seconds: &[Option<Second>],
    stop_lines: &[Option<Line>],
    warnings: &mut Vec<Warning>,
) -> Option<SignalId> {
    let net = compiled.network().clone();
    let intersection = &net.intersections()[x];
    let mut warn = |problem: String| warnings.push(Warning::intersection(x, problem));
    let n = through.len();
    // Each connection's movement.
    let mut of: Vec<Option<usize>> = vec![None; n];
    for (m, movement) in intersection.movements.iter().enumerate() {
        for &c in &movement.connections {
            match of.get_mut(c.0 as usize) {
                Some(slot @ None) => *slot = Some(m),
                Some(Some(other)) => {
                    warn(format!(
                        "connection {} is in movements {other} and {m}",
                        c.0
                    ));
                }
                None => warn(format!("it has {n} connections, not {}", c.0 + 1)),
            }
        }
    }
    for (c, _) in seconds.iter().enumerate().filter(|(c, s)| s.is_some() && of[*c].is_none()) {
        warn(format!("connection {c} is a hook turn but has no signal"));
    }
    let mut red = vec![false; n];
    for &c in &intersection.turn_on_red {
        match of.get(c.0 as usize) {
            Some(Some(_)) => red[c.0 as usize] = true,
            Some(None) => warn(format!("connection {} turns on red but has no signal", c.0)),
            None => warn(format!("it has {n} connections, not {}", c.0 + 1)),
        }
    }
    if intersection.movements.is_empty() {
        return None;
    }
    if intersection.phases.is_empty() {
        warn("it has signal movements but no phases".into());
        return None;
    }
    // The connections each unprotected turn gives way to.
    let unprotected: Vec<(u32, u32)> = (intersection.unprotected.iter())
        .flat_map(|u| u.turns.iter().flat_map(|t| u.oncoming.iter().map(|o| (t.0, o.0))))
        .collect();
    let sim = compiled.sim_network();
    let count = intersection.movements.len();
    // The second legs, but for those waiting for a movement it hasn't.
    let mut seconds = seconds.to_vec();
    for (c, slot) in seconds.iter_mut().enumerate() {
        let waits_for = slot.map(|second| second.hook.wait_for.0 as usize);
        if let Some(waits_for) = waits_for.filter(|&m| m >= count) {
            warn(format!(
                "connection {c}'s hook turn waits for movement {waits_for}, but it has {count}"
            ));
            *slot = None;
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
        members(m).filter_map(|c| Some((c, through[c]?))).chain(waiting).collect()
    };
    let lanes: Vec<Vec<(usize, LaneId)>> = (0..count).map(lanes_of).collect();
    let crosses = |(a, la): (usize, LaneId), (b, lb): (usize, LaneId)| {
        let given_way = |a: usize, b: usize| unprotected.contains(&(a as u32, b as u32));
        table.between(sim, la, lb).is_some() && !given_way(a, b) && !given_way(b, a)
    };
    let mut conflicts: Vec<u64> = (0..count)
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
                warn(format!(
                    "phase {p}: it has {count} movements, not {}",
                    m.0 + 1
                ));
                continue;
            }
            green |= 1 << m.0;
        }
        // Two green together don't wait for each other to clear, or neither
        // would ever be green.
        for i in (0..count).filter(|i| green & (1 << i) != 0) {
            for j in (i + 1..count).filter(|j| green & (1 << j) != 0) {
                if conflicts[i] & (1 << j) != 0 {
                    warn(format!("phase {p}: movements {i} and {j} conflict"));
                    conflicts[i] &= !(1 << j);
                    conflicts[j] &= !(1 << i);
                }
            }
        }
        phases.push(SimPhase { green, duration: phase.duration });
    }
    let connections = &resolved.connections[x];
    let car = VehicleSpec::PASSENGER_CAR.length;
    let movements = (intersection.movements.iter().enumerate())
        .map(|(m, movement)| {
            // Its approaches' fastest limit.
            let speed = members(m)
                .filter_map(|c| connections[c])
                .map(|((road, _), _)| net.roads()[road.index()].speed_limit)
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
        let waits_for = second.hook.wait_for.0 as usize;
        if of[c].is_some_and(|own| own == waits_for || together(own, waits_for)) {
            warn(format!(
                "connection {c}'s hook turn is green with movement {waits_for}, which it waits for"
            ));
        }
        let meets = members(waits_for)
            .filter_map(|o| through[o])
            .any(|lane| table.between(sim, second.lane, lane).is_some());
        if !meets {
            warn(format!(
                "connection {c}'s hook turn waits for movement {waits_for}, none of whose \
                 connections its second leg meets"
            ));
        }
    }
    // Each signal's turners to wait for, and lanes to give way to on red.
    let mut signals = Vec::new();
    for c in 0..n {
        let (Some(m), Some(lane), Some(line)) = (of[c], through[c], stop_lines[c]) else {
            continue;
        };
        let on_red = red[c].then(|| {
            let others = (0..n).filter(|&o| o != c).filter_map(|o| through[o]);
            others
                .filter(|&other| table.between(sim, lane, other).is_some())
                .collect::<Vec<_>>()
        });
        signals.push((lane, line, m, on_red));
    }
    let sim = compiled.sim_mut();
    let first = sim.add_signal(SignalPlan { movements, phases });
    for (lane, line, m, on_red) in signals {
        let movement = first.movement(m);
        let on_red = on_red.map(|lanes| sim.add_yields(&lanes));
        let kind = BarrierKind::Signal { movement, on_red };
        sim.add_barrier(lane, Barrier::on_line(line, kind));
    }
    // Each hook turn's signal on its bay's line, for the movement it waits for.
    for second in seconds.iter().flatten() {
        let movement = first.movement(second.hook.wait_for.0 as usize);
        let kind = BarrierKind::Signal { movement, on_red: None };
        let barrier = Barrier { slope: second.slope, ..Barrier::new(second.waits, kind) };
        sim.add_barrier(second.lane, barrier);
    }
    Some(first)
}
