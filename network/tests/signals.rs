//! How traffic behaves at signals, busy, drivers varied: nobody crosses on
//! red, traffic going straight on doesn't stop for turners on its green, a
//! turner at its line turns on its next green, every way is taken, and turners
//! go on red where they may.

use std::collections::HashMap;

use traffic_network::compile;
use traffic_sim::{
    BarrierKind, DebugEvent, Field, Group, LaneId, Light, MovementId, Route, Simulation, VehicleId,
    VehicleSpec,
};

mod common;
use common::junctions;
use common::traffic::{self, Flowing, Turn, Uniform, steps};

/// Each lane through's turn and movement.
fn ways(c: &traffic_network::Compiled) -> HashMap<LaneId, (Turn, MovementId)> {
    let net = c.sim_network();
    (traffic::lanes_through(c).into_iter())
        .map(|(lane, turn)| match net.lane(lane).barriers()[0].kind {
            BarrierKind::Signal { movement, .. } => (lane, (turn, movement)),
            kind => panic!("{lane:?} starts with a {kind:?}"),
        })
        .collect()
}

/// A car tried every `every` seconds at the entries in turn, at random at
/// forks, its driver varied: its id, if there was room.
fn feed(sim: &mut Simulation, uniform: &mut Uniform, step: u64, every: f64) -> Option<VehicleId> {
    if !step.is_multiple_of(steps(every)) {
        return None;
    }
    let entries = traffic::entries(sim);
    let lane = entries[(step / steps(every)) as usize * 7 % entries.len()];
    let driver = uniform.driver(step);
    traffic::try_car(sim, lane, driver, Route::random(step))
}

#[test]
fn at_signals_nobody_crosses_a_line_on_red_and_traffic_keeps_flowing() {
    let c = compile(&junctions::signalised_crossroads(2)).unwrap();
    let mut sim = c.simulate();
    let mut uniform = Uniform::new(7);
    let mut flowing = Flowing::default();
    let mut was_past = HashMap::new();
    let (mut on_red, mut crossed) = (Vec::new(), 0);
    // Ten minutes: long enough to lock up, if anything does.
    for step in 0..steps(600.0) {
        if feed(&mut sim, &mut uniform, step, 0.5).is_some() {
            flowing.entered();
        }
        sim.step();
        flowing.check(&sim, step, 5, "signals");
        // Each vehicle's front against the signal line at the start of the
        // lane after the one it follows.
        let network = sim.network();
        for (id, v) in sim.vehicles() {
            let Some(&next) = v.path().get(1) else {
                continue;
            };
            let Some(barrier) = network.lane(next).barriers().first() else {
                continue;
            };
            let BarrierKind::Signal { movement, .. } = barrier.kind else {
                continue;
            };
            let length = network.lane(v.lane()).geometry().length();
            let front = v.lane_pos().s - v.spec().rear_axle + v.spec().length;
            let past = front >= length + barrier.s;
            let before = was_past.insert((id, next), past);
            if before == Some(false) && past {
                crossed += 1;
                if sim.light(movement).light == Light::Red {
                    on_red.push((id, sim.time(), v.speed()));
                }
            }
        }
    }
    assert!(
        on_red.is_empty(),
        "{} crossed on red: {on_red:?}",
        on_red.len()
    );
    assert!(crossed > 200, "only {crossed} crossed a line");
}

/// Each vehicle's junction terms from the last longitudinal update: the
/// vehicle, the one it keeps out of the way of, and the term.
#[derive(Default)]
struct JunctionTerms(Vec<(VehicleId, VehicleId, f64)>);

impl JunctionTerms {
    fn collect(&mut self, events: &[DebugEvent]) {
        for event in events {
            match event {
                DebugEvent::Reset(Group::Accels) => self.0.clear(),
                DebugEvent::Term(t) if t.name == "junction" => {
                    let other = t.fields.get("vehicle").and_then(Field::vehicle).unwrap();
                    self.0.push((t.vehicle, other, t.accel))
                }
                _ => {}
            }
        }
    }
}

#[test]
fn at_signals_straight_traffic_never_stops_or_brakes_hard_for_right_turners_on_its_green() {
    let c = compile(&junctions::signalised_crossroads(2)).unwrap();
    let way = ways(&c);
    let mut sim = c.simulate();
    let mut uniform = Uniform::new(1);
    let (mut terms, mut events) = (JunctionTerms::default(), Vec::new());
    let way_of = |sim: &Simulation, id: VehicleId| {
        sim.get(id).and_then(|v| v.path().iter().find_map(|l| way.get(l).copied()))
    };
    let mut hard = Vec::new();
    for step in 0..steps(300.0) {
        feed(&mut sim, &mut uniform, step, 0.5);
        events.clear();
        sim.step_debug(&mut events);
        terms.collect(&events);
        if step % 3 != 0 {
            continue;
        }
        for &(id, other, accel) in &terms.0 {
            let (Some((Turn::Straight, mine)), Some((Turn::Right, theirs))) =
                (way_of(&sim, id), way_of(&sim, other))
            else {
                continue;
            };
            let green = |m| sim.light(m).light == Light::Green;
            // Held up by it at all, it may slow a little as a turner clears
            // ahead, but never stop or brake hard for one.
            let Some(v) = sim.get(id) else { continue };
            let binding = v.accel() == accel;
            let held = v.speed() < 0.1;
            let hard_braking = accel < -VehicleSpec::passenger_car().comfy_decel;
            if binding && green(mine) && green(theirs) && (held || hard_braking) {
                hard.push((id, other, sim.time(), accel));
            }
        }
    }
    assert!(
        hard.is_empty(),
        "{} hard: {:?}",
        hard.len(),
        &hard[..hard.len().min(5)]
    );
}

/// A right turner at the head of its lane turns on the first green after it
/// reaches its line: through a gap, or as the green ends and the oncoming
/// traffic stops. It never waits out a second green.
#[test]
fn at_signals_a_right_turner_at_its_line_turns_on_its_next_green() {
    let c = compile(&junctions::signalised_crossroads(2)).unwrap();
    let right: HashMap<LaneId, MovementId> = (ways(&c).into_iter())
        .filter(|(_, (turn, _))| *turn == Turn::Right)
        .map(|(lane, (_, movement))| (lane, movement))
        .collect();
    let mut sim = c.simulate();
    let mut uniform = Uniform::new(1);
    // Each right turner at the head of its lane, with its movement, and how
    // many greens of it it has seen since it reached its line, counting one it
    // reached it on.
    let mut waiting: HashMap<VehicleId, (MovementId, u32)> = HashMap::new();
    let mut movements: Vec<MovementId> = right.values().copied().collect();
    movements.sort_by_key(|m| m.0);
    movements.dedup();
    let mut lights: Vec<Light> = movements.iter().map(|&m| sim.light(m).light).collect();
    let mut turned = 0;
    // Busy, with plenty coming the other way.
    for step in 0..steps(600.0) {
        feed(&mut sim, &mut uniform, step, 0.75);
        sim.step();
        for (i, &movement) in movements.iter().enumerate() {
            let light = sim.light(movement).light;
            if light == Light::Green && lights[i] != Light::Green {
                for (m, greens) in waiting.values_mut() {
                    *greens += (*m == movement) as u32;
                }
            }
            lights[i] = light;
        }
        let network = sim.network();
        for (id, v) in sim.vehicles() {
            let path = v.path();
            match path.get(1) {
                // On its way in, its front within a few meters of the line, and
                // nobody turning right from its lane ahead of it.
                Some(next) if right.contains_key(next) => {
                    let length = network.lane(v.lane()).geometry().length();
                    let front = v.lane_pos().s - v.spec().rear_axle + v.spec().length;
                    let from = network.lane(*next).predecessors()[0];
                    let turning = |l: LaneId| {
                        right.contains_key(&l) && network.lane(l).predecessors()[0] == from
                    };
                    let head = sim.vehicles().all(|(_, u)| !turning(u.lane()));
                    if length - front < 3.0 && head {
                        let movement = right[next];
                        let green = sim.light(movement).light == Light::Green;
                        waiting.entry(id).or_insert((movement, green as u32));
                    }
                }
                // Turning: its rear axle on the lane through, a car's length past
                // its waiting line.
                _ if right.contains_key(&path[0]) => {
                    let line = network.lane(path[0]).barriers().last().map_or(0.0, |b| b.s);
                    if v.lane_pos().s > line + v.spec().length
                        && let Some((_, greens)) = waiting.remove(&id)
                    {
                        turned += 1;
                        assert!(
                            greens <= 1,
                            "{id:?} waited out {greens} greens at {:.0} s",
                            sim.time()
                        );
                    }
                }
                _ => {}
            }
        }
        for (id, (_, greens)) in &waiting {
            assert!(
                *greens <= 1,
                "{id:?} has waited out {greens} greens at {:.0} s",
                sim.time()
            );
        }
    }
    assert!(turned > 20, "only {turned} right turners turned");
}

#[test]
fn at_signals_every_way_is_taken_right_turns_included() {
    let c = compile(&junctions::signalised_crossroads(1)).unwrap();
    let lanes: Vec<LaneId> = traffic::lanes_through(&c).into_iter().map(|(l, _)| l).collect();
    let mut sim = c.simulate();
    let mut uniform = Uniform::new(1);
    let mut flowing = Flowing::default();
    let mut used = vec![false; lanes.len()];
    // A car every 3 s at the entries in turn, within what the crossroads takes
    // even with turners waiting in each single lane for gaps.
    for step in 0..steps(300.0) {
        if feed(&mut sim, &mut uniform, step, 3.0).is_some() {
            flowing.entered();
        }
        sim.step();
        for (k, &lane) in lanes.iter().enumerate() {
            used[k] |= !sim.occupants(lane).is_empty();
        }
        flowing.check(&sim, step, 5, "signals, one lane");
    }
    let unused: Vec<_> = lanes.iter().zip(&used).filter(|(_, u)| !**u).collect();
    assert!(unused.is_empty(), "never used: {unused:?}");
}

/// Busy, traffic keeps flowing, and near-side turners do turn on red, through
/// gaps in the traffic on its green.
#[test]
fn a_busy_crossroads_turning_on_red_keeps_flowing_and_turners_go_on_red() {
    let c = compile(&junctions::signalised_crossroads_turn_on_red(2)).unwrap();
    let near: Vec<(LaneId, MovementId)> = (ways(&c).into_iter())
        .filter(|(_, (turn, _))| *turn == Turn::Left)
        .map(|(lane, (_, movement))| (lane, movement))
        .collect();
    let mut sim = c.simulate();
    let mut uniform = Uniform::new(1);
    let mut flowing = Flowing::default();
    let mut seen: Vec<VehicleId> = Vec::new();
    let mut on_red = 0;
    for step in 0..steps(300.0) {
        if feed(&mut sim, &mut uniform, step, 0.75).is_some() {
            flowing.entered();
        }
        sim.step();
        for &(lane, movement) in &near {
            for o in sim.occupants(lane) {
                if !seen.contains(&o.id) && !o.is_ghost() {
                    seen.push(o.id);
                    on_red += (sim.light(movement).light == Light::Red) as usize;
                }
            }
        }
        flowing.check(&sim, step, 5, "turning on red");
    }
    assert!(on_red > 5, "only {on_red} of {} turned on red", seen.len());
}
