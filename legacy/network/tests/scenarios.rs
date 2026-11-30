//! Every example network compiles to a valid simulation network.

use traffic_network_legacy::{compile, scenarios};
use traffic_sim::Driver;

mod common;

#[test]
fn a_crossroads_with_two_lanes_each_way_compiles() {
    let compiled = compile(&scenarios::crossroads(2, 14.0)).unwrap();
    // Four arms of four lanes, and per arm two straight on, and a right and a
    // left into each lane of the road turned into.
    assert_eq!(compiled.road_lanes.iter().flatten().count(), 16);
    assert_eq!(compiled.connectors[0].len(), 24);
    assert_eq!(compiled.render.intersections.len(), 1);
    let junction = compiled.sim.junctions().next().unwrap().1;
    assert_eq!(junction.lanes().len(), 24);
}

#[test]
fn crossroads_of_one_and_three_lanes_each_way_compile() {
    for (lanes, connectors) in [(1, 12), (3, 36)] {
        let compiled = compile(&scenarios::crossroads(lanes, 14.0)).unwrap();
        // Per arm, one straight on from each lane, and a right and a left into
        // each lane of the road turned into.
        assert_eq!(compiled.connectors[0].len(), connectors);
    }
}

#[test]
fn lane_lines_stop_at_the_stop_line_coming_in_and_run_to_the_junction_going_out() {
    use traffic_network_legacy::MarkingStyle;
    // Every arm's stop line set 2 m further back than the scenario has it.
    let mut net = scenarios::crossroads(2, 14.0);
    let x = &mut net.intersections[0];
    let arms: Vec<_> = (0..4).map(|r| x.arm(traffic_network_legacy::RoadId(r))).collect();
    x.arms = arms
        .into_iter()
        .map(|a| traffic_network_legacy::Arm { stop_line: a.stop_line + 2.0, ..a })
        .collect();
    let back = net.intersections[0].arm(traffic_network_legacy::RoadId(0)).stop_line;
    let compiled = compile(&net).unwrap();
    let half = 2.0 * 3.5 + 6.0;
    // How far each line between lanes gets toward the junction's centre, along
    // its arm, with which way its lanes beside it go there.
    let mut ends: Vec<(MarkingStyle, f64)> = Vec::new();
    for m in &compiled.render.markings {
        if !matches!(m.style, MarkingStyle::Dashed | MarkingStyle::Centre) {
            continue;
        }
        let near = |p: &glam::DVec2| p.x.abs().max(p.y.abs());
        let reach = m.points.iter().map(near).fold(f64::INFINITY, f64::min);
        ends.push((m.style, reach));
    }
    let at = |style, reach: f64| {
        ends.iter().filter(|&&(s, r)| s == style && (r - reach).abs() < 1e-3).count()
    };
    // Every arm's centre line and the line between its lanes coming in stop at
    // its stop line; the line between its lanes going out runs on.
    assert_eq!(at(MarkingStyle::Centre, half + back), 4, "{ends:?}");
    assert_eq!(at(MarkingStyle::Dashed, half + back), 4, "{ends:?}");
    assert_eq!(at(MarkingStyle::Dashed, half), 4, "{ends:?}");
}

/// Driving on the left, a crossroads' lanes by the centre line go straight on
/// or right, and its outer lanes straight on or left; with one lane each way,
/// it goes all three. Each arrow lies on its lane, a little way back from the
/// junction, pointing into it.
#[test]
fn crossroads_lanes_have_arrows_for_the_ways_they_turn() {
    for (lanes, expected) in [
        (1, vec![(true, true, true)]),
        (2, vec![(false, true, true), (true, true, false)]),
    ] {
        let compiled = compile(&scenarios::crossroads(lanes, 14.0)).unwrap();
        let arrows = &compiled.render.arrows;
        assert_eq!(arrows.len(), 4 * lanes);
        for (k, arrow) in arrows.iter().enumerate() {
            assert_eq!(
                (arrow.left, arrow.straight, arrow.right),
                expected[k % lanes]
            );
            // Along its arm toward the centre, beside the centre line.
            let p = arrow.pos;
            let inward = match p.x.abs() > p.y.abs() {
                true => glam::DVec2::new(-p.x.signum(), 0.0),
                false => glam::DVec2::new(0.0, -p.y.signum()),
            };
            assert!(glam::DVec2::from_angle(arrow.heading).dot(inward) > 0.999);
            let off_centre = arrow.pos.perp_dot(inward).abs();
            assert!((off_centre - 3.5 * ((k % lanes) as f64 + 0.5)).abs() < 1e-6);
        }
    }
}

/// Each lane coming into a crossroads has a stop line across its whole width,
/// at the edge of the junction, square to the lane.
#[test]
fn crossroads_lanes_have_stop_lines_where_they_come_in() {
    use traffic_network_legacy::MarkingStyle;
    for lanes in 1..=3 {
        let net = scenarios::crossroads(lanes, 14.0);
        let compiled = compile(&net).unwrap();
        // Where the arms' lanes coming in end: their stop lines, set back as
        // the crossroads fitted them, the same on every arm.
        let back = net.intersections[0].arm(traffic_network_legacy::RoadId(0)).stop_line;
        let half = lanes as f64 * 3.5 + 6.0 + back;
        let stops: Vec<_> = compiled
            .render
            .markings
            .iter()
            .filter(|m| m.style == MarkingStyle::Stop)
            .collect();
        assert_eq!(stops.len(), 4 * lanes);
        for stop in stops {
            let [a, b] = stop.points[..] else {
                panic!("a stop line is one segment")
            };
            assert!((a.distance(b) - 3.5).abs() < 1e-6);
            // Set back half its width from where its lane ends, across its arm.
            let mid = 0.5 * (a + b);
            assert!((mid.x.abs().max(mid.y.abs()) - (half + 0.15)).abs() < 1e-6);
            let along = match mid.x.abs() > mid.y.abs() {
                true => glam::DVec2::X,
                false => glam::DVec2::Y,
            };
            assert!((a - b).dot(along).abs() < 1e-6);
        }
    }
}

#[test]
fn the_freeway_merges_at_the_lane_drop_and_forks_at_the_off_ramp() {
    let compiled = compile(&scenarios::ramps(100.0 / 3.6, 80.0 / 3.6)).unwrap();
    let sim = &compiled.sim;
    // Roads: approach, parallel, drop, middle, after, on-ramp, off-ramp.
    let lanes = &compiled.road_lanes;
    let (on_ramp, accel, drop_accel, drop_left) =
        (lanes[5][0], lanes[1][0], lanes[2][0], lanes[2][1]);
    assert_eq!(sim.lane(on_ramp).successors(), [accel]);
    // Alongside, a driver can change into the left lane, but not back from the
    // freeway into the acceleration lane; on the drop, it merges.
    let right = sim.lane(accel).adj_right().unwrap();
    assert_eq!(right.lane, lanes[1][1]);
    assert!(right.can_change);
    assert!(!sim.lane(lanes[1][1]).adj_left().unwrap().can_change);
    assert!(sim.lane(drop_accel).adj_right().is_none());
    assert_eq!(
        sim.lane(drop_accel).successors(),
        sim.lane(drop_left).successors()
    );
    // The drop is a taper, not a junction.
    assert_eq!(sim.lane(drop_accel).junction(), None);
    assert_eq!(sim.lane(drop_left).junction(), None);
    // The middle's left lane forks, left up the off-ramp and right along the freeway.
    assert_eq!(
        sim.lane(lanes[3][0]).successors(),
        [lanes[6][0], lanes[4][0]]
    );
}

#[test]
fn a_ring_compiles_into_lanes_that_lead_into_themselves() {
    let compiled = compile(&scenarios::ring(1000.0, 3, 14.0)).unwrap();
    for (id, lane) in compiled.sim.lanes() {
        assert_eq!(lane.successors(), [id]);
    }
    assert!(compiled.sim.lane(compiled.road_lanes[0][1]).adj_left().is_some());
}

#[test]
fn crossroads_flooded_with_traffic_have_no_collisions() {
    for lanes in 1..=3 {
        common::flood(&scenarios::crossroads(lanes, 50.0 / 3.6), 100.0);
    }
}

#[test]
fn an_all_way_stop_holds_every_connector_at_its_line_giving_way_by_arrival() {
    use traffic_sim::BarrierKind;
    for lanes in 1..=2 {
        let compiled = compile(&scenarios::all_way_stop_crossroads(lanes, 14.0)).unwrap();
        let sim = &compiled.sim;
        for &connector in &compiled.connectors[0] {
            let lane = sim.lane(connector);
            let barriers = lane.barriers();
            assert_eq!(barriers.len(), 1, "{connector:?} has {barriers:?}");
            assert_eq!(barriers[0].kind, BarrierKind::Stop);
            assert_eq!(barriers[0].s, 0.0);
            // Nothing of higher priority: it only takes turns, with every
            // connector it crosses.
            assert!(
                barriers[0].yields.is_none(),
                "{connector:?} gives way to a set"
            );
            let ties = sim.ties(&barriers[0]);
            let crossed = compiled.connectors[0]
                .iter()
                .filter(|&&o| sim.conflict_between(connector, o).is_some())
                .count();
            assert!(
                crossed > 0 && ties.len() >= crossed,
                "{connector:?} takes turns with {ties:?}"
            );
            // Not split: nobody waits inside.
            assert!(sim.lane(lane.successors()[0]).junction().is_none());
        }
    }
}

#[test]
fn all_way_stops_flooded_with_traffic_have_no_collisions() {
    for lanes in 1..=2 {
        common::flood(
            &scenarios::all_way_stop_crossroads(lanes, 50.0 / 3.6),
            150.0,
        );
    }
}

/// Busy all-way stops keep going: every vehicle comes to rest at its line,
/// so they take their turns, and vehicles leave every minute.
#[test]
fn all_way_stops_keep_traffic_flowing() {
    use traffic_sim::{Driver, LaneId, Placement, Route, VehicleSpec};
    for lanes in 1..=2 {
        let compiled = compile(&scenarios::all_way_stop_crossroads(lanes, 50.0 / 3.6)).unwrap();
        let mut sim = common::sim(compiled.sim);
        let entries: Vec<LaneId> = sim
            .network()
            .lanes()
            .filter(|(_, lane)| lane.predecessors().is_empty())
            .map(|(id, _)| id)
            .collect();
        let (mut spawned, mut left_before) = (0, 0);
        for step in 1..=common::steps(600.0) {
            if step % common::steps(2.0 / 3.0) == 0 {
                let lane = entries[(step / common::steps(2.0 / 3.0) * 7) as usize % entries.len()];
                let speed = sim.network().lane(lane).speed_limit();
                let at = Placement { lane, s: 5.0, speed, route: Route::random(step) };
                if sim
                    .try_insert(
                        VehicleSpec::passenger_car(),
                        Driver { seed: step, ..Driver::default() },
                        at,
                    )
                    .is_ok()
                {
                    spawned += 1;
                }
            }
            sim.step();
            if step % common::steps(60.0) == 0 && step > common::steps(60.0) {
                let left = spawned - sim.vehicles().count();
                assert!(
                    left > left_before + 5,
                    "{lanes} lanes: standstill in the minute to {:.0} s",
                    sim.time()
                );
                left_before = left;
            }
        }
    }
}

#[test]
fn signalised_crossroads_flooded_with_traffic_have_no_collisions() {
    for lanes in 1..=2 {
        common::flood(&scenarios::signalised_crossroads(lanes, 50.0 / 3.6), 150.0);
    }
}

#[test]
fn an_oblique_crossroads_flooded_with_traffic_has_no_collisions() {
    for angle in [60.0, 120.0] {
        let angle = f64::to_radians(angle);
        common::flood(&scenarios::oblique_crossroads(2, 50.0 / 3.6, angle), 150.0);
        common::flood(
            &scenarios::signalised_oblique_crossroads(2, 50.0 / 3.6, angle),
            150.0,
        );
    }
}

#[test]
fn a_signalised_crossroads_holds_each_connector_at_its_movements_light() {
    use traffic_network_legacy::Turn;
    use traffic_sim::BarrierKind;
    let compiled = compile(&scenarios::signalised_crossroads(2, 14.0)).unwrap();
    let sim = &compiled.sim;
    let (plan, first) = sim.signals().next().expect("a signal plan");
    // Every movement of every arm: straight on, left and right, from four arms.
    assert_eq!(plan.movements.len(), 12);
    for (&connector, &turn) in compiled.connectors[0].iter().zip(&compiled.turns[0]) {
        let barriers = sim.lane(connector).barriers();
        let next = sim.lane(connector).successors()[0];
        assert!(
            sim.lane(next).junction().is_none(),
            "{connector:?} is split"
        );
        // Right turns, across oncoming traffic green with them, also wait for
        // a gap inside the junction: along their connector, giving way only to
        // the oncoming traffic, never another right turn.
        match turn {
            Turn::Right => {
                assert_eq!(barriers.len(), 2, "{connector:?} has {barriers:?}");
                let inner = barriers[1];
                assert_eq!(inner.kind, BarrierKind::GiveWay);
                assert!(inner.s > 0.0, "{connector:?} waits at its line");
                let yields = sim.yields(&inner);
                assert!(!yields.is_empty(), "{connector:?} gives way to nothing");
                let turn_of = |lane| {
                    let ways = compiled.connectors[0].iter().zip(&compiled.turns[0]);
                    ways.clone().find(|&(&c, _)| c == lane).map(|(_, &t)| t)
                };
                for &lane in yields {
                    assert_ne!(
                        turn_of(lane),
                        Some(Turn::Right),
                        "{connector:?} gives way to {lane:?}"
                    );
                }
            }
            _ => {
                assert_eq!(
                    barriers.len(),
                    1,
                    "{connector:?} turning {turn:?} has {barriers:?}"
                );
            }
        }
        assert_eq!(barriers[0].s, 0.0);
        let BarrierKind::Signal { movement, .. } = barriers[0].kind else {
            panic!("{connector:?} has a {:?}", barriers[0].kind);
        };
        assert!((first.0..first.0 + 12).contains(&movement.0));
    }
    // Movements green together are never in conflict, so each phase can go green.
    for phase in &plan.phases {
        for (i, m) in plan.movements.iter().enumerate() {
            if phase.green & (1 << i) != 0 {
                assert_eq!(
                    m.conflicts & phase.green,
                    0,
                    "movement {i} conflicts within its phase"
                );
            }
        }
    }
    // A crossing movement from the other pair of roads conflicts with something.
    assert!(plan.movements.iter().all(|m| m.conflicts != 0));
}

#[test]
fn at_signals_nobody_crosses_a_line_on_red_and_traffic_keeps_flowing() {
    use std::collections::HashMap;
    use traffic_sim::{BarrierKind, LaneId, Light, Placement, Route, VehicleSpec};
    // Drivers varied as the UI varies them, on two lanes each way, so they
    // change lanes and turn on the way in.
    let mut state = 7u64;
    let mut uniform = || {
        state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    let compiled = compile(&scenarios::signalised_crossroads(2, 50.0 / 3.6)).unwrap();
    let mut sim = common::sim(compiled.sim);
    let entries: Vec<LaneId> = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    let mut was_past = HashMap::new();
    let mut on_red = Vec::new();
    let (mut spawned, mut left_before) = (0, 0);
    // Ten minutes: long enough to lock up, if anything does.
    for step in 0..common::steps(600.0) {
        if step % common::steps(0.5) == 0 {
            let lane = entries[(step / common::steps(0.5)) as usize % entries.len()];
            let driver = Driver {
                speed_factor: 0.85 + 0.4 * uniform(),
                assertiveness: uniform().powi(3),
                courtesy: 2.0 * uniform(),
                politeness: uniform(),
                line_gap: 0.5 + uniform(),
                line_gap_spread: 0.3,
                ..Driver::default()
            };
            let car = VehicleSpec::passenger_car();
            let speed = sim.network().lane(lane).speed_limit() * driver.speed_factor;
            let at = Placement { lane, s: 5.0, speed, route: Route::random(step) };
            if sim.try_insert(car, Driver { seed: step, ..driver }, at).is_ok() {
                spawned += 1;
            }
        }
        sim.step();
        // Traffic keeps flowing: vehicles leave every minute after the first.
        if step % common::steps(60.0) == 0 && step > common::steps(60.0) {
            let left = spawned - sim.vehicles().count();
            assert!(
                left > left_before + 5,
                "standstill in the minute to {:.0} s",
                sim.time()
            );
            left_before = left;
        }
        // Each vehicle's front against the signal line ahead on its path, at the
        // start of the lane after the one it follows.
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
            if before == Some(false) && past && sim.light(movement).light == Light::Red {
                on_red.push((id, sim.time(), v.speed()));
            }
        }
    }
    assert!(
        on_red.is_empty(),
        "{} crossed on red: {on_red:?}",
        on_red.len()
    );
}

#[test]
fn at_signals_straight_traffic_never_stops_or_brakes_hard_for_right_turners_on_its_green() {
    use std::collections::HashMap;
    use traffic_network_legacy::Turn;
    use traffic_sim::{
        AccelSource, BarrierKind, DebugEvent, LaneId, Light, MovementId, Placement, Route,
        VehicleId, VehicleSpec,
    };
    /// Each vehicle's junction terms from the last longitudinal update.
    #[derive(Default)]
    struct Terms(Vec<(VehicleId, VehicleId, f64)>);
    impl common::Collect for Terms {
        fn collect(&mut self, event: DebugEvent) {
            match event {
                DebugEvent::RecomputeAccels => self.0.clear(),
                DebugEvent::AccelTerm {
                    vehicle,
                    source: AccelSource::Junction { id, .. },
                    accel,
                } => self.0.push((vehicle, id, accel)),
                _ => {}
            }
        }
    }
    let compiled = compile(&scenarios::signalised_crossroads(2, 50.0 / 3.6)).unwrap();
    // Each connector's turn and movement.
    let mut way: HashMap<LaneId, (Turn, MovementId)> = HashMap::new();
    for (&c, &turn) in compiled.connectors[0].iter().zip(&compiled.turns[0]) {
        let BarrierKind::Signal { movement, .. } = compiled.sim.lane(c).barriers()[0].kind else {
            panic!("{c:?} has no signal");
        };
        way.insert(c, (turn, movement));
    }
    let mut sim = common::watched(compiled.sim, Terms::default());
    let entries: Vec<LaneId> = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    let way_of = |sim: &common::Watched<Terms>, id: VehicleId| {
        sim.get(id).and_then(|v| v.path().iter().find_map(|l| way.get(l).copied()))
    };
    let mut hard = Vec::new();
    for step in 0..common::steps(300.0) {
        if step % common::steps(0.5) == 0 {
            let lane = entries[(step / common::steps(0.5)) as usize % entries.len()];
            let speed = sim.network().lane(lane).speed_limit();
            let at = Placement { lane, s: 5.0, speed, route: Route::random(step) };
            let _ = sim.try_insert(
                VehicleSpec::passenger_car(),
                Driver { seed: step, ..Driver::default() },
                at,
            );
        }
        sim.step();
        if step % 3 != 0 {
            continue;
        }
        for &(id, other, accel) in &sim.sink().0 {
            let (Some((Turn::Straight, mine)), Some((Turn::Right, theirs))) =
                (way_of(&sim, id), way_of(&sim, other))
            else {
                continue;
            };
            let green = |m| sim.light(m).light == Light::Green;
            // Held up by it at all, it may slow a little as a turner clears
            // ahead, but never stop or brake hard for one.
            let held = sim.get(id).is_some_and(|v| v.accel() == accel && v.speed() < 0.1);
            let hard_braking = accel < -VehicleSpec::passenger_car().comfy_decel;
            let binding = sim.get(id).is_some_and(|v| v.accel() == accel);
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
    use std::collections::HashMap;
    use traffic_network_legacy::Turn;
    use traffic_sim::{
        BarrierKind, LaneId, Light, MovementId, Placement, Route, VehicleId, VehicleSpec,
    };
    let compiled = compile(&scenarios::signalised_crossroads(2, 50.0 / 3.6)).unwrap();
    // Each right turn's connector, with its movement.
    let right: HashMap<LaneId, MovementId> = compiled.connectors[0]
        .iter()
        .zip(&compiled.turns[0])
        .filter(|(_, t)| **t == Turn::Right)
        .map(|(&c, _)| match compiled.sim.lane(c).barriers()[0].kind {
            BarrierKind::Signal { movement, .. } => (c, movement),
            kind => panic!("{c:?} starts with a {kind:?}"),
        })
        .collect();
    let mut sim = common::sim(compiled.sim);
    let entries: Vec<LaneId> = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    // Each right turner at the head of its lane, with its movement, and how
    // many greens of it it has seen since it reached its line, counting one it
    // reached it on.
    let mut waiting: HashMap<VehicleId, (MovementId, u32)> = HashMap::new();
    // Each right-turn movement once, though several connectors share one.
    let mut movements: Vec<MovementId> = right.values().copied().collect();
    movements.sort_by_key(|m| m.0);
    movements.dedup();
    let mut lights: Vec<Light> = movements.iter().map(|&m| sim.light(m).light).collect();
    let mut turned = 0;
    // Busy, with plenty coming the other way.
    for step in 0..common::steps(600.0) {
        if step % common::steps(0.75) == 0 {
            let lane = entries[(step / common::steps(0.75)) as usize % entries.len()];
            let speed = sim.network().lane(lane).speed_limit();
            let at = Placement { lane, s: 5.0, speed, route: Route::random(step) };
            let _ = sim.try_insert(
                VehicleSpec::passenger_car(),
                Driver { seed: step, ..Driver::default() },
                at,
            );
        }
        sim.step();
        for (i, &movement) in movements.iter().enumerate() {
            let light = sim.light(movement).light;
            if light == Light::Green && lights[i] != Light::Green {
                for (m, greens) in waiting.values_mut() {
                    if *m == movement {
                        *greens += 1;
                    }
                }
            }
            lights[i] = light;
        }
        let network = sim.network();
        for (id, v) in sim.vehicles() {
            let path = v.path();
            match path.get(1) {
                // On its way in, its front within a few meters of the line, and
                // nobody turning ahead of it.
                Some(next) if right.contains_key(next) => {
                    let length = network.lane(v.lane()).geometry().length();
                    let front = v.lane_pos().s - v.spec().rear_axle + v.spec().length;
                    // Nobody on a right turn from its lane, into any lane.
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
                // Turning: its rear axle onto the connector, past its waiting line.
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
    use traffic_sim::{LaneId, Placement, Route, VehicleSpec};
    let compiled = compile(&scenarios::signalised_crossroads(1, 50.0 / 3.6)).unwrap();
    let connectors = compiled.connectors[0].clone();
    let mut sim = common::sim(compiled.sim);
    let entries: Vec<LaneId> = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    let mut used = vec![false; connectors.len()];
    let (mut spawned, mut left_before) = (0, 0);
    // A car every 3 s at the entries in turn, within what the junction takes even
    // with right turners waiting in each single lane for gaps.
    for step in 0..common::steps(300.0) {
        if step % common::steps(3.0) == 0 {
            let lane = entries[(step / common::steps(3.0)) as usize % entries.len()];
            let speed = sim.network().lane(lane).speed_limit();
            let at = Placement { lane, s: 5.0, speed, route: Route::random(step) };
            if sim
                .try_insert(
                    VehicleSpec::passenger_car(),
                    Driver { seed: step, ..Driver::default() },
                    at,
                )
                .is_ok()
            {
                spawned += 1;
            }
        }
        sim.step();
        for (c, &lane) in connectors.iter().enumerate() {
            used[c] |= !sim.occupants(lane).is_empty();
        }
        // Vehicles keep leaving, every minute after the first.
        if step % common::steps(60.0) == 0 && step > common::steps(60.0) {
            let left = spawned - sim.vehicles().count();
            assert!(
                left > left_before + 5,
                "few left in the minute to {:.0} s",
                sim.time()
            );
            left_before = left;
        }
    }
    let unused: Vec<_> = connectors.iter().zip(&used).filter(|(_, u)| !**u).collect();
    assert!(unused.is_empty(), "never used: {unused:?}");
}

#[test]
fn a_freeway_with_ramps_flooded_with_traffic_has_no_collisions() {
    common::flood(&scenarios::ramps(100.0 / 3.6, 80.0 / 3.6), 200.0);
}

/// At a light 300 vehicles an hour into each entry, drivers varied, traffic on
/// the freeway keeps moving. A vehicle changing out of the acceleration lane near
/// the merge used to rejoin the junction's queue behind the vehicle following it
/// there, which waited for it as a leader while it waited for that vehicle at the
/// merge, and both lanes locked up for good.
#[test]
fn a_freeway_with_ramps_in_light_traffic_never_locks_up() {
    ramps_traffic(300.0, 600.0);
}

/// In freely flowing traffic, drivers varied and changing lanes, every vehicle
/// has a record on each lane its body is in: around the lane drop, where the
/// acceleration lane bends in toward a lane vehicles are leaving, and where the
/// off-ramp parts.
#[test]
fn a_freeway_with_ramps_keeps_a_record_on_every_lane_a_body_is_in() {
    ramps_traffic(900.0, 180.0);
}

/// Runs the ramps for `seconds` at `flow` vehicles an hour into each entry,
/// drivers varied, asserting that traffic keeps leaving and that every body has
/// a record on each lane it is in.
fn ramps_traffic(flow: f64, seconds: f64) {
    use traffic_sim::{LaneId, Placement, Route, VehicleSpec};
    // SplitMix64, for drivers that vary but are the same every run.
    let mut state = 1u64;
    let mut uniform = || {
        state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    let compiled = compile(&scenarios::ramps(100.0 / 3.6, 80.0 / 3.6)).unwrap();
    let mut sim = common::sim(compiled.sim);
    let entries: Vec<LaneId> = sim
        .network()
        .lanes()
        .filter(|(_, lane)| lane.predecessors().is_empty())
        .map(|(id, _)| id)
        .collect();
    let (mut credit, mut spawned, mut left_before) = (0.0, 0, 0);
    for step in 1..=(seconds * 30.0) as u64 {
        sim.step();
        if step % 5 == 0
            && let Some(what) = common::uncovered(&sim)
        {
            panic!("{what} with no record there at {:.2} s", sim.time());
        }
        let n = entries.len() as f64;
        credit = f64::min(credit + flow / 3600.0 * n / 30.0, n);
        if credit >= 1.0 {
            let lane = entries[(uniform() * n) as usize];
            // Normal with mean 1 and deviation 0.1, as SUMO's default, clamped.
            let (u, v) = (1.0 - uniform(), uniform());
            let normal = (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos();
            let driver = Driver {
                speed_factor: (1.0 + 0.1 * normal).clamp(0.8, 1.2),
                courtesy: 2.0 * uniform(),
                politeness: 0.1 + 0.3 * uniform(),
                assertiveness: uniform().powi(3),
                ..Driver::default()
            };
            let car = VehicleSpec::passenger_car();

            let limit = sim.network().lane(lane).speed_limit();
            let seed = (uniform() * 1e9) as u64;
            let at = Placement {
                lane,
                s: 5.0,
                speed: driver.desired_speed(&car, limit),
                route: Route::random(seed),
            };
            if sim.try_insert(car, Driver { seed, ..driver }, at).is_ok() {
                credit -= 1.0;
                spawned += 1;
            }
        }
        // Vehicles keep leaving: at least one a minute.
        if step % (60 * 30) == 0 {
            let left = spawned - sim.vehicles().count();
            assert!(
                left > left_before,
                "nobody left in the minute up to {:.0} s",
                sim.time()
            );
            left_before = left;
        }
    }
}

/// A car going straight on doesn't cross its stop line behind a right turner
/// waiting in the junction in its way, though its light is green: it couldn't
/// drive through. It goes once the turner has.
#[test]
fn at_signals_a_car_waits_behind_its_line_for_a_turner_in_its_way() {
    use traffic_network_legacy::Turn;
    use traffic_sim::{Placement, Route, Simulation, VehicleSpec};
    // Two lanes each way: the inner one goes straight on or right.
    let compiled = compile(&scenarios::signalised_crossroads(2, 50.0 / 3.6)).unwrap();
    let from = compiled.road_lanes[0][0];
    let of = |turn| {
        let ways = compiled.connectors[0].iter().zip(&compiled.turns[0]);
        let mut ways =
            ways.filter(|&(&c, &t)| t == turn && compiled.sim.lane(c).predecessors()[0] == from);
        *ways.next().unwrap().0
    };
    let (right, straight) = (of(Turn::Right), of(Turn::Straight));
    let line = compiled.sim.lane(straight).barriers()[0].s;
    // Where the turner waits for a gap: at its give-way line along its
    // connector, where the line first meets the lane's edge, slanting across
    // it as it does.
    let wait = *compiled
        .sim
        .lane(right)
        .barriers()
        .iter()
        .find(|b| b.kind == traffic_sim::BarrierKind::GiveWay)
        .expect("a give-way line inside");
    let waits = wait.s - wait.slope.abs() * 1.75;
    let mut sim = common::sim(compiled.sim);
    let car = VehicleSpec::passenger_car();
    // A turner held at its waiting line inside, on the road's first green.
    let s = waits - (car.length - car.rear_axle) - 1.0;
    let turner = sim.insert(
        car,
        Driver::default(),
        Placement { lane: right, s, speed: 0.0, route: Route::random(0) },
    );
    sim.hold(turner);
    let length = sim.network().lane(from).geometry().length();
    // Going straight on: the first route that takes it that way.
    let follower = (0..)
        .find_map(|seed| {
            let route = Route::random(seed);
            let at = Placement { lane: from, s: length - 60.0, speed: 10.0, route };
            let id = sim.insert(car, Driver { seed, ..Driver::default() }, at);
            if sim.get(id).unwrap().path().get(1) == Some(&straight) {
                return Some(id);
            }
            sim.remove(id);
            None
        })
        .unwrap();
    // Its front past the line, along the lane coming in or the one going on.
    let past_line = |sim: &Simulation| {
        let v = sim.get(follower).unwrap();
        let front = v.lane_pos().s - car.rear_axle + car.length;
        match v.lane() {
            lane if lane == from => front - length > line,
            lane if lane == straight => front > line,
            _ => true,
        }
    };
    while sim.time() < 15.0 {
        sim.step();
        let path = sim.get(follower).unwrap().path().to_vec();
        assert!(
            !past_line(&sim),
            "it crossed its line at {:.1} s, on {path:?}",
            sim.time()
        );
    }
    sim.release(turner);
    while sim.time() < 28.0 && !past_line(&sim) {
        sim.step();
    }
    assert!(past_line(&sim), "it never went");
}
