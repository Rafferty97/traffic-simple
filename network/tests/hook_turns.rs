//! Hook turns, as in Melbourne: each slides from its lane in into a bay in
//! front of the road on its near side, waits there for that road's traffic
//! going straight on to go green, and turns ahead of it.

use std::collections::{HashMap, HashSet};

use traffic_network::{Bay, IntersectionId, MarkingStyle, Network, render};
use traffic_sim::{
    Barrier, BarrierKind, Conflicts, Driver, LaneId, Light, MovementId, Placement, Route, Side,
    VehicleClass, VehicleId, VehicleSpec,
};

mod common;
use common::junctions::{hook_crossroads, hook_crossroads_with};
use common::traffic::{Uniform, steps, try_car};
use common::{compiled, warnings};

/// Each approach's hook turn: its first leg and second, and the simulation's
/// movement its bay's line waits for.
struct Leg {
    first: LaneId,
    second: LaneId,
    waits: Barrier,
}

fn hooks(net: &Network) -> Vec<Leg> {
    let compiled = compiled(net);
    let sim = compiled.sim_network();
    let x = IntersectionId(0);
    net.intersections()[0].hooks[0]
        .turns
        .iter()
        .chain(&net.intersections()[0].hooks[1].turns)
        .map(|&c| {
            let first = compiled.connection(x, c).unwrap();
            let [second] = sim.lane(first).successors()[..] else {
                panic!("a hook turn's first leg leads only to its second");
            };
            let [waits] = sim.lane(second).barriers()[..] else {
                panic!("a hook turn's second leg has one barrier, on its bay's line");
            };
            Leg { first, second, waits }
        })
        .collect()
}

#[test]
fn a_hook_turn_is_two_lanes_through_its_second_waiting_on_its_bay_s_line_for_the_near_side_road() {
    let (net, _) = hook_crossroads();
    let compiled = compiled(&net);
    let sim = compiled.sim_network();
    let conflicts = Conflicts::new(sim);
    let intersection = &net.intersections()[0];
    let legs = hooks(&net);
    assert_eq!(legs.len(), 4);
    for (leg, &c) in legs.iter().zip(intersection.hooks.iter().flat_map(|h| &h.turns)) {
        let hook = intersection.hooks.iter().find(|h| h.turns.contains(&c)).unwrap().hook;
        let waits_for = compiled.movement(IntersectionId(0), hook.wait_for).unwrap();
        assert_eq!(
            leg.waits.kind,
            BarrierKind::Signal { movement: waits_for, on_red: None },
            "its bay's line waits for the near-side road's light"
        );
        // Its first leg has its own movement's signal, at its start only.
        let first = sim.lane(leg.first).barriers();
        assert!(
            first.len() == 1
                && matches!(first[0].kind, BarrierKind::Signal { movement, .. } if movement != waits_for)
        );
        // Both in the junction, and not in conflict with each other.
        assert!(sim.lane(leg.first).junction().is_some());
        assert_eq!(
            sim.lane(leg.first).junction(),
            sim.lane(leg.second).junction()
        );
        assert!(conflicts.between(sim, leg.first, leg.second).is_none());
        // The bay is clear of the way straight on from the same lane in, so
        // the first leg forks from it, and the second crosses it.
        let lane_in = sim.lane(leg.first).predecessors()[0];
        let straight = (sim.lane(lane_in).successors().iter().copied())
            .filter(|&l| l != leg.first)
            .find(|&l| conflicts.between(sim, leg.second, l).is_some())
            .expect("its second leg crosses a way on from its lane in");
        assert!(conflicts.between(sim, leg.first, straight).is_none());
    }
}

#[test]
fn a_bay_too_short_to_wait_in_or_overlapping_the_way_straight_on_is_warned_of() {
    let (mut net, _) = hook_crossroads();
    let hook = &mut net.intersection_mut(IntersectionId(0)).hooks[0].hook;
    hook.bay = Bay { to: hook.bay.from + 1.0, ..hook.bay };
    let error = warnings(&net);
    assert!(error.contains("too short"), "{error}");
    let (mut net, _) = hook_crossroads();
    let hook = &mut net.intersection_mut(IntersectionId(0)).hooks[0].hook;
    hook.bay.over = 1.0;
    let error = warnings(&net);
    assert!(error.contains("overlaps connection"), "{error}");
}

/// Each hook turn of the hook-turn crossroads: its second leg, where its bay's
/// line is along it, its lane out, the near-side road's way straight on into
/// that lane, and the movement it waits for.
struct Waiting {
    second: LaneId,
    line: f64,
    exit: LaneId,
    near: LaneId,
    movement: MovementId,
}

fn waiting(net: &Network) -> Vec<Waiting> {
    let compiled = compiled(net);
    let sim = compiled.sim_network();
    hooks(net)
        .into_iter()
        .map(|leg| {
            let BarrierKind::Signal { movement, .. } = leg.waits.kind else {
                panic!("a hook turn waits for a light");
            };
            let exit = sim.lane(leg.second).successors()[0];
            // The way into its lane out on the light it waits for.
            let near = (sim.lane(exit).predecessors().iter().copied())
                .find(|&l| {
                    l != leg.second
                        && sim.lane(l).barriers().iter().any(|b| {
                            matches!(b.kind, BarrierKind::Signal { movement: m, .. } if m == movement)
                        })
                })
                .expect("the near-side road goes straight on into its lane out");
            Waiting { second: leg.second, line: leg.waits.s, exit, near, movement }
        })
        .collect()
}

/// How far back from its bay's line a waiting turner's rear axle is at most,
/// in meters: a car, less its rear overhang, and the most it stops short of
/// the line.
const AT_LINE: f64 = 4.6 - 1.0 + 1.5 + 0.5;

/// Cars at `flow` an hour into each entry, choosing their way at random, for
/// `seconds`: how many hook turns there were, how many times the light a hook
/// turn waits for went green with a turner waiting at its bay's line, and how
/// many of those times a car going straight on from the near-side road
/// reached the lane out before it.
fn busy(flow: f64, seconds: f64) -> (usize, usize, usize) {
    let (net, _) = hook_crossroads();
    let hooks = waiting(&net);
    let mut sim = compiled(&net).simulate();
    let entries = common::traffic::entries(&sim);
    let mut uniform = Uniform::new(1);
    let mut credit = 0.0;
    let mut lights: Vec<Light> = hooks.iter().map(|h| sim.light(h.movement).light).collect();
    let mut at_line: Vec<HashSet<VehicleId>> = vec![HashSet::new(); hooks.len()];
    let mut lanes: HashMap<VehicleId, LaneId> = HashMap::new();
    let (mut turned, mut greens, mut beaten) = (0, 0, 0);
    for step in 0..steps(seconds) {
        credit += flow / 3600.0 * entries.len() as f64 / 30.0;
        if credit >= 1.0 {
            let lane = entries[uniform.pick(entries.len())];
            let driver = uniform.driver(step);
            if try_car(&mut sim, lane, driver, Route::random(step)).is_some() {
                credit -= 1.0;
            }
        }
        sim.step();
        for (h, hook) in hooks.iter().enumerate() {
            let light = sim.light(hook.movement).light;
            if light == Light::Green && lights[h] != Light::Green {
                at_line[h] = (sim.vehicles())
                    .filter(|(_, v)| {
                        let to_line = hook.line - v.lane_pos().s;
                        v.lane() == hook.second
                            && v.speed() < 0.5
                            && (0.0..AT_LINE).contains(&to_line)
                    })
                    .map(|(id, _)| id)
                    .collect();
                greens += usize::from(!at_line[h].is_empty());
            }
            lights[h] = light;
        }
        let now: HashMap<VehicleId, LaneId> =
            sim.vehicles().map(|(id, v)| (id, v.lane())).collect();
        for (&id, &lane) in &now {
            let before = lanes.get(&id).copied();
            if before == Some(lane) {
                continue;
            }
            for (h, hook) in hooks.iter().enumerate() {
                if lane != hook.exit {
                    continue;
                }
                turned += usize::from(before == Some(hook.second));
                at_line[h].remove(&id);
                if before == Some(hook.near) && !at_line[h].is_empty() {
                    beaten += 1;
                    at_line[h].clear();
                }
            }
        }
        lanes = now;
    }
    (turned, greens, beaten)
}

#[test]
fn hook_turners_waiting_at_their_lines_go_before_the_near_side_road_s_traffic() {
    // Nothing treats hook turns specially: they go first because they are
    // nearer, and already in the junction as the near-side road's green lets
    // its cars in, so clearing it.
    let (turned, greens, beaten) = busy(240.0, 900.0);
    assert!(
        turned > 40 && greens > 10,
        "{turned} hook turns, {greens} greens with turners waiting"
    );
    assert_eq!(
        beaten, 0,
        "{beaten} of {greens} greens, a near-side car went first"
    );
}

#[test]
fn a_car_going_straight_on_passes_a_hook_turner_waiting_from_its_own_lane_in() {
    // North–south is green first. A turner from the south goes in on it, and
    // waits at its bay's line for east–west; a car from the south going
    // straight on passes it, no slower than with nobody waiting.
    let (net, roads) = hook_crossroads();
    let compiled = compiled(&net);
    let south = roads[3];
    let leg = &hooks(&net)[3];
    let hook = &waiting(&net)[3];
    let lane_in = *compiled.lanes(south, 1).last().unwrap();
    let BarrierKind::Signal { movement: own, .. } =
        compiled.sim_network().lane(leg.first).barriers()[0].kind
    else {
        panic!("a hook turn's first leg starts at its approach's light");
    };
    let slowest = |turner: bool| {
        let mut sim = compiled.simulate();
        let north = sim.add_destination(&compiled.lanes(roads[1], 0));
        let east = sim.add_destination(&[hook.exit]);
        let length = sim.network().lane(lane_in).geometry().length();
        while sim.light(own).light != Light::Green {
            sim.step();
        }
        // At rest just short of its line as the light turns green, so it goes
        // in on this phase.
        if turner {
            let at = Placement {
                lane: lane_in,
                s: length - 6.0,
                speed: 0.0,
                route: Route::to(east),
            };
            sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        }
        for _ in 0..steps(4.0) {
            sim.step();
        }
        let at = Placement {
            lane: lane_in,
            s: length - 60.0,
            speed: 12.0,
            route: Route::to(north),
        };
        let car = sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at);
        let mut slowest = f64::INFINITY;
        for _ in 0..steps(10.0) {
            sim.step();
            let Some(v) = sim.get(car) else { break };
            slowest = slowest.min(v.speed());
        }
        slowest
    };
    let (alone, passing) = (slowest(false), slowest(true));
    assert!(
        passing > alone - 0.1,
        "{passing} m/s passing the turner, {alone} m/s alone"
    );
}

#[test]
fn as_a_phase_begins_no_car_held_at_a_red_light_is_left_queued() {
    // Hook turners into every road, about 150 an hour each, all turning right,
    // so that some are held at their lines through a green by those inside,
    // queued, and let go by their light as it turns red. As the next phase
    // begins, none of those is still in the junction's queue: it would count as
    // clearing the junction, and the traffic that phase lets in would give way
    // to it, though it is going nowhere until a later one.
    let (net, roads) = hook_crossroads();
    let compiled = compiled(&net);
    let mut sim = compiled.simulate();
    let ins: Vec<LaneId> = roads.iter().map(|&r| compiled.lanes(r, 1)[0]).collect();
    let outs: Vec<_> = roads.iter().map(|&r| sim.add_destination(&compiled.lanes(r, 0))).collect();
    let signal = sim.network().signals().next().expect("a signal plan").0;
    let movements = [signal.movement(0), signal.movement(1)];
    let junction = sim.network().junctions().next().expect("a junction").0;
    let mut uniform = Uniform::new(1);
    let mut lights = movements.map(|m| sim.light(m).light);
    let (mut began, mut checked) = (None, 0);
    for step in 0..steps(1200.0) {
        for k in 0..4 {
            if uniform.draw() < 150.0 / 3600.0 / 30.0 {
                let driver = uniform.driver(step);
                try_car(&mut sim, ins[k], driver, Route::to(outs[(k + 1) % 4]));
            }
        }
        sim.step();
        let now = movements.map(|m| sim.light(m).light);
        if (0..2).any(|i| now[i] == Light::Green && lights[i] != Light::Green) {
            began = Some(step);
        }
        lights = now;
        // Once the junction has updated after it, a macro step on.
        if began.is_some_and(|b| step == b + 3) {
            checked += 1;
            let network = sim.network();
            for &id in sim.queue(junction) {
                let v = sim.get(id).unwrap();
                let into = v.path().iter().copied().find(|&l| network.lane(l).junction().is_some());
                let red = into.is_some_and(|lane| {
                    network.lane(lane).barriers().iter().any(|b| {
                        matches!(b.kind, BarrierKind::Signal { movement, .. }
                            if sim.light(movement).light == Light::Red)
                    })
                });
                let short = network.lane(v.lane()).junction().is_none();
                assert!(
                    !(short && red && v.committed() == 0),
                    "{id:?} is queued at a red light as a phase begins, at {:.1} s",
                    sim.time()
                );
            }
        }
    }
    assert!(checked > 30, "only {checked} phases began");
}

#[test]
fn opposing_turners_slide_into_their_bays_together() {
    // North–south goes green with a car 60 m back from each of the north and
    // south roads' lines, level and at the same speed, each turning right by a
    // hook turn. Each slides into its bay across where the other will turn
    // out; neither waits for the other, as neither will be there before the
    // other is in its bay.
    let (net, roads) = hook_crossroads();
    let compiled = compiled(&net);
    // East, west, north and south.
    let legs = hooks(&net);
    let BarrierKind::Signal { movement: own, .. } =
        compiled.sim_network().lane(legs[2].first).barriers()[0].kind
    else {
        panic!("a hook turn's first leg starts at its approach's light");
    };
    let mut sim = compiled.simulate();
    while sim.light(own).light != Light::Green {
        sim.step();
    }
    // Roads from the east round anticlockwise: each turns right into the next.
    let cars: Vec<(VehicleId, LaneId)> = [(1, &legs[2]), (3, &legs[3])]
        .into_iter()
        .map(|(k, leg)| {
            let exit = sim.add_destination(&compiled.lanes(roads[(k + 1) % 4], 0));
            let at = compiled.place(roads[k], 1, 60.0, 11.0).unwrap();
            let at = Placement { route: Route::to(exit), ..at };
            (
                sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at),
                leg.second,
            )
        })
        .collect();
    let mut bay = [None; 2];
    for _ in 0..steps(30.0) {
        sim.step();
        if let Some(what) = common::collision(&sim) {
            panic!("{what} at {:.1} s", sim.time());
        }
        for ((id, second), bay) in cars.iter().zip(&mut bay) {
            if bay.is_none() && sim.get(*id).is_some_and(|v| v.lane() == *second) {
                *bay = Some(sim.time());
            }
        }
    }
    let [Some(north), Some(south)] = bay else {
        panic!("both reach their bays: {bay:?}");
    };
    assert!(
        (north - south).abs() < 0.5,
        "into their bays together: north at {north:.1} s, south at {south:.1} s"
    );
}

#[test]
fn every_body_turning_by_a_hook_turn_stays_within_its_lanes() {
    // Barriers and the junction measure bodies by their corners in their
    // lanes, so a turner's body must stay within the outlines of the lanes it
    // is on: its lane in, its two legs and its lane out. Each corner of each
    // car on a hook turn, every step, by how far it is outside the nearest
    // of them.
    let (net, _) = hook_crossroads();
    let seconds: Vec<LaneId> = waiting(&net).iter().map(|h| h.second).collect();
    let mut sim = compiled(&net).simulate();
    let entries = common::traffic::entries(&sim);
    let mut uniform = Uniform::new(3);
    let mut worst: f64 = 0.0;
    let mut turners = HashSet::new();
    for step in 0..steps(600.0) {
        if step.is_multiple_of(steps(2.0)) {
            let lane = entries[uniform.pick(entries.len())];
            try_car(&mut sim, lane, uniform.driver(step), Route::random(step));
        }
        sim.step();
        let net = sim.network();
        for (id, v) in sim.vehicles() {
            let lanes: Vec<LaneId> = (net.lane(v.lane()).predecessors().iter().copied())
                .chain(v.path().iter().copied())
                .collect();
            if !lanes.iter().any(|l| seconds.contains(l)) {
                continue;
            }
            turners.insert(id);
            for corner in v.corners() {
                let outside = (lanes.iter())
                    .filter_map(|&l| {
                        let geometry = net.lane(l).geometry();
                        let pos = geometry.world_to_lane(corner);
                        (0.0..=geometry.length()).contains(&pos.s).then(|| {
                            let side = if pos.t > 0.0 { Side::Left } else { Side::Right };
                            (pos.t.abs() - geometry.half_width(pos, side)).max(0.0)
                        })
                    })
                    .fold(f64::INFINITY, f64::min);
                if outside.is_finite() {
                    worst = worst.max(outside);
                }
            }
        }
    }
    assert!(turners.len() > 30, "{} hook turns", turners.len());
    assert!(
        worst < 0.05,
        "a turner's corner {worst:.2} m outside its lanes"
    );
}

#[test]
fn a_hook_turn_s_bay_is_painted_as_a_box_with_its_arrow() {
    // From the south, the lane in is 6.75 m west of the centre, its stop line
    // 15 m south; its bay 5.5 m further west, its line 20.65 m on.
    let (net, _) = hook_crossroads();
    let drawn = render(&net, 0.01).unwrap();
    let line = glam::DVec2::new(-12.25, 5.65);
    let near = |p: glam::DVec2| p.distance(line) < 0.01;
    let stop = (drawn.markings.iter())
        .find(|m| m.style == MarkingStyle::Stop && near(0.5 * (m.points[0] + m.points[1])))
        .expect("a stop line across the bay on its line");
    assert!((stop.points[0].distance(stop.points[1]) - 3.2).abs() < 1e-9);
    // Its sides back down the bay, 7 m.
    let sides = (drawn.markings.iter())
        .filter(|m| m.style == MarkingStyle::Box)
        .filter(|m| (m.points[0].y - line.y).abs() < 1e-9 && (m.points[0].x - line.x).abs() < 1.7)
        .count();
    assert_eq!(sides, 2);
    // A turn arrow toward the far side, the right, facing north.
    let arrow = (drawn.arrows.iter()).find(|a| near(a.pos)).expect("an arrow in the box");
    assert!(arrow.right && !arrow.left && !arrow.straight);
    assert!((arrow.heading - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
}

#[test]
fn trams_cross_the_hook_turn_crossroads_among_cars_without_touching_them() {
    // Trams on the tracks down the middle, going straight through on their
    // road's lights, among its cars and their hook turns.
    let (net, _) = hook_crossroads_with(true);
    let mut sim = compiled(&net).simulate();
    let (trams, cars): (Vec<LaneId>, Vec<LaneId>) = common::traffic::entries(&sim)
        .into_iter()
        .partition(|&id| !sim.network().lane(id).allows().contains(VehicleClass::Car));
    assert_eq!(trams.len(), 4, "a track in from each road");
    let mut uniform = Uniform::new(3);
    let (mut tram_ids, mut credit) = (Vec::new(), 0.0);
    for step in 0..steps(900.0) {
        // A tram on each track every minute, cars at 150 an hour a lane.
        if step.is_multiple_of(steps(60.0)) {
            for &lane in &trams {
                let at = Placement { lane, s: 5.0, speed: 11.0, route: Route::random(step) };
                let driver = Driver { accel_noise: 0.0, seed: step, ..Driver::default() };
                tram_ids.extend(sim.try_insert(VehicleSpec::tram(), driver, at).ok());
            }
        }
        credit += 150.0 / 3600.0 * cars.len() as f64 / 30.0;
        if credit >= 1.0 {
            let lane = cars[uniform.pick(cars.len())];
            if try_car(&mut sim, lane, uniform.driver(step), Route::random(step)).is_some() {
                credit -= 1.0;
            }
        }
        sim.step();
        // Trams keep to lanes only trams may use, never touching another
        // vehicle; cars never take a track.
        if step.is_multiple_of(steps(0.1)) {
            let track =
                |lane: LaneId| !sim.network().lane(lane).allows().contains(VehicleClass::Car);
            for (_, v) in sim.vehicles() {
                assert_eq!(track(v.lane()), v.spec().class == VehicleClass::Tram);
            }
            if let Some(what) = common::collision(&sim) {
                panic!("{what} at {:.1} s", sim.time());
            }
        }
    }
    let through = tram_ids.iter().filter(|&&id| sim.get(id).is_none()).count();
    assert!(
        through >= 40,
        "{through} of {} trams through",
        tram_ids.len()
    );
}

#[test]
fn a_turner_stopped_on_its_slide_past_its_conflict_with_another_doesn_t_hold_it_up() {
    // Two cars level, from the north and the south, each turning right by a
    // hook turn: whichever slides in first is stopped once its rear has
    // cleared the other's way out, short of its bay. The other then has
    // nothing to wait for, and slides into its own bay.
    let (net, roads) = hook_crossroads();
    let compiled = compiled(&net);
    let legs = waiting(&net);
    let mut sim = compiled.simulate();
    // From the north, to the west; from the south, to the east. Legs are
    // east, west, north, south.
    let exits = roads.map(|road| sim.add_destination(&compiled.lanes(road, 0)));
    let mut cars = Vec::new();
    for (k, to, h) in [(1, 2, 2), (3, 0, 3)] {
        let at = compiled.place(roads[k], 1, 60.0, 11.0).unwrap();
        let car = sim.insert(
            VehicleSpec::PASSENGER_CAR,
            Driver::DEFAULT,
            Placement { route: Route::to(exits[to]), ..at },
        );
        cars.push((car, h));
    }
    let first = |h: usize| sim.network().lane(legs[h].second).predecessors()[0];
    let slides = [first(2), first(3)];
    let mut held = None;
    for _ in 0..steps(30.0) {
        sim.step();
        if held.is_none() {
            for (i, &(car, _)) in cars.iter().enumerate() {
                let v = sim.get(car).unwrap();
                let other = legs[cars[1 - i].1].second;
                let Some(conflict) = sim.conflict_between(slides[i], other) else {
                    continue;
                };
                let rear = v.lane_pos().s - v.spec().rear_axle;
                if v.lane() == slides[i] && rear > conflict.mine.end {
                    sim.hold(car);
                    held = Some((i, sim.time()));
                }
            }
        }
        if let Some((i, since)) = held {
            let (other, h) = cars[1 - i];
            if sim.get(other).unwrap().lane() == legs[h].second {
                return;
            }
            assert!(
                sim.time() < since + 10.0,
                "the other still hasn't slid into its bay 10 s after the first stopped"
            );
        }
    }
    panic!("neither car cleared the other's way out on its slide");
}
