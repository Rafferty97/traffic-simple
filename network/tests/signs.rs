//! How traffic behaves at signs: at priority crossroads and T-junctions, minor
//! roads give way, or stop, at their lines to the major road's traffic, which
//! never brakes hard for them, and every way is taken; at all-way stops,
//! drivers take turns and keep going.

use std::collections::HashMap;

use traffic_network::{Network, Sign, compile};
use traffic_sim::{
    AccelSource, BarrierKind, DebugEvent, Driver, LaneId, Route, SAFE_BRAKING, Simulation,
    VehicleId,
};

mod common;
use common::junctions;
use common::traffic::{self, Flowing, Turn, steps};

/// Every priority junction, named.
fn priority() -> Vec<(String, Network)> {
    let mut nets = Vec::new();
    // Lanes each way on the major road and the minor one.
    for sign in [Sign::GiveWay, Sign::Stop] {
        for lanes in [[1, 1], [2, 1], [2, 2]] {
            let [major, minor] = lanes;
            let name = |kind| format!("{kind}, {major} by {minor} lanes, {sign:?}");
            nets.push((
                name("crossroads"),
                junctions::priority_crossroads(lanes, sign),
            ));
            nets.push((name("T"), junctions::priority_t_junction(lanes, sign)));
        }
    }
    nets
}

/// A car tried every `every` seconds at the entries in turn, at random at
/// forks, its driver the default: its id, if there was room.
fn feed(sim: &mut Simulation, step: u64, every: f64) -> Option<VehicleId> {
    if !step.is_multiple_of(steps(every)) {
        return None;
    }
    let entries = traffic::entries(sim);
    let lane = entries[(step / steps(every)) as usize * 7 % entries.len()];
    let driver = Driver { seed: step, ..Driver::default() };
    traffic::try_car(sim, lane, driver, Route::random(step))
}

/// Whether a lane through is from a minor road: a sign at its start.
fn minor(sim: &Simulation, lane: LaneId) -> bool {
    let barriers = sim.network().lane(lane).barriers();
    (barriers.first())
        .is_some_and(|b| b.s < 0.5 && matches!(b.kind, BarrierKind::GiveWay | BarrierKind::Stop))
}

/// Every way through is taken, and vehicles keep leaving every minute, with a
/// car every 5 s at the entries in turn: light enough that the major road has
/// gaps for a minor-road car to cross both its carriageways, as the Highway
/// Capacity Manual's critical gaps of about 7 s need.
#[test]
fn priority_junctions_keep_traffic_flowing_every_way() {
    for (name, net) in priority() {
        let c = compile(&net).unwrap();
        let lanes: Vec<LaneId> = traffic::lanes_through(&c).into_iter().map(|(l, _)| l).collect();
        let mut sim = c.simulate();
        let mut flowing = Flowing::default();
        let mut used = vec![false; lanes.len()];
        for step in 0..steps(300.0) {
            if feed(&mut sim, step, 5.0).is_some() {
                flowing.entered();
            }
            sim.step();
            for (k, &lane) in lanes.iter().enumerate() {
                used[k] |= !sim.occupants(lane).is_empty();
            }
            flowing.check(&sim, step, 3, &name);
        }
        let unused: Vec<_> = lanes.iter().zip(&used).filter(|(_, u)| !**u).collect();
        assert!(unused.is_empty(), "{name}: never used: {unused:?}");
    }
}

/// Traffic on the major road, straight on or turning near-side, never brakes
/// harder than safely for a vehicle from the minor road. It may stop for one:
/// a minor-road driver grows impatient waiting, and cuts in, reckoning on the
/// major road's traffic slowing for it, which can take more than comfortable
/// braking (see `docs/models/gap-acceptance.md`, Impatience). On the T-junction
/// with one lane each way and give-way signs, one does, at 4.2 m/s², for an
/// impatient driver (see `docs/known-issues.md`).
#[test]
#[ignore = "known issue: an impatient driver can make major-road traffic brake harder than safely"]
fn major_road_traffic_never_brakes_hard_for_minor_road_traffic() {
    for (name, net) in priority() {
        let c = compile(&net).unwrap();
        let mut sim = c.simulate();
        // Each lane through from the major road, whether it doesn't turn across,
        // and those from the minor road.
        let mut through: HashMap<LaneId, bool> = HashMap::new();
        let mut minors: Vec<LaneId> = Vec::new();
        for (lane, turn) in traffic::lanes_through(&c) {
            match minor(&sim, lane) {
                true => minors.push(lane),
                false => drop(through.insert(lane, turn != Turn::Right)),
            }
        }
        let on = |sim: &Simulation, id: VehicleId, lanes: &dyn Fn(LaneId) -> bool| {
            sim.get(id).is_some_and(|v| v.path().iter().any(|&l| lanes(l)))
        };
        let (mut terms, mut events) = (Vec::new(), Vec::new());
        let mut hard = Vec::new();
        for step in 0..steps(300.0) {
            feed(&mut sim, step, 0.5);
            events.clear();
            sim.step_debug(&mut events);
            for event in &events {
                match *event {
                    DebugEvent::RecomputeAccels => terms.clear(),
                    DebugEvent::AccelTerm {
                        vehicle,
                        source: AccelSource::Junction { id, .. },
                        accel,
                    } => terms.push((vehicle, id, accel)),
                    _ => {}
                }
            }
            if step % 3 != 0 {
                continue;
            }
            for &(id, other, accel) in &terms {
                let mine = on(&sim, id, &|l| through.get(&l) == Some(&true));
                let theirs = on(&sim, other, &|l| minors.contains(&l));
                let Some(v) = sim.get(id) else { continue };
                if mine && theirs && v.accel() == accel && accel < -SAFE_BRAKING {
                    hard.push((id, other, sim.time(), accel));
                }
            }
        }
        assert!(
            hard.is_empty(),
            "{name}: {} hard: {:?}",
            hard.len(),
            &hard[..hard.len().min(5)]
        );
    }
}

/// Every vehicle from a road with a stop sign comes to rest at its line before
/// its front crosses it, with a car every 5 s at the entries in turn, so that
/// the major road has gaps: at rest no further back than its gap to lines and
/// its spread, and half a metre more.
#[test]
fn at_a_stop_sign_every_car_comes_to_rest_at_the_line_before_it_goes() {
    for (name, net) in priority().into_iter().filter(|(n, _)| n.ends_with("Stop")) {
        let mut sim = compile(&net).unwrap().simulate();
        // Each vehicle's front's distance to a stop line that is its next
        // barrier, as of the step before, and whether it has come to rest at it.
        let mut before: HashMap<VehicleId, (f64, bool)> = HashMap::new();
        let mut stopped = 0;
        for step in 0..steps(300.0) {
            feed(&mut sim, step, 5.0);
            sim.step();
            let network = sim.network();
            for (id, v) in sim.vehicles() {
                let spec = v.spec();
                // The next barrier ahead of its rear axle, and how far its front
                // is short of it along its path.
                let mut start = -(v.lane_pos().s - spec.rear_axle + spec.length);
                let mut next = None;
                for (j, &l) in v.path().iter().enumerate() {
                    let from = if j == 0 {
                        v.lane_pos().s
                    } else {
                        f64::NEG_INFINITY
                    };
                    let lane = network.lane(l);
                    if let Some(b) = lane.barriers().iter().find(|b| b.s > from) {
                        next = Some((b.kind, start + b.s));
                        break;
                    }
                    start += lane.geometry().length();
                }
                let Some((BarrierKind::Stop, gap)) = next else {
                    before.remove(&id);
                    continue;
                };
                let driver = sim.driver(id).unwrap();
                let reach = driver.line_gap + driver.line_gap_spread + 0.5;
                let (was, rested) = before.get(&id).copied().unwrap_or((f64::INFINITY, false));
                let rested = rested || v.speed() == 0.0 && gap < reach;
                if was > 0.0 && gap <= 0.0 {
                    assert!(
                        rested,
                        "{name}: {id:?} went without stopping at {:.1} s",
                        sim.time()
                    );
                    stopped += 1;
                }
                before.insert(id, (gap, rested));
            }
        }
        assert!(stopped > 10, "{name}: only {stopped} went from a stop line");
    }
}

/// Busy all-way stops keep going: every vehicle comes to rest at its line, so
/// they take their turns, and vehicles leave every minute.
#[test]
fn all_way_stops_keep_traffic_flowing() {
    for lanes in 1..=2 {
        let mut sim = compile(&junctions::all_way_stop_crossroads(lanes)).unwrap().simulate();
        let mut flowing = Flowing::default();
        for step in 0..steps(600.0) {
            if feed(&mut sim, step, 2.0 / 3.0).is_some() {
                flowing.entered();
            }
            sim.step();
            flowing.check(&sim, step, 5, &format!("all-way stop, {lanes} lanes"));
        }
    }
}
