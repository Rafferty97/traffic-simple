//! Passing at forks inside a junction: two turns from one lane into both
//! lanes of a road, a car held on one and another taking the other.

use traffic_network::compile;
use traffic_sim::{Driver, Placement, Route, VehicleSpec};

mod common;
use common::junctions::{Control, junction};

#[test]
fn a_car_taking_the_wider_turn_never_touches_one_held_on_the_tighter_beside_it() {
    // A square crossroads of two lanes each way: from the east, its kerb lane
    // turns left into both lanes of the road to the south.
    let (net, roads) = junction(
        [2, 2],
        std::f64::consts::FRAC_PI_2,
        [true; 4],
        Control::None,
    );
    let [east, south] = [roads[0].unwrap(), roads[3].unwrap()];
    let c = compile(&net).unwrap();
    let sim_net = c.sim_network();
    // Lanes coming in are its forward ones, inner then kerb; going out, its
    // reverse ones.
    let kerb_in = *c.lanes(east, 1).last().unwrap();
    // Its turns into the south road's lanes out, the tighter into its kerb lane.
    let into = |lane: usize| {
        let out = c.lanes(south, lane)[0];
        let turns = sim_net.lane(kerb_in).successors();
        *turns.iter().find(|&&t| sim_net.lane(t).successors() == [out]).expect("a turn")
    };
    let (_, kerb) = (into(2), into(3));
    let length = sim_net.lane(kerb).geometry().length();
    for k in 1..8 {
        let s = length * k as f64 / 8.0;
        let mut sim = c.simulate();
        let [to_kerb, to_outer] = [3, 2].map(|l| sim.add_destination(&c.lanes(south, l)));
        let held = Placement { lane: kerb, s, speed: 0.0, route: Route::to(to_kerb) };
        let held = sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, held);
        sim.hold(held);
        let at = c.place(east, 1, 200.0, 10.0).unwrap();
        let behind = sim.insert(
            VehicleSpec::PASSENGER_CAR,
            Driver::DEFAULT,
            Placement { route: Route::to(to_outer), ..at },
        );
        while sim.time() < 40.0 {
            sim.step();
            let Some(follower) = sim.get(behind) else {
                break;
            };
            let leader = sim.get(held).unwrap();
            assert!(
                !common::overlap(follower.corners(), leader.corners()),
                "held {s:.1} m along, they touch at {:.2} s, the follower on {:?}",
                sim.time(),
                follower.lane()
            );
        }
    }
}

#[test]
fn a_car_taking_the_wider_turn_never_touches_one_queued_on_the_tighter_beside_it() {
    // As above, the car on the tighter turn driven in and queued there behind
    // one held just into the south road's kerb lane, its body as the turn
    // leaves it, and the other coming in behind at its own time.
    let (net, roads) = junction(
        [2, 2],
        std::f64::consts::FRAC_PI_2,
        [true; 4],
        Control::None,
    );
    let [east, south] = [roads[0].unwrap(), roads[3].unwrap()];
    let c = compile(&net).unwrap();
    for b in 0..=60 {
        let blocked = 1.0 + 0.1 * b as f64;
        for delay in [0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0] {
            let mut sim = c.simulate();
            let [to_kerb, to_outer] = [3, 2].map(|l| sim.add_destination(&c.lanes(south, l)));
            let out = c.lanes(south, 3)[0];
            let block = Placement { lane: out, s: blocked, speed: 0.0, route: Route::to(to_kerb) };
            let block = sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, block);
            sim.hold(block);
            let at = c.place(east, 1, 230.0, 10.0).unwrap();
            let queued = Placement { route: Route::to(to_kerb), ..at };
            let queued = sim.insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, queued);
            let mut behind = None;
            while sim.time() < 60.0 {
                sim.step();
                let still = sim.get(queued).is_some_and(|v| v.speed() < 0.01);
                if behind.is_none() && still && sim.time() > 5.0 + delay {
                    let at = c.place(east, 1, 200.0, 10.4).unwrap();
                    let at = Placement { route: Route::to(to_outer), ..at };
                    behind = sim.try_insert(VehicleSpec::PASSENGER_CAR, Driver::DEFAULT, at).ok();
                }
                let (Some(id), Some(leader)) = (behind, sim.get(queued)) else {
                    continue;
                };
                let Some(follower) = sim.get(id) else { break };
                assert!(
                    !common::overlap(follower.corners(), leader.corners()),
                    "blocked {blocked:.1} m in, after {delay} s, they touch at {:.2} s",
                    sim.time()
                );
            }
        }
    }
}
