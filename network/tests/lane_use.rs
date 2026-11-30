//! Lanes allowing only some vehicle classes: tram tracks down the middle of a
//! road through a crossroads, with cars beside them.

use traffic_network::{Compiled, Network, Path, Road, RoadId, RoadLane, compile, kmh};
use traffic_sim::{Classes, LaneId, Placement, Route, Side, VehicleSpec};

mod common;
use common::out;
use common::traffic::{Uniform, steps, try_car};

/// A crossroads of four roads 150 m long, each starting 12 m from its centre,
/// traffic keeping left. The east and west roads have a car lane each way by
/// the kerb and a tram track each way inside it, trams alone allowed on the
/// tracks; the north and south roads one car lane each way. Each car lane
/// coming in turns left, goes straight on and turns right, into the car lanes
/// out; each track goes straight on into the track across. Returns the network
/// and its roads, east, north, west and south.
fn tram_crossroads() -> (Network, [RoadId; 4]) {
    let mut net = Network::new(Side::Left);
    let roads = [0, 1, 2, 3].map(|k| {
        let (forward, reverse) = match k % 2 {
            // Going out on the left of the path, coming in on its right: each
            // way, the car lane by the kerb and the track inside it.
            0 => (
                vec![
                    RoadLane::new(5.25, 3.5),
                    RoadLane::new(1.75, 3.5).allowing(Classes::TRAMS),
                ],
                vec![
                    RoadLane::new(-5.25, 3.5),
                    RoadLane::new(-1.75, 3.5).allowing(Classes::TRAMS),
                ],
            ),
            _ => (
                vec![RoadLane::new(1.75, 3.5)],
                vec![RoadLane::new(-1.75, 3.5)],
            ),
        };
        net.add_road(Road {
            path: Path::new(12.0 * out(k)).line_to(162.0 * out(k)),
            speed_limit: kmh(50.0),
            skew: Default::default(),
            forward,
            reverse,
        })
    });
    let x = net.add_intersection(roads.to_vec());
    // The exits as a driver coming in sees them, from the road on its left
    // clockwise, each road's from its kerb lane: from the east or west, the
    // road on the left's lane, the car lane and track across, then the road
    // on the right's lane; from the north or south, the car lane and track
    // on the left, the lane across, then the car lane and track on the right.
    for (k, &road) in roads.iter().enumerate() {
        let lanes = match k % 2 {
            0 => vec![vec![0, 1, 3], vec![2]],
            _ => vec![vec![0, 2, 3]],
        };
        net.intersection_mut(x).add_lanes(road, lanes);
    }
    (net, roads)
}

/// The lanes of the east and west roads' tracks, and those through the
/// crossroads between them.
fn tracks(c: &Compiled, roads: [RoadId; 4]) -> Vec<LaneId> {
    let mut tracks: Vec<LaneId> = [roads[0], roads[2]]
        .into_iter()
        .flat_map(|road| [1, 3].map(|lane| c.lanes(road, lane).to_vec()))
        .flatten()
        .collect();
    let through: Vec<LaneId> = (tracks.iter())
        .flat_map(|&lane| c.sim_network().lane(lane).successors().to_vec())
        .collect();
    tracks.extend(through);
    tracks
}

#[test]
fn tracks_and_the_ways_through_between_them_allow_trams_alone() {
    let (net, roads) = tram_crossroads();
    let c = compile(&net).unwrap();
    let tracks = tracks(&c, roads);
    // Four pieces of track on the roads, and a way through each way.
    assert_eq!(tracks.len(), 6);
    for (id, lane) in c.sim_network().lanes() {
        let allows = match tracks.contains(&id) {
            true => Classes::TRAMS,
            false => Classes::ALL_BUT_TRAMS,
        };
        assert_eq!(lane.allows(), allows, "{id:?}");
    }
}

#[test]
fn a_connection_no_class_may_use_fails_to_compile() {
    let (mut net, roads) = tram_crossroads();
    let x = traffic_network::IntersectionId(0);
    // The north road's car lane in, turning right into the west road's track
    // too.
    net.intersection_mut(x).add_lanes(roads[1], vec![vec![4]]);
    let error = compile(&net).unwrap_err().to_string();
    assert!(error.contains("no class may use both"), "{error}");
}

#[test]
fn cars_keep_off_the_tracks_and_trams_keep_to_them() {
    let (net, roads) = tram_crossroads();
    let c = compile(&net).unwrap();
    let tracks = tracks(&c, roads);
    let mut sim = c.simulate();
    let entries: Vec<LaneId> = common::traffic::entries(&sim);
    let (track_entries, car_entries): (Vec<LaneId>, Vec<LaneId>) =
        entries.iter().partition(|lane| tracks.contains(lane));
    assert_eq!((track_entries.len(), car_entries.len()), (2, 4));
    let mut uniform = Uniform::new(7);
    let (mut cars, mut trams) = (0, 0);
    for step in 0..steps(600.0) {
        // A car every second into a random car lane, drivers varied so that
        // some want to pass others, beside the tracks too.
        if step.is_multiple_of(steps(1.0)) {
            let entry = car_entries[uniform.pick(car_entries.len())];
            let driver = uniform.driver(step);
            cars += usize::from(try_car(&mut sim, entry, driver, Route::random(step)).is_some());
        }
        // A tram every half a minute each way.
        if step.is_multiple_of(steps(30.0)) {
            for &lane in &track_entries {
                let at = Placement { lane, s: 5.0, speed: kmh(40.0), route: Route::random(step) };
                let driver = uniform.driver(step);
                trams += usize::from(sim.try_insert(VehicleSpec::tram(), driver, at).is_ok());
            }
        }
        sim.step();
        for (id, v) in sim.vehicles() {
            let class = v.spec().class;
            for &lane in v.path() {
                assert!(
                    sim.network().lane(lane).allows().contains(class),
                    "{id:?}, a {class:?}, has {lane:?} on its path at step {step}"
                );
            }
        }
        if let Some(collision) = common::collision(&sim) {
            panic!("{collision} at step {step}");
        }
    }
    // The crossroads, uncontrolled, takes about half the cars sent; with the
    // tracks open to them, the first is on one within 20 s.
    assert!(cars > 200 && trams > 30, "{cars} cars and {trams} trams");
}

#[test]
fn neither_cars_nor_trams_are_inserted_where_they_may_not_go() {
    let (net, roads) = tram_crossroads();
    let c = compile(&net).unwrap();
    let mut sim = c.simulate();
    let (track, car_lane) = (c.lanes(roads[0], 3)[0], c.lanes(roads[0], 2)[0]);
    let mut uniform = Uniform::new(1);
    assert!(try_car(&mut sim, track, uniform.driver(1), Route::default()).is_none());
    let at = Placement { lane: car_lane, s: 5.0, speed: 0.0, route: Route::default() };
    assert!(sim.try_insert(VehicleSpec::tram(), uniform.driver(2), at).is_err());
}
