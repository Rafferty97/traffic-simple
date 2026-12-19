//! Passing a vehicle on a branch beside one's own: at many forks of bends of
//! every radius and either way, a car held on one branch and another coming up
//! the other, the second passes the first wherever it has room beyond the pass
//! check's allowance, only where it can, and the two never touch.

use glam::DVec2;
use traffic_sim::{Lane, Placement, Route, SimNetwork, Simulation, passing_allowance};

mod common;
use common::lane_id;
use common::{car, driver, overlap};

const LIMIT: f64 = 14.0;

/// SplitMix64, so every fork is the same each run.
fn uniforms(seed: u64) -> impl FnMut() -> f64 {
    let mut state = seed;
    move || {
        state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// A branch from the origin heading east: a bend of `curvature`, positive to
/// the left, through `angle`, sampled every 10° at most, then 30 m straight.
fn branch(curvature: f64, angle: f64) -> Vec<DVec2> {
    let mut points = vec![DVec2::ZERO];
    let (mut at, mut heading) = (DVec2::ZERO, 0.0f64);
    let steps = (angle.abs() / 10f64.to_radians()).ceil().max(1.0) as usize;
    let length = if curvature == 0.0 {
        20.0
    } else {
        angle.abs() / curvature.abs()
    };
    for _ in 0..steps {
        let step = length / steps as f64;
        // Along the chord of each step of the arc.
        let turn = curvature * step;
        at += step * DVec2::from_angle(heading + 0.5 * turn);
        heading += turn;
        points.push(at);
    }
    points.push(at + 30.0 * DVec2::from_angle(heading));
    points
}

/// A lane from 60 m west of the origin forking there into two branches, each
/// as [`branch`] has it: lanes 0, then 1 and 2.
fn fork(a: (f64, f64), b: (f64, f64)) -> SimNetwork {
    let road = common::alone();
    let lane = |points: &[DVec2]| Lane::new(points, 3.5, LIMIT, road).unwrap();
    let mut net = SimNetwork::new();
    net.add_lanes(
        vec![
            lane(&[DVec2::new(-60.0, 0.0), DVec2::ZERO]),
            lane(&branch(a.0, a.1)),
            lane(&branch(b.0, b.1)),
        ]
        .into_iter(),
    );
    net.connect(lane_id(0), lane_id(1));
    net.connect(lane_id(0), lane_id(2));
    net
}

/// A bend: a radius from 6 m to 200 m, either way, or straight, and how far it
/// turns, up to 90°.
fn bend(uniform: &mut impl FnMut() -> f64) -> (f64, f64) {
    let radius = 6.0 * (200.0f64 / 6.0).powf(uniform());
    let curvature = match uniform() {
        u if u < 0.2 => 0.0,
        u if u < 0.6 => 1.0 / radius,
        _ => -1.0 / radius,
    };
    (curvature, 90f64.to_radians() * uniform())
}

/// How far apart two convex bodies, given by their corners, are: nothing if
/// they overlap, otherwise the least distance from a corner of one to a side
/// of the other.
fn apart(a: [DVec2; 4], b: [DVec2; 4]) -> f64 {
    if overlap(a, b) {
        return 0.0;
    }
    let to_side = |p: DVec2, (q, r): (DVec2, DVec2)| {
        let along = ((p - q).dot(r - q) / (r - q).length_squared()).clamp(0.0, 1.0);
        p.distance(q + along * (r - q))
    };
    let sides = |c: [DVec2; 4]| (0..4).map(move |k| (c[k], c[(k + 1) % 4]));
    let from = |x: [DVec2; 4], y: [DVec2; 4]| {
        x.iter()
            .flat_map(|&p| sides(y).map(move |side| to_side(p, side)))
            .fold(f64::MAX, f64::min)
    };
    from(a, b).min(from(b, a))
}

/// One fork's run, from `seed`: the branches, where the car is held, how far
/// the other would have cleared it driving past alone, and whether it passed
/// it with the car there, asserting they never touch.
struct Run {
    branches: [(f64, f64); 2],
    held: f64,
    room: f64,
    passed: bool,
    allowance: f64,
    /// Whether the pass check decides it: the held car's record on the other
    /// branch, if it has one, is diverging. A converging one, where the
    /// branches come back together, is followed, as classification has it.
    checked: bool,
}

fn run(seed: u64) -> Run {
    let mut uniform = uniforms(seed);
    let (a, b) = (bend(&mut uniform), bend(&mut uniform));
    let net = fork(a, b);
    let length = net.lane(lane_id(1)).geometry().length();
    let branch_b = net.lane(lane_id(2)).geometry();
    // The most the pass check may hold back beyond what it clears by.
    let allowance = passing_allowance(&car(), branch_b.peak_curvature(0.0, branch_b.length()));
    let s = 2.0 + (length - 10.0) * uniform();
    let held_at = Placement { lane: lane_id(1), s, speed: 0.0, route: Route::random(0) };
    let behind_at = Placement {
        lane: lane_id(0),
        s: 20.0,
        speed: 8.0,
        route: Route::random(0),
    };
    // Driven past alone, how near it comes to where the car would be.
    let mut alone: Simulation = common::sim(net.clone());
    let to_b = alone.add_destination(&[lane_id(2)]);
    let held = alone.insert(car(), driver(), held_at);
    let body = alone.get(held).unwrap().corners();
    alone.remove(held);
    let behind = Placement { route: Route::to(to_b), ..behind_at };
    let behind = alone.insert(car(), driver(), behind);
    let mut room = f64::MAX;
    while alone.time() < 25.0 {
        alone.step();
        let Some(v) = alone.get(behind) else { break };
        room = room.min(apart(v.corners(), body));
    }
    // With it there.
    let mut sim: Simulation = common::sim(net);
    let [to_a, to_b] = [1, 2].map(|l| sim.add_destination(&[lane_id(l)]));
    let held = sim.insert(
        car(),
        driver(),
        Placement { route: Route::to(to_a), ..held_at },
    );
    sim.hold(held);
    let behind = sim.insert(
        car(),
        driver(),
        Placement { route: Route::to(to_b), ..behind_at },
    );
    let mut checked = true;
    while sim.time() < 25.0 {
        sim.step();
        let Some(follower) = sim.get(behind) else {
            break;
        };
        let leader = sim.get(held).unwrap();
        assert!(
            !overlap(follower.corners(), leader.corners()),
            "seed {seed}: they touch at {:.2} s, branches {a:?} and {b:?}, held {s:.1} m along",
            sim.time()
        );
        let record = sim.occupants(lane_id(2)).iter().find(|o| o.id == held);
        checked &= record.is_none_or(|o| o.lateral.is_diverging());
    }
    // Gone, or well along its branch.
    let passed = sim
        .get(behind)
        .is_none_or(|v| v.lane() == lane_id(2) && v.lane_pos().s > s + 8.0);
    Run { branches: [a, b], held: s, room, passed, allowance, checked }
}

/// How much more room than its allowance the pass check may still refuse, in
/// meters: for measuring room between steps and as bodies rather than across
/// lanes.
const MEASURING: f64 = 0.1;

#[test]
fn a_car_passes_one_held_on_the_branch_beside_it_only_where_it_can() {
    let runs: Vec<Run> = (0..200).map(run).collect();
    // Most forks part soon enough to pass, if not all.
    let passed = runs.iter().filter(|r| r.passed).count();
    assert!(
        passed > runs.len() / 3,
        "only {passed} of {} passed",
        runs.len()
    );
}

#[test]
fn a_car_passes_one_held_beside_it_wherever_it_would_clear_it_by_more_than_its_allowance() {
    let runs: Vec<Run> = (0..200).map(run).collect();
    // Enough the pass check decides to say something.
    let checked = runs.iter().filter(|r| r.checked).count();
    assert!(checked > runs.len() / 2, "only {checked} checked");
    for (seed, r) in runs.iter().enumerate() {
        assert!(
            r.passed || !r.checked || r.room <= r.allowance + MEASURING,
            "seed {seed}: it would have cleared it by {:.2} m, its allowance {:.2} m, but didn't pass; branches {:?}, held {:.1} m along",
            r.room,
            r.allowance,
            r.branches,
            r.held
        );
    }
}

#[test]
fn a_car_turning_wide_of_one_held_on_the_tighter_turn_beside_it_never_touches_it() {
    // Two left turns from one lane into two lanes side by side, of radius
    // 10 m and 14 m, as a kerb lane turns into both lanes of a road: a car
    // held along the tighter one, on the inside of the other's turn, and
    // another taking the wider, its lane bending toward it.
    let quarter = std::f64::consts::FRAC_PI_2;
    for s in [2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0] {
        let net = fork((1.0 / 10.0, quarter), (1.0 / 14.0, quarter));
        let mut sim: Simulation = common::sim(net);
        let [to_a, to_b] = [1, 2].map(|l| sim.add_destination(&[lane_id(l)]));
        let held = Placement { lane: lane_id(1), s, speed: 0.0, route: Route::to(to_a) };
        let held = sim.insert(car(), driver(), held);
        sim.hold(held);
        let behind = Placement {
            lane: lane_id(0),
            s: 20.0,
            speed: 8.0,
            route: Route::to(to_b),
        };
        let behind = sim.insert(car(), driver(), behind);
        while sim.time() < 25.0 {
            sim.step();
            let Some(follower) = sim.get(behind) else {
                break;
            };
            let leader = sim.get(held).unwrap();
            assert!(
                !overlap(follower.corners(), leader.corners()),
                "held {s} m along, they touch at {:.2} s",
                sim.time()
            );
        }
    }
}
