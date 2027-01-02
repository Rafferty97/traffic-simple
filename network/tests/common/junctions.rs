//! Busy junctions for the stress tests, as the old crate's scenarios had them:
//! crossroads, square and oblique, signalised, by priority and all-way stops,
//! T-junctions, and grids of crossroads. Driving on the left throughout.
#![allow(
    dead_code,
    reason = "shared by several test and benchmark crates, each using some of it"
)]

use std::f64::consts::{FRAC_PI_2, PI};

use glam::DVec2;
use traffic_network::{
    Bay, ConnectionId, Direction, Hook, Intersection, Leads, Network, Path, Phase, Road, RoadId,
    RoadLane, Sign, Skew, Timing,
};
use traffic_sim::{Classes, Side};

const WIDTH: f64 = 3.5;

/// How far each road of a lone junction reaches from its centre, in meters:
/// room for long queues, and plenty of vehicles at once.
const ARM: f64 = 300.0;

/// How far each road ends beyond where its lanes clear the road it meets, in
/// meters.
const ROOM: f64 = 6.0;

/// How far turns right run straight on into a junction before turning, in
/// meters, as drivers pull in to wait for a gap.
const RIGHT_TURN_STRAIGHT: f64 = 3.0;

/// How far the roads out from the edge of a [`grid`] reach, in meters.
const GRID_ARM: f64 = 200.0;

/// How long each signal phase of a lone junction lasts, in seconds.
const PHASE: f64 = 30.0;

/// One way into a junction: its road and how many lanes it has each way.
#[derive(Clone, Copy)]
struct Way {
    road: RoadId,
    lanes: usize,
}

/// A way's connections, by which way they turn.
#[derive(Clone, Default)]
struct Turns {
    left: Vec<ConnectionId>,
    straight: Vec<ConnectionId>,
    right: Vec<ConnectionId>,
}

impl Turns {
    fn all(&self) -> Vec<ConnectionId> {
        [&self.left[..], &self.straight, &self.right].concat()
    }

    fn near(&self) -> Vec<ConnectionId> {
        [&self.left[..], &self.straight].concat()
    }
}

/// How a lone junction is controlled.
#[derive(Clone, Copy)]
pub(crate) enum Control {
    /// None but the junction itself.
    None,
    /// A fixed-time plan: the first road's ways green every way, then the
    /// second's, its turns right filtering through gaps in the oncoming
    /// traffic.
    Signals,
    /// As [`Control::Signals`], turns left allowed on red.
    SignalsTurningOnRed,
    /// The first road has priority, and the second has the sign.
    Priority(Sign),
    /// Stop signs on every way, all at one level.
    AllWayStop,
}

/// A junction of two two-way roads crossing at `angle`, the second
/// counterclockwise from the first, the first with `lanes[0]` lanes each way
/// and the second `lanes[1]`, with the arms `present` says: the first road's
/// east, the second's far end, the first's west and the second's near end,
/// counterclockwise. Each arm's road runs in toward the centre, so its forward
/// lanes come in, and ends [`ROOM`] clear of the other road, its end cut along
/// it. Every lane coming in goes straight on to the lane at the same place
/// across; the kerb lane turns left too, and the lane by the centre line right,
/// into every lane of the road it turns into, or as many as it has, nearest the
/// side it turns toward. Returns the network and the arms' roads.
pub(crate) fn junction(
    lanes: [usize; 2],
    angle: f64,
    present: [bool; 4],
    control: Control,
) -> (Network, Vec<Option<RoadId>>) {
    junction_turning(lanes, angle, present, control, false)
}

/// As [`junction`]. With `dual`, two lanes turn right from each way with
/// two or more, into a road with two or more: the lane by the centre line,
/// which then only turns, and the lane beside it, which goes straight on
/// too, each into the lane at its place across, side by side all the way
/// round.
pub(crate) fn junction_turning(
    lanes: [usize; 2],
    angle: f64,
    present: [bool; 4],
    control: Control,
    dual: bool,
) -> (Network, Vec<Option<RoadId>>) {
    let mut net = Network::new(Side::Left);
    let lanes_of = |k: usize| lanes[k % 2];
    let from = [0.0, angle, PI, PI + angle];
    let roads: Vec<Option<RoadId>> = (0..4)
        .map(|k| {
            let across = lanes_of(k + 1) as f64 * WIDTH;
            let half = (across + ROOM) / angle.sin();
            let other = from[(k + 1) % 4];
            present[k].then(|| net.add_road(arm(from[k], half, ARM, lanes_of(k), Some(other))))
        })
        .collect();
    let ways: [Option<Way>; 4] =
        std::array::from_fn(|k| roads[k].map(|road| Way { road, lanes: lanes_of(k) }));
    let x = net.add_intersection(roads.iter().flatten().copied().collect());
    let turns = connect(net.intersection_mut(x), &ways, dual);
    let x = net.intersection_mut(x);
    match control {
        Control::None => {}
        Control::Signals => signals(x, &turns, [PHASE; 2]),
        Control::SignalsTurningOnRed => {
            signals(x, &turns, [PHASE; 2]);
            x.turn_on_red(turns.iter().flatten().flat_map(|t| t.left.clone()).collect());
        }
        Control::Priority(sign) => priority(x, &turns, sign),
        Control::AllWayStop => {
            let every: Vec<_> = turns.iter().flatten().flat_map(Turns::all).collect();
            x.sign(every, Sign::Stop);
        }
    }
    (net, roads)
}

/// A road of `lanes` lanes each way running in toward a junction's centre from
/// `length` + `half` out at `from`, counterclockwise from east, to `half` out,
/// its end cut parallel to a road running at `other`, if any.
fn arm(from: f64, half: f64, length: f64, lanes: usize, other: Option<f64>) -> Road {
    let out = DVec2::from_angle(from);
    // Its end's line along the other road: the other road's angle less its
    // own and a right angle, within a quarter turn of square.
    let heading = from + PI;
    let skew = other.map_or(0.0, |other| (other - heading).rem_euclid(PI) - FRAC_PI_2);
    Road {
        path: Path::new((half + length) * out).line_to(half * out),
        speed_limit: SPEED,
        skew: Skew { start: 0.0, end: skew },
        buffers: vec![],
        forward: two_way(lanes, 1.0),
        reverse: two_way(lanes, -1.0),
    }
}

/// The speed limit everywhere: 50 km/h.
pub(crate) const SPEED: f64 = 50.0 / 3.6;

/// `n` lanes one way, from the centre line outward, on its left (`side` 1)
/// or right (-1).
fn two_way(n: usize, side: f64) -> Vec<RoadLane> {
    (0..n).map(|i| RoadLane::new(side * WIDTH * (i as f64 + 0.5), WIDTH)).collect()
}

/// Connects `ways`, counterclockwise, any missing, at intersection `x` (see
/// [`junction`]), each turn right running [`RIGHT_TURN_STRAIGHT`] on before it
/// turns: each way's connections, by how they turn. With `dual`, two lanes
/// turn right where there are two to turn from and into (see
/// [`junction_turning`]).
fn connect(x: &mut Intersection, ways: &[Option<Way>; 4], dual: bool) -> [Option<Turns>; 4] {
    let mut out: [Option<Turns>; 4] = Default::default();
    for (k, way) in ways.iter().enumerate() {
        let Some(way) = way else { continue };
        // Exits are numbered from the left round, driving on the left: the
        // road to the left, straight on, then to the right, each from its kerb
        // lane, as `add_lanes` has them.
        let [left, straight, right] = [3, 2, 1].map(|d| ways[(k + d) % 4]);
        let count = |w: Option<Way>| w.map_or(0, |w| w.lanes);
        let (straight_base, right_base) = (count(left), count(left) + count(straight));
        let n = way.lanes;
        // Each lane coming in, from the kerb, its exits and how each turns.
        let mut to: Vec<Vec<(usize, u8)>> = vec![Vec::new(); n];
        if let Some(left) = left {
            for exit in 0..left.lanes.min(n) {
                to[0].push((exit, 0));
            }
        }
        let dual = dual && n >= 2 && right.is_some_and(|right| right.lanes >= 2);
        if let Some(straight) = straight {
            // From the centre line outward, `i`, to the same place across:
            // not from the lane by the centre line, where it only turns.
            for i in usize::from(dual)..n.min(straight.lanes) {
                to[n - 1 - i].push((straight_base + straight.lanes - 1 - i, 1));
            }
        }
        if let Some(right) = right {
            if dual {
                for i in 0..2 {
                    to[n - 1 - i].push((right_base + right.lanes - 1 - i, 2));
                }
            } else {
                for i in 0..right.lanes.min(n) {
                    to[n - 1].push((right_base + right.lanes - 1 - i, 2));
                }
            }
        }
        let exits = to.iter().map(|t| t.iter().map(|&(e, _)| e).collect()).collect();
        let made = x.add_lanes(way.road, exits);
        let mut turns = Turns::default();
        for (lane, ids) in to.iter().zip(made) {
            for (&(_, kind), id) in lane.iter().zip(ids) {
                match kind {
                    0 => turns.left.push(id),
                    1 => turns.straight.push(id),
                    _ => turns.right.push(id),
                }
            }
        }
        out[k] = Some(turns);
    }
    let rights: Vec<_> = out.iter().flatten().flat_map(|t| t.right.clone()).collect();
    x.shape(
        rights,
        Leads { lead_in: RIGHT_TURN_STRAIGHT, ..Leads::default() },
    );
    out
}

/// A fixed-time plan for a crossroads' `turns`, counterclockwise: the first
/// and third ways green for `durations[0]`, every way, then the second and
/// fourth for `durations[1]`, turns right filtering through gaps in the
/// oncoming traffic.
fn signals(x: &mut Intersection, turns: &[Option<Turns>; 4], durations: [f64; 2]) {
    let auto = Timing::AUTO;
    let phases = [0, 1]
        .map(|k| {
            let [a, b] = [&turns[k], &turns[k + 2]].map(|t| t.clone().unwrap_or_default());
            x.unprotected(a.right.clone(), b.near());
            x.unprotected(b.right.clone(), a.near());
            let through = x.movement([a.near(), b.near()].concat(), auto, auto);
            let filter = x.movement([a.right, b.right].concat(), auto, auto);
            Phase { green: vec![through, filter], duration: durations[k] }
        })
        .to_vec();
    x.signals(phases);
}

/// Priority for the first road, the first and third ways, and `sign` on the
/// second's, as the old crate derived it: going straight on or left from the
/// priority road first, then turning right from it, then going straight on or
/// left from the other, then turning right from it; and the priority road's
/// turns right waiting inside for gaps in its oncoming traffic.
fn priority(x: &mut Intersection, turns: &[Option<Turns>; 4], sign: Sign) {
    for (k, t) in turns.iter().enumerate() {
        let Some(t) = t else { continue };
        let major = k % 2 == 0;
        x.priority(t.near(), if major { 3 } else { 1 });
        x.priority(t.right.clone(), if major { 2 } else { 0 });
        if major {
            if let Some(oncoming) = &turns[(k + 2) % 4] {
                x.unprotected(t.right.clone(), oncoming.near());
            }
        } else {
            x.sign(t.all(), sign);
        }
    }
}

/// A square crossroads of three lanes each way, two of them turning right
/// side by side (see [`junction_turning`]), controlled as `control` says.
pub(crate) fn dual_right_turn_crossroads(control: Control) -> Network {
    junction_turning([3, 3], FRAC_PI_2, [true; 4], control, true).0
}

/// [`junction`]'s square crossroads, `lanes` each way, signalised.
pub(crate) fn signalised_crossroads(lanes: usize) -> Network {
    junction([lanes; 2], FRAC_PI_2, [true; 4], Control::Signals).0
}

/// As [`signalised_crossroads`], the roads crossing at `angle`.
pub(crate) fn signalised_oblique_crossroads(lanes: usize, angle: f64) -> Network {
    junction([lanes; 2], angle, [true; 4], Control::Signals).0
}

/// As [`signalised_crossroads`], turns left allowed on red.
pub(crate) fn signalised_crossroads_turn_on_red(lanes: usize) -> Network {
    junction(
        [lanes; 2],
        FRAC_PI_2,
        [true; 4],
        Control::SignalsTurningOnRed,
    )
    .0
}

/// As [`signalised_crossroads`], a keep-clear zone across the lanes coming in
/// from the west, 45 to 60 m back from the end of the road.
pub(crate) fn signalised_crossroads_keep_clear(lanes: usize) -> Network {
    let (mut net, roads) = junction([lanes; 2], FRAC_PI_2, [true; 4], Control::Signals);
    let west = roads[2].unwrap();
    let length = net.roads()[west.index()].path.length();
    net.keep_clear(west, length - 60.0, length - 45.0, Direction::Forward);
    net
}

/// [`junction`]'s square crossroads, an all-way stop, `lanes` each way.
pub(crate) fn all_way_stop_crossroads(lanes: usize) -> Network {
    junction([lanes; 2], FRAC_PI_2, [true; 4], Control::AllWayStop).0
}

/// [`junction`]'s square crossroads by priority, the east–west road with
/// `lanes[0]` lanes each way having it and the other `sign`.
pub(crate) fn priority_crossroads(lanes: [usize; 2], sign: Sign) -> Network {
    junction(lanes, FRAC_PI_2, [true; 4], Control::Priority(sign)).0
}

/// As [`priority_crossroads`], without the north arm: a T-junction.
pub(crate) fn priority_t_junction(lanes: [usize; 2], sign: Sign) -> Network {
    junction(
        lanes,
        FRAC_PI_2,
        [true, false, true, true],
        Control::Priority(sign),
    )
    .0
}

/// The phases' durations of the `k`th signalised crossroads of a [`grid`]: each
/// 30 s give or take up to 5 s, in whole seconds, the same for the same `k`.
/// Their cycles differ, so neighbouring crossroads drift in and out of step
/// rather than changing together.
fn phase_durations(k: u64) -> [f64; 2] {
    // SplitMix64's finaliser, as a hash of `k`.
    let mut z = k.wrapping_add(1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    [z % 11, (z >> 32) % 11].map(|d| 25.0 + d as f64)
}

/// A grid of `columns` by `rows` square crossroads, `spacing` meters apart,
/// joined by two-way roads of `lanes` lanes each way, with a road
/// [`GRID_ARM`] long out from each crossroads on its edge. The crossroads
/// alternate as a chessboard does, from the south-west corner: signalised,
/// each phase 25 to 35 s, varying from one to the next, so they don't change
/// in step; and by priority, the east–west road having it and the
/// north–south one giving way. Each is connected as [`junction`] connects a
/// lone crossroads.
pub(crate) fn grid(columns: usize, rows: usize, lanes: usize, spacing: f64) -> Network {
    let half = lanes as f64 * WIDTH + ROOM;
    assert!(spacing > 2.0 * half, "the crossroads overlap");
    let mut net = Network::new(Side::Left);
    let centre = |i: usize, j: usize| DVec2::new(i as f64, j as f64) * spacing;
    let link = spacing - 2.0 * half;
    // The roads between neighbouring crossroads, east from each with one to
    // its east, and north from each with one to its north.
    let between = |from: DVec2, dir: DVec2| Road {
        path: Path::new(from + half * dir).line_to(from + (half + link) * dir),
        speed_limit: SPEED,
        skew: Skew::default(),
        buffers: vec![],
        forward: two_way(lanes, 1.0),
        reverse: two_way(lanes, -1.0),
    };
    let mut east = vec![vec![None; rows]; columns];
    let mut north = vec![vec![None; rows]; columns];
    for i in 0..columns {
        for j in 0..rows {
            if i + 1 < columns {
                east[i][j] = Some(net.add_road(between(centre(i, j), DVec2::X)));
            }
            if j + 1 < rows {
                north[i][j] = Some(net.add_road(between(centre(i, j), DVec2::Y)));
            }
        }
    }
    for j in 0..rows {
        for i in 0..columns {
            let c = centre(i, j);
            // Its ways counterclockwise, from the east: a road between it and
            // a neighbour, or one out from the edge, ending at it.
            let mut edge = |k: usize| {
                let from = k as f64 * FRAC_PI_2;
                let mut road = arm(from, half, GRID_ARM, lanes, None);
                road.path = Path::new(c + (half + GRID_ARM) * DVec2::from_angle(from))
                    .line_to(c + half * DVec2::from_angle(from));
                net.add_road(road)
            };
            let roads = [
                if i + 1 < columns {
                    east[i][j].unwrap()
                } else {
                    edge(0)
                },
                if j + 1 < rows {
                    north[i][j].unwrap()
                } else {
                    edge(1)
                },
                if i > 0 {
                    east[i - 1][j].unwrap()
                } else {
                    edge(2)
                },
                if j > 0 {
                    north[i][j - 1].unwrap()
                } else {
                    edge(3)
                },
            ];
            let ways = roads.map(|road| Some(Way { road, lanes }));
            let x = net.add_intersection(roads.to_vec());
            let turns = connect(net.intersection_mut(x), &ways, false);
            let x = net.intersection_mut(x);
            match (i + j) % 2 {
                0 => signals(x, &turns, phase_durations(x_index(i, j, columns))),
                _ => priority(x, &turns, Sign::GiveWay),
            }
        }
    }
    net
}

/// The index of crossroads (`i`, `j`) of a grid `columns` wide, as it is
/// added, row by row.
fn x_index(i: usize, j: usize, columns: usize) -> u64 {
    (j * columns + i) as u64
}

/// How far each road of [`hook_crossroads`] starts from its centre, in meters:
/// room for a hook turner to slide over into its bay and wait there, in front
/// of the road on its near side.
const HOOK_MOUTH: f64 = 15.0;

/// Half the room down the middle of each road of [`hook_crossroads`] left for
/// tram tracks, in meters.
const TRAM_ROOM: f64 = 5.0;

/// How far a tram track's centre is from its road's centre line, in meters,
/// and how wide it is: room for a tram, 2.67 m wide, and a little.
const TRAM_TRACK: [f64; 2] = [1.75, 3.0];

/// A Melbourne crossroads, after William and Collins Streets, made symmetric:
/// two two-way roads crossing square, one lane each way, with room down the
/// middle of each for tram tracks, empty. Each road runs out from the
/// crossroads, its forward lane going out and its reverse lane coming in, the
/// roads east, north, west and south. Each lane coming in turns left, goes
/// straight on, and turns right by a hook turn, into a bay 5.5 m toward the
/// near side, in the middle of the near-side road's mouth, from 12 m past its
/// stop line, clear by then of the left turn from the same lane in, its line
/// where a waiting car's front axle is 3 m short of the centreline of the lane
/// it turns into, as far as full lock reaches once it has crawled forward
/// steering to it. Signals: north–south going, its hook turns waiting for
/// east–west, then east–west, its hook turns waiting for north–south, each
/// 30 s. Returns the network and its roads.
pub(crate) fn hook_crossroads() -> (Network, [RoadId; 4]) {
    hook_crossroads_with(false)
}

/// As [`hook_crossroads`], and, if `trams`, a tram track each way down the
/// middle of each road, for trams alone, its forward lane 1 and its reverse
/// lane 3, the car lanes 0 and 2, each track going straight on through the
/// crossroads with its road's traffic.
pub(crate) fn hook_crossroads_with(trams: bool) -> (Network, [RoadId; 4]) {
    let mut net = Network::new(Side::Left);
    let offset = TRAM_ROOM + 0.5 * WIDTH;
    let [track, gauge] = TRAM_TRACK;
    let roads = [0, 1, 2, 3].map(|k| {
        let out = DVec2::from_angle(k as f64 * FRAC_PI_2);
        let lanes = |side: f64| {
            let car = RoadLane::new(side * offset, WIDTH);
            let tram = RoadLane::new(side * track, gauge).allowing(Classes::TRAMS);
            match trams {
                true => vec![car, tram],
                false => vec![car],
            }
        };
        net.add_road(Road {
            path: Path::new(HOOK_MOUTH * out).line_to((HOOK_MOUTH + ARM) * out),
            speed_limit: SPEED,
            skew: Skew::default(),
            buffers: vec![],
            forward: lanes(1.0),
            reverse: lanes(-1.0),
        })
    });
    let id = net.add_intersection(roads.to_vec());
    let x = net.intersection_mut(id);
    // From each, the exits from its left round, each road's from its kerb
    // lane: the road on its left, straight on, the road on its right, and its
    // own, a car lane each, and a track beside each if there are trams. The
    // car lane in turns left, goes straight on and turns right; the track
    // goes straight on.
    let per = if trams { 2 } else { 1 };
    let [mut left, mut straight, mut right, mut tracks]: [Vec<ConnectionId>; 4] =
        Default::default();
    for road in roads {
        let mut lanes = vec![vec![0, per, 2 * per]];
        if trams {
            lanes.push(vec![per + 1]);
        }
        let made = x.add_lanes(road, lanes);
        left.push(made[0][0]);
        straight.push(made[0][1]);
        right.push(made[0][2]);
        if trams {
            tracks.push(made[1][0]);
        }
    }
    let auto = Timing::AUTO;
    // East and west are roads 0 and 2, north and south 1 and 3.
    let of = |ways: &[ConnectionId], axis: usize| match ways.is_empty() {
        true => vec![],
        false => vec![ways[axis], ways[axis + 2]],
    };
    let movements = [0, 1].map(|axis| {
        let lanes = [
            of(&left, axis),
            of(&straight, axis),
            of(&right, axis),
            of(&tracks, axis),
        ]
        .concat();
        x.movement(lanes, auto, auto)
    });
    // The lane turned into is the other road's lane going out, `offset` from
    // its path; its centreline 3 m past a waiting car's front axle, and the
    // car's nose 0.9 m ahead of that, and its gap to the line a metre more.
    let to = HOOK_MOUTH + offset - 3.0 + 0.9 + 1.0;
    let bay = Bay { over: 5.5, from: 12.0, to };
    for axis in [0, 1] {
        x.hook(
            of(&right, axis),
            Hook { wait_for: movements[1 - axis], bay },
        );
    }
    x.signals(vec![
        Phase { green: vec![movements[1]], duration: 30.0 },
        Phase { green: vec![movements[0]], duration: 30.0 },
    ]);
    (net, roads)
}
