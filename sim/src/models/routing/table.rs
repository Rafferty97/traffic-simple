//! Route tables: for a destination, how long it takes to reach from the start
//! of every lane, and how far along each lane a vehicle can go and still reach
//! it with one, two, three or four lane changes (see "Destination" in
//! `docs/models/routing.md`): the old prototype's lane distances, as SUMO's
//! "best lanes" works out. Five numbers per lane per destination, 20 bytes:
//! about 0.5 ms and 200 KB a destination on the 16 by 16 city of 10,000
//! lanes.

use std::cmp::{Ordering, Reverse};
use std::collections::{BinaryHeap, HashMap};

use crate::class::VehicleClass;
use crate::models::driver::Driver;
use crate::motion::lateral::min_change_length;
use crate::network::{LaneId, Neighbor, PerLane, RoadId, Side, SimNetwork};
use crate::vehicle::VehicleSpec;

/// The most lane changes a table counts: a way that needs more counts as
/// needing this many.
pub(crate) const MAX_CHANGES: usize = 4;

/// How a route table counts time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Timing {
    /// By each road's time at its speed limits, and each lane's cost.
    SpeedLimits,
    /// Not at all: every way is as quick as any other.
    Timeless,
}

/// A destination's route table, by lane.
#[derive(Clone, Debug)]
pub(crate) struct Table {
    lanes: PerLane<Entry>,
}

/// What a route table says of one lane: its way, the quickest from its start
/// to the destination, and what is left if the way's first lane change is
/// missed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Entry {
    /// The way's time from the lane's start at the speed limits, in seconds:
    /// infinite if there is no way.
    pub time: f32,
    /// The way's deadlines: at `m − 1`, how far along the lane its `m`th
    /// lane change must be done by, in meters from the lane's start, beyond
    /// its end if that is on lanes after it, and infinite if the way needs no
    /// `m`th. Plain distances, with no room for a change taken off: whoever
    /// reads them takes its own (see [`Entry::latest`]).
    pub deadlines: [f32; MAX_CHANGES],
    /// The fallback's time: that of the quickest way left from the lane's
    /// start once the way's first lane change has been missed, in seconds.
    /// Infinite if there is none, and the way's own time if it needs no
    /// change.
    pub fallback: f32,
}

impl Entry {
    const NONE: Entry = Entry {
        time: f32::INFINITY,
        deadlines: [f32::INFINITY; MAX_CHANGES],
        fallback: f32::INFINITY,
    };

    /// Whether there is a way from the lane's start.
    pub(crate) fn way(&self) -> bool {
        self.time.is_finite()
    }

    /// How many lane changes the way needs.
    pub(crate) fn changes(&self) -> u32 {
        self.deadlines.iter().filter(|d| d.is_finite()).count() as u32
    }

    /// The furthest along the lane a vehicle can be and still start the
    /// first of the way's lane changes, each taking `room` and made one after
    /// another: infinite if it needs none.
    pub(crate) fn latest(&self, room: f64) -> f64 {
        latest(&self.deadlines.map(f64::from), room)
    }

    /// What missing the way's first lane change loses, in seconds: the
    /// fallback's time over the way's, infinite with no fallback.
    pub(crate) fn loss(&self) -> f64 {
        f64::from(self.fallback) - f64::from(self.time)
    }
}

/// The furthest along a lane the first of the lane changes with `deadlines`
/// can start, each taking `room`: the `m`th is done `m` rooms on at the
/// soonest.
fn latest(deadlines: &[f64; MAX_CHANGES], room: f64) -> f64 {
    let mut latest = f64::INFINITY;
    for (m, deadline) in deadlines.iter().enumerate() {
        latest = latest.min(deadline - (m + 1) as f64 * room);
    }
    latest
}

impl Table {
    /// What the table says of `lane`.
    pub(crate) fn get(&self, lane: LaneId) -> &Entry {
        &self.lanes[lane]
    }

    /// The table for a destination of `lanes` over `network`, by Dijkstra's
    /// algorithm backward from it over the lanes' times at their speed limits,
    /// each road's time counted once (see [`costs`]), so lanes of the same road
    /// are equal but for the lane changes they need.
    ///
    /// A lane change costs no time, but a way through one needs room for it,
    /// before the lanes run out beside each other and before the next change it
    /// needs, so a way that needs more changes than there is room for isn't
    /// one: judged by the shortest change a car can make (see
    /// [`change_room`]). Between ways equally quick, the one with fewer
    /// changes wins, then the one whose first change can start latest. A
    /// lane's cost counts as time on it (see [`Lane::cost`]), so a way round
    /// a costly lane, through a change, wins over one through it.
    ///
    /// [`Lane::cost`]: crate::network::Lane::cost
    ///
    /// Each lane has one way, with the deadlines of its lane changes, and the
    /// time of its fallback, so a driver can weigh a change against what
    /// missing it loses. One that misses takes the quickest way from wherever
    /// its lanes go: the lane it is then on has that as its way.
    ///
    /// Only over the lanes `class` may use: a way that takes any other isn't
    /// one.
    ///
    /// [`Timing::Timeless`] counts no lane any time, so every way is as quick as
    /// any other, and the one needing the fewest lane changes wins.
    pub(crate) fn build(
        network: &SimNetwork,
        lanes: &[LaneId],
        class: VehicleClass,
        timing: Timing,
    ) -> Self {
        let mut best = network.per_lane((f64::INFINITY, u32::MAX));
        let mut deadlines = network.per_lane([f64::INFINITY; MAX_CHANGES]);
        let mut done = network.per_lane(false);
        let mut order = Vec::new();
        let mut heap = BinaryHeap::new();
        let allowed = |lane: LaneId| network.lane(lane).allows().contains(class);
        let cost = match timing {
            Timing::SpeedLimits => costs(network),
            Timing::Timeless => network.per_lane(0.0),
        };
        let depth = depths(network, &cost);
        for &lane in lanes.iter().filter(|&&lane| allowed(lane)) {
            best[lane] = (0.0, 0);
            heap.push(Reverse(Label {
                time: 0.0,
                changes: 0,
                depth: depth[lane],
                lane,
            }));
        }
        let travel = |lane: LaneId| cost[lane];
        let is_destination = |lane: LaneId| lanes.contains(&lane);

        while let Some(Reverse(Label { time, changes, lane, .. })) = heap.pop() {
            let i = lane;
            if done[i] || best[i] != (time, changes) {
                continue;
            }
            done[i] = true;
            order.push(lane);
            // The lanes beside it that may change into it, with room to.
            let changing = {
                // Whether `next` is on the way of `at`, which leads into it.
                let on = |at: LaneId, next: LaneId| {
                    done[next]
                        && close(cost[at] + best[next].0, best[at].0)
                        && best[next].1 == best[at].1
                };
                if !is_destination(lane) {
                    deadlines[i] = way_from(network, lane, &best, &deadlines, &done, &on);
                }
                [Side::Left, Side::Right].map(|side| {
                    let (from, n) = changing_into(network, lane, side)?;
                    through_change(network, from, n, side.opposite(), &deadlines, &on).map(|_| from)
                })
            };

            let relax = |from: LaneId,
                         label: (f64, u32),
                         best: &mut PerLane<(f64, u32)>,
                         heap: &mut BinaryHeap<_>| {
                let j = from;
                if allowed(from) && !done[j] && cmp(label, best[j]) == Ordering::Less {
                    best[j] = label;
                    let (time, changes) = label;
                    heap.push(Reverse(Label {
                        time,
                        changes,
                        depth: depth[from],
                        lane: from,
                    }));
                }
            };
            // The lanes leading into it.
            for &from in network.lane(lane).predecessors() {
                relax(from, (travel(from) + time, changes), &mut best, &mut heap);
            }
            for from in changing.into_iter().flatten() {
                let more = (changes as usize + 1).min(MAX_CHANGES) as u32;
                relax(from, (time, more), &mut best, &mut heap);
            }
        }

        // Each lane's fallback, once every time is known, nearest the
        // destination first, and of lanes as far, the shallower (see
        // [`depths`]), so that a lane comes after those it leads to that are
        // as quick a way on.
        order.sort_by(|&a, &b| best[a].0.total_cmp(&best[b].0).then(depth[a].cmp(&depth[b])));
        let mut fallback = network.per_lane(f64::INFINITY);
        for &lane in &order {
            let (time, _) = best[lane];
            if deadlines[lane][0] == f64::INFINITY {
                fallback[lane] = time;
                continue;
            }
            // Missing its change, it goes on by a lane after it. One as
            // quick a way on still needs the change, or more: what is left is
            // that lane's fallback. A slower one is the fallback itself.
            fallback[lane] = (network.lane(lane).successors().iter())
                .filter(|&&next| done[next])
                .map(|&next| match close(cost[lane] + best[next].0, time) {
                    true => cost[lane] + fallback[next],
                    false => cost[lane] + best[next].0,
                })
                .fold(f64::INFINITY, f64::min);
        }

        let lanes = done
            .iter()
            .map(|(i, &done)| match done {
                true => (
                    i,
                    Entry {
                        time: best[i].0 as f32,
                        deadlines: deadlines[i].map(|d| d as f32),
                        fallback: fallback[i] as f32,
                    },
                ),
                false => (i, Entry::NONE),
            })
            .collect();
        Table { lanes }
    }
}

/// How near two points along a lane count as the same.
const SAME: f64 = 1e-6;

/// A lane's deadlines (see [`Entry::deadlines`]), its own label being
/// `best`'s: from the lanes after it and beside it that its way goes by,
/// which `on` says of a successor, all taken by the search already (see
/// [`depths`]). Of several ways as quick with as few changes, the one whose
/// first change can start latest, as the shortest change has it.
fn way_from(
    network: &SimNetwork,
    lane_id: LaneId,
    best: &PerLane<(f64, u32)>,
    deadlines: &PerLane<[f64; MAX_CHANGES]>,
    done: &PerLane<bool>,
    on: &dyn Fn(LaneId, LaneId) -> bool,
) -> [f64; MAX_CHANGES] {
    let lane = network.lane(lane_id);
    let length = lane.geometry().length();
    let (time, changes) = best[lane_id];
    let room = change_room(network, lane_id);
    let mut out: Option<[f64; MAX_CHANGES]> = None;
    let mut take = |way: [f64; MAX_CHANGES]| {
        if out.is_none_or(|out| latest(&way, room) > latest(&out, room)) {
            out = Some(way);
        }
    };
    for &next in lane.successors() {
        if on(lane_id, next) {
            take(deadlines[next].map(|d| length + d));
        }
    }
    for side in [Side::Left, Side::Right] {
        let Some(n) = lane.adj(side).filter(|n| n.can_change) else {
            continue;
        };
        let fewer = (best[n.lane].1 as usize + 1).min(MAX_CHANGES) as u32 == changes;
        if !(done[n.lane] && close(best[n.lane].0, time) && fewer) {
            continue;
        }
        if let Some(way) = through_change(network, lane_id, n, side, deadlines, on) {
            take(way);
        }
    }
    // Every lane the search takes has a way by one of those it was taken
    // from; without, it needs a change it has no room for.
    out.unwrap_or([f64::NEG_INFINITY; MAX_CHANGES])
}

/// The deadlines of the way from `lane` that starts with a change into the
/// lane beside it on `side`, `n`, and goes on by that lane's way: done by
/// where the two run out beside each other ([`beside_until`]), then that
/// lane's own, each one place on, a way that needs more than
/// [`MAX_CHANGES`] counting as needing that many. `None` without room for
/// them all, as the shortest change has it, from where the two start side by
/// side.
fn through_change(
    network: &SimNetwork,
    lane: LaneId,
    n: Neighbor,
    side: Side,
    deadlines: &PerLane<[f64; MAX_CHANGES]>,
    on: &dyn Fn(LaneId, LaneId) -> bool,
) -> Option<[f64; MAX_CHANGES]> {
    let ours = network.lane(lane).geometry().length();
    let theirs = network.lane(n.lane).geometry().length();
    // Along the lane beside, as the rest of the core maps between them, and
    // past its end, as far on.
    let across = |d: f64| match d <= theirs {
        true => d * ours / theirs,
        false => ours + (d - theirs),
    };
    let after = deadlines[n.lane];
    let mut way = [f64::INFINITY; MAX_CHANGES];
    way[0] = beside_until(network, lane, n, side, on);
    for m in 1..MAX_CHANGES {
        way[m] = across(after[m - 1]);
    }
    (latest(&way, change_room(network, lane)) >= n.from).then_some(way)
}

/// How deep each lane that costs no time is among those it leads to that
/// cost none either: nothing for a lane that costs time. A road's time is on
/// the lanes that start it (see [`costs`]), so a lane after those is as far
/// from the destination as the lane it leads to, and the search, which
/// takes a lane once those its way goes by are taken, takes the shallower
/// of two as far first. Otherwise a lane reached first through a change
/// from beside it could be taken before the lane it leads to, and have its
/// way from the change alone (as a car pressing for a change it had 300 m
/// to make showed).
///
/// Lanes that cost nothing and lead round to themselves, as every lane does
/// when no time is counted, have no such order: theirs stops at
/// [`MOST_DEEP`].
fn depths(network: &SimNetwork, cost: &PerLane<f64>) -> PerLane<u32> {
    /// The deepest counted.
    const MOST_DEEP: u32 = 64;
    let mut depth = network.per_lane(0);
    for _ in 0..MOST_DEEP {
        let mut changed = false;
        for (id, lane) in network.lanes() {
            if cost[id] > 0.0 {
                continue;
            }
            let deeper = lane.successors().iter().map(|&next| depth[next] + 1).max().unwrap_or(0);
            if deeper.min(MOST_DEEP) > depth[id] {
                depth[id] = deeper.min(MOST_DEEP);
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    depth
}

/// The time each lane costs, by lane: its road's time, from where the road
/// starts, on each lane that starts the road, and nothing on the others, so
/// every way through a road costs the same. A road's time is its lanes' time
/// at their speed limits, shared among the lanes that start it, which is their
/// mean where each lane runs the road's length, as a road's lanes do, and the
/// mean of the runs through it where they are split, as a junction's
/// connectors waiting to turn are. A lane of a road every lane of which
/// follows another of it, as a ring's does, costs its own time. Each lane's
/// own cost is on top. Counted lane by lane instead, parallel lanes whose
/// connectors differed by milliseconds made one lane the only way, and
/// drivers in the other changed lanes for nothing.
fn costs(network: &SimNetwork) -> PerLane<f64> {
    let travel = |lane: &crate::network::Lane| lane.geometry().length() / lane.speed_limit();
    // Each road's time and the lanes that start it.
    let mut roads: HashMap<RoadId, (f64, u32)> = HashMap::new();
    let starts = |lane: &crate::network::Lane| {
        lane.predecessors().iter().all(|&p| network.lane(p).road() != lane.road())
    };
    for (_, lane) in network.lanes() {
        let (time, starting) = roads.entry(lane.road()).or_default();
        *time += travel(lane);
        *starting += u32::from(starts(lane));
    }
    network
        .lanes()
        .map(|(id, lane)| {
            let road = match roads[&lane.road()] {
                (_, 0) => travel(lane),
                (time, starting) if starts(lane) => time / f64::from(starting),
                _ => 0.0,
            };
            (id, road + lane.cost())
        })
        .collect()
}

/// The lane beside `lane` on `side` that may change into it, with its link to
/// `lane`.
fn changing_into(network: &SimNetwork, lane: LaneId, side: Side) -> Option<(LaneId, Neighbor)> {
    let from = network.lane(lane).adj(side)?.lane;
    let n = network.lane(from).adj(side.opposite())?;
    (n.lane == lane && n.can_change).then_some((from, n))
}

/// The most lanes on end a change is counted to run along.
const MOST_ON: u32 = 16;

/// How far along `lane` it and the lane beside it on `side`, `n`, go on side
/// by side, in meters from its start: on through the lanes after them, where
/// one that follows it starts beside one that follows `n` and may change into
/// it, which `on` says is on the way from `n`. So a road cut into short
/// lanes end to end has its whole length to change along, as a vehicle's
/// change may run on along its path (see
/// [`crate::motion::lateral::room_beside`]). Into a junction only where its
/// lanes are neighbors and no barrier is before it or in it.
fn beside_until(
    network: &SimNetwork,
    lane: LaneId,
    n: Neighbor,
    side: Side,
    on: &dyn Fn(LaneId, LaneId) -> bool,
) -> f64 {
    let (mut lane, mut n) = (lane, n);
    let mut until = 0.0;
    let barriers = |lane: LaneId| !network.lane(lane).barriers().is_empty();
    // Whether a barrier is on a lane so far, either side.
    let mut barred = false;
    for _ in 0..MOST_ON {
        let length = network.lane(lane).geometry().length();
        if n.until < length - SAME {
            return until + n.until;
        }
        until += length;
        barred |= barriers(lane) || barriers(n.lane);
        let in_junction = |lane: LaneId| network.lane(lane).junction().is_some();
        let after = network.lane(n.lane).successors();
        let next = network.lane(lane).successors().iter().find_map(|&next| {
            let beside = network.lane(next).adj(side).filter(|b| b.can_change)?;
            let runs = beside.from <= SAME && after.contains(&beside.lane);
            // Into a junction only with no barrier before it or in it.
            let junction = in_junction(next) || in_junction(beside.lane);
            let clear = !junction || !(barred || barriers(next) || barriers(beside.lane));
            (runs && clear && on(n.lane, beside.lane)).then_some((next, beside))
        });
        match next {
            Some(next) => (lane, n) = next,
            None => break,
        }
    }
    until
}

/// How far beyond a car's rear axle the shortest lane change out of `lane`
/// reaches before its whole body is in the lane beside: the shortest it may
/// be at the lane's speed limit ([`min_change_length`]), not the unhurried
/// one a driver with room makes ([`crate::motion::lateral::change_length`]),
/// which at 50 km/h is longer than a city block between two junctions, so
/// that no change counted there, and a lane was reached only by the turn
/// that landed in it.
///
/// Judged for a car: one table per vehicle class, each with its class's room,
/// would judge others by their own (see `docs/known-issues.md`, Possible
/// improvements).
fn change_room(network: &SimNetwork, lane: LaneId) -> f64 {
    let car = VehicleSpec::passenger_car();
    let lane = network.lane(lane);
    let at = lane.geometry().lane_pos(0.0, 0.0);
    let width =
        lane.geometry().half_width(at, Side::Left) + lane.geometry().half_width(at, Side::Right);
    let speed = Driver::default().desired_speed(&car, lane.speed_limit());
    car.wheelbase() + min_change_length(width, speed) + car.length
}

/// Whether two times to the destination are the same, but for rounding.
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * b.abs().max(1.0)
}

/// Orders labels by time, then by lane changes.
fn cmp(a: (f64, u32), b: (f64, u32)) -> Ordering {
    a.0.total_cmp(&b.0).then(a.1.cmp(&b.1))
}

/// A lane reached in Dijkstra's search, with its time and lane changes.
#[derive(Clone, Copy, Debug)]
struct Label {
    time: f64,
    changes: u32,
    /// See [`depths`].
    depth: u32,
    lane: LaneId,
}

impl PartialEq for Label {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for Label {}

impl PartialOrd for Label {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Label {
    fn cmp(&self, other: &Self) -> Ordering {
        cmp((self.time, self.changes), (other.time, other.changes))
            .then(self.depth.cmp(&other.depth))
            .then(self.lane.cmp(&other.lane))
    }
}

#[cfg(test)]
mod test {
    use glam::DVec2;

    use super::*;
    use crate::network::Lane;
    use crate::network::lane_id;
    use crate::simulation::test::alone;

    const WIDTH: f64 = 3.5;
    const LIMIT: f64 = 50.0 / 3.6;

    fn lane(x0: f64, x1: f64, y: f64, limit: f64) -> Lane {
        lane_of(alone(), x0, x1, y, limit)
    }

    fn lane_of(road: RoadId, x0: f64, x1: f64, y: f64, limit: f64) -> Lane {
        Lane::new(&[DVec2::new(x0, y), DVec2::new(x1, y)], WIDTH, limit, road).unwrap()
    }

    /// A road of two lanes side by side, `length` long, the left (0) and the
    /// right (1), each going on into a lane of its own, 2 and 3, 100 m long;
    /// the right at `right_limit`; both of one road if `one_road`, and
    /// otherwise each standing alone.
    fn split(length: f64, right_limit: f64, one_road: bool) -> SimNetwork {
        let road = alone();
        let road = |_| if one_road { road } else { alone() };
        let lanes = vec![
            lane_of(road(0), 0.0, length, 0.0, LIMIT),
            lane_of(road(1), 0.0, length, -WIDTH, right_limit),
            lane(length, length + 100.0, 0.0, LIMIT),
            lane(length, length + 100.0, -WIDTH, LIMIT),
        ];
        let mut network = SimNetwork::new();
        network.add_lanes(lanes.into_iter());
        network.set_adjacent(lane_id(0), lane_id(1), true, true);
        network.connect(lane_id(0), lane_id(2));
        network.connect(lane_id(1), lane_id(3));
        network.validate().unwrap();
        network
    }

    fn table(network: &SimNetwork, to: &[LaneId]) -> Table {
        Table::build(network, to, VehicleClass::Car, Timing::SpeedLimits)
    }

    fn near(a: f32, b: f64) -> bool {
        (f64::from(a) - b).abs() < 1e-3
    }

    #[test]
    fn a_lane_leading_elsewhere_must_be_left_before_the_lanes_beside_end() {
        let network = split(300.0, LIMIT, true);
        let table = table(&network, &[lane_id(2)]);
        let (left, right) = (table.get(lane_id(0)), table.get(lane_id(1)));
        assert_eq!((left.changes(), right.changes()), (0, 1));
        assert_eq!(left.latest(20.0), f64::INFINITY);
        // Its change done by where the lanes beside it end, a plain distance:
        // whoever reads it takes off its own room.
        assert!(near(right.deadlines[0], 300.0), "{right:?}");
        assert!((right.latest(20.0) - 280.0).abs() < 1e-3);
        assert!((right.latest(60.0) - 240.0).abs() < 1e-3);
        // A change costs no time.
        assert_eq!(left.time, right.time);
        // Nothing leads from the lane going elsewhere, so missing the change
        // leaves no way.
        assert!(!table.get(lane_id(3)).way());
        assert_eq!(right.loss(), f64::INFINITY);
        assert_eq!(left.loss(), 0.0);
    }

    #[test]
    fn too_short_a_road_to_change_lanes_along_is_no_way() {
        let network = split(15.0, LIMIT, true);
        assert!(!table(&network, &[lane_id(2)]).get(lane_id(1)).way());
    }

    #[test]
    fn lanes_of_one_road_are_equal_however_quick_each_is() {
        // Both lanes lead to the destination, the right a little slower.
        let both = [lane_id(2), lane_id(3)];
        let one = table(&split(300.0, 0.95 * LIMIT, true), &both);
        assert_eq!(one.get(lane_id(1)).changes(), 0);
        assert_eq!(one.get(lane_id(0)).time, one.get(lane_id(1)).time);
        // Without roads, the quicker lane is the only way.
        let apart = table(&split(300.0, 0.95 * LIMIT, false), &both);
        assert_eq!(apart.get(lane_id(1)).changes(), 1);
    }

    #[test]
    fn a_road_cut_into_short_lanes_has_its_whole_length_to_change_along() {
        // Two lanes side by side for 75 m, each five lanes of 15 m end to
        // end, which is too short for a change; only the left goes on, to
        // the destination. And the same with some pairs not beside each
        // other.
        let cut = |beside: [bool; 5]| {
            let mut lanes = Vec::new();
            for k in 0..5 {
                let (from, to) = (15.0 * f64::from(k), 15.0 * f64::from(k + 1));
                lanes.push(lane(from, to, 0.0, LIMIT));
                lanes.push(lane(from, to, -WIDTH, LIMIT));
            }
            lanes.push(lane(75.0, 175.0, 0.0, LIMIT));
            let mut network = SimNetwork::new();
            network.add_lanes(lanes.into_iter());
            for (k, &beside) in beside.iter().enumerate() {
                if beside {
                    network.set_adjacent(lane_id(2 * k), lane_id(2 * k + 1), true, true);
                }
                if k > 0 {
                    network.connect(lane_id(2 * k - 2), lane_id(2 * k));
                    network.connect(lane_id(2 * k - 1), lane_id(2 * k + 1));
                }
            }
            network.connect(lane_id(8), lane_id(10));
            network.validate().unwrap();
            let room = change_room(&network, lane_id(1));
            (*table(&network, &[lane_id(10)]).get(lane_id(1)), room)
        };
        let (right, room) = cut([true; 5]);
        assert!(room > 15.0 && room < 30.0, "{room}");
        assert_eq!(right.changes(), 1);
        assert!(near(right.deadlines[0], 75.0), "{right:?}");
        let (right, _) = cut([true, true, false, true, true]);
        assert!(near(right.deadlines[0], 75.0), "{right:?}");
        // Past the gap, the last two have 30 m; with none there, the first
        // two have.
        let (right, _) = cut([true, true, false, false, false]);
        assert!(near(right.deadlines[0], 30.0), "{right:?}");
        let (right, _) = cut([true, false, true, false, true]);
        assert!(!right.way());
    }

    #[test]
    fn several_lane_changes_each_have_their_deadline() {
        // Three lanes side by side, only the left going on to the destination.
        let length = 400.0;
        let lanes = vec![
            lane(0.0, length, 0.0, LIMIT),
            lane(0.0, length, -WIDTH, LIMIT),
            lane(0.0, length, -2.0 * WIDTH, LIMIT),
            lane(length, length + 100.0, 0.0, LIMIT),
        ];
        let mut network = SimNetwork::new();
        network.add_lanes(lanes.into_iter());
        network.set_adjacent(lane_id(0), lane_id(1), true, true);
        network.set_adjacent(lane_id(1), lane_id(2), true, true);
        network.connect(lane_id(0), lane_id(3));
        network.validate().unwrap();
        let table = table(&network, &[lane_id(3)]);
        let right = table.get(lane_id(2));
        // Both by the end, so the first starts two rooms short of it.
        assert_eq!(right.changes(), 2);
        assert!(near(right.deadlines[0], length) && near(right.deadlines[1], length));
        assert_eq!(right.deadlines[2], f32::INFINITY);
        assert!((right.latest(30.0) - (length - 60.0)).abs() < 1e-3);
    }

    #[test]
    fn a_change_on_a_later_road_leaves_the_first_its_own_room() {
        // Two lanes for 200 m, the left going on alone for 300 m beside a
        // third, which goes on to the destination: from the right, one
        // change by 200 m and another by 500 m.
        let lanes = vec![
            lane(0.0, 200.0, 0.0, LIMIT),
            lane(0.0, 200.0, -WIDTH, LIMIT),
            lane(200.0, 500.0, 0.0, LIMIT),
            lane(200.0, 500.0, WIDTH, LIMIT),
            lane(500.0, 600.0, WIDTH, LIMIT),
        ];
        let mut network = SimNetwork::new();
        network.add_lanes(lanes.into_iter());
        network.set_adjacent(lane_id(0), lane_id(1), true, true);
        network.set_adjacent(lane_id(3), lane_id(2), true, true);
        network.connect(lane_id(0), lane_id(2));
        network.connect(lane_id(3), lane_id(4));
        network.validate().unwrap();
        let table = table(&network, &[lane_id(4)]);
        let right = table.get(lane_id(1));
        assert_eq!(right.changes(), 2);
        assert!(near(right.deadlines[0], 200.0) && near(right.deadlines[1], 500.0));
        // The first has its own room, not both.
        assert!((right.latest(30.0) - 170.0).abs() < 1e-3);
    }

    #[test]
    fn a_lane_knows_what_missing_its_change_loses() {
        // Two lanes for 100 m, the left leading on to a destination at once,
        // and the right to another the long way, 400 m on; and a lane
        // leading into the right one.
        let lanes = vec![
            lane(0.0, 100.0, 0.0, LIMIT),
            lane(0.0, 100.0, -WIDTH, LIMIT),
            lane(100.0, 200.0, 0.0, LIMIT),
            lane(100.0, 500.0, -WIDTH, LIMIT),
            lane(500.0, 600.0, -WIDTH, LIMIT),
            lane(-100.0, 0.0, -WIDTH, LIMIT),
        ];
        let mut network = SimNetwork::new();
        network.add_lanes(lanes.into_iter());
        network.set_adjacent(lane_id(0), lane_id(1), true, true);
        network.connect(lane_id(0), lane_id(2));
        network.connect(lane_id(1), lane_id(3));
        network.connect(lane_id(3), lane_id(4));
        network.connect(lane_id(5), lane_id(1));
        network.validate().unwrap();
        let table = table(&network, &[lane_id(2), lane_id(4)]);
        // The way is the change, and missing it is the long way round.
        let right = table.get(lane_id(1));
        assert_eq!(right.changes(), 1);
        assert!(near(right.time, 100.0 / LIMIT), "{right:?}");
        assert!((right.loss() - 400.0 / LIMIT).abs() < 1e-3, "{right:?}");
        // As much from the lane before, whose change is due on the next.
        let before = table.get(lane_id(5));
        assert!(near(before.deadlines[0], 200.0), "{before:?}");
        assert!((before.loss() - 400.0 / LIMIT).abs() < 1e-3, "{before:?}");
        // Nothing where no change is needed.
        assert_eq!(table.get(lane_id(0)).loss(), 0.0);
        assert_eq!(table.get(lane_id(3)).loss(), 0.0);
    }

    #[test]
    fn what_missing_loses_comes_back_through_a_fork_of_lanes_as_quick() {
        // A lane forks into two side by side, both of one road, the left of
        // which goes to a destination at once and the right to another the
        // long way. By the right fork is as quick, with a change more, so it
        // is no fallback: missing loses what missing there does.
        let road = alone();
        let lanes = vec![
            lane(0.0, 100.0, 0.0, LIMIT),
            lane_of(road, 100.0, 200.0, 0.0, LIMIT),
            lane_of(road, 100.0, 200.0, -WIDTH, LIMIT),
            lane(200.0, 300.0, 0.0, LIMIT),
            lane(200.0, 600.0, -WIDTH, LIMIT),
            lane(600.0, 700.0, -WIDTH, LIMIT),
            lane(-100.0, 0.0, -WIDTH, LIMIT),
        ];
        let mut network = SimNetwork::new();
        network.add_lanes(lanes.into_iter());
        network.set_adjacent(lane_id(1), lane_id(2), true, true);
        for (from, to) in [(0, 1), (0, 2), (1, 3), (2, 4), (4, 5), (6, 2)] {
            network.connect(lane_id(from), lane_id(to));
        }
        let table = table(&network, &[lane_id(3), lane_id(5)]);
        let right = table.get(lane_id(2));
        assert!((right.loss() - 400.0 / LIMIT).abs() < 1e-3, "{right:?}");
        // The lane into the right fork alone needs the change there.
        let into = table.get(lane_id(6));
        assert_eq!(into.changes(), 1);
        assert!((into.loss() - right.loss()).abs() < 1e-3, "{into:?}");
        // The lane before the fork needs none, and loses nothing.
        let before = table.get(lane_id(0));
        assert_eq!((before.changes(), before.loss()), (0, 0.0));
    }

    #[test]
    fn a_lane_first_reached_through_a_change_has_its_way_on_by_the_lane_after() {
        // A road of two lanes, each two lanes end to end; then a lane on
        // from each, alone, into two side by side, the left of which goes to
        // the destination. From the right, the change can wait for those.
        // The road's second lanes cost no time, so the right one is as far
        // as the lane after it, and as the left one, which the search takes
        // first and reaches it from.
        let road = alone();
        let lanes = vec![
            lane_of(road, 0.0, 50.0, 0.0, LIMIT),
            lane_of(road, 0.0, 50.0, -WIDTH, LIMIT),
            lane_of(road, 50.0, 100.0, 0.0, LIMIT),
            lane_of(road, 50.0, 100.0, -WIDTH, LIMIT),
            lane(100.0, 130.0, 0.0, LIMIT),
            lane(100.0, 130.0, -WIDTH, LIMIT),
            lane(130.0, 230.0, 0.0, LIMIT),
            lane(130.0, 230.0, -WIDTH, LIMIT),
            lane(230.0, 330.0, 0.0, LIMIT),
        ];
        let mut network = SimNetwork::new();
        network.add_lanes(lanes.into_iter());
        for k in [0, 2, 6] {
            network.set_adjacent(lane_id(k), lane_id(k + 1), true, true);
        }
        for k in 0..6 {
            network.connect(lane_id(k), lane_id(k + 2));
        }
        network.connect(lane_id(6), lane_id(8));
        network.validate().unwrap();
        let table = table(&network, &[lane_id(8)]);
        for (lane, by) in [(3, 180.0), (1, 230.0)] {
            let entry = table.get(lane_id(lane));
            assert_eq!(entry.changes(), 1, "{entry:?}");
            assert!(near(entry.deadlines[0], by), "{lane}: {entry:?}");
        }
    }

    #[test]
    fn at_a_fork_a_route_to_a_destination_takes_the_branch_toward_it() {
        // One lane forking into two, the second branch leading on to the destination.
        let lanes = vec![
            lane(0.0, 100.0, 0.0, LIMIT),
            lane(100.0, 200.0, 5.0, LIMIT),
            lane(100.0, 200.0, -5.0, LIMIT),
            lane(200.0, 300.0, -5.0, LIMIT),
        ];
        let mut network = SimNetwork::new();
        network.add_lanes(lanes.into_iter());
        network.connect(lane_id(0), lane_id(1));
        network.connect(lane_id(0), lane_id(2));
        network.connect(lane_id(2), lane_id(3));
        let tables = super::super::Tables::new(&network, &[vec![lane_id(3)]]);
        let mut route = super::super::Route::to(super::super::DestinationId(0));
        assert_eq!(
            route.choose(
                &network,
                &tables,
                VehicleClass::Car,
                network.lane(lane_id(0)).successors()
            ),
            Some(lane_id(2))
        );
        // With no way from any branch, the first.
        let tables = super::super::Tables::new(&network, &[vec![]]);
        assert_eq!(
            route.choose(
                &network,
                &tables,
                VehicleClass::Car,
                network.lane(lane_id(0)).successors()
            ),
            Some(lane_id(1))
        );
    }
}
