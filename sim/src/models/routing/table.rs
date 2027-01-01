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

/// What a route table says of one lane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Entry {
    /// The time to the destination from the lane's start at the speed limits,
    /// in seconds: infinite if there is no way.
    pub time: f32,
    /// For `k` lane changes, at `k − 1`: the furthest along the lane a
    /// vehicle's rear axle can be and still reach the destination with `k`, in
    /// meters along it, beyond its end if the changes are on lanes after it:
    /// infinite if it needs none, and negative infinity if `k` aren't enough.
    pub reach: [f32; MAX_CHANGES],
}

impl Entry {
    const NONE: Entry = Entry { time: f32::INFINITY, reach: [f32::NEG_INFINITY; MAX_CHANGES] };

    /// How many lane changes a vehicle with its rear axle at `s` along the lane
    /// still needs, if it can reach the destination at all.
    pub(crate) fn changes_at(&self, s: f64) -> Option<u32> {
        if self.reach[0] == f32::INFINITY {
            return Some(0);
        }
        (1..=MAX_CHANGES as u32).find(|&k| s <= f64::from(self.reach[k as usize - 1]))
    }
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
    /// one. Between ways equally quick, the one with fewer changes wins. A
    /// lane's cost counts as time on it (see [`Lane::cost`]), so a way round
    /// a costly lane, through a change, wins over one through it.
    ///
    /// [`Lane::cost`]: crate::network::Lane::cost
    ///
    /// Each lane's reach comes from the ways that are quickest from it, so a
    /// vehicle wants the lane changes that take it the quickest way, and where
    /// it can no longer make them, the table says it has no way from where it
    /// is, and it takes the quickest way from wherever its lanes go.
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
        let mut reach = network.per_lane([f64::NEG_INFINITY; MAX_CHANGES]);
        let mut done = network.per_lane(false);
        let mut heap = BinaryHeap::new();
        let allowed = |lane: LaneId| network.lane(lane).allows().contains(class);
        for &lane in lanes.iter().filter(|&&lane| allowed(lane)) {
            best[lane] = (0.0, 0);
            heap.push(Reverse(Label { time: 0.0, changes: 0, lane }));
        }
        let cost = match timing {
            Timing::SpeedLimits => costs(network),
            Timing::Timeless => network.per_lane(0.0),
        };
        let travel = |lane: LaneId| cost[lane];
        let is_destination = |lane: LaneId| lanes.contains(&lane);

        while let Some(Reverse(Label { time, changes, lane })) = heap.pop() {
            let i = lane;
            if done[i] || best[i] != (time, changes) {
                continue;
            }
            done[i] = true;
            reach[i] = if is_destination(lane) {
                [f64::INFINITY; MAX_CHANGES]
            } else {
                reach_from(network, lane, time, &cost, &best, &reach, &done)
            };

            let relax = |from: LaneId,
                         label: (f64, u32),
                         best: &mut PerLane<(f64, u32)>,
                         heap: &mut BinaryHeap<_>| {
                let j = from;
                if allowed(from) && !done[j] && cmp(label, best[j]) == Ordering::Less {
                    best[j] = label;
                    let (time, changes) = label;
                    heap.push(Reverse(Label { time, changes, lane: from }));
                }
            };
            // The lanes leading into it.
            for &from in network.lane(lane).predecessors() {
                relax(from, (travel(from) + time, changes), &mut best, &mut heap);
            }
            // The lanes beside it that may change into it, with room to.
            for side in [Side::Left, Side::Right] {
                let Some((from, n)) = changing_into(network, lane, side) else {
                    continue;
                };
                let until = beside_until(network, from, n, side.opposite(), &|at, next| {
                    done[next] && close(cost[at] + best[next].0, best[at].0)
                });
                let room = latest_change(network, from, n, until, reach[i][MAX_CHANGES - 1]);
                if room >= n.from {
                    relax(
                        from,
                        (time, changes.saturating_add(1)),
                        &mut best,
                        &mut heap,
                    );
                }
            }
        }

        let lanes = done
            .iter()
            .map(|(i, &done)| match done {
                true => (
                    i,
                    Entry { time: best[i].0 as f32, reach: reach[i].map(|r| r as f32) },
                ),
                false => (i, Entry::NONE),
            })
            .collect();
        Table { lanes }
    }
}

/// A lane's reach (see [`Entry::reach`]), from the lanes after it and beside
/// it already done, through those its quickest ways go by, `time` being its
/// own time to the destination and `cost` every lane's.
fn reach_from(
    network: &SimNetwork,
    lane_id: LaneId,
    time: f64,
    cost: &PerLane<f64>,
    best: &PerLane<(f64, u32)>,
    reach: &PerLane<[f64; MAX_CHANGES]>,
    done: &PerLane<bool>,
) -> [f64; MAX_CHANGES] {
    let lane = network.lane(lane_id);
    let length = lane.geometry().length();
    let mut out = [f64::NEG_INFINITY; MAX_CHANGES];
    let travel = cost[lane_id];
    let on = |at: LaneId, next: LaneId| done[next] && close(cost[at] + best[next].0, best[at].0);
    let quickest = |other: LaneId, via: f64| {
        let j = other;
        done[j] && close(via + best[j].0, time)
    };
    for &next in lane.successors() {
        if quickest(next, travel) {
            for (r, beyond) in out.iter_mut().zip(reach[next]) {
                *r = r.max(length + beyond);
            }
        }
    }
    for side in [Side::Left, Side::Right] {
        let Some(n) = lane.adj(side).filter(|n| n.can_change) else {
            continue;
        };
        if !quickest(n.lane, 0.0) {
            continue;
        }
        let theirs = reach[n.lane];
        let until = beside_until(network, lane_id, n, side, &on);
        for k in 0..MAX_CHANGES {
            // With one fewer change from the lane beside, or as many, counting
            // more than the most as the most.
            let mut after = match k {
                0 if theirs[0] == f64::INFINITY => f64::INFINITY,
                0 => f64::NEG_INFINITY,
                _ => theirs[k - 1],
            };
            if k == MAX_CHANGES - 1 {
                after = after.max(theirs[k]);
            }
            let latest = latest_change(network, lane_id, n, until, after);
            if latest >= n.from {
                out[k] = out[k].max(latest);
            }
        }
    }
    for k in 1..MAX_CHANGES {
        out[k] = out[k].max(out[k - 1]);
    }
    out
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

/// The furthest along `lane` a vehicle's rear axle can be and still change
/// into the lane beside it, `n`, and be done before the two run out beside
/// each other, `until` along it ([`beside_until`]), and before `after` along
/// that lane, where it must start its next change or can't go on.
fn latest_change(network: &SimNetwork, lane: LaneId, n: Neighbor, until: f64, after: f64) -> f64 {
    let room = change_room(network, lane);
    let ours = network.lane(lane).geometry().length();
    let theirs = network.lane(n.lane).geometry().length();
    // Along the lane beside, as the rest of the core maps between them.
    let after = after * ours / theirs;
    (until - room).min(after - room)
}

/// The most lanes on end a change is counted to run along.
const MOST_ON: u32 = 16;

/// How far along `lane` it and the lane beside it on `side`, `n`, go on side
/// by side, in meters from its start: on through the lanes after them, where
/// one that follows it starts beside one that follows `n` and may change into
/// it, which `on` says is on the way from `n`. So a road cut into short
/// lanes end to end has its whole length to change along, as a vehicle's
/// change may run on along its path (see
/// [`crate::motion::lateral::room_to_change`]). Not into a junction, where no
/// change runs.
fn beside_until(
    network: &SimNetwork,
    lane: LaneId,
    n: Neighbor,
    side: Side,
    on: &dyn Fn(LaneId, LaneId) -> bool,
) -> f64 {
    /// How near two points along a lane count as the same.
    const SAME: f64 = 1e-6;
    let (mut lane, mut n) = (lane, n);
    let mut until = 0.0;
    for _ in 0..MOST_ON {
        let length = network.lane(lane).geometry().length();
        if n.until < length - SAME {
            return until + n.until;
        }
        until += length;
        let in_junction = |lane: LaneId| network.lane(lane).junction().is_some();
        let after = network.lane(n.lane).successors();
        let next = network.lane(lane).successors().iter().find_map(|&next| {
            let beside = network.lane(next).adj(side).filter(|b| b.can_change)?;
            let runs = beside.from <= SAME && after.contains(&beside.lane);
            let clear = !in_junction(next) && !in_junction(beside.lane);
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
        cmp((self.time, self.changes), (other.time, other.changes)).then(self.lane.cmp(&other.lane))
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

    #[test]
    fn a_lane_leading_elsewhere_must_be_left_with_room_before_the_lanes_beside_end() {
        let network = split(300.0, LIMIT, true);
        let table = Table::build(
            &network,
            &[lane_id(2)],
            VehicleClass::Car,
            Timing::SpeedLimits,
        );
        let (left, right) = (table.get(lane_id(0)), table.get(lane_id(1)));
        assert_eq!(left.changes_at(0.0), Some(0));
        assert_eq!(right.changes_at(0.0), Some(1));
        // Its change done before the lanes beside it end.
        let latest = 300.0 - change_room(&network, lane_id(1));
        assert!(
            (f64::from(right.reach[0]) - latest).abs() < 1e-3,
            "{right:?}"
        );
        assert_eq!(right.changes_at(latest + 1.0), None);
        // A change costs no time.
        assert_eq!(left.time, right.time);
        // Nothing leads from the lane going elsewhere.
        assert_eq!(table.get(lane_id(3)).time, f32::INFINITY);
    }

    #[test]
    fn too_short_a_road_to_change_lanes_along_is_no_way() {
        let network = split(15.0, LIMIT, true);
        let table = Table::build(
            &network,
            &[lane_id(2)],
            VehicleClass::Car,
            Timing::SpeedLimits,
        );
        assert_eq!(table.get(lane_id(1)).changes_at(0.0), None);
        assert_eq!(table.get(lane_id(1)).time, f32::INFINITY);
    }

    #[test]
    fn lanes_of_one_road_are_equal_however_quick_each_is() {
        // Both lanes lead to the destination, the right a little slower.
        let both = [lane_id(2), lane_id(3)];
        let table = Table::build(
            &split(300.0, 0.95 * LIMIT, true),
            &both,
            VehicleClass::Car,
            Timing::SpeedLimits,
        );
        assert_eq!(table.get(lane_id(1)).changes_at(0.0), Some(0));
        assert_eq!(table.get(lane_id(0)).time, table.get(lane_id(1)).time);
        // Without roads, the quicker lane is the only way.
        let table = Table::build(
            &split(300.0, 0.95 * LIMIT, false),
            &both,
            VehicleClass::Car,
            Timing::SpeedLimits,
        );
        assert_eq!(table.get(lane_id(1)).changes_at(0.0), Some(1));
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
            let to = [lane_id(10)];
            let table = Table::build(&network, &to, VehicleClass::Car, Timing::SpeedLimits);
            (*table.get(lane_id(1)), change_room(&network, lane_id(1)))
        };
        let (right, room) = cut([true; 5]);
        assert!(room > 15.0 && room < 30.0, "{room}");
        assert_eq!(right.changes_at(0.0), Some(1));
        assert!(
            (f64::from(right.reach[0]) - (75.0 - room)).abs() < 1e-3,
            "{right:?}"
        );
        let (right, _) = cut([true, true, false, true, true]);
        assert!(
            (f64::from(right.reach[0]) - (75.0 - room)).abs() < 1e-3,
            "{right:?}"
        );
        // Past the gap, the last two have 30 m; with none there, the first
        // two have.
        let (right, _) = cut([true, true, false, false, false]);
        assert_eq!(right.changes_at(0.0), Some(1));
        assert!(
            (f64::from(right.reach[0]) - (30.0 - room)).abs() < 1e-3,
            "{right:?}"
        );
        let (right, _) = cut([true, false, true, false, true]);
        assert_eq!(right.changes_at(0.0), None);
    }

    #[test]
    fn several_lane_changes_each_need_their_own_room() {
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
        let table = Table::build(
            &network,
            &[lane_id(3)],
            VehicleClass::Car,
            Timing::SpeedLimits,
        );
        let right = table.get(lane_id(2));
        let room = change_room(&network, lane_id(0));
        assert_eq!(right.changes_at(0.0), Some(2));
        assert!((f64::from(right.reach[1]) - (length - 2.0 * room)).abs() < 1e-3);
        assert_eq!(right.reach[0], f32::NEG_INFINITY);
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
