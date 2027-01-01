//! The routing model: which lane a vehicle takes next, where the lane it is
//! extending its path from has several successors, and the lane changes its
//! route needs, which the lane-change model turns into desire. Replaced by
//! editing this module.

mod table;

pub(crate) use table::{Table, Timing};

use slotmap::SecondaryMap;

use arrayvec::ArrayVec;

use crate::class::VehicleClass;
use crate::network::{LaneId, MAX_SUCCESSORS, Neighbor, Side, SimNetwork};
use crate::vehicle::{Vehicle, VehicleId};

/// Identifies a destination registered with the simulation (see
/// [`Simulation::add_destination`](crate::Simulation::add_destination)).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DestinationId(pub u32);

/// The route tables: each destination's, by destination, and where the network
/// has dead ends, one to anywhere vehicles may leave, for random routes. Derived
/// from the network and the destinations' lanes, rather than saved.
#[derive(Clone, Debug, Default)]
pub(crate) struct Tables {
    destinations: Vec<Routes>,
    anywhere: Option<Routes>,
}

impl Tables {
    /// The route tables for `destinations`, each a set of lanes, over `network`.
    pub(crate) fn new(network: &SimNetwork, destinations: &[Vec<LaneId>]) -> Self {
        let destinations = destinations.iter().map(|lanes| Routes::build(network, lanes)).collect();
        Self { destinations, anywhere: Routes::anywhere(network) }
    }

    /// Adds the next destination's.
    pub(crate) fn push(&mut self, routes: Routes) {
        self.destinations.push(routes);
    }

    /// A destination's.
    pub(crate) fn destination(&self, destination: DestinationId) -> &Routes {
        &self.destinations[destination.0 as usize]
    }
}

/// A destination's route tables: one for each class, over the lanes it may
/// use, shared by classes that may use the same lanes, as cars, trucks and
/// buses do but for bus lanes.
#[derive(Clone, Debug)]
pub(crate) struct Routes {
    tables: ArrayVec<Table, { VehicleClass::ALL.len() }>,
    /// Each class's table, by its index.
    of: [u8; VehicleClass::ALL.len()],
}

impl Routes {
    pub(crate) fn build(network: &SimNetwork, lanes: &[LaneId]) -> Self {
        Self::with(network, lanes, Timing::SpeedLimits)
    }

    fn with(network: &SimNetwork, lanes: &[LaneId], timing: Timing) -> Self {
        let mut tables = ArrayVec::new();
        let mut of = [0; VehicleClass::ALL.len()];
        // Each class's lanes, to share a table between classes alike.
        let mut alike: ArrayVec<(Vec<bool>, u8), { VehicleClass::ALL.len() }> = ArrayVec::new();
        for class in VehicleClass::ALL {
            let allowed: Vec<bool> =
                network.lanes().map(|(_, lane)| lane.allows().contains(class)).collect();
            of[class.index()] = match alike.iter().find(|(a, _)| *a == allowed) {
                Some(&(_, i)) => i,
                None => {
                    let i = tables.len() as u8;
                    tables.push(Table::build(network, lanes, class, timing));
                    alike.push((allowed, i));
                    i
                }
            };
        }
        Self { tables, of }
    }

    /// The route tables to anywhere vehicles may leave the network, with no
    /// heed to time, so that a random route asks only for the lane changes
    /// that keep it out of dead ends: `None` if the network has none.
    fn anywhere(network: &SimNetwork) -> Option<Self> {
        if !network.lanes().any(|(_, lane)| lane.dead_end()) {
            return None;
        }
        let exits: Vec<LaneId> =
            network.lanes().filter(|(_, lane)| lane.exits()).map(|(id, _)| id).collect();
        Some(Self::with(network, &exits, Timing::Timeless))
    }

    /// The table for `class`.
    pub(crate) fn get(&self, class: VehicleClass) -> &Table {
        &self.tables[usize::from(self.of[class.index()])]
    }
}

/// The routing model's state for every vehicle, which it owns: each one's
/// route.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(transparent))]
pub(crate) struct Model {
    routes: SecondaryMap<VehicleId, Route>,
}

impl Model {
    /// Takes on a vehicle just inserted, with the route it was given.
    pub(crate) fn insert(&mut self, id: VehicleId, route: Route) {
        self.routes.insert(id, route);
    }

    /// Lets go of a vehicle removed.
    pub(crate) fn remove(&mut self, id: VehicleId) {
        self.routes.remove(id);
    }

    /// The vehicle's route, if there is such a vehicle.
    pub(crate) fn get(&self, id: VehicleId) -> Option<Route> {
        self.routes.get(id).copied()
    }

    /// The vehicle's route, to choose the lanes it adds to its path.
    pub(crate) fn route_mut(&mut self, id: VehicleId) -> &mut Route {
        &mut self.routes[id]
    }
}

/// How a vehicle chooses its way through the network.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Route {
    /// A successor chosen at random at each fork, by a seeded generator held
    /// here, so the same seed always takes the same way.
    Random {
        /// The generator's state.
        state: u64,
    },
    /// The quickest way to a destination, by its route table.
    Destination(DestinationId),
}

impl Route {
    /// Random choices from `seed`.
    pub fn random(seed: u64) -> Self {
        Route::Random { state: seed }
    }

    /// The quickest way to `destination`.
    pub fn to(destination: DestinationId) -> Self {
        Route::Destination(destination)
    }

    /// The successor to take next, of those a vehicle of `class` may use, if
    /// there is one. Only a fork, with more than one, draws from a random
    /// route's generator, and where the network has dead ends, only among
    /// those with a way on from their start, if any has. Toward a destination, the quickest, then the one
    /// needing the fewest lane changes from its start, ties going to the first,
    /// so runs repeat; with no way from any, the first.
    pub(crate) fn choose(
        &mut self,
        network: &SimNetwork,
        tables: &Tables,
        class: VehicleClass,
        successors: &[LaneId],
    ) -> Option<LaneId> {
        let allowed: ArrayVec<LaneId, MAX_SUCCESSORS> = successors
            .iter()
            .copied()
            .filter(|&lane| network.lane(lane).allows().contains(class))
            .collect();
        let successors = &allowed[..];
        match (self, successors) {
            (_, []) => None,
            (_, &[only]) => Some(only),
            (Route::Random { state }, _) => {
                let mut ways = ArrayVec::<LaneId, MAX_SUCCESSORS>::new();
                if let Some(anywhere) = &tables.anywhere {
                    let table = anywhere.get(class);
                    let way = |&&lane: &&LaneId| table.get(lane).way();
                    ways.extend(successors.iter().filter(way).copied());
                }
                let ways = if ways.is_empty() {
                    successors
                } else {
                    &ways[..]
                };
                let draw = splitmix64(state);
                Some(ways[(draw % ways.len() as u64) as usize])
            }
            (Route::Destination(destination), _) => {
                let table = tables.destination(*destination).get(class);
                let key = |&lane: &LaneId| {
                    let entry = table.get(lane);
                    (entry.time, entry.changes())
                };
                let mut best = successors[0];
                for lane in &successors[1..] {
                    let (a, b) = (key(lane), key(&best));
                    if a.0 < b.0 - 1e-9 || (a.0 <= b.0 + 1e-9 && a.1 < b.1) {
                        best = *lane;
                    }
                }
                Some(best)
            }
        }
    }
}

impl Default for Route {
    /// Random choices from seed 0.
    fn default() -> Self {
        Route::random(0)
    }
}

/// The lane changes a route still needs from a point on a lane: `changes` of
/// them, the first started within `distance` ahead of the rear axle, or no
/// limit if it needs none, and the seconds missing the first would `loss`,
/// infinite if that leaves no way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Need {
    pub changes: u32,
    pub distance: f64,
    pub loss: f64,
}

impl Need {
    const NONE: Need = Need { changes: 0, distance: f64::INFINITY, loss: 0.0 };
}

/// The room a vehicle takes for each lane change its route needs, in meters
/// beyond its rear axle (see [`crate::motion::lateral::change_reach`]): for
/// one into the lane beside it on each side, `toward`, left then right, as
/// fast as traffic goes there, which it has to match to make it; and for
/// one back from there into its own lane, `back`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Rooms {
    pub toward: [f64; 2],
    pub back: f64,
    /// The least room any change of its takes, from rest: while that fits,
    /// a change is still to be made, however fast the lane beside goes.
    pub least: f64,
}

/// How far a vehicle's rear axle may still go before a lane change its route
/// can't do without no longer fits, even from rest, which takes `least`: for
/// one toward a destination on a lane whose way needs a change and has no
/// fallback, so that missing it leaves no way there. `None` otherwise, and
/// once it no longer fits.
pub(crate) fn must_change_within(
    tables: &Tables,
    route: Route,
    vehicle: &Vehicle,
    least: f64,
) -> Option<f64> {
    let Route::Destination(destination) = route else {
        return None;
    };
    let entry = tables.destination(destination).get(vehicle.spec.class).get(vehicle.path[0]);
    let must = entry.way() && entry.changes() > 0 && !entry.fallback.is_finite();
    let within = entry.latest(least) - vehicle.lane_pos.s;
    (must && within >= 0.0).then_some(within)
}

/// One lane's way to a destination, as its route table has it (see
/// [`Simulation::way`](crate::Simulation::way)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Way {
    /// Its time from the lane's start at the speed limits, each road counted
    /// once, in seconds.
    pub time: f64,
    /// Its deadlines: at `m − 1`, how far along the lane its `m`th lane
    /// change must be done by, in meters from the lane's start, beyond its
    /// end if that is on lanes after it, and infinite if it needs no `m`th.
    /// Plain distances, with no room for a change taken off.
    pub deadlines: [f64; 4],
    /// The fallback's time: that of the quickest way left once its first
    /// lane change has been missed, in seconds. Infinite if there is none,
    /// and its own time if it needs no change.
    pub fallback: f64,
}

impl Way {
    /// How many lane changes it needs.
    pub fn changes(&self) -> u32 {
        self.deadlines.iter().filter(|d| d.is_finite()).count() as u32
    }

    /// The furthest along the lane the first of its lane changes can start,
    /// each taking `room` and made one after another, in meters from the
    /// lane's start: infinite if it needs none.
    pub fn latest(&self, room: f64) -> f64 {
        let each = self.deadlines.iter().enumerate();
        each.map(|(m, d)| d - (m + 1) as f64 * room).fold(f64::INFINITY, f64::min)
    }

    /// What missing its first lane change loses, in seconds: infinite with
    /// no fallback.
    pub fn loss(&self) -> f64 {
        self.fallback - self.time
    }
}

impl From<&table::Entry> for Way {
    fn from(entry: &table::Entry) -> Self {
        Way {
            time: f64::from(entry.time),
            deadlines: entry.deadlines.map(f64::from),
            fallback: f64::from(entry.fallback),
        }
    }
}

/// What a vehicle's route needs from where it is, `here`, and from level with
/// it on each lane beside it that it may change to, `left` and `right`: `None`
/// where it has no way, or the side isn't one it may change to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Needs {
    pub here: Option<Need>,
    pub left: Option<Need>,
    pub right: Option<Need>,
}

impl Needs {
    /// What it needs from beside it on `side`.
    pub(crate) fn beside(&self, side: Side) -> Option<Need> {
        match side {
            Side::Left => self.left,
            Side::Right => self.right,
        }
    }
}

/// What `vehicle`'s route, `route`, needs from where it is and from beside it,
/// on the neighbours it may change to on each side, `permitted`, taking
/// `rooms` for its changes; `None` if it needs nothing of any of them: toward a destination, as its route table has
/// them, and on a random route, as the table to anywhere has them, so it keeps
/// out of dead ends, or nothing where there are none.
pub(crate) fn needs(
    network: &SimNetwork,
    tables: &Tables,
    route: Route,
    vehicle: &Vehicle,
    permitted: impl Fn(Side) -> Option<Neighbor>,
    rooms: Rooms,
) -> Option<Needs> {
    match route {
        Route::Destination(destination) => {
            let table = tables.destination(destination).get(vehicle.spec.class);
            Some(needs_toward(network, table, vehicle, permitted, rooms))
        }
        Route::Random { .. } => {
            let table = tables.anywhere.as_ref()?.get(vehicle.spec.class);
            let mut needs = needs_toward(network, table, vehicle, permitted, rooms);
            // With no way left from where it is, a vehicle toward a
            // destination takes another way; on a random route it is headed
            // into a dead end, with no other way, so it needs out as soon as
            // it can.
            if needs.here.is_none() && (needs.left.is_some() || needs.right.is_some()) {
                needs.here = Some(Need { changes: 1, distance: 0.0, loss: f64::INFINITY });
            }
            Some(needs)
        }
    }
}

/// One step of a vehicle's way ahead (see
/// [`Simulation::way_ahead`](crate::Simulation::way_ahead)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Along `lane`, between two places along it, in meters.
    Along {
        /// The lane.
        lane: LaneId,
        /// Where along it from.
        from: f64,
        /// Where along it to.
        to: f64,
    },
    /// Across from `lane` to the lane beside it, `into`, between two places
    /// along `lane`: it goes on level with where it ends, along `into`.
    Change {
        /// The lane it leaves.
        lane: LaneId,
        /// The lane beside it that it changes into.
        into: LaneId,
        /// Where along `lane` the change starts.
        from: f64,
        /// Where along `lane` it is done.
        to: f64,
    },
}

/// The most lanes a way ahead goes through, should lanes with no way on go
/// round.
const MOST_AHEAD: usize = 1024;

/// The steps of a vehicle's way ahead from `from` along the first lane of
/// `path`, both in one, a vehicle of `class` whose route is `route`: along the lanes of
/// its path, then, toward a destination, on by the lanes it would choose
/// ([`Route::choose`]) to one of the destination's, `ends`, crossing for each
/// lane change its way needs, by its route table. On a random route, its
/// path alone.
///
/// A vehicle may make a change anywhere short of its deadline; here each is
/// made at the last, over `room` meters, so as to be done by its deadline
/// and leave each change after it as much, or where the lanes part if that
/// is sooner, and over less, down to `least`, where the vehicle is nearly
/// there. With less than that left, the change is missed, and the way goes
/// on as the lanes do.
pub(crate) fn ahead(
    network: &SimNetwork,
    tables: &Tables,
    route: Route,
    class: VehicleClass,
    ends: &[LaneId],
    (path, from): (&[LaneId], f64),
    [room, least]: [f64; 2],
) -> Vec<Step> {
    let length = |lane: LaneId| network.lane(lane).geometry().length();
    let table = match route {
        Route::Destination(destination) => Some(tables.destination(destination).get(class)),
        Route::Random { .. } => None,
    };
    let (mut lane, mut known) = (path[0], path[1..].iter());
    let mut from = from;
    // Past the lanes it is already beyond.
    while from >= length(lane)
        && let Some(&next) = known.next()
    {
        from -= length(lane);
        lane = next;
    }
    // The change its way needs on `lane` from `from`, if it is made there:
    // into the lane beside that takes no longer and needs fewer, the fewest
    // if both do.
    let change = |table: &Table, lane: LaneId, from: f64| {
        let way = table.get(lane);
        let last = way.latest(room);
        if !way.way() || way.changes() == 0 || last >= length(lane) {
            return None;
        }
        let beside = |side: Side| {
            let n = network.lane(lane).adj(side).filter(|n| n.can_change)?;
            let theirs = table.get(n.lane);
            let suits = network.lane(n.lane).allows().contains(class)
                && theirs.way()
                && theirs.time <= way.time + 1e-3
                && theirs.changes() < way.changes();
            let to = (last + room).min(n.until);
            let start = (to - room).max(from).max(n.from);
            (suits && to - start >= least).then_some((theirs.changes(), (n.lane, start, to)))
        };
        let sides = [Side::Left, Side::Right].into_iter().filter_map(beside);
        sides.min_by_key(|&(fewer, _)| fewer).map(|(_, change)| change)
    };
    let mut steps = Vec::new();
    let along = |steps: &mut Vec<Step>, lane: LaneId, from: f64, to: f64| {
        if to > from {
            steps.push(Step::Along { lane, from, to });
        }
    };
    for _ in 0..MOST_AHEAD {
        if let Some((into, start, to)) = table.and_then(|table| change(table, lane, from)) {
            along(&mut steps, lane, from, start);
            steps.push(Step::Change { lane, into, from: start, to });
            // Level with it on the lane beside, as the rest of the core maps
            // between them.
            from = to / length(lane) * length(into);
            lane = into;
            // Its path was chosen from the lane it has left.
            known = Default::default();
            continue;
        }
        along(&mut steps, lane, from, length(lane));
        if table.is_some() && ends.contains(&lane) {
            break;
        }
        let next = known.next().copied().or_else(|| {
            // A random route's choices past its path aren't made yet.
            table?;
            let mut route = route;
            route.choose(network, tables, class, network.lane(lane).successors())
        });
        let Some(next) = next else { break };
        (lane, from) = (next, 0.0);
    }
    steps
}

/// What a vehicle needs toward a destination, by its `table`. From where it
/// is, its room is for a change toward the side its way goes by, the one it
/// needs fewer changes from; from beside it, for one back.
fn needs_toward(
    network: &SimNetwork,
    table: &Table,
    vehicle: &Vehicle,
    permitted: impl Fn(Side) -> Option<Neighbor>,
    rooms: Rooms,
) -> Needs {
    let lane_id = vehicle.path[0];
    let s = vehicle.lane_pos.s;
    let length = network.lane(lane_id).geometry().length();
    let at = |lane: LaneId, s: f64, room: f64| {
        let entry = table.get(lane);
        if !entry.way() {
            return None;
        }
        let changes = entry.changes();
        if changes == 0 {
            return Some(Need::NONE);
        }
        // Still to be made while one from rest fits; due at once where one
        // at the speed of the lane beside no longer does.
        if entry.latest(rooms.least) < s {
            return None;
        }
        let distance = (entry.latest(room) - s).max(0.0);
        Some(Need { changes, distance, loss: entry.loss() })
    };
    // Level with it on the lane beside, as the rest of the core maps between them.
    let beside = |side: Side| {
        let n = permitted(side)?;
        let level = s / length * network.lane(n.lane).geometry().length();
        at(n.lane, level, rooms.back)
    };
    let (left, right) = (beside(Side::Left), beside(Side::Right));
    let here = table.get(lane_id).changes();
    let fewer = |need: Option<Need>| need.is_some_and(|need| need.changes < here);
    let room = match (fewer(left), fewer(right)) {
        (true, _) => rooms.toward[0],
        (false, true) => rooms.toward[1],
        (false, false) => rooms.toward[0].min(rooms.toward[1]),
    };
    Needs { here: at(lane_id, s, room), left, right }
}

/// The next number from a SplitMix64 generator, advancing its state: small,
/// fast and good enough to pick a branch.
pub(crate) fn splitmix64(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::class::Classes;
    use crate::network::lane_id;

    fn fork() -> [LaneId; 3] {
        [lane_id(4), lane_id(5), lane_id(6)]
    }

    /// Seven lanes, those `tracks` for trams alone, the rest for any class but
    /// trams.
    fn network_with(tracks: &[u32]) -> SimNetwork {
        use crate::network::{Lane, RoadId};
        let lane = |i: u32| {
            let y = f64::from(i) * 10.0;
            let ends = [glam::DVec2::new(0.0, y), glam::DVec2::new(10.0, y)];
            let lane = Lane::new(&ends, 3.5, 14.0, RoadId(i)).unwrap();
            match tracks.contains(&i) {
                true => lane.with_allows(Classes::TRAMS),
                false => lane,
            }
        };
        let mut network = SimNetwork::new();
        network.add_lanes((0..7).map(lane));
        network
    }

    fn network() -> SimNetwork {
        network_with(&[])
    }

    #[test]
    fn a_way_ahead_crosses_at_the_last_for_each_change_and_goes_on_to_the_destination() {
        use crate::network::{Lane, RoadId};
        // Two lanes side by side for 300 m, the left going on to the
        // destination and the right elsewhere.
        let lane = |i: u32, x: [f64; 2], y: f64| {
            let ends = [glam::DVec2::new(x[0], y), glam::DVec2::new(x[1], y)];
            Lane::new(&ends, 3.5, 14.0, RoadId(i)).unwrap()
        };
        let mut network = SimNetwork::new();
        network.add_lanes(
            [
                lane(0, [0.0, 300.0], 0.0),
                lane(1, [0.0, 300.0], -3.5),
                lane(2, [300.0, 400.0], 0.0),
                lane(3, [300.0, 400.0], -3.5),
            ]
            .into_iter(),
        );
        network.set_adjacent(lane_id(0), lane_id(1), true, true);
        network.connect(lane_id(0), lane_id(2));
        network.connect(lane_id(1), lane_id(3));
        let ends = [lane_id(2)];
        let tables = Tables::new(&network, &[ends.to_vec()]);
        let to = Route::to(DestinationId(0));
        let ahead = |route: Route, from: f64| {
            let path = [lane_id(1)];
            ahead(
                &network,
                &tables,
                route,
                VehicleClass::Car,
                &ends,
                (&path, from),
                [30.0, 5.0],
            )
        };
        let (left, right) = (lane_id(0), lane_id(1));
        let on = Step::Along { lane: lane_id(2), from: 0.0, to: 100.0 };
        // Across over the last 30 m, then on by the lane after.
        assert_eq!(
            ahead(to, 50.0),
            [
                Step::Along { lane: right, from: 50.0, to: 270.0 },
                Step::Change { lane: right, into: left, from: 270.0, to: 300.0 },
                on,
            ]
        );
        // Nearly there, over what is left.
        assert_eq!(
            ahead(to, 290.0),
            [
                Step::Change { lane: right, into: left, from: 290.0, to: 300.0 },
                on
            ]
        );
        // With too little left, it is missed, and the way goes on as its lane does.
        assert_eq!(
            ahead(to, 297.0),
            [
                Step::Along { lane: right, from: 297.0, to: 300.0 },
                Step::Along { lane: lane_id(3), from: 0.0, to: 100.0 },
            ]
        );
        // A random route has only its path.
        assert_eq!(
            ahead(Route::random(1), 50.0),
            [Step::Along { lane: right, from: 50.0, to: 300.0 }]
        );
    }

    #[test]
    fn a_route_takes_only_a_branch_its_class_may_use() {
        let network = network_with(&[5, 6]);
        for seed in 0..50 {
            let mut route = Route::random(seed);
            let car = route.choose(&network, &Tables::default(), VehicleClass::Car, &fork());
            assert_eq!(car, Some(lane_id(4)));
            let tram = route.choose(&network, &Tables::default(), VehicleClass::Tram, &fork());
            assert!(
                tram == Some(lane_id(5)) || tram == Some(lane_id(6)),
                "{tram:?}"
            );
        }
    }

    #[test]
    fn the_same_seed_takes_the_same_way() {
        let (mut a, mut b) = (Route::random(7), Route::random(7));
        for _ in 0..20 {
            assert_eq!(
                a.choose(&network(), &Tables::default(), VehicleClass::Car, &fork()),
                b.choose(&network(), &Tables::default(), VehicleClass::Car, &fork())
            );
        }
    }

    #[test]
    fn every_branch_gets_taken_and_only_forks_draw() {
        let mut taken = [0; 3];
        for seed in 0..300 {
            let mut route = Route::random(seed);
            // A lone successor is taken without drawing.
            assert_eq!(
                route.choose(
                    &network(),
                    &Tables::default(),
                    VehicleClass::Car,
                    &[lane_id(1)]
                ),
                Some(lane_id(1))
            );
            assert_eq!(route, Route::random(seed));
            let lane = route
                .choose(&network(), &Tables::default(), VehicleClass::Car, &fork())
                .unwrap();
            taken[fork().iter().position(|&l| l == lane).unwrap()] += 1;
        }
        assert!(taken.iter().all(|&n| n > 50), "{taken:?}");
        assert_eq!(
            Route::random(0).choose(&network(), &Tables::default(), VehicleClass::Car, &[]),
            None
        );
    }
}
