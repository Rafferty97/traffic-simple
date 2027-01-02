//! Vehicles' paths: how far ahead each needs to know its way, and extending
//! its path by the lanes its route chooses (see "Simulation state and data
//! layout" in `docs/DESIGN.md`, and `docs/models/routing.md`).

use crate::class::VehicleClass;
use crate::models::acceleration;
use crate::models::routing::{Route, Tables};
use crate::network::{LaneId, PerLane, SimNetwork};
use crate::vehicle::Vehicle;

/// How far along its path, beyond its rear axle at `axle_s`, a vehicle
/// needs to know where it is going: as far as its leader search looks from its
/// front, its front axle is, and its lane change runs, to `change_end`.
pub(crate) fn reach(vehicle: &Vehicle, axle_s: f64, change_end: Option<f64>) -> f64 {
    let nose = vehicle.spec.length - vehicle.spec.rear_axle;
    let search = acceleration::horizon(&vehicle.spec, vehicle.speed) + nose;
    let tracking = vehicle.spec.wheelbase();
    let change = change_end.map_or(0.0, |end| end - axle_s);
    search.max(tracking).max(change)
}

/// How far ahead, in seconds at each lane's speed limit, a vehicle's path
/// always reaches: where it will be going, whatever its speed now, so a slow
/// vehicle in a queue still knows of a merge or a junction ahead. Its leader
/// search stays within its horizon, however far its path reaches.
pub(crate) const PATH_TIME: f64 = 15.0;

/// How far a vehicle's path reaches, so it isn't extended again until it
/// might need to be (see [`PathReach::short`]): along `path[0]`, where the path
/// ends, and where the rear axle would leave less than [`PATH_TIME`] of it
/// ahead at the speed limits. Both infinite where the path can't grow, its last
/// lane leading nowhere. Worked out afresh whenever the path changes, as
/// [`extend_path`] runs whenever it does.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct PathReach {
    end: f64,
    timed: f64,
}

impl Default for PathReach {
    /// Short at once, to be worked out.
    fn default() -> Self {
        Self { end: f64::NEG_INFINITY, timed: f64::NEG_INFINITY }
    }
}

impl PathReach {
    /// Whether the path goes no further, its last lane leading nowhere it may
    /// go: off the network, or into a dead end.
    pub(crate) fn ends(&self) -> bool {
        self.end == f64::INFINITY
    }

    /// Whether a path, with the rear axle at `axle_s` along its first lane,
    /// might not reach `needed` beyond it, or [`PATH_TIME`], so
    /// [`extend_path`] should run.
    pub(crate) fn short(&self, axle_s: f64, needed: f64) -> bool {
        axle_s + needed > self.end || axle_s > self.timed
    }
}

/// How many lanes of the way a vehicle would take after a lane change
/// [`way_beside`] works out: as many as a change could run through.
pub(crate) const WAY_BESIDE: usize = 8;

/// The way a vehicle on `route` would take from `first`, the lane beside the
/// one it is on, if it changed into it now: the lanes its path would then
/// hold, as [`extend_path`] would choose them, as many as `lanes`, its path's
/// now, or [`WAY_BESIDE`]. `route` is a copy, so nothing is chosen yet.
pub(crate) fn way_beside(
    network: &SimNetwork,
    tables: &Tables,
    route: Option<Route>,
    class: VehicleClass,
    first: LaneId,
    lanes: usize,
) -> arrayvec::ArrayVec<LaneId, WAY_BESIDE> {
    let mut way = arrayvec::ArrayVec::new();
    way.push(first);
    let Some(mut route) = route else {
        return way;
    };
    while way.len() < lanes.min(WAY_BESIDE) {
        let successors = network.lane(way[way.len() - 1]).successors();
        match route.choose(network, tables, class, successors) {
            Some(next) => way.push(next),
            None => break,
        }
    }
    way
}

/// Extends `path` by the lanes `route` chooses, by `tables` if it is toward a
/// destination, until it reaches `needed`
/// beyond the rear axle, at `axle_s` on its first lane, and [`PATH_TIME`] at
/// the lanes' speed limits, or reaches a lane that leads nowhere. Returns how
/// far it then reaches (see [`PathReach`]).
///
/// A path that ends inside a junction goes on until it is out of it, so a
/// vehicle in a junction's queue knows its way through: the junction keeps
/// others clear of the lanes it will take, and one that chose its way only as
/// it went could be committed to a conflict before another learns it is in
/// the way.
pub(crate) fn extend_path(
    network: &SimNetwork,
    path: &mut Vec<LaneId>,
    route: &mut Route,
    tables: &Tables,
    class: VehicleClass,
    axle_s: f64,
    needed: f64,
) -> PathReach {
    // How far, and how long at the speed limits, it reaches beyond the rear axle.
    let along = |lane: LaneId, length: f64| length / network.lane(lane).speed_limit();
    let (mut covered, mut time) = (-axle_s, -along(path[0], axle_s));
    for &lane in path.iter() {
        let length = network.lane(lane).geometry().length();
        covered += length;
        time += along(lane, length);
    }
    // Bounds the lanes added to get out of a junction, should its lanes loop.
    let mut inside = 0;
    loop {
        let last = *path.last().expect("a path holds the lane it follows");
        let junction = network.lane(last).junction();
        let through = junction.is_some_and(|j| inside < network.junction(j).lanes().len());
        let enough = covered >= needed && time >= PATH_TIME;
        if enough && !through {
            break;
        }
        let Some(next) = route.choose(network, tables, class, network.lane(last).successors())
        else {
            // It can't grow, until it moves on.
            return PathReach { end: f64::INFINITY, timed: f64::INFINITY };
        };
        if enough {
            inside += 1;
        }
        path.push(next);
        let length = network.lane(next).geometry().length();
        covered += length;
        time += along(next, length);
    }
    // From the start of the first lane, where the rear axle is measured from.
    let limit = network.lane(path[0]).speed_limit();
    let end = axle_s + covered;
    let timed = axle_s + (time - PATH_TIME) * limit;
    PathReach { end, timed }
}

/// How far beyond each lane's end, in meters, the paths through it reach, by
/// lane: an upper bound, so a lane no path reaches some way beyond can't lead
/// anyone there. It bounds the follower search (see
/// [`crate::query::find_follower`]).
///
/// Paths only grow by [`extend_path`], after which [`raise_through`] raises it;
/// a path shrinking or its vehicle leaving leaves it too high, which is safe,
/// until [`recompute_through`] makes it exact again.
pub(crate) type Through = PerLane<f64>;

/// Raises `through` for `path`: each lane but the last reaches at least as far
/// beyond its end as the lanes after it on `path`.
pub(crate) fn raise_through(network: &SimNetwork, through: &mut Through, path: &[LaneId]) {
    let mut beyond = 0.0;
    for (i, &lane) in path.iter().enumerate().rev() {
        if i + 1 < path.len() {
            let r = &mut through[lane];
            *r = r.max(beyond);
        }
        beyond += network.lane(lane).geometry().length();
    }
}

/// Makes `through` exact for the vehicles' paths now.
pub(crate) fn recompute_through<'a>(
    network: &SimNetwork,
    through: &mut Through,
    paths: impl Iterator<Item = &'a [LaneId]>,
) {
    through.values_mut().for_each(|r| *r = 0.0);
    for path in paths {
        raise_through(network, through, path);
    }
}

/// How far a vehicle's path reaches beyond its front, in meters.
#[cfg(test)]
pub(crate) fn reach_beyond_front(network: &SimNetwork, vehicle: &Vehicle) -> f64 {
    let length: f64 = vehicle.path.iter().map(|&lane| network.lane(lane).geometry().length()).sum();
    length - vehicle.lane_pos.s - (vehicle.spec.length - vehicle.spec.rear_axle)
}
