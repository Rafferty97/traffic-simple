//! Editing the network under running traffic, so that an edit to a road
//! changes that road's lanes and the vehicles on it adapt, while every other
//! vehicle carries on untouched.

use std::ops::ControlFlow;

use glam::DVec2;
use slotmap::Key;

use super::{SimState, Simulation};
use crate::debug::NoopSink;
use crate::following::{self, Ahead, Along, Found, Lateral, Occupant, find_leaders};
use crate::junction::arrive;
use crate::motion::lateral::{LaneChange, plan_change_onto};
use crate::motion::path::{extend_path, raise_through, reach};
use crate::motion::{Course, Trail};
use crate::network::geometry::SAME_POINT;
use crate::network::{LaneId, SegHint, Side, SimNetwork};
use crate::query::find_follower;
use crate::vehicle::{LaneChangeIntent, VehicleId};

/// How much further from its new lane's centerline than it starts, in meters,
/// a moved vehicle's glide may take it.
const MAX_SWING: f64 = 0.1;

/// What became of the traffic on the lanes an edit removed (see
/// [`Simulation::edit_network`]).
#[derive(Clone, Debug, Default)]
pub struct Edited {
    /// The lanes the edit added and kept, in the order it added them.
    pub lanes: Vec<LaneId>,
    /// The vehicles moved onto lanes the edit added, keeping their ids.
    pub moved: Vec<VehicleId>,
    /// The vehicles taken out: no added lane was under them going their way,
    /// or another vehicle was already where they would go.
    pub removed: Vec<VehicleId>,
}

/// Where a vehicle on a removed lane was: its front axle, and the way its
/// course ran on from there, as the removed lanes had them.
struct Before {
    id: VehicleId,
    aim: DVec2,
    heading: DVec2,
}

impl Simulation {
    /// Edits the network with `edit`, without stopping the traffic: `edit` may
    /// remove lanes and add lanes linked among themselves, as replacing a
    /// road's lanes does. What the simulation derives from the lanes removed
    /// and added is worked out again, for those lanes alone.
    ///
    /// Vehicles with no record on a removed lane carry on exactly as they were.
    /// Each vehicle that had one stays where it is, at its speed, and is moved
    /// onto the added lane under its rear axle going its way, gliding onto its
    /// centerline as a lane change would. It keeps its id, driver and route.
    /// Where no added lane is under it, or another vehicle is already where it
    /// would be, it is taken out: it doesn't look for a lane beside.
    ///
    /// The lanes removed and added are an island for now: panics if `edit`
    /// changes the links of a lane it neither removes nor adds, by linking to
    /// it or removing a lane linked to it, removes a lane that is part of a
    /// destination, or adds junctions, signals or barriers.
    pub fn edit_network(&mut self, edit: impl FnOnce(&mut SimNetwork)) -> Edited {
        edit(&mut self.state.network);
        let changes = self.state.network.take_changes();
        let network = &self.state.network;
        // Lanes added and removed within the edit were never the simulation's.
        let removed: Vec<(LaneId, crate::network::Lane)> = (changes.removed.into_iter())
            .filter(|(id, _)| self.state.occupants.contains_key(*id))
            .collect();
        let removed_ids: Vec<LaneId> = removed.iter().map(|(id, _)| *id).collect();
        let added: Vec<LaneId> =
            changes.added.into_iter().filter(|&id| network.contains_lane(id)).collect();
        assert!(
            !changes.controls,
            "an edit can't change junctions, signals or barriers yet"
        );
        for lane in changes.relinked {
            assert!(
                !network.contains_lane(lane) || added.contains(&lane),
                "an edit can only link lanes it adds, among themselves, for now: {lane:?} isn't one"
            );
        }
        assert!(
            (self.state.destinations.iter().flatten()).all(|lane| !removed_ids.contains(lane)),
            "an edit can't remove a destination's lane yet"
        );

        // Who was on the removed lanes, in id order. A vehicle's path runs on
        // from the lane its rear axle is on, so it was all removed lanes.
        let mut affected: Vec<VehicleId> = (removed_ids.iter())
            .flat_map(|&lane| self.state.occupants[lane].iter().map(|o| o.id))
            .collect();
        affected.sort_by_key(|id| id.data().as_ffi());
        affected.dedup();

        // Where each one's front axle was on its course, along the removed
        // lanes, kept apart from the network as they were.
        let mut old = SimNetwork::new();
        let old_ids = old.add_lanes(removed.into_iter().map(|(_, lane)| lane));
        let old_id = |lane: LaneId| old_ids[removed_ids.iter().position(|&r| r == lane).unwrap()];
        let before: Vec<Before> = (affected.iter())
            .map(|&id| {
                let mut v = self.state.vehicles[id].clone();
                for lane in &mut v.path {
                    *lane = old_id(*lane);
                }
                let course = Course::of(&v);
                let mut hint = SegHint::default();
                let (_, pose) = course.pose(&old, v.trail, v.front_s, &mut hint);
                let on = course.point(&old, v.front_s + 0.01, &mut hint);
                let heading = (on - pose.front).normalize_or(pose.dir);
                Before { id, aim: pose.front, heading }
            })
            .collect();

        // What is derived from the lanes, for those removed and added. Their
        // records go with the removed lanes' occupants.
        for &lane in &removed_ids {
            self.state.occupants.remove(lane);
            self.through.remove(lane);
            self.lane_speeds.remove(lane);
        }
        for &lane in &added {
            self.state.occupants.insert(lane, Vec::new());
            self.through.insert(lane, 0.0);
        }
        let network = &self.state.network;
        following::update_overlaps(network, &mut self.overlaps, &removed_ids, &added);
        self.merges.update(network, &self.overlaps, &removed_ids, &added);
        self.profiles.update(network, &removed_ids, &added);
        self.routes.edit(network, &removed_ids, &added);

        // Each vehicle moved onto its new lane, or taken out.
        let mut edited = Edited { lanes: added, ..Edited::default() };
        for b in before {
            match self.move_onto(&edited.lanes, &b) {
                true => edited.moved.push(b.id),
                false => {
                    self.forget(b.id, &mut NoopSink);
                    edited.removed.push(b.id);
                }
            }
        }
        edited
    }

    /// Moves a vehicle whose lanes were removed onto the one of `lanes` its
    /// rear axle is on, going its way, gliding onto its centerline, if there is
    /// one, its glide never takes it further out and nobody is already where it
    /// would be. Returns whether it did.
    fn move_onto(&mut self, lanes: &[LaneId], before: &Before) -> bool {
        let id = before.id;
        let network = &self.state.network;
        let vehicle = &self.state.vehicles[id];
        let class = vehicle.spec.class;
        // The lane under it going its way: the nearest, where lanes overlap.
        let mut best: Option<(LaneId, f64)> = None;
        for &lane in lanes {
            let l = network.lane(lane);
            if !l.allows().contains(class) {
                continue;
            }
            let geometry = l.geometry();
            let at = geometry.world_to_lane(vehicle.pos);
            let along = geometry.tangent_at(at).dot(vehicle.dir) > 0.5;
            let under = at.s >= 0.0 && at.s <= geometry.length() && geometry.between_edges(at);
            if along && under && best.is_none_or(|(_, t)| at.t.abs() < t) {
                best = Some((lane, at.t.abs()));
            }
        }
        let Some((lane, _)) = best else {
            return false;
        };

        // Its course onto the new lane, from where its front axle is: none
        // where that is already on its centerline, heading along it.
        let hint = network.lane(lane).geometry().world_to_lane(vehicle.pos);
        let (lane_pos, quintic) = plan_change_onto(
            network,
            lane,
            hint,
            before.aim,
            before.heading,
            vehicle.speed,
        );
        let glides = quintic.offset.abs() >= SAME_POINT
            || (quintic.length * quintic.slope).abs() >= SAME_POINT;
        // The glide only ever closes on the centerline: a vehicle pointing
        // across the lane would swing out over the lane beside first.
        let swing = (0..=16)
            .map(|i| quintic.offset_at(quintic.s0 + quintic.length * f64::from(i) / 16.0).abs())
            .fold(0.0, f64::max);
        if glides && swing > quintic.offset.abs().max(hint.t.abs()) + MAX_SWING {
            return false;
        }

        // Its path from the new lane, as far as its course across and beyond.
        let route = self.state.routing.route_mut(id);
        let vehicle = &mut self.state.vehicles[id];
        vehicle.path.clear();
        vehicle.path.push(lane);
        vehicle.lane_pos = lane_pos;
        vehicle.front_s = quintic.s0;
        vehicle.lane_change = None;
        vehicle.old_side = None;
        vehicle.intent = LaneChangeIntent::None;
        vehicle.committed = 0;
        vehicle.stopped_at = None;
        vehicle.held_up = None;
        let needed = reach(vehicle, lane_pos.s, glides.then(|| quintic.end()));
        vehicle.path_reach = extend_path(
            network,
            &mut vehicle.path,
            route,
            &self.routes,
            class,
            lane_pos.s,
            needed,
        );
        // Its course across, laid out along that path, and its front axle
        // trailed from where it is, as a lane change starts.
        let front = match glides {
            true => {
                let from = if quintic.offset > 0.0 {
                    Side::Left
                } else {
                    Side::Right
                };
                let course = LaneChange::lay(network, &vehicle.path, before.aim, quintic, from);
                vehicle.lane_change = Some(Box::new(course));
                before.aim
            }
            false => {
                network.point_along(&vehicle.path, quintic.s0, |_| 0.0, &mut SegHint::default())
            }
        };
        vehicle.trail = Trail::new(quintic.s0, front, vehicle.dir);
        let mut hint = SegHint::default();
        let (_, pose) = Course::of(vehicle).pose(network, vehicle.trail, quintic.s0, &mut hint);
        (vehicle.pos, vehicle.dir, vehicle.front_hint) = (pose.rear, pose.dir, hint);

        // Nobody already where it would be, ahead or behind.
        let vehicle = &self.state.vehicles[id];
        let spec = vehicle.spec;
        let blocked = find_leaders(
            &self.state,
            vehicle,
            Along::Inserting,
            0.0,
            |found| match found {
                Found::Ahead(ahead, gap, _) if gap <= 0.0 => match ahead {
                    Ahead::PathEnd | Ahead::Barrier { .. } => ControlFlow::Continue(()),
                    _ => ControlFlow::Break(()),
                },
                _ => ControlFlow::Continue(()),
            },
        );
        if blocked.is_break() {
            return false;
        }
        let rear = lane_pos.s - spec.rear_axle;
        let follower = find_follower(&self.state, &self.through, lane, rear, id);
        if follower.is_some_and(|(_, gap)| gap <= 0.0) {
            return false;
        }

        // In: its record, its overlaps and any junction it now arrives at.
        self.state.drivers.new_barrier(id);
        let vehicle = &self.state.vehicles[id];
        raise_through(&self.state.network, &mut self.through, &vehicle.path);
        let occupant = Occupant::new(
            &self.state.network,
            lane,
            id,
            vehicle,
            lane_pos,
            Lateral::InLane,
        );
        let list = &mut self.state.occupants[lane];
        let index = list.partition_point(|o| o.s() <= occupant.s());
        list.insert(index, occupant);
        let SimState { network, vehicles, occupants, queues, .. } = &mut self.state;
        let overlaps = &self.overlaps;
        following::join_overlaps(network, overlaps, occupants, id, &vehicles[id], lane);
        arrive(network, occupants, queues, id, &vehicles[id]);
        true
    }
}

#[cfg(test)]
mod test {
    use glam::DVec2;

    use super::*;
    use crate::network::{Lane, RoadId};
    use crate::simulation::test::{CONFIG, LIMIT, car, driver, run_for};
    use crate::vehicle::Placement;

    fn lane(points: &[[f64; 2]], road: u32) -> Lane {
        let points: Vec<DVec2> = points.iter().map(|&p| p.into()).collect();
        Lane::new(&points, 3.3, LIMIT, RoadId(road)).unwrap()
    }

    /// Adds road 1 at `y`: two lanes merging into one, which forks in two.
    fn merge_and_fork(net: &mut SimNetwork, y: f64) -> Vec<LaneId> {
        let ids = net.add_lanes(
            vec![
                lane(&[[0.0, y], [200.0, y]], 1),
                lane(&[[0.0, y - 3.3], [150.0, y - 3.3], [200.0, y]], 1),
                lane(&[[200.0, y], [400.0, y]], 1),
                lane(&[[400.0, y], [600.0, y]], 1),
                lane(&[[400.0, y], [450.0, y], [600.0, y - 3.3]], 1),
            ]
            .into_iter(),
        );
        for (from, to) in [(0, 2), (1, 2), (2, 3), (2, 4)] {
            net.connect(ids[from], ids[to]);
        }
        ids
    }

    /// Whether every table derived from the network matches one built afresh.
    fn assert_derived_fresh(sim: &Simulation) {
        let fresh = Simulation::restore(sim.state.clone());
        let (now, network) = (sim, &sim.state.network);
        let count = network.lanes().count();
        assert_eq!(now.overlaps.len(), count);
        assert_eq!(sim.state.occupants.len(), count);
        assert_eq!(now.through.len(), count);
        let same = |a: f64, b: f64| (a.is_infinite() && b.is_infinite()) || (a - b).abs() < 1e-9;
        for (id, _) in network.lanes() {
            let (mut a, mut b) = (now.overlaps[id].clone(), fresh.overlaps[id].clone());
            a.sort_by_key(|o| o.lane);
            b.sort_by_key(|o| o.lane);
            assert_eq!(a.len(), b.len(), "{id:?}'s overlaps");
            for (a, b) in a.iter().zip(&b) {
                assert!(
                    a.lane == b.lane && same(a.diverge, b.diverge),
                    "{id:?}'s overlaps"
                );
            }
            let (a, b) = (now.profiles.of(id), fresh.profiles.of(id));
            assert_eq!(a.len(), b.len(), "{id:?}'s profile");
            for (a, b) in a.iter().zip(b) {
                assert!(same(a.0, b.0) && same(a.1, b.1), "{id:?}'s profile");
            }
            assert!(same(now.profiles.lowest(id), fresh.profiles.lowest(id)));
            assert!(same(now.through[id], fresh.through[id]), "{id:?}'s through");
            for (other, _) in network.lanes() {
                let together =
                    |m: &crate::merge::Merges| m.of(id).is_some() && m.of(id) == m.of(other);
                assert_eq!(together(&now.merges), together(&fresh.merges));
            }
        }
        let count = |m: &crate::merge::Merges| (0..m.len()).filter(|&i| m.lanes(i) > 0).count();
        assert_eq!(count(&now.merges), count(&fresh.merges));
    }

    #[test]
    fn what_is_derived_from_replaced_lanes_matches_a_fresh_build() {
        let mut network = SimNetwork::new();
        let road = merge_and_fork(&mut network, 0.0);
        // Another road, which stays.
        network.add_lane(lane(&[[0.0, 50.0], [600.0, 50.0]], 0));
        let mut sim = Simulation::with_config(network, CONFIG);
        for (i, &lane) in road.iter().enumerate() {
            let at = Placement { lane, s: 60.0, speed: 10.0, route: Default::default() };
            sim.insert(car(), crate::Driver { seed: i as u64, ..driver() }, at);
        }
        run_for(&mut sim, 2.0);
        assert_eq!(sim.merges.len(), 1, "the road has a merge");

        // Replaced a few times over, so that new lanes take removed lanes'
        // slots and merges' places.
        let mut old = road;
        for y in [0.5, 1.0, 1.5, 2.0, 2.5] {
            let mut new = Vec::new();
            let edited = sim.edit_network(|net| {
                for &lane in &old {
                    net.remove_lane(lane);
                }
                new = merge_and_fork(net, y);
            });
            assert_derived_fresh(&sim);
            assert!(!edited.moved.is_empty());
            old = new;
            run_for(&mut sim, 1.0);
        }
    }

    /// A simulation of one road, two lanes merging into one that forks, and
    /// another road beside it.
    fn two_roads() -> (Simulation, Vec<LaneId>, LaneId) {
        let mut network = SimNetwork::new();
        let road = merge_and_fork(&mut network, 0.0);
        let other = network.add_lane(lane(&[[0.0, 50.0], [600.0, 50.0]], 0));
        (Simulation::with_config(network, CONFIG), road, other)
    }

    #[test]
    #[should_panic(expected = "can only link lanes it adds")]
    fn an_edit_cant_link_new_lanes_to_the_rest() {
        let (mut sim, _, other) = two_roads();
        sim.edit_network(|net| {
            let new = net.add_lane(lane(&[[600.0, 50.0], [700.0, 50.0]], 0));
            net.connect(other, new);
        });
    }

    #[test]
    #[should_panic(expected = "can only link lanes it adds")]
    fn an_edit_cant_unlink_the_rest() {
        let (mut sim, road, _) = two_roads();
        // Lane 2 is linked to lanes 0 and 1, which stay.
        sim.edit_network(|net| {
            net.remove_lane(road[2]);
        });
    }

    #[test]
    #[should_panic(expected = "junctions, signals or barriers")]
    fn an_edit_cant_add_junctions_yet() {
        let (mut sim, _, _) = two_roads();
        sim.edit_network(|net| {
            let new = net.add_lane(lane(&[[0.0, 90.0], [100.0, 90.0]], 2));
            net.add_junction(&[new]);
        });
    }

    #[test]
    fn a_lane_added_and_removed_within_an_edit_leaves_no_trace() {
        let (mut sim, _, _) = two_roads();
        let before = sim.state().network.lanes().count();
        let edited = sim.edit_network(|net| {
            let new = net.add_lane(lane(&[[0.0, 90.0], [100.0, 90.0]], 2));
            net.remove_lane(new);
        });
        assert!(edited.lanes.is_empty() && edited.moved.is_empty() && edited.removed.is_empty());
        assert_eq!(sim.state().network.lanes().count(), before);
        assert_derived_fresh(&sim);
    }

    #[test]
    fn a_car_at_rest_on_a_lane_replaced_as_it_was_stays_put_with_no_glide() {
        let mut network = SimNetwork::new();
        let old = network.add_lane(lane(&[[0.0, 0.0], [200.0, 0.0]], 0));
        let mut sim = Simulation::with_config(network, CONFIG);
        let at = Placement { lane: old, s: 60.0, speed: 0.0, route: Default::default() };
        let id = sim.insert(car(), driver(), at);
        let pos = sim.state.vehicles[id].pos;
        let edited = sim.edit_network(|net| {
            net.remove_lane(old);
            net.add_lane(lane(&[[0.0, 0.0], [200.0, 0.0]], 0));
        });
        assert_eq!(edited.moved, [id]);
        let v = &sim.state.vehicles[id];
        assert!(v.lane_change.is_none(), "nowhere to glide to");
        assert!(v.pos.distance(pos) < 1e-9);
        run_for(&mut sim, 2.0);
        assert!(sim.state.vehicles[id].pos.is_finite());
    }
}
