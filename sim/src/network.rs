//! The network the simulation runs on, `SimNetwork`: its lanes and their
//! links, the barriers and signal plans that control them, and the junctions
//! of conflicting lanes. It holds only what is declared: what the simulation
//! works out from it, such as where a junction's lanes conflict, the
//! simulation derives and keeps itself.

mod conflict;
mod control;
pub(crate) mod geometry;
mod lane;

use std::ops::Range;

use glam::DVec2;
use slotmap::SlotMap;

pub use conflict::{Conflict, ConflictKind, Conflicts, Junction, JunctionId};
pub use control::{
    Barrier, BarrierKind, Line, Movement, MovementId, Phase, SignalId, SignalPlan, YieldsId,
};
use geometry::{Outline, SAME_POINT};
pub use lane::{Keep, Lane, LaneId, Neighbor, RoadId, Side};
pub(crate) use lane::{MAX_PREDECESSORS, MAX_SUCCESSORS, PerLane};
#[cfg(test)]
pub(crate) use lane::{lane_id, lane_index};

/// A network of `lanes`, added in order, for tests that build one whole.
#[cfg(test)]
pub(crate) fn network_of(lanes: Vec<Lane>) -> SimNetwork {
    let mut network = SimNetwork::new();
    network.add_lanes(lanes.into_iter());
    network
}

/// Why a network breaks an assumption the simulation makes about it.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum NetworkError {
    /// A lane has a neighbour that doesn't have it as its neighbour on the
    /// other side.
    #[error("{lane:?} has {neighbor:?} on its {side:?}, but not the other way round")]
    OneWayNeighbor {
        /// The lane with the neighbour.
        lane: LaneId,
        /// The side the neighbour is on.
        side: Side,
        /// The neighbour.
        neighbor: LaneId,
    },
    /// A lane's successor has a neighbour that doesn't follow the lane's
    /// neighbour on that side: the lanes don't run side by side as a section.
    #[error(
        "{successor:?} follows {lane:?}, but its {side:?} neighbor {beside:?} doesn't \
         follow {lane:?}'s {side:?} neighbor {neighbor:?}"
    )]
    SectionMismatch {
        /// The lane.
        lane: LaneId,
        /// The side the neighbours are on.
        side: Side,
        /// The lane's neighbour on that side.
        neighbor: LaneId,
        /// The lane's successor.
        successor: LaneId,
        /// The successor's neighbour on that side.
        beside: LaneId,
    },
    /// A lane's successor doesn't start where it ends.
    #[error("{successor:?} follows {lane:?} but starts {gap} m from its end")]
    Disconnected {
        /// The lane.
        lane: LaneId,
        /// Its successor.
        successor: LaneId,
        /// How far the successor starts from the lane's end, in meters.
        gap: f64,
    },
    /// Two neighbours' stretch side by side doesn't start or end square
    /// across both.
    #[error("{neighbor:?} is beside {lane:?} but its {end:?} is {offset} m along from {lane:?}'s")]
    NotAligned {
        /// The lane.
        lane: LaneId,
        /// Its neighbour.
        neighbor: LaneId,
        /// Which end of the stretch is out.
        end: End,
        /// How far along the lane the neighbour's end of the stretch is from
        /// the lane's, in meters.
        offset: f64,
    },
    /// A lane is its own successor.
    #[error("{lane:?} is its own successor: a loop needs at least two lanes")]
    OwnSuccessor {
        /// The lane.
        lane: LaneId,
    },
}

/// One end of a lane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// Where it starts.
    Start,
    /// Where it ends.
    End,
}

/// The compiled network the simulation runs on.
///
/// Each lane holds its own successors and neighbors. Adjacent lanes start and
/// end together, like the lanes of a SUMO edge or an OpenDRIVE lane section, so
/// the neighbor of a lane's successor is the successor of its neighbor.
/// [`SimNetwork::validate`] checks this.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SimNetwork {
    lanes: SlotMap<LaneId, Lane>,
    junctions: SlotMap<JunctionId, Junction>,
    /// The signal plans.
    #[cfg_attr(feature = "serde", serde(default))]
    signals: SlotMap<SignalId, SignalPlan>,
    /// The sets of lanes barriers give way to.
    #[cfg_attr(feature = "serde", serde(default))]
    yields: SlotMap<YieldsId, Vec<LaneId>>,
    /// Pairs of lanes the network says may overlap, besides those sharing a
    /// predecessor or a successor (see [`SimNetwork::declare_overlap`]).
    #[cfg_attr(feature = "serde", serde(default))]
    overlapping: Vec<[LaneId; 2]>,
    /// What has changed since a simulation running the network last caught up
    /// with it. Not saved.
    #[cfg_attr(feature = "serde", serde(skip))]
    changes: Changes,
}

/// What has changed in a network since a simulation running it last caught up
/// with it (see [`Simulation::edit_network`](crate::Simulation::edit_network)),
/// in the order it happened.
#[derive(Clone, Debug, Default)]
pub(crate) struct Changes {
    /// The lanes added, some of which may have been removed since.
    pub added: Vec<LaneId>,
    /// The lanes removed, as they were, some of which may have been added
    /// since the simulation last caught up.
    pub removed: Vec<(LaneId, Lane)>,
    /// The lanes whose links changed, with which: `Some(End::Start)` for its
    /// predecessors, the links at its start, `Some(End::End)` for its
    /// successors or whether it exits, at its end, and `None` for its neighbors,
    /// declared overlaps or the junction it is in. A lane may be listed more
    /// than once. Some may have been removed since.
    pub relinked: Vec<(LaneId, Option<End>)>,
    /// The lanes whose barriers changed, or whether to keep them clear. Some
    /// may have been removed since.
    pub controlled: Vec<LaneId>,
    /// The junctions added, removed, or whose lanes changed. Some may have
    /// been removed since.
    pub junctions: Vec<JunctionId>,
    /// The signal plans added or removed.
    pub signals: Vec<SignalId>,
    /// Whether sets of lanes to give way to were removed, or lanes taken out
    /// of them.
    pub yields: bool,
}

impl Changes {
    /// Everything in `network`, as though it had all just been added.
    fn all_of(network: &SimNetwork) -> Self {
        Changes {
            added: network.lanes.keys().collect(),
            junctions: network.junctions.keys().collect(),
            signals: network.signals.keys().collect(),
            ..Changes::default()
        }
    }
}

/// Where along a path [`SimNetwork::point_along`] last found a point:
/// the lane, and the segment on it, from which it walks to the next point's,
/// rather than searching the lane, as a vehicle's front axle moves on a
/// little at a time. Only ever where to start: the point found is the same
/// whatever it holds, so it is no part of a vehicle's state.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct SegHint(Option<(LaneId, u32)>);

impl SimNetwork {
    /// An empty network, to add lanes to with [`SimNetwork::add_lanes`].
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds `lanes`, with no links yet, and returns their ids in the order
    /// given. [`SimNetwork::lanes`] lists lanes in the order they were added,
    /// until some are removed, after which new lanes take their places.
    pub fn add_lanes(&mut self, lanes: impl Iterator<Item = Lane>) -> Vec<LaneId> {
        lanes.map(|lane| self.add_lane(lane)).collect()
    }

    /// Removes a lane and returns it. Its links to other lanes go with it:
    /// they are no longer its successors, predecessors or neighbors, overlaps
    /// declared with it are dropped, it leaves its junction and every set of
    /// lanes to give way to, and its barriers go with it. No other lane's id
    /// changes, and its id never names a lane again (see
    /// [`SimNetwork::contains_lane`]).
    ///
    /// Panics if the lane isn't in the network.
    pub fn remove_lane(&mut self, id: LaneId) -> Lane {
        if let Some((junction, _)) = self.lanes.get(id).and_then(|lane| lane.junction) {
            let mut lanes = self.junctions[junction].lanes.clone();
            lanes.retain(|&l| l != id);
            self.set_junction(junction, &lanes);
        }
        let lane = self.lanes.remove(id).expect("a lane of the network");
        for set in self.yields.values_mut() {
            if set.contains(&id) {
                set.retain(|&l| l != id);
                self.changes.yields = true;
            }
        }
        let relinked = &mut self.changes.relinked;
        for &s in &lane.successors {
            if let Some(s) = self.lanes.get_mut(s) {
                s.predecessors.retain(|p| *p != id);
            }
            relinked.push((s, Some(End::Start)));
        }
        for &p in &lane.predecessors {
            if let Some(p) = self.lanes.get_mut(p) {
                p.successors.retain(|s| *s != id);
            }
            relinked.push((p, Some(End::End)));
        }
        if let Some(n) = lane.adj_left {
            if let Some(l) = self.lanes.get_mut(n.lane) {
                l.adj_right = None;
            }
            relinked.push((n.lane, None));
        }
        if let Some(n) = lane.adj_right {
            if let Some(l) = self.lanes.get_mut(n.lane) {
                l.adj_left = None;
            }
            relinked.push((n.lane, None));
        }
        self.overlapping.retain(|&[a, b]| {
            let named = a == id || b == id;
            if named {
                relinked.extend([(a, None), (b, None)]);
            }
            !named
        });
        self.changes.removed.push((id, lane.clone()));
        lane
    }

    /// Takes what has changed since this was last called, or since the network
    /// was built.
    pub(crate) fn take_changes(&mut self) -> Changes {
        std::mem::take(&mut self.changes)
    }

    /// Forgets what has changed, and has everything in it count as just
    /// added, as though it had been built from nothing since a simulation
    /// running it last caught up.
    pub(crate) fn changed_from_nothing(&mut self) {
        self.changes = Changes::all_of(self);
    }

    /// Adds a lane, with no links yet, and returns its id.
    pub fn add_lane(&mut self, lane: Lane) -> LaneId {
        let id = self.lanes.insert(lane);
        self.changes.added.push(id);
        id
    }

    /// Declares that `a` and `b` may overlap, so that where their outlines do,
    /// outside junctions, vehicles on them keep apart (see
    /// `docs/multilane-car-following.md`, Overlaps). Lanes sharing a
    /// predecessor or a successor, as a fork's branches and lanes merging do,
    /// need no declaring; any others that don't are unrelated wherever they
    /// overlap, as roads at different grades are.
    ///
    /// Panics if either isn't a lane of the network, or they are the same.
    pub fn declare_overlap(&mut self, a: LaneId, b: LaneId) {
        assert!(
            self.lanes.contains_key(a) && self.lanes.contains_key(b),
            "no lane {a:?} or {b:?}"
        );
        assert!(a != b, "a lane can't overlap itself");
        self.overlapping.push([a, b]);
        self.changes.relinked.extend([(a, None), (b, None)]);
    }

    /// The pairs of lanes declared to overlap, as [`SimNetwork::declare_overlap`]
    /// was given them.
    pub fn declared_overlaps(&self) -> &[[LaneId; 2]] {
        &self.overlapping
    }

    /// Adds a set of lanes for barriers to give way to, returning its id.
    pub fn add_yields(&mut self, lanes: &[LaneId]) -> YieldsId {
        self.yields.insert(lanes.to_vec())
    }

    /// Removes a set of lanes to give way to, returning its lanes. Barriers
    /// still naming it must go first, with their lanes.
    ///
    /// Panics if it isn't in the network.
    pub fn remove_yields(&mut self, id: YieldsId) -> Vec<LaneId> {
        self.changes.yields = true;
        self.yields.remove(id).expect("a set of lanes of the network")
    }

    /// Whether a set of lanes to give way to with the given id is in the network.
    pub fn contains_yields(&self, id: YieldsId) -> bool {
        self.yields.contains_key(id)
    }

    /// The lanes `barrier` gives way to: none if it has no set.
    pub fn yields(&self, barrier: &Barrier) -> &[LaneId] {
        barrier.yields.map_or(&[], |id| &self.yields[id])
    }

    /// The lanes of equal priority `barrier` takes turns with: none if it has
    /// no set (see [`Barrier::ties`]).
    pub fn ties(&self, barrier: &Barrier) -> &[LaneId] {
        barrier.ties.map_or(&[], |id| &self.yields[id])
    }

    /// Adds a barrier to `lane`, keeping its barriers sorted. One with a line
    /// is placed where the lane first reaches it, its centreline or either
    /// edge, whatever `s` it was given, so its line and its point agree.
    ///
    /// Panics if the lane never reaches its line.
    pub fn add_barrier(&mut self, lane: LaneId, mut barrier: Barrier) {
        if let Some(line) = barrier.line {
            let geometry = self.lanes[lane].geometry();
            let (s, slope) = geometry.slanted(&line).expect("a barrier's line crosses its lane");
            (barrier.s, barrier.slope) = (s, slope);
        }
        self.changes.controlled.push(lane);
        let barriers = &mut self.lanes[lane].barriers;
        let at = barriers.partition_point(|b| b.s <= barrier.s);
        barriers.insert(at, barrier);
    }

    /// Marks a lane to be kept clear, or not: a vehicle that can no longer stop
    /// before it is committed to its junction.
    pub fn set_keep_clear(&mut self, lane: LaneId, keep_clear: bool) {
        self.lanes[lane].keep_clear = keep_clear;
        self.changes.controlled.push(lane);
    }

    /// Adds a signal plan, returning its id: its movements are
    /// `id.movement(0)` on, in order.
    ///
    /// Panics if it has more than 64 movements.
    pub fn add_signal(&mut self, plan: SignalPlan) -> SignalId {
        assert!(
            plan.movements.len() <= 64,
            "a signal plan has at most 64 movements"
        );
        let id = self.signals.insert(plan);
        self.changes.signals.push(id);
        id
    }

    /// Removes a signal plan and returns it. Barriers still showing its
    /// movements must go first, with their lanes.
    ///
    /// Panics if it isn't in the network.
    pub fn remove_signal(&mut self, id: SignalId) -> SignalPlan {
        self.changes.signals.push(id);
        self.signals.remove(id).expect("a signal plan of the network")
    }

    /// The signal plan with the given id. Panics if it doesn't exist.
    pub fn signal(&self, id: SignalId) -> &SignalPlan {
        &self.signals[id]
    }

    /// Whether a signal plan with the given id is in the network.
    pub fn contains_signal(&self, id: SignalId) -> bool {
        self.signals.contains_key(id)
    }

    /// The signal plans, with their ids.
    pub fn signals(&self) -> impl Iterator<Item = (SignalId, &SignalPlan)> {
        self.signals.iter()
    }

    /// The side of `lane` toward which `toward`, a lane starting level with it, lies
    /// or departs. A neighbor's side is known; otherwise it is the side of the
    /// first of `toward`'s vertices off `lane`'s centerline by more than rounding
    /// to the grid, before `lane` ends, or failing that, the side the last was.
    /// Lanes that never part are one lane in all but name, and left is as good a
    /// side as any for them.
    fn side_toward(&self, lane: LaneId, toward: LaneId) -> Side {
        let beside = self.lane(lane);
        let sides = [Side::Left, Side::Right];
        let neighbor = |side: Side| beside.adj(side).is_some_and(|n| n.lane == toward);
        if let Some(side) = sides.into_iter().find(|&side| neighbor(side)) {
            return side;
        }
        let (from, to) = (beside.geometry(), self.lane(toward).geometry());
        let side_of = |t: f64| if t < 0.0 { Side::Right } else { Side::Left };
        let mut at = from.lane_pos(0.0, 0.0);
        let mut last = 0.0;
        for point in to.centerline() {
            at = from.world_to_lane_near(point, at);
            if at.s > from.length() {
                break;
            }
            last = at.t;
            if at.t.abs() >= SAME_POINT {
                return side_of(at.t);
            }
        }
        side_of(last)
    }

    /// Connects the end of `from` to the start of `to`. A lane may connect to itself.
    ///
    /// A lane's successors are kept in order from left to right, by the way they
    /// part, so a vehicle taking one knows at once which side of the others it is
    /// heading. Its predecessors keep the order they were connected in.
    ///
    /// The end of `from` and the start of `to` should coincide; [`SimNetwork::validate`]
    /// checks this.
    /// Panics if `from` already has `MAX_SUCCESSORS` successors or `to` already
    /// has `MAX_PREDECESSORS` predecessors, eight each.
    pub fn connect(&mut self, from: LaneId, to: LaneId) {
        assert!(self.lanes.contains_key(to), "no lane {to:?}");
        // Before the first it lies to the left of.
        let successors = self.lanes[from].successors();
        let index = successors
            .iter()
            .position(|&other| self.side_toward(other, to) == Side::Left)
            .unwrap_or(successors.len());
        let successors = &mut self.lanes[from].successors;
        assert!(
            !successors.is_full(),
            "{from:?} already has {MAX_SUCCESSORS} successors"
        );
        successors.insert(index, to);
        let predecessors = &mut self.lanes[to].predecessors;
        assert!(
            !predecessors.is_full(),
            "{to:?} already has {MAX_PREDECESSORS} predecessors"
        );
        predecessors.push(from);
        (self.changes.relinked).extend([(from, Some(End::End)), (to, Some(End::Start))]);
    }

    /// Makes `left` and `right` neighbors, `left` on the left of `right`, with a
    /// lane-change permission for each direction.
    ///
    /// Replaces any neighbors they already had on those sides.
    pub fn set_adjacent(
        &mut self,
        left: LaneId,
        right: LaneId,
        left_to_right: bool,
        right_to_left: bool,
    ) {
        let ends = [left, right].map(|l| 0.0..self.lane(l).geometry().length());
        self.set_adjacent_over(left, right, left_to_right, right_to_left, ends);
    }

    /// As [`SimNetwork::set_adjacent`], the two side by side only over `beside`,
    /// along `left` and `right` in turn: from where they start together to
    /// where the first of them ends, both square across there.
    pub fn set_adjacent_over(
        &mut self,
        left: LaneId,
        right: LaneId,
        left_to_right: bool,
        right_to_left: bool,
        beside: [std::ops::Range<f64>; 2],
    ) {
        assert!(left != right, "a lane can't neighbor itself");
        let [l, r] = beside;
        let to_right = Neighbor {
            lane: right,
            can_change: left_to_right,
            from: l.start,
            until: l.end,
        };
        let to_left = Neighbor {
            lane: left,
            can_change: right_to_left,
            from: r.start,
            until: r.end,
        };
        self.lanes[left].adj_right = Some(to_right);
        self.lanes[right].adj_left = Some(to_left);
        self.changes.relinked.extend([(left, None), (right, None)]);
    }

    /// Makes `lane` and `neighbor` no longer neighbors, whichever of them has the
    /// other as one.
    pub fn part(&mut self, lane: LaneId, neighbor: LaneId) {
        for (lane, other) in [(lane, neighbor), (neighbor, lane)] {
            let lane = &mut self.lanes[lane];
            lane.adj_left = lane.adj_left.filter(|n| n.lane != other);
            lane.adj_right = lane.adj_right.filter(|n| n.lane != other);
        }
        self.changes.relinked.extend([(lane, None), (neighbor, None)]);
    }

    /// Makes `lane` exit or a dead end, as [`Lane::with_exits`] does.
    ///
    /// Where it leads changes at its end, as a successor's would, so it
    /// counts as relinked there if this changes it.
    pub fn set_exits(&mut self, lane: LaneId, exits: bool) {
        if std::mem::replace(&mut self.lanes[lane].exits, exits) != exits {
            self.changes.relinked.push((lane, Some(End::End)));
        }
    }

    /// Checks the assumptions the simulation makes about a network, returning the
    /// first one broken:
    ///
    /// - Neighbors are mutual: a lane's neighbor on one side has it as its
    ///   neighbor on the other.
    /// - Neighboring lanes start and stop being side by side together, within
    ///   [`SAME_POINT`]: at their ends, unless one ends further on than the other,
    ///   as lanes at a skewed stop line do.
    /// - A lane's successors start where it ends, within [`SAME_POINT`].
    /// - No lane is its own successor: a loop is at least two lanes, so no
    ///   vehicle is on one lane twice.
    /// - Lane sections line up: the neighbor of a lane's successor, if it has
    ///   one, is a successor of the lane's neighbor, where the two run side by
    ///   side to their ends. A successor may have no neighbor where the lane
    ///   beside ends, as at a lane drop.
    ///
    /// The simulation relies on these to map a vehicle's path to the lanes beside
    /// it. A network that breaks them gives wrong leaders rather than an error, so
    /// check networks once they are built. It scans every lane, so it is not for
    /// hot paths.
    pub fn validate(&self) -> Result<(), NetworkError> {
        let point =
            |lane: &Lane, s: f64| lane.geometry().lane_to_world(lane.geometry().lane_pos(s, 0.0));
        for (id, lane) in self.lanes() {
            for side in [Side::Left, Side::Right] {
                let Some(neighbor) = lane.adj(side) else {
                    continue;
                };
                let beside = self.lane(neighbor.lane);
                if beside.adj(side.opposite()).map(|n| n.lane) != Some(id) {
                    return Err(NetworkError::OneWayNeighbor {
                        lane: id,
                        side,
                        neighbor: neighbor.lane,
                    });
                }
                // Where the stretch they are side by side over starts and ends
                // along the neighbor falls along this lane.
                let theirs = beside.adj(side.opposite()).expect("mutual");
                for (end, s) in [(End::Start, neighbor.from), (End::End, neighbor.until)] {
                    let at = match end {
                        End::Start => point(beside, theirs.from),
                        End::End => point(beside, theirs.until),
                    };
                    let along =
                        lane.geometry().world_to_lane_near(at, lane.geometry().lane_pos(s, 0.0)).s;
                    if (along - s).abs() >= SAME_POINT {
                        let offset = along - s;
                        return Err(NetworkError::NotAligned {
                            lane: id,
                            neighbor: neighbor.lane,
                            end,
                            offset,
                        });
                    }
                }
                // Running on alone past it, its successors needn't line up.
                let to_end = neighbor.until >= lane.geometry().length() - SAME_POINT
                    && theirs.until >= beside.geometry().length() - SAME_POINT;
                for &successor in lane.successors().iter().filter(|_| to_end) {
                    let Some(next) = self.lane(successor).adj(side) else {
                        continue;
                    };
                    if !beside.successors().contains(&next.lane) {
                        return Err(NetworkError::SectionMismatch {
                            lane: id,
                            side,
                            neighbor: neighbor.lane,
                            successor,
                            beside: next.lane,
                        });
                    }
                }
            }
            // A vehicle crossing a lane's own seam would be on it twice, its
            // rear at the end and its front at the start: so a vehicle has at
            // most one record on any lane, a loop is at least two lanes.
            if lane.successors().contains(&id) {
                return Err(NetworkError::OwnSuccessor { lane: id });
            }
            for &successor in lane.successors() {
                let gap = point(lane, lane.geometry().length())
                    .distance(point(self.lane(successor), 0.0));
                if gap >= SAME_POINT {
                    return Err(NetworkError::Disconnected { lane: id, successor, gap });
                }
            }
        }
        Ok(())
    }

    /// Groups `lanes` into a junction, which keeps vehicles on them apart.
    /// Where they conflict the simulation works out from their links, as it
    /// takes the network on: whether two lanes merge, diverge or follow one
    /// another.
    ///
    /// Two lanes conflict if they merge, leading into the same lane, or if their
    /// outlines overlap and they are not one after the other, neighbours, or
    /// branches of a fork, overlapping only from where both start until they
    /// part: told by their geometry, not by whether they share a predecessor,
    /// as a hook turn's second leg crosses the way straight on from the lane
    /// its first leg forks from. Vehicles on a fork's branches are kept apart
    /// by joining every branch, and on lanes one after the other or neighbours
    /// by their leader searches. A crossing's ends slant across each lane, as a
    /// skewed line does, fitted conservatively to the other lane's outline (see
    /// `slanted_overlap`).
    ///
    /// Panics if a lane is already in a junction, or if `lanes` has more than
    /// `u16::MAX` lanes.
    pub fn add_junction(&mut self, lanes: &[LaneId]) -> JunctionId {
        let id = self.junctions.insert(Junction::default());
        self.set_junction(id, lanes);
        id
    }

    /// Replaces a junction's lanes with `lanes`, keeping its id, so that its
    /// queue carries on in a simulation running the network. Lanes it no
    /// longer has are in no junction.
    ///
    /// Panics if the junction or a lane isn't in the network, a lane is
    /// already in another junction, or `lanes` has more than `u16::MAX` lanes.
    pub fn set_junction(&mut self, id: JunctionId, lanes: &[LaneId]) {
        assert!(
            lanes.len() <= u16::MAX as usize,
            "too many lanes in one junction"
        );
        let old = std::mem::take(&mut self.junctions[id].lanes);
        for &lane in &old {
            if !lanes.contains(&lane) {
                if let Some(lane) = self.lanes.get_mut(lane) {
                    lane.junction = None;
                }
                self.changes.relinked.push((lane, None));
            }
        }
        for (i, &lane) in lanes.iter().enumerate() {
            let entry = &mut self.lanes[lane].junction;
            assert!(
                entry.is_none_or(|(j, _)| j == id),
                "a lane belongs to at most one junction"
            );
            *entry = Some((id, i as u16));
            if !old.contains(&lane) {
                self.changes.relinked.push((lane, None));
            }
        }
        self.junctions[id].lanes = lanes.to_vec();
        self.changes.junctions.push(id);
    }

    /// Removes a junction and returns the lanes it had, which stay, in no
    /// junction.
    ///
    /// Panics if it isn't in the network.
    pub fn remove_junction(&mut self, id: JunctionId) -> Vec<LaneId> {
        let lanes = self.junction(id).lanes.clone();
        self.set_junction(id, &[]);
        self.junctions.remove(id);
        lanes
    }

    /// Whether a junction with the given id is in the network: an id stays
    /// unique, so one whose junction was removed is never valid again.
    pub fn contains_junction(&self, id: JunctionId) -> bool {
        self.junctions.contains_key(id)
    }

    /// Where each ordered pair of `lanes` conflicts, if they do: `n²` entries,
    /// the row the lane it is seen from, each pair both ways round. It
    /// compares every pair of lanes, segment by segment, so it is for edits,
    /// not for hot paths.
    pub(crate) fn conflicts_among(&self, lanes: &[LaneId]) -> Vec<Option<Conflict>> {
        let n = lanes.len();
        let mut conflicts = vec![None; n * n];
        // Each lane's outline, built once for every pair it is in.
        let outlines: Vec<_> =
            lanes.iter().map(|&lane| self.lane(lane).geometry().pieces_outline()).collect();
        for i in 0..n {
            for j in i + 1..n {
                let (a, b) = (&outlines[i], &outlines[j]);
                let Some((kind, [mine, theirs])) = self.conflict([lanes[i], lanes[j]], [a, b])
                else {
                    continue;
                };
                let (mut mine, mut theirs, mut slopes) = (mine, theirs, [[0.0; 2]; 2]);
                if kind == ConflictKind::Cross {
                    (mine, slopes[0]) = slanted_overlap(a.lane(), b, &mine);
                    (theirs, slopes[1]) = slanted_overlap(b.lane(), a, &theirs);
                }
                let flipped = [slopes[1], slopes[0]];
                conflicts[i * n + j] =
                    Some(Conflict { kind, mine: mine.clone(), theirs: theirs.clone(), slopes });
                conflicts[j * n + i] =
                    Some(Conflict { kind, mine: theirs, theirs: mine, slopes: flipped });
            }
        }
        conflicts
    }

    /// Works out again each lane's curvature bound, which a saved network
    /// leaves out.
    pub(crate) fn derive_curvatures(&mut self) {
        for lane in self.lanes.values_mut() {
            lane.geometry_mut().derive_curvature();
        }
    }

    /// How two lanes conflict, if they do, and the stretch of each in which they
    /// overlap: lanes into the same lane merge, and any others whose outlines
    /// overlap cross, but for lanes one after the other, neighbours, and lanes
    /// that overlap only from where both start until they part. A merge where
    /// the outlines don't overlap gets the lanes' ends.
    fn conflict(
        &self,
        [a, b]: [LaneId; 2],
        [outline_a, outline_b]: [&Outline; 2],
    ) -> Option<(ConflictKind, [Range<f64>; 2])> {
        let (lane_a, lane_b) = (self.lane(a), self.lane(b));
        let shares = |x: &[LaneId], y: &[LaneId]| x.iter().any(|l| y.contains(l));
        let (overlap, part_from_start) = outline_a.overlap(outline_b);
        if shares(lane_a.successors(), lane_b.successors()) {
            let ends = [lane_a, lane_b].map(|l| l.geometry().length()..l.geometry().length());
            return Some((ConflictKind::Merge, overlap.unwrap_or(ends)));
        }
        // One after the other, in a run of lanes or linked, or neighbours: they
        // only touch.
        let linked = self.leads_to(a, b)
            || self.leads_to(b, a)
            || lane_a.successors().contains(&b)
            || lane_b.successors().contains(&a)
            || [Side::Left, Side::Right]
                .iter()
                .any(|&side| lane_a.adj(side).is_some_and(|n| n.lane == b));
        if linked {
            return None;
        }
        // Lanes that overlap only from where both start until they part, as a
        // fork's branches do, are car following's; any others that overlap
        // cross, however they are linked, as a hook turn's second leg crosses
        // the way on of the lane its first leg forks from.
        let ranges = overlap?;
        (!part_from_start).then_some((ConflictKind::Cross, ranges))
    }

    /// The first lane of the run of lanes in `lane`'s junction that it ends,
    /// each the only lane leading into the next: where a connector split into
    /// pieces starts.
    pub(crate) fn first_in_junction(&self, mut lane: LaneId) -> LaneId {
        let junction = self.lane(lane).junction;
        while let [p] = self.lane(lane).predecessors()[..]
            && junction.is_some()
            && self.lane(p).junction.map(|j| j.0) == junction.map(|j| j.0)
            && p != lane
        {
            lane = p;
        }
        lane
    }

    /// Whether a vehicle following `now`, its body on `lane` though it isn't
    /// headed there, has left it behind: `lane` comes before `now` in the same
    /// connector, or `now` is out of `lane`'s junction, so its body lingers as
    /// it leaves. Otherwise its body only overlaps `lane` beside its own, whose
    /// conflicts are its own lanes'.
    pub(crate) fn left_behind(&self, now: LaneId, lane: LaneId) -> bool {
        let junction = self.lane(lane).junction.map(|j| j.0);
        self.lane(now).junction.map(|j| j.0) != junction || self.leads_to(now, lane)
    }

    /// Whether `from` leads to `to` through that run of lanes: `to` comes
    /// before it, in the same connector.
    pub(crate) fn leads_to(&self, from: LaneId, to: LaneId) -> bool {
        let first = self.first_in_junction(from);
        let mut lane = from;
        while lane != first {
            lane = self.lane(lane).predecessors()[0];
            if lane == to {
                return true;
            }
        }
        false
    }

    /// The `s` along `a` after which `a`'s centerline never closes in on `b`'s
    /// again: `f64::INFINITY` if they lead into the same lane, and 0 if it never
    /// does, as where they fork.
    pub(crate) fn diverge(&self, a: LaneId, b: LaneId) -> f64 {
        let (la, lb) = (self.lane(a), self.lane(b));
        if la.successors().iter().any(|s| lb.successors().contains(s)) {
            return f64::INFINITY;
        }
        let (ga, gb) = (la.geometry(), lb.geometry());
        let point = |s: f64| ga.lane_to_world(ga.lane_pos(s, 0.0));
        // Both centerlines are piecewise straight, so the separation runs straight
        // between their vertices: at `a`'s own, and where `b`'s are beside it.
        let mut hint = ga.world_to_lane(gb.centerline().next().expect("a lane has vertices"));
        let beside = gb.centerline().map(|p| {
            hint = ga.world_to_lane_near(p, hint);
            hint.s
        });
        let mut stations: Vec<f64> = ga.vertex_s().chain(beside).collect();
        stations.retain(|s| (0.0..=ga.length()).contains(s));
        stations.sort_by(f64::total_cmp);
        stations.dedup();
        let mut hint = gb.world_to_lane(point(0.0));
        let (mut previous, mut last) = (None, 0.0);
        for (i, &s) in stations.iter().enumerate() {
            let q = gb.world_to_lane_near(point(s), hint);
            hint = q;
            // Beside `b`, where it is along it; elsewhere `b` has ended or not begun.
            let separation = (0.0..=gb.length()).contains(&q.s).then_some(q.t.abs());
            match (previous, separation) {
                // Rounding to the grid alone can't close it in.
                (Some(p), Some(q)) if q < p - SAME_POINT => last = s,
                (None, Some(_)) if i > 0 => last = s,
                _ => {}
            }
            previous = separation;
        }
        last
    }

    /// Whether two lanes overlap only from where both start until they part,
    /// as a fork's branches do (see [`LaneGeometry::part_from_start`]): car
    /// following keeps vehicles on them apart, so in a junction they don't
    /// conflict.
    pub(crate) fn part_from_start(&self, a: LaneId, b: LaneId) -> bool {
        self.lane(a).geometry().part_from_start(self.lane(b).geometry())
    }

    /// The junction with the given id. Panics if it doesn't exist.
    pub fn junction(&self, id: JunctionId) -> &Junction {
        &self.junctions[id]
    }

    /// All junctions with their ids.
    pub fn junctions(&self) -> impl Iterator<Item = (JunctionId, &Junction)> {
        self.junctions.iter()
    }

    /// The lane with the given id. Panics if it doesn't exist.
    pub fn lane(&self, id: LaneId) -> &Lane {
        &self.lanes[id]
    }

    /// Whether a lane with the given id is in the network: an id stays unique,
    /// so one whose lane was removed is never valid again.
    pub fn contains_lane(&self, id: LaneId) -> bool {
        self.lanes.contains_key(id)
    }

    /// Each of `lanes`, one after another, with its place among them and where
    /// it starts along them, the first at `from` and each next one the lengths
    /// of those before it on.
    pub(crate) fn starts<'a>(
        &'a self,
        lanes: &'a [LaneId],
        from: f64,
    ) -> impl Iterator<Item = (usize, LaneId, f64)> + 'a {
        lanes.iter().enumerate().scan(from, move |start, (k, &lane)| {
            let at = *start;
            *start += self.lane(lane).geometry().length();
            Some((k, lane, at))
        })
    }

    /// Where the `k`th of `lanes`, one after another, starts along them: the
    /// lengths of those before it.
    pub(crate) fn start_of(&self, lanes: &[LaneId], k: usize) -> f64 {
        lanes[..k].iter().map(|&l| self.lane(l).geometry().length()).sum()
    }

    /// The point `s` along `path`, `offset(s)` across it: on its lanes'
    /// polylines one after another, as the lane `s` is on maps it, running on
    /// straight past the path's ends. Vehicles' front axles follow it as it is,
    /// kinks and all, and their rear axles trail smoothly (see `docs/DESIGN.md`,
    /// Vehicle kinematics).
    ///
    /// It finds the segment `s` is on from `hint`, and leaves it there for the
    /// next call (see [`SegHint`]).
    pub(crate) fn point_along(
        &self,
        path: &[LaneId],
        s: f64,
        offset: impl Fn(f64) -> f64,
        hint: &mut SegHint,
    ) -> DVec2 {
        let (k, base) = self.lane_at(path, s);
        let s = s - base;
        let geometry = self.lane(path[k]).geometry();
        let seg = match hint.0 {
            Some((lane, i)) if lane == path[k] => geometry.seg_index_from(s, i as usize),
            _ => geometry.seg_index(s),
        };
        *hint = SegHint(Some((path[k], seg as u32)));
        geometry.segment_point(seg, s, offset(base + s))
    }

    /// Which way `path` runs on from `s` along it, as
    /// [`SimNetwork::point_along`] places points: the direction of its segment
    /// there, the one after where `s` is at a vertex.
    pub(crate) fn direction_along(&self, path: &[LaneId], s: f64) -> DVec2 {
        let (k, base) = self.lane_at(path, s);
        let geometry = self.lane(path[k]).geometry();
        geometry.tangent_at(geometry.lane_pos(s - base, 0.0))
    }

    /// Which of `path`'s lanes `s` along it is on, by its place in `path`, and
    /// where that lane starts along it: the last, where `s` runs past its end.
    pub(crate) fn lane_at(&self, path: &[LaneId], mut s: f64) -> (usize, f64) {
        let mut k = 0;
        let mut base = 0.0;
        while k + 1 < path.len() {
            let length = self.lane(path[k]).geometry().length();
            if s < length {
                break;
            }
            s -= length;
            base += length;
            k += 1;
        }
        (k, base)
    }

    /// All lanes with their ids.
    pub fn lanes(&self) -> impl Iterator<Item = (LaneId, &Lane)> {
        self.lanes.iter()
    }

    /// `value` for each lane, as the simulation keeps beside them.
    pub(crate) fn per_lane<T: Clone>(&self, value: T) -> PerLane<T> {
        self.lanes.keys().map(|id| (id, value.clone())).collect()
    }

    /// How many lanes the network has.
    pub fn lane_count(&self) -> usize {
        self.lanes.len()
    }
}

/// Where `a` overlaps `b`'s outline, about `range` along `a`, as two slanted
/// lines in `a`'s coordinates (see [`Conflict::slopes`]): across `a`'s width,
/// where each of its lines `t` to the side first comes inside `b`'s outline,
/// the start fitted never later than any of them, and where each last leaves,
/// the end fitted never earlier. The stretch's ends are where the lines cross
/// the centreline, with their slopes.
fn slanted_overlap(
    a: &geometry::LaneGeometry,
    outline: &Outline,
    range: &std::ops::Range<f64>,
) -> (std::ops::Range<f64>, [f64; 2]) {
    /// How finely each line across `a` is searched, in meters along it,
    /// before each edge found is refined by halving.
    const STEP: f64 = 0.05;
    let mid = a.lane_pos(0.5 * (range.start + range.end), 0.0);
    let (left, right) = (
        a.half_width(mid, Side::Left),
        -a.half_width(mid, Side::Right),
    );
    let (from, to) = (
        (range.start - 3.0).max(0.0),
        (range.end + 3.0).min(a.length()),
    );
    let steps = ((to - from) / STEP).ceil() as usize;
    // How far a step moves a point on any of the lines at most, in meters.
    let reach = STEP * a.max_stretch(left.max(-right));
    let point = |s: f64, t: f64| a.lane_to_world(a.lane_pos(s, t));
    // The first step from `k` on, `by` one at a time, whose point is inside
    // `b`, if any. A point outside every one of `b`'s pieces' bounds is
    // outside, as are the next steps' points nearer than it is to them: each
    // is skipped, for an answer bit for bit that of trying every step.
    let first_inside = |t: f64, mut k: isize, by: isize| {
        while (0..=steps as isize).contains(&k) {
            let s = (from + k as f64 * STEP).min(to);
            let p = point(s, t);
            let clearance = outline.clearance(p);
            if clearance > 0.0 {
                // Less a nanometre for rounding, far more than it can be.
                let skip = ((clearance - 1e-9) / reach).floor().max(0.0) as isize;
                k += by * (skip + 1);
            } else if outline.contains(p) {
                return Some(k as usize);
            } else {
                k += by;
            }
        }
        None
    };
    let mut starts = Vec::new();
    let mut ends = Vec::new();
    for t in [right, 0.5 * right, 0.0, 0.5 * left, left] {
        let at = |k: usize| (from + k as f64 * STEP).min(to);
        // Between a step outside and one inside, where the line crosses the
        // outline, by halving, testing only the pieces near enough to the
        // step outside for a point between them to be in.
        let edge = |mut outside: f64, mut within: f64| {
            let near = outline.around(point(outside, t), reach + 1e-9);
            for _ in 0..40 {
                let mid = 0.5 * (outside + within);
                if near.contains(point(mid, t)) {
                    within = mid;
                } else {
                    outside = mid;
                }
            }
            within
        };
        let Some(first) = first_inside(t, 0, 1) else {
            continue;
        };
        let last = first_inside(t, steps as isize, -1).expect("one is inside");
        let enters = if first == 0 {
            at(0)
        } else {
            edge(at(first - 1), at(first))
        };
        let leaves = if last == steps {
            at(steps)
        } else {
            edge(at(last + 1), at(last))
        };
        starts.push((t, enters));
        ends.push((t, leaves));
    }
    if starts.is_empty() {
        return (range.clone(), [0.0; 2]);
    }
    // And every corner of `b`'s outline within it, as a point of the outline
    // where it is. `b`'s outline is the union of a quadrilateral for each of
    // its segments, and along a straight lane, where a line across first
    // enters one is piecewise linear in how far across it is, bending only at
    // its corners on that side, which lie on it; its other corners lie beyond.
    // So a line no later than every corner, and than where the lines across
    // at the lane's edges first enter, is no later anywhere; and likewise
    // where they leave. Exact but for the lane bending.
    for corner in outline.corners() {
        let pos = a.world_to_lane(corner);
        let within = right < pos.t && pos.t < left && (from..=to).contains(&pos.s);
        if within && a.lane_to_world(pos).distance(corner) < 1e-6 {
            starts.push((pos.t, pos.s));
            ends.push((pos.t, pos.s));
        }
    }
    let (start, start_slope) = geometry::fit_before(&starts);
    let (end, end_slope) = geometry::fit_after(&ends);
    (start..end.max(start), [start_slope, end_slope])
}

#[cfg(test)]
mod test {
    use glam::DVec2;

    use super::*;
    use crate::network::lane_id;

    /// [`slanted_overlap`] as it was before it skipped steps and tested only
    /// the pieces near a point, trying every step against every piece: what
    /// it must still give, bit for bit.
    fn slanted_overlap_reference(
        a: &geometry::LaneGeometry,
        b: &geometry::LaneGeometry,
        range: &std::ops::Range<f64>,
    ) -> (std::ops::Range<f64>, [f64; 2]) {
        /// How finely each line across `a` is searched, in meters along it,
        /// before each edge found is refined by halving.
        const STEP: f64 = 0.05;
        let mid = a.lane_pos(0.5 * (range.start + range.end), 0.0);
        let (left, right) = (
            a.half_width(mid, Side::Left),
            -a.half_width(mid, Side::Right),
        );
        let (from, to) = (
            (range.start - 3.0).max(0.0),
            (range.end + 3.0).min(a.length()),
        );
        let steps = ((to - from) / STEP).ceil() as usize;
        let mut starts = Vec::new();
        let mut ends = Vec::new();
        for t in [right, 0.5 * right, 0.0, 0.5 * left, left] {
            let at = |k: usize| (from + k as f64 * STEP).min(to);
            let inside = |s: f64| b.contains(a.lane_to_world(a.lane_pos(s, t)));
            // Between a step outside and one inside, where the line crosses the
            // outline, by halving.
            let edge = |mut outside: f64, mut within: f64| {
                for _ in 0..40 {
                    let mid = 0.5 * (outside + within);
                    if inside(mid) {
                        within = mid;
                    } else {
                        outside = mid;
                    }
                }
                within
            };
            let Some(first) = (0..=steps).find(|&k| inside(at(k))) else {
                continue;
            };
            let last = (0..=steps).rev().find(|&k| inside(at(k))).expect("one is inside");
            let enters = if first == 0 {
                at(0)
            } else {
                edge(at(first - 1), at(first))
            };
            let leaves = if last == steps {
                at(steps)
            } else {
                edge(at(last + 1), at(last))
            };
            starts.push((t, enters));
            ends.push((t, leaves));
        }
        if starts.is_empty() {
            return (range.clone(), [0.0; 2]);
        }
        // And every corner of `b`'s outline within it, as a point of the outline
        // where it is. `b`'s outline is the union of a quadrilateral for each of
        // its segments, and along a straight lane, where a line across first
        // enters one is piecewise linear in how far across it is, bending only at
        // its corners on that side, which lie on it; its other corners lie beyond.
        // So a line no later than every corner, and than where the lines across
        // at the lane's edges first enter, is no later anywhere; and likewise
        // where they leave. Exact but for the lane bending.
        for corner in b.quad_corners() {
            let pos = a.world_to_lane(corner);
            let within = right < pos.t && pos.t < left && (from..=to).contains(&pos.s);
            if within && a.lane_to_world(pos).distance(corner) < 1e-6 {
                starts.push((pos.t, pos.s));
                ends.push((pos.t, pos.s));
            }
        }
        let (start, start_slope) = geometry::fit_before(&starts);
        let (end, end_slope) = geometry::fit_after(&ends);
        (start..end.max(start), [start_slope, end_slope])
    }

    #[test]
    fn a_junction_s_overlaps_and_slanted_ends_are_bit_for_bit_those_worked_out_the_slow_way() {
        use rand::rngs::Xoshiro256PlusPlus;
        use rand::{RngExt, SeedableRng};

        let road = crate::simulation::test::alone();
        let mut rng = Xoshiro256PlusPlus::seed_from_u64(7);
        let (mut crossings, mut parting, mut junctions) = (0, 0, 0);
        while junctions < 500 {
            // Lanes through a junction about 30 m across, each from a way in
            // on its edge to a way out, a cubic Bézier sampled finely or
            // coarsely, easing between two widths; some straight.
            let lanes: Vec<Lane> = (0..rng.random_range(4..9))
                .filter_map(|_| {
                    let radius = rng.random_range(10.0..20.0);
                    // Half from one of four ways in and out, so some fork
                    // and some merge.
                    let [p0, p3] = [0; 2].map(|_| match rng.random_range(0..8) {
                        k @ 0..4 => {
                            DVec2::from_angle(k as f64 * std::f64::consts::FRAC_PI_2) * 15.0
                        }
                        _ => {
                            DVec2::from_angle(rng.random_range(0.0..std::f64::consts::TAU)) * radius
                        }
                    });
                    // Not back out the way it came in, which would double
                    // back on itself.
                    if p0.distance(p3) < 1.0 {
                        return None;
                    }
                    let pull = rng.random_range(0.2..0.6);
                    let (p1, p2) = (p0 * (1.0 - pull), p3 * (1.0 - pull));
                    let n = if rng.random_range(0..4) == 0 {
                        1
                    } else {
                        rng.random_range(2..40)
                    };
                    let [w0, w1] = [0; 2].map(|_| rng.random_range(1.2..2.0));
                    let (points, half_widths): (Vec<DVec2>, Vec<[f64; 2]>) = (0..=n)
                        .map(|k| {
                            let u = k as f64 / n as f64;
                            let v = 1.0 - u;
                            let point = v * v * v * p0
                                + 3.0 * v * v * u * p1
                                + 3.0 * v * u * u * p2
                                + u * u * u * p3;
                            let w = w0 + (w1 - w0) * u;
                            (point, [w, w * rng.random_range(0.9..1.1)])
                        })
                        .unzip();
                    Lane::with_half_widths(&points, &half_widths, 14.0, road).ok()
                })
                .collect();
            if lanes.len() < 2 {
                continue;
            }
            junctions += 1;
            for (i, a) in lanes.iter().enumerate() {
                for b in &lanes[i + 1..] {
                    let (a, b) = (a.geometry(), b.geometry());
                    let (outline_a, outline_b) = (a.pieces_outline(), b.pieces_outline());
                    let (overlap, parts) = outline_a.overlap(&outline_b);
                    let bits =
                        |values: &[f64]| values.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
                    let range_bits = |ranges: Option<[Range<f64>; 2]>| {
                        ranges.map(|[a, b]| bits(&[a.start, a.end, b.start, b.end]))
                    };
                    assert_eq!(
                        range_bits(overlap.clone()),
                        range_bits(a.overlap_reference(b))
                    );
                    assert_eq!(parts, a.part_from_start_reference(b));
                    parting += usize::from(parts);
                    let Some([mine, theirs]) = overlap else {
                        continue;
                    };
                    crossings += 1;
                    for (a, b, range) in [(a, &outline_b, &mine), (b, &outline_a, &theirs)] {
                        let (fast, [fast_start, fast_end]) = slanted_overlap(a, b, range);
                        let (slow, [slow_start, slow_end]) =
                            slanted_overlap_reference(a, b.lane(), range);
                        assert_eq!(
                            bits(&[fast.start, fast.end, fast_start, fast_end]),
                            bits(&[slow.start, slow.end, slow_start, slow_end]),
                            "junction {junctions}"
                        );
                    }
                }
            }
        }
        assert!(
            crossings > 1000 && parting > 20,
            "{crossings} overlap, {parting} part"
        );
    }

    #[test]
    fn a_crossing_s_ends_slant_across_each_lane_no_later_and_no_earlier_than_the_other() {
        // A lane east through the origin, and one crossing it at 60°.
        let road = crate::simulation::test::alone();
        let across = DVec2::from_angle(60f64.to_radians());
        let lanes = vec![
            Lane::new(
                &[DVec2::new(-20.0, 0.0), DVec2::new(20.0, 0.0)],
                3.5,
                14.0,
                road,
            )
            .unwrap(),
            Lane::new(&[-20.0 * across, 20.0 * across], 3.5, 14.0, road).unwrap(),
        ];
        let mut net = SimNetwork::new();
        let ids = net.add_lanes(lanes.into_iter());
        net.add_junction(&ids);
        let conflict = net.conflicts_among(&ids)[1].clone().unwrap();
        let [start_slope, end_slope] = conflict.slopes[0];
        assert!(start_slope != 0.0 && end_slope != 0.0, "slanted");
        let (a, b) = (
            net.lane(lane_id(0)).geometry(),
            net.lane(lane_id(1)).geometry(),
        );
        // Each line across the first lane, where it enters the second and
        // where it leaves, found finely.
        for i in 0..=10 {
            let t = -1.75 + 0.35 * i as f64;
            let inside: Vec<f64> = (0..=40_000)
                .map(|k| k as f64 * 0.001)
                .filter(|&s| b.contains(a.lane_to_world(a.lane_pos(s, t))))
                .collect();
            let (enters, leaves) = (inside[0], inside[inside.len() - 1]);
            let start = conflict.mine.start + start_slope * t;
            let end = conflict.mine.end + end_slope * t;
            assert!(
                start <= enters && enters - start < 0.2,
                "{start} for {enters} at {t}"
            );
            assert!(
                end >= leaves && end - leaves < 0.2,
                "{end} for {leaves} at {t}"
            );
        }
    }

    #[test]
    fn a_crossing_s_start_is_no_later_than_a_corner_of_the_other_lane_between_its_lines_across() {
        // A lane east through the origin, and a narrow one making a tight
        // U-turn whose nose faces back along it, furthest back 1.3 m left of
        // its centreline: between the lines across it at 0.875 m and 1.75 m.
        let road = crate::simulation::test::alone();
        let nose = (1..10).map(|k| {
            let angle = (90.0 + 18.0 * k as f64).to_radians();
            DVec2::new(0.0, 1.3) + 0.7 * DVec2::from_angle(angle)
        });
        let mut turning = vec![DVec2::new(20.0, 2.0), DVec2::new(0.0, 2.0)];
        turning.extend(nose);
        turning.extend([DVec2::new(0.0, 0.6), DVec2::new(20.0, 0.6)]);
        let straight = [DVec2::new(-20.0, 0.0), DVec2::new(20.0, 0.0)];
        let a = Lane::new(&straight, 3.5, 14.0, road).unwrap().geometry().clone();
        let b = Lane::new(&turning, 1.0, 14.0, road).unwrap().geometry().clone();
        let (range, [slope, _]) = slanted_overlap(&a, &b.pieces_outline(), &(15.0..40.0));
        // Each line across the first lane, finely, where it enters the second.
        for i in 0..=70 {
            let t = -1.75 + 0.05 * i as f64;
            let enters = (0..=40_000)
                .map(|k| k as f64 * 0.001)
                .find(|&s| b.contains(a.lane_to_world(a.lane_pos(s, t))));
            let Some(enters) = enters else { continue };
            let start = range.start + slope * t;
            assert!(start <= enters + 1e-9, "{start} for {enters} at {t}");
        }
    }

    /// A lane 3.5 m wide running north up a bay from 10 m south of the
    /// origin, turning right onto east at `radius` from the origin, its
    /// centreline sampled to 1 cm of sagitta, as the network samples curves,
    /// and running on east for 10 m: a hook turn's second leg.
    fn hook_leg(radius: f64) -> Lane {
        let centre = DVec2::new(radius, 0.0);
        // A chord with 1 cm of sagitta, c² / 8R, turns c / R.
        let chord = (8.0 * radius * 0.01f64).sqrt();
        let n = (std::f64::consts::FRAC_PI_2 * radius / chord).ceil() as usize;
        let mut points = vec![DVec2::new(0.0, -10.0)];
        points.extend((0..=n).map(|k| {
            let angle = std::f64::consts::PI - std::f64::consts::FRAC_PI_2 * k as f64 / n as f64;
            centre + radius * DVec2::from_angle(angle)
        }));
        points.push(DVec2::new(radius + 10.0, radius));
        Lane::new(&points, 3.5, 14.0, crate::simulation::test::alone()).unwrap()
    }

    /// How much later than the true boundary, and how much earlier, a
    /// crossing's fitted ends are across the bending lane: along lines across
    /// it every 5 cm, where each enters and leaves the other lane, found to the
    /// millimetre. Positive lateness means a corner there touches the other
    /// lane before the junction counts it as in the conflict.
    fn slant_errors(
        bent: &geometry::LaneGeometry,
        other: &geometry::LaneGeometry,
    ) -> Option<[f64; 4]> {
        let [range, _] = bent.overlap(other)?;
        let (range, [start_slope, end_slope]) =
            slanted_overlap(bent, &other.pieces_outline(), &range);
        let [mut start_late, mut start_early, mut end_early, mut end_late] = [f64::MIN; 4];
        for i in 0..=70 {
            let t = -1.75 + 0.05 * i as f64;
            let inside: Vec<f64> = (0..=(bent.length() * 1000.0) as usize)
                .map(|k| k as f64 * 0.001)
                .filter(|&s| other.contains(bent.lane_to_world(bent.lane_pos(s, t))))
                .collect();
            let (Some(&enters), Some(&leaves)) = (inside.first(), inside.last()) else {
                continue;
            };
            let start = range.start + start_slope * t;
            let end = range.end + end_slope * t;
            start_late = start_late.max(start - enters);
            start_early = start_early.max(enters - start);
            end_early = end_early.max(leaves - end);
            end_late = end_late.max(end - leaves);
        }
        Some([start_late, start_early, end_early, end_late])
    }

    #[test]
    fn a_crossing_s_slanted_ends_hold_across_a_hook_turn_s_tight_bend() {
        // The bend crossed by a lane 3.5 m wide running north, as the turner's
        // own approach's straight-on lane through, beside the bay, wherever
        // across the bend it falls: its centreline from 3.6 m east of the
        // bay's, just clear of it, to where it crosses only the run east
        // beyond the bend. Measured, at radii from 4 m to 8 m: the ends are
        // never more than a few millimetres on the wrong side of the true boundary, the
        // start up to 1.5 m early where the crossing meets the bend at its
        // shallowest, near the bay, and under 0.5 m early elsewhere, and the
        // end up to 0.15 m late.
        for radius in [4.0, 5.0, 6.0, 8.0] {
            let leg = hook_leg(radius);
            let (from, to) = (3.6, radius + 2.0);
            for k in 0..=10 {
                let x = from + (to - from) * k as f64 / 10.0;
                let straight = [DVec2::new(x, -20.0), DVec2::new(x, 20.0)];
                let other =
                    Lane::new(&straight, 3.5, 14.0, crate::simulation::test::alone()).unwrap();
                let [start_late, start_early, end_early, end_late] =
                    slant_errors(leg.geometry(), other.geometry()).expect("they cross");
                let at = format!("radius {radius} m, crossing at x = {x:.2} m");
                assert!(start_late < 0.003, "start {start_late:.3} m late, {at}");
                assert!(end_early < 0.003, "end {end_early:.3} m early, {at}");
                assert!(start_early < 1.6, "start {start_early:.3} m early, {at}");
                assert!(end_late < 0.2, "end {end_late:.3} m late, {at}");
            }
        }
    }

    fn network(lanes: usize) -> SimNetwork {
        let lane = || {
            Lane::new(
                &[DVec2::ZERO, DVec2::X * 10.0],
                3.5,
                14.0,
                crate::simulation::test::alone(),
            )
            .unwrap()
        };
        let mut net = SimNetwork::new();
        net.add_lanes((0..lanes).map(|_| lane()));
        net
    }

    #[test]
    fn the_tests_lane_ids_are_a_fresh_network_s() {
        let net = network(3);
        let ids: Vec<LaneId> = net.lanes().map(|(id, _)| id).collect();
        assert_eq!(ids, (0..3).map(lane_id).collect::<Vec<_>>());
        assert!(ids.iter().map(|&id| lane_index(id)).eq(0..3));
    }

    #[test]
    fn removing_a_lane_unlinks_it_and_its_id_is_never_reused() {
        let mut net = two_sections();
        net.connect(lane_id(0), lane_id(2));
        net.connect(lane_id(1), lane_id(3));
        let [a, b, c, d] = [0, 1, 2, 3].map(lane_id);
        net.take_changes();
        // The second section, again, one lane narrower.
        net.remove_lane(c);
        net.remove_lane(d);
        let new = net.add_lane(straight(50.0, 100.0, 0.0));
        assert!(new != c && new != d);
        assert!(!net.contains_lane(c) && !net.contains_lane(d));
        assert!(net.contains_lane(a) && net.contains_lane(b) && net.contains_lane(new));
        // Links to the removed lanes are gone, and none are made to the new one.
        assert!(net.lane(a).successors().is_empty() && net.lane(b).successors().is_empty());
        assert!(net.lane(new).predecessors().is_empty());
        assert_eq!(net.lanes().count(), 3);
        assert_eq!(net.validate(), Ok(()));
        // The network kept track.
        let changes = net.take_changes();
        assert_eq!(changes.added, [new]);
        assert!(changes.removed.iter().map(|(id, _)| *id).eq([c, d]));
        // At their ends alone: their neighbors and starts are as they were.
        assert_eq!(ends_relinked(&changes, a), [End::End]);
        assert_eq!(ends_relinked(&changes, b), [End::End]);
        assert!(
            changes
                .relinked
                .iter()
                .all(|&(lane, end)| lane == c || lane == d || end.is_some())
        );
        assert!(changes.controlled.is_empty() && changes.junctions.is_empty());
    }

    /// Which ends of `lane` `changes` has relinked, start first, each once.
    fn ends_relinked(changes: &Changes, lane: LaneId) -> Vec<End> {
        let relinked = |end| changes.relinked.contains(&(lane, Some(end)));
        [End::Start, End::End].into_iter().filter(|&end| relinked(end)).collect()
    }

    #[test]
    fn the_network_notes_which_ends_of_a_lane_were_relinked() {
        // Three sections one after another, and a lane on its own.
        let mut net = network(4);
        let [a, b, c, alone] = [0, 1, 2, 3].map(lane_id);
        net.take_changes();
        net.connect(a, b);
        net.connect(b, c);
        let changes = net.take_changes();
        // Its successors changed, its predecessors, both, or neither.
        assert_eq!(ends_relinked(&changes, a), [End::End]);
        assert_eq!(ends_relinked(&changes, c), [End::Start]);
        assert_eq!(ends_relinked(&changes, b), [End::Start, End::End]);
        assert!(!changes.relinked.iter().any(|&(lane, _)| lane == alone));
        // Linked beside, or into a junction, a lane is relinked at neither
        // end.
        net.set_adjacent(a, alone, true, true);
        net.declare_overlap(b, alone);
        net.add_junction(&[c]);
        let changes = net.take_changes();
        for lane in [a, b, c, alone] {
            assert!(ends_relinked(&changes, lane).is_empty(), "{lane:?}");
            assert!(changes.relinked.contains(&(lane, None)), "{lane:?}");
        }
        // Removing the middle section relinks the end of the one before it
        // and the start of the one after.
        net.remove_lane(b);
        let changes = net.take_changes();
        assert_eq!(ends_relinked(&changes, a), [End::End]);
        assert_eq!(ends_relinked(&changes, c), [End::Start]);
        assert!(ends_relinked(&changes, alone).is_empty());
        // As is parting neighbors.
        net.part(a, alone);
        let changes = net.take_changes();
        assert_eq!(changes.relinked, [(a, None), (alone, None)]);
        // Whether a lane exits is where it leads, at its end, when it changes.
        let exits = net.lane(alone).exits;
        net.set_exits(alone, exits);
        assert!(net.take_changes().relinked.is_empty(), "unchanged");
        net.set_exits(alone, !exits);
        assert_eq!(net.take_changes().relinked, [(alone, Some(End::End))]);
    }

    #[test]
    fn a_junction_s_lanes_change_under_its_id() {
        let mut net = network(4);
        let ids: Vec<_> = (0..4).map(lane_id).collect();
        let junction = net.add_junction(&ids[..3]);
        net.take_changes();
        // A lane taken out of the network leaves the junction, and the rest
        // keep their order.
        net.remove_lane(ids[1]);
        assert_eq!(net.junction(junction).lanes(), [ids[0], ids[2]]);
        assert_eq!(net.lane(ids[2]).junction, Some((junction, 1)));
        // Lanes swapped in and out, and the junction removed, its lanes kept.
        net.set_junction(junction, &[ids[3], ids[0]]);
        assert_eq!(net.lane(ids[2]).junction(), None);
        assert_eq!(net.lane(ids[0]).junction, Some((junction, 1)));
        let changes = net.take_changes();
        assert!(changes.junctions.iter().all(|&j| j == junction));
        let relinked = |lane| changes.relinked.contains(&(lane, None));
        assert!(relinked(ids[2]) && relinked(ids[3]));
        assert!(
            !changes.relinked.iter().any(|&(lane, _)| lane == ids[0]),
            "its index changed, not its junction"
        );
        net.remove_junction(junction);
        assert!(!net.contains_junction(junction));
        assert!([ids[0], ids[2], ids[3]].iter().all(|&l| net.lane(l).junction().is_none()));
        let again = net.add_junction(&[ids[0]]);
        assert!(again != junction, "a removed junction's id is never reused");
    }

    #[test]
    fn adjacency_is_symmetric_and_permissions_are_ordered() {
        let mut net = network(2);
        let (a, b) = (lane_id(0), lane_id(1));
        net.set_adjacent(a, b, true, false);
        assert_eq!(
            net.lane(a).adj_right(),
            Some(Neighbor { lane: b, can_change: true, from: 0.0, until: 10.0 })
        );
        assert_eq!(
            net.lane(b).adj_left(),
            Some(Neighbor { lane: a, can_change: false, from: 0.0, until: 10.0 })
        );
        assert_eq!(net.lane(a).adj_left(), None);
        assert_eq!(net.lane(b).adj_right(), None);
        assert_eq!(net.lane(a).adj(Side::Right), net.lane(a).adj_right());
    }

    #[test]
    fn successors_are_ordered_left_to_right_and_predecessors_as_connected() {
        // Lane 0 forks three ways at x = 10: lane 1 bears left, lane 2 runs
        // straight on and lane 3 bears right. Connected out of order.
        let lane = |points: &[DVec2]| {
            Lane::new(points, 3.5, 14.0, crate::simulation::test::alone()).unwrap()
        };
        let from = DVec2::new(10.0, 0.0);
        let mut net = SimNetwork::new();
        net.add_lanes(
            vec![
                lane(&[DVec2::ZERO, from]),
                lane(&[from, DVec2::new(30.0, 6.0)]),
                lane(&[from, DVec2::new(30.0, 0.0)]),
                lane(&[from, DVec2::new(30.0, -6.0)]),
            ]
            .into_iter(),
        );
        let [a, left, straight, right] = [0, 1, 2, 3].map(lane_id);
        net.connect(a, straight);
        net.connect(a, right);
        net.connect(a, left);
        assert_eq!(net.lane(a).successors(), [left, straight, right]);
        net.connect(left, left);
        net.connect(right, left);
        assert_eq!(net.lane(left).predecessors(), [a, left, right]);
        assert!(net.lane(straight).successors().is_empty());
    }

    #[test]
    #[should_panic(expected = "successors")]
    fn too_many_successors_panics() {
        let mut net = network(1);
        for _ in 0..=MAX_SUCCESSORS {
            net.connect(lane_id(0), lane_id(0));
        }
    }

    /// A straight lane along y, from x0 to x1.
    fn straight(x0: f64, x1: f64, y: f64) -> Lane {
        Lane::new(
            &[DVec2::new(x0, y), DVec2::new(x1, y)],
            3.5,
            14.0,
            crate::simulation::test::alone(),
        )
        .unwrap()
    }

    /// Two lanes side by side in two sections: lanes 0 and 1 from x = 0 to 50, 2
    /// and 3 from 50 to 100, with 0 and 2 on the left.
    fn two_sections() -> SimNetwork {
        let mut net = SimNetwork::new();
        net.add_lanes(
            vec![
                straight(0.0, 50.0, 3.5),
                straight(0.0, 50.0, 0.0),
                straight(50.0, 100.0, 3.5),
                straight(50.0, 100.0, 0.0),
            ]
            .into_iter(),
        );
        net.set_adjacent(lane_id(0), lane_id(1), true, true);
        net.set_adjacent(lane_id(2), lane_id(3), true, true);
        net
    }

    #[test]
    fn a_well_formed_network_is_valid() {
        let mut net = two_sections();
        net.connect(lane_id(0), lane_id(2));
        net.connect(lane_id(1), lane_id(3));
        assert_eq!(net.validate(), Ok(()));
    }

    #[test]
    fn a_lane_that_ends_is_valid() {
        // Lane 1 ends at x = 50, so lane 0's successor, 2, has no neighbor: a lane
        // drop, which vehicles leave by changing lanes or through a merge.
        let mut net = SimNetwork::new();
        net.add_lanes(
            vec![
                straight(0.0, 50.0, 3.5),
                straight(0.0, 50.0, 0.0),
                straight(50.0, 100.0, 3.5),
            ]
            .into_iter(),
        );
        net.set_adjacent(lane_id(0), lane_id(1), true, true);
        net.connect(lane_id(0), lane_id(2));
        assert_eq!(net.validate(), Ok(()));
    }

    #[test]
    fn replaced_neighbors_are_caught() {
        // Making 2 lane 0's right neighbor leaves 1 still pointing at 0.
        let mut net = network(3);
        net.set_adjacent(lane_id(0), lane_id(1), true, true);
        net.set_adjacent(lane_id(0), lane_id(2), true, true);
        assert!(matches!(
            net.validate(),
            Err(NetworkError::OneWayNeighbor { lane, side: Side::Left, .. }) if lane == lane_id(1)
        ));
    }

    #[test]
    fn sections_that_dont_line_up_are_caught() {
        // Both lanes of the first section lead to lane 2, but lane 2's neighbor,
        // 3, doesn't follow lane 0's neighbor.
        let mut net = two_sections();
        net.connect(lane_id(0), lane_id(2));
        net.connect(lane_id(1), lane_id(2));
        assert!(matches!(
            net.validate(),
            Err(NetworkError::SectionMismatch { lane, successor, beside, .. })
                if (lane, successor, beside) == (lane_id(0), lane_id(2), lane_id(3))
        ));
    }

    #[test]
    fn a_gap_between_lanes_is_caught() {
        let mut net = SimNetwork::new();
        net.add_lanes(vec![straight(0.0, 50.0, 0.0), straight(51.0, 100.0, 0.0)].into_iter());
        net.connect(lane_id(0), lane_id(1));
        let Err(NetworkError::Disconnected { gap, .. }) = net.validate() else {
            panic!("expected a gap");
        };
        assert!((gap - 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_curve_cut_in_two_mid_segment_is_rounded_as_if_it_were_whole() {
        // Twenty vertices round a circle, chords 1.5 m long, as one lane and as
        // two cut at the middle of a chord: the corners either side of the cut
        // take the whole of their half chords, as a corner turning alike would
        // take half of a whole one, so the course is the same either way.
        let vertex = |i: usize| 50.0 * DVec2::from_angle(0.03 * i as f64);
        let cut = 0.5 * (vertex(9) + vertex(10));
        let lane = |points: Vec<DVec2>| {
            Lane::new(&points, 3.5, 14.0, crate::simulation::test::alone()).unwrap()
        };
        let net = network_of(vec![
            lane((0..20).map(vertex).collect()),
            lane((0..10).map(vertex).chain([cut]).collect()),
            lane([cut].into_iter().chain((10..20).map(vertex)).collect()),
        ]);
        let (whole, halves) = ([lane_id(0)], [lane_id(1), lane_id(2)]);
        let length = net.lane(lane_id(0)).geometry().length();
        for i in 0..=1000 {
            let s = length * i as f64 / 1000.0;
            let (a, b) = (
                net.point_along(&whole, s, |_| 0.0, &mut SegHint::default()),
                net.point_along(&halves, s, |_| 0.0, &mut SegHint::default()),
            );
            assert!(a.distance(b) < 1e-9, "at {s}: {a} and {b}");
        }
    }

    #[test]
    fn a_hint_changes_nowhere_a_point_is_found() {
        // A course of many segments over two lanes, with points sought in
        // small steps, in big jumps back and forth, and beyond either end, each
        // from the hint the one before left: exactly where they are found
        // with no hint.
        let vertex = |i: usize| 50.0 * DVec2::from_angle(0.03 * i as f64);
        let lane = |points: Vec<DVec2>| {
            Lane::new(&points, 3.5, 14.0, crate::simulation::test::alone()).unwrap()
        };
        let net = network_of(vec![
            lane((0..20).map(vertex).collect()),
            lane((19..40).map(vertex).collect()),
        ]);
        let path = [lane_id(0), lane_id(1)];
        let offset = |s: f64| 0.01 * s;
        let mut hint = SegHint::default();
        let small = (0..600).map(|i| 0.1 * i as f64);
        let jumps = [55.0, 3.0, 40.0, -2.0, 70.0, 0.0, 33.3, 33.2, 80.0];
        for s in small.chain(jumps) {
            let hinted = net.point_along(&path, s, offset, &mut hint);
            let found = net.point_along(&path, s, offset, &mut SegHint::default());
            assert_eq!(hinted, found, "at {s}");
        }
    }

    #[test]
    fn a_lane_that_is_its_own_successor_is_caught() {
        // A circle, as one lane and as two semicircles.
        let arc = |from: f64, to: f64| {
            let points: Vec<_> = (0..=100)
                .map(|i| 100.0 * DVec2::from_angle(from + (to - from) * i as f64 / 100.0))
                .collect();
            Lane::new(&points, 3.5, 14.0, crate::simulation::test::alone()).unwrap()
        };
        let pi = std::f64::consts::PI;
        let mut one = SimNetwork::new();
        one.add_lanes(vec![arc(0.0, 2.0 * pi)].into_iter());
        one.connect(lane_id(0), lane_id(0));
        assert_eq!(
            one.validate(),
            Err(NetworkError::OwnSuccessor { lane: lane_id(0) })
        );
        let mut two = SimNetwork::new();
        two.add_lanes(vec![arc(0.0, pi), arc(pi, 2.0 * pi)].into_iter());
        two.connect(lane_id(0), lane_id(1));
        two.connect(lane_id(1), lane_id(0));
        assert_eq!(two.validate(), Ok(()));
    }

    #[test]
    fn neighbors_that_dont_start_together_are_caught() {
        let mut net = SimNetwork::new();
        net.add_lanes(vec![straight(0.0, 50.0, 3.5), straight(5.0, 50.0, 0.0)].into_iter());
        net.set_adjacent(lane_id(0), lane_id(1), true, true);
        let Err(NetworkError::NotAligned { end: End::Start, offset, .. }) = net.validate() else {
            panic!("expected misaligned starts");
        };
        assert!(offset.abs() > 1.0);
    }

    #[test]
    fn opposite_sides() {
        assert_eq!(Side::Left.opposite(), Side::Right);
        assert_eq!(Side::Right.opposite(), Side::Left);
    }
}
