//! Junctions: groups of lanes that cross or merge, and where each pair conflicts.

use std::ops::Range;

use slotmap::SecondaryMap;

use super::{LaneId, SimNetwork};

slotmap::new_key_type! {
    /// Identifies a junction: a key the network hands out, never naming another
    /// junction once its own is removed.
    pub struct JunctionId;
}

/// A group of lanes whose vehicles a single queue keeps apart. Only the lanes
/// are declared: where they conflict, the simulation works out from them and
/// their links (see [`Conflicts`]).
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Junction {
    /// Its lanes. A lane's index here is its row and column in its conflicts.
    pub(super) lanes: Vec<LaneId>,
}

impl Junction {
    /// Its lanes.
    pub fn lanes(&self) -> &[LaneId] {
        &self.lanes
    }
}

/// Where each junction's lanes conflict, worked out from the network: what a
/// simulation derives from its junctions, rather than saves, and what a tool
/// building a network can work out for the junctions it needs, to place its
/// barriers (`Conflicts::default()`, then [`Conflicts::update`]).
#[derive(Clone, Debug, Default)]
pub struct Conflicts(SecondaryMap<JunctionId, Table>);

/// Where one junction's lanes conflict.
#[derive(Clone, Debug, Default)]
struct Table {
    /// Where each ordered pair of its lanes conflicts, if they do: `n²`
    /// entries, the row the lane it is seen from. Each pair is stored both ways
    /// round.
    conflicts: Vec<Option<Conflict>>,
    /// Where each of its lanes' first conflict with the rest of it starts along
    /// it, if it has one, by its index among the junction's lanes.
    starts: Vec<Option<f64>>,
}

impl Conflicts {
    /// Every junction's conflicts.
    pub fn new(network: &SimNetwork) -> Self {
        let mut conflicts = Self::default();
        let junctions: Vec<JunctionId> = network.junctions().map(|(id, _)| id).collect();
        conflicts.update(network, &junctions);
        conflicts
    }

    /// Works out again the conflicts of `junctions`, those still in the
    /// network, and forgets those of the rest.
    pub fn update(&mut self, network: &SimNetwork, junctions: &[JunctionId]) {
        for &id in junctions {
            if !network.contains_junction(id) {
                self.0.remove(id);
                continue;
            }
            let lanes = network.junction(id).lanes();
            let n = lanes.len();
            let conflicts = network.conflicts_among(lanes);
            let starts = (0..n)
                .map(|i| {
                    let row = &conflicts[i * n..(i + 1) * n];
                    row.iter().flatten().map(|c| c.mine.start).reduce(f64::min)
                })
                .collect();
            self.0.insert(id, Table { conflicts, starts });
        }
    }

    /// Where two lanes in the same junction conflict, seen from `mine`, if they do.
    pub fn between(&self, network: &SimNetwork, mine: LaneId, theirs: LaneId) -> Option<&Conflict> {
        let (id, i) = network.lane(mine).junction?;
        let (other, j) = network.lane(theirs).junction?;
        if other != id {
            return None;
        }
        let table = &self.0[id];
        let n = table.starts.len();
        table.conflicts[i as usize * n + j as usize].as_ref()
    }

    /// Where a lane's first conflict with the rest of its junction starts along
    /// it, if it is in one and has one.
    pub fn start(&self, network: &SimNetwork, lane: LaneId) -> Option<f64> {
        let (id, i) = network.lane(lane).junction?;
        self.0[id].starts[i as usize]
    }
}

/// Where two lanes in a junction conflict, seen from one of them.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Conflict {
    /// Whether the lanes merge or cross.
    pub kind: ConflictKind,
    /// The stretch of the lane it is seen from that overlaps the other, in `s`.
    pub mine: Range<f64>,
    /// The stretch of the other lane that overlaps it.
    pub theirs: Range<f64>,
    /// How each end of each stretch slants in its lane's coordinates, mine
    /// then theirs, start then end: an end at `s` is at `s + slope·t` `t` to
    /// the left of the lane's centreline (see [`Barrier::slope`](super::Barrier::slope)).
    /// A crossing's ends are fitted to the other lane's outline across the
    /// lane's width, its start never later than the outline and its end never
    /// earlier; a merge's are square.
    #[cfg_attr(feature = "serde", serde(default))]
    pub slopes: [[f64; 2]; 2],
}

/// How two lanes conflict.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ConflictKind {
    /// They lead into the same lane: vehicles from both take turns.
    Merge,
    /// They cross: vehicles on both must never be in the overlap together.
    Cross,
}
