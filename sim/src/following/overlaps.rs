//! Which lanes overlap, outside junctions, and where each pair diverges for
//! good: worked out when the simulation is built ("Overlaps").

use crate::network::{LaneId, PerLane, Side, SimNetwork};

/// Another lane, outside junctions, whose outline overlaps a lane's, with the
/// lane's diverge point: the `s` along it after which the two never converge
/// again. `f64::INFINITY` where they merge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Overlap {
    pub lane: LaneId,
    pub diverge: f64,
}

/// Each lane's overlaps: derived from the network.
pub(crate) type Overlaps = PerLane<Vec<Overlap>>;

/// Finds every pair of lanes that may overlap and whose outlines do, other
/// than lanes one after the other and neighbours, which touch only along an end
/// or an edge, and each lane's diverge point from the other. Lanes may overlap
/// if they share a predecessor or a successor, as a fork's branches and lanes
/// merging do, if they are of one junction, or if the network declares that
/// they may; any others are unrelated, as roads at different grades are.
/// Junctions keep vehicles on their lanes apart, so pairs there are left out,
/// but for those that overlap only from where both start until they part, as a
/// fork's branches do (see [`SimNetwork::part_from_start`]): the junction
/// leaves those to car following.
pub(crate) fn overlaps(network: &SimNetwork) -> Overlaps {
    let mut table = network.per_lane(Vec::new());
    for [a, b] in candidates(network) {
        add_pair(network, &mut table, a, b);
    }
    table
}

/// Records `a` and `b` as overlapping, each in the other's list, if they are a
/// candidate pair that does.
fn add_pair(network: &SimNetwork, table: &mut Overlaps, a: LaneId, b: LaneId) {
    if related(network, a, b) {
        return;
    }
    let (la, lb) = (network.lane(a), network.lane(b));
    let junction = la.junction().is_some() || lb.junction().is_some();
    if junction && !network.part_from_start(a, b) {
        return;
    }
    if la.geometry().overlap(lb.geometry()).is_none() {
        return;
    }
    table[a].push(Overlap { lane: b, diverge: network.diverge(a, b) });
    table[b].push(Overlap { lane: a, diverge: network.diverge(b, a) });
}

/// Updates the overlaps for lanes `removed` from the network and lanes `added`
/// to it, leaving every other pair's as it was: the same pairs [`overlaps`]
/// would find afresh, so long as no other lane's links or junction changed.
pub(crate) fn update_overlaps(
    network: &SimNetwork,
    table: &mut Overlaps,
    removed: &[LaneId],
    added: &[LaneId],
) {
    for &lane in removed {
        for o in table.remove(lane).unwrap_or_default() {
            if let Some(list) = table.get_mut(o.lane) {
                list.retain(|p| p.lane != lane);
            }
        }
    }
    for &lane in added {
        table.insert(lane, Vec::new());
    }
    // The candidates involving an added lane: pairs sharing a predecessor or a
    // successor with one, and those declared.
    let mut sorted = added.to_vec();
    sorted.sort_unstable();
    let is_added = |id: LaneId| sorted.binary_search(&id).is_ok();
    let mut pairs: Vec<[LaneId; 2]> = network
        .declared_overlaps()
        .iter()
        .copied()
        .filter(|&[a, b]| is_added(a) || is_added(b))
        .collect();
    for &t in added {
        let lane = network.lane(t);
        if let Some(junction) = lane.junction() {
            pairs.extend(network.junction(junction).lanes().iter().map(|&other| [t, other]));
        }
        let hubs = lane.predecessors().iter().chain(lane.successors()).copied();
        for hub in hubs.chain([t]) {
            let hub = network.lane(hub);
            for links in [hub.successors(), hub.predecessors()] {
                for (i, &a) in links.iter().enumerate() {
                    let pairs_here = links[i + 1..].iter().map(|&b| [a, b]);
                    pairs.extend(pairs_here.filter(|&[a, b]| is_added(a) || is_added(b)));
                }
            }
        }
    }
    for pair in &mut pairs {
        pair.sort();
    }
    pairs.sort();
    pairs.dedup();
    pairs.retain(|[a, b]| a != b);
    for [a, b] in pairs {
        add_pair(network, table, a, b);
    }
}

/// The pairs of lanes that may overlap, each once, the lower id first: those
/// sharing a predecessor, those sharing a successor, those of one junction, and
/// those the network declares.
fn candidates(network: &SimNetwork) -> Vec<[LaneId; 2]> {
    let mut pairs: Vec<[LaneId; 2]> = network.declared_overlaps().to_vec();
    for (_, lane) in network.lanes() {
        for links in [lane.successors(), lane.predecessors()] {
            for (i, &a) in links.iter().enumerate() {
                pairs.extend(links[i + 1..].iter().map(|&b| [a, b]));
            }
        }
    }
    for (_, junction) in network.junctions() {
        let lanes = junction.lanes();
        for (i, &a) in lanes.iter().enumerate() {
            pairs.extend(lanes[i + 1..].iter().map(|&b| [a, b]));
        }
    }
    for pair in &mut pairs {
        pair.sort();
    }
    pairs.sort();
    pairs.dedup();
    pairs.retain(|[a, b]| a != b);
    pairs
}

/// Whether two lanes are one after the other or neighbours.
fn related(network: &SimNetwork, a: LaneId, b: LaneId) -> bool {
    let (la, lb) = (network.lane(a), network.lane(b));
    let neighbour = |l: &crate::network::Lane, other: LaneId| {
        [Side::Left, Side::Right]
            .iter()
            .any(|&side| l.adj(side).is_some_and(|n| n.lane == other))
    };
    la.successors().contains(&b) || lb.successors().contains(&a) || neighbour(la, b)
}

#[cfg(test)]
mod test {
    use glam::DVec2;

    use super::*;
    use crate::network::Lane;
    use crate::network::lane_id;

    #[test]
    fn in_a_junction_only_lanes_that_part_from_their_start_are_car_following_s() {
        // Lane 0 comes north to the origin and forks: lane 1 straight on, and
        // a run of two lanes, as a hook turn's legs: lane 2 sliding away to the
        // left, and lane 3 on north from there, then turning right across
        // lane 1. All but lane 0 are the junction.
        let p = DVec2::new;
        let lane = |points: &[DVec2]| {
            Lane::new(points, 3.5, 14.0, crate::simulation::test::alone()).unwrap()
        };
        let mut second = vec![p(-5.5, 20.0), p(-5.5, 26.0)];
        second.extend((1..=9).map(|i| {
            let angle = std::f64::consts::PI - std::f64::consts::FRAC_PI_2 * i as f64 / 9.0;
            p(-0.5, 26.0) + 5.0 * DVec2::from_angle(angle)
        }));
        second.push(p(20.0, 31.0));
        let mut net = SimNetwork::new();
        net.add_lanes(
            vec![
                lane(&[p(0.0, -50.0), p(0.0, 0.0)]),
                lane(&[p(0.0, 0.0), p(0.0, 50.0)]),
                lane(&[p(0.0, 0.0), p(-5.5, 20.0)]),
                lane(&second),
            ]
            .into_iter(),
        );
        for (from, to) in [(0, 1), (0, 2), (2, 3)] {
            net.connect(lane_id(from), lane_id(to));
        }
        net.add_junction(&[1, 2, 3].map(lane_id));
        let table = overlaps(&net);
        let has = |a: u32, b: u32| table[lane_id(a)].iter().any(|o| o.lane == lane_id(b));
        // The fork's branches, overlapping where they part.
        assert!(has(1, 2) && has(2, 1));
        // Not the second leg and the way straight on, which cross: the
        // junction's.
        assert!(!has(1, 3) && !has(3, 1));
    }
}
