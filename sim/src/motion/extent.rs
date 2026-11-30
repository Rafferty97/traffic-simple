//! Where a vehicle's body is along its path: its corners in its lanes'
//! coordinates, how far along and how far to the side, so it reaches a line
//! slanted across its lane when a corner does (see `Barrier::slope`).

use crate::network::SimNetwork;
use crate::vehicle::Vehicle;

/// A vehicle's corners, front then rear, each `(s, t)`: how far along its path
/// from the start of its first lane, and how far left of the centreline.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Extent {
    front: [(f64, f64); 2],
    rear: [(f64, f64); 2],
}

impl Extent {
    /// `vehicle`'s: its front corners projected onto the lane its front axle is
    /// on, from there, and its rear corners onto its first lane, from its rear
    /// axle, each running on straight past its lane's ends.
    pub(crate) fn of(network: &SimNetwork, vehicle: &Vehicle) -> Self {
        let [rear_left, rear_right, front_right, front_left] = vehicle.corners();
        // The lane its front axle is on, and where that lane starts.
        let mut start = 0.0;
        let mut on = vehicle.path[0];
        for &lane in &vehicle.path {
            let length = network.lane(lane).geometry().length();
            on = lane;
            if vehicle.front_s < start + length {
                break;
            }
            start += length;
        }
        let geometry = network.lane(on).geometry();
        let hint = geometry.lane_pos((vehicle.front_s - start).max(0.0), 0.0);
        let front = [front_right, front_left].map(|corner| {
            let at = geometry.world_to_lane_near(corner, hint);
            (start + at.s, at.t)
        });
        let first = network.lane(vehicle.path[0]).geometry();
        let rear = [rear_left, rear_right].map(|corner| {
            let at = first.world_to_lane_near(corner, vehicle.lane_pos);
            (at.s, at.t)
        });
        Extent { front, rear }
    }

    /// How far along its path its front is for a line slanting `slope` across
    /// its lane: the furthest of its front corners, each less `slope` times how
    /// far it is to the side, so it has reached a line at `s` once this is.
    pub(crate) fn front(&self, slope: f64) -> f64 {
        self.front.iter().map(|&(s, t)| s - slope * t).fold(f64::NEG_INFINITY, f64::max)
    }

    /// As [`Extent::front`], for its rear corners, the furthest back: it has
    /// cleared a line at `s` once this is past it.
    pub(crate) fn rear(&self, slope: f64) -> f64 {
        self.rear.iter().map(|&(s, t)| s - slope * t).fold(f64::INFINITY, f64::min)
    }
}
