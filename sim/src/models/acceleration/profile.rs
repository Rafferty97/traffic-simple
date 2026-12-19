//! Each lane's speed profile: the fastest a driver would go at each point
//! along it, its nominal limit lowered where it bends, as a few points with
//! straight lines between them. Derived from the network when a simulation is
//! built or restored, not saved.

use crate::network::{Lane, LaneId, PerLane, SimNetwork};

/// The most a driver accepts sideways on a bend, in m/s²: as AASHTO's side
/// friction factors for intersection curves at 15–25 km/h have it.
pub(super) const CURVE_ACCEL: f64 = 3.5;

/// The least a profile lowers a lane's speed to for a bend, in m/s.
pub(super) const MIN_CURVE_SPEED: f64 = 3.0;

/// How far a profile's straight lines may stray from the speed at each vertex,
/// in m/s.
const TOLERANCE: f64 = 0.3;

/// Every lane's speed profile, by lane.
#[derive(Clone, Debug, Default)]
pub(crate) struct Profiles {
    of: PerLane<Profile>,
}

/// One lane's speed profile.
#[derive(Clone, Debug)]
struct Profile {
    /// Its points, `(s, speed)`.
    points: Box<[(f64, f64)]>,
    /// Its lowest speed.
    lowest: f64,
}

impl Profiles {
    pub(crate) fn new(network: &SimNetwork) -> Self {
        let mut profiles = Self::default();
        profiles.update(
            network,
            &[],
            &network.lanes().map(|(id, _)| id).collect::<Vec<_>>(),
        );
        profiles
    }

    /// Drops the profiles of lanes `removed` from the network and works out
    /// those of lanes `added` to it.
    pub(crate) fn update(&mut self, network: &SimNetwork, removed: &[LaneId], added: &[LaneId]) {
        for &id in removed {
            self.of.remove(id);
        }
        let mut speeds = Vec::new();
        for &id in added {
            self.of.insert(id, Profile::new(network.lane(id), &mut speeds));
        }
    }

    /// A lane's points, `(s, speed)`, in order along it.
    pub(crate) fn of(&self, lane: LaneId) -> &[(f64, f64)] {
        &self.of[lane].points
    }

    /// A lane's speed at `s` along it, between its points, or at the nearer
    /// end beyond them.
    pub(crate) fn at(&self, lane: LaneId, s: f64) -> f64 {
        let points = self.of(lane);
        let i = points.partition_point(|&(x, _)| x <= s);
        match i {
            0 => points[0].1,
            i if i == points.len() => points[i - 1].1,
            i => {
                let ((s0, v0), (s1, v1)) = (points[i - 1], points[i]);
                v0 + (v1 - v0) * (s - s0) / (s1 - s0)
            }
        }
    }

    /// A lane's lowest speed.
    pub(crate) fn lowest(&self, lane: LaneId) -> f64 {
        self.of[lane].lowest
    }
}

impl Profile {
    /// A lane's profile. `speeds` is scratch space.
    fn new(lane: &Lane, speeds: &mut Vec<f64>) -> Self {
        let geometry = lane.geometry();
        let limit = lane.speed_limit();
        let s: Vec<f64> = geometry.vertex_s().collect();
        let p: Vec<_> = geometry.centerline().collect();
        // At each vertex, the speed for its bend: its turn over the mean of
        // the segments either side. Each end takes the vertex next to it.
        speeds.clear();
        speeds.extend((0..p.len()).map(|i| {
            let i = i.clamp(1, p.len().saturating_sub(2).max(1));
            if p.len() < 3 {
                return limit;
            }
            let (a, b) = (p[i] - p[i - 1], p[i + 1] - p[i]);
            let curvature = a.angle_to(b).abs() / (0.5 * (a.length() + b.length()));
            match curvature > 0.0 {
                true => limit.min((CURVE_ACCEL / curvature).sqrt().max(MIN_CURVE_SPEED)),
                false => limit,
            }
        }));
        let mut points = Vec::new();
        simplify(&s, speeds, 0, s.len() - 1, &mut points);
        points.push((s[s.len() - 1], speeds[s.len() - 1]));
        let lowest = speeds.iter().copied().fold(limit, f64::min);
        Self { points: points.into(), lowest }
    }
}

/// The points of `speeds` along `s`, from the `from`th to before the `to`th,
/// that a straight line from each kept point to the next keeps within
/// [`TOLERANCE`] of every speed between them: Ramer–Douglas–Peucker.
fn simplify(s: &[f64], speeds: &[f64], from: usize, to: usize, out: &mut Vec<(f64, f64)>) {
    let line = |i: usize| {
        let t = (s[i] - s[from]) / (s[to] - s[from]).max(f64::MIN_POSITIVE);
        speeds[from] + t * (speeds[to] - speeds[from])
    };
    let worst = (from + 1..to)
        .map(|i| (i, (speeds[i] - line(i)).abs()))
        .max_by(|a, b| a.1.total_cmp(&b.1));
    match worst {
        Some((i, off)) if off > TOLERANCE => {
            simplify(s, speeds, from, i, out);
            simplify(s, speeds, i, to, out);
        }
        _ => out.push((s[from], speeds[from])),
    }
}
