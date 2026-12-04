//! Moving one vehicle along its course: the front axle along its path, the
//! rear axle trailing it, the quintic across a lane change, and how far ahead
//! its path reaches.

pub(crate) mod extent;
pub mod kinematics;
pub mod lateral;
pub(crate) mod path;

use glam::DVec2;

use crate::motion::lateral::LaneChange;
use crate::network::{LaneId, SegHint, SimNetwork};
use crate::vehicle::Vehicle;

/// Where a vehicle's front axle was when it was last at a vertex of its course
/// (see [`Course`]), or where it started from, if it hasn't passed one since,
/// and its heading then. Its rear axle trails its front exactly along each straight of its
/// course from there (see [`kinematics::trail`]), so how it trails depends on
/// its course alone, not on its speed or the timestep, and a prediction from
/// it has it where it will be.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Trail {
    /// How far along its path its front axle was, as `Vehicle::front_s`.
    pub s: f64,
    /// Its front axle's position then: the vertex itself, as found, so each
    /// straight is trailed from the same point however it was reached.
    pub front: DVec2,
    /// Its heading then, a unit vector.
    pub dir: DVec2,
    /// The end of the straight its front axle is on, if found and on the path
    /// it knows: past it, the path may yet grow.
    pub next: Option<Vertex>,
}

impl Trail {
    /// Its front axle at `front`, `s` along its path, heading along `dir`, the
    /// end of the straight it is on yet to be found.
    pub(crate) fn new(s: f64, front: DVec2, dir: DVec2) -> Self {
        Self { s, front, dir, next: None }
    }

    /// As its path's first lane, `length` long, is left behind.
    pub(crate) fn advance_path(&mut self, length: f64) {
        self.s -= length;
        self.next = self.next.and_then(|v| {
            let lane = v.straight.lane.checked_sub(1)?;
            Some(Vertex {
                s: v.s - length,
                straight: Straight { lane, ..v.straight },
                ..v
            })
        });
    }
}

/// A vertex of a course: how far along its path, as `Vehicle::front_s`
/// measures it, where it is, and the straight it ends.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Vertex {
    pub s: f64,
    pub at: DVec2,
    straight: Straight,
}

/// A straight of a course, by where it lies: on which segment of which of its
/// path's lanes, by its place in the path, a place past its end once the path
/// runs out, and on which chord of its lane change, the chords' count once
/// past it, or nought without one. The next straight is counted on from it, so
/// walking a course gets on however its vertices' places round.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Straight {
    lane: u32,
    seg: u32,
    chord: u32,
}

/// A vehicle's axles and heading.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pose {
    /// The midpoint of its front axle.
    pub front: DVec2,
    /// The midpoint of its rear axle.
    pub rear: DVec2,
    /// Its heading, a unit vector from its rear axle toward its front.
    pub dir: DVec2,
}

/// The course a vehicle's front axle follows: a polyline, along its path's
/// lanes, and across a lane change in chords of the quintic (see
/// [`LaneChange::chords`]), so its rear axle trails it exactly. Its vertices
/// are its lanes' and the chords' ends, in order along it, which may coincide.
#[derive(Clone, Copy)]
pub(crate) struct Course<'a> {
    path: &'a [LaneId],
    change: Option<&'a LaneChange>,
    wheelbase: f64,
    on_rails: bool,
}

impl<'a> Course<'a> {
    /// The course `vehicle`'s front axle follows now.
    pub(crate) fn of(vehicle: &'a Vehicle) -> Self {
        Self {
            path: &vehicle.path,
            change: vehicle.lane_change(),
            wheelbase: vehicle.spec.wheelbase(),
            on_rails: vehicle.spec.on_rails(),
        }
    }

    /// The straight `s` along it is on, or one either side where `s` is at a
    /// vertex, or it rounds so.
    fn straight_at(&self, network: &SimNetwork, s: f64) -> Straight {
        let (k, base) = network.lane_at(self.path, s);
        let geometry = network.lane(self.path[k]).geometry();
        let chord = match self.change {
            Some(c) if s >= c.end() => c.chords(),
            Some(c) => self.chord(c, s),
            None => 0,
        };
        Straight {
            lane: k as u32,
            seg: geometry.seg_index((s - base).max(0.0)) as u32,
            chord,
        }
    }

    /// Where `straight` starts and ends along it, as `Vehicle::front_s`
    /// measures it: its segment's span and its chord's, whichever is shorter
    /// at each end, unbounded where neither ends.
    fn span(&self, network: &SimNetwork, straight: Straight) -> (f64, f64) {
        let (lane, chord) = (self.lane_span(network, straight), self.chord_span(straight));
        (lane.0.max(chord.0), lane.1.min(chord.1))
    }

    /// Where `straight`'s segment of its lane starts and ends along it: past
    /// the path's end, from there on, unbounded.
    fn lane_span(&self, network: &SimNetwork, straight: Straight) -> (f64, f64) {
        let k = straight.lane as usize;
        let base = network.start_of(self.path, k);
        match self.path.get(k) {
            Some(&lane) => {
                let (from, to) = network.lane(lane).geometry().segment_span(straight.seg as usize);
                (base + from, base + to)
            }
            None => (base, f64::INFINITY),
        }
    }

    /// Where `straight`'s chord starts and ends along it, unbounded either way
    /// without one.
    fn chord_span(&self, straight: Straight) -> (f64, f64) {
        match self.change {
            Some(c) if straight.chord < c.chords() => {
                (c.station(straight.chord), c.station(straight.chord + 1))
            }
            Some(c) => (c.end(), f64::INFINITY),
            None => (f64::NEG_INFINITY, f64::INFINITY),
        }
    }

    /// The straight after `straight`, counted on from it: on its next segment,
    /// its next chord, or both, whichever ends first. `None` past the last.
    fn after(&self, network: &SimNetwork, straight: Straight) -> Option<Straight> {
        let (lane, chord) = (
            self.lane_span(network, straight).1,
            self.chord_span(straight).1,
        );
        if lane == f64::INFINITY && chord == f64::INFINITY {
            return None;
        }
        let mut next = straight;
        if lane <= chord {
            next.seg += 1;
            let lane = network.lane(self.path[straight.lane as usize]).geometry();
            if next.seg as usize == lane.segment_count() {
                (next.lane, next.seg) = (next.lane + 1, 0);
            }
        }
        if chord <= lane {
            next.chord += 1;
        }
        Some(next)
    }

    /// The end of `straight`, found from `hint` (see [`SegHint`]): `None` if
    /// it has none.
    fn end(&self, network: &SimNetwork, straight: Straight, hint: &mut SegHint) -> Option<Vertex> {
        let s = self.span(network, straight).1;
        (s < f64::INFINITY).then(|| Vertex { s, at: self.vertex(network, s, hint), straight })
    }

    /// Which chord of `change` `s` is on, by its index, if it is on one.
    fn chord(&self, change: &LaneChange, s: f64) -> u32 {
        let n = change.chords();
        let mut i = (((s - change.s0) / change.length) * f64::from(n))
            .floor()
            .clamp(0.0, f64::from(n - 1)) as u32;
        // As `station` places them, whatever the rounding.
        while i > 0 && change.station(i) > s {
            i -= 1;
        }
        while i + 1 < n && change.station(i + 1) <= s {
            i += 1;
        }
        i
    }

    /// Its vertex `s` along it, as `Vehicle::front_s` measures it, found from
    /// `hint` (see [`SegHint`]).
    fn vertex(&self, network: &SimNetwork, s: f64, hint: &mut SegHint) -> DVec2 {
        let change = self.change;
        let offset = |s: f64| change.map_or(0.0, |change| change.offset_at(s));
        network.point_along(self.path, s, offset, hint)
    }

    /// The point `s` along it, as `Vehicle::front_s` measures it, found from
    /// `hint` (see [`SegHint`]).
    pub(crate) fn point(&self, network: &SimNetwork, s: f64, hint: &mut SegHint) -> DVec2 {
        match self.change {
            Some(c) if s > c.s0 && s < c.end() => {
                // On the straight it is on, counted on to where it ends beyond
                // `s`, so it starts at or before it.
                let mut straight = self.straight_at(network, s);
                let (mut a, mut b) = self.span(network, straight);
                while b <= s {
                    straight = self.after(network, straight).expect("a chord ends beyond `s`");
                    (a, b) = self.span(network, straight);
                }
                let (p, q) = (self.vertex(network, a, hint), self.vertex(network, b, hint));
                p + (q - p) * ((s - a) / (b - a))
            }
            _ => self.vertex(network, s, hint),
        }
    }

    /// Its pose with its front axle at `s` along it, from its trail at or
    /// before `s`; and its trail at the last of its vertices at or before `s`.
    ///
    /// The rear axle trails exactly from the trail's point on to each next
    /// vertex, counted on, then to `s`, so it gets there in as many straights
    /// as are between, whatever their ends' rounding: a straight that rounds
    /// to nothing or less is passed over. On rails, the rear bogie is on the
    /// track a wheelbase behind instead, a rigid body between its bogies, as a
    /// single tram's is, and the trail is simply where it is now.
    pub(crate) fn pose(
        &self,
        network: &SimNetwork,
        trail: Trail,
        s: f64,
        hint: &mut SegHint,
    ) -> (Trail, Pose) {
        let wheelbase = self.wheelbase;
        if self.on_rails {
            let front = self.point(network, s, hint);
            let rear = self.point(network, s - wheelbase, &mut SegHint::default());
            let dir = (front - rear).normalize_or(trail.dir);
            return (Trail::new(s, front, dir), Pose { front, rear, dir });
        }
        let mut from = trail.front;
        // Short of the end of the straight it is on, as it nearly always is:
        // along it, the trail as it is.
        if let Some(v) = trail.next
            && v.s > s
        {
            let front = from + (v.at - from) * ((s - trail.s) / (v.s - trail.s));
            let along = (v.at - from).normalize_or(trail.dir);
            let dir = kinematics::trail(trail.dir, along, front.distance(from), wheelbase);
            return (trail, Pose { front, rear: front - wheelbase * dir, dir });
        }
        let Trail { s: mut at, mut dir, .. } = trail;
        let mut next = match trail.next {
            Some(v) => Some(v),
            None => self.end(network, self.straight_at(network, at), hint),
        };
        while let Some(v) = next.filter(|v| v.s <= s) {
            if v.s > at {
                let chord = v.at - from;
                let length = chord.length();
                if length > 0.0 {
                    dir = kinematics::trail(dir, chord / length, length, wheelbase);
                }
                (at, from) = (v.s, v.at);
            }
            next = self.after(network, v.straight).and_then(|n| self.end(network, n, hint));
        }
        // Along the straight it is on, to `s`.
        let (front, along) = match next {
            Some(v) => (
                from + (v.at - from) * ((s - at) / (v.s - at)),
                (v.at - from).normalize_or(dir),
            ),
            None => (
                self.point(network, s, hint),
                network.direction_along(self.path, s),
            ),
        };
        // Its end is kept only where the path it is on is known: past it, the
        // path may grow, and it be found afresh.
        let next = next.filter(|v| (v.straight.lane as usize) < self.path.len());
        let trail = Trail { s: at, front: from, dir, next };
        let dir = kinematics::trail(dir, along, front.distance(from), wheelbase);
        (trail, Pose { front, rear: front - wheelbase * dir, dir })
    }
}

/// Moves `vehicle` on by `dt` seconds at its held acceleration: its speed, its
/// front axle along its course, a lane change's offset included, and its rear
/// axle trailing it (see [`Trail`]), which sets its pose. Returns where its
/// front axle now is. Where it is on its lanes is the caller's to work out.
pub(crate) fn drive(network: &SimNetwork, vehicle: &mut Vehicle, dt: f64) -> DVec2 {
    // Trapezoidal distance is exact for constant acceleration, unless the
    // vehicle stopped during the step.
    let speed = (vehicle.speed + vehicle.accel * dt).max(0.0);
    let dist = 0.5 * (vehicle.speed + speed) * dt;
    vehicle.speed = speed;
    // The front axle moves along its path, the rear axle trailing it.
    // Changing lanes, its course runs across the lane as well as along
    // it, so it goes less far along for the same distance travelled:
    // by its slope there, exactly on a straight lane.
    vehicle.front_s += match vehicle.lane_change() {
        Some(change) => {
            let slope = change.slope_at(vehicle.front_s);
            dist / (1.0 + slope * slope).sqrt()
        }
        None => dist,
    };
    let course = Course::of(vehicle);
    let mut hint = vehicle.front_hint;
    let (trail, pose) = course.pose(network, vehicle.trail, vehicle.front_s, &mut hint);
    vehicle.front_hint = hint;
    vehicle.trail = trail;
    vehicle.pos = pose.rear;
    vehicle.dir = pose.dir;
    pose.front
}

#[cfg(test)]
mod test {
    use super::*;

    use crate::network::{Lane, SegHint};
    use crate::simulation::test::{alone, at, car, driver, new_sim};

    #[test]
    fn round_a_bend_the_rear_axle_is_where_the_tractrix_puts_it_however_it_is_stepped() {
        // A lane round a quarter turn of radius 6 m, in chords of 1 cm sagitta:
        // a car driven along it in steps of every length is where its course's
        // tractrix, integrated in micrometre steps, has it.
        let radius = 6.0;
        let mut points = vec![DVec2::new(-20.0, 0.0)];
        points.extend((0..=24).map(|i| {
            let a = std::f64::consts::FRAC_PI_2 * f64::from(i) / 24.0;
            radius * DVec2::new(a.sin(), 1.0 - a.cos())
        }));
        points.push(DVec2::new(radius, radius + 20.0));
        let lane = Lane::new(&points, 3.5, 14.0, alone()).unwrap();
        let mut sim = new_sim(SimNetwork::new(vec![lane]));
        let id = sim.insert(car(), driver(), at(0, 1.0, 0.0));
        let network = sim.network().clone();
        let start = sim.get(id).unwrap().clone();
        let course = Course::of(&start);
        let wheelbase = start.spec.wheelbase();
        // The tractrix of its course, integrated in micrometre steps: the
        // rear axle moves along the body as far as the front's step along it.
        let (mut front, mut rear, mut s) =
            (start.pos + wheelbase * start.dir, start.pos, start.front_s);
        let mut hint = SegHint::default();
        for to in [6.0, 9.5, 13.0, 17.0, 25.0] {
            while s < to {
                s = (s + 1e-6).min(to);
                let next = course.point(&network, s, &mut hint);
                let dir = (front - rear).normalize();
                rear += dir * dir.dot(next - front);
                rear = next - wheelbase * (next - rear).normalize();
                front = next;
            }
            for step in [0.013f64, 0.5, 1.7] {
                let mut v = start.clone();
                while v.front_s < to {
                    v.speed = step.min(to - v.front_s) * 30.0;
                    v.accel = 0.0;
                    crate::motion::drive(&network, &mut v, 1.0 / 30.0);
                }
                assert!(
                    v.pos.distance(rear) < 1e-5,
                    "at {to} by {step}: {} against {rear}",
                    v.pos
                );
            }
        }
    }

    #[test]
    fn a_course_is_walked_alike_however_its_vertices_places_round() {
        // A car changing lanes round an S-bend, across where its lanes end:
        // its pose from a trail whose next vertex is yet to be found, or is
        // placed a rounding error or a micrometre either way of where it is,
        // is its pose from one found exactly, from its chords' ends and its
        // lanes' vertices alike, and it gets there.
        use crate::network::Side;
        use crate::simulation::test::s_bend;
        let mut sim = s_bend();
        let id = sim.insert(car(), driver(), at(0, 80.0, 12.0));
        sim.change_lane(id, Side::Right).unwrap();
        let network = sim.network().clone();
        let start = sim.get(id).unwrap().clone();
        let course = Course::of(&start);
        let change = *start.lane_change().unwrap();
        let exact = course
            .pose(
                &network,
                start.trail,
                start.front_s,
                &mut SegHint::default(),
            )
            .0;
        let found = exact.next.unwrap();
        let mut checked = 0;
        for i in 1..=200 {
            let s = change.s0 + (change.length + 10.0) * f64::from(i) / 200.0;
            let pose = |trail: Trail| course.pose(&network, trail, s, &mut SegHint::default());
            let (trail, expected) = pose(exact);
            assert!(trail.s <= s && trail.next.is_none_or(|v| v.s > s));
            for nudge in [None, Some(-1e-6), Some(-1e-12), Some(1e-12), Some(1e-6)] {
                let next = nudge.map(|d| Vertex { s: found.s + d, ..found });
                let (_, got) = pose(Trail { next, ..exact });
                for (a, b) in [(got.front, expected.front), (got.rear, expected.rear)] {
                    assert!(a.distance(b) < 1e-6, "{s}, {nudge:?}: {a} against {b}");
                }
                checked += 1;
            }
        }
        assert_eq!(checked, 1000);
        assert!(
            change.end() > 100.0,
            "the change runs onto the lanes that follow"
        );
    }

    #[test]
    fn a_pose_is_the_same_to_the_bit_however_it_is_stepped() {
        // A car changing lanes round an S-bend: posed in one go, or stepped
        // there in steps of every length, its trail carried from each to the
        // next, it is in the same place to the last bit, as each straight is
        // trailed from its vertex as found.
        use crate::network::Side;
        use crate::simulation::test::s_bend;
        let mut sim = s_bend();
        let id = sim.insert(car(), driver(), at(0, 80.0, 12.0));
        sim.change_lane(id, Side::Right).unwrap();
        let network = sim.network().clone();
        let start = sim.get(id).unwrap().clone();
        let course = Course::of(&start);
        let change = *start.lane_change().unwrap();
        let to = change.end() + 5.0;
        let (whole, once) = course.pose(&network, start.trail, to, &mut SegHint::default());
        for step in [0.013, 0.37, 1.0, 2.9] {
            let (mut trail, mut s) = (start.trail, start.front_s);
            let mut hint = SegHint::default();
            let stepped = loop {
                s = (s + step).min(to);
                let (next, pose) = course.pose(&network, trail, s, &mut hint);
                trail = next;
                if s == to {
                    break pose;
                }
            };
            assert_eq!(trail, whole, "{step}");
            for (a, b) in [
                (stepped.front, once.front),
                (stepped.rear, once.rear),
                (stepped.dir, once.dir),
            ] {
                assert_eq!(
                    a.to_array().map(f64::to_bits),
                    b.to_array().map(f64::to_bits),
                    "{step}"
                );
            }
        }
    }
}
