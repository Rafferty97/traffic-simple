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
            let straight = match v.straight {
                Straight::Lane { lane, seg } => Straight::Lane { lane: lane.checked_sub(1)?, seg },
                chord => chord,
            };
            Some(Vertex { s: v.s - length, straight, ..v })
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

/// A straight of a course, by where it lies. The next straight is counted on
/// from it, so walking a course gets on however its vertices' places round.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) enum Straight {
    /// A chord of its lane change, by its index.
    Chord(u32),
    /// A segment of one of its path's lanes, by their indices, the lane's by
    /// its place in the path, or past the path's end once it runs out.
    Lane { lane: u32, seg: u32 },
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

/// The course a vehicle's front axle follows: a polyline, across a lane change
/// its chords (see [`LaneChange`]), then along its path's lanes, so its rear
/// axle trails it exactly.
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
        match self.change {
            Some(c) if s < c.end() => Straight::Chord(c.chord_at(s)),
            _ => self.lane_straight_at(network, s),
        }
    }

    /// The segment of its path's lanes `s` along it is on, or one either side
    /// where `s` is at a vertex, or it rounds so.
    fn lane_straight_at(&self, network: &SimNetwork, s: f64) -> Straight {
        let (k, base) = network.lane_at(self.path, s);
        let geometry = network.lane(self.path[k]).geometry();
        let seg = geometry.seg_index((s - base).max(0.0));
        Straight::Lane { lane: k as u32, seg: seg as u32 }
    }

    /// Where `straight` ends along it, as `Vehicle::front_s` measures it:
    /// unbounded past its path's end.
    fn span_end(&self, network: &SimNetwork, straight: Straight) -> f64 {
        match (straight, self.change) {
            (Straight::Chord(i), Some(c)) => c.station(i + 1),
            (Straight::Chord(_), None) => unreachable!("a chord is of a lane change"),
            (Straight::Lane { lane, seg }, _) => match self.path.get(lane as usize) {
                Some(&id) => {
                    let base = network.start_of(self.path, lane as usize);
                    base + network.lane(id).geometry().segment_span(seg as usize).1
                }
                None => f64::INFINITY,
            },
        }
    }

    /// The straight after `straight`, counted on from it: its lane change's
    /// next chord, or, after its last, the segment of its lanes where it ends,
    /// or its lanes' next segment. `None` past the last.
    fn after(&self, network: &SimNetwork, straight: Straight) -> Option<Straight> {
        match (straight, self.change) {
            (Straight::Chord(i), Some(c)) if i + 1 < c.chords() => Some(Straight::Chord(i + 1)),
            (Straight::Chord(_), Some(c)) => Some(self.lane_straight_at(network, c.end())),
            (Straight::Chord(_), None) => unreachable!("a chord is of a lane change"),
            (Straight::Lane { lane, seg }, _) => {
                let geometry = network.lane(*self.path.get(lane as usize)?).geometry();
                Some(match seg as usize + 1 == geometry.segment_count() {
                    true => Straight::Lane { lane: lane + 1, seg: 0 },
                    false => Straight::Lane { lane, seg: seg + 1 },
                })
            }
        }
    }

    /// The end of `straight`: `None` if it has none.
    fn end(&self, network: &SimNetwork, straight: Straight) -> Option<Vertex> {
        let s = self.span_end(network, straight);
        let at = match (straight, self.change) {
            (Straight::Chord(i), Some(c)) => c.point(i + 1),
            _ if s == f64::INFINITY => return None,
            // Its lane's own vertex, as it was given, or, at its end, the next
            // lane's first, where the course goes on from.
            (Straight::Lane { lane, seg }, _) => {
                let geometry = network.lane(self.path[lane as usize]).geometry();
                match (
                    seg as usize + 1 < geometry.segment_count(),
                    self.path.get(lane as usize + 1),
                ) {
                    (true, _) => geometry.vertex(seg as usize + 1),
                    (false, Some(&next)) => network.lane(next).geometry().vertex(0),
                    (false, None) => geometry.vertex(seg as usize + 1),
                }
            }
            (Straight::Chord(_), None) => unreachable!("a chord is of a lane change"),
        };
        Some(Vertex { s, at, straight })
    }

    /// The point `s` along it, as `Vehicle::front_s` measures it, found from
    /// `hint` (see [`SegHint`]).
    pub(crate) fn point(&self, network: &SimNetwork, s: f64, hint: &mut SegHint) -> DVec2 {
        match self.change {
            Some(c) if s < c.end() => c.point_at(s).expect("short of its end"),
            _ => network.point_along(self.path, s, |_| 0.0, hint),
        }
    }

    /// How far along it, as `Vehicle::front_s` measures it, its front axle is
    /// once it has gone `distance` on from `s` along it: on its lane change's
    /// chords, by each one's length in the world, and on its lanes, as far.
    pub(crate) fn advance(&self, s: f64, distance: f64) -> f64 {
        let Some(c) = self.change else {
            return s + distance;
        };
        let (mut s, mut left) = (s, distance);
        // A chord at a time, each passed ending exactly where the next starts.
        while left > 0.0 && s < c.end() {
            let i = c.chord_at(s);
            let (a, b) = (c.station(i), c.station(i + 1));
            let ratio = (b - a) / c.point(i).distance(c.point(i + 1));
            if s + left * ratio < b {
                return s + left * ratio;
            }
            left -= (b - s) / ratio;
            s = b;
        }
        s + left.max(0.0)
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
            // A chord, with its lane change over, is long past.
            Some(Vertex { straight: Straight::Chord(_), .. }) if self.change.is_none() => {
                self.end(network, self.straight_at(network, at))
            }
            Some(v) => Some(v),
            None => self.end(network, self.straight_at(network, at)),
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
            next = self.after(network, v.straight).and_then(|n| self.end(network, n));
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
        let next = next.filter(|v| match v.straight {
            Straight::Lane { lane, .. } => (lane as usize) < self.path.len(),
            Straight::Chord(_) => true,
        });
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
    // Exact for its acceleration held: trapezoidal, or, coming to rest
    // within the step, its stopping distance, `v² / 2|a|`, as Treiber and
    // Kanagaraj's ballistic update has it.
    let (v, a) = (vehicle.speed, vehicle.accel);
    let (speed, dist) = match v + a * dt {
        speed if speed >= 0.0 => (speed, 0.5 * (v + speed) * dt),
        _ => (0.0, -0.5 * v * v / a),
    };
    vehicle.speed = speed;
    // The front axle moves along its course as far as it travels, the rear
    // axle trailing it.
    vehicle.front_s = Course::of(vehicle).advance(vehicle.front_s, dist);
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
        let change = start.lane_change().unwrap().clone();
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
            let s = change.s0 + (change.length() + 10.0) * f64::from(i) / 200.0;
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
        let change = start.lane_change().unwrap().clone();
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

    #[test]
    fn it_goes_as_far_along_its_course_as_it_travels() {
        // A car changing lanes round an S-bend at 12 m/s for 3 s, and one not
        // changing: its front axle's course, measured finely from where it
        // was to where it is, is as long as it went.
        use crate::network::Side;
        use crate::simulation::test::s_bend;
        for changing in [true, false] {
            let mut sim = s_bend();
            let id = sim.insert(car(), driver(), at(0, 70.0, 12.0));
            if changing {
                sim.change_lane(id, Side::Right).unwrap();
            }
            let network = sim.network().clone();
            let mut v = sim.get(id).unwrap().clone();
            let from = v.front_s;
            for _ in 0..90 {
                (v.speed, v.accel) = (12.0, 0.0);
                crate::motion::drive(&network, &mut v, 1.0 / 30.0);
            }
            let course = Course::of(&v);
            let mut hint = SegHint::default();
            let samples = 100_000;
            let point = |i: u32, hint: &mut SegHint| {
                course.point(
                    &network,
                    from + (v.front_s - from) * f64::from(i) / f64::from(samples),
                    hint,
                )
            };
            let mut length = 0.0;
            let mut last = point(0, &mut hint);
            for i in 1..=samples {
                let next = point(i, &mut hint);
                length += last.distance(next);
                last = next;
            }
            assert!(
                (length - 36.0).abs() < 1e-6,
                "changing {changing}: went {length} m"
            );
        }
    }

    #[test]
    fn coming_to_rest_within_a_step_it_goes_its_stopping_distance() {
        // A car at 3 m/s braking at 4 m/s² comes to rest 9/8 m on, partway
        // through a step, however long its steps.
        use crate::simulation::test::road;
        for dt in [1.0 / 30.0, 0.1, 0.5, 2.0] {
            let mut sim = new_sim(road(&[(0.0, 200.0)], 1));
            let id = sim.insert(car(), driver(), at(0, 20.0, 3.0));
            let network = sim.network().clone();
            let mut v = sim.get(id).unwrap().clone();
            let from = v.front_s;
            for _ in 0..(4.0 / dt) as usize {
                v.accel = -4.0;
                crate::motion::drive(&network, &mut v, dt);
            }
            assert_eq!(v.speed, 0.0);
            let went = v.front_s - from;
            assert!(
                (went - 9.0 / 8.0).abs() < 1e-9,
                "in steps of {dt} s: {went} m"
            );
        }
    }
}
