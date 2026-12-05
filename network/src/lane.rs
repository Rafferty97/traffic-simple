//! A road's lanes: each a profile across the road, varying along it.

use traffic_sim::Classes;
#[cfg(feature = "serde")]
use traffic_sim::VehicleClass;

/// A lane of a road: its profile across the road, by distance along the
/// road's path, as stations. Between each two stations its offset and widths
/// ease (smoothstep) from one's to the other's; before the first and after the
/// last they are those stations'. Every lane runs the road's whole length: a
/// change in how many lanes there are is another road. In its serde form,
/// `{ profile, dropped, marked, changeLeft, changeRight, allows }`: its profile
/// is its stations, or, for a lane the same all along, its one station's
/// offset and widths, `allows` is a list of classes, and the rest may be left
/// out where they are their defaults.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(from = "LaneForm", into = "LaneForm"))]
pub struct RoadLane {
    /// Its stations, by which its offset and widths ease along the road.
    pub profile: Vec<Station>,
    /// Whether it is dropped where it eases in over another lane of its
    /// road, rather than the two zipping together: drivers bound for a
    /// destination change out of it before it does, where they can. Routing
    /// alone: how it is drawn is [`RoadLane::marked`]'s.
    pub dropped: bool,
    /// Whether its edges are drawn where another lane of its road overlaps
    /// it, dashed, as between lanes side by side, so the other reads as
    /// ending, or as a bay opening off it. Drawing alone: where neither of two
    /// overlapping lanes is marked, no line is drawn between them, as at a
    /// zipper.
    pub marked: bool,
    /// Whether vehicles on it may change into its neighbour on its left, as it
    /// runs, where it has one: SUMO's `changeLeft`. True by default.
    pub change_left: bool,
    /// Whether vehicles on it may change into its neighbour on its right.
    /// True by default.
    pub change_right: bool,
    /// The vehicle classes that may use it, as SUMO's `allow` and `disallow`
    /// have it: every class but trams by default, trams alone on a tram track
    /// of its own, and every class on one shared with general traffic.
    pub allows: Classes,
}

/// A lane's serde form.
#[cfg(feature = "serde")]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct LaneForm {
    profile: ProfileForm,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    dropped: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    marked: bool,
    #[serde(default = "yes", skip_serializing_if = "is_yes")]
    change_left: bool,
    #[serde(default = "yes", skip_serializing_if = "is_yes")]
    change_right: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    allows: Option<Vec<VehicleClass>>,
}

#[cfg(feature = "serde")]
fn yes() -> bool {
    true
}

#[cfg(feature = "serde")]
fn is_yes(b: &bool) -> bool {
    *b
}

/// A profile's serde form: the same all along, or stations.
#[cfg(feature = "serde")]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(untagged)]
enum ProfileForm {
    Constant(Constant),
    Stations(Vec<Station>),
}

/// A profile the same all along: a station with no distance along the path.
#[cfg(feature = "serde")]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Constant {
    offset: f64,
    left: f64,
    right: f64,
}

#[cfg(feature = "serde")]
impl From<ProfileForm> for Vec<Station> {
    fn from(form: ProfileForm) -> Self {
        match form {
            ProfileForm::Constant(Constant { offset, left, right }) => {
                vec![Station { s: 0.0, offset, left, right }]
            }
            ProfileForm::Stations(stations) => stations,
        }
    }
}

#[cfg(feature = "serde")]
impl From<Vec<Station>> for ProfileForm {
    fn from(profile: Vec<Station>) -> Self {
        match profile[..] {
            [Station { offset, left, right, .. }] => {
                ProfileForm::Constant(Constant { offset, left, right })
            }
            _ => ProfileForm::Stations(profile),
        }
    }
}

#[cfg(feature = "serde")]
impl From<LaneForm> for RoadLane {
    fn from(form: LaneForm) -> Self {
        let profile = form.profile.into();
        let LaneForm { dropped, marked, change_left, change_right, allows, .. } = form;
        let allows = allows.map_or(Classes::default(), |classes| classes.into_iter().collect());
        RoadLane { profile, dropped, marked, change_left, change_right, allows }
    }
}

#[cfg(feature = "serde")]
impl From<RoadLane> for LaneForm {
    fn from(lane: RoadLane) -> Self {
        let profile = lane.profile.into();
        let RoadLane { dropped, marked, change_left, change_right, allows, .. } = lane;
        let allows = (allows != Classes::default()).then(|| {
            VehicleClass::ALL.into_iter().filter(|&class| allows.contains(class)).collect()
        });
        LaneForm { profile, dropped, marked, change_left, change_right, allows }
    }
}

/// A lane's profile across its road at a distance along its path, in meters.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Station {
    /// How far along the road's path it is.
    pub s: f64,
    /// From the road's path to the lane's centreline, positive to the left of
    /// the path's direction, whichever way the lane runs.
    pub offset: f64,
    /// From the centreline to the lane's left edge, the left of the way the
    /// lane runs.
    pub left: f64,
    /// From the centreline to the lane's right edge, the right of the way the
    /// lane runs.
    pub right: f64,
}

impl Station {
    /// A station `s` along the path, `offset` from it, `width` wide about its
    /// centreline.
    pub const fn new(s: f64, offset: f64, width: f64) -> Self {
        Self { s, offset, left: 0.5 * width, right: 0.5 * width }
    }
}

impl RoadLane {
    /// A lane `width` wide all along, `offset` from the path.
    pub fn new(offset: f64, width: f64) -> Self {
        Self::through(vec![Station::new(0.0, offset, width)])
    }

    /// A lane through `stations`, in order along the path.
    pub fn through(profile: Vec<Station>) -> Self {
        Self {
            profile,
            dropped: false,
            marked: false,
            change_left: true,
            change_right: true,
            allows: Classes::default(),
        }
    }

    /// It, dropped where it eases in over another lane (see
    /// [`RoadLane::dropped`]).
    pub fn dropped(self) -> Self {
        Self { dropped: true, ..self }
    }

    /// It, marked where another lane overlaps it (see [`RoadLane::marked`]).
    pub fn marked(self) -> Self {
        Self { marked: true, ..self }
    }

    /// It, with vehicles allowed to change into its neighbour on its `left`
    /// and on its `right` as these say (see [`RoadLane::change_left`]).
    pub fn changing(self, left: bool, right: bool) -> Self {
        Self { change_left: left, change_right: right, ..self }
    }

    /// It, allowing the vehicle classes `allows` (see [`RoadLane::allows`]).
    pub fn allowing(self, allows: Classes) -> Self {
        Self { allows, ..self }
    }

    /// Its profile `s` along the path: its offset and widths there.
    pub fn at(&self, s: f64) -> Station {
        at(&self.profile, s)
    }

    /// Whether it can be evaluated: it has a station, every value finite, and
    /// its stations run forward along the path.
    pub(crate) fn is_valid(&self) -> bool {
        is_valid(&self.profile)
    }

    /// Its edges `s` along the path, right then left of the path's direction,
    /// as offsets from it.
    pub(crate) fn edges(&self, s: f64, reverse: bool) -> [f64; 2] {
        let Station { offset, left, right, .. } = self.at(s);
        match reverse {
            false => [offset - right, offset + left],
            true => [offset - left, offset + right],
        }
    }

    /// Where along the path a polyline needs vertices so that, straight
    /// between them, its centreline and edges stray at most `tolerance` from
    /// the profile (see [`vertices`]).
    pub(crate) fn vertices(&self, tolerance: f64) -> Vec<f64> {
        vertices(&self.profile, tolerance)
    }
}

/// A painted buffer between lanes of a road, as between a tram's lane and the
/// lane beside it, or beside them: drawn as road surface, a solid line along
/// each lane's edge beside it, its edges with no lane beside them the road's
/// edges, and nothing to the simulation, as OpenDRIVE's lanes of type
/// `restricted` are. Its profile is as a lane's, its left the left of the
/// road's path. Where lanes are apart with no buffer between them, the road is
/// split there, as by a raised median. In its serde form, `{ profile }`, as a
/// lane's.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(from = "BufferForm", into = "BufferForm"))]
pub struct Buffer {
    /// Its stations, as a lane's.
    pub profile: Vec<Station>,
}

/// A buffer's serde form.
#[cfg(feature = "serde")]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct BufferForm {
    profile: ProfileForm,
}

#[cfg(feature = "serde")]
impl From<BufferForm> for Buffer {
    fn from(form: BufferForm) -> Self {
        Buffer { profile: form.profile.into() }
    }
}

#[cfg(feature = "serde")]
impl From<Buffer> for BufferForm {
    fn from(buffer: Buffer) -> Self {
        BufferForm { profile: buffer.profile.into() }
    }
}

impl Buffer {
    /// A buffer `width` wide all along, `offset` from the path.
    pub fn new(offset: f64, width: f64) -> Self {
        Self::through(vec![Station::new(0.0, offset, width)])
    }

    /// A buffer through `stations`, in order along the path.
    pub fn through(profile: Vec<Station>) -> Self {
        Self { profile }
    }

    /// Whether it can be evaluated, as [`RoadLane::is_valid`] says.
    pub(crate) fn is_valid(&self) -> bool {
        is_valid(&self.profile)
    }

    /// Its edges `s` along the path, right then left of it, as offsets from it.
    pub(crate) fn edges(&self, s: f64) -> [f64; 2] {
        let Station { offset, left, right, .. } = at(&self.profile, s);
        [offset - right, offset + left]
    }

    /// Where along the path a polyline needs vertices (see [`vertices`]).
    pub(crate) fn vertices(&self, tolerance: f64) -> Vec<f64> {
        vertices(&self.profile, tolerance)
    }
}

/// `profile` `s` along the path: its offset and widths there.
fn at(profile: &[Station], s: f64) -> Station {
    let i = profile.partition_point(|st| st.s <= s);
    let (a, b) = match i {
        0 => (profile[0], profile[0]),
        i if i == profile.len() => (profile[i - 1], profile[i - 1]),
        i => (profile[i - 1], profile[i]),
    };
    if a.s == b.s {
        return Station { s, ..a };
    }
    let x = ((s - a.s) / (b.s - a.s)).clamp(0.0, 1.0);
    let t = x * x * (3.0 - 2.0 * x);
    let ease = |from: f64, to: f64| from + (to - from) * t;
    Station {
        s,
        offset: ease(a.offset, b.offset),
        left: ease(a.left, b.left),
        right: ease(a.right, b.right),
    }
}

/// Whether `profile` can be evaluated: it has a station, every value finite,
/// and its stations run forward along the path.
fn is_valid(profile: &[Station]) -> bool {
    let finite = |st: &Station| [st.s, st.offset, st.left, st.right].iter().all(|v| v.is_finite());
    !profile.is_empty() && profile.iter().all(finite) && profile.windows(2).all(|w| w[0].s < w[1].s)
}

/// Where along the path a polyline needs vertices so that, straight between
/// them, `profile`'s centreline and edges stray at most `tolerance` from it:
/// smoothstep's second derivative is at most `6·Δ / L²`, so straight between
/// `n` even steps it strays at most `3·Δ / (4·n²)`, each edge easing by its
/// offset's change and its width's together.
fn vertices(profile: &[Station], tolerance: f64) -> Vec<f64> {
    let mut out = Vec::new();
    for w in profile.windows(2) {
        let (a, b) = (w[0], w[1]);
        let offset = b.offset - a.offset;
        let change = [
            offset,
            offset + (b.left - a.left),
            offset - (b.right - a.right),
        ]
        .into_iter()
        .fold(0.0, |most: f64, d| most.max(d.abs()));
        if change == 0.0 {
            continue;
        }
        let n = (0.75 * change / tolerance).sqrt().ceil().max(1.0) as usize;
        out.extend((0..=n).map(|i| a.s + (b.s - a.s) * i as f64 / n as f64));
    }
    out
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn between_stations_a_lane_eases_and_beyond_them_holds() {
        let lane = RoadLane::through(vec![
            Station::new(10.0, 1.0, 3.0),
            Station::new(20.0, 3.0, 4.0),
        ]);
        let offset = |s| lane.at(s).offset;
        assert_eq!((offset(0.0), offset(10.0), offset(15.0)), (1.0, 1.0, 2.0));
        assert_eq!((offset(20.0), offset(30.0)), (3.0, 3.0));
        assert_eq!(lane.at(15.0).left, 1.75);
        let backward = RoadLane::through(vec![
            Station::new(20.0, 0.0, 3.0),
            Station::new(10.0, 1.0, 3.0),
        ]);
        assert!(!backward.is_valid());
        assert!(!RoadLane::through(Vec::new()).is_valid());
    }

    #[test]
    fn straight_between_its_vertices_a_lane_strays_within_tolerance() {
        let lane = RoadLane::through(vec![
            Station::new(0.0, 0.0, 3.5),
            Station::new(80.0, 3.5, 2.0),
            Station::new(100.0, 3.5, 2.0),
        ]);
        let vertices = lane.vertices(0.01);
        assert!(
            vertices.iter().all(|&s| s <= 80.0),
            "none needed where it holds"
        );
        for w in vertices.windows(2) {
            for i in 1..10 {
                let s = w[0] + (w[1] - w[0]) * i as f64 / 10.0;
                let x = (s - w[0]) / (w[1] - w[0]);
                for side in [0, 1] {
                    let [a, b] = [lane.edges(w[0], false)[side], lane.edges(w[1], false)[side]];
                    let straight = a + x * (b - a);
                    assert!(
                        (straight - lane.edges(s, false)[side]).abs() <= 0.01,
                        "at {s}"
                    );
                }
            }
        }
    }

    #[cfg(feature = "serde")]
    #[test]
    fn a_lane_s_serde_form_is_its_stations_or_its_profile_if_it_never_changes() {
        let lane = RoadLane::through(vec![
            Station::new(0.0, -1.75, 3.5),
            Station::new(50.0, -5.25, 3.5),
        ]);
        let json = serde_json::to_string(&lane).unwrap();
        assert_eq!(
            json,
            r#"{"profile":[{"s":0.0,"offset":-1.75,"left":1.75,"right":1.75},{"s":50.0,"offset":-5.25,"left":1.75,"right":1.75}]}"#
        );
        assert_eq!(serde_json::from_str::<RoadLane>(&json).unwrap(), lane);
        // One the same all along is its offset and widths.
        let constant = RoadLane::new(-1.75, 3.5);
        let json = serde_json::to_string(&constant).unwrap();
        assert_eq!(
            json,
            r#"{"profile":{"offset":-1.75,"left":1.75,"right":1.75}}"#
        );
        assert_eq!(serde_json::from_str::<RoadLane>(&json).unwrap(), constant);
        // A dropped one says so.
        let dropped = lane.dropped();
        let json = serde_json::to_string(&dropped).unwrap();
        assert!(json.ends_with(r#"],"dropped":true}"#), "{json}");
        assert_eq!(serde_json::from_str::<RoadLane>(&json).unwrap(), dropped);
        // And a marked one.
        let marked = constant.clone().marked();
        let json = serde_json::to_string(&marked).unwrap();
        assert!(json.ends_with(r#"},"marked":true}"#), "{json}");
        assert_eq!(serde_json::from_str::<RoadLane>(&json).unwrap(), marked);
        // One allowing other than the default classes names them.
        let track = constant.clone().allowing(Classes::TRAMS);
        let json = serde_json::to_string(&track).unwrap();
        assert!(json.ends_with(r#"},"allows":["Tram"]}"#), "{json}");
        assert_eq!(serde_json::from_str::<RoadLane>(&json).unwrap(), track);
        let shared = constant.clone().allowing(Classes::ALL);
        let json = serde_json::to_string(&shared).unwrap();
        assert!(
            json.ends_with(r#""allows":["Car","Truck","Bus","Tram"]}"#),
            "{json}"
        );
        assert_eq!(serde_json::from_str::<RoadLane>(&json).unwrap(), shared);
        // A constant profile has no distance along, and a lane is always an
        // object with a profile.
        for wrong in [
            r#"{"profile":{"s":0,"offset":0,"left":1,"right":1}}"#,
            r#"{"offset":0,"left":1,"right":1}"#,
        ] {
            assert!(serde_json::from_str::<RoadLane>(wrong).is_err(), "{wrong}");
        }
    }
}
