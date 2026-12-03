//! egui app with a pretty view and a debug view of the simulation.

mod glyphs;
mod scenarios;
mod script;
mod typescript;

use std::cell::RefCell;
use std::collections::HashMap;
use std::path::Path;
use std::rc::Rc;

use eframe::egui::{self, Color32, Pos2, Rect, Shape, Stroke};
use glam::DVec2;
use traffic_demand::Demand;
use traffic_network::{Arrow, CentreLines, MarkingStyle, RenderGeometry, Strip};
use traffic_sim::{
    AccelSource, BarrierDecision, BarrierKind, ConflictKind, DebugEvent, Field, LaneChangeError,
    LaneChangeIntent, LaneId, Light, PassCheck, Route, Side, SimState, Simulation, Vehicle,
    VehicleClass, VehicleId,
};

use script::Script;

/// How the views are drawn: every width, length, dash and colour not shared
/// with the debug view's legend. Widths, lengths and radii are in meters in the
/// world, so they scale with the zoom, unless they say otherwise.
const STYLE: Style = Style {
    grass: Color32::from_rgb(70, 110, 60),
    asphalt: Color32::from_gray(50),
    edge: Line::new(0.2, Color32::from_gray(230)),
    lane: Line::new(0.2, Color32::from_gray(230)),
    lane_dashes: Dashes { on: 2.25, period: 6.75 },
    centre: Line::new(0.15, Color32::from_rgb(240, 200, 40)),
    double_centre: Line::new(0.1, Color32::from_gray(230)),
    double_centre_gap: 0.1,
    stop: Line::new(0.6, Color32::from_gray(230)),
    give_way_dashes: Dashes { on: 0.6, period: 1.2 },
    keep_clear: Line::new(0.15, Color32::from_rgb(240, 200, 40)),
    arrow: Color32::from_gray(230),
    arrow_length: 12.0,
    arrow_clear: 2.0,
    tram: Color32::from_rgb(140, 70, 190),
    rail: Line::new(0.1, Color32::from_gray(165)),
    rail_groove: Line::new(0.05, Color32::from_gray(35)),
    selected_outline: 0.25,
    indicator: Color32::from_rgb(255, 170, 0),
    indicator_inset: 0.4,
    indicator_radius: 0.28,
    path_width: 1.0,
    path_dashes: Dashes { on: 3.0, period: 4.0 },
    path_flow: 2.5,
    light_width: 0.6,
    light_head: [1.4, 1.0],
    light_green: Color32::from_rgba_unmultiplied_const(60, 220, 90, 150),
    light_amber: Color32::from_rgba_unmultiplied_const(250, 190, 40, 170),
    light_giving_way: Color32::from_rgba_unmultiplied_const(240, 240, 240, 170),
    paused_frame: Line::new(6.0, Color32::from_rgb(220, 40, 40)),
    debug: DebugStyle {
        background: Color32::from_gray(20),
        outline: 0.08,
        end_tick: 0.5,
        vertex: 0.1,
        centerline: 0.04,
        neighbor: 0.06,
        barrier: 0.3,
        axle: 0.15,
        lane_change: 0.08,
        occupant: 0.25,
        leader: 0.08,
        merge_dashes: Dashes { on: 0.6, period: 1.0 },
        pass_body: 0.08,
        pass_corner: 0.25,
        pass_gap: 0.1,
        pass_reach: 0.03,
    },
};

/// How the views are drawn, as [`STYLE`] has it.
struct Style {
    /// The pretty view's background.
    grass: Color32,
    /// Roads' and intersections' surfaces.
    asphalt: Color32,
    /// The lines along roads' edges, and intersections' kerbs, round at their
    /// ends, so where one meets another at an angle they join without a notch.
    edge: Line,
    /// The dashed lines between lanes going the same way.
    lane: Line,
    lane_dashes: Dashes,
    /// The line between lanes going opposite ways, as one line; and as two,
    /// where the network says so, as Australia's barrier lines are, each
    /// line's and the gap between them.
    centre: Line,
    double_centre: Line,
    double_centre_gap: f64,
    /// Stop lines, and give-way lines in dashes, each painted on the side
    /// traffic comes to it from, its far edge where vehicles stop.
    stop: Line,
    give_way_dashes: Dashes,
    /// Keep-clear zones' boxes and hatching.
    keep_clear: Line,
    /// Turn arrows: their colour; how long the tallest of all is, straight on
    /// with a U-turn, every glyph drawn at the scale that makes it so; and how
    /// far short of where its lane comes in the tallest painted on a road end
    /// has its tip, the others there with their bases level with its.
    arrow: Color32,
    arrow_length: f64,
    arrow_clear: f64,
    /// A tram, with none selected.
    tram: Color32,
    /// Rails along lanes a class on rails may use, either side of the lane's
    /// centreline at its gauge: each a steel head, outside the gauge, and
    /// inside it the groove its wheels' flanges run in, as street track's.
    rail: Line,
    rail_groove: Line,
    /// How wide the selected vehicle's outline is in the pretty view.
    selected_outline: f32,
    /// Indicators: their colour, how far in from the body's front and rear
    /// ends they sit, and their radius.
    indicator: Color32,
    indicator_inset: f64,
    indicator_radius: f32,
    /// The selected vehicle's path: how wide it is, its dashes, and how fast
    /// they flow along it, in meters a second of wall-clock time.
    path_width: f32,
    path_dashes: Dashes,
    path_flow: f64,
    /// The pretty view's lines along signals' lanes while open: how wide, how
    /// wide and long the arrowhead at the end of each is, and their colours
    /// on green, on amber, and giving way beyond.
    light_width: f32,
    light_head: [f64; 2],
    light_green: Color32,
    light_amber: Color32,
    light_giving_way: Color32,
    /// The frame round the view while paused, its width in screen points.
    paused_frame: Line,
    debug: DebugStyle,
}

/// The debug view's background, and how wide its marks are; its colours are
/// shared with its legend.
struct DebugStyle {
    background: Color32,
    /// Lanes' outlines, its ticks every 10 m, and how far in from each side
    /// of a lane its ends' ticks reach.
    outline: f32,
    end_tick: f64,
    /// The radius of each of a centerline's vertices, and its width.
    vertex: f32,
    centerline: f32,
    /// Neighbors' markers, every 20 m.
    neighbor: f32,
    barrier: f32,
    axle: f32,
    lane_change: f32,
    /// The radius of each occupant record's dot.
    occupant: f32,
    leader: f32,
    merge_dashes: Dashes,
    /// Pass checks: the follower's predicted body, the radius of the other's
    /// corner, the gap between them, and the line from the follower's front.
    pass_body: f32,
    pass_corner: f32,
    pass_gap: f32,
    pass_reach: f32,
}

/// A line's width and colour.
#[derive(Clone, Copy)]
struct Line {
    width: f32,
    colour: Color32,
}

impl Line {
    const fn new(width: f32, colour: Color32) -> Self {
        Self { width, colour }
    }

    fn stroke(self) -> Stroke {
        Stroke::new(self.width, self.colour)
    }
}

/// Dashes `on` long, one starting every `period`.
#[derive(Clone, Copy)]
struct Dashes {
    on: f64,
    period: f64,
}

// Colours shared by the drawing and the debug view's legend, so not in
// [`Style`].
const SELECTED: Color32 = Color32::from_rgb(250, 210, 60);
/// The selected vehicle's path, translucent so the road shows through.
const PATH: Color32 = Color32::from_rgba_premultiplied(40, 90, 140, 140);
const OUTLINE: Color32 = Color32::from_gray(160);
const VERTEX: Color32 = Color32::from_gray(200);
const CENTERLINE: Color32 = Color32::from_gray(110);
const MAY_CHANGE: Color32 = Color32::from_rgb(80, 200, 80);
const MAY_NOT_CHANGE: Color32 = Color32::from_rgb(220, 70, 70);
const OCCUPANT: Color32 = Color32::from_rgb(200, 160, 255);
const GHOST: Color32 = Color32::from_rgb(255, 150, 40);
/// A vehicle, with none selected: white, as every vehicle unrelated to a
/// selected one is.
const VEHICLE: Color32 = Color32::WHITE;
/// Half-transparent white.
const AXLE: Color32 = Color32::from_rgba_premultiplied(0, 0, 0, 64);
const LANE_CHANGE: Color32 = Color32::from_rgb(250, 160, 60);
const LEADER_BINDING: Color32 = Color32::from_rgb(120, 230, 120);
const LEADER_OTHER: Color32 = Color32::from_rgb(60, 110, 60);
const LIGHT_GREEN: Color32 = Color32::from_rgb(60, 220, 90);
const LIGHT_AMBER: Color32 = Color32::from_rgb(250, 190, 40);
const LIGHT_RED: Color32 = Color32::from_rgb(230, 60, 50);
const GIVE_WAY: Color32 = Color32::from_rgb(240, 240, 240);
const STOP: Color32 = Color32::from_rgb(255, 120, 190);
const KEEP_CLEAR: Color32 = Color32::from_rgb(240, 200, 40);
const PASS_CORNER: Color32 = Color32::from_rgb(255, 120, 200);
const PASS_BODY: Color32 = Color32::from_rgb(120, 170, 255);
const PASS_OK: Color32 = Color32::from_rgb(80, 220, 80);
const PASS_BLOCKED: Color32 = Color32::from_rgb(230, 60, 60);

/// The speed the inspector's slow button imposes, in m/s: 20 km/h.
const SLOW_CAP: f64 = 20.0 / 3.6;
/// How far outside a vehicle a click still selects it, in screen points.
const PICK_TOLERANCE: f32 = 6.0;
/// The colours of the vehicles the selected one relates to, in turn.
const RELATED: [Color32; 8] = [
    Color32::from_rgb(70, 140, 255),
    Color32::from_rgb(230, 60, 200),
    Color32::from_rgb(40, 200, 200),
    Color32::from_rgb(255, 130, 30),
    Color32::from_rgb(150, 90, 255),
    Color32::from_rgb(60, 200, 80),
    Color32::from_rgb(255, 90, 110),
    Color32::from_rgb(140, 110, 60),
];

/// A vehicle's number, as the UI shows it: its slot's index, unique among the
/// vehicles there at once.
fn number(id: VehicleId) -> String {
    id.index().to_string()
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Entity {
    Vehicle(VehicleId),
    Lane(LaneId),
}

/// How an acceleration term is described in the inspector, and the gap it
/// keeps, if any; the vehicle it names is [`named`]'s.
fn describe(source: AccelSource) -> (String, Option<Entity>, Option<f64>) {
    match source {
        AccelSource::FreeRoad { desired_speed } => (
            format!("target speed of {:.0} km/h", desired_speed * 3.6),
            None,
            None,
        ),
        AccelSource::Leader { id, gap, headway } if headway < 1.0 => (
            format!("leader (headway ×{headway:.2})"),
            Some(Entity::Vehicle(id)),
            Some(gap),
        ),
        AccelSource::Leader { id, gap, .. } => {
            ("leader".into(), Some(Entity::Vehicle(id)), Some(gap))
        }
        AccelSource::Passing { id, gap, room } => (
            format!("passing, {room:.2} m spare"),
            Some(Entity::Vehicle(id)),
            Some(gap),
        ),
        AccelSource::Cap { max_speed: 0.0 } => ("held to a stop".into(), None, None),
        AccelSource::Cap { max_speed } => {
            (format!("capped at {:.0} km/h", max_speed * 3.6), None, None)
        }
        AccelSource::FinishingStop => (
            format!(
                "finishing a stop, below {:.0} km/h",
                traffic_sim::STOPPING_SPEED * 3.6
            ),
            None,
            None,
        ),
        AccelSource::PathEnd { gap } => ("end of known path".into(), None, Some(gap)),
        AccelSource::LimitAhead { lane, limit, gap } => (
            format!("slowing to {:.0} km/h ahead", limit * 3.6),
            Some(Entity::Lane(lane)),
            Some(gap),
        ),
        AccelSource::Barrier { lane, gap, kind, .. } => {
            let kind = match kind {
                BarrierKind::Signal { .. } => "traffic light",
                BarrierKind::GiveWay => "give way",
                BarrierKind::Stop => "stop",
                BarrierKind::KeepClear { .. } => "keep clear",
            };
            (kind.into(), Some(Entity::Lane(lane)), Some(gap))
        }
        AccelSource::Junction { id, kind: ConflictKind::Cross, gap } => (
            "crossing after".into(),
            Some(Entity::Vehicle(id)),
            Some(gap),
        ),
        AccelSource::Junction { id, kind: ConflictKind::Merge, gap } => {
            ("merging after".into(), Some(Entity::Vehicle(id)), Some(gap))
        }
        AccelSource::Merge { id, gap } => (
            "merge order after".into(),
            Some(Entity::Vehicle(id)),
            Some(gap),
        ),
        AccelSource::Model { id, model, term, gap } => {
            (format!("{model}: {term}"), id.map(Entity::Vehicle), gap)
        }
    }
}

/// The vehicle an acceleration term is for, if any.
fn named(source: AccelSource) -> Option<VehicleId> {
    match source {
        AccelSource::Leader { id, .. }
        | AccelSource::Passing { id, .. }
        | AccelSource::Junction { id, .. }
        | AccelSource::Merge { id, .. } => Some(id),
        AccelSource::Model { id, .. } => id,
        _ => None,
    }
}

/// The vehicles `id` gives way to at its barriers and its acceleration terms
/// name, each with its colour, in that order.
fn related(debug: &DebugState, id: VehicleId) -> Vec<(VehicleId, Color32)> {
    let mut out: Vec<(VehicleId, Color32)> = Vec::new();
    let barriers = debug.barriers.iter().filter(|b| b.0 == id).map(|b| b.5);
    let terms = debug.terms(id).map(|(source, _)| named(source));
    for other in barriers.chain(terms) {
        if let Some(other) = other
            && other != id
            && !out.iter().any(|&(v, _)| v == other)
        {
            out.push((other, RELATED[out.len() % RELATED.len()]));
        }
    }
    out
}

/// What colour to draw `id`'s body: `plain` with nobody selected; otherwise
/// the selected vehicle's colour, its related vehicles' colours, or white.
fn body_colour(
    id: VehicleId,
    selected: Option<VehicleId>,
    related: &[(VehicleId, Color32)],
    plain: Color32,
) -> Color32 {
    match selected {
        None => plain,
        Some(s) if s == id => SELECTED,
        Some(_) => related.iter().find(|&&(v, _)| v == id).map_or(VEHICLE, |&(_, c)| c),
    }
}

/// Runs the UI, starting on the scenario named on the command line, by its
/// key (see [`scenarios::ScenarioFile::key`]), or on the first.
fn main() -> eframe::Result {
    let scenarios = scenarios::list(Path::new(scenarios::DIR)).unwrap_or_default();
    let start = match std::env::args().nth(1) {
        None => (!scenarios.is_empty()).then_some(0),
        Some(key) => match scenarios.iter().position(|s| s.key == key) {
            Some(i) => Some(i),
            None => {
                eprintln!(
                    "No scenario called {key:?} in {}. The scenarios are:",
                    scenarios::DIR
                );
                for s in &scenarios {
                    eprintln!("  {:<32} {}", s.key, s.name);
                }
                std::process::exit(2);
            }
        },
    };
    eframe::run_native(
        "Traffic Simulator",
        eframe::NativeOptions::default(),
        Box::new(move |_cc| Ok(Box::new(App::new(scenarios, start)))),
    )
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum View {
    Pretty,
    Debug,
}

/// The side panel's tabs.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Tab {
    /// The scenarios to choose from.
    Scenarios,
    /// The debug view's layers and their legend.
    Layers,
    /// What is selected: for now, a vehicle.
    Entity,
}

struct App {
    sim: Simulation,
    /// What the debug view shows of the simulation's algorithms, from the
    /// events its debug steps return.
    debug: DebugState,
    /// The last frame's debug events, before they are applied: kept to reuse.
    events: Vec<DebugEvent>,
    /// What to draw for the network.
    render: RenderGeometry,
    /// The scenarios to choose from, and which is loaded.
    scenarios: Vec<scenarios::ScenarioFile>,
    current: Option<usize>,
    /// Why the scenarios couldn't be listed, or the last couldn't be loaded.
    error: Option<String>,
    /// What is wrong with the scenario loaded that it runs despite.
    warnings: Vec<String>,
    /// The demand stepped beside the simulation, after each of its steps,
    /// shared with the script, whose controls may change it.
    demand: Vec<Rc<RefCell<Demand>>>,
    /// The simulation and its demand as the loaded scenario's script left
    /// them, to restart from.
    initial: Option<(SimState, Vec<Demand>)>,
    /// The loaded scenario's script, kept running for its controls, and its
    /// source and file name as it was read, to run again on a restart.
    script: Option<Script>,
    source: Option<(String, String)>,
    /// The loaded scenario's controls' values, by name, kept when its script
    /// runs again.
    values: HashMap<String, f64>,
    view: View,
    /// Whether the pretty view draws signals' lanes in their lights' colours
    /// while open (see [`draw_lights`]).
    lights: bool,
    /// The side panel's tab showing.
    tab: Tab,
    paused: bool,
    /// Simulated seconds per real second.
    speed: f64,
    /// Visible region of the world, in scene coordinates (see [`to_scene`]).
    scene_rect: Rect,
    selected: Option<VehicleId>,
    /// Which debug view layers are drawn.
    layers: Layers,
    /// Why the last lane-change request for the selected vehicle was refused.
    lane_change_error: Option<LaneChangeError>,
    /// Each vehicle's corners before the last step, to draw it between there and
    /// where it is now (see [`Poses`]).
    poses: Poses,
    /// Simulated time the frames have given that hasn't been stepped yet, in
    /// seconds: less than a step.
    residual: f64,
    /// How long the last fixed steps took to simulate.
    step_times: StepTimes,
    /// How far the selected vehicle has gone, for its path's dashes.
    travelled: Travelled,
}

/// How far a vehicle has gone along its lanes since it was selected, kept so
/// its path's dashes stay put on the road as it moves on from one lane to the
/// next, where its distance along its lane starts afresh.
#[derive(Default)]
struct Travelled {
    /// The vehicle, and the lane it was on when last seen.
    seen: Option<(VehicleId, LaneId)>,
    /// How far along the lanes before that one it had gone, in meters.
    before: f64,
}

impl Travelled {
    /// How far `id` has gone, now that it is as `v` is: the lanes it has moved
    /// on from, and how far along the one it is on. A lane change keeps the
    /// distance, since its new lane runs beside its old one.
    fn update(&mut self, sim: &Simulation, id: VehicleId, v: &Vehicle) -> f64 {
        match self.seen {
            Some((seen, lane)) if seen == id && lane != v.lane() => {
                let old = sim.network().lane(lane);
                let beside = [Side::Left, Side::Right]
                    .into_iter()
                    .any(|side| old.adj(side).is_some_and(|n| n.lane == v.lane()));
                if !beside {
                    self.before += old.geometry().length();
                }
            }
            Some((seen, _)) if seen == id => {}
            _ => self.before = 0.0,
        }
        self.seen = Some((id, v.lane()));
        self.before + v.lane_pos().s
    }
}

/// How many fixed steps the step time is averaged over: a second of simulated
/// time at 30 steps a second.
const STEPS_AVERAGED: usize = 30;

/// The time each of the last [`STEPS_AVERAGED`] fixed steps of the simulation
/// took, in seconds, with the UI's recording debug sink. Several steps run in
/// one rendered frame at higher speeds, each counting as one, so it doesn't
/// vary with the speed; drawing doesn't count.
#[derive(Default)]
struct StepTimes {
    times: [f64; STEPS_AVERAGED],
    /// Where the next goes.
    next: usize,
    /// How many there are, up to [`STEPS_AVERAGED`].
    count: usize,
}

impl StepTimes {
    /// Records `steps` steps that took `seconds` together, each the average.
    fn push(&mut self, steps: u32, seconds: f64) {
        let each = seconds / f64::from(steps.max(1));
        for _ in 0..(steps as usize).min(STEPS_AVERAGED) {
            self.times[self.next] = each;
            self.next = (self.next + 1) % STEPS_AVERAGED;
            self.count = (self.count + 1).min(STEPS_AVERAGED);
        }
    }

    /// The average, in seconds, or none before the first step.
    fn average(&self) -> Option<f64> {
        (self.count > 0).then(|| self.times[..self.count].iter().sum::<f64>() / self.count as f64)
    }
}

/// Where vehicles were before the simulation's last fixed step, so they can be
/// drawn between there and where they are by how far into the next step the
/// frame has reached, rather than jumping a step at a time: interpolation, as
/// in "Fix Your Timestep". Drawn a step behind.
#[derive(Default)]
struct Poses {
    before: HashMap<VehicleId, [DVec2; 4]>,
    /// How far into the next step the frames have reached, from 0 to 1.
    alpha: f64,
}

impl Poses {
    /// Where to draw `v`'s corners, [`Poses::alpha`] of the way from before the
    /// last step to now. A vehicle that wasn't there before is drawn where it is.
    fn corners(&self, id: VehicleId, v: &Vehicle) -> [DVec2; 4] {
        let now = v.corners();
        match self.before.get(&id) {
            Some(before) => std::array::from_fn(|i| before[i].lerp(now[i], self.alpha)),
            None => now,
        }
    }
}

impl App {
    fn new(scenarios: Vec<scenarios::ScenarioFile>, start: Option<usize>) -> Self {
        let mut app = Self {
            sim: Simulation::new(traffic_sim::SimNetwork::new(Vec::new())),
            debug: DebugState::default(),
            events: Vec::new(),
            render: RenderGeometry::default(),
            scenarios,
            current: None,
            error: None,
            warnings: Vec::new(),
            demand: Vec::new(),
            initial: None,
            script: None,
            source: None,
            values: HashMap::new(),
            view: View::Pretty,
            lights: true,
            tab: Tab::Scenarios,
            paused: false,
            speed: 1.0,
            scene_rect: Rect::from_center_size(Pos2::ZERO, egui::vec2(100.0, 100.0)),
            selected: None,
            layers: Layers::default(),
            lane_change_error: None,
            poses: Poses::default(),
            residual: 0.0,
            step_times: StepTimes::default(),
            travelled: Travelled::default(),
        };
        if let Some(i) = start {
            app.load(i);
        }
        app
    }

    /// Lists the scenarios afresh, keeping the one loaded selected if it is
    /// still there.
    fn refresh(&mut self) {
        let loaded = self.current.map(|i| self.scenarios[i].path.clone());
        match scenarios::list(Path::new(scenarios::DIR)) {
            Ok(list) => {
                self.current = loaded.and_then(|path| list.iter().position(|s| s.path == path));
                self.scenarios = list;
                self.error = None;
            }
            Err(error) => self.error = Some(error),
        }
    }

    /// Reads scenario `i`'s script afresh and runs it, its controls taking the
    /// values they had if it is the one loaded, and fits the view to its
    /// network. If it fails, the simulation is left as it was.
    fn load(&mut self, i: usize) {
        if self.current != Some(i) {
            self.values.clear();
        }
        self.current = Some(i);
        let file = &self.scenarios[i];
        let name = file.path.to_string_lossy().into_owned();
        let source = match std::fs::read_to_string(&file.path) {
            Ok(source) => source,
            Err(e) => {
                self.error = Some(format!("{}: {e}", file.path.display()));
                return;
            }
        };
        let scenario = match script::run(&source, &name, &self.values) {
            Ok(scenario) => scenario,
            Err(error) => {
                self.error = Some(error);
                return;
            }
        };
        self.source = Some((source, name));
        self.start(scenario);
        self.selected = None;
        let road_points = self.render.roads.iter().flat_map(|r| r.left.iter().chain(&r.right));
        let points: Vec<Pos2> = road_points.map(|&p| to_scene(p)).collect();
        if !points.is_empty() {
            self.scene_rect = Rect::from_points(&points).expand(10.0);
        }
    }

    /// Makes `scenario`, as its script left it, the one running.
    fn start(&mut self, scenario: script::Scenario) {
        self.error = None;
        let demand = scenario.demand.iter().map(|d| d.borrow().clone()).collect();
        self.initial = Some((scenario.sim.state().clone(), demand));
        self.sim = scenario.sim;
        self.demand = scenario.demand;
        self.values =
            scenario.script.controls().iter().map(|c| (c.name.clone(), c.value)).collect();
        self.script = Some(scenario.script);
        self.render = scenario.render;
        self.warnings = scenario.warnings;
        self.debug = DebugState::default();
        self.poses = Poses::default();
        self.residual = 0.0;
        self.travelled = Travelled::default();
        self.lane_change_error = None;
    }

    /// Starts the loaded scenario's simulation over, as its script left it,
    /// without reading the script again, and with the view as it is. A script
    /// with step functions is run again, from the source it was read from, so
    /// their own state starts over too.
    fn restart(&mut self) {
        if self.script.as_ref().is_some_and(|s| s.has_steps())
            && let Some((source, name)) = &self.source
        {
            match script::run(source, name, &self.values) {
                Ok(scenario) => self.start(scenario),
                Err(error) => self.error = Some(error),
            }
            self.selected = self.selected.filter(|&id| self.sim.get(id).is_some());
            return;
        }
        let Some((sim, demand)) = &self.initial else {
            return;
        };
        self.sim = Simulation::restore(sim.clone());
        for (now, initial) in self.demand.iter().zip(demand) {
            *now.borrow_mut() = initial.clone();
        }
        // As its controls are now, not as they were.
        if let Some(script) = &mut self.script {
            for i in 0..script.controls().len() {
                let value = script.controls()[i].value;
                if let Err(error) = script.set(i, value, &mut self.sim) {
                    self.error = Some(error);
                }
            }
        }
        self.debug = DebugState::default();
        self.poses = Poses::default();
        self.residual = 0.0;
        self.travelled = Travelled::default();
        self.lane_change_error = None;
        // The same vehicle, if it was there from the start.
        self.selected = self.selected.filter(|&id| self.sim.get(id).is_some());
    }

    /// Advances the simulation by a frame's `dt` seconds of simulated time: as
    /// many whole steps as fit, with what is left over carried to the next
    /// frame, so a run is the same whatever the frame rate.
    fn advance(&mut self, dt: f64) {
        let step = self.sim.config().dt;
        self.residual += dt;
        // A step's worth, give or take rounding, so frames of exactly a step
        // take exactly one.
        let steps = ((self.residual + 1e-9 * step) / step).floor();
        self.residual = (self.residual - steps * step).max(0.0);
        self.steps(steps as u32);
        self.poses.alpha = (self.residual / step).clamp(0.0, 1.0);
    }

    /// Takes `steps` fixed steps, recording each one's debug events and where
    /// vehicles were before the last.
    fn steps(&mut self, steps: u32) {
        if steps == 0 {
            return;
        }
        let started = std::time::Instant::now();
        for i in 0..steps {
            if i == steps - 1 {
                self.poses.before = self.sim.vehicles().map(|(id, v)| (id, v.corners())).collect();
            }
            self.sim.step_debug(&mut self.events);
            for demand in &self.demand {
                demand.borrow_mut().step(&mut self.sim);
            }
            // The script's step functions; one failing pauses the run, so its
            // error is shown once, not every step.
            if let Some(script) = &mut self.script
                && let Err(error) = script.step(&mut self.sim)
            {
                self.error = Some(error);
                self.paused = true;
                break;
            }
        }
        for event in self.events.drain(..) {
            self.debug.apply(event);
        }
        self.step_times.push(steps, started.elapsed().as_secs_f64());
    }

    fn controls(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.view, View::Pretty, "Pretty");
            ui.selectable_value(&mut self.view, View::Debug, "Debug");
            if self.view == View::Pretty {
                ui.toggle_value(&mut self.lights, "Lights")
                    .on_hover_text("Signals' lanes in their lights' colours while open");
            }
            ui.separator();
            let label = if self.paused { "Play" } else { "Pause" };
            if ui.button(label).clicked() {
                self.paused = !self.paused;
            }
            if ui.add_enabled(self.paused, egui::Button::new("Step")).clicked() {
                self.steps(1);
            }
            for (speed, label) in [
                (0.1, "0.1×"),
                (0.5, "0.5×"),
                (1.0, "1×"),
                (2.0, "2×"),
                (5.0, "5×"),
                (10.0, "10×"),
                (20.0, "20×"),
                (100.0, "100×"),
            ] {
                ui.selectable_value(&mut self.speed, speed, label);
            }
            ui.separator();
            // The average time a fixed step takes, and its share of the time it
            // simulates.
            if let Some(average) = self.step_times.average() {
                let step = self.sim.config().dt;
                ui.monospace(format!(
                    "step {:.2} ms ({:.0}% of 1/{:.0} s)",
                    average * 1000.0,
                    average / step * 100.0,
                    1.0 / step
                ))
                .on_hover_text(
                    "The last 30 fixed steps' average time to simulate, with the UI's \
                     debug recording, whatever the speed; drawing isn't counted",
                );
            }
            // How many vehicles are in the network.
            let vehicles = self.sim.vehicles().count();
            ui.monospace(format!("{vehicles} vehicles"))
                .on_hover_text("Vehicles in the network now, not counting any waiting to enter");
            // How many vehicles its demand has waiting at entries for room: a
            // stuck entry shows here.
            if !self.demand.is_empty() {
                let waiting: u32 = self.demand.iter().map(|d| d.borrow().waiting()).sum();
                ui.monospace(format!("{waiting} waiting to enter")).on_hover_text(
                    "Vehicles that have arrived at the network's entries but haven't yet found \
                     room to be inserted",
                );
            }
            ui.separator();
            let restart = egui::Button::new("Restart");
            let restart = ui
                .add_enabled(self.initial.is_some(), restart)
                .on_hover_text("Start the simulation over, without reading the script again");
            if restart.clicked() {
                self.restart();
            }
            let reset = ui.add_enabled(self.current.is_some(), egui::Button::new("Reset"));
            let reset = reset.on_hover_text("Read the script again and run it");
            if let Some(i) = self.current
                && reset.clicked()
            {
                self.load(i);
            }
        });
        if let Some(error) = &self.error {
            ui.colored_label(Color32::from_rgb(230, 80, 70), error);
        }
        if !self.warnings.is_empty() {
            let amber = Color32::from_rgb(230, 160, 50);
            let count = match self.warnings.len() {
                1 => "1 warning".to_string(),
                n => format!("{n} warnings"),
            };
            let heading = egui::RichText::new(count).color(amber);
            egui::CollapsingHeader::new(heading).id_salt("warnings").show(ui, |ui| {
                let scroll = egui::ScrollArea::vertical().max_height(150.0);
                scroll.auto_shrink([false, true]).show(ui, |ui| {
                    for warning in &self.warnings {
                        ui.colored_label(amber, warning);
                    }
                });
            });
        }
    }

    /// The scenarios to choose from, the one loaded highlighted: choosing
    /// another loads it.
    fn scenario_picker(&mut self, ui: &mut egui::Ui) {
        if ui.button("Refresh").on_hover_text("List the scenarios afresh").clicked() {
            self.refresh();
        }
        let mut chosen = self.current;
        // Each the panel's width, its name to the left, those in a folder
        // under its heading.
        let layout = egui::Layout::top_down_justified(egui::Align::LEFT);
        let scenarios = &self.scenarios;
        let mut pick = |ui: &mut egui::Ui, i: usize| {
            let scenario = &scenarios[i];
            let label = ui.selectable_label(chosen == Some(i), &scenario.name);
            if label.on_hover_text(scenario.path.display().to_string()).clicked() {
                chosen = Some(i);
            }
        };
        ui.with_layout(layout, |ui| {
            let mut i = 0;
            while i < scenarios.len() {
                let Some(folder) = scenarios[i].folder() else {
                    pick(ui, i);
                    i += 1;
                    continue;
                };
                let end = (i..scenarios.len())
                    .find(|&j| scenarios[j].folder() != Some(folder))
                    .unwrap_or(scenarios.len());
                egui::CollapsingHeader::new(folder)
                    .default_open(true)
                    .show(ui, |ui| (i..end).for_each(|j| pick(ui, j)));
                i = end;
            }
        });
        if let Some(i) = chosen
            && chosen != self.current
        {
            self.load(i);
        }
        self.script_controls(ui);
    }

    /// The loaded scenario's controls, if its script made any: those that
    /// call the script back as they change, and those that run it again once
    /// let go of.
    fn script_controls(&mut self, ui: &mut egui::Ui) {
        let Some(script) = &mut self.script else {
            return;
        };
        if script.controls().is_empty() {
            return;
        }
        ui.separator();
        ui.heading("Controls");
        let mut rerun = false;
        for i in 0..script.controls().len() {
            let control = &script.controls()[i];
            let mut value = control.value;
            let restart = control.restart;
            // Whether it changed, and whether it is let go of: a slider once
            // it is, not as it is dragged; a checkbox or choice at once.
            let (changed, settled) = match &control.kind {
                script::Kind::Slider { min, max, step } => {
                    // A typed value takes effect once entered, not at each
                    // key, which its step would round: typing 800 by 50s
                    // would go 0, 00, 000.
                    let mut slider =
                        egui::Slider::new(&mut value, *min..=*max).update_while_editing(false);
                    if let Some(step) = step {
                        slider = slider.step_by(*step);
                    }
                    ui.label(&control.name);
                    let response = ui.add(slider);
                    let settled =
                        response.drag_stopped() || response.changed() && !response.dragged();
                    (response.changed(), settled)
                }
                script::Kind::Checkbox => {
                    let mut checked = value != 0.0;
                    let changed = ui.checkbox(&mut checked, &control.name).changed();
                    value = f64::from(u8::from(checked));
                    (changed, changed)
                }
                script::Kind::Choice { options } => {
                    let mut chosen = value as usize;
                    ui.label(&control.name);
                    egui::ComboBox::from_id_salt(("choice", i))
                        .selected_text(&options[chosen])
                        .show_ui(ui, |ui| {
                            for (k, option) in options.iter().enumerate() {
                                ui.selectable_value(&mut chosen, k, option);
                            }
                        });
                    let changed = chosen != value as usize;
                    value = chosen as f64;
                    (changed, changed)
                }
            };
            if changed && let Err(error) = script.set(i, value, &mut self.sim) {
                self.error = Some(error);
            }
            let control = &script.controls()[i];
            self.values.insert(control.name.clone(), control.value);
            if restart && settled {
                rerun = true;
            }
        }
        if rerun && let Some(i) = self.current {
            self.load(i);
        }
    }

    fn inspector(&mut self, ui: &mut egui::Ui, id: VehicleId) {
        let Some(v) = self.sim.get(id) else {
            ui.label("Vehicle has left the network.");
            return;
        };
        let pos = v.lane_pos();
        egui::Grid::new("inspector").num_columns(2).striped(true).show(ui, |ui| {
            ui.label("id");
            ui.label(egui::RichText::new(number(id)).monospace().color(SELECTED));
            fill_row(ui);
            ui.end_row();
            let mut row = |name: &str, value: String| {
                ui.label(name);
                ui.monospace(value);
                ui.end_row();
            };
            row("lane", format!("{}", v.lane().0));
            let neighbor = |side| match self.sim.network().lane(v.lane()).adj(side) {
                Some(n) if n.can_change => format!("{}", n.lane.0),
                Some(n) => format!("{} (no change)", n.lane.0),
                None => "none".into(),
            };
            row("left", neighbor(Side::Left));
            row("right", neighbor(Side::Right));
            let side = |side: Option<Side>| match side {
                Some(Side::Left) => "left".to_string(),
                Some(Side::Right) => "right".to_string(),
                None => "none".to_string(),
            };
            row("old side", side(v.old_side()));
            match v.lane_change() {
                Some(change) => {
                    let done = (pos.s - change.s0) / change.length;
                    row(
                        "changing",
                        format!("{:.0}% of {:.0} m", 100.0 * done, change.length),
                    )
                }
                None => row("changing", "no".into()),
            }
            match v.intent() {
                LaneChangeIntent::Indicating { side: to, since, .. } => {
                    let since = self.sim.time() - since;
                    row("indicating", format!("{} for {since:.1} s", side(Some(to))));
                }
                LaneChangeIntent::Desire { side: to, check } => {
                    let checking = if check.is_some() {
                        ", checking the gap"
                    } else {
                        ""
                    };
                    row(
                        "indicating",
                        format!("no, wants {}{checking}", side(Some(to))),
                    );
                }
                LaneChangeIntent::None => row("indicating", "no".into()),
            }
            let path: Vec<_> = v.path().iter().map(|l| l.0.to_string()).collect();
            row("path", path.join(" → "));
            match self.sim.route(id) {
                Some(Route::Destination(destination)) => {
                    let lanes: Vec<_> =
                        self.sim.destination(destination).iter().map(|l| l.0.to_string()).collect();
                    row("route", format!("to lanes {}", lanes.join(", ")));
                    let way = match self.sim.time_to(destination, v.spec().class, v.lane()) {
                        Some((time, changes)) => {
                            format!("{time:.0} s from this lane's start, {changes} lane changes")
                        }
                        None => "none from here".into(),
                    };
                    row("way", way);
                }
                _ => row("route", "random".into()),
            }
            row("s", format!("{:.2} m", pos.s));
            row("t", format!("{:+.3} m", pos.t));
            row(
                "speed",
                format!("{:.1} km/h ({:.2} m/s)", v.speed() * 3.6, v.speed()),
            );
            let limit = self.sim.network().lane(v.lane()).speed_limit();
            row(
                "speed limit",
                format!(
                    "{:.0} km/h, wanting {:.0} km/h",
                    limit * 3.6,
                    self.sim.driver(id).map_or(limit, |d| d.desired_speed(v.spec(), limit)) * 3.6
                ),
            );
            row("accel", format!("{:+.2} m/s²", v.accel()));
            row(
                "stopping",
                if self.sim.stopping(id) { "yes" } else { "no" }.into(),
            );
            row("curvature", format!("{:+.4} /m", v.curvature()));
        });

        ui.separator();
        ui.strong("Acceleration terms");
        let related = related(&self.debug, id);
        let colour_of = |other: VehicleId| {
            related.iter().find(|&&(v, _)| v == other).map_or(SELECTED, |&(_, c)| c)
        };
        let terms: Vec<_> = self.debug.terms(id).collect();
        egui::Grid::new("accel terms").num_columns(4).striped(true).show(ui, |ui| {
            for heading in ["term", "entity", "gap", "m/s²"] {
                ui.strong(heading);
            }
            fill_row(ui);
            ui.end_row();
            for &(source, accel) in &terms {
                let (term, entity, gap) = describe(source);
                ui.label(term);
                match entity {
                    Some(Entity::Vehicle(other)) => {
                        ui.label(egui::RichText::new(number(other)).color(colour_of(other)))
                    }
                    Some(Entity::Lane(lane)) => ui.label(lane.0.to_string()),
                    None => ui.label(""),
                };
                ui.monospace(gap.map_or(String::new(), |gap| format!("{gap:.2} m")));
                let value = egui::RichText::new(format!("{accel:+.2}")).monospace();
                ui.label(match accel == v.accel() {
                    true => value.strong().color(SELECTED),
                    false => value,
                });
                ui.end_row();
            }
        });
        // The vehicle's acceleration is the minimum of its terms, so if none
        // matches, an input to the model wasn't recorded.
        if !terms.is_empty() && !terms.iter().any(|&(_, accel)| accel == v.accel()) {
            ui.colored_label(Color32::RED, "No recorded term matches the acceleration.");
        }

        // What the models last weighed up for it, a table for each model: a
        // row for each field, a column for each thing it weighed up.
        let evals = self.debug.decisions.get(&id).cloned().unwrap_or_default();
        let mut models: Vec<&'static str> = Vec::new();
        for (model, _) in &evals {
            if !models.contains(model) {
                models.push(model);
            }
        }
        for model in models {
            ui.separator();
            egui::CollapsingHeader::new(egui::RichText::new(format!("Model: {model}")).strong())
                .id_salt(("model", model))
                .default_open(false)
                .show(ui, |ui| {
                    let columns: Vec<_> =
                        evals.iter().filter(|e| e.0 == model).map(|e| &e.1).collect();
                    let mut names: Vec<&'static str> = Vec::new();
                    for &(name, _) in columns.iter().flat_map(|c| c.iter()) {
                        if !names.contains(&name) {
                            names.push(name);
                        }
                    }
                    egui::Grid::new(("model", model))
                        .num_columns(columns.len() + 1)
                        .striped(true)
                        .show(ui, |ui| {
                            for (k, name) in names.into_iter().enumerate() {
                                ui.label(name);
                                for column in &columns {
                                    let value = column.iter().find(|f| f.0 == name).map(|f| f.1);
                                    ui.label(match value {
                                        Some(Field::Num(x)) => format!("{x:+.2}"),
                                        Some(Field::Flag(b)) => if b { "yes" } else { "no" }.into(),
                                        Some(Field::Text(t)) => t.into(),
                                        Some(Field::None) | None => "–".into(),
                                    });
                                }
                                if k == 0 {
                                    fill_row(ui);
                                }
                                ui.end_row();
                            }
                        });
                });
        }

        ui.separator();
        ui.label(format!("Committed to {} barriers ahead", v.committed()));
        let decisions = self.debug.barriers.iter().filter(|b| b.0 == id);
        for &(_, lane, index, gap, decision, yields_to) in decisions {
            let what = match decision {
                BarrierDecision::Commit => "commits".to_string(),
                BarrierDecision::Pass => "passes for now".to_string(),
                BarrierDecision::Hold(accel) => format!("held, {accel:+.2} m/s²"),
            };
            let font = egui::TextStyle::Small.resolve(ui.style());
            let plain = egui::TextFormat::simple(font.clone(), ui.visuals().text_color());
            let mut text = egui::text::LayoutJob::default();
            let line = format!("Barrier {index} on lane {}, gap {gap:.1} m: {what}", lane.0);
            text.append(&line, 0.0, plain.clone());
            if let Some(other) = yields_to {
                text.append(", giving way to ", 0.0, plain);
                text.append(
                    &number(other),
                    0.0,
                    egui::TextFormat::simple(font, colour_of(other)),
                );
            }
            ui.add(egui::Label::new(text).wrap());
        }
    }

    /// The selected vehicle's controls, in two rows of equal-width buttons: lane
    /// changes, then speed caps.
    fn inspector_actions(&mut self, ui: &mut egui::Ui, id: VehicleId) {
        if let Some(error) = self.lane_change_error {
            ui.colored_label(Color32::RED, error.to_string());
        }
        let cap = self.sim.speed_cap(id);
        let gap = ui.spacing().item_spacing.x;
        let size = egui::vec2(
            (ui.available_width() - gap) / 2.0,
            ui.spacing().interact_size.y,
        );
        ui.horizontal(|ui| {
            if ui.add_sized(size, egui::Button::new("Change left")).clicked() {
                self.lane_change_error = self.sim.change_lane(id, Side::Left).err();
            }
            if ui.add_sized(size, egui::Button::new("Change right")).clicked() {
                self.lane_change_error = self.sim.change_lane(id, Side::Right).err();
            }
        });
        ui.horizontal(|ui| {
            // Each a toggle, drawn as an ordinary button when off and highlighted
            // when on; turning one on replaces the other.
            for (label, max_speed) in [("Stop", 0.0), ("20 km/h", SLOW_CAP)] {
                let on = cap == Some(max_speed);
                if ui.add_sized(size, egui::Button::new(label).selected(on)).clicked() {
                    if on {
                        self.sim.release(id);
                    } else {
                        self.sim.cap_speed(id, max_speed);
                    }
                }
            }
        });
    }

    /// Selects the vehicle under `point` (scene coordinates), or clears the selection.
    fn pick(&mut self, point: Pos2, tolerance: f64) {
        self.lane_change_error = None;
        let world = DVec2::new(point.x as f64, -point.y as f64);
        self.selected = self.sim.vehicle_at(world, tolerance);
        if self.selected.is_some() {
            self.tab = Tab::Entity;
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        // Space toggles pause, unless a text field is being edited. Consumed
        // before the panels are drawn, so a focused button doesn't also click.
        let typing = ui.ctx().egui_wants_keyboard_input();
        if !typing && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Space)) {
            self.paused = !self.paused;
        }
        // The number keys pick a speed: 1×, 2×, 5× and 20×.
        for (key, speed) in [
            (egui::Key::Num1, 1.0),
            (egui::Key::Num2, 2.0),
            (egui::Key::Num3, 5.0),
            (egui::Key::Num4, 20.0),
            (egui::Key::Num5, 100.0),
        ] {
            if !typing && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, key)) {
                self.speed = speed;
            }
        }

        egui::Panel::top("controls").show(ui, |ui| self.controls(ui));

        // Always shown at a fixed width, so selecting a vehicle doesn't move the scene.
        egui::Panel::right("inspector")
            .resizable(true)
            .default_size(480.0)
            .show(ui, |ui| {
                egui::Panel::top("tabs")
                    .frame(egui::Frame::new().inner_margin(egui::Margin::symmetric(0, 6)))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut self.tab, Tab::Scenarios, "Scenarios");
                            ui.selectable_value(&mut self.tab, Tab::Layers, "Layers");
                            ui.selectable_value(&mut self.tab, Tab::Entity, "Entity");
                        });
                    });
                // Each tab scrolls on its own, so switching keeps each one's place.
                // Content that is too wide scrolls instead of widening the panel,
                // which would shift the scene.
                match self.tab {
                    Tab::Scenarios => {
                        egui::ScrollArea::vertical()
                            .id_salt("scenarios")
                            .auto_shrink(false)
                            .show(ui, |ui| self.scenario_picker(ui));
                    }
                    Tab::Layers => {
                        // Vertical only, so the descriptions wrap.
                        egui::ScrollArea::vertical().id_salt("layers").auto_shrink(false).show(
                            ui,
                            |ui| {
                                ui.small("Select a vehicle to show only its marks.");
                                self.layers.legend(ui);
                            },
                        );
                    }
                    Tab::Entity => match self.selected {
                        Some(id) => {
                            // Pinned to the bottom, so the buttons stay put as the
                            // details above them grow and shrink.
                            if self.sim.get(id).is_some() {
                                egui::Panel::bottom("vehicle actions")
                                    .frame(
                                        egui::Frame::new()
                                            .inner_margin(egui::Margin::symmetric(0, 6)),
                                    )
                                    .show(ui, |ui| self.inspector_actions(ui, id));
                            }
                            egui::ScrollArea::both().id_salt("entity").auto_shrink(false).show(
                                ui,
                                |ui| {
                                    ui.heading("Vehicle");
                                    self.inspector(ui, id);
                                },
                            );
                        }
                        None => {
                            ui.label("Nothing selected. Click a vehicle to inspect it.");
                        }
                    },
                }
            });

        if !self.paused {
            let dt = ui.input(|i| i.stable_dt).min(0.1) as f64;
            self.advance(dt * self.speed);
            ui.ctx().request_repaint();
        }

        egui::CentralPanel::default().show(ui, |ui| {
            let background = match self.view {
                View::Pretty => STYLE.grass,
                View::Debug => STYLE.debug.background,
            };
            ui.painter().rect_filled(ui.max_rect(), 0.0, background);
            let scene = egui::Scene::new().zoom_range(0.1..=200.0).scroll_zooms(true);
            let related = self.selected.map(|id| related(&self.debug, id)).unwrap_or_default();
            // Wall-clock time, so a selected vehicle's path flows even while paused.
            let time = ui.input(|i| i.time);
            if self.selected.is_some() {
                ui.ctx().request_repaint();
            }
            // Where the path's dashes are: flowing on, and staying put on the
            // road as the vehicle moves.
            let selected = self.selected.and_then(|id| Some((id, self.sim.get(id)?)));
            let march = selected.map_or(0.0, |(id, v)| {
                STYLE.path_flow * time - self.travelled.update(&self.sim, id, v)
            });
            let response = scene
                .show(ui, &mut self.scene_rect, |ui| match self.view {
                    View::Pretty => draw_pretty(
                        ui.painter(),
                        &self.sim,
                        &self.render,
                        self.lights,
                        self.selected,
                        &related,
                        &self.poses,
                        march,
                    ),
                    View::Debug => draw_debug(
                        ui.painter(),
                        &self.sim,
                        &self.debug,
                        self.selected,
                        &related,
                        &self.layers,
                        &self.poses,
                        march,
                    ),
                })
                .response;
            if response.clicked()
                && let Some(point) = response.hover_pos()
            {
                let to_global = ui.ctx().layer_transform_to_global(response.layer_id);
                let scale = to_global.map_or(1.0, |t| t.scaling);
                self.pick(point, (PICK_TOLERANCE / scale) as f64);
            }
            // A thick red frame round the view while paused, so a still scene
            // isn't taken for an empty one: on a layer of its own above the
            // panels, the scene's a sublayer of this one, so over everything
            // drawn in it, and below popups, as the side panel's choices'.
            if self.paused {
                let stroke = STYLE.paused_frame.stroke();
                let rect = ui.max_rect();
                let layer =
                    egui::LayerId::new(egui::Order::Middle, egui::Id::unique("paused frame"));
                let painter = ui.ctx().layer_painter(layer).with_clip_rect(rect);
                let frame = rect.shrink(0.5 * stroke.width);
                painter.rect_stroke(frame, 0.0, stroke, egui::StrokeKind::Middle);
            }
        });
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_pretty(
    painter: &egui::Painter,
    sim: &Simulation,
    render: &RenderGeometry,
    lights: bool,
    selected: Option<VehicleId>,
    related: &[(VehicleId, Color32)],
    poses: &Poses,
    march: f64,
) {
    let asphalt = STYLE.asphalt;
    for surface in &render.intersections {
        painter.add(fan_mesh(surface, asphalt));
    }
    for strip in &render.roads {
        painter.add(strip_mesh(strip, asphalt));
    }
    if let Some(id) = selected {
        draw_path(painter, sim, id, march);
    }
    let (edge, lane, centre) = (
        STYLE.edge.stroke(),
        STYLE.lane.stroke(),
        STYLE.centre.stroke(),
    );
    let (stop, keep_clear) = (STYLE.stop.stroke(), STYLE.keep_clear.stroke());
    for marking in &render.markings {
        let points: Vec<Pos2> = marking.points.iter().map(|&p| to_scene(p)).collect();
        match marking.style {
            // With round ends, so where one meets another at an angle, as a
            // road's edge does a kerb, they join without a notch.
            MarkingStyle::Edge => {
                for &end in [points.first(), points.last()].iter().flatten() {
                    painter.circle_filled(*end, 0.5 * edge.width, edge.color);
                }
                painter.add(Shape::line(points, edge));
            }
            MarkingStyle::Centre => match render.centre_lines {
                CentreLines::Single => drop(painter.add(Shape::line(points, centre))),
                CentreLines::Double => {
                    let line = STYLE.double_centre;
                    let apart = 0.5 * (STYLE.double_centre_gap + f64::from(line.width));
                    for side in [apart, -apart] {
                        let points = offset(&marking.points, side).map(to_scene).collect();
                        painter.add(Shape::line(points, line.stroke()));
                    }
                }
            },
            // Flat-ended, so a box's sides end on its stop line's far edge.
            MarkingStyle::Box => drop(painter.add(Shape::line(points, edge))),
            MarkingStyle::Stop => {
                let band = band(&marking.points, stop.width, marking.heading);
                painter.add(Shape::convex_polygon(
                    band.to_vec(),
                    stop.color,
                    Stroke::NONE,
                ));
            }
            MarkingStyle::GiveWay => {
                for dash in dashes(&marking.points, STYLE.give_way_dashes, false) {
                    let band = band(&dash, stop.width, marking.heading);
                    painter.add(Shape::convex_polygon(
                        band.to_vec(),
                        stop.color,
                        Stroke::NONE,
                    ));
                }
            }
            MarkingStyle::KeepClear => drop(painter.add(Shape::line(points, keep_clear))),
            MarkingStyle::Solid => drop(painter.add(Shape::line(points, lane))),
            MarkingStyle::Dashed => {
                for dash in dashes(&marking.points, STYLE.lane_dashes, true) {
                    painter.add(Shape::line(dash.into_iter().map(to_scene).collect(), lane));
                }
            }
        }
    }
    painter.add(arrows_mesh(&render.arrows, render.drives_on));
    // Over the paint, as steel set in the road is.
    draw_rails(painter, sim);
    if lights {
        draw_lights(painter, sim);
    }
    for (id, v) in sim.vehicles() {
        // Where it is drawn, between steps: the indicators go with the body.
        let drawn = poses.corners(id, v);
        let corners = drawn.map(to_scene).to_vec();
        let outline = if Some(id) == selected {
            Stroke::new(STYLE.selected_outline, SELECTED)
        } else {
            Stroke::NONE
        };
        let plain = match v.spec().class {
            VehicleClass::Tram => STYLE.tram,
            _ => VEHICLE,
        };
        let colour = body_colour(id, selected, related, plain);
        painter.add(Shape::convex_polygon(corners, colour, outline));
        draw_indicators(painter, sim, v, drawn);
    }
}

/// Rails along every lane a class on rails may use, through intersections too,
/// either side of its centreline at the class's gauge, between the rails'
/// inner faces (see [`Style::rail`]).
fn draw_rails(painter: &egui::Painter, sim: &Simulation) {
    let (rail, groove) = (STYLE.rail, STYLE.rail_groove);
    // Every head first, then every groove over them, so where tracks cross,
    // the grooves run through the heads, as they are cut through them.
    let head = 0.5 * f64::from(rail.width);
    let flangeway = -0.5 * f64::from(groove.width);
    for (line, beyond) in [(rail, head), (groove, flangeway)] {
        for (_, lane) in sim.network().lanes() {
            let allows = lane.allows();
            let gauges = (VehicleClass::ALL.into_iter())
                .filter(|&class| allows.contains(class))
                .filter_map(VehicleClass::gauge);
            let centre: Vec<DVec2> = lane.geometry().centerline().collect();
            for gauge in gauges {
                for side in [-1.0, 1.0] {
                    let t = side * (0.5 * gauge + beyond);
                    let points = offset_line(&centre, t).into_iter().map(to_scene);
                    painter.add(Shape::line(points.collect(), line.stroke()));
                }
            }
        }
    }
}

/// `points` offset `t` to the left, along the miter at each vertex, so each
/// segment stays parallel to its own.
fn offset_line(points: &[DVec2], t: f64) -> Vec<DVec2> {
    let normal = |a: DVec2, b: DVec2| (b - a).normalize_or_zero().perp();
    (0..points.len())
        .map(|i| {
            let before = (i > 0).then(|| normal(points[i - 1], points[i]));
            let after = (i + 1 < points.len()).then(|| normal(points[i], points[i + 1]));
            let miter = match (before, after) {
                // Along both normals' sum, so far as to be `t` from each
                // segment's line.
                (Some(a), Some(b)) => (a + b) / (1.0 + a.dot(b)).max(0.1),
                (Some(n), None) | (None, Some(n)) => n,
                (None, None) => DVec2::ZERO,
            };
            points[i] + t * miter
        })
        .collect()
}

/// Widens the last column of a grid to the edge of the panel, called in its
/// last cell, so the table and its stripes span the panel's width. Inside a
/// scroll area that scrolls sideways, the width available is only as wide as
/// the content was, so it reaches to the visible edge instead.
fn fill_row(ui: &mut egui::Ui) {
    let width = ui.clip_rect().right() - ui.cursor().left();
    ui.allocate_space(egui::vec2(width.max(0.0), 0.0));
}

/// A vehicle's path, along its lanes' centerlines from its rear axle to the
/// end of the last lane it knows it will take, as a thick dashed line, its
/// first dash starting `march` meters along it, as far as the dashes have
/// flowed less how far the vehicle has gone, so they flow slowly the way it
/// goes and stay put on the road as it moves.
fn draw_path(painter: &egui::Painter, sim: &Simulation, id: VehicleId, march: f64) {
    let Some(v) = sim.get(id) else {
        return;
    };
    // From its rear axle to its front axle, then along its front axle's course:
    // its lanes' centerlines, offset along the quintic of a lane change in
    // progress, so the line runs smoothly onto its new lane.
    let front = v.front_s();
    let change = v.lane_change();
    let mut points = vec![
        to_scene(v.pos()),
        to_scene(v.pos() + v.dir() * v.spec().wheelbase()),
    ];
    // How far along its path each lane starts.
    let mut base = 0.0;
    let mut along = Vec::new();
    for &lane in v.path() {
        let geometry = sim.network().lane(lane).geometry();
        // Its vertices, and every meter through a lane change, ahead of the front axle.
        along.clear();
        let mut s = 0.0;
        let mut last: Option<DVec2> = None;
        for p in geometry.centerline() {
            s += last.map_or(0.0, |q| p.distance(q));
            last = Some(p);
            along.push(s);
        }
        if let Some(c) = change {
            let (from, to) = (
                (c.s0 - base).max(0.0),
                (c.end() - base).min(geometry.length()),
            );
            along.extend((0..).map(|k| from + k as f64).take_while(|&s| s < to));
        }
        along.retain(|&s| base + s > front);
        along.sort_by(f64::total_cmp);
        for &s in &along {
            let t = change.map_or(0.0, |c| c.offset_at(base + s));
            points.push(to_scene(geometry.lane_to_world(geometry.lane_pos(s, t))));
        }
        base += geometry.length();
    }
    let Dashes { on, period } = STYLE.path_dashes;
    let offset = march.rem_euclid(period) as f32;
    let stroke = Stroke::new(STYLE.path_width, PATH);
    painter.extend(dashed_path(
        &points,
        stroke,
        on as f32,
        (period - on) as f32,
        offset,
    ));
}

/// A dashed line along `points`, its dashes `dash` long and `gap` apart, one
/// starting `offset` along it, the one before cut short where the line starts.
/// Each dash is one stroked path, bending with the line and joined at its
/// vertices, rather than a straight segment for each piece of it, which leaves
/// notches on the outside of a bend when the line is thick.
fn dashed_path(points: &[Pos2], stroke: Stroke, dash: f32, gap: f32, offset: f32) -> Vec<Shape> {
    let period = dash + gap;
    let mut shapes = Vec::new();
    // The dash being drawn, and where along the line it starts.
    let mut current = Vec::new();
    let mut start = offset.rem_euclid(period) - period;
    // How far along the line the piece from `a` starts.
    let mut along = 0.0;
    for piece in points.windows(2) {
        let (a, b) = (piece[0], piece[1]);
        let length = a.distance(b);
        if length == 0.0 {
            continue;
        }
        let at = |d: f32| a + (b - a) * ((d - along) / length);
        let end = along + length;
        loop {
            if current.is_empty() {
                if start + dash <= along {
                    start += period;
                    continue;
                }
                if start >= end {
                    break;
                }
                current.push(at(start.max(along)));
            }
            if start + dash <= end {
                current.push(at(start + dash));
                shapes.push(Shape::line(std::mem::take(&mut current), stroke));
                start += period;
            } else {
                current.push(b);
                break;
            }
        }
        along = end;
    }
    if current.len() >= 2 {
        shapes.push(Shape::line(current, stroke));
    }
    shapes
}

/// Blinking indicators on the side a vehicle is indicating to, or changing
/// toward, at about 1.5 Hz, on its body as drawn, `corners`: rear left, rear
/// right, front right, front left.
fn draw_indicators(painter: &egui::Painter, sim: &Simulation, v: &Vehicle, corners: [DVec2; 4]) {
    let side = v
        .intent()
        .indicating()
        .or(v.lane_change().and(v.old_side()).map(Side::opposite));
    let Some(side) = side else {
        return;
    };
    if (sim.time() * 1.5).fract() >= 0.5 {
        return;
    }
    let [rear_left, rear_right, front_right, front_left] = corners;
    let (rear, front) = match side {
        Side::Left => (rear_left, front_left),
        Side::Right => (rear_right, front_right),
    };
    // A little in from each end, along that side.
    let along = (front - rear).normalize_or_zero() * STYLE.indicator_inset;
    for p in [rear + along, front - along] {
        painter.circle_filled(to_scene(p), STYLE.indicator_radius, STYLE.indicator);
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_debug(
    painter: &egui::Painter,
    sim: &Simulation,
    debug: &DebugState,
    selected: Option<VehicleId>,
    related: &[(VehicleId, Color32)],
    layers: &Layers,
    poses: &Poses,
    march: f64,
) {
    // With a vehicle selected, only its own marks are drawn; otherwise everyone's.
    // Vehicle bodies and the network are always drawn.
    let shown = |id: VehicleId| selected.is_none_or(|s| s == id);
    if let Some(id) = selected.filter(|_| layers.on(Layer::Path)) {
        draw_path(painter, sim, id, march);
    }
    let widths = STYLE.debug;
    let thin = Stroke::new(widths.outline, OUTLINE);
    for (_, lane) in sim.network().lanes() {
        if layers.on(Layer::LaneOutlines) {
            let geometry = lane.geometry();
            // Its sides, and at each end a tick in from each side along the
            // end, so where lanes meet end to end their ticks coincide.
            let outline: Vec<_> = geometry.outline().collect();
            let n = outline.len();
            let (left, right) = outline.split_at(n / 2);
            for side in [left, right] {
                painter.add(Shape::line(
                    side.iter().map(|&p| to_scene(p)).collect(),
                    thin,
                ));
            }
            for [a, b] in [
                [outline[n - 1], outline[0]],
                [left[left.len() - 1], right[0]],
            ] {
                let tick = widths.end_tick.min(0.5 * a.distance(b));
                for (corner, other) in [(a, b), (b, a)] {
                    let inward = corner + tick * (other - corner).normalize_or_zero();
                    painter.line_segment([to_scene(corner), to_scene(inward)], thin);
                }
            }
        }

        if layers.on(Layer::Centerlines) {
            let centerline: Vec<_> = lane.geometry().centerline().map(to_scene).collect();
            for &p in &centerline {
                painter.circle_filled(p, widths.vertex, VERTEX);
            }
            painter.add(Shape::line(
                centerline,
                Stroke::new(widths.centerline, CENTERLINE),
            ));
        }

        if layers.on(Layer::Ticks) {
            let geometry = lane.geometry();
            for i in 0..=(geometry.length() / 10.0) as u32 {
                let s = 10.0 * i as f64;
                let pos = geometry.lane_pos(s, 0.0);
                let left = geometry.half_width(pos, Side::Left);
                let right = -geometry.half_width(pos, Side::Right);
                let ends = [left, right]
                    .map(|t| to_scene(geometry.lane_to_world(geometry.lane_pos(s, t))));
                painter.line_segment(ends, thin);
            }
        }

        // Every 20 m, from the centerline to each side's edge.
        if layers.on(Layer::Neighbors) {
            for side in [Side::Left, Side::Right] {
                let Some(n) = lane.adj(side) else { continue };
                let color = if n.can_change {
                    MAY_CHANGE
                } else {
                    MAY_NOT_CHANGE
                };
                let geometry = lane.geometry();
                let sign = if side == Side::Left { 1.0 } else { -1.0 };
                for i in 0..(geometry.length() / 20.0) as u32 {
                    let s = 20.0 * i as f64 + 5.0;
                    // Short of the edge, so neighbors' markers don't meet.
                    let edge = 0.9 * sign * geometry.half_width(geometry.lane_pos(s, 0.0), side);
                    let ends = [0.0, edge]
                        .map(|t| to_scene(geometry.lane_to_world(geometry.lane_pos(s, t))));
                    painter.line_segment(ends, Stroke::new(widths.neighbor, color));
                }
            }
        }
    }

    // Over every lane's outline.
    if layers.on(Layer::Barriers) {
        for (_, lane) in sim.network().lanes() {
            let geometry = lane.geometry();
            for barrier in lane.barriers() {
                let colour = match barrier.kind {
                    BarrierKind::Signal { movement, .. } => match sim.light(movement).light {
                        Light::Green => LIGHT_GREEN,
                        Light::Amber => LIGHT_AMBER,
                        Light::Red => LIGHT_RED,
                    },
                    BarrierKind::GiveWay => GIVE_WAY,
                    BarrierKind::Stop => STOP,
                    BarrierKind::KeepClear { .. } => KEEP_CLEAR,
                };
                // As vehicles stop for it, slanting across its lane, from edge
                // to edge: `s + slope·t` along it, `t` to the left.
                let pos = geometry.lane_pos(barrier.s, 0.0);
                let left = geometry.half_width(pos, Side::Left);
                let right = -geometry.half_width(pos, Side::Right);
                let ends = [left, right].map(|t| {
                    let s = barrier.s + barrier.slope * t;
                    geometry.lane_to_world(geometry.lane_pos(s, t))
                });
                painter.line_segment(ends.map(to_scene), Stroke::new(widths.barrier, colour));
            }
        }
    }

    // Every mark on a vehicle is placed on its body as drawn, between steps, so
    // they stay together.
    let drawn = |id: VehicleId, v: &Vehicle| Drawn(poses.corners(id, v));
    for (id, v) in sim.vehicles() {
        if layers.on(Layer::Vehicles) {
            let color = body_colour(id, selected, related, VEHICLE);
            let body = drawn(id, v);
            painter.add(Shape::convex_polygon(
                body.0.map(to_scene).to_vec(),
                color,
                Stroke::NONE,
            ));
            // Its axles, across the body.
            let axle = body.axle(v.spec().rear_axle);
            painter.line_segment(axle.map(to_scene), Stroke::new(widths.axle, AXLE));
            let axle = body.axle(v.spec().front_axle);
            painter.line_segment(axle.map(to_scene), Stroke::new(widths.axle, AXLE));
        }

        // From the vehicle's stored cubic, drawn on its current lane only, so it
        // stops short if it crosses a lane's end.
        if layers.on(Layer::LaneChanges)
            && shown(id)
            && let Some(change) = v.lane_change()
        {
            let lane = sim.network().lane(v.lane());
            let samples = (0..=40).map(|i| change.s0 + change.length * i as f64 / 40.0);
            let points = samples
                .take_while(|&s| s <= lane.geometry().length())
                .map(|s| {
                    to_scene(
                        lane.geometry()
                            .lane_to_world(lane.geometry().lane_pos(s, change.offset_at(s))),
                    )
                })
                .collect();
            painter.add(Shape::line(
                points,
                Stroke::new(widths.lane_change, LANE_CHANGE),
            ));
        }
    }

    if layers.on(Layer::Occupants) {
        for (lane_id, lane) in sim.network().lanes() {
            for occupant in sim.occupants(lane_id).iter().filter(|o| shown(o.id)) {
                let p = lane.geometry().lane_to_world(lane.geometry().lane_pos(occupant.s(), 0.0));
                let color = if occupant.is_ghost() { GHOST } else { OCCUPANT };
                painter.circle_filled(to_scene(p), widths.occupant, color);
            }
        }
    }

    // From the front bumper to the leader's rear bumper.
    if layers.on(Layer::Leaders) {
        for &(id, source, accel) in debug.accel_terms.iter().filter(|t| shown(t.0)) {
            let AccelSource::Leader { id: leader, .. } = source else {
                continue;
            };
            let (Some(v), Some(l)) = (sim.get(id), sim.get(leader)) else {
                continue;
            };
            let color = if accel == v.accel() {
                LEADER_BINDING
            } else {
                LEADER_OTHER
            };
            painter.line_segment(
                [
                    to_scene(drawn(id, v).front()),
                    to_scene(drawn(leader, l).rear()),
                ],
                Stroke::new(widths.leader, color),
            );
        }
    }

    // Dashed, from the front bumper to the rear bumper of the vehicle before it in
    // a merge's order, which it keeps behind as if on its own lane.
    if layers.on(Layer::Leaders) {
        for &(id, source, accel) in debug.accel_terms.iter().filter(|t| shown(t.0)) {
            let AccelSource::Merge { id: leader, .. } = source else {
                continue;
            };
            let (Some(v), Some(l)) = (sim.get(id), sim.get(leader)) else {
                continue;
            };
            let color = if accel == v.accel() {
                LEADER_BINDING
            } else {
                LEADER_OTHER
            };
            let ends = [
                to_scene(drawn(id, v).front()),
                to_scene(drawn(leader, l).rear()),
            ];
            let Dashes { on, period } = widths.merge_dashes;
            painter.extend(Shape::dashed_line(
                &ends,
                Stroke::new(widths.leader, color),
                on as f32,
                (period - on) as f32,
            ));
        }
    }

    // In world space, as the check is made: the follower's predicted body as its
    // front reaches the other vehicle's rear, that vehicle's nearer rear corner,
    // and the gap between them across the follower's heading.
    if layers.on(Layer::PassChecks) {
        for &(id, check) in debug.pass_checks.iter().filter(|c| shown(c.0)) {
            let Some(v) = sim.get(id) else { continue };
            let (u, n) = (check.tangent, check.tangent.perp());
            let (back, ahead) = (-v.spec().rear_axle, v.spec().length - v.spec().rear_axle);
            let half = 0.5 * v.spec().width;
            let body = [(back, half), (ahead, half), (ahead, -half), (back, -half)]
                .map(|(x, y)| to_scene(check.pos + u * x + n * y))
                .to_vec();
            painter.add(Shape::closed_line(
                body,
                Stroke::new(widths.pass_body, PASS_BODY),
            ));
            painter.circle_filled(to_scene(check.corner), widths.pass_corner, PASS_CORNER);
            // From the corner straight across to the body's near edge, extended
            // ahead: a negative gap is an overlap, drawn the same way in red.
            let along = (check.corner - check.pos).dot(u);
            let edge = match check.side {
                Side::Left => -half,
                Side::Right => half,
            };
            let foot = check.pos + u * along + n * edge;
            let color = if check.passed { PASS_OK } else { PASS_BLOCKED };
            painter.line_segment(
                [to_scene(check.corner), to_scene(foot)],
                Stroke::new(widths.pass_gap, color),
            );
            painter.line_segment(
                [
                    to_scene(drawn(id, v).front()),
                    to_scene(check.pos + u * ahead),
                ],
                Stroke::new(widths.pass_reach, PASS_BODY),
            );
        }
    }
}

/// A debug view layer that can be turned on and off.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Layer {
    Path,
    LaneOutlines,
    Centerlines,
    Ticks,
    Neighbors,
    Occupants,
    Vehicles,
    LaneChanges,
    Leaders,
    PassChecks,
    Barriers,
}

impl Layer {
    const ALL: [Layer; 11] = [
        Layer::Path,
        Layer::LaneOutlines,
        Layer::Centerlines,
        Layer::Ticks,
        Layer::Neighbors,
        Layer::Occupants,
        Layer::Vehicles,
        Layer::LaneChanges,
        Layer::Leaders,
        Layer::PassChecks,
        Layer::Barriers,
    ];

    /// Its name, its colors, and what they mean, for the legend.
    fn legend(self) -> (&'static str, &'static [Color32], &'static str) {
        match self {
            Layer::Path => (
                "Path",
                &[PATH],
                "The selected vehicle's path, the lanes it knows it will take, flowing the way it goes; under everything else",
            ),
            Layer::LaneOutlines => (
                "Lane outlines",
                &[OUTLINE],
                "Each lane's edges, and a tick 0.5 m in from each at its ends",
            ),
            Layer::Centerlines => (
                "Centerlines",
                &[CENTERLINE, VERTEX],
                "Each lane's centerline and its vertices",
            ),
            Layer::Ticks => ("Ticks", &[OUTLINE], "Across each lane every 10 m of s"),
            Layer::Neighbors => (
                "Neighbors",
                &[MAY_CHANGE, MAY_NOT_CHANGE],
                "Links to each side's neighbor: green where changing into it is allowed, red where not",
            ),
            Layer::Occupants => (
                "Occupants",
                &[OCCUPANT, GHOST],
                "Each occupant record, on the centerline at its s; orange for the ghost of a vehicle indicating into that lane",
            ),
            Layer::Vehicles => (
                "Vehicles",
                &[VEHICLE, SELECTED],
                "Solid bodies, each with its rear axle across it; the selected vehicle in yellow, those it gives way to and its acceleration terms name each in its own colour, as the inspector names them, and the rest white",
            ),
            Layer::LaneChanges => (
                "Lane changes",
                &[LANE_CHANGE],
                "The cubic path of each lane change in progress",
            ),
            Layer::Leaders => (
                "Leaders",
                &[LEADER_BINDING, LEADER_OTHER],
                "Front bumper to each leader's rear: bright when that leader sets the acceleration",
            ),
            Layer::PassChecks => (
                "Passing checks",
                &[PASS_CORNER, PASS_BODY, PASS_OK, PASS_BLOCKED],
                "Where a follower checked whether it can pass a vehicle ahead: its predicted body as its front reaches that vehicle's rear, that vehicle's nearer rear corner, and the gap from the corner across to the follower's edge, green if wide enough to pass and red if not. Only pairs where the follower could pass are checked: a vehicle moving out of the lane, or one the follower is moving away from. A fine line runs from the follower to its predicted body",
            ),
            Layer::Barriers => (
                "Barriers",
                &[
                    LIGHT_GREEN,
                    LIGHT_AMBER,
                    LIGHT_RED,
                    GIVE_WAY,
                    STOP,
                    KEEP_CLEAR,
                ],
                "Each barrier across its lane: a signal in its light's colour, a give-way line in white, a stop line in pink, the start of a keep-clear zone in yellow",
            ),
        }
    }
}

/// Which debug view layers are on.
struct Layers([bool; Layer::ALL.len()]);

impl Default for Layers {
    fn default() -> Self {
        let mut layers = [false; Layer::ALL.len()];
        for layer in [
            Layer::Path,
            Layer::LaneOutlines,
            Layer::Occupants,
            Layer::Vehicles,
            Layer::LaneChanges,
            Layer::PassChecks,
            Layer::Leaders,
            Layer::Barriers,
        ] {
            layers[layer as usize] = true;
        }
        Self(layers)
    }
}

impl Layers {
    fn on(&self, layer: Layer) -> bool {
        self.0[layer as usize]
    }

    /// A checkbox per layer, with its colors and what they mean.
    fn legend(&mut self, ui: &mut egui::Ui) {
        for layer in Layer::ALL {
            let (name, colors, meaning) = layer.legend();
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.0[layer as usize], name);
                for &color in colors {
                    let (rect, _) =
                        ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
                    ui.painter().rect_filled(rect, 2.0, color);
                }
            });
            ui.indent(name, |ui| ui.small(meaning));
        }
    }
}

/// Something a model weighed up for a vehicle: the model, and its fields, by
/// name, in order.
type ModelEval = (&'static str, Vec<(&'static str, Field)>);

/// Accumulates the simulation's debug events. Each group is cleared by its reset
/// event, so it always holds exactly what the last update of that group used.
#[derive(Default)]
struct DebugState {
    /// The last longitudinal update's terms: vehicle, what it reacted to, acceleration.
    accel_terms: Vec<(VehicleId, AccelSource, f64)>,
    /// Each vehicle's evaluations from its models' last decisions: the model,
    /// and what it weighed up, as named fields.
    decisions: HashMap<VehicleId, Vec<ModelEval>>,
    /// The last longitudinal update's checks for passing a diverging vehicle.
    pass_checks: Vec<(VehicleId, PassCheck)>,
    /// The last longitudinal update's barrier decisions, by vehicle: the lane,
    /// the barrier's index there, the gap to it, and what it did.
    /// Each barrier decision: the vehicle, the barrier's lane and index, the
    /// gap to it, what it did, and the vehicle it gives way to, if any.
    barriers: Vec<(
        VehicleId,
        LaneId,
        u16,
        f64,
        BarrierDecision,
        Option<VehicleId>,
    )>,
}

impl DebugState {
    /// Brings what it shows up to date with an event from a debug step: each
    /// group's reset clears what that group recorded before.
    fn apply(&mut self, event: DebugEvent) {
        match event {
            DebugEvent::RecomputeAccels => {
                self.accel_terms.clear();
                self.pass_checks.clear();
                self.barriers.clear();
            }
            DebugEvent::AccelTerm { vehicle, source, accel } => {
                self.accel_terms.push((vehicle, source, accel))
            }
            // Not drawn: the debug view draws both axles on each body.
            DebugEvent::RecomputeMotion | DebugEvent::FrontAxle { .. } => {}
            DebugEvent::RecomputeDecision { vehicle } => {
                self.decisions.entry(vehicle).or_default().clear()
            }
            DebugEvent::ModelEval { vehicle, model, fields } => {
                self.decisions.entry(vehicle).or_default().push((model, fields))
            }
            DebugEvent::VehicleRemoved { vehicle } => {
                self.decisions.remove(&vehicle);
            }
            DebugEvent::PassCheck { vehicle, check } => self.pass_checks.push((vehicle, check)),
            DebugEvent::Barrier { vehicle, lane, index, gap, decision, yields_to } => {
                self.barriers.push((vehicle, lane, index, gap, decision, yields_to))
            }
        }
    }
}

impl DebugState {
    /// One vehicle's terms from the last longitudinal update.
    fn terms(&self, id: VehicleId) -> impl Iterator<Item = (AccelSource, f64)> + '_ {
        self.accel_terms
            .iter()
            .filter(move |t| t.0 == id)
            .map(|&(_, source, accel)| (source, accel))
    }
}

/// A vehicle's corners where it is drawn: rear left, rear right, front right,
/// front left.
#[derive(Clone, Copy)]
struct Drawn([DVec2; 4]);

impl Drawn {
    /// Midpoint of the front bumper.
    fn front(self) -> DVec2 {
        0.5 * (self.0[2] + self.0[3])
    }

    /// Midpoint of the rear bumper.
    fn rear(self) -> DVec2 {
        0.5 * (self.0[0] + self.0[1])
    }

    /// An axle's ends, at the sides of the body.
    fn axle(self, offset: f64) -> [DVec2; 2] {
        let length = self.0[0].distance(self.0[3]);
        let ahead = if length > 0.0 { offset / length } else { 0.0 };
        [
            self.0[0].lerp(self.0[3], ahead),
            self.0[1].lerp(self.0[2], ahead),
        ]
    }
}

/// A polygon every point of which can see its centroid, as a fan of triangles
/// from there.
fn fan_mesh(points: &[DVec2], color: Color32) -> Shape {
    let mut mesh = egui::Mesh::default();
    if points.is_empty() {
        return Shape::mesh(mesh);
    }
    let centre = points.iter().sum::<DVec2>() / points.len() as f64;
    mesh.colored_vertex(to_scene(centre), color);
    for &p in points {
        mesh.colored_vertex(to_scene(p), color);
    }
    let n = points.len() as u32;
    for i in 0..n {
        mesh.add_triangle(0, 1 + i, 1 + (i + 1) % n);
    }
    Shape::mesh(mesh)
}

/// Each signal barrier's lane, from the barrier on, in its movement's light's
/// colour while green or amber, and nothing while red, as the old visualiser
/// drew them: the ways through the junction open now. A far-side turn's goes on
/// in white from its give-way line: open, but giving way; and so does one that
/// may turn on red, while red. Each starts rounded and ends in an arrowhead,
/// its tip where the line ends, none overlapping another, as they are
/// translucent.
fn draw_lights(painter: &egui::Painter, sim: &Simulation) {
    let network = sim.network();
    // Along `lane` from `from` to `to`, its vertices between and the points at
    // either end.
    let line = |lane: &traffic_sim::Lane, from: f64, to: f64| -> Vec<DVec2> {
        let geometry = lane.geometry();
        let at = |s: f64| geometry.lane_to_world(geometry.lane_pos(s, 0.0));
        let between = geometry.vertex_s().zip(geometry.centerline());
        let inner = between.filter(|&(s, _)| from < s && s < to).map(|(_, p)| p);
        [at(from)].into_iter().chain(inner).chain([at(to)]).collect()
    };
    let giving_way = STYLE.light_giving_way;
    // Along `lane` from `from` on, onto `run`: in white from a give-way line
    // past it, and only up to a light past it, as a hook turn's where it
    // waits, which shows its own. With the colour it ends in, if it reaches
    // the lane's end.
    let rest = |run: &mut Vec<(Vec<DVec2>, Color32)>,
                lane: &traffic_sim::Lane,
                from: f64,
                colour: Color32| {
        let end = lane.geometry().length();
        let next = lane.barriers().iter().find(|b| {
            b.s > from && matches!(b.kind, BarrierKind::GiveWay | BarrierKind::Signal { .. })
        });
        match next {
            Some(b) if b.kind == BarrierKind::GiveWay => {
                run.push((line(lane, from, b.s), colour));
                run.push((line(lane, b.s, end), giving_way));
                Some(giving_way)
            }
            Some(b) => {
                run.push((line(lane, from, b.s), colour));
                None
            }
            None => {
                run.push((line(lane, from, end), colour));
                Some(colour)
            }
        }
    };
    let mut run = Vec::new();
    for (_, lane) in network.lanes() {
        for barrier in lane.barriers() {
            let BarrierKind::Signal { movement, on_red } = barrier.kind else {
                continue;
            };
            let colour = match sim.light(movement).light {
                Light::Green => STYLE.light_green,
                Light::Amber => STYLE.light_amber,
                Light::Red if on_red.is_some() => giving_way,
                Light::Red => continue,
            };
            run.clear();
            // On through the rest of its connector, the lanes after it in the
            // junction, each the only way on from the last.
            let mut on = lane;
            let mut colour = rest(&mut run, lane, barrier.s, colour);
            while let (Some(last), [next]) = (colour, on.successors()) {
                let next_lane = network.lane(*next);
                let on_through = on.junction().is_none_or(|j| next_lane.junction() == Some(j));
                if next_lane.junction().is_none() || !on_through {
                    break;
                }
                colour = rest(&mut run, next_lane, 0.0, last);
                on = next_lane;
            }
            paint_run(painter, &mut run);
        }
    }
}

/// A light's line, `run`, its pieces end to end, each in its colour: a
/// half-disc behind its start, its pieces, and an arrowhead ending where its
/// last does, that piece cut back to the arrowhead's base.
fn paint_run(painter: &egui::Painter, run: &mut [(Vec<DVec2>, Color32)]) {
    let half = 0.5 * f64::from(STYLE.light_width);
    let [head_width, head_length] = STYLE.light_head;
    let direction = |a: DVec2, b: DVec2| (b - a).normalize_or_zero();
    if let Some((first, colour)) = run.first().filter(|(p, _)| p.len() >= 2) {
        let (start, back) = (first[0], -direction(first[0], first[1]));
        // From its left round behind it to its right.
        let cap = (0..=12).map(|i| {
            let angle = std::f64::consts::PI * (f64::from(i) / 12.0 - 0.5);
            to_scene(start + half * DVec2::from_angle(angle).rotate(back))
        });
        painter.add(Shape::convex_polygon(cap.collect(), *colour, Stroke::NONE));
    }
    if let Some((last, colour)) = run.last_mut().filter(|(p, _)| p.len() >= 2) {
        let tip = last[last.len() - 1];
        let (base, ahead) = cut_back(last, head_length);
        let side = 0.5 * head_width * ahead.perp();
        let head = [base + side, tip, base - side].map(to_scene).to_vec();
        painter.add(Shape::convex_polygon(head, *colour, Stroke::NONE));
    }
    for (points, colour) in run.iter() {
        if points.len() >= 2 {
            let points = points.iter().map(|&p| to_scene(p)).collect();
            painter.add(Shape::line(points, Stroke::new(STYLE.light_width, *colour)));
        }
    }
}

/// `points` cut back `length` from its end, or to its start if it is no
/// longer: where it now ends, and the way it runs there.
fn cut_back(points: &mut Vec<DVec2>, length: f64) -> (DVec2, DVec2) {
    let mut left = length;
    while points.len() >= 2 {
        let (a, b) = (points[points.len() - 2], points[points.len() - 1]);
        let (d, ahead) = (a.distance(b), (b - a).normalize_or_zero());
        if d > left {
            let end = b - left * ahead;
            *points.last_mut().unwrap() = end;
            return (end, ahead);
        }
        left -= d;
        points.pop();
        if points.len() == 1 {
            return (points[0], ahead);
        }
    }
    (points[0], DVec2::ZERO)
}

/// Turn arrows as one mesh, each its glyph for its ways, U-turns turning back
/// to the far side of `drives_on`, drawn on from its tail.
fn arrows_mesh(arrows: &[Arrow], drives_on: Side) -> Shape {
    let (scale, color) = (arrow_scale(), STYLE.arrow);
    let mut mesh = egui::Mesh::default();
    for (arrow, placed) in arrows.iter().zip(arrow_tails(arrows, drives_on)) {
        let Some((tail, glyph)) = placed else {
            continue;
        };
        // The glyph's +y along the heading, and its +x to the right of it,
        // scaled, from its tail.
        let ahead = scale * DVec2::from_angle(arrow.heading);
        let right = DVec2::new(ahead.y, -ahead.x);
        let base = mesh.vertices.len() as u32;
        for &[x, y] in glyph.vertices {
            let p = tail + x as f64 * right + y as f64 * ahead;
            mesh.colored_vertex(to_scene(p), color);
        }
        for &[a, b, c] in glyph.triangles {
            mesh.add_triangle(base + a as u32, base + b as u32, base + c as u32);
        }
    }
    Shape::mesh(mesh)
}

/// How many meters each unit of a glyph is: every glyph at one scale, the
/// tallest of them the style's `arrow_length` long.
fn arrow_scale() -> f64 {
    use glyphs::*;
    let tallest = [&TSLRUR, &TSUR, &TSLUR, &TSRUR, &TS, &TSLR]
        .iter()
        .map(|g| g.length)
        .fold(0.0, f32::max) as f64;
    STYLE.arrow_length / tallest
}

/// Where each of `arrows` has its tail, and its glyph, if it points any
/// way: back from its lane's end, so the tallest glyph painted on its road end
/// ends the style's `arrow_clear` short of it, and the others there have their
/// bases level with its.
fn arrow_tails(arrows: &[Arrow], drives_on: Side) -> Vec<Option<(DVec2, &'static glyphs::Glyph)>> {
    let scale = arrow_scale();
    let glyphs: Vec<_> = arrows.iter().map(|a| glyph(a, drives_on)).collect();
    let mut tallest_at: HashMap<u32, f64> = HashMap::new();
    for (arrow, glyph) in arrows.iter().zip(&glyphs) {
        if let Some(glyph) = glyph {
            let most = tallest_at.entry(arrow.end).or_insert(0.0);
            *most = most.max(glyph.length as f64);
        }
    }
    arrows
        .iter()
        .zip(glyphs)
        .map(|(arrow, glyph)| {
            // One pointing no way isn't painted, and may be alone on its end.
            let glyph = glyph?;
            let back = STYLE.arrow_clear + scale * tallest_at[&arrow.end];
            Some((arrow.pos - back * DVec2::from_angle(arrow.heading), glyph))
        })
        .collect()
}

/// The glyph for `arrow`'s ways, on a road keeping to `drives_on`; none if
/// it points no way.
fn glyph(arrow: &Arrow, drives_on: Side) -> Option<&'static glyphs::Glyph> {
    use glyphs::*;
    let ways = (arrow.left, arrow.straight, arrow.right);
    Some(match (arrow.u_turn, drives_on) {
        (false, _) => match ways {
            (true, false, false) => &TL,
            (false, false, true) => &TR,
            (true, false, true) => &TLR,
            (true, true, false) => &TSL,
            (false, true, true) => &TSR,
            (true, true, true) => &TSLR,
            (false, true, false) => &TS,
            (false, false, false) => return None,
        },
        // Turning back to the right.
        (true, Side::Left) => match ways {
            (false, false, false) => &TUR,
            (true, false, false) => &TLUR,
            (false, true, false) => &TSUR,
            (false, false, true) => &TRUR,
            (true, true, false) => &TSLUR,
            (false, true, true) => &TSRUR,
            (true, false, true) => &TLRUR,
            (true, true, true) => &TSLRUR,
        },
        // Turning back to the left.
        (true, Side::Right) => match ways {
            (false, false, false) => &TUL,
            (true, false, false) => &TLUL,
            (false, true, false) => &TSUL,
            (false, false, true) => &TRUL,
            (true, true, false) => &TSLUL,
            (false, true, true) => &TSRUL,
            (true, false, true) => &TLRUL,
            (true, true, true) => &TSLRUL,
        },
    })
}

/// A road's surface as a mesh of quads between its edges.
fn strip_mesh(strip: &Strip, color: Color32) -> Shape {
    let mut mesh = egui::Mesh::default();
    for (&l, &r) in strip.left.iter().zip(&strip.right) {
        mesh.colored_vertex(to_scene(l), color);
        mesh.colored_vertex(to_scene(r), color);
    }
    for i in 0..strip.left.len().saturating_sub(1) as u32 {
        let (l0, r0, l1, r1) = (2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 3);
        mesh.add_triangle(l0, r0, r1);
        mesh.add_triangle(l0, r1, l1);
    }
    Shape::mesh(mesh)
}

/// `points` offset `by` to their left, each by its miter, so each segment
/// stays parallel to its own.
fn offset(points: &[DVec2], by: f64) -> impl Iterator<Item = DVec2> + '_ {
    let n = points.len();
    let normal = move |i: usize| (points[i + 1] - points[i]).normalize_or_zero().perp();
    (0..n).map(move |i| {
        let miter = match i {
            0 => normal(0),
            i if i == n - 1 => normal(n - 2),
            i => {
                let (l, r) = (normal(i - 1), normal(i));
                (l + r) / (1.0 + l.dot(r)).max(1e-6)
            }
        };
        points[i] + by * miter
    })
}

/// A straight line across a lane, as the network gives a stop line, painted
/// `width` thick on its right, the side traffic comes to it from, its far edge
/// on it, in scene coordinates: its ends along `heading`, the way the lane
/// runs, so a line skewed across its lane is a parallelogram whose ends run
/// along the lane's edges, still `width` thick square across it; and square,
/// with none.
fn band(points: &[DVec2], width: f32, heading: Option<DVec2>) -> [Pos2; 4] {
    let (a, b) = (points[0], points[points.len() - 1]);
    let along = (b - a).normalize_or_zero();
    let width = f64::from(width);
    let back = match heading {
        // Back along the lane as far as takes it `width` from the line.
        Some(heading) => -heading * (width / along.perp_dot(heading).abs().max(1e-6)),
        None => -along.perp() * width,
    };
    [a, b, b + back, a + back].map(to_scene)
}

/// Dashes along a polyline, each as a polyline of its own, following bends:
/// stretched or squeezed a little, by as little as will do, so the line starts
/// and ends with a whole gap, if `gaps`, or a whole dash, or, round a loop, so
/// it has as many gaps as dashes, none doubled where it starts and ends.
fn dashes(points: &[DVec2], Dashes { on, period }: Dashes, gaps: bool) -> Vec<Vec<DVec2>> {
    let length: f64 = points.windows(2).map(|w| w[0].distance(w[1])).sum();
    if length == 0.0 {
        return Vec::new();
    }
    let gap = period - on;
    let closed = points.len() > 2 && points[0].distance(points[points.len() - 1]) < 1e-3;
    // As many dashes as fit at their own length, at least one, with a gap
    // between each two and, if `gaps`, one at either end; and the pattern
    // scaled to fill the line with them.
    let ends = match (closed, gaps) {
        (true, _) => 0.0,
        (false, true) => 1.0,
        (false, false) => -1.0,
    };
    let count = ((length - ends * gap) / period).round().max(1.0);
    let scale = length / (count * on + (count + ends) * gap);
    let (on, period) = (on * scale, period * scale);
    // Where the first dash starts.
    let first = if gaps && !closed { gap * scale } else { 0.0 };
    let mut out: Vec<Vec<DVec2>> = Vec::new();
    let mut s = 0.0;
    for w in points.windows(2) {
        let length = w[0].distance(w[1]);
        if length == 0.0 {
            continue;
        }
        let at = |d: f64| w[0] + (w[1] - w[0]) * ((d - s) / length);
        // Each dash that overlaps this segment, cut to it.
        let mut k = ((s - first) / period).floor().max(0.0);
        while first + k * period < s + length {
            let start = first + k * period;
            let (a, b) = (start.max(s), (start + on).min(s + length));
            // Not one that starts where the line ends, but for rounding.
            if b - a > 1e-9 {
                let continues = out.last().is_some_and(|d| d.last() == Some(&at(a)));
                if !continues {
                    out.push(vec![at(a)]);
                }
                out.last_mut().unwrap().push(at(b));
            }
            k += 1.0;
        }
        s += length;
    }
    out
}

/// World meters (y up) to scene coordinates (y down).
fn to_scene(p: DVec2) -> Pos2 {
    Pos2::new(p.x as f32, -p.y as f32)
}

#[cfg(test)]
mod arrow_test {
    use super::*;

    /// An arrow heading east, its lane's end at `x` on road end `end`.
    fn arrow(x: f64, end: u32, straight: bool, right: bool) -> Arrow {
        let pos = DVec2::new(x, 0.0);
        Arrow {
            pos,
            end,
            heading: 0.0,
            left: false,
            straight,
            right,
            u_turn: false,
        }
    }

    #[test]
    fn a_road_end_s_tallest_arrow_painted_ends_just_short_and_the_rest_level_with_it() {
        // On one road end, a straight arrow and a right turn; on another, a
        // right turn alone.
        let arrows = [
            arrow(100.0, 0, true, false),
            arrow(100.0, 0, false, true),
            arrow(200.0, 1, false, true),
        ];
        let placed = arrow_tails(&arrows, Side::Left);
        let [Some((straight, s)), Some((right, r)), Some((alone, a))] = placed[..] else {
            panic!("three placed")
        };
        let scale = arrow_scale();
        let tip = |tail: DVec2, glyph: &glyphs::Glyph| tail.x + scale * glyph.length as f64;
        assert!((tip(straight, s) - (100.0 - STYLE.arrow_clear)).abs() < 1e-9);
        assert!((right.x - straight.x).abs() < 1e-9, "level bases");
        assert!(tip(right, r) < tip(straight, s) - 1.0);
        assert!((tip(alone, a) - (200.0 - STYLE.arrow_clear)).abs() < 1e-9);
    }

    #[test]
    fn an_arrow_pointing_no_way_isn_t_painted_even_alone_on_its_road_end() {
        let placed = arrow_tails(&[arrow(100.0, 0, false, false)], Side::Left);
        assert!(placed[0].is_none());
    }
}

#[cfg(test)]
mod dash_test {
    use super::*;

    const DASHES: Dashes = Dashes { on: 2.25, period: 6.75 };

    /// Each dash's length, and each gap's, along a straight line from its
    /// start.
    fn spans(drawn: &[Vec<DVec2>], start: DVec2) -> (Vec<f64>, Vec<f64>) {
        let along = |p: DVec2| p.distance(start);
        let on = drawn.iter().map(|d| along(*d.last().unwrap()) - along(d[0])).collect();
        let gaps = (drawn.windows(2))
            .map(|w| along(w[1][0]) - along(*w[0].last().unwrap()))
            .collect();
        (on, gaps)
    }

    #[test]
    fn a_line_starts_and_ends_with_a_dash_its_pattern_stretched_a_little() {
        // 100 m: 15 dashes at their own length would end 2.25 m short, with
        // the gap, so they are stretched by 2.25 / 99.0, about 2%.
        let (a, b) = (DVec2::ZERO, DVec2::new(100.0, 0.0));
        let drawn = dashes(&[a, DVec2::new(40.0, 0.0), b], DASHES, false);
        assert!(drawn[0][0].distance(a) < 1e-9);
        assert!(drawn.last().unwrap().last().unwrap().distance(b) < 1e-9);
        let (on, gaps) = spans(&drawn, a);
        assert_eq!(on.len(), 15);
        let scale = 100.0 / (15.0 * 2.25 + 14.0 * 4.5);
        assert!(on.iter().all(|d| (d - 2.25 * scale).abs() < 1e-9), "{on:?}");
        assert!(
            gaps.iter().all(|g| (g - 4.5 * scale).abs() < 1e-9),
            "{gaps:?}"
        );
        // Shorter than a dash, one dash the whole line.
        let short = dashes(&[a, DVec2::new(1.0, 0.0)], DASHES, false);
        assert_eq!(short, vec![vec![a, DVec2::new(1.0, 0.0)]]);
    }

    #[test]
    fn a_line_with_gaps_at_its_ends_starts_and_ends_with_a_whole_gap() {
        // 100 m: 14 dashes and 15 gaps at their own lengths would fall 1 m
        // short, so they are stretched by 1 / 99.0, about 1%.
        let (a, b) = (DVec2::ZERO, DVec2::new(100.0, 0.0));
        let drawn = dashes(&[a, DVec2::new(40.0, 0.0), b], DASHES, true);
        let scale = 100.0 / (14.0 * 2.25 + 15.0 * 4.5);
        assert!((drawn[0][0].distance(a) - 4.5 * scale).abs() < 1e-9);
        let last = *drawn.last().unwrap().last().unwrap();
        assert!((last.distance(b) - 4.5 * scale).abs() < 1e-9, "{last}");
        let (on, gaps) = spans(&drawn, a);
        assert_eq!(on.len(), 14);
        assert!(on.iter().all(|d| (d - 2.25 * scale).abs() < 1e-9), "{on:?}");
        assert!(
            gaps.iter().all(|g| (g - 4.5 * scale).abs() < 1e-9),
            "{gaps:?}"
        );
        // Shorter than a gap, still one dash, between two gaps.
        let short = dashes(&[a, DVec2::new(1.0, 0.0)], DASHES, true);
        assert_eq!(short.len(), 1);
        assert!(
            (short[0][0].x - 1.0 * 4.5 / 11.25).abs() < 1e-9,
            "{short:?}"
        );
    }

    #[test]
    fn round_a_loop_it_has_as_many_gaps_as_dashes() {
        // A square 25 m a side, closed: 100 m round, so 15 periods squeezed
        // a little, the last gap closing the loop where the first dash starts.
        let corners = [
            (0.0, 0.0),
            (25.0, 0.0),
            (25.0, 25.0),
            (0.0, 25.0),
            (0.0, 0.0),
        ];
        let points: Vec<DVec2> = corners.iter().map(|&(x, y)| DVec2::new(x, y)).collect();
        // Ends with gaps asked for, as lane lines have, but a loop has none.
        let drawn = dashes(&points, DASHES, true);
        let period = 100.0 / 15.0;
        let length = |d: &Vec<DVec2>| d.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>();
        assert_eq!(drawn.len(), 15);
        assert!(drawn.iter().all(|d| (length(d) - period / 3.0).abs() < 1e-9));
        let last = *drawn.last().unwrap().last().unwrap();
        assert!(
            (last.distance(DVec2::ZERO) - 2.0 * period / 3.0).abs() < 1e-9,
            "{last}"
        );
    }
}

#[cfg(test)]
mod band_test {
    use super::*;

    #[test]
    fn a_skewed_line_is_painted_as_a_parallelogram_its_ends_along_its_lane() {
        // A lane heading east, its line skewed 30° from square across it, 3.5 m
        // wide, traffic coming from its right, the west.
        let tan = 30f64.to_radians().tan();
        let (a, b) = (DVec2::new(-1.75 * tan, 1.75), DVec2::new(1.75 * tan, -1.75));
        let heading = Some(DVec2::X);
        let world = |p: Pos2| DVec2::new(f64::from(p.x), -f64::from(p.y));
        let [far_a, far_b, near_b, near_a] = band(&[a, b], 0.6, heading).map(world);
        // The far edge on the line; the ends along the lane, the way it runs.
        assert!(far_a.distance(a) < 1e-5 && far_b.distance(b) < 1e-5);
        for (far, near) in [(far_a, near_a), (far_b, near_b)] {
            let end = far - near;
            assert!(end.perp_dot(DVec2::X).abs() < 1e-5 && end.x > 0.0, "{end}");
        }
        // Still 0.6 m thick, square across the line.
        let across = (b - a).normalize().perp();
        assert!(((far_a - near_a).dot(across).abs() - 0.6).abs() < 1e-5);
        // With no heading, a rectangle.
        let [_, _, near_b, near_a] = band(&[a, b], 0.6, None).map(world);
        assert!(((near_a - a).dot(b - a)).abs() < 1e-5 && ((near_b - b).dot(b - a)).abs() < 1e-5);
    }
}

#[cfg(test)]
mod line_test {
    use super::*;

    #[test]
    fn an_offset_line_keeps_each_segment_parallel_and_as_far_away() {
        // A right angle, offset 0.1 m to its left, inside the bend: each
        // segment 0.1 m from its own, the corner on its miter.
        let points = [DVec2::ZERO, DVec2::new(10.0, 0.0), DVec2::new(10.0, 10.0)];
        let offset: Vec<DVec2> = offset(&points, 0.1).collect();
        let expected = [
            DVec2::new(0.0, 0.1),
            DVec2::new(9.9, 0.1),
            DVec2::new(9.9, 10.0),
        ];
        for (got, want) in offset.iter().zip(expected) {
            assert!(got.distance(want) < 1e-12, "{got} not {want}");
        }
    }

    #[test]
    fn a_light_s_line_is_cut_back_to_its_arrowhead_s_base() {
        // 1 m off a line of two segments: into the last; and past a short last
        // segment, into the one before, heading the way that one does.
        let mut points = vec![DVec2::ZERO, DVec2::new(10.0, 0.0), DVec2::new(10.0, 5.0)];
        let (base, ahead) = cut_back(&mut points, 1.0);
        assert!(base.distance(DVec2::new(10.0, 4.0)) < 1e-12 && ahead == DVec2::Y);
        assert_eq!(points.len(), 3);
        let mut points = vec![DVec2::ZERO, DVec2::new(10.0, 0.0), DVec2::new(10.0, 0.5)];
        let (base, ahead) = cut_back(&mut points, 1.0);
        assert!(base.distance(DVec2::new(9.5, 0.0)) < 1e-12 && ahead == DVec2::X);
        assert_eq!(points, vec![DVec2::ZERO, DVec2::new(9.5, 0.0)]);
    }
}
