//! Scenarios scripted in JS: the `network`, `sim` and `demand` APIs bound for
//! QuickJS.
//!
//! The JS API is the Rust API, names in camelCase, data crossing in its serde
//! form through JSON: a script's objects are what the Rust types serialize to,
//! and classes such as `Path` serialize themselves (`toJSON`), so they can sit
//! inside the data passed back. A script builds a network, compiles it, makes
//! a simulation of it, inserts vehicles where the compiled network places them
//! or gives it demand, and hands it to `run` with what is stepped beside it.
//! It may also make controls the UI shows beside the scenario, sliders,
//! checkboxes and choices: one that restarts the scenario, its value read
//! when the script runs, and run again with the new one when it changes; or
//! one that calls the script back as the scenario runs, the script kept
//! running beside it for that, with the simulation lent to it for the call.
//!
//! A script is a module, and may import others by paths relative to it, such
//! as `import { car } from "./shared.ts"`, each in JavaScript or TypeScript,
//! with the same API in reach.
//!
//! ```js
//! const net = new Network(Side.Left);
//! const road = net.addRoad({
//!   path: new Path([0, 0]).lineTo([200, 0]),
//!   speedLimit: kmh(60),
//!   forward: [{ profile: { offset: -1.75, left: 1.75, right: 1.75 } }],
//! });
//! const compiled = compile(net);
//! const sim = compiled.simulate();
//! const demand = new Demand(1);
//! const flow = demand.flow({ lane: compiled.lanes(road, 0)[0], perHour: 900 });
//! slider({
//!   name: "veh/h", min: 0, max: 2400, step: 50, value: 900,
//!   onChange: (perHour) => demand.setRate(flow, perHour),
//! });
//! run(sim, [demand]);
//! ```

use std::cell::RefCell;
use std::collections::HashMap;
use std::path::{Component, Path as FilePath, PathBuf};
use std::rc::Rc;

use glam::DVec2;
use rquickjs::class::Trace;
use rquickjs::loader::{ImportAttributes, Loader, Resolver};
use rquickjs::module::Declared;
use rquickjs::prelude::Func;
use rquickjs::{
    CatchResultExt, Class, Context, Ctx, Exception, Function, JsLifetime, Module, Object,
    Persistent, Runtime, Value,
};
use serde::Serialize;
use serde::de::DeserializeOwned;
use traffic_demand::{Demand, FlowId};
use traffic_network::{
    Auto, Compiled, IntersectionId, Network, Path, RenderGeometry, RoadId, Timing, kmh, mph, render,
};
use traffic_sim::{
    Driver, LaneId, MovementId as SimMovementId, Placement, Route, Side, SimNetwork, Simulation,
    VehicleId, VehicleSpec,
};

/// How far drawn curves stray from the network's at most, in meters: finer
/// than the simulation's lanes, which only vehicles follow.
const RENDER_TOLERANCE: f64 = 0.005;

/// A scenario as its script left it: its simulation, what to draw for it, the
/// demand stepped beside it, each after every step of the simulation, and the
/// script, kept for its controls.
pub(crate) struct Scenario {
    pub sim: Simulation,
    pub render: RenderGeometry,
    pub demand: Vec<Rc<RefCell<Demand>>>,
    pub script: Script,
    /// What is wrong with it that it runs despite.
    pub warnings: Vec<String>,
}

/// A control a script made, and what it does when it changes.
pub(crate) struct Control {
    pub name: String,
    pub kind: Kind,
    /// Its value as the UI keeps it, a number whatever the kind: a checkbox's
    /// 1 when checked and 0 when not, a choice's the index of the option
    /// chosen.
    pub value: f64,
    /// Whether changing it runs the script again, with its new value.
    pub restart: bool,
    /// Otherwise, what it calls with its new value.
    on_change: Option<Persistent<Function<'static>>>,
}

/// What kind of control it is, with what that takes.
pub(crate) enum Kind {
    /// A slider from `min` up to `max`, its values multiples of `step`, if
    /// any.
    Slider { min: f64, max: f64, step: Option<f64> },
    /// A checkbox, checked or not.
    Checkbox,
    /// A choice of one of `options`, by name.
    Choice { options: Vec<String> },
}

/// A script kept running beside its scenario, to call back as its controls
/// change.
pub(crate) struct Script {
    // Fields drop in order: the controls' callbacks and the step functions
    // before the runtime they are kept in.
    controls: Vec<Control>,
    /// The functions given to `run`, called after each step, in order, with
    /// its simulation, `sim`.
    steps: Vec<Persistent<Function<'static>>>,
    sim: Persistent<Value<'static>>,
    /// Where its scenario's simulation is while it is called back, lent to it.
    lent: Rc<RefCell<Option<Simulation>>>,
    stripped: Stripped,
    context: Context,
    _runtime: Runtime,
}

impl Script {
    /// Its controls, in the order it made them.
    pub(crate) fn controls(&self) -> &[Control] {
        &self.controls
    }

    /// Sets control `i` to `value`, as the UI keeps it (see
    /// [`Control::value`]), calling the script back with it if it calls back,
    /// as the script sees it, `sim` lent to it for the call; or why the call
    /// failed. One that restarts the scenario is the caller's to run again.
    pub(crate) fn set(&mut self, i: usize, value: f64, sim: &mut Simulation) -> Result<(), String> {
        let control = &mut self.controls[i];
        control.value = value;
        let Some(callback) = control.on_change.clone() else {
            return Ok(());
        };
        let chosen = match &control.kind {
            Kind::Choice { options } => Some(options[value as usize].clone()),
            _ => None,
        };
        let checkbox = matches!(control.kind, Kind::Checkbox);
        self.lend(sim, |ctx| {
            let callback = callback.restore(ctx)?;
            match (chosen, checkbox) {
                (Some(option), _) => callback.call::<_, ()>((option,)),
                (None, true) => callback.call::<_, ()>((value != 0.0,)),
                (None, false) => callback.call::<_, ()>((value,)),
            }
        })
    }

    /// Whether it gave `run` functions to call after each step, whose own
    /// state a restart would need the script run again for.
    pub(crate) fn has_steps(&self) -> bool {
        !self.steps.is_empty()
    }

    /// Calls each of the functions it gave `run`, in order, with its
    /// simulation, `sim` lent to it for the calls; or why one failed.
    pub(crate) fn step(&mut self, sim: &mut Simulation) -> Result<(), String> {
        if self.steps.is_empty() {
            return Ok(());
        }
        let (steps, object) = (self.steps.clone(), self.sim.clone());
        self.lend(sim, |ctx| {
            let object = object.restore(ctx)?;
            for step in steps {
                step.restore(ctx)?.call::<_, ()>((object.clone(),))?;
            }
            Ok(())
        })
    }

    /// `f` of the script's context, `sim` lent to it for the while; or the
    /// error it threw, naming where in the script.
    fn lend<R>(
        &mut self,
        sim: &mut Simulation,
        f: impl FnOnce(&Ctx) -> rquickjs::Result<R>,
    ) -> Result<R, String> {
        let placeholder = Simulation::new(SimNetwork::new());
        *self.lent.borrow_mut() = Some(std::mem::replace(sim, placeholder));
        let result = self.context.with(|ctx| f(&ctx).catch(&ctx).map_err(|e| e.to_string()));
        *sim = self.lent.borrow_mut().take().expect("lent back");
        result.map_err(|error| self.stripped.map_error(&error))
    }
}

/// The scripts in TypeScript a scenario ran, its own and those it imported,
/// each by name with its types stripped, to map the positions its errors
/// name back to them.
#[derive(Clone, Default)]
struct Stripped(Rc<RefCell<Vec<(String, crate::typescript::Stripped)>>>);

impl Stripped {
    /// `code`, the script named `file`, with its types stripped if it is in
    /// TypeScript, `file` ending in `.ts`, and kept; or its syntax errors.
    fn strip(&self, code: String, file: &str) -> Result<String, String> {
        if !file.ends_with(".ts") {
            return Ok(code);
        }
        let stripped = crate::typescript::strip(&code, file)?;
        let code = stripped.code.clone();
        self.0.borrow_mut().push((file.to_string(), stripped));
        Ok(code)
    }

    /// `error`, from running the scripts, with each place it names in one
    /// moved to where that is in the script as written.
    fn map_error(&self, error: &str) -> String {
        let scripts = self.0.borrow();
        scripts.iter().fold(error.to_string(), |error, (file, stripped)| {
            stripped.map_error(file, &error)
        })
    }
}

/// Finds an import by its path relative to the script importing it, `./` or
/// `../` first, as a browser's are: nothing else is in reach.
struct Relative;

impl Resolver for Relative {
    fn resolve<'js>(
        &mut self,
        _ctx: &Ctx<'js>,
        base: &str,
        name: &str,
        _attributes: Option<ImportAttributes<'js>>,
    ) -> rquickjs::Result<String> {
        if !name.starts_with("./") && !name.starts_with("../") {
            let message = "imports are by paths relative to the script, such as \"./shared.ts\"";
            return Err(rquickjs::Error::new_resolving_message(base, name, message));
        }
        let joined = FilePath::new(base).parent().unwrap_or(FilePath::new("")).join(name);
        // `.` and `..` taken out, so each script has one name however it is
        // reached.
        let mut path = PathBuf::new();
        for part in joined.components() {
            match part {
                Component::CurDir => {}
                Component::ParentDir
                    if matches!(path.components().next_back(), Some(Component::Normal(_))) =>
                {
                    path.pop();
                }
                part => path.push(part),
            }
        }
        Ok(path.to_string_lossy().into_owned())
    }
}

/// Reads an import from its file, its types stripped if it is in TypeScript.
struct Files(Stripped);

impl Loader for Files {
    fn load<'js>(
        &mut self,
        ctx: &Ctx<'js>,
        name: &str,
        _attributes: Option<ImportAttributes<'js>>,
    ) -> rquickjs::Result<Module<'js, Declared>> {
        let fail = |message: String| rquickjs::Error::new_loading_message(name, message);
        let source = std::fs::read_to_string(name).map_err(|e| fail(e.to_string()))?;
        let code = self.0.strip(source, name).map_err(fail)?;
        Module::declare(ctx.clone(), name, code)
    }
}

/// What a script's `run` call was given, the controls and demand it made,
/// and the values to give the controls it makes from an earlier run.
#[derive(Default)]
struct Host {
    run: Option<Run>,
    controls: Vec<Control>,
    values: HashMap<String, f64>,
    /// Every `Demand` it made, to check it gave each to `run`.
    demands: Vec<Rc<RefCell<Demand>>>,
    /// What the networks it compiled warn of.
    warnings: Vec<String>,
    /// Whether it has finished setting up: controls are made only before.
    set_up: bool,
}

/// The host, in reach of classes' constructors through the context.
#[derive(JsLifetime)]
struct HostData(Rc<RefCell<Host>>);

/// A simulation, what to draw for it, and its demand, still held by the script.
struct Run {
    sim: Rc<RefCell<Option<Simulation>>>,
    render: Rc<RenderGeometry>,
    demand: Vec<Rc<RefCell<Demand>>>,
    /// The functions to call after each step, and the simulation's object to
    /// call them with.
    steps: Vec<Persistent<Function<'static>>>,
    object: Persistent<Value<'static>>,
}

/// Runs a scenario's script, a module, `file` naming it in errors and its
/// imports found relative to it, its controls taking `values` by name where
/// it has them, and returns what it gave `run`, or why it gave nothing. A
/// script in TypeScript, `file` ending in `.ts`, has its types stripped first,
/// as do those it imports, and its errors name places in them as written.
pub(crate) fn run(
    source: &str,
    file: &str,
    values: &HashMap<String, f64>,
) -> Result<Scenario, String> {
    let stripped = Stripped::default();
    let code = stripped.strip(source.to_string(), file)?;
    let host = Rc::new(RefCell::new(Host {
        values: values.clone(),
        ..Host::default()
    }));
    let runtime = Runtime::new().map_err(|e| e.to_string())?;
    runtime.set_loader(Relative, Files(stripped.clone()));
    let context = Context::full(&runtime).map_err(|e| e.to_string())?;
    let ran = context.with(|ctx| -> Result<(), String> {
        define(&ctx, &host).catch(&ctx).map_err(|e| e.to_string())?;
        if ctx.store_userdata(HostData(host.clone())).is_err() {
            return Err("the script's host couldn't be stored".into());
        }
        Module::evaluate(ctx.clone(), file, code)
            .and_then(|done| done.finish::<()>())
            .catch(&ctx)
            .map_err(|e| e.to_string())
    });
    // Its controls' callbacks go before the runtime does, whatever happened.
    let controls = std::mem::take(&mut host.borrow_mut().controls);
    host.borrow_mut().set_up = true;
    let run = host.borrow_mut().run.take();
    let demands = std::mem::take(&mut host.borrow_mut().demands);
    let mut warnings = std::mem::take(&mut host.borrow_mut().warnings);
    ran.map_err(|error| stripped.map_error(&error))?;
    let Run { sim: lent, render, demand, steps, object } =
        run.ok_or("the script didn't call run")?;
    // A script that would run with no traffic says why.
    if demands.iter().any(|made| !demand.iter().any(|given| Rc::ptr_eq(made, given))) {
        warnings.push(
            "the script made a Demand it didn't give to run, which so brings no traffic: \
                    run(sim, [demand])"
                .into(),
        );
    }
    let sim = lent.borrow_mut().take().expect("its simulation is in reach");
    let flows = demand.iter().map(|d| d.borrow().flows().count()).sum::<usize>();
    if sim.vehicles().count() == 0 && flows == 0 && steps.is_empty() {
        warnings.push(
            "the scenario has no traffic: the script inserts no vehicles, and no demand \
                    given to run has a flow"
                .into(),
        );
    }
    let render = Rc::unwrap_or_clone(render);
    let script = Script {
        controls,
        steps,
        sim: object,
        lent,
        stripped,
        context,
        _runtime: runtime,
    };
    Ok(Scenario { sim, render, demand, script, warnings })
}

/// Defines the API's globals.
fn define<'js>(ctx: &Ctx<'js>, host: &Rc<RefCell<Host>>) -> rquickjs::Result<()> {
    let globals = ctx.globals();
    Class::<JsNetwork>::define(&globals)?;
    Class::<JsIntersection>::define(&globals)?;
    Class::<JsPath>::define(&globals)?;
    Class::<JsRoadId>::define(&globals)?;
    Class::<JsCompiled>::define(&globals)?;
    Class::<JsSimulation>::define(&globals)?;
    Class::<JsDemand>::define(&globals)?;
    globals.set("kmh", Func::from(kmh))?;
    globals.set("mph", Func::from(mph))?;
    let compile_host = host.clone();
    let compile = move |ctx: Ctx<'js>, net: Class<'js, JsNetwork>| {
        let inner = net.borrow().inner.clone();
        let net = &inner.borrow();
        let fail =
            |e: traffic_network::CompileError| Exception::throw_message(&ctx, &e.to_string());
        let compiled = traffic_network::compile(net).map_err(fail)?;
        let render = render(net, RENDER_TOLERANCE).map_err(fail)?;
        let warnings = compiled.warnings().iter().map(|w| w.to_string());
        compile_host.borrow_mut().warnings.extend(warnings);
        let inner = Rc::new((compiled, Rc::new(render)));
        Class::instance(ctx.clone(), JsCompiled { inner })
    };
    globals.set("compile", Func::from(compile))?;
    let run_host = host.clone();
    let run = move |ctx: Ctx<'js>,
                    sim: Class<'js, JsSimulation>,
                    plugins: rquickjs::prelude::Opt<Vec<Value<'js>>>| {
        // Each plugin demand, or a function to call after each step.
        let (mut demand, mut steps) = (Vec::new(), Vec::new());
        for plugin in plugins.0.unwrap_or_default() {
            if let Ok(made) = Class::<JsDemand>::from_value(&plugin) {
                demand.push(made.borrow().inner.clone());
            } else if let Some(function) = plugin.as_function() {
                steps.push(Persistent::save(&ctx, function.clone()));
            } else {
                return Err(Exception::throw_type(
                    &ctx,
                    "a plugin is a Demand or a function",
                ));
            }
        }
        let object = Persistent::save(&ctx, sim.clone().into_value());
        let sim = sim.borrow();
        sim.check(&ctx, &demand)?;
        let (lent, render) = (sim.sim.clone(), sim.render.clone());
        let run = Run { sim: lent, render, demand, steps, object };
        run_host.borrow_mut().run = Some(run);
        Ok::<_, rquickjs::Error>(())
    };
    globals.set("run", Func::from(run))?;
    // Each control's options are its common ones, `name`, `value` and
    // `restart` or `onChange`, and those of its kind.
    let slider_host = host.clone();
    let slider = move |ctx: Ctx<'js>, options: Object<'js>| -> rquickjs::Result<f64> {
        let on_change: Option<Function<'js>> = options.get("onChange")?;
        let o: SliderOptions = from_js(&ctx, options.into_value())?;
        // Written so that a NaN fails.
        let ordered = o.min < o.max && o.step.is_none_or(|step| step > 0.0);
        if !ordered {
            let message = "a slider runs from its min up to its max, by a step above 0";
            return Err(Exception::throw_type(&ctx, message));
        }
        let (min, max) = (o.min, o.max);
        let kind = Kind::Slider { min, max, step: o.step };
        let common = Common { name: o.name, restart: o.restart, on_change };
        add_control(&ctx, &slider_host, common, kind, o.value, |v| {
            v.clamp(min, max)
        })
    };
    globals.set("slider", Func::from(slider))?;
    let checkbox_host = host.clone();
    let checkbox = move |ctx: Ctx<'js>, options: Object<'js>| -> rquickjs::Result<bool> {
        let on_change: Option<Function<'js>> = options.get("onChange")?;
        let o: CheckboxOptions = from_js(&ctx, options.into_value())?;
        let common = Common { name: o.name, restart: o.restart, on_change };
        let value = f64::from(u8::from(o.value));
        let checked = |v: f64| f64::from(u8::from(v != 0.0));
        add_control(&ctx, &checkbox_host, common, Kind::Checkbox, value, checked).map(|v| v != 0.0)
    };
    globals.set("checkbox", Func::from(checkbox))?;
    let choice_host = host.clone();
    let choice = move |ctx: Ctx<'js>, options: Object<'js>| -> rquickjs::Result<String> {
        let on_change: Option<Function<'js>> = options.get("onChange")?;
        let o: ChoiceOptions = from_js(&ctx, options.into_value())?;
        let fail = |message: &str| Err(Exception::throw_type(&ctx, message));
        let unique =
            (o.options.iter().enumerate()).all(|(i, a)| o.options[..i].iter().all(|b| a != b));
        if o.options.is_empty() || !unique {
            return fail("a choice is of one or more options, each named differently");
        }
        let Some(index) = o.options.iter().position(|option| *option == o.value) else {
            return fail(&format!("{:?} isn't one of the choice's options", o.value));
        };
        let count = o.options.len();
        // One kept from the last run that is no longer an option is the one
        // given.
        let within = move |v: f64| match v >= 0.0 && (v as usize) < count {
            true => v.trunc(),
            false => index as f64,
        };
        let common = Common { name: o.name, restart: o.restart, on_change };
        let kind = Kind::Choice { options: o.options.clone() };
        let chosen = add_control(&ctx, &choice_host, common, kind, index as f64, within)?;
        Ok(o.options[chosen as usize].clone())
    };
    globals.set("choice", Func::from(choice))?;
    // Constants, as their serde forms, frozen.
    let constants = [
        (
            "Side",
            to_json(&[("Left", Side::Left), ("Right", Side::Right)]),
        ),
        (
            "VehicleSpec",
            to_json(&[
                ("PASSENGER_CAR", VehicleSpec::PASSENGER_CAR),
                ("TRAM", VehicleSpec::TRAM),
            ]),
        ),
        ("Driver", to_json(&[("DEFAULT", Driver::DEFAULT)])),
    ];
    for (name, json) in constants {
        let value = ctx.json_parse(json)?;
        globals.set(name, value)?;
        ctx.eval::<(), _>(format!("Object.freeze({name});"))?;
    }
    Ok(())
}

/// The `all` of options `{ all }` for inferring arrows: false if left out, or
/// the options are.
fn all<'js>(ctx: &Ctx<'js>, options: rquickjs::prelude::Opt<Value<'js>>) -> rquickjs::Result<bool> {
    #[derive(serde::Deserialize)]
    #[serde(deny_unknown_fields)]
    struct Options {
        #[serde(default)]
        all: bool,
    }
    match options.0 {
        Some(options) if !options.is_undefined() => Ok(from_js::<Options>(ctx, options)?.all),
        _ => Ok(false),
    }
}

/// What every control has: its name, and whether it restarts the scenario
/// or calls the script back.
struct Common<'js> {
    name: String,
    restart: bool,
    on_change: Option<Function<'js>>,
}

/// Adds a control the script makes, `kind` and with its value as the UI keeps
/// it: as it was left last run, if it was, made valid by `valid`, or else
/// `value`. Returns that value.
fn add_control<'js>(
    ctx: &Ctx<'js>,
    host: &Rc<RefCell<Host>>,
    Common { name, restart, on_change }: Common<'js>,
    kind: Kind,
    value: f64,
    valid: impl Fn(f64) -> f64,
) -> rquickjs::Result<f64> {
    let mut host = host.borrow_mut();
    let fail = |message: &str| Err(Exception::throw_type(ctx, message));
    if host.set_up {
        return fail("controls are made as the script sets up, not from a callback");
    }
    if host.controls.iter().any(|c| c.name == name) {
        return fail(&format!("there's already a control named {name:?}"));
    }
    if restart == on_change.is_some() {
        return fail("a control either restarts the scenario or has onChange");
    }
    let value = valid(host.values.get(&name).copied().unwrap_or(value));
    let on_change = on_change.map(|f| Persistent::save(ctx, f));
    host.controls.push(Control { name, kind, value, restart, on_change });
    Ok(value)
}

/// A slider's options, but for its callback.
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct SliderOptions {
    name: String,
    min: f64,
    max: f64,
    #[serde(default)]
    step: Option<f64>,
    value: f64,
    #[serde(default)]
    restart: bool,
}

/// A checkbox's options, but for its callback.
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CheckboxOptions {
    name: String,
    value: bool,
    #[serde(default)]
    restart: bool,
}

/// A choice's options, but for its callback.
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ChoiceOptions {
    name: String,
    options: Vec<String>,
    value: String,
    #[serde(default)]
    restart: bool,
}

/// Pairs of names and values as a JSON object.
fn to_json<T: Serialize>(pairs: &[(&str, T)]) -> String {
    let map: serde_json::Map<String, serde_json::Value> = pairs
        .iter()
        .map(|(k, v)| {
            (
                k.to_string(),
                serde_json::to_value(v).expect("it serializes"),
            )
        })
        .collect();
    serde_json::Value::Object(map).to_string()
}

/// A JS value as a Rust one, through its serde form, or a thrown error saying
/// why it isn't one.
fn from_js<'js, T: DeserializeOwned>(ctx: &Ctx<'js>, value: Value<'js>) -> rquickjs::Result<T> {
    let json = ctx.json_stringify(value)?.map(|s| s.to_string()).transpose()?;
    let json = json.unwrap_or_else(|| "null".into());
    serde_json::from_str(&json).map_err(|e| Exception::throw_type(ctx, &e.to_string()))
}

/// A Rust value as a JS one, through its serde form.
fn into_js<'js, T: Serialize>(ctx: &Ctx<'js>, value: &T) -> rquickjs::Result<Value<'js>> {
    ctx.json_parse(serde_json::to_string(value).expect("it serializes"))
}

/// A point, `[x, y]`.
fn point<'js>(ctx: &Ctx<'js>, value: Value<'js>) -> rquickjs::Result<DVec2> {
    from_js(ctx, value)
}

#[derive(Trace, JsLifetime)]
#[rquickjs::class(rename = "Network")]
pub struct JsNetwork {
    /// Shared with its intersections, which add lanes through to it.
    #[qjs(skip_trace)]
    inner: Rc<RefCell<Network>>,
}

#[rquickjs::methods(rename_all = "camelCase")]
impl JsNetwork {
    #[qjs(constructor)]
    fn new<'js>(ctx: Ctx<'js>, drives_on: Value<'js>) -> rquickjs::Result<Self> {
        let net = Network::new(from_js(&ctx, drives_on)?);
        Ok(Self { inner: Rc::new(RefCell::new(net)) })
    }

    fn add_road<'js>(&mut self, ctx: Ctx<'js>, road: Value<'js>) -> rquickjs::Result<JsRoadId> {
        Ok(JsRoadId {
            inner: self.inner.borrow_mut().add_road(from_js(&ctx, road)?),
        })
    }

    /// `keepClear` takes its zone as an object, `{ from, to, direction }`.
    fn keep_clear<'js>(
        &mut self,
        ctx: Ctx<'js>,
        road: Value<'js>,
        zone: Value<'js>,
    ) -> rquickjs::Result<()> {
        #[derive(serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Zone {
            from: f64,
            to: f64,
            direction: traffic_network::Direction,
        }
        let road = from_js(&ctx, road)?;
        let Zone { from, to, direction } = from_js(&ctx, zone)?;
        self.inner.borrow_mut().keep_clear(road, from, to, direction);
        Ok(())
    }

    fn add_intersection<'js>(
        &mut self,
        ctx: Ctx<'js>,
        roads: Value<'js>,
    ) -> rquickjs::Result<JsIntersection> {
        let id = self.inner.borrow_mut().add_intersection(from_js(&ctx, roads)?);
        Ok(JsIntersection { net: self.inner.clone(), id })
    }

    fn keep_side_above(&mut self, speed: f64) {
        self.inner.borrow_mut().keep_side_above(speed);
    }

    fn centre_lines<'js>(&mut self, ctx: Ctx<'js>, lines: Value<'js>) -> rquickjs::Result<()> {
        let lines = from_js(&ctx, lines)?;
        self.inner.borrow_mut().centre_lines(lines);
        Ok(())
    }

    fn overlap<'js>(
        &mut self,
        ctx: Ctx<'js>,
        a: Value<'js>,
        b: Value<'js>,
    ) -> rquickjs::Result<()> {
        self.inner.borrow_mut().overlap(from_js(&ctx, a)?, from_js(&ctx, b)?);
        Ok(())
    }

    fn join<'js>(
        &mut self,
        ctx: Ctx<'js>,
        from: Value<'js>,
        to: Value<'js>,
    ) -> rquickjs::Result<()> {
        self.inner.borrow_mut().join(from_js(&ctx, from)?, from_js(&ctx, to)?);
        Ok(())
    }

    #[qjs(rename = "toJSON")]
    fn to_json<'js>(&self, ctx: Ctx<'js>) -> rquickjs::Result<Value<'js>> {
        into_js(&ctx, &*self.inner.borrow())
    }
}

/// An intersection of a network, made by `addIntersection`, to add lanes
/// through to.
#[derive(Trace, JsLifetime)]
#[rquickjs::class(rename = "Intersection")]
pub struct JsIntersection {
    #[qjs(skip_trace)]
    net: Rc<RefCell<Network>>,
    #[qjs(skip_trace)]
    id: IntersectionId,
}

#[rquickjs::methods(rename_all = "camelCase")]
impl JsIntersection {
    /// Compiling checks the lanes and exits it names, as in Rust.
    fn add_lanes<'js>(
        &self,
        ctx: Ctx<'js>,
        from: Value<'js>,
        to: Value<'js>,
    ) -> rquickjs::Result<Value<'js>> {
        let (from, to) = (from_js(&ctx, from)?, from_js(&ctx, to)?);
        let ids = self.net.borrow_mut().intersection_mut(self.id).add_lanes(from, to);
        into_js(&ctx, &ids)
    }

    /// `shape` takes its leads as an object, `{ leadIn, leadOut, reach,
    /// runOut }`, each as by default if left out.
    fn shape<'js>(
        &self,
        ctx: Ctx<'js>,
        connections: Value<'js>,
        leads: Value<'js>,
    ) -> rquickjs::Result<()> {
        let (connections, leads) = (from_js(&ctx, connections)?, from_js(&ctx, leads)?);
        self.net.borrow_mut().intersection_mut(self.id).shape(connections, leads);
        Ok(())
    }

    fn set_back<'js>(&self, ctx: Ctx<'js>, road: Value<'js>, meters: f64) -> rquickjs::Result<()> {
        let road = from_js(&ctx, road)?;
        self.net.borrow_mut().intersection_mut(self.id).set_back(road, meters);
        Ok(())
    }

    fn solid_lines<'js>(
        &self,
        ctx: Ctx<'js>,
        road: Value<'js>,
        meters: f64,
    ) -> rquickjs::Result<()> {
        let road = from_js(&ctx, road)?;
        self.net.borrow_mut().intersection_mut(self.id).solid_lines(road, meters);
        Ok(())
    }

    fn priority<'js>(
        &self,
        ctx: Ctx<'js>,
        connections: Value<'js>,
        level: i32,
    ) -> rquickjs::Result<()> {
        let connections = from_js(&ctx, connections)?;
        self.net.borrow_mut().intersection_mut(self.id).priority(connections, level);
        Ok(())
    }

    fn sign<'js>(
        &self,
        ctx: Ctx<'js>,
        connections: Value<'js>,
        sign: Value<'js>,
    ) -> rquickjs::Result<()> {
        let (connections, sign) = (from_js(&ctx, connections)?, from_js(&ctx, sign)?);
        self.net.borrow_mut().intersection_mut(self.id).sign(connections, sign);
        Ok(())
    }

    fn unprotected<'js>(
        &self,
        ctx: Ctx<'js>,
        turns: Value<'js>,
        oncoming: Value<'js>,
    ) -> rquickjs::Result<()> {
        let (turns, oncoming) = (from_js(&ctx, turns)?, from_js(&ctx, oncoming)?);
        self.net.borrow_mut().intersection_mut(self.id).unprotected(turns, oncoming);
        Ok(())
    }

    /// `hook` takes how its turns are made as an object, `{ waitFor, bay: {
    /// over, from, to } }`.
    fn hook<'js>(
        &self,
        ctx: Ctx<'js>,
        turns: Value<'js>,
        hook: Value<'js>,
    ) -> rquickjs::Result<()> {
        let (turns, hook) = (from_js(&ctx, turns)?, from_js(&ctx, hook)?);
        self.net.borrow_mut().intersection_mut(self.id).hook(turns, hook);
        Ok(())
    }

    /// `movement` takes its times as an object, `{ amber, clearance }`, each
    /// a number of seconds or `"auto"`, or as `"auto"`, for both.
    fn movement<'js>(
        &self,
        ctx: Ctx<'js>,
        connections: Value<'js>,
        times: Value<'js>,
    ) -> rquickjs::Result<u32> {
        #[derive(serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Times {
            amber: Timing,
            clearance: Timing,
        }
        let connections = from_js(&ctx, connections)?;
        // Told apart by hand, rather than as an untagged enum, so a mistake in
        // either form says what is wrong with it.
        let Times { amber, clearance } = match times.is_string() {
            true => {
                let Auto::Auto = from_js(&ctx, times)?;
                Times { amber: Timing::AUTO, clearance: Timing::AUTO }
            }
            false => from_js(&ctx, times)?,
        };
        let mut net = self.net.borrow_mut();
        Ok(net.intersection_mut(self.id).movement(connections, amber, clearance).0)
    }

    fn signals<'js>(&self, ctx: Ctx<'js>, phases: Value<'js>) -> rquickjs::Result<()> {
        let phases = from_js(&ctx, phases)?;
        self.net.borrow_mut().intersection_mut(self.id).signals(phases);
        Ok(())
    }

    fn turn_on_red<'js>(&self, ctx: Ctx<'js>, connections: Value<'js>) -> rquickjs::Result<()> {
        let connections = from_js(&ctx, connections)?;
        self.net.borrow_mut().intersection_mut(self.id).turn_on_red(connections);
        Ok(())
    }

    fn arrows<'js>(
        &self,
        ctx: Ctx<'js>,
        road: Value<'js>,
        lanes: Value<'js>,
    ) -> rquickjs::Result<()> {
        let (road, lanes) = (from_js(&ctx, road)?, from_js(&ctx, lanes)?);
        self.net.borrow_mut().intersection_mut(self.id).arrows(road, lanes);
        Ok(())
    }

    /// `inferArrows` and `inferAllArrows` take `{ all }`, false if left out,
    /// as is the object.
    fn infer_arrows<'js>(
        &self,
        ctx: Ctx<'js>,
        road: Value<'js>,
        options: rquickjs::prelude::Opt<Value<'js>>,
    ) -> rquickjs::Result<()> {
        let (road, all) = (from_js(&ctx, road)?, all(&ctx, options)?);
        self.net.borrow_mut().intersection_mut(self.id).infer_arrows(road, all);
        Ok(())
    }

    fn infer_all_arrows<'js>(
        &self,
        ctx: Ctx<'js>,
        options: rquickjs::prelude::Opt<Value<'js>>,
    ) -> rquickjs::Result<()> {
        let all = all(&ctx, options)?;
        self.net.borrow_mut().intersection_mut(self.id).infer_all_arrows(all);
        Ok(())
    }
}

#[derive(Trace, JsLifetime, Clone)]
#[rquickjs::class(rename = "Path")]
pub struct JsPath {
    #[qjs(skip_trace)]
    inner: Path,
}

#[rquickjs::methods(rename_all = "camelCase")]
impl JsPath {
    #[qjs(constructor)]
    fn new<'js>(ctx: Ctx<'js>, start: Value<'js>) -> rquickjs::Result<Self> {
        Ok(Self { inner: Path::new(point(&ctx, start)?) })
    }

    fn line_to<'js>(&self, ctx: Ctx<'js>, to: Value<'js>) -> rquickjs::Result<Self> {
        Ok(Self { inner: self.inner.clone().line_to(point(&ctx, to)?) })
    }

    fn cubic_to<'js>(
        &self,
        ctx: Ctx<'js>,
        c1: Value<'js>,
        c2: Value<'js>,
        to: Value<'js>,
    ) -> rquickjs::Result<Self> {
        let [c1, c2, to] = [point(&ctx, c1)?, point(&ctx, c2)?, point(&ctx, to)?];
        Ok(Self { inner: self.inner.clone().cubic_to(c1, c2, to) })
    }

    fn arc_to<'js>(&self, ctx: Ctx<'js>, center: Value<'js>, sweep: f64) -> rquickjs::Result<Self> {
        Ok(Self {
            inner: self.inner.clone().arc_to(point(&ctx, center)?, sweep),
        })
    }

    fn slice(&self, from: f64, to: f64) -> Self {
        Self { inner: self.inner.slice(from, to) }
    }

    fn length(&self) -> f64 {
        self.inner.length()
    }

    #[qjs(rename = "toJSON")]
    fn to_json<'js>(&self, ctx: Ctx<'js>) -> rquickjs::Result<Value<'js>> {
        into_js(&ctx, &self.inner)
    }
}

#[derive(Trace, JsLifetime, Clone, Copy)]
#[rquickjs::class(rename = "RoadId")]
pub struct JsRoadId {
    #[qjs(skip_trace)]
    inner: RoadId,
}

#[rquickjs::methods(rename_all = "camelCase")]
impl JsRoadId {
    fn lane_count(&self) -> usize {
        self.inner.lane_count()
    }

    #[qjs(rename = "toJSON")]
    #[expect(
        clippy::wrong_self_convention,
        reason = "bound to JS, which passes the receiver by reference"
    )]
    fn to_json<'js>(&self, ctx: Ctx<'js>) -> rquickjs::Result<Value<'js>> {
        into_js(&ctx, &self.inner)
    }
}

#[derive(Trace, JsLifetime)]
#[rquickjs::class(rename = "Compiled")]
pub struct JsCompiled {
    /// The network compiled, and what to draw for it.
    #[qjs(skip_trace)]
    inner: Rc<(Compiled, Rc<RenderGeometry>)>,
}

#[rquickjs::methods(rename_all = "camelCase")]
impl JsCompiled {
    /// A simulation of it.
    fn simulate<'js>(&self, ctx: Ctx<'js>) -> rquickjs::Result<Class<'js, JsSimulation>> {
        let (compiled, render) = &*self.inner;
        let sim = Rc::new(RefCell::new(Some(compiled.simulate())));
        let render = render.clone();
        Class::instance(
            ctx,
            JsSimulation { sim, render, destinations: Default::default() },
        )
    }

    fn place<'js>(
        &self,
        ctx: Ctx<'js>,
        road: Value<'js>,
        lane: usize,
        s: f64,
        speed: f64,
    ) -> rquickjs::Result<Value<'js>> {
        let road: RoadId = from_js(&ctx, road)?;
        let at = self.inner.0.place(road, lane, s, speed);
        let at = at.map_err(|e| Exception::throw_range(&ctx, &e.to_string()))?;
        into_js(&ctx, &at)
    }

    /// The simulation's signal movement for `intersection`'s movement `m`, to
    /// read or set its light, or null if it hasn't such a movement.
    fn movement<'js>(
        &self,
        ctx: Ctx<'js>,
        intersection: Class<'js, JsIntersection>,
        m: u32,
    ) -> rquickjs::Result<Value<'js>> {
        let x = intersection.borrow().id;
        into_js(
            &ctx,
            &self.inner.0.movement(x, traffic_network::MovementId(m)),
        )
    }

    /// The simulation's lane through for `intersection`'s connection `c`, or
    /// null if it hasn't such a connection.
    fn connection<'js>(
        &self,
        ctx: Ctx<'js>,
        intersection: Class<'js, JsIntersection>,
        c: u32,
    ) -> rquickjs::Result<Value<'js>> {
        let x = intersection.borrow().id;
        into_js(
            &ctx,
            &self.inner.0.connection(x, traffic_network::ConnectionId(c)),
        )
    }

    /// Throws, where Rust panics, if the road isn't the network's or has no
    /// such lane.
    fn lanes<'js>(
        &self,
        ctx: Ctx<'js>,
        road: Value<'js>,
        lane: usize,
    ) -> rquickjs::Result<Value<'js>> {
        let road: RoadId = from_js(&ctx, road)?;
        let compiled = &self.inner.0;
        // Placing a vehicle checks the same, without panicking.
        if let Err(e) = compiled.place(road, lane, 0.0, 0.0) {
            return Err(Exception::throw_range(&ctx, &e.to_string()));
        }
        into_js(&ctx, &compiled.lanes(road, lane))
    }
}

/// A vehicle as a script sees it: where it is along its lane, and how fast.
#[derive(serde::Serialize)]
struct VehicleView {
    id: VehicleId,
    lane: LaneId,
    /// Its rear axle's distance along its lane, in meters.
    s: f64,
    /// In meters per second.
    speed: f64,
}

#[derive(Trace, JsLifetime)]
#[rquickjs::class(rename = "Simulation")]
pub struct JsSimulation {
    /// Its simulation: in reach while the script runs, and while it is called
    /// back if it is the scenario's.
    #[qjs(skip_trace)]
    sim: Rc<RefCell<Option<Simulation>>>,
    /// What to draw for its network.
    #[qjs(skip_trace)]
    render: Rc<RenderGeometry>,
    /// How many destinations the script has registered.
    #[qjs(skip_trace)]
    destinations: std::cell::Cell<u32>,
}

#[rquickjs::methods(rename_all = "camelCase")]
impl JsSimulation {
    fn insert<'js>(
        &self,
        ctx: Ctx<'js>,
        spec: Value<'js>,
        driver: Value<'js>,
        at: Value<'js>,
    ) -> rquickjs::Result<Value<'js>> {
        let spec: VehicleSpec = from_js(&ctx, spec)?;
        let driver: Driver = from_js(&ctx, driver)?;
        let at: Placement = from_js(&ctx, at)?;
        self.check_placement(&ctx, &at)?;
        let id = self.with(&ctx, |sim| sim.insert(spec, driver, at))?;
        into_js(&ctx, &id)
    }

    /// Throws, where Rust panics, if a lane isn't the network's.
    fn add_destination<'js>(
        &self,
        ctx: Ctx<'js>,
        lanes: Value<'js>,
    ) -> rquickjs::Result<Value<'js>> {
        let lanes: Vec<LaneId> = from_js(&ctx, lanes)?;
        let missing = self.with(&ctx, |sim| {
            lanes.iter().copied().find(|&l| !has_lane(sim.network(), l))
        })?;
        if let Some(lane) = missing {
            let message = format!("no lane {}", crate::lane_name(lane));
            return Err(Exception::throw_range(&ctx, &message));
        }
        let id = self.with(&ctx, |sim| sim.add_destination(&lanes))?;
        self.destinations.set(self.destinations.get() + 1);
        into_js(&ctx, &id)
    }

    /// Simulated time since it began, in seconds.
    fn time(&self, ctx: Ctx<'_>) -> rquickjs::Result<f64> {
        self.with(&ctx, |sim| sim.time())
    }

    /// Every vehicle: its id, lane, rear axle's distance along it, and speed.
    fn vehicles<'js>(&self, ctx: Ctx<'js>) -> rquickjs::Result<Value<'js>> {
        let vehicles: Vec<VehicleView> = self.with(&ctx, |sim| {
            (sim.vehicles())
                .map(|(id, v)| VehicleView {
                    id,
                    lane: v.lane(),
                    s: v.lane_pos().s,
                    speed: v.speed(),
                })
                .collect()
        })?;
        into_js(&ctx, &vehicles)
    }

    /// Places a vehicle where there is safe room for it, as Rust's
    /// `try_insert` does, returning its id, or null where there isn't.
    fn try_insert<'js>(
        &self,
        ctx: Ctx<'js>,
        spec: Value<'js>,
        driver: Value<'js>,
        at: Value<'js>,
    ) -> rquickjs::Result<Value<'js>> {
        let spec: VehicleSpec = from_js(&ctx, spec)?;
        let driver: Driver = from_js(&ctx, driver)?;
        let at: Placement = from_js(&ctx, at)?;
        self.check_placement(&ctx, &at)?;
        let id = self.with(&ctx, |sim| sim.try_insert(spec, driver, at).ok())?;
        into_js(&ctx, &id)
    }

    /// Takes a vehicle out, at the next step. Throws if there's no such
    /// vehicle.
    fn remove<'js>(&self, ctx: Ctx<'js>, id: Value<'js>) -> rquickjs::Result<()> {
        let id = self.vehicle(&ctx, id)?;
        self.with(&ctx, |sim| {
            sim.remove(id);
        })
    }

    /// Brings a vehicle to a stop and holds it there, until released.
    fn hold<'js>(&self, ctx: Ctx<'js>, id: Value<'js>) -> rquickjs::Result<()> {
        let id = self.vehicle(&ctx, id)?;
        self.with(&ctx, |sim| sim.hold(id))
    }

    /// Lets a vehicle held or capped go as it would.
    fn release<'js>(&self, ctx: Ctx<'js>, id: Value<'js>) -> rquickjs::Result<()> {
        let id = self.vehicle(&ctx, id)?;
        self.with(&ctx, |sim| sim.release(id))
    }

    /// Caps a vehicle's speed, in meters per second, until released.
    fn cap_speed<'js>(&self, ctx: Ctx<'js>, id: Value<'js>, cap: f64) -> rquickjs::Result<()> {
        let id = self.vehicle(&ctx, id)?;
        self.with(&ctx, |sim| sim.cap_speed(id, cap))
    }

    /// Changes a vehicle's lane to the one on `side`, with no check for room.
    /// Throws if it can't.
    fn change_lane<'js>(
        &self,
        ctx: Ctx<'js>,
        id: Value<'js>,
        side: Value<'js>,
    ) -> rquickjs::Result<()> {
        let (id, side) = (self.vehicle(&ctx, id)?, from_js(&ctx, side)?);
        let changed = self.with(&ctx, |sim| sim.change_lane(id, side))?;
        changed.map_err(|e| Exception::throw_message(&ctx, &e.to_string()))
    }

    /// A signal movement's light, and for how many steps it has shown it.
    fn light<'js>(&self, ctx: Ctx<'js>, movement: Value<'js>) -> rquickjs::Result<Value<'js>> {
        let movement = self.movement(&ctx, movement)?;
        let light = self.with(&ctx, |sim| sim.light(movement))?;
        into_js(&ctx, &light)
    }

    /// Sets a signal movement's light, `"red"`, `"amber"` or `"green"`, and
    /// holds it there until released.
    fn set_light<'js>(
        &self,
        ctx: Ctx<'js>,
        movement: Value<'js>,
        light: Value<'js>,
    ) -> rquickjs::Result<()> {
        let (movement, light) = (self.movement(&ctx, movement)?, from_js(&ctx, light)?);
        self.with(&ctx, |sim| sim.set_light(movement, light))
    }

    /// Hands a signal movement's light back to its plan.
    fn release_light<'js>(&self, ctx: Ctx<'js>, movement: Value<'js>) -> rquickjs::Result<()> {
        let movement = self.movement(&ctx, movement)?;
        self.with(&ctx, |sim| sim.release_light(movement))
    }
}

impl JsSimulation {
    /// A vehicle's id, or a thrown error if it isn't one of its vehicles.
    fn vehicle<'js>(&self, ctx: &Ctx<'js>, id: Value<'js>) -> rquickjs::Result<VehicleId> {
        let id: VehicleId = from_js(ctx, id)?;
        match self.with(ctx, |sim| sim.get(id).is_some())? {
            true => Ok(id),
            false => Err(Exception::throw_range(ctx, "no such vehicle")),
        }
    }

    /// A signal movement's id, or a thrown error if it isn't one of its
    /// network's.
    fn movement<'js>(&self, ctx: &Ctx<'js>, id: Value<'js>) -> rquickjs::Result<SimMovementId> {
        let movement: SimMovementId = from_js(ctx, id)?;
        let exists = self.with(ctx, |sim| {
            let net = sim.network();
            net.contains_signal(movement.signal)
                && usize::from(movement.index) < net.signal(movement.signal).movements.len()
        })?;
        match exists {
            true => Ok(movement),
            false => Err(Exception::throw_range(ctx, "no such signal movement")),
        }
    }

    /// Throws, where Rust panics, if `at` names a lane or destination its
    /// simulation hasn't.
    fn check_placement(&self, ctx: &Ctx, at: &Placement) -> rquickjs::Result<()> {
        if !self.with(ctx, |sim| has_lane(sim.network(), at.lane))? {
            return Err(Exception::throw_range(
                ctx,
                &format!("no lane {}", crate::lane_name(at.lane)),
            ));
        }
        if let Route::Destination(d) = at.route
            && d.0 >= self.destinations.get()
        {
            return Err(Exception::throw_range(
                ctx,
                &format!("no destination {}", d.0),
            ));
        }
        Ok(())
    }

    /// `f` of its simulation, or a thrown error if it is out of reach.
    fn with<R>(&self, ctx: &Ctx, f: impl FnOnce(&mut Simulation) -> R) -> rquickjs::Result<R> {
        match self.sim.borrow_mut().as_mut() {
            Some(sim) => Ok(f(sim)),
            None => Err(Exception::throw_reference(
                ctx,
                "the simulation is out of reach here",
            )),
        }
    }

    /// Throws, where Rust panics as the simulation steps, if a flow of
    /// `demand` enters by a lane that isn't the network's or is bound for a
    /// destination the script hasn't registered.
    fn check(&self, ctx: &Ctx, demand: &[Rc<RefCell<Demand>>]) -> rquickjs::Result<()> {
        for demand in demand {
            for flow in demand.borrow().flows() {
                if !self.with(ctx, |sim| has_lane(sim.network(), flow.lane))? {
                    let message = format!("no lane {}", crate::lane_name(flow.lane));
                    return Err(Exception::throw_range(ctx, &message));
                }
                if let Some(d) = flow.to
                    && d.0 >= self.destinations.get()
                {
                    let message = format!("no destination {}", d.0);
                    return Err(Exception::throw_range(ctx, &message));
                }
            }
        }
        Ok(())
    }
}

#[derive(Trace, JsLifetime)]
#[rquickjs::class(rename = "Demand")]
pub struct JsDemand {
    #[qjs(skip_trace)]
    inner: Rc<RefCell<Demand>>,
}

#[rquickjs::methods(rename_all = "camelCase")]
impl JsDemand {
    /// Recorded with the host, if there is one, so `run` can check it is
    /// given every demand made.
    #[qjs(constructor)]
    fn new(ctx: Ctx<'_>, seed: f64) -> Self {
        let inner = Rc::new(RefCell::new(Demand::new(seed as u64)));
        if let Some(host) = ctx.userdata::<HostData>() {
            host.0.borrow_mut().demands.push(inner.clone());
        }
        Self { inner }
    }

    /// Throws if it isn't a flow. Its lane and destination are checked against
    /// the simulation it is run beside, by `run`.
    fn flow<'js>(&self, ctx: Ctx<'js>, flow: Value<'js>) -> rquickjs::Result<u32> {
        Ok(self.inner.borrow_mut().flow(from_js(&ctx, flow)?).0)
    }

    /// Throws, where Rust panics, if it isn't one of its flows.
    fn set_rate<'js>(&self, ctx: Ctx<'js>, flow: u32, per_hour: f64) -> rquickjs::Result<()> {
        let mut demand = self.inner.borrow_mut();
        if flow as usize >= demand.flows().count() {
            return Err(Exception::throw_range(&ctx, &format!("no flow {flow}")));
        }
        demand.set_rate(FlowId(flow), per_hour);
        Ok(())
    }
}

#[cfg(test)]
mod test;

/// Whether `lane` is one of `network`'s.
fn has_lane(network: &SimNetwork, lane: LaneId) -> bool {
    network.lanes().any(|(id, _)| id == lane)
}
