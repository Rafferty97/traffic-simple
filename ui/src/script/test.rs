use super::*;

/// Runs a script with no values for its controls.
fn run(source: &str, file: &str) -> Result<Scenario, String> {
    super::run(source, file, &HashMap::new())
}

#[test]
fn a_script_builds_a_road_and_inserts_a_car() {
    let scenario = run(
        r#"
        const net = new Network(Side.Left);
        const path = new Path([0, 0]).lineTo([200, 0]).cubicTo([300, 0], [350, 50], [350, 150]);
        const road = net.addRoad({
          path: path.slice(10, path.length()),
          speedLimit: kmh(60),
          forward: [{ profile: { offset: -1.75, left: 1.75, right: 1.75 } }],
          reverse: [{ profile: { offset: 1.75, left: 1.75, right: 1.75 } }],
        });
        const compiled = compile(net);
        const sim = compiled.simulate();
        if (VehicleSpec.PASSENGER_CAR.maxSpeed === undefined || Driver.DEFAULT.speedFactor === undefined) {
          throw new Error("fields aren't in camelCase");
        }
        sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 1, 10, kmh(50)));
        run(sim);
        "#,
        "test.js",
    )
    .unwrap();
    assert_eq!(scenario.sim.network().lanes().count(), 2);
    let (_, car) = scenario.sim.vehicles().next().expect("a car");
    let (second, _) = scenario.sim.network().lanes().nth(1).expect("two lanes");
    assert_eq!(car.lane(), second);
    assert!(!scenario.render.roads.is_empty());
}

#[test]
fn a_script_paints_a_buffer_between_its_lanes() {
    let source = r#"
        const net = new Network(Side.Left);
        const lane = (offset) => ({ profile: { offset, left: 1.75, right: 1.75 } });
        const road = net.addRoad({
          path: new Path([0, 0]).lineTo([100, 0]),
          speedLimit: kmh(50),
          forward: [lane(-1.75), lane(-5.75)],
          buffers: [{ profile: { offset: -3.75, left: 0.25, right: 0.25 } }],
        });
        const compiled = compile(net);
        const sim = compiled.simulate();
        sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 0, 10, 0));
        run(sim);
    "#;
    let scenario = run(source, "buffer.js").unwrap();
    // Three strips of surface: the two lanes, and the buffer between them.
    assert_eq!(scenario.render.roads.len(), 3);
}

#[test]
fn a_script_paints_its_centre_lines_double_or_refuses_a_style_it_hasn_t() {
    let script = |lines: &str| {
        let source = format!(
            r#"
            const net = new Network(Side.Left);
            net.centreLines({lines});
            const lane = (offset) => ({{ profile: {{ offset, left: 1.75, right: 1.75 }} }});
            const road = net.addRoad({{
              path: new Path([0, 0]).lineTo([100, 0]),
              speedLimit: kmh(50),
              forward: [lane(-1.75)],
              reverse: [lane(1.75)],
            }});
            const compiled = compile(net);
            const sim = compiled.simulate();
            sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 0, 10, 0));
            run(sim);
            "#
        );
        run(&source, "centre.js")
    };
    let scenario = script(r#""Double""#).unwrap();
    assert_eq!(
        scenario.render.centre_lines,
        traffic_network::CentreLines::Double
    );
    let error = script(r#""Triple""#).err().expect("it throws");
    assert!(error.contains("unknown variant `Triple`"), "{error}");
}

#[test]
fn a_script_joins_roads() {
    let scenario = run(
        r#"
        const net = new Network(Side.Left);
        const lane = { profile: { offset: 0, left: 1.75, right: 1.75 } };
        const a = net.addRoad({ path: new Path([0, 0]).lineTo([100, 0]), speedLimit: kmh(60), forward: [lane] });
        const b = net.addRoad({ path: new Path([100, 0]).lineTo([200, 0]), speedLimit: kmh(60), forward: [lane] });
        net.join(a, b);
        const compiled = compile(net);
        const sim = compiled.simulate();
        sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(a, 0, 10, kmh(50)));
        const [onward] = compiled.lanes(b, 0);
        if (onward === undefined) throw new Error("road b has no lane");
        run(sim);
        "#,
        "join.js",
    )
    .unwrap();
    let network = scenario.sim.network();
    let ids: Vec<_> = network.lanes().map(|(id, _)| id).collect();
    assert_eq!(network.lane(ids[0]).successors(), [ids[1]]);
    // And a join that doesn't meet up is warned of, as is bringing no traffic.
    let scenario = run(
        r#"
        const net = new Network(Side.Left);
        const lane = { profile: { offset: 0, left: 1.75, right: 1.75 } };
        const a = net.addRoad({ path: new Path([0, 0]).lineTo([100, 0]), speedLimit: kmh(60), forward: [lane] });
        const b = net.addRoad({ path: new Path([110, 0]).lineTo([200, 0]), speedLimit: kmh(60), forward: [lane] });
        net.join(a, b);
        run(compile(net).simulate());
        "#,
        "gap.js",
    )
    .unwrap();
    let warned = scenario.warnings.join("\n");
    assert!(warned.contains("meets no lane"), "{warned}");
    assert!(warned.contains("no traffic"), "{warned}");
}

#[test]
fn a_script_in_typescript_runs_and_its_errors_name_its_own_lines() {
    let script = r#"
        interface Lanes { offset: number }
        const lane = (l: Lanes): RoadLane => ({ profile: { offset: l.offset, left: 1.75, right: 1.75 } });
        const net: Network = new Network(Side.Left);
        const road: RoadId = net.addRoad({
          path: new Path([0, 0]).lineTo([100, 0]),
          speedLimit: kmh(60),
          forward: [lane({ offset: 0 })],
        });
        const compiled = compile(net);
        const sim = compiled.simulate();
        sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 0, 10, kmh(50)));
        run(sim);
        "#;
    let scenario = run(script, "typed.ts").unwrap();
    assert_eq!(scenario.sim.vehicles().count(), 1);
    // A failure on line 4 of the script, after an interface stripping
    // takes out.
    let error = run(
        "interface A {
  x: number;
}
const net = new Network(Side.Left) as unknown as A;
net.nothing();",
        "broken.ts",
    )
    .err()
    .unwrap();
    assert!(error.contains("broken.ts:5:"), "{error}");
}

/// A directory of its own for a test's scripts, `files` by path and source,
/// removed when dropped.
struct Scripts(std::path::PathBuf);

impl Scripts {
    fn new(test: &str, files: &[(&str, &str)]) -> Self {
        let dir = std::env::temp_dir().join(format!("scripts-{test}-{}", std::process::id()));
        for (path, source) in files {
            let path = dir.join(path);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, source).unwrap();
        }
        Self(dir)
    }

    /// Runs the script at `path` among them.
    fn run(&self, path: &str) -> Result<Scenario, String> {
        let path = self.0.join(path);
        run(
            &std::fs::read_to_string(&path).unwrap(),
            &path.to_string_lossy(),
        )
    }
}

impl Drop for Scripts {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[test]
fn a_script_imports_others_by_paths_relative_to_it_in_typescript_or_not() {
    let scripts = Scripts::new(
        "imports",
        &[
            (
                "city/shared.ts",
                "export type Lanes = { offset: number };
export { lane } from \"../lib/lane.js\";",
            ),
            (
                "lib/lane.js",
                "export const lane = (l) => ({ profile: { offset: l.offset, left: 1.75, right: 1.75 } });",
            ),
            (
                "city/road.ts",
                "import { lane, type Lanes } from \"./shared.ts\";
const at: Lanes = { offset: 0 };
const net = new Network(Side.Left);
const road = net.addRoad({ path: new Path([0, 0]).lineTo([100, 0]), speedLimit: kmh(60), forward: [lane(at)] });
const compiled = compile(net);
const sim = compiled.simulate();
sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 0, 10, kmh(50)));
run(sim);",
            ),
        ],
    );
    let scenario = scripts.run("city/road.ts").unwrap();
    assert_eq!(scenario.sim.vehicles().count(), 1);
}

#[test]
fn an_error_in_an_imported_script_names_its_line_as_written() {
    let scripts = Scripts::new(
        "import-errors",
        &[
            (
                "shared.ts",
                "interface A {
  x: number;
}
export const fail = (a: A): never => {
  throw new Error(`no ${a.x}`);
};",
            ),
            (
                "main.ts",
                "import { fail } from \"./shared.ts\";\nfail({ x: 1 });",
            ),
            (
                "bare.ts",
                "import { fail } from \"shared.ts\";\nfail({ x: 1 });",
            ),
        ],
    );
    let error = scripts.run("main.ts").err().unwrap();
    assert!(error.contains("no 1"), "{error}");
    assert!(error.contains("shared.ts:5:"), "{error}");
    let error = scripts.run("bare.ts").err().unwrap();
    assert!(error.contains("relative to the script"), "{error}");
}

#[test]
fn a_script_routes_vehicles_to_destinations_it_registers_and_no_others() {
    let script = |register: bool| {
        format!(
            r#"
            const net = new Network(Side.Left);
            const road = net.addRoad({{
              path: new Path([0, 0]).lineTo([100, 0]),
              speedLimit: kmh(60),
              forward: [{{ profile: {{ offset: 0, left: 1.75, right: 1.75 }} }}],
            }});
            const compiled = compile(net);
            const sim = compiled.simulate();
            const end = {register} ? sim.addDestination(compiled.lanes(road, 0)) : 0;
            const at = compiled.place(road, 0, 10, kmh(50));
            sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, {{ ...at, route: {{ Destination: end }} }});
            run(sim);
            "#
        )
    };
    let scenario = run(&script(true), "routed.js").unwrap();
    let (id, _) = scenario.sim.vehicles().next().unwrap();
    assert!(matches!(
        scenario.sim.route(id),
        Some(Route::Destination(_))
    ));
    let error = run(&script(false), "unrouted.js").err().unwrap();
    assert!(error.contains("no destination 0"), "{error}");
}

#[test]
fn a_script_s_errors_name_where_they_happened() {
    let error = run(
        "const net = new Network(Side.Left);\nnet.addRoad({});",
        "broken.js",
    )
    .err()
    .unwrap();
    assert!(error.contains("broken.js"), "{error}");
    let error = run("const x = 1;", "nothing.js").err().unwrap();
    assert!(error.contains("didn't call run"), "{error}");
}

#[test]
fn a_script_s_demand_runs_beside_its_simulation() {
    let script = |flow: &str, plugins: &str| {
        format!(
            r#"
            const net = new Network(Side.Left);
            const road = net.addRoad({{
              path: new Path([0, 0]).lineTo([500, 0]),
              speedLimit: kmh(60),
              forward: [{{ profile: {{ offset: 0, left: 1.75, right: 1.75 }} }}],
            }});
            const compiled = compile(net);
            const sim = compiled.simulate();
            const demand = new Demand(7);
            demand.flow({flow});
            run(sim, {plugins});
            "#
        )
    };
    let flow = "{ lane: compiled.lanes(road, 0)[0], perHour: 1800 }";
    let scenario = run(&script(flow, "[demand]"), "flows.js").unwrap();
    let (mut sim, demand) = (scenario.sim, scenario.demand);
    assert_eq!(sim.vehicles().count(), 0);
    for _ in 0..30 * 60 {
        sim.step();
        demand.iter().for_each(|d| d.borrow_mut().step(&mut sim));
    }
    // About 30 a minute, some of them gone by.
    assert!(sim.vehicles().count() > 5, "{}", sim.vehicles().count());
    // A flow into a lane the network hasn't, or a plugin that is neither
    // demand nor a function, throws.
    let error = run(
        &script("{ lane: { idx: 9, version: 1 }, perHour: 100 }", "[demand]"),
        "lane.js",
    );
    assert!(error.err().unwrap().contains("no lane 9v1"));
    let error = run(&script(flow, "[demand, 42]"), "plugin.js");
    assert!(error.err().unwrap().contains("a Demand or a function"));
}

#[test]
fn every_scenario_runs() {
    let dir = std::path::Path::new(crate::scenarios::DIR);
    for file in crate::scenarios::list(dir).unwrap() {
        let source = std::fs::read_to_string(&file.path).unwrap();
        let scenario = run(&source, &file.path.to_string_lossy());
        let scenario = scenario.unwrap_or_else(|e| panic!("{}: {e}", file.name));
        // Nothing wrong with any.
        assert_eq!(scenario.warnings, [""; 0], "{}", file.name);
        let (mut sim, demand, mut script) = (scenario.sim, scenario.demand, scenario.script);
        // Stepped as the UI steps it: its demand, then its functions.
        for _ in 0..900 {
            sim.step();
            demand.iter().for_each(|d| d.borrow_mut().step(&mut sim));
            script.step(&mut sim).unwrap_or_else(|e| panic!("{}: {e}", file.name));
        }
        // It has traffic, its own, its demand's or its functions'.
        assert!(sim.vehicles().count() > 0, "{} has no vehicles", file.name);
        // Its demand keeps up: few left waiting at its entries.
        let waiting: u32 = demand.iter().map(|d| d.borrow().waiting()).sum();
        assert!(waiting < 5, "{}: {waiting} waiting", file.name);
    }
}

#[test]
fn the_editors_declarations_declare_every_global() {
    let path = std::path::Path::new(crate::scenarios::DIR).join("api.d.ts");
    let declarations = std::fs::read_to_string(path).unwrap();
    let runtime = Runtime::new().unwrap();
    let context = Context::full(&runtime).unwrap();
    context.with(|ctx| {
        // The globals a bare context has, then those the API adds.
        let names = |ctx: &Ctx| -> Vec<String> {
            let keys = ctx.globals().keys::<String>();
            keys.collect::<rquickjs::Result<_>>().unwrap()
        };
        let bare = names(&ctx);
        define(&ctx, &Rc::default()).unwrap();
        let added: Vec<String> = names(&ctx).into_iter().filter(|n| !bare.contains(n)).collect();
        assert!(added.len() >= 8, "{added:?}");
        for name in added {
            let declared = ["const", "class", "function"]
                .iter()
                .any(|kind| declarations.contains(&format!("declare {kind} {name}")));
            assert!(declared, "api.d.ts doesn't declare {name}");
        }
    });
}

#[test]
fn a_lane_beyond_the_road_s_throws() {
    let error = run(
        r#"
        const net = new Network(Side.Right);
        const road = net.addRoad({
          path: new Path([0, 0]).lineTo([100, 0]),
          speedLimit: mph(30),
          forward: [{ profile: { offset: 0, left: 1.75, right: 1.75 } }],
        });
        compile(net).place(road, 1, 10, 0);
        "#,
        "lanes.js",
    )
    .err()
    .unwrap();
    assert!(error.contains("has 1 lanes"), "{error}");
}

/// A one-lane road with a slider made by `slider`, its demand a flow of 1800
/// veh/h as `flow`, and `sim` and `demand` in reach of the slider.
fn with_slider(slider: &str) -> String {
    format!(
        r#"
        const net = new Network(Side.Left);
        const road = net.addRoad({{
          path: new Path([0, 0]).lineTo([500, 0]),
          speedLimit: kmh(60),
          forward: [{{ profile: {{ offset: 0, left: 1.75, right: 1.75 }} }}],
        }});
        const compiled = compile(net);
        const sim = compiled.simulate();
        const demand = new Demand(7);
        const flow = demand.flow({{ lane: compiled.lanes(road, 0)[0], perHour: 1800 }});
        {slider}
        run(sim, [demand]);
        "#
    )
}

#[test]
fn a_slider_that_restarts_gives_the_script_its_value_from_the_last_run() {
    let script = with_slider(
        r#"
        const lanes = slider({ name: "Lanes", min: 1, max: 5, step: 1, value: 3, restart: true });
        if (lanes !== globalThis.expected) throw new Error(`lanes is ${lanes}`);
        "#,
    );
    let first = script.replace("globalThis.expected", "3");
    let scenario = run(&first, "first.js").unwrap();
    let [control] = scenario.script.controls() else {
        panic!("one control")
    };
    assert_eq!(
        (control.name.as_str(), control.value, control.restart),
        ("Lanes", 3.0, true)
    );
    // Run again as the slider was left, and beyond its range, clamped.
    let again = script.replace("globalThis.expected", "5");
    for value in [5.0, 9.0] {
        let values = HashMap::from([("Lanes".to_string(), value)]);
        let scenario = super::run(&again, "again.js", &values).unwrap();
        assert_eq!(scenario.script.controls()[0].value, 5.0);
    }
}

#[test]
fn a_slider_that_calls_back_changes_the_running_scenario() {
    let script = with_slider(
        r#"
        slider({
          name: "veh/h", min: 0, max: 3600, value: 1800,
          onChange: (perHour) => {
            demand.setRate(flow, perHour);
            // The simulation is in reach from a callback.
            if (perHour === 0) sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 0, 400, 10));
          },
        });
        "#,
    );
    let mut scenario = run(&script, "live.js").unwrap();
    let mut sim = scenario.sim;
    let demand = scenario.demand;
    scenario.script.set(0, 0.0, &mut sim).unwrap();
    assert_eq!(sim.vehicles().count(), 1, "the callback's car");
    assert_eq!(scenario.script.controls()[0].value, 0.0);
    // At no rate, nobody else comes.
    for _ in 0..30 * 60 {
        sim.step();
        demand.iter().for_each(|d| d.borrow_mut().step(&mut sim));
    }
    assert_eq!(
        sim.vehicles().count(),
        0,
        "the callback's car has left, and nobody came"
    );
    // And back up, they come again.
    scenario.script.set(0, 1800.0, &mut sim).unwrap();
    for _ in 0..30 * 60 {
        sim.step();
        demand.iter().for_each(|d| d.borrow_mut().step(&mut sim));
    }
    assert!(sim.vehicles().count() > 5, "{}", sim.vehicles().count());
}

#[test]
fn a_slider_is_refused_unless_it_does_one_thing_under_a_name_of_its_own() {
    let refused = [
        (
            r#"slider({ name: "a", min: 0, max: 1, value: 0 });"#,
            "either restarts",
        ),
        (
            r#"slider({ name: "a", min: 0, max: 1, value: 0, restart: true, onChange: () => {} });"#,
            "either restarts",
        ),
        (
            r#"slider({ name: "a", min: 0, max: 1, value: 0, restart: true });
               slider({ name: "a", min: 0, max: 1, value: 0, restart: true });"#,
            "already a control",
        ),
        (
            r#"slider({ name: "a", min: 1, max: 1, value: 1, restart: true });"#,
            "from its min",
        ),
    ];
    for (slider, expected) in refused {
        let error = run(&with_slider(slider), "refused.js").err().unwrap();
        assert!(error.contains(expected), "{slider}: {error}");
    }
    // A callback that throws says where.
    let script = with_slider(
        r#"slider({ name: "a", min: 0, max: 1, value: 0, onChange: () => { throw new Error("no"); } });"#,
    );
    let mut scenario = run(&script, "throws.js").unwrap();
    let error = scenario.script.set(0, 1.0, &mut scenario.sim).err().unwrap();
    assert!(
        error.contains("no") && error.contains("throws.js"),
        "{error}"
    );
}

#[test]
fn a_checkbox_and_a_choice_give_the_script_their_values_from_the_last_run() {
    let script = with_slider(
        r#"
        const busy = checkbox({ name: "Busy", value: true, restart: true });
        const side = choice({ name: "Side", options: ["left", "right"], value: "right", restart: true });
        if (busy !== globalThis.busy || side !== globalThis.side) {
          throw new Error(`busy is ${busy}, side is ${side}`);
        }
        "#,
    );
    let first = script
        .replace("globalThis.busy", "true")
        .replace("globalThis.side", "\"right\"");
    let scenario = run(&first, "first.js").unwrap();
    let values: Vec<_> = scenario.script.controls().iter().map(|c| c.value).collect();
    // Checked, and the second option.
    assert_eq!(values, [1.0, 1.0]);
    // Run again as they were left.
    let again = script
        .replace("globalThis.busy", "false")
        .replace("globalThis.side", "\"left\"");
    let values = HashMap::from([("Busy".to_string(), 0.0), ("Side".to_string(), 0.0)]);
    super::run(&again, "again.js", &values).unwrap();
    // A choice left beyond its options is the one given.
    let values = HashMap::from([("Busy".to_string(), 1.0), ("Side".to_string(), 5.0)]);
    super::run(&first, "beyond.js", &values).unwrap();
}

#[test]
fn a_checkbox_and_a_choice_call_back_with_what_the_script_sees() {
    let script = with_slider(
        r#"
        checkbox({
          name: "Flowing", value: true,
          onChange: (on) => {
            if (typeof on !== "boolean") throw new Error(`got ${on}`);
            demand.setRate(flow, on ? 1800 : 0);
          },
        });
        choice({
          name: "Rate", options: ["none", "some"], value: "some",
          onChange: (rate) => {
            if (rate !== "none" && rate !== "some") throw new Error(`got ${rate}`);
            demand.setRate(flow, rate === "some" ? 1800 : 0);
          },
        });
        "#,
    );
    for i in [0, 1] {
        let mut scenario = run(&script, "live.js").unwrap();
        let (mut sim, demand) = (scenario.sim, scenario.demand);
        // Off, or none: nobody comes.
        scenario.script.set(i, 0.0, &mut sim).unwrap();
        for _ in 0..30 * 60 {
            sim.step();
            demand.iter().for_each(|d| d.borrow_mut().step(&mut sim));
        }
        assert_eq!(sim.vehicles().count(), 0, "control {i}");
        // On, or some: they come again.
        scenario.script.set(i, 1.0, &mut sim).unwrap();
        for _ in 0..30 * 60 {
            sim.step();
            demand.iter().for_each(|d| d.borrow_mut().step(&mut sim));
        }
        assert!(
            sim.vehicles().count() > 5,
            "control {i}: {}",
            sim.vehicles().count()
        );
    }
}

#[test]
fn a_choice_is_refused_unless_its_options_are_named_and_include_its_value() {
    let refused = [
        (
            r#"choice({ name: "a", options: [], value: "x", restart: true });"#,
            "one or more",
        ),
        (
            r#"choice({ name: "a", options: ["x", "x"], value: "x", restart: true });"#,
            "each named",
        ),
        (
            r#"choice({ name: "a", options: ["x"], value: "y", restart: true });"#,
            "isn't one",
        ),
        (
            r#"checkbox({ name: "a", value: true });"#,
            "either restarts",
        ),
        (
            r#"slider({ name: "a", min: 0, max: 1, value: 0, restart: true });
               checkbox({ name: "a", value: true, restart: true });"#,
            "already a control",
        ),
    ];
    for (control, expected) in refused {
        let error = run(&with_slider(control), "refused.js").err().unwrap();
        assert!(error.contains(expected), "{control}: {error}");
    }
}

#[test]
fn a_script_that_would_bring_no_traffic_says_so() {
    let road = r#"
        const net = new Network(Side.Left);
        const road = net.addRoad({
          path: new Path([0, 0]).lineTo([500, 0]),
          speedLimit: kmh(60),
          forward: [{ profile: { offset: 0, left: 1.75, right: 1.75 } }],
        });
        const compiled = compile(net);
        const sim = compiled.simulate();
    "#;
    let quiet = [
        // Demand made, with a flow, but not given to `run`.
        (
            "const demand = new Demand(1); demand.flow({ lane: compiled.lanes(road, 0)[0], perHour: 900 }); run(sim);",
            "didn't give to run",
        ),
        // No vehicles, and no demand.
        ("run(sim);", "no traffic"),
        // Demand with no flows.
        (
            "const demand = new Demand(1); run(sim, [demand]);",
            "no traffic",
        ),
    ];
    for (tail, expected) in quiet {
        let warned = run(&format!("{road}{tail}"), "quiet.js").unwrap().warnings.join("\n");
        assert!(warned.contains(expected), "{tail}: {warned}");
    }
    // Vehicles of its own are traffic enough.
    let own = "sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 0, 10, 10)); run(sim);";
    assert!(run(&format!("{road}{own}"), "own.js").unwrap().warnings.is_empty());
}

#[test]
fn a_slider_is_made_as_the_script_sets_up_not_from_a_callback() {
    let script = with_slider(
        r#"slider({ name: "a", min: 0, max: 1, value: 0, onChange: () => {
            slider({ name: "b", min: 0, max: 1, value: 0, restart: true });
        } });"#,
    );
    let mut scenario = run(&script, "late.js").unwrap();
    let error = scenario.script.set(0, 1.0, &mut scenario.sim).err().unwrap();
    assert!(error.contains("as the script sets up"), "{error}");
    assert_eq!(scenario.script.controls().len(), 1);
}

#[test]
fn a_script_s_intersection_returns_its_connections_and_shapes_them() {
    let scenario = run(
        r#"
        const net = new Network(Side.Left);
        const lane = { profile: { offset: 0, left: 1.75, right: 1.75 } };
        const a = net.addRoad({ path: new Path([0, 0]).lineTo([100, 0]), speedLimit: kmh(50), forward: [lane] });
        const b = net.addRoad({ path: new Path([110, 0]).lineTo([210, 0]), speedLimit: kmh(50), forward: [lane] });
        const x = net.addIntersection([a, b]);
        const made = x.addLanes(a, [[0]]);
        if (JSON.stringify(made) !== "[[0]]") throw new Error(`made ${JSON.stringify(made)}`);
        x.shape(made[0], { leadIn: 4 });
        const compiled = compile(net);
        const sim = compiled.simulate();
        sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(a, 0, 10, 10));
        run(sim);
        "#,
        "shaped.js",
    )
    .unwrap();
    // The lane through, its second vertex 4 m on from its first.
    let net = scenario.sim.network();
    let (_, junction) = net.junctions().next().unwrap();
    let points: Vec<_> = net.lane(junction.lanes()[0]).geometry().centerline().collect();
    assert!(
        ((points[1] - points[0]).length() - 4.0).abs() < 1e-9,
        "{points:?}"
    );
}

#[test]
fn a_script_skews_a_road_s_end_sets_its_stop_line_back_and_runs_a_lane_through_out() {
    let scenario = run(
        r#"
        const net = new Network(Side.Left);
        const lane = { profile: { offset: 0, left: 1.75, right: 1.75 } };
        const a = net.addRoad({
          path: new Path([0, 0]).lineTo([100, 0]),
          speedLimit: kmh(50),
          forward: [lane],
          skew: { end: Math.PI / 6 },
        });
        const b = net.addRoad({ path: new Path([110, 0]).lineTo([210, 0]), speedLimit: kmh(50), forward: [lane] });
        const x = net.addIntersection([a, b]);
        const made = x.addLanes(a, [[0]]);
        x.setBack(a, 5);
        x.shape(made[0], { runOut: 3 });
        const compiled = compile(net);
        const sim = compiled.simulate();
        sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(a, 0, 10, 10));
        run(sim);
        "#,
        "set-back.js",
    )
    .unwrap();
    // The lane in ends 5 m back from the road's end, its centre on the end's
    // line there; the lane out starts 3 m into its road.
    let net = scenario.sim.network();
    let (_, junction) = net.junctions().next().unwrap();
    let through = net.lane(junction.lanes()[0]);
    let start = through.geometry().centerline().next().unwrap();
    let end = through.geometry().centerline().last().unwrap();
    assert!(
        start.distance(glam::DVec2::new(95.0, 0.0)) < 1e-6,
        "{start}"
    );
    assert!(end.distance(glam::DVec2::new(113.0, 0.0)) < 1e-6, "{end}");
}

/// Steps a scenario `seconds`, its demand and step functions after each step.
fn step_for(scenario: &mut Scenario, seconds: f64) -> Result<(), String> {
    for _ in 0..(seconds * 30.0) as usize {
        scenario.sim.step();
        scenario.demand.iter().for_each(|d| d.borrow_mut().step(&mut scenario.sim));
        scenario.script.step(&mut scenario.sim)?;
    }
    Ok(())
}

#[test]
fn a_script_s_step_functions_run_after_each_step_with_its_simulation() {
    // Traffic of its own making, a car every two seconds where there is room,
    // and one held once it is past 100 m.
    let mut scenario = run(
        r#"
        const net = new Network(Side.Left);
        const road = net.addRoad({
          path: new Path([0, 0]).lineTo([400, 0]),
          speedLimit: kmh(50),
          forward: [{ profile: { offset: 0, left: 1.75, right: 1.75 } }],
        });
        const compiled = compile(net);
        const sim = compiled.simulate();
        let next = 0;
        const spawn = (sim: Simulation) => {
          if (sim.time() < next) return;
          next += 2;
          sim.tryInsert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, 0, 5, 10));
        };
        let held = false;
        const holdOne = (sim: Simulation) => {
          const ahead = sim.vehicles().find((v) => v.s > 100);
          if (!held && ahead) {
            sim.hold(ahead.id);
            held = true;
          }
        };
        run(sim, [spawn, holdOne]);
        "#,
        "steps.ts",
    )
    .unwrap();
    step_for(&mut scenario, 30.0).unwrap();
    let sim = &scenario.sim;
    assert!(sim.vehicles().count() > 5, "{}", sim.vehicles().count());
    // The one held has stopped, past 100 m, and the others queued behind.
    let stopped = sim.vehicles().filter(|(_, v)| v.speed() < 0.1).count();
    assert!(stopped >= 2, "{stopped} stopped");
}

#[test]
fn a_step_function_sets_a_light_and_hands_it_back() {
    let mut scenario = run(
        r#"
        const net = new Network(Side.Left);
        const lane = { profile: { offset: 0, left: 1.75, right: 1.75 } };
        const a = net.addRoad({ path: new Path([0, 0]).lineTo([100, 0]), speedLimit: kmh(50), forward: [lane] });
        const b = net.addRoad({ path: new Path([110, 0]).lineTo([210, 0]), speedLimit: kmh(50), forward: [lane] });
        const x = net.addIntersection([a, b]);
        const [[through]] = x.addLanes(a, [[0]]);
        const m = x.movement([through], { amber: 3, clearance: 2 });
        x.signals([{ green: [m], duration: 10 }]);
        const compiled = compile(net);
        const sim = compiled.simulate();
        const signal = compiled.movement(x, m);
        if (signal === null) throw new Error("no signal");
        // Its one connection's lane through, from `a`'s lane into `b`'s.
        const lanes = compiled.connection(x, through);
        if (lanes === null || compiled.connection(x, through + 1) != null) {
          throw new Error(`lane through ${JSON.stringify(lanes)}`);
        }
        const lights: string[] = [];
        run(sim, [(sim) => {
          const t = sim.time();
          if (t > 5 && t < 6) sim.setLight(signal, "red");
          if (t > 20 && t < 21) sim.releaseLight(signal);
          lights.push(sim.light(signal).light);
          if (t > 29.9 && !(lights.includes("red") && lights[lights.length - 1] === "green")) {
            throw new Error(`lights ${[...new Set(lights)]}`);
          }
        }]);
        "#,
        "lights.ts",
    )
    .unwrap();
    step_for(&mut scenario, 30.0).unwrap();
    // Set red, it was red; handed back, green again, its only phase's.
    let plan = scenario.sim.network().signals().next().expect("a signal plan").0;
    let signal = plan.movement(0);
    assert_eq!(scenario.sim.light(signal).light, traffic_sim::Light::Green);
    assert_eq!(scenario.sim.set_light_of(signal), None);
}

/// A one-lane road through an intersection, its one connection a movement
/// timed by `times`, as a script writes them.
fn timed(times: &str) -> Result<Scenario, String> {
    let source = format!(
        r#"
        const net = new Network(Side.Left);
        const lane = {{ profile: {{ offset: 0, left: 1.75, right: 1.75 }} }};
        const a = net.addRoad({{ path: new Path([0, 0]).lineTo([100, 0]), speedLimit: kmh(50), forward: [lane] }});
        const b = net.addRoad({{ path: new Path([110, 0]).lineTo([210, 0]), speedLimit: kmh(50), forward: [lane] }});
        const x = net.addIntersection([a, b]);
        const [[through]] = x.addLanes(a, [[0]]);
        x.signals([{{ green: [x.movement([through], {times})], duration: 10 }}]);
        const compiled = compile(net);
        const sim = compiled.simulate();
        sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(a, 0, 0, 0));
        run(sim);
        "#
    );
    run(&source, "timed.js")
}

#[test]
fn a_movement_timed_auto_works_out_both_its_times() {
    let plans = |times: &str| {
        let scenario = timed(times).unwrap();
        let plans: Vec<_> = scenario.sim.network().signals().map(|(_, p)| p.clone()).collect();
        plans
    };
    let both = plans(r#"{ amber: "auto", clearance: "auto" }"#);
    assert_eq!(plans(r#""auto""#), both);
    assert_ne!(plans("{ amber: 3, clearance: 2 }"), both);
    // Any other word says what was wanted.
    let error = timed(r#""automatic""#).err().expect("it throws");
    assert!(error.contains("expected `auto`"), "{error}");
}

#[test]
fn a_step_function_that_throws_says_where() {
    let mut scenario = run(
        r#"
        const net = new Network(Side.Left);
        const road = net.addRoad({
          path: new Path([0, 0]).lineTo([100, 0]),
          speedLimit: kmh(50),
          forward: [{ profile: { offset: 0, left: 1.75, right: 1.75 } }],
        });
        const sim = compile(net).simulate();
        run(sim, [(sim) => {
          if (sim.time() > 1) throw new Error("enough");
        }]);
        "#,
        "throws.js",
    )
    .unwrap();
    let error = step_for(&mut scenario, 5.0).unwrap_err();
    assert!(
        error.contains("enough") && error.contains("throws.js"),
        "{error}"
    );
}
