# Plan: rebuilding `network` alongside scenarios scripted in JS

**Suggestion** throughout, until approved; once a slice is done, what it settled moves into [the design](DESIGN.md) and leaves this plan.

## Goal

The UI loads scenarios written in JS instead of choosing from a fixed set. A script builds a road network, compiles it, inserts vehicles, and runs alongside the simulation, reading it each step and acting on it: inserting and removing vehicles, forcing lane changes, holding vehicles and setting lights. Correctness stays in Rust tests, so translating a script into a Rust test should be mechanical.

The `network` crate is rebuilt at the same time, a feature at a time, each exposed to JS as it is built so its API can be tried out as it is designed. Its API grew by accretion, and is redesigned from scratch; its algorithms, much of them hard won, are carried over.

SUMO's TraCI is the model for scripting: an outside script steps the simulation and reads and changes it through its API. This plan differs in building networks at road level rather than importing them, and in running the script in-process rather than over a socket.

## Principles

- **The JS API is the Rust API.** It has the same operations, names in camelCase where Rust uses snake_case, the same argument types as plain objects, ids as opaque values, and errors thrown where Rust returns `Err`. Nothing exists in JS alone: anything a script needs goes into Rust first.
- **Data crosses as serde.** A JS object is the serde form of the Rust type, so a network a script describes is the new crate's network as JSON, and enums take serde's tagging. The bindings convert through serde, so they hold no mapping of their own, and a script's objects can be pasted into Rust as `serde_json::json!` or rewritten as struct literals. A network can be saved and loaded the same way.
- **New API, old algorithms.** Connector curves, swept paths and `unfold`, arms and fitting them, hook turns, and turning control into barriers and the lanes each gives way to are ported from the old crate and cleaned up, not derived afresh.
- **No new dependencies in `sim`.** The JS engine, `rquickjs` (QuickJS), goes in `ui` alone, and so does `oxc`, which strips a script's types when it is written in TypeScript, so editors can check scripts against `scenarios/api.d.ts`; it reprints the script, so its source map takes the positions errors name back to the script.

## The old crate

The current crate moves to `legacy/network`, as `traffic-network-legacy`, and keeps compiling, so its tests and the stress tests keep passing until each slice ports them. Where a slice is meant to compile what the old crate did, a test compiles a network through both and compares what comes out, lanes, links, conflicts and barriers, so a detail lost in porting shows; where a slice changes behaviour on purpose, the comparison is dropped for it. The legacy crate is deleted once nothing uses it.

The UI moves to scripts in the first slice and drops its fixed scenarios then: an older commit has them.

## The old API's rough edges

To settle as the slices reach them:

- **Description or tuning:** `Intersection` carries `connector_width`, `far_side_straight` and the six fields of `HookGeometry`. Some are geometry the network should state, and some are compiler parameters with defaults that could live apart from it.
- **Turning on red** is set in two places: for the whole network, and per movement.
- **`fit_arms` against `compile`:** two entry points, one of which rewrites the description.
- **What compiling returns:** parallel `Vec<Vec<…>>`s indexed by road and by connection. Scripts and tests want lookups: a road's lanes, a connection's connector, and a road end's lanes in and out (the design's Exits and entries, not built).
- **Ids:** roads are typed, but intersections and connections are bare indices, in errors too.
- **Building a network:** struct literals or builder methods, the same in Rust and JS.
- **Duplicates:** `DrivesOn` against `sim`'s `Side`.
- **One long compile:** `compile.rs` is 1,390 lines, `compile` itself about 500. The new crate compiles in stages: roads, connectors, control into barriers, and render geometry.
- **Who owns scenarios:** the old `scenarios` builds both the UI's scenarios and the tests' fixtures. The UI's become scripts in `scenarios/`, and the tests' move to test support, each written in Rust.

## Slices

Each slice is the Rust API, its serde form, its JS binding, a script to try it with, its render geometry, and its tests ported or written.

1. **The host and roads.** A minimal JS host in the UI: it loads a script from `scenarios/`, named on the command line or picked from a list; the script's `setup` builds and compiles a network and inserts vehicles, and its `step` runs after each simulation step. A script registers its own controls, each configured (a slider, a checkbox, a choice, with its range and default) with a callback for when its value changes. The network: roads with a reference line, lanes and their profiles, joins, so merges and diverges, and the ring and ramps scenarios as scripts. Joins are declared road to road, `join(from, to)`, as the old crate's were, and lanes connect where one ends at another's start; a lane at a join that meets none across it fails to compile, rather than silently ending the network there. Roads are unrelated where they overlap unless they join a road in common or are declared to, and related roads are cut where their lanes start or stop overlapping, so vehicles are placed through what compiling returns, by road, lane and distance along the reference line. **Built:** roads with lanes whose profiles ease between stations, joins, overlaps and cuts, placing vehicles, and the ring, a merge and a zipper as scripts. Dropped lanes too, with destinations for scripts; and sliders, `slider({ name, min, max, step, value, restart | onChange })`, returning the value to set up with: one that restarts runs the script again with its new value once let go of, and one with `onChange` calls it back as the scenario runs, the script kept running beside it for that and the simulation lent to it for the call. Next, the ramps, checkboxes and choices, and merge arrows on dropped lanes later.
2. **Intersections:** connections and connectors, uncontrolled. **Built:** `net.addIntersection(roads)`, each road meeting it at whichever end is clearly the nearer the others'; `intersection.addLanes(from, [[exits], …])`, a list for each of `from`'s lanes coming in, from its kerb lane, of the exits it connects to, the exits being every lane going out, numbered as a driver coming in from `from` sees them, from the kerb side round (driving on the left, from the left-most round clockwise; on the right, from the right-most round anticlockwise), each road's from its kerb lane, `from`'s own U-turns last, so each road of a symmetric intersection connects the same way; each connection a lane through, the legacy quintic from the lane in's end to the lane out's start, its width tapering linearly between theirs, all of them one junction with no barriers, each way from one road into another a road for routing; and the surface drawn as the roads' mouths joined by cubic curbs, edge lines along them and across any gap between a road's lanes at its mouth, as a median's. **Next:** arms. Connectors are shaped by lead-ins and lead-outs (slice 3), not sized by swept path, and nothing is inferred from turn directions but arrows.
3. **Control,** all of it explicit, nothing inferred from turn directions. `addLanes` returns the lanes through it makes, as connection ids in the shape of its input, and the rest name connections:
   - **Shape:** `x.shape(connections, { leadIn, leadOut })`, a straight run at each end of each lane through, 0 by default, the quintic fitted between. No swept paths.
   - **Priority:** `x.priority(connections, level)`, 0 by default, higher going first; `x.sign(connections, "GiveWay" | "Stop")`, a line at each one's start, giving way to every connection of a higher level whose lane through conflicts with its own, and taking turns with those of the same level with a sign; and `x.unprotected(turns, oncoming)`, each turn waiting inside the junction at its first conflict with `oncoming`, giving way to them.
   - **Signals:** `x.movement(connections, { amber, clearance })`, each a number of seconds or `"auto"`, ITE's: amber a second plus the approach's limit over 2 · 3 m/s², clearance the time to cross the movement's longest lane through and a car's length at that limit; and `x.signals([{ green: [movements], duration }, …])`, phases run in turn. Two movements conflict if any of their lanes through do, but for those an `unprotected` turn gives way to; compiling fails if a phase makes two that conflict green.
   - **Drawing:** a line across each lane coming in at its end where its connections have barriers: solid for stop and signal lines (and keep-clear zones, later), dashed for give-way lines. Unprotected turns' waiting lines aren't drawn in the pretty view; the debug view draws every barrier, as it does.
   - **Arrows:** `x.arrows(road, [{ left, straight, right } | null, …])`, explicit, kerb lane first; `x.inferArrows(road, { all })` and `x.inferAllArrows({ all })`, inferred from each lane's connections' angles by the old rule, straight on within 30°. With `all` false, the default, a lane is given an arrow only where its ways differ from the default: straight on for every lane, left too for the left-most and right for the right-most, but for ways no road at the intersection goes.

   **Built:** shape; priority, signs and unprotected turns, with give-way and stop lines drawn, and the `priority` scenario; signals, their lines drawn solid, and the `signals` scenario; and arrows, given and inferred, the crossroads' bays painted with theirs; the `all-way-stop` scenario, stop signs on every connection at one level; `turnOnRed(connections)`, and signals giving way to unprotected turners still waiting inside on movements never green with theirs; and `net.keepClear(road, { from, to, direction })`, `direction` forward, reverse or both, a barrier at the zone's start on each lane going its way, painted as a hatched yellow box, with junctions' lanes kept clear too, as legacy kept them.

   And U-turn arrows: `uTurn` in `Ways`, inferred from a connection back into its own road and never the default, their glyphs composed from the sheet's by its converter, for every mix of ways and either side of the road; arrows' tails are lined up 13 m back from where their lanes come in, and the UI scales the glyphs so the tallest ends 1 m short.
4. **Arms:** stop lines, skew and run outs, and fitting them; then keep-clear zones.
5. **Hook turns and tram tracks.**

Beside them, the simulation's API gains what scripts need that Rust callers lack, in Rust first. **Built:** `set_light` and `release_light`, and in JS `time`, `vehicles`, `tryInsert`, `remove`, `hold`, `release`, `capSpeed`, `changeLane`, `light`, `setLight` and `releaseLight`, with `compiled.movement(intersection, movement)` for a movement's id in the simulation; and functions given to `run` as step plugins, `run(sim, [demand, (sim) => …])`, called after each step, after its demand, with the simulation lent to them, a restart running the script again so their own state starts over.

- **Setting a light:** hold a movement at a light, and hand it back to its plan. Nothing sets a light from outside today; slice 3 needs it.
- **Events:** a script reads the state each step and finds its own events, as Rust tests do. Subscriptions, as TraCI has, come only if reading proves too slow.

The translation rules, JS form beside Rust form, are written down as a short table once slice 1 settles them, here and then in the design. Rust tests keep building their situations in Rust: where one shares a script's network, it is the script translated by those rules.

## `demand`

The spawning that scripts, tests and the planned validation harness share, as the design has it. **Built:** flows with their insertion backlog, exposed to JS as `new Demand(seed)`, `demand.flow({ lane, perHour, to })` and `demand.setRate(flow, perHour)`, so a script and its Rust translation spawn the same traffic from the same seed; a script hands its simulation to `run(sim, [demand])`, which makes it the scenario's, with its demand stepped beside it. **Next:** origin–destination shares, target counts and vehicle mixes; and JS functions as plugins, stepped beside the simulation as demand is, the per-step hook above, now that the script's runtime is kept alive while the scenario runs, for its controls.
