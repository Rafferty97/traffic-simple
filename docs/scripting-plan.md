# Plan: rebuilding `network` alongside scenarios scripted in JS

**Suggestion** throughout, until approved; once a slice is done, what it settled moves into [the design](DESIGN.md) and leaves this plan.

## Goal

The UI loads scenarios written in JS instead of choosing from a fixed set. A script builds a road network, compiles it, inserts vehicles, and runs alongside the simulation, reading it each step and acting on it: inserting and removing vehicles, forcing lane changes, holding vehicles and setting lights. Correctness stays in Rust tests, so translating a script into a Rust test should be mechanical.

The `network` crate is rebuilt at the same time, a feature at a time, each exposed to JS as it is built so its API can be tried out as it is designed. Its API grew by accretion, and is redesigned from scratch; its algorithms, much of them hard won, are carried over.

SUMO's TraCI is the model for scripting: an outside script steps the simulation and reads and changes it through its API. This plan differs in building networks at road level rather than importing them, and in running the script in-process rather than over a socket.

## Principles

- **The JS API is the Rust API.** It has the same operations, names in camelCase where Rust uses snake_case, the same argument types as plain objects, ids as opaque values, and errors thrown where Rust returns `Err`. Nothing exists in JS alone: anything a script needs goes into Rust first.
- **Data crosses as serde.** A JS object is the serde form of the Rust type, so a network a script describes is the new crate's network as JSON, and enums take serde's tagging. The bindings convert through serde, so they hold no mapping of their own, and a script's objects can be pasted into Rust as `serde_json::json!` or rewritten as struct literals. A network can be saved and loaded the same way.
- **New API, old algorithms.** Connector curves, stop lines and their skew, hook turns, and turning control into barriers and the lanes each gives way to are ported from the old crate and cleaned up, not derived afresh.
- **No new dependencies in `sim`.** The JS engine, `rquickjs` (QuickJS), goes in `ui` alone, and so does `oxc`, which strips a script's types when it is written in TypeScript, so editors can check scripts against `scenarios/api.d.ts`; it reprints the script, so its source map takes the positions errors name back to the script.

## The old crate

The current crate moves to `legacy/network`, as `traffic-network-legacy`, and keeps compiling, so its tests and the stress tests keep passing until each slice ports them. Where a slice is meant to compile what the old crate did, a test compiles a network through both and compares what comes out, lanes, links, conflicts and barriers, so a detail lost in porting shows; where a slice changes behaviour on purpose, the comparison is dropped for it. The legacy crate is deleted once nothing uses it.

The UI moves to scripts in the first slice and drops its fixed scenarios then: an older commit has them.

## The old API's rough edges

To settle as the slices reach them:

- **Description or tuning:** the old `Intersection` carries the six fields of `HookGeometry`. Some are geometry the network should state, and some are compiler parameters with defaults that could live apart from it. (`connector_width` went with swept paths, and `far_side_straight` became a lead-in.)
- **`fit_arms` against `compile`:** two entry points, one of which rewrites the description. Set aside with the sweep check (see Set aside).
- **What compiling returns:** parallel `Vec<Vec<…>>`s indexed by road and by connection. Scripts and tests want lookups: a road's lanes and a connection's lane through are built (`lanes`, `connection`); a road end's lanes in and out (the design's Exits and entries) aren't.
- **Ids:** roads, intersections and connections are typed, and errors carry the typed ids, printing their indices.
- **Building a network:** struct literals or builder methods, the same in Rust and JS.
- **One long compile:** `compile.rs` is 1,390 lines, `compile` itself about 500. The new crate compiles in stages: roads, connectors, control into barriers, and render geometry.
- **Who owns scenarios:** the old `scenarios` builds both the UI's scenarios and the tests' fixtures. The UI's become scripts in `scenarios/`, and the tests' move to test support, each written in Rust.

## Slices

Each slice is the Rust API, its serde form, its JS binding, a script to try it with, its render geometry, and its tests ported or written.

1. **The host and roads.** A minimal JS host in the UI: it loads a script from `scenarios/`, named on the command line or picked from a list; the script's `setup` builds and compiles a network and inserts vehicles, and its `step` runs after each simulation step. A script registers its own controls, each configured (a slider, a checkbox, a choice, with its range and default) with a callback for when its value changes. The network: roads with a reference line, lanes and their profiles, joins, so merges and diverges, and the ring and ramps scenarios as scripts. Joins are declared road to road, `join(from, to)`, as the old crate's were, and lanes connect where one ends at another's start; a lane at a join that meets none across it fails to compile, rather than silently ending the network there. Roads are unrelated where they overlap unless they join a road in common or are declared to, and related roads are cut where their lanes start or stop overlapping, so vehicles are placed through what compiling returns, by road, lane and distance along the reference line. **Built:** roads with lanes whose profiles ease between stations, joins, overlaps and cuts, placing vehicles, and the ring, a merge, a zipper, the ramps and a grid whose size, lanes and roads' lengths are sliders, as scripts. Dropped lanes too, with destinations for scripts; and sliders, `slider({ name, min, max, step, value, restart | onChange })`, returning the value to set up with: one that restarts runs the script again with its new value once let go of, and one with `onChange` calls it back as the scenario runs, the script kept running beside it for that and the simulation lent to it for the call. Checkboxes, `checkbox({ name, value, restart | onChange })`, and choices, `choice({ name, options, value, restart | onChange })`, are made the same way, a checkbox's value a boolean and a choice's the name of its option. Merge arrows on dropped lanes later.
2. **Intersections:** connections and lanes through, uncontrolled. **Done:** see [the design](DESIGN.md), Network pipeline, Intersections.
3. **Control,** all of it explicit: shapes, priorities, signs, unprotected turns, signals, turning on red, keep-clear zones and arrows. **Done:** see [the design](DESIGN.md), Network pipeline.
4. **Stop lines and run outs:** skewed road ends, stop lines set back, and run outs. **Done:** see [the design](DESIGN.md), Network pipeline. The stress tests run on the rebuilt network, but for hook turns, which stay on legacy until slice 5, and so do the old crate's other tests worth keeping, but for hook turns' and trams'.
5. **Hook turns and tram tracks.** **Built:** lane use, so tram tracks: see [the design](DESIGN.md), Network pipeline, Lane use. Hook turns are redesigned rather than ported: see Slice 5: hook turns, below.

Beside them, the simulation's API gains what scripts need that Rust callers lack, in Rust first, each bound in JS as it is: lights set and handed back, and functions given to `run` as step plugins, `run(sim, [demand, (sim) => …])`, called after each step, after its demand, with the simulation lent to them. The JS API is declared in `scenarios/api.d.ts`.

- **Events:** a script reads the state each step and finds its own events, as Rust tests do. Subscriptions, as TraCI has, come only if reading proves too slow.

Rust tests keep building their situations in Rust: where one shares a script's network, as the ramps do, it is the script translated by hand.

## Slice 5: hook turns

Hook turns, as in Melbourne (see [the design](DESIGN.md), Intersection control, Hook turns, for what they are), redesigned from the old crate's rather than ported, as `scenarios/hook-geometry.ts` shows their shape. The old crate's single connector moved over late and swung back across the straight-on branch, so car following never counted the turner as diverged, and the traffic going straight on stopped behind it (see [Known issues](known-issues.md)).

**Two lanes through.** Each hook connection is two lanes through, split at the start of its bay:

- **The first leg,** from its lane in's end to the bay's start: the slide over toward the near side. It diverges from the lane in's other connections and is clear of them by its end, so car following keeps their vehicles apart, as at any fork.
- **The second leg,** from the bay's start to its lane out: straight up the bay to where a waiting car's front axle stands, then, as the car crawls forward steering to lock, a tight curve, no tighter than a lane its width folds on, then round the circle that lock steers, centred beside the rear axle, until it touches the centreline of its lane out heading along it, then on along it to the lane out's start. The lock is the least that touches the centreline, at most full lock; where the lane out is nearer than full lock reaches, the turn overshoots it and unwinds back onto it. It is wider on the inside round the circle, by as far as a car's rear axle cuts inside it, its widths set at each vertex. Its crossings of the lane in's other connections, and its merge with the near-side road's traffic going straight on, are the junction's.

`Compiled::connection` gives a hook connection's first leg, as for any connection its lane through; the second is its only successor, so nothing beyond the network crate knows of the split.

**The API.** `hook(turns, { waitFor, bay: { over, from, to } })`, at signals only: `turns` are connections of a movement, as any are; `waitFor` is the movement whose green lets them turn, the near-side road's traffic going straight on into the road turned into; and the bay is `over` toward the near side of the lane in, from `from` to `to` along it from its stop line, `to` the painted line a waiting car's nose stops short of. Its geometry's other constants, a car's wheelbase and overhang, full lock, the crawl and a driver's mean gap to a line, are the compiler's, taking the car preset's.

**Barriers.** The first leg has its movement's signal barrier at its start, as any connection has. The second has `waitFor`'s, on the bay's line, square across the bay; the front axle stands about a front overhang and a driver's gap to a line behind it, where the second leg's tight curve begins, so drivers whose gap to a line differs from the mean crawl a little before turning, or wait a little turned.

**Control, beyond the barriers.**

- **Phases:** the second leg turns on `waitFor`'s green, so the check that no phase makes conflicting movements green takes it with `waitFor`, not with its own movement.
- **Signals giving way to waiting turners** count hook turners waiting at their lines too, their way on from the line being the second leg.

**Compiling fails** where `waitFor` isn't a movement of the intersection, is ever green with a turn's own movement, or has no lane conflicting with its second leg; where the first leg's end overlaps another connection from its lane in, as a bay set over by less than a lane's width would; and where the second leg can't reach its lane out's centreline before the lane out starts.

**The core: conflicts by geometry.** Two lanes of a junction whose outlines overlap are a fork's branches, kept apart by car following, if they start together and only draw apart; they merge if they lead into the same lane; and otherwise they cross. That replaces tracing each lane back to the first of its run and calling branches whatever shares a predecessor there, which would have taken the second leg for a branch of the fork its first leg leaves and missed its crossing of the straight-on connection. Car following's overlaps inside junctions take the same pairs: those that draw apart, not those sharing a predecessor.

**Painting:** a box on the bay, its stop line on the bay's line and its sides back from it, with a turn arrow inside, as the old crate's (`legacy/network/src/render.rs`, `hook_box`); and the lane in's arrow, inferred from the connection as any is.

**Tests,** ported from the old crate's and new:

- A hook turner waits in its bay for `waitFor`'s green, then turns ahead of that road's traffic (the old `hook_turns.rs`).
- A busy hook-turn crossroads never locks up, its queues' invariants holding (the old stress test), and every body stays within the union of its lanes' outlines.
- A car sent to each exit leaves by it (the old `routing.rs`), and trams cross among the cars on their road's lights (the old `trams.rs`).
- A car going straight on passes a hook turner waiting from its own lane in without slowing for it: the old network's known issue.
- Two turners wait in a bay long enough for two, clear of the traffic going straight on.

Then the `hook-turns` scenario as a script, with tram tracks down the middle, and the old crate goes.

**Not yet:** buses, whose longer wheelbase turns a different course from the same bay (a second leg for each class, or one course for the longest, is open); and tram-only movements and tram stops, which the old crate hadn't.

## Set aside

Useful, and not for this phase of work.

- **The sweep check, and fitting by it.** The old crate drove the widest vehicle along every connector, from its front bumper reaching the start to its rear bumper leaving the end, and failed compiling where its body reached a road lane the connector doesn't join, or, past the connector's end while still turning, another connector: there vehicles on that lane can't see it, as they see each other only through their records on lanes. `fit_arms` then set stop lines back and lengthened run outs until it compiled. Without the check, a script can build an intersection where a turner's body overlaps queued vehicles unseen. Brought back, it is feedback, sizing nothing: an error naming the connection, or a warning, that tells a script where to set a stop line back or shape a turn, and fitting, if any, a step a script asks for rather than a second way to compile.

## `demand`

The spawning that scripts, tests and the planned validation harness share, as the design has it. **Built:** flows with their insertion backlog, exposed to JS as `new Demand(seed)`, `demand.flow({ lane, perHour, to })` and `demand.setRate(flow, perHour)`, so a script and its Rust translation spawn the same traffic from the same seed; a script hands its simulation to `run(sim, [demand])`, which makes it the scenario's, with its demand stepped beside it. **Next:** origin–destination shares, target counts and vehicle mixes.
