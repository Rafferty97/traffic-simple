# Traffic Simulator — Design

How the simulator works: its architecture, the invariants it keeps and the algorithms it chooses, with why. The details live in the code, as code and comments, and its tests. Each model has its own doc, linked from Models below, and multi-lane car following has [its own](multilane-car-following.md). Keep it current, changing it in the same commit as the code it describes, and ask Alexander before changing its goals.

## Goals

The goal is city and freeway traffic that looks realistic at 60 fps, built as simply and fast as possible. Where visual realism and aggregate accuracy conflict, realism wins.

- Believable motion through lane changes, merges, diverges and junctions, including hook turns
- Trams, as in Melbourne: on tracks in the road or on their own, stopping at their stops, with cars stopping behind a tram at a stop in the road
- Intersections controlled as real ones are: signals, give-way and stop signs, all-way stops and keep-clear zones, with turning traffic giving way as drivers do
- Vehicles that find their way to destinations, changing lanes in good time
- 60 fps rendering with a simple, fast core: a step for 10,000 vehicles well inside a frame
- Traffic flow that doesn't break down in ways real traffic wouldn't
- Algorithms made visible in a debug view

**Non-goals**

- Calibrated aggregate outputs for policy work (SUMO and VISSIM already do this)
- Building networks from real-world data: networks are hand-crafted or procedural
- Demand modelling inside the core simulation
- Pedestrians, cyclists, passengers and parking
- Optimising signals: plans are fixed-time, with actuated control left to a module boundary
- Preventing gridlock: it is allowed, and fun to watch

**Conventions**

- "Swappable" means a clean module boundary, replaced by editing the module, not by traits or runtime dispatch.
- Where it can, the simulation follows established technique (SUMO, IDM and LMRS literature, game-engine practice). Its deliberate departures are marked **Off the beaten path**: a rear axle trailing in world space, how vehicles find their leaders across lanes, the junction backstop and merges.
- Known limitations, open questions and possible improvements are collected in [Known issues](known-issues.md); step times in [Performance](performance.md).

## Workspace and crates

One Rust workspace. The simulation crate depends on nothing else in the workspace; everything else depends on it.

| Crate                     | Owns                                                                                                      | Depends on       |
| ------------------------- | --------------------------------------------------------------------------------------------------------- | ---------------- |
| `sim`                     | Simulation state, models, update pipeline, public API, and the `SimNetwork` type it consumes             | —                |
| `network`                 | Road-level network format; compiles it to a `SimNetwork` and to render geometry | `sim`            |
| `ui`                      | egui app with a pretty view and a debug view                                                              | `sim`, `network`, `demand` |
| `demand`                  | Flows into the network, kept outside the core | `sim`            |

`sim` defines `SimNetwork` and `network` produces it, so the dependency graph is one-way and the core never sees authoring concepts like multi-lane roads.

Inside `sim`, the core is grouped by what each part does: `simulation`, the `Simulation`, its state and the whole update pipeline (`simulation::step`); `network`, the static world, its lanes, links, barriers, signal plans and junctions; `motion`, moving one vehicle along its course; `following`, multi-lane car following; `query`, the other searches of the traffic, such as for a follower; and `barrier`, `junction` and `merge`, the core's mechanisms for ordering vehicles. The models are apart from it, each replaced by editing it: `acceleration`, `lane_change`, `gap_acceptance`, `routing`, `signal` and `driver` (see Models).

## Network pipeline

The `network` crate describes networks at road level, as OpenDRIVE and SUMO's edges, lanes and connections do, and compiles one description into two products: a `SimNetwork` of bare lanes for the simulation, and render geometry for the UI. That is how people think about roads, and it keeps the simulation free of road concepts. Networks are hand-built or procedural; real-world import is a non-goal.

- **Source of truth:** a `Network`, built in Rust, as tests build theirs, or by a scenario's TypeScript or JavaScript through an API that is the Rust API: the same operations, names in camelCase, every value crossing as its serde form. Nothing exists in JavaScript alone, so translating a script into a Rust test is mechanical.
- **Roads:** a reference line of pieces (lines, arcs and cubic Béziers), and lanes beside it, forward or reverse, each with a profile of stations along the line between which its offset and half-widths ease by smoothstep, as OpenDRIVE gives lane widths as functions of `s`. Every lane runs its road's whole length: a change in how many lanes there are is another road. Ends may be skewed.
- **Sampling** is by tolerance, not fixed spacing, at most 1 cm of sagitta per vertex, so wherever a road is cut leaves no sliver. A road's lanes are offset from one sampled reference polyline by its miters, so lanes side by side start and end square across the road and meet the next road's exactly.
- **Precision:** points and widths are kept as computed. Two points under 2 mm apart are the same point (`SAME_POINT`): that is how lane ends are matched and how close two vertices may be, with no other tolerance anywhere.
- **Relationships compiled:** lanes of a road running the same way with touching edges are neighbours, each saying whether vehicles may change into the other, as SUMO's `changeLeft` and `changeRight` do. Each lane says which vehicle classes may use it, as SUMO's `allow` does; tram tracks are lanes like any other. Lanes meet across joins wherever one ends where another starts, merging and diverging with nothing declared, and compilation fails where a lane at a join meets nothing. Each way of each road, and each way through an intersection, is one `RoadId` for routing, as SUMO routes by edges. Roads faster than a network-wide limit are marked for keeping to the side drivers drive on. A dropped lane's taper is a road of its own costing 10 s more, so drivers bound somewhere leave it early, as SUMO's do a lane whose way on is worse.
- **Roads on the same ground** are unrelated where they overlap, as at different grades, as in SUMO and OpenDRIVE, unless they join a road in common or are declared to overlap. Related roads are cut square across a quarter metre before their lanes start to overlap and after they stop, so a merge's lanes start about where they come together and a fork's end where they part, and the simulation is told which lanes may overlap.
- **Intersections:** connections are given lane by lane, exits numbered from the kerb round, so a symmetric intersection is described the same way from each road. Each becomes a lane through: straight on for an optional lead-in, a quintic Bézier with no curvature at either end, then straight on for an optional lead-out, its width running from its lane in's to its lane out's and its limit the lower of the two roads'. Lanes through are not sized by swept path: barriers and the junction measure bodies by their corners within their lanes, so a script must shape a tight turn wide or gentle enough that bodies stay within them (see [Known issues](known-issues.md)). A stop line may be set back from a road's end, the stretch beyond becoming the start of the lanes through, so a body sweeping across it as it turns is in the junction where its conflicts are found. An intersection's lanes through are one junction.
- **Control** is explicit, by connection: priority levels, give-way and stop signs, unprotected turns waiting inside for gaps, signal movements and fixed-time phases with ITE's amber and clearance times when asked for, turning on red, Melbourne's hook turns and keep-clear zones. Nothing is inferred from roads or turn directions, as SUMO's netconvert infers right of way and signal logic: a hand-built or procedural network can say what it means, and the old crate's inference was hard to follow and get right. Compilation works out each barrier's set of lanes to give way to, so the simulation derives nothing at runtime, and refuses contradictions, such as a phase making two conflicting movements green.
- **Placing vehicles:** compilation returns a `Compiled` network saying which simulation lanes each road lane became and places a vehicle on a road lane by distance along its reference line, as OpenDRIVE measures positions.
- **Render output:** road and intersection surfaces, lane markings, stop and give-way lines, turn arrows, hook-turn boxes, rails and keep-clear zones. The rules, such as where dashes break and where a marking stops at a road on the same ground, live in `network::render`, and the arrows' glyphs, converted once from `ui/assets/lane-glyphs.svg` to triangles, in `ui/src/glyphs.rs`.

Generating junction geometry is the hardest part of this crate. SUMO's netconvert is largely heuristics for it; explicit, procedural networks keep it tractable.

## Lane model and geometry

The simulation has no roads, only lanes. Lanes may overlap, merge, diverge or cross, and lane changes may be permitted between them.

- **Geometry:** each lane is a polyline with arc length `s` and lateral offset `t`, with left and right half-widths at each vertex varying linearly between, so a lane can taper and its centreline needn't be centred, as OpenDRIVE gives lane width as a function of `s`. Projecting into lane coordinates starts from a hint, the last result, so it is close to O(1) for a vehicle that has moved a little. Each lane keeps an upper bound on how sharply vehicles following it turn, exact along its straight runs, which the pass check allows for. Geometry serializes as it is held and reads back exactly.
- **Relationships:** successors and predecessors, in order from left to right; at most one neighbour each side, with permission per direction, since a change may be allowed one way only; and overlaps, found when the simulation is built, between lanes that may overlap: those sharing a predecessor or a successor, and those the network declares. Any other lanes are unrelated wherever they overlap, as roads at different grades are in SUMO and OpenDRIVE.
- **Lane sections:** neighbours run side by side as a SUMO edge's lanes or an OpenDRIVE lane section's do: each neighbour link holds the stretch over which the two are beside each other, square across both at either end, so the neighbour of a lane's successor is the successor of its neighbour, and a vehicle can map its path to the lanes beside it. `SimNetwork::validate` checks this.
- **Barriers:** each lane has its barriers, sorted by `s`, each with the lanes it gives way to.

**Off the beaten path:** SUMO, VISSIM and Aimsun treat lane position as the source of truth and derive world position from it. Here the truth is half each: a vehicle's front axle is placed by how far along its path it is, in lane coordinates, and its rear axle trails it in world space, since where it is depends on the course the front has taken, not only on where the front is now. The front holds its lane's line exactly, so a body's sweep is known in advance, and the rear cuts inside a bend as a car's does.

## Simulation state and data layout

All vehicles live in one global `SlotMap`, an array of structs holding what the core needs: pose, speed, acceleration, path, commitment to barriers, lane-change intent and progress, and static attributes. Each model owns its per-vehicle state in a `SecondaryMap` that only it reads or writes, told when vehicles are inserted and removed and asked through methods for what the core needs, so the boundary between model and core is in the data too.

The state is one struct, `SimState`, holding everything that can't be rebuilt from the rest: exactly what a freeze frame saves. What can be rebuilt, such as lane overlaps, merges and route tables, is derived when a simulation is built or restored, and kept apart. A restored simulation continues bit for bit.

- **Paths:** each vehicle knows the lanes it will take for 15 s ahead at their speed limits, however slow it is going, so merges and junctions ahead know of it; a path ending in a junction is extended until it is out.
- **Occupancy:** each lane keeps its occupant records sorted by `s`: `(vehicle, projection hint, classification, age)`, the hint the lane coordinates of the vehicle's rearmost corner. A vehicle has a record on every lane its body is on, the general form of SUMO's shadow lanes, and the only copy of where it is along a lane is in its records, so lists and vehicles can't drift apart and searches never touch the `SlotMap`. Records are re-projected every step and re-sorted by insertion sort, linear on nearly sorted input. A vehicle indicating a lane change has a ghost record on its target lane.
- **Leaving:** a vehicle leaves the network when its rear axle passes the end of a lane with no successors, and is removed at the end of the step's motion.

## Timesteps and update pipeline

The simulation steps by a fixed time, 1/30 s by default, and knows of no other: fitting steps into frames and drawing between them are the caller's, as "Fix Your Timestep" leaves them to the game loop.

| Rate | Runs |
| --- | --- |
| Every `macro_step` steps (3: 10 Hz) | Junction queues; lane-change decisions; the longitudinal model, with barrier decisions |
| Every step | Motion, occupancy, barriers passed; signal controllers |

Each update flows from state to decisions, computed from a read-only view of the state, so they could run per vehicle in parallel, then applies them.

The UI takes as many steps each frame as fit the time it has reached and draws vehicles between their last two poses, a step behind, so they don't jump when frames and steps don't line up.

## Vehicle kinematics

Vehicles move by a kinematic bicycle model driven by where the front axle goes rather than by a steering angle, as the 2022 prototype did: the front axle is placed on the vehicle's course each step, and the rear axle trails it, as a car's rear wheels follow its front wheels.

- **Course:** the lane it follows, or during a lane change an offset from it along a quintic, with each corner of the lanes' polylines rounded by a quadratic Bézier so its direction never jumps. Junction connectors are quintics, so turns ease in.
- **Trailing:** the rear axle can't slide sideways, so it traces the tractrix of the front axle's path, cutting inside a bend as road design's swept paths have it, integrated to second order with one square root a step. The heading is a unit vector, so moving needs no trigonometry.
- **Steering** is neither stored nor limited: lane changes are planned no tighter than a car turns, and connectors are shaped by the network. Outside a lane change a body's sweep is deterministic, so classification predicts a vehicle's course exactly as it will move, and nothing checks it at runtime.

## Models

The models are apart from the core, each behind a module boundary and replaced by editing it, each owning its per-vehicle state, and each with its own doc:

- [**Longitudinal model**](models/longitudinal.md): IDM+ (Schakel, van Arem and Netten, 2010), with the Improved IDM above the desired speed, LMRS's relaxation after a lane change, acceleration noise, finishing a stop, and slowing for lower limits, bends and congested lanes beside. Every acceleration is the running minimum of its terms.
- [**Lane-change model**](models/lane-change.md): LMRS (Schakel, Knoop and van Arem, 2012), with relaxation, synchronisation and cooperation. It searches nothing itself: a driver's intent asks for a gap, the core measures it, and the model judges it.
- [**Gap acceptance**](models/gap-acceptance.md): when the head at a barrier commits, from the light, gaps in priority traffic as SUMO judges them from foes' arrival times, impatience, room beyond and arrival order.
- [**Routing**](models/routing.md): random choices at forks, or routes to destinations by Dijkstra's algorithm backward over the lanes, with the lane changes each needs.
- [**Signals**](models/signals.md): fixed-time plans.
- [**Driver model**](models/driver.md): each driver's traits and the state they vary with.

## Lane changes

How vehicles keep apart while they change lanes, merge and diverge, and when one may pass another, is [Multi-lane car following](multilane-car-following.md)'s. How drivers decide is the [lane-change model's](models/lane-change.md). The mechanics:

- **Where:** only into a neighbour the network permits changing into, and only where the whole body would be in the new lane before the lanes beside run out. No change starts in a junction or runs into one, as SUMO allows none on internal lanes: one that did could stop a vehicle at a conflict partway across, its search of its old lane waiting on a vehicle that waits on it.
- **The decision is a jump:** the lane a vehicle follows switches to the target at once, its ghost there becoming its record. Its pose doesn't move: its front axle follows a quintic from where it is, heading its way, onto the new lane's centreline, so steering eases in and out, as automated vehicles' path planners have it, taking about 4 s at speed and no tighter than a car turns.
- **Old side:** while it straddles its old lane, a vehicle runs a second leader search there, so it doesn't run into its old leader, and joins its old lane's successors if it advances, so followers there see it.
- **Searching back** for a follower goes back through a lane's occupants, then into the lanes leading in, only where some vehicle's path through reaches the lane, as SUMO and Treiber's MOBIL find the follower on a target lane. The leader search ahead and the follower search behind split each lane at the vehicle's rear, so a vehicle alongside is one or the other and refuses the change: nobody slips between.
- **`change_lane`** executes a change with no safety check: the execute half of the lane-change model's decisions, and a testing hook.

## Conflicts, merging and junctions

Lanes that cross or merge inside an intersection are grouped into a junction, at most one each. A junction keeps apart vehicles that can no longer stop comfortably, and decides which of two goes first once either can no longer give way to the other; when vehicles go before then is for barriers (see Barriers and signals), which defer to it.

- **Conflicts:** for each ordered pair of its lanes, a junction stores whether they conflict, merging or crossing, and the overlapping stretch of each, in a dense table. Lanes leading into one lane merge. Any other pair whose outlines overlap crosses, unless they are one after the other, neighbours, or a fork's branches, overlapping only from where both start until they part, since multi-lane car following keeps those apart: told by geometry, found by clipping the lanes' outlines segment by segment (Sutherland–Hodgman). A crossing's ends slant across each lane as a skewed line does, fitted conservatively to the other lane's outline.
- **Bodies against conflicts:** a vehicle reaches a conflict when one of its front corners does, and clears it when both rear corners are past its end, measured as barriers measure them. Everywhere the junction measures a vehicle against a conflict, it measures so.
- **The queue:** each junction keeps one queue, part of the state: the vehicles that could no longer stop comfortably short of their first conflict when they joined, in an order. Two queued vehicles whose ways through conflict are a **pair**. A pair is **decided** once either can no longer give way to the other comfortably: the term the junction would give it for the other brakes it harder than comfortably, or its front is already in their conflict. A vehicle held short of the conflict by a barrier it hasn't committed to will stop there, so needs no braking. Of a decided pair, the lower gives way to the higher; until a pair is decided, the order is only a tiebreak, so crossing streams aren't slowed by order alone.

**Queue invariants.** A junction can't deadlock on its own, so long as two things hold, since then the vehicle at the top of its queue can always move:

1. The order agrees with every decided pair and with every vehicle following another, so it is a topological order of those and holds no cycle.
2. No vehicle has entered a conflict with one above it that hasn't cleared it, but where a light held the one above short of it (see Held by a light).

Barriers defer to the order, so they can't close a cycle through it: a gap check passes over a vehicle the order puts after its own, and everyone behind it, and goes only behind one that can no longer give way to it; room beyond counts a body only on its own way. Where a barrier waits on a vehicle it isn't yet decided with, the pair is decided once either reaches its point of no return, which rests on a turner's waiting line coming before its first conflict with the traffic it gives way to. The stress tests (`network/tests/stress.rs`) check both invariants, and that no two bodies overlap, through hundreds of busy intersections and grids; gridlock, a queue backing up from beyond, is allowed and counted.

- **Arriving and joining:** a vehicle arrives at a junction once it is on its way there and has committed to every barrier before it, so one waiting at a red light or a stop sign isn't approaching. Each macro step, the junction scans back from each conflict along the lanes approached, and a vehicle joins at the bottom once its front is past the conflict's start or it can no longer stop comfortably before it, judged by the term the junction would give it, not by its stopping distance, which leaves out the standstill gap and headway the term keeps. The scan stops at the first vehicle that can still stop, so nobody joins above a vehicle ahead of it that might still go in.
- **Ordering:** each macro step, a vehicle that needs clearly more braking (0.5 m/s²) to give way to one above it than that one needs to give way to it is lifted above it, with whatever must stay below it, by Pearce and Kelly's dynamic topological sort (2006), unless that closes a cycle. So the order settles into the order vehicles must go through their conflicts.
- **Staying:** a vehicle stays queued until it is through. Two things take vehicles out early. A lane change takes the changer and every queued vehicle now behind it on its way in, to be queued again in order, since it can put a queued vehicle behind one not yet queued; none of them has entered a conflict, as no change runs into a junction. And as a signal phase begins, vehicles a light holds short of their first conflict leave, and every vehicle still queued is **clearing**: none not clearing is lifted above one that is, so the traffic a phase lets in gives way to vehicles already inside, as drivers do.
- **Held by a light:** a conflict that a light holds either of two queued vehicles short of doesn't count between them, so the other may use it. Should it still be in the conflict as the light changes, the vehicle above gives way to it, against the order. That only arises at a hook turn's bay, the one place a light holds queued vehicles inside a junction, so there, and only there, the queue doesn't rule out deadlock (see [Known issues](known-issues.md)).
- **Keeping apart:** each longitudinal update, a queued vehicle takes a term from each vehicle above it that it is decided with, for each conflict between them that it hasn't cleared: the gentlest of three ways of keeping out of its way, each safe on its own. **Stopping short** of the conflict; **following its progress**, a virtual vehicle as far past the conflict's start as the other's rear is past its end, so crossing streams roll through one behind another (virtual vehicle mapping, Uno et al., 1999); and **following it**, while it moves the same general way. The same terms decide pairs, so whether a vehicle can still give way is judged as it would give way. Between comfortable braking and `SAFE_BRAKING` lies the margin for two deciding at once or one a macro step late.
- **Waiting inside:** a turner waiting for a gap waits in the queue at its line partway along its connector. Its barrier holds it before the traffic it gives way to, so it decides no pairs with that traffic while it waits.
- **One place per vehicle:** splitting a vehicle into an entry for each stretch of its way, handed over at each barrier, was tried (commit `6d3a1e6`) and locked up; it is not to be reconsidered.
- **Cost:** O(q²) pairs per junction at 10 Hz, for at most tens queued.

**Off the beaten path:** SUMO resolves junctions per link, from foe matrices and each vehicle's announced arrival time, with no global order. One order per junction, deciding which of two goes first only once one can no longer give way, and kept free of cycles, is closer to the precedence orders of multi-robot coordination on fixed paths (Pecora and others), which revise precedence online to avoid deadlock, and to Dresner and Stone's AIM reservations and A/B Street's intersection queues.

## Merges

Where lanes outside junctions that were apart start to overlap, as at a lane drop or where two roads' lanes meet one, a merge orders the vehicles approaching and opens gaps between them before they meet. Inside the merge, vehicles keep apart by following each other, which keeps them from colliding but not from arriving side by side and braking hard: a merge's only job is to stop that. Merges are kept apart from junctions: a junction orders vehicles once they can no longer stop and forbids lane changes; a merge orders them early and lets them change lanes on the way in.

- **Which lanes:** lanes outside junctions that start to overlap with no predecessor in common, derived when the simulation is built. Their lanes must start about where they come together, as the network's cuts make them: lanes curving in from tens of metres apart locked up, each vehicle's record projected across the other lane landing well ahead of it.
- **The order** is by each vehicle's distance to the merge point, nearest first, worked out afresh each update by marching back along the lanes leading in at once, as the merge step of a merge sort does, so nothing is stored. Ordering by estimated arrival, as SUMO's zipper junctions do, was rejected: a fast vehicle could come before a slow one well ahead of it and brake hard to fall in behind, and a stopped vehicle never arrives, so a queue locked up. By distance, a fast vehicle gives way to a slower one just ahead, gently, as drivers do.
- **The term:** each vehicle follows the one before it in the order by IDM, as a virtual vehicle on its own lane as far from the merge point (Uno et al., 1999), with slack that lets it be level at first and shrinks to nothing at the merge point, so gaps open gradually and queues go through by turns. It never brakes harder than comfortably: before the merge point the lanes are apart.
- **Changing lanes into a merge** finds its gap among every lane merging there, as one lane, by distance to the merge point, so a vehicle changing in level with one on a lane easing in doesn't reach the merge level with it.

**Off the beaten path:** Treiber's simulator treats an on-ramp as mandatory MOBIL lane changes. Ordering by distance and following a virtual leader is the usual pairing in cooperative merging (Uno et al., 1999); the shrinking slack is this simulator's own.

## Barriers and signals

Stop lines, give-way lines, signals and the starts of keep-clear zones are all barriers: a line slanting across a lane, at `s` on its centreline and `s + k·t` at `t` to the side, as a skewed stop line is, fitted conservatively from a line in world space. A vehicle has reached a barrier once one of its front corners has, and its gap to it is how much further its leading corner can go along the lane, so a narrow vehicle stops closer to a skewed line than a wide one, and a turner swinging round to its waiting line keeps its body off the oncoming lane. An unprotected turn's waiting barrier is its conflict's start, so barrier and junction agree exactly. It relies on bodies staying within their lanes.

**Off the beaten path:** SUMO and VISSIM stop vehicles by their front's distance along the lane; here bodies are real in world space, so their corners are what reach a line.

A vehicle treats the first barrier on its path it hasn't committed to as a stationary leader at the line, with its driver's gap to lines, drawn afresh for each barrier, as its minimum gap, until it commits to crossing; from then on the barrier isn't there for it. This is how Treiber's simulator treats a red light, and how SUMO's link states hold vehicles at a junction.

- **Commitment** is a count of the barriers ahead of its rear axle it has committed to, in path order, so it may be committed to several at once, such as a stop line and a waiting point just beyond. Passing one takes one off; a lane change or a new path wipes it.
- **Only the head decides:** the leader search finds barriers as it finds leaders, and a leader before one that hasn't committed to it shields it, since that leader will stop there. So the head for a barrier is the first vehicle on its way not committed to it, with no queue stored. The search stops at the first barrier the vehicle hasn't committed to, unless it may pass for now, a green light or a keep-clear zone. Past one it stops at, it still sees vehicles within its minimum gap of the line, as SUMO takes the lower of its safe speeds for a leader beyond a link and for the link's stop line, so a vehicle at rest behind one just past the line doesn't creep up to the line as the light turns red.
- **When it commits** is the [gap-acceptance model's](models/gap-acceptance.md), for the head's barrier alone: commit, pass for now, yield to a vehicle, or stop, which the core carries out.
- **Coming to rest** at a give-way or stop line, or a red light it may turn on, is recorded with its step: a stop line needs it before a vehicle may take a gap, vehicles of equal priority take turns by it, and it tells how long a driver has waited. A vehicle at rest short of the line by less than the room it needs to move off has arrived, or it would never take its gap.
- **Release:** a committed vehicle slowed short of a barrier may no longer need to go, and decides afresh: at a red light once it could still stop safely before the line, and at a give-way or stop line or a keep-clear zone once it has come to rest, since the gap it took is stale.

**Signals** run fixed-time plans (see [Signals](models/signals.md)); the movements' lights are one flat array in the state, which signal barriers read.

## Demand

The `demand` crate places vehicles in the simulation and gives them routes, through the external API; the core knows nothing of it. A `Demand` is stepped beside the simulation, once after each of its fixed steps (`sim.step(); demand.step(&mut sim)`), by whatever runs it: the UI or a test. Cloned, it starts again from where it was, so the UI restarts it with the simulation.

- **Flows:** a flow per entry lane, in vehicles per hour, with exponential headways (Poisson arrivals) from a seeded generator, its own for each flow, as SUMO's flows can have, each vehicle bound for a destination or going at random at forks. Each is placed with its rear bumper at the lane's start, at its driver's desired speed, which `try_insert` caps at its leader's, as SUMO's `departSpeed="desired"`, at most one an entry a step. A vehicle that finds no room waits, in order, at its entry, and is inserted with `try_insert` as soon as there is room, so demand above capacity queues outside the network rather than vanishing, as SUMO's insertion backlog does.
- **Vehicle mix:** each vehicle's class drawn from a mix, then its driver from distributions: a speed factor normal with mean 1 and deviation 0.05, clamped to 0.85–1.15, so nearly every driver on a 50 km/h road wants 45 to 55 km/h: narrower than SUMO's default deviation of 0.1, which spreads them from 40 to 60; assertiveness a uniform number cubed; courtesy uniform from 0 to 2 m/s² and politeness from 0 to 0.4, about the defaults; and its gap to lines about 1 m. Each driver's seed, and a random route's, is drawn too.
- Scripts give a simulation demand and hand both to `run` (see UI). Demand's generators aren't part of the simulation's state, so a snapshot holds no demand, and a replay records the vehicles inserted, not how they were drawn.

## Vehicle classes

Each vehicle has a class, a small enum: car, truck, bus or tram. A class restricts which lanes the vehicle may use, as SUMO's vehicle classes and lane permissions do, says whether it runs on rails, and has a `VehicleSpec` preset, its dimensions and driver parameters from published defaults (OpenTrafficSim's and SUMO's for those vehicle types).

- **Lane use:** each lane has a set of classes allowed on it, a bitmask. A vehicle's path only takes lanes its class may use, its route chooses only among them, and it changes lanes only into them; `try_insert` refuses a lane its class may not use. Classes change nothing else: the leader and follower searches, merges and junctions see every vehicle on a lane, allowed or not, since every body is in the way.
- **Rails** are the class's (`VehicleClass::gauge`): a class on rails has a gauge, between its rails' inner faces, and a vehicle of it has its rear axle, its rear bogie, on its track a wheelbase behind its front, rather than trailing it, and never changes lanes. Its body is a rigid rectangle between its bogies, as a single-bodied tram's is, its middle cutting inside a curve and its ends swinging outside it. A tram is on rails, on standard gauge, 1.435 m, as Melbourne's are; so a lane a class on rails may use carries its rails, which the pretty view draws. A vehicle articulated on wheels and one on rails would be classes of their own.
- **Trams** run on tram tracks, lanes only trams may use or shared with general traffic, and never change lanes, being on rails. The preset is a Melbourne Z3, a single body 16.64 m long and 2.67 m wide, its bogie centres 8.5 m apart.

## External API

Demand lives outside the `sim` crate. A caller, a test or a scenario's script, reads the state each step and finds its own events in it, as SUMO's TraCI clients do; subscriptions, as TraCI has, come only if reading proves too slow. The simulation exposes:

- **Making and stepping:** `Simulation::new` or `with_config`, `step`, `time`; and `step_debug`, which steps the same way and appends what the algorithms did to a buffer the caller owns (see Debug instrumentation).
- **Inserting:** `insert(vehicle, driver, at)` places a vehicle, with its driver (see [the driver model](models/driver.md)), on a lane's centreline with no checks, for tests and scripted setups. `try_insert` refuses when there is no safe room: when the new vehicle would overlap another, or it or its new follower would have to brake harder than `SAFE_BRAKING` because of the other; its speed is capped at its new leader's. Its leader and follower come from the same two searches a lane change uses, split at its rear.
- **Destinations:** `add_destination` registers a set of lanes and returns its id, for a route to it (`Route::to`), working out its route tables then; `time_to` reads the table for a class, the time from a lane's start and the lane changes it needs.
- **Reading:** a vehicle by key, every vehicle, each lane's occupants, each junction's queue and the lanes it is approached along, the network, each signal movement's light (`light`) and each vehicle's commitment. `vehicle_at` picks the vehicle nearest a point, within a tolerance, by a linear scan.
- **Changing:** `remove`, which queues a vehicle for removal, carried out first thing in the next step, as vehicles leaving the network are removed; `change_lane`; `cap_speed`, under which a vehicle brakes at `SAFE_BRAKING` while above the cap and eases up to it from below, `hold` (a cap of 0) and `release`; and `set_light`, which holds a signal movement at a light until `release_light` hands it back to its plan (see [Signals](models/signals.md)). Capped vehicles are kept in a short list, not as a field on every vehicle, and the cap is one more acceleration term.
- **Snapshot and restore** the whole state, network included, to save and load a simulation: `state` lends the `SimState`, to clone or, with the `serde` feature, serialize, and `restore` builds a simulation from one. A restored simulation continues bit for bit until it inserts a vehicle into a slot freed before the snapshot: `SlotMap` rebuilds its free list in index order, so that vehicle's id, and the update order after it, can differ.
- **Heterogeneity** comes from inserting vehicles with varied attributes and drivers with varied traits, each driver with a seed for its own generator. Distributions are the caller's concern, not the core's.

## Debug instrumentation

Algorithms report what they are doing through a debug sink that costs nothing when debug output is off. Inside the simulation, the update pipeline is generic over a crate-private `DebugSink`, passed down to each algorithm, and events are passed as closures, `sink.record(|| …)`, so with the zero-sized no-op sink they compile away entirely. `Simulation` itself isn't generic: `step` runs the pipeline with the no-op sink, and `step_debug` with one that appends each event to a `Vec<DebugEvent>` the caller owns, so it is reused rather than allocated each frame. Both versions of the pipeline are compiled in the `sim` crate. A feature flag would have needed a separate build for debugging.

The debug view shows what the simulation actually used, never a recomputation. Events are grouped by the update that produces them, and the caller applies them in order to what it keeps:

- **Resets:** each update first records a reset for its group, "recompute accelerations" and "recompute motion" for everyone, and "recompute decision" per vehicle, which clears that group's earlier events; a removed vehicle's events go with a "vehicle removed" event, recorded when the removal is carried out, in a step. The UI applies a frame's events once its steps return, so it always shows the last complete set of each group.
- **Acceleration terms:** each term is its own event, the free-road term and each leader, junction, merge, cap and barrier term, and each term a model adds, which the model names, as the lane-change model names synchronising and making room, so the debug view needs to know nothing of the model. Every input to the acceleration is recorded, so the binding term is the one equal to the vehicle's acceleration, and one whose terms don't reach it shows an event is missing.
- **Also recorded:** where each front axle was placed, passing checks, with the follower's predicted pose, the other vehicle's nearer rear corner and the gap between them, and what each model weighed up for a vehicle, such as each side the lane-change model weighed up a change to, which a model describes as named fields, numbers, flags, text or nothing, so the debug view shows them knowing nothing of the model. Each barrier decision, with the gap to the line and what the vehicle did: committed, passed for now, or held, with its term, and the vehicle it gives way to if it is held for one: the first with priority it found no gap before or behind, or one already in the junction it gives way to.

## UI

The `ui` crate renders the simulation with egui's painter and offers two views.

- **Pretty view:** road and junction surfaces, the selected vehicle's path over them, a thick dashed line along the lanes it knows it will take, its dashes flowing slowly the way it goes, lane markings, stop lines and turn arrows from the render geometry, rails over them along every lane a class on rails may use, through intersections too, from the simulation's lanes, vehicles as oriented shapes drawn between steps, and indicators. Each signal barrier's lane is drawn from the barrier on in its movement's light's colour while green or amber, and left out while red, as the old prototype's visualiser drew them; a far-side turn goes on through the junction in white from its give-way line, open but giving way; and keep-clear zones as yellow hatched boxes.
- **Debug view:** layers for the selected vehicle's path, under everything else, lane outlines (with a tick 0.5 m in from each side at their ends, so ticks of lanes meeting end to end coincide), centrelines, s ticks, neighbours, occupants, vehicles with their axles, lane-change paths, leaders and merge orders, passing checks, barriers as the slanted lines vehicles stop for, from lane edge to lane edge, in their lights' colours. Clicking a vehicle opens its inspector, in the side panel's entity tab, with its state, vehicles named by their slot's index alone, each vehicle it gives way to or its acceleration terms name in its own colour, as both views then draw it, with every other vehicle white, what its models last weighed up, a table for each model with a row for each field, its acceleration terms, its commitment and its last barrier decisions, and its route: random, or the destination's lanes, with the time to them and the lane changes it needs from its lane's start.
- **Side panel:** three tabs, the scenarios to choose from, with the loaded one's controls, sliders, checkboxes and choices, which keep their values when its script is read again, the debug view's layers with their legend, and the entity selected, for now a vehicle, to which it switches when one is selected.
- **Controls:** pause (space), single step, the pretty view's signals' lanes on or off, speed multiplier (keys 1–4 for 1×, 2×, 5× and 20×), camera pan and zoom, lane changes for the selected vehicle, restarting the scenario or reading its script afresh, and choosing it in the side panel: one of the scripts in `scenarios/` (see Network pipeline, Source of truth, and the API they use, declared in `scenarios/api.d.ts`), in TypeScript, its types stripped by `oxc` before QuickJS runs it and its errors' positions mapped back to it, or JavaScript, each named by its first line, `// name: …`, or else by its file name, the list refreshed by a button, a script read afresh whenever it is loaded or reset, and its error, if it fails, shown in the panel. The command line names the scenario to start on by its file's stem (`cargo run -p ui -- straight`; an unknown name lists them). Beside them, how many vehicles are waiting at the network's entries for room, if the scenario has demand, so an entry that never lets anyone in shows; and the average time the last 30 fixed steps took to simulate, with the UI's debug recording, and its share of the step each simulates: per step, so it doesn't vary with the speed, and drawing doesn't count. Traffic is each script's: the vehicles it inserts and the demand it runs beside the simulation. The fixed scenarios the UI had before scripts are scripts now.

## References and prior art

These are the established approaches this design borrows from or deliberately departs from.

- Treiber and Kesting, _Traffic Flow Dynamics_: the textbook on IDM, the Improved IDM and MOBIL, by their authors; and Treiber and Kesting (2017), on IDM with acceleration noise.
- Schakel, van Arem and Netten (2010), IDM+; and Schakel, Knoop and van Arem (2012), LMRS, with relaxation and synchronization, as OpenTrafficSim implements it.
- [traffic-simulation.de](https://traffic-simulation.de): Treiber's browser simulator, built on IDM and MOBIL with ramps and roundabouts. Readable source.
- [SUMO](https://eclipse.dev/sumo/): the reference lane-based microsimulator. See LC2013, shadow lanes, internal junction lanes, zipper junctions and "best lanes".
- Uno et al. (1999), virtual vehicle mapping for merging; Hidas (2002, 2005), cooperative lane changing; Jang and Cassidy (2012), the friction effect beside congested lanes.
- [A/B Street](https://github.com/a-b-street/abstreet): an open-source Rust traffic simulator with detailed write-ups on junction geometry and gridlock.
- [ASAM OpenDRIVE](https://www.asam.net/standards/detail/opendrive/): road description with s/t lane coordinates and explicit junction connections.
- [Fix Your Timestep](https://gafferongames.com/post/fix_your_timestep/): fixed timesteps with interpolated rendering.
- Hall and Agyemang-Duah (1991), capacity drop at freeway bottlenecks; Sugiyama et al. (2008), jams forming on a ring with no bottleneck.
- Dresner and Stone (2008), autonomous intersection management by reservation; the Highway Capacity Manual (TRB), critical gaps at unsignalised intersections; and ITE's change interval, for amber and all-red times.
- Swept-path analysis in road design (AASHTO, Austroads), whose tractrix of a vehicle's rear axle behind its front the kinematics follows; and quintic paths for lane changes in automated-vehicle planning.
