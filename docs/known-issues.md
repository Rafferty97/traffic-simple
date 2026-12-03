# Known issues and open questions

Known limitations, oddities and performance worth chasing, each with what would fix it where that is known; then improvements that would fit the design. Once one is settled, the decision goes into [the design](DESIGN.md) or a model's doc, and it leaves this list.

## Correctness

Gaps in what keeps vehicles from doing something physically wrong or locking a junction up. None is known to happen in the stress tests or the scenarios.

- **Bodies staying within their lanes is assumed, not checked.** Barriers, conflicts and the pass check measure vehicles by their corners within their lanes, and nothing sizes lanes through intersections by swept path, so a script that shapes a turn too tight for a vehicle gets bodies outside their lanes, and collisions or lockups nothing catches. On the stress tests' 60° and 120° crossroads a car leaves the sharpest turns by up to 0.18 m; `a_car_keeps_its_body_within_every_lane_through_it_takes_at_an_oblique_crossroads` is ignored until they are shaped wider.
- **Two vehicles level inside a merge can follow each other.** On lanes angled a little apart, as in a taper, each can find the other's rear just ahead of its own and both stop for good. Merges keep vehicles from arriving level, but one closing too fast could still. Ordering two vehicles converging on one lane by their distances to where the lanes become one, as merges do before the merge point, would fix it.
- **A merge on the way into a junction** could put a queued vehicle behind one queued below it, against the queue's first invariant, and nothing would reorder them. No stress network has one. Taking vehicles out of the queue as one moves onto a merge's lane, as a lane change does, would cover it.
- **How far a body strays from its lane is bounded by measurement, not proof.** The pass check allows for it from a lane's curvature bound, worked out as if its corners were rounded, but front axles follow the polyline's kinks, which no curvature bounds; `a_body_driving_a_lane_strays_no_further_than_its_bend_allows` finds it within about half of what the bound allows on kinks and bends. A body also strays for several wheelbases after a bend, while the pass check looks for the bend only a body's length behind the record. Bounding stray from the path behind, as the rear axle's trail knows it, would make it exact.
- **The curvature bound stops at a lane's ends,** so a pass spanning the corner between a lane and the next could allow too little for a body's stray there, and a vehicle can take a kink at a link at full speed. A lane's bound takes each link to turn as the corner beside it does, so beside a kink, which takes a larger share of the segment between, that corner is bounded as tighter than it is. Lanes meeting along one tangent, checked by `SimNetwork::validate`, would rule it out; 89 links in the tests kink by 0.2–2.5°, chiefly lanes through intersections, whose sampled quintics end on a chord rather than their tangent.
- **A tail's swing is allowed for, not measured.** Classification lets a body come back toward a lane it leaves by up to `swing` (about 10 cm for a car, from rest at a lane change's tightest bend) and still count as diverging, and between its samples a body can come back further than they show, up to 2.9 mm on the S-bend in `simulation::test`. The pass check then bounds a diverging record by its corners now, trusting both. Recording how close the trace really comes back, with a proven bound between samples, would make it exact.
- **Corners don't bound a body beside the outside of a bend.** Classification, the pass check and dropping a record measure a body against another lane by its corners, but where that lane bends away from it, the middle of its long side is nearer the lane than its corners, by about `l²/8R` for a side `l` long: 2.6 cm for a car and 18 cm for a 12 m bus at 100 m radius, 8.8 cm and 60 cm at 30 m. It is bounded by the lane's vertices' turns under the body, as `stray` bounds a body in its own lane, and could be allowed for the same way.
- **`MIN_PASSING_CLEARANCE` is two things at once:** the 0.3 m drivers keep passing, and the margin that absorbs the tail's swing above. Once the swing is exact it is the first alone.
- **Classification samples past the known path.** Its window is measured from the rear axle and its stations from the front, so it can place the front axle up to a wheelbase past the end of the path, where the course runs straight on. Measuring both from one axle, or extending the path that far, would close it.
- **The pass check finds where a nose reaches a corner** by its front overhang along the path rather than along the body's heading, so on a bend its pose there is slightly off.
- **Projections off the lane:** `Extent` projects corners beyond a lane's ends as if the lane ran straight on, and `world_to_lane_near` is only meaningful within about a lane's width of the centreline, where lines of constant `s` can cross. Neither is checked; projecting each corner onto the lane it lies over, and asserting the projection's validity in debug builds, would.
- **The junction's "following it" term** is sound only for a conflict roughly straight on the follower's side (`junction.rs`), which nothing checks. Stating the condition exactly and checking it when junctions are built would.
- **The braking margin** between comfortable braking and `SAFE_BRAKING`, for two vehicles deciding at once or one a macro step late, is reasoned rather than bounded. Asserting peak braking against it in the stress tests would show whether it holds.
- **Slanted lines across a bending lane** are fitted between lines across it, so the boundary can bend past them: within 3 mm on the wrong side on a hook turn's tight bend. Fitting against the lane's curvature bound would bound it.
- **Hook turns can deadlock.** A conflict a light holds a queued vehicle short of doesn't count, so opposing turners slide into their bays together; a vehicle still in such a conflict as the light changes is given way to against the order, a wait the queue's cycle check can't see. The rebuilt hook-turn crossroads doesn't lock up; the old crate's did, where adjacent turns overlapped for 26 m.
- **Barriers can still wait outside the junction's order.** A gap check waiting on a priority vehicle stuck behind an unqueued one that waits on it is a cycle only impatience breaks, within 10–30 s. Catching cycles in the stress test from a wait-for graph, and one choke point every barrier wait goes through, refusing to wait on a vehicle the order puts after its own, would make such waits visible.
- **Lifts refused for a pair the walk hasn't reached** leave a vehicle braking harder than it needs for a macro step. It is safe, and may be rare: counting refusals in the stress runs would show whether it matters.

## Behaviour

- **Merge capacity:** relaxed headways let a merged lane carry about 2,600 veh/h, above the 2,000–2,400 of real lanes.
- **Critical gaps** run a second or two long: from rest onto a 50 km/h road, about 7.5 s straight across, 7.3 s turning near-side and 9.2 s far-side, against the Highway Capacity Manual's 6.5, 6.2 and 7.1 s. The `critical_gaps` example in `network` measures them.
- **Going behind a slowing vehicle:** a gap check takes a priority vehicle's speed now, though it may slow for a turn ahead, so the yielding vehicle eases off more than a driver who saw it coming would. Its clearing time could use the lowest speed its profile allows through the conflict.
- **Gridlock in grids** comes quickly: a turner waiting inside a crossroads for room on a full link, whose queue backs round to it. A 16 by 16 grid of 100 m blocks gridlocks within a minute at 10,000 vehicles. It is allowed, and real; whether drivers should avoid pulling in to wait while the way out is nearly full is open.
- **Routes ignore delays:** route tables count each road's time at its limits only, so drivers don't avoid a busy crossroads or a slow filter turn.
- **Route tables and lane sections:** a road split into stretches shorter than a lane change would have no ways through its changes. Roads compile as one stretch each, so it doesn't arise.
- **Drivers are too cautious approaching keep-clear zones,** which looks unrealistic.
- **Stop and give-way lines where a side road meets a major road are set back as at traffic lights.** Drivers there go on until they meet the edge of the major road before stopping to give way, so a car turning into the near side is already partly turned in as it waits.
- **Waiting points** come from how a turn is shaped, a script pulling a turner in with a lead-in; a rule from the geometry, as far in as keeps the turn gentle, could set it.
- **Turners waiting in each other's way:** on the old network's 60° crossroads, opposite far-side turners waited with each body in the other's turn. It doesn't lock up, but looks wrong and breaks the condition the queue's argument rests on; compilation could check waiting bodies against other turns.
- **Hook turns' one place to wait:** the `hook-turns` crossroads' bays hold one turner each; a second waits across its lane in, holding up the traffic going straight on. Real hook turners queue two or three deep, on wider roads.
- **Cuts where lanes ease across a road** leave neighbours out of square: the network cuts a road square across it a quarter metre either side of where lanes start or stop overlapping, and trims lanes at an intersection each across itself, and lanes easing across the road there end millimetres to centimetres apart, so they are parted, with a warning. A script keeps its eases clear of both; cutting each lane where the line crosses it, as skewed ends do, and keeping neighbours' stretches by where they meet, would remove the need.
- **Lanes on tight curves fold** where a lane's widths ease along a curve, as the easing's vertices leave slivers beside the curve's own, and where a cut leaves a short end segment beside a tight curve. Spacing each stretch's vertices evenly, densely enough for both, would fix the first.

## Performance

- **Cost per vehicle grows with the city,** roughly as N^1.4 on grids of 200 m blocks at one density, 0.14 µs a vehicle at 10,000, which caps real time at about 100,000 vehicles. Likely cache misses, or work that scales with the network, such as removal scanning every lane's list. Not yet profiled.
- **Measuring gaps in the core** slowed a step of the junction and city benchmarks by 5–13% against LMRS measuring its own; not yet profiled.
- **Worth chasing,** by the latest profile (see [Performance](performance.md)), most promising first: working out each junction pair's needs once a macro step rather than three times (about 5–7%); finding each vehicle's record lane by lane in the lane-change update rather than by a linear search (3.5%); deriving per lane how far it can be changed out of, rather than walking each path (6%); projecting a record's second rear corner from the segment the first found; and a list of each lane's conflicts for gap checks. The first changes data layout in the step, so needs approval.

## Possible improvements

Features and refinements that would fit the design, none of them started.

- **Trams:** stops, holding the traffic beside a stop in the road while a tram dwells; phases of their own at signals; and timetables.
- **Demand:** origin–destination flows named by road ends, which needs compilation to report each road end's lanes in and out; closed networks kept at a target count; and vehicle mixes, with trucks, buses and bus lanes.
- **Customisable vehicle classes,** rather than a fixed enum of car, truck, bus and tram.
- **Articulated vehicles:** a chain of sections, each on rails or trailing the one before at its hitch.
- **Swinging wide on tight turns:** a connector's quintic pushed out from each bend by a share of how far a rear axle cuts inside, before it is sampled.
- **Checking sweeps:** compilation naming a connection whose turning body leaves its lane, so a script knows where to set a stop line back or shape a turn.
- **Far-side turns waiting in a median** of a divided road.
- **Merge arrows** painted before a dropped lane's taper.
- **Longer hook-turn bays,** holding two or three turners, on wider roads; and hook turns shaped for buses.
- **Gap checks and signal changes in the debug view.**
- **Routes from measured travel times,** refreshed as traffic runs, as SUMO's rerouting devices do; and route tables for each vehicle class.
- **Curve speed that falls with speed,** as Reymond et al. (2001) have it.
- **A validation harness** measuring capacities, capacity drop, stop-and-go waves, jam density, saturation flow and critical gaps against published values, perhaps beside the old simulator (commit `b812915`) or SUMO.
- **Speed:** vehicle state split into a struct of arrays if a step proves memory-bound, speed profiles shared between connectors of one shape, and vehicles drawn by an instanced wgpu paint callback if tessellation becomes the bottleneck.
