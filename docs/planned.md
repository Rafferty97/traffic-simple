# Planned work

Work that is designed well enough to start, and not yet built, gathered from the docs that specify it: each entry says what it is in a line or two and links to its spec, which stays the source. Problems not yet understood are in [Known issues](known-issues.md), and open-ended investigations in [Ideas to explore](ideas.md). An entry leaves this list when it is built, its spec losing its **Planned**.

## Slice 5: hook turns and trams

The last slice of the rebuild (see [the scripting plan](scripting-plan.md)). Once it is in, nothing uses `legacy/network` but the benchmarks.

1. **Lane use by vehicle class:** each lane's allowed classes, SUMO's `allow` and `disallow`, all but trams by default; a connector allows what both its lanes do; paths, routes, lane changes and `try_insert` keep to them. [Design](DESIGN.md), Network pipeline, Lane use, and Vehicle classes, Lane use.
2. **Tram tracks:** a road's lanes like any other, their own or shared with general traffic. [Design](DESIGN.md), Lane use.
3. **Tram-only movements:** connectors only trams may use as signal movements of their own, so trams can have their own phases. [Design](DESIGN.md), Intersection control, Signals.
4. **Hook turns,** ported from `legacy/network` with its geometry: moving over toward the near side, waiting square across at the near-side road's lane edge, the box painted, a signal barrier at the waiting line. [Design](DESIGN.md), Intersection control, Hook turns.
5. **Tram stops:** barriers only trams see, with a dwell time, and, for a stop in the road, a barrier on each lane beside the track holding other traffic while a tram dwells. [Design](DESIGN.md), Vehicle classes, Tram stops.
6. **The hook-turn crossroads with trams as a script,** the last of the UI's old fixed scenarios. [Design](DESIGN.md), UI, Controls.
7. **Porting what is left of legacy's tests:** hook turns, their stress test and routing, and trams. Then legacy goes. [Scripting plan](scripting-plan.md), The old crate.

## The network crate

8. **Lane-change permissions:** each lane saying whether vehicles may change into its neighbour on the left and on the right, SUMO's `changeLeft` and `changeRight`, both by default. The ramps want it: nothing stops a driver changing from the freeway into the acceleration lane. [Design](DESIGN.md), Network pipeline, Neighbours.
9. **Keeping to a side:** the network saying which side drivers keep to on roads above a speed limit, in Australia the left above 80 km/h, compilation marking those roads' lanes for the lane-change model. [Design](DESIGN.md), Network pipeline, Keeping to a side.
10. **Exits and entries:** compilation reporting each road end's lanes into and out of the network, so demand can place vehicles and name destinations by road. [Design](DESIGN.md), Intersection control, Exits and entries; [scripting plan](scripting-plan.md), What compiling returns.
11. **Merge arrows** painted on a dropped lane before its taper. [Design](DESIGN.md), Network pipeline, Dropped lanes.
12. **Lanes meeting along one tangent:** sample lanes through as roads are, their vertex next to each end on the tangent, straighten the test networks' joins, then have `SimNetwork::validate` refuse a kink at a link. Closes the gap where the curvature bound stops at a lane's ends, and stops vehicles taking a kink at full speed. [Known issues](known-issues.md), The curvature bound stops at a lane's ends.
13. **Errors naming roads, intersections and connections by their typed ids,** not bare indices. [Scripting plan](scripting-plan.md), Ids.

## Scripts and the UI

14. **Checkbox and choice controls** for scripts, beside sliders. [Scripting plan](scripting-plan.md), slice 1.
15. **Benchmarks on the rebuilt network:** `city` and `junctions` build their networks with legacy, so step times are measured on networks the UI no longer runs. Rebuild them from the rebuilt network's test builders, and record a new baseline. [Performance](performance.md), How to measure.
16. **Gap checks and signal changes in the debug view:** each gap check's priority vehicles, their reach times and the yielding vehicle's time to clear, as debug events, with a layer drawing them. [Design](DESIGN.md), Debug instrumentation and UI.

## The core

17. **Swinging wide on tight turns:** a connector's quintic pushed out from each bend by a share of how far a rear axle cuts inside, `√(R² + L²) − R`, fading to nothing at its ends, before it is sampled. [Design](DESIGN.md), Vehicle kinematics, Swinging wide.
18. **One order for two vehicles converging on a lane:** compare them by their distances to where the lanes become one, each measured on its own lane, as the merge orders them before the merge point, so two arriving level at a merge can't each follow the other. [Known issues](known-issues.md), Two vehicles level at a merge follow each other.
19. **Bounding the braking an impatient driver forces:** judge its gap by what the priority vehicle would need once queued, so it never needs more than safe braking. [Known issues](known-issues.md), Impatient drivers can force more than safe braking.
20. **Clearing time at the speed a vehicle will slow to:** a gap check working out when a priority vehicle clears at the lower of its speed now and the lowest its speed profile allows through the conflict. [Known issues](known-issues.md), Going behind a slowing vehicle.
21. **Catching cycles, not only lockups:** the stress test building the wait-for graph from barrier decisions, car following and decided pairs at each check, failing on a cycle through a barrier that outlasts impatience; and one choke point every barrier wait goes through, refusing to wait on a vehicle the order puts after its own. [Known issues](known-issues.md), Barriers that wait outside the junction's order.
22. **Slanted lines fitted against a curving boundary:** fitting at more offsets, or by the boundary's curvature, so a line is never later than a curved boundary between the five offsets. [Known issues](known-issues.md), Slanted lines are fitted at five offsets.
23. **A test of lane changes near skewed barriers:** a vehicle changing lanes as it comes up to a skewed stop line, kept short of it by its corners alone. [Known issues](known-issues.md), Lane changes near skewed barriers are untested.

## Demand, routing and vehicles

24. **Origin–destination demand:** flows from entries to destinations named by road ends, each vehicle drawing its destination from its entry's share. Needs exits and entries (10). [Design](DESIGN.md), Demand.
25. **Closed networks:** a target count, kept by inserting into the largest gap and removing at random. [Design](DESIGN.md), Demand.
26. **Vehicle mixes:** each vehicle's class drawn from a mix, with presets for trucks and buses from published defaults, and bus lanes as the first use of lane classes beyond trams. [Design](DESIGN.md), Demand and Vehicle classes.
27. **Trams to a timetable,** a destination each, rather than from flows. [Design](DESIGN.md), Demand.
28. **Routes from measured travel times:** route tables costed by travel times measured as traffic runs, refreshed now and then, as SUMO's rerouting devices do, so drivers avoid a busy crossroads. [Known issues](known-issues.md), Routes ignore delays.
29. **Articulated vehicles:** a chain of sections, each on rails or trailing the one before at its hitch, a car being one; the data layout first, which needs approval. [Design](DESIGN.md), Vehicle classes.

## Measuring

30. **The validation harness** (milestone 9): a `validation` crate measuring freeway and merge capacity, capacity drop, stop-and-go waves, jam density, saturation flow at signals and gap acceptance at signs against published values, printed beside them. [Design](DESIGN.md), Validation.

## Suggested, not yet agreed

Proposals the docs mark **Suggestion**, to settle before they are planned: a step for 10,000 vehicles under 2 ms on a laptop as the performance target ([design](DESIGN.md), Goals); the same scenarios run on the old simulator side by side ([Comparing with the old simulator](legacy-comparison.md)); scenarios exported to SUMO as a second reference ([design](DESIGN.md), Validation); and vehicles drawn by a wgpu paint callback if tessellation becomes the bottleneck ([design](DESIGN.md), UI). The sweep check is set aside, not planned ([scripting plan](scripting-plan.md), Set aside).
