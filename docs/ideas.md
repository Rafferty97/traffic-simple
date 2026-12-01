# Ideas to explore

Investigations and improvements worth picking up, each with where it starts. Open problems already understood are in [Known issues](known-issues.md), and work designed but not yet built in [Planned work](planned.md); these are the projects around them.

## Junctions and the queue

1. **Hook turners holding up straight-on traffic.** The turner's record on the straight-on branch persists because its turn swings back across it (see Known issues). Start in `sim/src/following/classify.rs`: should "diverged for good" ignore a converge that only comes after the vehicle's waiting barrier?
2. **Lifts refused for an edge the rule would reverse anyway.** `View::lift` in `sim/src/junction.rs` treats every decided pair as fixed. Could one lift move every vehicle the lower one also qualifies to pass, in a single Pearce–Kelly step, rather than relying on walking the nearest pair first?
3. **Where barriers still wait outside the order.** Four lockups came from barrier rules disagreeing with the junction: room beyond, giving way to vehicles inside, gap checks and following at forks. The audit of every place a barrier waits on another vehicle is in Known issues (Barriers that wait outside the junction's order); catching cycles in the stress test, not only lockups, would find the next before it locks up.

## Geometry

4. **Tram-only connectors sized by the tram.** Unignores the trams test on `poc/trams`: pick the design vehicle in `network/src/compile.rs`'s `swept` from the connector's allowed classes.
5. **Buses on hook turns.** A hook turn's second leg is shaped for a car, the compiler taking the car preset's wheelbase and overhang; a bus's longer wheelbase turns a different course from the same bay. A second leg for each class allowed, or one course for the longest, sized as road design sizes turns for a design vehicle? Start in `network/src/intersection/hook.rs`.
6. **A compile-time check on waiting points.** No turner's body at rest at its waiting line should be in another turner's way, as it is on the 60° crossroads. It no longer locks up, but it looks wrong.

## Vehicles

7. **Curve speed that falls with speed.** One function in `sim/src/models/acceleration/profile.rs`; Reymond et al. (2001) is the reference. Watch the ramps and the ring.

## Measuring

8. **Hook-turn throughput** against the old cycle check: 174 vehicles out with it and 210 without, at 250 veh/h per lane in, over 15 minutes. Where does it land now?
9. **Profiling a step on the 16 by 16 grid.** Deciding a pair now works out junction terms up to three times, in the reorder, the terms and the gap checks; caching each pair's needs per macro step may be measurable.

## Tidying

10. **Speed profiles on large networks,** their cost, and whether connectors of the same shape could share one.
