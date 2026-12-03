# Multi-lane car following

How vehicles keep apart while following in lanes that change, merge and diverge, in the `sim` crate's `following` module, a submodule for each part below.

**Off the beaten path:** SUMO keeps a vehicle partway through a lane change on a "shadow lane" and searches for leaders lane by lane. Here a vehicle has a record on every lane its body is on, and follows every vehicle it finds on its lanes unless it can prove their paths never meet.

## Scope and assumptions

- Crossing lanes, inside junctions, are out of scope: junctions keep vehicles on them apart.
- Vehicles that conflict at a merge are already separated by the time they reach it: ordering them beforehand is the merge's job (see [the design](DESIGN.md), Merges). Two close to side by side could each find the other behind it.
- This model only ever turns "follow" into "pass", never back. Making a vehicle follow one it was free to pass, such as one cutting in, is other systems' job.
- Vehicles are confined as invariants 2 and 3 say. Nothing checks it at runtime: lanes through intersections must be shaped so bodies stay within them (see [Known issues](known-issues.md)).

## Invariants

The simulation relies on a set of invariants that together guarantee collision-free car following:

1. Vehicles are registered occupants of every lane they do or will intersect (except lanes still ahead of them). A vehicle entering a lane is also inserted into every lane that overlaps it.
2. Vehicles in a lane are confined to that lane.
3. Vehicles changing lanes are confined to the union of their old lane and their new lane.
4. A vehicle searches along its own lane, and its old lane if changing lanes, for occupants, which become its candidate leaders. Its search of its old lane only reaches as far as its lane change's end.
5. Therefore, a vehicle cannot miss a candidate leader unless they will never intersect.
6. A vehicle follows every candidate leader unless it can prove that their paths don't intersect.
7. Thus, vehicles can never collide.

## Records

Each occupancy record is classified "in lane", "converging" or "diverging" to a side; a ghost, a vehicle's indicator, is a fourth kind, never followed or passed. For a vehicle V on lane X with a record on lane Z: if X is Z, the record is in lane, or converging while V changes lanes. Otherwise it is converging until V's course can no longer bring it back toward Z, and diverging from then on, which holds once V's lane change has ended and V is past the point after which X and Z never converge again, worked out when the network is built. From there V is confined to X, which never closes in on Z.

Before that, V's course is traced geometrically, at every vertex of its path and of Z and along its lane change's quintic, its body placed as it will drive: the record turns diverging at the point after which, while V's body intersects Z, it only moves away from Z, and once outside, never comes back. As a body turns into a lane change its tail swings back toward the lane it leaves by a few centimetres, so coming back by up to the most a tail can swing still counts as moving away. The point is memoised on the record, so the trace runs once. Which side V leaves toward is where its body is at the end of the trace, beside Z.

A body is measured against Z by its outline: its corners, and where its edges cross the mitres at Z's vertices, between which its `t` along an edge runs straight. Corners alone fall short where Z bends away from a body, as the middle of its side is nearer than its corners, by up to the sagitta of the side across the bend: over half a metre for a bus beside the outside of a 30 m bend.

A record is dropped only as V leaves Z for good: once it is diverging and its whole body is outside Z, or its rear corners are past Z's end. The whole body, since where Z bends in toward V as V leaves it, V's front can still be in Z after its rear has left, and where Z bends away, the middle of its side after its corners have.

## Pass check

A vehicle A finding B's record ahead of its own on lane Z follows B, unless one of two checks lets it pass:

- **Gone:** A is diverging, and its body will be wholly outside Z by the time its front reaches B's rear, A's pose projected along its course. A never comes back into Z, and B is confined to Z and its own other lanes, so they can only meet in a lane A searches as its own (invariant 1), where that search deals with B.
- **Clearance:** each of A and B is bounded across Z for the rest of the pass by what its classification proves: one diverging is never nearer Z's middle than its body is now; one in the lane strays from Z's centreline no more than its body can on Z's sharpest bend over the pass. If the gap between the bounds, on A's side, is at least 0.3 m, well above the most a tail swings, A may pass. No pose is predicted, so this holds however long the pass takes and wherever the lanes bend. How A goes by with the room it has is the [longitudinal model's](models/longitudinal.md).

| Follower A \ leader B | In lane | Converging | Diverging |
| --- | --- | --- | --- |
| **In lane** | follow | follow | clearance |
| **Converging** | follow | follow | follow |
| **Diverging** | clearance | follow | clearance if to opposite sides |

Gone applies whenever A is diverging. A converging leader may still move toward A, so its corners bound nothing; a converging follower can pass nothing, since B's only known position is now; two diverging to the same side keep closing in, so follow. A vehicle weighing up a change into Z is checked as it will be just after changing, converging, so it passes nothing there and the gap it accepts is one its own search will agree with once it has changed.

## Old-lane search

A changing vehicle searches its old lane only as far as its lane change's end: beyond it, it is confined to its new lane, so nothing there can be in its way in the old lane, and any collision elsewhere is in a lane both search. Leaders before the change's end that it will have left the lane by are passed by the gone check.

## Overlaps

When the simulation is built, every pair of lanes that may overlap and whose outlines do, outside junctions, is recorded with each lane's diverge point, checked exactly at every vertex of either, since centrelines are piecewise straight. Lanes may overlap if they share a predecessor or a successor, are of one junction, or the network declares they may; any others are unrelated wherever they overlap, as roads at different grades are. Inside junctions, only lanes that overlap from where both start until they part, as a fork's branches do, are left to car following; the junction's conflicts are the pairs that aren't. The same table says which lanes a vehicle entering a lane joins (invariant 1).
