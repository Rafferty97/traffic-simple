# Loose ends

Unfinished threads from the Claude sessions of 29 November to 5 December 2026, checked against the repository on 5 December and updated on 8 December. Anything already in [Known issues](known-issues.md) is only pointed to here.

## Waiting on a decision

- **The stress test's invariant 2 is looser than DESIGN's** (5 Dec). It lets a vehicle into a conflict that the vehicle above hasn't reached, whether or not a light is involved. DESIGN and the junction allow that only where a light held the one above. Tightening the check to require the light was offered but not answered.
- **Checking invariants continuously** (5 Dec, "leave it for now"): debug assertions at the end of each step, swarm testing over many seeds on `alex-pc`, and shrinking failures with `proptest`.
- **Public API, incidental exports** (5 Dec):
  - `LaneChange` is public only so the UI can draw a change's course. A `Vehicle::lane_change_course() -> Option<&[DVec2]>` would let it go private.
  - `Junction` is read back only by tests.
  - `CHANGE_RADIUS` stays exported, as the turning-circle plan was dropped (8 Dec; see [tapers.md](tapers.md)).
- **Solid lines before stop lines are paint only** (2 Dec): drivers may still change lanes across them. Forbidding lane changes over that stretch was offered.
- **Scenarios aren't type-checked by the test suite** (2 Dec), which is how a `ring.ts` breakage got through. A test running `tsc` when it's installed was offered.

## Roundabouts

- **Two-lane roundabouts** (8 Dec): Australian ones are designed so nobody changes lanes on the ring. Alexander's approach: put each arm's way in and the way out just to its left in one junction, so cars entering from the right-hand lane cross those leaving from the left-hand lane. The ring between the way in and that way out would then be a lane through, a quintic rather than an arc, so a long stretch of ring inside a junction wouldn't stay circular.
- **Entry curves bunch up at the ring** in `roundabout.ts`: a wider sweep folds the lanes, and `runOut` onto the 7 m stretch of ring fails to compile, the cut ring road folding at its first segment, which may be a bug in the network crate.

## Repository

- **`melbourne`** exists only on the laptop, 20 commits on a base now 38 commits behind `master`. Left as it is for now (8 Dec).
- **`alex-pc`'s `D:/dev/traffic-simple/.scratch`** holds old trees and tarballs from 24 November on, plus `lcp/` from 5 December's benchmarks.

## Measurements

- **`docs/performance.md`'s table** was measured before the city and junction benchmarks replayed a window (`f769077`), so those rows aren't comparable with new runs. It needs remeasuring on `alex-pc` at the current `master`.

## Tests

- **Sim tests in the network crate** (5 Dec): tests of `sim` behaviour should eventually live in `sim`. New ones go there already; the existing ones stay for now.
- **Copied constants** (5 Dec): the integration tests hold their own copies of `SAFE_BRAKING`, `MIN_INDICATING` and `MOVING_OFF_ROOM`, which won't follow a change in `sim`. Accepted for now.

## Geometry and soundness

Every gap found by the 3–5 December work is in [Known issues](known-issues.md):
- how far a body strays from its lane (bounded by measurement, not proof);
- the curvature bound stopping at a lane's ends;
- the pass check's nose position;
- lane-change chords against kinked lanes;
- rounding across a path advance;
- projections off the lane.

The proven stray bound, a heading-deviation recursion over turn angles carried across links, would close the first two.

## Never looked into

- **`hook-stream`** (1 Dec): a run at 150 veh/h got fewer cars through than one at 200 veh/h. It didn't lock up; the guess was a long jam that cleared late.
- **A car queued at a red light as a phase began** (1 Dec), despite the rule dropping held cars from the queue just before `clearing` is set. It wasn't traced, and later UI checks looked right.

## Melbourne, on its branch

- **Tram bodies swing outside their lanes on turns** (3 Dec). This led to tram–car overlaps at La Trobe/Spring, Bourke/Spring and Market/Flinders Lane. Separate tram phases there were suggested as a workaround; the underlying problem is the known one of bodies leaving their lanes.
- **Random routing on the grid** (2 Dec): the vehicle count was still climbing at 20 minutes, at about 10 a minute. More ways in and out along the boundary, or a lower rate, would help.
- **The scenario test exempts only `melbourne` from warnings** (3 Dec). Unfinished intersections in `scenarios/melbourne/` will fail it; exempting the folder was offered.
- **Stitching the per-intersection scenarios into one network** is deferred until the intersections are built.
