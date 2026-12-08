# Tapers: choosing how to simulate them

How the simulation should represent a lane that opens out of another, as a turn bay does, or eases in over one, as a dropped lane does, when its taper is too sharp for a vehicle to follow. This weighs the approaches against each other. Decided: A, as built, stays; the rest are not built.

## The problem

A road describes a bay or a drop by its lane's profile: its offset and widths ease by smoothstep between stations, so over the taper the lane slides out of, or into, the lane beside it at full width, overlapping it. Compiled as drawn, a bay is a fork's branch and a drop a merge's lane, and a vehicle on it follows its centreline. A short taper bends that centreline sharply: a smoothstep over `L` metres across `Δ` metres bends at most `6Δ / L²`.

Four things in the core constrain the choice:

- **Neighbours only touch.** Compilation makes two of a road's lanes neighbours over each piece where their edges touch at every vertex (`network/src/compile.rs`), so over a taper, where they overlap, they aren't, and from its end, where they touch, they are. The core relies on it: `following/overlaps.rs` leaves neighbours out of the overlaps that give a body records on the lanes it covers, and straddling and ghosts assume a body is on its neighbour only while changing lanes.
- **Bodies stay within their lanes.** Barriers and the junction measure bodies by their corners within their lanes (DESIGN, Barriers and signals).
- **Drops are merges.** A drop compiled as a merge gets the merge's ordering by distance, gaps opened ahead and zipping (DESIGN, Merges), the departure from treating it as mandatory lane changes that DESIGN marks off the beaten path.
- **Route tables are per class**, shared by classes that may use the same lanes (`models/routing.rs`), so anything routing filters on must be per class, not per vehicle.

## Approaches

### A. Hold sharp tapers at full width (today)

`network/src/abrupt.rs` holds a lane whose taper bends tighter than `CHANGE_RADIUS` (7 m), the tightest lane change, at full width across the taper: a bay appears beside its lane at its road's start, a drop runs to its road's end as a dead end. Gentler tapers are forks and merges.

- **For:** works today; bays are reached by lane changes as SUMO's are; held drops keep bodies within full-width lanes.
- **Against:** the one place drawing and simulation part; one threshold for every class, though a bus can't follow what a car can; `CHANGE_RADIUS` is exported for the network to agree with; a lane-change limit decides something that isn't a lane change.

### B. Keep the taper, filter by turning circle

The network emits every taper as drawn and `abrupt.rs` goes. Each vehicle class gets a turning circle, and routing treats a lane bending tighter than its class can follow as one the class may not use. A bay whose taper a class can't follow is still entered by changing lanes from where the taper ends, where the lanes touch and are neighbours; a drop whose taper it can't follow is a dead end for it at the full-width piece before the taper.

- **For:** drawing and simulation agree everywhere; no new mechanism, as a lane too tight is handled exactly as a lane the class isn't allowed on; per class, so buses and trucks refuse tight turns at junctions too; the turning circle also gives the tightest lane change from rest; `CHANGE_RADIUS` leaves the network and the public API.
- **Against:** a taper a car can follow but shouldn't at speed is followed, slowing for the bend, where drivers would change lanes; with a car's turning circle close to today's 7 m, about as today. Connectors scripts made tighter than a class's turning circle become unusable for it, so compilation must warn of them. Routing compares against each lane's bend bound, which takes corners as rounded and may be conservative. Lane changes at speed still need a comfort bound of their own.
- **Precedent:** SUMO and VISSIM route over any geometry; rejecting routes by turning circle is a departure, if a small one. Turning circles come from design vehicles (AASHTO, Austroads), given to the outer front wheel, so they need converting to the front axle's centre.

### C. Widen from zero (OpenDRIVE)

A bay is described as OpenDRIVE describes one: its width grows from zero beside the through lane rather than its offset sliding out of it, and a drop narrows to zero. The lanes touch throughout, so they are neighbours throughout, by today's rule.

- **For:** the standard description; a bay is a neighbour from its first metre, entered by lane change anywhere along the taper, as drivers enter one; no overlap, so nothing in following changes; turning circles stop mattering for bays.
- **Against:** a drop becomes a lane to change out of, losing the merge mechanism at drops; so either drops are worse or bays and drops are modelled differently. It needs zero-width lane ends in `LaneGeometry`, the network accepting a lane that opens out of nothing beside a neighbour without warning it meets nothing, and a dead end narrowing to nothing taking where it is narrower than a body as its end, so stopped bodies stay within it.

### D. Widen bays from zero, keep drops as merges

C for bays, B or A for drops.

- **For:** each modelled as drivers drive it: into a bay by a lane change across its taper, out of a drop by zipping.
- **Against:** the needs of C for bays and of B or A for drops; two representations of one road feature, depending on its end.

### E. Make the taper a neighbour too

Keep the taper as drawn, and make the lanes neighbours over it as well, though they overlap there.

- **For:** a bay entered by lane change anywhere along its taper, keeping its fork for those who follow it.
- **Against:** neighbours that overlap break what the core assumes of them: overlaps would have to include neighbours, and straddling, ghosts and old-side searches be checked for a body handled twice. With B's filter, a class that can't follow the taper may not change into it either, as a lane change lands on the target's centreline and follows it from there, so only classes that could take the fork gain.

### F. Hold by the road's speed

As A, but the network decides by a rule of its own: a taper is followed only if a comfortable lateral acceleration allows it at the road's limit, its bend at most `a / v²`.

- **For:** a principled, network-owned threshold, so nothing is exported; a taper drivers wouldn't follow at speed isn't followed.
- **Against:** much stricter than today: at 60 km/h and 2 m/s², a 3.5 m taper needs about 55 m, so most scripts' tapers would be held; keeps drawing and simulation apart; per road, not per class.

### G. Always hold (SUMO)

No taper reaches the simulation: every bay appears at full width and every drop is a dead end; tapers are drawn only.

- **For:** simplest; as SUMO's lanes appear and end with no geometry.
- **Against:** loses the merge mechanism at every drop and the fork at every bay; drawing and simulation part everywhere.

## Summary

| | Drawing and simulation agree | Merges at drops | Per class | New mechanism |
| --- | --- | --- | --- | --- |
| A. Hold sharp (today) | No | Gentle drops | No | — |
| B. Keep, turning circle | Yes | Where followable | Yes | Routing filter |
| C. Widen from zero | Yes | No | — | Zero-width lanes, narrowing dead ends |
| D. C for bays, keep drops | Yes | Yes | For drops | C's, for bays |
| E. Taper as neighbour | Yes | Yes | With B | Overlapping neighbours |
| F. Hold by speed | No | Gentle drops | No | — |
| G. Always hold | No | No | No | — |

A stays. B was the leading alternative, removing the one place drawing and simulation part and a public tuning constant, but A works well enough in practice that B isn't worth its trouble. C or D is the way to go if entering a bay across its taper turns out to matter.
