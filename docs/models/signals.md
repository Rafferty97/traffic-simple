# Signals

How traffic lights change, behind the module boundary `models::signal`, so actuated control could come later. Compilation derives the plans from how an intersection is controlled (see [the design](../DESIGN.md), Network pipeline), and signal barriers read the lights.

Plans are fixed-time, as the old prototype ran its signals. Each movement is red, amber or green, with its amber and clearance times and the movements it conflicts with; each phase is a set of movements to be green, with a duration counted from when all of them are green, so clearance doesn't eat into green time. A phase with none, all red, as while pedestrians cross, lasts its duration from when it begins. A movement not green in the current phase turns amber, then red; one green in it turns green once every conflicting movement has been red for that one's clearance time. Each step computes every movement's next light from the current lights, then applies them all, with times counted in steps so they never drift. The lights are one flat array in the state, so a signal barrier reads its light with one lookup.

A movement's light may be set from outside (`Simulation::set_light`), holding until released, when the plan takes it on from where it is.
