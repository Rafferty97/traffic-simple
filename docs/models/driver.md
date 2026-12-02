# Driver model

Each driver's own traits, given when its vehicle is inserted, and the state they vary with, behind the module boundary `models::driver`. The vehicle, its body and the longitudinal model's parameters for its class, is apart, in `VehicleSpec`; the driver is the `Driver` passed beside it, `insert(vehicle, driver, at)`, as VISSIM keeps driving behaviour apart from vehicle types. How drivers are distributed is the caller's.

- **Desired speed:** the lane's speed limit times the driver's speed factor, as SUMO's `speedFactor`.
- **Dawdling:** drivers don't hold a speed exactly. Each has a slowly varying noise, an Ornstein–Uhlenbeck process added to its free-road term, as in Treiber and Kesting's IDM with acceleration noise (2017).
- **Gap to lines:** how far short of a line a driver stops, drawn afresh for each barrier, so a row of vehicles at a line doesn't stand in perfect step.
- **Changing lanes:** its courtesy, politeness and assertiveness, which the lane-change model copies into its own state at insertion.
- **Its own generator,** seeded from the driver's seed mixed with where it is placed, so drivers placed alike still differ and runs repeat.

`Driver::default()` is a driver of textbook habits: at the limit exactly, MOBIL's politeness of 0.2 as Treiber's simulator uses it, and stopping about a metre short of lines.
