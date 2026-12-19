// The scenario API, as `ui/src/script.rs` binds it, for editors: every script
// here, in TypeScript or JavaScript, is checked against it (see
// `tsconfig.json`). Nothing reads it at runtime: the UI strips a script's types
// and runs what is left. Data takes its Rust types' serde forms, their fields in camelCase.
// Keep it in step with the bindings: a UI test checks it declares each global.

/** A point, `[x, y]`, in meters. */
type Point = [number, number];

/**
 * An id the API hands out, named `Name`: a number at runtime, but told apart
 * from other numbers and other kinds of id, so editors name it and a script
 * can't pass a lane where a signal is wanted. Pass on the ids the API returns
 * rather than writing them as numbers.
 */
type Id<Name extends string> = number & { readonly __id: Name };

/** A side of the road, or of a lane as it runs. */
type Side = "Left" | "Right";
declare const Side: { readonly Left: "Left"; readonly Right: "Right" };

/** A speed in km/h, in meters per second. */
declare function kmh(speed: number): number;
/** A speed in mph, in meters per second. */
declare function mph(speed: number): number;

/**
 * A curve in the plane: a start point and segments, each from where the last
 * ended, or a slice of one. Each method returns a new path.
 */
declare class Path {
  constructor(start: Point);
  /** The path, then straight on to `to`. */
  lineTo(to: Point): Path;
  /** The path, then a cubic Bézier to `to` with control points `c1` and `c2`. */
  cubicTo(c1: Point, c2: Point, to: Point): Path;
  /**
   * The path, then a circular arc about `center`, turning by `sweep` radians,
   * counterclockwise if positive, clockwise if negative: a whole turn is a
   * circle. It runs on smoothly only if the path ends square to `center`.
   */
  arcTo(center: Point, sweep: number): Path;
  /**
   * The stretch from `from` to `to`, distances along it in meters. A slice of a
   * slice is measured along the slice.
   */
  slice(from: number, to: number): Path;
  /** How long it is, in meters. */
  length(): number;
}

/** A lane's profile across its road `s` meters along the road's path, in meters. */
interface Station {
  s: number;
  /** From the road's path to the lane's centreline, positive to the path's left. */
  offset: number;
  /** From the centreline to the lane's left edge, as the lane runs. */
  left: number;
  /** From the centreline to the lane's right edge, as the lane runs. */
  right: number;
}

/**
 * A lane of a road. Every lane runs its road's whole length: a change in how
 * many lanes there are is another road.
 */
interface RoadLane {
  /**
   * Its profile across the road: the same all along, or stations in order
   * along the road. Between each two stations its offset and widths ease
   * (smoothstep) from one's to the other's; before the first and after the
   * last they are those stations'.
   */
  profile: Omit<Station, "s"> | Station[];
  /**
   * Whether it is dropped where it eases in over another lane of its road,
   * rather than the two zipping together: its taper costs routing more, so
   * drivers bound for a destination change out of it before it, where they
   * can. Routing alone: how it is drawn is `marked`'s.
   */
  dropped?: boolean;
  /**
   * Whether its edges are drawn where another lane of its road overlaps it,
   * dashed, as between lanes side by side, so the other reads as ending, or as
   * a bay opening off it. Drawing alone: where neither of two overlapping lanes
   * is marked, no line is drawn between them, as at a zipper.
   */
  marked?: boolean;
  /**
   * Whether vehicles on it may change into its neighbour on its left, as it
   * runs, where it has one: SUMO's `changeLeft`. True if left out.
   */
  changeLeft?: boolean;
  /** Whether vehicles on it may change into its neighbour on its right. True if left out. */
  changeRight?: boolean;
  /**
   * The vehicle classes that may use it, as SUMO's `allow` has it: every class
   * but trams if left out, `["Tram"]` for a tram track of its own, and every
   * class for one shared with general traffic. A lane through an intersection
   * allows the classes both its lanes do, and is left out if none, with a
   * warning.
   */
  allows?: VehicleClass[];
}

/** A road: a path, lanes beside it, and a speed limit. */
interface Road {
  /** The line the road is laid along, which its lanes are offset from. */
  path: Path;
  /** In meters per second (see `kmh` and `mph`). */
  speedLimit: number;
  /** The lanes running the way the path does. */
  forward: RoadLane[];
  /** The lanes running the other way, if any. */
  reverse?: RoadLane[];
  /**
   * How its ends are cut across it, each at an angle from square across its
   * path there, in radians, counterclockwise, 0 if left out: as where it meets
   * a road crossing at an angle. Each lane ends where the line crosses its
   * centre, square across itself, so lanes side by side end apart; one that
   * would end beyond the path's end runs on straight to it. `compile` warns if
   * an end is skewed more than 80°, making it square.
   */
  skew?: { start?: number; end?: number };
  /** Its painted buffers between lanes, if any. */
  buffers?: Buffer[];
}

/**
 * A painted buffer between lanes of a road, as between a tram's lane and the
 * lane beside it, or beside them: drawn as road surface, a solid line along
 * each lane's edge beside it, its edges with no lane beside them the road's
 * edges, and nothing to the simulation. Where lanes are apart with no
 * buffer between them, the road is split there, as by a raised median.
 */
interface Buffer {
  /** Its profile across the road, as a lane's, its left the left of the road's path. */
  profile: Omit<Station, "s"> | Station[];
}

/**
 * A lane in the simulation: its slot and that slot's version, so a removed
 * lane's id never names another. Pass on the ids the API returns.
 */
type LaneId = { idx: number; version: number } & { readonly __id: "LaneId" };

/**
 * A road of a network. Its lanes are numbered forward lanes first, in the order
 * given, then reverse ones; where they are in the simulation, `Compiled` says.
 */
interface RoadId {
  /** How many lanes it has. */
  laneCount(): number;
}

/** A road network. */
declare class Network {
  /** An empty network, its traffic driving on `drivesOn`. */
  constructor(drivesOn: Side);
  /** Adds a road, and returns its id. */
  addRoad(road: Road): RoadId;
  /**
   * Joins the end of `from` to the start of `to`, which should start where
   * `from` ends: `from`'s forward lanes run on into `to`'s, and `to`'s reverse
   * lanes into `from`'s. Lanes connect wherever one ends where another starts,
   * so two lanes meeting one merge, and one meeting two diverge. A ring is two
   * roads at least: `compile` warns of a road joined to itself, and if a lane at
   * the join meets none across it.
   */
  join(from: RoadId, to: RoadId): void;
  /**
   * Declares that `a` and `b` overlap where their lanes' outlines do, on the
   * same ground, so vehicles on them keep apart there. Otherwise roads are
   * unrelated where they overlap, as at different grades, unless they join a
   * road in common, as two roads merging into one or forking from one do; for
   * those, declaring it changes nothing.
   */
  overlap(a: RoadId, b: RoadId): void;
  /**
   * Adds an intersection where `roads` meet, each at the end it runs out of
   * toward the others' ends, or, if neither or both, at the end clearly the
   * nearer them, with no lanes through it yet (see `Intersection.addLanes`).
   * `compile` warns if neither end of a road is clearly the one, taking the
   * nearer.
   */
  addIntersection(roads: RoadId[]): Intersection;
  /**
   * Keeps `road` clear from `from` to `to` meters along its reference line for
   * its traffic going `direction`: each of its lanes going that way gets a
   * barrier at the zone's start, crossed only once there is room beyond its far
   * end, and the zone is painted as a yellow box across them, hatched.
   * `compile` warns if the stretch isn't along the road, leaving it out.
   */
  keepClear(
    road: RoadId,
    zone: { from: number; to: number; direction: "forward" | "reverse" | "both" },
  ): void;
  /**
   * Has drivers keep to the side they drive on, on roads whose speed limit is
   * above `speed`, in meters per second, as Australia's road rules have them
   * keep left above 80 km/h: the lane-change model draws them toward that side
   * there. Elsewhere they keep to neither. A later call over an earlier.
   */
  keepSideAbove(speed: number): void;
  /**
   * Paints the lines between lanes running opposite ways side by side as
   * `lines` says: one line, as by default, or two solid lines side by side,
   * as Australia paints a centre line not to be crossed. Drawing alone. A
   * later call over an earlier.
   */
  centreLines(lines: CentreLines): void;
}

/** How the lines between lanes running opposite ways are painted. */
type CentreLines = "Single" | "Double";

/**
 * Roads meeting, lanes through from each lane coming in to the lanes going
 * out it connects to: all of them one junction, with no barriers yet. Each
 * lane through is a curve with no curvature at either end, its width tapering
 * from its lane in's to its lane out's. Lanes through side by side, from
 * neighbouring lanes in into neighbouring lanes out in the same order, shaped
 * alike, are offsets of one such curve, so they never overlap.
 */
declare class Intersection {
  private constructor();
  /**
   * Connects `from`'s lanes coming in to exits: one list for each of them,
   * from its kerb lane in, of the exits it connects to. The exits are the
   * lanes going out, numbered as a driver coming in from `from` sees them,
   * from the kerb side round: driving on the left, from the left-most exit
   * lane round clockwise, and on the right from the right-most round
   * anticlockwise, road by road, each road's from its kerb lane out, and
   * `from`'s own, the U-turns, last. So each road of a symmetric intersection
   * connects the same way. `compile` warns if `from` isn't one of its roads, it
   * has fewer lanes coming in, or an exit isn't one, leaving the connection out;
   * and if a lane coming in goes nowhere, its vehicles leaving the network
   * there. Returns the connections made, in the shape of `to`.
   */
  addLanes(from: RoadId, to: number[][]): ConnectionId[][];
  /**
   * Shapes `connections`' lanes through: a straight run `leadIn` meters long
   * on from each one's lane in, and one `leadOut` long on into where it joins
   * its lane out, each 0 if left out, the curve fitted between, as far from
   * where its ends' lines meet at either end, the nearer running straight on
   * further; that curve
   * reaching `reach` times as far along its ends' directions as by default
   * before it turns, 1 if left out: more, a wider sweep; and where it joins its
   * lane out, `runOut` meters along it, 0 if left out, the stretch before the
   * intersection's, so a turn into a far lane can drift across to it there. A
   * lane out starts at the furthest any lane through runs out into it, those
   * that run out less going on along its centreline to there. `compile` warns
   * if a connection isn't one of its own.
   */
  shape(
    connections: ConnectionId[],
    shape: { leadIn?: number; leadOut?: number; reach?: number; runOut?: number },
  ): void;
  /**
   * Sets `road`'s stop line back `meters` from its end, along its path,
   * parallel to its end, skewed as that is: its lanes coming in end where the
   * line crosses their centres, and their stretches beyond are the
   * intersection's, the first of each of their lanes through. A later call over
   * an earlier. `compile` warns if `road` isn't one of its roads or the line
   * isn't along it, leaving the line at its end.
   */
  setBack(road: RoadId, meters: number): void;
  /**
   * Paints the lines between `road`'s lanes coming in solid for `meters`
   * before the line across them, where it has one, a stop line, a give-way
   * line or a signal's: 10 m by default, and none for 0. As lane lines run
   * solid into an intersection, telling drivers to have changed lanes by then;
   * drawing alone. A later call over an earlier. `compile` warns if `road`
   * isn't one of its roads or `meters` is negative.
   */
  solidLines(road: RoadId, meters: number): void;
  /**
   * Gives `connections` priority `level`, the higher going first: 0 by
   * default. A sign gives way to the connections of a higher level whose lanes
   * through conflict with its own.
   */
  priority(connections: ConnectionId[], level: number): void;
  /**
   * Puts `sign` at the start of each of `connections`: a line its vehicles
   * give way at, giving way to every connection of a higher level whose lane
   * through conflicts with its own, and taking turns with those of the same
   * level with a sign, as drivers do who came to rest at their lines first.
   * Drawn across the lane coming in: dashed for give way, solid for stop.
   */
  sign(connections: ConnectionId[], sign: "GiveWay" | "Stop"): void;
  /**
   * Makes `turns` unprotected: each waits inside the intersection at its first
   * conflict with `oncoming`, for a gap in their traffic, as drivers turning
   * across oncoming traffic pull in to wait. Not drawn. `compile` warns if a
   * turn conflicts with none of them, giving way to none.
   */
  unprotected(turns: ConnectionId[], oncoming: ConnectionId[]): void;
  /**
   * Makes `turns` hook turns, as in Melbourne, at signals: each, a far-side
   * turn, slides from its lane in toward the near side into its bay, waits
   * there for `waitFor` to go green, the near-side road's traffic going
   * straight on into the road it turns into, and turns ahead of that traffic,
   * as a car turns from rest: crawling forward as it steers to lock, then round
   * the circle that lock steers onto its lane out's centreline. The bay is
   * `over` toward the near side of its lane in, from `from` to `to` along the
   * way the lane in runs from its stop line, `to` its line, which a waiting
   * car's nose stops short of; it is painted as a box, with a turn arrow
   * inside. Each turn is two lanes through, split at the bay's start: its
   * connection's lane through slides into the bay, and the second, its only
   * successor, turns. `compile` warns if `waitFor` isn't one of its
   * movements, is ever green with a turn's own movement, or meets none of its
   * second leg; if the bay overlaps another connection from its lane in where
   * it starts, as one set over by less than a lane's width would; and, leaving
   * the turn out, if it is too short for a car to wait in, or the turn can't
   * come onto its lane out before the lane out starts.
   */
  hook(
    turns: ConnectionId[],
    hook: { waitFor: MovementId; bay: { over: number; from: number; to: number } },
  ): void;
  /**
   * Makes `connections` a movement of its signals, going and stopping
   * together: each gets a signal at its start, drawn as a solid line across
   * its lane coming in. Its times are each a number of seconds, or `"auto"`:
   * an amber time, ITE's, a second's reaction and `v / (2 · 3 m/s²)` at its
   * approach's limit; a clearance, the time to cross its longest lane through
   * and a car's length at that limit, for it to be red before a movement it
   * conflicts with turns green. `"auto"` alone is both. `compile` warns if a connection is in more
   * than one movement, leaving it in the first, or has a sign too, leaving the
   * sign out.
   */
  movement(
    connections: ConnectionId[],
    times: { amber: number | "auto"; clearance: number | "auto" } | "auto",
  ): MovementId;
  /**
   * Runs its signals' movements through `phases`, in turn, round and round,
   * each the movements green in it and how long for, in seconds, once they all
   * are; a phase with none is all red for that long from when it begins, as
   * while pedestrians cross. Two movements conflict if any of their lanes through do, but for those
   * an unprotected turn gives way to. `compile` warns if a phase makes two that
   * conflict green together, which then don't wait for each other to clear, or
   * there are movements but no phases, leaving the signals out. Each
   * signal also gives way, on green, to the unprotected turns on movements never
   * green with its own whose way on from their waiting lines crosses its lane
   * through, so traffic newly green waits for a turner still inside to take its
   * gap.
   */
  signals(phases: { green: MovementId[]; duration: number }[]): void;
  /**
   * Lets `connections` turn on red: on red, each one's signal is a stop line,
   * its vehicles coming to rest there, then taking a gap in every connection it
   * conflicts with. `compile` warns if one has no signal.
   */
  turnOnRed(connections: ConnectionId[]): void;
  /**
   * Paints turn arrows on `road`'s lanes coming in: for each, from its kerb
   * lane, its arrow's ways, or `null` for none. They are painted back from
   * where the lane comes in, with their bases level, the tallest painted on the
   * road end 2 m short of it, and none on a road with less than 15 m before its
   * stop line. Over any arrows given or inferred for the road before. `compile` warns if `road` isn't one of its
   * roads, or has fewer lanes coming in.
   */
  arrows(road: RoadId, lanes: (Ways | null)[]): void;
  /**
   * Paints turn arrows on `road`'s lanes coming in, inferred from each one's
   * connections, by the ways they turn: straight on within 30° either way,
   * otherwise left or right, and back into its own road a U-turn. With
   * `all`, on every lane; otherwise, the default, only where a lane's ways
   * differ from the default: straight on for every lane, left too for the
   * left-most and right for the right-most, but for ways no road at the
   * intersection goes, and never a U-turn. A one-way road coming in is a
   * way it goes, so a lane beside it that only goes straight on gets its
   * arrow, telling drivers not to turn into it, as Australian roads do. Over any arrows given or
   * inferred for the road before.
   */
  inferArrows(road: RoadId, options?: { all?: boolean }): void;
  /** As `inferArrows`, for every road. */
  inferAllArrows(options?: { all?: boolean }): void;
}

/** The ways a turn arrow points, each false if left out. */
interface Ways {
  left?: boolean;
  straight?: boolean;
  right?: boolean;
  /** Turning back, into the road it came from, to the far side. */
  uTurn?: boolean;
}

/** A movement of an intersection's signals, as `movement` returns them. */
type MovementId = Id<"MovementId">;

/**
 * A connection of an intersection, a lane through it, as `addLanes` returns
 * them: numbered across the intersection in the order they were made.
 */
type ConnectionId = Id<"ConnectionId">;

type VehicleClass = "Car" | "Truck" | "Bus" | "Tram";

/** A vehicle's body and the longitudinal model's parameters, in meters, m/s and m/s². */
interface VehicleSpec {
  length: number;
  width: number;
  maxSpeed: number;
  maxAccel: number;
  comfyDecel: number;
  timeHeadway: number;
  minGap: number;
  /** From its rear bumper to its rear axle. */
  rearAxle: number;
  /** From its rear bumper to its front axle. */
  frontAxle: number;
  /** Its class, for which lanes it may use, and whether it runs on rails. */
  class: VehicleClass;
}
declare const VehicleSpec: { readonly PASSENGER_CAR: VehicleSpec; readonly TRAM: VehicleSpec };

/** A driver's traits. */
interface Driver {
  /** How fast it likes to go, relative to the speed limit. */
  speedFactor: number;
  /** How much its acceleration wanders on the open road, in m/s². */
  accelNoise: number;
  /** How far short of a line it stops, on average, in meters. */
  lineGap: number;
  /** How far either way of `lineGap` its stops spread, in meters. */
  lineGapSpread: number;
  /** The hardest it brakes to let another in ahead, in m/s². */
  courtesy: number;
  /** How much it weighs others' gains against its own when changing lanes. */
  politeness: number;
  /** How readily it changes lanes, from 0 to 1. */
  assertiveness: number;
  /** Seeds its own random generator. */
  seed: number;
}
declare const Driver: { readonly DEFAULT: Driver };

/** A destination registered with the simulation. */
type DestinationId = Id<"DestinationId">;

/** How a vehicle chooses its way at forks. */
type Route = { Random: { state: number } } | { Destination: DestinationId };

/** Where a vehicle is inserted. */
interface Placement {
  lane: LaneId;
  /** Its rear axle's distance along the lane, in meters. */
  s: number;
  /** In meters per second. */
  speed: number;
  /** Random choices from seed 0, if left out. */
  route?: Route;
}

/** A vehicle in the simulation. */
type VehicleId = { idx: number; version: number };

/** A running simulation, as `Compiled.simulate` returns it. */
interface Simulation {
  /** Places a vehicle on a lane's centreline, with no checks. */
  insert(spec: VehicleSpec, driver: Driver, at: Placement): VehicleId;
  /**
   * Registers `lanes` as a destination, for routes to it (`{ Destination: id }`
   * in a placement). Throws if a lane isn't the network's.
   */
  addDestination(lanes: LaneId[]): DestinationId;
  /** Simulated time since it began, in seconds. */
  time(): number;
  /** Every vehicle: its id, lane, rear axle's distance along it, and speed. */
  vehicles(): VehicleView[];
  /**
   * Places a vehicle where there is safe room for it, returning its id, or
   * null where there isn't: where it would overlap another, or it or its new
   * follower would have to brake hard. Its speed is capped at its new leader's.
   */
  tryInsert(spec: VehicleSpec, driver: Driver, at: Placement): VehicleId | null;
  /** Takes a vehicle out, at the next step. Throws if there's no such vehicle. */
  remove(id: VehicleId): void;
  /** Brings a vehicle to a stop and holds it there, until released. */
  hold(id: VehicleId): void;
  /** Lets a vehicle held or capped go as it would. */
  release(id: VehicleId): void;
  /** Caps a vehicle's speed, in meters per second, until released. */
  capSpeed(id: VehicleId, cap: number): void;
  /** Changes a vehicle's lane to the one on `side`, with no check for room. Throws if it can't. */
  changeLane(id: VehicleId, side: Side): void;
  /** A signal movement's light, and for how many steps it has shown it. */
  light(movement: SignalId): { light: Light; steps: number };
  /**
   * Sets a signal movement's light at the next step, and holds it there, its
   * plan's say no longer counting, until released. While one of a phase's
   * movements is set, the phase lasts its duration from when it began. Setting
   * conflicting movements green together is the script's business: the
   * junction still keeps vehicles apart.
   */
  setLight(movement: SignalId, light: Light): void;
  /**
   * Hands a signal movement's light back to its plan, which takes it on from
   * where it is.
   */
  releaseLight(movement: SignalId): void;
}

/** A vehicle as a script sees it. */
interface VehicleView {
  id: VehicleId;
  lane: LaneId;
  /** Its rear axle's distance along its lane, in meters. */
  s: number;
  /** In meters per second. */
  speed: number;
}

/** What a signal shows. */
type Light = "red" | "amber" | "green";

/**
 * A signal movement in the simulation, as `Compiled.movement` finds an
 * intersection's: its signal plan, and its index among the plan's movements.
 */
type SignalId = { signal: { idx: number; version: number }; index: number } & {
  readonly __id: "SignalId";
};

/**
 * A network compiled for the simulation. Each road is cut wherever one of its
 * lanes starts or stops overlapping a lane of a road related to it, so a road's
 * lane may be several of the simulation's, one after the other.
 */
interface Compiled {
  /** A simulation of it, with no vehicles yet: the last a script makes is the scenario's. */
  simulate(): Simulation;
  /**
   * Where a vehicle goes to be `s` meters along `road`'s reference line, from
   * its start, on its `lane`th lane, at `speed`: reverse lanes are measured
   * from the road's start too. Throws if there is no such lane or `s` isn't
   * along the road.
   */
  place(road: RoadId, lane: number, s: number, speed: number): Placement;
  /** The simulation's lanes that are `road`'s `lane`th, in the order it runs along them. */
  lanes(road: RoadId, lane: number): LaneId[];
  /**
   * The simulation's signal movement for `intersection`'s movement `movement`,
   * to read or set its light, or null if it hasn't such a movement.
   */
  movement(intersection: Intersection, movement: MovementId): SignalId | null;
  /**
   * The simulation's lane through for `intersection`'s connection `connection`,
   * or null if it hasn't such a connection, or it was left out.
   */
  connection(intersection: Intersection, connection: ConnectionId): LaneId | null;
}

/**
 * `network` compiled. What is wrong with it is left out, or as by default, with
 * a warning shown beside the scenario, so it can be seen as it is built; it
 * throws only if it can't be compiled at all, as where a road's lane turns too
 * sharply for its width.
 */
declare function compile(network: Network): Compiled;

/** A steady stream of vehicles into a lane. */
interface Flow {
  /** The lane its vehicles enter by, each placed with its rear bumper at its start. */
  lane: LaneId;
  /** How many vehicles arrive, on average, in vehicles per hour. */
  perHour: number;
  /** Where its vehicles are bound; if nowhere, they go at random at forks. */
  to?: DestinationId;
}

/**
 * Vehicles given to a simulation from outside it, stepped beside it after
 * each of its steps: for now, flows, each arriving at exponential headways
 * from a seeded generator, a vehicle with no room to enter waiting for it at
 * its entry, in order.
 */
declare class Demand {
  /** Demand with no flows yet, its draws seeded from `seed`. */
  constructor(seed: number);
  /** Adds a flow. `run` throws if its lane or destination isn't the simulation's. */
  flow(flow: Flow): FlowId;
  /** Changes a flow's rate, as it runs. Throws if it isn't one of its flows. */
  setRate(flow: FlowId, perHour: number): void;
}

/** A flow of a `Demand`. */
type FlowId = Id<"FlowId">;

/**
 * Makes `sim` the scenario's, with `plugins` stepped beside it after every
 * step of the simulation: its demand first, then its functions in order, each
 * called with `sim`, which is in reach from them. The last call is the
 * scenario. The UI warns if it made a `Demand` it didn't give to `run`, or if
 * the scenario would have no traffic: no vehicles inserted, no flows and no
 * functions.
 */
declare function run(sim: Simulation, plugins?: (Demand | ((sim: Simulation) => void))[]): void;

/** A slider shown beside the scenario. */
interface Slider {
  /** Its label, which no other control of the script's may have. */
  name: string;
  min: number;
  max: number;
  /** What its values are multiples of, if anything. */
  step?: number;
  /** Its value when the scenario is first loaded. */
  value: number;
  /**
   * Whether changing it runs the script again, with the new value, once the
   * slider is let go of. A slider has this or `onChange`.
   */
  restart?: boolean;
  /**
   * What to call with its new value as it changes, while the scenario runs,
   * the simulation in reach from it. A slider has this or `restart`.
   */
  onChange?: (value: number) => void;
}

/**
 * Makes a slider, and returns its value: what it was set to when the script
 * last ran, or else `value`.
 */
declare function slider(slider: Slider): number;

/** A checkbox shown beside the scenario. */
interface Checkbox {
  /** Its label, which no other control of the script's may have. */
  name: string;
  /** Whether it is checked when the scenario is first loaded. */
  value: boolean;
  /**
   * Whether changing it runs the script again, with its new value. A checkbox
   * has this or `onChange`.
   */
  restart?: boolean;
  /**
   * What to call with whether it is checked as it changes, while the scenario
   * runs, the simulation in reach from it. A checkbox has this or `restart`.
   */
  onChange?: (checked: boolean) => void;
}

/**
 * Makes a checkbox, and returns whether it is checked: as it was left when the
 * script last ran, or else `value`.
 */
declare function checkbox(checkbox: Checkbox): boolean;

/** A choice of one of several options, shown beside the scenario. */
interface Choice {
  /** Its label, which no other control of the script's may have. */
  name: string;
  /** Its options, each named differently, at least one. */
  options: string[];
  /** The option chosen when the scenario is first loaded. */
  value: string;
  /**
   * Whether changing it runs the script again, with its new option. A choice
   * has this or `onChange`.
   */
  restart?: boolean;
  /**
   * What to call with the option chosen as it changes, while the scenario
   * runs, the simulation in reach from it. A choice has this or `restart`.
   */
  onChange?: (option: string) => void;
}

/**
 * Makes a choice, and returns the option chosen: as it was left when the
 * script last ran, if that is still one of its options, or else `value`.
 */
declare function choice(choice: Choice): string;
