// name: Hook turns
// A Melbourne crossroads, after William and Collins Streets, made symmetric:
// two two-way roads crossing square, one lane each way, with a tram track each
// way down the middle. Each lane coming in turns left, goes straight on, and
// turns right by a hook turn: sliding left into a bay in the middle of the
// near-side road's mouth, waiting there for that road's traffic going
// straight on to go green, then turning ahead of it, crawling forward as it
// steers to lock. Trams go straight through on their road's lights. Signals:
// north–south, then east–west, its hook turns each waiting for the other.
// Traffic keeps left; half the cars go straight on, a quarter turn each way.

const width = 3.5;
// How far each road starts from the centre: room for a turner to slide over
// into its bay and wait there. And how far its car lanes are from its centre
// line, beyond half the room down the middle for the tracks, and its tracks.
const mouth = 15;
const length = 200;
const offset = 5 + width / 2;
const track = { offset: 1.75, width: 3.5 };

const net = new Network(Side.Left);
const lane = (offset: number, w: number): RoadLane => ({
  profile: { offset, left: w / 2, right: w / 2 },
});
// East, north, west and south, each road's path running out from the
// crossroads: its forward lanes going out on its left, the car lane by the
// kerb then the track, and its reverse lanes coming in on its right, likewise.
const roads: RoadId[] = [0, 1, 2, 3].map((k) => {
  const [x, y] = [Math.cos((k * Math.PI) / 2), Math.sin((k * Math.PI) / 2)];
  const round = (v: number) => Math.round(v * 1e6) / 1e6;
  const at = (d: number): Point => [round(d * x), round(d * y)];
  const ways = (side: number): RoadLane[] => [
    lane(side * offset, width),
    { ...lane(side * track.offset, track.width), allows: ["Tram"] },
  ];
  return net.addRoad({
    path: new Path(at(mouth)).lineTo(at(mouth + length)),
    speedLimit: kmh(50),
    forward: ways(1),
    reverse: ways(-1),
  });
});

// From each road the same. Its exits from the road on its left round, each
// road's from its kerb lane: the left road's car lane and track out are 0 and
// 1, straight on's 2 and 3, the right road's 4 and 5, its own 6 and 7. The car
// lane turns left, goes straight on and turns right; the track goes straight
// on.
const crossroads = net.addIntersection(roads);
type Ways = { left: ConnectionId; straight: ConnectionId; right: ConnectionId; tram: ConnectionId };
const ways: Ways[] = roads.map((road) => {
  const [[left, straight, right], [tram]] = crossroads.addLanes(road, [[0, 2, 4], [3]]);
  return { left, straight, right, tram };
});

// East–west, roads 0 and 2, and north–south, 1 and 3: each axis's turns one
// movement, its hook turns waiting for the other.
const auto = { amber: "auto", clearance: "auto" } as const;
const axis = (a: number) => [ways[a], ways[a + 2]];
const [eastWest, northSouth] = [0, 1].map((a) =>
  crossroads.movement(
    axis(a).flatMap((w) => [w.left, w.straight, w.right, w.tram]),
    auto,
  ),
);
// The bay: 5.5 m left of the lane in, from 12 m past its stop line, clear by
// then of the left turn from the same lane in, to its line, where a waiting
// car's front axle is 3 m short of the centreline of the lane it turns into,
// as far as full lock reaches once it has crawled forward steering to it:
// its nose 0.9 m ahead of that, and its gap to the line a metre more.
const bay = { over: 5.5, from: 12, to: mouth + offset - 3 + 0.9 + 1 };
const phase = slider({ name: "Phase, s", min: 10, max: 60, step: 5, value: 30, restart: true });
crossroads.hook(
  axis(0).map((w) => w.right),
  { waitFor: northSouth, bay },
);
crossroads.hook(
  axis(1).map((w) => w.right),
  { waitFor: eastWest, bay },
);
crossroads.signals([
  { green: [northSouth], duration: phase },
  { green: [eastWest], duration: phase },
]);

const compiled = compile(net);
const sim = compiled.simulate();

// Cars into each road's car lane, at a rate a slider sets: half going straight
// on, and a quarter turning each way, each bound for its road's car lane out.
// The roads run anticlockwise round, so the road on a road's right is the
// next one round, straight on the one after, and on its left the last.
const exits = roads.map((road) => sim.addDestination(compiled.lanes(road, 0)));
const mix = [
  { round: 1, share: 0.25 },
  { round: 2, share: 0.5 },
  { round: 3, share: 0.25 },
];
const demand = new Demand(1);
const perHour = slider({
  name: "Cars per road, veh/h",
  min: 0,
  max: 1200,
  step: 50,
  value: 450,
  onChange: (perHour) => flows.forEach(({ flow, share }) => demand.setRate(flow, perHour * share)),
});
const flows = roads.flatMap((road, k) =>
  mix.map(({ round, share }) => ({
    flow: demand.flow({
      lane: compiled.lanes(road, 2)[0],
      perHour: perHour * share,
      to: exits[(k + round) % 4],
    }),
    share,
  })),
);

// A tram along each track every so often, each track to a timetable of its
// own: each tram due between half and one and a half times the interval
// after the last, its first within the first interval, and one due on a full
// track waiting for room. Random, but the same each run.
let every = slider({
  name: "Tram every, s",
  min: 20,
  max: 300,
  step: 10,
  value: 90,
  onChange: (seconds) => (every = seconds),
});
let state = 1;
// Mulberry32: a uniform number in [0, 1).
const random = () => {
  state = (state + 0x6d2b79f5) | 0;
  let t = Math.imul(state ^ (state >>> 15), 1 | state);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};
const tracks = roads.map((road) => compiled.lanes(road, 3)[0]);
const due = tracks.map(() => random() * every);
let seed = 1;
const trams = (sim: Simulation) => {
  tracks.forEach((lane, k) => {
    if (sim.time() < due[k]) return;
    const driver = { ...Driver.DEFAULT, accelNoise: 0, seed };
    if (sim.tryInsert(VehicleSpec.TRAM, driver, { lane, s: 5, speed: kmh(40) }) !== null) {
      seed += 1;
      due[k] = sim.time() + every * (0.5 + random());
    }
  });
};
run(sim, [demand, trams]);
