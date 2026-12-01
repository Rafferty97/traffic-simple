// name: Hook turns, every way
// The hook-turn crossroads with a steady stream into every road, every car
// turning right by a hook turn: sliding into its bay, waiting there for the
// road across to go green, then turning ahead of it, while the turners from
// the other roads slide in and turn around it. Signals: north–south, then
// east–west, each road's hook turns waiting for the other's green.

const width = 3.5;
const mouth = 15;
const length = 200;
const offset = 5 + width / 2;

const net = new Network(Side.Left);
const lane = (offset: number): RoadLane => ({
  profile: { offset, left: width / 2, right: width / 2 },
});
// East, north, west and south, each running out from the crossroads: its
// forward lane going out on its left, its reverse lane coming in.
const roads: RoadId[] = [0, 1, 2, 3].map((k) => {
  const [x, y] = [Math.cos((k * Math.PI) / 2), Math.sin((k * Math.PI) / 2)];
  const round = (v: number) => Math.round(v * 1e6) / 1e6;
  const at = (d: number): Point => [round(d * x), round(d * y)];
  return net.addRoad({
    path: new Path(at(mouth)).lineTo(at(mouth + length)),
    speedLimit: kmh(50),
    forward: [lane(offset)],
    reverse: [lane(-offset)],
  });
});

// From each road: left, straight on, and right by a hook turn.
const crossroads = net.addIntersection(roads);
const ways = roads.map((road) => {
  const [[left, straight, right]] = crossroads.addLanes(road, [[0, 1, 2]]);
  return { left, straight, right };
});
const auto = { amber: "auto", clearance: "auto" } as const;
const axis = (a: number) => [ways[a], ways[a + 2]];
const [eastWest, northSouth] = [0, 1].map((a) =>
  crossroads.movement(
    axis(a).flatMap((w) => [w.left, w.straight, w.right]),
    auto,
  ),
);
const bay = { over: 5.5, from: 12, to: mouth + offset - 3 + 0.9 + 1 };
crossroads.hook(axis(0).map((w) => w.right), { waitFor: northSouth, bay });
crossroads.hook(axis(1).map((w) => w.right), { waitFor: eastWest, bay });
crossroads.signals([
  { green: [northSouth], duration: 30 },
  { green: [eastWest], duration: 30 },
]);

const compiled = compile(net);
const sim = compiled.simulate();

// Into each road's lane, every car bound for the road on its right, the next
// counterclockwise round, at a rate a slider sets.
const exits = roads.map((road) => sim.addDestination(compiled.lanes(road, 0)));
const demand = new Demand(1);
const perHour = slider({
  name: "Cars per road, veh/h",
  min: 0,
  max: 600,
  step: 25,
  value: 100,
  onChange: (perHour) => flows.forEach((flow) => demand.setRate(flow, perHour)),
});
const flows = roads.map((road, k) =>
  demand.flow({ lane: compiled.lanes(road, 1)[0], perHour, to: exits[(k + 1) % 4] }),
);
run(sim, [demand]);
