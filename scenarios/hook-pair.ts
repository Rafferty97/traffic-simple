// name: Hook turns, a symmetric pair
// The hook-turn crossroads with no other traffic: each time north–south goes
// green, a car from the north and one from the south, level with each other,
// at the same distance from their stop lines and the same speed, both turning
// right by a hook turn. Each slides into its bay across where the other's turn
// will later run, waits there for east–west, then turns. With the checkbox,
// east–west does the same on its green.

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
const both = checkbox({ name: "East–west pairs too", value: false, restart: true });
const distance = slider({ name: "Start back from the line, m", min: 20, max: 150, step: 5, value: 60, restart: true });

// Each road's lane out, as a destination: a car turning right from a road
// leaves by the road on its right, the next counterclockwise round.
const exits = roads.map((road) => sim.addDestination(compiled.lanes(road, 0)));
const rightOf = (k: number) => (k + 1) % 4;
const signals = [eastWest, northSouth].map((m) => compiled.movement(crossroads, m)!);
const pair = (a: number) => {
  for (const k of [a, a + 2]) {
    const at = compiled.place(roads[k], 1, distance, kmh(40));
    sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, {
      ...at,
      route: { Destination: exits[rightOf(k)] },
    });
  }
};
// On each green, a pair from that axis.
let lights = signals.map((s) => sim.light(s).light);
const release = (sim: Simulation) => {
  signals.forEach((signal, a) => {
    const light = sim.light(signal).light;
    if (light === "green" && lights[a] !== "green" && (a === 1 || both)) pair(a);
    lights[a] = light;
  });
};
run(sim, [release]);
