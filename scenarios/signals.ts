// name: Crossroads, signals
// Four roads, one lane each way, meeting at signals: north–south, then
// east–west, each way's left turns and straight on going together, and its
// turns right, across the oncoming traffic, filtering through gaps in it in
// the same phase, waiting for them inside the crossroads. A box on the east
// road is kept clear by the queue there. Traffic keeps left, and each vehicle
// chooses its way at random.

const width = 3.5;
// How far out from the centre each road starts, and how long it is.
const mouth = 10;
const length = 150;

const net = new Network(Side.Left);
const lane = (offset: number): RoadLane => ({
  profile: { offset, left: width / 2, right: width / 2 },
});
// East, north, west and south, each road's path running out from the
// crossroads: its forward lane going out on its left, its reverse lane coming
// in on its right.
const roads: RoadId[] = [];
for (let k = 0; k < 4; k++) {
  const [x, y] = [Math.cos((k * Math.PI) / 2), Math.sin((k * Math.PI) / 2)];
  const round = (v: number) => Math.round(v * 1e6) / 1e6;
  const at = (d: number): Point => [round(d * x), round(d * y)];
  roads.push(
    net.addRoad({
      path: new Path(at(mouth)).lineTo(at(mouth + length)),
      speedLimit: kmh(50),
      forward: [lane(width / 2)],
      reverse: [lane(-width / 2)],
    }),
  );
}

// From each road, its one lane coming in turns left, goes straight on or
// turns right: the exits numbered from the left.
const crossroads = net.addIntersection(roads);
const [east, north, west, south] = roads.map((road) => crossroads.addLanes(road, [[0, 1, 2]])[0]);
const [left, straight, right] = [0, 1, 2];

// Each way: its turns right pull in 3 m before turning, and wait for a gap in
// the oncoming left turns and straight on; and its left turns and straight on
// one movement, its turns right another, green together.
const auto = { amber: "auto", clearance: "auto" } as const;
const way = (a: ConnectionId[], b: ConnectionId[]) => {
  crossroads.shape([a[right], b[right]], { leadIn: 3 });
  crossroads.unprotected([a[right]], [b[left], b[straight]]);
  crossroads.unprotected([b[right]], [a[left], a[straight]]);
  const through = crossroads.movement([a[left], a[straight], b[left], b[straight]], auto);
  const filter = crossroads.movement([a[right], b[right]], auto);
  return { green: [through, filter], duration: 25 };
};
crossroads.signals([way(north, south), way(east, west)]);

// On the east road, a box kept clear for traffic coming in, from 20 m to 30 m
// out, as across a driveway's mouth: a queue at red leaves it clear.
net.keepClear(roads[0], { from: 20, to: 30, direction: "reverse" });

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream along each road, each with a slider for its rate.
const demand = new Demand(1);
["East", "North", "West", "South"].forEach((name, k) => {
  const perHour = slider({
    name: `${name} road, veh/h`,
    min: 0,
    max: 1800,
    step: 50,
    // About as much as one lane in carries, a turner waiting for a gap
    // holding up the traffic behind it.
    value: 200,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(roads[k], 1)[0], perHour });
});
run(sim, [demand]);
