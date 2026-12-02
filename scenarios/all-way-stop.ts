// name: Crossroads, all-way stop
// Four roads, one lane each way, meeting at a crossroads with a stop sign on
// every road and none with priority: each driver stops, then goes in the
// order they came to rest at their lines, taking turns with every other whose
// way crosses theirs. Traffic keeps left, and each vehicle chooses its way at
// random.

const width = 3.5;
// How far out from the centre each road starts, and how long it is.
const mouth = 10;
const length = 150;

const net = new Network(Side.Left);
net.centreLines("Double");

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
// turns right: the exits numbered from the left. Every connection stops, at
// the same level, so each takes turns with every other it crosses.
const crossroads = net.addIntersection(roads);
const connections = roads.map((road) => crossroads.addLanes(road, [[0, 1, 2]])[0]);
crossroads.sign(connections.flat(), "Stop");

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream along each road, each with a slider for its rate.
const demand = new Demand(1);
["East", "North", "West", "South"].forEach((name, k) => {
  const perHour = slider({
    name: `${name} road, veh/h`,
    min: 0,
    max: 1200,
    step: 50,
    value: 150,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(roads[k], 1)[0], perHour });
});
run(sim, [demand]);
