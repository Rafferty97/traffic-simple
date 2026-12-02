// name: Crossroads, priority
// Four roads, one lane each way, meeting at a crossroads where the east–west
// road has priority: the north road has a stop sign and the south road a
// give-way sign, each giving way to the main road's traffic and taking turns
// with the other. Traffic keeps left, and turning right off the main road,
// across its oncoming traffic, waits inside the crossroads for a gap in it.
// Each vehicle chooses its way at random.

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
// turns right: the exits numbered from the left.
const crossroads = net.addIntersection(roads);
const [east, north, west, south] = roads.map((road) => crossroads.addLanes(road, [[0, 1, 2]])[0]);
crossroads.priority([...east, ...west], 1);
crossroads.sign(north, "Stop");
crossroads.sign(south, "GiveWay");
// Turning right off the main road waits for the oncoming left turn and
// straight on.
const [left, straight, right] = [0, 1, 2];
crossroads.unprotected([east[right]], [west[left], west[straight]]);
crossroads.unprotected([west[right]], [east[left], east[straight]]);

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
    // As much as the side roads can take, their drivers judging gaps a
    // second or two more cautiously than the Highway Capacity Manual has.
    value: k % 2 === 0 ? 400 : 150,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(roads[k], 1)[0], perHour });
});
run(sim, [demand]);
