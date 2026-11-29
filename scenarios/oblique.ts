// name: Crossroads, oblique, signals
// Two roads crossing at 60°, one lane each way, meeting at signals: each
// road's end cut across it parallel to the road it meets, and its stop line
// set back from there. One road's traffic goes, then the other's, each way's
// turns across the oncoming traffic filtering through gaps in it. Traffic keeps
// left, and each vehicle chooses its way at random.

const width = 3.5;
// The angle between the roads, how far out from the centre each starts, along
// it, and how long it is.
const crossing = Math.PI / 3;
const mouth = 9;
const length = 150;
// How far back from each road's end its stop line is.
const setBack = 2;

const net = new Network(Side.Left);
const lane = (offset: number): RoadLane => ({
  profile: { offset, left: width / 2, right: width / 2 },
});
// Out from the centre at 0°, 60°, 180° and 240°, each road's path running out
// from the crossroads, its forward lane going out on its left and its reverse
// lane coming in on its right; its start cut parallel to the road it meets,
// the line at the other road's angle, less this one's and a right angle.
const angles = [0, crossing, Math.PI, Math.PI + crossing];
const roads: RoadId[] = angles.map((angle, k) => {
  const [x, y] = [Math.cos(angle), Math.sin(angle)];
  const at = (d: number): Point => [d * x, d * y];
  const other = angles[(k + 1) % 4];
  // Within a quarter turn either way of square.
  const skew = ((((other - angle - Math.PI / 2) % Math.PI) + 1.5 * Math.PI) % Math.PI) - Math.PI / 2;
  return net.addRoad({
    path: new Path(at(mouth)).lineTo(at(mouth + length)),
    speedLimit: kmh(50),
    forward: [lane(width / 2)],
    reverse: [lane(-width / 2)],
    skew: { start: skew },
  });
});

// From each road, its one lane coming in turns left, goes straight on or
// turns right: the exits numbered from the left.
const crossroads = net.addIntersection(roads);
for (const road of roads) {
  crossroads.setBack(road, setBack);
}
const [first, second, third, fourth] = roads.map(
  (road) => crossroads.addLanes(road, [[0, 1, 2]])[0],
);
const [left, straight, right] = [0, 1, 2];

// Each road: its turns right pull in 3 m before turning, and wait for a gap in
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
crossroads.signals([way(first, third), way(second, fourth)]);
crossroads.inferAllArrows();

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream along each road, each with a slider for its rate.
const demand = new Demand(1);
["0°", "60°", "180°", "240°"].forEach((name, k) => {
  const perHour = slider({
    name: `${name} road, veh/h`,
    min: 0,
    max: 1800,
    step: 50,
    value: 200,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(roads[k], 1)[0], perHour });
});
run(sim, [demand]);
