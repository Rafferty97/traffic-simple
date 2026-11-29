// name: Crossroads, oblique, signals
// An east–west road, one lane each way, crossed at 60° by one of two lanes
// each way, meeting at signals: each road's end cut across it parallel to the
// road it meets, and its stop line set back from there. On the crossing road,
// the kerb lane coming in turns left or goes straight on, and the inner lane
// turns right. The east road's traffic goes, then the west's, each every way,
// their turns right protected; then the crossing road's, both ways, its turns
// right filtering through gaps in the oncoming traffic. Traffic keeps left, and
// each vehicle chooses its way at random.

const width = 3.5;
// The angle between the roads, and how long each is.
const crossing = Math.PI / 3;
const length = 150;
// How far back from each road's end its stop line is.
const setBack = 2;

const net = new Network(Side.Left);
const lane = (offset: number): RoadLane => ({
  profile: { offset, left: width / 2, right: width / 2 },
});
// East, the crossing road's north-east arm, west and its south-west arm: how
// far out from the centre each starts, along it, clear of the other road, and
// its lanes each way, inner first.
const arms = [
  { angle: 0, mouth: 12, lanes: 1 },
  { angle: crossing, mouth: 9, lanes: 2 },
  { angle: Math.PI, mouth: 12, lanes: 1 },
  { angle: Math.PI + crossing, mouth: 9, lanes: 2 },
];
// Each road's path running out from the crossroads, its forward lanes going
// out on its left and its reverse lanes coming in on its right; its start cut
// parallel to the road it meets: at that road's angle, less its own and a
// right angle, within a quarter turn either way of square.
const roads: RoadId[] = arms.map(({ angle, mouth, lanes }, k) => {
  const [x, y] = [Math.cos(angle), Math.sin(angle)];
  const at = (d: number): Point => [d * x, d * y];
  const other = arms[(k + 1) % 4].angle;
  const skew = ((((other - angle - Math.PI / 2) % Math.PI) + 1.5 * Math.PI) % Math.PI) - Math.PI / 2;
  const offsets = [...Array(lanes).keys()].map((i) => (i + 0.5) * width);
  return net.addRoad({
    path: new Path(at(mouth)).lineTo(at(mouth + length)),
    speedLimit: kmh(50),
    forward: offsets.map((offset) => lane(offset)),
    reverse: offsets.map((offset) => lane(-offset)),
    skew: { start: skew },
  });
});

// Each road's connections, its lanes coming in from the kerb, and the exits
// numbered from the left, each road's from its kerb lane: from the east and
// west, left into the crossing road's kerb lane, straight on, and right into
// its inner lane; from the crossing road, its kerb lane left and straight on
// into the kerb lane, and its inner lane right.
const crossroads = net.addIntersection(roads);
for (const road of roads) {
  crossroads.setBack(road, setBack);
}
type Ways = { left: ConnectionId; straight: ConnectionId; right: ConnectionId };
const [east, northEast, west, southWest]: Ways[] = roads.map((road, k) => {
  if (arms[k].lanes === 1) {
    const [[left, straight, right]] = crossroads.addLanes(road, [[0, 2, 4]]);
    return { left, straight, right };
  }
  const [[left, straight], [right]] = crossroads.addLanes(road, [[0, 1], [3]]);
  return { left, straight, right };
});

// Each side of the east–west road on its own, every way one movement, its
// turns right protected, as the other side is held.
const auto = { amber: "auto", clearance: "auto" } as const;
const side = (a: Ways) => ({
  green: [crossroads.movement([a.left, a.straight, a.right], auto)],
  duration: 12,
});
// The crossing road both ways: its turns right pull in 3 m before turning, and
// wait for a gap in the oncoming left turns and straight on; and its left
// turns and straight on one movement, its turns right another, green together.
const both = (a: Ways, b: Ways) => {
  crossroads.shape([a.right, b.right], { leadIn: 3 });
  crossroads.unprotected([a.right], [b.left, b.straight]);
  crossroads.unprotected([b.right], [a.left, a.straight]);
  const through = crossroads.movement([a.left, a.straight, b.left, b.straight], auto);
  const filter = crossroads.movement([a.right, b.right], auto);
  return { green: [through, filter], duration: 25 };
};
crossroads.signals([side(east), side(west), both(northEast, southWest)]);
crossroads.inferAllArrows();

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream along each road, split between its lanes coming in, each
// road with a slider for its rate.
const demand = new Demand(1);
["East", "North-east", "West", "South-west"].forEach((name, k) => {
  const lanes = arms[k].lanes;
  const perHour = slider({
    name: `${name} road, veh/h`,
    min: 0,
    max: 1800,
    step: 50,
    value: 200 * lanes,
    onChange: (perHour) => flows.forEach((flow) => demand.setRate(flow, perHour / lanes)),
  });
  const flows = [...Array(lanes).keys()].map((i) =>
    demand.flow({ lane: compiled.lanes(roads[k], lanes + i)[0], perHour: perHour / lanes }),
  );
});
run(sim, [demand]);
