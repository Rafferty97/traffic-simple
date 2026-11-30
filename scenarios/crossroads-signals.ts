// name: Crossroads, signals, right-turn bays
// The uncontrolled crossroads, with traffic lights: four roads, two lanes each
// way either side of a median, a right-turn bay forking off the inner lane by
// the median, 50 m out; the kerb lane turns left or goes straight on, the inner
// lane goes straight on, and the bay turns right. North–south traffic goes,
// its turns right filtering through gaps in the oncoming traffic, then those
// turns get an arrow of their own while the rest is held; then east–west the
// same. Traffic keeps left, and each vehicle chooses at random at each fork.

const width = 3.5;
// How far out from the centre each road starts, how long it is, and how far
// out from its mouth its bay forks off.
const mouth = 15;
const length = 150;
const bay = 50;

const net = new Network(Side.Left);
const lane = (offset: number): RoadLane => ({
  profile: { offset: (width / 4) * offset, left: width / 2, right: width / 2 },
});
// East, north, west and south, each road's path running out from the
// crossroads: its forward lanes going out on its left, inner then kerb, and
// its reverse lanes coming in on its right, inner then kerb. Each is two
// roads: the stretch by the crossroads, with the bay, and the far one, joined
// end to start, so the far road's inner lane coming in meets both the bay
// and the inner lane beside it, and forks.
const forward = [lane(6), lane(10)];
const near: RoadId[] = [];
const far: RoadId[] = [];
for (let k = 0; k < 4; k++) {
  const [x, y] = [Math.cos((k * Math.PI) / 2), Math.sin((k * Math.PI) / 2)];
  const round = (v: number) => Math.round(v * 1e6) / 1e6;
  const at = (d: number): Point => [round(d * x), round(d * y)];
  const nearRoad = net.addRoad({
    path: new Path(at(mouth)).lineTo(at(mouth + bay)),
    speedLimit: kmh(50),
    forward,
    reverse: [
      // The bay: by the median at the crossroads, easing out of the inner
      // lane from where it forks off.
      {
        profile: [
          { s: 20, offset: (-1 * width) / 2, left: width / 2, right: width / 2 },
          { s: bay, offset: (-3 * width) / 2, left: width / 2, right: width / 2 },
        ],
      },
      // Marked, so its edge is drawn where the bay opens off it.
      { ...lane(-6), marked: true },
      lane(-10),
    ],
  });
  const farRoad = net.addRoad({
    path: new Path(at(mouth + bay)).lineTo(at(mouth + length)),
    speedLimit: kmh(50),
    forward,
    reverse: [lane(-6), lane(-10)],
  });
  net.join(nearRoad, farRoad);
  near.push(nearRoad);
  far.push(farRoad);
}

// From each road the same: its lanes coming in from the kerb, and the exits
// numbered from the left, each road's from the kerb: the left road's kerb and
// inner lanes out are 0 and 1, straight on's 2 and 3, the right road's 4 and
// 5, and its own, the U-turns, 6 and 7.
const crossroads = net.addIntersection(near);
type Ways = { through: ConnectionId[]; right: ConnectionId[] };
const [east, north, west, south]: Ways[] = near.map((road) => {
  const [kerb, middle, bayTurns] = crossroads.addLanes(road, [
    // The kerb lane turns left or goes straight on.
    [0, 1, 2],
    // The middle lane goes straight on.
    [3],
    // The bay by the median turns right.
    [4, 5],
  ]);
  return { through: [...kerb, ...middle], right: bayTurns };
});

// Each way: its turns left and straight on one movement; its turns right
// another, pulling in 3 m before they turn and, while the oncoming traffic is
// green too, waiting for gaps in it; green together, then the turns right
// alone, on an arrow.
const auto = { amber: "auto", clearance: "auto" } as const;
const way = (a: Ways, b: Ways) => {
  crossroads.shape([...a.right, ...b.right], { leadIn: 3 });
  crossroads.unprotected(a.right, b.through);
  crossroads.unprotected(b.right, a.through);
  const through = crossroads.movement([...a.through, ...b.through], auto);
  const rights = crossroads.movement([...a.right, ...b.right], auto);
  return [
    { green: [through, rights], duration: 25 },
    { green: [rights], duration: 8 },
  ];
};
crossroads.signals([...way(north, south), ...way(east, west)]);
// Arrows where a lane's ways aren't the default: the bays, which only turn
// right.
crossroads.inferAllArrows();

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream along each road, split between its far road's two lanes
// coming in, each road with a slider for its rate.
const demand = new Demand(1);
["East", "North", "West", "South"].forEach((name, k) => {
  const perHour = slider({
    name: `${name} road, veh/h`,
    min: 0,
    max: 2400,
    step: 50,
    value: 400,
    onChange: (perHour) => flows.forEach((flow) => demand.setRate(flow, perHour / 2)),
  });
  const flows = [2, 3].map((i) =>
    demand.flow({ lane: compiled.lanes(far[k], i)[0], perHour: perHour / 2 }),
  );
});
run(sim, [demand]);
