// name: U-turn bays
// One road, two lanes each way either side of a median, with an opening in
// the median midway along: coming up to it, a bay forks off each way's inner
// lane, by the median, and turns back through the opening, waiting there for
// a gap in the oncoming traffic. The kerb and inner lanes go straight on
// through. Traffic keeps left, and each vehicle chooses its way at random.

const width = 3.5;
// How far each half of the road starts from the opening's middle, how long it
// is, and how far back from the opening its bay forks off.
const mouth = 8;
const length = 150;
const bay = 50;

const net = new Network(Side.Left);
net.centreLines("Double");

// A lane `offset` quarter lane widths from the road's path.
const lane = (offset: number): RoadLane => ({
  profile: { offset: (width / 4) * offset, left: width / 2, right: width / 2 },
});

// East and west, each half's path running out from the opening: its forward
// lanes going out on its left, inner then kerb, and its reverse lanes coming
// in on its right, inner then kerb. Each half is two roads: the stretch by the
// opening, with the bay, and the far one, joined end to start, so the far
// road's inner lane coming in meets both the bay and the inner lane beside it,
// and forks.
const forward = [lane(6), lane(10)];
const near: RoadId[] = [];
const far: RoadId[] = [];
for (const x of [1, -1]) {
  const at = (d: number): Point => [x * d, 0];
  const nearRoad = net.addRoad({
    path: new Path(at(mouth)).lineTo(at(mouth + bay)),
    speedLimit: kmh(60),
    forward,
    reverse: [
      // The bay: by the median at the opening, easing out of the inner lane
      // from where it forks off.
      {
        profile: [
          { s: 20, offset: (-2 * width) / 4, left: width / 2, right: width / 2 },
          { s: bay, offset: (-6 * width) / 4, left: width / 2, right: width / 2 },
        ],
      },
      // Marked, so its edge is drawn where the bay opens off it.
      { ...lane(-6), marked: true },
      lane(-10),
    ],
  });
  const farRoad = net.addRoad({
    path: new Path(at(mouth + bay)).lineTo(at(mouth + length)),
    speedLimit: kmh(60),
    forward,
    reverse: [lane(-6), lane(-10)],
  });
  net.join(nearRoad, farRoad);
  near.push(nearRoad);
  far.push(farRoad);
}

// From each half the same: its lanes coming in from the kerb, and the exits
// numbered from the left: the other half's kerb and inner lanes out, 0 and 1,
// then its own, the U-turns, 2 and 3.
const opening = net.addIntersection(near);
const [east, west] = near.map((road) =>
  opening.addLanes(road, [
    // The kerb lane and the inner lane go straight on.
    [0],
    [1],
    // The bay turns back, into its own half's kerb lane: into the inner one
    // it would turn too sharply for its width.
    [2],
  ]),
);
// Each U-turn waits for a gap in the other way's traffic going straight on.
const uTurn = (from: ConnectionId[][]) => from[2][0];
const through = (from: ConnectionId[][]) => [from[0][0], from[1][0]];
opening.unprotected([uTurn(east)], through(west));
opening.unprotected([uTurn(west)], through(east));
// Each U-turn swept wider than by default, nearer the turning circle of a car
// than the tight hairpin the default curve makes of it.
opening.shape([uTurn(east), uTurn(west)], { reach: 2 });
// Arrows where a lane's ways aren't the default: the bays' U-turns.
opening.inferAllArrows();

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream each way, split between its far road's two lanes coming in,
// each way with a slider for its rate.
const demand = new Demand(1);
["Westbound", "Eastbound"].forEach((name, k) => {
  const perHour = slider({
    name: `${name}, veh/h`,
    min: 0,
    max: 3000,
    step: 50,
    value: 800,
    onChange: (perHour) => flows.forEach((flow) => demand.setRate(flow, perHour / 2)),
  });
  const flows = [2, 3].map((i) =>
    demand.flow({ lane: compiled.lanes(far[k], i)[0], perHour: perHour / 2 }),
  );
});
run(sim, [demand]);
