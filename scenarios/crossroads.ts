// name: Crossroads, uncontrolled
// Four roads, two lanes each way, meeting at a crossroads with no signs or
// signals: only the junction keeps vehicles apart. Traffic keeps left: from
// each road, the kerb lane turns left or goes straight on, and the inner lane
// goes straight on or turns right, each vehicle choosing at random.

const width = 3.5;
// How far out from the centre each road starts, and how long it is.
const mouth = 15;
const length = 150;

const net = new Network(Side.Left);
const lane = (offset: number): RoadLane => ({
  profile: { offset, left: width / 2, right: width / 2 },
});
// East, north, west and south, each road's path running out from the
// crossroads: its forward lanes going out on its left, inner then kerb, and
// its reverse lanes coming in on its right, inner then kerb.
const roads = [0, 1, 2, 3].map((k) => {
  const [x, y] = [Math.cos((k * Math.PI) / 2), Math.sin((k * Math.PI) / 2)];
  const round = (v: number) => Math.round(v * 1e6) / 1e6;
  const at = (d: number): Point => [round(d * x), round(d * y)];
  return net.addRoad({
    path: new Path(at(mouth)).lineTo(at(mouth + length)),
    speedLimit: kmh(50),
    forward: [lane((3 * width) / 2), lane((5 * width) / 2)],
    reverse: [
      {
        profile: [
          { s: 20, offset: (-1 * width) / 2, left: width / 2, right: width / 2 },
          { s: 50, offset: (-3 * width) / 2, left: width / 2, right: width / 2 },
        ],
        dropped: true,
      },
      lane((-3 * width) / 2),
      lane((-5 * width) / 2),
    ],
  });
});

// From each road the same: its lanes coming in from the kerb, and the exits
// numbered from the left, each road's from the kerb: the left road's kerb and
// inner lanes out are 0 and 1, straight on's 2 and 3, the right road's 4 and
// 5, and its own, the U-turns, 6 and 7.
const crossroads = net.addIntersection(roads);
for (const road of roads) {
  crossroads.addLanes(road, [
    // The kerb lane turns left or goes straight on.
    [0, 2],
    // The middle lane goes straight on or turns right.
    [3, 5],
    // The bay by the median turns right.
    [5],
  ]);
}

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream along each road, split between its two lanes coming in,
// each road with a slider for its rate.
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
    demand.flow({ lane: compiled.lanes(roads[k], i)[0], perHour: perHour / 2 }),
  );
});
run(sim, [demand]);
