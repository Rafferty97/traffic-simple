// name: Crossroads, uncontrolled
// Four roads, two lanes each way, meeting at a crossroads with no signs or
// signals: only the junction keeps vehicles apart. Traffic keeps left: from
// each road, the kerb lane turns left or goes straight on, and the inner lane
// goes straight on or turns right, each vehicle choosing at random.

const width = 3.5;
// How far out from the centre each road starts, and how long it is.
const mouth = 12;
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
    forward: [lane(width / 2), lane((3 * width) / 2)],
    reverse: [lane(-width / 2), lane((-3 * width) / 2)],
  });
});

// The exits, road by road: each road's inner lane going out, then its kerb
// lane. Coming in from road `k`, left is road `k + 3`, straight on `k + 2`
// and right `k + 1`, round from the east.
const crossroads = net.addIntersection(roads);
const inner = (k: number) => 2 * (k % 4);
const kerb = (k: number) => 2 * (k % 4) + 1;
roads.forEach((road, k) => {
  crossroads.addLanes(road, [
    // Its lanes coming in: the inner one, then the kerb one.
    [inner(k + 2), inner(k + 1)],
    [kerb(k + 2), kerb(k + 3)],
  ]);
});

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
