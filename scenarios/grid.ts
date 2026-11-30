// name: A grid of crossroads
// A grid of crossroads joined by two-way roads, driving on the left, with a
// road out from each crossroads on its edge. The crossroads alternate as a
// chessboard does, from the south-west corner: signalised, each phase 25 to
// 35 s, varying from one to the next so they don't change in step, turns right
// filtering through gaps in the oncoming traffic; and by priority, the
// east–west road having it and the north–south one giving way. Every lane
// coming in goes straight on; the kerb lane turns left too, and the lane by
// the centre line right. Traffic comes in along every road from the edge, each
// vehicle choosing its way at random. The grid's size, its roads' lengths and
// lanes are sliders, each running the script again.

const columns = slider({ name: "Columns", min: 1, max: 10, step: 1, value: 4, restart: true });
const rows = slider({ name: "Rows", min: 1, max: 10, step: 1, value: 4, restart: true });
const link = slider({
  name: "Road between crossroads, m",
  min: 20,
  max: 500,
  step: 10,
  value: 100,
  restart: true,
});
const lanes = slider({ name: "Lanes each way", min: 1, max: 3, step: 1, value: 1, restart: true });

const width = 3.5;
// From a crossroads' centre to where each road meeting it ends: its lanes
// across, and room beyond them.
const half = lanes * width + 6;
const spacing = link + 2 * half;
// How far the roads out from the edge reach.
const edgeLength = 200;

const net = new Network(Side.Left);
// `lanes` lanes one way, from the centre line outward, on the path's left
// (`side` 1) or right (-1).
const oneWay = (side: number): RoadLane[] =>
  Array.from({ length: lanes }, (_, i) => ({
    profile: { offset: side * width * (i + 0.5), left: width / 2, right: width / 2 },
  }));
const road = (from: Point, to: Point): RoadId =>
  net.addRoad({
    path: new Path(from).lineTo(to),
    speedLimit: kmh(50),
    forward: oneWay(1),
    reverse: oneWay(-1),
  });
const centre = (i: number, j: number): Point => [i * spacing, j * spacing];
const offset = ([x, y]: Point, d: number, k: number): Point => {
  const round = (v: number) => Math.round(v * 1e6) / 1e6;
  return [round(x + d * Math.cos((k * Math.PI) / 2)), round(y + d * Math.sin((k * Math.PI) / 2))];
};

// The roads between neighbouring crossroads, east from each with one to its
// east, and north from each with one to its north.
const east: RoadId[][] = [];
const north: RoadId[][] = [];
for (let i = 0; i < columns; i++) {
  east.push([]);
  north.push([]);
  for (let j = 0; j < rows; j++) {
    const c = centre(i, j);
    if (i + 1 < columns) east[i][j] = road(offset(c, half, 0), offset(c, half + link, 0));
    if (j + 1 < rows) north[i][j] = road(offset(c, half, 1), offset(c, half + link, 1));
  }
}

// A crossroads' phase durations, from its index, each 25 to 35 s.
const durations = (k: number): [number, number] => {
  let z = Math.imul(k + 1, 0x9e3779b9);
  z = Math.imul(z ^ (z >>> 16), 0x85ebca6b);
  z ^= z >>> 13;
  return [25 + ((z >>> 0) % 11), 25 + ((z >>> 8) % 11)];
};

type Turns = { left: ConnectionId[]; straight: ConnectionId[]; right: ConnectionId[] };
const near = (t: Turns) => [...t.left, ...t.straight];
const auto = { amber: "auto", clearance: "auto" } as const;
// Roads in from the edge, each with its lanes coming in.
const entries: RoadId[] = [];

for (let j = 0; j < rows; j++) {
  for (let i = 0; i < columns; i++) {
    const c = centre(i, j);
    // Its ways counterclockwise, from the east: a road between it and a
    // neighbour, or one in from the edge, ending at it.
    const edge = (k: number) => {
      const r = road(offset(c, half + edgeLength, k), offset(c, half, k));
      entries.push(r);
      return r;
    };
    const roads = [
      i + 1 < columns ? east[i][j] : edge(0),
      j + 1 < rows ? north[i][j] : edge(1),
      i > 0 ? east[i - 1][j] : edge(2),
      j > 0 ? north[i][j - 1] : edge(3),
    ];
    const x = net.addIntersection(roads);
    // The exits, as each way sees them from the kerb side round: the road to
    // its left, straight on, then to its right, each from its kerb lane.
    const turns: Turns[] = roads.map((from) => {
      const to: number[][] = Array.from({ length: lanes }, () => []);
      const kinds: number[][] = Array.from({ length: lanes }, () => []);
      const add = (lane: number, exit: number, kind: number) => {
        to[lane].push(exit);
        kinds[lane].push(kind);
      };
      for (let exit = 0; exit < lanes; exit++) add(0, exit, 0);
      for (let m = 0; m < lanes; m++) add(m, lanes + m, 1);
      for (let exit = 2 * lanes; exit < 3 * lanes; exit++) add(lanes - 1, exit, 2);
      const made = x.addLanes(from, to);
      const t: Turns = { left: [], straight: [], right: [] };
      made.forEach((ids, lane) =>
        ids.forEach((id, n) => [t.left, t.straight, t.right][kinds[lane][n]].push(id)),
      );
      return t;
    });
    // Turns right run 3 m on before turning, as drivers pull in to wait.
    x.shape(
      turns.flatMap((t) => t.right),
      { leadIn: 3 },
    );
    if ((i + j) % 2 === 0) {
      // Each road in turn, its turns right filtering through gaps in its
      // oncoming traffic.
      const d = durations(j * columns + i);
      x.signals(
        [0, 1].map((k) => {
          const [a, b] = [turns[k], turns[k + 2]];
          x.unprotected(a.right, near(b));
          x.unprotected(b.right, near(a));
          const ways = x.movement([...near(a), ...near(b)], auto);
          const filter = x.movement([...a.right, ...b.right], auto);
          return { green: [ways, filter], duration: d[k] };
        }),
      );
    } else {
      // East–west first, turning right from it next, waiting for gaps in its
      // oncoming traffic; then north–south, giving way.
      turns.forEach((t, k) => {
        const major = k % 2 === 0;
        x.priority(near(t), major ? 3 : 1);
        x.priority(t.right, major ? 2 : 0);
        if (major) x.unprotected(t.right, near(turns[(k + 2) % 4]));
        else x.sign([...near(t), ...t.right], "GiveWay");
      });
    }
    x.inferAllArrows();
  }
}

const compiled = compile(net);
const sim = compiled.simulate();

// A steady stream in along each road from the edge, split between its lanes
// coming in, with a slider for the rate.
const demand = new Demand(1);
const perHour = slider({
  name: "Each road in from the edge, veh/h",
  min: 0,
  max: 1200,
  step: 25,
  value: 200,
  onChange: (perHour) => flows.forEach((flow) => demand.setRate(flow, perHour / lanes)),
});
const flows = entries.flatMap((r) =>
  Array.from({ length: lanes }, (_, l) =>
    demand.flow({ lane: compiled.lanes(r, l)[0], perHour: perHour / lanes }),
  ),
);
run(sim, [demand]);
