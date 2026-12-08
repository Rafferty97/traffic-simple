// name: Roundabout, single lane
// Four roads, one lane each way either side of a splitter island, meeting at
// a single-lane roundabout. Traffic keeps left, going round clockwise, and
// gives way to vehicles already on the roundabout, as Australian road rules
// have it. The ring is a road between each two arms, and each arm meets it at
// an intersection of its own: the ring's traffic going on has priority, and
// traffic coming in from the arm gives way to it. Each vehicle is bound for an
// exit, chosen at random, other than the one it came in by.

const width = 3.5;
// The ring's centreline's radius and its lane's width: wide enough for a car's
// rear wheels cutting inside it.
const radius = 15;
const ringWidth = 5.5;
// How far each arm's lanes are either side of its axis, apart by a splitter
// island, how far out from the centre each arm starts, and how long it is.
// Toward the ring the island widens, each lane curving out: the way in
// swinging toward the way traffic goes round, so a driver waiting to give way
// already faces partly round the ring. The flare: how long it is, how much
// further out each lane is at the ring, and how far each lane is turned there,
// in radians.
const apart = width / 2 + 1;
const mouth = 20;
const length = 150;
const flare = { length: 15, out: 1.5, turn: 0.35 };
// How far round the ring either side of an arm's axis its intersection
// reaches, in radians: between, the ring is a road.
const span = 0.55;

const net = new Network(Side.Left);
net.centreLines("Single");

const round = (v: number) => Math.round(v * 1e6) / 1e6;
const polar = (r: number, angle: number): Point => [
  round(r * Math.cos(angle)),
  round(r * Math.sin(angle)),
];

// East, north, west and south, each arm's path running out from the
// roundabout: its two-way road beyond the flare, its forward lane going out on
// its left, its reverse lane coming in on its right, either side of a splitter
// island; and in the flare, each lane a one-way road of its own, curving from
// the two-way road's lane to the ring, its path running out from the ring too.
const angles = [0, 1, 2, 3].map((k) => (k * Math.PI) / 2);
const lane = (offset: number): RoadLane[] => [
  { profile: { offset, left: width / 2, right: width / 2 } },
];
const arms = angles.map((angle) => {
  const [u, v] = [polar(1, angle), polar(1, angle + Math.PI / 2)];
  // `along` out from the centre and `across` to the left of the way out.
  const at = (along: number, across: number): Point => [
    round(along * u[0] + across * v[0]),
    round(along * u[1] + across * v[1]),
  ];
  const road = net.addRoad({
    path: new Path(at(mouth + flare.length, 0)).lineTo(at(mouth + length, 0)),
    speedLimit: kmh(50),
    forward: lane(apart),
    reverse: lane(-apart),
  });
  // Each lane of the flare from the ring, `side` 1 for the way out and -1 for
  // the way in, turned away from the axis at the ring, so the way in heads
  // round the ring as it comes in, and straight at the two-way road.
  const flared = (side: number) => {
    const reach = flare.length / 3;
    const [c, s] = [Math.cos(flare.turn), Math.sin(flare.turn)];
    const path = new Path(at(mouth, side * (apart + flare.out))).cubicTo(
      at(mouth + reach * c, side * (apart + flare.out - reach * s)),
      at(mouth + flare.length - reach, side * apart),
      at(mouth + flare.length, side * apart),
    );
    const id = net.addRoad({
      path,
      speedLimit: kmh(50),
      forward: side > 0 ? lane(0) : [],
      reverse: side > 0 ? [] : lane(0),
    });
    net.join(id, road);
    return id;
  };
  return { road, out: flared(1), in: flared(-1) };
});

// The ring between each arm and the next round clockwise, from where one's
// intersection ends to where the next's starts.
const ring = angles.map((angle) => {
  const from = angle + Math.PI / 2 - span;
  const sweep = Math.PI / 2 - 2 * span;
  return net.addRoad({
    path: new Path(polar(radius, from)).arcTo([0, 0], -sweep),
    speedLimit: kmh(30),
    forward: [{ profile: { offset: 0, left: ringWidth / 2, right: ringWidth / 2 } }],
  });
});

// At each arm, the ring coming in from the arm before it clockwise, the ring
// going out to the next, and the arm's ways out and in. Coming in from the
// ring, the exits from the kerb round are the arm, then on round the ring;
// coming in from the arm, the ring is its first.
angles.forEach((_, k) => {
  const into = ring[k];
  const outOf = ring[(k + 3) % 4];
  const arm = arms[k];
  const intersection = net.addIntersection([into, outOf, arm.out, arm.in]);
  const [[off, on]] = intersection.addLanes(into, [[0, 1]]);
  const [[enter]] = intersection.addLanes(arm.in, [[0]]);
  intersection.priority([off, on], 1);
  intersection.sign([enter], "GiveWay");
});

const compiled = compile(net);
const sim = compiled.simulate();

// Each arm's lane going out is a destination; vehicles come in along each arm
// bound for each of the others alike. About 400 veh/h an arm is as much as it
// takes, its drivers judging gaps a second or two more cautiously than the
// Highway Capacity Manual has.
const exits = arms.map((arm) => sim.addDestination(compiled.lanes(arm.road, 0)));
const demand = new Demand(1);
const perHour = slider({
  name: "Each arm, veh/h",
  min: 0,
  max: 800,
  step: 50,
  value: 300,
  onChange: (perHour) => streams.forEach((flow) => demand.setRate(flow, perHour / 3)),
});
const streams = arms.flatMap((arm, k) =>
  exits
    .filter((_, j) => j !== k)
    .map((to) => demand.flow({ lane: compiled.lanes(arm.road, 1)[0], perHour: perHour / 3, to })),
);
run(sim, [demand]);
