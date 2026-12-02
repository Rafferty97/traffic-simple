// name: A ring road
// A ring road of two halves, each joined to the other, since a loop needs at
// least two lanes, its lanes clockwise, as many as its slider says, the inner
// one 1000 m round: about 160 m across, roomy enough for vehicles to
// accelerate, settle into gaps and change lanes.

const circumference = 1000;
const lanes = slider({ name: "Lanes", min: 1, max: 6, step: 1, value: 4, restart: true });
const width = 3.5;
const r = circumference / (2 * Math.PI);

// Half a turn clockwise from the east, and half from the west.
const halves = [
  new Path([r, 0]).arcTo([0, 0], -Math.PI),
  new Path([-r, 0]).arcTo([0, 0], -Math.PI),
];

const net = new Network(Side.Left);
net.centreLines("Double");

// Going clockwise, the lanes outward of the path are on its left.
const forward: RoadLane[] = [];
for (let i = 0; i < lanes; i++) {
  forward.push({ profile: { offset: width * i, left: width / 2, right: width / 2 } });
}
const [east, west] = halves.map((path) => net.addRoad({ path, speedLimit: kmh(50), forward }));
net.join(east, west);
net.join(west, east);

const compiled = compile(net);
const sim = compiled.simulate();
const perLane = 20;
for (let i = 0; i < lanes; i++) {
  for (let j = 0; j < perLane; j++) {
    // Staggered across the lanes, round the ring, measured along its path.
    const s = (circumference * (j + i / lanes)) / perLane;
    const [road, along] = s < circumference / 2 ? [east, s] : [west, s - circumference / 2];
    sim.insert(VehicleSpec.PASSENGER_CAR, Driver.DEFAULT, compiled.place(road, i, along, kmh(40)));
  }
}

// A ring has nowhere to enter: its traffic is what it starts with.
run(sim);
