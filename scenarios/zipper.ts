// name: Two lanes zipping into one
// A two-lane road whose outer lane eases in over the inner one, from 150 m to
// 230 m along, until the two are one, and runs on as a one-lane road. Where
// the lanes overlap there is no line between them, and traffic takes turns.

const net = new Network(Side.Left);
net.centreLines("Double");

const width = 3.5;
const inner: RoadLane = { profile: { offset: 0, left: width / 2, right: width / 2 } };
const outer: RoadLane = {
  profile: [
    { s: 150, offset: width, left: width / 2, right: width / 2 },
    { s: 240, offset: 0, left: width / 2, right: width / 2 },
  ],
};
const two = net.addRoad({
  path: new Path([0, 0]).lineTo([250, 0]),
  speedLimit: kmh(60),
  forward: [inner, outer],
});
const one = net.addRoad({
  path: new Path([250, 0]).lineTo([450, 0]),
  speedLimit: kmh(60),
  forward: [inner],
});
net.join(two, one);

const compiled = compile(net);
const sim = compiled.simulate();
// A steady stream into each lane, each with a slider for its rate.
const demand = new Demand(1);
for (const [lane, name] of ["Through", "Ending"].entries()) {
  const perHour = slider({
    name: `${name} lane, veh/h`,
    min: 0,
    max: 2400,
    step: 50,
    value: 600,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(two, lane)[0], perHour });
}
run(sim, [demand]);
