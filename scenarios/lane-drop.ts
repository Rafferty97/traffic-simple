// name: A lane dropped
// A two-lane road whose outer lane is dropped, easing in over the inner one
// from 150 m to 230 m along, and runs on as a one-lane road. The lane going on
// is marked, so its edge is drawn beside the taper and the dropped lane reads
// as ending, and drivers bound for the road's end change out of the dropped
// lane before its taper where they can, going through it where they can't.

const net = new Network(Side.Left);
net.centreLines("Double");

const width = 3.5;
const inner: RoadLane = { profile: { offset: 0, left: width / 2, right: width / 2 } };
const outer: RoadLane = {
  profile: [
    { s: 150, offset: width, left: width / 2, right: width / 2 },
    { s: 240, offset: 0, left: width / 2, right: width / 2 },
  ],
  dropped: true,
};
const two = net.addRoad({
  path: new Path([0, 0]).lineTo([250, 0]),
  speedLimit: kmh(60),
  forward: [{ ...inner, marked: true }, outer],
});
const one = net.addRoad({
  path: new Path([250, 0]).lineTo([450, 0]),
  speedLimit: kmh(60),
  forward: [inner],
});
net.join(two, one);

const compiled = compile(net);
const sim = compiled.simulate();
const end = sim.addDestination(compiled.lanes(one, 0));
// A steady stream into each lane, bound for the road's end, each with a
// slider for its rate.
const demand = new Demand(1);
for (const [lane, name] of ["Through", "Dropped"].entries()) {
  const perHour = slider({
    name: `${name} lane, veh/h`,
    min: 0,
    max: 2400,
    step: 50,
    value: 600,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(two, lane)[0], perHour, to: end });
}
run(sim, [demand]);
