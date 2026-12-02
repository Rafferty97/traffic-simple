// name: Curves, one path shared by two roads
// One path of lines and cubic Béziers, sliced into two roads: a two-lane road
// along its first stretch, and a one-lane road narrowing on along the rest.

const path = new Path([0, 0])
  .lineTo([150, 0])
  .cubicTo([250, 0], [300, 50], [300, 150])
  .cubicTo([300, 250], [400, 300], [500, 300])
  .lineTo([650, 300]);
const split = 300;

const net = new Network(Side.Left);
net.centreLines("Double");

const wide = net.addRoad({
  path: path.slice(0, split),
  speedLimit: kmh(60),
  forward: [
    { profile: { offset: -1.75, left: 1.75, right: 1.75 } },
    { profile: { offset: -5.25, left: 1.75, right: 1.75 } },
  ],
});
const narrow = net.addRoad({
  path: path.slice(split + 0, path.length()),
  speedLimit: mph(30),
  forward: [
    { profile: { offset: -1.75, left: 1.75, right: 1.75 } },
    { profile: { offset: -5.25, left: 1.75, right: 1.75 } },
  ],
});

net.join(wide, narrow);

const compiled = compile(net);
const sim = compiled.simulate();
// A steady stream into each lane, each with a slider for its rate.
const demand = new Demand(1);
for (const [lane, name] of ["Inner", "Outer"].entries()) {
  const perHour = slider({
    name: `${name} lane, veh/h`,
    min: 0,
    max: 2400,
    step: 50,
    value: 700,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(wide, lane)[0], perHour });
}
run(sim, [demand]);
