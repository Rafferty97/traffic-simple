// name: A straight road, two lanes each way
// A 600 m road, with a steady stream into each lane.

const net = new Network(Side.Left);
net.centreLines("Double");

const road = net.addRoad({
  path: new Path([0, 0]).lineTo([600, 0]),
  speedLimit: kmh(80),
  // Driving on the left: forward lanes are to the right of the path.
  forward: [
    { profile: { offset: -1.75, left: 1.75, right: 1.75 } },
    { profile: { offset: -5.25, left: 1.75, right: 1.75 } },
  ],
  reverse: [
    { profile: { offset: 1.75, left: 1.75, right: 1.75 } },
    { profile: { offset: 5.25, left: 1.75, right: 1.75 } },
  ],
});

const compiled = compile(net);
const sim = compiled.simulate();
// A steady stream into each lane, each with a slider for its rate.
const demand = new Demand(1);
const names = ["Eastbound, inner", "Eastbound, outer", "Westbound, inner", "Westbound, outer"];
for (let lane = 0; lane < road.laneCount(); lane++) {
  const perHour = slider({
    name: `${names[lane]} lane, veh/h`,
    min: 0,
    max: 2400,
    step: 50,
    value: 800,
    onChange: (perHour) => demand.setRate(flow, perHour),
  });
  const flow = demand.flow({ lane: compiled.lanes(road, lane)[0], perHour });
}
run(sim, [demand]);
