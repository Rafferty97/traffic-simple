// name: A straight road, two lanes each way
// A 600 m road, with a steady stream into each lane.

const net = new Network(Side.Left);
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
// A steady stream into each lane.
const demand = new Demand(1);
for (let lane = 0; lane < road.laneCount(); lane++) {
  demand.flow({ lane: compiled.lanes(road, lane)[0], perHour: 800 });
}
run(sim, [demand]);
