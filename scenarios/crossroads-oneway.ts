// name: Crossroads, one-way roads

const width = 3.5;
const mouth = 12;
const length = 250;

const net = new Network(Side.Left);
net.centreLines("Double");

const lane = (offset: number): RoadLane => ({
  profile: { offset: (width / 4) * offset, left: width / 2, right: width / 2 },
});

const west = net.addRoad({
  path: new Path([-length, 0]).lineTo([-mouth, 0]),
  speedLimit: kmh(50),
  forward: [lane(-4), lane(0), lane(4)],
});
const east = net.addRoad({
  path: new Path([mouth, 0]).lineTo([length, 0]),
  speedLimit: kmh(50),
  forward: [lane(-4), lane(0), lane(4)],
});
const north = net.addRoad({
  path: new Path([0, length]).lineTo([0, mouth]),
  speedLimit: kmh(50),
  forward: [lane(-4), lane(0), lane(4)],
});
const south = net.addRoad({
  path: new Path([0, -mouth]).lineTo([0, -length]),
  speedLimit: kmh(50),
  forward: [lane(4)],
  reverse: [lane(-4), lane(0)],
});

const crossroads = net.addIntersection([west, east, north, south]);
const westConns = crossroads.addLanes(west, [[0], [1], [2, 3]]);
const northConns = crossroads.addLanes(north, [[0], [1], [2, 3]]);
const southConns = crossroads.addLanes(south, [[0, 1], [2]]);
crossroads.inferAllArrows({ all: false });

const westMvmt = crossroads.movement(westConns.flat(), "auto");
const northMvmt = crossroads.movement(northConns.flat(), "auto");
const southMvmt = crossroads.movement(southConns.flat(), "auto");
crossroads.signals([
  { green: [westMvmt], duration: 40 },
  { green: [northMvmt], duration: 40 },
  { green: [southMvmt], duration: 25 },
]);

const compiled = compile(net);
const sim = compiled.simulate();

const demand = new Demand(1);
demand.flow({ lane: compiled.lanes(west, 0)[0], perHour: 200 });
demand.flow({ lane: compiled.lanes(west, 1)[0], perHour: 200 });
demand.flow({ lane: compiled.lanes(west, 2)[0], perHour: 200 });
demand.flow({ lane: compiled.lanes(north, 0)[0], perHour: 200 });
demand.flow({ lane: compiled.lanes(north, 1)[0], perHour: 200 });
demand.flow({ lane: compiled.lanes(north, 2)[0], perHour: 200 });
demand.flow({ lane: compiled.lanes(south, 1)[0], perHour: 100 });
demand.flow({ lane: compiled.lanes(south, 2)[0], perHour: 100 });
run(sim, [demand]);
