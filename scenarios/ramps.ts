// name: Freeway ramps
// A two-lane freeway, driving on the left, with an on-ramp and then an
// off-ramp, both on the left. The on-ramp curves in and runs on as an
// acceleration lane beside the freeway for 200 m, then is dropped, easing in
// over the left lane over 90 m. 400 m on, the left lane forks: on along the
// freeway, or away up the off-ramp. Every driver is bound for the freeway's end
// or the off-ramp, a share of them, set by a slider, for the off-ramp: those
// change into the left lane in good time, and those in the acceleration lane
// change out of it before its taper where there is room, going through it and
// zipping where there isn't.

const width = 3.5;
const net = new Network(Side.Left);
net.centreLines("Double");

// Keeping left above 80 km/h, as Australian drivers do.
net.keepSideAbove(kmh(80));
const lane = (offset: number): RoadLane => ({
  profile: { offset, left: width / 2, right: width / 2 },
});
// The freeway's path runs down the middle of its two lanes: the left lane, 0,
// and the right, 1.
const through = () => [lane(width / 2), lane(-width / 2)];
const freeway = (from: number, to: number, lanes: RoadLane[]): RoadId =>
  net.addRoad({
    path: new Path([from, 0]).lineTo([to, 0]),
    speedLimit: kmh(100),
    forward: lanes,
  });
const ramp = (path: Path): RoadId =>
  net.addRoad({ path, speedLimit: kmh(60), forward: [lane(0)] });

// Where the acceleration lane runs, from the freeway's path.
const accel = 1.5 * width;
const approach = freeway(-400, 0, through());
const beside = freeway(0, 300, [
  // Dropped: easing in over the left lane from 200 m to 290 m along.
  {
    profile: [
      { s: 200, offset: accel, left: width / 2, right: width / 2 },
      { s: 290, offset: width / 2, left: width / 2, right: width / 2 },
    ],
    dropped: true,
  },
  // Marked, so its edge is drawn beside the taper and the acceleration lane
  // reads as ending; and nobody changes from it into the acceleration lane.
  { ...lane(width / 2), marked: true, changeLeft: false },
  lane(-width / 2),
]);
const middle = freeway(300, 700, through());
const after = freeway(700, 1100, through());
// Curving in from the north-west onto the acceleration lane, heading along the
// freeway as it meets it.
const onRamp = ramp(
  new Path([-260, 50]).lineTo([-160, 50]).cubicTo([-80, 50], [-80, accel], [0, accel]),
);
// Leaving the left lane, along it at first, curving away north-east.
const offRamp = ramp(
  new Path([700, width / 2]).cubicTo([800, width / 2], [850, 25], [950, 45]).lineTo([1050, 65]),
);

net.join(approach, beside);
net.join(onRamp, beside);
net.join(beside, middle);
net.join(middle, after);
net.join(middle, offRamp);

const compiled = compile(net);
const sim = compiled.simulate();
const freewayEnd = sim.addDestination([...compiled.lanes(after, 0), ...compiled.lanes(after, 1)]);
const exit = sim.addDestination(compiled.lanes(offRamp, 0));

// Each entry, each freeway lane and the on-ramp, two flows: one bound for the
// freeway's end and one for the off-ramp, splitting its rate by the share
// leaving.
const demand = new Demand(1);
type Entry = { perHour: number; flows: [FlowId, FlowId] };
let leaving = 0.3;
const entries: Entry[] = [];
const split = (e: Entry) => {
  demand.setRate(e.flows[0], e.perHour * (1 - leaving));
  demand.setRate(e.flows[1], e.perHour * leaving);
};
const entry = (name: string, lane: LaneId, value: number) => {
  const perHour = slider({
    name: `${name}, veh/h`,
    min: 0,
    max: 2400,
    step: 50,
    value,
    onChange: (perHour) => {
      e.perHour = perHour;
      split(e);
    },
  });
  const flow = (to: DestinationId, share: number) =>
    demand.flow({ lane, perHour: perHour * share, to });
  const e: Entry = { perHour, flows: [flow(freewayEnd, 1 - leaving), flow(exit, leaving)] };
  entries.push(e);
};
leaving =
  slider({
    name: "Leaving by the off-ramp, %",
    min: 0,
    max: 100,
    step: 5,
    value: 30,
    onChange: (percent) => {
      leaving = percent / 100;
      entries.forEach(split);
    },
  }) / 100;
entry("Freeway left lane", compiled.lanes(approach, 0)[0], 1200);
entry("Freeway right lane", compiled.lanes(approach, 1)[0], 1200);
entry("On-ramp", compiled.lanes(onRamp, 0)[0], 600);
run(sim, [demand]);
