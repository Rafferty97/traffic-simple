// name: Hook turn geometry
// A hook turn's two legs as ordinary lanes, to see their shapes and how a
// car's body sweeps round them; no intersection, signals or waiting. A lane
// comes north to a stop line at the origin, then forks: straight on, or the
// hook turn's first leg, easing left into a bay and running straight up it.
// At the bay's top, the turner, its front axle a little short of the
// near-side road's lane going east, crawls forward as it steers to lock, just
// as far as brings its front axle round to that lane's centreline heading
// east, then eases off: its front axle runs on east along the centreline, its
// rear trailing in behind. Its course curves tightly over the crawl as the
// lock goes on, then runs round the circle the lock steers, centred beside
// its rear axle rather than its front, until it touches the centreline. The
// legs meet along one tangent. Only where the lane is nearer than full lock
// reaches does the turn overshoot it, and unwind back onto it. That lane's
// centreline is a slider's distance ahead of a waiting car's nose; the
// painted stop line would be a driver's gap to it, about a metre, ahead of
// the nose. The road has no traffic of its own, and it crosses the
// straight-on lane at another grade: here nothing keeps them apart. Each
// vehicle chooses at random at the fork.

const width = 3.5;
const lane = (offset: number): RoadLane => ({
  profile: { offset, left: width / 2, right: width / 2 },
});

// The shape, each slider running the script again once let go of.
const over = slider({ name: "Bay over, m", min: 3.5, max: 8, step: 0.5, value: 5.5, restart: true });
const slide = slider({ name: "Slide, m", min: 4, max: 20, step: 1, value: 10, restart: true });
const bay = slider({ name: "Bay, m", min: 2, max: 25, step: 0.5, value: 9.5, restart: true });
// How far the near-side lane's centreline is ahead of a waiting car's nose,
// the most the turner can steer, how far it crawls as it steers to lock,
// and, where it has to overshoot, how tightly it unwinds, its front axle
// curving back left at that radius.
const ahead = slider({ name: "Lane past nose, m", min: -2, max: 5, step: 0.1, value: 2.1, restart: true });
const fullLock = slider({ name: "Full lock, °", min: 30, max: 45, step: 1, value: 37, restart: true });
const crawl = slider({ name: "Steering over, m", min: 0.5, max: 4, step: 0.1, value: 1.3, restart: true });
const unwind = slider({ name: "Unwind radius, m", min: 3, max: 20, step: 0.5, value: 3, restart: true });

const net = new Network(Side.Left);
const speedLimit = kmh(50);
// North to the stop line, and on north from it.
const approach = net.addRoad({
  path: new Path([0, -100]).lineTo([0, 0]),
  speedLimit,
  forward: [lane(0)],
});
const straight = net.addRoad({
  path: new Path([0, 0]).lineTo([0, 60]),
  speedLimit,
  forward: [lane(0)],
});
// The first leg: easing `over` to the left, the near side, over `slide`, then
// straight on up the bay.
const top = slide + bay;
const first = net.addRoad({
  path: new Path([0, 0]).lineTo([0, top]),
  speedLimit,
  forward: [
    {
      profile: [
        { s: 0, offset: 0, left: width / 2, right: width / 2 },
        { s: slide, offset: over, left: width / 2, right: width / 2 },
      ],
    },
  ],
});
// The second leg. Steered `lock`, a car's front axle runs round a circle
// `wheelbase / sin(lock)` in radius, centred beside its rear axle, so it
// heads east `radius − wheelbase` beyond where it reaches `lock`: the lock
// that brings it there on the lane's centreline, or full lock, if the lane
// is nearer. As it steers to lock, crawling `crawl`, its course curves
// tightly, here an arc turning by `lock`, no tighter than `tightest`, as
// tight as a lane 3.5 m wide turns without folding, with a margin, after
// `stub` straight on, so the leg doesn't start on so tight a curve: a road's
// first vertex is close by its end there, and so short a segment folds. Then
// round the circle until it heads `alpha` past east: 0 where it touches the
// centreline, and it runs on east along it; otherwise as far as brings it
// back onto the line once it curves back left by `alpha` at `unwind`.
const wheelbase = 2.7;
const overhang = 0.9;
const [tightest, stub] = [1.9, 0.3];
// The lane's centreline, `ahead` of the nose of a car waiting with its front
// axle at the bay's top, `toLane` ahead of the front axle.
const toLane = overhang + ahead;
const y = top + toLane;
const maxLock = (fullLock * Math.PI) / 180;
// Where steering to `lock` over the crawl leaves the front axle, about a
// centre `bend` to its right.
const steered = (lock: number) => {
  const bend = Math.max(tightest, crawl / lock);
  const at: Point = [-over + bend * (1 - Math.cos(lock)), top + stub + bend * Math.sin(lock)];
  return { bend, at };
};
// The lock that brings the front axle round to head east on the centreline,
// which moves where steering to it leaves it: a few rounds settle it.
let lock = maxLock;
for (let i = 0; i < 20; i++) {
  const rise = y - steered(lock).at[1];
  lock = rise > 0 ? Math.min(maxLock, Math.asin(wheelbase / (wheelbase + rise))) : maxLock;
}
const radius = wheelbase / Math.sin(lock);
const { bend, at } = steered(lock);
const corner = new Path([-over, top]).lineTo([-over, top + stub]).arcTo([-over + bend, top + stub], -lock);
// The circle's centre, `radius` to the right of the course once it heads
// `lock` right of north.
const centre: Point = [at[0] + radius * Math.cos(lock), at[1] - radius * Math.sin(lock)];
// Heading `alpha` past east, the front axle is `radius · cos alpha` above the
// circle's centre, and unwinding by `alpha` drops it `unwind · (1 − cos alpha)`.
const alpha = Math.acos(Math.min(1, (y - centre[1] + unwind) / (radius + unwind)));
const sweep = Math.PI / 2 + alpha - lock;
const to = Math.atan2(at[1] - centre[1], at[0] - centre[0]) - sweep;
const turned: Point = [centre[0] + radius * Math.cos(to), centre[1] + radius * Math.sin(to)];
let path = corner.arcTo(centre, -sweep);
let x = turned[0];
if (alpha > 1e-3) {
  // Unwinding, about a centre `unwind` out from the circle's.
  const back: Point = [turned[0] + unwind * Math.cos(to), turned[1] + unwind * Math.sin(to)];
  path = path.arcTo(back, alpha);
  x = back[0] + unwind * Math.cos(to + Math.PI + alpha);
}
const second = net.addRoad({ path, speedLimit, forward: [lane(0)] });
// The near-side road's lane going east, which the turn merges with, ending
// where it lands, and the road on from there. The two aren't joined: the
// network would then cut the second leg where it starts overlapping the
// lane, and so short a segment as a cut can leave by its tight curve folds.
// In an intersection, merging is the junction's, with no cuts.
const nearSide = net.addRoad({
  path: new Path([-60, y]).lineTo([x, y]),
  speedLimit,
  forward: [lane(0)],
});
const out = net.addRoad({
  path: new Path([x, y]).lineTo([x + 60, y]),
  speedLimit,
  forward: [lane(0)],
});
net.join(approach, straight);
net.join(approach, first);
net.join(first, second);
net.join(second, out);

const compiled = compile(net);
const sim = compiled.simulate();
const demand = new Demand(1);
const perHour = slider({
  name: "Approach, veh/h",
  min: 0,
  max: 1200,
  step: 50,
  value: 400,
  onChange: (perHour) => demand.setRate(flow, perHour),
});
const flow = demand.flow({ lane: compiled.lanes(approach, 0)[0], perHour });
run(sim, [demand]);
