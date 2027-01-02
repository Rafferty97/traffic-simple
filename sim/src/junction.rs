//! The junction backstop (see "Conflicts, merging and junctions" in
//! `docs/DESIGN.md`): each junction's queue of the vehicles that could no
//! longer stop comfortably short of their first conflict there when they
//! joined, who arrives, joins and leaves it, the order it keeps, and the terms
//! that order imposes.
//!
//! Two vehicles in a queue whose ways through the junction
//! conflict are a pair. A pair is decided once either of them can no longer
//! stop comfortably short of their conflict, and the lower in the queue then
//! gives way to the higher. Until then the queue's order is only a tiebreak, and
//! neither holds the other back. A vehicle that would need clearly more braking
//! to give way to the one above it than that one would to give way to it is
//! lifted above it, with whatever it waits on, unless that would close a cycle
//! among decided pairs and vehicles following one another, or put a vehicle a
//! phase of the junction's signals let in above one already in it as the phase
//! began. So the queue is always an order those agree with, and its first
//! vehicle can always move, but where a light holds a vehicle inside it: a
//! conflict that a light holds either of two vehicles short of doesn't count
//! between them, so the other may go into it first, and if it is still there
//! as the light changes, the one above gives way to it, against the order. That
//! only happens at a hook turn's bay, and there the queue no longer rules out
//! deadlock.

use crate::following::Occupants;
use crate::motion::extent::Extent;
use arrayvec::ArrayVec;
use slotmap::{Key, SecondaryMap, SlotMap};

use crate::barrier;
use crate::debug::{DebugEvent, DebugSink, Field};
use crate::models::acceleration;
use crate::models::signal::{Light, Signals};
use crate::network::{
    BarrierKind, Conflict, ConflictKind, Conflicts, JunctionId, LaneId, SimNetwork,
};
use crate::simulation::SimState;
use crate::vehicle::{Vehicle, VehicleId};

/// A junction's queue: the vehicles that can no longer stop comfortably short
/// of their first conflict there, in an order every decided pair agrees with,
/// and the lanes that vehicles not yet in it may be approaching it along.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Queue {
    /// Highest first. Of each decided pair, the lower gives way to the higher;
    /// a vehicle following another is always below it.
    pub order: Vec<VehicleId>,
    /// Every lane on the way of a vehicle that has arrived, from the lane it
    /// was on to the first of the junction's lanes with a conflict on its path,
    /// that lane included, sorted and without repeats. The junction's scans
    /// for vehicles to queue start from its own lanes here and follow only
    /// lanes here (see [`commit_along`]). Vehicles only add lanes; the scans
    /// drop those they find no one on.
    pub approaching: Vec<LaneId>,
    /// The vehicles clearing the junction: those queued as one of its
    /// signals' phases began, so from an earlier phase than any queued since.
    /// None of those is lifted above one of these (see [`View::lift`]), so
    /// traffic let in by a phase gives way to vehicles already in.
    #[cfg_attr(feature = "serde", serde(default))]
    pub clearing: Vec<VehicleId>,
}

/// Each junction's queue, by junction.
pub(crate) type Queues = SecondaryMap<JunctionId, Queue>;

/// Scratch space for the junctions' updates, reused between them.
#[derive(Default)]
pub(crate) struct Scratch {
    /// Whether queues are left in the order vehicles joined them, nobody
    /// lifted (see [`Simulation::set_queue_lifting`](crate::Simulation::set_queue_lifting)).
    pub(crate) unlifted: bool,
    /// Each queued vehicle's place in the queue being updated.
    places: Places,
    /// The queue's order as the update's walk over its pairs began.
    snapshot: Vec<VehicleId>,
    /// For lifting a vehicle: the places found below the one it goes above and
    /// above itself, all of them in order, and the vehicles in their new order.
    below: Vec<usize>,
    above: Vec<usize>,
    places_lifted: Vec<usize>,
    lifted: Vec<VehicleId>,
}

/// Brings the junctions' queues up to date at a macro step, vehicles having
/// arrived where nothing holds them back as each step ended (see [`arrive`]):
/// queued vehicles clear of a junction leave its queue, as do those a light
/// holds short of their first conflict as a phase begins, with every queued
/// vehicle following them, each lane approached is scanned for vehicles
/// to queue (see [`commit_along`]), and each queue is reordered (see
/// [`reorder`]). Otherwise a vehicle stays queued until it is through, unless
/// its barrier takes its commitment back (see [`release`]) or it, or one
/// ahead of it, changes lanes (see [`leave_on_change`]).
pub(crate) fn update(
    state: &mut SimState,
    scan_empty: &mut Vec<LaneId>,
    scan_kept: &mut Vec<LaneId>,
    scratch: &mut Scratch,
    conflicts: &Conflicts,
) {
    let SimState {
        network,
        vehicles,
        occupants,
        queues,
        signals: lights,
        config,
        ..
    } = state;
    for (junction, queue) in queues.iter_mut() {
        // Headed into it, or still on it.
        queue.order.retain(|&id| {
            headed(network, &vehicles[id], junction) || entered(network, occupants, junction, id)
        });
        if began(network, lights, config.macro_step, junction) {
            // Those a light holds back short of their first conflict leave the
            // queue first, with whoever follows them: they go in on a later
            // green. Then every one left is clearing it.
            while let Some(&id) = queue
                .order
                .iter()
                .find(|&&id| held_short(network, conflicts, &vehicles[id], junction))
            {
                leave(network, conflicts, vehicles, occupants, junction, queue, id);
            }
            let Queue { order, clearing, .. } = &mut *queue;
            clearing.clone_from(order);
        }
        let Queue { order, approaching, clearing } = queue;
        clearing.retain(|id| order.contains(id));
        scratch.places.fill(order);
        if !approaching.is_empty() {
            let mut scan = Scan {
                network,
                conflicts,
                vehicles,
                occupants,
                junction,
                approaching,
                empty: scan_empty,
                kept: scan_kept,
                places: &mut scratch.places,
            };
            scan.empty.clear();
            scan.kept.clear();
            for &lane in scan.approaching {
                if network.lane(lane).junction() == Some(junction) {
                    commit_along(&mut scan, lane, order);
                }
            }
            // A lane stays while some scan found someone on it or beyond, or
            // none reached it, so whoever is on it is behind someone found.
            approaching.retain(|lane| !scan_empty.contains(lane) || scan_kept.contains(lane));
        }
        let view = View { network, conflicts, vehicles, occupants, lights, junction };
        if !scratch.unlifted {
            reorder(view, order, clearing, scratch);
        }
        scratch.places.clear(order);
    }
}

/// Takes `id`, queued at `junction` and held short of its first conflict there,
/// out of its queue, with every queued vehicle following it. They arrive again,
/// their way in marked again, as the scans passed it over while they were
/// queued. One following may still be committed, its leader search ending at
/// the one ahead before it reaches the line to be released from it, but left
/// queued it would be above the one it follows once that one queues again.
/// None of them has entered a conflict, behind one held short of its first.
fn leave(
    network: &SimNetwork,
    conflicts: &Conflicts,
    vehicles: &SlotMap<VehicleId, Vehicle>,
    occupants: &Occupants,
    junction: JunctionId,
    queue: &mut Queue,
    id: VehicleId,
) {
    let Queue { order, approaching, clearing } = queue;
    order.retain(|&q| {
        let vehicle = &vehicles[q];
        let leaves = q == id || follows(occupants, vehicle, id);
        if leaves {
            mark_way(network, conflicts, approaching, &vehicle.path, junction, 0);
        }
        !leaves
    });
    clearing.retain(|c| order.contains(c));
}

/// Takes `id`, just released from a barrier it had committed to, out of the
/// queue of each junction that barrier now holds it outside, short of its
/// first conflict, with whoever follows it (see [`leave`]). It waits at its
/// line as if it had never committed, its place given up, holding nobody in
/// the junction back: when it goes is gap acceptance's to say, and it joins
/// again at the bottom once it does. Kept, its place could be above vehicles
/// its barrier makes it give way to. One released from a line further in, as
/// where a turner waits for a gap, keeps its place.
pub(crate) fn release(
    network: &SimNetwork,
    conflicts: &Conflicts,
    vehicles: &SlotMap<VehicleId, Vehicle>,
    occupants: &Occupants,
    queues: &mut Queues,
    id: VehicleId,
) {
    for (junction, queue) in queues.iter_mut() {
        if queue.order.contains(&id) && held_short(network, conflicts, &vehicles[id], junction) {
            leave(network, conflicts, vehicles, occupants, junction, queue, id);
        }
    }
}

/// Makes a vehicle arrive at each junction on its path that nothing holds it
/// back from: up to and including the first junction it hasn't physically
/// entered (see [`entered`]), and short of any junction a barrier it hasn't
/// committed to holds it back from, at or before the junction's first conflict
/// on its path: it arrives there once it commits. At each, the lanes of its
/// path up to the first of the junction's lanes with a conflict, that lane
/// included, join those it is approached along, so the junction's scans find
/// it.
pub(crate) fn arrive(
    network: &SimNetwork,
    conflicts: &Conflicts,
    occupants: &Occupants,
    queues: &mut Queues,
    id: VehicleId,
    vehicle: &Vehicle,
) {
    let mut last = None;
    for &lane in &vehicle.path {
        let Some(j) = network.lane(lane).junction() else {
            continue;
        };
        if last == Some(j) {
            continue;
        }
        if queues[j].order.contains(&id) {
            last = Some(j);
            continue;
        }
        if let Some(previous) = last
            && !entered(network, occupants, previous, id)
        {
            return;
        }
        if held_short(network, conflicts, vehicle, j) {
            return;
        }
        mark_way(
            network,
            conflicts,
            &mut queues[j].approaching,
            &vehicle.path,
            j,
            0,
        );
        last = Some(j);
    }
}

/// Whether a phase of one of `junction`'s signals has begun since its last
/// update, a macro step ago: a light of one of its lanes turned green since.
/// A light's count of steps starts at 0 as it changes.
fn began(network: &SimNetwork, lights: &Signals, macro_step: u32, junction: JunctionId) -> bool {
    network.junction(junction).lanes().iter().any(|&lane| {
        network.lane(lane).barriers().iter().any(|b| match b.kind {
            BarrierKind::Signal { movement, .. } => {
                let light = lights.light(movement);
                light.light == Light::Green && light.steps < macro_step
            }
            _ => false,
        })
    })
}

/// Takes `id`, just changed into `lane`, out of the queue of every junction it
/// is on its way into through `lane`, with every queued vehicle now behind it
/// on that way in: on `lane` behind its record, or on a lane leading into it. A lane change can put a vehicle
/// ahead of one queued above it, or a queued one behind one not yet queued,
/// against the order's agreeing with every vehicle following another, so
/// those it may have reordered leave, and the scans queue them again, nearest
/// first, as they can no longer stop. None of them has entered a conflict, as
/// no change starts in a junction or runs into one, so none is in one with a
/// vehicle it may now be below. Their ways in are marked again, as the scans
/// passed them over while they were queued.
pub(crate) fn leave_on_change(
    network: &SimNetwork,
    conflicts: &Conflicts,
    vehicles: &SlotMap<VehicleId, Vehicle>,
    occupants: &Occupants,
    queues: &mut Queues,
    id: VehicleId,
    lane: LaneId,
) {
    let records = &occupants[lane];
    let Some(at) = records.iter().find(|o| o.is_record_of(id)).map(|o| o.s()) else {
        return;
    };
    // On its way into `junction` through `lane`, at or behind `id`: `lane`
    // comes before the junction's first lane on its path, so a vehicle in
    // another junction, its path running on into `lane`, isn't on its way in.
    let behind = |q: VehicleId, junction: JunctionId| {
        let path = &vehicles[q].path;
        let into = path.iter().position(|&l| network.lane(l).junction() == Some(junction));
        let through = path.iter().position(|&l| l == lane);
        match (through, into) {
            (Some(k), Some(i)) if k < i => {
                q == id || k > 0 || records.iter().any(|o| o.is_record_of(q) && o.s() < at)
            }
            _ => false,
        }
    };
    for (junction, queue) in queues.iter_mut() {
        let mut k = 0;
        while k < queue.order.len() {
            let q = queue.order[k];
            if !behind(q, junction) {
                k += 1;
                continue;
            }
            queue.order.remove(k);
            queue.clearing.retain(|&c| c != q);
            mark_way(
                network,
                conflicts,
                &mut queue.approaching,
                &vehicles[q].path,
                junction,
                0,
            );
        }
    }
}

/// Whether a barrier `vehicle` hasn't committed to holds it back short of
/// every conflict of its first lane in `junction` that has one, as one does
/// before it arrives (see [`arrive`]): the barrier's line is nowhere across
/// the lane past where any of them starts, slanted as each is (see
/// [`Conflicts::held_short`]). A line short of the first along the
/// centerline may not be; then the vehicle isn't held short, and is queued
/// as any other.
fn held_short(
    network: &SimNetwork,
    conflicts: &Conflicts,
    vehicle: &Vehicle,
    junction: JunctionId,
) -> bool {
    let into = |k: usize| {
        let lane = vehicle.path[k];
        network.lane(lane).junction() == Some(junction) && conflicts.start(network, lane).is_some()
    };
    (0..vehicle.path.len()).find(|&k| into(k)).is_some_and(|k| {
        barrier::next(network, vehicle, k)
            .is_some_and(|(at, slope)| conflicts.held_short(network, vehicle.path[k], at, slope))
    })
}

/// Adds the lanes of `path` up to the first of `junction`'s lanes on it with a
/// conflict from its `from`th lane on, that lane included, to `approaching`,
/// kept sorted.
fn mark_way(
    network: &SimNetwork,
    conflicts: &Conflicts,
    approaching: &mut Vec<LaneId>,
    path: &[LaneId],
    junction: JunctionId,
    from: usize,
) {
    let into = |&lane: &LaneId| {
        network.lane(lane).junction() == Some(junction) && conflicts.start(network, lane).is_some()
    };
    let Some(k) = path[from..].iter().position(into) else {
        return;
    };
    for &lane in &path[..=from + k] {
        if let Err(i) = approaching.binary_search(&lane) {
            approaching.insert(i, lane);
        }
    }
}

/// What a junction's scans for vehicles to queue read, and where they note
/// which lanes they found anyone on.
struct Scan<'a> {
    network: &'a SimNetwork,
    conflicts: &'a Conflicts,
    vehicles: &'a SlotMap<VehicleId, Vehicle>,
    occupants: &'a Occupants,
    junction: JunctionId,
    /// The lanes vehicles approach the junction along, sorted.
    approaching: &'a [LaneId],
    /// Lanes a scan found no one on, nor beyond.
    empty: &'a mut Vec<LaneId>,
    /// Lanes a scan found someone on, or beyond.
    kept: &'a mut Vec<LaneId>,
    /// Each queued vehicle's place in the queue.
    places: &'a mut Places,
}

/// Each vehicle's place in one junction's queue, by its slot, so a scan passing
/// a vehicle, or a pair's walk, finds its place at once rather than searching
/// the queue for it: scratch space, filled for a junction before its update,
/// kept up as it queues and reorders vehicles, and cleared after.
#[derive(Default)]
struct Places(Vec<Option<(VehicleId, u32)>>);

impl Places {
    fn slot(id: VehicleId) -> usize {
        // The slot's index is the key's low half.
        (id.data().as_ffi() & 0xffff_ffff) as usize
    }

    /// Notes that `id` is `k`th.
    fn set(&mut self, id: VehicleId, k: usize) {
        let slot = Self::slot(id);
        if slot >= self.0.len() {
            self.0.resize(slot + 1, None);
        }
        self.0[slot] = Some((id, k as u32));
    }

    /// The place of `id` in the queue, if it is queued.
    fn get(&self, id: VehicleId) -> Option<usize> {
        let (queued, k) = (*self.0.get(Self::slot(id))?)?;
        (queued == id).then_some(k as usize)
    }

    fn fill(&mut self, order: &[VehicleId]) {
        for (k, &id) in order.iter().enumerate() {
            self.set(id, k);
        }
    }

    fn clear(&mut self, order: &[VehicleId]) {
        for &id in order {
            self.0[Self::slot(id)] = None;
        }
    }
}

/// How many lanes a scan back from a junction's lane holds at once: that lane
/// and those it has come back through.
const SCAN_DEPTH: usize = 32;

/// Queues the vehicles approaching `lane`, one of the scan's junction's lanes
/// with a conflict, that can no longer stop comfortably short of it, nearest
/// first, at the back, noting on the way which lanes it found anyone on.
///
/// It scans back from the start of the lane's conflict, a lane being in at most
/// one junction and so having at most one conflict zone: along its occupants,
/// then the lanes leading into it, branch by branch, following only lanes
/// vehicles approach the junction along. On each branch it passes over ghosts,
/// queued vehicles and vehicles whose path has left the way to `lane` and goes
/// nowhere in the junction. At the first other one:
///
/// - one headed onto `lane` is queued if it must be (see [`must_commit`]) and
///   the scan goes on behind it; if it needn't be yet, the scan stops there,
///   since nobody behind it may be queued above it;
/// - one headed elsewhere in the junction, or whose path ends before it could
///   leave the way to `lane`, stops the scan: it may yet go in ahead of those
///   behind it, and another lane's scan, or a later one, queues it.
///
/// So vehicles are queued in their order along each lane, and one following
/// another is below it.
fn commit_along(scan: &mut Scan, lane: LaneId, order: &mut Vec<VehicleId>) {
    let Some(start) = scan.conflicts.start(scan.network, lane) else {
        return;
    };
    let mut way = ArrayVec::<LaneId, SCAN_DEPTH>::new();
    scan_back(scan, lane, lane, start, &mut way, order);
}

/// [`commit_along`]'s scan of `on`, from `s` back, having come back through
/// `way` from `target`. Returns whether it stopped at a vehicle that may yet
/// approach `target`, on `on` or beyond, and notes `on` as kept or empty.
fn scan_back(
    scan: &mut Scan,
    target: LaneId,
    on: LaneId,
    s: f64,
    way: &mut ArrayVec<LaneId, SCAN_DEPTH>,
    order: &mut Vec<VehicleId>,
) -> bool {
    // So long a way back is unheard of: stop, as if at someone, to be safe.
    if way.try_push(on).is_err() {
        scan.kept.push(on);
        return true;
    }
    let stopped = stops_on(scan, target, on, s, way, order) || {
        let mut stopped = false;
        for &p in scan.network.lane(on).predecessors() {
            if scan.approaching.binary_search(&p).is_ok() {
                let length = scan.network.lane(p).geometry().length();
                stopped |= scan_back(scan, target, p, length, way, order);
            }
        }
        stopped
    };
    way.pop();
    match stopped {
        true => scan.kept.push(on),
        false => scan.empty.push(on),
    }
    stopped
}

/// Whether [`scan_back`] stops on `on`, scanning its occupants from `s` back
/// and queuing those that must be as it goes.
fn stops_on(
    scan: &mut Scan,
    target: LaneId,
    on: LaneId,
    s: f64,
    way: &[LaneId],
    order: &mut Vec<VehicleId>,
) -> bool {
    let list = &scan.occupants[on];
    let end = list.partition_point(|o| o.s() < s);
    for o in list[..end].iter().rev() {
        if o.is_ghost() || scan.places.get(o.id).is_some() {
            continue;
        }
        let vehicle = &scan.vehicles[o.id];
        if vehicle.path.contains(&target) {
            if !must_commit(scan.network, scan.conflicts, scan.junction, vehicle) {
                return true;
            }
            scan.places.set(o.id, order.len());
            order.push(o.id);
            continue;
        }
        let into = |&l: &LaneId| scan.network.lane(l).junction() == Some(scan.junction);
        let undecided = vehicle.path.last().is_some_and(|last| way.contains(last));
        if vehicle.path.iter().any(into) || undecided {
            return true;
        }
    }
    false
}

/// How much more braking a vehicle must need to give way to the one above it
/// than that one would to give way to it, for it to be lifted above it, in
/// m/s²: the hysteresis that keeps two needing about the same from swapping
/// back and forth.
const LIFT_MARGIN: f64 = 0.5;

/// Walks the pairs of `junction`'s queue, `order`, in the order it had as the
/// walk began, each vehicle's from the nearest above it up, so that it is lifted
/// above a nearer one before a further one that may lead to it, lifting each vehicle above the one above it where it needs
/// clearly more braking to give way to it than that one would to give way to
/// it, once either can no longer stop comfortably short of their conflict, and
/// where that closes no cycle (see [`lift`]). Each pair is seen once, by where
/// its two are now, so one lift may make a later pair's lift fail, and that
/// pair's is tried again at the next update.
fn reorder(view: View, order: &mut [VehicleId], clearing: &[VehicleId], scratch: &mut Scratch) {
    let vehicles = view.vehicles;
    scratch.snapshot.clear();
    scratch.snapshot.extend_from_slice(order);
    let n = scratch.snapshot.len();
    for j in 1..n {
        for i in (0..j).rev() {
            let (a, b) = (scratch.snapshot[i], scratch.snapshot[j]);
            let place = |id| scratch.places.get(id).expect("queued");
            let (upper, lower) = if place(a) < place(b) { (a, b) } else { (b, a) };
            let Some([nu, nl]) = view.needs(upper, lower) else {
                continue;
            };
            let (u, l) = (&vehicles[upper], &vehicles[lower]);
            if nu <= u.spec.comfy_decel && nl <= l.spec.comfy_decel {
                continue;
            }
            if nl > nu + LIFT_MARGIN {
                view.lift(order, clearing, scratch, lower, upper);
            }
        }
    }
}

impl View<'_> {
    /// Whether the vehicle `k`th in `order` must stay above the `m`th, below
    /// it: they are a decided pair, or the `m`th follows the `k`th.
    fn edge(self, order: &[VehicleId], k: usize, m: usize) -> bool {
        let (upper, lower) = (order[k], order[m]);
        follows(self.occupants, &self.vehicles[lower], upper) || self.decided(upper, lower)
    }

    /// Searches the edges of `order`, in its places from `top` to `bottom`
    /// (see [`View::edge`]), from `top` down, or from `bottom` up, all but the
    /// edge `skip`, calling `visit` with each place reached, the first
    /// included: whether it reached the other end, which it doesn't visit.
    /// At most [`SEARCH_SPAN`] places apart.
    fn search(
        self,
        order: &[VehicleId],
        top: usize,
        bottom: usize,
        down: bool,
        skip: Option<(usize, usize)>,
        mut visit: impl FnMut(usize),
    ) -> bool {
        debug_assert!(bottom - top < SEARCH_SPAN);
        let (from, target) = if down { (top, bottom) } else { (bottom, top) };
        // Which of the places between it has reached, a bit each.
        let bit = |k: usize| ((k - top) / 64, 1u64 << ((k - top) % 64));
        let mut seen = [0u64; SEARCH_SPAN / 64];
        let mut stack = ArrayVec::<usize, SEARCH_SPAN>::new();
        let (w, b) = bit(from);
        seen[w] |= b;
        stack.push(from);
        while let Some(k) = stack.pop() {
            visit(k);
            let range = if down { k + 1..bottom + 1 } else { top..k };
            for m in range {
                let (upper, lower) = if down { (k, m) } else { (m, k) };
                let (w, b) = bit(m);
                if seen[w] & b != 0
                    || skip == Some((upper, lower))
                    || !self.edge(order, upper, lower)
                {
                    continue;
                }
                if m == target {
                    return true;
                }
                seen[w] |= b;
                stack.push(m);
            }
        }
        false
    }

    /// Lifts `lower` above `upper` in `order`, with every vehicle between them
    /// that it must stay below, above `upper` and every vehicle between them
    /// that must stay below that, unless one of those is `lower` itself, so
    /// that the lift would close a cycle, `lower` follows `upper`, or it would
    /// lift one not clearing the junction above one clearing it. Only the
    /// vehicles found move, among the places they had, so every other pair
    /// keeps its order: Pearce and Kelly's dynamic topological sort (2006).
    /// Returns whether it lifted it.
    fn lift(
        self,
        order: &mut [VehicleId],
        clearing: &[VehicleId],
        scratch: &mut Scratch,
        lower: VehicleId,
        upper: VehicleId,
    ) -> bool {
        let Scratch { places, below, above, places_lifted, lifted, .. } = scratch;
        let (top, bottom) = (
            places.get(upper).expect("queued"),
            places.get(lower).expect("queued"),
        );
        if follows(self.occupants, &self.vehicles[lower], upper) || bottom - top >= SEARCH_SPAN {
            return false;
        }
        // The pair's own edge is the one the lift reverses. Down from `upper`:
        // reaching `lower` closes a cycle.
        let direct = Some((top, bottom));
        below.clear();
        if self.search(order, top, bottom, true, direct, |k| below.push(k)) {
            return false;
        }
        // Up from `lower`, which can't reach `upper`, or the search down would
        // have reached `lower`.
        above.clear();
        self.search(order, top, bottom, false, direct, |k| above.push(k));
        // None not clearing the junction goes above one clearing it.
        let is_clearing = |k: &usize| clearing.contains(&order[*k]);
        if above.iter().any(|k| !is_clearing(k)) && below.iter().any(is_clearing) {
            return false;
        }
        // Those found going up first, then those found going down, each in
        // their order, into the places they had between them.
        above.sort_unstable();
        below.sort_unstable();
        lifted.clear();
        lifted.extend(above.iter().chain(below.iter()).map(|&k| order[k]));
        places_lifted.clear();
        places_lifted.extend(above.iter().chain(below.iter()));
        places_lifted.sort_unstable();
        for (&k, &id) in places_lifted.iter().zip(lifted.iter()) {
            order[k] = id;
            places.set(id, k);
        }
        true
    }
}

/// How far a vehicle is from where its way conflicts with another's, along its
/// path: its front back from the start, negative once in it, and its rear back
/// from the end, negative once clear of it; and whether a barrier it hasn't
/// committed to holds it back before the start.
#[derive(Clone, Copy, Debug)]
struct Reach {
    to_start: f64,
    to_clear: f64,
    held: bool,
}

impl Reach {
    /// The braking a vehicle needs to give way to the other, from `accel`, the
    /// term the junction would give it for the other (see [`pair_accel`]),
    /// worked out only if needed: infinite once its front is in their conflict;
    /// none while a barrier holds it back before the conflict, as it will stop
    /// there, as at a red light; and `None` once it has cleared it.
    fn need(self, accel: impl FnOnce() -> f64) -> Option<f64> {
        if self.to_clear <= 0.0 {
            return None;
        }
        if self.to_start <= 0.0 {
            return Some(f64::INFINITY);
        }
        if self.held {
            return Some(0.0);
        }
        Some((-accel()).max(0.0))
    }
}

/// How many of a junction's lanes [`zone`] reasons about for one vehicle: more
/// is unheard of, and those beyond are left out.
const WAY_DEPTH: usize = 8;

/// Each of the junction's lanes `vehicle`'s body or way is on, where that
/// lane starts along its path, from the start of its first lane, and its place
/// on its path: the lanes of its path in the junction, and any it is leaving
/// behind, its rear still on it, which aren't on its path.
type Way = ArrayVec<(LaneId, f64, Option<usize>), WAY_DEPTH>;

/// [`Way`]'s lanes for `vehicle`.
fn way(
    network: &SimNetwork,
    occupants: &Occupants,
    junction: JunctionId,
    id: VehicleId,
    vehicle: &Vehicle,
) -> Way {
    let mut lanes = ArrayVec::new();
    let first = vehicle.path[0];
    if vehicle.lane_pos.s - vehicle.spec.rear_axle < 0.0 {
        for &p in network.lane(first).predecessors() {
            let on = || occupants[p].iter().any(|o| o.is_record_of(id));
            if network.lane(p).junction() == Some(junction) && on() {
                let start = -network.lane(p).geometry().length();
                let _ = lanes.try_push((p, start, None));
            }
        }
    }
    for (k, lane, start) in network.starts(&vehicle.path, 0.0) {
        if network.lane(lane).junction() == Some(junction) {
            let _ = lanes.try_push((lane, start, Some(k)));
        }
    }
    lanes
}

/// Where two vehicles' ways through `junction` conflict, as each one's
/// [`Reach`] to it: from the first start to the last end, along each one's path,
/// of every conflict between a lane of one's way and a lane of the other's that
/// neither has cleared, and no light holds either short of. `None` if they
/// don't conflict, or none of their conflicts counts.
fn zone(view: View, [(ia, a), (ib, b)]: [(VehicleId, &Vehicle); 2]) -> Option<[Reach; 2]> {
    let View { network, conflicts, occupants, lights, junction, .. } = view;
    let (way_a, way_b) = (
        way(network, occupants, junction, ia, a),
        way(network, occupants, junction, ib, b),
    );
    let (ea, eb) = (Extent::of(network, a), Extent::of(network, b));
    // Each one's first start, the lane it is on and where along it, and last
    // end.
    type Span = (f64, Option<(usize, f64, f64)>, f64);
    let mut ra: Span = (f64::INFINITY, None, f64::NEG_INFINITY);
    let mut rb: Span = (f64::INFINITY, None, f64::NEG_INFINITY);
    let widen = |r: &mut Span, start: f64, k: Option<usize>, at: (f64, f64), end: f64| {
        if start < r.0 {
            (r.0, r.1) = (start, k.map(|k| (k, at.0, at.1)));
        }
        r.2 = r.2.max(end);
    };
    for &(la, sa, ka) in &way_a {
        for &(lb, sb, kb) in &way_b {
            if let Some(c) = conflicts.between(network, la, lb) {
                let (mine, theirs, [sm, st]) = (&c.mine, &c.theirs, c.slopes);
                // One a light holds back short of it can't reach it,
                // so the other is free to use it.
                if masked(network, lights, [(a, ka), (b, kb)], c) {
                    continue;
                }
                // From its rear to the end, slanted as the conflict's end is.
                let (a_clear, b_clear) = (
                    sa + mine.end - ea.rear(sm[1]),
                    sb + theirs.end - eb.rear(st[1]),
                );
                // One either has cleared is behind it, and neither will be in
                // it again: the pair's conflict is what is left. Otherwise one
                // stopped between two of them, past the first, would count as
                // in their conflict, and hold the other back from the second.
                if a_clear <= 0.0 || b_clear <= 0.0 {
                    continue;
                }
                // From its front to the start, slanted as the conflict's
                // start is.
                let to_start = sa + mine.start - ea.front(sm[0]);
                widen(&mut ra, to_start, ka, (mine.start, sm[0]), a_clear);
                let to_start = sb + theirs.start - eb.front(st[0]);
                widen(&mut rb, to_start, kb, (theirs.start, st[0]), b_clear);
            }
        }
    }
    let reach = |(start, at, end): Span, v: &Vehicle| Reach {
        to_start: start,
        to_clear: end,
        held: at.is_some_and(|(k, s, slope)| barrier::holds_before(network, v, k, s, slope)),
    };
    (ra.0 < f64::INFINITY).then(|| [reach(ra, a), reach(rb, b)])
}

/// What the junction's pair rules read.
#[derive(Clone, Copy)]
struct View<'a> {
    network: &'a SimNetwork,
    conflicts: &'a Conflicts,
    vehicles: &'a SlotMap<VehicleId, Vehicle>,
    occupants: &'a Occupants,
    lights: &'a Signals,
    junction: JunctionId,
}

impl<'a> View<'a> {
    /// What the pair rules read for `junction`, from `state`.
    fn of(state: &'a SimState, conflicts: &'a Conflicts, junction: JunctionId) -> Self {
        let SimState { network, vehicles, occupants, signals: lights, .. } = state;
        View { network, conflicts, vehicles, occupants, lights, junction }
    }

    /// The braking each of two vehicles whose ways conflict needs to give way
    /// to the other (see [`Reach::need`]): `None` if their ways don't conflict
    /// or either has cleared their conflict.
    fn needs(self, a: VehicleId, b: VehicleId) -> Option<[f64; 2]> {
        let (va, vb) = (&self.vehicles[a], &self.vehicles[b]);
        let [ra, rb] = zone(self, [(a, va), (b, vb)])?;
        let na = ra.need(|| self.pair_accel(a, b))?;
        let nb = rb.need(|| self.pair_accel(b, a))?;
        Some([na, nb])
    }

    /// Whether two queued vehicles are a decided pair: their ways conflict,
    /// neither has cleared it, and either can no longer give way to the other
    /// braking comfortably.
    fn decided(self, a: VehicleId, b: VehicleId) -> bool {
        self.needs(a, b).is_some_and(|[na, nb]| {
            na > self.vehicles[a].spec.comfy_decel || nb > self.vehicles[b].spec.comfy_decel
        })
    }

    /// The lowest of the terms the junction would give `id` to keep out of the
    /// way of `other` (see [`pair_terms`]): infinite if none.
    fn pair_accel(self, id: VehicleId, other: VehicleId) -> f64 {
        let mut accel = f64::INFINITY;
        pair_terms(self, id, other, |term, _, _| accel = accel.min(term));
        accel
    }
}

/// Whether `a` and `b`, both in `junction`'s queue, are a decided pair (see
/// [`View::decided`]).
pub(crate) fn decided(
    state: &SimState,
    conflicts: &Conflicts,
    junction: JunctionId,
    a: VehicleId,
    b: VehicleId,
) -> bool {
    View::of(state, conflicts, junction).decided(a, b)
}

/// How far apart in a junction's queue two vehicles may be for [`View::search`]
/// to search between them: so long a stretch is unheard of. One further below
/// isn't counted as after the other (see [`goes_after`]), and a lift over one
/// is refused.
const SEARCH_SPAN: usize = 256;

/// Whether `later`, in `junction`'s queue below `id`, goes after it through
/// the order: by a chain of decided pairs and vehicles following one another,
/// each lower than the last, from `id` down to `later`. A barrier holding `id`
/// needn't give way to such a vehicle, as it can't go first.
pub(crate) fn goes_after(
    state: &SimState,
    conflicts: &Conflicts,
    junction: JunctionId,
    id: VehicleId,
    later: VehicleId,
) -> bool {
    let view = View::of(state, conflicts, junction);
    let order = &state.queues[junction].order;
    let place = |v: VehicleId| order.iter().position(|&q| q == v);
    let (Some(top), Some(bottom)) = (place(id), place(later)) else {
        return false;
    };
    if top >= bottom || bottom - top >= SEARCH_SPAN {
        return false;
    }
    // Down from `id`, no lower than `later`.
    view.search(order, top, bottom, true, None, |_| {})
}

/// Whether `other`, in `junction`'s queue, holds `id` back: `id` is in the
/// queue below it and they are a decided pair, or `id` isn't queued, so would
/// join below it, and `other` can no longer give way to it braking comfortably.
pub(crate) fn holds_back(
    state: &SimState,
    conflicts: &Conflicts,
    junction: JunctionId,
    other: VehicleId,
    id: VehicleId,
) -> bool {
    let view = View::of(state, conflicts, junction);
    let vehicles = view.vehicles;
    let order = &state.queues[junction].order;
    let place = |v: VehicleId| order.iter().position(|&q| q == v);
    let Some(theirs) = place(other) else {
        return false;
    };
    match place(id) {
        Some(mine) => theirs < mine && view.decided(other, id),
        None => view.needs(other, id).is_some_and(|[n, _]| n > vehicles[other].spec.comfy_decel),
    }
}

/// Whether `follower` follows `leader`, `id`: the leader's body is ahead of it
/// on a lane of its path, so car following holds it back. Its body is on a
/// lane it is headed along or leaving, or, at a fork, overlapping a branch
/// beside its own until it has diverged: in a junction, those are the only
/// records a vehicle has, as crossing lanes are kept apart by the junction.
fn follows(occupants: &Occupants, follower: &Vehicle, id: VehicleId) -> bool {
    let rear = follower.lane_pos.s - follower.spec.rear_axle;
    follower.path.iter().enumerate().any(|(k, &lane)| {
        occupants[lane].iter().any(|o| o.is_record_of(id) && (k > 0 || o.s() > rear))
    })
}

/// Whether a vehicle has physically entered a junction: it has a record, not a
/// ghost, on one of its lanes.
fn entered(
    network: &SimNetwork,
    occupants: &Occupants,
    junction: JunctionId,
    id: VehicleId,
) -> bool {
    let lanes = network.junction(junction).lanes();
    lanes.iter().any(|&lane| occupants[lane].iter().any(|o| o.is_record_of(id)))
}

/// How far a vehicle's front is from where it joins a junction's queue,
/// negative once past it, if its path has such a point there: the start of the
/// first of the junction's lanes on its path that is to be kept clear, or the
/// start of the first conflict, whichever comes first.
fn commit_distance(
    network: &SimNetwork,
    conflicts: &Conflicts,
    junction: JunctionId,
    vehicle: &Vehicle,
) -> Option<f64> {
    let extent = Extent::of(network, vehicle);
    // Where each lane on its path starts along it.
    for (_, lane, start) in network.starts(&vehicle.path, 0.0) {
        let l = network.lane(lane);
        if l.junction() == Some(junction) {
            if l.keep_clear() {
                return Some(start - extent.front(0.0));
            }
            // From its front to the nearest of its conflicts, as each slants.
            let lanes = network.junction(junction).lanes();
            let nearest = (lanes.iter())
                .filter_map(|&other| conflicts.between(network, lane, other))
                .map(|c| start + c.mine.start - extent.front(c.slopes[0][0]))
                .reduce(f64::min);
            if nearest.is_some() {
                return nearest;
            }
        }
    }
    None
}

/// Whether a vehicle approaching a junction must join its queue: its front is
/// past the first of the junction's lanes on its path to be kept clear, or its
/// first conflict there, whichever comes first (see [`commit_distance`]); or,
/// unless a barrier it hasn't committed to holds it back short of it, as at a
/// red light, where it will stop, it can no longer stop comfortably before
/// it. So a vehicle inside the junction, past its stop line, is always in the
/// queue, never unseen, and one not yet in it can always stop comfortably for
/// anything in it, as [`Reach::need`] has a pair's braking. One with neither
/// on its path never needs to.
fn must_commit(
    network: &SimNetwork,
    conflicts: &Conflicts,
    junction: JunctionId,
    vehicle: &Vehicle,
) -> bool {
    commit_distance(network, conflicts, junction, vehicle).is_some_and(|d| {
        d <= 0.0
            || !held_short(network, conflicts, vehicle, junction) && !stops_comfortably(vehicle, d)
    })
}

/// Whether `vehicle` can stop comfortably `distance` short of its front: the
/// term the junction would hold it back by there, stopping short of a
/// conflict as of something at rest in it (see `conflict_term`), brakes it no
/// harder than its comfortable deceleration. Judged by that term itself, not
/// by its kinematic stopping distance, which leaves no room for the standstill
/// gap and headway the term keeps, so a vehicle joining at that distance would
/// at once be braked well past comfortably for a vehicle stopped in its way.
fn stops_comfortably(vehicle: &Vehicle, distance: f64) -> bool {
    acceleration::interaction(&vehicle.spec, vehicle.speed, distance, 0.0)
        >= -vehicle.spec.comfy_decel
}

/// Whether a vehicle's path takes it onto any of a junction's lanes.
fn headed(network: &SimNetwork, vehicle: &Vehicle, junction: JunctionId) -> bool {
    vehicle.path.iter().any(|&lane| network.lane(lane).junction() == Some(junction))
}

/// The lowest of the terms `other`, above `id` in a junction's queue and a
/// decided pair with it, imposes on it, each recorded to the debug sink:
/// infinite if none does (see [`pair_terms`]).
pub(crate) fn term<D: DebugSink>(
    state: &SimState,
    conflicts: &Conflicts,
    sink: &mut D,
    junction: JunctionId,
    id: VehicleId,
    other: VehicleId,
) -> f64 {
    let view = View::of(state, conflicts, junction);
    let mut accel = f64::INFINITY;
    pair_terms(view, id, other, |term, gap, kind| {
        sink.record(|| conflict_event(id, other, term, kind, gap));
        accel = accel.min(term);
    });
    accel
}

/// A term the junction gives `id` to keep out of the way of `other`, at a
/// conflict of `kind`, `gap` its gap to it, as a debug event.
fn conflict_event(
    id: VehicleId,
    other: VehicleId,
    accel: f64,
    kind: ConflictKind,
    gap: f64,
) -> DebugEvent {
    let kind = match kind {
        ConflictKind::Cross => "crossing",
        ConflictKind::Merge => "merging",
    };
    DebugEvent::term(
        id,
        "junction",
        accel,
        [
            ("vehicle", other.into()),
            ("conflict", kind.into()),
            ("gap", Field::length(gap)),
        ],
    )
}

/// Each conflict between a lane of `path` in `junction` and a lane of the
/// junction's: that lane's place on the path, the lane, where it starts along
/// the path, the other lane and the conflict, seen from the path's lane.
fn path_conflicts<'a>(
    network: &'a SimNetwork,
    conflicts: &'a Conflicts,
    junction: JunctionId,
    path: &'a [LaneId],
) -> impl Iterator<Item = (usize, LaneId, f64, LaneId, &'a Conflict)> + 'a {
    let lanes = network.junction(junction).lanes();
    (network.starts(path, 0.0))
        .filter(move |&(_, mine, _)| network.lane(mine).junction() == Some(junction))
        .flat_map(move |(k, mine, start)| {
            lanes.iter().filter_map(move |&theirs| {
                (conflicts.between(network, mine, theirs)).map(|c| (k, mine, start, theirs, c))
            })
        })
}

/// Whether a light holds either of two vehicles short of `conflict`, each with
/// the place on its path of its side's lane, if its path takes it there: the
/// first's side its `mine`, the second's its `theirs`. Then the conflict
/// doesn't count between them (see `zone`).
fn masked(
    network: &SimNetwork,
    lights: &Signals,
    [(a, ka), (b, kb)]: [(&Vehicle, Option<usize>); 2],
    conflict: &Conflict,
) -> bool {
    let [mine, theirs] = [conflict.slopes[0][0], conflict.slopes[1][0]];
    ka.is_some_and(|k| barrier::held_by(network, lights, a, k, conflict.mine.start, mine))
        || kb
            .is_some_and(|k| barrier::held_by(network, lights, b, k, conflict.theirs.start, theirs))
}

/// Whether a vehicle, its body at `extent`, has reached `conflict` on its own
/// lane, which starts `start` along its path: its front is past the start.
fn in_conflict(start: f64, conflict: &Conflict, extent: &Extent) -> bool {
    start + conflict.mine.start <= extent.front(conflict.slopes[0][0])
}

/// Whether `other`, its body at `extent`, has reached `conflict` on `theirs`,
/// the other side's lane: `None` if its path doesn't take it there.
fn other_in_conflict(
    network: &SimNetwork,
    other: &Vehicle,
    extent: &Extent,
    theirs: LaneId,
    conflict: &Conflict,
) -> Option<bool> {
    to_point(
        network,
        other,
        extent,
        theirs,
        conflict.theirs.start,
        conflict.slopes[1][0],
    )
    .map(|to| to <= 0.0)
}

/// How far `vehicle`'s front, at `extent`, is short of the point
/// `s` on `lane`, slanted at `slope`, along its path: `None` if its path
/// doesn't take it there.
fn to_point(
    network: &SimNetwork,
    vehicle: &Vehicle,
    extent: &Extent,
    lane: LaneId,
    s: f64,
    slope: f64,
) -> Option<f64> {
    let i = vehicle.path.iter().position(|&l| l == lane)?;
    Some(network.start_of(&vehicle.path, i) + s - extent.front(slope))
}

/// The lowest of the terms keeping `upper`, above `lower` in a
/// junction's queue, out of every conflict `lower` is already in and `upper`
/// hasn't reached, until `lower` has cleared it, each recorded to the debug
/// sink: infinite if none. Only a light masking a conflict (see `zone`) lets
/// a vehicle into one ahead of one above it; if it couldn't be lifted above
/// it, the one above gives way to it there instead, whatever the order: safe,
/// though not a term the order knows of.
pub(crate) fn backward_term<D: DebugSink>(
    state: &SimState,
    conflicts: &Conflicts,
    sink: &mut D,
    junction: JunctionId,
    upper: VehicleId,
    lower: VehicleId,
) -> f64 {
    let view = View::of(state, conflicts, junction);
    let View { network, vehicles, .. } = view;
    let (u, l) = (&vehicles[upper], &vehicles[lower]);
    let extents = [u, l].map(|v| Extent::of(network, v));
    let mut accel = f64::INFINITY;
    for (_, mine, start, theirs, conflict) in path_conflicts(network, conflicts, junction, &u.path)
    {
        let short = !in_conflict(start, conflict, &extents[0]);
        let inside = other_in_conflict(network, l, &extents[1], theirs, conflict) == Some(true);
        if !(short && inside) {
            continue;
        }
        if let Some((term, gap)) =
            conflict_term(view, u, mine, conflict, theirs, lower, start, extents)
        {
            sink.record(|| conflict_event(upper, lower, term, conflict.kind, gap));
            accel = accel.min(term);
        }
    }
    accel
}

/// Calls `each` with every term the junction would give `id` to keep out of
/// the way of `other`, with the gap it is for and the conflict's kind: one for
/// every conflict between a lane of its path in the junction and a lane of the
/// junction's (see [`conflict_term`]), but one a light holds either short of,
/// or one it is in already and `other` hasn't reached (see
/// [`backward_term`]).
fn pair_terms(
    view: View,
    id: VehicleId,
    other: VehicleId,
    mut each: impl FnMut(f64, f64, ConflictKind),
) {
    let network = view.network;
    let follower = &view.vehicles[id];
    let leader = &view.vehicles[other];
    let extents = [follower, leader].map(|v| Extent::of(network, v));
    for (k, mine, start, theirs, conflict) in
        path_conflicts(network, view.conflicts, view.junction, &follower.path)
    {
        // One a light holds back short of a conflict can't reach it, so it
        // holds nobody back there (see `zone`).
        let theirs_at = leader.path.iter().position(|&l| l == theirs);
        if masked(
            network,
            view.lights,
            [(follower, Some(k)), (leader, theirs_at)],
            conflict,
        ) {
            continue;
        }
        // Nor where it is in the conflict already and the one above hasn't
        // reached it: that one waits for it instead (see `backward_term`).
        let inside = in_conflict(start, conflict, &extents[0]);
        let short =
            other_in_conflict(network, leader, &extents[1], theirs, conflict) == Some(false);
        if inside && short {
            continue;
        }
        if let Some((term, gap)) = conflict_term(
            view, follower, mine, conflict, theirs, other, start, extents,
        ) {
            each(term, gap, conflict.kind);
        }
    }
}

/// The term a junction imposes on `follower` for `other`, above it in its
/// queue, where `mine`, a lane of its path starting `start` along it,
/// conflicts with `theirs`, their bodies at `extents`, and the gap that term
/// is for: `None` once
/// `other` has cleared the conflict on its lane, its rear past the end of it,
/// or, not headed onto `theirs`, while its body isn't in it; and once the
/// follower has cleared it on `mine`, as [`zone`] leaves it out.
///
/// Until then, the follower takes the gentlest of three ways of keeping out of
/// the other's way, each safe on its own:
///
/// - **Stopping short** of the conflict, as at a stopped vehicle there.
/// - **Following its progress:** a virtual vehicle at the speed of the other,
///   as far past the start of the follower's conflict as the other's rear is
///   past the end of its own, so it reaches that start just as the other clears
///   its conflict. This is virtual vehicle mapping, as in cooperative merging
///   (Uno et al., 1999). Only for one headed onto `theirs`.
/// - **Following it:** while the other moves the same general way as the
///   follower's conflict runs, and will still be as it leaves its own, its
///   nearest corner, a rear one, measured along the conflict's direction, at its
///   speed along that direction. The convex body is nowhere nearer along that
///   direction, at any angle, for a conflict that is roughly straight on the
///   follower's side. On the other's side, a lane bends one way by less than
///   half a turn, so one heading the same way now and as it leaves never swings
///   back across the follower's way in between. Without that, a vehicle turning
///   across could lead the follower into its conflict, then swing back into it.
///
/// A follower already past the start of its conflict is held back all the same:
/// it should not be there before the other has cleared, and at a merge, where
/// driving on never clears the way, dropping back is the only way out.
#[expect(
    clippy::too_many_arguments,
    reason = "each is a separate input; a struct bundling them would serve this function alone"
)]
fn conflict_term(
    view: View,
    follower: &Vehicle,
    mine: LaneId,
    conflict: &Conflict,
    theirs: LaneId,
    other: VehicleId,
    start: f64,
    [own, others]: [Extent; 2],
) -> Option<(f64, f64)> {
    let network = view.network;
    let leader = &view.vehicles[other];
    // The other one's rear along `theirs`, slanted as its conflict's end is,
    // if its path takes it there.
    let rear = (leader.path.iter().position(|&l| l == theirs))
        .map(|i| others.rear(conflict.slopes[1][1]) - network.start_of(&leader.path, i));
    let clear = match rear {
        Some(rear) => rear >= conflict.theirs.end,
        // Not headed there: only its body, lingering on the lane as it leaves
        // it, can be in the way. Beside it, overlapping it only where it runs
        // alongside its own, it is in the way only where its own lanes are.
        None if !network.left_behind(leader.path[0], theirs) => true,
        None => view.occupants[theirs].iter().find(|o| o.is_record_of(other)).is_none_or(|o| {
            o.s() >= conflict.theirs.end || o.s() + leader.spec.length <= conflict.theirs.start
        }),
    };
    // Nor once the follower has cleared it, its rear past the end on `mine`,
    // slanted as the end is: it is behind it, and it won't be in it again.
    let passed = start + conflict.mine.end <= own.rear(conflict.slopes[0][1]);
    if clear || passed {
        return None;
    }
    let term = |gap: f64, speed: f64| {
        (
            acceleration::interaction(&follower.spec, follower.speed, gap, speed),
            gap,
        )
    };
    let gentler = |a: (f64, f64), b: (f64, f64)| if b.0 > a.0 { b } else { a };
    let to_conflict = start + conflict.mine.start - own.front(conflict.slopes[0][0]);
    // Stopping short.
    let mut best = term(to_conflict, 0.0);
    // Following its progress.
    if let Some(rear) = rear {
        best = gentler(
            best,
            term(to_conflict + rear - conflict.theirs.end, leader.speed),
        );
    }
    // Following it, measured along the conflict from its start.
    let geometry = network.lane(mine).geometry();
    let at = geometry.lane_pos(conflict.mine.start, 0.0);
    let (origin, along) = (geometry.lane_to_world(at), geometry.tangent_at(at));
    let heading = leader.dir;
    // Leaving its conflict the same general way too: a lane bends one way, by
    // less than half a turn, so it never swings back across in between.
    let exit = network.lane(theirs).geometry();
    let leaving = exit.tangent_at(exit.lane_pos(conflict.theirs.end, 0.0));
    if heading.dot(along) > 0.0 && leaving.dot(along) > 0.0 {
        let corners = leader.corners().map(|corner| (corner - origin).dot(along));
        let nearest = corners.into_iter().fold(f64::INFINITY, f64::min);
        best = gentler(
            best,
            term(to_conflict + nearest, leader.speed * heading.dot(along)),
        );
    }
    Some(best)
}
