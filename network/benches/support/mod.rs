//! Timing steps of traffic that changes as it runs, such as a network flooded
//! with more than it can take, whose queues grow for as long as it runs.
//! Criterion steps a benchmark for as long as it measures, so stepping one
//! simulation throughout would measure later and later traffic, and any
//! change to how vehicles move, however slight, would measure different
//! traffic. Instead every step measured is one of the same window, replayed
//! from a snapshot: a restored simulation runs on bit for bit.

use std::time::{Duration, Instant};

use criterion::Bencher;

/// How long a window of traffic is: a minute, about a signal cycle, at 30 Hz.
pub(crate) const WINDOW: u64 = 1800;

/// Times `step` on traffic `fresh` makes from a snapshot, a [`WINDOW`] of
/// steps at a time, carried across criterion's samples, so they cover the
/// window evenly; making it afresh isn't timed.
pub(crate) fn windowed<T>(b: &mut Bencher, fresh: impl Fn() -> T, mut step: impl FnMut(&mut T)) {
    let mut traffic = fresh();
    let mut taken = 0;
    b.iter_custom(|iters| {
        let mut elapsed = Duration::ZERO;
        let mut left = iters;
        while left > 0 {
            if taken == WINDOW {
                traffic = fresh();
                taken = 0;
            }
            let steps = left.min(WINDOW - taken);
            let start = Instant::now();
            for _ in 0..steps {
                step(&mut traffic);
            }
            elapsed += start.elapsed();
            (taken, left) = (taken + steps, left - steps);
        }
        elapsed
    });
}
