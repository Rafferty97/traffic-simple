# Performance

How fast a step is, and how to measure it, so a change's effect, or a slow drift, shows. The goal is a step for 10,000 vehicles well inside a frame (see [the design](DESIGN.md), Goals).

## How to measure

- **Benchmarks:** `cargo bench -p traffic-network --bench city -- city_step`: `10k_16x16` keeps 10,000 vehicles on a 16 by 16 grid of 200 m blocks; `flooded_4x4` floods a 4 by 4 grid of 100 m blocks. The grids are the network tests' (`network/tests/common/junctions.rs`), their crossroads alternating signalised and by priority. `junctions` and `sim/benches/ring.rs` cover junctions and lane changes: its `changing_step` keeps nearly every car on two rings changing lanes, unlike real traffic, to isolate what a change costs. The city and junction benchmarks time the same minute of traffic, after two to settle, replayed from a snapshot (`network/benches/support`): stepped on throughout, they measured whatever traffic criterion had run them into, tens of thousands of steps on, which any change to how vehicles move made different traffic, the flooded grid holding up to 9% more vehicles 30,000 steps in.
- **Edits:** `cargo bench -p traffic-network --bench conflicts` times working out a junction's conflicts, as an edit changing it does: the network tests' square crossroads with one and two lanes each way (12 and 24 lanes through), a 60° one and the hook-turn crossroads.
- **Throughput:** `cargo test --release -p traffic-network --test throughput -- --ignored --nocapture` prints how many cars busy intersections and grids get through, and the vehicle-seconds spent at rest waiting at lines and stuck in junctions: a measurement to compare before and after a change, not a check.
- **Where:** on the idle desktop (`ssh alex-pc`), not a laptop in use, where whatever else is running moves a step by 15–20%, more than most changes do.
- **Compare only within one session, back to back,** each commit from a clean `git archive`, so nothing uncommitted leaks in: the same tree measured 7% apart in two sessions on one night.
- **Instructions retired** over a fixed number of steps, from a test run under `/usr/bin/time -l` on macOS, tell work from code layout, which on the laptop moves a step by several percent with no change in work.
- **Profiling:** build with `--profile profiling` (release with debug symbols) and sample with samply, or on macOS record with `xctrace record --template 'Time Profiler' --launch -- <bench binary> --bench --profile-time 25 <bench>` and resolve addresses with `atos -i`, which names inlined frames.

## Latest

**Benchmarks,** 2026-12-03, desktop (Ryzen 9 7900, Windows), `8184574`; criterion's middle estimate per step, before the city and junction benchmarks replayed a window, so theirs measured later traffic. Back to back in that session, twice each, `5e6a214` was within noise of it: rounding the front axle's corners cost nothing measurable, so placing it is spent on loads rather than arithmetic. As in the session before, every benchmark ran slower than on 2026-12-02, the base included.

| Benchmark | Time |
| --- | --- |
| `city_step/10k_16x16` | 3.356 ms |
| `city_step/flooded_4x4` | 275.4 µs |
| `junction_step/crossroads_2` | 73.55 µs |
| `junction_step/signals_2` | 48.52 µs |
| `junction_step/ramps` | 25.38 µs |
| `ring_step/100` | 15.98 µs |
| `ring_step/1000` | 135.5 µs |
| `ring_step/10000` | 1.328 ms |

**Conflicts,** 2026-12-20, desktop, back to back twice against the commit before, which tested every point against every piece and every step along each line across a crossing; criterion's middle estimate per junction. About nine tenths of what remains is finding crossings' slanted ends, mostly the 40 halvings refining each line's edges.

| Benchmark | Before | After |
| --- | --- | --- |
| `conflicts/crossroads_1` | 4.60–5.14 ms | 0.64–0.73 ms |
| `conflicts/crossroads_2` | 24.0–25.7 ms | 3.21–3.38 ms |
| `conflicts/oblique_1` | 5.09–5.33 ms | 0.92–0.95 ms |
| `conflicts/hook` | 6.99–7.12 ms | 1.10–1.21 ms |

**Throughput,** 2026-12-02, `109db0c`; 10 seeds of 10 minutes each.

| Scenario | Through | Waiting at a line (veh·s) | Stuck in a junction (veh·s) |
| --- | --- | --- | --- |
| signals, 1 lane | 1776 | 13,769 | 216 |
| signals, 2 lanes | 2916 | 24,067 | 261 |
| signals, 3 lanes | 4353 | 34,159 | 328 |
| turn on red, 2 lanes | 3047 | 20,313 | 438 |
| keep clear, 2 lanes | 2903 | 28,637 | 195 |
| give way, 1 lane | 2006 | 12,809 | 721 |
| give way, 2 lanes | 3358 | 16,591 | 1,520 |
| T, stop | 1904 | 8,100 | 132 |
| all-way, 1 lane | 1682 | 7,342 | 57 |
| all-way, 2 lanes | 2334 | 19,821 | 27 |
| grid, 1 lane | 5144 | 135,404 | 13,374 |
| grid, 2 lanes | 8878 | 152,061 | 2,616 |

**Where the time goes,** 2026-11-25, laptop, `297fb1f`, `10k_16x16`: shares of a step, which suggest it is bound by memory more than arithmetic, much of the self time being loads.

| Share | Phase | Inside it |
| --- | --- | --- |
| 37% | longitudinal update | own leader search and terms 23%, gap acceptance 9.7%; junction terms 8.8%; applying decisions 4%; friction's lane speeds 3.4% |
| 22% | lane-change update | incentives 13%: `room_to_change` 6%, `record_index`'s linear search 3.5% |
| 18% | motion | `smooth_point_along` 9.4%, placing the front axle; projecting the rear axle 4.7% |
| 16% | occupancy | re-projecting each record's rear corners, about 10% |
| 7% | junction queues | `reorder` 3.6%, scanning back 3% |
