//! Headless benchmark: working out a junction's conflicts, as an edit that
//! changes the junction does, for the network tests' crossroads (see
//! `tests/common`): square with one and two lanes each way, and oblique,
//! whose acute turns are the longest crossings.

use std::f64::consts::FRAC_PI_3;

use criterion::{Criterion, criterion_group, criterion_main};
use traffic_network::compile;
use traffic_sim::{Conflicts, JunctionId};

#[path = "../tests/common/junctions.rs"]
mod junctions;

fn conflicts(c: &mut Criterion) {
    let mut group = c.benchmark_group("conflicts");
    let cases = [
        ("crossroads_1", junctions::signalised_crossroads(1)),
        ("crossroads_2", junctions::signalised_crossroads(2)),
        (
            "oblique_1",
            junctions::signalised_oblique_crossroads(1, FRAC_PI_3),
        ),
        ("hook", junctions::hook_crossroads().0),
    ];
    for (name, net) in cases {
        let compiled = compile(&net).unwrap();
        let network = compiled.sim_network();
        let ids: Vec<JunctionId> = network.junctions().map(|(id, _)| id).collect();
        let lanes: usize = ids.iter().map(|&id| network.junction(id).lanes().len()).sum();
        println!("{name}: {} junction(s), {lanes} lanes", ids.len());
        group.bench_function(name, |b| {
            b.iter(|| {
                let mut table = Conflicts::default();
                table.update(network, &ids);
                table
            })
        });
    }
    group.finish();
}

criterion_group!(benches, conflicts);
criterion_main!(benches);
