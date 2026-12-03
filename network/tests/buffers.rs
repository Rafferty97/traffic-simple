//! Painted buffers between lanes, as between a tram's lane and a car's: road
//! surface, a solid line along each lane's edge beside it, and nothing to the
//! simulation. Lanes apart with no buffer between them are split, as by a
//! raised median.

use glam::DVec2;
use traffic_network::{Buffer, MarkingStyle, Network, Path, Road, RoadLane, kmh, render};
use traffic_sim::{Classes, Side};

mod common;
use common::{compiled, warnings};

/// A road 100 m along +x, with a car's lane at the kerb and a tram's lane
/// beside it, 0.5 m apart, and `buffers` between them.
fn road(buffers: Vec<Buffer>) -> Network {
    let mut net = Network::new(Side::Left);
    net.add_road(Road {
        path: Path::new(DVec2::ZERO).line_to(DVec2::new(100.0, 0.0)),
        speed_limit: kmh(40.0),
        forward: vec![
            RoadLane::new(-5.75, 3.5),
            RoadLane::new(-1.75, 3.5).allowing(Classes::TRAMS),
        ],
        reverse: vec![],
        skew: Default::default(),
        buffers,
    });
    net
}

/// The styles of the lines drawn along the road at `y` across it, at its middle.
fn lines_at(net: &Network, y: f64) -> Vec<MarkingStyle> {
    let drawn = render(net, 0.01).unwrap();
    let along = |m: &&traffic_network::Marking| {
        m.points.iter().all(|q| (q.y - y).abs() < 1e-6) && m.points.iter().any(|q| q.x < 50.0)
    };
    drawn.markings.iter().filter(along).map(|m| m.style).collect()
}

/// Whether the road's surface covers the point at `y` across it, at its middle.
fn surfaced(net: &Network, y: f64) -> bool {
    let drawn = render(net, 0.01).unwrap();
    drawn.roads.iter().any(|strip| {
        let [right, left] = [&strip.right, &strip.left].map(|edge| edge[edge.len() / 2].y);
        right - 1e-9 <= y && y <= left + 1e-9
    })
}

#[test]
fn a_painted_buffer_is_road_surface_with_a_solid_line_along_each_lane_beside_it() {
    let net = road(vec![Buffer::new(-3.75, 0.5)]);
    assert!(surfaced(&net, -3.75));
    assert_eq!(lines_at(&net, -4.0), [MarkingStyle::Solid]);
    assert_eq!(lines_at(&net, -3.5), [MarkingStyle::Solid]);
    // Nothing to the simulation: two lanes, neither beside the other.
    let compiled = compiled(&net);
    assert_eq!(compiled.sim_network().lanes().count(), 2);
    let car = compiled.sim_network().lane(compiled.lanes(net.road_id(0).unwrap(), 0)[0]);
    assert!(car.adj(Side::Left).is_none());
}

#[test]
fn lanes_apart_with_no_buffer_between_them_are_split() {
    let net = road(vec![]);
    assert!(!surfaced(&net, -3.75));
    assert_eq!(lines_at(&net, -4.0), [MarkingStyle::Edge]);
    assert_eq!(lines_at(&net, -3.5), [MarkingStyle::Edge]);
}

#[test]
fn a_buffer_that_cant_be_drawn_is_left_out_with_a_warning() {
    let net = road(vec![Buffer::through(vec![])]);
    assert_eq!(
        warnings(&net),
        "road 0: its buffer 0's stations are missing, not finite, or not in order along the road"
    );
    assert!(!surfaced(&net, -3.75));
    assert_eq!(lines_at(&net, -4.0), [MarkingStyle::Edge]);
}

#[test]
fn a_buffer_at_the_kerb_is_road_its_edge_the_road_s_and_its_intersection_reaches_it() {
    // A lane east, a buffer 1 m wide beside it at the kerb, into an
    // intersection at x = 100, a road going on from x = 110.
    let mut net = Network::new(Side::Left);
    let road = |net: &mut Network, from: f64| {
        net.add_road(Road {
            path: Path::new(DVec2::new(from, 0.0)).line_to(DVec2::new(from + 100.0, 0.0)),
            speed_limit: kmh(40.0),
            forward: vec![RoadLane::new(-1.75, 3.5)],
            reverse: vec![],
            skew: Default::default(),
            buffers: vec![Buffer::new(-4.0, 1.0)],
        })
    };
    let (a, b) = (road(&mut net, 0.0), road(&mut net, 110.0));
    let x = net.add_intersection(vec![a, b]);
    net.intersection_mut(x).add_lanes(a, vec![vec![0]]);
    assert!(surfaced(&net, -4.0));
    assert_eq!(lines_at(&net, -3.5), [MarkingStyle::Solid]);
    assert_eq!(lines_at(&net, -4.5), [MarkingStyle::Edge]);
    // The intersection's mouth on the first road runs across the buffer too.
    let drawn = render(&net, 0.01).unwrap();
    let mouth = drawn.intersections[0].iter().filter(|q| (q.x - 100.0).abs() < 1e-9);
    let kerb = mouth.map(|q| q.y).fold(f64::INFINITY, f64::min);
    assert!((kerb + 4.5).abs() < 1e-9, "{kerb}");
}
