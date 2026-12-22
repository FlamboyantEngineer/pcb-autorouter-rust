use serde_json::json;

use super::Gpu;
use crate::GpuOptions;
use crate::geometry::{Bounds, Geometry};
use crate::grid::Grid;
use crate::octilinear::{DIRECTIONS, NO_HEADING, VIA_COST, step_cost};
use crate::protocol::Request;
use crate::search::{Anchor, Path, Search};

/// The adapter that `PCB_AUTOROUTER_GPU_ADAPTER` names, such as `llvmpipe` for Mesa on the CPU.
fn options() -> GpuOptions {
    GpuOptions {
        adapter: std::env::var("PCB_AUTOROUTER_GPU_ADAPTER").ok(),
        ..GpuOptions::default()
    }
}

fn anchor(grid: &Grid, x: usize, y: usize, layer: usize, heading: usize, cost: u32) -> Anchor {
    let node = grid.node(x, y, layer);
    Anchor {
        terminal_index: 0,
        node,
        heading,
        points: vec![grid.point(node)],
        cost,
        via_at: None,
        breakout: None,
        lead_layer: None,
    }
}

fn path_cost(grid: &Grid, path: &Path) -> u32 {
    let mut cost = path.source.cost + path.target.cost;
    let mut previous = path.source.heading;
    for nodes in path.nodes.windows(2) {
        let (x1, y1, l1) = grid.xyz(nodes[0]);
        let (x2, y2, l2) = grid.xyz(nodes[1]);
        if l1 == l2 {
            let vector = (x2 as i32 - x1 as i32, y2 as i32 - y1 as i32);
            let direction = DIRECTIONS
                .iter()
                .position(|&delta| delta == vector)
                .unwrap();
            cost += step_cost(previous, direction).unwrap();
            previous = direction;
        } else {
            assert_eq!((x1, y1), (x2, y2));
            cost += VIA_COST;
            previous = NO_HEADING;
        }
    }
    cost
}

#[test]
#[ignore = "requires a DX12 or Vulkan hardware adapter"]
fn packed_search_preserves_cost_and_order_for_heterogeneous_windows() {
    let board: Request = serde_json::from_value(json!({
        "version":1, "backend":"gpu", "grid_nm":250_000,
        "layers":["F.Cu","B.Cu"], "routing_layers":["F.Cu","B.Cu"],
        "outline":[[0,0],[33_000_000,0],[33_000_000,25_000_000],[0,25_000_000]],
        "obstacles":[{"layer":"F.Cu","polygon":[[5_000_000,0],[6_000_000,0],
            [6_000_000,25_000_000],[5_000_000,25_000_000]]}],
        "nets":[{"name":"A","pass":"other","width_nm":200_000,"clearance_nm":150_000,
            "via_diameter_nm":650_000,"via_drill_nm":300_000,"groups":[]}]
    }))
    .unwrap();
    let bounds = Bounds::polygon(&board.outline);
    let geometry = Geometry::new(&board);
    let build = |window, layers: &[usize]| {
        Grid::build(
            bounds,
            window,
            board.grid_nm,
            layers,
            &geometry,
            &board.nets[0],
        )
        .unwrap()
    };
    let long = build(
        Bounds::between([10_000_000, 2_000_000], [25_000_000, 8_500_000]),
        &[0, 1],
    );
    let blocked = build(
        Bounds::between([2_000_000, 2_000_000], [9_000_000, 8_000_000]),
        &[0],
    );
    let short = build(
        Bounds::between([10_000_000, 10_000_000], [13_000_000, 13_500_000]),
        &[0],
    );
    let searches = vec![
        Search::new(
            &short,
            vec![anchor(&short, 2, 2, 0, NO_HEADING, 0)],
            vec![anchor(&short, 7, 7, 0, NO_HEADING, 0)],
        ),
        Search::new(
            &long,
            vec![anchor(&long, 3, 6, 0, 0, 100)],
            vec![
                anchor(&long, 44, 8, 1, NO_HEADING, 300),
                anchor(&long, 40, 20, 1, 3, 500),
            ],
        ),
        Search::new(
            &blocked,
            vec![anchor(&blocked, 2, 2, 0, NO_HEADING, 0)],
            vec![anchor(&blocked, 25, 18, 0, NO_HEADING, 0)],
        ),
        Search::new(
            &short,
            Vec::new(),
            vec![anchor(&short, 5, 5, 0, NO_HEADING, 0)],
        ),
    ];
    let expected: Vec<_> = searches
        .iter()
        .map(|search| search.cpu().0.map(|path| path_cost(search.grid, &path)))
        .collect();
    assert!(expected[0].is_some() && expected[1].is_some());
    assert_eq!(expected[2..], [None, None]);
    let gpu = Gpu::new(&options()).unwrap();
    let (paths, batched_dispatches) = gpu.search_batch(&searches).unwrap();
    let actual: Vec<_> = paths
        .iter()
        .zip(&searches)
        .map(|(result, search)| {
            assert!(!result.limited);
            result
                .path
                .as_ref()
                .map(|path| path_cost(search.grid, path))
        })
        .collect();
    assert_eq!(actual, expected);
    let mut serial_dispatches = 0;
    for (search, cost) in searches.iter().zip(expected) {
        let (result, dispatches) = gpu.search(search).unwrap();
        assert!(!result.limited);
        assert_eq!(
            result
                .path
                .as_ref()
                .map(|path| path_cost(search.grid, path)),
            cost
        );
        serial_dispatches += dispatches;
    }
    assert!(batched_dispatches < serial_dispatches);
}
