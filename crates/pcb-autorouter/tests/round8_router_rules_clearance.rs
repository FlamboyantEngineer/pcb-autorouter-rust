//! Gaps of exactly the clearance.

pub mod rules_fixture;
use rules_fixture::{MM, net, rect};

use pcb_autorouter::{Backend, Obstacle, Request, route};

/// Whether a track of 0.2 mm with a clearance of 0.2 mm gets through a gap of 0.6 mm that is narrower on both sides.
fn passes(kind: &str, narrower: i64) -> bool {
    let mut request = Request::new(rect(0, 0, 20 * MM, 10 * MM), vec!["F".into()]);
    request.backend = Backend::Cpu;
    let half = 300_000 - narrower;
    let walls = [
        rect(9 * MM, -MM, 11 * MM, 5 * MM - half),
        rect(9 * MM, 5 * MM + half, 11 * MM, 11 * MM),
    ];
    match kind {
        "cut-outs" => request.cutouts = walls.to_vec(),
        "outline" => request.outline = rect(0, 5 * MM - half, 20 * MM, 5 * MM + half),
        _ => {
            for (index, polygon) in walls.into_iter().enumerate() {
                request.obstacles.push(Obstacle {
                    layer: "F".into(),
                    net: "GND".into(),
                    pad_id: (kind == "pads").then(|| format!("pad{index}")),
                    polygon,
                    ..Obstacle::default()
                });
            }
        }
    }
    request
        .nets
        .push(net("A", [[2 * MM, 5 * MM], [18 * MM, 5 * MM]]));
    route(&request).unwrap().unresolved.is_empty()
}

#[test]
fn a_track_goes_through_a_gap_of_its_width_and_twice_the_clearance() {
    for kind in ["polygons", "pads", "cut-outs", "outline"] {
        assert!(passes(kind, 0), "{kind}");
        assert!(!passes(kind, 1), "{kind}, 1 nm less on both sides");
    }
}
