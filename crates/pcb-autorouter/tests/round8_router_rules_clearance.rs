//! Gaps of exactly the clearance.

use pcb_autorouter::{Backend, Net, Obstacle, Polygon, Request, Terminal, route};

const MM: i64 = 1_000_000;

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn end(x: i64, y: i64) -> Vec<Terminal> {
    vec![Terminal {
        x_nm: x,
        y_nm: y,
        layers: vec!["F".into()],
        ..Terminal::default()
    }]
}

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
    request.nets.push(Net {
        name: "A".into(),
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_diameter_nm: 600_000,
        via_drill_nm: 300_000,
        groups: vec![end(2 * MM, 5 * MM), end(18 * MM, 5 * MM)],
        ..Net::default()
    });
    route(&request).unwrap().unresolved.is_empty()
}

#[test]
fn a_track_goes_through_a_gap_of_its_width_and_twice_the_clearance() {
    for kind in ["polygons", "pads", "cut-outs", "outline"] {
        assert!(passes(kind, 0), "{kind}");
        assert!(!passes(kind, 1), "{kind}, 1 nm less on both sides");
    }
}
