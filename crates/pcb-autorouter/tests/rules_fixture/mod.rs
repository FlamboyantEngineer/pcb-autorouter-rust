//! Synthetic single-layer signals and rectangles for routing rule tests.
use pcb_autorouter::{Net, Point, Polygon, Terminal};

/// One millimetre in nanometres.
pub const MM: i64 = 1_000_000;

/// Axis-aligned polygon, starting at its low corner.
pub fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

/// Two single-terminal groups on F, with 0.2 mm width and clearance.
pub fn net(name: &str, ends: [Point; 2]) -> Net {
    let groups = ends.into_iter().map(|[x, y]| {
        vec![Terminal {
            x_nm: x,
            y_nm: y,
            layers: vec!["F".into()],
            ..Terminal::default()
        }]
    });
    Net {
        name: name.into(),
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_diameter_nm: 600_000,
        via_drill_nm: 300_000,
        groups: groups.collect(),
        ..Net::default()
    }
}
