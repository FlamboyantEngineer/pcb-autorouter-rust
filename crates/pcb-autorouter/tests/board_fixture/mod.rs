//! Synthetic copper shared by the board integration tests. Dimensions are in millimeters.
use ecad_model::Point;
use ecad_model::board::{Board, Drill, KeepOut, Net, Pad, PadKind, PadShape, Track, Zone};
use ecad_model::geometry::{Contour, Shape, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{BoardOptions, Movable};

/// An empty 20 × 10 mm board with numbered nets in the given order.
pub fn blank(nets: &[&str], layers: u8) -> Board {
    Board {
        copper_layer_count: layers,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0))],
        nets: nets.iter().map(|name| Net::new(*name)).collect(),
        ..Board::default()
    }
}

const TOP: LayerSpan = LayerSpan {
    from: Layer::TOP_COPPER,
    to: Layer::TOP_COPPER,
};

/// A rectangular 1 × 0.6 mm surface pad on top.
pub fn pad(net: usize, x: f64, y: f64) -> Pad {
    Pad {
        position: Point::from_mm(x, y),
        shape: PadShape::Rect,
        size: Size::new(mm(1.0), mm(0.6)),
        copper: Some(TOP),
        net: Some(net),
        ..Pad::default()
    }
}

/// A plated round hole.
pub fn drill(diameter: f64) -> Drill {
    Drill {
        diameter: mm(diameter),
        plated: true,
        ..Drill::default()
    }
}

/// A 1 mm square through-hole pad with a 0.5 mm plated hole.
pub fn hole_pad(net: usize, x: f64, y: f64) -> Pad {
    Pad {
        kind: PadKind::ThroughHole,
        size: Size::new(mm(1.0), mm(1.0)),
        copper: Some(LayerSpan::THROUGH),
        drill: Some(drill(0.5)),
        ..pad(net, x, y)
    }
}

/// A straight 0.2 mm track on top.
pub fn track(net: usize, from: [f64; 2], to: [f64; 2]) -> Track {
    let shape = Shape::Line {
        start: Point::from_mm(from[0], from[1]),
        end: Point::from_mm(to[0], to[1]),
    };
    Track {
        net: Some(net),
        ..Track::new(Layer::TOP_COPPER, mm(0.2), shape)
    }
}

/// An unfilled rectangular zone.
pub fn zone(net: Option<usize>, layer: Layer, min: [f64; 2], max: [f64; 2]) -> Zone {
    let outline = Contour::rect(
        Point::from_mm(min[0], min[1]),
        Point::from_mm(max[0], max[1]),
    );
    Zone {
        net,
        ..Zone::new(layer, outline)
    }
}

/// Test the fill polygons directly, including their holes.
pub fn filled(zone: &Zone, x: f64, y: f64) -> bool {
    use ecad_model::outline::point_in_polygon;
    let at = Point::from_mm(x, y);
    zone.fill.iter().any(|part| {
        let within = |contour: &Contour| point_in_polygon(at, &contour.flatten(100.0));
        within(&part.outline) && !part.holes.iter().any(within)
    })
}

/// Limit routing to the top copper layer.
pub fn top_only() -> BoardOptions {
    BoardOptions {
        routing_layers: Some(vec![Layer::TOP_COPPER]),
        ..BoardOptions::default()
    }
}

/// B dips too close to the keep-out for A to pass. The outline leaves no way around B.
pub fn shift_board([left, right]: [f64; 2], keepout: KeepOut) -> Board {
    let way = [[2.0, 9.0], [5.0, 6.0], [5.8, 5.2], [14.2, 5.2], [18.0, 9.0]];
    Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 9.8))],
        nets: vec![Net::new("A"), Net::new("B")],
        pads: vec![
            pad(0, left, 5.0),
            pad(0, right, 5.0),
            pad(1, 2.0, 9.0),
            pad(1, 18.0, 9.0),
        ],
        tracks: way
            .windows(2)
            .map(|ends| track(1, ends[0], ends[1]))
            .collect(),
        zones: vec![Zone {
            keepout: Some(keepout),
            ..zone(None, Layer::TOP_COPPER, [6.0, 0.0], [14.0, 4.7])
        }],
        ..Board::default()
    }
}

/// The checked and edit modes also have to leave room for a pour.
pub fn shift_with_pours_allowed() -> Board {
    shift_board(
        [0.9, 19.1],
        KeepOut {
            tracks: true,
            vias: true,
            ..KeepOut::NONE
        },
    )
}

/// Route A on top and let B shift at most 2 mm.
pub fn shift_options() -> BoardOptions {
    BoardOptions {
        nets: vec![0].into(),
        movable: Some(Movable {
            nets: vec![1].into(),
            region: None,
            distance: mm(2.0),
        }),
        ..top_only()
    }
}
