//! Boards with several outlines or none (`specs/BOARD.md`, `specs/POURS.md`).
#![cfg(feature = "board")]

use ecad_model::Point;
use ecad_model::board::{Board, Net, Pad, PadShape, Zone};
use ecad_model::geometry::{Contour, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use ecad_model::outline::point_in_polygon;
use pcb_autorouter::Error;
use pcb_autorouter::board::{
    BoardError, BoardOptions, Plan, Pour, add_pours, fill_pours, route_board,
};

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Contour {
    Contour::rect(Point::from_mm(x0, y0), Point::from_mm(x1, y1))
}

fn pad(net: usize, x: f64, y: f64) -> Pad {
    Pad {
        position: Point::from_mm(x, y),
        shape: PadShape::Rect,
        size: Size::new(mm(1.0), mm(0.6)),
        copper: Some(LayerSpan {
            from: Layer::TOP_COPPER,
            to: Layer::TOP_COPPER,
        }),
        net: Some(net),
        ..Pad::default()
    }
}

/// Two boards of 20 x 10 mm with 5 mm between them. The nets `A` and `GND` are on both.
fn panel() -> Board {
    let at = |x: f64| {
        [
            pad(0, x + 3.0, 5.0),
            pad(0, x + 17.0, 5.0),
            pad(1, x + 3.0, 8.0),
        ]
    };
    Board {
        copper_layer_count: 2,
        outlines: vec![rect(0.0, 0.0, 20.0, 10.0), rect(25.0, 0.0, 45.0, 10.0)],
        nets: ["A", "GND"].map(Net::new).to_vec(),
        pads: [at(0.0), at(25.0)].concat(),
        ..Board::default()
    }
}

fn pour(outline: Contour) -> Zone {
    Zone {
        settings: None,
        layer: Layer::BOTTOM_COPPER,
        net: Some(1),
        outline,
        holes: Vec::new(),
        fill: Vec::new(),
        priority: 0,
        keepout: None,
        component: None,
        name: None,
        id: None,
    }
}

/// Whether the fill of any pour has a place.
fn filled(board: &Board, x: f64, y: f64) -> bool {
    let at = Point::from_mm(x, y);
    let mut fills = board.zones.iter().flat_map(|zone| &zone.fill);
    let inside = |ring: &Contour| point_in_polygon(at, &ring.flatten(100.0));
    fills.any(|area| inside(&area.outline) && !area.holes.iter().any(inside))
}

/// AR-PR-11
#[test]
fn the_pours_of_a_panel_are_filled_on_each_board() {
    let mut board = panel();
    // One reaches over both, the other lies in the second board.
    board.zones.push(pour(rect(-5.0, -5.0, 30.0, 15.0)));
    board.zones.push(pour(rect(32.0, 1.0, 44.0, 9.0)));
    fill_pours(&mut board, &BoardOptions::default()).unwrap();
    for (x, expected) in [(0.2, false), (10.0, true), (19.8, false), (22.5, false)] {
        assert_eq!(filled(&board, x, 5.0), expected, "{x}");
    }
    for (x, expected) in [(25.2, false), (28.0, true), (31.0, false), (40.0, true)] {
        assert_eq!(filled(&board, x, 5.0), expected, "{x}");
    }

    // A board in the cut-out of its frame.
    let mut board = panel();
    board.outlines = vec![rect(0.0, 0.0, 45.0, 10.0), rect(10.0, 2.0, 30.0, 8.0)];
    board.cutouts = vec![rect(8.0, 1.0, 32.0, 9.0)];
    let plane = Pour::plane(Layer::BOTTOM_COPPER, 1);
    let options = BoardOptions::default();
    add_pours(&mut board, &[plane], &options).unwrap();
    assert_eq!(board.zones.len(), 2);
    fill_pours(&mut board, &options).unwrap();
    for (x, expected) in [
        (5.0, true),
        (7.8, false),
        (9.0, false),
        (10.2, false),
        (20.0, true),
    ] {
        assert_eq!(filled(&board, x, 5.0), expected, "{x}");
    }
}

/// AR-PR-11
#[test]
fn a_pour_is_filled_on_a_board_without_an_outline() {
    let mut board = panel();
    board.outlines.clear();
    let options = BoardOptions::default();
    let mut whole = board.clone();
    whole.zones.push(pour(rect(-5.0, 0.0, 60.0, 10.0)));
    fill_pours(&mut whole, &options).unwrap();
    assert!(filled(&whole, -4.9, 5.0) && filled(&whole, 59.9, 5.0));

    // The box of the copper goes from the first pad to the last.
    add_pours(
        &mut board,
        &[Pour::plane(Layer::BOTTOM_COPPER, 1)],
        &options,
    )
    .unwrap();
    let bounds = board.zones[0].outline.bbox();
    assert_eq!(
        [bounds.min, bounds.max],
        [Point::from_mm(2.5, 4.7), Point::from_mm(42.5, 8.3)]
    );
    let area = rect(0.0, 0.0, 50.0, 3.0);
    let pour = Pour {
        area: Some(area.clone()),
        ..Pour::plane(Layer::TOP_COPPER, 1)
    };
    add_pours(&mut board, &[pour], &options).unwrap();
    assert_eq!(board.zones[1].outline.bbox(), area.bbox());
}

/// AR-BRD-49
#[test]
fn one_board_of_a_panel_is_routed() {
    let error = |board: &Board, options: &BoardOptions| match Plan::new(board, options) {
        Err(Error::Board(error)) => Some(error),
        _ => None,
    };
    let mut board = panel();
    let mut options = BoardOptions::default();
    let several = error(&board, &options).unwrap();
    assert_eq!(several, BoardError::Outlines { count: 2 });
    assert!(several.to_string().contains("`outline`"), "{several}");
    options.outline = Some(2);
    let none = BoardError::NoSuchOutline {
        outline: 2,
        count: 2,
    };
    assert_eq!(error(&board, &options), Some(none));
    options.outline = Some(1);
    options.connection = Some([0, 1]);
    assert_eq!(
        error(&board, &options),
        Some(BoardError::OtherBoard { pad: 0 })
    );
    options.connection = None;

    board.zones.push(pour(rect(0.0, 0.0, 45.0, 10.0)));
    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!(routed.open, []);
    assert_ne!(board.tracks, []);
    for track in &board.tracks {
        let bounds = track.shape.bbox();
        assert!(
            bounds.min.x > mm(25.0) && bounds.max.x < mm(45.0),
            "{bounds:?}"
        );
        assert_eq!(track.net, Some(0));
    }
    // The first board is still to do.
    options.outline = Some(0);
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(plan.request.nets.len(), 1);
    route_board(&mut board, &options).unwrap();
    assert!(
        board
            .tracks
            .iter()
            .any(|track| track.shape.bbox().max.x < mm(20.0))
    );
}
