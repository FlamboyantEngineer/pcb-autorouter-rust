//! `Autoroute` gives only new copper, so it must not count on copper that shifts.
#![cfg(feature = "edit")]

use ecad_edit::{BoardIds, Rules, Snapshot, merge};
use ecad_model::Point;
use ecad_model::board::{Board, KeepOut, Net, Pad, PadShape, Track, Zone};
use ecad_model::geometry::{Contour, Shape, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{Autoroute, BoardOptions, Movable, Plan};
use pcb_autorouter::route;

/// A track of B beside the only way for A, which it could leave.
fn board() -> Board {
    let net = |name: &str| Net {
        name: name.to_owned(),
        class: None,
    };
    let pad = |net, x, y| Pad {
        position: Point::from_mm(x, y),
        shape: PadShape::Rect,
        size: Size::new(mm(1.0), mm(0.6)),
        copper: Some(LayerSpan {
            from: Layer::TOP_COPPER,
            to: Layer::TOP_COPPER,
        }),
        net: Some(net),
        ..Pad::default()
    };
    let way = [[2.0, 9.0], [5.0, 6.0], [5.8, 5.2], [14.2, 5.2], [18.0, 9.0]];
    let tracks = way.windows(2).map(|ends| Track {
        layer: Layer::TOP_COPPER,
        width: mm(0.2),
        shape: Shape::Line {
            start: Point::from_mm(ends[0][0], ends[0][1]),
            end: Point::from_mm(ends[1][0], ends[1][1]),
        },
        net: Some(1),
        component: None,
    });
    Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 9.8))],
        nets: vec![net("A"), net("B")],
        pads: vec![
            pad(0, 0.9, 5.0),
            pad(0, 19.1, 5.0),
            pad(1, 2.0, 9.0),
            pad(1, 18.0, 9.0),
        ],
        tracks: tracks.collect(),
        zones: vec![Zone {
            layer: Layer::TOP_COPPER,
            net: None,
            outline: Contour::rect(Point::from_mm(6.0, 0.0), Point::from_mm(14.0, 4.7)),
            holes: Vec::new(),
            fill: Vec::new(),
            priority: 0,
            keepout: Some(KeepOut {
                tracks: true,
                vias: true,
                ..KeepOut::NONE
            }),
            component: None,
            name: None,
        }],
        ..Board::default()
    }
}

/// AR-BRD-24
#[test]
fn changes_do_not_count_on_copper_that_shifts() {
    let start = Snapshot::new(board(), BoardIds::default(), Rules::default());
    let options = BoardOptions {
        nets: vec![0].into(),
        routing_layers: Some(vec![Layer::TOP_COPPER]),
        movable: Some(Movable {
            nets: vec![1].into(),
            region: None,
            distance: mm(2.0),
        }),
        ..BoardOptions::default()
    };
    let plan = Plan::new(&start.board, &options).unwrap();
    let reply = route(&plan.request).unwrap();
    assert!(!reply.moves.is_empty(), "{:?}", reply.unresolved);

    let mut router = Autoroute::new(options);
    let changes = router.route(&start).unwrap();
    assert_eq!(merge(&start, &start, &changes).conflicts, []);
    assert_eq!(changes, []);
    assert_eq!(router.open.keys().collect::<Vec<_>>(), ["A"]);
}
