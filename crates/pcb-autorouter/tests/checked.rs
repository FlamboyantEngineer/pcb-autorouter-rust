//! Routing with a look at the pours afterwards (`specs/CHECKED.md`).
#![cfg(feature = "board")]

use ecad_model::Point;
use ecad_model::board::{Board, LengthRule, LengthRuleKind, Net, Pad, PadShape};
use ecad_model::geometry::{Contour, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{
    BoardError, BoardOptions, Plan, Pour, Routed, add_pours, fill_pours, route_board,
    route_board_with,
};
use pcb_autorouter::{CancelToken, Error, Router};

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

/// A ground pour on top joins the pads at the left and at the right. A runs from the lower edge to the upper one
/// between them. B stays at the left.
fn board() -> Board {
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0))],
        nets: ["GND", "A", "B"].map(Net::new).into(),
        ..Board::default()
    };
    board.pads = vec![
        pad(0, 5.0, 5.0),
        pad(0, 15.0, 5.0),
        pad(1, 10.0, 0.7),
        pad(1, 10.0, 9.3),
        pad(2, 2.0, 2.0),
        pad(2, 2.0, 8.0),
    ];
    let options = BoardOptions::default();
    add_pours(&mut board, &[Pour::plane(Layer::TOP_COPPER, 0)], &options).unwrap();
    fill_pours(&mut board, &options).unwrap();
    board
}

fn top_only() -> BoardOptions {
    BoardOptions {
        routing_layers: Some(vec![Layer::TOP_COPPER]),
        ..BoardOptions::default()
    }
}

/// Names of the nets that are still open.
fn open(board: &Board) -> Vec<String> {
    let plan = Plan::new(board, &BoardOptions::default()).unwrap();
    let names = plan.request.nets.into_iter().map(|net| net.name);
    names.collect()
}

fn nets(routed: &Routed, board: &Board) -> Vec<Option<usize>> {
    let tracks = &board.tracks[routed.first_track..];
    let mut nets: Vec<_> = tracks.iter().map(|track| track.net).collect();
    nets.sort_unstable();
    nets.dedup();
    nets
}

#[test]
fn a_track_that_cuts_a_pour_takes_another_way() {
    let mut board = board();
    let options = BoardOptions::default();
    // Without the check the pour is cut.
    let mut cut = board.clone();
    let plan = Plan::new(&cut, &options).unwrap();
    let reply = pcb_autorouter::route(&plan.request).unwrap();
    plan.apply(&mut cut, &reply);
    fill_pours(&mut cut, &options).unwrap();
    assert_eq!(open(&cut), ["GND"]);

    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!(routed.detours, [1]);
    assert_eq!((&*routed.mended, &*routed.withheld), (&[][..], &[][..]));
    assert_eq!(routed.open, []);
    assert_eq!(open(&board), [""; 0]);
    assert_eq!(nets(&routed, &board), [Some(1), Some(2)]);
}

#[test]
fn a_net_without_another_way_is_left_out_and_the_rest_stays() {
    let mut board = board();
    let routed = route_board(&mut board, &top_only()).unwrap();
    assert_eq!(routed.withheld, [1]);
    assert_eq!(routed.open.len(), 1);
    assert_eq!(routed.open[0].net, 1);
    assert!(routed.open[0].reason.to_string().contains("cut a pour"));
    assert_eq!(open(&board), ["A"]);
    assert_eq!(nets(&routed, &board), [Some(2)]);
}

/// AR-CHK-11
#[test]
fn only_the_connection_that_cuts_a_pour_is_left_out() {
    let mut board = board();
    // A supply with one more pad at the lower edge, to the left of the cut.
    board.pads.push(pad(1, 7.0, 0.7));
    fill_pours(&mut board, &top_only()).unwrap();
    let routed = route_board(&mut board, &top_only()).unwrap();
    assert_eq!(routed.withheld, [1]);
    assert_eq!(routed.open.len(), 1);
    assert!(
        routed.open[0]
            .reason
            .to_string()
            .starts_with("Some of its tracks")
    );
    assert_eq!(nets(&routed, &board), [Some(1), Some(2)]);
    let own = board.tracks[routed.first_track..].iter();
    let own = own.filter(|track| track.net == Some(1));
    let tops = own.map(|track| track.shape.bbox().max.y);
    assert!(tops.max().unwrap() < mm(2.0), "only the short one is there");
    assert_eq!(open(&board), ["A"]);
}

#[test]
fn a_pour_that_has_to_be_cut_is_joined_again() {
    let mut board = board();
    // One track on one layer: A cannot leave the top.
    board.length_rules = vec![LengthRule {
        kind: LengthRuleKind::Length,
        nets: vec![1],
        max: Some(mm(12.0)),
        enabled: true,
        ..LengthRule::default()
    }];
    let options = BoardOptions {
        nets: vec![1].into(),
        ..BoardOptions::default()
    };
    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!(routed.mended, [0]);
    assert_eq!((&*routed.open, &*routed.withheld), (&[][..], &[][..]));
    assert_eq!(open(&board), ["B"]);
    assert_eq!(nets(&routed, &board), [Some(0), Some(1)]);
    assert!(board.vias.iter().all(|via| via.net == Some(0)));
}

#[test]
fn another_tool_can_fill_the_pours_and_an_error_changes_nothing() {
    let start = board();
    let options = BoardOptions::default();
    let mut board = start.clone();
    let mut count = 0;
    let mut fill = |board: &mut Board| {
        count += 1;
        fill_pours(board, &options)
    };
    let cancel = CancelToken::new();
    let mut router = Router::new();
    route_board_with(&mut board, &options, &mut router, &cancel, &mut fill).unwrap();
    assert!(count > 1);

    let mut board = start.clone();
    let mut fail = |_: &mut Board| {
        let message = "no".to_owned();
        Err(BoardError::Fill { message }.into())
    };
    let result = route_board_with(&mut board, &options, &mut router, &cancel, &mut fail);
    assert!(matches!(result, Err(Error::Board(BoardError::Fill { .. }))));
    cancel.cancel();
    let mut fill = |board: &mut Board| fill_pours(board, &options);
    let result = route_board_with(&mut board, &options, &mut router, &cancel, &mut fill);
    assert!(matches!(result, Err(Error::Cancelled)));
    assert_eq!(board, start);
}
