//! Simplifying tracks already on a board (AR-BRD-52 through AR-BRD-54).
#![cfg(feature = "edit")]

use std::collections::BTreeMap;

use ecad_edit::{BoardIds, Change, Rules, Snapshot, merge};
use ecad_model::Point;
use ecad_model::board::{Board, DiffPair, LengthRule, Net, Pad, Track, ValueSource, Via};
use ecad_model::geometry::{Contour, Shape, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{BoardOptions, Plan, optimize_tracks};
use pcb_autorouter::{CancelToken, Error, GroundViaRule};

// A is one nanometre off the normal grid.
const FIRST_Y: f64 = 4.000_001;

/// Two parallel signals with a four-bend detour between straight pad exits.
fn routed() -> Snapshot {
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 16.0))],
        nets: vec![Net::new("A"), Net::new("B")],
        ..Board::default()
    };
    let mut ids = BoardIds {
        stable: true,
        ..BoardIds::default()
    };
    let top = Layer::TOP_COPPER;
    for (net, y) in [FIRST_Y, 11.0].into_iter().enumerate() {
        for x in [2.0, 18.0] {
            board.pads.push(Pad {
                net: Some(net),
                position: Point::from_mm(x, y),
                size: Size::new(mm(1.0), mm(1.0)),
                copper: Some(LayerSpan { from: top, to: top }),
                ..Pad::default()
            });
        }
        let path = [
            (4.0, y),
            (6.0, y),
            (8.0, y + 2.0),
            (12.0, y + 2.0),
            (14.0, y),
            (16.0, y),
            (18.0, y),
        ];
        let mut start = Point::from_mm(2.0, y);
        for (i, (x, y)) in path.into_iter().enumerate() {
            let end = Point::from_mm(x, y);
            let mut track = Track::new(top, mm(0.2), Shape::Line { start, end });
            track.net = Some(net);
            board.tracks.push(track);
            ids.tracks.push(Some(format!("track-{net}-{i}")));
            start = end;
        }
    }
    Snapshot::new(board, ids, Rules::default())
}

#[test]
fn only_the_chosen_signal_loses_bends_even_off_the_default_grid() {
    let on = routed();
    let options = BoardOptions {
        nets: vec![0].into(),
        ..BoardOptions::default()
    };
    let result = optimize_tracks(&on, &options, &CancelToken::new()).unwrap();
    assert_eq!(result.improved.len(), 1);
    let (before, after) = &result.improved["A"];
    assert_eq!(before.bends, 4);
    assert!(after.bends < before.bends && after.length_nm < before.length_nm);
    assert!(result.skipped.is_empty());
    assert!(
        result
            .changes
            .iter()
            .any(|change| matches!(change, Change::AddTrack { .. }))
    );
    assert!(result.changes.iter().all(|change| match change {
        Change::RemoveTrack { id } => id.starts_with("track-0-"),
        Change::AddTrack { net, .. } => net.as_deref() == Some("A"),
        _ => false,
    }));
    let explicit = BoardOptions {
        track_grid: Some([mm(0.01); 2]),
        ..options
    };
    let constrained = optimize_tracks(&on, &explicit, &CancelToken::new()).unwrap();
    assert_eq!(constrained.changes, Vec::<Change>::new());
    let board = on.with(&result.changes).unwrap().board;
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert!(plan.request.nets.is_empty() && plan.skipped.is_empty());
}

#[test]
fn a_shortcut_must_clear_a_pad_of_an_open_net() {
    let mut on = routed();
    let mut obstacle = on.board.pads[2].clone();
    obstacle.position = Point::from_mm(10.0, FIRST_Y);
    on.board.pads.push(obstacle);
    let options = BoardOptions::from(&on.rules);
    let result = optimize_tracks(&on, &options, &CancelToken::new()).unwrap();
    assert!(result.skipped.contains_key("B"));
    let (before, after) = &result.improved["A"];
    assert!(after.length_nm < before.length_nm && after.bends > 0);
    let checked = merge(&on, &on, &result.changes);
    assert!(checked.conflicts.is_empty() && checked.warnings.is_empty());
}

#[test]
fn pairs_length_rules_and_tracks_without_ids_protect_their_copper() {
    let mut on = routed();
    let options = BoardOptions::default();
    let cancel = CancelToken::new();
    on.board.diff_pairs.push(DiffPair {
        name: "AB".into(),
        positive: 0,
        negative: 1,
        classes: Vec::new(),
        source: ValueSource::File,
    });
    let unchanged = |on: &Snapshot| {
        let result = optimize_tracks(on, &options, &cancel).unwrap();
        assert!(result.changes.is_empty() && result.improved.is_empty());
        assert_eq!(result.skipped.len(), 2);
    };
    unchanged(&on);
    on.board.diff_pairs.clear();
    on.board.length_rules.push(LengthRule {
        enabled: true,
        nets: vec![0],
        max: Some(mm(30.0)),
        ..LengthRule::default()
    });
    on.ids.tracks.truncate(on.board.tracks.len() / 2);
    unchanged(&on);
    on.board.length_rules[0].nets.clear();
    unchanged(&on);
    cancel.cancel();
    assert!(matches!(
        optimize_tracks(&routed(), &options, &cancel),
        Err(Error::Cancelled)
    ));
}

#[test]
fn the_stitching_ground_is_protected_even_without_a_recognized_ground_name() {
    let on = routed();
    let options = BoardOptions {
        ground_vias: Some(GroundViaRule {
            net: "A".into(),
            reference_layers: [Layer::TOP_COPPER, Layer::BOTTOM_COPPER].map(Layer::key),
            diameter_nm: mm(0.6),
            drill_nm: mm(0.3),
            clearance_nm: mm(0.2),
            pair_max_distance_nm: Some(mm(2.0)),
            fences: BTreeMap::new(),
        }),
        ..BoardOptions::default()
    };
    let result = optimize_tracks(&on, &options, &CancelToken::new()).unwrap();
    assert_eq!(result.skipped["A"], "protected net or length rule");
    assert_eq!(result.improved.len(), 1);
    assert!(result.improved.contains_key("B"));
}

#[test]
fn a_partly_unresolved_length_rule_protects_every_signal_until_disabled() {
    let mut on = routed();
    on.board.length_rules.push(LengthRule {
        enabled: true,
        nets: vec![1, usize::MAX],
        max: Some(mm(30.0)),
        ..LengthRule::default()
    });
    let options = BoardOptions::default();
    let cancel = CancelToken::new();
    let result = optimize_tracks(&on, &options, &cancel).unwrap();
    assert_eq!(result.changes, []);
    assert_eq!(result.skipped.len(), 2);
    assert_eq!(result.skipped["A"], "unresolved length rule or xSignal");
    on.board.length_rules[0].enabled = false;
    assert_eq!(
        optimize_tracks(&on, &options, &cancel)
            .unwrap()
            .improved
            .len(),
        2
    );
}

#[test]
fn redundant_track_ends_are_trimmed_only_on_the_selected_board() {
    let mut on = routed();
    on.board.outlines.push(Contour::rect(
        Point::from_mm(25.0, 0.0),
        Point::from_mm(45.0, 16.0),
    ));
    let mut tail = on.board.tracks[0].clone();
    let Shape::Line { start, .. } = &mut on.board.tracks[0].shape else {
        unreachable!();
    };
    let end = Point::from_mm(2.25, FIRST_Y);
    tail.shape = Shape::Line { start: *start, end };
    *start = end;
    on.board.tracks.push(tail);
    on.ids.tracks.push(Some("tail".into()));

    let mut options = BoardOptions {
        nets: vec![0].into(),
        outline: Some(1),
        ..BoardOptions::default()
    };
    let cancel = CancelToken::new();
    let result = optimize_tracks(&on, &options, &cancel).unwrap();
    assert_eq!(result.changes, []);
    options.outline = Some(0);
    let result = optimize_tracks(&on, &options, &cancel).unwrap();
    assert!(
        result
            .changes
            .contains(&Change::RemoveTrack { id: "tail".into() })
    );
}

#[test]
fn a_via_between_layers_stays_in_place_and_keeps_its_id() {
    let mut on = routed();
    let bottom = Layer::BOTTOM_COPPER;
    on.board.pads[3].copper = Some(LayerSpan {
        from: bottom,
        to: bottom,
    });
    on.board.tracks.last_mut().unwrap().layer = bottom;
    let mut via = Via::new(Point::from_mm(16.0, 11.0), mm(0.6), mm(0.3));
    via.net = Some(1);
    on.board.vias.push(via);
    on.ids.vias.push(Some("bridge".into()));
    let result = optimize_tracks(&on, &BoardOptions::default(), &CancelToken::new()).unwrap();
    let after = on.with(&result.changes).unwrap();
    assert_eq!(after.board.vias, on.board.vias);
    assert_eq!(after.ids.vias, on.ids.vias);
    let plan = Plan::new(&after.board, &BoardOptions::default()).unwrap();
    assert!(plan.request.nets.is_empty() && plan.skipped.is_empty());
}
