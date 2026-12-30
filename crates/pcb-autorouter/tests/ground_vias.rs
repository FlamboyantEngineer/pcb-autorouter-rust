//! Ground connections on the finished board, after its planes have been refilled.
#![cfg(feature = "board")]

use std::collections::BTreeMap;

use ecad_model::Point;
use ecad_model::board::{Board, Net, Pad, PadShape, Track, Via, ViaMask};
use ecad_model::geometry::{Contour, Shape, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{
    BoardOptions, NetSelect, Pairs, Pour, PourRules, add_pours, fill_pours, route_board,
    route_board_with,
};
use pcb_autorouter::{CancelToken, Error, GroundViaRule, GroundViaStatus, Router, ViaFence};

const INNER: [Layer; 2] = [Layer::Copper(1), Layer::Copper(2)];

fn rule() -> GroundViaRule {
    GroundViaRule {
        net: "GND".to_owned(),
        reference_layers: INNER.map(Layer::key),
        diameter_nm: mm(0.6),
        drill_nm: mm(0.3),
        clearance_nm: mm(0.2),
        pair_max_distance_nm: Some(mm(2.0)),
        fences: BTreeMap::new(),
    }
}

fn planes(rule: GroundViaRule) -> (Board, BoardOptions) {
    let mut board = Board {
        copper_layer_count: 4,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0))],
        nets: vec![Net::new("GND")],
        ..Board::default()
    };
    let options = BoardOptions {
        ground_vias: Some(rule),
        via_mask: [ViaMask::Open { diameter: mm(0.7) }, ViaMask::Covered],
        // No ground pads on this board. Preserve the planes before adding any vias.
        pours: PourRules {
            keep_islands: true,
            ..PourRules::default()
        },
        ..BoardOptions::default()
    };
    let pours = INNER.map(|layer| Pour::plane(layer, 0));
    add_pours(&mut board, &pours, &options).unwrap();
    fill_pours(&mut board, &options).unwrap();
    assert!(board.zones.iter().all(|zone| !zone.fill.is_empty()));
    (board, options)
}

fn fence() -> (Board, BoardOptions) {
    let fence = ViaFence {
        pitch_nm: mm(2.0),
        gap_nm: mm(0.6),
    };
    let (mut board, options) = planes(GroundViaRule {
        pair_max_distance_nm: None,
        fences: [("RF".to_owned(), fence)].into(),
        ..rule()
    });
    board.nets.push(Net::new("RF"));
    board.tracks.push(Track {
        shape: Shape::Line {
            start: Point::from_mm(2.0, 5.0),
            end: Point::from_mm(18.0, 5.0),
        },
        layer: Layer::TOP_COPPER,
        width: mm(0.2),
        net: Some(1),
        component: None,
        id: None,
    });
    (board, options)
}

#[test]
fn both_rows_follow_an_existing_track_with_no_open_nets() {
    let (mut board, options) = fence();
    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!(routed.reply.tracks, []);
    assert_eq!(board.tracks.len(), 1);
    assert_eq!(board.vias.len(), routed.ground_vias.len());
    for report in &routed.ground_vias {
        assert_eq!(report.status, GroundViaStatus::Placed);
        assert_eq!(report.signal_net, "RF");
        assert_eq!(report.signal_at[1], mm(5.0));
        assert_eq!(report.ground_at, report.fence_at);
    }
    for via in &board.vias {
        assert_eq!(via.net, Some(0));
        assert_eq!(via.span, LayerSpan::THROUGH);
        assert_eq!(via.mask, options.via_mask);
        assert_eq!((via.diameter, via.drill), (mm(0.6), mm(0.3)));
    }
    // The minimum centre offset includes the track half-width and the via radius.
    for y in [mm(4.0), mm(6.0)] {
        let mut xs: Vec<_> = board
            .vias
            .iter()
            .filter(|via| via.position.y == y)
            .map(|via| via.position.x)
            .collect();
        xs.sort_unstable();
        assert_eq!(xs, (1..=9).map(|i| i * mm(2.0)).collect::<Vec<_>>());
    }

    let vias = board.vias.clone();
    let again = route_board(&mut board, &options).unwrap();
    assert_eq!(board.vias, vias);
    assert_eq!(again.ground_vias.len(), vias.len());
    assert!(
        again
            .ground_vias
            .iter()
            .all(|report| report.status == GroundViaStatus::Reused)
    );
}

#[test]
fn each_half_of_a_pair_gets_a_return_at_its_layer_change() {
    let (mut board, mut options) = planes(rule());
    options.pairs = Pairs::Coupled { gap: Some(mm(0.2)) };
    options.fast_beside_ground = false;
    board.nets.extend(["LANE_P", "LANE_N"].map(Net::new));
    for (net, y) in [(1, 4.75), (2, 5.25)] {
        for (layer, x) in [(Layer::TOP_COPPER, 3.0), (Layer::BOTTOM_COPPER, 17.0)] {
            board.pads.push(Pad {
                net: Some(net),
                position: Point::from_mm(x, y),
                shape: PadShape::Rect,
                size: Size::new(mm(0.8), mm(0.3)),
                copper: Some(LayerSpan {
                    from: layer,
                    to: layer,
                }),
                ..Pad::default()
            });
        }
    }
    let routed = route_board(&mut board, &options).unwrap();
    assert!(routed.open.is_empty(), "{:?}", routed.open);
    assert_eq!(routed.reply.differential_pairs.len(), 1);
    assert_eq!(routed.ground_vias.len(), 2);
    for net in [1, 2] {
        let signal = board.vias.iter().find(|via| via.net == Some(net)).unwrap();
        let report = routed
            .ground_vias
            .iter()
            .find(|r| r.signal_net == board.nets[net].name)
            .unwrap();
        assert!(matches!(
            report.status,
            GroundViaStatus::Placed | GroundViaStatus::Reused
        ));
        assert_eq!(report.signal_at, [signal.position.x, signal.position.y]);
        assert_eq!(report.fence_at, None);
        let [x, y] = report.ground_at.unwrap();
        let at = Point::new(x, y);
        assert!(
            board
                .vias
                .iter()
                .any(|via| via.net == Some(0) && via.position == at)
        );
        let distance = signal.position.distance(at);
        assert!((mm(0.8) as f64..=mm(2.0) as f64).contains(&distance));
    }
}

#[test]
fn losing_a_plane_or_an_unrelated_connection_withdraws_only_new_vias() {
    let (mut before, mut options) = fence();
    options.nets = NetSelect::prefix("RF");
    options.pours.thermal = None;
    let existing = Point::from_mm(2.0, 4.0);
    before.vias.push(Via {
        net: Some(0),
        ..Via::new(existing, mm(0.6), mm(0.3))
    });
    // A separate pour on the bottom connects two pads of a net outside the job.
    before.nets.push(Net::new("A"));
    let layer = Layer::BOTTOM_COPPER;
    for x in [5.0, 15.0] {
        before.pads.push(Pad {
            net: Some(2),
            position: Point::from_mm(x, 8.0),
            shape: PadShape::Rect,
            size: Size::new(mm(1.0), mm(1.0)),
            copper: Some(LayerSpan {
                from: layer,
                to: layer,
            }),
            ..Pad::default()
        });
    }
    add_pours(&mut before, &[Pour::plane(layer, 2)], &options).unwrap();
    fill_pours(&mut before, &options).unwrap();
    for lost in [0, 1, 2] {
        let mut board = before.clone();
        let routed = route_board_with(
            &mut board,
            &options,
            &mut Router::new(),
            &CancelToken::new(),
            &mut |trial| {
                if trial.vias.len() > before.vias.len() {
                    if lost == 1 {
                        // Only the old barrel loses contact with this plane.
                        trial.zones[lost].fill[0].holes.push(Contour::rect(
                            Point::from_mm(1.5, 3.5),
                            Point::from_mm(2.5, 4.5),
                        ));
                    } else {
                        trial.zones[lost].fill.clear();
                    }
                }
                Ok(())
            },
            &mut |_| {},
        )
        .unwrap();
        assert_eq!(board, before);
        let saved = Some([existing.x, existing.y]);
        assert!(routed.ground_vias.iter().any(|r| r.ground_at == saved));
        assert!(routed.ground_vias.len() > 1);
        for report in routed.ground_vias {
            if report.fence_at == saved {
                assert_eq!(report.status, GroundViaStatus::Reused);
                assert_eq!(report.ground_at, saved);
            } else {
                assert_eq!(report.status, GroundViaStatus::RefillRejected);
                assert_eq!(report.ground_at, None);
            }
        }
    }
}

#[test]
fn a_foreign_pour_must_keep_the_larger_stitch_clearance_after_refilling() {
    let (mut before, mut options) = fence();
    options.rules.clearance = mm(0.2);
    options.ground_vias.as_mut().unwrap().clearance_nm = mm(0.5);
    before.nets.push(Net::new("PWR"));
    let power = Pour::plane(Layer::BOTTOM_COPPER, 2);
    add_pours(&mut before, &[power], &options).unwrap();
    fill_pours(&mut before, &options).unwrap();

    // The native filler only knows the net's ordinary 0.2 mm clearance.
    let mut board = before.clone();
    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!(board, before);
    assert_ne!(routed.ground_vias, []);
    assert!(routed.ground_vias.iter().all(|report| {
        report.status == GroundViaStatus::RefillRejected && report.ground_at.is_none()
    }));

    // The lower row is at y = 6 mm. A 0.3 mm land radius plus the larger
    // clearance leaves the edge of the power fill at exactly 6.8 mm.
    for shortfall in [0, 1] {
        let mut board = before.clone();
        let routed = route_board_with(
            &mut board,
            &options,
            &mut Router::new(),
            &CancelToken::new(),
            &mut |trial| {
                if !trial.vias.is_empty() {
                    trial.zones[2].fill[0].outline = Contour::rect(
                        Point::new(mm(1.0), mm(6.8) - shortfall),
                        Point::from_mm(19.0, 9.0),
                    );
                }
                Ok(())
            },
            &mut |_| {},
        )
        .unwrap();
        let expected = if shortfall == 0 {
            GroundViaStatus::Placed
        } else {
            GroundViaStatus::RefillRejected
        };
        assert_eq!(routed.ground_vias.len(), 18);
        assert!(
            routed
                .ground_vias
                .iter()
                .all(|report| report.status == expected)
        );
        assert_eq!(board.vias.is_empty(), shortfall != 0);
    }
}

#[test]
fn a_drawn_plane_without_a_fill_cannot_serve_as_a_reference() {
    let (mut board, options) = fence();
    board.zones[0].fill.clear();
    let routed = route_board_with(
        &mut board,
        &options,
        &mut Router::new(),
        &CancelToken::new(),
        &mut |_| Ok(()),
        &mut |_| {},
    )
    .unwrap();
    assert_eq!(board.vias, []);
    assert_ne!(routed.ground_vias, []);
    for report in routed.ground_vias {
        assert_eq!(report.status, GroundViaStatus::MissingReference);
        assert_eq!(report.ground_at, None);
    }
}

#[test]
fn cancelling_the_trial_refill_keeps_the_input_board() {
    let (mut board, options) = fence();
    let before = board.clone();
    let cancel = CancelToken::new();
    let result = route_board_with(
        &mut board,
        &options,
        &mut Router::new(),
        &cancel,
        &mut |trial| {
            if !trial.vias.is_empty() {
                cancel.cancel();
            }
            Ok(())
        },
        &mut |_| {},
    );
    assert!(matches!(result, Err(Error::Cancelled)));
    assert_eq!(board, before);
}
