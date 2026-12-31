//! Pairs of `ecad-model` boards with the sizes and lengths of their rules (`specs/BOARD.md`).
#![cfg(feature = "board")]

pub mod board_fixture;

use std::collections::BTreeSet;

use ecad_model::Point;
use ecad_model::board::{Board, LengthRule, LengthRuleKind, Net, Pad, PadShape};
use ecad_model::geometry::{Contour, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use ecad_model::rules::PairRule;
use pcb_autorouter::board::{
    BoardOptions, Impedance, LengthRuleProblem, NetRule, NetSelect, OpenReason, Pairs, Plan, Pour,
    add_pours,
};
use pcb_autorouter::{Reply, route};

const LANES: usize = 2;

/// Two pairs across a 40 by 20 mm board with ground on both inner layers. The second one is shorter, and ends on `end`.
fn board(end: Layer) -> Board {
    let pad = |net: usize, x: f64, y: f64, layer: Layer| Pad {
        position: Point::from_mm(x, y),
        shape: PadShape::Rect,
        size: Size::new(mm(0.8), mm(0.3)),
        copper: Some(LayerSpan {
            from: layer,
            to: layer,
        }),
        net: Some(net),
        ..Pad::default()
    };
    let names = ["LANE0_P", "LANE0_N", "LANE1_P", "LANE1_N", "GND"];
    let mut board = Board {
        copper_layer_count: 4,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(40.0, 20.0))],
        nets: names
            .iter()
            .enumerate()
            .map(|(net, name)| Net {
                class: (net < 2 * LANES).then(|| "100R".to_owned()),
                ..Net::new(*name)
            })
            .collect(),
        ..Board::default()
    };
    for lane in 0..LANES {
        let y = 5.0 + 8.0 * lane as f64;
        let long = 30.0 - 4.0 * lane as f64;
        for (half, net) in [2 * lane, 2 * lane + 1].into_iter().enumerate() {
            let y = y - 0.25 + 0.5 * half as f64;
            board.pads.push(pad(net, 4.0, y, Layer::TOP_COPPER));
            board.pads.push(pad(net, 4.0 + long, y, end));
        }
    }
    board
}

fn options() -> BoardOptions {
    let pair = Some(PairRule {
        width: mm(0.18),
        gap: mm(0.16),
    });
    let rules = NetRule {
        track_width: mm(0.25),
        clearance: mm(0.15),
        pair,
        ..NetRule::default()
    };
    BoardOptions {
        class_rules: [("100R".to_owned(), rules)].into(),
        nets: NetSelect::prefix("LANE"),
        pairs: Pairs::Coupled { gap: None },
        ..BoardOptions::default()
    }
}

fn routed(board: &Board, options: &BoardOptions) -> Reply {
    let plan = Plan::new(board, options).unwrap();
    assert_eq!(plan.skipped, []);
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.differential_pairs.len(), LANES);
    reply
}

/// AR-BRD-11
#[test]
fn pairs_take_the_width_and_gap_of_their_class() {
    let board = board(Layer::TOP_COPPER);
    let reply = routed(&board, &options());
    assert!(reply.tracks.iter().all(|track| track.width_nm == mm(0.18)));
    let plan = Plan::new(&board, &options()).unwrap();
    let gaps: Vec<i64> = plan
        .request
        .differential_pairs
        .iter()
        .map(|pair| pair.gap_nm)
        .collect();
    assert_eq!(gaps, [mm(0.16); LANES]);

    let mut bare = options();
    bare.class_rules.clear();
    let plan = Plan::new(&board, &bare).unwrap();
    assert_eq!(plan.request.nets, []);
    assert_eq!(plan.skipped.len(), 2 * LANES);
}

/// AR-BRD-11, AR-BRD-12
#[test]
fn a_pair_with_a_delay_rule_or_missing_skew_limit_stays_open() {
    let mut board = board(Layer::TOP_COPPER);
    for (kind, nets, delay, why) in [
        (
            LengthRuleKind::Delay,
            vec![0],
            Some(50.0),
            LengthRuleProblem::Delay,
        ),
        (
            LengthRuleKind::Skew,
            vec![0, 1],
            Some(10.0),
            LengthRuleProblem::Delay,
        ),
        (
            LengthRuleKind::Skew,
            vec![0, 1],
            None,
            LengthRuleProblem::NoTolerance,
        ),
    ] {
        board.length_rules = vec![LengthRule {
            kind,
            nets,
            max_delay_ps: delay,
            enabled: true,
            within_pairs: kind == LengthRuleKind::Skew,
            ..LengthRule::default()
        }];
        let plan = Plan::new(&board, &options()).unwrap();
        assert_eq!(plan.request.differential_pairs.len(), 1);
        assert_eq!(plan.request.differential_pairs[0].positive_net, "LANE1_P");
        assert_eq!(plan.skipped.len(), 2);
        for skipped in plan.skipped {
            assert!(
                matches!(skipped.reason, OpenReason::LengthRule { problem, .. } if problem == why)
            );
        }
    }
}

/// AR-BRD-12, AR-LEN-6
#[test]
fn a_matched_group_of_pairs_gets_one_length() {
    let mut board = board(Layer::TOP_COPPER);
    let nets: Vec<usize> = (0..2 * LANES).collect();
    let rule = |kind, tolerance, within_pairs| LengthRule {
        name: "Lanes".to_owned(),
        kind,
        nets: nets.clone(),
        enabled: true,
        tolerance: Some(tolerance),
        within_pairs,
        ..LengthRule::default()
    };
    board.length_rules = vec![
        rule(LengthRuleKind::Matched, mm(0.2), false),
        rule(LengthRuleKind::Skew, mm(0.05), true),
    ];
    let reply = routed(&board, &options());
    let mut lengths = Vec::new();
    for pair in &reply.differential_pairs {
        assert!(pair.skew_nm.unwrap() <= 50_001.0, "{pair:?}");
        lengths.extend([
            pair.positive_length_nm.unwrap(),
            pair.negative_length_nm.unwrap(),
        ]);
    }
    let longest = lengths.iter().copied().fold(0.0, f64::max);
    let shortest = lengths.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(
        longest >= 30e6 && longest - shortest <= 200_001.0,
        "{lengths:?}"
    );
}

/// AR-BRD-12: a two-net match can span pairs, including one that is already routed.
#[test]
fn positive_halves_of_different_pairs_keep_their_match() {
    let mut board = board(Layer::TOP_COPPER);
    board.length_rules.push(LengthRule {
        kind: LengthRuleKind::Matched,
        nets: vec![0, 2],
        enabled: true,
        tolerance: Some(mm(0.2)),
        ..LengthRule::default()
    });
    let mut options = options();
    let plan = Plan::new(&board, &options).unwrap();
    let group = &plan.request.length_matches[0];
    assert_eq!(group.nets, ["LANE0_P", "LANE1_P"]);
    assert_eq!(group.max_skew_nm, Some(mm(0.15)));

    options.nets = NetSelect::prefix("LANE1");
    let waiting = Plan::new(&board, &options).unwrap();
    assert_eq!(waiting.skipped.len(), 2);
    assert_eq!(waiting.request.differential_pairs, []);
    assert!(waiting.skipped.iter().any(|item| matches!(
        &item.reason, OpenReason::LengthRule {
            problem: LengthRuleProblem::WaitsFor { net }, ..
        } if net == "LANE0_P"
    )));

    for (net, y) in [(0, 4.75), (1, 5.25)] {
        board
            .tracks
            .push(board_fixture::track(net, [4.0, y], [34.0, y]));
    }
    let fixed = Plan::new(&board, &options).unwrap();
    assert_eq!(fixed.skipped, []);
    let group = &fixed.request.length_matches[0];
    assert_eq!(group.nets, ["LANE1_P"]);
    assert_eq!(group.min_length_nm, Some(mm(29.85)));
    assert_eq!(group.max_length_nm, Some(mm(30.15)));
}

/// AR-BRD-17, AR-DP-12
#[test]
fn a_pair_with_an_impedance_has_the_sizes_of_each_layer() {
    let mut board = board(Layer::BOTTOM_COPPER);
    let sizes = vec![
        Impedance {
            layer: Layer::TOP_COPPER,
            width: mm(0.2),
            gap: Some(mm(0.15)),
        },
        Impedance {
            layer: Layer::BOTTOM_COPPER,
            width: mm(0.24),
            gap: Some(mm(0.2)),
        },
    ];
    let mut options = options();
    options.impedance = (0..2 * LANES)
        .map(|net| (board.nets[net].name.clone(), sizes.clone()))
        .collect();
    let pours = [1, 2].map(|inner| Pour::plane(Layer::Copper(inner), 2 * LANES));
    add_pours(&mut board, &pours, &options).unwrap();
    let reply = routed(&board, &options);
    let used: BTreeSet<(&str, i64)> = reply
        .tracks
        .iter()
        .map(|track| (track.layer.as_str(), track.width_nm))
        .collect();
    let expected = [("bottom_copper", mm(0.24)), ("top_copper", mm(0.2))];
    assert_eq!(used, expected.into());
    assert_eq!(reply.vias.len(), 2 * LANES);
    assert!(
        reply
            .differential_pairs
            .iter()
            .all(|pair| pair.layer.is_none())
    );
}
