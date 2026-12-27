//! Reasons as data: of refusals, of open nets, and of a whole reply (`specs/REQUEST.md`, `specs/BOARD.md`).
#![cfg(feature = "board")]

use std::collections::BTreeSet;

use ecad_model::Point;
use ecad_model::board::{Board, Drill, Hole, Net as BoardNet, Pad, PadShape};
use ecad_model::geometry::{Contour, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{
    BoardOptions, LengthRuleProblem, NetSelect, OpenReason, Pairs, PathProblem, SizeProblem,
    Skipped, route_board,
};
use pcb_autorouter::{
    BlockReason, Blocker, CornerGuard, Decoupling, DifferentialPair, Drill as RequestDrill,
    Failure, Fanout, LengthFailure, LengthMatch, MovementScope, Net, Obstacle, PairFailure,
    RefillRisk, Reply, Request, RequestPart, Terminal, Unresolved, route,
};

const MM: i64 = 1_000_000;

fn end(x: i64, y: i64) -> Vec<Terminal> {
    vec![Terminal {
        x_nm: x,
        y_nm: y,
        layers: vec!["F".into()],
        ..Terminal::default()
    }]
}

fn net(name: &str, y: i64) -> Net {
    Net {
        name: name.into(),
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_diameter_nm: 600_000,
        via_drill_nm: 300_000,
        groups: vec![end(2 * MM, y), end(18 * MM, y)],
        ..Net::default()
    }
}

fn square(x: i64, y: i64, half: i64) -> Vec<[i64; 2]> {
    vec![
        [x - half, y - half],
        [x + half, y - half],
        [x + half, y + half],
        [x - half, y + half],
    ]
}

fn request() -> Request {
    let edge = vec![[0, 0], [20 * MM, 0], [20 * MM, 10 * MM], [0, 10 * MM]];
    let mut request = Request::new(edge, vec!["F".into(), "B".into()]);
    request.nets = vec![net("A", 3 * MM), net("B", 7 * MM)];
    request
}

/// AR-REQ-9
#[test]
fn a_refusal_names_the_field_and_the_entry_that_is_wrong() {
    type Change = fn(&mut Request);
    use RequestPart as Part;
    let cases: &[(Part, Option<usize>, &str, Change)] = &[
        (Part::Version, None, "2", |r| r.version = 2),
        (Part::Grid, None, "9999", |r| r.grid_nm = 9_999),
        (Part::GridOrigin, None, "2 m", |r| {
            r.grid_origin_nm = [0, i64::MIN];
        }),
        (Part::TrackGrid, None, "30000", |r| {
            r.track_grid_nm = Some([10_000, 30_000]);
        }),
        (Part::ViaGrid, None, "0 nm", |r| {
            r.via_grid_nm = Some([0, 1]);
        }),
        (Part::EdgeClearance, None, "-1", |r| {
            r.edge_clearance_nm = -1;
        }),
        (Part::HoleToHole, None, "20000001", |r| {
            r.min_hole_to_hole_nm = 20_000_001;
        }),
        (Part::HoleToCopper, None, "-1", |r| {
            r.min_hole_to_copper_nm = -1;
        }),
        (Part::MaxRipups, None, "65", |r| r.max_ripups = 65),
        (Part::Layers, None, "twice", |r| r.layers.push("F".into())),
        (Part::RoutingLayers, Some(1), "\"X\"", |r| {
            r.routing_layers = vec!["F".into(), "X".into()];
        }),
        (Part::RoutingLayers, None, "0 entries", |r| {
            r.routing_layers.clear();
        }),
        (Part::Outline, None, "no area", |r| {
            r.outline = vec![[0, 0], [1, 1], [2, 2]];
        }),
        (Part::Cutouts, Some(0), "2 corners", |r| {
            r.cutouts = vec![vec![[0, 0], [1, 1]]];
        }),
        (Part::RefillRisks, Some(0), "penalty", |r| {
            r.refill_risks = vec![RefillRisk {
                layer: "F".into(),
                bounds: [0; 4],
                penalty: 0,
                nets: vec![],
            }];
        }),
        (Part::Costs, None, "\"X\"", |r| {
            r.costs.layers.insert("X".into(), 1);
        }),
        (Part::Obstacles, Some(1), "clearance is -5 nm", |r| {
            let good = Obstacle {
                layer: "F".into(),
                polygon: square(MM, MM, 10),
                ..Obstacle::default()
            };
            r.obstacles = vec![
                good.clone(),
                Obstacle {
                    clearance_nm: -5,
                    ..good
                },
            ];
        }),
        (Part::ViaInPadApproved, Some(0), "\"P7\"", |r| {
            r.via_in_pad_approved = vec!["P7".into()];
        }),
        (Part::Drills, Some(0), "diameter is 0 nm", |r| {
            r.drills = vec![RequestDrill::default()];
        }),
        (Part::CornerGuards, Some(0), "direction", |r| {
            r.corner_guards = vec![CornerGuard {
                net: "A".into(),
                layer: "F".into(),
                at: [0, 0],
                direction: [0, 0],
            }];
        }),
        (Part::Nets, Some(1), "another net", |r| {
            r.nets[1].name = "A".into();
        }),
        (Part::Nets, Some(1), "width is 0 nm", |r| {
            r.nets[1].width_nm = 0;
        }),
        (Part::Nets, Some(0), "drill", |r| {
            r.nets[0].via_drill_nm = 600_000;
        }),
        (Part::Nets, Some(0), "group 1 is empty", |r| {
            r.nets[0].groups[1].clear();
        }),
        (Part::Nets, Some(0), "terminal 0 of its group 1", |r| {
            r.nets[0].groups[1][0].layers.clear();
        }),
        (Part::Nets, Some(0), "fanout", |r| {
            r.nets[0].groups[0][0].fanout = Some(Fanout::Peripheral { direction: [1, 0] });
        }),
        (Part::Nets, Some(0), "one pad twice", |r| {
            r.nets[0].decoupling = vec![Decoupling {
                id: "d".into(),
                ic_pad_id: "P".into(),
                capacitor_pad_id: "P".into(),
            }];
        }),
        (Part::DifferentialPairs, Some(0), "gap is 0 nm", |r| {
            r.differential_pairs = vec![DifferentialPair {
                id: "p".into(),
                positive_net: "A".into(),
                negative_net: "B".into(),
                ..DifferentialPair::default()
            }];
        }),
        (Part::LengthMatches, Some(0), "no limit", |r| {
            r.length_matches = vec![LengthMatch {
                nets: vec!["A".into()],
                ..LengthMatch::default()
            }];
        }),
        (Part::Movement, None, "region", |r| {
            r.movement = Some(MovementScope {
                version: 1,
                region: [0; 4],
                max_displacement_nm: 1,
                items: vec![],
            });
        }),
    ];
    assert_eq!(request().validate(), Ok(()));
    let mut parts = BTreeSet::new();
    for (part, index, words, change) in cases {
        let mut request = request();
        change(&mut request);
        let invalid = request.validate().unwrap_err();
        assert_eq!((invalid.part, invalid.index), (*part, *index), "{invalid}");
        assert!(invalid.message.contains(words), "{invalid}");
        let text = serde_json::to_string(&invalid).unwrap();
        assert!(text.contains(&format!("\"part\":\"{part}\"")), "{text}");
        assert_eq!(
            serde_json::from_str::<pcb_autorouter::Invalid>(&text).unwrap(),
            invalid
        );
        parts.insert(*part);
    }
    // Each field with a limit has a case. The names are those of the JSON.
    let json = serde_json::to_value(request()).unwrap();
    assert!(
        parts
            .iter()
            .all(|part| json.get(part.to_string()).is_some())
    );
    assert_eq!(parts.len(), 23);
}

/// AR-PRG-5
#[test]
fn a_reply_can_be_read_back() {
    let mut request = request();
    request.optimize = true;
    // A is behind a wall, and the two of the pair have other pads than a pair can have.
    for layer in ["F", "B"] {
        request.obstacles.push(Obstacle {
            layer: layer.into(),
            item_id: Some("wall".into()),
            polygon: vec![
                [4 * MM, 0],
                [5 * MM, 0],
                [5 * MM, 5 * MM],
                [0, 5 * MM],
                [0, 4 * MM],
                [4 * MM, 4 * MM],
            ],
            ..Obstacle::default()
        });
    }
    request.nets.extend([net("P", 8 * MM), net("N", 9 * MM)]);
    request.nets[3].groups.push(end(10 * MM, 9 * MM));
    request.differential_pairs.push(DifferentialPair {
        id: "usb".into(),
        positive_net: "P".into(),
        negative_net: "N".into(),
        gap_nm: 200_000,
        ..DifferentialPair::default()
    });
    let reply = route(&request).unwrap();
    let text = serde_json::to_string(&reply).unwrap();
    assert_eq!(serde_json::from_str::<Reply>(&text).unwrap(), reply);

    let json: serde_json::Value = serde_json::from_str(&text).unwrap();
    assert_eq!(json["backend"], "cpu");
    let pair = &json["differential_pairs"][0];
    assert_eq!(pair["reason"], "unsupported_pair_topology");
    let open = json["unresolved"].as_array().unwrap();
    let of = |name: &str| open.iter().find(|net| net["net"] == name).unwrap();
    assert_eq!(of("A")["failure"], "blocked_frontier");
    assert_eq!(of("A")["blockers"][0]["item_id"], "wall");
    assert_eq!(of("P")["failure"], "differential_pair");
    // The sentence has the words and not the code.
    let words = PairFailure::UnsupportedPairTopology.to_string();
    let sentence = format!("The pair usb was not routed: {words}");
    assert_eq!(of("P")["reason"], sentence);
}

/// Three nets from left to right on two layers.
fn board(names: [&str; 3]) -> Board {
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 20.0))],
        ..Board::default()
    };
    for (net, name) in names.into_iter().enumerate() {
        board.nets.push(BoardNet::new(name));
        for x in [3.0, 17.0] {
            board.pads.push(Pad {
                position: Point::from_mm(x, 5.0 + 5.0 * net as f64),
                shape: PadShape::Rect,
                size: Size::new(mm(1.0), mm(1.0)),
                copper: Some(LayerSpan {
                    from: Layer::TOP_COPPER,
                    to: Layer::TOP_COPPER,
                }),
                net: Some(net),
                ..Pad::default()
            });
        }
    }
    board
}

/// AR-BRD-44
#[test]
fn an_open_net_has_what_was_in_its_way() {
    // A row of holes without copper leaves no gap for the middle net.
    let mut blocked = board(["A", "B", "C"]);
    for index in 0..20 {
        blocked.holes.push(Hole {
            position: Point::from_mm(10.0, 0.5 + f64::from(index)),
            drill: Drill {
                diameter: mm(0.8),
                ..Drill::default()
            },
            span: None,
            protection: ecad_model::board::ViaProtection::default(),
            component: None,
            id: None,
        });
    }
    let options = BoardOptions {
        nets: NetSelect::Name("B".into()),
        ..BoardOptions::default()
    };
    let routed = route_board(&mut blocked, &options).unwrap();
    let [open] = routed.open.as_slice() else {
        panic!("{:?}", routed.open)
    };
    let OpenReason::Router(unresolved) = &open.reason else {
        panic!("{open:?}")
    };
    assert_eq!(unresolved.failure, Failure::BlockedFrontier);
    // Each hole with a place beside it, and the two pads that are still apart.
    let holes: Vec<_> = (open.reason.blockers().iter())
        .filter(|blocker| {
            let id = blocker.item_id.as_deref();
            id.is_some_and(|id| id.starts_with("hole:"))
        })
        .collect();
    assert_ne!(holes, [] as [&Blocker; 0]);
    let near = |at: [i64; 2]| (at[0] - mm(10.0)).abs() <= mm(1.0);
    assert!(holes.iter().all(|hole| near(hole.at)), "{holes:?}");
    assert_eq!(unresolved.islands, [[0], [1]]);
    assert_eq!(open.reason.to_string(), unresolved.reason);
}

/// AR-BRD-44
#[test]
fn a_pair_that_the_router_cannot_lay_says_why() {
    let mut pair = board(["D_P", "D_N", "C"]);
    for (pad, y) in pair.pads.iter_mut().zip([5.0, 5.0, 5.4, 5.4]) {
        pad.position.y = Point::from_mm(0.0, y).y;
        pad.size.height = mm(0.2);
    }
    // Something in the way of both on each layer.
    for layer in [Layer::TOP_COPPER, Layer::BOTTOM_COPPER] {
        pair.pads.push(Pad {
            position: Point::from_mm(10.0, 5.0),
            shape: PadShape::Rect,
            size: Size::new(mm(1.0), mm(9.9)),
            copper: Some(LayerSpan {
                from: layer,
                to: layer,
            }),
            ..Pad::default()
        });
    }
    let options = BoardOptions {
        pairs: Pairs::Coupled { gap: Some(mm(0.1)) },
        ..BoardOptions::default()
    };
    let routed = route_board(&mut pair, &options).unwrap();
    let problem = PairFailure::PairGapBelowClearance;
    let expected = [0, 1].map(|net| Skipped {
        net,
        reason: OpenReason::Pair { problem },
    });
    assert_eq!(routed.open, expected);
    let text = routed.open[0].reason.to_string();
    assert!(text.contains("smaller than the clearance"), "{text}");
}

/// AR-BRD-44
#[test]
fn a_reason_can_be_written_and_read() {
    let net = || "N".to_owned();
    let at = Point::from_mm(1.0, 2.0);
    let layer = Layer::TOP_COPPER;
    let reasons = [
        OpenReason::NoName,
        OpenReason::PadWithoutCopper { pad: 3, at },
        OpenReason::NoTrackLayer { pad: 3, at },
        OpenReason::TooManyPads,
        OpenReason::Sizes {
            problem: SizeProblem::Via {
                diameter: 1,
                drill: 2,
            },
        },
        OpenReason::PairsNotAsked,
        OpenReason::NoPairGap,
        OpenReason::PairGap {
            gap: 1,
            grid: 2,
            nearest: vec![3, 5],
        },
        OpenReason::PairPartlyRouted,
        OpenReason::OtherHalfMissing { net: net() },
        OpenReason::PairLengthRules,
        OpenReason::LengthRule {
            rule: "Bus".into(),
            problem: LengthRuleProblem::Net {
                net: net(),
                problem: PathProblem::HasCopper,
            },
        },
        OpenReason::Impedance {
            net: net(),
            problem: PathProblem::NoGroundPlane { layer },
        },
        OpenReason::MatchedNetOpen { net: net() },
        OpenReason::OtherHalfOpen { net: net() },
        OpenReason::NoPlaneVia,
        OpenReason::WouldCutPour { partly: true },
        OpenReason::PourTooSmall,
        OpenReason::Router(Unresolved {
            net: net(),
            reason: "no way".into(),
            failure: Failure::NoPath,
            blockers: Vec::new(),
            islands: vec![vec![0, 2], vec![1]],
        }),
        OpenReason::Pair {
            problem: PairFailure::PairGapOffGrid,
        },
        OpenReason::Length {
            problem: LengthFailure::TooLong,
        },
        OpenReason::TakenBack,
    ];
    let mut kinds = BTreeSet::new();
    let mut texts = BTreeSet::new();
    for reason in reasons {
        let json = serde_json::to_value(&reason).unwrap();
        kinds.insert(json["kind"].as_str().unwrap().to_owned());
        texts.insert(reason.to_string());
        assert_eq!(serde_json::from_value::<OpenReason>(json).unwrap(), reason);
    }
    assert_eq!((kinds.len(), texts.len()), (22, 22));
    assert!(kinds.contains("would_cut_pour"));
    assert_eq!(
        BlockReason::DrillSpacing.to_string(),
        "a hole would be too near another one"
    );
}
