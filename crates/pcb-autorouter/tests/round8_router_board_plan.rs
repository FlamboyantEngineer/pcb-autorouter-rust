//! Plans for odd and large boards (`specs/BOARD.md`).
#![cfg(feature = "board")]

use std::time::{Duration, Instant};

use ecad_model::Point;
use ecad_model::board::*;
use ecad_model::geometry::{Contour, Polygon, Shape, Size, Stroke, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::*;
use pcb_autorouter::{Error, LengthStatus, route};

fn blank(nets: &[&str], layers: u8) -> Board {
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

fn pad(net: usize, x: f64, y: f64) -> Pad {
    Pad {
        position: Point::from_mm(x, y),
        shape: PadShape::Rect,
        size: Size::new(mm(1.0), mm(0.6)),
        copper: Some(TOP),
        net: Some(net),
        ..Pad::default()
    }
}

fn drill(diameter: f64) -> Drill {
    Drill {
        diameter: mm(diameter),
        plated: true,
        ..Drill::default()
    }
}

fn hole_pad(net: usize, x: f64, y: f64) -> Pad {
    Pad {
        kind: PadKind::ThroughHole,
        size: Size::new(mm(1.0), mm(1.0)),
        copper: Some(LayerSpan::THROUGH),
        drill: Some(drill(0.5)),
        ..pad(net, x, y)
    }
}

fn track(net: usize, from: [f64; 2], to: [f64; 2]) -> Track {
    Track {
        layer: Layer::TOP_COPPER,
        width: mm(0.2),
        shape: Shape::Line {
            start: Point::from_mm(from[0], from[1]),
            end: Point::from_mm(to[0], to[1]),
        },
        net: Some(net),
        component: None,
        id: None,
    }
}

fn via(net: usize, x: f64, y: f64) -> Via {
    Via {
        position: Point::from_mm(x, y),
        diameter: mm(0.6),
        drill: mm(0.3),
        span: LayerSpan::THROUGH,
        net: Some(net),
        mask: [ViaMask::Covered; 2],
        layer_diameters: Vec::new(),
        protection: ViaProtection::default(),
        component: None,
        id: None,
    }
}

fn zone(net: Option<usize>, layer: Layer, min: [f64; 2], max: [f64; 2]) -> Zone {
    Zone {
        settings: None,
        layer,
        net,
        outline: Contour::rect(
            Point::from_mm(min[0], min[1]),
            Point::from_mm(max[0], max[1]),
        ),
        holes: Vec::new(),
        fill: Vec::new(),
        priority: 0,
        keepout: None,
        component: None,
        name: None,
        id: None,
    }
}

fn top_only() -> BoardOptions {
    BoardOptions {
        routing_layers: Some(vec![Layer::TOP_COPPER]),
        ..BoardOptions::default()
    }
}

fn job(plan: &Plan) -> Vec<&str> {
    let nets = plan.request.nets.iter();
    nets.map(|net| net.name.as_str()).collect()
}

fn filled(zone: &Zone, x: f64, y: f64) -> bool {
    use ecad_model::outline::point_in_polygon;
    let at = Point::from_mm(x, y);
    zone.fill.iter().any(|part| {
        let within = |contour: &Contour| point_in_polygon(at, &contour.flatten(100.0));
        within(&part.outline) && !part.holes.iter().any(within)
    })
}

fn big(layers: u8) -> Board {
    Board {
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(200.0, 200.0))],
        ..blank(&["GND", "S"], layers)
    }
}

fn many_vias(count: usize, columns: usize) -> impl Iterator<Item = Via> {
    (0..count).map(move |i| {
        let [column, row] = [i % columns, i / columns].map(|n| 2.0 + n as f64 * 1.8);
        via(1, column, row)
    })
}

/// A board with 8000 holes in a plane took 21 s per plan. Now it is far below a second, optimized.
#[test]
fn a_plane_with_thousands_of_holes_is_planned_quickly() {
    let mut board = big(4);
    board.vias = many_vias(8000, 90).collect();
    board.pads = vec![
        hole_pad(0, 190.0, 190.0),
        hole_pad(0, 190.0, 100.0),
        pad(0, 195.0, 50.0),
    ];
    let options = BoardOptions::default();
    let mut plane = zone(Some(0), Layer::Copper(1), [0.0, 0.0], [200.0, 200.0]);
    let ring = |at: &Via| Contour::circle(at.position, mm(0.5));
    // The same holes in a pour and in a fixed area, which becomes one ring.
    plane.fill = vec![Polygon {
        outline: Contour::rect(Point::from_mm(0.3, 0.3), Point::from_mm(199.7, 199.7)),
        holes: board.vias.iter().map(ring).collect(),
    }];
    board.zones.push(plane.clone());
    let start = Instant::now();
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(job(&plan), ["GND"]);
    assert_eq!(plan.request.nets[0].groups.len(), 2);
    assert!(
        plan.request.nets[0].groups[0]
            .iter()
            .any(|end| end.via_only)
    );
    let spent = start.elapsed();
    assert!(spent < Duration::from_secs(20), "{spent:?}");

    plane.outline = plane.fill[0].outline.clone();
    plane.fill[0].holes.truncate(1500);
    plane.holes = plane.fill[0].holes.clone();
    board.vias.truncate(1500);
    board.zones = vec![plane];
    let plan = Plan::new(&board, &options).unwrap();
    let mut obstacles = plan.request.obstacles.iter();
    let area = obstacles.find(|item| item.item_id.as_deref() == Some("zone:0"));
    assert!(area.unwrap().polygon.len() > 1500 * 8);
}

/// AR-BRD-8: 900 pads beside a plane where no via fits took 356 s.
#[test]
fn the_search_for_places_of_vias_ends() {
    let mut board = big(4);
    for i in 0..900_u32 {
        let (x, y) = (f64::from(i % 30) * 3.0, f64::from(i / 30) * 3.0);
        board.pads.push(pad(0, 3.0 + x, 100.0 + y));
    }
    board.vias = many_vias(1600, 80).collect();
    board.zones = vec![zone(Some(0), Layer::Copper(1), [0.0, 0.0], [200.0, 200.0])];
    let options = BoardOptions::default();
    fill_pours(&mut board, &options).unwrap();
    let taps = |board: &Board| {
        let plan = Plan::new(board, &options).unwrap();
        let ends = plan.request.nets[0].groups.iter().flatten();
        ends.filter(|end| end.via_only).count()
    };
    assert_eq!(taps(&board), 256);
    board.zones.push(Zone {
        keepout: Some(KeepOut {
            vias: true,
            ..KeepOut::NONE
        }),
        ..zone(None, Layer::KeepOut, [0.0, 0.0], [200.0, 200.0])
    });
    let start = Instant::now();
    assert_eq!(taps(&board), 0);
    let spent = start.elapsed();
    assert!(spent < Duration::from_secs(60), "{spent:?}");
}

/// AR-CHK-7, AR-BRD-19
#[test]
fn a_connection_that_cannot_be_made_is_open() {
    let options = BoardOptions {
        connection: Some([0, 1]),
        ..BoardOptions::default()
    };
    let mut paste = blank(&["A"], 2);
    paste.pads = vec![
        pad(0, 2.0, 5.0),
        Pad {
            copper: None,
            ..pad(0, 18.0, 5.0)
        },
    ];
    let mut shared = blank(&["A", "A"], 2);
    shared.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    for (mut board, reason) in [(paste, "no copper"), (shared, "no name")] {
        let plan = Plan::new(&board, &options).unwrap();
        assert!(
            plan.skipped[0].reason.to_string().contains(reason),
            "{:?}",
            plan.skipped
        );
        let routed = route_board(&mut board, &options).unwrap();
        assert_eq!(routed.open, plan.skipped);
    }
}

/// AR-CHK-7
#[test]
fn nets_that_share_a_name_are_open() {
    let mut board = blank(&["A", "A", ""], 2);
    board.pads = vec![
        pad(0, 2.0, 5.0),
        pad(0, 18.0, 5.0),
        pad(2, 2.0, 2.0),
        pad(2, 18.0, 2.0),
    ];
    let options = BoardOptions::default();
    let skipped = Plan::new(&board, &options).unwrap().skipped;
    assert_eq!(skipped.len(), 2);
    assert_eq!(route_board(&mut board, &options).unwrap().open, skipped);
}

/// AR-BRD-32
#[test]
fn a_pad_without_a_shape_leaves_its_net_open() {
    let mut board = blank(&["A"], 1);
    let nothing = Pad {
        size: Size::new(0, 0),
        ..pad(0, 18.0, 5.0)
    };
    board.pads = vec![pad(0, 2.0, 5.0), nothing];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert_eq!((plan.request.nets.len(), plan.skipped.len()), (0, 1));

    let mut board = blank(&["A", "B"], 1);
    let turned = Pad {
        rotation: f64::NAN,
        ..pad(1, 10.0, 5.0)
    };
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0), turned];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    let blocked = plan.request.obstacles.iter().any(|item| item.net == "B");
    assert!(blocked, "the pad is in the way");
}

/// AR-BRD-7
#[test]
fn a_hole_in_a_stronger_pour_does_not_reach_the_plane() {
    // The priority of each, and the holes that the ground still has to join.
    for (plane, area, joined) in [(0, 1, false), (0, 0, false), (1, 0, true)] {
        let mut board = blank(&["GND", "+3V3"], 4);
        board.pads = vec![hole_pad(0, 3.0, 5.0), hole_pad(0, 12.0, 5.0)];
        board.zones = vec![
            Zone {
                priority: plane,
                ..zone(Some(0), Layer::Copper(1), [0.0, 0.0], [20.0, 10.0])
            },
            Zone {
                priority: area,
                ..zone(Some(1), Layer::Copper(1), [8.0, 1.0], [16.0, 9.0])
            },
        ];
        let options = BoardOptions::default();
        let plan = Plan::new(&board, &options).unwrap();
        assert_eq!(job(&plan).is_empty(), joined, "{plane} {area}");
        if plane != area {
            fill_pours(&mut board, &options).unwrap();
            let plan = Plan::new(&board, &options).unwrap();
            assert_eq!(job(&plan).is_empty(), joined, "{plane} {area}, filled");
        }
    }
}

/// AR-BRD-33
#[test]
fn a_net_in_one_piece_gets_a_via_to_its_plane() {
    let mut board = blank(&["GND"], 4);
    board.pads = vec![pad(0, 3.0, 5.0), pad(0, 6.0, 5.0)];
    board.tracks = vec![track(0, [3.0, 5.0], [6.0, 5.0])];
    board.zones = vec![zone(Some(0), Layer::Copper(1), [0.0, 0.0], [20.0, 10.0])];
    let options = BoardOptions::default();
    assert_eq!(job(&Plan::new(&board, &options).unwrap()), ["GND"]);
    let mut full = board.clone();
    fill_pours(&mut full, &options).unwrap();
    assert_eq!(job(&Plan::new(&full, &options).unwrap()), ["GND"]);
    let routed = route_board(&mut full, &options).unwrap();
    assert_eq!((full.vias.len(), routed.open.len()), (1, 0));
    assert_eq!(job(&Plan::new(&full, &options).unwrap()), [""; 0]);

    let mut wide = options;
    wide.rules.via_diameter = mm(12.0);
    let plan = Plan::new(&board, &wide).unwrap();
    assert_eq!(job(&plan), [""; 0]);
    assert!(
        plan.skipped[0].reason.to_string().contains("via"),
        "{:?}",
        plan.skipped
    );
    let routed = route_board(&mut board, &wide).unwrap();
    assert_eq!(routed.open, plan.skipped);
}

/// AR-BRD-30
#[test]
fn the_direction_of_a_hole_does_not_count() {
    let square = |low: f64, high: f64, turned: bool| {
        let mut points = [[low, low], [high, low], [high, high], [low, high]]
            .map(|[x, y]| Point::from_mm(x + 5.0, y));
        if turned {
            points.reverse();
        }
        Contour::from_points(&points)
    };
    for (kind, turned) in (0..3).flat_map(|kind| [(kind, false), (kind, true)]) {
        let shape = Polygon {
            outline: square(1.0, 9.0, false),
            holes: vec![square(3.0, 7.0, turned)],
        };
        let mut board = blank(&["GND", "X"], 2);
        board.pads = vec![pad(0, 10.0, 5.0)];
        board.zones = vec![zone(Some(0), Layer::TOP_COPPER, [0.0, 0.0], [20.0, 10.0])];
        let ring = Zone {
            outline: shape.outline.clone(),
            holes: shape.holes.clone(),
            ..zone(Some(1), Layer::TOP_COPPER, [0.0, 0.0], [1.0, 1.0])
        };
        match kind {
            0 => board.zones.push(Zone {
                net: None,
                keepout: Some(KeepOut {
                    pours: true,
                    ..KeepOut::NONE
                }),
                ..ring
            }),
            1 => board.zones.push(Zone {
                fill: vec![shape],
                ..ring
            }),
            _ => board.graphics.push(graphic(Shape::Polygon(shape))),
        }
        let mut options = BoardOptions::default();
        options.pours.keep_islands = true;
        fill_pours(&mut board, &options).unwrap();
        assert!(filled(&board.zones[0], 8.8, 5.0), "{kind} {turned}");
        assert!(!filled(&board.zones[0], 7.0, 5.0), "{kind} {turned}");
    }
}

fn graphic(shape: Shape) -> Graphic {
    Graphic {
        layer: Layer::TOP_COPPER,
        shape,
        stroke: Stroke::default(),
        filled: true,
        clear: false,
        net: None,
        component: None,
        keepout: None,
        id: None,
    }
}

fn two() -> Board {
    let mut board = blank(&["A", "B"], 2);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    board
}

/// A is routed on a board like this.
fn assert_routed(board: &Board, options: &BoardOptions, what: &str) {
    let plan = Plan::new(board, options).unwrap();
    assert_eq!(job(&plan), ["A"], "{what}: {:?}", plan.skipped);
    let reply = route(&plan.request).unwrap_or_else(|error| panic!("{what}: {error}"));
    assert_eq!(reply.unresolved, [], "{what}");
}

/// AR-BRD-31
#[test]
fn one_odd_item_does_not_stop_the_rest() {
    let options = BoardOptions::default();
    let mut board = two();
    board.vias.push(Via {
        drill: 0,
        ..via(1, 5.0, 8.0)
    });
    assert_routed(&board, &options, "a via without a hole");
    board.pads.push(Pad {
        drill: Some(drill(0.0)),
        ..pad(1, 8.0, 8.0)
    });
    assert_routed(&board, &options, "a pad with a hole of size 0");
    let far = |from: Point, to: Point| {
        graphic(Shape::Line {
            start: from,
            end: to,
        })
    };
    board.graphics = vec![
        far(Point::from_mm(2500.0, 0.0), Point::from_mm(2501.0, 0.0)),
        far(Point::from_mm(10.0, 9.0), Point::from_mm(9000.0, 9.0)),
        far(Point::new(i64::MIN, 0), Point::new(i64::MAX, i64::MAX)),
    ];
    board.graphics[2].layer = Layer::BOTTOM_COPPER;
    let mut wide = track(1, [2100.0, 0.0], [9000.0, 0.0]);
    wide.width = i64::MAX;
    wide.layer = Layer::BOTTOM_COPPER;
    board.tracks = vec![Track {
        width: mm(25.0),
        ..track(1, [100.0, 0.0], [110.0, 0.0])
    }];
    board.vias.push(via(1, 3000.0, 3000.0));
    board.pads.push(pad(1, 3000.0, 3000.0));
    assert_routed(&board, &options, "copper far away");
    let plan = Plan::new(&board, &options).unwrap();
    let across = plan.request.obstacles.iter();
    let across = across.filter(|item| item.item_id.as_deref() == Some("graphic:1"));
    let reach = across.flat_map(|item| &item.polygon).map(|at| at[0]).max();
    assert_eq!(reach, Some(2_000_000_000), "cut off, but still there");
    board.tracks.push(wide);
    Plan::new(&board, &options).unwrap();

    let mut board = two();
    board.nets[0].name = "+3V3".to_owned();
    let twice = BoardOptions {
        capacitors: vec![[0, 1], [0, 1]],
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &twice).unwrap();
    assert_eq!(plan.request.nets[0].decoupling.len(), 1);
    route(&plan.request).unwrap();
    let mut board = two();
    board.pads.push(Pad {
        copper: None,
        ..pad(1, 10.0, 8.0)
    });
    let approved = BoardOptions {
        vias_in_pads: vec![1, 2, 7],
        ..BoardOptions::default()
    };
    assert_routed(&board, &approved, "a via in a pad without copper");
}

/// AR-BRD-31
#[test]
fn a_net_that_the_board_does_not_have_is_no_net() {
    let mut board = two();
    board.pads.push(pad(9, 5.0, 8.0));
    board.tracks.push(track(9, [5.0, 8.0], [7.0, 8.0]));
    board.vias.push(via(9, 9.0, 8.0));
    board.zones = vec![
        zone(Some(9), Layer::BOTTOM_COPPER, [1.0, 1.0], [5.0, 5.0]),
        zone(Some(9), Layer::TOP_COPPER, [12.0, 7.0], [14.0, 9.0]),
    ];
    let length = LengthRule {
        kind: LengthRuleKind::Matched,
        nets: vec![9],
        tolerance: Some(1),
        enabled: true,
        ..LengthRule::default()
    };
    board.length_rules = vec![length];
    let pairs = BoardOptions {
        pairs: Pairs::Coupled { gap: Some(mm(0.2)) },
        ..BoardOptions::default()
    };
    assert_routed(&board, &pairs, "net 9 of 2");
    let routed = route_board(&mut board, &pairs).unwrap();
    assert_eq!(routed.open, []);
}

/// AR-BRD-31
#[test]
fn numbers_that_no_board_has_are_an_error() {
    let invalid = |board: &Board, options: &BoardOptions| {
        let plan = Plan::new(board, options);
        assert!(
            matches!(plan, Err(Error::Invalid(_) | Error::Board(_))),
            "{plan:?}"
        );
        let mut board = board.clone();
        assert!(route_board(&mut board, options).is_err());
    };
    let mut board = two();
    board.tracks.push(track(0, [2.0, 5.0], [4.0, 5.0]));
    for grid in [0, -5, i64::MAX] {
        let options = BoardOptions {
            grid,
            ..BoardOptions::default()
        };
        invalid(&board, &options);
    }
    invalid(
        &board,
        &BoardOptions {
            edge_clearance: i64::MAX,
            ..BoardOptions::default()
        },
    );
    for size in [3_000_000_000, 1_000_000_000_000_000_000, i64::MAX] {
        let mut board = board.clone();
        board.outlines = vec![Contour::rect(Point::ZERO, Point::new(size, size))];
        invalid(&board, &BoardOptions::default());
        assert!(fill_pours(&mut board, &BoardOptions::default()).is_ok());
        board.zones = vec![zone(Some(0), Layer::TOP_COPPER, [0.0, 0.0], [9.0, 9.0])];
        assert!(fill_pours(&mut board, &BoardOptions::default()).is_err());
    }
}

fn length(nets: &[usize]) -> LengthRule {
    LengthRule {
        name: "Lengths".to_owned(),
        nets: nets.to_vec(),
        enabled: true,
        ..LengthRule::default()
    }
}

/// AR-BRD-12
#[test]
fn a_rule_that_nothing_can_meet_leaves_its_nets_open() {
    let limit = |min: Option<f64>, target: Option<f64>, max: Option<f64>| LengthRule {
        min: min.map(mm),
        target: target.map(mm),
        max: max.map(mm),
        ..length(&[0, 1])
    };
    let skew = LengthRule {
        kind: LengthRuleKind::Skew,
        tolerance: Some(-1),
        ..length(&[0, 1])
    };
    let bad = [
        limit(Some(40.0), None, Some(20.0)),
        limit(None, Some(40.0), Some(20.0)),
        limit(Some(-1.0), None, None),
        limit(None, Some(-1.0), None),
        limit(None, None, Some(-1.0)),
        limit(Some(5000.0), None, None),
        skew,
    ];
    for rule in bad {
        let mut board = two();
        board.nets.push(Net::new("C"));
        board.pads.extend([pad(2, 2.0, 8.0), pad(2, 18.0, 8.0)]);
        board.length_rules = vec![rule];
        let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
        assert_eq!(job(&plan), ["C"]);
        assert_eq!(plan.skipped.len(), 1);
        assert!(
            plan.skipped[0].reason.to_string().contains("rule Lengths"),
            "{:?}",
            plan.skipped
        );
        assert_eq!(route(&plan.request).unwrap().unresolved, []);
    }
    let mut board = two();
    board.length_rules = vec![limit(None, None, Some(5000.0))];
    assert_routed(&board, &BoardOptions::default(), "a limit of 5 m");
    // The extra margin for measuring a track cannot take its lower bound beyond the request limit.
    board.length_rules = vec![limit(Some(4000.0), None, None)];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert_eq!(
        plan.request.length_matches[0].min_length_nm,
        Some(mm(4000.0))
    );
}

/// AR-BRD-12
#[test]
fn one_length_rule_of_a_kind_applies_to_a_net() {
    let rule = |priority, max: f64| LengthRule {
        max: Some(mm(max)),
        priority,
        ..length(&[0, 1])
    };
    for (rules, expected) in [
        ([rule(Some(1), 40.0), rule(Some(2), 10.0)], 40.0),
        ([rule(Some(2), 40.0), rule(Some(1), 10.0)], 10.0),
        ([rule(None, 40.0), rule(None, 10.0)], 10.0),
        ([rule(None, 10.0), rule(None, 40.0)], 40.0),
        ([rule(Some(3), 10.0), rule(None, 40.0)], 10.0),
    ] {
        let mut board = two();
        board.length_rules = rules.to_vec();
        let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
        let limits: Vec<_> = plan
            .request
            .length_matches
            .iter()
            .map(|group| group.max_length_nm)
            .collect();
        assert_eq!(limits, [Some(mm(expected - 0.1))]);
    }
    // Each kind has its own, and so does each net.
    let mut board = two();
    board.pads.extend([pad(1, 2.0, 8.0), pad(1, 18.0, 8.0)]);
    let matched = LengthRule {
        kind: LengthRuleKind::Matched,
        tolerance: Some(mm(1.0)),
        ..length(&[0, 1])
    };
    let special = LengthRule {
        max: Some(mm(30.0)),
        ..length(&[1])
    };
    board.length_rules = vec![rule(None, 40.0), matched, special];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    let mut groups: Vec<_> = plan
        .request
        .length_matches
        .iter()
        .map(|group| (group.nets.join(" "), group.max_length_nm))
        .collect();
    groups.sort();
    assert_eq!(
        groups,
        [
            ("A".to_owned(), Some(mm(39.9))),
            ("A B".to_owned(), None),
            ("B".to_owned(), Some(mm(29.9))),
        ]
    );
}

fn pair_board() -> Board {
    let mut board = blank(&["D_P", "D_N"], 2);
    board.pads = vec![
        pad(0, 2.0, 5.3),
        pad(0, 18.0, 5.3),
        pad(1, 2.0, 4.7),
        pad(1, 18.0, 4.7),
    ];
    for pad in &mut board.pads {
        pad.size = Size::new(mm(1.0), mm(0.3));
    }
    board
}

/// AR-BRD-12
#[test]
fn a_pair_has_the_length_inside_its_parts_and_rules_that_can_be_met() {
    let options = BoardOptions {
        pairs: Pairs::Coupled { gap: Some(mm(0.2)) },
        ..BoardOptions::default()
    };
    let mut board = pair_board();
    let die = |length| {
        Some(PinLength {
            length: mm(length),
            ..PinLength::default()
        })
    };
    board.pads[0].die = die(3.0);
    board.pads[1].die = die(1.0);
    let plan = Plan::new(&board, &options).unwrap();
    let nets = plan.request.nets.iter();
    let offsets: Vec<_> = nets.map(|net| net.length_offset_nm).collect();
    assert_eq!(offsets, [mm(4.0), 0]);

    let mut board = pair_board();
    board.length_rules = vec![LengthRule {
        min: Some(mm(30.0)),
        max: Some(mm(20.0)),
        ..length(&[0, 1])
    }];
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!((plan.request.nets.len(), plan.skipped.len()), (0, 2));
    assert!(
        plan.skipped[0].reason.to_string().contains("rule Lengths"),
        "{:?}",
        plan.skipped
    );
}

/// AR-BRD-12
#[test]
fn a_matched_group_can_have_half_of_a_pair() {
    let options = BoardOptions {
        pairs: Pairs::Coupled { gap: Some(mm(0.2)) },
        ..BoardOptions::default()
    };
    let mut board = pair_board();
    let single = board.nets.len();
    board.nets.push(Net::new("DQ"));
    board.pads.extend([pad(2, 3.0, 8.0), pad(2, 17.0, 8.0)]);
    board.length_rules = vec![LengthRule {
        kind: LengthRuleKind::Matched,
        tolerance: Some(mm(0.5)),
        ..length(&[0, 1, single])
    }];
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(plan.skipped, []);
    assert_eq!(plan.request.length_matches[0].nets, ["DQ", "D_N", "D_P"]);
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.length_matches[0].status, LengthStatus::Matched);
    assert_eq!(reply.length_tuning[0].net, "DQ");

    // The single net joins three pads, so it has no length, and the pair waits for it.
    board.pads.push(pad(2, 10.0, 8.0));
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(plan.request.differential_pairs, []);
    let open: Vec<_> = plan.skipped.iter().map(|skipped| skipped.net).collect();
    assert_eq!(open, [0, 1, single]);
}

/// AR-BRD-4
#[test]
fn a_fill_with_holes_of_its_own_is_a_pour() {
    let hole = Contour::rect(Point::from_mm(9.0, 1.0), Point::from_mm(9.5, 1.5));
    let area = zone(Some(1), Layer::TOP_COPPER, [8.0, 0.0], [12.0, 10.0]);
    let fill = Polygon {
        outline: area.outline.clone(),
        holes: vec![hole.clone()],
    };
    let mut board = two();
    board.zones = vec![Zone {
        fill: vec![fill.clone()],
        ..area.clone()
    }];
    assert_routed(&board, &top_only(), "a pour");
    board.zones = vec![Zone {
        fill: vec![fill],
        holes: vec![hole],
        ..area
    }];
    let plan = Plan::new(&board, &top_only()).unwrap();
    assert_eq!(route(&plan.request).unwrap().unresolved.len(), 1);
}

/// AR-BRD-48
#[test]
fn a_board_with_rounded_corners_has_one_obstacle_for_each() {
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(200.0, 200.0))],
        ..Board::default()
    };
    board.tracks.extend((0..5_000).map(|index| {
        let [x, y] = [index % 80, index / 80].map(|n| 2.0 + f64::from(n) * 2.4);
        let shape = Shape::Arc {
            center: Point::from_mm(x, y),
            radius: mm(1.0),
            start_angle: 0.0,
            sweep: 90.0,
        };
        Track::new(Layer::TOP_COPPER, mm(0.2), shape)
    }));
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert_eq!(plan.request.obstacles.len(), 5_000);
}
