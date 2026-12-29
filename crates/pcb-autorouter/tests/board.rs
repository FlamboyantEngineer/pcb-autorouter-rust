//! Boards of `ecad-model` in, tracks and vias out (`specs/BOARD.md`).
#![cfg(feature = "board")]

mod demo;

use ecad_model::Point;
use ecad_model::board::{
    Board, Drill, Graphic, KeepOut, LengthRule, LengthRuleKind, Net, Pad, PadShape, Track, Via,
    Zone,
};
use ecad_model::geometry::{Contour, Shape, Size, Stroke, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{BoardError, BoardOptions, Movable, NetRule, Pairs, Plan};
use pcb_autorouter::{Error, Fanout, LengthStatus, PairStatus, Pass, route};

/// A 20 by 10 mm board with two layers and nets by these names.
fn blank(nets: &[&str]) -> Board {
    Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0))],
        nets: nets.iter().map(|name| Net::new(*name)).collect(),
        ..Board::default()
    }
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

/// Routes the board and returns the names of the nets that are still open.
fn finish(board: &mut Board, options: &BoardOptions) -> Vec<String> {
    let plan = Plan::new(board, options).unwrap();
    let reply = route(&plan.request).unwrap();
    plan.apply(board, &reply);
    let after = Plan::new(board, options).unwrap();
    let open: Vec<String> = after.request.nets.into_iter().map(|net| net.name).collect();
    assert_eq!(open.len(), reply.unresolved.len(), "AR-BRD-13");
    open
}

/// The least distance between the copper of two nets, measured on points along the new tracks.
fn check_clearance(board: &Board, clearance: f64) {
    let line = |track: &Track| match track.shape {
        Shape::Line { start, end } => (start, end),
        _ => panic!("the router lays straight tracks"),
    };
    let to_line = |p: Point, (a, b): (Point, Point)| {
        let (dx, dy) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
        let (px, py) = ((p.x - a.x) as f64, (p.y - a.y) as f64);
        let t = ((px * dx + py * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
        (px - t * dx).hypot(py - t * dy)
    };
    for track in &board.tracks {
        let (start, end) = line(track);
        let steps = (start.distance(end) / 20_000.0).ceil().max(1.0) as i64;
        for step in 0..=steps {
            let at = Point::new(
                start.x + (end.x - start.x) * step / steps,
                start.y + (end.y - start.y) * step / steps,
            );
            let edge = track.width as f64 / 2.0 + clearance - 1.0;
            for other in &board.tracks {
                if other.net != track.net && other.layer == track.layer {
                    let distance = to_line(at, line(other)) - other.width as f64 / 2.0;
                    assert!(distance >= edge, "{track:?} and {other:?}");
                }
            }
            for via in board.vias.iter().filter(|via| via.net != track.net) {
                let distance = at.distance(via.position) - via.diameter as f64 / 2.0;
                assert!(distance >= edge, "{track:?} and {via:?}");
            }
            for pad in board.pads.iter().filter(|pad| pad.net != track.net) {
                let Some(copper) = pad.copper_on(track.layer) else {
                    continue;
                };
                for polygon in pad.placed_polygons(&copper, 0) {
                    let ring = polygon.outline.flatten(100.0);
                    assert!(!ecad_model::outline::point_in_polygon(at, &ring));
                    for index in 0..ring.len() {
                        let side = (ring[index], ring[(index + 1) % ring.len()]);
                        if side.0 != side.1 {
                            // Arcs of the pad are flattened inward by 0.1 µm here.
                            assert!(to_line(at, side) >= edge - 100.0, "{track:?} and {pad:?}");
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn the_demo_board_is_routed_completely() {
    let mut board = demo::board();
    let options = demo::options();
    let plan = Plan::new(&board, &options).unwrap();
    // Planes on the inner layers leave the outer ones for tracks.
    assert_eq!(
        plan.request.routing_layers,
        ["top_copper", "bottom_copper"],
        "AR-BRD-3"
    );
    let supply = plan.request.nets.iter().find(|net| net.name == "+3V3");
    assert_eq!(supply.unwrap().decoupling.len(), 3, "AR-BRD-10");

    let reply = route(&plan.request).unwrap();
    assert_eq!(
        reply.differential_pairs[0].status,
        PairStatus::Routed,
        "AR-BRD-11"
    );
    assert!(
        reply
            .decoupling
            .iter()
            .all(|pair| pair.rail_vias.len() == 1),
        "AR-RT-11"
    );
    assert_eq!(finish(&mut board, &options), [""; 0]);
    check_clearance(&board, mm(0.12) as f64);
}

#[test]
fn joined_pads_need_no_job() {
    let mut board = blank(&["A"]);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    assert_eq!(
        finish(&mut board.clone(), &BoardOptions::default()),
        [""; 0]
    );
    board.tracks = vec![track(0, [2.0, 5.0], [18.0, 5.0])];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert_eq!(plan.request.nets, []);
    assert_eq!(plan.skipped, []);
}

#[test]
fn a_track_can_go_on_from_the_end_of_another() {
    let mut board = blank(&["A"]);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    board.tracks = vec![track(0, [2.0, 5.0], [17.0, 5.0])];
    assert_eq!(finish(&mut board, &BoardOptions::default()), [""; 0]);
    let Shape::Line { start, end } = board.tracks[1].shape else {
        panic!("a straight track");
    };
    assert!(start.distance(end) <= mm(1.0) as f64);
}

#[test]
fn a_keep_out_and_a_fixed_area_are_in_the_way_and_a_pour_is_not() {
    let mut board = blank(&["A", "B"]);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    let vias = |zone: Zone| {
        let mut board = board.clone();
        board.zones = vec![zone];
        assert_eq!(finish(&mut board, &BoardOptions::default()), [""; 0]);
        board.vias.len()
    };
    let wall = |net| zone(net, Layer::TOP_COPPER, [9.0, 0.0], [11.0, 10.0]);
    assert_eq!(vias(wall(Some(1))), 0);

    let mut fixed = wall(Some(1));
    fixed.fill = vec![ecad_model::geometry::Polygon::simple(fixed.outline.clone())];
    assert_eq!(vias(fixed), 2);

    let mut keepout = wall(None);
    keepout.keepout = Some(KeepOut {
        vias: false,
        ..KeepOut::ALL
    });
    assert_eq!(vias(keepout.clone()), 2);
    keepout.keepout = Some(KeepOut {
        pours: true,
        ..KeepOut::NONE
    });
    assert_eq!(vias(keepout), 0);
}

#[test]
fn a_hole_in_a_keep_out_stays_open() {
    let mut board = blank(&["A"]);
    board.pads = vec![pad(0, 8.0, 5.0), pad(0, 12.0, 5.0)];
    let mut around = zone(None, Layer::KeepOut, [1.0, 1.0], [19.0, 9.0]);
    around.keepout = Some(KeepOut::ALL);
    around.holes = vec![Contour::rect(
        Point::from_mm(6.0, 3.0),
        Point::from_mm(14.0, 7.0),
    )];
    board.zones = vec![around];
    assert_eq!(finish(&mut board, &BoardOptions::default()), [""; 0]);
}

#[test]
fn drawings_in_copper_and_cut_outs_are_in_the_way() {
    let mut board = blank(&["A"]);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    board.cutouts = vec![Contour::circle(Point::from_mm(6.0, 5.0), mm(2.0))];
    board.graphics = vec![Graphic {
        layer: Layer::TOP_COPPER,
        shape: Shape::Circle {
            center: Point::from_mm(13.0, 5.0),
            radius: mm(2.0),
        },
        stroke: Stroke {
            width: mm(0.2),
            ..Stroke::default()
        },
        filled: true,
        component: None,
        net: None,
        clear: false,
        keepout: None,
        id: None,
    }];
    assert_eq!(finish(&mut board, &BoardOptions::default()), [""; 0]);
    for track in &board.tracks {
        let Shape::Line { start, end } = track.shape else {
            panic!("a straight track");
        };
        for step in 0..=100 {
            let at = Point::new(
                start.x + (end.x - start.x) * step / 100,
                start.y + (end.y - start.y) * step / 100,
            );
            assert!(at.distance(Point::from_mm(6.0, 5.0)) >= mm(2.0 + 0.3 + 0.1) as f64 - 1.0);
            if track.layer == Layer::TOP_COPPER {
                let distance = at.distance(Point::from_mm(13.0, 5.0));
                assert!(distance >= mm(2.0 + 0.1 + 0.2 + 0.1) as f64 - 1.0);
            }
        }
    }
}

#[test]
fn sizes_come_from_the_net_then_its_class_then_the_board() {
    let mut board = blank(&["A", "B", "C"]);
    board.nets[0].class = Some("Wide".to_owned());
    board.nets[1].class = Some("Wide".to_owned());
    for net in 0..3 {
        let y = 2.0 + net as f64 * 3.0;
        board.pads.extend([pad(net, 2.0, y), pad(net, 18.0, y)]);
    }
    let wide = |width| NetRule {
        track_width: mm(width),
        ..NetRule::default()
    };
    let options = BoardOptions {
        class_rules: [("Wide".to_owned(), wide(0.4))].into(),
        net_rules: [("B".to_owned(), wide(0.5))].into(),
        class_order: vec!["Wide".to_owned()],
        passes: [(2, Pass::Fast)].into(),
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &options).unwrap();
    let widths: Vec<i64> = plan.request.nets.iter().map(|net| net.width_nm).collect();
    assert_eq!(widths, [mm(0.4), mm(0.5), mm(0.2)]);
    assert_eq!(plan.request.nets[2].pass, Pass::Fast);
    assert_eq!(plan.request.netclass_order["A"], 0);
    assert_eq!(plan.request.netclass_order["C"], 1);
}

#[test]
fn pairs_are_left_alone_unless_asked_and_length_rules_count() {
    let mut board = blank(&["D+", "D-", "L"]);
    for net in 0..3 {
        let y = 3.0 + net as f64;
        board.pads.extend([pad(net, 2.0, y), pad(net, 18.0, y)]);
    }
    board.length_rules = vec![LengthRule {
        name: "short".to_owned(),
        kind: LengthRuleKind::Length,
        scope: String::new(),
        nets: vec![0, 1, 2],
        xsignals: Vec::new(),
        min: None,
        target: None,
        max: Some(mm(50.0)),
        tolerance: None,
        within_pairs: false,
        min_delay_ps: None,
        max_delay_ps: None,
        enabled: true,
        priority: None,
    }];
    let plan = |options: BoardOptions| Plan::new(&board, &options).unwrap();
    let Plan {
        request, skipped, ..
    } = plan(BoardOptions::default());
    let limits = &request.length_matches;
    assert_eq!(limits.len(), 1);
    assert_eq!(
        (&*limits[0].nets[0], limits[0].max_length_nm),
        ("L", Some(mm(49.9)))
    );
    let ids: Vec<usize> = skipped.iter().map(|skipped| skipped.net).collect();
    assert_eq!(ids, [0, 1]);
    assert!(skipped[0].reason.to_string().contains("differential pair"));

    let coupled = plan(BoardOptions {
        pairs: Pairs::Coupled { gap: Some(mm(0.2)) },
        ..BoardOptions::default()
    });
    let pair = &coupled.request.differential_pairs[0];
    assert_eq!((&*pair.positive_net, &*pair.negative_net), ("D+", "D-"));
    assert_eq!(pair.max_length_nm, Some(mm(49.9)));
    assert_eq!(coupled.skipped, []);

    let single = plan(BoardOptions {
        pairs: Pairs::Single,
        ignore_length_rules: true,
        ..BoardOptions::default()
    });
    assert_eq!(single.skipped, []);
    assert_eq!(single.request.nets.len(), 3);
    assert_eq!(single.request.length_matches, []);
}

#[test]
fn a_net_without_a_name_of_its_own_blocks_and_is_not_routed() {
    let mut board = blank(&["A", "A", "B"]);
    board.pads = vec![pad(0, 2.0, 2.0), pad(0, 5.0, 2.0), pad(1, 2.0, 8.0)];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert_eq!(plan.request.nets, []);
    assert_eq!(plan.skipped[0].net, 0);
    assert_eq!(plan.skipped.len(), 1);
    assert!(
        plan.request
            .obstacles
            .iter()
            .all(|item| item.net.is_empty())
    );
}

#[test]
fn only_the_chosen_nets_are_routed() {
    let mut board = blank(&["A", "B"]);
    for net in 0..2 {
        let y = 3.0 + net as f64 * 3.0;
        board.pads.extend([pad(net, 2.0, y), pad(net, 18.0, y)]);
    }
    let options = BoardOptions {
        nets: vec![1].into(),
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(plan.request.nets.len(), 1);
    assert_eq!(plan.request.nets[0].name, "B");
}

#[test]
fn packages_say_how_to_leave_them() {
    let plan = Plan::new(&demo::board(), &demo::options()).unwrap();
    let fanout = |pad: &str| {
        let terminals = plan
            .request
            .nets
            .iter()
            .flat_map(|net| net.groups.iter().flatten());
        terminals
            .filter(|terminal| terminal.pad_id.as_deref() == Some(pad))
            .find_map(|terminal| terminal.fanout)
    };
    assert_eq!(
        fanout("pad:0"),
        Some(Fanout::Peripheral {
            direction: [-1000, 0]
        })
    );
    assert_eq!(fanout("pad:32"), None);
    // The first ball is at the edge, the one in the second row and column is not.
    assert!(matches!(fanout("pad:33"), Some(Fanout::Peripheral { .. })));
    let half = mm(0.4);
    assert_eq!(
        fanout("pad:40"),
        Some(Fanout::BgaInterior {
            offsets: [[-half, -half], [-half, half], [half, -half], [half, half]]
        })
    );
}

#[test]
fn a_board_without_one_edge_is_an_error() {
    let mut board = blank(&["A"]);
    let options = BoardOptions::default();
    board.outlines.push(Contour::rect(
        Point::from_mm(30.0, 0.0),
        Point::from_mm(40.0, 10.0),
    ));
    assert!(matches!(
        Plan::new(&board, &options),
        Err(Error::Board(BoardError::Outlines { count: 2 }))
    ));
    board.outlines.clear();
    assert!(matches!(
        Plan::new(&board, &options),
        Err(Error::Board(BoardError::Outlines { count: 0 }))
    ));
}

/// Three nets from left to right. The second is 3 mm shorter.
fn bus() -> Board {
    let mut board = blank(&["D0", "D1", "D2"]);
    for (net, end) in [18.0, 15.0, 18.0].into_iter().enumerate() {
        let y = 1.5 + net as f64 * 3.5;
        board.pads.extend([pad(net, 2.0, y), pad(net, end, y)]);
    }
    board
}

fn matched(nets: Vec<usize>) -> LengthRule {
    LengthRule {
        name: "bus".to_owned(),
        kind: LengthRuleKind::Matched,
        nets,
        tolerance: Some(mm(0.2)),
        enabled: true,
        ..LengthRule::default()
    }
}

#[test]
fn a_bus_gets_equal_lengths() {
    let mut board = bus();
    board.length_rules = vec![matched(vec![0, 1, 2])];
    let options = BoardOptions::default();
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(plan.skipped, []);
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    plan.apply(&mut board, &reply);
    let lengths: Vec<i64> = ecad_model::length::compute(&board)
        .nets
        .iter()
        .map(|net| net.pairs[0].length)
        .collect();
    assert_eq!(lengths.len(), 3);
    let spread = lengths.iter().max().unwrap() - lengths.iter().min().unwrap();
    assert!(spread <= mm(0.2), "{lengths:?}");
}

/// AR-LEN-2: the top is closed between the pads, but they are plated through.
#[test]
fn a_bus_with_a_wall_on_the_top_is_laid_on_the_bottom() {
    let mut board = bus();
    for pad in &mut board.pads {
        pad.drill = Some(Drill {
            diameter: mm(0.3),
            slot_length: None,
            slot_rotation: 0.0,
            offset: Point::ZERO,
            plated: true,
        });
        pad.copper = Some(LayerSpan::THROUGH);
    }
    board.tracks.push(Track {
        layer: Layer::TOP_COPPER,
        width: mm(0.2),
        shape: Shape::Line {
            start: Point::from_mm(8.0, 0.3),
            end: Point::from_mm(8.0, 9.7),
        },
        net: None,
        component: None,
        id: None,
    });
    board.length_rules = vec![matched(vec![0, 1, 2])];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.vias, []);
    assert_eq!(reply.length_matches[0].status, LengthStatus::Matched);
    let bottom = board.copper_layers()[1].key();
    assert!(reply.tracks.iter().all(|track| track.layer == bottom));
}

#[test]
fn a_net_is_as_long_as_the_routed_ones_of_its_group() {
    let mut board = bus();
    let step = |board: &mut Board, nets: Vec<usize>| {
        let options = BoardOptions {
            nets: nets.into(),
            ..BoardOptions::default()
        };
        let plan = Plan::new(board, &options).unwrap();
        let reply = route(&plan.request).unwrap();
        plan.apply(board, &reply);
        (plan, reply)
    };
    step(&mut board, vec![0]);
    board.length_rules = vec![matched(vec![0, 1])];
    let (plan, reply) = step(&mut board, vec![1]);
    let group = &plan.request.length_matches[0];
    assert_eq!(group.min_length_nm, Some(mm(15.85)));
    assert_eq!(group.max_length_nm, Some(mm(16.15)));
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.length_tuning.len(), 1);

    // An open net of the group has to be in the same call.
    board.length_rules = vec![matched(vec![1, 2])];
    board.tracks.clear();
    let (plan, _) = step(&mut board, vec![1]);
    assert!(
        plan.skipped[0]
            .reason
            .to_string()
            .contains("D2 has to be routed")
    );
}

#[test]
fn the_length_inside_a_part_counts() {
    let mut board = bus();
    board.pads[2].die = Some(ecad_model::board::PinLength {
        length: mm(3.0),
        ..Default::default()
    });
    board.length_rules = vec![matched(vec![0, 1, 2])];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.length_tuning, []);
}

#[test]
fn nets_that_cannot_be_one_path_stay_open_with_their_group() {
    let mut board = bus();
    board.pads.push(pad(1, 8.0, 7.0));
    board.length_rules = vec![matched(vec![0, 1])];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    let ids: Vec<usize> = plan.skipped.iter().map(|skipped| skipped.net).collect();
    assert_eq!(ids, [0, 1]);
    assert!(
        plan.skipped[0]
            .reason
            .to_string()
            .contains("D1: it does not join two pads")
    );
    assert_eq!(plan.request.length_matches, []);
}

/// AR-BRD-19, AR-BRD-31
#[test]
fn only_two_pads_are_connected() {
    let mut board = blank(&["A", "B"]);
    board.pads = vec![
        pad(0, 2.0, 2.0),
        pad(0, 8.0, 2.0),
        pad(0, 14.0, 2.0),
        pad(1, 2.0, 8.0),
        pad(1, 8.0, 8.0),
    ];
    let options = |connection| BoardOptions {
        connection: Some(connection),
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &options([1, 2])).unwrap();
    assert_eq!(plan.request.nets.len(), 1);
    let reply = route(&plan.request).unwrap();
    plan.apply(&mut board, &reply);
    assert!(board.tracks.iter().all(|track| {
        let bounds = track.shape.bbox();
        track.net == Some(0) && bounds.min.x > mm(7.0)
    }));
    // They are connected now, and the rest of the net is not.
    let again = Plan::new(&board, &options([1, 2])).unwrap();
    assert_eq!(again.request.nets, []);
    let rest = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert_eq!(rest.request.nets.len(), 2);
    let checked = pcb_autorouter::board::route_board(&mut board, &options([0, 1])).unwrap();
    assert_eq!(checked.open, []);
    assert_eq!(
        Plan::new(&board, &BoardOptions::default())
            .unwrap()
            .request
            .nets
            .len(),
        1
    );
    for wrong in [[0, 3], [0, 0], [0, 99]] {
        assert!(matches!(
            Plan::new(&board, &options(wrong)),
            Err(Error::Board(BoardError::Connection { .. }))
        ));
    }
    board.pads[0].net = Some(usize::MAX);
    board.pads[1].net = Some(usize::MAX);
    assert!(matches!(
        Plan::new(&board, &options([0, 1])),
        Err(Error::Board(BoardError::Connection { .. }))
    ));
}

#[test]
fn copper_that_may_shift_makes_room() {
    let mut board = blank(&["A", "B"]);
    board.pads = vec![
        pad(0, 2.0, 5.0),
        pad(0, 18.0, 5.0),
        pad(1, 2.0, 9.0),
        pad(1, 18.0, 9.0),
    ];
    // No way around the pads of B.
    board.outlines = vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 9.8))];
    // B dips so low that A does not fit between it and the keep-out below.
    let way = [[2.0, 9.0], [5.0, 6.0], [5.8, 5.2], [14.2, 5.2], [18.0, 9.0]];
    board.tracks = way
        .windows(2)
        .map(|ends| Track {
            layer: Layer::TOP_COPPER,
            width: mm(0.2),
            shape: Shape::Line {
                start: Point::from_mm(ends[0][0], ends[0][1]),
                end: Point::from_mm(ends[1][0], ends[1][1]),
            },
            net: Some(1),
            component: None,
            id: None,
        })
        .collect();
    board.zones.push(Zone {
        keepout: Some(KeepOut {
            tracks: true,
            vias: true,
            ..KeepOut::default()
        }),
        ..zone(None, Layer::TOP_COPPER, [6.0, 0.0], [14.0, 4.7])
    });
    let options = |movable| BoardOptions {
        nets: vec![0].into(),
        routing_layers: Some(vec![Layer::TOP_COPPER]),
        movable,
        ..BoardOptions::default()
    };
    let fixed = Plan::new(&board, &options(None)).unwrap();
    assert_eq!(route(&fixed.request).unwrap().unresolved.len(), 1);

    let movable = Movable {
        nets: vec![1].into(),
        region: None,
        distance: mm(2.0),
    };
    let mut checked = board.clone();
    let options = options(Some(movable));
    let routed = pcb_autorouter::board::route_board(&mut checked, &options).unwrap();
    assert_eq!(routed.open, []);
    let plan = Plan::new(&board, &options).unwrap();
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    let before = board.clone();
    plan.apply(&mut board, &reply);
    assert_ne!(board.tracks[..4], before.tracks[..]);
    assert_eq!(checked.tracks, board.tracks);
    let after = Plan::new(&board, &BoardOptions::default()).unwrap();
    assert_eq!(after.request.nets, []);
}

/// AR-BRD-20
#[test]
fn a_via_of_a_part_does_not_shift() {
    let mut board = blank(&["A", "B"]);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    let via = |x| Via {
        net: Some(1),
        ..Via::new(Point::from_mm(x, 5.0), mm(0.6), mm(0.3))
    };
    let of_a_part = Via {
        component: Some(0),
        ..via(12.0)
    };
    board.vias = vec![via(8.0), of_a_part];
    let options = BoardOptions {
        movable: Some(Movable {
            nets: vec![1].into(),
            region: None,
            distance: mm(1.0),
        }),
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &options).unwrap();
    let items = plan.request.movement.unwrap().items;
    let ids: Vec<_> = items.iter().map(|item| item.id.as_str()).collect();
    assert_eq!(ids, ["via:0"]);
}

#[test]
fn a_capacitor_can_be_named() {
    let mut board = blank(&["VCC"]);
    board.pads = vec![pad(0, 2.0, 2.0), pad(0, 5.0, 2.0), pad(0, 15.0, 8.0)];
    let options = BoardOptions {
        capacitors: vec![[0, 1]],
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &options).unwrap();
    let pairs = &plan.request.nets[0].decoupling;
    assert_eq!(pairs.len(), 1);
    assert_eq!(
        (&*pairs[0].ic_pad_id, &*pairs[0].capacitor_pad_id),
        ("pad:0", "pad:1")
    );
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.decoupling.len(), 1);
}

/// AR-BRD-50
#[test]
fn a_board_can_make_a_layer_dearer() {
    let mut options = BoardOptions::default();
    let top = Layer::TOP_COPPER.key();
    options.costs.layers.insert(top.clone(), 2_000);
    options.costs.via = 100_000;
    let plan = Plan::new(&bus(), &options).unwrap();
    assert_eq!(plan.request.costs, options.costs);
    assert!(plan.request.layers.contains(&top));
}
