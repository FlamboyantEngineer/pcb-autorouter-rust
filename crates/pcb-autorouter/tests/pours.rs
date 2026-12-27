//! Choices of nets, and pours (`specs/BOARD.md`, `specs/POURS.md`).
#![cfg(feature = "board")]

mod demo;

use ecad_model::Point;
use ecad_model::board::{
    self as model, Board, Component, Islands, KeepOut, Net, Pad, PadKind, PadShape, Thermal, Track,
    Via, ViaMask, ViaProtection, Zone, ZoneSettings,
};
use ecad_model::geometry::{Contour, Polygon, Shape, Size, mm};
use ecad_model::layer::{Layer, LayerSpan, Side};
use ecad_model::outline::point_in_polygon;
use pcb_autorouter::board::{
    BoardError, BoardOptions, Impedance, NetKind, NetRule, NetSelect, PadJoin, Plan, Pour,
    PourRules, PourSettings, add_pours, fill_pours, route_board, suggest_pours,
};
use pcb_autorouter::{Error, LengthStatus, route};

fn blank(nets: &[&str], layers: u8) -> Board {
    Board {
        copper_layer_count: layers,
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

/// Whether a point is in copper of the fill, by the even-odd rule.
fn filled(zone: &Zone, x: f64, y: f64) -> bool {
    let at = Point::from_mm(x, y);
    zone.fill.iter().any(|part| {
        point_in_polygon(at, &part.outline.flatten(100.0))
            && !part
                .holes
                .iter()
                .any(|hole| point_in_polygon(at, &hole.flatten(100.0)))
    })
}

fn segment(at: Point, a: Point, b: Point) -> f64 {
    let (dx, dy) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
    let (px, py) = ((at.x - a.x) as f64, (at.y - a.y) as f64);
    let t = ((px * dx + py * dy) / (dx * dx + dy * dy).max(1.0)).clamp(0.0, 1.0);
    (px - t * dx).hypot(py - t * dy)
}

/// Every edge of a fill in points that are at most 50 µm apart.
fn edges(fill: &[Polygon]) -> Vec<Point> {
    let mut points = Vec::new();
    for contour in fill
        .iter()
        .flat_map(|part| std::iter::once(&part.outline).chain(&part.holes))
    {
        let ring = contour.flatten(100.0);
        for (index, a) in ring.iter().enumerate() {
            let b = ring[(index + 1) % ring.len()];
            let steps = (a.distance(b) / 50_000.0).ceil().max(1.0) as i64;
            points.extend((0..steps).map(|step| {
                Point::new(
                    a.x + (b.x - a.x) * step / steps,
                    a.y + (b.y - a.y) * step / steps,
                )
            }));
        }
    }
    points
}

/// Measures the space between each fill and the copper of other nets.
fn check_clearance(board: &Board, clearance: f64) {
    for zone in &board.zones {
        for at in edges(&zone.fill) {
            for track in &board.tracks {
                if let Shape::Line { start, end } = track.shape
                    && track.net != zone.net
                    && track.layer == zone.layer
                {
                    let space = segment(at, start, end) - track.width as f64 / 2.0;
                    assert!(space >= clearance - 2.0, "{space} at {at:?}");
                }
            }
            for via in board.vias.iter().filter(|via| via.net != zone.net) {
                let space = at.distance(via.position) - via.diameter as f64 / 2.0;
                assert!(space >= clearance - 2.0, "{space} at {at:?}");
            }
            for pad in board.pads.iter().filter(|pad| pad.net != zone.net) {
                let Some(copper) = pad.copper_on(zone.layer) else {
                    continue;
                };
                for polygon in pad.placed_polygons(&copper, 0) {
                    let ring = polygon.outline.flatten(100.0);
                    for index in 0..ring.len() {
                        let space = segment(at, ring[index], ring[(index + 1) % ring.len()]);
                        assert!(space >= clearance - 102.0, "{space} at {at:?}");
                    }
                }
            }
        }
    }
}

fn open(board: &Board, options: &BoardOptions) -> Vec<String> {
    let plan = Plan::new(board, options).unwrap();
    plan.request.nets.into_iter().map(|net| net.name).collect()
}

fn run(board: &mut Board, options: &BoardOptions) -> Vec<String> {
    let plan = Plan::new(board, options).unwrap();
    let reply = route(&plan.request).unwrap();
    plan.apply(board, &reply);
    reply.unresolved.into_iter().map(|net| net.net).collect()
}

#[test]
fn nets_are_chosen_by_name_class_kind_and_part() {
    let mut board = blank(
        &[
            "GND",
            "+3V3",
            "/cpu/DDR_D0",
            "/cpu/DDR_D1",
            "/cpu/DDR_CLK",
            "USB_P",
            "USB_N",
            "LED",
        ],
        2,
    );
    board.nets[7].class = Some("Slow".to_owned());
    board.components = ["U1", "R1"]
        .map(|name| Component {
            designator: name.to_owned(),
            ..Component::default()
        })
        .into();
    for (part, net) in [(0, 0), (0, 2), (1, 7), (1, 1)] {
        board.pads.push(Pad {
            component: Some(part),
            ..pad(net, 5.0, 5.0)
        });
    }
    let find = |select: NetSelect| select.nets(&board);
    assert_eq!(find(NetSelect::All).len(), 8);
    assert_eq!(find(vec![3, 99].into()), [3]);
    assert_eq!(find(NetSelect::prefix("DDR_")), [2, 3, 4]);
    assert_eq!(find(NetSelect::prefix("/cpu/")), [2, 3, 4]);
    assert_eq!(find(NetSelect::Name("DDR_D?".into())), [2, 3]);
    assert_eq!(find(NetSelect::names(["LED", "GND"])), [0, 7]);
    assert_eq!(find(NetSelect::Class("s*".into())), [0; 0]);
    assert_eq!(find(NetSelect::Class("S*".into())), [7]);
    assert_eq!(find(NetSelect::Component("U1".into())), [0, 2]);
    for (kind, nets) in [
        (NetKind::Ground, vec![0]),
        (NetKind::Supply, vec![1]),
        (NetKind::Pair, vec![5, 6]),
        (NetKind::Fast, vec![4]),
        (NetKind::Signal, vec![2, 3, 7]),
    ] {
        assert_eq!(find(NetSelect::Kind(kind)), nets, "{kind:?}");
    }
    let bus = NetSelect::prefix("DDR_").except(NetSelect::Kind(NetKind::Fast));
    assert_eq!(find(bus.clone()), [2, 3]);
    assert_eq!(
        find(NetSelect::Every(vec![
            bus,
            NetSelect::Component("U*".into())
        ])),
        [2]
    );
}

#[test]
fn one_call_after_the_other_completes_the_board() {
    let mut board = demo::board();
    let options = |nets| BoardOptions {
        nets,
        ..demo::options()
    };
    let kind = NetSelect::Kind;
    let rails = NetSelect::Any(vec![kind(NetKind::Ground), kind(NetKind::Supply)]);
    for nets in [
        rails,
        kind(NetKind::Pair),
        NetSelect::Component("U2".into()),
        NetSelect::All,
    ] {
        let names: Vec<String> = nets
            .nets(&board)
            .into_iter()
            .map(|net| board.nets[net].name.clone())
            .collect();
        let before = board.tracks.len();
        let left = run(&mut board, &options(nets));
        assert_eq!(left, [""; 0]);
        for track in &board.tracks[before..] {
            assert!(names.contains(&board.nets[track.net.unwrap()].name));
        }
    }
    assert_eq!(open(&board, &demo::options()), [""; 0]);
}

#[test]
fn a_pour_keeps_its_distance_and_joins_its_pads() {
    let mut board = blank(&["GND", "A"], 2);
    board.pads = vec![pad(0, 4.0, 5.0), pad(1, 10.0, 5.0), pad(0, 16.0, 5.0)];
    board.tracks = vec![track(1, [10.0, 5.0], [10.0, 8.0])];
    board.vias = vec![Via {
        position: Point::from_mm(13.0, 2.0),
        diameter: mm(0.6),
        drill: mm(0.3),
        span: LayerSpan::THROUGH,
        net: Some(1),
        mask: [ViaMask::Covered; 2],
        layer_diameters: Vec::new(),
        protection: ViaProtection::default(),
        component: None,
        id: None,
    }];
    let options = BoardOptions::default();
    let top = Pour::plane(Layer::TOP_COPPER, 0);
    add_pours(&mut board, &[top], &options).unwrap();
    assert_eq!(open(&board, &options), ["GND"], "not filled yet");
    fill_pours(&mut board, &options).unwrap();
    check_clearance(&board, options.rules.clearance as f64);
    assert_eq!(open(&board, &options), [""; 0], "AR-PR-7");
    let zone = &board.zones[0];
    // The gap beside a pad, a bridge over it, and the edge of the board.
    assert!(!filled(zone, 4.65, 4.8) && filled(zone, 4.65, 5.0));
    assert!(!filled(zone, 0.2, 5.0) && filled(zone, 0.4, 5.0));

    let solid = BoardOptions {
        pours: PourRules {
            thermal: None,
            ..PourRules::default()
        },
        ..options
    };
    fill_pours(&mut board, &solid).unwrap();
    assert!(filled(&board.zones[0], 4.65, 4.8));
    assert_eq!(open(&board, &solid), [""; 0]);
}

#[test]
fn a_teardrop_covers_its_pad() {
    let mut board = blank(&["GND"], 2);
    board.pads = vec![pad(0, 4.0, 5.0)];
    let options = BoardOptions::default();
    let drop = Pour {
        area: Some(Contour::from_points(
            &[[3.6, 4.7], [5.5, 4.9], [5.5, 5.1], [3.6, 5.3]].map(|[x, y]| Point::from_mm(x, y)),
        )),
        ..Pour::plane(Layer::TOP_COPPER, 0)
    };
    add_pours(&mut board, &[drop], &options).unwrap();
    fill_pours(&mut board, &options).unwrap();
    assert!(filled(&board.zones[0], 4.0, 5.1) && filled(&board.zones[0], 4.6, 5.1));
}

#[test]
fn islands_and_narrow_copper_are_left_out() {
    let mut board = blank(&["GND", "A"], 2);
    board.pads = vec![pad(0, 4.0, 5.0), pad(0, 6.0, 2.0)];
    // A wall across the board, and two tracks with 0.5 mm between them: 0.1 mm of copper would fit.
    board.tracks = vec![
        track(1, [12.0, 0.1], [12.0, 9.9]),
        track(1, [8.0, 3.0], [8.0, 7.0]),
        track(1, [8.7, 3.0], [8.7, 7.0]),
    ];
    let options = BoardOptions::default();
    add_pours(&mut board, &[Pour::plane(Layer::TOP_COPPER, 0)], &options).unwrap();
    fill_pours(&mut board, &options).unwrap();
    assert!(filled(&board.zones[0], 2.0, 8.0));
    assert!(!filled(&board.zones[0], 16.0, 5.0), "an island");
    assert!(!filled(&board.zones[0], 8.35, 5.0), "too narrow");
    let keep = BoardOptions {
        pours: PourRules {
            keep_islands: true,
            min_width: mm(0.05),
            ..PourRules::default()
        },
        ..options
    };
    fill_pours(&mut board, &keep).unwrap();
    assert!(filled(&board.zones[0], 16.0, 5.0));
    assert!(filled(&board.zones[0], 8.35, 5.0));
}

#[test]
fn keep_outs_for_pours_count_and_those_for_tracks_do_not() {
    let mut board = blank(&["GND"], 2);
    board.pads = vec![pad(0, 4.0, 5.0)];
    let options = BoardOptions::default();
    add_pours(&mut board, &[Pour::plane(Layer::TOP_COPPER, 0)], &options).unwrap();
    let area = |x: f64, keepout| Zone {
        settings: None,
        layer: Layer::KeepOut,
        net: None,
        outline: Contour::rect(Point::from_mm(x, 2.0), Point::from_mm(x + 2.0, 8.0)),
        holes: Vec::new(),
        fill: Vec::new(),
        priority: 0,
        keepout: Some(keepout),
        component: None,
        name: None,
        id: None,
    };
    board.zones.push(area(
        8.0,
        KeepOut {
            pours: true,
            ..KeepOut::NONE
        },
    ));
    board.zones.push(area(
        14.0,
        KeepOut {
            tracks: true,
            vias: true,
            ..KeepOut::NONE
        },
    ));
    fill_pours(&mut board, &options).unwrap();
    assert!(!filled(&board.zones[0], 9.0, 5.0));
    assert!(filled(&board.zones[0], 15.0, 5.0));
}

#[test]
fn nets_share_a_plane_by_the_place_of_their_pads() {
    let mut board = blank(&["+3V3", "+5V", "GND"], 4);
    board.pads = vec![
        pad(0, 2.0, 5.0),
        pad(0, 6.0, 5.0),
        pad(1, 14.0, 5.0),
        pad(1, 18.0, 5.0),
        pad(2, 2.0, 8.0),
        pad(2, 18.0, 8.0),
    ];
    let options = BoardOptions::default();
    let pours = suggest_pours(&board, &options);
    assert_eq!(pours[0], Pour::plane(Layer::Copper(1), 2));
    assert_eq!(
        (pours[1].layer, &*pours[1].nets),
        (Layer::Copper(2), &[0, 1][..])
    );
    add_pours(&mut board, &pours, &options).unwrap();
    assert_eq!(board.zones.len(), 3);
    assert_eq!(
        suggest_pours(&board, &options),
        [],
        "nothing more to suggest"
    );
    fill_pours(&mut board, &options).unwrap();
    assert!(filled(&board.zones[1], 4.0, 2.0) && !filled(&board.zones[1], 12.0, 2.0));
    assert!(filled(&board.zones[2], 12.0, 2.0) && !filled(&board.zones[2], 4.0, 2.0));

    // Every pad needs one via.
    assert_eq!(run(&mut board, &options), [""; 0]);
    fill_pours(&mut board, &options).unwrap();
    assert_eq!(open(&board, &options), [""; 0]);
    assert_eq!(board.vias.len(), 6);
    check_clearance(&board, options.rules.clearance as f64);
}

#[test]
fn a_higher_priority_and_then_the_first_wins() {
    let mut board = blank(&["GND", "A", "B"], 2);
    board.pads = vec![pad(0, 3.0, 5.0), pad(1, 10.0, 5.0), pad(2, 11.5, 5.0)];
    let options = BoardOptions::default();
    let area = |net, priority, from: f64, to: f64| Pour {
        area: Some(Contour::rect(
            Point::from_mm(from, 3.0),
            Point::from_mm(to, 7.0),
        )),
        priority,
        ..Pour::plane(Layer::TOP_COPPER, net)
    };
    let ground = Pour::plane(Layer::TOP_COPPER, 0);
    add_pours(&mut board, &[ground, area(1, 1, 8.0, 14.0)], &options).unwrap();
    // It gets what the one before it leaves.
    let error = add_pours(&mut board, &[area(2, 1, 9.0, 12.0)], &options).unwrap_err();
    assert!(matches!(error, Error::Board(BoardError::PourArea { .. })));
    assert_eq!(board.zones.len(), 2);
    fill_pours(&mut board, &options).unwrap();
    assert!(!filled(&board.zones[0], 9.0, 4.0) && filled(&board.zones[1], 9.0, 4.0));
    assert!(filled(&board.zones[0], 7.7, 4.0) && !filled(&board.zones[0], 7.9, 4.0));
    check_clearance(&board, options.rules.clearance as f64);
}

#[test]
fn two_layers_with_a_ground_pour_on_both() {
    let mut board = blank(&["GND", "A", "B"], 2);
    let mut hole = pad(0, 18.0, 8.0);
    hole.kind = PadKind::ThroughHole;
    hole.copper = Some(LayerSpan::THROUGH);
    hole.size = Size::new(mm(1.6), mm(1.6));
    hole.drill = Some(ecad_model::board::Drill {
        diameter: mm(0.8),
        plated: true,
        ..Default::default()
    });
    board.pads = vec![
        pad(0, 5.0, 5.0),
        hole,
        pad(1, 8.0, 1.0),
        pad(1, 8.0, 9.0),
        pad(2, 2.0, 1.0),
        pad(2, 2.0, 9.0),
        pad(0, 1.2, 5.0),
    ];
    let signals = BoardOptions {
        nets: NetSelect::Not(Box::new(NetSelect::Kind(NetKind::Ground))),
        ..BoardOptions::default()
    };
    assert_eq!(run(&mut board, &signals), [""; 0]);
    let options = BoardOptions::default();
    let pours = suggest_pours(&board, &options);
    assert_eq!(pours.len(), 2);
    add_pours(&mut board, &pours, &options).unwrap();
    fill_pours(&mut board, &options).unwrap();
    assert_eq!(run(&mut board, &options), [""; 0]);
    fill_pours(&mut board, &options).unwrap();
    assert_eq!(open(&board, &options), [""; 0]);
    check_clearance(&board, options.rules.clearance as f64);
}

#[test]
fn fast_nets_stay_beside_the_ground_plane() {
    let mut board = blank(&["GND", "+3V3", "CLK", "A"], 4);
    for net in 0..4 {
        let y = 2.0 + net as f64 * 2.0;
        board.pads.extend([pad(net, 2.0, y), pad(net, 18.0, y)]);
    }
    let options = BoardOptions {
        rules: NetRule::default(),
        ..BoardOptions::default()
    };
    let pours = suggest_pours(&board, &options);
    add_pours(&mut board, &pours, &options).unwrap();
    let layers = |options: &BoardOptions| {
        let plan = Plan::new(&board, options).unwrap();
        plan.request
            .nets
            .into_iter()
            .filter(|net| net.name == "CLK" || net.name == "A")
            .map(|net| net.allowed_layers)
            .collect::<Vec<_>>()
    };
    let top = vec![Layer::TOP_COPPER.key()];
    assert_eq!(layers(&options), [Some(top), None]);
    let free = BoardOptions {
        fast_beside_ground: false,
        ..options
    };
    assert_eq!(layers(&free), [None, None]);
}

#[test]
fn a_track_with_an_impedance_has_its_width_beside_the_ground_plane() {
    let mut board = blank(&["GND", "+3V3", "RF"], 4);
    for net in 0..3 {
        let y = 2.0 + net as f64 * 2.0;
        board.pads.extend([pad(net, 2.0, y), pad(net, 18.0, y)]);
    }
    let options = |layer| BoardOptions {
        nets: vec![2].into(),
        impedance: [(
            "RF".to_owned(),
            vec![Impedance {
                layer,
                width: mm(0.35),
                gap: None,
            }],
        )]
        .into(),
        ..BoardOptions::default()
    };
    let top = options(Layer::TOP_COPPER);
    let without = Plan::new(&board, &top).unwrap();
    assert!(
        without.skipped[0]
            .reason
            .to_string()
            .contains("no ground plane beside")
    );
    assert_eq!(without.request.nets, []);

    let pours = suggest_pours(&board, &top);
    add_pours(&mut board, &pours, &top).unwrap();
    let plan = Plan::new(&board, &top).unwrap();
    assert_eq!(plan.skipped, []);
    let reply = route(&plan.request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.length_matches[0].status, LengthStatus::Matched);
    assert!(reply.tracks.iter().all(|track| track.width_nm == mm(0.35)));
    assert_eq!(reply.vias, []);

    let bottom = Plan::new(&board, &options(Layer::BOTTOM_COPPER)).unwrap();
    assert_eq!(bottom.skipped.len(), 1);
}

/// AR-BRD-9, AR-BRD-17, AR-PR-3
#[test]
fn a_ground_is_known_by_other_names_or_by_what_the_options_say() {
    for name in [
        "GNDA", "SGND", "GND_ISO", "GROUND", "GND1", "EARTH", "VSSA", "RETURN",
    ] {
        let mut board = blank(&[name, "+3V3", "RF"], 4);
        for net in 0..3 {
            let y = 2.0 + net as f64 * 2.0;
            board.pads.extend([pad(net, 2.0, y), pad(net, 18.0, y)]);
        }
        let impedance = Impedance {
            layer: Layer::TOP_COPPER,
            width: mm(0.35),
            gap: None,
        };
        let options = BoardOptions {
            impedance: [("RF".to_owned(), vec![impedance])].into(),
            kinds: (name == "RETURN")
                .then_some((0, NetKind::Ground))
                .into_iter()
                .collect(),
            ..BoardOptions::default()
        };
        let pours = suggest_pours(&board, &options);
        assert_eq!(pours[0], Pour::plane(Layer::Copper(1), 0), "{name}");
        add_pours(&mut board, &pours, &options).unwrap();
        let ground = BoardOptions {
            nets: NetSelect::Kind(NetKind::Ground),
            ..options.clone()
        };
        assert_eq!(ground.chosen(&board), [0], "{name}");
        assert_eq!(run(&mut board, &options), [""; 0], "{name}");
        assert!(board.tracks.iter().any(|track| track.width == mm(0.35)));
    }
}

/// AR-BRD-9
#[test]
fn clocks_with_a_number_or_a_hyphen_are_fast() {
    let board = blank(&["CLK1", "SPI-CLK", "MCLK_2", "CLKEN"], 2);
    let fast = NetKind::Fast;
    assert_eq!(NetKind::all(&board), [fast, fast, fast, NetKind::Signal]);
}

/// AR-PR-1
#[test]
fn a_pour_fits_in_the_hole_of_another() {
    let mut board = blank(&["GND", "V"], 2);
    board.pads = vec![pad(0, 3.0, 5.0), pad(1, 9.5, 5.0), pad(1, 10.5, 5.0)];
    let options = BoardOptions::default();
    let area = |from: f64, to: f64| {
        Contour::rect(
            Point::from_mm(from, from - 5.0),
            Point::from_mm(to, to - 5.0),
        )
    };
    add_pours(&mut board, &[Pour::plane(Layer::TOP_COPPER, 0)], &options).unwrap();
    board.zones[0].holes = vec![area(8.0, 12.0)];
    let inner = Pour {
        area: Some(area(8.0, 12.0)),
        ..Pour::plane(Layer::TOP_COPPER, 1)
    };
    add_pours(&mut board, &[inner], &options).unwrap();
    assert_eq!(board.zones.len(), 2);
    fill_pours(&mut board, &options).unwrap();
    assert!(filled(&board.zones[0], 5.0, 2.0) && filled(&board.zones[1], 10.0, 3.5));
    let near = edges(&board.zones[1].fill).into_iter().all(|at| {
        let ring = board.zones[0].fill[0].holes[0].flatten(1.0);
        let next = ring.iter().cycle().skip(1);
        let mut sides = ring.iter().zip(next);
        sides.all(|(a, b)| segment(at, *a, *b) >= mm(0.2) as f64)
    });
    assert!(near);
}

/// AR-BRD-14
#[test]
fn new_vias_have_the_mask_and_filling_of_the_options() {
    let mut board = blank(&["GND"], 4);
    board.pads = vec![pad(0, 3.0, 5.0), pad(0, 17.0, 5.0)];
    let filling = ViaProtection {
        filled: true,
        ..ViaProtection::default()
    };
    let options = BoardOptions {
        via_mask: [ViaMask::Covered, ViaMask::Open { diameter: mm(0.5) }],
        via_protection: filling,
        ..BoardOptions::default()
    };
    add_pours(&mut board, &[Pour::plane(Layer::Copper(1), 0)], &options).unwrap();
    route_board(&mut board, &options).unwrap();
    assert_eq!(board.vias.len(), 2);
    for via in &board.vias {
        assert_eq!(via.mask_opening(Side::Top), None);
        assert_eq!(via.mask_opening(Side::Bottom), Some(mm(0.5)));
        assert_eq!(via.protection, filling);
    }
}

/// AR-PR-12
#[test]
fn each_pour_keeps_its_own_settings() {
    let mut board = blank(&["GND", "HV"], 2);
    board.pads = vec![pad(0, 4.0, 2.0), pad(0, 14.0, 2.0)];
    // One track of another net through both pours.
    board.tracks = vec![track(1, [0.4, 7.0], [19.6, 7.0])];
    let zone = |from: f64, to: f64| Zone {
        settings: None,
        layer: Layer::TOP_COPPER,
        net: Some(0),
        outline: Contour::rect(Point::from_mm(from, 0.5), Point::from_mm(to, 9.5)),
        holes: Vec::new(),
        fill: Vec::new(),
        priority: 0,
        keepout: None,
        component: None,
        name: None,
        id: None,
    };
    board.zones = vec![zone(0.5, 9.0), zone(11.0, 19.5)];
    let own = PourSettings {
        clearance: Some(mm(1.0)),
        pads: Some(PadJoin::Solid),
        keep_islands: Some(true),
        ..PourSettings::default()
    };
    let options = BoardOptions {
        zone_pours: [(1, own)].into(),
        ..BoardOptions::default()
    };
    fill_pours(&mut board, &options).unwrap();
    let [first, second] = board.zones.as_slice() else {
        panic!("two zones");
    };
    // Below the track, whose edge is at 6.9 mm.
    assert!(filled(first, 4.0, 6.65) && !filled(first, 4.0, 6.75));
    assert!(filled(second, 14.0, 5.85) && !filled(second, 14.0, 5.95));
    // The part above the track touches nothing.
    assert!(!filled(first, 4.0, 9.0) && filled(second, 14.0, 9.0));
    // A gap at the corner of the first pad, and none at that of the second.
    assert!(!filled(first, 4.6, 2.4) && filled(second, 14.6, 2.4));

    // Without a clearance of its own, the wider one of its neighbour counts between them.
    board.nets.push(Net::new("VCC"));
    board.zones[0].net = Some(2);
    board.zones[1].outline = Contour::rect(Point::from_mm(8.0, 0.5), Point::from_mm(19.5, 9.5));
    fill_pours(&mut board, &options).unwrap();
    assert!(filled(&board.zones[0], 8.9, 3.0));
    assert!(!filled(&board.zones[1], 9.95, 3.0) && filled(&board.zones[1], 10.05, 3.0));
}

fn plated(net: usize, x: f64, y: f64) -> Pad {
    Pad {
        kind: PadKind::ThroughHole,
        size: Size::new(mm(1.0), mm(1.0)),
        copper: Some(LayerSpan::THROUGH),
        drill: Some(ecad_model::board::Drill {
            diameter: mm(0.5),
            plated: true,
            ..Default::default()
        }),
        ..pad(net, x, y)
    }
}

/// AR-PR-10
#[test]
fn a_pour_is_filled_as_its_zone_states() {
    let mut board = blank(&["GND", "HV"], 2);
    board.pads = vec![pad(0, 4.0, 2.0), pad(0, 14.0, 2.0)];
    board.tracks = vec![track(1, [0.4, 7.0], [19.6, 7.0])];
    let zone = |from: f64, to: f64, clearance: f64| Zone {
        net: Some(0),
        settings: Some(ZoneSettings {
            clearance: Some(mm(clearance)),
            pads: Some(model::PadJoin::Solid),
            islands: Some(Islands::Keep),
            ..ZoneSettings::default()
        }),
        ..Zone::new(
            Layer::TOP_COPPER,
            Contour::rect(Point::from_mm(from, 0.5), Point::from_mm(to, 9.5)),
        )
    };
    board.zones = vec![zone(0.5, 9.0, 0.3), zone(11.0, 19.5, 1.0)];
    let mut options = BoardOptions::default();
    fill_pours(&mut board, &options).unwrap();
    // Below the track, whose edge is at 6.9 mm.
    assert!(filled(&board.zones[0], 4.0, 6.55) && !filled(&board.zones[0], 4.0, 6.65));
    assert!(filled(&board.zones[1], 14.0, 5.85) && !filled(&board.zones[1], 14.0, 5.95));
    for (zone, x) in board.zones.iter().zip([4.0, 14.0]) {
        assert!(filled(zone, x + 0.6, 2.4) && filled(zone, x, 9.0));
    }

    // The host has the last word, value by value.
    let own = PourSettings {
        clearance: Some(mm(2.0)),
        keep_islands: Some(false),
        ..PourSettings::default()
    };
    options.zone_pours = [(1, own)].into();
    fill_pours(&mut board, &options).unwrap();
    assert!(filled(&board.zones[0], 4.0, 6.55) && filled(&board.zones[0], 4.0, 9.0));
    let second = &board.zones[1];
    assert!(filled(second, 14.0, 4.85) && !filled(second, 14.0, 4.95));
    assert!(!filled(second, 14.0, 9.3) && filled(second, 14.6, 2.4));
}

/// AR-PR-13
#[test]
fn a_zone_chooses_which_pads_have_bridges_and_which_islands_stay() {
    let mut board = blank(&["GND", "HV"], 2);
    board.pads = vec![pad(0, 4.0, 3.0), plated(0, 10.0, 3.0)];
    // Two islands above the track: a wide one of 38 mm² and one of 5 mm².
    board.tracks = vec![
        track(1, [0.4, 7.0], [19.6, 7.0]),
        track(1, [17.0, 7.0], [17.0, 9.6]),
    ];
    let relief = Thermal {
        gap: mm(0.4),
        spoke: mm(0.5),
    };
    let fill = |board: &mut Board, pads, islands| {
        board.zones = vec![Zone {
            net: Some(0),
            settings: Some(ZoneSettings {
                pads: Some(pads),
                islands: Some(islands),
                ..ZoneSettings::default()
            }),
            ..Zone::new(
                Layer::TOP_COPPER,
                Contour::rect(Point::from_mm(0.5, 0.5), Point::from_mm(19.5, 9.5)),
            )
        }];
        fill_pours(board, &BoardOptions::default()).unwrap();
        board.zones[0].clone()
    };
    let holes = fill(
        &mut board,
        model::PadJoin::ThermalHoles(relief),
        Islands::RemoveBelow {
            area: 10_000_000_000_000,
        },
    );
    // At the corner of each pad, and on a bridge of the second.
    assert!(filled(&holes, 4.6, 3.4) && !filled(&holes, 10.65, 3.6));
    assert!(filled(&holes, 10.7, 3.2) && filled(&holes, 10.95, 3.6));
    // 10 mm² is between the two islands.
    assert!(filled(&holes, 8.0, 8.5) && !filled(&holes, 18.3, 8.5));

    let all = fill(&mut board, model::PadJoin::Thermal(relief), Islands::Keep);
    assert!(!filled(&all, 4.6, 3.4) && filled(&all, 18.3, 8.5));

    // A via of the net holds the pour; no pad touches it.
    board.vias = vec![Via {
        net: Some(0),
        ..Via::new(Point::from_mm(7.0, 3.0), mm(0.6), mm(0.3))
    }];
    let apart = fill(&mut board, model::PadJoin::Apart, Islands::Remove);
    let clearance = BoardOptions::default().rules.clearance as f64 / 1e6;
    for edge in [4.5, 10.5] {
        assert!(!filled(&apart, edge + clearance - 0.02, 3.0));
        assert!(filled(&apart, edge + clearance + 0.02, 3.0));
    }
    assert!(filled(&apart, 7.0, 3.0) && !filled(&apart, 8.0, 8.5));
}

/// AR-PR-13
#[test]
fn a_plane_that_keeps_pads_apart_does_not_join_them() {
    let mut board = blank(&["GND"], 4);
    board.pads = vec![plated(0, 4.0, 5.0), plated(0, 16.0, 5.0)];
    let options = BoardOptions::default();
    add_pours(&mut board, &[Pour::plane(Layer::Copper(1), 0)], &options).unwrap();
    assert_eq!(open(&board, &options), [""; 0]);

    board.zones[0].settings = Some(ZoneSettings {
        pads: Some(model::PadJoin::Apart),
        ..ZoneSettings::default()
    });
    assert_eq!(open(&board, &options), ["GND"]);
    let routed = route_board(&mut board, &options).unwrap();
    assert!(
        routed.reply.unresolved.is_empty(),
        "{:?}",
        routed.reply.unresolved
    );
    assert_ne!(board.tracks.len(), 0);
    assert!(!filled(&board.zones[0], 4.55, 5.0) && filled(&board.zones[0], 10.0, 2.0));
}
