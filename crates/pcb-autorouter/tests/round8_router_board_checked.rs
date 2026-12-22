//! What a routed board looks like: holes, shifted copper and pours (`specs/BOARD.md`, `specs/CHECKED.md`).
#![cfg(feature = "board")]
#![allow(clippy::wildcard_imports)]

use ecad_model::Point;
use ecad_model::board::*;
use ecad_model::geometry::{Contour, Polygon, Shape, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::*;
use pcb_autorouter::route;

fn blank(nets: &[&str], layers: u8) -> Board {
    Board {
        copper_layer_count: layers,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0))],
        nets: nets
            .iter()
            .map(|name| Net {
                name: (*name).to_owned(),
                class: None,
            })
            .collect(),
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
    }
}

fn zone(net: Option<usize>, layer: Layer, min: [f64; 2], max: [f64; 2]) -> Zone {
    Zone {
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
    }
}

fn top_only() -> BoardOptions {
    BoardOptions {
        routing_layers: Some(vec![Layer::TOP_COPPER]),
        ..BoardOptions::default()
    }
}

fn line(track: &Track) -> [Point; 2] {
    match track.shape {
        Shape::Line { start, end } => [start, end],
        _ => panic!("not a line"),
    }
}

/// From a point to a line.
fn away(at: Point, [a, b]: [Point; 2]) -> f64 {
    let (dx, dy) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
    let (px, py) = ((at.x - a.x) as f64, (at.y - a.y) as f64);
    let t = ((px * dx + py * dy) / (dx * dx + dy * dy).max(1.0)).clamp(0.0, 1.0);
    (px - t * dx).hypot(py - t * dy)
}

/// The sides of all rings of a fill.
fn sides(fill: &[Polygon]) -> Vec<[Point; 2]> {
    let contours = fill
        .iter()
        .flat_map(|part| std::iter::once(&part.outline).chain(&part.holes));
    contours
        .flat_map(|contour| {
            let ring = contour.flatten(100.0);
            let next = ring.clone().into_iter().cycle().skip(1);
            ring.into_iter().zip(next).map(|(a, b)| [a, b])
        })
        .collect()
}

fn filled(zone: &Zone, x: f64, y: f64) -> bool {
    use ecad_model::outline::point_in_polygon;
    let at = Point::from_mm(x, y);
    zone.fill.iter().any(|part| {
        let within = |contour: &Contour| point_in_polygon(at, &contour.flatten(100.0));
        within(&part.outline) && !part.holes.iter().any(within)
    })
}

/// From the hole of the last pad, a circle, to the nearest track.
fn hole_to_tracks(board: &Board) -> f64 {
    let pad = board.pads.last().unwrap();
    let drill = pad.drill.unwrap();
    let hole = drill.center(pad.position, pad.rotation);
    let tracks = board.tracks.iter().map(|track| away(hole, line(track)));
    tracks.fold(f64::INFINITY, f64::min) - (mm(0.1) + drill.diameter / 2) as f64
}

/// AR-BRD-2, AR-PR-6
#[test]
fn a_hole_that_leaves_its_land_is_in_the_way() {
    for (kind, plated) in [(PadKind::ThroughHole, true), (PadKind::NonPlated, false)] {
        let mut board = blank(&["A", "B", "GND"], 1);
        let beside = Pad {
            kind,
            drill: Some(Drill {
                offset: Point::from_mm(1.0, 0.0),
                plated,
                ..drill(1.0)
            }),
            ..hole_pad(1, 10.5, 5.0)
        };
        board.pads = vec![pad(0, 11.5, 1.0), pad(0, 11.5, 9.0), beside];
        let options = BoardOptions::default();
        let plan = Plan::new(&board, &options).unwrap();
        let reply = route(&plan.request).unwrap();
        assert_eq!(reply.unresolved, []);
        let mut routed = board.clone();
        plan.apply(&mut routed, &reply);
        let space = hole_to_tracks(&routed);
        assert!(space >= 199_990.0, "{kind:?}: {space}");

        board.zones = vec![zone(Some(2), Layer::TOP_COPPER, [0.0, 0.0], [20.0, 10.0])];
        fill_pours(&mut board, &options).unwrap();
        let hole = Point::from_mm(11.5, 5.0);
        let sides = sides(&board.zones[0].fill);
        let nearest = sides.iter().map(|&side| away(hole, side));
        let space = nearest.fold(f64::INFINITY, f64::min) - 500_000.0;
        assert!(space >= 199_990.0, "{kind:?}: {space}");
        assert!(!filled(&board.zones[0], 11.5, 5.0));
    }
}

/// A slot that is longer than the land of its pad on one side only.
#[test]
fn a_slot_that_is_longer_than_its_land_is_in_the_way_on_that_side() {
    let mut board = blank(&["A", "B"], 2);
    let mut slot = hole_pad(1, 10.0, 5.0);
    slot.size = Size::new(mm(5.0), mm(1.5));
    slot.drill = Some(Drill {
        slot_length: Some(mm(4.0)),
        ..drill(1.0)
    });
    let small = PadCopper {
        shape: PadShape::Rect,
        size: Size::new(mm(1.5), mm(1.5)),
        offset: Point::ZERO,
    };
    slot.layer_overrides = vec![(Layer::BOTTOM_COPPER, small)];
    board.pads = vec![slot];
    let plan = Plan::new(&board, &BoardOptions::default()).unwrap();
    let count = |layer: &str| {
        let obstacles = plan.request.obstacles.iter();
        obstacles.filter(|item| item.layer == layer).count()
    };
    let layers: Vec<String> = board.copper_layers().iter().map(|l| l.key()).collect();
    assert_eq!((count(&layers[0]), count(&layers[1])), (1, 2));
    let hole = plan
        .request
        .obstacles
        .iter()
        .find(|item| item.pad_id.is_none());
    let hole = hole.unwrap();
    assert_eq!((hole.net.as_str(), &hole.layer), ("B", &layers[1]));
    assert!(hole.polygon.iter().any(|at| at[0] >= mm(12.0)));
}

/// A track of B beside the only way for A, which it can leave.
fn shift_board() -> Board {
    let mut board = blank(&["A", "B", "GND"], 2);
    board.pads = vec![
        pad(0, 0.9, 5.0),
        pad(0, 19.1, 5.0),
        pad(1, 2.0, 9.0),
        pad(1, 18.0, 9.0),
        pad(2, 2.2, 6.8),
        pad(2, 3.0, 2.0),
    ];
    let way = [[2.0, 9.0], [5.0, 6.0], [5.8, 5.2], [14.2, 5.2], [18.0, 9.0]];
    let ends = way.windows(2);
    board.tracks = ends.map(|ends| track(1, ends[0], ends[1])).collect();
    board.zones = vec![
        Zone {
            keepout: Some(KeepOut {
                tracks: true,
                vias: true,
                ..KeepOut::NONE
            }),
            ..zone(None, Layer::TOP_COPPER, [6.0, 0.0], [14.0, 4.7])
        },
        zone(Some(2), Layer::TOP_COPPER, [0.0, 0.0], [20.0, 10.0]),
    ];
    board
}

fn shift_options() -> BoardOptions {
    BoardOptions {
        nets: vec![0].into(),
        movable: Some(Movable {
            nets: vec![1].into(),
            region: None,
            distance: mm(2.0),
        }),
        ..top_only()
    }
}

/// The least space between the tracks of B and the ground.
fn space_around_b(board: &Board) -> f64 {
    let sides = sides(&board.zones[1].fill);
    let tracks = board.tracks.iter().filter(|track| track.net == Some(1));
    let points = tracks.flat_map(|track| {
        let [a, b] = line(track);
        (0..=400).map(move |i| Point::new(a.x + (b.x - a.x) * i / 400, a.y + (b.y - a.y) * i / 400))
    });
    let nearest = points.flat_map(|at| sides.iter().map(move |&side| away(at, side)));
    nearest.fold(f64::INFINITY, f64::min) - 100_000.0
}

/// AR-CHK-10
#[test]
fn copper_shifts_back_when_the_net_that_asked_for_it_is_withheld() {
    for keep_islands in [false, true] {
        let mut options = shift_options();
        options.pours.keep_islands = keep_islands;
        let mut board = shift_board();
        fill_pours(&mut board, &options).unwrap();
        let before = board.clone();
        let routed = route_board(&mut board, &options).unwrap();
        assert_eq!(routed.withheld, [0]);
        assert_eq!(routed.open.len(), 1);
        assert_eq!(routed.reply.moves, []);
        assert_eq!(board.tracks, before.tracks);
        let space = space_around_b(&board);
        assert!(space >= 199_000.0, "{space}");
        let returned = board.zones.clone();
        fill_pours(&mut board, &options).unwrap();
        assert!(board.zones == returned, "the fill is that of the board");
    }
}

/// AR-CHK-1, AR-CHK-10
#[test]
fn the_pours_are_filled_around_shifted_copper_that_stays() {
    let mut board = shift_board();
    board.pads.truncate(5); // Nothing of the ground can be parted.
    let options = shift_options();
    let before = board.clone();
    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!((routed.withheld.len(), routed.open.len()), (0, 0));
    assert!(!routed.reply.moves.is_empty(), "{:?}", routed.reply.moves);
    assert_ne!(board.tracks[..4], before.tracks[..]);
    let space = space_around_b(&board);
    assert!(space >= 199_000.0, "{space}");
}

/// The changes that `Plan::shifted` names are those of `Plan::apply`.
#[test]
fn a_plan_says_what_shifts() {
    let mut board = shift_board();
    board.zones.pop();
    let plan = Plan::new(&board, &shift_options()).unwrap();
    let reply = route(&plan.request).unwrap();
    let Shifted { tracks, vias } = plan.shifted(&board, &reply);
    assert_eq!((tracks.len(), vias.len()), (reply.moves.len(), 0));
    assert!(!tracks.is_empty(), "{tracks:?}");
    let mut routed = board.clone();
    plan.apply(&mut routed, &reply);
    for (index, track) in tracks {
        assert_eq!(routed.tracks[index], track);
        assert_eq!(track.net, Some(1));
        board.tracks[index] = track;
    }
    assert_eq!(routed.tracks[..board.tracks.len()], board.tracks);
}

/// AR-BRD-25
#[test]
fn options_follow_the_pads_and_nets_of_a_board_that_changed() {
    let mut from = blank(&["N0", "N1", "N2"], 2);
    from.components = ["U1", "C1"]
        .map(|name| Component {
            designator: name.to_owned(),
            ..Component::default()
        })
        .into();
    let part = |part, number: &str, pad| Pad {
        component: Some(part),
        number: number.to_owned(),
        ..pad
    };
    from.pads = vec![
        part(0, "1", pad(0, 3.0, 5.0)),
        part(0, "2", pad(0, 17.0, 5.0)),
        part(1, "1", pad(1, 3.0, 8.0)),
        pad(1, 17.0, 8.0),
    ];
    let options = BoardOptions {
        nets: NetSelect::Any(vec![vec![0, 2].into(), NetSelect::Name("X".into())]),
        connection: Some([0, 1]),
        movable: Some(Movable {
            nets: NetSelect::Not(Box::new(vec![1].into())),
            region: None,
            distance: 1,
        }),
        passes: [
            (1, pcb_autorouter::Pass::Fast),
            (2, pcb_autorouter::Pass::Power),
        ]
        .into(),
        vias_in_pads: vec![0, 3, 9],
        capacitors: vec![[0, 2], [0, 7]],
        ..BoardOptions::default()
    };
    assert_eq!(
        options.for_changed_board(&from, &from).unwrap(),
        BoardOptions {
            vias_in_pads: vec![0, 3],
            capacitors: vec![[0, 2]],
            ..options.clone()
        }
    );

    // The order of everything is another one, one net is gone, and the first part moved.
    let mut to = from.clone();
    to.nets = vec![from.nets[1].clone(), from.nets[0].clone()];
    to.components.reverse();
    to.pads.reverse();
    for pad in &mut to.pads {
        pad.net = pad.net.map(|net| 1 - net);
        pad.component = pad.component.map(|part| 1 - part);
    }
    to.pads[3].position = Point::from_mm(4.0, 5.0);
    let moved = options.for_changed_board(&from, &to).unwrap();
    assert_eq!(moved.nets.nets(&to), [1]);
    assert_eq!(moved.connection, Some([3, 2]));
    assert_eq!(moved.movable.unwrap().nets.nets(&to), [1]);
    assert_eq!(moved.passes, [(0, pcb_autorouter::Pass::Fast)].into());
    assert_eq!(moved.vias_in_pads, [3, 0]);
    assert_eq!(moved.capacitors, [[3, 1]]);

    to.pads.pop();
    assert!(options.for_changed_board(&from, &to).is_err());
}

/// AR-DP-8, AR-LEN-5
#[test]
fn a_plan_names_the_nets_that_belong_together() {
    let mut board = blank(&["D_P", "D_N", "A", "B", "C"], 2);
    for (net, y) in [5.3, 4.7, 7.0, 8.0, 9.0].into_iter().enumerate() {
        for x in [2.0, 18.0] {
            board.pads.push(Pad {
                size: Size::new(mm(1.0), mm(0.3)),
                ..pad(net, x, y)
            });
        }
    }
    board.length_rules = vec![LengthRule {
        kind: LengthRuleKind::Matched,
        nets: vec![2, 3],
        tolerance: Some(mm(1.0)),
        enabled: true,
        ..LengthRule::default()
    }];
    let options = BoardOptions {
        pairs: Pairs::Coupled { gap: mm(0.2) },
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(plan.bonds(), [["D_P", "D_N"], ["A", "B"]]);
}

/// Made-up boards with every kind of pad: whatever `route_board` returns keeps its distances to holes and copper.
#[test]
fn random_holes_keep_their_distances() {
    let mut state = 0x9E37_79B9_7F4A_7C15_u64;
    let mut random = |from: f64, to: f64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        from + (state >> 11) as f64 / (1_u64 << 53) as f64 * (to - from)
    };
    let mut nets_done = 0;
    for round in 0..12 {
        let mut board = blank(&["GND", "A", "B", "C"], 2);
        for place in 0..18 {
            let x = 1.8 + f64::from(place % 6) * 3.2 + random(-0.4, 0.4);
            let y = 1.8 + f64::from(place / 6) * 3.2 + random(-0.4, 0.4);
            let net = random(0.0, 4.0) as usize;
            let mut pad = Pad {
                size: Size::new(mm(random(0.4, 1.4)), mm(random(0.4, 1.4))),
                rotation: random(0.0, 360.0),
                ..pad(net, x, y)
            };
            if place % 3 == 0 {
                let plated = random(0.0, 1.0) < 0.5;
                pad.kind = if plated {
                    PadKind::ThroughHole
                } else {
                    PadKind::NonPlated
                };
                pad.copper = Some(LayerSpan::THROUGH);
                pad.drill = Some(Drill {
                    offset: Point::from_mm(random(-0.6, 0.6), 0.0),
                    plated,
                    ..drill(random(0.3, 0.9))
                });
            }
            board.pads.push(pad);
        }
        let options = BoardOptions {
            max_ripups: 1,
            ..BoardOptions::default()
        };
        let pours = suggest_pours(&board);
        add_pours(&mut board, &pours, &options).unwrap();
        let routed = route_board(&mut board, &options).unwrap();
        nets_done += 4 - routed.open.len();
        for pad in &board.pads {
            let Some(drill) = pad.drill else { continue };
            let own = pad.net.filter(|_| pad.has_plated_hole());
            let hole = drill.center(pad.position, pad.rotation);
            let radius = drill.diameter as f64 / 2.0;
            for track in board
                .tracks
                .iter()
                .filter(|track| track.net != own || own.is_none())
            {
                // An unplated hole inside its own land has nothing to protect from its own net.
                if own.is_none() && track.net == pad.net {
                    continue;
                }
                let space = away(hole, line(track)) - radius - track.width as f64 / 2.0;
                assert!(
                    space >= 199_990.0,
                    "board {round}: {space} to a track at {hole:?}"
                );
            }
            for zone in board.zones.iter().filter(|zone| zone.net != own) {
                if own.is_none() && zone.net == pad.net {
                    continue;
                }
                for side in sides(&zone.fill) {
                    let space = away(hole, side) - radius;
                    assert!(
                        space >= 199_990.0,
                        "board {round}: {space} to a fill at {hole:?}"
                    );
                }
            }
        }
    }
    assert!(nets_done > 12, "{nets_done}");
}
