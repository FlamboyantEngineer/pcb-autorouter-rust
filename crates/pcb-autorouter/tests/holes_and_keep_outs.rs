//! What holes and keep-outs keep away, pads of several shapes, and pours that touch (`specs/BOARD.md`, `specs/POURS.md`).
#![cfg(feature = "board")]

use ecad_model::Point;
use ecad_model::board::*;
use ecad_model::geometry::{Contour, Polygon, Shape, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::*;
use pcb_autorouter::route;

const TOP: LayerSpan = LayerSpan {
    from: Layer::TOP_COPPER,
    to: Layer::TOP_COPPER,
};

fn blank(nets: &[&str], width: f64, layers: u8) -> Board {
    let net = |name: &&str| Net::new(*name);
    Board {
        copper_layer_count: layers,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(width, 10.0))],
        nets: nets.iter().map(net).collect(),
        ..Board::default()
    }
}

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

fn zone(net: Option<usize>, layer: Layer, x: [f64; 2]) -> Zone {
    Zone {
        settings: None,
        layer,
        net,
        outline: Contour::rect(Point::from_mm(x[0], 0.3), Point::from_mm(x[1], 9.7)),
        holes: Vec::new(),
        fill: Vec::new(),
        priority: 0,
        keepout: None,
        component: None,
        name: None,
        id: None,
    }
}

/// Routes a board and puts the copper on it. Returns the number of open nets.
fn finish(board: &mut Board) -> usize {
    finish_with(board, &BoardOptions::default())
}

fn finish_with(board: &mut Board, options: &BoardOptions) -> usize {
    let plan = Plan::new(board, options).unwrap();
    let reply = route(&plan.request).unwrap();
    plan.apply(board, &reply);
    reply.unresolved.len()
}

/// The least distance between a point and the edge of a track.
fn distance(board: &Board, x: f64, y: f64) -> f64 {
    let of = |track: &Track| {
        let Shape::Line { start, end } = &track.shape else {
            panic!("the router lays straight tracks")
        };
        let [ax, ay, bx, by] = [start.x, start.y, end.x, end.y].map(|n| n as f64 / 1e6);
        let (dx, dy) = (bx - ax, by - ay);
        let along = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy);
        let along = along.clamp(0.0, 1.0);
        (x - ax - along * dx).hypot(y - ay - along * dy) - track.width as f64 / 2e6
    };
    board.tracks.iter().map(of).fold(f64::INFINITY, f64::min)
}

#[test]
fn ar_brd_39_copper_keeps_its_distance_to_the_wall_of_a_hole_without_copper() {
    for (least, gap) in [(0, 0.225), (250_000, 0.25)] {
        let mut board = blank(&["A"], 20.0, 2);
        board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
        board.pads.push(Pad {
            kind: PadKind::NonPlated,
            shape: PadShape::Circle,
            size: Size::new(mm(0.95), mm(0.95)),
            copper: None,
            drill: Some(Drill {
                diameter: mm(0.95),
                plated: false,
                ..Drill::default()
            }),
            net: None,
            ..pad(0, 10.0, 5.0)
        });
        let options = BoardOptions {
            hole_to_copper: least,
            ..BoardOptions::default()
        };
        assert_eq!(finish_with(&mut board, &options), 0);
        let found = distance(&board, 10.0, 5.0) - 0.475;
        assert!(found >= gap - 1e-6, "{found} mm, {gap} asked");
        // The next line of the grid would be 0.1 mm further.
        assert!(found < gap + 0.1, "{found} mm, {gap} asked");
    }
}

#[test]
fn ar_brd_39_a_pad_and_a_via_with_a_narrow_ring_ask_for_more_room() {
    let mut board = blank(&["A"], 20.0, 2);
    board.pads = vec![Pad {
        kind: PadKind::ThroughHole,
        shape: PadShape::Circle,
        size: Size::new(mm(0.7), mm(0.7)),
        copper: Some(LayerSpan::THROUGH),
        drill: Some(Drill {
            diameter: mm(0.6),
            plated: true,
            ..Drill::default()
        }),
        ..pad(0, 5.0, 5.0)
    }];
    board.vias = vec![Via {
        position: Point::from_mm(10.0, 5.0),
        diameter: mm(0.4),
        drill: mm(0.3),
        span: LayerSpan::THROUGH,
        net: Some(0),
        mask: [ViaMask::Covered; 2],
        layer_diameters: Vec::new(),
        protection: ViaProtection::default(),
        component: None,
        id: None,
    }];
    let clearance = |least: i64| {
        let options = BoardOptions {
            hole_to_copper: least,
            ..BoardOptions::default()
        };
        let request = Plan::new(&board, &options).unwrap().request;
        let of = |id: &str| {
            let mut items = request.obstacles.iter();
            let item = items.find(|item| item.item_id.as_deref() == Some(id));
            item.unwrap().clearance_nm
        };
        ["pad:0", "via:0"].map(of)
    };
    assert_eq!(clearance(0), [200_000; 2]);
    // The ring is 0.05 mm wide.
    for found in clearance(300_000) {
        assert!((249_000..=251_000).contains(&found), "{found}");
    }
}

fn keep_out(layer: Layer, x: [f64; 2], tracks: bool, vias: bool) -> Zone {
    Zone {
        keepout: Some(KeepOut {
            tracks,
            vias,
            ..KeepOut::NONE
        }),
        ..zone(None, layer, x)
    }
}

#[test]
fn ar_brd_5_a_track_crosses_a_keep_out_for_vias() {
    let mut board = blank(&["A"], 20.0, 2);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    board.zones = [Layer::TOP_COPPER, Layer::BOTTOM_COPPER]
        .map(|layer| keep_out(layer, [0.0, 20.0], false, true))
        .to_vec();
    assert_eq!(finish(&mut board), 0);
    assert_eq!(board.vias.len(), 0);
}

#[test]
fn ar_brd_5_a_via_stands_in_a_keep_out_for_tracks() {
    let mut board = blank(&["A", "B"], 20.0, 4);
    board.pads = vec![pad(0, 2.0, 5.0), pad(0, 18.0, 5.0)];
    let mut fixed = zone(Some(1), Layer::TOP_COPPER, [9.0, 11.0]);
    fixed.outline = Contour::rect(Point::from_mm(9.0, 0.0), Point::from_mm(11.0, 10.0));
    fixed.fill = vec![Polygon::simple(fixed.outline.clone())];
    for (tracks, vias, open) in [(true, false, 0), (true, true, 1)] {
        let mut board = board.clone();
        let mut area = keep_out(Layer::BOTTOM_COPPER, [0.0, 20.0], tracks, vias);
        area.outline = Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0));
        board.zones = vec![fixed.clone(), area];
        assert_eq!(finish(&mut board), open, "vias {vias}");
        let bottom = |track: &Track| track.layer == Layer::BOTTOM_COPPER;
        assert!(!board.tracks.iter().any(bottom));
        assert_eq!(board.vias.len(), if open == 0 { 2 } else { 0 });
    }
}

#[test]
fn ar_brd_40_a_track_ends_on_each_part_of_a_pad() {
    let part = |x: f64| {
        let corners = [
            Point::from_mm(x - 0.33, 4.73),
            Point::from_mm(x + 0.33, 5.33),
        ];
        Polygon::simple(Contour::rect(corners[0], corners[1]))
    };
    let mut board = blank(&["A"], 20.0, 2);
    // Two pieces that overlap, neither with its middle on the grid.
    let polygons = [-0.22, 0.27].map(|x| {
        let mut part = part(x);
        part.outline.translate(Point::from_mm(0.0, -5.03));
        part
    });
    board.pads = vec![
        Pad {
            shape: PadShape::Custom {
                polygons: polygons.to_vec(),
            },
            size: Size::new(0, 0),
            ..pad(0, 3.03, 5.03)
        },
        pad(0, 17.0, 5.0),
    ];
    let request = Plan::new(&board, &BoardOptions::default()).unwrap().request;
    let contacts = request
        .obstacles
        .iter()
        .filter(|item| item.pad_id.as_deref() == Some("pad:0"))
        .map(|item| item.pad_contact.as_ref().unwrap().len());
    assert_eq!(contacts.collect::<Vec<_>>(), [4, 4]);
    assert_eq!(finish(&mut board), 0);
}

#[test]
fn ar_pr_9_a_pour_can_reach_a_pad_through_the_pour_beside_it() {
    let mut board = blank(&["GND", "A"], 30.0, 2);
    board.pads = vec![pad(0, 3.0, 5.0), pad(0, 15.0, 8.5), pad(0, 27.0, 5.0)];
    // A pocket around the pad in the middle, and one with nothing of the net in it.
    let pocket = |x: [f64; 2], y: [f64; 2]| {
        [
            track(1, [x[0], y[0]], [x[0], y[1]]),
            track(1, [x[0], y[1]], [x[1], y[1]]),
            track(1, [x[1], y[1]], [x[1], y[0]]),
        ]
    };
    board.tracks.extend(pocket([12.0, 18.0], [9.9, 7.0]));
    board.tracks.extend(pocket([13.0, 17.0], [0.1, 3.0]));
    board.zones = [[0.3, 10.5], [9.5, 20.5], [19.5, 29.7]]
        .map(|x| zone(Some(0), Layer::TOP_COPPER, x))
        .to_vec();
    let options = BoardOptions::default();
    fill_pours(&mut board, &options).unwrap();
    // The pour in the middle joins the other two. Its pad in the pocket is by itself.
    let parts: Vec<_> = board.zones.iter().map(|zone| zone.fill.len()).collect();
    assert_eq!(parts, [1, 2, 1]);
    let plan = Plan::new(&board, &options).unwrap();
    let ground = plan.request.nets.iter().find(|net| net.name == "GND");
    assert_eq!(ground.unwrap().groups.len(), 2);
}

#[test]
fn ar_brd_41_pads_of_a_narrow_row_leave_it_when_they_are_off_the_grid() {
    let names = ["N0", "N1", "N2", "N3"];
    let mut board = blank(&names, 20.0, 1);
    for net in 0..names.len() {
        let x = 8.05 + 0.4 * net as f64;
        board.pads.push(Pad {
            size: Size::new(mm(0.2), mm(0.8)),
            ..pad(net, x, 3.0)
        });
        board.pads.push(pad(net, 3.0 + 4.0 * net as f64, 8.0));
    }
    let mut options = BoardOptions::default();
    options.rules.track_width = mm(0.15);
    assert_eq!(finish_with(&mut board, &options), 0);
}

#[test]
fn ar_brd_1_a_cut_out_that_crosses_the_edge_is_kept_out() {
    let mut board = blank(&["A"], 20.0, 1);
    board.pads = vec![pad(0, 2.0, 8.0), pad(0, 18.0, 8.0)];
    let slot = |from: f64| Contour::rect(Point::from_mm(8.0, from), Point::from_mm(12.0, 60.0));
    board.cutouts = vec![slot(6.0)];
    assert_eq!(finish(&mut board), 0);
    // The nearest point of the slot is its lower edge, at the edge clearance.
    assert!(distance(&board, 10.0, 6.0) >= 0.3 - 1e-6);
    board.tracks.clear();
    board.cutouts = vec![slot(-20.0)];
    assert_eq!(finish(&mut board), 1);
    board.zones = vec![zone(Some(0), Layer::TOP_COPPER, [0.3, 19.7])];
    fill_pours(&mut board, &BoardOptions::default()).unwrap();
    let points = board.zones[0]
        .fill
        .iter()
        .flat_map(|part| part.outline.flatten(1.0));
    assert!(
        points
            .into_iter()
            .all(|at| at.x < mm(7.8) || at.x > mm(12.2))
    );
}
