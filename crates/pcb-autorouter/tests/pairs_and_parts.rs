//! Gaps of pairs, kinds of parts, and a connection by the names of its pads (`specs/BOARD.md`).
#![cfg(feature = "board")]

mod demo;

use ecad_model::Point;
use ecad_model::board::{Board, Component, Net, Pad, PadShape};
use ecad_model::geometry::{Contour, Size, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{
    BoardOptions, NetSelect, NoConnection, OpenReason, PackageKind, Pairs, Plan, SizeProblem,
    route_board,
};
use pcb_autorouter::{Fanout, Request};

fn pad(net: usize, x: f64, y: f64) -> Pad {
    Pad {
        position: Point::from_mm(x, y),
        shape: PadShape::Rect,
        size: Size::new(mm(0.6), mm(0.2)),
        copper: Some(LayerSpan {
            from: Layer::TOP_COPPER,
            to: Layer::TOP_COPPER,
        }),
        net: Some(net),
        ..Pad::default()
    }
}

/// A pair in the class `Usb` and one in the class `Lan`, with their pads at the distance of their gaps.
fn pairs(gaps: [f64; 2]) -> Board {
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 20.0))],
        ..Board::default()
    };
    for ((class, y), gap) in [("Usb", 6.0), ("Lan", 14.0)].into_iter().zip(gaps) {
        for (half, side) in [("P", -0.5), ("N", 0.5)] {
            let net = board.nets.len();
            board.nets.push(Net {
                class: Some(class.into()),
                ..Net::new(format!("{class}_{half}"))
            });
            let y = y + side * (gap + 0.2);
            board.pads.extend([pad(net, 3.0, y), pad(net, 17.0, y)]);
        }
    }
    board
}

fn gaps(request: &Request) -> Vec<i64> {
    let pairs = request.differential_pairs.iter();
    pairs.map(|pair| pair.gap_nm).collect()
}

/// AR-BRD-11
#[test]
fn each_pair_has_the_gap_of_its_class_unless_one_is_given_for_all() {
    let mut board = pairs([0.2, 0.3]);
    let mut options = BoardOptions {
        class_gaps: [("Usb", mm(0.2)), ("L*", mm(0.3))]
            .map(|(class, gap)| (class.to_owned(), gap))
            .into(),
        pairs: Pairs::Coupled { gap: None },
        ..BoardOptions::default()
    };
    let plan = Plan::new(&board, &options).unwrap();
    assert_eq!(gaps(&plan.request), [mm(0.2), mm(0.3)]);
    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!(routed.open, []);
    // The longest tracks of the two halves keep the gap.
    for (halves, gap) in [([0, 1], 0.2), ([2, 3], 0.3)] {
        let [a, b] = halves.map(|net| {
            let own = routed.reply.tracks.iter();
            let own = own.filter(|track| track.net == board.nets[net].name);
            let longest = own.max_by_key(|track| (track.end[0] - track.start[0]).abs());
            longest.unwrap().start[1]
        });
        assert_eq!((a - b).abs(), mm(gap + 0.2));
    }

    options.pairs = Pairs::Coupled { gap: Some(mm(0.4)) };
    let plan = Plan::new(&pairs([0.2, 0.3]), &options).unwrap();
    assert_eq!(gaps(&plan.request), [mm(0.4); 2]);

    options.pairs = Pairs::Coupled { gap: None };
    options.class_gaps.remove("L*");
    let plan = Plan::new(&pairs([0.2, 0.3]), &options).unwrap();
    assert_eq!(gaps(&plan.request), [mm(0.2)]);
    let open: Vec<_> = plan.skipped.iter().map(|s| (s.net, &s.reason)).collect();
    assert_eq!(
        open,
        [(2, &OpenReason::NoPairGap), (3, &OpenReason::NoPairGap)]
    );
}

/// AR-BRD-45
#[test]
fn a_gap_off_the_grid_is_kept() {
    let mut board = pairs([0.1524, 0.1524]);
    let mut options = BoardOptions {
        nets: NetSelect::Class("Usb".into()),
        pairs: Pairs::Coupled { gap: Some(152_400) },
        ..BoardOptions::default()
    };
    options.rules.clearance = mm(0.15);
    let routed = route_board(&mut board, &options).unwrap();
    assert_eq!(routed.open, []);
    assert_eq!(routed.reply.differential_pairs.len(), 1);

    options.pairs = Pairs::Coupled { gap: Some(0) };
    let plan = Plan::new(&pairs([0.2, 0.3]), &options).unwrap();
    let problem = SizeProblem::Gap { gap: 0 };
    assert_eq!(plan.skipped[0].reason, OpenReason::Sizes { problem });
}

/// The two boards make the same job, apart from the names.
fn same_job(change: impl Fn(&mut Board), options: impl Fn(&mut BoardOptions)) -> bool {
    let plan = |board: &Board, options: &BoardOptions| Plan::new(board, options).unwrap().request;
    let (mut board, mut given) = (demo::board(), demo::options());
    let before = plan(&board, &given);
    change(&mut board);
    options(&mut given);
    plan(&board, &given) == before
}

/// AR-BRD-10, AR-BRD-46
#[test]
fn parts_are_told_by_their_pads_and_by_what_the_options_say() {
    let named = |from: &'static str, to: &'static str| {
        move |board: &mut Board| {
            for part in &mut board.components {
                if let Some(rest) = part.designator.strip_prefix(from) {
                    part.designator = format!("{to}{rest}");
                }
            }
        }
    };
    assert!(same_job(named("U", "IC"), |_| {}));
    assert!(same_job(named("U", "IC$"), |_| {}));
    assert!(same_job(named("U", "N"), |_| {}));
    assert!(same_job(named("C", "C$"), |_| {}));
    assert!(!same_job(named("U", "J"), |_| {}));

    // The second part is the grid array, the first one has no leads.
    let footprint =
        |part: usize| move |board: &mut Board| board.components[part].footprint = "X".into();
    let array = demo::board()
        .components
        .iter()
        .position(|part| part.footprint.starts_with("BGA"))
        .unwrap();
    assert!(same_job(footprint(array), |_| {}));
    assert!(!same_job(footprint(0), |_| {}));
    let leadless = |options: &mut BoardOptions| {
        options.packages.insert(0, PackageKind::Leadless);
    };
    assert!(same_job(footprint(0), leadless));

    let mut options = demo::options();
    options.packages.insert(array, PackageKind::Other);
    let request = Plan::new(&demo::board(), &options).unwrap().request;
    let ends = request
        .nets
        .iter()
        .flat_map(|net| net.groups.iter().flatten());
    let inner =
        |end: &pcb_autorouter::Terminal| matches!(end.fanout, Some(Fanout::BgaInterior { .. }));
    assert_eq!(ends.clone().filter(|end| inner(end)).count(), 0);
    assert_ne!(ends.count(), 0);
}

/// AR-BRD-19
#[test]
fn a_connection_can_be_given_by_the_names_of_two_pads() {
    let mut board = pairs([0.2, 0.3]);
    for designator in ["U1", "J1"] {
        board.components.push(Component {
            designator: designator.into(),
            ..Component::default()
        });
    }
    // J1 has two pads `1`, of which the second one is nearer.
    for (pad, (part, number)) in [(0, (0, "7")), (1, (1, "1")), (2, (0, "8")), (3, (1, "2"))] {
        board.pads[pad].component = Some(part);
        board.pads[pad].number = number.into();
    }
    let mut near = pad(0, 9.0, 6.0);
    (near.component, near.number) = (Some(1), "1".into());
    board.pads.push(near);

    let mut options = BoardOptions::default();
    assert_eq!(options.connect(&board, "U1.7", "J1.1"), Ok(0));
    assert_eq!(options.connection, Some([0, 8]));
    assert_eq!(options.nets, NetSelect::Nets(vec![0]));
    let set = options;
    let mut options = BoardOptions::default();
    assert_eq!(
        options.connect_pads(&board, &[99, 0], &[0, 1, 99, 8]),
        Some(0)
    );
    assert_eq!(options, set);
    for (from, to, words) in [
        ("U1", "J1.1", "a part and a number"),
        ("U9.1", "J1.1", "no part U9"),
        ("U1.7", "J1.9", "no pad J1.9"),
        ("U1.7", "J1.2", "not two pads of one net"),
        ("U1.7", "U1.7", "not two pads of one net"),
    ] {
        let error: NoConnection = options.connect(&board, from, to).unwrap_err();
        assert!(error.to_string().contains(words), "{error}");
        assert_eq!(options, set);
    }

    // Even two matching numbers are not a net when the net has disappeared.
    board.pads[0].net = Some(usize::MAX);
    board.pads[8].net = Some(usize::MAX);
    assert_eq!(options.connect_pads(&board, &[0], &[8, 99]), None);
    assert!(matches!(
        options.connect(&board, "U1.7", "J1.1"),
        Err(NoConnection::NotOneNet { .. })
    ));
    assert_eq!(options, set);
}
