//! The choice of nets as data, and the options that follow from it (`specs/BOARD.md`).
#![cfg(feature = "board")]

use ecad_model::Point;
use ecad_model::board::{Board, Component, Net, Pad};
use ecad_model::geometry::{Contour, Size, mm};
use pcb_autorouter::board::{
    BoardOptions, NetKind, NetRule, NetSelect, Pairs, Plan, Unmatched, UnmatchedIn, UnmatchedKind,
    route_board,
};

/// Two nets of class `Bus` between U1 and U2, and one without a class.
fn board() -> Board {
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 20.0))],
        ..Board::default()
    };
    for (part, x) in [("U1", 3.0), ("U2", 17.0)] {
        board.components.push(Component {
            designator: part.to_owned(),
            position: Point::from_mm(x, 10.0),
            ..Component::default()
        });
    }
    for (net, (name, class)) in [
        ("DATA_0", Some("Bus")),
        ("DATA_1", Some("Bus")),
        ("LED", None),
    ]
    .into_iter()
    .enumerate()
    {
        board.nets.push(Net {
            class: class.map(str::to_owned),
            ..Net::new(name)
        });
        for (part, x) in [3.0, 17.0].into_iter().enumerate() {
            board.pads.push(Pad {
                position: Point::from_mm(x, 5.0 + 5.0 * net as f64),
                size: Size::new(mm(1.0), mm(1.0)),
                net: Some(net),
                component: Some(part),
                ..Pad::default()
            });
        }
    }
    board
}

/// AR-BRD-36
#[test]
fn a_choice_names_the_patterns_that_fit_nothing() {
    let choice = NetSelect::Every(vec![
        NetSelect::names(["DATA_*", "CLK"]),
        NetSelect::Class("Bus".into()),
        NetSelect::Class("Fast*".into()),
        NetSelect::Component("U?".into()),
        NetSelect::Component("R9".into()),
    ])
    .except(NetSelect::Any(vec![
        NetSelect::Name("RST".into()),
        NetSelect::Kind(NetKind::Ground),
    ]));
    let wrong = choice.unmatched(&board());
    let expected = [
        (UnmatchedKind::Name, "CLK"),
        (UnmatchedKind::Class, "Fast*"),
        (UnmatchedKind::Component, "R9"),
        (UnmatchedKind::Name, "RST"),
    ];
    let expected = expected.map(|(what, name)| Unmatched {
        what,
        within: UnmatchedIn::Nets,
        name: name.to_owned(),
    });
    assert_eq!(wrong, expected);
    let texts: Vec<String> = wrong.iter().map(ToString::to_string).collect();
    assert_eq!(
        texts,
        [
            "no net is called CLK",
            "no net is in the class Fast*",
            "no net is on the part R9",
            "no net is called RST",
        ]
    );
    assert_eq!(NetSelect::prefix("DATA_").unmatched(&board()), []);
}

/// AR-BRD-37
#[test]
fn a_choice_can_be_written_as_json() {
    let text =
        r#"{"every":[{"any":[{"name":"DATA_*"},{"kind":"fast"}]},{"not":{"component":"U3"}}]}"#;
    let choice: NetSelect = serde_json::from_str(text).unwrap();
    assert_eq!(choice.nets(&board()), [0, 1]);
    assert_eq!(serde_json::to_string(&choice).unwrap(), text);
    assert_eq!(
        serde_json::from_str::<NetSelect>(r#""all""#).unwrap(),
        NetSelect::All
    );
    let kinds: Vec<NetKind> =
        serde_json::from_str(r#"["ground","supply","pair","fast","signal"]"#).unwrap();
    assert_eq!(
        kinds,
        [
            NetKind::Ground,
            NetKind::Supply,
            NetKind::Pair,
            NetKind::Fast,
            NetKind::Signal
        ]
    );
    // The message names what is wrong.
    let error = serde_json::from_str::<NetSelect>(r#"{"nmae":"DATA_*"}"#).unwrap_err();
    assert!(error.to_string().contains("nmae"), "{error}");
}

/// AR-BRD-38
#[test]
fn a_width_for_all_nets_wins_over_those_of_classes_and_nets() {
    let own = |width| NetRule {
        track_width: width,
        ..NetRule::default()
    };
    let mut options = BoardOptions {
        class_rules: [("Bus".to_owned(), own(150_000))].into(),
        net_rules: [("DATA_1".to_owned(), own(100_000))].into(),
        ..BoardOptions::default()
    };
    options.set_width(300_000);
    let plan = Plan::new(&board(), &options).unwrap();
    let widths: Vec<i64> = plan.request.nets.iter().map(|net| net.width_nm).collect();
    assert_eq!(widths, [300_000; 3]);
}

/// AR-BRD-42
#[test]
fn sizes_are_found_by_the_words_that_choose_the_net() {
    let own = |width| NetRule {
        track_width: width,
        ..NetRule::default()
    };
    let mut board = board();
    board.nets[0].name = "/bus/SDA".into();
    board.nets[2].classes = ["Slow", "Wide"].map(Into::into).into();
    let mut options = BoardOptions {
        nets: NetSelect::Any(vec![
            NetSelect::names(["SDA"]),
            NetSelect::Class("W*".into()),
        ]),
        net_rules: [("SDA".to_owned(), own(500_000)), ("S*".to_owned(), own(1))].into(),
        class_rules: [("Wide".to_owned(), own(300_000))].into(),
        ..BoardOptions::default()
    };
    let routed = route_board(&mut board.clone(), &options).unwrap();
    let mut widths: Vec<_> = (routed.reply.tracks.iter())
        .map(|track| (track.net.as_str(), track.width_nm))
        .collect();
    widths.dedup();
    assert_eq!(widths, [("LED", 300_000), ("/bus/SDA", 500_000)]);
    assert_eq!((routed.open.len(), routed.unmatched), (0, vec![]));

    // The whole name comes first, and of two patterns the longer one.
    options.nets = NetSelect::All;
    options.net_rules = [
        ("*", 1),
        ("SD?", 100_000),
        ("/bus/SDA", 200_000),
        ("SDA", 2),
    ]
    .map(|(name, width)| (name.to_owned(), own(width)))
    .into();
    let widths = |options: &BoardOptions| -> Vec<i64> {
        let plan = Plan::new(&board, options).unwrap();
        plan.request.nets.iter().map(|net| net.width_nm).collect()
    };
    assert_eq!(widths(&options), [200_000, 1, 1]);
    options.net_rules.remove("/bus/SDA");
    assert_eq!(widths(&options), [2, 1, 1]);
    options.net_rules.remove("SDA");
    assert_eq!(widths(&options), [100_000, 1, 1]);
}

/// AR-BRD-42
#[test]
fn a_name_in_the_options_that_no_net_has_is_told() {
    let options = BoardOptions {
        nets: NetSelect::names(["DATA_0", "SDAX"]),
        net_rules: [("SDAY".to_owned(), NetRule::default())].into(),
        class_rules: [("Bsu".to_owned(), NetRule::default())].into(),
        class_order: vec!["Bus".into(), "Clocks".into()],
        ..BoardOptions::default()
    };
    let expected = [
        (UnmatchedIn::Nets, "no net is called SDAX"),
        (UnmatchedIn::NetRules, "no net is called SDAY"),
        (UnmatchedIn::ClassRules, "no net is in the class Bsu"),
        (UnmatchedIn::ClassOrder, "no net is in the class Clocks"),
    ];
    let expected = expected.map(|(within, text)| (within, text.to_owned()));
    let told = |found: &[Unmatched]| -> Vec<_> {
        let found = found.iter();
        found.map(|one| (one.within, one.to_string())).collect()
    };
    let plan = Plan::new(&board(), &options).unwrap();
    assert_eq!(told(&plan.unmatched), expected);
    let routed = route_board(&mut board(), &options).unwrap();
    assert_eq!(told(&routed.unmatched), expected);
}

/// AR-BRD-43
#[test]
fn sizes_that_no_copper_can_have_leave_open_only_their_own_nets() {
    let default = NetRule::default();
    let same = NetRule {
        via_drill: default.via_diameter,
        ..default
    };
    let none = NetRule {
        via_drill: 0,
        via_diameter: 0,
        ..default
    };
    let with = |rule| BoardOptions {
        class_rules: [("Bus".to_owned(), rule)].into(),
        ..BoardOptions::default()
    };
    for (rule, words) in [
        (same, "via"),
        (none, "via"),
        (
            NetRule {
                track_width: 0,
                ..default
            },
            "track width",
        ),
        (
            NetRule {
                clearance: -1,
                ..default
            },
            "clearance",
        ),
    ] {
        let plan = Plan::new(&board(), &with(rule)).unwrap();
        assert_eq!(plan.skipped.len(), 2, "{rule:?}");
        assert!(
            plan.skipped[0].reason.to_string().contains(words),
            "{:?}",
            plan.skipped
        );
        let mut board = board();
        let routed = route_board(&mut board, &with(rule)).unwrap();
        assert_eq!(routed.open, plan.skipped);
        assert_ne!(board.tracks, []);
        assert!(board.tracks.iter().all(|track| track.net == Some(2)));
    }

    // Nothing gets a via on a board with one layer.
    let mut single = board();
    single.copper_layer_count = 1;
    let plan = Plan::new(&single, &with(none)).unwrap();
    assert_eq!((plan.skipped, plan.request.nets.len()), (vec![], 3));
}

/// AR-BRD-47
#[test]
fn options_are_read_from_the_fields_that_are_there() {
    let read = serde_json::from_str::<BoardOptions>;
    assert_eq!(read("{}").unwrap(), BoardOptions::default());
    let options = read(
        r#"{"nets": {"name": "D*"}, "kinds": {"3": "ground"}, "pairs": {"coupled": {}},
            "net_rules": {"CLK": {"track_width": 300000}}, "pours": {"thermal": null}}"#,
    )
    .unwrap();
    assert_eq!(options.nets, NetSelect::prefix("D"));
    assert_eq!(options.kinds[&3], NetKind::Ground);
    assert_eq!(options.pairs, Pairs::Coupled { gap: None });
    let clock = options.net_rules["CLK"];
    assert_eq!(clock.track_width, 300_000);
    assert_eq!(clock.clearance, NetRule::default().clearance);
    assert_eq!(options.pours.thermal, None);
    assert_eq!(options.pours.min_width, 200_000);
    let text = serde_json::to_string(&options).unwrap();
    assert_eq!(read(&text).unwrap(), options);
    let error = read(r#"{"gird": 100000}"#).unwrap_err().to_string();
    assert!(error.contains("gird"), "{error}");
}
