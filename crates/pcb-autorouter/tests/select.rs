//! The choice of nets as data, and the options that follow from it (`specs/BOARD.md`).
#![cfg(feature = "board")]

use ecad_model::Point;
use ecad_model::board::{Board, Component, Net, Pad};
use ecad_model::geometry::{Contour, Size, mm};
use pcb_autorouter::board::{
    BoardOptions, NetKind, NetRule, NetSelect, Plan, Unmatched, UnmatchedKind,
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
