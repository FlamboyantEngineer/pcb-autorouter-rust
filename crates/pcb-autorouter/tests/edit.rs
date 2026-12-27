//! Routes as changes for a board that changes meanwhile (`specs/BOARD.md`).
#![cfg(feature = "edit")]

use std::collections::BTreeSet;
use std::convert::Infallible;

use ecad_edit::{
    Access, Applied, ApplyError, BoardIds, Change, Conflict, Options, Reason, Report, Rules,
    Snapshot, Target, merge, preview, run,
};
use ecad_model::Point;
use ecad_model::board::{
    Board, BoardText, LengthRule, LengthRuleKind, Net, Pad, PadShape, TextFrame, TextRole, Track,
};
use ecad_model::geometry::{Contour, HAlign, Shape, Size, Text, TextStyle, VAlign, mm};
use ecad_model::layer::{Layer, LayerSpan};
use pcb_autorouter::board::{Autoroute, BoardOptions, Pour, add_pours, fill_pours};

/// A board in memory. `check` gives the errors of its tool.
struct Memory {
    board: Snapshot,
    check: fn(&Snapshot) -> Option<Vec<String>>,
}

impl Target for Memory {
    type Error = Infallible;

    fn access(&self) -> Access {
        Access::default()
    }

    fn read(&mut self) -> Result<Snapshot, Infallible> {
        Ok(self.board.clone())
    }

    fn apply(
        &mut self,
        _: &str,
        _: &Snapshot,
        changes: &[Change],
    ) -> Result<Applied, ApplyError<Infallible>> {
        self.board = self.board.with(changes).unwrap();
        let board = &self.board.board;
        let ids =
            |kind: &str, count: usize| (0..count).map(|i| Some(format!("{kind}{i}"))).collect();
        self.board.ids.tracks = ids("track", board.tracks.len());
        self.board.ids.vias = ids("via", board.vias.len());
        // New items are at the end of their lists.
        let count = |kind: fn(&Change) -> bool| changes.iter().filter(|c| kind(c)).count();
        let tracks = count(|c| matches!(c, Change::AddTrack { .. }));
        let vias = count(|c| matches!(c, Change::AddVia { .. }));
        let ids = &self.board.ids;
        let (mut track, mut via) = (ids.tracks.len() - tracks, ids.vias.len() - vias);
        let next = |list: &[Option<String>], at: &mut usize| {
            *at += 1;
            list[*at - 1].clone().unwrap()
        };
        let added = changes.iter().filter_map(|change| match change {
            Change::AddTrack { .. } => Some(next(&ids.tracks, &mut track)),
            Change::AddVia { .. } => Some(next(&ids.vias, &mut via)),
            _ => None,
        });
        Ok(Applied {
            added: added.collect(),
            diagnostics: Vec::new(),
        })
    }

    fn errors(&mut self) -> Result<Option<Vec<String>>, Infallible> {
        Ok((self.check)(&self.board))
    }
}

fn pad(net: usize, x: f64, y: f64, layer: Layer) -> Pad {
    Pad {
        position: Point::from_mm(x, y),
        shape: PadShape::Rect,
        size: Size::new(mm(1.0), mm(0.6)),
        copper: Some(LayerSpan {
            from: layer,
            to: layer,
        }),
        net: Some(net),
        ..Pad::default()
    }
}

/// A ground pour on top joins two pads. A has to cross it on one layer. Two more ground pads, on the bottom, are
/// open.
fn board() -> Snapshot {
    let net = Net::new;
    let (top, bottom) = (Layer::TOP_COPPER, Layer::BOTTOM_COPPER);
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0))],
        nets: vec![net("GND"), net("A")],
        pads: vec![
            pad(0, 5.0, 5.0, top),
            pad(0, 15.0, 5.0, top),
            pad(1, 10.0, 0.7, top),
            pad(1, 10.0, 9.3, top),
            pad(0, 2.0, 2.0, bottom),
            pad(0, 2.0, 8.0, bottom),
        ],
        length_rules: vec![LengthRule {
            kind: LengthRuleKind::Length,
            nets: vec![1],
            max: Some(mm(12.0)),
            enabled: true,
            ..LengthRule::default()
        }],
        ..Board::default()
    };
    let options = BoardOptions::default();
    add_pours(&mut board, &[Pour::plane(top, 0)], &options).unwrap();
    fill_pours(&mut board, &options).unwrap();
    Snapshot::new(board, BoardIds::default(), Rules::default())
}

fn only_a() -> BoardOptions {
    BoardOptions {
        nets: vec![1].into(),
        ..BoardOptions::default()
    }
}

fn conflict(net: &str) -> Conflict {
    Conflict {
        changes: Vec::new(),
        net: Some(net.to_owned()),
        component: None,
        component_id: None,
        reason: Reason::NetChanged,
    }
}

/// The ground pads that hang together, by index, on the board with these changes.
fn ground(on: &Snapshot, changes: &[Change]) -> Vec<BTreeSet<usize>> {
    let mut board = on.with(changes).unwrap().board;
    let options = BoardOptions {
        nets: vec![0].into(),
        ..BoardOptions::default()
    };
    fill_pours(&mut board, &options).unwrap();
    let plan = pcb_autorouter::board::Plan::new(&board, &options).unwrap();
    let groups = plan.request.nets.iter().flat_map(|net| &net.groups);
    let pads = groups.map(|group| {
        let pads = group.iter().filter_map(|end| end.pad_id.as_deref());
        pads.filter_map(|id| id.strip_prefix("pad:")?.parse().ok())
            .collect::<BTreeSet<usize>>()
    });
    let mut pads: Vec<_> = pads.filter(|pads| !pads.is_empty()).collect();
    pads.sort();
    pads
}

fn sets(sets: &[&[usize]]) -> Vec<BTreeSet<usize>> {
    sets.iter()
        .map(|set| set.iter().copied().collect())
        .collect()
}

/// AR-CHK-4
#[test]
fn a_cut_pour_is_joined_again_and_the_open_connections_of_its_net_stay_open() {
    let start = board();
    assert_eq!(ground(&start, &[]), sets(&[&[0, 1], &[4], &[5]]));
    let mut router = Autoroute::new(only_a());
    let changes = router.route(&start).unwrap();
    assert_eq!(router.mended, ["GND".to_owned()].into());
    assert_eq!(ground(&start, &changes), sets(&[&[0, 1], &[4], &[5]]));
}

/// AR-BRD-26
#[test]
fn a_conflict_on_a_net_that_was_not_chosen_only_mends_it() {
    let start = board();
    let mut router = Autoroute::new(only_a());
    let changes = router.route(&start).unwrap();
    // What the merge leaves out for a conflict on the ground.
    let owner = |change: &Change| match change {
        Change::AddTrack { net, .. } | Change::AddVia { net, .. } => net.clone(),
        _ => None,
    };
    let (mend, rest): (Vec<_>, Vec<_>) = changes
        .into_iter()
        .partition(|change| owner(change).as_deref() == Some("GND"));
    assert!(!mend.is_empty() && !rest.is_empty());
    let now = start.with(&rest).unwrap();
    assert_eq!(ground(&now, &[]), sets(&[&[0], &[1], &[4], &[5]]));

    let again = router.again(&now, &[conflict("GND")]);
    assert_eq!(router.errors, []);
    assert_eq!(ground(&now, &again), sets(&[&[0, 1], &[4], &[5]]));
    assert!(again.iter().all(|c| owner(c).as_deref() == Some("GND")));
    assert_eq!(router.mended, ["GND".to_owned()].into());
    assert!(router.open.is_empty());

    // Nothing of it was parted by the new copper.
    assert_eq!(router.again(&start, &[conflict("GND")]), []);
    assert!(router.mended.is_empty());
}

fn open_after(
    check: fn(&Snapshot) -> Option<Vec<String>>,
    rounds: usize,
    meanwhile: impl FnOnce(&mut Board),
) -> (Autoroute, Report, Snapshot) {
    let start = board();
    let mut router = Autoroute::new(only_a());
    let changes = router.route(&start).unwrap();
    assert!(router.open.is_empty());
    let mut target = Memory {
        board: start.clone(),
        check,
    };
    meanwhile(&mut target.board.board);
    let options = Options {
        rounds,
        ..router.edit_options("Route")
    };
    let report = run(&mut target, &start, changes, &options, |now, conflicts| {
        router.again(now, conflicts)
    });
    let report = report.unwrap();
    router.settle(&report.conflicts, report.taken_back);
    (router, report, target.board)
}

fn wall(board: &mut Board) {
    board.tracks.push(Track {
        layer: Layer::TOP_COPPER,
        width: mm(0.2),
        shape: Shape::Line {
            start: Point::from_mm(8.0, 5.0),
            end: Point::from_mm(12.0, 5.0),
        },
        net: None,
        component: None,
        id: None,
    });
}

/// AR-BRD-35
#[test]
fn a_net_whose_copper_was_taken_back_is_open() {
    let (router, report, _) = open_after(
        |now| Some(vec!["too narrow".to_owned(); now.board.tracks.len()]),
        3,
        |_| {},
    );
    assert!(report.taken_back, "{report:?}");
    assert_eq!(router.open.keys().collect::<Vec<_>>(), ["A"]);
    assert!(
        router.open["A"].to_string().contains("taken back"),
        "{:?}",
        router.open
    );
    assert!(router.mended.is_empty());
}

/// AR-BRD-35
#[test]
fn a_net_whose_copper_was_left_out_is_open_with_the_reason() {
    let (router, report, _) = open_after(|_| None, 0, wall);
    assert!(
        report
            .conflicts
            .iter()
            .any(|c| c.net.as_deref() == Some("A"))
    );
    assert_eq!(router.open.keys().collect::<Vec<_>>(), ["A"]);
    assert!(
        router.open["A"].to_string().contains("in the way"),
        "{:?}",
        router.open
    );
    // With all copper on the board, nothing is.
    let (router, report, now) = open_after(|_| None, 3, |_| {});
    assert_eq!(report.conflicts, []);
    assert!(router.open.is_empty() && router.mended.contains("GND"));
    assert_eq!(ground(&now, &[]), sets(&[&[0, 1], &[4], &[5]]));
}

/// AR-BRD-35
#[test]
fn a_preview_routes_again_and_says_what_the_run_will() {
    for rounds in [0, 3] {
        let start = board();
        let mut router = Autoroute::new(only_a());
        let changes = router.route(&start).unwrap();
        let mut target = Memory {
            board: start.clone(),
            check: |_| None,
        };
        wall(&mut target.board.board);
        let before = target.board.clone();
        let options = Options {
            rounds,
            ..router.edit_options("Route")
        };
        let planned = preview(&mut target, &start, changes, &options, |now, conflicts| {
            router.again(now, conflicts)
        });
        let planned = planned.unwrap();
        router.settle(&planned.conflicts, planned.taken_back);
        assert_eq!(target.board, before);

        let (done, report, _) = open_after(|_| None, rounds, wall);
        assert_eq!(planned.applied, report.applied);
        assert_eq!(planned.conflicts, report.conflicts);
        assert_eq!(router.open, done.open);
        assert_eq!(router.mended, done.mended);
        assert_eq!(router.open.contains_key("A"), rounds == 0);
    }
}

/// AR-BRD-2
#[test]
fn a_text_in_a_frame_is_in_the_way_where_it_is_drawn() {
    let mut start = board();
    start.board.zones.clear();
    // Drawn in the middle of its frame, across the straight way of A. The anchor is the corner of the frame.
    start.board.texts.push(BoardText {
        layer: Layer::TOP_COPPER,
        text: Text {
            position: Point::from_mm(6.0, 4.0),
            text: "X".to_owned(),
            style: TextStyle {
                height: mm(2.0),
                ..TextStyle::default()
            },
            visible: true,
            rotation: 0.0,
        },
        frame: Some(TextFrame {
            size: Size::new(mm(8.0), mm(2.0)),
            horizontal: HAlign::Center,
            vertical: VAlign::Middle,
            border: 0,
        }),
        role: TextRole::Plain,
        component: None,
        knockout: false,
        id: None,
    });
    let mut router = Autoroute::new(only_a());
    let changes = router.route(&start).unwrap();
    assert!(router.open.is_empty(), "{:?}", router.open);
    let blank = {
        let mut blank = start.clone();
        blank.board.texts.clear();
        blank
    };
    // Planned without the text, it goes through it.
    let through = Autoroute::new(only_a()).route(&blank).unwrap();
    assert_ne!(merge(&blank, &start, &through).conflicts, []);
    // Planned with it, it fits also on a board where nothing is allowed from the start.
    assert_eq!(merge(&blank, &start, &changes).conflicts, []);
}

/// AR-BRD-35
#[test]
fn a_net_that_someone_else_completed_is_not_open() {
    let start = board();
    let mut router = Autoroute::new(only_a());
    let changes = router.route(&start).unwrap();
    let mut target = Memory {
        board: start.with(&changes).unwrap(),
        check: |_| None,
    };
    let via = Change::AddVia {
        position: Point::from_mm(10.0, 0.7),
        diameter: mm(0.6),
        drill: mm(0.3),
        span: LayerSpan::THROUGH,
        net: Some("A".into()),
        finish: None,
    };
    target.board = target.board.with(&[via]).unwrap();
    assert_eq!(router.again(&target.board, &[conflict("A")]), []);
    router.settle(&[conflict("A")], false);
    assert!(router.open.is_empty(), "{:?}", router.open);
}

/// AR-BRD-28
#[test]
fn the_options_for_the_edit_keep_pairs_together() {
    let mut router = Autoroute::new(only_a());
    router.bonded = vec![vec!["D_P".into(), "D_N".into()]];
    let options = router.edit_options("Route the bus");
    assert_eq!(options.title, "Route the bus");
    assert_eq!(options.bonded, router.bonded);
    assert_eq!(options.rounds, Options::default().rounds);
}
