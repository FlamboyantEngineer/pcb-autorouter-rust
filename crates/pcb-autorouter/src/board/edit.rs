//! Routes as changes for [`ecad_edit`], which puts them on a board that changed meanwhile.

use std::collections::{BTreeMap, BTreeSet};

use ecad_edit::{Change, Conflict, NetRule, Snapshot, copper};
use ecad_model::Point;
use ecad_model::board::{Board, NetId};

use super::{BoardOptions, NetSelect, Pass, Rules, fill_pours, route_board_with};
use crate::{CancelToken, Error, Router};

impl From<&NetRule> for Rules {
    fn from(rule: &NetRule) -> Self {
        Self {
            width: rule.track_width,
            clearance: rule.clearance,
            via_diameter: rule.via_diameter,
            via_drill: rule.via_drill,
        }
    }
}

impl From<&ecad_edit::Rules> for BoardOptions {
    /// The defaults with the sizes and distances of a board.
    fn from(rules: &ecad_edit::Rules) -> Self {
        let classes = rules.classes.iter();
        Self {
            rules: (&rules.default).into(),
            class_rules: classes.map(|(name, r)| (name.clone(), r.into())).collect(),
            edge_clearance: rules.edge_clearance,
            hole_to_hole: rules.hole_to_hole,
            ..Self::default()
        }
    }
}

/// Routes a board for [`ecad_edit::run`], and routes again what did not fit in the end.
///
/// It works as [`route_board`](super::route_board): pads that a pour connects stay connected.
///
/// ```no_run
/// use ecad_edit::{Options, Target, run};
/// use pcb_autorouter::board::{Autoroute, BoardOptions};
///
/// fn autoroute<T: Target>(target: &mut T) -> Result<(), Box<dyn std::error::Error>>
/// where
///     T::Error: std::error::Error + 'static,
/// {
///     let start = target.read()?;
///     let mut router = Autoroute::new(BoardOptions::from(&start.rules));
///     let changes = router.route(&start)?;
///     // Both nets of a pair or none.
///     let options = Options { bonded: router.bonded.clone(), ..Options::default() };
///     // Whatever happened to the board in the meantime, only the nets that no longer fit are routed again.
///     let report = run(target, &start, changes, &options, |now, conflicts| {
///         router.again(now, conflicts)
///     })?;
///     println!("{} changes, {} conflicts", report.applied.len(), report.conflicts.len());
///     Ok(())
/// }
/// ```
#[derive(Default)]
pub struct Autoroute {
    /// How to route. `movable` is not used: the changes only add copper.
    pub options: BoardOptions,
    /// Why [`again`](Self::again) gave no changes, when the router failed.
    pub errors: Vec<Error>,
    /// The chosen nets that still have open connections, by name, with the reason.
    pub open: BTreeMap<String, String>,
    /// Nets whose pour was cut and that got tracks or vias to join it again. They need not be among the chosen ones.
    pub mended: BTreeSet<String>,
    /// Stops the routing. A token stays cancelled: give a new one before the next call.
    pub cancel: CancelToken,
    /// Nets that [`route`](Self::route) laid as a pair or with matched lengths, for
    /// [`Options::bonded`](ecad_edit::Options::bonded).
    pub bonded: Vec<Vec<String>>,
    router: Router,
    named: Option<Named>,
}

/// A pad in every version of a board: its part and number, or its place when it has no part.
#[derive(Clone)]
struct PadName {
    part: Option<String>,
    number: String,
    at: Point,
}

impl PadName {
    fn of(board: &Board, pad: usize) -> Option<Self> {
        let pad = board.pads.get(pad)?;
        let part = pad.component.and_then(|c| board.components.get(c));
        Some(Self {
            part: part.map(|c| c.designator.clone()),
            number: pad.number.clone(),
            at: pad.position,
        })
    }

    fn find(&self, board: &Board) -> Option<usize> {
        let same = (0..board.pads.len()).filter(|&i| {
            Self::of(board, i).is_some_and(|p| p.part == self.part && p.number == self.number)
        });
        // Several pads of a part can share a number.
        let far = |i: usize| board.pads[i].position.distance(self.at);
        let nearest = same.min_by(|&a, &b| far(a).total_cmp(&far(b)));
        nearest.filter(|&i| self.part.is_some() || far(i) < 1000.0)
    }
}

/// What the options say by index, for a board where the pads and nets have other places in their lists.
struct Named {
    connection: Option<[Option<PadName>; 2]>,
    vias_in_pads: Vec<PadName>,
    capacitors: Vec<[PadName; 2]>,
    passes: Vec<(String, Pass)>,
}

impl Named {
    fn new(options: &BoardOptions, board: &Board) -> Self {
        let pad = |&i: &usize| PadName::of(board, i);
        let capacitors = options.capacitors.iter();
        let passes = options.passes.iter();
        Self {
            connection: options.connection.map(|ends| ends.map(|i| pad(&i))),
            vias_in_pads: options.vias_in_pads.iter().filter_map(pad).collect(),
            capacitors: capacitors
                .filter_map(|[a, b]| Some([pad(a)?, pad(b)?]))
                .collect(),
            passes: passes
                .filter_map(|(net, pass)| Some((board.nets.get(*net)?.name.clone(), *pass)))
                .collect(),
        }
    }

    /// The options for another version of the board.
    ///
    /// # Errors
    /// When a pad of the connection is gone.
    fn on(&self, board: &Board, options: &BoardOptions) -> Result<BoardOptions, Error> {
        let find = |pad: &PadName| pad.find(board);
        let connection = self.connection.as_ref().map(|[a, b]| {
            let end = |pad: &Option<PadName>| pad.as_ref().and_then(find);
            let gone = || Error::Invalid("a pad of the connection is gone".to_owned());
            Ok([end(a).ok_or_else(gone)?, end(b).ok_or_else(gone)?])
        });
        let passes = self.passes.iter();
        let capacitors = self.capacitors.iter();
        Ok(BoardOptions {
            connection: connection.transpose()?,
            vias_in_pads: self.vias_in_pads.iter().filter_map(find).collect(),
            capacitors: capacitors
                .filter_map(|[a, b]| Some([find(a)?, find(b)?]))
                .collect(),
            passes: passes
                .filter_map(|(net, pass)| Some((board.net_by_name(net)?, *pass)))
                .collect(),
            ..options.clone()
        })
    }
}

impl Autoroute {
    /// A router with these options.
    pub fn new(options: BoardOptions) -> Self {
        Self {
            options,
            ..Self::default()
        }
    }

    /// New copper for the open connections of a board.
    ///
    /// # Errors
    /// As [`route_board_with`].
    pub fn route(&mut self, board: &Snapshot) -> Result<Vec<Change>, Error> {
        self.open.clear();
        self.mended.clear();
        self.bonded.clear();
        let options = self.options.clone();
        self.named = Some(Named::new(&options, &board.board));
        let (changes, bonded) = self.with(board, &options)?;
        self.bonded = bonded;
        Ok(changes)
    }

    /// New copper for the nets of the conflicts, on the board as it is now. Pads and nets that the options name by
    /// index are those of the board that [`route`](Self::route) had.
    pub fn again(&mut self, now: &Snapshot, conflicts: &[Conflict]) -> Vec<Change> {
        let nets = conflicts.iter().filter_map(|c| c.net.as_deref());
        let nets = nets.filter_map(|name| now.board.net_by_name(name));
        let nets: BTreeSet<NetId> = nets.collect();
        if nets.is_empty() {
            return Vec::new();
        }
        let options = match &self.named {
            Some(named) => named.on(&now.board, &self.options),
            None => Ok(self.options.clone()),
        };
        let changes = options.and_then(|options| {
            // A connection counts in place of the nets.
            let other = |[pad, _]: [usize; 2]| {
                let net = now.board.pads.get(pad).and_then(|p| p.net);
                net.is_none_or(|net| !nets.contains(&net))
            };
            if options.connection.is_some_and(other) {
                return Ok(Vec::new());
            }
            for net in &nets {
                let name = &now.board.nets[*net].name;
                self.open.remove(name);
                self.mended.remove(name);
            }
            let options = BoardOptions {
                nets: NetSelect::Nets(nets.iter().copied().collect()),
                ..options
            };
            self.with(now, &options).map(|(changes, _)| changes)
        });
        changes.unwrap_or_else(|error| {
            self.errors.push(error);
            Vec::new()
        })
    }

    /// The changes, and the nets that go together.
    fn with(
        &mut self,
        on: &Snapshot,
        options: &BoardOptions,
    ) -> Result<(Vec<Change>, Vec<Vec<String>>), Error> {
        // The changes only add copper, so nothing on the board may move for it.
        let options = BoardOptions {
            movable: None,
            ..options.clone()
        };
        let mut board = on.board.clone();
        let mut fill = |board: &mut Board| fill_pours(board, &options);
        let routed = route_board_with(
            &mut board,
            &options,
            &mut self.router,
            &self.cancel,
            &mut fill,
        )?;
        let name = |net: NetId| on.board.nets[net].name.clone();
        let open = routed.open.into_iter();
        self.open.extend(open.map(|s| (name(s.net), s.reason)));
        self.mended.extend(routed.mended.into_iter().map(name));
        let bonds = routed.bonds.into_iter();
        let bonds = bonds.map(|nets| nets.into_iter().map(name).collect());
        let tracks = &board.tracks[routed.first_track..];
        let changes = copper(&on.board, tracks, &board.vias[routed.first_via..]);
        Ok((changes, bonds.collect()))
    }
}

#[cfg(test)]
mod tests {
    use std::convert::Infallible;

    use ecad_edit::{Access, Applied, ApplyError, BoardIds, Options, Target, merge, run};
    use ecad_model::board::{Net, Pad, Track};
    use ecad_model::geometry::{Contour, Point, Shape, Size};
    use ecad_model::layer::Layer;

    use super::*;

    struct Memory(Snapshot);

    impl Target for Memory {
        type Error = Infallible;

        fn access(&self) -> Access {
            Access::default()
        }

        fn read(&mut self) -> Result<Snapshot, Infallible> {
            Ok(self.0.clone())
        }

        fn apply(
            &mut self,
            _: &str,
            _: &Snapshot,
            changes: &[Change],
        ) -> Result<Applied, ApplyError<Infallible>> {
            self.0 = self.0.with(changes).unwrap();
            Ok(Applied::default())
        }
    }

    /// Three nets from left to right.
    fn board() -> Snapshot {
        let mut board = Board {
            copper_layer_count: 2,
            outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(20.0, 20.0))],
            ..Board::default()
        };
        for (net, y) in [5.0, 10.0, 15.0].into_iter().enumerate() {
            board.nets.push(Net {
                name: format!("N{net}"),
                class: None,
            });
            for x in [3.0, 17.0] {
                board.pads.push(Pad {
                    position: Point::from_mm(x, y),
                    size: Size::new(1_000_000, 1_000_000),
                    net: Some(net),
                    ..Pad::default()
                });
            }
        }
        Snapshot::new(board, BoardIds::default(), ecad_edit::Rules::default())
    }

    /// AR-BRD-25, AR-BRD-26
    #[test]
    fn only_what_no_longer_fits_is_routed_again() {
        let start = board();
        let mut router = Autoroute::new(BoardOptions::from(&start.rules));
        let changes = router.route(&start).unwrap();
        assert_eq!(merge(&start, &start, &changes).conflicts, []);

        // Meanwhile a track of nobody came across the middle net.
        let mut target = Memory(start.clone());
        target.0.board.tracks.push(Track {
            layer: Layer::TOP_COPPER,
            width: 200_000,
            shape: Shape::Line {
                start: Point::from_mm(10.0, 8.0),
                end: Point::from_mm(10.0, 12.0),
            },
            net: None,
            component: None,
        });
        let mut asked = Vec::new();
        let report = run(
            &mut target,
            &start,
            changes,
            &Options::default(),
            |now, c| {
                asked.extend(c.iter().filter_map(|c| c.net.clone()));
                router.again(now, c)
            },
        );
        let report = report.unwrap();
        assert_eq!(asked, ["N1"]);
        assert_eq!(report.conflicts, []);
        assert_eq!(report.warnings, []);
        assert_eq!(router.errors, []);
        // Nothing is open any more.
        assert!(router.open.is_empty());
        assert_eq!(router.route(&target.0).unwrap(), []);
    }

    /// AR-BRD-27
    #[test]
    fn a_net_that_stays_open_has_a_reason_and_a_cancelled_job_gives_nothing() {
        let mut start = board();
        // A wall on both layers between the pads of the middle net.
        for layer in [Layer::TOP_COPPER, Layer::BOTTOM_COPPER] {
            start.board.tracks.push(Track {
                layer,
                width: 200_000,
                shape: Shape::Line {
                    start: Point::from_mm(10.0, 0.3),
                    end: Point::from_mm(10.0, 19.7),
                },
                net: None,
                component: None,
            });
        }
        let options = BoardOptions {
            nets: NetSelect::Name("N1".into()),
            ..BoardOptions::from(&start.rules)
        };
        let mut router = Autoroute::new(options);
        assert_eq!(router.route(&start).unwrap(), []);
        assert_eq!(router.open.keys().collect::<Vec<_>>(), ["N1"]);
        assert_ne!(router.open["N1"], "");

        router.cancel.cancel();
        assert_eq!(router.route(&board()), Err(Error::Cancelled));
    }

    fn across(x: f64, y: [f64; 2]) -> Track {
        Track {
            layer: Layer::TOP_COPPER,
            width: 200_000,
            shape: Shape::Line {
                start: Point::from_mm(x, y[0]),
                end: Point::from_mm(x, y[1]),
            },
            net: None,
            component: None,
        }
    }

    /// AR-BRD-28
    #[test]
    fn a_pair_is_laid_whole_or_not_at_all() {
        let mut start = board();
        start.board.nets.truncate(2);
        start.board.nets[0].name = "D_P".into();
        start.board.nets[1].name = "D_N".into();
        start.board.pads.truncate(4);
        for (pad, y) in start.board.pads.iter_mut().zip([5.3, 5.3, 4.7, 4.7]) {
            pad.position.y = Point::from_mm(0.0, y).y;
            pad.shape = ecad_model::board::PadShape::Rect;
            pad.size.height = 300_000;
        }
        let mut router = Autoroute::new(BoardOptions {
            pairs: super::super::Pairs::Coupled { gap: 200_000 },
            ..BoardOptions::from(&start.rules)
        });
        let changes = router.route(&start).unwrap();
        assert_eq!(router.bonded, [["D_P", "D_N"]]);
        assert_eq!(router.open, BTreeMap::new());

        // Something is in the way of one of them.
        let mut target = Memory(start.clone());
        target.0.board.tracks = vec![across(10.0, [5.35, 6.0])];
        let options = Options {
            bonded: router.bonded.clone(),
            ..Options::default()
        };
        let report = run(&mut target, &start, changes, &options, |now, c| {
            assert_eq!(c.len(), 2);
            router.again(now, c)
        });
        report.unwrap();
        let tracks = target.0.board.tracks.iter();
        let nets: BTreeSet<_> = tracks.filter_map(|t| t.net).collect();
        assert_ne!(nets.len(), 1, "{:?}", router.open);
    }

    /// AR-BRD-29
    #[test]
    fn indices_in_the_options_are_those_of_the_first_board() {
        let start = board();
        let mut router = Autoroute::new(BoardOptions {
            connection: Some([0, 1]),
            ..BoardOptions::from(&start.rules)
        });
        let changes = router.route(&start).unwrap();
        let mut target = Memory(start.clone());
        target.0.board.tracks = vec![across(10.0, [4.0, 6.0])];
        target.0.board.pads.reverse();
        let options = Options::default();
        let report = run(&mut target, &start, changes, &options, |now, c| {
            router.again(now, c)
        });
        assert_eq!(report.unwrap().conflicts, []);
        assert_eq!(router.errors, []);
        let mut new = target.0.board.tracks[1..].iter();
        assert!(new.all(|t| t.net == Some(0)));

        // One end is gone.
        target.0.board.pads.retain(|p| p.net != Some(0));
        let conflict = ecad_edit::Conflict {
            changes: Vec::new(),
            net: Some("N0".into()),
            component: None,
            reason: ecad_edit::Reason::NetChanged,
        };
        assert_eq!(router.again(&target.0, &[conflict]), []);
        assert_eq!(router.errors.len(), 1);
    }
}
