//! Routes as changes for [`ecad_edit`], which puts them on a board that changed meanwhile.

use std::collections::BTreeSet;

use ecad_edit::{Change, Conflict, NetRule, Snapshot, copper};
use ecad_model::board::NetId;

use super::{BoardOptions, NetSelect, Plan, Rules};
use crate::{Error, Router};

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
///     // Whatever happened to the board in the meantime, only the nets that no longer fit are routed again.
///     let report = run(target, &start, changes, &Options::default(), |now, conflicts| {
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
    router: Router,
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
    /// As [`Plan::new`] and [`Router::route`].
    pub fn route(&mut self, board: &Snapshot) -> Result<Vec<Change>, Error> {
        let options = self.options.clone();
        self.with(board, &options)
    }

    /// New copper for the nets of the conflicts, on the board as it is now.
    pub fn again(&mut self, now: &Snapshot, conflicts: &[Conflict]) -> Vec<Change> {
        let nets = conflicts.iter().filter_map(|c| c.net.as_deref());
        let nets = nets.filter_map(|name| now.board.net_by_name(name));
        let nets: BTreeSet<NetId> = nets.collect();
        if nets.is_empty() {
            return Vec::new();
        }
        let options = BoardOptions {
            nets: NetSelect::Nets(nets.into_iter().collect()),
            ..self.options.clone()
        };
        self.with(now, &options).unwrap_or_else(|error| {
            self.errors.push(error);
            Vec::new()
        })
    }

    fn with(&mut self, on: &Snapshot, options: &BoardOptions) -> Result<Vec<Change>, Error> {
        // The changes only add copper, so nothing on the board may move for it.
        let options = BoardOptions {
            movable: None,
            ..options.clone()
        };
        let plan = Plan::new(&on.board, &options)?;
        let reply = self.router.route(&plan.request)?;
        let (tracks, vias) = plan.copper(&on.board, &reply);
        Ok(copper(&on.board, &tracks, &vias))
    }
}

#[cfg(test)]
mod tests {
    use std::convert::Infallible;

    use ecad_edit::{Access, Applied, ApplyError, BoardIds, Options, Target, merge, run};
    use ecad_model::board::{Board, Net, Pad, Track};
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
        assert_eq!(router.route(&target.0).unwrap(), []);
    }
}
