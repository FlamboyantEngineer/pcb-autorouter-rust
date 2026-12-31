//! Routes as changes for [`ecad_edit`], which puts them on a board that changed meanwhile.

use std::collections::{BTreeMap, BTreeSet};

use ecad_edit::{Change, Conflict, Options, Snapshot, copper};
use ecad_model::Point;
use ecad_model::board::{Board, Component, ComponentId, NetId};
use ecad_model::geometry::Contour;
use ecad_model::layer::Layer;

use super::{
    BoardError, BoardOptions, NetKind, NetSelect, OpenReason, PackageKind, Pass, PourSettings,
    checked, connect, fill_pours, route_board_with,
};
use crate::{CancelToken, ElectricalReport, Error, Progress, Router};

/// What a host does with [`Progress`].
pub type OnProgress = Box<dyn FnMut(Progress<'_>) + Send>;

/// Routes a board for [`ecad_edit::run`], and routes again what did not fit in the end.
///
/// It works as [`route_board`](super::route_board): pads that a pour connects stay connected.
///
/// ```no_run
/// use ecad_edit::{Target, run};
/// use pcb_autorouter::board::{Autoroute, BoardOptions};
///
/// fn autoroute<T: Target>(target: &mut T) -> Result<(), Box<dyn std::error::Error>>
/// where
///     T::Error: std::error::Error + 'static,
/// {
///     let start = target.read()?;
///     let mut router = Autoroute::new(BoardOptions::from(&start.rules));
///     let changes = router.route(&start)?;
///     let options = router.edit_options("Route");
///     // Whatever happened to the board in the meantime, only the nets that no longer fit are routed again.
///     let report = run(target, &start, changes, &options, |now, conflicts| {
///         router.again(now, conflicts)
///     })?;
///     router.settle(&report.conflicts, report.taken_back);
///     println!("{} changes, {} open nets", report.applied.len(), router.open.len());
///     Ok(())
/// }
/// ```
#[derive(Default)]
pub struct Autoroute {
    /// How to route. `movable` is not used: the changes only add copper.
    pub options: BoardOptions,
    /// Errors of [`again`](Self::again) since the last call of [`route`](Self::route).
    pub errors: Vec<Error>,
    /// The chosen nets that still have open connections, by name, with the reason. After [`ecad_edit::run`] this is
    /// what was planned: [`settle`](Self::settle) makes it what is on the board.
    pub open: BTreeMap<String, OpenReason>,
    /// Nets whose pour was cut and that got tracks or vias to join it again. They need not be among the chosen ones.
    pub mended: BTreeSet<String>,
    /// Stops the routing. A token stays cancelled: give a new one before the next call.
    pub cancel: CancelToken,
    /// Nets that [`route`](Self::route) laid as a pair or with matched lengths, for
    /// [`Options::bonded`](ecad_edit::Options::bonded).
    pub bonded: Vec<Vec<String>>,
    /// The board with the new copper of the last call of [`route`](Self::route) or [`again`](Self::again), for example
    /// to [measure](ecad_model::length::compute) it.
    pub routed: Option<Board>,
    /// The coupling on that board, when [`BoardOptions::electrical`] has its mode on.
    pub electrical: Option<ElectricalReport>,
    /// Gets told how far [`route`](Self::route) and [`again`](Self::again) are. It is called on their thread.
    pub progress: Option<OnProgress>,
    /// Runs the jobs. Give it a clock or a number of threads before the first call.
    pub router: Router,
    named: Option<Named>,
    /// The copper given so far, as changes.
    laid: Vec<Change>,
    /// Chosen nets that came up in a conflict and had nothing left to connect.
    complete: BTreeSet<String>,
}

/// A pad in every version of a board: its part and number, or its place when it has no part.
struct PadName {
    part: Option<PartName>,
    number: String,
    /// Footprint coordinates for a pad on a part, board coordinates otherwise.
    at: Point,
    require_place: bool,
    /// Another land can take the number and place of an originally unique pad.
    id: Option<String>,
}

impl PadName {
    fn of(
        on: &Snapshot,
        pad: usize,
        counts: &BTreeMap<(ComponentId, &str), usize>,
    ) -> Option<Self> {
        let pad = on.board.pads.get(pad)?;
        let (part, at, require_place) = match pad.component {
            Some(i) => (
                Some(PartName::of(on, i)?),
                on.board.components.get(i)?.board_to_local(pad.position),
                counts.get(&(i, pad.number.as_str())) != Some(&1),
            ),
            None => (None, pad.position, true),
        };
        Some(Self {
            part,
            number: pad.number.clone(),
            at,
            require_place,
            id: pad.id.as_ref().filter(|id| !id.is_empty()).cloned(),
        })
    }

    fn find(&self, on: &Snapshot) -> Option<usize> {
        let board = &on.board;
        // Several lands can share a number. Follow the part through a move or rotation
        // before comparing positions, or another land may occupy the original spot.
        let (component, at) = match &self.part {
            Some(part) => {
                let i = part.find(on)?;
                (Some(i), board.components[i].local_to_board(self.at))
            }
            None => (None, self.at),
        };
        let same = (0..board.pads.len()).filter(|&i| {
            let pad = &board.pads[i];
            pad.number == self.number
                && pad.component == component
                && (self.id.is_none() || pad.id == self.id)
        });
        let far = |i: usize| board.pads[i].position.distance(at);
        let nearest = same.min_by(|&a, &b| far(a).total_cmp(&far(b)));
        // Allow less than 1 µm of rounding when the source transforms coordinates.
        nearest.filter(|&i| !self.require_place || far(i) < 1_000.0)
    }
}

/// Count only pad numbers the job refers to. On a retry a surviving land may look unique.
fn pad_counts<'a>(
    board: &'a Board,
    options: &BoardOptions,
) -> BTreeMap<(ComponentId, &'a str), usize> {
    let selected = options
        .connection
        .iter()
        .flatten()
        .chain(&options.vias_in_pads)
        .chain(options.capacitors.iter().flatten());
    let mut counts: BTreeMap<_, _> = selected
        .filter_map(|&i| board.pads.get(i))
        .filter_map(|pad| Some(((pad.component?, pad.number.as_str()), 0)))
        .collect();
    if !counts.is_empty() {
        for pad in &board.pads {
            if let Some(part) = pad.component
                && let Some(n) = counts.get_mut(&(part, pad.number.as_str()))
            {
                *n += 1;
            }
        }
    }
    counts
}

/// A source ID stays with the part even when two parts exchange places or designators.
enum PartKey {
    Id(String),
    Designator(String),
}

struct PartName {
    key: PartKey,
    at: Point,
}

impl PartName {
    fn of(on: &Snapshot, i: usize) -> Option<Self> {
        let part = on.board.components.get(i)?;
        Some(Self {
            key: match on.ids.components.get(i) {
                Some(Some(id)) => PartKey::Id(id.clone()),
                _ => PartKey::Designator(part.designator.clone()),
            },
            at: part.position,
        })
    }

    fn matches(&self, on: &Snapshot, i: usize) -> bool {
        let Some(part) = on.board.components.get(i) else {
            return false;
        };
        match &self.key {
            PartKey::Id(id) => on.ids.components.get(i).and_then(Option::as_ref) == Some(id),
            PartKey::Designator(name) => part.designator == *name,
        }
    }

    fn find(&self, on: &Snapshot) -> Option<usize> {
        let parts = on.board.components.iter().enumerate();
        let same = parts.filter(|(i, _)| self.matches(on, *i));
        let far = |part: &Component| part.position.distance(self.at);
        let nearest = same.min_by(|(_, a), (_, b)| far(a).total_cmp(&far(b)));
        nearest.map(|(index, _)| index)
    }
}

/// The layer and net can have several pours, even with the same centre.
struct ZoneName {
    id: Option<String>,
    layer: Layer,
    net: Option<String>,
    at: Point,
}

impl ZoneName {
    fn of(board: &Board, zone: usize) -> Option<Self> {
        let zone = board.zones.get(zone)?;
        let net = zone.net.and_then(|net| board.nets.get(net));
        Some(Self {
            id: zone.id.as_ref().filter(|id| !id.is_empty()).cloned(),
            layer: zone.layer,
            net: net.map(|net| net.name.clone()),
            at: zone.outline.bbox().center(),
        })
    }

    fn find(&self, board: &Board) -> Option<usize> {
        let same = board.zones.iter().enumerate().filter(|(_, zone)| {
            let net = zone.net.and_then(|id| board.nets.get(id));
            zone.layer == self.layer
                && (self.id.is_none() || zone.id == self.id)
                && net.map(|net| net.name.as_str()) == self.net.as_deref()
        });
        same.map(|(i, zone)| (i, zone.outline.bbox().center().distance(self.at)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
    }
}

/// What the options say by index, for a board where the pads and nets have other places in their lists.
struct Named {
    /// The chosen nets.
    nets: BTreeSet<String>,
    /// The middle of the outline.
    outline: Option<Point>,
    connection: Option<[Option<PadName>; 2]>,
    vias_in_pads: Vec<PadName>,
    capacitors: Vec<[PadName; 2]>,
    packages: Vec<(PartName, PackageKind)>,
    zones: Vec<(ZoneName, PourSettings)>,
    kinds: Vec<(String, NetKind)>,
    passes: Vec<(String, Pass)>,
}

impl Named {
    fn new(options: &BoardOptions, on: &Snapshot) -> Self {
        let board = &on.board;
        let counts = pad_counts(board, options);
        let pad = |&i: &usize| PadName::of(on, i, &counts);
        let capacitors = options.capacitors.iter();
        let passes = options.passes.iter();
        let nets = match options.connection {
            Some(pads) => connect::shared_net(board, pads).into_iter().collect(),
            None => options.chosen(board),
        };
        let names = nets.into_iter().filter_map(|net| board.nets.get(net));
        Self {
            nets: names.map(|net| net.name.clone()).collect(),
            outline: (options.outline)
                .and_then(|outline| board.outlines.get(outline))
                .map(|outline| outline.bbox().center()),
            connection: options.connection.map(|ends| ends.each_ref().map(pad)),
            vias_in_pads: options.vias_in_pads.iter().filter_map(pad).collect(),
            capacitors: capacitors
                .filter_map(|[a, b]| Some([pad(a)?, pad(b)?]))
                .collect(),
            packages: (options.packages.iter())
                .filter_map(|(part, kind)| Some((PartName::of(on, *part)?, *kind)))
                .collect(),
            zones: (options.zone_pours.iter())
                .filter_map(|(zone, own)| Some((ZoneName::of(board, *zone)?, own.clone())))
                .collect(),
            kinds: (options.kinds.iter())
                .filter_map(|(net, kind)| Some((board.nets.get(*net)?.name.clone(), *kind)))
                .collect(),
            passes: passes
                .filter_map(|(net, pass)| Some((board.nets.get(*net)?.name.clone(), *pass)))
                .collect(),
        }
    }

    /// The options for another version of the board.
    ///
    /// # Errors
    /// When a pad of the connection is gone or no longer on the chosen net.
    fn on(&self, now: &Snapshot, options: &BoardOptions) -> Result<BoardOptions, Error> {
        let board = &now.board;
        let find = |pad: &PadName| pad.find(now);
        let connection = self.connection.as_ref().map(|[a, b]| {
            let end = |pad: &Option<PadName>| pad.as_ref().and_then(find);
            let gone = || Error::from(BoardError::ConnectionGone);
            let pads = [end(a).ok_or_else(gone)?, end(b).ok_or_else(gone)?];
            // The connection overrides the net selection, even if both pads changed nets together.
            let net = connect::shared_net(board, pads).ok_or_else(gone)?;
            self.nets
                .contains(&board.nets[net].name)
                .then_some(pads)
                .ok_or_else(gone)
        });
        let passes = self.passes.iter();
        let capacitors = self.capacitors.iter();
        let outline = self.outline.and_then(|middle| {
            let outlines = board.outlines.iter().enumerate();
            let far = |outline: &Contour| outline.bbox().center().distance(middle);
            let nearest = outlines.min_by(|(_, a), (_, b)| far(a).total_cmp(&far(b)));
            nearest.map(|(index, _)| index)
        });
        Ok(BoardOptions {
            outline: outline.or(options.outline),
            connection: connection.transpose()?,
            vias_in_pads: self.vias_in_pads.iter().filter_map(find).collect(),
            capacitors: capacitors
                .filter_map(|[a, b]| Some([find(a)?, find(b)?]))
                .collect(),
            packages: (self.packages.iter())
                .filter_map(|(part, kind)| Some((part.find(now)?, *kind)))
                .collect(),
            zone_pours: (self.zones.iter())
                .filter_map(|(zone, own)| Some((zone.find(board)?, own.clone())))
                .collect(),
            kinds: (self.kinds.iter())
                .filter_map(|(net, kind)| Some((board.net_by_name(net)?, *kind)))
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
        self.routed = None;
        self.electrical = None;
        self.errors.clear();
        self.open.clear();
        self.mended.clear();
        self.bonded.clear();
        self.laid.clear();
        self.complete.clear();
        let options = self.options.clone();
        self.named = Some(Named::new(&options, board));
        let mut routed = board.board.clone();
        self.bonded = self.with(&mut routed, options)?;
        self.laid = new_copper(board, &routed);
        self.routed = Some(routed);
        Ok(self.laid.clone())
    }

    /// The options for [`ecad_edit::run`] with the changes of [`route`](Self::route): under this title, and both nets
    /// of a [pair](Self::bonded) or none.
    pub fn edit_options(&self, title: impl Into<String>) -> Options {
        Options {
            title: title.into(),
            bonded: self.bonded.clone(),
            ..Options::default()
        }
    }

    /// Makes [`open`](Self::open) and [`mended`](Self::mended) what they are on the board after all: a chosen net is
    /// open too when its copper is among the conflicts that are left, or when the changes were taken back. The
    /// arguments are those of the [`Report`](ecad_edit::Report) of a run or of a [preview](ecad_edit::preview).
    pub fn settle(&mut self, conflicts: &[Conflict], taken_back: bool) {
        let chosen = |name: &str| (self.named.as_ref()).is_some_and(|n| n.nets.contains(name));
        let mut out: BTreeMap<String, OpenReason> = BTreeMap::new();
        for conflict in conflicts {
            if let Some(net) = &conflict.net {
                let conflict = conflict.reason.clone();
                out.insert(net.clone(), OpenReason::LeftOut { conflict });
            }
        }
        if taken_back {
            for net in self.laid.iter().filter_map(net_of) {
                out.entry(net.to_owned()).or_insert(OpenReason::TakenBack);
            }
        }
        for (net, reason) in out {
            self.mended.remove(&net);
            if chosen(&net) && !self.complete.contains(&net) {
                self.open.entry(net).or_insert(reason);
            }
        }
    }

    /// New copper for the nets of the conflicts, on the board as it is now. A net that was not chosen gets only what
    /// joins pads again that the copper of the chosen ones parted. Pads and nets that the options name by
    /// index are those of the board that [`route`](Self::route) had.
    ///
    /// What it finds adds to [`open`](Self::open) and the rest, so each [`ecad_edit::run`] and each
    /// [`ecad_edit::preview`] needs its own call of [`route`](Self::route) before it.
    pub fn again(&mut self, now: &Snapshot, conflicts: &[Conflict]) -> Vec<Change> {
        if conflicts.is_empty() {
            return Vec::new();
        }
        // Resolve the requested connection before dropping vanished nets. A
        // renamed net can itself be the reason the connection no longer exists.
        let options = match &self.named {
            Some(named) => named.on(now, &self.options),
            None => Ok(self.options.clone()),
        };
        let options = match options {
            Ok(options) => options,
            Err(error) => {
                self.errors.push(error);
                return Vec::new();
            }
        };
        let nets = conflicts.iter().filter_map(|c| c.net.as_deref());
        let nets = nets.filter_map(|name| now.board.net_by_name(name));
        let nets: BTreeSet<NetId> = nets.collect();
        if nets.is_empty() {
            return Vec::new();
        }
        let chosen: BTreeSet<String> = match &self.named {
            Some(named) => named.nets.clone(),
            None => Named::new(&options, now).nets,
        };
        let (again, others): (BTreeSet<NetId>, BTreeSet<NetId>) = nets
            .into_iter()
            .partition(|net| chosen.contains(&now.board.nets[*net].name));
        let name = |net: &NetId| now.board.nets[*net].name.clone();
        for net in again.iter().chain(&others).map(name) {
            self.mended.remove(&net);
            self.open.remove(&net);
            self.complete.remove(&net);
        }
        let mut board = now.board.clone();
        if !again.is_empty() {
            let options = BoardOptions {
                nets: NetSelect::Nets(again.iter().copied().collect()),
                ..options.clone()
            };
            match self.with(&mut board, options) {
                Ok(_) => {
                    let new = &board.tracks[now.board.tracks.len()..];
                    let vias = &board.vias[now.board.vias.len()..];
                    let got: BTreeSet<NetId> = (new.iter().filter_map(|track| track.net))
                        .chain(vias.iter().filter_map(|via| via.net))
                        .collect();
                    let done = again.difference(&got).map(name);
                    let done = done.filter(|net| !self.open.contains_key(net));
                    self.complete.extend(done);
                }
                Err(error) => self.errors.push(error),
            }
        }
        if !others.is_empty() {
            let new = new_copper(now, &board);
            let before = without(&board, |change| {
                net_of(change).is_some_and(|net| chosen.contains(net))
                    && (self.laid.contains(change) || new.contains(change))
            });
            let mended = checked::mend(
                &mut board,
                &before,
                &others,
                &options,
                &mut self.router,
                &self.cancel,
                &mut |event| tell(&mut self.progress, event),
            );
            match mended {
                Ok(nets) => self.mended.extend(nets.iter().map(name)),
                Err(error) => self.errors.push(error),
            }
        }
        let changes = new_copper(now, &board);
        self.laid.extend(changes.iter().cloned());
        self.routed = Some(board);
        changes
    }

    /// Routes the board. Gives the nets that go together.
    fn with(
        &mut self,
        board: &mut Board,
        mut options: BoardOptions,
    ) -> Result<Vec<Vec<String>>, Error> {
        // The changes only add copper, so nothing on the board may move for it.
        options.movable = None;
        let mut fill = |board: &mut Board| fill_pours(board, &options);
        let routed = route_board_with(
            board,
            &options,
            &mut self.router,
            &self.cancel,
            &mut fill,
            &mut |event| tell(&mut self.progress, event),
        )?;
        self.electrical = routed.electrical;
        let name = |net: NetId| board.nets[net].name.clone();
        let open = routed.open.into_iter();
        self.open.extend(open.map(|s| (name(s.net), s.reason)));
        self.mended.extend(routed.mended.into_iter().map(name));
        let bonds = routed.bonds.into_iter();
        Ok(bonds
            .map(|nets| nets.into_iter().map(name).collect())
            .collect())
    }
}

fn tell(progress: &mut Option<OnProgress>, event: Progress<'_>) {
    if let Some(progress) = progress {
        progress(event);
    }
}

/// The tracks and vias that a routed board has after those it had.
fn new_copper(on: &Snapshot, routed: &Board) -> Vec<Change> {
    let tracks = &routed.tracks[on.board.tracks.len()..];
    copper(&on.board, tracks, &routed.vias[on.board.vias.len()..])
}

/// The net of new copper.
fn net_of(change: &Change) -> Option<&str> {
    match change {
        Change::AddTrack { net, .. } | Change::AddVia { net, .. } => net.as_deref(),
        Change::RemoveTrack { .. } | Change::RemoveVia { .. } | Change::MoveComponent { .. } => {
            None
        }
    }
}

/// The board without the tracks and vias that these changes would add.
fn without(board: &Board, gone: impl Fn(&Change) -> bool) -> Board {
    let mut out = board.clone();
    out.tracks.retain(|track| {
        !copper(board, std::slice::from_ref(track), &[])
            .iter()
            .any(&gone)
    });
    out.vias.retain(|via| {
        !copper(board, &[], std::slice::from_ref(via))
            .iter()
            .any(&gone)
    });
    out
}

#[cfg(test)]
mod tests {
    use std::convert::Infallible;

    use ecad_edit::{Access, Applied, ApplyError, BoardIds, Reason, Target, merge, run};
    use ecad_model::board::{Net, Pad, Track, Zone};
    use ecad_model::geometry::{Contour, Point, Shape, Size, mm};
    use ecad_model::layer::Layer;

    use std::sync::{Arc, Mutex};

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
            board.nets.push(Net::new(format!("N{net}")));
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
            id: None,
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
                id: None,
            });
        }
        let options = BoardOptions {
            nets: NetSelect::Name("N1".into()),
            ..BoardOptions::from(&start.rules)
        };
        let mut router = Autoroute::new(options);
        assert_eq!(router.route(&start).unwrap(), []);
        assert_eq!(router.open.keys().collect::<Vec<_>>(), ["N1"]);
        assert_ne!(router.open["N1"].blockers(), []);

        router.cancel.cancel();
        assert_eq!(router.route(&board()), Err(Error::Cancelled));
    }

    /// AR-BRD-51
    #[test]
    fn progress_and_an_early_end_reach_the_host() {
        let seen = Arc::new(Mutex::new(Vec::new()));
        let mut router = Autoroute::new(BoardOptions {
            negotiate: false,
            ..BoardOptions::default()
        });
        let (nets, cancel) = (Arc::clone(&seen), router.cancel.clone());
        router.progress = Some(Box::new(move |event| {
            if let Progress::Net { name, done, .. } = event {
                nets.lock().unwrap().push(name.to_owned());
                if done == 2 {
                    cancel.finish();
                }
            }
        }));
        let changes = router.route(&board()).unwrap();
        assert_eq!(*seen.lock().unwrap(), ["N0", "N1"]);
        assert!(changes.iter().all(|change| net_of(change) == Some("N0")));
        assert_ne!(changes, []);
        assert_eq!(router.open.keys().collect::<Vec<_>>(), ["N1", "N2"]);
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
            id: None,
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
            pairs: super::super::Pairs::Coupled { gap: Some(200_000) },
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

        let conflicts = [Conflict {
            changes: Vec::new(),
            net: Some("N0".into()),
            component: None,
            component_id: None,
            reason: Reason::NetChanged,
        }];
        // Both ends moved to another net. The old one still exists.
        let mut changed = start.clone();
        changed.board.pads[0].net = Some(1);
        changed.board.pads[1].net = Some(1);
        assert_eq!(router.again(&changed, &conflicts), []);
        assert!(matches!(
            router.errors.as_slice(),
            [Error::Board(BoardError::ConnectionGone)]
        ));

        let mut renamed = start.clone();
        renamed.board.nets[0].name = "replacement".into();
        assert_eq!(router.again(&renamed, &conflicts), []);
        assert_eq!(
            router.errors,
            vec![Error::Board(BoardError::ConnectionGone); 2]
        );

        // A fresh run forgets old errors, but reports a missing pad.
        router.route(&start).unwrap();
        assert_eq!(router.errors, []);
        target.0.board.pads.retain(|p| p.net != Some(0));
        assert_eq!(router.again(&target.0, &conflicts), []);
        assert_eq!(router.errors.len(), 1);
    }

    fn split_pad() -> Snapshot {
        let mut on = board();
        on.board.components.push(Component {
            designator: "J1".into(),
            position: Point::from_mm(3.0, 7.5),
            ..Component::default()
        });
        on.ids.components.push(Some("connector".into()));
        for i in [0, 2] {
            let pad = &mut on.board.pads[i];
            pad.component = Some(0);
            pad.number = "1".into();
            pad.net = Some(0);
        }
        on
    }

    /// AR-BRD-29
    #[test]
    fn a_retry_keeps_via_permissions_and_capacitor_pairs_on_their_own_lands() {
        for coincident in [false, true] {
            let mut on = split_pad();
            if coincident {
                on.board.pads[2].position = on.board.pads[0].position;
                on.board.pads[0].id = Some("top".into());
                on.board.pads[2].id = Some("bottom".into());
            }
            let options = BoardOptions {
                vias_in_pads: vec![0, 1],
                capacitors: vec![[0, 1], [1, 2]],
                ..BoardOptions::from(&on.rules)
            };
            let named = Named::new(&options, &on);
            on.board.pads.swap(0, 2);
            let found = named.on(&on, &options).unwrap();
            assert_eq!(found.vias_in_pads, [2, 1]);
            assert_eq!(found.capacitors, [[2, 1], [1, 0]]);

            on.board.pads.remove(2);
            let found = named.on(&on, &options).unwrap();
            assert_eq!(found.vias_in_pads, [1]);
            assert_eq!(found.capacitors, [[1, 0]]);
        }
    }

    /// AR-BRD-29
    #[test]
    fn a_retry_follows_a_pad_whose_number_has_since_split() {
        let mut on = split_pad();
        on.board.pads[0].id = Some("original".into());
        on.board.pads[2].number = "2".into();
        let options = BoardOptions {
            connection: Some([0, 1]),
            ..BoardOptions::from(&on.rules)
        };
        let named = Named::new(&options, &on);
        // The new land now occupies the original pad's old position.
        on.board.pads[2].number = "1".into();
        on.board.pads[2].id = Some("new".into());
        on.board.pads[2].position = on.board.pads[0].position;
        on.board.pads[0].position = Point::from_mm(3.0, 8.0);
        assert_eq!(named.on(&on, &options).unwrap().connection, Some([0, 1]));

        on.board.pads.remove(0);
        assert!(matches!(
            named.on(&on, &options),
            Err(Error::Board(BoardError::ConnectionGone))
        ));
    }

    /// AR-BRD-29
    #[test]
    fn a_retry_follows_the_same_land_of_a_rotated_split_pad() {
        let mut on = split_pad();
        let options = BoardOptions {
            connection: Some([0, 1]),
            ..BoardOptions::from(&on.rules)
        };
        let named = Named::new(&options, &on);
        let part = &mut on.board.components[0];
        part.rotation = 180.0;
        // The two lands exchange places. Only their positions within the footprint persist.
        on.board.pads[0].position = Point::from_mm(3.0, 10.0);
        on.board.pads[2].position = Point::from_mm(3.0, 5.0);
        on.board.pads.swap(0, 2);
        assert_eq!(named.on(&on, &options).unwrap().connection, Some([2, 1]));

        let part = &mut on.board.components[0];
        part.position = Point::from_mm(7.0, 8.0);
        part.side = ecad_model::layer::Side::Bottom;
        part.rotation = 45.0;
        for (i, y) in [(0, 2.5), (2, -2.5)] {
            on.board.pads[i].position = part.local_to_board(Point::from_mm(0.0, y));
        }
        assert_eq!(named.on(&on, &options).unwrap().connection, Some([2, 1]));

        // The other land still has the right pad number and net.
        on.board.pads.remove(2);
        assert!(matches!(
            named.on(&on, &options),
            Err(Error::Board(BoardError::ConnectionGone))
        ));

        // A number that was unique from the start still identifies a repositioned pad.
        let options = BoardOptions {
            vias_in_pads: vec![0],
            capacitors: vec![[0, 1]],
            ..options
        };
        let named = Named::new(&options, &on);
        on.board.pads[0].position = Point::from_mm(7.0, 7.0);
        let found = named.on(&on, &options).unwrap();
        assert_eq!(found.connection, Some([0, 1]));
        assert_eq!(found.vias_in_pads, [0]);
        assert_eq!(found.capacitors, [[0, 1]]);
    }

    /// AR-BRD-29
    #[test]
    fn a_retry_keeps_the_same_part_when_two_share_a_designator_and_net() {
        let mut on = board();
        for (i, id) in [(0, "first"), (2, "second")] {
            let pad = &mut on.board.pads[i];
            pad.component = Some(on.board.components.len());
            pad.number = "1".into();
            pad.net = Some(0);
            on.board.components.push(Component {
                designator: "U1".into(),
                position: pad.position,
                ..Component::default()
            });
            on.ids.components.push(Some(id.into()));
        }
        let options = BoardOptions {
            connection: Some([0, 1]),
            packages: [(0, PackageKind::Leadless)].into(),
            ..BoardOptions::from(&on.rules)
        };
        let named = Named::new(&options, &on);
        // The two parts traded places. The old position is still on the same net.
        on.ids.components.swap(0, 1);
        let found = named.on(&on, &options).unwrap();
        assert_eq!(found.connection, Some([2, 1]));
        assert_eq!(found.packages, [(1, PackageKind::Leadless)].into());

        on.ids.components[1] = Some("replacement".into());
        assert!(matches!(
            named.on(&on, &options),
            Err(Error::Board(BoardError::ConnectionGone))
        ));
        // Without source IDs the original position still disambiguates the name.
        on.ids.components.clear();
        let named = Named::new(&options, &on);
        on.board.pads.swap(0, 2);
        assert_eq!(named.on(&on, &options).unwrap().connection, Some([2, 1]));
    }

    /// AR-BRD-29, AR-BRD-49, AR-PR-12
    #[test]
    fn outlines_and_pours_are_found_after_their_lists_changed() {
        let rect = |x: f64| Contour::rect(Point::from_mm(x, 0.0), Point::from_mm(x + 9.0, 9.0));
        let zone = |x: f64| Zone {
            net: Some(0),
            ..Zone::new(Layer::TOP_COPPER, rect(x))
        };
        let board = Board {
            outlines: vec![rect(0.0), rect(20.0)],
            zones: vec![zone(0.0), zone(20.0)],
            nets: vec![Net::new("GND")],
            ..Board::default()
        };
        let own = PourSettings {
            clearance: Some(mm(1.0)),
            ..PourSettings::default()
        };
        let options = BoardOptions {
            outline: Some(1),
            zone_pours: [(1, own.clone())].into(),
            ..BoardOptions::default()
        };
        let mut on = Snapshot {
            board,
            ..Snapshot::default()
        };
        let named = Named::new(&options, &on);
        on.board.outlines.reverse();
        on.board.zones.rotate_right(1);
        on.board.zones.insert(0, zone(40.0));
        let found = named.on(&on, &options).unwrap();
        assert_eq!(found.outline, Some(0));
        assert_eq!(found.zone_pours, [(1, own.clone())].into());

        on.board.zones[1].id = Some("inner".into());
        let named = Named::new(&options, &on);
        on.board.zones.insert(0, zone(20.0));
        let found = named.on(&on, &options).unwrap();
        assert_eq!(found.zone_pours, [(2, own)].into());
        on.board.zones.remove(2);
        assert!(named.on(&on, &options).unwrap().zone_pours.is_empty());
    }
}
