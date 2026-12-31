//! Routing that looks at the pours afterwards, and repairs or takes back what cut them.

use std::collections::{BTreeMap, BTreeSet};

use ecad_model::board::{Board, NetId, Track, Via};
use serde::{Deserialize, Serialize};

use super::islands::islands;
use super::movable;
use super::pours::ZoneRules;
use super::shapes::{self, Region};
use super::{
    BoardOptions, NetSelect, OpenReason, Piece, Planner, Skipped, Unmatched, fill_pours, is_pour,
};
use crate::error::Error;
use crate::geometry::distance_squared;
use crate::protocol::{
    ElectricalReport, Failure, LengthFailure, Point, RefillRisk, Reply, Unresolved,
};
use crate::router::{CancelToken, Progress, Router, Stop};

/// Attempts to find other ways for tracks that cut a pour.
const DETOURS: u32 = 3;
/// Extra cost of a step near a cut, for the first attempt.
const PENALTY: u32 = 4000;
const MAX_RISKS: usize = 64;
/// Times the pours are filled to find out which nets have to go, and again for which connections of them can stay.
const MAX_FILLS: usize = 32;
/// How near a pad is to the track that took its pour away.
const PAD_REACH: f64 = 1_250_000.0;
const SLACK: f64 = 50_000.0;

/// What [`route_board`] did.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Routed {
    /// The reply of the first job. Later jobs replaced part of its copper: what counts is on the board. Its
    /// `moves` are the tracks and vias that were shifted. There are none when all new copper was taken back.
    pub reply: Reply,
    /// The new tracks are those of the board from this index on.
    pub first_track: usize,
    /// The new vias are those of the board from this index on.
    pub first_via: usize,
    /// Return vias and fences on the final routes, after checking the refilled pours.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ground_vias: Vec<crate::GroundViaReport>,
    /// The chosen nets that still have open connections.
    pub open: Vec<Skipped>,
    /// Nets that took another way because the first one cut a pour.
    pub detours: Vec<NetId>,
    /// Nets whose pour was cut and that got tracks or vias to join it again. They need not be among the
    /// chosen ones.
    pub mended: Vec<NetId>,
    /// Nets that were taken back, all or in part, because nothing else kept the pours whole.
    pub withheld: Vec<NetId>,
    /// Nets that are laid together or not at all: pairs, and groups with matched lengths.
    pub bonds: Vec<BTreeSet<NetId>>,
    /// Names in the options that no net of the board has, see [`BoardOptions::unmatched`].
    pub unmatched: Vec<Unmatched>,
    /// The coupling of the finished board, when [`BoardOptions::electrical`] has its mode on. Its work is that of the
    /// first job.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub electrical: Option<ElectricalReport>,
}

/// Routes the chosen nets, fills the pours again, and makes sure that no pads are parted that were connected
/// before. New tracks that cut a pour are routed another way. If that fails, the net of the pour gets
/// tracks or vias. If that fails too, the tracks that cut it are left out.
///
/// The board gets the new copper and the new fill of its pours. After an error it is as it was.
///
/// # Errors
///
/// Those of [`super::Plan::new`] and [`Router::route`].
pub fn route_board(board: &mut Board, options: &BoardOptions) -> Result<Routed, Error> {
    let mut fill = |board: &mut Board| fill_pours(board, options);
    route_board_with(
        board,
        options,
        &mut Router::new(),
        &CancelToken::new(),
        &mut fill,
        &mut |_| {},
    )
}

/// [`route_board`] with a router to keep, a way to stop, another way to fill the pours, such as the design
/// tool itself, and a function that gets told how far the work is.
///
/// # Errors
///
/// Those of [`route_board`] and of `fill`, and [`Error::Cancelled`].
pub fn route_board_with(
    board: &mut Board,
    options: &BoardOptions,
    router: &mut Router,
    cancel: &CancelToken,
    fill: &mut dyn FnMut(&mut Board) -> Result<(), Error>,
    progress: &mut dyn FnMut(Progress<'_>),
) -> Result<Routed, Error> {
    let stop = router.stop(cancel, options.time_limit_ms);
    let mut base = board.clone();
    progress(Progress::FillingPours);
    fill(&mut base)?;
    let start = base.clone();
    let before = Joined::new(&base, options);
    let mut work = Work::new(base, before, options, router, cancel, stop, fill, progress);
    let (mut copper, mut reply) =
        work.route(&Copper::new(), options.nets.clone(), Job::First, &[], None)?;
    let mut state = work.check(copper.clone())?;

    let mut detours = BTreeSet::new();
    let mut risks: Vec<RefillRisk> = Vec::new();
    for round in 1..=DETOURS {
        if state.cost.0 == 0 || work.stop.finished() {
            break;
        }
        // Wider each time, so that the way right beside the last one is not the next try.
        let blamed = work.blame(&state, 4_i64.pow(round - 1));
        if blamed.is_empty() {
            break;
        }
        for (net, places) in &blamed {
            for (layer, bounds) in places {
                risks.push(RefillRisk {
                    layer: layer.clone(),
                    bounds: *bounds,
                    penalty: PENALTY * round,
                    nets: vec![work.base.nets[*net].name.clone()],
                });
            }
        }
        // The latest cuts matter most.
        let extra = risks.len().saturating_sub(MAX_RISKS);
        risks.drain(..extra);
        let nets = work.with_bonds(blamed.keys().copied());
        copper = state.copper.clone();
        copper.retain(|net, _| !nets.contains(net));
        (work.progress)(Progress::Detour { round });
        let (found, _) = work.route(
            &copper,
            NetSelect::Nets(nets.iter().copied().collect()),
            Job::Detour,
            &risks,
            None,
        )?;
        copper.extend(found);
        let next = work.check(copper)?;
        if next.cost < state.cost {
            detours.extend(nets);
            state = next;
        }
    }

    let chosen = match options.connection {
        Some(_) => BTreeSet::new(),
        None => options.chosen(&work.base).into_iter().collect(),
    };
    let lost = state.lost.clone();
    let mut mended = work.mend(&mut state, &lost, &chosen)?;

    let withheld = work.withhold(&mut state)?;
    for net in &withheld {
        detours.remove(net);
        mended.remove(net);
        let partly = state.copper.contains_key(net);
        (work.reasons).insert(*net, OpenReason::WouldCutPour { partly });
    }
    if work.shifted && state.copper.is_empty() {
        // Nothing new is left that needs the room.
        work.base = start;
        work.shifted = false;
        reply.moves.clear();
        state = work.check(Copper::new())?;
    }
    let ground_vias = work.stitch(&mut state, &reply)?;
    if work.stop.cancelled() {
        return Err(Error::Cancelled);
    }
    let mut open: Vec<NetId> = match options.connection {
        Some(pads) => {
            let islands = pads.map(|pad| {
                let piece = state.after.pads.get(&pad)?;
                Some(state.after.islands[*piece])
            });
            let net = state.board.pads.get(pads[0]).and_then(|pad| pad.net);
            net.filter(|_| islands[0].is_none() || islands[0] != islands[1])
                .into_iter()
                .collect()
        }
        None => options.chosen(&state.board),
    };
    if options.connection.is_none() {
        let parted = |net: &NetId| state.after.parts.get(net).is_some_and(|parts| *parts > 1);
        open.retain(|net| parted(net) || work.skipped.contains(net));
    }
    let open = open
        .into_iter()
        .map(|net| Skipped {
            net,
            reason: work
                .reasons
                .get(&net)
                .cloned()
                .unwrap_or(OpenReason::PourTooSmall),
        })
        .collect();
    work.bonds.sort();
    work.bonds.dedup();
    let electrical = match reply.electrical.as_ref() {
        Some(first) => {
            super::electrical_report(&state.board, options)?.map(|own| ElectricalReport {
                work: first.work,
                total_risk_before: first.total_risk_before,
                ..own
            })
        }
        None => None,
    };
    let routed = Routed {
        electrical,
        reply,
        first_track: work.base.tracks.len(),
        first_via: work.base.vias.len(),
        ground_vias,
        open,
        detours: detours.into_iter().collect(),
        mended: mended.into_iter().collect(),
        withheld: withheld.into_iter().collect(),
        bonds: std::mem::take(&mut work.bonds),
        unmatched: options.unmatched(&state.board),
    };
    *board = state.board;
    Ok(routed)
}

/// Joins pads again that are connected on `before`, and on `board` no longer. Both have the same pads and nets.
/// Only these nets get tracks and vias, at the end of the lists of the board, and only when that joins something.
///
/// Gives the nets that got copper.
///
/// # Errors
///
/// Those of [`route_board_with`]. The board is then as it was.
#[cfg(feature = "edit")]
pub(super) fn mend(
    board: &mut Board,
    before: &Board,
    nets: &BTreeSet<NetId>,
    options: &BoardOptions,
    router: &mut Router,
    cancel: &CancelToken,
    progress: &mut dyn FnMut(Progress<'_>),
) -> Result<BTreeSet<NetId>, Error> {
    let stop = router.stop(cancel, options.time_limit_ms);
    let mut fill = |board: &mut Board| fill_pours(board, options);
    let (mut before, mut base) = (before.clone(), board.clone());
    fill(&mut before)?;
    fill(&mut base)?;
    let before = Joined::new(&before, options);
    let mut work = Work::new(
        base, before, options, router, cancel, stop, &mut fill, progress,
    );
    let mut state = work.check(Copper::new())?;
    let mended = work.mend(&mut state, nets, &BTreeSet::new())?;
    if !mended.is_empty() {
        *board = state.board;
    }
    Ok(mended)
}

#[derive(Clone, Copy, PartialEq)]
enum Job {
    First,
    Detour,
    Mend,
}

/// Tracks and vias.
type Wires = (Vec<Track>, Vec<Via>);
/// New tracks and vias by net.
type Copper = BTreeMap<NetId, Wires>;
/// Layer and box.
type Place = (String, [i64; 4]);
/// The pads to join, by net.
type Pads = BTreeMap<NetId, BTreeSet<usize>>;

/// Which copper hangs together.
struct Joined {
    pieces: Vec<Piece>,
    /// The island of each piece.
    islands: Vec<usize>,
    /// The piece of each pad with a net.
    pads: BTreeMap<usize, usize>,
    /// Islands with a pad, by net.
    parts: BTreeMap<NetId, usize>,
}

impl Joined {
    fn new(board: &Board, options: &BoardOptions) -> Self {
        let mut planner = Planner::new(board, options);
        planner.copper();
        planner.zones();
        let pieces = std::mem::take(&mut planner.pieces);
        let mut joined = Self {
            islands: vec![0; pieces.len()],
            pads: BTreeMap::new(),
            parts: BTreeMap::new(),
            pieces,
        };
        let all = islands(&joined.pieces, &planner.claims);
        let all = all
            .into_iter()
            .flat_map(|(net, islands)| islands.into_iter().map(move |island| (net, island)));
        for (index, (net, island)) in all.enumerate() {
            let mut has_pad = false;
            for piece in island {
                joined.islands[piece] = index;
                if let Some(pad) = joined.pieces[piece].pad {
                    joined.pads.insert(pad, piece);
                    has_pad = true;
                }
            }
            *joined.parts.entry(net).or_default() += usize::from(has_pad);
        }
        joined
    }

    /// Joining islands is fine. Every pad of an old island must still
    /// belong to the same new one, even when the pour filler is external.
    fn preserves(&self, before: &Self) -> bool {
        let mut islands = BTreeMap::new();
        for (&pad, &piece) in &before.pads {
            let Some(&now) = self.pads.get(&pad) else {
                return false;
            };
            let next = self.islands[now];
            if *islands.entry(before.islands[piece]).or_insert(next) != next {
                return false;
            }
        }
        true
    }
}

/// A shortcut can cut through a pour of another net. Compare all original
/// pad islands after filling both versions under the same rules.
#[cfg(feature = "edit")]
pub(super) fn preserves_connections(
    before: &Board,
    after: &mut Board,
    options: &BoardOptions,
) -> Result<bool, Error> {
    let mut original = before.clone();
    fill_pours(&mut original, options)?;
    fill_pours(after, options)?;
    let before = Joined::new(&original, options);
    let after = Joined::new(after, options);
    Ok(after.preserves(&before))
}

/// A board with new copper and filled pours.
struct State {
    copper: Copper,
    board: Board,
    after: Joined,
    /// Nets with pads that are no longer connected.
    lost: BTreeSet<NetId>,
    /// The pads of each island that fell apart, with its net.
    split: Vec<(NetId, BTreeSet<usize>)>,
    /// Connections that are lost, and connections that are open.
    cost: (usize, usize),
}

struct Work<'a> {
    base: Board,
    before: Joined,
    options: &'a BoardOptions,
    router: &'a mut Router,
    cancel: &'a CancelToken,
    /// The end of the whole work.
    stop: Stop,
    fill: &'a mut dyn FnMut(&mut Board) -> Result<(), Error>,
    progress: &'a mut dyn FnMut(Progress<'_>),
    fills: usize,
    /// Copper of the base is not where it was when the pours were filled.
    shifted: bool,
    /// Nets that the first job left out.
    skipped: BTreeSet<NetId>,
    /// Nets that are routed together or not at all.
    bonds: Vec<BTreeSet<NetId>>,
    /// Why nets stay open.
    reasons: BTreeMap<NetId, OpenReason>,
}

impl<'a> Work<'a> {
    #[expect(
        clippy::too_many_arguments,
        reason = "the board, how to route it, and what limits and watches the work"
    )]
    fn new(
        base: Board,
        before: Joined,
        options: &'a BoardOptions,
        router: &'a mut Router,
        cancel: &'a CancelToken,
        stop: Stop,
        fill: &'a mut dyn FnMut(&mut Board) -> Result<(), Error>,
        progress: &'a mut dyn FnMut(Progress<'_>),
    ) -> Self {
        Self {
            base,
            before,
            options,
            router,
            cancel,
            stop,
            fill,
            progress,
            fills: 0,
            shifted: false,
            skipped: BTreeSet::new(),
            bonds: Vec::new(),
            reasons: BTreeMap::new(),
        }
    }

    fn board(&mut self, copper: &Copper) -> Result<Board, Error> {
        let mut board = self.base.clone();
        for (tracks, vias) in copper.values() {
            board.tracks.extend_from_slice(tracks);
            board.vias.extend_from_slice(vias);
        }
        if self.shifted || !copper.is_empty() {
            self.fills += 1;
            (self.progress)(Progress::FillingPours);
            (self.fill)(&mut board)?;
        }
        Ok(board)
    }

    fn route(
        &mut self,
        copper: &Copper,
        nets: NetSelect,
        job: Job,
        risks: &[RefillRisk],
        only: Option<&Pads>,
    ) -> Result<(Copper, Reply), Error> {
        let board = self.board(copper)?;
        let options = BoardOptions {
            nets,
            // Mending concerns other nets, and only the first job shifts copper.
            connection: self.options.connection.filter(|_| job != Job::Mend),
            movable: (self.options.movable.clone()).filter(|_| job == Job::First),
            ..self.options.clone()
        };
        let mut plan = Planner::new(&board, &options).plan(false)?;
        // Detours and withheld nets can change the signal geometry. Only
        // stitch once, after the final tracks and vias are known.
        if plan.request.ground_vias.is_some() {
            if job == Job::First {
                plan.request.validate().map_err(Error::Invalid)?;
            }
            plan.request.ground_vias = None;
        }
        plan.request.refill_risks = risks.to_vec();
        // Later jobs share what the first one leaves.
        plan.request.time_limit_ms = self.stop.left_ms();
        for net in &mut plan.request.nets {
            let pads = only.and_then(|only| {
                only.iter()
                    .find(|(id, _)| board.nets[**id].name == net.name)
            });
            let Some((_, pads)) = pads else {
                continue;
            };
            let ids: BTreeSet<String> = pads.iter().map(|pad| format!("pad:{pad}")).collect();
            let has = |id: &Option<String>| id.as_ref().is_some_and(|id| ids.contains(id));
            // A group without a pad is a plane to join by.
            net.groups.retain(|group| {
                group.iter().any(|end| has(&end.pad_id))
                    || group.iter().all(|end| end.pad_id.is_none())
            });
            let ends: BTreeSet<&str> = net
                .groups
                .iter()
                .flatten()
                .filter_map(|end| end.pad_id.as_deref())
                .collect();
            net.decoupling.retain(|pair| {
                ends.contains(pair.ic_pad_id.as_str())
                    && ends.contains(pair.capacitor_pad_id.as_str())
            });
        }
        let reply =
            (self.router).route_with(&plan.request, self.cancel, |event| (self.progress)(event))?;
        let id = |name: &String| board.nets.iter().position(|net| net.name == *name);
        let bonds = plan.bonds().into_iter();
        self.bonds
            .extend(bonds.map(|nets| nets.iter().filter_map(id).collect()));
        if job == Job::First {
            self.skipped.extend(plan.skipped.iter().map(|net| net.net));
        }
        for skipped in &plan.skipped {
            self.reasons.insert(skipped.net, skipped.reason.clone());
        }
        for open in &reply.unresolved {
            if let Some(net) = id(&open.net) {
                self.reasons.insert(net, reason(&reply, open));
            }
        }
        movable::apply(&mut self.base, &reply.moves);
        self.shifted |= !reply.moves.is_empty();
        let mut found = Copper::new();
        let (tracks, vias) = plan.copper(&board, &reply);
        for track in tracks {
            found
                .entry(track.net.unwrap_or_default())
                .or_default()
                .0
                .push(track);
        }
        for via in vias {
            found
                .entry(via.net.unwrap_or_default())
                .or_default()
                .1
                .push(via);
        }
        Ok((found, reply))
    }

    fn stitch(
        &mut self,
        state: &mut State,
        reply: &Reply,
    ) -> Result<Vec<crate::GroundViaReport>, Error> {
        let Some(rule) = &self.options.ground_vias else {
            return Ok(Vec::new());
        };
        if self.stop.cancelled() {
            return Err(Error::Cancelled);
        }
        let pairs: BTreeSet<_> = reply
            .differential_pairs
            .iter()
            .flat_map(|pair| [pair.positive_net.as_str(), pair.negative_net.as_str()])
            .collect();
        let board = &state.board;
        let signals: Vec<_> = board
            .vias
            .iter()
            .skip(self.base.vias.len())
            .filter_map(|via| {
                let name = &board.nets.get(via.net?)?.name;
                pairs
                    .contains(name.as_str())
                    .then(|| (name.clone(), shapes::point(via.position)))
            })
            .collect();
        if signals.is_empty() && rule.fences.is_empty() {
            return Ok(Vec::new());
        }
        let (vias, mut reports) = {
            let mut planner = Planner::new(board, self.options);
            planner.edge()?;
            planner.copper();
            planner.approve_vias_in_pads();
            planner.zones();
            planner.ground_rules()?;
            planner.request.validate().map_err(Error::Invalid)?;
            let planes = super::ground_regions(board, rule);
            let coverage = crate::stitch::reference(&planes, Region::covers);
            crate::stitch::place(
                &planner.request,
                &signals,
                None,
                coverage.as_ref(),
                &self.stop,
            )
        };
        if self.stop.cancelled() {
            return Err(Error::Cancelled);
        }
        if vias.is_empty() {
            return Ok(reports);
        }
        let net = board
            .nets
            .iter()
            .position(|net| net.name == rule.net)
            .expect("ground_planes checked the ground net");
        let mut trial = board.clone();
        trial.vias.extend(vias.iter().map(|via| {
            super::model_via(via, net, self.options.via_mask, self.options.via_protection)
        }));
        (self.progress)(Progress::FillingPours);
        if self.stop.cancelled() {
            return Err(Error::Cancelled);
        }
        (self.fill)(&mut trial)?;
        if self.stop.cancelled() {
            return Err(Error::Cancelled);
        }
        let after = Joined::new(&trial, self.options);
        let planes = super::ground_regions(&trial, rule);
        let contact = crate::stitch::reference(&planes, Region::covers)
            .is_some_and(|covers| reports.iter().filter_map(|r| r.ground_at).all(covers));
        if after.preserves(&state.after)
            && contact
            && super::stitch_checks::clear_of_pours(&trial, self.options, rule, &vias)
        {
            state.board = trial;
            state.after = after;
        } else {
            // Several signals can share a new via. Reports for barrels
            // already on the board remain valid when the trial is discarded.
            let rejected: BTreeSet<_> = vias.iter().map(|via| via.at).collect();
            for report in &mut reports {
                if report.ground_at.is_some_and(|at| rejected.contains(&at)) {
                    report.status = crate::GroundViaStatus::RefillRejected;
                    report.ground_at = None;
                }
            }
        }
        Ok(reports)
    }

    /// Joins what is lost of these nets with tracks and vias. A chosen net gets them for all its open connections,
    /// another one only between pads that were connected before.
    ///
    /// Gives the nets that got copper. The state stays when that joins nothing.
    fn mend(
        &mut self,
        state: &mut State,
        nets: &BTreeSet<NetId>,
        chosen: &BTreeSet<NetId>,
    ) -> Result<BTreeSet<NetId>, Error> {
        let mut copper = state.copper.clone();
        let mut mended = BTreeSet::new();
        // One job joins all pads that it has of a net, so each set of pads needs its own.
        for turn in 0.. {
            let mut free = BTreeSet::new();
            let mut only = Pads::new();
            for &net in state.lost.intersection(nets) {
                if chosen.contains(&net) {
                    free.extend((turn == 0).then_some(net));
                } else {
                    let mut sets = state.split.iter().filter(|(of, _)| *of == net);
                    only.extend(sets.nth(turn).cloned());
                }
            }
            if free.is_empty() && only.is_empty() || self.stop.finished() {
                break;
            }
            (self.progress)(Progress::Mending);
            let nets = free.into_iter().chain(only.keys().copied()).collect();
            let nets = NetSelect::Nets(nets);
            let (found, _) = self.route(&copper, nets, Job::Mend, &[], Some(&only))?;
            for (net, (tracks, vias)) in found {
                let own = copper.entry(net).or_default();
                own.0.extend(tracks);
                own.1.extend(vias);
                mended.insert(net);
            }
        }
        if mended.is_empty() {
            return Ok(mended);
        }
        let next = self.check(copper)?;
        if next.cost.0 >= state.cost.0 {
            return Ok(BTreeSet::new());
        }
        *state = next;
        Ok(mended)
    }

    fn check(&mut self, copper: Copper) -> Result<State, Error> {
        if self.cancel.is_cancelled() {
            return Err(Error::Cancelled);
        }
        let board = self.board(&copper)?;
        let after = Joined::new(&board, self.options);
        let mut parts: BTreeMap<usize, (NetId, BTreeSet<Option<usize>>)> = BTreeMap::new();
        let mut pads: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
        for (pad, &piece) in &self.before.pads {
            // Pads do not change, but the function that fills the pours can do anything.
            let now = after.pads.get(pad).map(|&piece| after.islands[piece]);
            let net = self.before.pieces[piece].net;
            let entry = parts.entry(self.before.islands[piece]);
            entry.or_insert((net, BTreeSet::new())).1.insert(now);
            let set = pads.entry(self.before.islands[piece]).or_default();
            set.insert(*pad);
        }
        pads.retain(|island, _| parts.get(island).is_some_and(|(_, parts)| parts.len() > 1));
        let split = || parts.values().filter(|(_, parts)| parts.len() > 1);
        let open = after
            .parts
            .values()
            .map(|parts| parts.saturating_sub(1))
            .sum();
        Ok(State {
            lost: split().map(|(net, _)| *net).collect(),
            split: pads
                .into_iter()
                .filter_map(|(island, pads)| Some((parts.get(&island)?.0, pads)))
                .collect(),
            cost: (split().map(|(_, parts)| parts.len() - 1).sum(), open),
            copper,
            board,
            after,
        })
    }

    fn with_bonds(&self, nets: impl Iterator<Item = NetId>) -> BTreeSet<NetId> {
        let mut nets: BTreeSet<NetId> = nets.collect();
        loop {
            let count = nets.len();
            for bond in &self.bonds {
                if !bond.is_disjoint(&nets) {
                    nets.extend(bond);
                }
            }
            if nets.len() == count {
                return nets;
            }
        }
    }

    /// The new copper that parted something, by net: the pieces between two parts or beside a pad that fell off, or
    /// when there are none, all pieces in the pour.
    fn blame(&self, state: &State, spread: i64) -> BTreeMap<NetId, Vec<Place>> {
        let layers = self.base.copper_layers();
        let mut blamed: BTreeMap<NetId, Vec<Place>> = BTreeMap::new();
        for &lost in &state.lost {
            let old: Vec<&(usize, Region)> = self
                .before
                .pieces
                .iter()
                .filter(|piece| piece.net == lost && piece.pour.is_some())
                .flat_map(|piece| &piece.copper)
                .collect();
            let now: Vec<(usize, &Piece)> = state
                .after
                .pieces
                .iter()
                .enumerate()
                .filter(|(_, piece)| {
                    piece.net == lost && (piece.pour.is_some() || piece.pad.is_some())
                })
                .collect();
            let own = self.base.zones.iter().enumerate();
            let own = own.filter(|(_, zone)| zone.net == Some(lost) && is_pour(zone));
            let own = own.flat_map(|(index, zone)| {
                let rules = ZoneRules::of(self.options, index, zone);
                [rules.clearance, rules.min_width]
            });
            let least = (self.options.pours.min_width).max(self.options.rules.clearance);
            let clearance = own.fold(least, i64::max);
            let mut near = Vec::new();
            let mut inside = Vec::new();
            for (&net, copper) in state.copper.iter().filter(|(net, _)| **net != lost) {
                for (layer, line, width) in items(copper, &layers) {
                    if !old
                        .iter()
                        .any(|(own, area)| *own == layer && area.is_near(line, width / 2.0))
                    {
                        continue;
                    }
                    let reach = width / 2.0 + clearance as f64 + SLACK;
                    let parts: BTreeSet<usize> = now
                        .iter()
                        .filter(|(_, piece)| {
                            let reach = if piece.pad.is_some() {
                                PAD_REACH
                            } else {
                                reach
                            };
                            let mut copper = piece.copper.iter();
                            copper.any(|(own, area)| *own == layer && area.is_near(line, reach))
                        })
                        .map(|&(index, _)| state.after.islands[index])
                        .collect();
                    let margin = (width / 2.0) as i64 + 3 * spread * self.options.grid;
                    let place = (
                        layers[layer].key(),
                        [
                            line[0][0].min(line[1][0]) - margin,
                            line[0][1].min(line[1][1]) - margin,
                            line[0][0].max(line[1][0]) + margin,
                            line[0][1].max(line[1][1]) + margin,
                        ],
                    );
                    if parts.len() > 1 {
                        near.push((net, place));
                    } else {
                        inside.push((net, place));
                    }
                }
            }
            for (net, place) in if near.is_empty() { inside } else { near } {
                let places = blamed.entry(net).or_default();
                if !places.contains(&place) {
                    places.push(place);
                }
            }
        }
        blamed
    }

    /// Takes nets out until nothing is lost, and puts back those that did no harm. Of the others it puts back what it can,
    /// unless they belong with another net.
    fn withhold(&mut self, state: &mut State) -> Result<BTreeSet<NetId>, Error> {
        let mut out = Copper::new();
        let limit = self.fills + MAX_FILLS;
        while state.cost.0 > 0 && !state.copper.is_empty() {
            let blamed = self.blame(state, 1);
            let worst = blamed
                .iter()
                .max_by_key(|(net, places)| (places.len(), std::cmp::Reverse(**net)))
                .map(|(net, _)| *net);
            let nets = match worst {
                Some(net) if self.fills < limit => self.with_bonds([net].into_iter()),
                _ => state.copper.keys().copied().collect(),
            };
            let mut copper = state.copper.clone();
            let gone = copper.extract_if(.., |net, _| nets.contains(net));
            out.extend(gone);
            *state = self.check(copper)?;
        }
        let mut withheld = BTreeSet::new();
        let mut links = Vec::new();
        while let Some((&net, _)) = out.first_key_value() {
            let nets = self.with_bonds([net].into_iter());
            let back: Copper = out.extract_if(.., |net, _| nets.contains(net)).collect();
            if self.fills < limit {
                let mut copper = state.copper.clone();
                copper.extend(back.clone());
                let next = self.check(copper)?;
                if next.cost.0 == 0 {
                    *state = next;
                    continue;
                }
            }
            for (net, copper) in back {
                withheld.insert(net);
                if nets.len() == 1 {
                    links.push((net, self.links(net, copper)));
                }
            }
        }
        // A supply with many connections does not have to go for one of them.
        let limit = self.fills + MAX_FILLS;
        for (net, links) in links {
            if links.len() > 1 {
                self.put_back(state, net, links, limit)?;
            }
        }
        Ok(withheld)
    }

    /// Puts as many of these connections of a net on the board as nothing is lost by. It halves them to find those that
    /// do harm.
    fn put_back(
        &mut self,
        state: &mut State,
        net: NetId,
        links: Vec<Wires>,
        limit: usize,
    ) -> Result<(), Error> {
        // The whole net is known to do harm.
        let mut waiting = halves(links);
        while let Some(links) = waiting.pop() {
            if self.fills >= limit {
                break;
            }
            let mut copper = state.copper.clone();
            let own = copper.entry(net).or_default();
            for (tracks, vias) in &links {
                own.0.extend_from_slice(tracks);
                own.1.extend_from_slice(vias);
            }
            let next = self.check(copper)?;
            if next.cost.0 == 0 {
                *state = next;
            } else if links.len() > 1 {
                waiting.extend(halves(links));
            }
        }
        Ok(())
    }

    /// The new copper of a net, parted at its pads.
    fn links(&self, net: NetId, (tracks, vias): Wires) -> Vec<Wires> {
        let pads: Vec<&Region> = (self.before.pieces.iter())
            .filter(|piece| piece.net == net && piece.pad.is_some())
            .flat_map(|piece| piece.copper.iter().map(|(_, area)| area))
            .collect();
        let tracks = tracks.into_iter().map(|track| {
            let line = shapes::track(&track).0;
            let ends = [line.first(), line.last()].map(|at| at.copied().unwrap_or_default());
            (ends, track.width, (vec![track], Vec::new()))
        });
        let vias = vias.into_iter().map(|via| {
            let at = shapes::point(via.position);
            ([at; 2], via.diameter, (Vec::new(), vec![via]))
        });
        let mut links: Vec<Vec<([Point; 2], i64, Wires)>> = Vec::new();
        for item in tracks.chain(vias) {
            let meets = |other: &([Point; 2], i64, Wires)| {
                let touch = |ends: [Point; 2], line: [Point; 2], width: i64| {
                    ends.into_iter().any(|at| {
                        distance_squared(at, at, line[0], line[1]) <= (width as f64 / 2.0).powi(2)
                            && !pads.iter().any(|pad| pad.is_near([at; 2], 0.0))
                    })
                };
                touch(item.0, other.0, other.1) || touch(other.0, item.0, item.1)
            };
            let mut link: Vec<_> = links
                .extract_if(.., |link| link.iter().any(meets))
                .flatten()
                .collect();
            link.push(item);
            links.push(link);
        }
        links
            .into_iter()
            .map(|link| {
                let mut all = Wires::default();
                for (_, _, (tracks, vias)) in link {
                    all.0.extend(tracks);
                    all.1.extend(vias);
                }
                all
            })
            .collect()
    }
}

/// Why the router left a net open. The results of its pair or group say more than the net itself.
fn reason(reply: &Reply, open: &Unresolved) -> OpenReason {
    let pair = || {
        let mut pairs = reply.differential_pairs.iter();
        let pair = pairs.find(|pair| [&pair.positive_net, &pair.negative_net].contains(&&open.net));
        let problem = pair?.reason?;
        Some(OpenReason::Pair { problem })
    };
    let length = || {
        let groups = reply.length_matches.iter();
        let groups = groups.filter(|group| group.nets.contains(&open.net));
        let problems = groups.filter_map(|group| group.reason);
        // The group that failed by itself says more than those that went with it.
        let problem = problems.min_by_key(|why| *why == LengthFailure::RelatedNetFailed)?;
        Some(OpenReason::Length { problem })
    };
    let more = match open.failure {
        Failure::DifferentialPair => pair().or_else(length),
        Failure::LengthMatch => length(),
        Failure::PadExit | Failure::BlockedFrontier | Failure::SearchBudget | Failure::NoPath => {
            None
        }
    };
    more.unwrap_or_else(|| OpenReason::Router(open.clone()))
}

/// Two halves, without those that are empty.
fn halves(mut links: Vec<Wires>) -> Vec<Vec<Wires>> {
    let second = links.split_off(links.len() / 2);
    let mut halves = vec![links, second];
    halves.retain(|half| !half.is_empty());
    halves
}

/// The straight pieces of new copper: layer, ends and width.
fn items<'a>(
    (tracks, vias): &'a (Vec<Track>, Vec<Via>),
    layers: &'a [ecad_model::layer::Layer],
) -> impl Iterator<Item = (usize, [Point; 2], f64)> + 'a {
    let tracks = tracks.iter().filter_map(|track| {
        let layer = layers.iter().position(|layer| *layer == track.layer)?;
        let line = shapes::track(track).0;
        Some((layer, [*line.first()?, *line.last()?], track.width as f64))
    });
    let vias = vias.iter().flat_map(|via| {
        let at = shapes::point(via.position);
        (0..layers.len()).map(move |layer| (layer, [at, at], via.diameter as f64))
    });
    tracks.chain(vias)
}
