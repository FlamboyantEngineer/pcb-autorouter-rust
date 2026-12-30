//! Shorten connected signal traces without routing their nets again.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use ecad_edit::{Change, Snapshot};
use ecad_model::geometry::Shape;
use ecad_model::layer::Layer;

use super::{BoardOptions, LIMIT, MAX_TRACK, NetKind, Plan, impossible, point, select, shapes};
use crate::geometry::Geometry;
use crate::router::Stop;
use crate::{CancelToken, Error, Net, Pass, QualityMetrics, Track, Via, quality};

/// A proposal for one snapshot. Apply its changes together with the host's edit checks.
#[derive(Debug, Default)]
pub struct TrackOptimization {
    /// Only the tracks that changed, with removals by source id.
    pub changes: Vec<Change>,
    /// Measurements of each affected net before and after the edits.
    pub improved: BTreeMap<String, (QualityMetrics, QualityMetrics)>,
    /// The other selected nets and why their tracks stayed.
    pub skipped: BTreeMap<String, &'static str>,
}

struct Signal<'a> {
    net: Net,
    ids: Vec<&'a str>,
    tracks: Vec<Track>,
    vias: Vec<Via>,
}

impl Signal<'_> {
    fn propose(
        &self,
        mut after: Vec<Track>,
        layers: &BTreeMap<String, Layer>,
        result: &mut TrackOptimization,
    ) {
        let metrics = (
            quality::measure(&self.tracks, &self.vias),
            quality::measure(&after, &self.vias),
        );
        result.improved.insert(self.net.name.clone(), metrics);
        // Equal segments can have different source ids. Match each at most once.
        for (track, &id) in self.tracks.iter().zip(&self.ids) {
            if let Some(i) = after.iter().position(|other| other == track) {
                after.remove(i);
            } else {
                result
                    .changes
                    .push(Change::RemoveTrack { id: id.to_owned() });
            }
        }
        result
            .changes
            .extend(after.into_iter().map(|track| Change::AddTrack {
                layer: layers[&track.layer],
                width: track.width_nm,
                shape: Shape::Line {
                    start: shapes::model_point(track.start),
                    end: shapes::model_point(track.end),
                },
                net: Some(track.net),
            }));
    }
}

fn candidates<'a>(
    on: &'a Snapshot,
    options: &BoardOptions,
    plan: &Plan,
    skipped: &mut BTreeMap<String, &'static str>,
) -> Vec<Signal<'a>> {
    let board = &on.board;
    let kinds = NetKind::all(board);
    // An unresolved scope can include any signal, even one whose name
    // does not suggest a length constraint.
    let mut constrained = BTreeSet::new();
    for rule in board.length_rules.iter().filter(|rule| rule.enabled) {
        if rule.nets.is_empty()
            || !rule.xsignals.is_empty()
            || rule.nets.iter().any(|&net| net >= board.nets.len())
        {
            for id in options.chosen(board) {
                skipped.insert(
                    board.nets[id].name.clone(),
                    "unresolved length rule or xSignal",
                );
            }
            return Vec::new();
        }
        constrained.extend(rule.nets.iter().copied());
    }
    let mut names = HashMap::new();
    for net in &board.nets {
        *names.entry(&net.name).or_insert(0) += 1;
    }
    let mut counts = HashMap::new();
    for id in on.ids.tracks.iter().flatten() {
        *counts.entry(id).or_insert(0) += 1;
    }
    let mut pads = vec![0usize; board.nets.len()];
    for pad in &board.pads {
        if let Some(count) = pad.net.and_then(|id| pads.get_mut(id)) {
            *count += 1;
        }
    }
    let mut by_net = vec![Vec::new(); board.nets.len()];
    for (index, track) in board.tracks.iter().enumerate() {
        if let Some(indices) = track.net.and_then(|id| by_net.get_mut(id)) {
            indices.push(index);
        }
    }
    let mut vias = vec![Vec::new(); board.nets.len()];
    for via in &board.vias {
        if let Some(group) = via.net.and_then(|id| vias.get_mut(id)) {
            group.push(via);
        }
    }
    let open: BTreeSet<_> = plan
        .request
        .nets
        .iter()
        .map(|net| &net.name)
        .chain(plan.skipped.iter().map(|item| &board.nets[item.net].name))
        .collect();
    let mut signals = Vec::new();
    for id in options.chosen(board) {
        let name = &board.nets[id].name;
        let mut rules = options.sizes(&board.nets[id]);
        if plan.request.layers.len() == 1 {
            rules.via_diameter = super::NetRule::default().via_diameter;
            rules.via_drill = super::NetRule::default().via_drill;
        }
        let reason = if name.is_empty() || names[name] != 1 {
            Some("missing or ambiguous net name")
        } else if by_net[id].is_empty() {
            Some("no tracks")
        } else if pads[id] < 2 || open.contains(name) {
            Some("no complete route between pads")
        } else if kinds[id] != NetKind::Signal
            || options
                .ground_vias
                .as_ref()
                .is_some_and(|rule| &rule.net == name)
            || options
                .kinds
                .get(&id)
                .is_some_and(|kind| *kind != NetKind::Signal)
            || options
                .passes
                .get(&id)
                .is_some_and(|pass| *pass != Pass::Other)
            || constrained.contains(&id)
            || select::find(&options.impedance, &select::names(name)).is_some()
        {
            Some("protected net or length rule")
        } else if impossible(&rules).is_some() {
            Some("invalid routing sizes")
        } else {
            None
        };
        if let Some(reason) = reason {
            skipped.insert(name.clone(), reason);
            continue;
        }
        let mut signal = Signal {
            net: Net {
                name: name.clone(),
                pass: Pass::Other,
                width_nm: rules.track_width,
                clearance_nm: rules.clearance,
                ..Net::default()
            },
            tracks: Vec::new(),
            ids: Vec::new(),
            vias: Vec::new(),
        };
        for &index in &by_net[id] {
            let Some(key) = on.ids.tracks.get(index).and_then(Option::as_ref) else {
                break;
            };
            let track = &board.tracks[index];
            let Shape::Line { start, end } = track.shape else {
                break;
            };
            let (start, end) = (point(start), point(end));
            let layer = track.layer.key();
            if key.is_empty()
                || counts[key] != 1
                || track.component.is_some()
                || !plan.request.routing_layers.contains(&layer)
                || !(1..=MAX_TRACK).contains(&track.width)
                || !LIMIT.contains(start)
                || !LIMIT.contains(end)
                || !crate::octilinear::is_segment(start, end)
            {
                break;
            }
            signal.ids.push(key);
            signal.tracks.push(Track {
                net: name.clone(),
                layer,
                start,
                end,
                width_nm: track.width,
            });
        }
        if signal.tracks.len() != by_net[id].len() {
            skipped.insert(name.clone(), "locked, unidentified or unsupported tracks");
            continue;
        }
        // Vias count in the measurements but remain native copper in the search.
        for via in &vias[id] {
            signal.vias.push(Via {
                net: name.clone(),
                at: point(via.position),
                diameter_nm: via.diameter,
                drill_nm: via.drill,
            });
        }
        signals.push(signal);
    }
    signals
}

/// Propose simpler tracks for the connected signals in [`BoardOptions::nets`].
/// Leaves vias, parts, locked tracks and constrained nets in place. The input
/// snapshot is unchanged. A pad-to-pad selection cannot replace a whole net.
///
/// # Errors
/// As [`Plan::new`] and [`super::fill_pours`], or [`Error::Cancelled`] if cancelled.
pub fn optimize_tracks(
    on: &Snapshot,
    options: &BoardOptions,
    cancel: &CancelToken,
) -> Result<TrackOptimization, Error> {
    let stop = Stop::new(cancel.clone(), crate::clock::system, options.time_limit_ms);
    if stop.cancelled() {
        return Err(Error::Cancelled);
    }
    let mut result = TrackOptimization::default();
    let mut plan = Plan::new(&on.board, options)?;
    if let Some([pad, _]) = options.connection {
        if let Some(net) = on.board.pads[pad].net {
            result
                .skipped
                .insert(on.board.nets[net].name.clone(), "select a whole net");
        }
        return Ok(result);
    }
    let signals = candidates(on, options, &plan, &mut result.skipped);
    let names: BTreeSet<_> = signals.iter().map(|signal| &signal.net.name).collect();
    let request = &mut plan.request;
    // Keep endpoints in the source's native resolution, even on boards
    // whose tracks predate the routing grid.
    if options.track_grid.is_none() {
        request.track_grid_nm = Some([1, 1]);
    }
    // The simplifier treats native contacts as fixed. Reinsert eligible lines
    // as routed copper so each signal can change its own lines while every
    // peer still sees their full width and clearance.
    request.obstacles.retain(|item| {
        !names.contains(&item.net)
            || !item
                .item_id
                .as_deref()
                .is_some_and(|key| key.starts_with("track:"))
    });
    request
        .corner_guards
        .retain(|guard| !names.contains(&guard.net));
    let layers = on
        .board
        .copper_layers()
        .into_iter()
        .map(|layer| (layer.key(), layer))
        .collect();
    let mut geometry = Geometry::new(request);
    for signal in &signals {
        geometry.add_net(&signal.net, &signal.tracks, &[]);
    }
    let mut probes = crate::route::CLEANUP_PROBES;
    for signal in &signals {
        if stop.cancelled() {
            return Err(Error::Cancelled);
        }
        if let Some(candidate) = quality::simplify(
            request,
            &signal.net,
            &geometry,
            &signal.tracks,
            &[],
            &stop,
            &mut probes,
        ) {
            // Subsequent nets must clear both the original and the proposal.
            geometry.add_net(&signal.net, &candidate.tracks, &[]);
            signal.propose(candidate.tracks, &layers, &mut result);
        } else {
            let reason = if stop.ended() || probes == 0 {
                "optimization budget reached"
            } else {
                "no safe improvement found"
            };
            result.skipped.insert(signal.net.name.clone(), reason);
        }
    }
    if stop.cancelled() {
        return Err(Error::Cancelled);
    }
    if !result.changes.is_empty() {
        let reason = match on.with(&result.changes) {
            Err(_) => Some("could not match proposed changes to the snapshot"),
            Ok(mut edited) => {
                let safe =
                    super::checked::preserves_connections(&on.board, &mut edited.board, options)?;
                (!safe).then_some("replacements would disconnect pads after refilling pours")
            }
        };
        if let Some(reason) = reason {
            result.changes.clear();
            result
                .skipped
                .extend(result.improved.into_keys().map(|net| (net, reason)));
            result.improved = BTreeMap::new();
        }
    }
    if stop.cancelled() {
        return Err(Error::Cancelled);
    }
    Ok(result)
}
