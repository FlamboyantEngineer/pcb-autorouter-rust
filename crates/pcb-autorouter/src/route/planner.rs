use std::collections::{BTreeMap, BTreeSet, HashSet};

use crate::geometry::{BlockerKey, crossing};
use crate::octilinear::{DIRECTIONS, is_segment};
use crate::protocol::{BlockReason, Blocker, Failure, Fanout};
use crate::search::Frontier;

use super::{
    Copper, Geometry, Grid, Instant, Metrics, Net, Pass, Point, Prepared, Request, Reverse,
    Terminal, routing_layers,
};

const TERMINALS_PER_GROUP: usize = 12;
const GROUPS_PER_NET: usize = 48;
const CROSSING_NET_LIMIT: usize = 256;

/// The net and the id of a thing in the way, the layer, the rule, and whether this job laid it.
type Met = (String, Option<String>, usize, BlockReason, bool);

#[derive(Clone, Default)]
pub(super) struct Evidence {
    pub(super) oversized: usize,
    pub(super) empty_anchors: usize,
    pub(super) enclosed_anchors: usize,
    pub(super) frontier: usize,
    pub(super) budget_limited: bool,
    pub(super) searched: usize,
    /// How often each thing was met, and where first.
    observed: BTreeMap<Met, (usize, Point)>,
    segments: BTreeMap<(String, usize, [Point; 2]), usize>,
}

impl Evidence {
    pub(super) fn kind(&self) -> Failure {
        if self.enclosed_anchors > 0 || (self.empty_anchors > 0 && self.frontier == 0) {
            Failure::PadExit
        } else if self.budget_limited || (self.oversized > 0 && self.searched == 0) {
            Failure::SearchBudget
        } else if self.frontier > 0 {
            Failure::BlockedFrontier
        } else {
            Failure::NoPath
        }
    }

    pub(super) fn ranked_provisional(&self) -> Vec<(&str, usize)> {
        let mut by_net: BTreeMap<&str, usize> = BTreeMap::new();
        for ((net, _, _, _, provisional), &(hits, _)) in &self.observed {
            if *provisional && !net.is_empty() {
                *by_net.entry(net).or_default() += hits;
            }
        }
        let mut ranked: Vec<_> = by_net.into_iter().collect();
        ranked.sort_by_key(|&(net, hits)| (Reverse(hits), net));
        ranked
    }

    pub(super) fn blockers(&self, request: &Request) -> Vec<Blocker> {
        let mut ranked: Vec<_> = self.observed.iter().collect();
        ranked.sort_by_key(|(key, (hits, _))| (Reverse(*hits), *key));
        ranked
            .into_iter()
            .take(24)
            .map(|((net, item_id, layer, reason, _), &(hits, at))| Blocker {
                net: net.clone(),
                item_id: item_id.clone(),
                layer: request.layers[*layer].clone(),
                reason: *reason,
                hits,
                at,
            })
            .collect()
    }

    pub(super) fn branch_hits(
        &self,
        request: &Request,
        net: &Net,
        copper: &Copper,
        row: &super::repair::Branch,
    ) -> usize {
        let hits = |layer, segment| {
            self.segments
                .get(&(net.name.clone(), layer, segment))
                .copied()
                .unwrap_or_default()
        };
        let tracks: usize = copper.tracks[row.tracks.clone()]
            .iter()
            .map(|track| {
                request
                    .layers
                    .iter()
                    .position(|layer| *layer == track.layer)
                    .map_or(0, |layer| hits(layer, [track.start, track.end]))
            })
            .sum();
        let vias: usize = copper.vias[row.vias.clone()]
            .iter()
            .map(|via| {
                (0..request.layers.len())
                    .map(|layer| hits(layer, [via.at, via.at]))
                    .sum::<usize>()
            })
            .sum();
        tracks + vias
    }

    /// Adds what was met at a place.
    fn add<'a>(&mut self, at: Point, keys: impl IntoIterator<Item = BlockerKey<'a>>) {
        for key in keys.into_iter().collect::<BTreeSet<_>>() {
            let item = (
                key.net.to_owned(),
                key.item_id.map(str::to_owned),
                key.layer,
                key.reason,
                key.provisional,
            );
            if self.observed.len() < 512 || self.observed.contains_key(&item) {
                self.observed.entry(item).or_insert((0, at)).0 += 1;
            }
            if let Some(segment) = key.segment {
                let item = (key.net.to_owned(), key.layer, segment);
                if self.segments.len() < 512 || self.segments.contains_key(&item) {
                    *self.segments.entry(item).or_default() += 1;
                }
            }
        }
    }

    pub(super) fn inspect_frontier(
        &mut self,
        grid: &Grid,
        geometry: &Geometry<'_>,
        net: &Net,
        frontier: Vec<Frontier>,
    ) {
        self.frontier += usize::from(!frontier.is_empty());
        for sample in frontier {
            let at = grid.point(sample.node);
            let layer = grid.layers[grid.xyz(sample.node).2];
            for direction in 0..8 {
                if sample.rejected & (1 << direction) != 0 {
                    let next = grid
                        .transition(sample.node, direction)
                        .expect("in-grid frontier edge");
                    let to = grid.point(next);
                    self.add(to, geometry.trace_blockers(net, layer, at, to));
                }
            }
            if sample.rejected & (1 << 8) != 0 {
                self.add(at, geometry.via_blockers(net, layer, at));
            }
        }
    }

    pub(super) fn inspect_pad(
        &mut self,
        request: &Request,
        geometry: &Geometry<'_>,
        net: &Net,
        layers: &[usize],
        terminals: &[&Terminal],
    ) {
        for terminal in terminals.iter().take(TERMINALS_PER_GROUP) {
            let at = terminal.position();
            for &layer in layers {
                if !terminal.via_only && !terminal.layers.contains(&request.layers[layer]) {
                    continue;
                }
                for distance in [request.grid_nm, request.grid_nm * 3] {
                    for (dx, dy) in DIRECTIONS {
                        let to = [
                            at[0] + i64::from(dx) * distance,
                            at[1] + i64::from(dy) * distance,
                        ];
                        self.add(to, geometry.trace_blockers(net, layer, at, to));
                        if layers.len() > 1 || terminal.via_only {
                            self.add(to, geometry.via_blockers(net, layer, to));
                        }
                    }
                }
            }
        }
    }
}

#[derive(Default)]
struct Scarcity {
    exits: u16,
    preferred: u16,
    vias: u16,
}

fn group_scarcity(
    request: &Request,
    fixed: &Geometry<'_>,
    net: &Net,
    layers: &[usize],
    group: &[Terminal],
) -> Scarcity {
    let mut exits = HashSet::new();
    let mut vias = HashSet::new();
    let mut preferred = HashSet::new();
    let length = (request.grid_nm * 3).max(net.width_nm + net.clearance_nm);
    for terminal in group.iter().take(TERMINALS_PER_GROUP) {
        let at = terminal.position();
        for &layer in layers {
            if !terminal.via_only && !terminal.layers.contains(&request.layers[layer]) {
                continue;
            }
            for (direction, (dx, dy)) in DIRECTIONS.into_iter().enumerate() {
                let to = [
                    at[0] + i64::from(dx) * length,
                    at[1] + i64::from(dy) * length,
                ];
                if fixed.track_clear(net, layer, at, to) {
                    exits.insert((layer, direction));
                    if layers.len() > 1 && !vias.contains(&to) && fixed.terminal_via_clear(net, to)
                    {
                        vias.insert(to);
                    }
                }
            }
            if let Some((axis, id)) = terminal
                .breakout_axis
                .zip(terminal.pad_id.as_deref())
                .filter(|(axis, _)| is_segment([0, 0], *axis))
            {
                let norm = (axis[0] as f64).hypot(axis[1] as f64);
                for sign in [-1.0, 1.0] {
                    let ray = axis.map(|n| sign * n as f64 / norm);
                    let distance = fixed.pad_exit_distance(layer, id, at, ray) + length as f64;
                    let to = [
                        at[0] + (ray[0] * distance).round() as i64,
                        at[1] + (ray[1] * distance).round() as i64,
                    ];
                    if fixed.track_clear(net, layer, at, to) {
                        preferred.insert((layer, usize::from(sign > 0.0)));
                    }
                }
            }
        }
    }
    Scarcity {
        exits: exits.len() as u16,
        preferred: if group
            .iter()
            .any(|terminal| terminal.breakout_axis.is_some())
        {
            preferred.len() as u16
        } else {
            u16::MAX
        },
        vias: if layers.len() > 1 {
            vias.len() as u16
        } else {
            u16::MAX
        },
    }
}

/// The order of the nets. `criticality` decides within a pass and a place that the request gives: higher is first.
pub(super) fn order(board: &Prepared<'_>, criticality: &[i8], metrics: &mut Metrics) -> Vec<usize> {
    let started = Instant::now();
    let request = board.request;
    let geometry = board.geometry();
    let mut multiway_pass = [false; 3];
    for net in &request.nets {
        multiway_pass[net.pass as usize] |= net.groups.len() > 2;
    }
    let endpoints: Vec<_> = request
        .nets
        .iter()
        .map(|net| {
            let mut groups: Vec<_> = net
                .groups
                .iter()
                .filter_map(|group| group.iter().map(Terminal::position).min())
                .collect();
            groups.sort_unstable();
            groups
        })
        .collect();
    let mut order: Vec<_> = (0..request.nets.len()).collect();
    order.sort_by_cached_key(|&index| {
        let net = &request.nets[index];
        let points = &endpoints[index];
        let netclass_order = request.netclass_order.get(&net.name).copied().unwrap_or(0);
        let package_priority = net
            .groups
            .iter()
            .flatten()
            .filter_map(|terminal| {
                terminal.fanout.map(|hint| match hint {
                    Fanout::Peripheral { .. } => 0,
                    Fanout::BgaInterior { .. } => 1,
                })
            })
            .max()
            .unwrap_or(2);
        if multiway_pass[net.pass as usize] {
            // A pad probe is local. In a multiway pass it cannot tell which
            // partial branch will occupy a corridor used by another net.
            // Keep the established net order for that pass.
            return (
                net.pass,
                net.decoupling.is_empty(),
                netclass_order,
                Reverse(criticality[index]),
                package_priority,
                0,
                0,
                0,
                Reverse(0),
                Vec::new(),
                &net.name,
            );
        }
        let layers = routing_layers(request, net);
        let scarcity = net
            .groups
            .iter()
            .take(GROUPS_PER_NET)
            .map(|group| group_scarcity(request, &geometry, net, &layers, group))
            .min_by_key(|score| (score.exits, score.preferred, score.vias))
            .unwrap_or(Scarcity {
                exits: u16::MAX,
                preferred: u16::MAX,
                vias: u16::MAX,
            });
        metrics.constrained_nets += usize::from(scarcity.exits <= 2 || scarcity.preferred == 1);
        let demand = match points.as_slice() {
            &[a, b] if request.nets.len() <= CROSSING_NET_LIMIT => endpoints
                .iter()
                .enumerate()
                .filter(|(other, points)| match points.as_slice() {
                    &[c, d] => request.nets[*other].pass == net.pass && crossing([a, b], [c, d]),
                    _ => false,
                })
                .count(),
            _ => 0,
        };
        let position = if net.pass == Pass::Fast {
            let mut rows: Vec<_> = points.iter().map(|&[x, y]| [y, x]).collect();
            rows.sort_unstable();
            rows
        } else {
            points.clone()
        };
        (
            net.pass,
            net.decoupling.is_empty(),
            netclass_order,
            Reverse(criticality[index]),
            package_priority,
            scarcity.exits,
            scarcity.preferred,
            scarcity.vias,
            Reverse(demand),
            position,
            &net.name,
        )
    });
    metrics.scarcity_planning_us = started.elapsed().as_micros();
    order
}
