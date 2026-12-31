//! Nets whose length or impedance matters.

use std::collections::{BTreeMap, BTreeSet};

use ecad_model::board::{Board, LengthRule, LengthRuleKind, NetId};
use ecad_model::layer::Layer;
use ecad_model::length::{LengthOptions, NetLengths, PadToPad, compute_nets};
use serde::{Deserialize, Serialize};

use super::islands::islands;
use super::{LengthRuleProblem, MAX_TRACK, OpenReason, PathProblem, Planner, select};
use crate::protocol::{LengthMatch, Pass, Terminal};

/// Sizes that give a net its impedance on one layer beside a ground plane. They come from the board maker, or from
/// [`ecad_model::impedance`].
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Impedance {
    /// The layer of the track.
    pub layer: Layer,
    /// Its width, in nanometres.
    pub width: i64,
    /// For a differential pair, the space between its two tracks on this layer. `None`: as on the others.
    pub gap: Option<i64>,
}

/// The longest that a request can ask for, in nanometres.
const MAX_LENGTH: i64 = 4_000_000_000;

/// A rule with the nets it governs.
pub(super) type Applied<'a> = (&'a LengthRule, BTreeSet<NetId>);

/// Explicitly selected nets count even when their names look like power rails.
pub(super) fn measure(board: &Board, nets: &[NetId]) -> Vec<NetLengths> {
    let options = LengthOptions {
        skip_power: false,
        ..LengthOptions::default()
    };
    compute_nets(board, options, nets)
}

/// Measure only the fixed partners of requested nets, once for all groups.
fn partners(
    board: &Board,
    rules: &[Applied<'_>],
    requested: &BTreeMap<NetId, usize>,
    unjoined: &BTreeSet<NetId>,
) -> BTreeMap<NetId, Vec<PadToPad>> {
    let groups = rules.iter().filter(|(rule, nets)| {
        !rule.within_pairs
            && matches!(rule.kind, LengthRuleKind::Matched | LengthRuleKind::Skew)
            && nets.iter().any(|id| requested.contains_key(id))
    });
    let ids: Vec<_> = groups
        .flat_map(|(_, nets)| nets.iter().copied())
        .filter(|id| !requested.contains_key(id) && !unjoined.contains(id))
        .collect();
    measure(board, &ids)
        .into_iter()
        .map(|net| (net.net, net.pairs))
        .collect()
}

/// The rules that count: of the rules of one kind only one applies to a net. That
/// is the one with the lowest priority number, and among those without a number the last one.
pub(super) fn applied(board: &Board) -> Vec<Applied<'_>> {
    let rules: Vec<&LengthRule> = board
        .length_rules
        .iter()
        .filter(|rule| rule.enabled && bounds_length(rule))
        .collect();
    let order = |index: usize| {
        let priority = rules[index].priority;
        (priority.is_none(), priority, std::cmp::Reverse(index))
    };
    let mut best: BTreeMap<(NetId, u8), usize> = BTreeMap::new();
    for (index, rule) in rules.iter().enumerate() {
        for &net in rule.nets.iter().filter(|&&net| net < board.nets.len()) {
            let best = best.entry((net, rule.kind as u8)).or_insert(index);
            if order(index) < order(*best) {
                *best = index;
            }
        }
    }
    let nets = |index: usize, rule: &LengthRule| {
        let own = |net: &NetId| best.get(&(*net, rule.kind as u8)) == Some(&index);
        rule.nets.iter().copied().filter(own).collect()
    };
    rules
        .iter()
        .enumerate()
        .map(|(index, rule)| (*rule, nets(index, rule)))
        .collect()
}

/// How far lengths stay from the limits of a rule, where there is room for that.
const ROOM: i64 = 100_000;

/// The numbers of a rule, inside what a request can hold.
pub(super) struct Limits {
    pub min: Option<i64>,
    pub target: Option<i64>,
    pub max: Option<i64>,
    pub tolerance: Option<i64>,
}

impl Limits {
    pub fn of(rule: &LengthRule) -> Result<Self, LengthRuleProblem> {
        if rule.min_delay_ps.is_some() || rule.max_delay_ps.is_some() {
            return Err(LengthRuleProblem::Delay);
        }
        let most = [rule.max, rule.tolerance];
        let limits = [rule.min, rule.target].into_iter().chain(most);
        if limits.flatten().any(|limit| limit < 0) {
            return Err(LengthRuleProblem::NegativeLimit);
        }
        let positive = |length: Option<i64>| length.filter(|&length| length > 0);
        let (min, target) = (positive(rule.min), positive(rule.target));
        let least = min.max(target).unwrap_or(0);
        if rule.max.is_some_and(|max| least > max) {
            return Err(LengthRuleProblem::Contradiction);
        }
        if least > MAX_LENGTH {
            return Err(LengthRuleProblem::TooLong);
        }
        let [max, tolerance] = most.map(|limit| limit.map(|limit| limit.min(MAX_LENGTH)));
        // Design tools measure the way inside a pad in other ways, so nothing is laid right at a limit.
        let room = max.map_or(i64::MAX, |max| (max - least) / 4).min(ROOM);
        let max = max.map(|max| max - room);
        let min = min.map(|min| (min + room).min(MAX_LENGTH));
        let tolerance = tolerance.map(|tolerance| tolerance - ROOM.min(tolerance / 4));
        Ok(Self {
            min,
            target,
            max,
            tolerance,
        })
    }

    /// Routed members must already agree with each other. Only new routes need
    /// the extra margin for differences between tools.
    fn matched(
        &self,
        rule: &LengthRule,
        mut lengths: impl Iterator<Item = i64>,
    ) -> Result<LengthMatch, LengthRuleProblem> {
        let tolerance = self
            .tolerance
            .or(self.max)
            .ok_or(LengthRuleProblem::NoTolerance)?;
        let mut group = LengthMatch {
            max_skew_nm: Some(tolerance),
            ..LengthMatch::default()
        };
        let Some(first) = lengths.next() else {
            return Ok(group);
        };
        let (short, long) = lengths.fold((first, first), |(short, long), length| {
            (short.min(length), long.max(length))
        });
        let skew = rule.tolerance.or(rule.max).unwrap_or(tolerance);
        if long.abs_diff(short) > skew.unsigned_abs() {
            return Err(LengthRuleProblem::RoutedNetsDiffer);
        }
        let min = long.saturating_sub(tolerance).max(0);
        let max = short.saturating_add(tolerance).min(MAX_LENGTH);
        if min > MAX_LENGTH {
            return Err(LengthRuleProblem::TooLong);
        }
        if max < 0 {
            return Err(LengthRuleProblem::NegativeLimit);
        }
        if min > max {
            return Err(LengthRuleProblem::RoutedNetsDiffer);
        }
        group.min_length_nm = Some(min);
        group.max_length_nm = Some(max);
        Ok(group)
    }
}

impl Planner<'_> {
    pub(super) fn impedances(&mut self) {
        let beside_ground: BTreeSet<String> = self.beside_ground().into_iter().flatten().collect();
        let options = self.options;
        let nets = self.request.nets.iter().enumerate();
        let mut chosen: Vec<(String, usize, &Vec<Impedance>)> = nets
            .filter_map(|(index, net)| {
                let own = select::find(&options.impedance, &select::names(&net.name))?;
                Some((net.name.clone(), index, own))
            })
            .collect();
        chosen.sort_unstable_by(|a, b| a.0.cmp(&b.0));
        for (name, index, sizes) in chosen {
            let pair = self
                .request
                .differential_pairs
                .iter()
                .find(|pair| pair.positive_net == name || pair.negative_net == name);
            let widths: BTreeMap<String, i64> = sizes
                .iter()
                .map(|size| (size.layer.key(), size.width))
                .collect();
            let alone = sizes
                .iter()
                .find(|size| !beside_ground.contains(&size.layer.key()));
            let wrong = widths
                .values()
                .find(|width| !(1..=MAX_TRACK).contains(*width));
            let groups = &self.request.nets[index].groups;
            let reaches = |group: &Vec<Terminal>| {
                let mut layers = group.iter().flat_map(|terminal| &terminal.layers);
                layers.any(|layer| widths.contains_key(layer))
            };
            let result = if widths.is_empty() {
                Err(PathProblem::NoLayer)
            } else if let Some(&width) = wrong {
                Err(PathProblem::Width { width })
            } else if let Some(size) = alone {
                Err(PathProblem::NoGroundPlane { layer: size.layer })
            } else if pair.is_none() && !groups.iter().all(reaches) {
                Err(PathProblem::PadOnOtherLayer)
            } else {
                Ok(())
            };
            if let Err(problem) = result {
                let reason = OpenReason::Impedance {
                    net: name.clone(),
                    problem,
                };
                if let Some(pair) = pair {
                    let [a, b] = [pair.positive_net.clone(), pair.negative_net.clone()];
                    self.skip_name(&a, &reason);
                    self.skip_name(&b, &reason);
                } else {
                    self.skip_name(&name, &reason);
                }
                continue;
            }
            let net = &mut self.request.nets[index];
            net.width_nm = widths.values().copied().max().unwrap_or(net.width_nm);
            net.allowed_layers = Some(widths.keys().cloned().collect());
            net.layer_widths_nm = widths;
            net.pass = Pass::Fast;
            // Two pads are joined without a branch.
            if pair.is_none() && self.one_path(index).is_ok() {
                self.request.length_matches.push(LengthMatch {
                    nets: vec![name],
                    min_length_nm: Some(0),
                    ..LengthMatch::default()
                });
            }
        }
    }

    /// Index just the rule members once, before the request is adjusted.
    fn requested(&self, rules: &[Applied<'_>]) -> BTreeMap<NetId, usize> {
        if rules.is_empty() {
            return BTreeMap::new();
        }
        let indices: BTreeMap<_, _> = self
            .request
            .nets
            .iter()
            .enumerate()
            .map(|(i, net)| (net.name.as_str(), i))
            .collect();
        rules
            .iter()
            .flat_map(|(_, nets)| nets)
            .filter_map(|&id| Some((id, *indices.get(self.name(Some(id)))?)))
            .collect()
    }

    pub(super) fn length_rules(&mut self, rules: &[Applied<'_>]) {
        if self.options.ignore_length_rules {
            return;
        }
        let paired: BTreeMap<String, usize> = self
            .request
            .differential_pairs
            .iter()
            .enumerate()
            .flat_map(|(i, pair)| {
                [
                    (pair.positive_net.clone(), i),
                    (pair.negative_net.clone(), i),
                ]
            })
            .collect();
        let board = self.board;
        let requested = self.requested(rules);
        let mut routed = None;
        let mut unjoined = None;
        for (rule, nets) in rules {
            let open: Vec<(NetId, usize)> = nets
                .iter()
                .filter_map(|&id| Some((id, *requested.get(&id)?)))
                .collect();
            if rule.within_pairs || open.is_empty() {
                continue;
            }
            let pair_of = |index: usize| paired.get(&self.request.nets[index].name);
            let single: Vec<(NetId, usize)> = open
                .iter()
                .copied()
                .filter(|&(_, index)| pair_of(index).is_none())
                .collect();
            // A rule on two nets may compare halves of different pairs, or one half with fixed copper.
            let own = rule.kind == LengthRuleKind::Length;
            let same_pair = matches!(open.as_slice(), [(_, a), (_, b)] if nets.len() == 2 && pair_of(*a) == pair_of(*b));
            if single.is_empty() && (own || nets.len() < 2 || same_pair) {
                continue;
            }
            let limits = Limits::of(rule).and_then(|limits| match rule.kind {
                LengthRuleKind::Delay => Err(LengthRuleProblem::Delay),
                LengthRuleKind::Length => Ok(LengthMatch {
                    min_length_nm: limits.min.or(limits.target),
                    max_length_nm: limits.max,
                    ..LengthMatch::default()
                }),
                LengthRuleKind::Matched | LengthRuleKind::Skew => {
                    if open.len() == nets.len() {
                        return limits.matched(rule, std::iter::empty());
                    }
                    let unjoined = unjoined.get_or_insert_with(|| self.open_nets());
                    let fixed = nets.iter().filter(|id| !requested.contains_key(*id));
                    if let Some(&other) = fixed.clone().find(|id| unjoined.contains(*id)) {
                        let net = board.nets[other].name.clone();
                        return Err(LengthRuleProblem::WaitsFor { net });
                    }
                    let measured =
                        routed.get_or_insert_with(|| partners(board, rules, &requested, unjoined));
                    let pairs = fixed.filter_map(|id| measured.get(id)).flatten();
                    limits.matched(rule, pairs.map(|pair| pair.length))
                }
            });
            let limits = limits.and_then(|limits| {
                for &(id, index) in &single {
                    self.one_path(index)
                        .map_err(|problem| LengthRuleProblem::Net {
                            net: board.nets[id].name.clone(),
                            problem,
                        })?;
                }
                Ok(limits)
            });
            match limits {
                Ok(limits) => {
                    // The limits of a pair are in the pair, but its halves count in a group with others.
                    let members = if own { &single } else { &open };
                    let names = members
                        .iter()
                        .map(|&(_, index)| self.request.nets[index].name.clone());
                    let mut names: Vec<String> = names.collect();
                    if own {
                        for name in names {
                            self.request.length_matches.push(LengthMatch {
                                nets: vec![name],
                                min_length_nm: limits.min_length_nm.or(Some(0)),
                                ..limits.clone()
                            });
                        }
                    } else {
                        names.sort_unstable();
                        self.request.length_matches.push(LengthMatch {
                            nets: names,
                            ..limits
                        });
                    }
                }
                Err(problem) => {
                    let reason = not_kept(rule, problem);
                    for (id, _) in if own { single } else { open } {
                        self.skip(id, &reason);
                    }
                }
            }
        }
        self.skip_partners();
    }

    /// What cannot be routed takes the rest of its groups with it.
    fn skip_partners(&mut self) {
        if self.request.length_matches.is_empty() && self.request.differential_pairs.is_empty() {
            return;
        }
        let mut out: BTreeSet<String> = self
            .skipped
            .keys()
            .filter_map(|&id| self.names[id].map(str::to_owned))
            .collect();
        while !out.is_empty() {
            let mut groups = self.request.length_matches.iter();
            let mut pairs = self.request.differential_pairs.iter();
            let next = groups
                .find_map(|group| split(&group.nets, &out))
                .map(|[net, left]| (left, OpenReason::MatchedNetOpen { net }))
                .or_else(|| {
                    let [net, left] = pairs
                        .find_map(|pair| split(&[&pair.positive_net, &pair.negative_net], &out))?;
                    Some((left, OpenReason::OtherHalfOpen { net }))
                });
            let Some((left, reason)) = next else {
                break;
            };
            self.skip_name(&left, &reason);
            out.insert(left);
        }
    }

    /// Nets with pads that are not joined.
    fn open_nets(&self) -> BTreeSet<NetId> {
        let has_pad = |island: &&Vec<usize>| {
            let mut pieces = island.iter();
            pieces.any(|&piece| self.pieces[piece].pad.is_some())
        };
        islands(&self.pieces, &self.claims)
            .into_iter()
            .filter(|(_, islands)| islands.iter().filter(has_pad).count() > 1)
            .map(|(net, _)| net)
            .collect()
    }

    fn skip_name(&mut self, name: &str, reason: &OpenReason) {
        if let Some(id) = self.names.iter().position(|net| *net == Some(name)) {
            self.skip(id, reason);
        }
    }

    /// Makes a net one path from pad to pad, whose length can be measured: on one layer if there is a way.
    fn one_path(&mut self, index: usize) -> Result<(), PathProblem> {
        let net = &self.request.nets[index];
        let own = |piece: &super::Piece| self.name(Some(piece.net)) == net.name;
        if self
            .pieces
            .iter()
            .any(|piece| piece.pad.is_none() && own(piece))
        {
            return Err(PathProblem::HasCopper);
        }
        if net.groups.len() != 2 {
            return Err(PathProblem::NotTwoPads);
        }
        let offset = self.length_inside(&net.groups);
        let allowed = net
            .allowed_layers
            .as_ref()
            .unwrap_or(&self.request.routing_layers);
        let mut common = allowed.iter().filter(|layer| {
            let reaches = |group: &Vec<Terminal>| {
                group.iter().any(|terminal| terminal.layers.contains(layer))
            };
            net.groups.iter().all(reaches)
        });
        let (common, all) = (common.next().cloned(), allowed.clone());
        let net = &mut self.request.nets[index];
        net.length_offset_nm = offset;
        if let Some(common) = common.filter(|_| all.len() > 1 && net.fallback_layers.is_none()) {
            net.allowed_layers = Some(vec![common]);
            net.fallback_layers = Some(all);
        }
        Ok(())
    }

    /// The length inside the parts at the ends of a net.
    pub(super) fn length_inside(&self, groups: &[Vec<Terminal>]) -> i64 {
        let inside = |group: &Vec<Terminal>| {
            let pads = group.iter().filter_map(|terminal| {
                let id = terminal.pad_id.as_ref()?.strip_prefix("pad:")?;
                let pad = self.board.pads.get(id.parse::<usize>().ok()?)?;
                Some(pad.die.as_ref()?.length)
            });
            pads.max().unwrap_or(0).clamp(0, MAX_LENGTH / 4)
        };
        groups.iter().map(inside).sum()
    }
}

/// The first skipped and first remaining member, in request order.
fn split(nets: &[impl AsRef<str>], out: &BTreeSet<String>) -> Option<[String; 2]> {
    let mut nets = nets.iter().map(AsRef::as_ref);
    let gone = nets.clone().find(|name| out.contains(*name))?;
    let left = nets.find(|name| !out.contains(*name))?;
    Some([gone.to_owned(), left.to_owned()])
}

/// That a rule of the board is not kept, and why.
pub(super) fn not_kept(rule: &LengthRule, problem: LengthRuleProblem) -> OpenReason {
    let rule = rule.name.clone();
    OpenReason::LengthRule { rule, problem }
}

fn bounds_length(rule: &LengthRule) -> bool {
    match rule.kind {
        LengthRuleKind::Length => rule.min.is_some() || rule.target.is_some() || rule.max.is_some(),
        LengthRuleKind::Matched | LengthRuleKind::Delay => true,
        LengthRuleKind::Skew => rule.nets.len() > 1,
    }
}
