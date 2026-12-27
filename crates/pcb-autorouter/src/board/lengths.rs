//! Nets whose length or impedance matters.

use std::collections::{BTreeMap, BTreeSet};

use ecad_model::board::{Board, LengthRule, LengthRuleKind, NetId};
use ecad_model::layer::Layer;
use ecad_model::length;
use serde::{Deserialize, Serialize};

use super::islands::islands;
use super::{LengthRuleProblem, MAX_TRACK, OpenReason, PathProblem, Planner, least, select};
use crate::protocol::{LengthMatch, Pass, Terminal};

/// A track that keeps its impedance: one width on one layer beside a ground plane, without a branch.
/// The width for a number of ohms comes from the board maker.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Impedance {
    /// The layer of the track.
    pub layer: Layer,
    /// Its width, in nanometres.
    pub width: i64,
}

/// The longest that a request can ask for, in nanometres.
const MAX_LENGTH: i64 = 4_000_000_000;

/// The rules that count, each with the nets that it is for: of the rules of one kind only one applies to a net. That
/// is the one with the lowest priority number, and among those without a number the last one.
pub(super) fn applied(board: &Board) -> Vec<(&LengthRule, BTreeSet<NetId>)> {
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
        for &net in &rule.nets {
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

/// The numbers of a rule, inside what a request can hold.
pub(super) struct Limits {
    pub min: Option<i64>,
    pub target: Option<i64>,
    pub max: Option<i64>,
    pub tolerance: Option<i64>,
}

impl Limits {
    pub fn of(rule: &LengthRule) -> Result<Self, LengthRuleProblem> {
        let positive = |length: Option<i64>| length.filter(|&length| length > 0);
        let (min, target) = (positive(rule.min), positive(rule.target));
        let most = [rule.max, rule.tolerance];
        if most.into_iter().flatten().any(|limit| limit < 0) {
            return Err(LengthRuleProblem::NegativeLimit);
        }
        let least = min.max(target).unwrap_or(0);
        if rule.max.is_some_and(|max| least > max) {
            return Err(LengthRuleProblem::Contradiction);
        }
        if least > MAX_LENGTH {
            return Err(LengthRuleProblem::TooLong);
        }
        let [max, tolerance] = most.map(|limit| limit.map(|limit| limit.min(MAX_LENGTH)));
        Ok(Self {
            min,
            target,
            max,
            tolerance,
        })
    }
}

impl Planner<'_> {
    pub(super) fn impedances(&mut self) {
        let beside_ground: BTreeSet<String> = self.beside_ground().into_iter().flatten().collect();
        let options = self.options;
        let nets = self.request.nets.iter().enumerate();
        let mut chosen: Vec<(String, usize, &Impedance)> = nets
            .filter_map(|(index, net)| {
                let own = select::find(&options.impedance, &select::names(&net.name))?;
                Some((net.name.clone(), index, own))
            })
            .collect();
        chosen.sort_unstable_by(|a, b| a.0.cmp(&b.0));
        for (name, index, impedance) in chosen {
            let layer = impedance.layer.key();
            let pair = self
                .request
                .differential_pairs
                .iter()
                .map(|pair| [pair.positive_net.clone(), pair.negative_net.clone()])
                .find(|pair| pair.contains(&name));
            let width = impedance.width;
            let result = if !(1..=MAX_TRACK).contains(&width) {
                Err(PathProblem::Width { width })
            } else if beside_ground.contains(&layer) {
                self.one_path(index, Some(&layer))
            } else {
                let layer = impedance.layer;
                Err(PathProblem::NoGroundPlane { layer })
            };
            if let Err(problem) = result {
                let net = name.clone();
                let reason = OpenReason::Impedance { net, problem };
                for name in pair.unwrap_or_else(|| [name.clone(), name.clone()]) {
                    self.skip_name(&name, &reason);
                }
                continue;
            }
            let net = &mut self.request.nets[index];
            net.width_nm = impedance.width;
            net.pass = Pass::Fast;
            if pair.is_none() {
                self.request.length_matches.push(LengthMatch {
                    nets: vec![name],
                    min_length_nm: Some(0),
                    ..LengthMatch::default()
                });
            }
        }
    }

    pub(super) fn length_rules(&mut self) {
        if self.options.ignore_length_rules {
            return;
        }
        let paired: BTreeSet<String> = self
            .request
            .differential_pairs
            .iter()
            .flat_map(|pair| [pair.positive_net.clone(), pair.negative_net.clone()])
            .collect();
        let board = self.board;
        let mut routed = None;
        let mut unjoined = None;
        for (rule, nets) in applied(board) {
            let open: Vec<(NetId, usize)> = nets
                .iter()
                .filter_map(|&id| {
                    let name = self.name(Some(id));
                    let mut nets = self.request.nets.iter();
                    Some((id, nets.position(|net| net.name == name)?))
                })
                .collect();
            let single: Vec<(NetId, usize)> = open
                .iter()
                .copied()
                .filter(|&(id, _)| !paired.contains(self.name(Some(id))))
                .collect();
            if single.is_empty() {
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
                    let unjoined = unjoined.get_or_insert_with(|| self.open_nets());
                    let waiting = nets.iter().find(|&&id| {
                        !open.iter().any(|&(other, _)| other == id) && unjoined.contains(&id)
                    });
                    if let Some(&other) = waiting {
                        let net = board.nets[other].name.clone();
                        Err(LengthRuleProblem::WaitsFor { net })
                    } else if let Some(tolerance) = limits.tolerance.or(limits.max) {
                        let measured = routed.get_or_insert_with(|| length::compute(board));
                        let mut limits = LengthMatch {
                            max_skew_nm: Some(tolerance),
                            ..LengthMatch::default()
                        };
                        // Nets that are routed already set the length for the others.
                        for net in measured.nets.iter().filter(|net| {
                            nets.contains(&net.net) && !open.iter().any(|&(id, _)| id == net.net)
                        }) {
                            let lengths = || net.pairs.iter().map(|pair| pair.length);
                            let most = lengths().max().map(|most| (most - tolerance).max(0));
                            limits.min_length_nm = limits.min_length_nm.max(most);
                            limits.max_length_nm = least(
                                limits.max_length_nm,
                                lengths().min().map(|length| length + tolerance),
                            );
                        }
                        if limits.min_length_nm > limits.max_length_nm.or(Some(i64::MAX)) {
                            Err(LengthRuleProblem::RoutedNetsDiffer)
                        } else {
                            Ok(limits)
                        }
                    } else {
                        Err(LengthRuleProblem::NoTolerance)
                    }
                }
            });
            let limits = limits.and_then(|limits| {
                for &(id, index) in &single {
                    self.one_path(index, None)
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
                    let own = rule.kind == LengthRuleKind::Length;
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
                    for (id, _) in single {
                        self.skip(id, &reason);
                    }
                }
            }
        }
        // What cannot be routed takes the rest of its groups with it.
        loop {
            let out = |planner: &Self, name: &String| {
                planner
                    .skipped
                    .keys()
                    .any(|&id| planner.names[id] == Some(name.as_str()))
            };
            let split = |nets: &[&String]| {
                let gone = nets.iter().find(|name| out(self, name))?;
                let left = nets.iter().find(|name| !out(self, name))?;
                Some([(*gone).clone(), (*left).clone()])
            };
            let mut groups = self.request.length_matches.iter();
            let pairs = self.request.differential_pairs.iter();
            let next = groups
                .find_map(|group| split(&group.nets.iter().collect::<Vec<_>>()))
                .map(|[gone, left]| (left, OpenReason::MatchedNetOpen { net: gone }))
                .or_else(|| {
                    let mut nets = pairs.map(|p| [&p.positive_net, &p.negative_net]);
                    let [net, left] = nets.find_map(|nets| split(&nets))?;
                    Some((left, OpenReason::OtherHalfOpen { net }))
                });
            let Some((left, reason)) = next else {
                break;
            };
            self.skip_name(&left, &reason);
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

    pub(super) fn skip_name(&mut self, name: &str, reason: &OpenReason) {
        if let Some(id) = self.names.iter().position(|net| *net == Some(name)) {
            self.skip(id, reason);
        }
    }

    /// Keeps a net on this layer, or on those that both pads reach. A net with a length gets no via, so it becomes one
    /// path from pad to pad.
    fn one_path(&mut self, index: usize, layer: Option<&String>) -> Result<(), PathProblem> {
        let net = &self.request.nets[index];
        let own = |piece: &super::Piece| self.name(Some(piece.net)) == net.name;
        if self
            .pieces
            .iter()
            .any(|piece| piece.pad.is_none() && own(piece))
        {
            return Err(PathProblem::HasCopper);
        }
        let [from, to] = net.groups.as_slice() else {
            return Err(PathProblem::NotTwoPads);
        };
        let reaches = |group: &[Terminal], layer: &String| {
            group.iter().any(|terminal| terminal.layers.contains(layer))
        };
        let allowed = net.allowed_layers.as_ref();
        let choice = layer.map(std::slice::from_ref);
        let common: Vec<String> = choice
            .or(allowed.map(Vec::as_slice))
            .unwrap_or(&self.request.routing_layers)
            .iter()
            .filter(|layer| reaches(from, layer) && reaches(to, layer))
            .cloned()
            .collect();
        if common.is_empty() {
            return Err(PathProblem::NoCommonLayer);
        }
        let offset = self.length_inside(&net.groups);
        let net = &mut self.request.nets[index];
        net.allowed_layers = Some(common);
        net.length_offset_nm = offset;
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
