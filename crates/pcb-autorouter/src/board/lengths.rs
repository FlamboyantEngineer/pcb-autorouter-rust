//! Nets whose length or impedance matters.

use std::collections::BTreeSet;

use ecad_model::board::{LengthRule, LengthRuleKind, NetId};
use ecad_model::layer::Layer;
use ecad_model::length;

use super::islands::islands;
use super::{Planner, least};
use crate::protocol::{LengthMatch, Pass};

/// A track that keeps its impedance: one width on one layer beside a ground plane, without a branch.
/// The width for a number of ohms comes from the board maker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Impedance {
    /// The layer of the track.
    pub layer: Layer,
    /// Its width, in nanometres.
    pub width: i64,
}

impl Planner<'_> {
    pub(super) fn impedances(&mut self) {
        let beside_ground: BTreeSet<String> = self.beside_ground().into_iter().flatten().collect();
        for (name, impedance) in &self.options.impedance {
            let Some(index) = self.request.nets.iter().position(|net| net.name == *name) else {
                continue;
            };
            let layer = impedance.layer.key();
            let pair = self
                .request
                .differential_pairs
                .iter()
                .map(|pair| [pair.positive_net.clone(), pair.negative_net.clone()])
                .find(|pair| pair.contains(name));
            let result = if beside_ground.contains(&layer) {
                self.one_path(index, Some(&layer))
            } else {
                Err(format!("there is no ground plane beside {layer}"))
            };
            if let Err(reason) = result {
                let reason = format!("The impedance of {name} is not kept: {reason}");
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
                    nets: vec![name.clone()],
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
        for rule in board.length_rules.iter().filter(|rule| rule.enabled) {
            let nets: BTreeSet<NetId> = rule.nets.iter().copied().collect();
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
            if single.is_empty() || !bounds_length(rule) {
                continue;
            }
            let limits = match rule.kind {
                LengthRuleKind::Delay => Err("it limits the delay".to_owned()),
                LengthRuleKind::Length => Ok(LengthMatch {
                    min_length_nm: rule.min.or(rule.target).filter(|&least| least > 0),
                    max_length_nm: rule.max,
                    ..LengthMatch::default()
                }),
                LengthRuleKind::Matched | LengthRuleKind::Skew => {
                    let unjoined = unjoined.get_or_insert_with(|| self.open_nets());
                    let waiting = nets.iter().find(|&&id| {
                        !open.iter().any(|&(other, _)| other == id) && unjoined.contains(&id)
                    });
                    if let Some(&other) = waiting {
                        let name = &board.nets[other].name;
                        Err(format!("{name} has to be routed in the same call"))
                    } else if single.len() < open.len() {
                        Err("part of it is a differential pair".to_owned())
                    } else if let Some(tolerance) = rule.tolerance.or(rule.max) {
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
                            Err("the nets that are routed already differ too much".to_owned())
                        } else {
                            Ok(limits)
                        }
                    } else {
                        Err("it has no tolerance".to_owned())
                    }
                }
            };
            let limits = limits.and_then(|limits| {
                for &(id, index) in &single {
                    self.one_path(index, None)
                        .map_err(|reason| format!("{}: {reason}", board.nets[id].name))?;
                }
                Ok(limits)
            });
            match limits {
                Ok(limits) => {
                    let names = single
                        .iter()
                        .map(|&(_, index)| self.request.nets[index].name.clone());
                    let mut names: Vec<String> = names.collect();
                    if rule.kind == LengthRuleKind::Length {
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
                Err(reason) => {
                    for (id, _) in single {
                        self.skip(id, &format!("The rule {} is not met: {reason}", rule.name));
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
            let next = self.request.length_matches.iter().find_map(|group| {
                let gone = group.nets.iter().find(|name| out(self, name))?;
                let left = group.nets.iter().find(|name| !out(self, name))?;
                Some((gone.clone(), left.clone()))
            });
            let Some((gone, left)) = next else { break };
            self.skip_name(
                &left,
                &format!("It has to be as long as {gone}, which stays open"),
            );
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

    fn skip_name(&mut self, name: &str, reason: &str) {
        if let Some(id) = self.names.iter().position(|net| *net == Some(name)) {
            self.skip(id, reason);
        }
    }

    /// Keeps a net on one layer, so that it becomes one path from pad to pad.
    fn one_path(&mut self, index: usize, layer: Option<&String>) -> Result<(), String> {
        let net = &self.request.nets[index];
        let own = |piece: &super::Piece| self.name(Some(piece.net)) == net.name;
        if self
            .pieces
            .iter()
            .any(|piece| piece.pad.is_none() && own(piece))
        {
            return Err("it has copper already".to_owned());
        }
        let [from, to] = net.groups.as_slice() else {
            return Err("it does not join two pads".to_owned());
        };
        let reaches = |group: &[crate::protocol::Terminal], layer: &String| {
            group.iter().any(|terminal| terminal.layers.contains(layer))
        };
        let allowed = net.allowed_layers.as_ref();
        let common = match layer {
            Some(layer) => Some(layer),
            None => allowed
                .unwrap_or(&self.request.routing_layers)
                .iter()
                .find(|layer| reaches(from, layer) && reaches(to, layer)),
        }
        .filter(|layer| reaches(from, layer) && reaches(to, layer))
        .ok_or("its pads have no layer for tracks in common")?
        .clone();
        let die = [from, to].map(|group| {
            let pads = group.iter().filter_map(|terminal| {
                let index: usize = terminal
                    .pad_id
                    .as_ref()?
                    .strip_prefix("pad:")?
                    .parse()
                    .ok()?;
                Some(self.board.pads[index].die.as_ref()?.length)
            });
            pads.max().unwrap_or(0)
        });
        let net = &mut self.request.nets[index];
        net.allowed_layers = Some(vec![common]);
        net.length_offset_nm = die.iter().sum();
        Ok(())
    }
}

fn bounds_length(rule: &LengthRule) -> bool {
    match rule.kind {
        LengthRuleKind::Length => rule.min.is_some() || rule.target.is_some() || rule.max.is_some(),
        LengthRuleKind::Matched | LengthRuleKind::Delay => true,
        LengthRuleKind::Skew => rule.nets.len() > 1,
    }
}
