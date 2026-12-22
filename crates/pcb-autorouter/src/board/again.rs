//! The same options for a board that changed meanwhile.

use std::collections::BTreeMap;

use ecad_model::Point;
use ecad_model::board::{Board, NetId};

use super::{BoardOptions, Movable, NetSelect};
use crate::error::Error;

/// What tells a pad from the others, whatever its index is: part, number and net.
type PadKey<'a> = (Option<&'a str>, &'a str, Option<&'a str>);

struct Translation<'a> {
    from: &'a Board,
    to: &'a Board,
    nets: BTreeMap<&'a str, Option<NetId>>,
    pads: BTreeMap<PadKey<'a>, Vec<usize>>,
}

fn key(board: &Board, pad: usize) -> Option<(PadKey<'_>, Point)> {
    let pad = board.pads.get(pad)?;
    let part = pad.component.and_then(|part| board.components.get(part));
    let net = pad.net.and_then(|net| board.nets.get(net));
    let key = (
        part.map(|part| part.designator.as_str()),
        pad.number.as_str(),
        net.map(|net| net.name.as_str()),
    );
    Some((key, pad.position))
}

impl<'a> Translation<'a> {
    fn new(from: &'a Board, to: &'a Board) -> Self {
        let mut nets = BTreeMap::new();
        for (id, net) in to.nets.iter().enumerate() {
            nets.entry(net.name.as_str())
                .and_modify(|other| *other = None)
                .or_insert(Some(id));
        }
        let mut pads: BTreeMap<PadKey<'_>, Vec<usize>> = BTreeMap::new();
        for index in 0..to.pads.len() {
            if let Some((key, _)) = key(to, index) {
                pads.entry(key).or_default().push(index);
            }
        }
        Self {
            from,
            to,
            nets,
            pads,
        }
    }

    fn net(&self, net: NetId) -> Option<NetId> {
        let name = self.from.nets.get(net)?.name.as_str();
        let twice = self.from.nets.iter().filter(|net| net.name == name).count() > 1;
        *self.nets.get(name).filter(|_| !twice && !name.is_empty())?
    }

    /// The pad with the same part, number and net. When there are several, the one at the same place.
    fn pad(&self, pad: usize) -> Option<usize> {
        let (key, at) = key(self.from, pad)?;
        // With several of them before, it could be another one that is left.
        let same_before = (0..self.from.pads.len())
            .filter(|&pad| self::key(self.from, pad).is_some_and(|(other, _)| other == key));
        let named = key.0.is_some_and(|part| !part.is_empty()) && same_before.count() == 1;
        let same = self.pads.get(&key)?;
        match same.as_slice() {
            &[only] if named => Some(only),
            several => {
                let mut here = several
                    .iter()
                    .copied()
                    .filter(|&pad| self.to.pads[pad].position == at);
                here.next().filter(|_| here.next().is_none())
            }
        }
    }

    fn select(&self, nets: &NetSelect) -> NetSelect {
        let all = |parts: &[NetSelect]| parts.iter().map(|part| self.select(part)).collect();
        match nets {
            NetSelect::Nets(nets) => {
                NetSelect::Nets(nets.iter().filter_map(|&net| self.net(net)).collect())
            }
            NetSelect::Any(parts) => NetSelect::Any(all(parts)),
            NetSelect::Every(parts) => NetSelect::Every(all(parts)),
            NetSelect::Not(part) => NetSelect::Not(Box::new(self.select(part))),
            other => other.clone(),
        }
    }
}

impl BoardOptions {
    /// These options, made for one board, for a later state of it where pads and nets can have other indices.
    /// Nets are found by name, pads by part, number and net, and by their place where that is not enough.
    /// Nets, pads and capacitors that are gone are left out of the options that name them.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] when a pad of [`connection`](Self::connection) is gone.
    pub fn for_changed_board(&self, from: &Board, to: &Board) -> Result<Self, Error> {
        let map = Translation::new(from, to);
        let connection = match self.connection {
            None => None,
            Some(pads) => {
                let found = pads.map(|pad| map.pad(pad));
                let [Some(a), Some(b)] = found else {
                    return Err(Error::Invalid(
                        "a pad of the connection is no longer on the board".to_owned(),
                    ));
                };
                Some([a, b])
            }
        };
        let passes = self.passes.iter();
        let capacitors = self.capacitors.iter();
        Ok(Self {
            nets: map.select(&self.nets),
            connection,
            movable: self.movable.as_ref().map(|movable| Movable {
                nets: map.select(&movable.nets),
                ..movable.clone()
            }),
            passes: passes
                .filter_map(|(&net, &pass)| Some((map.net(net)?, pass)))
                .collect(),
            vias_in_pads: self
                .vias_in_pads
                .iter()
                .filter_map(|&pad| map.pad(pad))
                .collect(),
            capacitors: capacitors
                .filter_map(|&[pin, capacitor]| Some([map.pad(pin)?, map.pad(capacitor)?]))
                .collect(),
            ..self.clone()
        })
    }
}
