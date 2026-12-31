//! The layers of a board across and its planes, for the coupling between tracks.

use ecad_model::board::{Board, NetId, Zone};
use ecad_model::layer::{Layer, StackEntry, StackMaterial};

use super::shapes::{self, ring};
use super::{BoardOptions, LIMIT, NetKind, Pairs, Planner, board_pairs};
use crate::error::Error;
use crate::protocol::{
    Dielectric, Electrical, ElectricalMode, ElectricalReport, ElectricalStack, PlaneArea,
    PlaneCopper, Polygon,
};

/// Planes that a request can hold, see `specs/REQUEST.md`.
const MAX_PLANES: usize = 4_096;
const MAX_CORNERS: usize = 65_536;
/// The thickness of copper where the board says nothing usable.
const FOIL: i64 = 35_000;

/// Estimates the coupling between the tracks of a board as it is, from [`BoardOptions::electrical`], also when its mode
/// is off. `None`: the options have none. Two boards give two reports to compare, such as one before and one after
/// routing. Only straight tracks count.
///
/// # Errors
///
/// [`Error::Board`] for a board without an outline or with several and none chosen, [`Error::Invalid`] for a value that
/// no signal can have.
pub fn electrical_report(
    board: &Board,
    options: &BoardOptions,
) -> Result<Option<ElectricalReport>, Error> {
    let Some(given) = &options.electrical else {
        return Ok(None);
    };
    let mut planner = Planner::new(board, options);
    planner.edge()?;
    planner.tracks();
    let pairs = if options.pairs == Pairs::Single {
        Vec::new()
    } else {
        board_pairs(board)
            .iter()
            .map(|pair| [pair.positive, pair.negative].map(|id| planner.name(Some(id))))
            .collect()
    };
    let electrical = planner.electrical(given);
    let mut request = planner.request;
    request.electrical = Some(electrical);
    crate::validate::validate(&request).map_err(Error::Invalid)?;
    Ok(request.board_report(&pairs))
}

impl Planner<'_> {
    /// Puts what is known about the signals into the request, when it counts.
    pub(super) fn signals(&mut self) {
        let given = self.options.electrical.as_ref();
        let on = given.filter(|given| given.options.mode == ElectricalMode::On);
        self.request.electrical = on.map(|given| self.electrical(given));
    }

    fn electrical(&self, given: &Electrical) -> Electrical {
        let supply = |net: &NetId| self.is_supply(*net);
        let supplies = (0..self.kinds.len()).filter(supply);
        let supplies = supplies.map(|net| self.name(Some(net)).to_owned());
        let mut own = given.clone();
        own.supplies
            .extend(supplies.filter(|name| !name.is_empty()));
        own.stack.get_or_insert_with(|| self.stack());
        own
    }

    fn is_supply(&self, net: NetId) -> bool {
        matches!(self.kinds.get(net), Some(NetKind::Ground | NetKind::Supply))
    }

    fn stack(&self) -> ElectricalStack {
        let board = self.board;
        let stack = board.stack();
        let mut copper_nm = Vec::new();
        let mut dielectrics: Vec<Dielectric> = Vec::new();
        let mut order: Vec<Layer> = Vec::new();
        let mut between: Vec<&StackEntry> = Vec::new();
        for entry in stack.layers.iter().map(|layer| &layer.entry) {
            if entry.material != StackMaterial::Copper {
                between.push(entry);
                continue;
            }
            let Some(layer) = entry.layer.filter(|layer| self.layers.contains(layer)) else {
                continue;
            };
            if !order.is_empty() {
                dielectrics.push(dielectric(&between));
            }
            between.clear();
            order.push(layer);
            copper_nm.push(if entry.thickness > 0 {
                entry.thickness.min(1_000_000)
            } else {
                FOIL
            });
        }
        let stated = (board.stackup.iter()).any(|entry| entry.material == StackMaterial::Copper);
        let usable = order == self.layers && dielectrics.iter().all(|space| space.height_nm > 0);
        if !usable {
            // Layers without a height. The router takes an ordinary board.
            copper_nm.clear();
            dielectrics.clear();
        }
        ElectricalStack {
            copper_nm,
            dielectrics,
            planes: self.planes(),
            assumed: !stated || !usable,
        }
    }

    fn planes(&self) -> Vec<PlaneCopper> {
        let board = self.board;
        let whole = self.request.outline.as_slice();
        let whole = shapes::double_area(whole);
        let zones = board.zones.iter().filter(|zone| {
            zone.keepout.is_none()
                && self.layers.contains(&zone.layer)
                && zone.net.is_some_and(|net| self.is_supply(net))
        });
        let poured = zones.filter_map(|zone| {
            let areas = areas(zone);
            // Without a fill nobody knows where it has copper. A small one is no reference then.
            let large = 2 * shapes::double_area(&ring(&zone.outline)) >= whole;
            (!areas.is_empty() || large && zone.fill.is_empty()).then(|| PlaneCopper {
                layer: zone.layer.key(),
                net: self.name(zone.net).to_owned(),
                areas,
            })
        });
        // A layer that is drawn in negative is copper all over, with openings that the board does not list.
        let negative = self.layers.iter().filter(|&&layer| self.is_negative(layer));
        let negative = negative.map(|layer| PlaneCopper {
            layer: layer.key(),
            net: String::new(),
            areas: Vec::new(),
        });
        negative.chain(poured).take(MAX_PLANES).collect()
    }
}

/// The filled areas of a pour that a request can hold.
fn areas(zone: &Zone) -> Vec<PlaneArea> {
    let usable =
        |ring: &Polygon| (3..=MAX_CORNERS).contains(&ring.len()) && shapes::double_area(ring) != 0;
    let fits = |ring: Polygon| shapes::clip(ring, LIMIT).filter(&usable);
    let areas = zone.fill.iter().filter_map(|area| {
        Some(PlaneArea {
            outline: fits(ring(&area.outline))?,
            holes: area
                .holes
                .iter()
                .filter_map(|hole| fits(ring(hole)))
                .collect(),
        })
    });
    areas.collect()
}

/// What is between two layers of copper as one material.
fn dielectric(entries: &[&StackEntry]) -> Dielectric {
    let height_nm: i64 = entries.iter().map(|entry| entry.thickness.max(0)).sum();
    // In series, the thinner and the denser parts count less.
    let known = entries.iter().filter(|entry| entry.thickness > 0);
    let parts: Option<f64> = known
        .map(|entry| {
            let own = entry
                .dielectric_constant
                .filter(|own| (1.0..=50.0).contains(own))?;
            Some(entry.thickness as f64 / own)
        })
        .sum();
    Dielectric {
        height_nm: height_nm.min(20_000_000),
        permittivity: parts
            .filter(|&parts| parts > 0.0)
            .map(|parts| (height_nm as f64 / parts).clamp(1.0, 50.0)),
    }
}
