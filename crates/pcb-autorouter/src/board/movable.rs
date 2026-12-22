//! Tracks and vias of the board that may shift.

use std::collections::BTreeSet;

use ecad_model::board::{Board, NetId, Track, Via};
use ecad_model::geometry::Shape;

use super::{NetSelect, Planner, shapes};
use crate::octilinear::is_segment;
use crate::protocol::{
    MovementEdit, MovementGeometry, MovementItem, MovementPosition, MovementScope, Point, Terminal,
};

/// The most that one job may consider.
const MAX_ITEMS: usize = 512;

/// Which tracks and vias may shift to make room, and how far. They keep their joints. Copper of the nets that
/// are routed, of parts, and with another shape than a straight track or a plain through via stays.
#[derive(Clone, Debug, PartialEq)]
pub struct Movable {
    /// Nets of the copper that may shift.
    pub nets: NetSelect,
    /// Two corners of the box in which it may. `None`: the whole board.
    pub region: Option<[ecad_model::Point; 2]>,
    /// How far any point may go, in nanometres. At most 5 mm.
    pub distance: i64,
}

/// Tracks and vias of a board that made room, each with its index on the board and as it is afterwards.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shifted {
    /// The tracks.
    pub tracks: Vec<(usize, Track)>,
    /// The vias.
    pub vias: Vec<(usize, Via)>,
}

impl Planner<'_> {
    pub(super) fn movable(&mut self) {
        let Some(movable) = &self.options.movable else {
            return;
        };
        let board = self.board;
        let corners = match movable.region {
            Some(corners) => corners.map(shapes::point).to_vec(),
            None => self.request.outline.clone(),
        };
        let bounds = crate::geometry::Bounds::polygon(&corners);
        let (min, max) = (bounds.min, bounds.max);
        let fits = |at: Point, width: i64| {
            let radius = width / 2 + width % 2;
            (0..2).all(|axis| (min[axis] + radius..=max[axis] - radius).contains(&at[axis]))
        };
        let nets: BTreeSet<NetId> = movable.nets.nets(board).into_iter().collect();
        let own = |net: Option<NetId>| {
            let id = net.filter(|net| nets.contains(net))?;
            let name = self.name(Some(id));
            let routed = self.request.nets.iter().any(|net| net.name == name);
            (!name.is_empty() && !routed).then(|| name.to_owned())
        };
        let mut items = Vec::new();
        for (index, track) in board.tracks.iter().enumerate() {
            let &Shape::Line { start, end } = &track.shape else {
                continue;
            };
            let (start, end) = (shapes::point(start), shapes::point(end));
            if let Some(net) = own(track.net)
                && track.component.is_none()
                && track.width > 0
                && self.layers.contains(&track.layer)
                && !self.is_negative(track.layer)
                && is_segment(start, end)
                && fits(start, track.width)
                && fits(end, track.width)
            {
                let id = format!("track:{index}");
                items.push(MovementItem {
                    fingerprint: id.clone(),
                    id,
                    net,
                    geometry: MovementGeometry::Track {
                        layer: track.layer.key(),
                        start,
                        end,
                        width_nm: track.width,
                    },
                });
            }
        }
        for (index, via) in board.vias.iter().enumerate() {
            let at = shapes::point(via.position);
            let plain = self.layers.len() > 1
                && self.layers.iter().all(|&layer| {
                    via.span.contains(layer) && via.land_on(layer) == Some(via.diameter)
                });
            if let Some(net) = own(via.net)
                && plain
                && fits(at, via.diameter)
            {
                let id = format!("via:{index}");
                items.push(MovementItem {
                    fingerprint: id.clone(),
                    id,
                    net,
                    geometry: MovementGeometry::Via {
                        at,
                        layers: self.request.layers.clone(),
                        diameter_nm: via.diameter,
                        drill_nm: via.drill,
                    },
                });
            }
        }
        if items.len() > MAX_ITEMS {
            // Those near the pads to connect are the most use.
            let terminals: Vec<Point> = self
                .request
                .nets
                .iter()
                .flat_map(|net| net.groups.iter().flatten().map(Terminal::position))
                .collect();
            items.sort_by_cached_key(|item| {
                let (a, b) = match item.geometry {
                    MovementGeometry::Track { start, end, .. } => (start, end),
                    MovementGeometry::Via { at, .. } => (at, at),
                };
                let distances = terminals
                    .iter()
                    .map(|&at| crate::geometry::distance_squared(a, b, at, at) as u128);
                distances.min()
            });
            items.truncate(MAX_ITEMS);
        }
        if !items.is_empty() {
            self.request.movement = Some(MovementScope {
                version: 1,
                region: [min[0], min[1], max[0], max[1]],
                max_displacement_nm: movable.distance,
                items,
            });
        }
    }
}

/// Puts the tracks and vias of the board where the edits say.
pub(super) fn apply(board: &mut Board, moves: &[MovementEdit]) {
    let Shifted { tracks, vias } = shifted(board, moves);
    for (index, track) in tracks {
        board.tracks[index] = track;
    }
    for (index, via) in vias {
        board.vias[index] = via;
    }
}

/// The tracks and vias of the board that the edits shift, by index.
pub(super) fn shifted(board: &Board, moves: &[MovementEdit]) -> Shifted {
    let mut shifted = Shifted::default();
    for edit in moves {
        let Some((kind, index)) = edit.id.split_once(':') else {
            continue;
        };
        let Ok(index) = index.parse::<usize>() else {
            continue;
        };
        match (kind, edit.after) {
            ("track", MovementPosition::Track { start, end }) => {
                shifted.tracks.extend(board.tracks.get(index).map(|track| {
                    let shape = Shape::Line {
                        start: shapes::model_point(start),
                        end: shapes::model_point(end),
                    };
                    let track = track.clone();
                    (index, Track { shape, ..track })
                }));
            }
            ("via", MovementPosition::Via { at }) => {
                shifted.vias.extend(board.vias.get(index).map(|via| {
                    let position = shapes::model_point(at);
                    let via = via.clone();
                    (index, Via { position, ..via })
                }));
            }
            _ => {}
        }
    }
    shifted
}
