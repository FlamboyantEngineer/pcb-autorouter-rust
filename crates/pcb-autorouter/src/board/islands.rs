//! Which copper of a net is already connected, and where a new via can join a pour.

use std::collections::{BTreeMap, BTreeSet};

use super::shapes::{Region, squared};
use crate::geometry::Geometry;
use crate::protocol::{Net, Point, Request, Terminal};

/// Taps for one other island of the net, and for the whole net.
const TAPS_PER_ISLAND: usize = 2;
const MAX_TAPS: usize = 256;
/// Rings of candidate points around an island, one via apart.
const TAP_RINGS: i64 = 24;
/// Places tried for one net without finding one. Far more than a board needs where vias fit at all, and it ends the
/// search where none does.
const MAX_PLACES: usize = 500_000;
/// Vias and track ends of an island that a new track may join.
const MAX_ENDS: usize = 24;

/// A shape of a piece, by index.
type Placed<'a> = (usize, &'a Region);

/// Copper of one net that is joined inside.
#[derive(Default)]
pub(super) struct Piece {
    pub net: usize,
    /// Layer index and shape.
    pub copper: Vec<(usize, Region)>,
    /// The pad it is.
    pub pad: Option<usize>,
    /// Vias and track ends: position and layers.
    pub ends: Vec<(Point, Vec<usize>)>,
    /// Its copper is a part of the pour of this zone.
    pub pour: Option<usize>,
    /// The pour is not filled yet: only holes reach it.
    pub unfilled: bool,
    /// The pour keeps away from the pads of its net.
    pub apart: bool,
    /// The centre of its plated hole or barrel.
    pub barrel: Option<Point>,
}

/// What a pour covers when nothing else is there, and what it wins against.
pub(super) struct Claim {
    pub zone: usize,
    pub net: Option<usize>,
    pub layer: usize,
    pub region: Region,
    /// The higher one gets the copper where two overlap: by priority, and then the smaller area.
    pub rank: (i32, std::cmp::Reverse<u128>),
}

/// The pours of other nets on the same layer that take copper from the pour of a zone.
pub(super) fn stronger(claims: &[Claim], zone: usize, layer: usize) -> Vec<&Region> {
    let own = |claim: &&Claim| claim.zone == zone && claim.layer == layer;
    let Some(own) = claims.iter().find(own) else {
        return Vec::new();
    };
    claims
        .iter()
        .filter(|other| other.layer == layer && other.rank > own.rank)
        .filter(|other| other.net.is_none() || other.net != own.net)
        .map(|other| &other.region)
        .collect()
}

/// The pieces of one net that are connected with each other, as indices.
pub(super) fn islands(pieces: &[Piece], claims: &[Claim]) -> BTreeMap<usize, Vec<Vec<usize>>> {
    let mut parents: Vec<usize> = (0..pieces.len()).collect();
    let mut by_layer: BTreeMap<(usize, usize), Vec<Placed<'_>>> = BTreeMap::new();
    for (index, piece) in pieces.iter().enumerate() {
        for (layer, region) in &piece.copper {
            let shapes = by_layer.entry((piece.net, *layer)).or_default();
            shapes.push((index, region));
        }
    }
    for ((_, layer), shapes) in &mut by_layer {
        shapes.sort_by_key(|(index, region)| (region.bounds.min[0], *index));
        // An unfilled pour does not reach where another one wins.
        let taken: BTreeMap<usize, Vec<&Region>> = shapes
            .iter()
            .filter(|(index, _)| pieces[*index].unfilled)
            .filter_map(|(index, _)| {
                let zone = pieces[*index].pour?;
                Some((*index, stronger(claims, zone, *layer)))
            })
            .collect();
        let reaches = |pour: usize, other: usize| {
            !pieces[pour].unfilled
                || !(pieces[pour].apart && pieces[other].pad.is_some())
                    && pieces[other].barrel.is_some_and(|at| {
                        let taken = taken.get(&pour).into_iter().flatten();
                        !taken.copied().any(|region| region.covers(at))
                    })
        };
        for (first, (a, region)) in shapes.iter().enumerate() {
            for (b, other) in &shapes[first + 1..] {
                if other.bounds.min[0] > region.bounds.max[0] {
                    break;
                }
                let (from, to) = (root(&mut parents, *a), root(&mut parents, *b));
                if from != to
                    && region.bounds.intersects(other.bounds)
                    && reaches(*a, *b)
                    && reaches(*b, *a)
                    && region.touches(other)
                {
                    parents[from.max(to)] = from.min(to);
                }
            }
        }
    }
    let mut groups: BTreeMap<usize, BTreeMap<usize, Vec<usize>>> = BTreeMap::new();
    for (index, piece) in pieces.iter().enumerate() {
        let root = root(&mut parents, index);
        groups
            .entry(piece.net)
            .or_default()
            .entry(root)
            .or_default()
            .push(index);
    }
    groups
        .into_iter()
        .map(|(net, islands)| (net, islands.into_values().collect()))
        .collect()
}

fn root(parents: &mut [usize], mut index: usize) -> usize {
    while parents[index] != index {
        parents[index] = parents[parents[index]];
        index = parents[index];
    }
    index
}

/// Vias and track ends of an island on the grid, the ones nearest to the other islands first.
pub(super) fn ends(
    request: &Request,
    pieces: &[Piece],
    island: &[usize],
    others: &[Point],
) -> Vec<Terminal> {
    let mut seen = BTreeSet::new();
    for &index in island {
        for (at, layers) in &pieces[index].ends {
            if request.on_grid(*at) {
                seen.insert((*at, layers.clone()));
            }
        }
    }
    let mut ends: Vec<_> = seen.into_iter().collect();
    ends.sort_by_cached_key(|(at, _)| others.iter().map(|&other| squared(*at, other)).min());
    ends.truncate(MAX_ENDS);
    ends.into_iter()
        .map(|(at, layers)| Terminal {
            x_nm: at[0],
            y_nm: at[1],
            layers: names(request, &layers),
            ..Terminal::default()
        })
        .collect()
}

fn names(request: &Request, layers: &[usize]) -> Vec<String> {
    layers
        .iter()
        .map(|&layer| request.layers[layer].clone())
        .collect()
}

/// Finds points of pours where a new via of a net fits.
pub(super) struct Taps<'a> {
    request: &'a Request,
    geometry: &'a Geometry<'a>,
    net: &'a Net,
    /// Places with something in the way of a via, whatever the pour.
    blocked: BTreeSet<Point>,
    missed: usize,
}

impl<'a> Taps<'a> {
    pub fn new(request: &'a Request, geometry: &'a Geometry<'a>, net: &'a Net) -> Self {
        Self {
            request,
            geometry,
            net,
            blocked: BTreeSet::new(),
            missed: 0,
        }
    }

    fn is_clear(&mut self, at: Point) -> bool {
        if self.blocked.contains(&at) {
            return false;
        }
        let clear = self.geometry.via_clear(self.net, at);
        if !clear {
            self.blocked.insert(at);
        }
        clear
    }

    /// Points of a pour, near each of the other islands.
    pub fn find<'o>(
        &mut self,
        layer: usize,
        pour: &Region,
        forbidden: &[&Region],
        others: impl Iterator<Item = &'o [Point]>,
    ) -> Vec<Terminal> {
        let radius = self.net.via_diameter_nm / 2 + self.net.via_diameter_nm % 2;
        let grid = self.request.grid_nm;
        let step = (self.net.via_diameter_nm.max(grid) + grid - 1) / grid;
        let bounds = pour.bounds;
        let origin = self.request.grid_origin_nm;
        let mut taps = BTreeSet::new();
        for island in others {
            let sources: BTreeSet<Point> = [0, island.len() / 2, island.len().saturating_sub(1)]
                .into_iter()
                .filter_map(|index| island.get(index).copied())
                .collect();
            let mut found = BTreeSet::new();
            for source in sources {
                let start: Point = std::array::from_fn(|axis| {
                    let inside = source[axis].clamp(bounds.min[axis], bounds.max[axis]);
                    (inside - origin[axis] + grid / 2).div_euclid(grid)
                });
                for ring in 1..=TAP_RINGS {
                    let before = found.len();
                    for (x, y) in [
                        (-1, -1),
                        (-1, 0),
                        (-1, 1),
                        (0, -1),
                        (0, 1),
                        (1, -1),
                        (1, 0),
                        (1, 1),
                    ] {
                        let at = [
                            origin[0] + (start[0] + x * ring * step) * grid,
                            origin[1] + (start[1] + y * ring * step) * grid,
                        ];
                        if pour.has_disc(at, radius + self.net.clearance_nm)
                            && forbidden.iter().all(|other| !other.covers(at))
                            && self.is_clear(at)
                        {
                            found.insert((squared(at, source), at));
                        } else {
                            self.missed += 1;
                        }
                    }
                    if found.len() > before {
                        break;
                    }
                }
            }
            taps.extend(found.into_iter().take(TAPS_PER_ISLAND).map(|(_, at)| at));
            if taps.len() >= MAX_TAPS || self.missed >= MAX_PLACES {
                break;
            }
        }
        taps.into_iter()
            .take(MAX_TAPS)
            .map(|at| Terminal {
                x_nm: at[0],
                y_nm: at[1],
                layers: names(self.request, &[layer]),
                via_only: true,
                ..Terminal::default()
            })
            .collect()
    }
}
