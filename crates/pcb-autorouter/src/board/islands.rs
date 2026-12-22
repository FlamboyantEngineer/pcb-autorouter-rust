//! Which copper of a net is already connected, and where a new via can join a pour.

use std::collections::{BTreeMap, BTreeSet};

use super::shapes::{disc_inside, squared, touch};
use crate::geometry::{Bounds, Geometry};
use crate::protocol::{Net, Point, Polygon, Request, Terminal};

/// Taps for one other island of the net, and for the whole net.
const TAPS_PER_ISLAND: usize = 2;
const MAX_TAPS: usize = 256;
/// Rings of candidate points around an island, one via apart.
const TAP_RINGS: i64 = 24;
/// Vias and track ends of an island that a new track may join.
const MAX_ENDS: usize = 24;

/// A shape of a piece, by index.
type Placed<'a> = (Bounds, usize, &'a [Point]);

/// Copper of one net that is joined inside.
#[derive(Default)]
pub(super) struct Piece {
    pub net: usize,
    /// Layer index and shape.
    pub copper: Vec<(usize, Polygon)>,
    /// The pad it is.
    pub pad: Option<usize>,
    /// Vias and track ends: position and layers.
    pub ends: Vec<(Point, Vec<usize>)>,
    /// A pour with this area on this layer.
    pub pour: Option<(usize, Polygon)>,
    /// The pour is not filled yet: only holes reach it.
    pub unfilled: bool,
    /// It has a plated hole or barrel.
    pub barrel: bool,
}

/// The pieces of one net that are connected with each other, as indices.
pub(super) fn islands(pieces: &[Piece]) -> BTreeMap<usize, Vec<Vec<usize>>> {
    let mut parents: Vec<usize> = (0..pieces.len()).collect();
    let mut by_layer: BTreeMap<(usize, usize), Vec<Placed<'_>>> = BTreeMap::new();
    for (index, piece) in pieces.iter().enumerate() {
        for (layer, polygon) in &piece.copper {
            by_layer.entry((piece.net, *layer)).or_default().push((
                Bounds::polygon(polygon),
                index,
                polygon,
            ));
        }
    }
    for shapes in by_layer.values_mut() {
        shapes.sort_by_key(|(bounds, index, _)| (bounds.min[0], *index));
        for (first, (bounds, a, polygon)) in shapes.iter().enumerate() {
            for (other_bounds, b, other) in &shapes[first + 1..] {
                if other_bounds.min[0] > bounds.max[0] {
                    break;
                }
                let (x, y) = (&pieces[*a], &pieces[*b]);
                if (x.unfilled && !y.barrel) || (y.unfilled && !x.barrel) {
                    continue;
                }
                let (from, to) = (root(&mut parents, *a), root(&mut parents, *b));
                if from != to && bounds.intersects(*other_bounds) && touch(polygon, other) {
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

/// Points of a pour where a new via fits, near each of the other islands.
pub(super) fn taps(
    request: &Request,
    geometry: &Geometry<'_>,
    net: &Net,
    layer: usize,
    pour: &[Point],
    forbidden: &[&Polygon],
    others: &[Vec<Point>],
) -> Vec<Terminal> {
    let radius = net.via_diameter_nm / 2 + net.via_diameter_nm % 2;
    let grid = request.grid_nm;
    let step = (net.via_diameter_nm.max(grid) + grid - 1) / grid;
    let bounds = Bounds::polygon(pour);
    let origin = request.grid_origin_nm;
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
                    if disc_inside(at, radius + net.clearance_nm, pour)
                        && forbidden
                            .iter()
                            .all(|other| !crate::geometry::covers(other, at))
                        && geometry.via_clear(net, at)
                    {
                        found.insert((squared(at, source), at));
                    }
                }
                if found.len() > before {
                    break;
                }
            }
        }
        taps.extend(found.into_iter().take(TAPS_PER_ISLAND).map(|(_, at)| at));
        if taps.len() >= MAX_TAPS {
            break;
        }
    }
    taps.into_iter()
        .take(MAX_TAPS)
        .map(|at| Terminal {
            x_nm: at[0],
            y_nm: at[1],
            layers: names(request, &[layer]),
            via_only: true,
            ..Terminal::default()
        })
        .collect()
}
