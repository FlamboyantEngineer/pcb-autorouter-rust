//! The board across: heights, planes, and tables of the coupling between its layers.

use std::sync::OnceLock;
use std::sync::atomic::{AtomicU64, Ordering};

use super::coupling::{Coupling, Cover, CrossSection, Pairing, Validity};
use crate::geometry::{Boundary, Bounds};
use crate::protocol::{ElectricalStack, Point, Request};

/// Permittivity of an ordinary board where none is given.
const NOMINAL_PERMITTIVITY: f64 = 4.3;
const NOMINAL_COPPER: f64 = 35e-6;
/// Thickness of all dielectric where none is given.
const NOMINAL_BOARD: f64 = 1.5e-3;
/// Layers further apart than this are not compared.
pub(crate) const LAYERS_APART: usize = 2;
/// Tables for two layers and two widths that a job can have.
const TABLES: usize = 1_024;
/// Widths that are told apart, at most.
const WIDTHS: usize = 8;
/// Distances in a table. They are closer together where the tracks are close.
const BINS: usize = 24;
/// Tracks on one layer that are closer than this, in metres, count as if they were this far apart.
const LEAST_GAP: f64 = 20e-6;
/// A layer whose fills cover this part of the board is a reference for the layers beside it.
const REFERENCE: f64 = 0.5;

/// A filled area with an index of its edges.
struct Area {
    outline: Boundary,
    holes: Vec<Boundary>,
}

impl Area {
    /// Whether it has copper all around a line, up to `radius` away.
    fn covers(&self, a: Point, b: Point, radius: i64) -> bool {
        self.outline.inside(a)
            && !self.outline.near(a, b, radius, 0)
            && !(self.holes.iter()).any(|hole| hole.inside(a) || hole.near(a, b, radius, 0))
    }
}

/// The planes of a layer.
#[derive(Default)]
struct Planes {
    areas: Vec<Area>,
    /// A plane whose copper nobody knows.
    unknown: bool,
    /// It covers enough of the board to carry the return currents.
    reference: bool,
}

/// What the planes around two layers are.
#[derive(Clone, Copy)]
struct Between {
    above: Option<usize>,
    below: Option<usize>,
}

/// What a plane between two layers does for a run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Shield {
    /// There is none.
    None,
    Covered,
    Open,
    Unknown,
}

pub(crate) struct Table {
    /// Offset of the first and of the last row, in metres.
    first: f64,
    span: f64,
    rows: Vec<Coupling>,
    /// Of the least offset without touching, for tracks on one layer.
    pub(crate) touching: f64,
}

impl Table {
    /// The coupling at this offset in metres, from the two rows beside it. Closer than the first row counts as the first.
    pub(crate) fn at(&self, offset: f64) -> Coupling {
        let part = ((offset.abs() - self.first) / self.span)
            .clamp(0.0, 1.0)
            .sqrt();
        let place = part * (self.rows.len() - 1) as f64;
        let row = (place as usize).min(self.rows.len().saturating_sub(2));
        let part = place - row as f64;
        let (a, b) = (&self.rows[row], &self.rows[row + 1]);
        let line = |a: f64, b: f64| a + part * (b - a);
        // The fall is nearly exponential.
        let curve = |a: f64, b: f64| {
            if a > 0.0 && b > 0.0 {
                (a.ln() + part * (b / a).ln()).exp()
            } else {
                line(a, b)
            }
        };
        let both = |a: [f64; 2], b: [f64; 2]| [line(a[0], b[0]), line(a[1], b[1])];
        let close = offset.abs() < self.first;
        Coupling {
            self_capacitance: both(a.self_capacitance, b.self_capacitance),
            mutual_capacitance: curve(a.mutual_capacitance, b.mutual_capacitance),
            self_inductance: both(a.self_inductance, b.self_inductance),
            mutual_inductance: curve(a.mutual_inductance, b.mutual_inductance),
            validity: if close {
                a.validity.max(Validity::Approximate)
            } else {
                a.validity.max(b.validity)
            },
        }
    }
}

pub(crate) struct Stack {
    copper: Vec<f64>,
    /// Between each layer and the next.
    heights: Vec<f64>,
    permittivity: Vec<Option<f64>>,
    planes: Vec<Planes>,
    /// The heights are those of the board.
    pub(crate) solid: bool,
    /// Space between tracks up to which they count.
    pub(crate) reach: i64,
    /// Widths in metres that stand for all others.
    widths: Vec<f64>,
    tables: Vec<OnceLock<Option<Box<Table>>>>,
    hits: AtomicU64,
}

impl Stack {
    /// `widths` are all that tracks have, in nanometres.
    pub(crate) fn new(
        request: &Request,
        given: Option<&ElectricalStack>,
        widths: &[i64],
        reach: i64,
    ) -> Self {
        let count = request.layers.len();
        let metres = |nm: i64| nm as f64 * 1e-9;
        let nominal = ElectricalStack::default();
        let given = given.unwrap_or(&nominal);
        let has_copper = given.copper_nm.len() == count;
        let has_heights = given.dielectrics.len() + 1 == count && !given.dielectrics.is_empty();
        let copper = if has_copper {
            given.copper_nm.iter().map(|&nm| metres(nm)).collect()
        } else {
            vec![NOMINAL_COPPER; count]
        };
        let spaces = count.saturating_sub(1);
        let (heights, permittivity) = if has_heights {
            let rows = given.dielectrics.iter();
            rows.map(|row| (metres(row.height_nm), row.permittivity))
                .unzip()
        } else {
            let each = NOMINAL_BOARD / spaces.max(1) as f64;
            (vec![each; spaces], vec![None; spaces])
        };
        let board = area(&request.outline);
        let planes = request.layers.iter().map(|layer| {
            let mut planes = Planes::default();
            let mut covered = 0.0;
            for plane in given.planes.iter().filter(|plane| plane.layer == *layer) {
                planes.unknown |= plane.areas.is_empty();
                for own in &plane.areas {
                    let holes: f64 = own.holes.iter().map(|hole| area(hole)).sum();
                    covered += area(&own.outline) - holes;
                    planes.areas.push(Area {
                        outline: Boundary::new(&own.outline),
                        holes: own.holes.iter().map(|hole| Boundary::new(hole)).collect(),
                    });
                }
            }
            planes.reference = planes.unknown || covered >= REFERENCE * board && covered > 0.0;
            planes
        });
        let planes = planes.collect();
        // As many widths as fit in the tables of all layers.
        let pairs = count * (LAYERS_APART + 1);
        let most = ((TABLES / pairs.max(1)) as f64).sqrt() as usize;
        let widths = classes(widths, most.clamp(1, WIDTHS));
        let tables = pairs * widths.len() * widths.len();
        Self {
            copper,
            heights,
            permittivity,
            planes,
            solid: has_copper && has_heights && !given.assumed,
            reach,
            widths,
            tables: std::iter::repeat_with(OnceLock::new).take(tables).collect(),
            hits: AtomicU64::new(0),
        }
    }

    fn around(&self, upper: usize, lower: usize) -> Between {
        let reference = |layer: &usize| self.planes[*layer].reference;
        Between {
            above: (0..upper).rev().find(reference),
            below: (lower + 1..self.planes.len()).find(reference),
        }
    }

    /// Dielectric between two layers.
    fn height(&self, upper: usize, lower: usize) -> f64 {
        self.heights[upper..lower].iter().sum()
    }

    /// Whether height and permittivity around these layers are known.
    pub(crate) fn known(&self, a: usize, b: usize) -> bool {
        let (from, to) = self.zone(a.min(b), a.max(b));
        self.solid && self.permittivity[from..to].iter().all(Option::is_some)
    }

    /// The layers that bound the field of two tracks.
    fn zone(&self, upper: usize, lower: usize) -> (usize, usize) {
        let planes = self.around(upper, lower);
        let last = self.planes.len() - 1;
        (planes.above.unwrap_or(0), planes.below.unwrap_or(last))
    }

    /// The width that stands for this one.
    fn class(&self, width: i64) -> usize {
        let width = width as f64 * 1e-9;
        let far = |own: f64| (own / width).ln().abs();
        let all = 0..self.widths.len();
        all.min_by(|&a, &b| far(self.widths[a]).total_cmp(&far(self.widths[b])))
            .unwrap_or(0)
    }

    /// The table for a track on `layers[0]` beside one on `layers[1]`. `turned`: it has them in the other order.
    pub(crate) fn table(&self, layers: [usize; 2], widths: [i64; 2]) -> Option<(&Table, bool)> {
        let [a, b] = [0, 1].map(|i| (layers[i], self.class(widths[i])));
        let turned = a > b;
        let ((upper, first), (lower, second)) = if turned { (b, a) } else { (a, b) };
        if lower - upper > LAYERS_APART {
            return None;
        }
        let count = self.widths.len();
        let row = upper * (LAYERS_APART + 1) + (lower - upper);
        let place = self.tables.get((row * count + first) * count + second)?;
        self.hits.fetch_add(1, Ordering::Relaxed);
        let table = place.get_or_init(|| self.solve([upper, lower], [first, second]).map(Box::new));
        table.as_deref().map(|table| (table, turned))
    }

    /// Tables made, and how often one was there already.
    pub(crate) fn work(&self) -> (usize, u64) {
        let made = self
            .tables
            .iter()
            .filter(|table| table.get().is_some())
            .count();
        (
            made,
            self.hits
                .load(Ordering::Relaxed)
                .saturating_sub(made as u64),
        )
    }

    fn solve(&self, [upper, lower]: [usize; 2], widths: [usize; 2]) -> Option<Table> {
        let planes = self.around(upper, lower);
        let last = self.planes.len() - 1;
        let to_top = |layer: usize| self.height(0, layer);
        let board = self.height(0, last);
        let mut worst = Validity::Valid;
        // Heights of both over the plane that is taken as the lower one, and what is above.
        let (heights, cover) = match (planes.above, planes.below) {
            (Some(above), Some(below)) => (
                [upper, lower].map(|layer| self.height(layer, below)),
                Cover::Plane(self.height(above, below)),
            ),
            (None, Some(below)) => (
                [upper, lower].map(|layer| self.height(layer, below)),
                Cover::Air(self.height(0, below)),
            ),
            (Some(above), None) => (
                [upper, lower].map(|layer| self.height(above, layer)),
                Cover::Air(self.height(above, last)),
            ),
            (None, None) => {
                // A stand-in as far below the board as the board is thick.
                worst = Validity::Unsupported;
                let far = 2.0 * if board > 0.0 { board } else { NOMINAL_BOARD };
                (
                    [upper, lower].map(|layer| far - to_top(layer)),
                    Cover::Air(far),
                )
            }
        };
        let (from, to) = self.zone(upper, lower);
        let material = |i: usize| self.permittivity[i].unwrap_or(NOMINAL_PERMITTIVITY);
        let thickness = self.height(from, to);
        let permittivity = if thickness > 0.0 {
            (from..to)
                .map(|i| material(i) * self.heights[i])
                .sum::<f64>()
                / thickness
        } else {
            NOMINAL_PERMITTIVITY
        };
        let mixed = (from..to).any(|i| (material(i) / permittivity - 1.0).abs() > 0.2);
        let unknown = [planes.above, planes.below]
            .into_iter()
            .flatten()
            .any(|layer| self.planes[layer].areas.is_empty());
        if mixed || unknown {
            worst = worst.max(Validity::Approximate);
        }
        let widths = widths.map(|class| self.widths[class]);
        let pairing = Pairing::new(&CrossSection {
            widths,
            copper: [self.copper[upper], self.copper[lower]],
            heights,
            offset: 0.0,
            cover,
            permittivity,
        })?;
        let touching = if upper == lower {
            f64::midpoint(widths[0], widths[1])
        } else {
            0.0
        };
        let first = if upper == lower {
            touching + LEAST_GAP
        } else {
            0.0
        };
        let most = f64::midpoint(widths[0], widths[1]) + self.reach as f64 * 1e-9;
        let span = (most - first).max(LEAST_GAP);
        let rows = (0..BINS).map(|bin| {
            let part = bin as f64 / (BINS - 1) as f64;
            let mut coupling = pairing.at(first + span * part * part)?;
            coupling.validity = coupling.validity.max(worst);
            Some(coupling)
        });
        Some(Table {
            first,
            span,
            rows: rows.collect::<Option<_>>()?,
            touching,
        })
    }

    /// The offset to look up in a table for tracks whose middles are this far apart to the side.
    pub(crate) fn offset(table: &Table, apart: f64, widths: [i64; 2]) -> f64 {
        let apart = apart.abs() * 1e-9;
        if table.touching > 0.0 {
            // The space between them counts, also where the table is for other widths.
            let own = (widths[0] + widths[1]) as f64 * 0.5e-9;
            (apart - own).max(0.0) + table.touching
        } else {
            apart
        }
    }

    /// Whether a plane between two layers has copper everywhere around a line.
    pub(crate) fn shield(&self, a: usize, b: usize, line: [Point; 2], radius: i64) -> Shield {
        let between = a.min(b) + 1..a.max(b);
        let mut result = Shield::None;
        for layer in between {
            let planes = &self.planes[layer];
            if planes
                .areas
                .iter()
                .any(|area| area.covers(line[0], line[1], radius))
            {
                return Shield::Covered;
            }
            if planes.unknown {
                result = Shield::Unknown;
            } else if !planes.areas.is_empty() && result == Shield::None {
                result = Shield::Open;
            }
        }
        result
    }

    pub(crate) fn planes_between(&self, a: usize, b: usize) -> bool {
        (a.min(b) + 1..a.max(b)).any(|layer| {
            let planes = &self.planes[layer];
            planes.unknown || !planes.areas.is_empty()
        })
    }

    /// Whether the planes that the tables take for granted are there around a line.
    pub(crate) fn grounded(&self, a: usize, b: usize, line: [Point; 2], radius: i64) -> bool {
        let planes = self.around(a.min(b), a.max(b));
        [planes.above, planes.below]
            .into_iter()
            .flatten()
            .all(|layer| {
                let planes = &self.planes[layer];
                planes.unknown
                    || (planes.areas.iter()).any(|area| area.covers(line[0], line[1], radius))
            })
    }
}

fn area(ring: &[Point]) -> f64 {
    let Some(&[x0, y0]) = ring.first() else {
        return 0.0;
    };
    let twice: f64 = crate::geometry::edges(ring)
        .map(|(a, b)| {
            let [ax, ay] = [(a[0] - x0) as f64, (a[1] - y0) as f64];
            let [bx, by] = [(b[0] - x0) as f64, (b[1] - y0) as f64];
            ax * by - ay * bx
        })
        .sum();
    twice.abs() / 2.0
}

/// At most `most` widths in metres that stand for all: those that are closest go together, as the wider one.
fn classes(widths: &[i64], most: usize) -> Vec<f64> {
    let mut widths: Vec<i64> = widths.iter().copied().filter(|&width| width > 0).collect();
    widths.sort_unstable();
    widths.dedup();
    if widths.is_empty() {
        widths.push(200_000);
    }
    while widths.len() > most {
        let ratio = |i: usize| widths[i + 1] as f64 / widths[i] as f64;
        let closest = (0..widths.len() - 1).min_by(|&a, &b| ratio(a).total_cmp(&ratio(b)));
        widths.remove(closest.unwrap_or(0));
    }
    widths.into_iter().map(|nm| nm as f64 * 1e-9).collect()
}

/// The box that a window or a line can disturb.
pub(crate) fn around(line: [Point; 2], reach: i64) -> Bounds {
    Bounds::between(line[0], line[1]).grow(reach)
}
