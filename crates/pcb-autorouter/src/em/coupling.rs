//! Capacitance and inductance per length of two parallel tracks over or between planes.
//!
//! # The model
//!
//! Both tracks are thin strips, and the charge across each is a sum of three terms: the charge of a strip on its own,
//! which is greatest at the edges, times 1, `x` and `2x² - 1` over the half width. The potential that one strip makes
//! at another is the average of a closed expression, so three numbers for each strip follow from six linear equations
//! with six unknowns. There is no mesh. This is Galerkin's method with weighted Chebyshev polynomials, usual for strip
//! lines since the logarithm is diagonal in them.
//!
//! The closed expressions are those of a line charge:
//!
//! - over a plane, with a dielectric up to a height and air above: the images of the charge in the plane and in the
//!   surface, as in P. Silvester, "TEM wave properties of microstrip transmission lines", Proc. IEE 115 (1968), here
//!   for charges at any height in the dielectric,
//! - between two planes: the conformal image of the space between them, the starting point of S. B. Cohn's formulas for
//!   coupled striplines, "Shielded coupled-strip transmission line", IRE Trans. MTT-3 (1955).
//!
//! Inductance comes from the same strips without a dielectric, `L = µ0 ε0 C⁻¹`, and between two planes the
//! capacitance is `µ0 ε L⁻¹`. So the two coupling ratios of a stripline are equal and its far end sees nothing.
//!
//! The thickness of the copper counts in four places. Heights are those of the dielectric alone, which keeps the
//! distance between facing surfaces. The strip on its own is wider, by the correction for a thick microstrip in
//! E. Hammerstad and O. Jensen, "Accurate models for microstrip computer-aided design", MTT-S 1980, equations 6 and 7.
//! For the coupling the strips lie higher in their copper, and in the slab of an open line they are a little wider. The
//! parts for those two were chosen by comparison with a field solver, see `scripts/coupling_reference.py` and the
//! errors in `specs/EM-AWARE.md`.
//!
//! Losses, solder mask, the return through anything but the planes and the change of permittivity with frequency are
//! left out.

use std::f64::consts::{E, PI};

use serde::{Deserialize, Serialize};

/// Permittivity of vacuum, in F/m.
pub const VACUUM_PERMITTIVITY: f64 = 8.854_187_812_8e-12;
/// Permeability of vacuum, in H/m.
pub const VACUUM_PERMEABILITY: f64 = 4.0e-7 * PI;

/// Terms of the charge on a strip.
const TERMS: usize = 3;
/// Places across a strip at which the expressions are averaged.
const NODES: usize = 8;
/// Images in the surface of the dielectric. The last is below 1 % of the first for a permittivity of 15.
const IMAGES: usize = 40;
/// An image weaker than this ends the sum.
const FAINT: f64 = 1e-4;

/// How far the tracks are raised in their copper for the coupling, and how much of the growth from their thickness
/// their width gets there: open, then between two planes.
const RAISED: [(f64, f64); 2] = [(0.7, 0.0), (0.85, 0.5)];
/// The part of the growth that the field in the slab under an open line sees.
const IN_SLAB: f64 = 0.25;

/// What is above the lower plane. Heights are in metres of dielectric, without the copper in between.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Cover {
    /// Dielectric up to this height, then air: microstrip.
    Air(f64),
    /// Dielectric up to a second plane at this height: stripline.
    Plane(f64),
}

impl Cover {
    fn top(self) -> f64 {
        let (Self::Air(top) | Self::Plane(top)) = self;
        top
    }
}

/// How far a result can be trusted.
#[derive(
    Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize, Serialize,
)]
#[serde(rename_all = "snake_case")]
pub enum Validity {
    /// Within the sizes that were compared with a field solver.
    #[default]
    Valid,
    /// The formulas hold in principle, but nobody compared these sizes, or a condition for them holds only in part.
    Approximate,
    /// No formula fits, such as without a plane. A stand-in took its place, for comparisons only.
    Unsupported,
}

/// Two parallel tracks, cut across. Lengths are in metres.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
pub struct CrossSection {
    /// Widths of the tracks.
    pub widths: [f64; 2],
    /// Thicknesses of their copper.
    pub copper: [f64; 2],
    /// Heights of their lower sides over the lower plane, without the copper in between.
    pub heights: [f64; 2],
    /// Distance between their middles, to the side.
    pub offset: f64,
    /// What is above.
    pub cover: Cover,
    /// Permittivity of the dielectric against vacuum.
    pub permittivity: f64,
}

/// What two tracks do to each other, for each metre.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, Serialize)]
pub struct Coupling {
    /// Capacitance of each track to everything else, in F/m.
    pub self_capacitance: [f64; 2],
    /// Capacitance between them, in F/m.
    pub mutual_capacitance: f64,
    /// Inductance of each track, in H/m.
    pub self_inductance: [f64; 2],
    /// Inductance between them, in H/m.
    pub mutual_inductance: f64,
    /// How far this can be trusted.
    pub validity: Validity,
}

impl Coupling {
    /// The capacitance between them over the mean of their own, without a unit.
    pub fn capacitive(&self) -> f64 {
        let [a, b] = self.self_capacitance;
        self.mutual_capacitance / (a * b).sqrt()
    }

    /// The inductance between them over the mean of their own, without a unit.
    pub fn inductive(&self) -> f64 {
        let [a, b] = self.self_inductance;
        self.mutual_inductance / (a * b).sqrt()
    }

    /// The characteristic impedance of each track, in ohms.
    pub fn impedance(&self) -> [f64; 2] {
        [0, 1].map(|i| (self.self_inductance[i] / self.self_capacitance[i]).sqrt())
    }

    /// Time that a signal takes for a metre of each track, in seconds.
    pub fn delay(&self) -> [f64; 2] {
        [0, 1].map(|i| (self.self_inductance[i] * self.self_capacitance[i]).sqrt())
    }

    /// The same with the tracks in the other order.
    #[must_use]
    pub fn swapped(self) -> Self {
        let [a, b] = self.self_capacitance;
        let [c, d] = self.self_inductance;
        Self {
            self_capacitance: [b, a],
            self_inductance: [d, c],
            ..self
        }
    }
}

impl CrossSection {
    /// The capacitances and inductances. `None` when no two tracks can lie like this: a size is not a number above 0,
    /// a track is outside the dielectric, or tracks of one height overlap.
    pub fn coupling(&self) -> Option<Coupling> {
        Pairing::new(self)?.at(self.offset)
    }

    fn possible(&self) -> bool {
        let positive = |value: &f64| value.is_finite() && *value > 0.0;
        let top = self.cover.top();
        let below_top = |height: &f64| match self.cover {
            Cover::Air(_) => *height <= top,
            Cover::Plane(_) => *height < top,
        };
        self.widths.iter().chain(&self.copper).all(positive)
            && self.heights.iter().all(|h| positive(h) && below_top(h))
            && positive(&top)
            && self.permittivity.is_finite()
            && self.permittivity >= 1.0
    }

    /// Distance of each track to the plane that is nearer.
    fn clearances(&self) -> [f64; 2] {
        self.heights.map(|height| match self.cover {
            Cover::Air(_) => height,
            Cover::Plane(top) => height.min(top - height),
        })
    }

    /// Whether the sizes, apart from the offset, are like those that were compared.
    fn compared(&self) -> bool {
        let clearances = self.clearances();
        let each = |i: usize| {
            let part = self.widths[i] / clearances[i];
            (0.05..=20.0).contains(&part) && self.copper[i] <= 0.65 * clearances[i]
        };
        let apart = (self.heights[0] - self.heights[1]).abs();
        let thick = self.copper[0].max(self.copper[1]);
        each(0) && each(1) && (self.level() || thick <= 0.65 * apart) && self.permittivity <= 12.0
    }

    fn level(&self) -> bool {
        (self.heights[0] - self.heights[1]).abs() < 1e-9
    }
}

/// A strip without thickness.
#[derive(Clone, Copy)]
struct Strip {
    height: f64,
    width: f64,
}

/// The potential around a line charge.
#[derive(Clone, Copy)]
enum Space {
    /// The surface of the dielectric and the part of a charge that it reflects.
    Slab { surface: f64, reflected: f64 },
    /// The distance of the planes.
    Between(f64),
}

impl Space {
    /// How strong the logarithm of the distance is right at the charge.
    fn singular(self, height: f64) -> f64 {
        match self {
            Self::Slab { surface, reflected } if (surface - height).abs() < 1e-12 => {
                2.0 * (1.0 + reflected)
            }
            Self::Slab { .. } | Self::Between(_) => 2.0,
        }
    }

    /// The potential of a charge at height `from`, seen `side` away at height `to`, times 4πε for a charge of 1.
    /// `own`: without the part of [`singular`](Self::singular).
    fn potential(self, side: f64, from: f64, to: f64, own: bool) -> f64 {
        match self {
            Self::Slab { surface, reflected } => {
                let mut sum = 0.0;
                let mut strength = 1.0;
                for n in 0..=IMAGES {
                    let shift = 2.0 * n as f64 * surface;
                    let shifts = [shift, -shift];
                    for shift in &shifts[..if n == 0 { 1 } else { 2 }] {
                        let near = to - from - shift;
                        if !(own && near.abs() < 1e-12) {
                            sum -= strength * (side * side + near * near).ln();
                        }
                        let far = to + from - shift;
                        if own && far.abs() < 1e-12 {
                            continue;
                        }
                        sum += strength * (side * side + far * far).ln();
                    }
                    strength *= -reflected;
                    if strength.abs() < FAINT {
                        break;
                    }
                }
                sum
            }
            Self::Between(distance) => {
                let scale = PI / distance;
                // Beyond this the field between the planes is gone, and the hyperbolic cosine overflows.
                let turn = (scale * side).abs().min(300.0);
                let across = turn.cosh();
                let above = across - (scale * (from + to)).cos();
                let below = across - (scale * (from - to)).cos();
                if own {
                    // The quotient of the square of the distance and `below`, which has a limit at the charge.
                    let quotient = if turn < 1e-6 {
                        2.0 / (scale * scale)
                    } else {
                        side * side / below
                    };
                    (above * quotient).ln()
                } else {
                    (above / below).ln()
                }
            }
        }
    }
}

type Block = [[f64; TERMS]; TERMS];

/// The polynomials at the nodes.
fn polynomials() -> [[f64; NODES]; TERMS] {
    let angle = |node: usize| (2 * node + 1) as f64 * PI / (2 * NODES) as f64;
    std::array::from_fn(|term| std::array::from_fn(|node| (term as f64 * angle(node)).cos()))
}

/// The average potential of each term of the charge on `a` over each term on `b`.
fn averages(space: Space, a: Strip, b: Strip, offset: f64, own: bool) -> Block {
    let shapes = polynomials();
    let mut sums = [[0.0; TERMS]; TERMS];
    for i in 0..NODES {
        let x = a.width / 2.0 * shapes[1][i];
        for j in 0..NODES {
            let side = offset + b.width / 2.0 * shapes[1][j] - x;
            let value = space.potential(side, a.height, b.height, own);
            for (m, row) in sums.iter_mut().enumerate() {
                for (n, sum) in row.iter_mut().enumerate() {
                    *sum += shapes[m][i] * value * shapes[n][j];
                }
            }
        }
    }
    let count = (NODES * NODES) as f64;
    let mut block = sums.map(|row| row.map(|sum| sum / count));
    if own {
        let singular = space.singular(a.height);
        block[0][0] += singular * (4.0 / a.width).ln();
        block[1][1] += singular / 2.0;
        block[2][2] += singular / 4.0;
    }
    block
}

/// Two strips in a space, before their distance to the side is known.
struct System {
    space: Space,
    strips: [Strip; 2],
    own: [Block; 2],
}

impl System {
    fn new(space: Space, strips: [Strip; 2]) -> Self {
        Self {
            space,
            strips,
            own: strips.map(|strip| averages(space, strip, strip, 0.0, true)),
        }
    }

    /// The charge on each strip for a potential of 1 on one of them, over 4πε.
    fn charges(&self, offset: f64) -> [[f64; 2]; 2] {
        const SIZE: usize = 2 * TERMS;
        let across = averages(self.space, self.strips[0], self.strips[1], offset, false);
        let mut rows = [[0.0; SIZE + 2]; SIZE];
        for i in 0..TERMS {
            for j in 0..TERMS {
                rows[i][j] = self.own[0][i][j];
                rows[TERMS + i][TERMS + j] = self.own[1][i][j];
                rows[i][TERMS + j] = across[i][j];
                rows[TERMS + j][i] = across[i][j];
            }
        }
        rows[0][SIZE] = 1.0;
        rows[TERMS][SIZE + 1] = 1.0;
        // The matrix is that of an energy, so no pivot is 0.
        for pivot in 0..SIZE {
            let base = rows[pivot];
            for (index, row) in rows.iter_mut().enumerate() {
                if index != pivot {
                    let part = row[pivot] / base[pivot];
                    for (value, base) in row.iter_mut().zip(base) {
                        *value -= part * base;
                    }
                }
            }
        }
        let charge = |row: usize, side: usize| rows[row][SIZE + side] / rows[row][row];
        [
            [charge(0, 0), charge(0, 1)],
            [charge(TERMS, 0), charge(TERMS, 1)],
        ]
    }
}

/// The inverse of a matrix of two rows.
fn inverse([[a, b], [c, d]]: [[f64; 2]; 2]) -> [[f64; 2]; 2] {
    let all = a * d - b * c;
    [[d / all, -b / all], [-c / all, a / all]]
}

/// The charge on a strip alone for a potential of 1, over 4πε.
fn alone(space: Space, strip: Strip) -> f64 {
    // The term that is odd does not mix with the others.
    let own = averages(space, strip, strip, 0.0, true);
    1.0 / (own[0][0] - own[0][2] * own[2][0] / own[2][2])
}

/// Width that a track of some thickness seems to have more (Hammerstad and Jensen).
fn growth(width: f64, copper: f64, clearance: f64) -> f64 {
    let near = copper / clearance;
    let slim = 1.0 / (PI * (width / copper + 1.1));
    copper / PI * (4.0 * E / near.hypot(slim)).ln().max(0.0)
}

/// Everything about two tracks that does not depend on their distance to the side.
pub(crate) struct Pairing {
    section: CrossSection,
    compared: bool,
    /// Of each track on its own, over µ0/4π.
    inductance: [f64; 2],
    raised: System,
    /// With the dielectric and without it, for an open line.
    slab: Option<[System; 2]>,
}

impl Pairing {
    /// The offset of `section` does not count.
    pub(crate) fn new(section: &CrossSection) -> Option<Self> {
        if !section.possible() {
            return None;
        }
        let clearances = section.clearances();
        let grown: [f64; 2] =
            std::array::from_fn(|i| growth(section.widths[i], section.copper[i], clearances[i]));
        let strip = |i: usize, part: f64, height: f64| Strip {
            height,
            width: section.widths[i] + part * grown[i],
        };
        // Without a dielectric the surface reflects nothing, so its height has no meaning.
        let empty = |height: f64| match section.cover {
            Cover::Air(_) => Space::Slab {
                surface: height,
                reflected: 0.0,
            },
            Cover::Plane(top) => Space::Between(top),
        };
        let inductance = std::array::from_fn(|i| {
            let height = section.heights[i];
            1.0 / alone(empty(height), strip(i, 1.0, height))
        });
        let closed = matches!(section.cover, Cover::Plane(_));
        let (part, wide) = RAISED[usize::from(closed)];
        let lower = usize::from(section.heights[0] > section.heights[1]);
        let level = section.level();
        let raise = |i: usize| {
            let under = if level || i == lower {
                0.0
            } else {
                section.copper[lower]
            };
            section.heights[i] + part * (under + section.copper[i] / 2.0)
        };
        let raised = [0, 1].map(|i| strip(i, wide, raise(i)));
        let space = match section.cover {
            Cover::Air(_) => empty(raised[0].height.max(raised[1].height)),
            Cover::Plane(top) => {
                let copper = if level {
                    section.copper[0].max(section.copper[1])
                } else {
                    section.copper[0] + section.copper[1]
                };
                Space::Between(top + part * copper)
            }
        };
        let slab = match section.cover {
            Cover::Plane(_) => None,
            Cover::Air(surface) => {
                let permittivity = section.permittivity;
                let strips = [0, 1].map(|i| strip(i, IN_SLAB, section.heights[i]));
                Some(
                    [(permittivity - 1.0) / (permittivity + 1.0), 0.0]
                        .map(|reflected| System::new(Space::Slab { surface, reflected }, strips)),
                )
            }
        };
        Some(Self {
            section: *section,
            compared: section.compared(),
            inductance,
            raised: System::new(space, raised),
            slab,
        })
    }

    /// The least distance between the middles at which the tracks do not touch.
    pub(crate) fn least_offset(&self) -> f64 {
        if self.section.level() {
            f64::midpoint(self.section.widths[0], self.section.widths[1])
        } else {
            0.0
        }
    }

    /// The coupling at this distance between the middles.
    pub(crate) fn at(&self, offset: f64) -> Option<Coupling> {
        let offset = offset.abs();
        let section = &self.section;
        let gap = offset - self.least_offset();
        if !offset.is_finite() || section.level() && gap <= 0.0 {
            return None;
        }
        let mutual = inverse(self.raised.charges(offset))[0][1].max(0.0);
        let [first, second] = self.inductance;
        // No two tracks share more than all of their field.
        let mutual = mutual.min(0.98 * (first * second).sqrt());
        let empty = inverse([[first, mutual], [mutual, second]]);
        let permittivity = section.permittivity;
        let matrix = match &self.slab {
            None => empty.map(|row| row.map(|value| value * permittivity)),
            Some([filled, bare]) => {
                let (filled, bare) = (filled.charges(offset), bare.charges(offset));
                let sum =
                    |i: usize, j: usize| empty[i][j] + permittivity * filled[i][j] - bare[i][j];
                [[sum(0, 0), sum(0, 1)], [sum(1, 0), sum(1, 1)]]
            }
        };
        let farads = 4.0 * PI * VACUUM_PERMITTIVITY;
        let henries = VACUUM_PERMEABILITY / (4.0 * PI);
        let near = section.level() && gap < section.copper[0].max(section.copper[1]);
        Some(Coupling {
            self_capacitance: [farads * matrix[0][0], farads * matrix[1][1]],
            mutual_capacitance: (-farads * matrix[0][1]).max(0.0),
            self_inductance: [henries * first, henries * second],
            mutual_inductance: henries * mutual,
            validity: if self.compared && !near {
                Validity::Valid
            } else {
                Validity::Approximate
            },
        })
    }
}
