//! Union, difference and growth of copper areas.

use i_overlay::core::{fill_rule::FillRule, overlay_rule::OverlayRule};
use i_overlay::float::{simplify::SimplifyShape, single::SingleFloatOverlay};
use i_overlay::mesh::float::outline::offset::OutlineOffset;
use i_overlay::mesh::float::style::{LineJoin, OutlineStyle};

use ecad_model::geometry::{Contour, Polygon as ModelPolygon};

use super::shapes::{lines_meet, model_point, ring};
use crate::geometry::{Bounds, covers, edges};
use crate::protocol::{Point, Polygon};

/// What to add to a distance to be sure of it: how far a round corner can be inside the true arc, and one for the
/// whole nanometres.
pub(super) const ROUNDING: i64 = CORNER + THIN + 1;
const CORNER: i64 = 2_000;
/// Corners closer than this to the line between their neighbours are left out.
const THIN: i64 = 1_000;

/// Shapes without overlaps. The first ring of each is its edge, the others are holes.
#[derive(Clone, Debug, Default)]
pub(super) struct Area(Vec<Vec<Vec<[f64; 2]>>>);

fn line(ring: &[Point]) -> Vec<[f64; 2]> {
    ring.iter().map(|at| at.map(|n| n as f64)).collect()
}

impl Area {
    /// The union of polygons, in any direction, that may overlap.
    pub fn union<'a>(polygons: impl IntoIterator<Item = &'a [Point]>) -> Self {
        let rings: Vec<Vec<[f64; 2]>> = polygons
            .into_iter()
            .map(|polygon| {
                let mut ring = line(polygon);
                if signed(polygon) < 0 {
                    ring.reverse();
                }
                ring
            })
            .collect();
        if rings.is_empty() {
            return Self::default();
        }
        Self(rings.simplify_shape(FillRule::NonZero))
    }

    /// A polygon with holes.
    pub fn polygon(polygon: &ModelPolygon) -> Self {
        let outline = ring(&polygon.outline);
        let holes: Vec<Polygon> = polygon.holes.iter().map(ring).collect();
        Self::union([outline.as_slice()]).minus(&Self::union(holes.iter().map(Vec::as_slice)))
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub fn minus(&self, other: &Self) -> Self {
        self.overlay(other, OverlayRule::Difference)
    }

    pub fn within(&self, other: &Self) -> Self {
        self.overlay(other, OverlayRule::Intersect)
    }

    pub fn plus(&self, other: &Self) -> Self {
        self.overlay(other, OverlayRule::Union)
    }

    fn overlay(&self, other: &Self, rule: OverlayRule) -> Self {
        match (self.is_empty(), other.is_empty(), rule) {
            (true, _, OverlayRule::Union) => return other.clone(),
            (true, ..) | (_, true, OverlayRule::Intersect) => return Self::default(),
            (_, true, _) => return self.clone(),
            _ => {}
        }
        Self(self.0.overlay(&other.0, rule, FillRule::NonZero))
    }

    /// Moves every edge outward, or inward when the distance is negative. Corners become round, and are at most
    /// 2 µm inside the true arc.
    pub fn grow(&self, distance: i64) -> Self {
        if self.is_empty() || distance == 0 {
            return self.clone();
        }
        let radius = (distance.abs() as f64).max(1.0);
        let step = 2.0 * (1.0 - (CORNER as f64 / radius).min(0.2)).acos();
        let style = OutlineStyle::new(distance as f64).line_join(LineJoin::Round(step));
        let mut grown = self.0.outline(&style);
        for ring in grown.iter_mut().flatten() {
            thin(ring);
        }
        Self(grown)
    }

    /// In square nanometres, without the holes.
    pub fn size(&self) -> f64 {
        let ring_size = |ring: &Vec<[f64; 2]>| {
            let next = ring.iter().cycle().skip(1);
            let double: f64 = (ring.iter().zip(next))
                .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
                .sum();
            double.abs() / 2.0
        };
        let shapes = self.0.iter().filter_map(|shape| shape.split_first());
        shapes
            .map(|(outline, holes)| ring_size(outline) - holes.iter().map(ring_size).sum::<f64>())
            .sum()
    }

    /// Each connected part.
    pub fn parts(self) -> impl Iterator<Item = Self> {
        self.0.into_iter().map(|shape| Self(vec![shape]))
    }

    /// Adds a part that touches none of the others.
    pub fn append(&mut self, other: Self) {
        self.0.extend(other.0);
    }

    /// Whether a polygon shares a point with it.
    pub fn touches(&self, polygon: &[Point]) -> bool {
        let bounds = Bounds::polygon(polygon);
        let near = |a: &[f64; 2], b: &[f64; 2]| {
            let whole = |at: &[f64; 2]| at.map(|n| n.round() as i64);
            let line = (whole(a), whole(b));
            bounds
                .intersects(Bounds::between(line.0, line.1))
                .then_some(line)
        };
        self.covers(polygon[0])
            || self.0.iter().flatten().any(|ring| {
                let next = ring.iter().cycle().skip(1);
                ring.iter()
                    .zip(next)
                    .filter_map(|(a, b)| near(a, b))
                    .any(|(a, b)| {
                        covers(polygon, a) || edges(polygon).any(|(c, d)| lines_meet(a, b, c, d))
                    })
            })
    }

    pub fn covers(&self, at: Point) -> bool {
        let [x, y] = at.map(|n| n as f64);
        let mut inside = false;
        for ring in self.0.iter().flatten() {
            for (index, a) in ring.iter().enumerate() {
                let b = ring[(index + 1) % ring.len()];
                if (a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]
                {
                    inside = !inside;
                }
            }
        }
        inside
    }

    pub fn model(&self) -> Vec<ModelPolygon> {
        let contour = |ring: &Vec<[f64; 2]>| {
            let mut points: Vec<_> = ring
                .iter()
                .map(|at| model_point(at.map(|n| n.round() as i64)))
                .collect();
            points.dedup();
            while points.len() > 1 && points.first() == points.last() {
                points.pop();
            }
            (points.len() > 2).then(|| Contour::from_points(&points))
        };
        self.0
            .iter()
            .filter_map(|shape| {
                let (outline, holes) = shape.split_first()?;
                Some(ModelPolygon {
                    outline: contour(outline)?,
                    holes: holes.iter().filter_map(contour).collect(),
                })
            })
            .collect()
    }
}

/// Leaves out corners that hardly bend. No edge moves by more than [`THIN`].
fn thin(ring: &mut Vec<[f64; 2]>) {
    let mut kept: Vec<[f64; 2]> = Vec::with_capacity(ring.len());
    // Corners since the last one that was kept.
    let mut passed = 0;
    for (index, &at) in ring.iter().enumerate() {
        let near = |next: [f64; 2]| {
            let last = kept[kept.len() - 1];
            let (dx, dy) = (next[0] - last[0], next[1] - last[1]);
            let length = dx.hypot(dy).max(1.0);
            ring[index - passed..=index].iter().all(|at| {
                let (x, y) = (at[0] - last[0], at[1] - last[1]);
                (x * dy - y * dx).abs() / length < THIN as f64
                    && (0.0..=length).contains(&((x * dx + y * dy) / length))
            })
        };
        if !kept.is_empty() && index + 1 < ring.len() && passed < 8 && near(ring[index + 1]) {
            passed += 1;
        } else {
            kept.push(at);
            passed = 0;
        }
    }
    if kept.len() > 2 {
        *ring = kept;
    }
}

fn signed(polygon: &[Point]) -> i128 {
    edges(polygon)
        .map(|(a, b)| i128::from(a[0]) * i128::from(b[1]) - i128::from(a[1]) * i128::from(b[0]))
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::shapes::double_area;

    fn square(at: i64, size: i64) -> Polygon {
        vec![
            [at, at],
            [at + size, at],
            [at + size, at + size],
            [at, at + size],
        ]
    }

    fn size(area: &Area) -> f64 {
        area.model()
            .iter()
            .map(|polygon| {
                let rings = std::iter::once(&polygon.outline).chain(&polygon.holes);
                let mut areas = rings.map(|contour| double_area(&ring(contour)) as f64 / 2.0);
                areas.next().unwrap_or_default() - areas.sum::<f64>()
            })
            .sum()
    }

    #[test]
    fn sums_and_differences() {
        let (a, b) = (square(0, 1_000_000), square(500_000, 1_000_000));
        let reversed: Polygon = b.iter().rev().copied().collect();
        let both = Area::union([a.as_slice(), reversed.as_slice()]);
        assert!((size(&both) - 1.75e12).abs() < 1e7);
        let (a, b) = (Area::union([a.as_slice()]), Area::union([b.as_slice()]));
        assert!((size(&a.minus(&b)) - 0.75e12).abs() < 1e7);
        assert!((size(&a.within(&b)) - 0.25e12).abs() < 1e7);
        let grown = size(&a.grow(100_000));
        let exact = 1e12 + 4e11 + std::f64::consts::PI * 1e10;
        assert!(grown <= exact + 1e7 && grown > exact - 2e9, "{grown}");
        assert!((size(&a.grow(-100_000)) - 0.64e12).abs() < 1e7);
        assert!(a.grow(-600_000).is_empty());
    }

    #[test]
    fn a_hole_stays_a_hole() {
        let (outer, inner) = (square(0, 1_000_000), square(400_000, 200_000));
        let ring = Area::union([outer.as_slice()]).minus(&Area::union([inner.as_slice()]));
        assert_eq!(ring.model()[0].holes.len(), 1);
        assert!((size(&ring) - 0.96e12).abs() < 1e7);
        assert!((ring.size() - 0.96e12).abs() < 1e7);
        assert!((size(&Area::polygon(&ring.model()[0])) - 0.96e12).abs() < 1e7);
        // Growing closes the hole from inside.
        assert!((size(&ring.grow(50_000)) - (1e12 + 2e11 + 7.85e9 - 1e10)).abs() < 1e9);
    }
}
