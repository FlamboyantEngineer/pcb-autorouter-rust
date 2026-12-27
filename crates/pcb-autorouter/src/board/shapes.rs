//! Shapes of the board model as the polygons that the router measures.

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use ecad_model::board::{Drill, Graphic, Pad, PadCopper, PadShape, Track};
use ecad_model::geometry::{self as model, Contour, PathSegment, Shape};
use ecad_model::layer::Layer;
use ecad_model::outline::{arc_points, flatten_bezier};

use crate::geometry::{Bounds, cross, distance_squared, edges, inside};
use crate::protocol::{Point, Polygon};

/// Greatest distance between an arc and the lines that stand for it.
pub(super) const TOLERANCE: i64 = 500;
/// How far the part of a pad where tracks may end stays inside its copper.
const CONTACT_INSET: i64 = 2;
const CIRCLE_STEPS: usize = 32;
/// The most corners on one side of an arc.
const MAX_ARC_STEPS: f64 = 720.0;
/// Coordinates and sizes beyond this are cut to it, so that nothing overflows. A request holds far less.
const FAR: i64 = 1_000_000_000_000;

pub(super) fn point(at: model::Point) -> Point {
    [at.x, at.y].map(|n| n.clamp(-FAR, FAR))
}

/// The part of a polygon inside a box, when some of it is outside.
pub(super) fn clip(polygon: Polygon, bounds: Bounds) -> Option<Polygon> {
    if polygon.iter().all(|&at| bounds.contains(at)) {
        return Some(polygon);
    }
    let mut polygon = polygon;
    for axis in 0..2 {
        for (sign, limit) in [(1, bounds.max[axis]), (-1, -bounds.min[axis])] {
            let over = |at: Point| i128::from(sign * at[axis] - limit);
            let mut kept = Vec::with_capacity(polygon.len() + 2);
            for (a, b) in edges(&polygon) {
                let (from, to) = (over(a), over(b));
                if from <= 0 {
                    kept.push(a);
                }
                if from.signum() * to.signum() < 0 {
                    let mut at = b;
                    at[axis] = sign * limit;
                    let across = i128::from(b[1 - axis] - a[1 - axis]) * from / (from - to);
                    at[1 - axis] = a[1 - axis] + across as i64;
                    kept.push(at);
                }
            }
            polygon = kept;
        }
    }
    Some(polygon).filter(|polygon| !polygon.is_empty())
}

pub(super) fn model_point(at: Point) -> model::Point {
    model::Point::new(at[0], at[1])
}

pub(super) fn has_arcs(contour: &Contour) -> bool {
    contour
        .segments
        .iter()
        .any(|segment| matches!(segment, PathSegment::Arc { .. }))
}

/// The corners of a contour, without repeats.
pub(super) fn ring(contour: &Contour) -> Polygon {
    let mut ring: Polygon = contour
        .flatten(TOLERANCE as f64)
        .into_iter()
        .map(point)
        .collect();
    ring.dedup();
    while ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    ring
}

/// A polygon with holes as one ring. A slit of no width leads to each hole. The holes run the other way round than
/// the outline, so that they are holes by the winding number too.
pub(super) fn slit(polygon: &model::Polygon) -> Polygon {
    let outer = ring(&polygon.outline);
    if outer.is_empty() || polygon.holes.is_empty() {
        return outer;
    }
    let side = signed_area(&outer).signum();
    let mut rings = vec![outer];
    for hole in &polygon.holes {
        let mut hole = ring(hole);
        if hole.len() < 3 {
            continue;
        }
        if signed_area(&hole).signum() == side {
            hole[1..].reverse();
        }
        rings.push(hole);
    }
    join(&rings)
}

/// One ring of all rings. Each is joined to the nearest corner of those before it.
fn join(rings: &[Polygon]) -> Polygon {
    let mut corners = Corners::new(rings);
    // For each corner, the rings that begin there.
    let mut joined: Vec<Vec<Vec<usize>>> = rings
        .iter()
        .map(|ring| vec![Vec::new(); ring.len()])
        .collect();
    corners.add(0);
    for (index, ring) in rings.iter().enumerate().skip(1) {
        if let Some((other, corner)) = corners.nearest(ring[0]) {
            joined[other][corner].push(index);
        }
        corners.add(index);
    }
    let mut result = Vec::with_capacity(rings.iter().map(|ring| ring.len() + 2).sum());
    // The ring, its next corner, and how many of the rings that begin there are done.
    let mut path = vec![(0, 0, 0)];
    while let Some((ring, corner, done)) = path.last_mut() {
        let Some(&at) = rings[*ring].get(*corner) else {
            // Back to where the ring began. The outline is closed as it is.
            if *ring > 0 {
                result.push(rings[*ring][0]);
            }
            path.pop();
            continue;
        };
        result.push(at);
        let here = &joined[*ring][*corner];
        // The last one comes first, as if they had been put in one after the other.
        if let Some(&next) = here.len().checked_sub(*done + 1).and_then(|n| here.get(n)) {
            *done += 1;
            path.push((next, 0, 0));
        } else {
            (*corner, *done) = (*corner + 1, 0);
        }
    }
    result
}

/// The corners of rings, to find the one that is nearest to a point among the rings that count so far.
struct Corners {
    /// Position, ring and corner. The middle one of each part divides it in two, by x and y in turn.
    tree: Vec<(Point, usize, usize)>,
    /// How many corners of each part count, by the index of its middle one.
    counts: Vec<usize>,
    /// The middle one is one of them.
    counted: Vec<bool>,
    /// Where the corners of each ring are in the tree.
    places: Vec<Vec<usize>>,
}

impl Corners {
    fn new(rings: &[Polygon]) -> Self {
        let mut tree: Vec<(Point, usize, usize)> = rings
            .iter()
            .enumerate()
            .flat_map(|(ring, points)| {
                points
                    .iter()
                    .enumerate()
                    .map(move |(corner, &at)| (at, ring, corner))
            })
            .collect();
        let mut parts = vec![(0, tree.len(), 0)];
        while let Some((from, to, axis)) = parts.pop() {
            if to - from > 1 {
                let middle = usize::midpoint(from, to);
                tree[from..to].select_nth_unstable_by_key(middle - from, |&(at, ring, corner)| {
                    (at[axis], at[1 - axis], ring, corner)
                });
                parts.extend([(from, middle, 1 - axis), (middle + 1, to, 1 - axis)]);
            }
        }
        let mut places: Vec<Vec<usize>> = vec![Vec::new(); rings.len()];
        for (place, &(_, ring, _)) in tree.iter().enumerate() {
            places[ring].push(place);
        }
        Self {
            counts: vec![0; tree.len()],
            counted: vec![false; tree.len()],
            places,
            tree,
        }
    }

    fn add(&mut self, ring: usize) {
        for place in std::mem::take(&mut self.places[ring]) {
            self.counted[place] = true;
            let (mut from, mut to) = (0, self.tree.len());
            loop {
                let middle = usize::midpoint(from, to);
                self.counts[middle] += 1;
                match place.cmp(&middle) {
                    Ordering::Less => to = middle,
                    Ordering::Greater => from = middle + 1,
                    Ordering::Equal => break,
                }
            }
        }
    }

    /// Ring and corner. Of those that are equally near, the first.
    fn nearest(&self, at: Point) -> Option<(usize, usize)> {
        let mut best: Option<(i128, usize, usize)> = None;
        let mut parts = vec![(0, self.tree.len(), 0, 0)];
        while let Some((from, to, axis, away)) = parts.pop() {
            let middle = usize::midpoint(from, to);
            if from == to
                || self.counts[middle] == 0
                || best.is_some_and(|(nearest, ..)| away > nearest)
            {
                continue;
            }
            let (corner, ring, index) = self.tree[middle];
            if self.counted[middle] {
                let found = (squared(corner, at), ring, index);
                best = Some(best.map_or(found, |best| best.min(found)));
            }
            let side = i128::from(at[axis]) - i128::from(corner[axis]);
            let (low, high) = ((from, middle), (middle + 1, to));
            let (near, far) = if side < 0 { (low, high) } else { (high, low) };
            parts.push((far.0, far.1, 1 - axis, away.max(side * side)));
            parts.push((near.0, near.1, 1 - axis, away));
        }
        best.map(|(_, ring, corner)| (ring, corner))
    }
}

/// Copper with its holes, for many questions about it. Its edges are in horizontal bands.
#[derive(Clone)]
pub(super) struct Region {
    pub bounds: Bounds,
    edges: Vec<(Point, Point)>,
    height: i64,
    bands: Vec<Vec<usize>>,
}

/// No more bands than this, and no more entries in them than this many for each edge.
const MAX_BANDS: usize = 4_096;
const ENTRIES: usize = 4;

impl Region {
    /// A ring without holes. `None` when it has no points.
    pub fn ring(ring: &[Point]) -> Option<Self> {
        Self::new(std::iter::once(ring))
    }

    /// A polygon with its holes.
    pub fn polygon(polygon: &model::Polygon) -> Option<Self> {
        let outline = ring(&polygon.outline);
        let holes: Vec<Polygon> = polygon.holes.iter().map(ring).collect();
        if outline.len() < 3 {
            return None;
        }
        let holes = holes.iter().filter(|hole| hole.len() > 2);
        Self::new(std::iter::once(&outline).chain(holes).map(Vec::as_slice))
    }

    fn new<'a>(rings: impl Iterator<Item = &'a [Point]>) -> Option<Self> {
        let edges: Vec<(Point, Point)> = rings.flat_map(edges).collect();
        let first = edges.first()?.0;
        let bounds = edges
            .iter()
            .fold(Bounds::between(first, first), |sum, edge| {
                let own = Bounds::between(edge.0, edge.1);
                Bounds {
                    min: [0, 1].map(|axis| sum.min[axis].min(own.min[axis])),
                    max: [0, 1].map(|axis| sum.max[axis].max(own.max[axis])),
                }
            });
        let mut region = Self {
            bounds,
            edges,
            height: 1,
            bands: Vec::new(),
        };
        let mut count = region.edges.len().div_ceil(8).min(MAX_BANDS);
        loop {
            region.height = (bounds.max[1] - bounds.min[1]) / count as i64 + 1;
            let entries: usize = region
                .edges
                .iter()
                .map(|(a, b)| region.rows(a[1].min(b[1]), a[1].max(b[1])).len())
                .sum();
            if count <= 1 || entries <= ENTRIES * region.edges.len() {
                break;
            }
            count /= 2;
        }
        region.bands = vec![Vec::new(); count];
        for (index, (a, b)) in region.edges.iter().enumerate() {
            for band in region.rows(a[1].min(b[1]), a[1].max(b[1])) {
                region.bands[band].push(index);
            }
        }
        Some(region)
    }

    /// The bands from one height to another.
    fn rows(&self, low: i64, high: i64) -> std::ops::Range<usize> {
        let (min, max) = (self.bounds.min[1], self.bounds.max[1]);
        if high < min || low > max {
            return 0..0;
        }
        let band = |y: i64| ((y.clamp(min, max) - min) / self.height) as usize;
        band(low)..band(high) + 1
    }

    /// The edges whose box meets another one. Some come twice.
    fn near(&self, bounds: Bounds) -> impl Iterator<Item = (Point, Point)> + '_ {
        self.bands[self.rows(bounds.min[1], bounds.max[1])]
            .iter()
            .flatten()
            .map(|&index| self.edges[index])
            .filter(move |&(a, b)| bounds.intersects(Bounds::between(a, b)))
    }

    /// Whether a point is in it or on its edge.
    pub fn covers(&self, at: Point) -> bool {
        if !self.bounds.contains(at) {
            return false;
        }
        let mut contained = false;
        for &index in self.bands[self.rows(at[1], at[1])].iter().flatten() {
            let (a, b) = self.edges[index];
            let side = cross(a, b, at);
            if side == 0 && Bounds::between(a, b).contains(at) {
                return true;
            }
            if (a[1] > at[1]) != (b[1] > at[1]) && (side > 0) == (b[1] > a[1]) {
                contained = !contained;
            }
        }
        contained
    }

    /// Whether all its corners are in another one.
    pub fn corners_in(&self, other: &Self) -> bool {
        self.edges.iter().all(|&(at, _)| other.covers(at))
    }

    /// Whether they share a point.
    pub fn touches(&self, other: &Self) -> bool {
        let (few, many) = if self.edges.len() < other.edges.len() {
            (self, other)
        } else {
            (other, self)
        };
        few.bounds.intersects(many.bounds)
            && (many.covers(few.edges[0].0)
                || few.covers(many.edges[0].0)
                || few.near(many.bounds).any(|(a, b)| {
                    many.near(Bounds::between(a, b))
                        .any(|(c, d)| lines_meet(a, b, c, d))
                }))
    }

    /// Whether a disc lies inside it.
    pub fn has_disc(&self, at: Point, radius: i64) -> bool {
        let limit = (radius as f64).powi(2);
        self.covers(at)
            && self
                .near(Bounds::between(at, at).grow(radius))
                .all(|(a, b)| distance_squared(at, at, a, b) >= limit)
    }

    /// Whether a line comes as near as this to it.
    pub fn is_near(&self, line: [Point; 2], reach: f64) -> bool {
        let limit = reach.powi(2);
        let around = Bounds::between(line[0], line[1]).grow(reach.ceil() as i64);
        self.bounds.intersects(around)
            && (self.covers(line[0])
                || self
                    .near(around)
                    .any(|(a, b)| distance_squared(line[0], line[1], a, b) <= limit))
    }
}

pub(super) fn squared(a: Point, b: Point) -> i128 {
    (0..2)
        .map(|axis| i128::from(a[axis] - b[axis]).pow(2))
        .sum()
}

/// A polygon around a line with round ends. It is nowhere inside the true shape.
pub(super) fn capsule(start: Point, end: Point, radius: f64) -> Polygon {
    let step = TAU / CIRCLE_STEPS as f64;
    let reach = radius / (step / 2.0).cos() + 1.0;
    let along = f64::atan2((end[1] - start[1]) as f64, (end[0] - start[0]) as f64);
    let half = CIRCLE_STEPS / 2;
    let around = |center: Point, first: f64| {
        (0..half).map(move |index| {
            let angle = first + (index as f64 + 0.5) * step;
            [
                center[0] + (reach * angle.cos()).round() as i64,
                center[1] + (reach * angle.sin()).round() as i64,
            ]
        })
    };
    let quarter = std::f64::consts::FRAC_PI_2;
    around(end, along - quarter)
        .chain(around(start, along + quarter))
        .collect()
}

/// The outline of an arc that is as wide as twice `half`, with round ends. `None` when it is another shape, has no
/// inner side, or its ends meet.
fn thick_arc(shape: &Shape, half: i64) -> Option<Polygon> {
    let &Shape::Arc {
        center,
        radius,
        start_angle,
        sweep,
    } = shape
    else {
        return None;
    };
    let center = point(center).map(|n| n as f64);
    let (middle, half) = (radius.min(FAR) as f64, half as f64);
    let (first, sweep) = (start_angle.to_radians(), sweep.to_radians());
    let (turn, slack) = (sweep.abs(), TOLERANCE as f64);
    let part = TAU.copysign(sweep) / CIRCLE_STEPS as f64;
    let end_reach = half / (part / 2.0).cos() + 1.0;
    let apart = || 2.0 * middle * (turn / 2.0).sin() > 2.0 * end_reach + slack;
    let open = turn > 0.0 && turn <= PI || turn < TAU && apart();
    if !first.is_finite() || !open || half <= 0.0 || middle <= half + slack {
        return None;
    }
    let (inner, outer) = (middle - half, middle + half);
    // The outer corners are outside the arc, and the sides between them touch it. The inner corners are on it.
    let widest = 2.0 * (outer / (outer + slack)).acos();
    let steps = (turn / widest).ceil().clamp(1.0, MAX_ARC_STEPS);
    let step = sweep / steps;
    let steps = steps as usize;
    let at = |center: [f64; 2], angle: f64, reach: f64| {
        [
            center[0] + reach * angle.cos(),
            center[1] + reach * angle.sin(),
        ]
    };
    // Half a circle around an end, in the direction of the arc.
    let around = |end: f64, from: f64| {
        let end = at(center, end, middle);
        let angles = (0..CIRCLE_STEPS / 2).map(move |index| from + (index as f64 + 0.5) * part);
        angles.map(move |angle| at(end, angle, end_reach))
    };
    let last = first + sweep;
    let reach = outer / (step / 2.0).cos() + 1.0;
    let outside = (0..steps).map(|index| at(center, first + (index as f64 + 0.5) * step, reach));
    let inside = (0..=steps).map(|index| at(center, last - index as f64 * step, inner - 1.0));
    let ring = (outside.chain(around(last, last)))
        .chain(inside)
        .chain(around(first, first + PI));
    Some(ring.map(|at| at.map(|n| n.round() as i64)).collect())
}

/// The points along an open or closed shape without its inside.
fn path(shape: &Shape) -> Vec<Point> {
    let tolerance = TOLERANCE as f64;
    let points: Vec<model::Point> = match shape {
        Shape::Line { start, end } => vec![*start, *end],
        Shape::Arc {
            center,
            radius,
            start_angle,
            sweep,
        } => arc_points(*center, *radius, *start_angle, *sweep, tolerance),
        Shape::Polyline { points } => points.clone(),
        Shape::Bezier { points } => flatten_bezier(points, 32),
        Shape::Circle { .. } | Shape::Ellipse { .. } | Shape::Rect { .. } | Shape::Polygon(_) => {
            let Some(area) = area(shape) else {
                return Vec::new();
            };
            let mut ring = ring(&area.outline);
            ring.extend(ring.first().copied());
            return ring;
        }
    };
    points.into_iter().map(point).collect()
}

/// The inside of a closed shape.
fn area(shape: &Shape) -> Option<model::Polygon> {
    Some(match shape {
        Shape::Circle { center, radius } => {
            model::Polygon::simple(Contour::circle(*center, *radius))
        }
        Shape::Ellipse {
            center,
            radius_x,
            radius_y,
            rotation,
        } => {
            let (sin, cos) = rotation.to_radians().sin_cos();
            let points: Vec<_> = (0..64)
                .map(|index| {
                    let angle = f64::from(index) * TAU / 64.0;
                    let (x, y) = (
                        *radius_x as f64 * angle.cos(),
                        *radius_y as f64 * angle.sin(),
                    );
                    *center + model::Point::from_f64(x * cos - y * sin, x * sin + y * cos)
                })
                .collect();
            model::Polygon::simple(Contour::from_points(&points))
        }
        Shape::Rect {
            min,
            max,
            corner_radius,
        } => model::Polygon::simple(Contour::rounded_rect(*min, *max, *corner_radius)),
        Shape::Polygon(polygon) => polygon.clone(),
        Shape::Line { .. } | Shape::Arc { .. } | Shape::Polyline { .. } | Shape::Bezier { .. } => {
            return None;
        }
    })
}

/// The centre line of a track, and its copper.
pub(super) fn track(track: &Track) -> (Vec<Point>, Vec<Polygon>) {
    let line = path(&track.shape);
    let width = track.width.clamp(-FAR, FAR);
    let copper = stroke(&track.shape, &line, width / 2 + width % 2);
    (line, copper)
}

/// The copper of a pen that goes along a shape, whose points are `line`. It is nowhere inside the true one.
fn stroke(shape: &Shape, line: &[Point], half: i64) -> Vec<Polygon> {
    if let Some(ring) = thick_arc(shape, half) {
        return vec![ring];
    }
    let radius = match shape {
        Shape::Line { .. } => half,
        _ => half + TOLERANCE,
    };
    if let [only] = line {
        return vec![capsule(*only, *only, radius as f64)];
    }
    line.windows(2)
        .map(|ends| capsule(ends[0], ends[1], radius as f64))
        .collect()
}

pub(super) fn graphic(graphic: &Graphic) -> Vec<Polygon> {
    let mut copper = Vec::new();
    let inside = if graphic.filled || graphic.keepout.is_some() {
        area(&graphic.shape)
    } else {
        None
    };
    if graphic.stroke.width > 0 || inside.is_none() {
        let width = graphic.stroke.width.clamp(0, FAR);
        let half = width / 2 + width % 2;
        copper.extend(stroke(&graphic.shape, &path(&graphic.shape), half));
    }
    copper.extend(inside.map(|area| slit(&area)));
    copper
}

pub(super) fn hole(drill: &Drill, position: model::Point, rotation: f64) -> Polygon {
    let mut around = *drill;
    // The corners of the ring are on the arc, so the sides are a little inside.
    around.diameter = drill.diameter.min(FAR) + 2 * TOLERANCE;
    around.slot_length = drill
        .slot_length
        .map(|length| length.min(FAR) + 2 * TOLERANCE);
    ring(&around.contour(position, rotation))
}

/// The copper of a pad on one layer, each part with the piece of it where a track may end.
pub(super) fn pad(pad: &Pad, copper: &PadCopper) -> Vec<(Polygon, Option<Polygon>)> {
    let placed = |margin| pad.placed_polygons(copper, margin);
    let exact = placed(0);
    let round = exact
        .iter()
        .any(|polygon| has_arcs(&polygon.outline) || polygon.holes.iter().any(has_arcs));
    let contacts: Vec<Polygon> = placed(-CONTACT_INSET)
        .iter()
        .filter(|contact| contact.holes.is_empty())
        .map(|contact| ring(&contact.outline))
        .collect();
    let covering = if round { placed(TOLERANCE) } else { exact };
    covering
        .iter()
        .map(|part| {
            let part = slit(part);
            let contact = contacts.iter().find(|contact| contains(&part, contact));
            (part, contact.cloned())
        })
        .collect()
}

/// Whether a polygon lies inside another one without touching its edge.
pub(super) fn contains(outer: &[Point], inner: &[Point]) -> bool {
    let bounds = Bounds::polygon(inner);
    inside(inner[0], outer)
        && !edges(outer)
            .filter(|&(c, d)| bounds.intersects(Bounds::between(c, d)))
            .any(|(c, d)| edges(inner).any(|(a, b)| lines_meet(a, b, c, d)))
}

/// The least copper between the hole of a pad and the edge of a land of it. A land that is beside the hole has its
/// distance to it. A slot is as round at its ends as a drill, so this measures from its middle line.
pub(super) fn ring_width(land: &[Point], drill: &Drill, pad: &Pad) -> i64 {
    let diameter = drill.diameter.min(FAR);
    let center = drill.center(pad.position, pad.rotation);
    let slot = drill.slot_length.map_or(0, |length| length.min(FAR));
    let half = model::Point::new((slot - diameter).max(0) / 2, 0);
    let angle = [pad.rotation, drill.slot_rotation]
        .into_iter()
        .filter(|angle| angle.is_finite())
        .sum();
    let [from, to] = [center - half, center + half].map(|end| point(end.rotated(center, angle)));
    let least = edges(land)
        .map(|(a, b)| distance_squared(a, b, from, to))
        .fold(f64::INFINITY, f64::min);
    // A distance fits: coordinates are below `FAR`.
    ((least.sqrt() - diameter as f64 / 2.0).floor() as i64).max(0)
}

/// The long axis of a rectangular pad, 1000 long.
pub(super) fn long_axis(pad: &Pad, layer: Layer) -> Option<Point> {
    let copper = pad.copper_on(layer)?;
    let (width, height) = (copper.size.width, copper.size.height);
    if width == height || !matches!(copper.shape, PadShape::Rect | PadShape::RoundRect { .. }) {
        return None;
    }
    let turn = if height > width { 90.0 } else { 0.0 };
    let rotation = Some(pad.rotation).filter(|angle| angle.is_finite());
    Some(direction(rotation.unwrap_or(0.0) + turn))
}

/// A vector of length 1000 at an angle in degrees.
pub(super) fn direction(degrees: f64) -> Point {
    let (sin, cos) = degrees.to_radians().sin_cos();
    [(cos * 1000.0).round() as i64, (sin * 1000.0).round() as i64]
}

pub(super) fn lines_meet(a: Point, b: Point, c: Point, d: Point) -> bool {
    Bounds::between(a, b).intersects(Bounds::between(c, d))
        && cross(a, b, c).signum() * cross(a, b, d).signum() <= 0
        && cross(c, d, a).signum() * cross(c, d, b).signum() <= 0
}

/// Twice the area.
pub(super) fn double_area(polygon: &[Point]) -> u128 {
    signed_area(polygon).unsigned_abs()
}

/// Twice the area, above 0 when the corners run counter-clockwise.
pub(super) fn signed_area(polygon: &[Point]) -> i128 {
    edges(polygon)
        .map(|(a, b)| i128::from(a[0]) * i128::from(b[1]) - i128::from(a[1]) * i128::from(b[0]))
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(at: Point, size: i64, turned: bool) -> Contour {
        let [x, y] = at;
        let mut points = [[x, y], [x + size, y], [x + size, y + size], [x, y + size]];
        if turned {
            points.reverse();
        }
        Contour::from_points(&points.map(model_point))
    }

    #[test]
    fn the_ring_of_a_slot_is_measured_at_its_thinnest_place() {
        let mut pad = Pad {
            position: model::Point::new(3_000_000, -1_000_000),
            rotation: 90.0,
            ..Pad::default()
        };
        // 2 x 1 mm, turned by the pad.
        let land = [[-500_000, -1_000_000], [500_000, 1_000_000]];
        let [x, y] = point(pad.position);
        let [[left, low], [right, high]] = land.map(|[dx, dy]| [x + dx, y + dy]);
        let land = [[left, low], [right, low], [right, high], [left, high]];
        let mut drill = Drill {
            diameter: 600_000,
            slot_length: None,
            slot_rotation: 0.0,
            offset: model::Point::ZERO,
            plated: true,
        };
        assert_eq!(ring_width(&land, &drill, &pad), 200_000);
        drill.slot_length = Some(1_700_000);
        assert_eq!(ring_width(&land, &drill, &pad), 150_000);
        // The slot is now across the land and leaves it.
        pad.rotation = 0.0;
        assert_eq!(ring_width(&land, &drill, &pad), 0);
    }

    /// AR-BRD-7, AR-PR-6
    #[test]
    fn a_ring_with_slits_and_a_region_have_the_same_inside() {
        let holes = (0..120_i64).map(|index| {
            let at = [40 + index % 12 * 80 + index / 12 % 3, 30 + index / 12 * 90];
            square(at, 20 + index % 7 * 5, index % 2 == 0)
        });
        let polygon = model::Polygon {
            outline: square([0, 0], 1_000, false),
            holes: holes.collect(),
        };
        let (whole, region) = (slit(&polygon), Region::polygon(&polygon).unwrap());
        assert_eq!(whole.len(), 4 + 120 * 6);
        let rings: Vec<Polygon> = std::iter::once(&polygon.outline)
            .chain(&polygon.holes)
            .map(ring)
            .collect();
        let holes: i128 = rings[1..].iter().map(|hole| signed_area(hole).abs()).sum();
        assert_eq!(signed_area(&whole), 2_000_000 - holes);
        for x in -3..=103 {
            for y in -3..=103 {
                let at = [x * 10 + 1, y * 10 + 3];
                let parity = rings.iter().filter(|ring| inside(at, ring)).count() % 2 == 1;
                let on = |ring: &Polygon| {
                    edges(ring)
                        .any(|(a, b)| Bounds::between(a, b).contains(at) && cross(a, b, at) == 0)
                };
                let edge = rings.iter().any(on);
                // On a slit it is in the copper, and on an edge of the ring.
                assert!(on(&whole) || inside(at, &whole) == parity, "{at:?}");
                assert_eq!(region.covers(at), parity || edge, "{at:?}");
                let nearest = rings
                    .iter()
                    .flat_map(|ring| edges(ring))
                    .map(|(a, b)| distance_squared(at, at, a, b))
                    .fold(f64::INFINITY, f64::min);
                let clear = nearest >= 100.0;
                assert_eq!(region.has_disc(at, 10), (parity || edge) && clear, "{at:?}");
                let near = parity || nearest <= 144.0;
                assert_eq!(region.is_near([at, at], 12.0), near, "{at:?}");
                let small = Region::ring(&[at, [at[0] + 1, at[1]], [at[0], at[1] + 1]]).unwrap();
                assert!(region.touches(&small) || !parity, "{at:?}");
                assert!(
                    !region.touches(&small) || parity || nearest <= 2.0,
                    "{at:?}"
                );
            }
        }
    }

    /// How far a point is from a pen of this width along an arc.
    fn to_arc(shape: &Shape, half: f64, at: Point) -> f64 {
        let Shape::Arc {
            center,
            radius,
            start_angle,
            sweep,
        } = *shape
        else {
            return f64::NAN;
        };
        let (radius, first) = (radius as f64, start_angle.to_radians());
        let [x, y] = [at[0] - center.x, at[1] - center.y].map(|n| n as f64);
        let along = (y.atan2(x) - first) * sweep.signum();
        let beside = if along.rem_euclid(TAU) <= sweep.abs().to_radians() {
            (x.hypot(y) - radius).abs()
        } else {
            let ends = [first, first + sweep.to_radians()];
            let ends = ends.map(|end| (x - radius * end.cos()).hypot(y - radius * end.sin()));
            ends[0].min(ends[1])
        };
        (beside - half).max(0.0)
    }

    /// AR-BRD-48
    #[test]
    fn an_arc_is_one_ring_that_is_never_inside_the_true_one() {
        for (radius, start_angle, sweep, width) in [
            (1_000_000, 0.0, 90.0, 250_000),
            (1_000_000, 200.0, -90.0, 250_001),
            (400_000, 33.0, 180.0, 250_000),
            (3_000_000, -70.0, -300.0, 200_000),
            (50_000_000, 10.0, 7.0, 150_000),
            (1_000_000, 45.0, 0.01, 200_000),
        ] {
            let shape = Shape::Arc {
                center: model::Point::new(5_000_000, -2_000_000),
                radius,
                start_angle,
                sweep,
            };
            let track = Track::new(Layer::TOP_COPPER, width, shape.clone());
            let (_, copper) = self::track(&track);
            let [ring] = copper.as_slice() else {
                panic!("{} rings for {shape:?}", copper.len());
            };
            let half = width as f64 / 2.0;
            let mut seed = 7_u64;
            let mut random = |range: i64| {
                seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                (seed >> 33) as i64 % (2 * range) - range
            };
            let (mut near, mut wide) = (0, 0.0_f64);
            for _ in 0..4_000 {
                let along = start_angle + sweep * (random(700_000) as f64 / 1_000_000.0 + 0.5);
                let (sin, cos) = along.to_radians().sin_cos();
                let reach = (radius + random(2 * width)) as f64;
                let at = [
                    5_000_000 + (reach * cos).round() as i64,
                    -2_000_000 + (reach * sin).round() as i64,
                ];
                let expected = to_arc(&shape, half, at);
                let found = if inside(at, ring) {
                    0.0
                } else {
                    let sides = edges(ring).map(|(a, b)| distance_squared(at, at, a, b));
                    sides.fold(f64::INFINITY, f64::min).sqrt()
                };
                near += usize::from(found == 0.0);
                assert!(found <= expected + 0.01, "{at:?}: {found} {expected}");
                wide = wide.max(expected - found);
            }
            assert!(near > 500, "{near} points are in {shape:?}");
            assert!(wide <= 1_500.0, "{wide} nm too wide: {shape:?}");
        }
    }

    /// AR-BRD-48
    #[test]
    fn an_arc_without_an_inside_or_with_ends_that_meet_keeps_its_lines() {
        for (radius, sweep, width) in [
            (100_000, 90.0, 250_000),
            (1_000_000, 360.0, 200_000),
            (1_000_000, 350.0, 200_000),
        ] {
            let shape = Shape::Arc {
                center: model::Point::ZERO,
                radius,
                start_angle: 0.0,
                sweep,
            };
            let track = Track::new(Layer::TOP_COPPER, width, shape);
            let (line, copper) = self::track(&track);
            assert!(copper.len() > 1);
            assert_eq!(copper.len(), line.len() - 1);
        }
    }

    #[test]
    fn far_corners_are_cut_off() {
        let bounds = Bounds {
            min: [-100, -100],
            max: [100, 100],
        };
        let near = vec![[0, 0], [100, 0], [0, 100]];
        assert_eq!(clip(near.clone(), bounds), Some(near));
        assert_eq!(clip(vec![[200, 0], [300, 0], [200, 100]], bounds), None);
        let far = vec![[0, -10], [FAR, -10], [FAR, 10], [0, 10]];
        let cut = clip(far, bounds).unwrap();
        assert_eq!(cut, [[0, -10], [100, -10], [100, 10], [0, 10]]);
    }
}
