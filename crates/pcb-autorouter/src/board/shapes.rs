//! Shapes of the board model as the polygons that the router measures.

use ecad_model::board::{Drill, Graphic, Pad, PadCopper, PadShape, Track};
use ecad_model::geometry::{self as model, Contour, PathSegment, Shape};
use ecad_model::layer::Layer;
use ecad_model::outline::{arc_points, flatten_bezier};

use crate::geometry::{Bounds, covers, cross, distance_squared, edges};
use crate::protocol::{Point, Polygon};

/// Greatest distance between an arc and the lines that stand for it.
pub(super) const TOLERANCE: i64 = 500;
/// How far the part of a pad where tracks may end stays inside its copper.
const CONTACT_INSET: i64 = 2;
const CIRCLE_STEPS: usize = 32;

pub(super) fn point(at: model::Point) -> Point {
    [at.x, at.y]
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

/// A polygon with holes as one ring. A slit of no width leads to each hole.
pub(super) fn slit(polygon: &model::Polygon) -> Polygon {
    let mut outer = ring(&polygon.outline);
    for hole in &polygon.holes {
        let hole = ring(hole);
        if hole.len() < 3 || outer.is_empty() {
            continue;
        }
        let start = hole[0];
        let nearest = (0..outer.len())
            .min_by_key(|&index| squared(outer[index], start))
            .unwrap_or(0);
        let mut joined = Vec::with_capacity(outer.len() + hole.len() + 2);
        joined.extend(&outer[..=nearest]);
        joined.extend(&hole);
        joined.push(start);
        joined.extend(&outer[nearest..]);
        outer = joined;
    }
    outer
}

pub(super) fn squared(a: Point, b: Point) -> i128 {
    (0..2)
        .map(|axis| i128::from(a[axis] - b[axis]).pow(2))
        .sum()
}

/// A polygon around a line with round ends. It is nowhere inside the true shape.
pub(super) fn capsule(start: Point, end: Point, radius: f64) -> Polygon {
    let step = std::f64::consts::TAU / CIRCLE_STEPS as f64;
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
                    let angle = f64::from(index) * std::f64::consts::TAU / 64.0;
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
    let slack = match track.shape {
        Shape::Line { .. } => 0,
        _ => TOLERANCE,
    };
    let copper = stroke(&line, track.width / 2 + track.width % 2 + slack);
    (line, copper)
}

fn stroke(line: &[Point], radius: i64) -> Vec<Polygon> {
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
        let radius = graphic.stroke.width.max(0) / 2 + TOLERANCE;
        copper.extend(stroke(&path(&graphic.shape), radius));
    }
    copper.extend(inside.map(|area| slit(&area)));
    copper
}

pub(super) fn hole(drill: &Drill, position: model::Point, rotation: f64) -> Polygon {
    let mut around = *drill;
    // The corners of the ring are on the arc, so the sides are a little inside.
    around.diameter += 2 * TOLERANCE;
    around.slot_length = drill.slot_length.map(|length| length + 2 * TOLERANCE);
    ring(&around.contour(position, rotation))
}

/// The copper of a pad on one layer, and the part of it where a track may end.
pub(super) fn pad(pad: &Pad, copper: &PadCopper) -> (Vec<Polygon>, Option<Polygon>) {
    let placed = |margin| pad.placed_polygons(copper, margin);
    let exact = placed(0);
    let round = exact
        .iter()
        .any(|polygon| has_arcs(&polygon.outline) || polygon.holes.iter().any(has_arcs));
    let covering = if round { placed(TOLERANCE) } else { exact };
    let polygons: Vec<_> = covering.iter().map(slit).collect();
    let contact = match placed(-CONTACT_INSET).as_slice() {
        [single] if single.holes.is_empty() => Some(ring(&single.outline)),
        _ => None,
    };
    (polygons, contact)
}

/// The long axis of a rectangular pad, 1000 long.
pub(super) fn long_axis(pad: &Pad, layer: Layer) -> Option<Point> {
    let copper = pad.copper_on(layer)?;
    let (width, height) = (copper.size.width, copper.size.height);
    if width == height || !matches!(copper.shape, PadShape::Rect | PadShape::RoundRect { .. }) {
        return None;
    }
    let turn = if height > width { 90.0 } else { 0.0 };
    Some(direction(pad.rotation + turn))
}

/// A vector of length 1000 at an angle in degrees.
pub(super) fn direction(degrees: f64) -> Point {
    let (sin, cos) = degrees.to_radians().sin_cos();
    [(cos * 1000.0).round() as i64, (sin * 1000.0).round() as i64]
}

/// Whether two polygons share a point.
pub(super) fn touch(a: &[Point], b: &[Point]) -> bool {
    let (few, many) = if a.len() < b.len() { (a, b) } else { (b, a) };
    let box_of_few = Bounds::polygon(few);
    if !box_of_few.intersects(Bounds::polygon(many)) {
        return false;
    }
    covers(many, few[0])
        || covers(few, many[0])
        || edges(many)
            .filter(|&(c, d)| box_of_few.intersects(Bounds::between(c, d)))
            .any(|(c, d)| edges(few).any(|(a, b)| lines_meet(a, b, c, d)))
}

pub(super) fn lines_meet(a: Point, b: Point, c: Point, d: Point) -> bool {
    Bounds::between(a, b).intersects(Bounds::between(c, d))
        && cross(a, b, c).signum() * cross(a, b, d).signum() <= 0
        && cross(c, d, a).signum() * cross(c, d, b).signum() <= 0
}

/// Whether a disc lies inside a polygon.
pub(super) fn disc_inside(at: Point, radius: i64, polygon: &[Point]) -> bool {
    let near = Bounds::between(at, at).grow(radius);
    let limit = (radius as f64).powi(2);
    edges(polygon)
        .filter(|&(a, b)| near.intersects(Bounds::between(a, b)))
        .all(|(a, b)| distance_squared(at, at, a, b) >= limit)
        && covers(polygon, at)
}

/// Twice the area.
pub(super) fn double_area(polygon: &[Point]) -> u128 {
    edges(polygon)
        .map(|(a, b)| i128::from(a[0]) * i128::from(b[1]) - i128::from(a[1]) * i128::from(b[0]))
        .sum::<i128>()
        .unsigned_abs()
}
