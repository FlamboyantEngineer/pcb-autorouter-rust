use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::Arc;

use crate::octilinear::is_segment;
use crate::protocol::{
    BlockReason, Blocks, CornerGuard, Costs, Net, Point, Polygon, Request, StraightTrack, Track,
    Via,
};

#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Bounds {
    pub min: Point,
    pub max: Point,
}

impl Bounds {
    pub fn between(a: Point, b: Point) -> Self {
        Self {
            min: [a[0].min(b[0]), a[1].min(b[1])],
            max: [a[0].max(b[0]), a[1].max(b[1])],
        }
    }

    pub fn polygon(vertices: &[Point]) -> Self {
        let mut bounds = Self::between(vertices[0], vertices[0]);
        for &point in vertices.iter().skip(1) {
            for axis in 0..2 {
                bounds.min[axis] = bounds.min[axis].min(point[axis]);
                bounds.max[axis] = bounds.max[axis].max(point[axis]);
            }
        }
        bounds
    }

    pub fn grow(self, margin: i64) -> Self {
        let [x0, y0] = self.min;
        let [x1, y1] = self.max;
        Self {
            min: [x0 - margin, y0 - margin],
            max: [x1 + margin, y1 + margin],
        }
    }

    pub fn contains(self, point: Point) -> bool {
        (0..2).all(|axis| (self.min[axis]..=self.max[axis]).contains(&point[axis]))
    }

    /// The smallest box around both.
    pub(crate) fn union(self, other: Self) -> Self {
        Self {
            min: [self.min[0].min(other.min[0]), self.min[1].min(other.min[1])],
            max: [self.max[0].max(other.max[0]), self.max[1].max(other.max[1])],
        }
    }

    pub(crate) fn intersects(self, other: Self) -> bool {
        self.min[0] <= other.max[0]
            && other.min[0] <= self.max[0]
            && self.min[1] <= other.max[1]
            && other.min[1] <= self.max[1]
    }
}

pub(crate) fn cross(a: Point, b: Point, c: Point) -> i128 {
    i128::from(b[0] - a[0]) * i128::from(c[1] - a[1])
        - i128::from(b[1] - a[1]) * i128::from(c[0] - a[0])
}

pub(crate) fn edges(polygon: &[Point]) -> impl Iterator<Item = (Point, Point)> + '_ {
    polygon
        .iter()
        .copied()
        .zip(polygon.iter().copied().cycle().skip(1))
}

pub(crate) fn inside(point: Point, polygon: &[Point]) -> bool {
    let mut contained = false;
    for (a, b) in edges(polygon) {
        if (a[1] > point[1]) != (b[1] > point[1]) && (cross(a, b, point) > 0) == (b[1] > a[1]) {
            contained = !contained;
        }
    }
    contained
}

pub(crate) fn covers(polygon: &[Point], at: Point) -> bool {
    inside(at, polygon)
        || edges(polygon).any(|(a, b)| Bounds::between(a, b).contains(at) && cross(a, b, at) == 0)
}

pub(crate) fn pad_access_segment(request: &Request, contact: Point, vertex: Point) -> bool {
    if request.on_grid(contact) || !request.on_grid(vertex) || !is_segment(contact, vertex) {
        return false;
    }
    let [dx, dy] = [
        contact[0].abs_diff(vertex[0]),
        contact[1].abs_diff(vertex[1]),
    ]
    .map(i128::from);
    let [px, py] = request.track_pitch().map(i128::from);
    let first_step = if dy == 0 {
        px
    } else if dx == 0 {
        py
    } else {
        i128::from(request.diagonal_pitch())
    };
    dx.max(dy) < first_step && dx * dx + dy * dy <= px * px + py * py
}

pub(crate) fn track_segment_legal(
    request: &Request,
    net: &str,
    layer: &str,
    start: Point,
    end: Point,
) -> bool {
    if !is_segment(start, end) {
        return false;
    }
    let (contact, vertex) = match (request.on_grid(start), request.on_grid(end)) {
        (true, true) => return true,
        (false, true) => (start, end),
        (true, false) => (end, start),
        (false, false) => return false,
    };
    pad_access_segment(request, contact, vertex)
        && !net.is_empty()
        && request.obstacles.iter().any(|obstacle| {
            obstacle.net == net
                && obstacle.layer == layer
                && obstacle
                    .contact_polygon()
                    .is_some_and(|polygon| covers(polygon, contact))
        })
}

fn point_distance_squared(point: Point, a: Point, b: Point) -> f64 {
    let dx = (b[0] - a[0]) as f64;
    let dy = (b[1] - a[1]) as f64;
    let px = (point[0] - a[0]) as f64;
    let py = (point[1] - a[1]) as f64;
    let squared_length = dx * dx + dy * dy;
    let t = if squared_length > 0.0 {
        ((px * dx + py * dy) / squared_length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (px - t * dx).powi(2) + (py - t * dy).powi(2)
}

pub(crate) fn distance_squared(a: Point, b: Point, c: Point, d: Point) -> f64 {
    let crosses = |a, b, c, d| cross(a, b, c).signum() * cross(a, b, d).signum() <= 0;
    if Bounds::between(a, b).intersects(Bounds::between(c, d))
        && crosses(a, b, c, d)
        && crosses(c, d, a, b)
    {
        return 0.0;
    }
    point_distance_squared(a, c, d)
        .min(point_distance_squared(b, c, d))
        .min(point_distance_squared(c, a, b))
        .min(point_distance_squared(d, a, b))
}

/// Whether copper `limit` around a centre line is too near. Exactly the clearance is enough, but copper may not touch
/// other copper or the board edge, also without a clearance.
fn too_near(distance_squared: f64, limit: f64, clearance: i64) -> bool {
    distance_squared < limit.powi(2) || (clearance == 0 && distance_squared <= limit.powi(2))
}

/// Whether a line comes nearer to the edge of a polygon than the radius of its copper and the clearance.
fn near_boundary(a: Point, b: Point, polygon: &[Point], radius: i64, clearance: i64) -> bool {
    let margin = radius + clearance;
    let nearby = Bounds::between(a, b).grow(margin);
    edges(polygon).any(|(c, d)| {
        nearby.intersects(Bounds::between(c, d))
            && too_near(distance_squared(a, b, c, d), margin as f64, clearance)
    })
}

/// Whether a line touches the edge of a polygon with copper `margin` around it.
pub(crate) fn crosses_boundary(a: Point, b: Point, polygon: &[Point], margin: i64) -> bool {
    let nearby = Bounds::between(a, b).grow(margin);
    let distance_limit = (margin as f64).powi(2);
    edges(polygon).any(|(c, d)| {
        nearby.intersects(Bounds::between(c, d)) && distance_squared(a, b, c, d) <= distance_limit
    })
}

#[derive(Clone)]
enum Shape<'a> {
    Polygon(&'a Polygon),
    /// Endpoints and full width, including an odd nanometre.
    Stroke(Point, Point, i64),
    NativeTrack {
        track: &'a StraightTrack,
        interior: Option<(Point, Point)>,
    },
    GeneratedTrack {
        start: Point,
        end: Point,
        width: i64,
        interior: Option<(Point, Point)>,
    },
}

#[derive(Clone)]
struct Copper<'a> {
    shape: Shape<'a>,
    net: &'a str,
    clearance: i64,
    track_spacing: i64,
    blocks: Blocks,
    bounds: Bounds,
    pad_id: Option<&'a str>,
    pad_contact: Option<&'a [Point]>,
    item_id: Option<&'a str>,
    provisional: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(crate) struct BlockerKey<'a> {
    pub net: &'a str,
    pub item_id: Option<&'a str>,
    pub layer: usize,
    pub reason: BlockReason,
    pub provisional: bool,
    pub segment: Option<[Point; 2]>,
}

impl Copper<'_> {
    fn segment(&self) -> Option<[Point; 2]> {
        match self.shape {
            Shape::GeneratedTrack { start, end, .. } | Shape::Stroke(start, end, _) => {
                self.provisional.then_some([start, end])
            }
            _ => None,
        }
    }
}

const BUCKET_NM: i64 = 2_000_000;

/// Multiplicative hash for bucket coordinates. Clearance checks look up
/// several cells for every grid edge and via site, and these maps are never
/// iterated, so a cheaper hash cannot change any routing result.
#[derive(Clone, Copy, Default)]
struct CellHasher(u64);

impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        self.0
    }

    fn write(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.write_u64(u64::from(byte));
        }
    }

    fn write_u64(&mut self, value: u64) {
        self.0 = (self.0.rotate_left(5) ^ value).wrapping_mul(0x517c_c1b7_2722_0a95);
    }

    fn write_i64(&mut self, value: i64) {
        self.write_u64(value as u64);
    }
}

type Cells<V> = HashMap<(i64, i64), V, BuildHasherDefault<CellHasher>>;

/// The copper to check.
#[derive(Clone, Copy)]
struct New {
    /// Of a track, or the diameter of a via.
    width: i64,
    clearance: i64,
    track_spacing: i64,
    /// What is not in its way.
    passes: Blocks,
}

impl New {
    fn track(net: &Net, track_spacing: i64) -> Self {
        Self {
            width: net.width_nm,
            clearance: net.clearance_nm,
            track_spacing,
            passes: Blocks::Vias,
        }
    }

    fn via(request: &Request, net: &Net) -> Self {
        let (width, drill) = (net.via_diameter_nm, net.via_drill_nm);
        Self {
            width,
            clearance: request.via_clearance(net.clearance_nm, width, drill),
            track_spacing: 0,
            passes: Blocks::Tracks,
        }
    }
}

#[derive(Clone, Default)]
struct Layer<'a> {
    items: Vec<Copper<'a>>,
    buckets: Cells<Vec<usize>>,
    large: Vec<usize>,
}

fn buckets(bounds: Bounds) -> impl Iterator<Item = (i64, i64)> {
    let [xmin, ymin] = bounds.min.map(|n| n.div_euclid(BUCKET_NM));
    let [xmax, ymax] = bounds.max.map(|n| n.div_euclid(BUCKET_NM));
    (xmin..=xmax).flat_map(move |x| (ymin..=ymax).map(move |y| (x, y)))
}

impl<'a> Layer<'a> {
    fn add(&mut self, item: Copper<'a>) {
        let index = self.items.len();
        let bounds = item.bounds.grow(item.clearance.max(item.track_spacing));
        if buckets(bounds).take(257).count() > 256 {
            self.large.push(index);
        } else {
            for key in buckets(bounds) {
                self.buckets.entry(key).or_default().push(index);
            }
        }
        self.items.push(item);
    }

    fn nearby(&self, nearby: Bounds) -> impl Iterator<Item = &Copper<'a>> {
        self.large
            .iter()
            .copied()
            .chain(
                buckets(nearby)
                    .flat_map(|key| self.buckets.get(&key).into_iter().flatten().copied()),
            )
            .map(|index| &self.items[index])
    }

    fn pad_blocks_via(&self, approvals: &[String], net: &Net, at: Point, radius: i64) -> bool {
        let vicinity = Bounds::between(at, at).grow(radius);
        self.nearby(vicinity).any(|item| {
            let Some(id) = item.pad_id else { return false };
            if !item.bounds.intersects(vicinity)
                || (item.net == net.name && approvals.iter().any(|approved| approved == id))
            {
                return false;
            }
            matches!(item.shape, Shape::Polygon(polygon)
                if inside(at, polygon) || crosses_boundary(at, at, polygon, radius))
        })
    }

    fn blockers<'b>(
        &'b self,
        net: &'b Net,
        a: Point,
        b: Point,
        new: New,
        partners: &'b HashMap<&'a str, &'a str>,
    ) -> impl Iterator<Item = &'b Copper<'a>> + 'b {
        let New { width, .. } = new;
        let radius = (width + 1) / 2;
        let bounds = Bounds::between(a, b);
        let nearby = bounds.grow(new.clearance.max(new.track_spacing) + radius);
        self.nearby(nearby).filter(move |item| {
            if item.blocks == new.passes {
                return false;
            }
            if item.net == net.name {
                let (start, end, track_width) = match item.shape {
                    Shape::NativeTrack {
                        track,
                        interior: Some((start, end)),
                    } => (start, end, track.width_nm),
                    Shape::GeneratedTrack {
                        start,
                        end,
                        width,
                        interior: Some((c, d)),
                    } if cross(start, end, a) != 0 || cross(start, end, b) != 0 => (c, d, width),
                    _ => return false,
                };
                return a != b
                    && item.bounds.grow(radius).intersects(bounds)
                    && nearly_parallel(a, b, start, end)
                    && distance_squared(a, b, start, end)
                        < ((width + track_width) as f64 / 2.0).powi(2);
            }
            let mut clearance = new.clearance.max(item.clearance);
            let spacing = new.track_spacing.max(item.track_spacing);
            if spacing > clearance
                && new.passes == Blocks::Vias
                && item.blocks == Blocks::All
                && matches!(
                    item.shape,
                    Shape::NativeTrack { .. } | Shape::GeneratedTrack { .. }
                )
                && partners.get(item.net).copied() != Some(net.name.as_str())
            {
                clearance = spacing;
            }
            let margin = clearance + radius;
            if !item.bounds.grow(margin).intersects(bounds) {
                return false;
            }
            match item.shape {
                Shape::Polygon(polygon) => {
                    inside(a, polygon)
                        || inside(b, polygon)
                        || near_boundary(a, b, polygon, radius, clearance)
                }
                Shape::NativeTrack { track, .. } => trace_clearance_violated(
                    a,
                    b,
                    track.start,
                    track.end,
                    width + track.width_nm,
                    clearance,
                ),
                Shape::GeneratedTrack {
                    start,
                    end,
                    width: track_width,
                    ..
                }
                | Shape::Stroke(start, end, track_width) => {
                    trace_clearance_violated(a, b, start, end, width + track_width, clearance)
                }
            }
        })
    }
}

pub(crate) fn trace_clearance_violated(
    a: Point,
    b: Point,
    c: Point,
    d: Point,
    combined_width: i64,
    clearance: i64,
) -> bool {
    too_near(
        distance_squared(a, b, c, d),
        combined_width as f64 / 2.0 + clearance as f64,
        clearance,
    )
}

pub(crate) fn nearly_parallel(a: Point, b: Point, c: Point, d: Point) -> bool {
    let [dx, dy] = [0, 1].map(|i| b[i] as f64 - a[i] as f64);
    let [ex, ey] = [0, 1].map(|i| d[i] as f64 - c[i] as f64);
    (dx * ey - dy * ex).powi(2)
        <= SIN_FIVE_DEGREES_SQUARED * (dx * dx + dy * dy) * (ex * ex + ey * ey)
}

fn track_interior(
    start: Point,
    end: Point,
    width: i64,
    routing_width: i64,
) -> Option<(Point, Point)> {
    let delta = [(end[0] - start[0]) as f64, (end[1] - start[1]) as f64];
    let length = delta[0].hypot(delta[1]);
    // Leave the full thickness at both ends available for a splice. Any nearby
    // perpendicular or diagonal connection to the interior remains legal.
    let landing = width.max(routing_width) as f64;
    if length <= 2.0 * landing {
        return None;
    }
    let offset = delta.map(|axis| (axis * landing / length).round() as i64);
    let start = [start[0] + offset[0], start[1] + offset[1]];
    let end = [end[0] - offset[0], end[1] - offset[1]];
    (start != end).then_some((start, end))
}

/// An edge that crosses more bands than this is kept once, so that long edges cannot fill the memory.
const EDGE_BANDS: usize = 16;

/// Board outline or cutout edges grouped by horizontal band. A crossing that
/// changes a point's parity and every edge near a segment lie in the bands
/// spanning their y extent or are `large`, so both tests match a scan of every edge.
pub(crate) struct Boundary {
    bounds: Bounds,
    band_height: i64,
    first_band: i64,
    bands: Vec<Vec<(Point, Point)>>,
    large: Vec<(Point, Point)>,
}

impl Boundary {
    pub(crate) fn new(polygon: &[Point]) -> Self {
        let mut boundary = Self {
            bounds: Bounds::between([0, 0], [0, 0]),
            band_height: BUCKET_NM,
            first_band: 0,
            bands: Vec::new(),
            large: Vec::new(),
        };
        if polygon.is_empty() {
            return boundary;
        }
        boundary.bounds = Bounds::polygon(polygon);
        let [low, high] = [boundary.bounds.min[1], boundary.bounds.max[1]];
        // No more than about two bands for each edge.
        boundary.band_height = BUCKET_NM.max((high - low) / (2 * polygon.len() as i64));
        boundary.first_band = low.div_euclid(boundary.band_height);
        let count = high.div_euclid(boundary.band_height) - boundary.first_band + 1;
        boundary.bands = vec![Vec::new(); count as usize];
        for (a, b) in edges(polygon) {
            let range = boundary.band_range(a[1].min(b[1]), a[1].max(b[1]));
            if range.len() > EDGE_BANDS {
                boundary.large.push((a, b));
            } else {
                for band in range {
                    boundary.bands[band].push((a, b));
                }
            }
        }
        boundary
    }

    fn band_range(&self, min_y: i64, max_y: i64) -> std::ops::Range<usize> {
        let index = |y: i64| {
            (y.div_euclid(self.band_height) - self.first_band).clamp(-1, self.bands.len() as i64)
        };
        let (low, high) = (index(min_y).max(0), index(max_y) + 1);
        low as usize..(high.max(low) as usize).min(self.bands.len())
    }

    fn band_edges(&self, min_y: i64, max_y: i64) -> impl Iterator<Item = &(Point, Point)> {
        self.bands[self.band_range(min_y, max_y)]
            .iter()
            .flatten()
            .chain(&self.large)
    }

    /// Same parity rule as `inside`, restricted to edges spanning the point's band.
    pub(crate) fn inside(&self, point: Point) -> bool {
        let mut contained = false;
        for &(a, b) in self.band_edges(point[1], point[1]) {
            if (a[1] > point[1]) != (b[1] > point[1]) && (cross(a, b, point) > 0) == (b[1] > a[1]) {
                contained = !contained;
            }
        }
        contained
    }

    /// Same result as `near_boundary` on the whole polygon.
    fn near(&self, a: Point, b: Point, radius: i64, clearance: i64) -> bool {
        let margin = radius + clearance;
        let nearby = Bounds::between(a, b).grow(margin);
        if !nearby.intersects(self.bounds) {
            return false;
        }
        self.band_edges(nearby.min[1], nearby.max[1])
            .any(|&(c, d)| {
                nearby.intersects(Bounds::between(c, d))
                    && too_near(distance_squared(a, b, c, d), margin as f64, clearance)
            })
    }
}

struct Edges {
    outline: Boundary,
    cutouts: Vec<Boundary>,
}

/// What is on the board before the job, with an index by place. It takes long to make for a large board, so
/// everything that looks at one request shares it.
struct Fixed<'a> {
    board: &'a Request,
    partners: HashMap<&'a str, &'a str>,
    edges: Arc<Edges>,
    layers: Vec<Layer<'a>>,
    holes: Holes<'a>,
    corner_guards: Cells<Vec<&'a CornerGuard>>,
}

/// A request with the index of its copper.
#[derive(Clone)]
pub(crate) struct Prepared<'a> {
    pub(crate) request: &'a Request,
    fixed: Arc<Fixed<'a>>,
}

/// The copper of the board and that of the job.
#[derive(Clone)]
pub struct Geometry<'a> {
    board: &'a Request,
    fixed: Arc<Fixed<'a>>,
    /// Copper and holes that came later.
    layers: Vec<Layer<'a>>,
    holes: Holes<'a>,
    legality_revision: usize,
}

const SIN_FIVE_DEGREES_SQUARED: f64 = 0.007_596_123_493_895_97;
const CORNER_JOIN_NM: i64 = 1_000;
const CORNER_DOT_TOLERANCE: f64 = 0.001_745_328_365_898_308_8; // sin(0.1°)

fn span_squared(a: Point, b: Point) -> i128 {
    let x = i128::from(b[0] - a[0]);
    let y = i128::from(b[1] - a[1]);
    x * x + y * y
}

pub(crate) fn legal_corner_departure(directions: &[Point], points: &[Point]) -> bool {
    if directions.is_empty() {
        return true;
    }
    // The native corner checker ignores sub-micron segments. Such segments
    // cannot serve as a chamfer or hide the true departure direction.
    let Some(pair) = points
        .windows(2)
        .find(|p| span_squared(p[0], p[1]) > i128::from(CORNER_JOIN_NM).pow(2))
    else {
        return false;
    };
    let dx = (pair[1][0] - pair[0][0]) as f64;
    let dy = (pair[1][1] - pair[0][1]) as f64;
    directions.iter().all(|&[x, y]| {
        let (x, y) = (x as f64, y as f64);
        (dx * x + dy * y).abs() > dx.hypot(dy) * x.hypot(y) * CORNER_DOT_TOLERANCE
    })
}

#[derive(Clone, Copy)]
struct Hole<'a> {
    at: Point,
    diameter: i64,
    reusable_on: Option<&'a str>,
    item_id: Option<&'a str>,
}

#[derive(Clone, Default)]
struct Holes<'a> {
    cells: Cells<Vec<Hole<'a>>>,
    large: Vec<Hole<'a>>,
}

impl<'a> Holes<'a> {
    fn add(&mut self, hole: Hole<'a>) {
        let extent = Bounds::between(hole.at, hole.at).grow((hole.diameter + 1) / 2);
        // Like large copper, a hole spanning many cells is checked by every query.
        if buckets(extent).take(257).count() > 256 {
            self.large.push(hole);
        } else {
            for key in buckets(extent) {
                self.cells.entry(key).or_default().push(hole);
            }
        }
    }

    fn nearby(&self, area: Bounds) -> impl Iterator<Item = &Hole<'a>> {
        self.large
            .iter()
            .chain(buckets(area).flat_map(|key| self.cells.get(&key).into_iter().flatten()))
    }
}

pub fn drills_separate(
    a: Point,
    a_diameter: i64,
    b: Point,
    b_diameter: i64,
    clearance: i64,
) -> bool {
    let dx = i128::from(a[0] - b[0]) * 2;
    let dy = i128::from(a[1] - b[1]) * 2;
    let minimum = i128::from(a_diameter + b_diameter + 2 * clearance);
    dx * dx + dy * dy >= minimum * minimum
}

#[cfg(test)]
thread_local! {
    /// How often this thread made an index of a whole board.
    pub(crate) static INDEXED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

impl<'a> Fixed<'a> {
    fn bare(board: &'a Request, edges: Arc<Edges>) -> Self {
        Self {
            board,
            partners: if board.track_spacing_nm.is_empty() {
                HashMap::new()
            } else {
                board.partner_nets()
            },
            edges,
            layers: board.layers.iter().map(|_| Layer::default()).collect(),
            holes: Holes::default(),
            corner_guards: Cells::default(),
        }
    }

    fn new(board: &'a Request) -> Self {
        #[cfg(test)]
        INDEXED.with(|count| count.set(count.get() + 1));
        let edges = Edges {
            outline: Boundary::new(&board.outline),
            cutouts: board.cutouts.iter().map(|p| Boundary::new(p)).collect(),
        };
        let mut fixed = Self::bare(board, Arc::new(edges));
        let widths: HashMap<_, _> = board
            .nets
            .iter()
            .map(|net| (net.name.as_str(), net.width_nm))
            .collect();
        for item in &board.obstacles {
            if item.zone {
                continue;
            }
            let layer = board
                .layers
                .iter()
                .position(|name| *name == item.layer)
                .expect("validated layer");
            let (shape, bounds) = match &item.straight_track {
                Some(track) => (
                    Shape::NativeTrack {
                        track,
                        interior: widths.get(item.net.as_str()).and_then(|&width| {
                            track_interior(track.start, track.end, track.width_nm, width)
                        }),
                    },
                    Bounds::between(track.start, track.end).grow((track.width_nm + 1) / 2),
                ),
                None => (
                    Shape::Polygon(&item.polygon),
                    Bounds::polygon(&item.polygon),
                ),
            };
            fixed.layers[layer].add(Copper {
                shape,
                net: &item.net,
                clearance: item.clearance_nm,
                track_spacing: if item.straight_track.is_some() {
                    board.track_spacing(&item.net)
                } else {
                    0
                },
                blocks: item.blocks,
                bounds,
                pad_id: item.pad_id.as_deref(),
                pad_contact: item.contact_polygon(),
                item_id: item.item_id.as_deref(),
                provisional: false,
            });
        }
        for drill in &board.drills {
            fixed.holes.add(Hole {
                at: drill.at,
                diameter: drill.diameter_nm,
                reusable_on: drill.reusable.then_some(&drill.net),
                item_id: drill.item_id.as_deref(),
            });
        }
        for guard in &board.corner_guards {
            let cell = (
                guard.at[0].div_euclid(BUCKET_NM),
                guard.at[1].div_euclid(BUCKET_NM),
            );
            fixed.corner_guards.entry(cell).or_default().push(guard);
        }
        fixed
    }
}

impl<'a> Prepared<'a> {
    pub(crate) fn new(request: &'a Request) -> Self {
        Self {
            request,
            fixed: Arc::new(Fixed::new(request)),
        }
    }

    /// The copper of the board alone.
    pub(crate) fn geometry(&self) -> Geometry<'a> {
        Geometry::over(Arc::clone(&self.fixed))
    }
}

impl<'a> Geometry<'a> {
    fn over(fixed: Arc<Fixed<'a>>) -> Self {
        let board = fixed.board;
        Self {
            board,
            fixed,
            layers: board.layers.iter().map(|_| Layer::default()).collect(),
            holes: Holes::default(),
            legality_revision: 0,
        }
    }

    /// The same board without any copper, holes and corner guards.
    pub(crate) fn emptied(&self) -> Self {
        let edges = Arc::clone(&self.fixed.edges);
        Self::over(Arc::new(Fixed::bare(self.board, edges)))
    }

    pub(crate) fn legality_revision(&self) -> usize {
        self.legality_revision
    }

    pub fn new(board: &'a Request) -> Self {
        Prepared::new(board).geometry()
    }

    fn nearby(&self, layer: usize, area: Bounds) -> impl Iterator<Item = &Copper<'a>> {
        let fixed = self.fixed.layers[layer].nearby(area);
        fixed.chain(self.layers[layer].nearby(area))
    }

    fn blockers<'b>(
        &'b self,
        layer: usize,
        net: &'b Net,
        a: Point,
        b: Point,
        new: New,
    ) -> impl Iterator<Item = &'b Copper<'a>> + 'b {
        let partners = &self.fixed.partners;
        let fixed = self.fixed.layers[layer].blockers(net, a, b, new, partners);
        fixed.chain(self.layers[layer].blockers(net, a, b, new, partners))
    }

    /// Whether there are [`blockers`](Self::blockers). A search asks this for each step, and most layers have no copper
    /// of the job yet.
    fn blocked(&self, layer: usize, net: &Net, a: Point, b: Point, new: New) -> bool {
        let hit = |layer: &Layer<'_>| {
            layer
                .blockers(net, a, b, new, &self.fixed.partners)
                .next()
                .is_some()
        };
        let later = &self.layers[layer];
        hit(&self.fixed.layers[layer]) || !later.items.is_empty() && hit(later)
    }

    /// Whether a via stands on a pad that does not take one. Only the board has pads.
    fn on_pad(&self, approvals: &[String], net: &Net, at: Point, radius: i64) -> bool {
        let mut layers = self.fixed.layers.iter();
        layers.any(|layer| layer.pad_blocks_via(approvals, net, at, radius))
    }

    pub fn corner_directions(&self, net: &Net, layer: usize, at: Point) -> Vec<Point> {
        let guards = &self.fixed.corner_guards;
        if guards.is_empty() {
            return Vec::new();
        }
        buckets(Bounds::between(at, at).grow(CORNER_JOIN_NM))
            .flat_map(|key| guards.get(&key).into_iter().flatten())
            .filter(|guard| {
                guard.net == net.name
                    && guard.layer == self.board.layers[layer]
                    && span_squared(guard.at, at) <= i128::from(CORNER_JOIN_NM).pow(2)
            })
            .map(|guard| guard.direction)
            .collect()
    }

    pub(crate) fn add_current_branch(&mut self, track: &Track, net: &'a Net) {
        let interior = track_interior(track.start, track.end, track.width_nm, net.width_nm);
        self.add_generated_track(track, &net.name, net.clearance_nm, interior);
    }

    fn add_generated_track(
        &mut self,
        track: &Track,
        net: &'a str,
        clearance: i64,
        interior: Option<(Point, Point)>,
    ) {
        self.legality_revision += 1;
        let layer = self
            .board
            .layers
            .iter()
            .position(|name| *name == track.layer)
            .expect("validated layer");
        let radius = (track.width_nm + 1) / 2;
        self.layers[layer].add(Copper {
            shape: Shape::GeneratedTrack {
                start: track.start,
                end: track.end,
                width: track.width_nm,
                interior,
            },
            net,
            clearance,
            track_spacing: self.board.track_spacing(net),
            blocks: Blocks::All,
            bounds: Bounds::between(track.start, track.end).grow(radius),
            pad_id: None,
            pad_contact: None,
            item_id: None,
            provisional: true,
        });
    }

    /// Adds what the job laid for a net.
    pub(crate) fn add_net(&mut self, net: &'a Net, tracks: &[Track], vias: &[Via]) {
        for track in tracks {
            self.add_generated_track(track, &net.name, net.clearance_nm, None);
        }
        for via in vias {
            self.add_generated_via(via, &net.name, net.clearance_nm);
        }
    }

    fn add_generated_via(&mut self, via: &Via, net: &'a str, clearance: i64) {
        let radius = (via.diameter_nm + 1) / 2;
        let bounds = Bounds::between(via.at, via.at).grow(radius);
        let clearance = self
            .board
            .via_clearance(clearance, via.diameter_nm, via.drill_nm);
        for layer in &mut self.layers {
            layer.add(Copper {
                shape: Shape::Stroke(via.at, via.at, via.diameter_nm),
                net,
                clearance,
                track_spacing: 0,
                blocks: Blocks::All,
                bounds,
                pad_id: None,
                pad_contact: None,
                item_id: None,
                provisional: true,
            });
        }
        self.add_drill(via.at, via.drill_nm, Some(net));
    }

    /// Keep unrelated later rail links from feeding a decoupling branch again,
    /// including through an overlapping feeder stub.
    pub fn protect_decoupling(&mut self, tracks: &[&Track], pads: &HashSet<&str>) {
        self.legality_revision += 1;
        for track in tracks {
            let layer = self
                .board
                .layers
                .iter()
                .position(|name| *name == track.layer)
                .expect("decoupling layer");
            let radius = (track.width_nm + 1) / 2;
            self.layers[layer].add(Copper {
                shape: Shape::Stroke(track.start, track.end, track.width_nm),
                net: "",
                clearance: 0,
                track_spacing: 0,
                blocks: Blocks::All,
                bounds: Bounds::between(track.start, track.end).grow(radius),
                pad_id: None,
                pad_contact: None,
                item_id: None,
                provisional: false,
            });
        }
        for pad in self
            .board
            .obstacles
            .iter()
            .filter(|item| item.pad_id.as_deref().is_some_and(|id| pads.contains(id)))
        {
            let layer = self
                .board
                .layers
                .iter()
                .position(|name| *name == pad.layer)
                .expect("decoupling pad layer");
            self.layers[layer].add(Copper {
                shape: Shape::Polygon(&pad.polygon),
                net: "",
                clearance: 0,
                track_spacing: 0,
                blocks: Blocks::All,
                bounds: Bounds::polygon(&pad.polygon),
                pad_id: None,
                pad_contact: None,
                item_id: pad.item_id.as_deref(),
                provisional: false,
            });
        }
    }

    pub fn add_drill(&mut self, at: Point, diameter: i64, reusable_on: Option<&'a str>) {
        self.legality_revision += 1;
        self.holes.add(Hole {
            at,
            diameter,
            reusable_on,
            item_id: None,
        });
    }

    fn drill_nearby(&self, at: Point, radius: i64) -> impl Iterator<Item = &Hole<'a>> {
        let area = Bounds::between(at, at).grow(radius);
        self.fixed.holes.nearby(area).chain(self.holes.nearby(area))
    }

    /// Whether copper of a net with this radius is on the board, with the distance to its edges.
    fn on_board(&self, net: &Net, a: Point, b: Point, radius: i64) -> bool {
        let clearance = net.clearance_nm.max(self.board.edge_clearance_nm);
        let Edges { outline, cutouts } = &*self.fixed.edges;
        outline.inside(a)
            && outline.inside(b)
            && !outline.near(a, b, radius, clearance)
            && !cutouts.iter().any(|cutout| {
                cutout.inside(a) || cutout.inside(b) || cutout.near(a, b, radius, clearance)
            })
    }

    /// Prove an entire grid window is strictly within the board and away from
    /// all outline and cutout edges. Edge boxes are conservative for diagonals.
    pub(crate) fn board_window_clear(&self, net: &Net, window: Bounds, vias: bool) -> bool {
        let diameter = if vias {
            net.width_nm.max(net.via_diameter_nm)
        } else {
            net.width_nm
        };
        let margin = (diameter + 1) / 2 + net.clearance_nm.max(self.board.edge_clearance_nm);
        let vicinity = window.grow(margin);
        let contains_boundary = |polygon: &[Point]| {
            edges(polygon).any(|(a, b)| vicinity.intersects(Bounds::between(a, b)))
        };
        inside(window.min, &self.board.outline)
            && !contains_boundary(&self.board.outline)
            && !self
                .board
                .cutouts
                .iter()
                .any(|cutout| inside(window.min, cutout) || contains_boundary(cutout))
    }

    pub fn track_clear(&self, net: &Net, layer: usize, a: Point, b: Point) -> bool {
        self.grid_track_clear(self.track_rules(net), layer, a, b, false)
    }

    /// Look up the spacing once for all the edges of a grid.
    pub(crate) fn track_rules<'n>(&self, net: &'n Net) -> (&'n Net, i64) {
        (net, self.board.track_spacing(&net.name))
    }

    pub(crate) fn trace_blockers(
        &self,
        net: &Net,
        layer: usize,
        a: Point,
        b: Point,
    ) -> Vec<BlockerKey<'a>> {
        let radius = (net.width_nm + 1) / 2;
        if !self.on_board(net, a, b, radius) {
            return vec![BlockerKey {
                net: "",
                item_id: None,
                layer,
                reason: BlockReason::BoardEdgeOrCutout,
                provisional: false,
                segment: None,
            }];
        }
        self.blockers(
            layer,
            net,
            a,
            b,
            New::track(net, self.board.track_spacing(&net.name)),
        )
        .map(|item| BlockerKey {
            net: item.net,
            item_id: item.item_id.or(item.pad_id),
            layer,
            reason: if item.pad_id.is_some() {
                BlockReason::PadClearance
            } else {
                BlockReason::CopperClearance
            },
            provisional: item.provisional,
            segment: item.segment(),
        })
        .collect()
    }

    pub(crate) fn via_blockers(&self, net: &Net, layer: usize, at: Point) -> Vec<BlockerKey<'a>> {
        let radius = (net.via_diameter_nm + 1) / 2;
        if !self.on_board(net, at, at, radius) {
            return vec![BlockerKey {
                net: "",
                item_id: None,
                layer,
                reason: BlockReason::BoardEdgeOrCutout,
                provisional: false,
                segment: None,
            }];
        }
        let area = Bounds::between(at, at).grow(radius);
        let mut keys = Vec::new();
        for layer in 0..self.layers.len() {
            for item in self.nearby(layer, area) {
                let Some(id) = item.pad_id else { continue };
                if (item.net != net.name
                    || !self
                        .board
                        .via_in_pad_approved
                        .iter()
                        .any(|approved| approved == id))
                    && item.bounds.intersects(area)
                    && matches!(item.shape, Shape::Polygon(polygon)
                        if inside(at, polygon) || crosses_boundary(at, at, polygon, radius))
                {
                    keys.push(BlockerKey {
                        net: item.net,
                        item_id: item.item_id.or(Some(id)),
                        layer,
                        reason: BlockReason::AnnulusOnPad,
                        provisional: false,
                        segment: None,
                    });
                }
            }
            keys.extend(
                self.blockers(layer, net, at, at, New::via(self.board, net))
                    .map(|item| BlockerKey {
                        net: item.net,
                        item_id: item.item_id.or(item.pad_id),
                        layer,
                        reason: BlockReason::ViaClearance,
                        provisional: item.provisional,
                        segment: item.segment(),
                    }),
            );
        }
        let drill_radius = (net.via_drill_nm + 1) / 2 + self.board.min_hole_to_hole_nm;
        for hole in self.drill_nearby(at, drill_radius).filter(|hole| {
            !drills_separate(
                at,
                net.via_drill_nm,
                hole.at,
                hole.diameter,
                self.board.min_hole_to_hole_nm,
            )
        }) {
            keys.push(BlockerKey {
                net: hole.reusable_on.unwrap_or(""),
                item_id: hole.item_id,
                layer,
                reason: BlockReason::DrillSpacing,
                provisional: false,
                segment: None,
            });
        }
        keys
    }

    pub(crate) fn grid_track_clear(
        &self,
        (net, track_spacing): (&Net, i64),
        layer: usize,
        a: Point,
        b: Point,
        board_clear: bool,
    ) -> bool {
        let radius = (net.width_nm + 1) / 2;
        (board_clear || self.on_board(net, a, b, radius))
            && !self.blocked(layer, net, a, b, New::track(net, track_spacing))
    }

    pub(crate) fn via_on_board(&self, net: &Net, at: Point) -> bool {
        self.on_board(net, at, at, (net.via_diameter_nm + 1) / 2)
    }

    pub fn via_clear(&self, net: &Net, at: Point) -> bool {
        self.grid_via_clear(net, at, false)
    }

    pub(crate) fn grid_via_clear(&self, net: &Net, at: Point, board_clear: bool) -> bool {
        self.reuses_drill(net, at) || self.fresh_via_clear(net, at, board_clear, |_| net)
    }

    /// The other member of a differential pair can require a different gap on each layer.
    pub(crate) fn fresh_via_clear<'b>(
        &self,
        net: &Net,
        at: Point,
        board_clear: bool,
        on_layer: impl Fn(usize) -> &'b Net,
    ) -> bool {
        let drill_radius = (net.via_drill_nm + 1) / 2 + self.board.min_hole_to_hole_nm;
        let near = |holes: &Holes<'_>| {
            let area = Bounds::between(at, at).grow(drill_radius);
            holes.nearby(area).any(|hole| {
                !drills_separate(
                    at,
                    net.via_drill_nm,
                    hole.at,
                    hole.diameter,
                    self.board.min_hole_to_hole_nm,
                )
            })
        };
        if near(&self.fixed.holes) || near(&self.holes) {
            return false;
        }
        let radius = (net.via_diameter_nm + 1) / 2;
        (board_clear || self.on_board(net, at, at, radius))
            && !self.on_pad(&self.board.via_in_pad_approved, net, at, radius)
            && (0..self.layers.len()).all(|layer| {
                !self.blocked(layer, net, at, at, New::via(self.board, on_layer(layer)))
            })
    }

    pub fn reuses_drill(&self, net: &Net, at: Point) -> bool {
        self.drill_nearby(at, 0)
            .any(|hole| hole.at == at && hole.reusable_on == Some(net.name.as_str()))
    }

    pub(crate) fn reusable_near<'b>(
        &'b self,
        net: &'b str,
        at: Point,
        radius: i64,
    ) -> impl Iterator<Item = Point> + 'b {
        self.drill_nearby(at, radius)
            .filter(move |hole| hole.reusable_on == Some(net))
            .map(|hole| hole.at)
    }

    /// A stitch on the inside of a bend must clear both arms. Also check
    /// the gap when a return via is shared with a nearby fence.
    pub(crate) fn clears_fences(
        &self,
        at: Point,
        diameter: i64,
        rule: &crate::GroundViaRule,
        max_gap: i64,
    ) -> bool {
        if rule.fences.is_empty() {
            return true;
        }
        let area = Bounds::between(at, at).grow((diameter + 1) / 2 + max_gap);
        (0..self.layers.len()).all(|layer| {
            self.nearby(layer, area).all(|item| {
                let (a, b, width) = match item.shape {
                    Shape::NativeTrack { track, .. } => (track.start, track.end, track.width_nm),
                    Shape::GeneratedTrack {
                        start, end, width, ..
                    } => (start, end, width),
                    _ => return true,
                };
                rule.fences.get(item.net).is_none_or(|fence| {
                    let offset = (diameter + width) as f64 / 2.0 + fence.gap_nm as f64;
                    point_distance_squared(at, a, b) >= offset * offset
                })
            })
        })
    }

    pub fn grid_origin(&self) -> Point {
        self.board.grid_origin_nm
    }

    pub fn routing_via_at(&self, net: &Net, at: Point) -> bool {
        (self.board.on_grid(at) && self.board.on_via_grid(at)) || self.reuses_drill(net, at)
    }

    pub(crate) fn costs(&self) -> &'a Costs {
        &self.board.costs
    }

    /// A net with a length to keep has to be one path on one layer.
    pub(crate) fn takes_vias(&self, net: &Net) -> bool {
        !self.board.has_length(&net.name)
    }

    pub fn terminal_via_clear(&self, net: &Net, at: Point) -> bool {
        self.routing_via_at(net, at) && self.via_clear(net, at)
    }

    pub(crate) fn off_pad_via(&self, net: &Net, at: Point) -> bool {
        let radius = (net.via_diameter_nm + 1) / 2;
        self.terminal_via_clear(net, at) && !self.on_pad(&[], net, at, radius)
    }

    pub fn pad_polygons<'b>(
        &'b self,
        net: &'b Net,
        layer: usize,
        pad_id: &'b str,
        at: Point,
    ) -> impl Iterator<Item = &'a [Point]> + 'b {
        self.nearby(layer, Bounds::between(at, at))
            .filter(move |item| item.pad_id == Some(pad_id) && item.net == net.name)
            .filter_map(|item| item.pad_contact)
    }

    pub fn track_ends_at(&self, layer: usize, at: Point) -> bool {
        self.nearby(layer, Bounds::between(at, at))
            .any(|item| match item.shape {
                Shape::NativeTrack { track, .. } => track.start == at || track.end == at,
                Shape::GeneratedTrack { start, end, .. } => start == at || end == at,
                _ => false,
            })
    }

    pub fn pad_exit_distance(
        &self,
        layer: usize,
        pad_id: &str,
        at: Point,
        direction: [f64; 2],
    ) -> f64 {
        self.nearby(layer, Bounds::between(at, at))
            .filter(|item| item.pad_id == Some(pad_id))
            .filter_map(|item| match item.shape {
                Shape::Polygon(poly) => Some(poly),
                _ => None,
            })
            .flat_map(|poly| edges(poly))
            .filter_map(|(a, b)| {
                let rx = (a[0] - at[0]) as f64;
                let ry = (a[1] - at[1]) as f64;
                let sx = (b[0] - a[0]) as f64;
                let sy = (b[1] - a[1]) as f64;
                let divisor = direction[0] * sy - direction[1] * sx;
                if divisor.abs() < 1e-9 {
                    return None;
                }
                let t = (rx * sy - ry * sx) / divisor;
                let u = (rx * direction[1] - ry * direction[0]) / divisor;
                (t >= 0.0 && (0.0..=1.0).contains(&u)).then_some(t)
            })
            .fold(0.0, f64::max)
    }
}

#[cfg(test)]
mod tests {
    use std::slice;

    use super::*;
    use crate::protocol::Obstacle;

    const NM: i64 = 100_000;

    fn square(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    }

    fn board() -> Request {
        let size = 100 * NM;
        let mut request = Request::new(square(0, 0, size, size), vec!["F".into(), "B".into()]);
        request.nets = ["A", "B"]
            .map(|name| Net {
                name: name.into(),
                width_nm: 2 * NM,
                clearance_nm: 2 * NM,
                via_diameter_nm: 6 * NM,
                via_drill_nm: 3 * NM,
                ..Net::default()
            })
            .to_vec();
        request
    }

    #[test]
    fn exactly_the_clearance_is_enough_beside_every_kind_of_copper_and_edge() {
        let mut request = board();
        request.cutouts = vec![square(20 * NM, 20 * NM, 30 * NM, 30 * NM)];
        request.obstacles = vec![Obstacle {
            layer: "F".into(),
            net: "B".into(),
            polygon: square(60 * NM, 20 * NM, 70 * NM, 30 * NM),
            ..Obstacle::default()
        }];
        let geometry = Geometry::new(&request);
        let net = &request.nets[0];
        for (what, x, side) in [
            ("outline", 0, 1),
            ("cut-out", 20 * NM, -1),
            ("cut-out", 30 * NM, 1),
            ("polygon", 60 * NM, -1),
            ("polygon", 70 * NM, 1),
        ] {
            for (nearer, clear) in [(0, true), (1, false)] {
                let at = x + side * (3 * NM - nearer);
                let track = geometry.track_clear(net, 0, [at, 15 * NM], [at, 35 * NM]);
                assert_eq!(
                    track, clear,
                    "track beside {what} at {x}, {nearer} nm nearer"
                );
                let at = x + side * (5 * NM - nearer);
                let via = geometry.via_clear(net, [at, 25 * NM]);
                assert_eq!(via, clear, "via beside {what} at {x}, {nearer} nm nearer");
            }
        }
    }

    #[test]
    fn a_via_and_a_track_keep_the_same_distance_in_both_orders() {
        for extra in [0, 1] {
            check_via_spacing(extra);
        }
    }

    fn check_via_spacing(extra: i64) {
        let mut request = board();
        for net in &mut request.nets {
            net.via_diameter_nm += extra;
            net.width_nm += extra;
        }
        let [a, b] = [&request.nets[0], &request.nets[1]];
        for (nearer, clear) in [(0, true), (1, false)] {
            let ends = [[10 * NM, 50 * NM], [90 * NM, 50 * NM]];
            // Two extra half nanometres together add one nanometre.
            let at = [50 * NM, 56 * NM + extra - nearer];
            let track = Track {
                net: b.name.clone(),
                layer: "F".into(),
                start: ends[0],
                end: ends[1],
                width_nm: b.width_nm,
            };
            let mut with_track = Geometry::new(&request);
            with_track.add_net(b, slice::from_ref(&track), &[]);
            assert_eq!(with_track.via_clear(a, at), clear);
            let via = Via {
                net: b.name.clone(),
                at,
                diameter_nm: b.via_diameter_nm,
                drill_nm: b.via_drill_nm,
            };
            let mut with_via = Geometry::new(&request);
            with_via.add_net(b, &[], slice::from_ref(&via));
            assert_eq!(with_via.track_clear(a, 0, ends[0], ends[1]), clear);
            let next = [at[0] + 8 * NM + extra - nearer, at[1]];
            assert_eq!(with_via.via_clear(a, next), clear);
        }
    }

    #[test]
    fn the_hole_of_a_new_via_keeps_its_distance_to_copper_in_both_orders() {
        let mut request = board();
        request.min_hole_to_copper_nm = 5 * NM;
        let [a, b] = [&request.nets[0], &request.nets[1]];
        let ends = [[10 * NM, 50 * NM], [90 * NM, 50 * NM]];
        for (nearer, clear) in [(0, true), (1, false)] {
            // The hole and the track have radii of 0.15 mm and 0.1 mm. The ring is only 0.15 mm wide.
            let at = [50 * NM, 57 * NM + NM / 2 - nearer];
            let track = Track {
                net: b.name.clone(),
                layer: "F".into(),
                start: ends[0],
                end: ends[1],
                width_nm: b.width_nm,
            };
            let mut with_track = Geometry::new(&request);
            with_track.add_net(b, slice::from_ref(&track), &[]);
            assert_eq!(with_track.via_clear(a, at), clear);
            let via = Via {
                net: b.name.clone(),
                at,
                diameter_nm: b.via_diameter_nm,
                drill_nm: b.via_drill_nm,
            };
            let mut with_via = Geometry::new(&request);
            with_via.add_net(b, &[], slice::from_ref(&via));
            assert_eq!(with_via.track_clear(a, 0, ends[0], ends[1]), clear);
        }
    }

    #[test]
    fn copper_without_a_clearance_does_not_touch_other_copper() {
        let mut request = board();
        request.nets[0].clearance_nm = 0;
        request.obstacles = vec![Obstacle {
            layer: "F".into(),
            net: "B".into(),
            polygon: square(60 * NM, 20 * NM, 70 * NM, 30 * NM),
            ..Obstacle::default()
        }];
        let geometry = Geometry::new(&request);
        for (x, clear) in [(59 * NM, false), (59 * NM - 1, true)] {
            let track = [[x, 15 * NM], [x, 35 * NM]];
            assert_eq!(
                geometry.track_clear(&request.nets[0], 0, track[0], track[1]),
                clear
            );
        }
    }

    #[test]
    fn a_tall_comb_outline_stays_small_and_gives_the_same_answers() {
        // Teeth over the whole height of a board of 4 x 4 m.
        const HALF: i64 = 2_000_000_000;
        let mut comb: Polygon = Vec::new();
        for tooth in 0..500 {
            let (x, y) = (-HALF + tooth * 200_000, HALF - 1_000_000);
            comb.extend([[x, -HALF], [x + 50_000, -HALF]]);
            comb.extend([[x + 100_000, y], [x + 150_000, y]]);
        }
        comb.extend([[HALF, HALF - 1_000_000], [HALF, HALF], [-HALF, HALF]]);
        let sliver = vec![[0, -HALF], [1_000, HALF], [0, HALF]];
        for polygon in [&comb, &sliver] {
            let boundary = Boundary::new(polygon);
            let kept: usize = boundary.bands.iter().map(Vec::len).sum();
            assert!(kept + boundary.large.len() <= EDGE_BANDS * polygon.len());
            assert!(boundary.bands.len() <= 2 * polygon.len() + 2);
        }
        let boundary = Boundary::new(&comb);
        for step in 0..400 {
            let at = [-HALF + step * 233_333, -HALF + step * 9_999_991];
            let to = [at[0] + 30_000, at[1] + 30_000];
            assert_eq!(boundary.inside(at), inside(at, &comb), "{at:?}");
            assert_eq!(
                boundary.near(at, to, 10_000, 5_000),
                near_boundary(at, to, &comb, 10_000, 5_000),
                "{at:?}"
            );
        }
    }
}
