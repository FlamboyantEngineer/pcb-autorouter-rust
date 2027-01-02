//! Where two nets run beside each other, and for how long.

use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};

use super::coupling::Validity;
use super::noise::Stretch;
use super::stack::{LAYERS_APART, Shield, Stack, around};
use crate::crosstalk::Beside;
use crate::geometry::{Bounds, crossing, nearly_parallel};
use crate::protocol::Point;

/// Side of the squares that tracks are looked up by.
const CELL: i64 = 2_000_000;
/// A plane between two layers is checked for pieces of this length.
const PIECE: f64 = 2_000_000.0;
/// Pieces of one run. Those of a longer one are longer.
const PIECES: f64 = 256.0;
/// Comparisons of two tracks, or of the pieces of their run, in one look at the board.
pub(crate) const COMPARISONS: u64 = 5_000_000;
/// The part of a run that may lack its plane, as at the holes around vias, before the figures no longer hold.
const BROKEN: f64 = 0.1;

/// A straight track. The nets are numbers of the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Segment {
    pub(crate) net: usize,
    pub(crate) layer: usize,
    pub(crate) start: Point,
    pub(crate) end: Point,
    pub(crate) width: i64,
}

/// Joins tracks of one net that lie on one line and touch or cover each other, so that no length counts twice.
pub(super) fn joined(mut segments: Vec<Segment>) -> Vec<Segment> {
    // The same line for both directions: its direction in lowest terms and its distance from the origin.
    let line = |segment: &Segment| {
        let [dx, dy] = [0, 1].map(|i| segment.end[i] - segment.start[i]);
        let mut divisor = (dx.abs(), dy.abs());
        while divisor.1 != 0 {
            divisor = (divisor.1, divisor.0 % divisor.1);
        }
        let [dx, dy] = [dx, dy].map(|side| side / divisor.0);
        let [x, y] = segment.start.map(i128::from);
        let side = x * i128::from(dy) - y * i128::from(dx);
        (segment.net, segment.layer, [dx, dy], side)
    };
    let mut rows: Vec<_> = segments
        .drain(..)
        .filter(|segment| segment.start != segment.end)
        .map(|mut segment| {
            if segment.end < segment.start {
                std::mem::swap(&mut segment.start, &mut segment.end);
            }
            (line(&segment), segment)
        })
        .collect();
    rows.sort_unstable_by_key(|(line, segment)| (*line, segment.start));
    let mut active = BinaryHeap::new();
    for group in rows.chunk_by(|a, b| a.0 == b.0) {
        if let [(_, only)] = group {
            segments.push(*only);
            continue;
        }
        // On each common line, use the widest copper until it ends or a new track starts.
        // A thin track can continue on both sides of a wider one.
        let first = segments.len();
        for (i, (_, segment)) in group.iter().enumerate() {
            active.push((segment.width, segment.end));
            let next = group.get(i + 1).map_or([i64::MAX; 2], |(_, s)| s.start);
            let mut start = segment.start;
            while let Some(&(width, until)) = active.peek() {
                let end = until.min(next);
                if start < end {
                    if let Some(last) = segments[first..].last_mut()
                        && last.end == start
                        && last.width == width
                    {
                        last.end = end;
                    } else {
                        segments.push(Segment {
                            start,
                            end,
                            width,
                            ..*segment
                        });
                    }
                    start = end;
                }
                if until > next {
                    break;
                }
                active.pop();
            }
        }
    }
    segments
}

/// Tracks that can be found by place.
#[derive(Default)]
pub(crate) struct Index {
    pub(crate) segments: Vec<Segment>,
    cells: HashMap<[i64; 2], Vec<u32>>,
    widest: i64,
}

/// The boxes around the pieces of a line that are no longer than a cell.
fn boxes(start: Point, end: Point) -> impl Iterator<Item = Bounds> {
    let long = (0..2).map(|i| start[i].abs_diff(end[i])).max().unwrap_or(0);
    let count = i64::try_from(long).unwrap_or(i64::MAX) / CELL + 1;
    let at = move |step: i64| {
        [0, 1].map(|i| {
            let way = i128::from(end[i] - start[i]) * i128::from(step) / i128::from(count);
            start[i] + way as i64
        })
    };
    (0..count).map(move |step| Bounds::between(at(step), at(step + 1)))
}

fn cells(area: Bounds) -> impl Iterator<Item = [i64; 2]> {
    let [low, high] = [area.min, area.max].map(|corner| corner.map(|side| side.div_euclid(CELL)));
    (low[0]..=high[0]).flat_map(move |x| (low[1]..=high[1]).map(move |y| [x, y]))
}

impl Index {
    pub(crate) fn new(segments: Vec<Segment>) -> Self {
        let segments = joined(segments);
        let mut index = Self {
            cells: HashMap::new(),
            widest: segments
                .iter()
                .map(|segment| segment.width)
                .max()
                .unwrap_or(0),
            segments,
        };
        for (number, segment) in index.segments.iter().enumerate() {
            for area in boxes(segment.start, segment.end) {
                for cell in cells(area.grow(1)) {
                    let own = index.cells.entry(cell).or_default();
                    if own.last() != Some(&(number as u32)) {
                        own.push(number as u32);
                    }
                }
            }
        }
        index
    }

    /// Cells contain centre lines. The queried track can be much narrower than the ones in the index.
    pub(crate) fn distance(&self, reach: i64, width: i64) -> i64 {
        reach + width.midpoint(self.widest)
    }

    /// The numbers of the tracks that come near these boxes, in order.
    fn near(&self, areas: impl Iterator<Item = Bounds>) -> Vec<u32> {
        let mut found: Vec<u32> = areas
            .flat_map(cells)
            .filter_map(|cell| self.cells.get(&cell))
            .flatten()
            .copied()
            .collect();
        found.sort_unstable();
        found.dedup();
        found
    }

    /// The tracks in a box, in order.
    pub(crate) fn within(&self, area: Bounds) -> impl Iterator<Item = &Segment> {
        let found = self.near(std::iter::once(area)).into_iter();
        found
            .map(|number| &self.segments[number as usize])
            .filter(move |segment| Bounds::between(segment.start, segment.end).intersects(area))
    }
}

/// All that two nets have beside each other. The one with the lower number is first.
#[derive(Debug, Default)]
pub(crate) struct Together {
    pub(crate) runs: Vec<Stretch>,
    pub(crate) layers: BTreeSet<[usize; 2]>,
    pub(crate) parallel: f64,
    pub(crate) gap: f64,
    pub(crate) shielded: f64,
    /// Beside a gap of a plane between the layers, and where nobody knows of its copper.
    pub(crate) open: f64,
    pub(crate) unknown: f64,
    /// Without the plane that the figures take for granted.
    broken: f64,
    pub(crate) crossings: usize,
    pub(crate) known_stack: bool,
}

impl Together {
    fn add(&mut self, run: Stretch) {
        if let Some(last) = self.runs.last_mut()
            && last.coupling == run.coupling
        {
            last.length += run.length;
        } else {
            self.runs.push(run);
        }
    }

    /// Takes the validity from the figures of a run that mostly lacks its plane.
    fn finish(&mut self) {
        if self.broken > BROKEN * self.parallel {
            for run in &mut self.runs {
                run.coupling.validity = Validity::Unsupported;
            }
        }
    }

    pub(crate) fn turned(&self) -> Vec<Stretch> {
        let runs = self.runs.iter();
        runs.map(|run| Stretch {
            coupling: run.coupling.swapped(),
            ..*run
        })
        .collect()
    }
}

/// Every pair of nets that is close somewhere, and how the look ended.
#[derive(Default)]
pub(crate) struct Survey {
    pub(crate) pairs: BTreeMap<[usize; 2], Together>,
    pub(crate) comparisons: u64,
    pub(crate) truncated: bool,
}

/// Looks for runs between `own` and the tracks of `index`. Without `own` it compares all tracks of the index with each
/// other. `skip` leaves out pairs of nets.
pub(crate) fn survey(
    stack: &Stack,
    index: &Index,
    own: Option<&[Segment]>,
    skip: &dyn Fn(usize, usize) -> bool,
) -> Survey {
    let mut survey = Survey::default();
    let tracks = own.unwrap_or(&index.segments);
    'tracks: for (number, a) in tracks.iter().enumerate() {
        // From the middle of one to that of the other.
        let distance = index.distance(stack.reach, a.width);
        let near = index.near(boxes(a.start, a.end).map(|area| area.grow(distance)));
        for other in near {
            if own.is_none() && other as usize <= number {
                continue;
            }
            let b = &index.segments[other as usize];
            if a.net == b.net
                || a.layer.abs_diff(b.layer) > LAYERS_APART
                || !around([a.start, a.end], stack.reach + a.width.midpoint(b.width))
                    .intersects(Bounds::between(b.start, b.end))
                || skip(a.net, b.net)
            {
                continue;
            }
            if survey.comparisons >= COMPARISONS {
                survey.truncated = true;
                break 'tracks;
            }
            let (a, b) = if a.net < b.net { (a, b) } else { (b, a) };
            survey.comparisons += 1 + compare(stack, a, b, &mut survey.pairs);
        }
    }
    for pair in survey.pairs.values_mut() {
        pair.finish();
    }
    survey
}

/// Adds what two tracks have beside each other. Returns the pieces that it looked at.
fn compare(
    stack: &Stack,
    a: &Segment,
    b: &Segment,
    pairs: &mut BTreeMap<[usize; 2], Together>,
) -> u64 {
    let key = [a.net, b.net];
    if !nearly_parallel(a.start, a.end, b.start, b.end) {
        if a.layer != b.layer && crossing([a.start, a.end], [b.start, b.end]) {
            let pair = pairs.entry(key).or_insert_with(fresh);
            pair.crossings += 1;
        }
        return 0;
    }
    let widths = [a.width, b.width];
    let half = (a.width + b.width) as f64 / 2.0;
    let limit = half + stack.reach as f64;
    let Some(beside) = Beside::new([a.start, a.end], [b.start, b.end], limit) else {
        return 0;
    };
    let Some((table, turned)) = stack.table([a.layer, b.layer], widths) else {
        return 0;
    };
    let pair = pairs.entry(key).or_insert_with(fresh);
    pair.known_stack &= stack.known(a.layer, b.layer);
    let planes = stack.planes_between(a.layer, b.layer);
    let pieces = (beside.length / PIECE).ceil().clamp(1.0, PIECES);
    let length = beside.length / pieces;
    for piece in 0..pieces as usize {
        let part = |more: f64| (piece as f64 + more) / pieces;
        let apart = [0.0, 0.5, 1.0].map(|more| beside.separation(part(more)));
        let line = [part(0.0), part(1.0)].map(|at| beside.middle(at));
        let widest = apart[0].abs().max(apart[2].abs());
        let radius = widest.midpoint(a.width.max(b.width) as f64).ceil() as i64;
        if planes {
            match stack.shield(a.layer, b.layer, line, radius) {
                Shield::Covered => {
                    pair.shielded += length;
                    continue;
                }
                Shield::Open => pair.open += length,
                Shield::Unknown => pair.unknown += length,
                Shield::None => {}
            }
        }
        let at = |apart: f64| table.at(Stack::offset(table, apart, widths));
        let mut coupling = at(apart[1]);
        if (apart[0] - apart[2]).abs() > 1.0 {
            // Simpson's rule for a distance that changes.
            let [from, to] = [at(apart[0]), at(apart[2])];
            let mean = |a: f64, b: f64, c: f64| (a + 4.0 * b + c) / 6.0;
            coupling.mutual_capacitance = mean(
                from.mutual_capacitance,
                coupling.mutual_capacitance,
                to.mutual_capacitance,
            );
            coupling.mutual_inductance = mean(
                from.mutual_inductance,
                coupling.mutual_inductance,
                to.mutual_inductance,
            );
        }
        if turned {
            coupling = coupling.swapped();
        }
        if !stack.grounded(a.layer, b.layer, line, radius) {
            pair.broken += length;
        }
        pair.layers.insert([a.layer, b.layer]);
        pair.parallel += length;
        pair.gap = pair.gap.min(Beside::gap([apart[0], apart[2]], half));
        pair.add(Stretch {
            length: length * 1e-9,
            coupling,
        });
    }
    pieces as u64
}

fn fresh() -> Together {
    Together {
        gap: f64::INFINITY,
        known_stack: true,
        ..Together::default()
    }
}
