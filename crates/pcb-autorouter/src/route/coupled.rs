//! Differential pairs that bend and change layer. The search moves the line between the two tracks.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use super::meander::{self, Teeth};
use super::{
    Bounds, Copper, Geometry, Net, Point, Request, Terminal, Track, Via, add_accepted,
    distance_between, drills_separate, routing_layers,
};
use crate::geometry::{distance_squared, trace_clearance_violated};
use crate::protocol::{DifferentialPair, Obstacle, PairFailure};
use crate::router::Stop;

/// The eight directions of the line, one step each.
const DIRECTIONS: [[i64; 2]; 8] = [
    [1, 0],
    [1, 1],
    [0, 1],
    [-1, 1],
    [-1, 0],
    [-1, -1],
    [0, -1],
    [1, -1],
];
/// What a corner costs, as length.
const CORNER: i64 = 200_000;
/// What a change of layer costs, as length.
const CHANGE: i64 = 4_000_000;
/// How much more a layer costs that only the pads are on.
const PAD_LAYER: i64 = 4;
/// How much more a step costs in the estimate where the pair is too wide for a circle around it.
const NARROW: i64 = 6;
/// So near to its end the estimate goes on in any case.
const NEAR: i64 = 1_000_000;
/// Places to look at for a link of no length, and more for each millimetre between its ends.
const PLACES: usize = 20_000;
const PLACES_MM: usize = 6_000;
/// Complete ways that are not clear, before an attempt ends.
const REFUSED: usize = 50;
/// Groups of pads to choose from at one end.
const CHOICES: usize = 4;
/// Cells of the estimate: at least this large, and at most so many on one layer.
const CELL: i64 = 250_000;
const CELLS: i64 = 120_000;
/// How much further than the pads the estimate goes.
const BEYOND: i64 = 6_000_000;
/// Room around the pads in the first search. The second one has the whole board.
const WINDOW: i64 = 6_000_000;
/// How much more the estimate counts, in percent, and how many places each attempt may look at. An estimate that counts
/// more leads to the end sooner, with a way that is a little longer.
const EFFORTS: [(i64, usize); 3] = [(20, 100_000), (50, 100_000), (20, 250_000)];
/// Ways out of the pads for each direction, layer and order of the two tracks, and how many are looked at for those.
const LAUNCHES: usize = 5;
const LAUNCH_TRIES: usize = 240;
/// How far beside its pads a pair can begin.
const LAUNCH_REACH: i64 = 1_800_000;
/// Added to the distance of the two tracks, for the rounding to whole nanometres.
const ROUNDING: i64 = 2;
/// A difference in length that is worth no bump when no rule asks for less.
const SKEW: f64 = 100_000.0;
const TOLERANCE: f64 = 1e-3;
/// Above the least length, for the rounding of all points of a track.
const ROOM: f64 = 500.0;
/// Points closer than this are one point, a little off by rounding.
const JOINED: f64 = 5.0;
/// Teeth are at most this high.
const HIGHEST: f64 = 4_000_000.0;

/// Limits for the two lengths, in nanometres.
#[derive(Clone, Copy)]
pub(super) struct Lengths {
    pub least: f64,
    pub most: f64,
    pub skew: f64,
}

pub(super) struct Coupled {
    pub copper: [Copper; 2],
    pub lengths: [f64; 2],
    /// Groups of each net that have no partner nearby. They have to be joined to the rest.
    pub rest: [Vec<usize>; 2],
}

/// The copper between two pairs of pads.
struct Link {
    copper: [Copper; 2],
    lengths: [f64; 2],
    /// The groups of pads at both ends.
    sites: [[usize; 2]; 2],
}

/// The two tracks on one layer.
#[derive(Clone, Copy)]
struct Size {
    widths: [i64; 2],
    /// Between the two middle lines.
    spacing: i64,
    /// To the other net's pads and copper, and to the land of its via.
    clearance: i64,
    via_clearance: i64,
}

/// What one of the two nets has to keep away from.
struct Side<'a> {
    /// The net with its width on each layer.
    nets: Vec<Net>,
    others: Geometry<'a>,
    /// Copper of the two nets of the pair, with the clearance that they have to each other.
    pair: Geometry<'a>,
    in_pair: Vec<Net>,
}

impl Side<'_> {
    fn track(&self, layer: usize, a: Point, b: Point) -> bool {
        a == b
            || self.others.track_clear(&self.nets[layer], layer, a, b)
                // Only the first check uses the net's own clearance to the board edge.
                && self
                    .pair
                    .grid_track_clear((&self.in_pair[layer], 0), layer, a, b, true)
    }

    fn line(&self, layer: usize, points: &[Point]) -> bool {
        points
            .windows(2)
            .all(|ends| self.track(layer, ends[0], ends[1]))
    }

    fn via(&self, at: Point) -> bool {
        // Paired transitions emit two new holes. The general via checks allow
        // reuse, including a barrel of an earlier link of this pair.
        let net = &self.nets[0];
        self.others.via_on_board(net, at)
            && self.others.grid_via_clear(net, at, true)
            && self
                .pair
                .fresh_via_clear(net, at, true, |layer| &self.in_pair[layer])
    }
}

/// A place of the line: where it is, where it goes, and on which side the positive net is.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct Place {
    at: Point,
    layer: u8,
    direction: u8,
    left: bool,
}

/// How a place was reached.
#[derive(Clone, Copy)]
enum From {
    Start(usize),
    Line(Place),
    Via(Place),
}

/// Ways from the pads to the beginning of the common part.
struct Launch {
    place: Place,
    /// Where the common part begins, a little before that place.
    begin: Point,
    /// From the pad outward, for each net.
    ways: [Vec<Point>; 2],
    cost: i64,
    /// The groups of pads.
    site: [usize; 2],
}

/// The common part on one layer.
struct Leg {
    layer: usize,
    left: bool,
    line: Vec<Point>,
}

/// A whole route, before it becomes tracks.
struct Way {
    start: [Vec<Point>; 2],
    legs: Vec<Leg>,
    vias: Vec<[Point; 2]>,
    end: [Vec<Point>; 2],
    /// The groups of pads at both ends.
    sites: [[usize; 2]; 2],
}

/// The tracks of both nets on one layer.
struct Lines {
    layer: usize,
    points: [Vec<Point>; 2],
}

struct Search<'a> {
    request: &'a Request,
    sides: [Side<'a>; 2],
    sizes: Vec<Size>,
    /// What a step costs on each layer. 0: no tracks there.
    prices: Vec<i64>,
    /// Between the middles of the two vias of a change of layer.
    via_spacing: i64,
    clearance: i64,
    /// Through vias face each other on every copper layer.
    via_clearance: i64,
}

/// About how far it is from each place to the end, around what is in the way.
struct Estimate {
    origin: Point,
    cell: i64,
    size: [i64; 2],
    costs: Vec<i64>,
    /// Where nothing is known: further than all that is.
    beyond: i64,
    /// The end is cut off from all starts.
    cut_off: bool,
}

impl Estimate {
    fn index(&self, at: Point, layer: usize, left: bool) -> Option<usize> {
        let [x, y] =
            [0, 1].map(|axis| (at[axis] - self.origin[axis] + self.cell / 2).div_euclid(self.cell));
        let [width, height] = self.size;
        ((0..width).contains(&x) && (0..height).contains(&y)).then(|| {
            ((2 * layer as i64 + i64::from(left)) * width * height + y * width + x) as usize
        })
    }

    fn at(&self, place: Place) -> i64 {
        let known = self
            .index(place.at, usize::from(place.layer), place.left)
            .and_then(|index| self.costs.get(index));
        known.copied().unwrap_or(i64::MAX).min(self.beyond)
    }
}

fn unit(direction: u8) -> [f64; 2] {
    let [x, y] = DIRECTIONS[usize::from(direction % 8)].map(|n| n as f64);
    let length = x.hypot(y);
    [x / length, y / length]
}

fn turned(direction: u8, by: i8) -> u8 {
    (i16::from(direction) + i16::from(by)).rem_euclid(8) as u8
}

fn beside(at: Point, direction: u8, across: f64) -> Point {
    let [x, y] = unit(turned(direction, 2));
    moved(at, [x * across, y * across])
}

fn moved(at: Point, by: [f64; 2]) -> Point {
    [0, 1].map(|axis| at[axis] + by[axis].round() as i64)
}

fn length(points: &[Point]) -> f64 {
    points
        .windows(2)
        .map(|ends| distance_between(ends[0], ends[1]))
        .sum()
}

/// The line beside another one, to its left when `across` is above 0.
fn parallel(line: &[Point], across: f64) -> Vec<Point> {
    let normals: Vec<[f64; 2]> = line
        .windows(2)
        .map(|ends| {
            let [x, y] = [0, 1].map(|axis| (ends[1][axis] - ends[0][axis]) as f64);
            let length = x.hypot(y).max(1.0);
            [-y / length, x / length]
        })
        .collect();
    line.iter()
        .enumerate()
        .filter_map(|(index, &at)| {
            let before = index.checked_sub(1).and_then(|index| normals.get(index));
            let after = normals.get(index);
            let ([ax, ay], [bx, by]) = (*before.or(after)?, *after.or(before)?);
            let scale = across / (1.0 + ax * bx + ay * by).max(0.1);
            Some(moved(at, [(ax + bx) * scale, (ay + by) * scale]))
        })
        .collect()
}

fn octile(from: Point, to: Bounds) -> i64 {
    let [x, y] = [0, 1].map(|axis| {
        (to.min[axis] - from[axis])
            .max(from[axis] - to.max[axis])
            .max(0)
    });
    let (long, short) = (x.max(y), x.min(y));
    long - short + (short as f64 * std::f64::consts::SQRT_2) as i64
}

/// Ways of at most three pieces between two points, in steps of 45 degrees.
fn ways(from: Point, to: Point) -> Vec<Vec<Point>> {
    let delta = [0, 1].map(|axis| to[axis] - from[axis]);
    let [x, y] = delta.map(i64::abs);
    let short = x.min(y);
    let signs = delta.map(i64::signum);
    let rest = [0, 1].map(|axis| delta[axis] - signs[axis] * short);
    let slanted = signs.map(|sign| sign * short);
    let add = |at: Point, by: Point| [0, 1].map(|axis| at[axis] + by[axis]);
    let mut found: Vec<Vec<Point>> = Vec::new();
    for first in [[0, 0], rest, rest.map(|n| n / 2)] {
        let one = add(from, first);
        let mut way = vec![from, one, add(one, slanted), to];
        way.dedup();
        if !found.contains(&way) {
            found.push(way);
        }
    }
    found
}

/// How well a way goes over into a direction: whether its last piece turns by 45 degrees at most.
fn goes_over(way: &[Point], direction: u8) -> bool {
    let [.., a, b] = way else { return true };
    let [x, y] = unit(direction);
    let [u, v] = [0, 1].map(|axis| (b[axis] - a[axis]) as f64);
    x * u + y * v > 0.7 * u.hypot(v)
}

fn apart(a: &[Point], b: &[Point], limit: f64) -> bool {
    a.windows(2).all(|a| {
        b.windows(2)
            .all(|b| distance_squared(a[0], a[1], b[0], b[1]).sqrt() + 1.5 >= limit)
    })
}

impl Search<'_> {
    fn step(&self) -> i64 {
        self.request.grid_nm
    }

    /// Steps along a direction for at least this length.
    fn steps(&self, direction: u8, length: f64) -> i64 {
        let step = self.step() as f64
            * if direction % 2 == 1 {
                std::f64::consts::SQRT_2
            } else {
                1.0
            };
        ((length / step) - 1e-9).ceil().max(1.0) as i64
    }

    fn go(&self, at: Point, direction: u8, steps: i64) -> Point {
        let by = DIRECTIONS[usize::from(direction)];
        [0, 1].map(|axis| at[axis] + by[axis] * steps * self.step())
    }

    /// How far each net is to the left of the line.
    fn across(&self, layer: usize, left: bool) -> [f64; 2] {
        let half = self.sizes[layer].spacing as f64 / 2.0;
        if left { [half, -half] } else { [-half, half] }
    }

    /// The straight part that a corner needs on both sides.
    fn corner(&self, layer: usize) -> f64 {
        0.2072 * self.sizes[layer].spacing as f64 + 1.0
    }

    fn straight(&self, layer: usize, left: bool, a: Point, b: Point, direction: u8) -> bool {
        self.across(layer, left)
            .into_iter()
            .zip(&self.sides)
            .all(|(across, side)| {
                side.track(
                    layer,
                    beside(a, direction, across),
                    beside(b, direction, across),
                )
            })
    }

    /// The outside of a corner, where a track is longer than beside the two straight parts.
    fn around(&self, layer: usize, left: bool, at: Point, from: u8, to: u8) -> bool {
        let back = DIRECTIONS[usize::from(from)];
        let on = DIRECTIONS[usize::from(to)];
        let line = [
            [0, 1].map(|axis| at[axis] - back[axis] * 1_000_000),
            at,
            [0, 1].map(|axis| at[axis] + on[axis] * 1_000_000),
        ];
        self.across(layer, left)
            .into_iter()
            .zip(&self.sides)
            .all(|(across, side)| {
                let Some(&middle) = parallel(&line, across).get(1) else {
                    return false;
                };
                side.line(
                    layer,
                    &[beside(at, from, across), middle, beside(at, to, across)],
                )
            })
    }

    /// From a place to the vias, in steps, and the way of each net.
    fn to_vias(&self, layer: usize, direction: u8) -> i64 {
        let spread = (self.via_spacing - self.sizes[layer].spacing).max(0) as f64 / 2.0;
        self.steps(direction, spread + 2.0 * self.corner(layer))
    }

    /// The tracks between a place and the vias of a change of layer at `middle`.
    fn spread(&self, place: Place, middle: Point) -> [Vec<Point>; 2] {
        let layer = usize::from(place.layer);
        let spread = (self.via_spacing - self.sizes[layer].spacing).max(0) as f64 / 2.0;
        let [x, y] = unit(place.direction);
        let begin = moved(middle, [-x * spread, -y * spread]);
        self.across(layer, place.left).map(|across| {
            let mut way = vec![
                beside(place.at, place.direction, across),
                beside(begin, place.direction, across),
                self.via(middle, place.direction, across),
            ];
            way.dedup();
            way
        })
    }

    fn via(&self, middle: Point, direction: u8, across: f64) -> Point {
        let half = self.via_spacing as f64 / 2.0;
        beside(middle, direction, across.signum() * half)
    }

    fn risk(&self, layer: usize, at: Point) -> i64 {
        let name = &self.request.layers[layer];
        let own = |net: &String| self.sides.iter().any(|side| side.nets[0].name == *net);
        self.request
            .refill_risks
            .iter()
            .filter(|risk| {
                let [left, low, right, high] = risk.bounds;
                risk.layer == *name
                    && (left..=right).contains(&at[0])
                    && (low..=high).contains(&at[1])
                    && (risk.nets.is_empty() || risk.nets.iter().any(own))
            })
            .map(|risk| i64::from(risk.penalty))
            .sum()
    }

    /// The ways from the pads at one end into all directions.
    fn launches(&self, nets: [&Net; 2], sites: &[[usize; 2]], window: Bounds) -> Vec<Launch> {
        let mut found = Vec::new();
        for &site in sites {
            let pads = [0, 1].map(|net| nets[net].groups[site[net]].as_slice());
            let first = found.len();
            self.launches_from(pads, window, &mut found);
            for launch in found.iter_mut().skip(first) {
                launch.site = site;
            }
        }
        found
    }

    fn launches_from(&self, pads: [&[Terminal]; 2], window: Bounds, found: &mut Vec<Launch>) {
        for a in pads[0].iter().filter(|pad| !pad.via_only).take(4) {
            for b in pads[1].iter().filter(|pad| !pad.via_only).take(4) {
                for (layer, name) in self.request.layers.iter().enumerate() {
                    if self.prices[layer] > 0 && a.layers.contains(name) && b.layers.contains(name)
                    {
                        let ends = [a.position(), b.position()];
                        self.launches_on(layer, ends, window, found);
                    }
                }
            }
        }
    }

    fn launches_on(&self, layer: usize, pads: [Point; 2], window: Bounds, found: &mut Vec<Launch>) {
        let spacing = self.sizes[layer].spacing;
        let step = self.step();
        let origin = self.request.grid_origin_nm;
        let reach = LAUNCH_REACH + spacing;
        let area = Bounds::between(pads[0], pads[1]).grow(reach);
        let cells = |axis: usize| {
            let first = (area.min[axis] - origin[axis]).div_euclid(step) + 1;
            let last = (area.max[axis] - origin[axis]).div_euclid(step);
            (first..=last).map(move |cell| origin[axis] + cell * step)
        };
        let points: Vec<Point> = cells(0)
            .flat_map(|x| cells(1).map(move |y| [x, y]))
            .filter(|&at| window.contains(at))
            .collect();
        let limit = spacing as f64 - ROUNDING as f64;
        for direction in 0..8_u8 {
            for left in [true, false] {
                let across = self.across(layer, left);
                let lengths = |at: Point| {
                    let far = |net: usize| {
                        let to = beside(at, direction, across[net]);
                        octile(pads[net], Bounds::between(to, to))
                    };
                    [far(0), far(1)]
                };
                let mut order: Vec<(i64, Point)> = points
                    .iter()
                    .map(|&at| {
                        let [a, b] = lengths(at);
                        (a + b + 2 * (a - b).abs(), at)
                    })
                    .collect();
                order.sort_unstable();
                let mut taken: Vec<Point> = Vec::new();
                let mut tries = 0;
                for (cost, at) in order {
                    if taken.len() == LAUNCHES || tries == LAUNCH_TRIES {
                        break;
                    }
                    let near = |other: &Point| {
                        (0..2).all(|axis| (other[axis] - at[axis]).abs() < 4 * step)
                    };
                    if taken.iter().any(near) {
                        continue;
                    }
                    let options = [0, 1].map(|net| {
                        let mut ways = ways(pads[net], beside(at, direction, across[net]));
                        ways.retain(|way| goes_over(way, direction));
                        ways
                    });
                    if options.iter().any(Vec::is_empty) {
                        continue;
                    }
                    tries += 1;
                    let on = self.go(
                        at,
                        direction,
                        self.steps(direction, 2.0 * self.corner(layer)),
                    );
                    if !self.straight(layer, left, at, on, direction) {
                        continue;
                    }
                    let [first, second] = options;
                    let clear = |net: usize, mut ways: Vec<Vec<Point>>| {
                        ways.retain(|way| self.sides[net].line(layer, way));
                        ways
                    };
                    let (first, second) = (clear(0, first), clear(1, second));
                    let both = first.iter().find_map(|a| {
                        let stub =
                            |net: usize| [at, on].map(|at| beside(at, direction, across[net]));
                        let b = second.iter().find(|b| {
                            apart(a, b, limit)
                                && apart(a, &stub(1), limit)
                                && apart(&stub(0), b, limit)
                        })?;
                        Some([a.clone(), b.clone()])
                    });
                    if let Some(ways) = both {
                        taken.push(at);
                        found.push(Launch {
                            place: Place {
                                at: on,
                                layer: layer as u8,
                                direction,
                                left,
                            },
                            begin: at,
                            ways,
                            cost,
                            site: [0, 0],
                        });
                    }
                }
            }
        }
    }

    /// Looks from the ends back to the starts, with a circle around both tracks in place of the pair.
    fn estimate(&self, starts: &[Launch], ends: &[Launch], window: Bounds) -> Estimate {
        let board = Bounds::polygon(&self.request.outline);
        let min = [0, 1].map(|axis| window.min[axis].max(board.min[axis]));
        let max = [0, 1].map(|axis| window.max[axis].min(board.max[axis]));
        let extent = [0, 1].map(|axis| (max[axis] - min[axis]).max(1));
        let least = (extent[0] as f64 * extent[1] as f64 / CELLS as f64).sqrt() as i64;
        let cell = CELL.max(least);
        let size = extent.map(|extent| extent / cell + 2);
        let [width, height] = size;
        let count = width * height;
        let mut estimate = Estimate {
            origin: min,
            cell,
            size,
            costs: vec![i64::MAX; (2 * count * self.prices.len() as i64) as usize],
            beyond: i64::MAX,
            cut_off: false,
        };
        let round = [0, 1].map(|net| {
            let nets = self.sides[net].nets.iter().zip(&self.sizes);
            let round = nets.map(|(net, size)| Net {
                width_nm: size.spacing + size.widths[0].max(size.widths[1]),
                ..net.clone()
            });
            round.collect::<Vec<Net>>()
        });
        let free = |layer: usize, at: Point| {
            (0..2).all(|net| {
                let round = &round[net][layer];
                self.sides[net].others.track_clear(round, layer, at, at)
            })
        };
        // Copper this near to the middle is in the way of one of the two tracks, whatever their direction.
        let open = |layer: usize, at: Point| {
            let mut sides = self.sides.iter();
            sides.all(|side| side.others.track_clear(&side.nets[layer], layer, at, at))
        };
        let mut queue = BinaryHeap::new();
        for end in ends {
            if let Some(index) =
                estimate.index(end.place.at, usize::from(end.place.layer), !end.place.left)
                && end.cost < estimate.costs[index]
            {
                estimate.costs[index] = end.cost;
                queue.push(Reverse((end.cost, index)));
            }
        }
        let mut waiting: Vec<usize> = starts
            .iter()
            .filter_map(|start| {
                let Place {
                    at, layer, left, ..
                } = start.place;
                estimate.index(at, usize::from(layer), left)
            })
            .collect();
        waiting.sort_unstable();
        waiting.dedup();
        let all = waiting.len();
        let mut last = i64::MAX;
        let mut vias: HashMap<i64, bool> = HashMap::new();
        let mut prices: Vec<Option<i64>> = vec![None; estimate.costs.len() / 2];
        while let Some(Reverse((cost, index))) = queue.pop() {
            if cost > estimate.costs[index] {
                continue;
            }
            if cost > last {
                break;
            }
            estimate.beyond = cost;
            waiting.retain(|&start| start != index);
            if waiting.is_empty() && last == i64::MAX {
                last = cost + BEYOND;
            }
            let place = index as i64;
            let (sheet, flat) = (place / count, place % count);
            let (layer, left) = ((sheet / 2) as usize, sheet % 2);
            let [x, y] = [flat % width, flat / width];
            let at = [min[0] + x * cell, min[1] + y * cell];
            let known = &mut prices[layer * count as usize + flat as usize];
            let price = *known.get_or_insert_with(|| {
                let price = self.prices[layer] + self.risk(layer, at) / 1000;
                if free(layer, at) {
                    price
                } else if open(layer, at) {
                    price * NARROW
                } else {
                    -price * NARROW
                }
            });
            if price < 0 && cost >= NEAR {
                continue;
            }
            let price = price.abs();
            let mut reach = |to: i64, cost: i64| {
                let known = &mut estimate.costs[to as usize];
                if cost < *known {
                    *known = cost;
                    queue.push(Reverse((cost, to as usize)));
                }
            };
            for [dx, dy] in DIRECTIONS {
                if (0..width).contains(&(x + dx)) && (0..height).contains(&(y + dy)) {
                    let far = if dx != 0 && dy != 0 {
                        (cell as f64 * std::f64::consts::SQRT_2) as i64
                    } else {
                        cell
                    };
                    reach(place + dy * width + dx, cost + far * price);
                }
            }
            for (other, &price) in self.prices.iter().enumerate() {
                if other != layer
                    && price > 0
                    && *vias
                        .entry(flat)
                        .or_insert_with(|| self.sides.iter().all(|side| side.via(at)))
                {
                    // Vias side by side, or one behind the other, which changes the sides.
                    for left in [left, 1 - left] {
                        reach((2 * other as i64 + left) * count + flat, cost + CHANGE);
                    }
                }
            }
        }
        estimate.cut_off = waiting.len() == all && cell == CELL;
        estimate
    }

    /// The cheapest way between two ends.
    /// Whether a new piece, or a pair of vias at its end, keeps off the way that led to its place. It looks back as far
    /// as one can turn around in a small space.
    fn off_itself(
        &self,
        best: &HashMap<Place, (i64, From)>,
        place: Place,
        (next, direction): (Point, u8),
        vias: Option<[Point; 2]>,
    ) -> bool {
        let sides = |place: Place, a: Point, b: Point, direction: u8| {
            self.across(usize::from(place.layer), place.left)
                .map(|across| [beside(a, direction, across), beside(b, direction, across)])
        };
        let size = self.sizes[usize::from(place.layer)];
        let radius = self.sides[0].nets[0].via_diameter_nm as f64 / 2.0;
        let off_vias = |vias: [Point; 2], tracks: [[Point; 2]; 2], layer: u8| {
            (0..2).all(|net| {
                let size = self.sizes[usize::from(layer)];
                let width = size.widths[1 - net];
                let least = radius + width as f64 / 2.0 + size.via_clearance as f64;
                let [a, b] = tracks[1 - net];
                distance_squared(a, b, vias[net], vias[net]).sqrt() + 2.0 >= least
            })
        };
        let piece = sides(place, place.at, next, direction);
        let reach = (self.via_spacing + size.spacing) as f64 + 2.0 * radius;
        let mut gone = 0.0;
        let mut at = place;
        while gone < 6.0 * reach {
            let (before, via) = match best.get(&at) {
                Some((_, From::Line(before))) => (*before, None),
                Some((_, From::Via(before))) => {
                    let steps = self.to_vias(usize::from(before.layer), before.direction);
                    (*before, Some(self.go(before.at, before.direction, steps)))
                }
                Some((_, From::Start(_))) | None => return true,
            };
            let long = distance_between(before.at, at.at);
            gone += long;
            if distance_between(before.at, next) > reach + long {
                at = before;
                continue;
            }
            if let Some(middle) = via {
                let across = self.across(usize::from(before.layer), before.left);
                let old = across.map(|n| self.via(middle, before.direction, n));
                if !off_vias(old, piece, place.layer)
                    || vias.is_some_and(|new| !self.holes(&[old, new]))
                {
                    return false;
                }
            } else {
                let old = sides(before, before.at, at.at, at.direction);
                if vias.is_some_and(|new| !off_vias(new, old, before.layer)) {
                    return false;
                }
                // The ends of two pieces at a corner are nearer here than after they are cut to fit.
                let part = if gone - long < 2.0 * size.spacing as f64 {
                    0.8
                } else {
                    1.0
                };
                let least = part * (size.spacing - ROUNDING) as f64 - 2.0;
                let near = |net: usize| {
                    let ([a, b], [c, d]) = (piece[net], old[1 - net]);
                    distance_squared(a, b, c, d).sqrt() < least
                };
                if before.layer == place.layer && (near(0) || near(1)) {
                    return false;
                }
            }
            at = before;
        }
        true
    }

    fn find(
        &self,
        starts: &[Launch],
        ends: &[Launch],
        (window, estimate): (Bounds, &Estimate),
        (weight, limit): (i64, usize),
        stop: &Stop,
    ) -> Option<Way> {
        // The line comes to an end from outside.
        let mut goals: HashMap<Place, (i64, usize)> = HashMap::new();
        for (index, launch) in ends.iter().enumerate() {
            let place = Place {
                direction: turned(launch.place.direction, 4),
                left: !launch.place.left,
                ..launch.place
            };
            let best = goals.entry(place).or_insert((launch.cost, index));
            if launch.cost < best.0 {
                *best = (launch.cost, index);
            }
        }
        let far = |place: Place| {
            let far = estimate.at(place);
            far.saturating_add(far / 100 * weight)
        };
        let mut best: HashMap<Place, (i64, From)> = HashMap::new();
        let mut queue = BinaryHeap::new();
        for (index, launch) in starts.iter().enumerate() {
            let known = best.get(&launch.place).map_or(i64::MAX, |(cost, _)| *cost);
            if launch.cost < known {
                best.insert(launch.place, (launch.cost, From::Start(index)));
                let guess = launch.cost.saturating_add(far(launch.place));
                queue.push(Reverse((guess, Reverse(launch.cost), false, launch.place)));
            }
        }
        let mut sites: HashMap<(Place, bool), bool> = HashMap::new();
        let mut expanded = 0;
        let mut refused = 0;
        while let Some(Reverse((_, Reverse(cost), done, place))) = queue.pop() {
            if done {
                let mut way = Way {
                    start: [Vec::new(), Vec::new()],
                    legs: Vec::new(),
                    vias: Vec::new(),
                    end: ends[goals[&place].1].ways.clone(),
                    sites: [[0, 0], ends[goals[&place].1].site],
                };
                let mut at = place;
                let mut line = vec![ends[goals[&place].1].begin, place.at];
                loop {
                    let leg = |mut line: Vec<Point>, place: Place| {
                        line.reverse();
                        Leg {
                            layer: usize::from(place.layer),
                            left: place.left,
                            line: simple(line),
                        }
                    };
                    match best[&at].1 {
                        From::Start(index) => {
                            way.start.clone_from(&starts[index].ways);
                            way.sites[0] = starts[index].site;
                            line.push(starts[index].begin);
                            way.legs.push(leg(line, at));
                            break;
                        }
                        From::Line(before) => {
                            line.push(before.at);
                            at = before;
                        }
                        From::Via(before) => {
                            let leg_direction = before.direction;
                            let steps = self.to_vias(usize::from(before.layer), leg_direction);
                            let middle = self.go(before.at, leg_direction, steps);
                            line.push(middle);
                            way.legs
                                .push(leg(std::mem::replace(&mut line, vec![middle]), at));
                            let across = self.across(usize::from(before.layer), before.left);
                            way.vias
                                .push(across.map(|n| self.via(middle, leg_direction, n)));
                            line.push(before.at);
                            at = before;
                        }
                    }
                }
                way.legs.reverse();
                way.vias.reverse();
                if self.clear(&self.lines(&way), &way.vias) {
                    return Some(way);
                }
                // It meets itself at one of its ends, so another end or another way in is needed.
                refused += 1;
                if refused == REFUSED {
                    return None;
                }
                continue;
            }
            if best[&place].0 < cost {
                continue;
            }
            expanded += 1;
            if expanded > limit || expanded % 1024 == 0 && stop.ended() {
                return None;
            }
            if let Some((exit, _)) = goals.get(&place) {
                queue.push(Reverse((cost + exit, Reverse(cost), true, place)));
            }
            let layer = usize::from(place.layer);
            let mut reach =
                |best: &mut HashMap<Place, (i64, From)>, next: Place, price: i64, from: From| {
                    let total = cost + price;
                    if best.get(&next).is_none_or(|(known, _)| total < *known) {
                        best.insert(next, (total, from));
                        let guess = total.saturating_add(far(next));
                        queue.push(Reverse((guess, Reverse(total), false, next)));
                    }
                };
            for by in [0, 1, -1] {
                let direction = turned(place.direction, by);
                let steps = if by == 0 {
                    1
                } else {
                    self.steps(direction, 2.0 * self.corner(layer))
                };
                let at = self.go(place.at, direction, steps);
                if !window.contains(at)
                    || !self.straight(layer, place.left, place.at, at, direction)
                    || by != 0
                        && !self.around(layer, place.left, place.at, place.direction, direction)
                {
                    continue;
                }
                if !self.off_itself(&best, place, (at, direction), None) {
                    continue;
                }
                let far = distance_between(place.at, at).round() as i64;
                let price = far * self.prices[layer] + far * self.risk(layer, at) / 1000;
                let corner = if by == 0 { 0 } else { CORNER };
                let next = Place {
                    at,
                    direction,
                    ..place
                };
                reach(&mut best, next, price + corner, From::Line(place));
            }
            let middle = self.go(
                place.at,
                place.direction,
                self.to_vias(layer, place.direction),
            );
            if !window.contains(middle) {
                continue;
            }
            let ways = self.spread(place, middle);
            let site = Place {
                at: middle,
                layer: 0,
                ..place
            };
            let across = self.across(layer, place.left);
            let vias = across.map(|n| self.via(middle, place.direction, n));
            let fits = *sites
                .entry((site, false))
                .or_insert_with(|| vias.iter().zip(&self.sides).all(|(&at, side)| side.via(at)));
            let clear = |layer: usize, ways: &[Vec<Point>; 2]| {
                ways.iter()
                    .zip(&self.sides)
                    .all(|(way, side)| side.line(layer, way))
            };
            if !fits
                || !clear(layer, &ways)
                || !self.off_itself(&best, place, (middle, place.direction), Some(vias))
            {
                continue;
            }
            for (other, &price) in self.prices.iter().enumerate() {
                if other == layer || price == 0 {
                    continue;
                }
                // On in the same direction, or back, which changes the sides.
                for back in [false, true] {
                    let direction = turned(place.direction, if back { 4 } else { 0 });
                    let left = place.left != back;
                    let steps = self.to_vias(other, direction);
                    let at = self.go(middle, direction, steps);
                    // The same tracks, seen from their other end.
                    let seen = Place {
                        at,
                        layer: other as u8,
                        direction: turned(direction, 4),
                        left: !left,
                    };
                    if !window.contains(at) || !clear(other, &self.spread(seen, middle)) {
                        continue;
                    }
                    let far = distance_between(place.at, middle) as i64 * self.prices[layer]
                        + distance_between(middle, at) as i64 * price;
                    let next = Place {
                        direction,
                        left,
                        ..seen
                    };
                    reach(&mut best, next, far + CHANGE, From::Via(place));
                }
            }
        }
        None
    }

    /// The points of both tracks, layer by layer.
    fn lines(&self, way: &Way) -> Vec<Lines> {
        let last = way.legs.len().saturating_sub(1);
        let one = |index: usize, leg: &Leg, net: usize| {
            let across = self.across(leg.layer, leg.left)[net];
            let mut points = parallel(&leg.line, across);
            // Where the track leaves its distance to the other one for a via.
            let turn = |ends: [Point; 2]| {
                let spread = (self.via_spacing - self.sizes[leg.layer].spacing) as f64 / 2.0;
                let long = distance_between(ends[0], ends[1]).max(1.0);
                let by = [0, 1].map(|axis| (ends[1][axis] - ends[0][axis]) as f64 / long * spread);
                move |at: Point| moved(at, by)
            };
            if let ([first, second, ..], Some(at)) = (leg.line.as_slice(), points.first_mut())
                && index > 0
            {
                *at = turn([*first, *second])(*at);
                points.insert(0, way.vias[index - 1][net]);
            } else {
                points.splice(0..0, way.start[net].iter().copied());
            }
            if let ([.., second, end], Some(at)) = (leg.line.as_slice(), points.last_mut())
                && index < last
            {
                *at = turn([*end, *second])(*at);
                points.push(way.vias[index][net]);
            } else {
                points.extend(way.end[net].iter().rev());
            }
            simple(points)
        };
        way.legs
            .iter()
            .enumerate()
            .map(|(index, leg)| Lines {
                layer: leg.layer,
                points: [0, 1].map(|net| one(index, leg, net)),
            })
            .collect()
    }

    /// The lengths of both nets, with the height of the vias.
    fn lengths(&self, lines: &[Lines]) -> [f64; 2] {
        let height = |layer: usize| {
            let heights = &self.request.layer_heights_nm;
            heights.get(layer).copied().unwrap_or_default()
        };
        let through: i64 = lines
            .windows(2)
            .map(|pair| (height(pair[0].layer) - height(pair[1].layer)).abs())
            .sum();
        [0, 1].map(|net| {
            let tracks: f64 = lines.iter().map(|line| length(&line.points[net])).sum();
            tracks + (through + self.sides[net].nets[0].length_offset_nm) as f64
        })
    }

    /// Whether the two tracks keep off each other and off everything else.
    fn clear(&self, lines: &[Lines], vias: &[[Point; 2]]) -> bool {
        lines.iter().enumerate().all(|(index, line)| {
            let limit = (self.sizes[line.layer].spacing - ROUNDING) as f64;
            let off_vias = |net: usize| {
                let width = self.sizes[line.layer].widths[net]
                    + self.sides[1 - net].nets[0].via_diameter_nm;
                vias.iter().all(|via| {
                    let at = via[1 - net];
                    line.points[net].windows(2).all(|ends| {
                        !trace_clearance_violated(
                            ends[0],
                            ends[1],
                            at,
                            at,
                            width,
                            self.sizes[line.layer].via_clearance,
                        )
                    })
                })
            };
            let turns = |points: &[Point]| {
                points.windows(3).all(|at| {
                    let [[x, y], [u, v]] = [[at[0], at[1]], [at[1], at[2]]]
                        .map(|[a, b]| [0, 1].map(|axis| (b[axis] - a[axis]) as f64));
                    x * u + y * v >= -0.01 * x.hypot(y) * u.hypot(v)
                })
            };
            // Legs that return to this layer do not share the rounding of a common bend.
            let off_previous = |net: usize| {
                lines[..index]
                    .iter()
                    .filter(|other| other.layer == line.layer)
                    .all(|other| {
                        other.points[1 - net]
                            .windows(2)
                            .all(|ends| off(&line.points[net], ends, limit))
                    })
            };
            apart(&line.points[0], &line.points[1], limit)
                && (0..2).all(|net| {
                    off_previous(net)
                        && self.sides[net].line(line.layer, &line.points[net])
                        && off_vias(net)
                        && turns(&line.points[net])
                })
        }) && self.holes(vias)
            && vias
                .iter()
                .all(|via| (0..2).all(|net| self.sides[net].via(via[net])))
    }

    fn holes(&self, vias: &[[Point; 2]]) -> bool {
        let net = &self.sides[0].nets[0];
        let all: Vec<_> = vias
            .iter()
            .flat_map(|pair| pair.iter().copied().enumerate())
            .collect();
        let apart = |(first, a): (usize, Point), (second, b): (usize, Point)| {
            let clearance = if first == second {
                self.clearance
            } else {
                self.via_clearance
            };
            drills_separate(
                a,
                net.via_drill_nm,
                b,
                net.via_drill_nm,
                self.request.min_hole_to_hole_nm,
            ) && !trace_clearance_violated(a, a, b, b, 2 * net.via_diameter_nm, clearance)
        };
        (all.iter().enumerate()).all(|(index, &a)| all[index + 1..].iter().all(|&b| apart(a, b)))
    }

    /// Makes both tracks long enough, and nearly equal.
    fn tune(&self, way: &mut Way, limits: Lengths) -> Option<(Vec<Lines>, [f64; 2])> {
        let mut lines = self.lines(way);
        if !self.clear(&lines, &way.vias) {
            return None;
        }
        let mut lengths = self.lengths(&lines);
        // The shorter one gets the rest from small bumps.
        // A little more, because every point is rounded.
        let least = (limits.least + ROOM).min(f64::midpoint(limits.least, limits.most));
        let mut missing = if limits.least > lengths[0].max(lengths[1]) {
            least - lengths[0].max(lengths[1])
        } else {
            0.0
        };
        if missing > 0.0 {
            let mut order: Vec<usize> = (0..way.legs.len()).collect();
            order.sort_by(|&a, &b| length(&way.legs[b].line).total_cmp(&length(&way.legs[a].line)));
            for index in order {
                if missing <= 0.0 {
                    break;
                }
                let (before, after) = way.legs.split_at_mut(index);
                let Some((leg, after)) = after.split_first_mut() else {
                    break;
                };
                let others: Vec<&Leg> = before.iter().chain(after.iter()).collect();
                missing = self.lengthen(leg, &others, missing);
            }
            lines = self.lines(way);
            lengths = self.lengths(&lines);
        }
        let wanted = limits.skew.min(SKEW);
        if (lengths[0] - lengths[1]).abs() > wanted || lengths[0].min(lengths[1]) < limits.least {
            let goal = lengths[0].max(lengths[1]).max(least).min(limits.most);
            for (net, length) in lengths.into_iter().enumerate() {
                self.even(way, &mut lines, net, goal - length);
            }
            for line in &mut lines {
                line.points = line
                    .points
                    .each_mut()
                    .map(|points| simple(std::mem::take(points)));
            }
            lengths = self.lengths(&lines);
        }
        let fits = lengths
            .iter()
            .all(|&length| length + TOLERANCE >= limits.least && length <= limits.most + TOLERANCE)
            && (lengths[0] - lengths[1]).abs() <= limits.skew + TOLERANCE;
        (fits && self.clear(&lines, &way.vias)).then_some((lines, lengths))
    }

    /// Teeth in the middle line of a leg. Gives what is still missing.
    fn lengthen(&self, leg: &mut Leg, others: &[&Leg], missing: f64) -> f64 {
        let size = self.sizes[leg.layer];
        let width = size.widths[0].max(size.widths[1]);
        let clearance = self.sides[0].nets[0]
            .clearance_nm
            .max(self.sides[1].nets[0].clearance_nm);
        let between = clearance.max(3 * width);
        let teeth = Teeth {
            pitch: (size.spacing + width + between) as f64,
            most: HIGHEST,
        };
        let across = self.across(leg.layer, leg.left);
        let layer = leg.layer;
        let clear = |line: &[Point], part: [Point; 2], tooth: &[Point]| {
            let keeps = |line: &[Point]| {
                line.windows(2)
                    .filter(|ends| **ends != part)
                    .all(|ends| off(tooth, ends, teeth.pitch * 0.999))
            };
            keeps(line)
                && others
                    .iter()
                    .filter(|other| other.layer == layer)
                    .all(|other| keeps(&other.line))
                && (0..2).all(|net| self.sides[net].line(layer, &parallel(tooth, across[net])))
        };
        let missing = meander::lengthen(&mut leg.line, missing, teeth, &clear);
        // Both tracks aside and back, where that leaves room for the corners.
        let least = size.spacing as f64 / 3.0;
        if missing < meander::BUMP * least {
            return missing;
        }
        meander::bump(&mut leg.line, missing, 3.0 * least, &[1.0, -1.0], &clear)
    }

    /// Small bumps in one of the tracks, away from the other.
    fn even(&self, way: &Way, lines: &mut [Lines], net: usize, missing: f64) {
        let mut missing = missing;
        let mut order: Vec<usize> = (0..lines.len()).collect();
        order.sort_by(|&a, &b| {
            length(&lines[b].points[net]).total_cmp(&length(&lines[a].points[net]))
        });
        for index in order {
            if missing <= TOLERANCE {
                return;
            }
            let layer = lines[index].layer;
            let size = self.sizes[layer];
            let width = size.widths[net];
            let space = (width + self.sides[net].nets[0].clearance_nm) as f64;
            let across = self.across(layer, way.legs[index].left)[net];
            let clear = |line: &[Point], part: [Point; 2], shape: &[Point]| {
                line.windows(2)
                    .filter(|ends| **ends != part)
                    .all(|ends| off(shape, ends, space))
                    && self.sides[net].line(layer, shape)
            };
            let partner = lines[index].points[1 - net].clone();
            let beside = |line: &[Point], part: [Point; 2], shape: &[Point]| {
                clear(line, part, shape)
                    && partner
                        .windows(2)
                        .all(|ends| off(shape, ends, (size.spacing - ROUNDING) as f64 - 1.5))
            };
            let height = (size.spacing.max(2 * width)) as f64;
            for high in [height, height * 2.0, height * 4.0] {
                let mut line = lines[index].points[net].clone();
                let left = meander::bump(&mut line, missing, high, &[across.signum()], &beside);
                if left < missing {
                    lines[index].points[net] = line;
                    missing = left;
                }
                if missing <= TOLERANCE {
                    return;
                }
            }
        }
    }
}

fn off(shape: &[Point], ends: &[Point], least: f64) -> bool {
    let &[c, d] = ends else { return true };
    shape
        .windows(2)
        .all(|ends| distance_squared(ends[0], ends[1], c, d) >= least * least)
}

/// Without points that a line passes anyway.
pub(super) fn simple(points: Vec<Point>) -> Vec<Point> {
    let mut out: Vec<Point> = Vec::new();
    let last = points.len().saturating_sub(1);
    for (index, at) in points.into_iter().enumerate() {
        if let Some(&before) = out.last()
            && distance_between(before, at) < JOINED
        {
            // The ends stay: they are on a pad or a via.
            if index == last && out.len() > 1 {
                out.pop();
            } else {
                continue;
            }
        }
        if let [.., a, b] = *out.as_slice() {
            let way = |from: Point, to: Point| {
                let [x, y] = [0, 1].map(|axis| to[axis] - from[axis]);
                (x.abs() == y.abs() || x == 0 || y == 0).then(|| [x.signum(), y.signum()])
            };
            if way(a, b).is_some() && way(a, b) == way(b, at) && way(a, at).is_some() {
                out.pop();
            }
        }
        out.push(at);
    }
    out
}

/// A copy of the job with some of the obstacles.
fn without(request: &Request, keep: impl Fn(&Obstacle) -> bool) -> Request {
    let obstacles = request.obstacles.iter().filter(|item| keep(item));
    Request {
        obstacles: obstacles.cloned().collect(),
        ..shell(request)
    }
}

/// The parts of a job that the shape of new copper depends on.
fn shell(request: &Request) -> Request {
    Request {
        grid_nm: request.grid_nm,
        grid_origin_nm: request.grid_origin_nm,
        track_grid_nm: request.track_grid_nm,
        via_grid_nm: request.via_grid_nm,
        edge_clearance_nm: request.edge_clearance_nm,
        routing_layers: request.routing_layers.clone(),
        cutouts: request.cutouts.clone(),
        min_hole_to_hole_nm: request.min_hole_to_hole_nm,
        min_hole_to_copper_nm: request.min_hole_to_copper_nm,
        drills: request.drills.clone(),
        via_in_pad_approved: request.via_in_pad_approved.clone(),
        ..Request::new(request.outline.clone(), request.layers.clone())
    }
}

/// Other groups that may take the place of those of a site, such as the doubled pads of a connector.
fn choices(nets: [&Net; 2], site: [usize; 2], rest: &[Vec<usize>; 2]) -> Vec<[usize; 2]> {
    let near = far(nets, site);
    let of = |net: usize| std::iter::once(site[net]).chain(rest[net].iter().copied());
    of(0)
        .flat_map(|a| of(1).map(move |b| [a, b]))
        .filter(|&choice| {
            let limit = near + near / 10;
            far(nets, choice) <= limit
                && (far(nets, [choice[0], site[1]]) <= limit
                    || far(nets, [site[0], choice[1]]) <= limit)
        })
        .take(CHOICES)
        .collect()
}

/// From a group of the first net to one of the second.
fn far(nets: [&Net; 2], [a, b]: [usize; 2]) -> i64 {
    let from = nets[0].groups[a].iter();
    let pairs = from.flat_map(|a| nets[1].groups[b].iter().map(move |b| (a, b)));
    pairs
        .map(|(a, b)| distance_between(a.position(), b.position()) as i64)
        .min()
        .unwrap_or(i64::MAX / 2)
}

/// Groups of the two nets that are near each other, and those without a partner.
fn sites(nets: [&Net; 2]) -> (Vec<[usize; 2]>, [Vec<usize>; 2]) {
    let mut all: Vec<(i64, usize, usize)> = (0..nets[0].groups.len())
        .flat_map(|a| (0..nets[1].groups.len()).map(move |b| (a, b)))
        .map(|(a, b)| (far(nets, [a, b]), a, b))
        .collect();
    all.sort_unstable();
    let mut used = nets.map(|net| vec![false; net.groups.len()]);
    let count = used[0].len().min(used[1].len());
    let mut sites = Vec::with_capacity(count);
    for (_, a, b) in all {
        if !used[0][a] && !used[1][b] {
            used[0][a] = true;
            used[1][b] = true;
            sites.push([a, b]);
            if sites.len() == count {
                break;
            }
        }
    }
    let rest = [0, 1].map(|net| {
        (0..nets[net].groups.len())
            .filter(|&group| !used[net][group])
            .collect()
    });
    (sites, rest)
}

/// Prim's tree, longest link first for the length rules. Each unjoined
/// site needs only its best edge, with both indices to break distance ties.
fn site_links(centers: &[Point]) -> Vec<(i64, usize, usize)> {
    let edge = |from: usize, to: usize| {
        (
            distance_between(centers[to], centers[from]) as i64,
            from,
            to,
        )
    };
    let mut nearest: Vec<_> = (1..centers.len()).map(|to| edge(0, to)).collect();
    let mut links = Vec::with_capacity(nearest.len());
    while let Some((index, _)) = nearest.iter().enumerate().min_by_key(|(_, link)| **link) {
        let link = nearest.swap_remove(index);
        links.push(link);
        for best in &mut nearest {
            *best = (*best).min(edge(link.2, best.2));
        }
    }
    links.sort_unstable_by_key(|link| Reverse(*link));
    links
}

/// The size of both tracks on a layer.
fn size(
    request: &Request,
    pair: &DifferentialPair,
    nets: [&Net; 2],
    layer: &str,
    diameter: i64,
    drill: i64,
) -> Size {
    let widths = nets.map(|net| net.width_on(layer));
    let gap = pair
        .layer_gaps_nm
        .get(layer)
        .copied()
        .unwrap_or(pair.gap_nm);
    let spacing = gap + widths.iter().map(|width| (width + 1) / 2).sum::<i64>() + ROUNDING;
    // Halves of it are whole numbers.
    let spacing = spacing + spacing % 2;
    let clearance = nets[0].clearance_nm.max(nets[1].clearance_nm).min(gap);
    Size {
        widths,
        spacing,
        clearance,
        via_clearance: request.via_clearance(clearance, diameter, drill),
    }
}

/// Lays a pair with bends and changes of layer. The reason says why it does not fit.
pub(super) fn route(
    request: &Request,
    pair: &DifferentialPair,
    indices: [usize; 2],
    routes: &[Option<Copper>],
    limits: Lengths,
    stop: &Stop,
) -> Result<Coupled, PairFailure> {
    let nets = indices.map(|index| &request.nets[index]);
    if nets
        .iter()
        .any(|net| net.groups.len() < 2 || !net.decoupling.is_empty())
    {
        return Err(PairFailure::UnsupportedPairTopology);
    }
    let (mut all_sites, mut rest) = sites(nets);
    let allowed = nets.map(|net| routing_layers(request, net));
    let common = |layer: usize| allowed.iter().all(|layers| layers.contains(&layer));
    let on_pads = |layer: usize| {
        let name = &request.layers[layer];
        request.routing_layers.contains(name)
            && nets.iter().all(|net| {
                let mut pads = net.groups.iter().flatten();
                pads.any(|pad| pad.layers.contains(name))
            })
    };
    let layers = 0..request.layers.len();
    let prices: Vec<i64> = layers
        .clone()
        .map(|layer| match (common(layer), on_pads(layer)) {
            (true, _) => 1,
            (false, true) => PAD_LAYER,
            (false, false) => 0,
        })
        .collect();
    let mut layers = layers;
    if !layers.any(common) {
        return Err(PairFailure::NoCommonPairLayer);
    }
    let diameter = nets[0].via_diameter_nm.max(nets[1].via_diameter_nm);
    let drill = nets[0].via_drill_nm.max(nets[1].via_drill_nm);
    let sized: Vec<Size> = request
        .layers
        .iter()
        .map(|name| size(request, pair, nets, name, diameter, drill))
        .collect();
    // The new copper supplies the clearance of its layer against earlier links and pads.
    let clearance = sized.iter().map(|size| size.clearance).min().unwrap_or(0);
    let via_clearance = sized
        .iter()
        .map(|size| size.via_clearance)
        .max()
        .unwrap_or(0);
    let between_holes = drill + request.min_hole_to_hole_nm;
    let to_hole = diameter + via_clearance;
    let widest = sized
        .iter()
        .zip(&prices)
        .filter(|(_, price)| **price > 0)
        .map(|(size, _)| {
            // At the 45 degree bend, the squared distance to the opposite via is
            // (via spacing squared + track spacing squared) / 2.
            let width = size.widths[0].max(size.widths[1]);
            let least = (diameter + width) as f64 / 2.0 + size.via_clearance as f64;
            let spacing = size.spacing as f64;
            if least > spacing {
                (2.0 * least.powi(2) - spacing.powi(2)).sqrt().ceil() as i64 + ROUNDING
            } else {
                size.spacing
            }
        })
        .max()
        .unwrap_or(0);
    let via_spacing = to_hole.max(between_holes).max(widest) + ROUNDING;
    let via_spacing = via_spacing + via_spacing % 2;

    let is = |item: &Obstacle, net: usize| item.net == nets[net].name;
    // Extra track spacing applies outside the pair. Its internal geometry
    // has only the gap specified by the pair on each layer.
    let apart = [1, 0].map(|partner| {
        let mut outside = without(request, |item| !is(item, partner));
        outside
            .track_spacing_nm
            .clone_from(&request.track_spacing_nm);
        outside
    });
    let mut within = without(request, |item| is(item, 0) || is(item, 1));
    for item in &mut within.obstacles {
        item.clearance_nm = item.clearance_nm.min(clearance);
    }
    let mut laid = [Copper::default(), Copper::default()];
    let mut lengths = [0.0; 2];
    let center = |site: [usize; 2]| {
        let at = [0, 1].map(|net| nets[net].groups[site[net]][0].position());
        [0, 1].map(|axis| i64::midpoint(at[0][axis], at[1][axis]))
    };
    let centers: Vec<_> = all_sites.iter().copied().map(center).collect();
    let near_nets = nets.map(|net| Net {
        clearance_nm: clearance,
        groups: Vec::new(),
        ..net.clone()
    });
    let mut done = false;
    let mut fixed = vec![false; all_sites.len()];
    // A site that gave a pad to another one is part of that one.
    let mut part_of: Vec<usize> = (0..all_sites.len()).collect();
    for (_, from, to) in site_links(&centers) {
        let [from, to] = [from, to].map(|site| part_of[site]);
        if from == to {
            continue;
        }
        let ends = [from, to].map(|site| {
            if fixed[site] {
                return vec![all_sites[site]];
            }
            let mut spare = rest.clone();
            for (other, groups) in all_sites.iter().enumerate() {
                if ![from, to].contains(&other) && part_of[other] == other && !fixed[other] {
                    spare[0].push(groups[0]);
                    spare[1].push(groups[1]);
                }
            }
            choices(nets, all_sites[site], &spare)
        });
        let result = {
            let sides = [0, 1].map(|net| {
                let clone = |in_pair: bool| -> Vec<Net> {
                    sized
                        .iter()
                        .map(|size| Net {
                            width_nm: size.widths[net],
                            clearance_nm: if in_pair {
                                size.clearance
                            } else {
                                nets[net].clearance_nm
                            },
                            via_diameter_nm: diameter,
                            via_drill_nm: drill,
                            groups: Vec::new(),
                            ..nets[net].clone()
                        })
                        .collect()
                };
                let mut others = Geometry::new(&apart[net]);
                add_accepted(
                    request,
                    &mut others,
                    routes
                        .iter()
                        .enumerate()
                        .filter(|(index, _)| !indices.contains(index)),
                );
                let mut own = Geometry::new(&within);
                for (net, copper) in near_nets.iter().zip(&laid) {
                    own.add_net(net, &copper.tracks, &copper.vias);
                }
                Side {
                    nets: clone(false),
                    others,
                    pair: own,
                    in_pair: clone(true),
                }
            });
            let search = Search {
                request,
                sides,
                sizes: sized.clone(),
                prices: prices.clone(),
                via_spacing,
                clearance,
                via_clearance,
            };
            let limits = if done {
                Lengths {
                    least: 0.0,
                    most: f64::INFINITY,
                    skew: f64::INFINITY,
                }
            } else {
                limits
            };
            link(&search, nets, &ends, limits, stop)
        };
        match result {
            Ok(Link {
                copper,
                lengths: long,
                sites: chosen,
            }) => {
                for (site, chosen) in [from, to].into_iter().zip(chosen) {
                    fixed[site] = true;
                    for other in 0..all_sites.len() {
                        let groups = all_sites[other];
                        let gives = (0..2).any(|net| groups[net] == chosen[net]);
                        if other != site && part_of[other] == other && gives {
                            for part in &mut part_of {
                                if *part == other {
                                    *part = site;
                                }
                            }
                            rest[0].push(groups[0]);
                            rest[1].push(groups[1]);
                        }
                    }
                    for net in 0..2 {
                        let old = std::mem::replace(&mut all_sites[site][net], chosen[net]);
                        if old != chosen[net] {
                            rest[net].retain(|group| *group != chosen[net]);
                            rest[net].push(old);
                        }
                    }
                }
                for (laid, copper) in laid.iter_mut().zip(copper) {
                    laid.tracks.extend(copper.tracks);
                    laid.vias.extend(copper.vias);
                }
                if !done {
                    lengths = long;
                }
                done = true;
            }
            Err(reason) if !done => return Err(reason),
            Err(_) => {
                for (rest, group) in rest.iter_mut().zip(all_sites[to]) {
                    rest.push(group);
                }
            }
        }
    }
    for copper in &mut laid {
        copper.locked_recipe = true;
        copper.off_grid = true;
    }
    Ok(Coupled {
        copper: laid,
        lengths,
        rest,
    })
}

fn link(
    search: &Search<'_>,
    nets: [&Net; 2],
    sites: &[Vec<[usize; 2]>; 2],
    limits: Lengths,
    stop: &Stop,
) -> Result<Link, PairFailure> {
    let request = search.request;
    let mut points = sites
        .iter()
        .flatten()
        .flat_map(|site| (0..2).flat_map(|net| &nets[net].groups[site[net]]));
    let first = points
        .next()
        .ok_or(PairFailure::UnsupportedPairTopology)?
        .position();
    let around = points.fold(Bounds::between(first, first), |area, pad| {
        area.union(Bounds::between(pad.position(), pad.position()))
    });
    // Two groups side by side are joined at once or not at all.
    let long = (0..2)
        .map(|axis| around.max[axis] - around.min[axis])
        .sum::<i64>();
    let most = PLACES + (long / 1_000_000) as usize * PLACES_MM;
    let board = Bounds::polygon(&request.outline);
    let mut reason = PairFailure::NoClearCoupledCorridor;
    let near = around.grow(WINDOW);
    let mut last: Option<(Bounds, Estimate)> = None;
    for (window, (weight, limit)) in [near, near, board].into_iter().zip(EFFORTS) {
        if stop.ended() {
            return Err(PairFailure::SearchBudget);
        }
        let effort = (weight, limit.min(most));
        let launches = [0, 1].map(|end| search.launches(nets, &sites[end], window));
        if launches.iter().any(Vec::is_empty) {
            reason = PairFailure::PairPadsClosedIn;
            continue;
        }
        if last.as_ref().is_none_or(|(known, _)| *known != window) {
            last = Some((window, search.estimate(&launches[0], &launches[1], window)));
        }
        let Some((_, estimate)) = last.as_ref().filter(|(_, estimate)| !estimate.cut_off) else {
            continue;
        };
        let [starts, ends] = &launches;
        let Some(mut way) = search.find(starts, ends, (window, estimate), effort, stop) else {
            continue;
        };
        let untuned = Lengths {
            least: 0.0,
            most: f64::INFINITY,
            skew: f64::INFINITY,
        };
        let Some((lines, lengths)) = search.tune(&mut way, limits) else {
            if search.tune(&mut way, untuned).is_some() {
                reason = PairFailure::PairLengthOrSkewUnmet;
            }
            continue;
        };
        let copper = [0, 1].map(|net| {
            let tracks = lines.iter().flat_map(|line| {
                line.points[net].windows(2).map(|ends| Track {
                    net: nets[net].name.clone(),
                    layer: request.layers[line.layer].clone(),
                    start: ends[0],
                    end: ends[1],
                    width_nm: search.sizes[line.layer].widths[net],
                })
            });
            let vias = way.vias.iter().map(|via| Via {
                net: nets[net].name.clone(),
                at: via[net],
                diameter_nm: search.sides[net].nets[0].via_diameter_nm,
                drill_nm: search.sides[net].nets[0].via_drill_nm,
            });
            Copper {
                tracks: tracks.collect(),
                vias: vias.collect(),
                ..Copper::default()
            }
        });
        return Ok(Link {
            copper,
            lengths,
            sites: way.sites,
        });
    }
    Err(if stop.ended() {
        PairFailure::SearchBudget
    } else {
        reason
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn board() -> Request {
        let outline = vec![
            [-5_000_000, -5_000_000],
            [5_000_000, -5_000_000],
            [5_000_000, 5_000_000],
            [-5_000_000, 5_000_000],
        ];
        let mut request = Request::new(outline, vec!["Top".to_owned(), "Bottom".to_owned()]);
        request.min_hole_to_copper_nm = 400_000;
        request
    }

    fn search(request: &Request) -> Search<'_> {
        let sides = ["P", "N"].map(|name| {
            let net = Net {
                name: name.to_owned(),
                width_nm: 200_000,
                clearance_nm: 150_000,
                via_diameter_nm: 600_000,
                via_drill_nm: 300_000,
                ..Net::default()
            };
            Side {
                nets: vec![net.clone(); 2],
                in_pair: vec![net; 2],
                others: Geometry::new(request),
                pair: Geometry::new(request),
            }
        });
        Search {
            request,
            sides,
            sizes: vec![
                Size {
                    widths: [200_000; 2],
                    spacing: 350_000 + ROUNDING,
                    clearance: 150_000,
                    via_clearance: 250_000,
                };
                2
            ],
            prices: vec![1; 2],
            via_spacing: 850_000 + ROUNDING,
            clearance: 150_000,
            via_clearance: 250_000,
        }
    }

    fn horizontal(layer: usize, y: i64) -> Lines {
        Lines {
            layer,
            points: [y, y + 350_000].map(|y| vec![[-1_000_000, y], [1_000_000, y]]),
        }
    }

    /// AR-DP-11, AR-GEO-4
    #[test]
    fn a_pair_never_drills_on_a_reusable_barrel() {
        let mut request = board();
        request.drills.push(crate::protocol::Drill {
            at: [0, 0],
            diameter_nm: 300_000,
            net: "P".to_owned(),
            reusable: true,
            ..Default::default()
        });
        let positive = Net {
            name: "P".to_owned(),
            clearance_nm: 150_000,
            ..Net::default()
        };
        let previous = Via {
            net: positive.name.clone(),
            at: [1_000_000, 0],
            diameter_nm: 600_000,
            drill_nm: 300_000,
        };
        let mut search = search(&request);
        let side = &mut search.sides[0];
        side.pair
            .add_net(&positive, &[], std::slice::from_ref(&previous));
        assert!(!side.via([0, 0]));
        assert!(!side.via(previous.at));
        assert!(side.via([2_000_000, 0]));
    }

    /// AR-DP-14
    #[test]
    fn nearest_site_links_match_every_crossing_edge_including_ties() {
        for count in 2..=36 {
            for skew in [0, 1, 700_000] {
                let centers: Vec<_> = (0..count)
                    .map(|i| [(i % 5) * 500_000, ((i * i + count) % 13) * skew])
                    .collect();
                // Check all possible edges from the joined set at each step.
                let mut joined = vec![0];
                let mut expected = Vec::new();
                while joined.len() < centers.len() {
                    let mut edges = Vec::new();
                    for (to, &at) in centers.iter().enumerate() {
                        if !joined.contains(&to) {
                            for &from in &joined {
                                edges.push((distance_between(centers[from], at) as i64, from, to));
                            }
                        }
                    }
                    let edge = edges.into_iter().min().unwrap();
                    expected.push(edge);
                    joined.push(edge.2);
                }
                expected.sort_unstable_by_key(|edge| Reverse(*edge));
                assert_eq!(site_links(&centers), expected, "{count} sites, skew {skew}");
            }
        }
    }

    #[test]
    fn a_group_can_only_be_paired_once_and_the_spares_keep_their_order() {
        let pads = |xs: &[i64]| Net {
            groups: xs
                .iter()
                .map(|&x_nm| {
                    vec![Terminal {
                        x_nm,
                        ..Terminal::default()
                    }]
                })
                .collect(),
            ..Net::default()
        };
        let p = pads(&[5, 2, 4, 0]);
        let n = pads(&[3, 4]);
        assert_eq!(
            sites([&p, &n]),
            (vec![[2, 1], [1, 0]], [vec![0, 3], vec![]])
        );
        assert_eq!(
            sites([&n, &p]),
            (vec![[1, 2], [0, 1]], [vec![], vec![0, 3]])
        );
    }

    /// AR-DP-12, AR-GEO-2
    #[test]
    fn the_partner_gap_does_not_change_the_board_edge_clearance() {
        let mut request = board();
        request.routing_layers = vec!["Bottom".to_owned()];
        let reused = [-4_550_001, 0];
        request.drills.push(crate::protocol::Drill {
            at: reused,
            diameter_nm: 300_000,
            net: "P".to_owned(),
            reusable: true,
            ..Default::default()
        });
        let mut search = search(&request);
        let side = &mut search.sides[0];
        // The partner needs 200 um even on the inactive first layer. P needs 150 um at the edge.
        side.in_pair[0].clearance_nm = 200_000;
        assert!(side.via([4_550_000, 0]));
        assert!(!side.via([4_550_001, 0]));
        assert!(!side.via(reused));

        side.in_pair[1].clearance_nm = 200_000;
        let track = |x| side.track(1, [x, 0], [x, 1_000_000]);
        assert!(track(4_750_000));
        assert!(!track(4_750_001));
    }

    /// AR-DP-11
    #[test]
    fn returning_to_a_layer_keeps_the_gap_to_the_first_leg() {
        let request = board();
        let search = search(&request);
        for sign in [-1, 1] {
            let mut lines = [
                horizontal(0, 0),
                horizontal(1, 0),
                horizontal(0, sign * 700_000),
            ];
            assert!(search.clear(&lines, &[]));
            for y in [699_999, 350_000] {
                lines[2] = horizontal(0, sign * y);
                assert!(!search.clear(&lines, &[]));
            }
        }
    }

    /// AR-DP-3, AR-GEO-12
    #[test]
    fn a_via_hole_keeps_clear_of_the_other_track_and_vias() {
        let request = board();
        let search = search(&request);
        let lines = [horizontal(0, 0)];
        // From the hole centre to the other track: 150 um of drill, 400 um of space and 100 um of track.
        let vias = |y| [[[0, -1_000_000], [0, y]]];
        assert!(search.clear(&lines, &vias(650_000)));
        assert!(!search.clear(&lines, &vias(649_999)));
        let changes = |x| [[[0, 0], [0, 1_000_000]], [[x, 1_000_000], [x, 0]]];
        assert!(search.holes(&changes(850_000)));
        assert!(!search.holes(&changes(849_999)));
    }
}
