use std::cell::OnceCell;

use crate::geometry::{covers, distance_squared, track_segment_legal};
use crate::protocol::{DifferentialPair, DifferentialPairResult, PairFailure, PairStatus};
use crate::router::Stop;

use super::coupled::Lengths;
use super::length::clear_of_own_copper;
use super::{
    Copper, Geometry, HashSet, Net, Point, Prepared, Request, Terminal, Track, accepted_geometry,
    copper_clear, routing_layers,
};

/// How far the common part looks for room to the side, in steps. The first one counts steps of the track grid, the others
/// those of the search grid, and each is only tried when the one before found nothing.
const REACH: [i64; 3] = [8, 24, 64];

/// Where a track leaves a pad: a point of the track grid, before it perhaps a short way from a contact that is off
/// the grid, and the rest of the way inside the pad to the terminal.
#[derive(Clone, Copy, PartialEq)]
struct Launch {
    contact: Option<Point>,
    vertex: Point,
    length: f64,
}

/// For each net, for its start and its end, the place on the grid line before and after the terminal.
type Places = [[[Option<Launch>; 2]; 2]; 2];

/// Places to leave a pad for a track along `axis`, one for each grid line beside the terminal. `forward` is 1 at the
/// start of the pair and -1 at its end. A terminal on the grid is the only place itself. A segment at 45 degrees begins
/// `wait` further on.
fn launches(
    request: &Request,
    net: &Net,
    terminal: &Terminal,
    layer: &str,
    axis: usize,
    forward: i64,
    wait: i64,
) -> [Option<Launch>; 2] {
    let at = terminal.position();
    if request.on_grid(at) {
        let here = Launch {
            contact: None,
            vertex: at,
            length: 0.0,
        };
        return [Some(here); 2];
    }
    let across = 1 - axis;
    let pitch = request.track_pitch();
    let ceil =
        |value: i64, axis: usize| snap_ceil(value, request.grid_origin_nm[axis], pitch[axis]);
    let floor = |value: i64, axis: usize| ceil(value + 1, axis) - pitch[axis];
    let place = |along: i64, line: i64| {
        let mut point = at;
        point[axis] = along;
        point[across] = line;
        point
    };
    let distance = |to: Point| ((to[0] - at[0]) as f64).hypot((to[1] - at[1]) as f64);
    let contact_area = |point: Point| {
        request
            .obstacles
            .iter()
            .filter(|item| {
                item.net == net.name && item.layer == layer && item.pad_id == terminal.pad_id
            })
            .filter_map(crate::protocol::Obstacle::contact_polygon)
            .any(|polygon| covers(polygon, point))
    };
    [floor(at[across], across), ceil(at[across], across)].map(|line| {
        let (low, high) = (floor(at[axis], axis), ceil(at[axis], axis));
        let inside = [low, high]
            .into_iter()
            .map(|along| place(along, line))
            .filter(|&point| contact_area(point))
            .min_by(|&a, &b| distance(a).total_cmp(&distance(b)));
        if let Some(vertex) = inside {
            return Some(Launch {
                contact: None,
                vertex,
                length: distance(vertex),
            });
        }
        // No grid point on the pad: one short segment, straight or at 45 degrees, to the next one.
        let aside = (line - at[across]).abs();
        let wait = if aside == 0 { 0 } else { wait };
        let near = at[axis] + forward * (aside + wait);
        let mut stops = [floor(near, axis), ceil(near, axis)];
        if forward < 0 {
            stops.reverse(); // Of two as near, the one behind.
        }
        stops
            .into_iter()
            .filter_map(|along| {
                let vertex = place(along, line);
                let contact = if aside == 0 {
                    at
                } else {
                    place(along - forward * aside, at[across])
                };
                ((vertex[axis] - contact[axis]) * forward > 0
                    && contact_area(contact)
                    && track_segment_legal(request, &net.name, layer, contact, vertex))
                .then(|| Launch {
                    contact: Some(contact),
                    vertex,
                    length: distance(contact) + measured_length(&[contact, vertex]),
                })
            })
            .min_by(|a, b| a.length.total_cmp(&b.length))
    })
}

#[derive(Clone, Copy)]
struct Corridor {
    axis: usize,
    /// Where each track gets to its level and leaves it.
    starts: [i64; 2],
    ends: [i64; 2],
    level: [i64; 2],
}

impl Corridor {
    fn point(self, along: i64, across: i64) -> Point {
        if self.axis == 0 {
            [along, across]
        } else {
            [across, along]
        }
    }

    /// Away from the other track, along, and back.
    fn bump(self, member: usize, height: i64, start: i64, end: i64) -> [Point; 4] {
        let level = self.level[member];
        let top = level + (level - self.level[1 - member]).signum() * height;
        [
            self.point(start, level),
            self.point(start + height, top),
            self.point(end - height, top),
            self.point(end, level),
        ]
    }

    fn path(
        self,
        ends: [Point; 2],
        member: usize,
        height: i64,
        tuning_start: i64,
        tuning_end: i64,
    ) -> Vec<Point> {
        let [a, b] = ends;
        let across = 1 - self.axis;
        let level = self.level[member];
        let mut vertices = vec![
            a,
            self.point(self.starts[member] - (a[across] - level).abs(), a[across]),
            self.point(self.starts[member], level),
        ];
        if height != 0 {
            vertices.extend(self.bump(member, height, tuning_start, tuning_end));
        }
        vertices.extend([
            self.point(self.ends[member], level),
            self.point(self.ends[member] + (b[across] - level).abs(), b[across]),
            b,
        ]);
        vertices.dedup();
        vertices
    }
}

fn measured_length(points: &[Point]) -> f64 {
    points
        .windows(2)
        .map(|edge| ((edge[1][0] - edge[0][0]) as f64).hypot((edge[1][1] - edge[0][1]) as f64))
        .sum()
}

fn tracks(request: &Request, vertices: &[Point], net: &Net, layer: &str) -> Copper {
    let mut points: Vec<Point> = Vec::new();
    for &point in vertices {
        if let [.., a, b] = points.as_slice()
            && request.on_grid(*a)
            && request.on_grid(point)
            && super::cross(*a, *b, point) == 0
        {
            points.pop();
        }
        points.push(point);
    }
    Copper {
        tracks: points
            .windows(2)
            .map(|edge| Track {
                net: net.name.clone(),
                layer: layer.to_owned(),
                start: edge[0],
                end: edge[1],
                width_nm: net.width_nm,
            })
            .collect(),
        locked_recipe: true,
        ..Copper::default()
    }
}

/// The whole way between two pads.
fn with_contacts(points: &[Point], [from, to]: [Launch; 2]) -> Vec<Point> {
    let mut path: Vec<Point> = from.contact.into_iter().collect();
    path.extend(points);
    path.extend(to.contact);
    path
}

fn same_way(a: &[Point], b: &[Point]) -> bool {
    let way = |edge: &[Point]| [0, 1].map(|axis| (edge[1][axis] - edge[0][axis]).signum());
    way(a) == way(b)
}

/// `launches` are not part of `points`. `apart` is the least distance of segments that do not meet.
fn valid_path(points: &[Point], launches: [Launch; 2], apart: Option<i64>) -> bool {
    let directions: Vec<_> = with_contacts(points, launches)
        .windows(2)
        .map(|edge| {
            [
                (edge[1][0] - edge[0][0]).signum(),
                (edge[1][1] - edge[0][1]).signum(),
            ]
        })
        .collect();
    directions.windows(2).all(|directions| {
        let [[x, y], [u, v]] = [directions[0], directions[1]];
        x * u + y * v > 0
    }) && apart.is_none_or(|apart| {
        let last = points.len().saturating_sub(2);
        points.windows(2).enumerate().all(|(index, a)| {
            points
                .windows(2)
                .enumerate()
                .skip(index + 2)
                .all(|(other, b)| {
                    // A step aside at a pad: the pieces before and after it are the same way, not a loop.
                    if other == index + 2 && (index == 0 || other == last) && same_way(a, b) {
                        return true;
                    }
                    // The segments on either side of a corner intentionally share the
                    // same trace. Reject non-adjacent crossings and skinny excursions.
                    let limit = apart as f64;
                    distance_squared(a[0], a[1], b[0], b[1]) + 0.5 >= limit * limit
                })
        })
    })
}

fn separated(a: &Copper, b: &Copper, center_spacing: i64) -> bool {
    let limit = center_spacing as f64;
    a.tracks.iter().all(|a| {
        b.tracks
            .iter()
            .all(|b| distance_squared(a.start, a.end, b.start, b.end) + 0.5 >= limit * limit)
    })
}

fn terminals(net: &Net) -> Option<[&Terminal; 2]> {
    let [a, b] = net.groups.as_slice() else {
        return None;
    };
    let ([a], [b]) = (a.as_slice(), b.as_slice()) else {
        return None;
    };
    (!a.via_only && !b.via_only && a.position() != b.position() && net.decoupling.is_empty())
        .then_some([a, b])
}

fn snap_ceil(value: i64, origin: i64, pitch: i64) -> i64 {
    let off = (value - origin).rem_euclid(pitch);
    if off == 0 { value } else { value + pitch - off }
}

#[cfg(test)]
thread_local! {
    /// How often [`past_pads`] read the obstacles.
    pub(crate) static PAST_PADS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Where both nets are past all four pads with the clearance, at the start and at the end.
fn past_pads(
    request: &Request,
    nets: [&Net; 2],
    pads: [[&Terminal; 2]; 2],
    layer: &str,
    axis: usize,
    clearance: i64,
) -> Option<[i64; 2]> {
    #[cfg(test)]
    PAST_PADS.set(PAST_PADS.get() + 1);
    let space = clearance + (nets[0].width_nm.max(nets[1].width_nm) + 1) / 2;
    let extent = |end: usize| {
        let copper = request.obstacles.iter().filter(move |item| {
            let own = |member: usize| {
                item.net == nets[member].name && item.pad_id == pads[member][end].pad_id
            };
            item.pad_id.is_some() && item.layer == layer && (own(0) || own(1))
        });
        copper.flat_map(|item| item.polygon.iter().map(|point| point[axis]))
    };
    Some([extent(0).max()? + space, extent(1).min()? - space])
}

/// How much later one of two tracks has to turn, so that they keep `spacing` where both go at 45 degrees.
fn stagger(spacing: i64) -> i64 {
    ((std::f64::consts::SQRT_2 - 1.0) * spacing as f64).ceil() as i64
}

fn tuning_heights(length: f64, objective: f64, step: i64, limit: i64) -> impl Iterator<Item = i64> {
    let scaled = ((objective - length) / (2.0 * (std::f64::consts::SQRT_2 - 1.0) * step as f64))
        .round() as i64;
    let mut values = [0, scaled, scaled - 1, scaled + 1, scaled - 2, scaled + 2];
    values.sort_unstable();
    values
        .into_iter()
        .enumerate()
        .filter_map(move |(index, height)| {
            (height >= 0 && height <= limit / step && (index == 0 || height != values[index - 1]))
                .then_some(height * step)
        })
}

struct Best {
    score: f64,
    lengths: [f64; 2],
    copper: [Copper; 2],
}

/// What was found at one place of the common part, whatever the lengths.
enum Fit {
    None,
    Some,
    /// Both tracks are straight from end to end, so no other layer is better.
    Straight,
}

/// One pair on one layer, between fixed places at its pads.
struct Route<'a> {
    request: &'a Request,
    geometry: &'a Geometry<'a>,
    nets: [&'a Net; 2],
    layer: &'a str,
    center_spacing: i64,
    along_grid: i64,
    /// When both tracks go aside to the same side, the one behind waits until the slanted parts are far enough apart.
    staggered: bool,
    /// The tracks go straight until here, and again from there: past the pads of both nets.
    turns: Option<[i64; 2]>,
    /// For each net, the start and the end.
    ends: [[Launch; 2]; 2],
    /// The least and the greatest length and the greatest difference.
    limits: [f64; 3],
}

impl Route<'_> {
    fn copper(&self, paths: &[Vec<Point>; 2]) -> [Copper; 2] {
        [0, 1].map(|i| {
            tracks(
                self.request,
                &with_contacts(&paths[i], self.ends[i]),
                self.nets[i],
                self.layer,
            )
        })
    }

    /// `bumps`: a bump has to keep off the rest of its track. Without one, a track only goes forward.
    fn valid(&self, paths: &[Vec<Point>; 2], bumps: bool) -> bool {
        (0..2).all(|i| {
            let net = self.nets[i];
            let apart = bumps.then_some(net.width_nm + net.clearance_nm);
            valid_path(&paths[i], self.ends[i], apart)
        })
    }

    fn clear(&self, copper: &[Copper; 2]) -> bool {
        separated(&copper[0], &copper[1], self.center_spacing)
            && (0..2).all(|i| copper_clear(self.request, self.nets[i], self.geometry, &copper[i]))
    }

    /// The tracks, and the ways inside the pads and the parts.
    fn lengths(&self, paths: &[Vec<Point>; 2]) -> [f64; 2] {
        [0, 1].map(|i| {
            let launches: f64 = self.ends[i].iter().map(|launch| launch.length).sum();
            measured_length(&paths[i]) + launches + self.nets[i].length_offset_nm as f64
        })
    }

    fn matching(&self, lengths: [f64; 2]) -> bool {
        let [min_length, max_length, max_skew] = self.limits;
        lengths
            .into_iter()
            .all(|length| length + 0.001 >= min_length && length <= max_length + 0.001)
            && (lengths[0] - lengths[1]).abs() <= max_skew + 0.001
    }

    /// Tries the common part at `level`, along `axis`, and keeps the result when it is better than the best one.
    fn at(&self, level: [i64; 2], axis: usize, best: &mut Option<Best>) -> Fit {
        let (request, along_grid) = (self.request, self.along_grid);
        let origin = request.grid_origin_nm[axis];
        let ends = self.ends.map(|ends| ends.map(|launch| launch.vertex));
        let bound = |member: usize, end: usize| {
            let from = ends[member][end];
            let launch = (from[1 - axis] - level[member]).abs();
            if end == 0 {
                self.turns
                    .map_or(from[axis], |turns| from[axis].max(turns[0]))
                    + launch
            } else {
                self.turns
                    .map_or(from[axis], |turns| from[axis].min(turns[1]))
                    - launch
            }
        };
        let mut start = snap_ceil(bound(0, 0).max(bound(1, 0)), origin, along_grid);
        let mut end = snap_ceil(bound(0, 1).min(bound(1, 1)) + 1, origin, along_grid) - along_grid;
        let (mut starts, mut stops) = ([start; 2], [end; 2]);
        if self.staggered {
            let wait = snap_ceil(stagger(self.center_spacing), 0, along_grid);
            let behind = |end: usize| {
                let side = |member: usize| (level[member] - ends[member][end][1 - axis]).signum();
                let lower = usize::from(level[1] < level[0]);
                (side(0) == side(1) && side(0) != 0).then_some(if side(0) > 0 {
                    lower
                } else {
                    1 - lower
                })
            };
            if let Some(member) = behind(0) {
                start += wait;
                starts[member] = start;
            }
            if let Some(member) = behind(1) {
                end -= wait;
                stops[member] = end;
            }
        }
        if end - start < along_grid * 2 {
            return Fit::None;
        }
        let corridor = Corridor {
            axis,
            starts,
            ends: stops,
            level,
        };
        let baseline = [0, 1].map(|i| corridor.path(ends[i], i, 0, 0, 0));
        let baseline_lengths = self.lengths(&baseline);
        let score = |lengths: [f64; 2], uncoupled: i64| {
            lengths.iter().sum::<f64>() - 2.0 * (end - start - uncoupled) as f64
        };
        let better = |best: &Option<Best>, score: f64| {
            best.as_ref().is_none_or(|previous| score < previous.score)
        };
        // A bump only makes it worse.
        if !better(best, score(baseline_lengths, 0)) || !self.valid(&baseline, !self.staggered) {
            return Fit::None;
        }
        let base = self.copper(&baseline);
        if !self.clear(&base) {
            return Fit::None;
        }
        let [min_length, max_length, _] = self.limits;
        if min_length > max_length {
            return Fit::Some;
        }
        if self.matching(baseline_lengths) {
            *best = Some(Best {
                score: score(baseline_lengths, 0),
                lengths: baseline_lengths,
                copper: base,
            });
            let straight = baseline
                .iter()
                .all(|path| (measured_length(path) - (end - start) as f64).abs() < 0.001);
            return if straight { Fit::Straight } else { Fit::Some };
        }
        let span = ((end - start) / (along_grid * 2)) * along_grid;
        let step = request.grid_nm;
        let limit = (span - along_grid) / 2;
        let desired = baseline_lengths.iter().copied().fold(min_length, f64::max);
        for h0 in tuning_heights(baseline_lengths[0], desired, step, limit) {
            for h1 in tuning_heights(baseline_lengths[1], desired, step, limit) {
                if h0 == 0 && h1 == 0 {
                    continue;
                }
                for from in [
                    start,
                    start + (((end - start - span) / along_grid) / 2) * along_grid,
                    end - span,
                ] {
                    let heights = [h0, h1];
                    let paths =
                        [0, 1].map(|i| corridor.path(ends[i], i, heights[i], from, from + span));
                    let lengths = self.lengths(&paths);
                    if !self.matching(lengths)
                        || !better(best, score(lengths, span))
                        || !self.valid(&paths, true)
                    {
                        continue;
                    }
                    let off_pads = (0..2).filter(|&i| heights[i] != 0).all(|i| {
                        let bump = corridor.bump(i, heights[i], from, from + span);
                        bump.windows(2).all(|edge| {
                            let edge = [edge[0], edge[1]];
                            clear_of_own_copper(request, self.nets[i], self.layer, edge)
                        })
                    });
                    let copper = self.copper(&paths);
                    if off_pads && self.clear(&copper) {
                        *best = Some(Best {
                            score: score(lengths, span),
                            lengths,
                            copper,
                        });
                    }
                }
            }
        }
        Fit::Some
    }
}

/// The limits for the lengths of both nets.
pub(super) fn limits(pair: &DifferentialPair) -> Lengths {
    let tolerance = pair.length_tolerance_nm.unwrap_or_default();
    let least = pair.target_length_nm.map_or(0, |target| target - tolerance);
    let most = pair.target_length_nm.map(|target| target + tolerance);
    let most = most.into_iter().chain(pair.max_length_nm).min();
    let above = |limit: Option<i64>| limit.map_or(f64::INFINITY, |limit| limit as f64);
    Lengths {
        least: pair.min_length_nm.unwrap_or_default().max(least) as f64,
        most: above(most),
        skew: above(pair.max_skew_nm),
    }
}

/// The result for a pair without copper.
pub(super) fn unresolved(pair: &DifferentialPair, reason: PairFailure) -> DifferentialPairResult {
    DifferentialPairResult {
        id: pair.id.clone(),
        positive_net: pair.positive_net.clone(),
        negative_net: pair.negative_net.clone(),
        status: PairStatus::Unresolved,
        reason: Some(reason),
        layer: None,
        positive_length_nm: None,
        negative_length_nm: None,
        skew_nm: None,
    }
}

/// Lays a pair. When `stop` ends the search, it gives the best way so far.
pub(super) fn route(
    board: &Prepared<'_>,
    pair: &DifferentialPair,
    indices: [usize; 2],
    routes: &[Option<Copper>],
    within: [f64; 2],
    stop: &Stop,
) -> (DifferentialPairResult, Option<[Copper; 2]>) {
    let request = board.request;
    let mut result = unresolved(pair, PairFailure::UnsupportedPairTopology);
    let nets = indices.map(|index| &request.nets[index]);
    let [Some(a), Some(b)] = nets.map(terminals) else {
        return (result, None);
    };
    let is_member = |name: &str| nets.iter().any(|net| net.name == name);
    // The plated hole of a pad belongs to the pad.
    let in_pad = |net: &str, at: Point| {
        a.into_iter().chain(b).any(|pad| {
            pad.pad_id.is_some()
                && request.obstacles.iter().any(|item| {
                    item.net == net && item.pad_id == pad.pad_id && covers(&item.polygon, at)
                })
        })
    };
    if request
        .obstacles
        .iter()
        .any(|o| is_member(&o.net) && !o.zone && o.pad_id.is_none())
        || request
            .drills
            .iter()
            .any(|drill| drill.reusable && is_member(&drill.net) && !in_pad(&drill.net, drill.at))
    {
        result.reason = Some(PairFailure::ExistingPairCopper);
        return (result, None);
    }
    let layers: Vec<_> = routing_layers(request, nets[0])
        .into_iter()
        .filter(|&layer| {
            let name = &request.layers[layer];
            nets[1]
                .allowed_layers
                .as_ref()
                .is_none_or(|allowed| allowed.contains(name))
                && a.into_iter().chain(b).all(|pad| pad.layers.contains(name))
        })
        .collect();
    if layers.is_empty() {
        result.reason = Some(PairFailure::NoCommonPairLayer);
        return (result, None);
    }
    let clearance = nets[0].clearance_nm.max(nets[1].clearance_nm);
    if pair.gap_nm < clearance {
        result.reason = Some(PairFailure::PairGapBelowClearance);
        return (result, None);
    }
    let combined_radii = nets.iter().map(|net| (net.width_nm + 1) / 2).sum::<i64>();
    let center_spacing = pair.gap_nm + combined_radii;
    let pitch = request.track_pitch();
    if pitch.iter().all(|step| center_spacing % step != 0) {
        result.reason = Some(PairFailure::PairGapOffGrid);
        return (result, None);
    }
    if !pair.layer_gaps_nm.is_empty() || nets.iter().any(|net| !net.layer_widths_nm.is_empty()) {
        result.reason = Some(PairFailure::NoClearCoupledCorridor);
        return (result, None);
    }
    let Lengths {
        least: min_length,
        most: max_length,
        skew: max_skew,
    } = limits(pair);
    let min_length = min_length.max(within[0]);
    let max_length = max_length.min(within[1]);
    result.reason = Some(PairFailure::NoClearCoupledCorridor);
    let mut best = None::<Best>;
    let mut untuned_fit = false;
    let geometry = accepted_geometry(board, routes);
    let origin = request.grid_origin_nm;
    let mut can_leave = false;
    let mut stopped = false;
    'search: for (round, reach) in REACH.into_iter().enumerate() {
        if untuned_fit || round > 0 && !can_leave {
            break;
        }
        for axis in 0..2 {
            let across = 1 - axis;
            let along_grid = pitch[axis];
            let across_grid = pitch[across];
            if center_spacing % across_grid != 0 {
                continue;
            }
            let pads = [a, b].map(|terminals| {
                let mut pads = terminals;
                pads.sort_by_key(|pad: &&Terminal| pad.position()[axis]);
                pads
            });
            // Side by side, two slanted segments are nearer to each other than the pads. One of them begins later.
            // Each contact can be up to half a step beside its best place.
            let later = snap_ceil(stagger(center_spacing), 0, along_grid) + along_grid;
            let turns: Vec<OnceCell<Option<[i64; 2]>>> = vec![OnceCell::new(); layers.len()];
            let waits = [0, later];
            let places: Vec<[Places; 2]> = layers
                .iter()
                .map(|&layer| {
                    let name = &request.layers[layer];
                    waits.map(|wait| {
                        [0, 1].map(|member| {
                            [(0, 1), (1, -1)].map(|(end, forward)| {
                                let (net, pad) = (nets[member], pads[member][end]);
                                let [low, high] =
                                    launches(request, net, pad, name, axis, forward, wait);
                                [low.or(high), high.or(low)]
                            })
                        })
                    })
                })
                .collect();
            // Both tracks leave a pad on the same side of its middle.
            let mut seen = Vec::new();
            for sides in [[0, 0], [0, 1], [1, 0], [1, 1]] {
                let ends: Vec<Option<[[Launch; 2]; 2]>> = places
                    .iter()
                    .map(|[now, later]| {
                        let end = |member: usize, end: usize| {
                            let [here, other] =
                                [member, 1 - member].map(|i| pads[i][end].position()[across]);
                            // Down from the upper pad, or up from the lower one.
                            let behind = if sides[end] == 0 {
                                here > other
                            } else {
                                here < other
                            };
                            let later = later[member][end][sides[end]].filter(|_| behind);
                            later.or(now[member][end][sides[end]])
                        };
                        Some([[end(0, 0)?, end(0, 1)?], [end(1, 0)?, end(1, 1)?]])
                    })
                    .collect();
                let Some(any) = ends.iter().flatten().next() else {
                    continue;
                };
                if seen.contains(&ends) {
                    continue;
                }
                can_leave = true;
                let lines = any.map(|member| member.map(|launch| launch.vertex[across]));
                seen.push(ends.clone());
                for sign in [-1, 1] {
                    let delta = sign * center_spacing;
                    let positions = [
                        (lines[0][0] + lines[0][1] + lines[1][0] + lines[1][1] - 2 * delta) / 4,
                        lines[0][0],
                        lines[0][1],
                        lines[1][0] - delta,
                        lines[1][1] - delta,
                    ];
                    let step = if round == 0 {
                        across_grid
                    } else {
                        request.grid_nm
                    };
                    let mut tested = HashSet::new();
                    for level in positions
                        .into_iter()
                        .flat_map(|position| {
                            let snapped = snap_ceil(position, origin[across], across_grid);
                            (-reach..=reach).map(move |offset| snapped + offset * step)
                        })
                        .filter(|level| tested.insert(*level))
                    {
                        if stop.ended() {
                            stopped = true;
                            break 'search;
                        }
                        for ((&layer, ends), turns) in layers.iter().zip(&ends).zip(&turns) {
                            let Some(ends) = *ends else { continue };
                            let mut route = Route {
                                request,
                                geometry: &geometry,
                                nets,
                                layer: &request.layers[layer],
                                center_spacing,
                                along_grid,
                                staggered: round > 0,
                                turns: None,
                                ends,
                                limits: [min_length, max_length, max_skew],
                            };
                            let mut fit = route.at([level, level + delta], axis, &mut best);
                            if round > 0 && matches!(fit, Fit::None) {
                                route.turns = *turns.get_or_init(|| {
                                    past_pads(request, nets, pads, route.layer, axis, clearance)
                                });
                                fit = route.at([level, level + delta], axis, &mut best);
                            }
                            untuned_fit |= !matches!(fit, Fit::None);
                            if matches!(fit, Fit::Straight) {
                                break;
                            }
                        }
                    }
                }
            }
        }
    }
    if !can_leave && !stopped {
        result.reason = Some(PairFailure::PairPadOffGrid);
    }
    if let Some(Best {
        lengths, copper, ..
    }) = best
    {
        result.status = PairStatus::Routed;
        result.reason = None;
        result.layer = Some(copper[0].tracks[0].layer.clone());
        result.positive_length_nm = Some(lengths[0]);
        result.negative_length_nm = Some(lengths[1]);
        result.skew_nm = Some((lengths[0] - lengths[1]).abs());
        (result, Some(copper))
    } else {
        if stopped {
            result.reason = Some(PairFailure::SearchBudget);
        } else if untuned_fit {
            result.reason = Some(PairFailure::PairLengthOrSkewUnmet);
        }
        (result, None)
    }
}
