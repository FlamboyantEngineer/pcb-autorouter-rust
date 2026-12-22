use crate::geometry::distance_squared;
use crate::protocol::{DifferentialPair, DifferentialPairResult};

use super::{
    Copper, Net, Point, Request, Terminal, Track, accepted_geometry, copper_clear, routing_layers,
};

#[derive(Clone, Copy)]
struct Corridor {
    axis: usize,
    start: i64,
    end: i64,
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
            self.point(self.start - (a[across] - level).abs(), a[across]),
            self.point(self.start, level),
        ];
        if height != 0 {
            let top = level + (level - self.level[1 - member]).signum() * height;
            vertices.extend([
                self.point(tuning_start, level),
                self.point(tuning_start + height, top),
                self.point(tuning_end - height, top),
                self.point(tuning_end, level),
            ]);
        }
        vertices.extend([
            self.point(self.end, level),
            self.point(self.end + (b[across] - level).abs(), b[across]),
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

fn valid_path(points: &[Point], width: i64, clearance: i64) -> bool {
    let directions: Vec<_> = points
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
    }) && points.windows(2).enumerate().all(|(index, a)| {
        points.windows(2).skip(index + 2).all(|b| {
            // The segments on either side of a corner intentionally share the
            // same trace. Reject non-adjacent crossings and skinny excursions.
            let limit = (width + clearance) as f64;
            distance_squared(a[0], a[1], b[0], b[1]) + 0.5 >= limit * limit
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

pub(super) fn route(
    request: &Request,
    pair: &DifferentialPair,
    indices: [usize; 2],
    routes: &[Option<Copper>],
) -> (DifferentialPairResult, Option<[Copper; 2]>) {
    let mut result = DifferentialPairResult {
        id: pair.id.clone(),
        positive_net: pair.positive_net.clone(),
        negative_net: pair.negative_net.clone(),
        status: "unresolved",
        reason: Some("unsupported_pair_topology"),
        layer: None,
        positive_length_nm: None,
        negative_length_nm: None,
        skew_nm: None,
    };
    let nets = indices.map(|index| &request.nets[index]);
    let [Some(a), Some(b)] = nets.map(terminals) else {
        return (result, None);
    };
    let is_member = |name: &str| nets.iter().any(|net| net.name == name);
    if request
        .obstacles
        .iter()
        .any(|o| is_member(&o.net) && !o.zone && o.pad_id.is_none())
        || request
            .drills
            .iter()
            .any(|drill| drill.reusable && is_member(&drill.net))
    {
        result.reason = Some("existing_pair_copper");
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
        result.reason = Some("no_common_pair_layer");
        return (result, None);
    }
    let clearance = nets[0].clearance_nm.max(nets[1].clearance_nm);
    if pair.gap_nm < clearance {
        result.reason = Some("pair_gap_below_clearance");
        return (result, None);
    }
    let combined_radii = nets.iter().map(|net| (net.width_nm + 1) / 2).sum::<i64>();
    let center_spacing = pair.gap_nm + combined_radii;
    let pitch = request.track_pitch();
    if pitch.iter().all(|step| center_spacing % step != 0) {
        result.reason = Some("pair_gap_off_grid");
        return (result, None);
    }
    let tolerance = pair.length_tolerance_nm.unwrap_or_default();
    let min_length =
        pair.min_length_nm
            .unwrap_or_default()
            .max(pair.target_length_nm.map_or(0, |target| target - tolerance)) as f64;
    let max_length = pair.max_length_nm.unwrap_or(i64::MAX).min(
        pair.target_length_nm
            .map_or(i64::MAX, |target| target + tolerance),
    ) as f64;
    let max_skew = pair.max_skew_nm.unwrap_or(i64::MAX) as f64;
    result.reason = Some("no_clear_coupled_corridor");
    let mut best = None::<(f64, [f64; 2], [Copper; 2])>;
    let mut untuned_fit = false;
    let geometry = accepted_geometry(request, routes);
    let compatible_tuning = min_length <= max_length;
    for axis in 0..2 {
        let across = 1 - axis;
        let along_grid = pitch[axis];
        let across_grid = pitch[across];
        if center_spacing % across_grid != 0 {
            continue;
        }
        let ends = [a, b].map(|terminals| {
            let mut endpoints = terminals.map(Terminal::position);
            endpoints.sort_by_key(|point| point[axis]);
            endpoints
        });
        let origin = request.grid_origin_nm;
        for sign in [-1, 1] {
            let delta = sign * center_spacing;
            let positions = [
                (ends[0][0][across] + ends[0][1][across] + ends[1][0][across] + ends[1][1][across]
                    - 2 * delta)
                    / 4,
                ends[0][0][across],
                ends[0][1][across],
                ends[1][0][across] - delta,
                ends[1][1][across] - delta,
            ];
            let mut tested = std::collections::HashSet::new();
            for level in positions
                .into_iter()
                .flat_map(|position| {
                    let snapped = snap_ceil(position, origin[across], across_grid);
                    (-8..=8).map(move |offset| snapped + offset * across_grid)
                })
                .filter(|level| tested.insert(*level))
            {
                let levels = [level, level + delta];
                let bound = |member: usize, end: usize| {
                    let pad = ends[member][end];
                    let launch = (pad[across] - levels[member]).abs();
                    pad[axis] + if end == 0 { launch } else { -launch }
                };
                let start = snap_ceil(bound(0, 0).max(bound(1, 0)), origin[axis], along_grid);
                let end = snap_ceil(bound(0, 1).min(bound(1, 1)) + 1, origin[axis], along_grid)
                    - along_grid;
                if end - start < along_grid * 2 {
                    continue;
                }
                let corridor = Corridor {
                    axis,
                    start,
                    end,
                    level: levels,
                };
                let baseline = [0, 1].map(|i| corridor.path(ends[i], i, 0, 0, 0));
                let baseline_lengths = baseline.each_ref().map(|points| measured_length(points));
                for &layer in &layers {
                    let name = &request.layers[layer];
                    let base = [0, 1].map(|i| tracks(request, &baseline[i], nets[i], name));
                    let clear = |copper: &[Copper; 2]| {
                        separated(&copper[0], &copper[1], center_spacing)
                            && (0..2).all(|i| copper_clear(request, nets[i], &geometry, &copper[i]))
                    };
                    if !(0..2)
                        .all(|i| valid_path(&baseline[i], nets[i].width_nm, nets[i].clearance_nm))
                        || !clear(&base)
                    {
                        continue;
                    }
                    untuned_fit = true;
                    if !compatible_tuning {
                        continue;
                    }
                    let matching = |lengths: [f64; 2]| {
                        lengths.into_iter().all(|length| {
                            length + 0.001 >= min_length && length <= max_length + 0.001
                        }) && (lengths[0] - lengths[1]).abs() <= max_skew + 0.001
                    };
                    let mut consider = |lengths: [f64; 2], copper: [Copper; 2], uncoupled: i64| {
                        let score =
                            lengths.iter().sum::<f64>() - 2.0 * (end - start - uncoupled) as f64;
                        if best
                            .as_ref()
                            .is_none_or(|(previous, _, _)| score < *previous)
                        {
                            best = Some((score, lengths, copper));
                        }
                    };
                    if matching(baseline_lengths) {
                        consider(baseline_lengths, base, 0);
                        if (0..2)
                            .all(|i| (baseline_lengths[i] - (end - start) as f64).abs() < 0.001)
                        {
                            break;
                        }
                        continue;
                    }
                    let span = ((end - start) / (along_grid * 2)) * along_grid;
                    let height_step = request.grid_nm;
                    let height_limit = (span - along_grid) / 2;
                    let desired = baseline_lengths.iter().copied().fold(min_length, f64::max);
                    for h0 in
                        tuning_heights(baseline_lengths[0], desired, height_step, height_limit)
                    {
                        for h1 in
                            tuning_heights(baseline_lengths[1], desired, height_step, height_limit)
                        {
                            if h0 == 0 && h1 == 0 {
                                continue;
                            }
                            for tuning_start in [
                                start,
                                start + (((end - start - span) / along_grid) / 2) * along_grid,
                                end - span,
                            ] {
                                let heights = [h0, h1];
                                let paths = [0, 1].map(|i| {
                                    corridor.path(
                                        ends[i],
                                        i,
                                        heights[i],
                                        tuning_start,
                                        tuning_start + span,
                                    )
                                });
                                let lengths = [0, 1].map(|i| measured_length(&paths[i]));
                                if !matching(lengths)
                                    || !(0..2).all(|i| {
                                        valid_path(
                                            &paths[i],
                                            nets[i].width_nm,
                                            nets[i].clearance_nm,
                                        )
                                    })
                                {
                                    continue;
                                }
                                let copper =
                                    [0, 1].map(|i| tracks(request, &paths[i], nets[i], name));
                                if clear(&copper) {
                                    consider(lengths, copper, span);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    if let Some((_, lengths, copper)) = best {
        result.status = "routed";
        result.reason = None;
        result.layer = Some(copper[0].tracks[0].layer.clone());
        result.positive_length_nm = Some(lengths[0]);
        result.negative_length_nm = Some(lengths[1]);
        result.skew_nm = Some((lengths[0] - lengths[1]).abs());
        (result, Some(copper))
    } else {
        if untuned_fit {
            result.reason = Some("pair_length_or_skew_unmet");
        }
        (result, None)
    }
}
