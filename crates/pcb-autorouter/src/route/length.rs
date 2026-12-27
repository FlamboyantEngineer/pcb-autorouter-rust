//! Lengths of nets that belong together: short ones get bumps, and a group that misses its limits goes.

use std::collections::{HashMap, HashSet};
use std::f64::consts::SQRT_2;

use super::{Copper, Geometry, Net, Point, Prepared, Request, Track, add_accepted};
use crate::geometry::{covers, distance_squared, edges};
use crate::protocol::{LengthFailure, LengthMatchResult, LengthStatus, LengthTuning, Terminal};

/// Tracks of a net where a bump is tried, the longest first.
const MAX_TRACKS: usize = 32;
/// Bumps on one net.
const MAX_BUMPS: usize = 32;
/// Places along a track.
const PLACES: i64 = 8;
/// Times that one group is looked at. A group comes back when another one made a net of it longer.
const MAX_ROUNDS: usize = 16;
const TOLERANCE_NM: f64 = 1e-3;

/// Makes the nets of each group as long as they have to be. The nets of a group that cannot meet its
/// limits, and of the pairs in it, lose their copper; `unresolved` says why.
pub(super) fn match_lengths(
    board: &Prepared<'_>,
    pairs: &[[usize; 2]],
    routes: &mut [Option<Copper>],
    unresolved: &mut [Option<String>],
) -> (Vec<LengthMatchResult>, Vec<LengthTuning>) {
    let request = board.request;
    let groups: Vec<Vec<usize>> = request
        .length_matches
        .iter()
        .map(|group| {
            let index = |name: &String| request.nets.iter().position(|net| net.name == *name);
            group.nets.iter().filter_map(index).collect()
        })
        .collect();
    let measure = |routes: &[Option<Copper>], unresolved: &[Option<String>], net: usize| {
        let copper = routes[net].as_ref().filter(|_| unresolved[net].is_none())?;
        let net = &request.nets[net];
        Some(path_length(request, net, copper)? + net.length_offset_nm as f64)
    };
    let mut groups_of: Vec<Vec<usize>> = vec![Vec::new(); request.nets.len()];
    let mut limit = vec![f64::INFINITY; request.nets.len()];
    for (index, (rule, members)) in request.length_matches.iter().zip(&groups).enumerate() {
        for &net in members {
            groups_of[net].push(index);
            limit[net] = limit[net].min(rule.max_length_nm.map_or(f64::INFINITY, |n| n as f64));
        }
    }
    // The nets with bumps in the order of the first one, with the copper that they had. Bumps are always put into that,
    // so that it does not matter which group comes first.
    let mut changed: Vec<(usize, Copper, f64)> = Vec::new();
    let mut waiting = vec![true; groups.len()];
    for _ in 0..MAX_ROUNDS {
        if !waiting.contains(&true) {
            break;
        }
        for (index, (rule, members)) in request.length_matches.iter().zip(&groups).enumerate() {
            if !std::mem::take(&mut waiting[index]) {
                continue;
            }
            let lengths: Option<Vec<f64>> = members
                .iter()
                .map(|&net| measure(routes, unresolved, net))
                .collect();
            let Some(mut lengths) = lengths else { continue };
            let longest = lengths.iter().copied().fold(0.0, f64::max);
            let least = rule.min_length_nm.map_or(0.0, |n| n as f64);
            let skew = rule.max_skew_nm.map_or(f64::INFINITY, |n| n as f64);
            let lower = least.max(longest - skew);
            let mut order: Vec<usize> =
                (0..members.len()).filter(|&i| lengths[i] < lower).collect();
            // A bump on one half would part a pair.
            let paired = |&i: &usize| pairs.iter().flatten().any(|&half| half == members[i]);
            if order.iter().any(paired) {
                continue;
            }
            order.sort_by(|&a, &b| lengths[a].total_cmp(&lengths[b]));
            let before: Vec<Option<Copper>> =
                members.iter().map(|&net| routes[net].clone()).collect();
            let known = changed.len();
            let mut longer = Vec::new();
            for member in order {
                let net = members[member];
                // The others are at least this long in the end, and this one may be longer by the allowed difference.
                let others = (0..members.len())
                    .filter(|&other| other != member)
                    .map(|other| lengths[other].max(lower))
                    .fold(f64::INFINITY, f64::min);
                let limits = [lower, limit[net].min(others + skew)];
                let first = changed.iter().find(|(other, ..)| *other == net);
                let first = first.map(|(_, copper, _)| copper).or(routes[net].as_ref());
                let first = first.expect("a measured route").clone();
                let Some(tracks) = lengthen(board, routes, net, &first, limits) else {
                    break;
                };
                if changed.iter().all(|(other, ..)| *other != net) {
                    changed.push((net, first, lengths[member]));
                }
                longer.push(net);
                routes[net]
                    .as_mut()
                    .expect("a measured route")
                    .set_tracks(tracks);
                lengths[member] = measure(routes, unresolved, net).unwrap_or_default();
            }
            if failure(rule, &lengths).is_none() {
                for group in longer.into_iter().flat_map(|net| &groups_of[net]) {
                    waiting[*group] |= *group != index;
                }
            } else {
                changed.truncate(known);
                for (&net, copper) in members.iter().zip(before) {
                    routes[net] = copper;
                }
            }
        }
    }
    let mut tuned: Vec<LengthTuning> = changed
        .into_iter()
        .map(|(net, _, before_nm)| LengthTuning {
            net: request.nets[net].name.clone(),
            before_nm,
            after_nm: measure(routes, unresolved, net).unwrap_or_default(),
        })
        .collect();

    let mut results: Vec<LengthMatchResult> = Vec::new();
    for (rule, members) in request.length_matches.iter().zip(&groups) {
        let lengths: Vec<Option<f64>> = members
            .iter()
            .map(|&net| measure(routes, unresolved, net))
            .collect();
        let complete: Option<Vec<f64>> = lengths.iter().copied().collect();
        let reason = match &complete {
            None => Some(LengthFailure::NotOnePath),
            Some(lengths) => failure(rule, lengths),
        };
        results.push(LengthMatchResult {
            nets: rule.nets.clone(),
            status: if reason.is_some() {
                LengthStatus::Unresolved
            } else {
                LengthStatus::Matched
            },
            reason,
            skew_nm: complete
                .as_deref()
                .filter(|lengths| lengths.len() > 1)
                .map(spread),
            lengths_nm: lengths,
        });
    }
    // One net that has to go takes its groups and its other half with it.
    let mut out: HashSet<usize> = HashSet::new();
    for (members, result) in groups.iter().zip(&results) {
        if let Some(reason) = result.reason {
            for &net in members {
                out.insert(net);
                let text = || format!("The lengths of its group do not fit: {reason}");
                unresolved[net].get_or_insert_with(text);
            }
        }
    }
    loop {
        let count = out.len();
        for members in groups
            .iter()
            .map(Vec::as_slice)
            .chain(pairs.iter().map(<[usize; 2]>::as_slice))
        {
            if members.iter().any(|net| out.contains(net)) {
                out.extend(members);
            }
        }
        if out.len() == count {
            break;
        }
    }
    for &net in &out {
        routes[net] = None;
        unresolved[net].get_or_insert_with(|| {
            "A net that has to be as long as this one was not routed".to_owned()
        });
    }
    for (members, result) in groups.iter().zip(&mut results) {
        if result.reason.is_none() && members.iter().any(|net| out.contains(net)) {
            result.status = LengthStatus::Unresolved;
            result.reason = Some(LengthFailure::RelatedNetFailed);
        }
    }
    tuned.retain(|change| !out.iter().any(|&net| request.nets[net].name == change.net));
    (results, tuned)
}

fn spread(lengths: &[f64]) -> f64 {
    let (low, high) = lengths
        .iter()
        .fold((f64::INFINITY, 0.0f64), |(low, high), &n| {
            (low.min(n), high.max(n))
        });
    high - low
}

fn failure(rule: &crate::protocol::LengthMatch, lengths: &[f64]) -> Option<LengthFailure> {
    let past = |length: f64, limit: Option<i64>, sign: f64| {
        limit.is_some_and(|limit| sign * (length - limit as f64) > TOLERANCE_NM)
    };
    if lengths.iter().any(|&n| past(n, rule.max_length_nm, 1.0)) {
        Some(LengthFailure::TooLong)
    } else if lengths.iter().any(|&n| past(n, rule.min_length_nm, -1.0)) {
        Some(LengthFailure::TooShort)
    } else if past(spread(lengths), rule.max_skew_nm, 1.0) {
        Some(LengthFailure::TooDifferent)
    } else {
        None
    }
}

fn length(track: &Track) -> f64 {
    distance(track.start, track.end)
}

fn distance(from: Point, to: Point) -> f64 {
    let [x, y] = [0, 1].map(|axis| (to[axis] - from[axis]) as f64);
    x.hypot(y)
}

/// The length of a net that is one path on one layer between its two groups, up to the terminals.
fn path_length(request: &Request, net: &Net, copper: &Copper) -> Option<f64> {
    let [from, to] = net.groups.as_slice() else {
        return None;
    };
    let layer = &copper.tracks.first()?.layer;
    if !copper.vias.is_empty() || copper.tracks.iter().any(|track| track.layer != *layer) {
        return None;
    }
    let mut ends: HashMap<Point, Vec<usize>> = HashMap::new();
    for (index, track) in copper.tracks.iter().enumerate() {
        ends.entry(track.start).or_default().push(index);
        ends.entry(track.end).or_default().push(index);
    }
    // From an end to the terminal: nothing, or the rest of the way inside the pad.
    let rest = |group: &[Terminal], at: Point| {
        let own = group
            .iter()
            .filter(|terminal| terminal.layers.contains(layer));
        own.filter(|terminal| {
            terminal.position() == at
                || terminal.pad_id.is_some()
                    && request.obstacles.iter().any(|item| {
                        item.pad_id == terminal.pad_id
                            && item.layer == *layer
                            && covers(&item.polygon, at)
                    })
        })
        .map(|terminal| distance(terminal.position(), at))
        .min_by(f64::total_cmp)
    };
    let mut loose = ends
        .iter()
        .filter(|(_, tracks)| tracks.len() == 1)
        .map(|(at, _)| *at);
    let (first, last) = (loose.next()?, loose.next()?);
    if loose.next().is_some() || ends.values().any(|tracks| tracks.len() > 2) {
        return None;
    }
    let both = |a, b| Some(rest(from, a)? + rest(to, b)?);
    let rest = both(first, last).or_else(|| both(last, first))?;
    let (mut at, mut previous, mut steps) = (first, usize::MAX, 0);
    while let Some(&index) = ends[&at].iter().find(|&&index| index != previous) {
        let track = &copper.tracks[index];
        at = if track.start == at {
            track.end
        } else {
            track.start
        };
        previous = index;
        steps += 1;
        if steps > copper.tracks.len() {
            return None;
        }
    }
    let tracks: f64 = copper.tracks.iter().map(length).sum();
    (steps == copper.tracks.len()).then_some(tracks + rest)
}

/// The tracks of a net with bumps, so that its length is within the limits.
fn lengthen(
    board: &Prepared<'_>,
    routes: &[Option<Copper>],
    index: usize,
    copper: &Copper,
    limits: [f64; 2],
) -> Option<Vec<Track>> {
    let request = board.request;
    let net = &request.nets[index];
    let fixed = path_length(request, net, copper)? - copper.tracks.iter().map(length).sum::<f64>()
        + net.length_offset_nm as f64;
    let [lower, upper] = limits.map(|limit| limit - fixed);
    let mut geometry = board.geometry();
    let others = routes
        .iter()
        .enumerate()
        .filter(|(other, _)| *other != index);
    add_accepted(request, &mut geometry, others);
    // Steps on a diagonal track are finer. They come first when the other order goes past the limit.
    [false, true].into_iter().find_map(|diagonal_first| {
        let mut tracks = copper.tracks.clone();
        for _ in 0..=MAX_BUMPS {
            let now: f64 = tracks.iter().map(length).sum();
            if now + TOLERANCE_NM >= lower {
                return Some(tracks);
            }
            let room = [lower - now, upper - now];
            if !bump(request, &geometry, net, &mut tracks, room, diagonal_first) {
                return None;
            }
        }
        None
    })
}

/// Adds the one bump that brings the most of the missing length, and not more than there is room for.
fn bump(
    request: &Request,
    geometry: &Geometry<'_>,
    net: &Net,
    tracks: &mut Vec<Track>,
    [missing, headroom]: [f64; 2],
    diagonal_first: bool,
) -> bool {
    let [x, y] = request.track_pitch();
    let step = lcm(x, y);
    let mut order: Vec<usize> = (0..tracks.len()).collect();
    order.sort_by(|&a, &b| length(&tracks[b]).total_cmp(&length(&tracks[a])));
    if diagonal_first {
        let straight = |track: &Track| (0..2).any(|axis| track.start[axis] == track.end[axis]);
        order.sort_by_key(|&index| straight(&tracks[index]));
    }
    order.truncate(MAX_TRACKS);
    // What one step of height adds, on a straight and on a diagonal track.
    let gains = [2.0 * (SQRT_2 - 1.0), 2.0 - SQRT_2].map(|gain| gain * step as f64);
    let mut height = (missing / gains[1]).ceil() as i64;
    while height > 0 {
        for &index in &order {
            let track = &tracks[index];
            let delta = [0, 1].map(|axis| track.end[axis] - track.start[axis]);
            let diagonal = delta[0] != 0 && delta[1] != 0;
            let gain = gains[usize::from(diagonal)];
            // As high as this pass allows, but never higher than needed.
            let high = height.min((missing / gain - 1e-9).ceil() as i64);
            if diagonal && delta[0].abs() != delta[1].abs()
                || !request.on_grid(track.start)
                || !request.on_grid(track.end)
                || gain * high as f64 > headroom + TOLERANCE_NM
            {
                continue;
            }
            if let Some(path) = bumped(geometry, request, net, tracks, index, step, high) {
                let track = tracks[index].clone();
                let parts = path.windows(2).map(|ends| Track {
                    start: ends[0],
                    end: ends[1],
                    ..track.clone()
                });
                let parts: Vec<Track> = parts.collect();
                tracks.splice(index..=index, parts);
                return true;
            }
        }
        height /= 2;
    }
    false
}

/// A track with a bump: out at 45 degrees, along, and back.
fn bumped(
    geometry: &Geometry<'_>,
    request: &Request,
    net: &Net,
    tracks: &[Track],
    index: usize,
    step: i64,
    height: i64,
) -> Option<Vec<Point>> {
    let track = &tracks[index];
    let layer = request
        .layers
        .iter()
        .position(|name| *name == track.layer)?;
    let delta = [0, 1].map(|axis| track.end[axis] - track.start[axis]);
    let along = delta.map(i64::signum);
    let steps = delta[0].abs().max(delta[1].abs()) / step;
    let up = |n: i64| (n + step - 1) / step;
    // Straight copper stays at both ends and between two bumps, and the top is wide.
    let head = up(net.clearance_nm + track.width_nm).max(1);
    let top = (2 * head).max(up(4 * track.width_nm));
    let diagonal = along[0] != 0 && along[1] != 0;
    let run = if diagonal { height } else { 2 * height };
    let slack = steps - 2 * head - top - run;
    if slack < 0 {
        return None;
    }
    let space = (track.width_nm + net.clearance_nm) as f64;
    let places = (0..=PLACES).map(|place| {
        // From the middle outward.
        let place = if place % 2 == 0 {
            PLACES - place
        } else {
            PLACES + place + 1
        };
        slack * place / (2 * PLACES)
    });
    let mut tried = HashSet::new();
    for offset in places.filter(|&place| tried.insert(place)) {
        for side in [1, -1] {
            let turned = |side: i64| {
                let [x, y] = [along[0] - side * along[1], along[1] + side * along[0]];
                // A turn of 45 degrees: a diagonal from a straight, a straight from a diagonal.
                if diagonal { [x / 2, y / 2] } else { [x, y] }
            };
            let add = |at: Point, direction: Point, count: i64| {
                [0, 1].map(|axis| at[axis] + direction[axis] * count * step)
            };
            let out = add(track.start, along, head + offset);
            let high = add(out, turned(side), height);
            let down = add(high, along, top);
            let back = add(down, turned(-side), height);
            let path = [out, high, down, back];
            let clear = path.windows(2).all(|ends| {
                geometry.track_clear(net, layer, ends[0], ends[1])
                    && clear_of_own_copper(request, net, &track.layer, [ends[0], ends[1]])
                    && tracks.iter().enumerate().all(|(other, track)| {
                        other == index
                            || distance_squared(ends[0], ends[1], track.start, track.end)
                                >= space * space
                    })
            });
            if clear {
                return Some(vec![track.start, out, high, down, back, track.end]);
            }
        }
    }
    None
}

/// Whether a part of a bump keeps the clearance to the pads and the other existing copper of its own net. On a pad it
/// adds no length, and beside one it makes a branch.
pub(super) fn clear_of_own_copper(
    request: &Request,
    net: &Net,
    layer: &str,
    [a, b]: [Point; 2],
) -> bool {
    let space = net.width_nm as f64 / 2.0 + net.clearance_nm as f64;
    let copper = request
        .obstacles
        .iter()
        .filter(|item| item.net == net.name && item.layer == layer && !item.zone);
    let clear = |distance_squared: f64, radius: f64| distance_squared >= (space + radius).powi(2);
    copper.into_iter().all(|item| match &item.straight_track {
        Some(track) => clear(
            distance_squared(a, b, track.start, track.end),
            track.width_nm as f64 / 2.0,
        ),
        None => {
            !covers(&item.polygon, a)
                && !covers(&item.polygon, b)
                && edges(&item.polygon).all(|(c, d)| clear(distance_squared(a, b, c, d), 0.0))
        }
    }) && request
        .drills
        .iter()
        .filter(|drill| drill.reusable && drill.net == net.name)
        .all(|drill| {
            clear(
                distance_squared(a, b, drill.at, drill.at),
                drill.diameter_nm as f64 / 2.0,
            )
        })
}

fn lcm(a: i64, b: i64) -> i64 {
    let (mut x, mut y) = (a, b);
    while y != 0 {
        (x, y) = (y, x % y);
    }
    a / x * b
}
