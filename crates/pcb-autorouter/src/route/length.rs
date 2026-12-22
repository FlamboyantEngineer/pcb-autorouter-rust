//! Lengths of nets that belong together: short ones get bumps, and a group that misses its limits goes.

use std::collections::{HashMap, HashSet};
use std::f64::consts::SQRT_2;

use super::{Copper, Geometry, Net, Point, Request, Track, add_accepted};
use crate::geometry::{covers, distance_squared};
use crate::protocol::{LengthMatchResult, LengthTuning, Terminal};

/// Tracks of a net where a bump is tried, the longest first.
const MAX_TRACKS: usize = 32;
/// Bumps on one net.
const MAX_BUMPS: usize = 32;
/// Places along a track.
const PLACES: i64 = 8;
const TOLERANCE_NM: f64 = 1e-3;

/// Makes the nets of each group as long as they have to be. The nets of a group that cannot meet its
/// limits, and of the pairs in it, lose their copper; `unresolved` says why.
pub(super) fn match_lengths(
    request: &Request,
    pairs: &[[usize; 2]],
    routes: &mut [Option<Copper>],
    unresolved: &mut [Option<String>],
) -> (Vec<LengthMatchResult>, Vec<LengthTuning>) {
    let groups: Vec<Vec<usize>> = request
        .length_matches
        .iter()
        .map(|group| {
            let index = |name: &String| request.nets.iter().position(|net| net.name == *name);
            group.nets.iter().filter_map(index).collect()
        })
        .collect();
    let mut tuned = Vec::new();
    let measure = |routes: &[Option<Copper>], unresolved: &[Option<String>], net: usize| {
        let copper = routes[net].as_ref().filter(|_| unresolved[net].is_none())?;
        let net = &request.nets[net];
        Some(path_length(request, net, copper)? + net.length_offset_nm as f64)
    };
    for (rule, members) in request.length_matches.iter().zip(&groups) {
        if members
            .iter()
            .any(|net| pairs.iter().flatten().any(|other| other == net))
        {
            continue; // A bump on one half would part the pair.
        }
        let lengths: Option<Vec<f64>> = members
            .iter()
            .map(|&net| measure(routes, unresolved, net))
            .collect();
        let Some(lengths) = lengths else { continue };
        let longest = lengths.iter().copied().fold(0.0, f64::max);
        let upper = rule.max_length_nm.map_or(f64::INFINITY, |n| n as f64);
        let least = rule.min_length_nm.map_or(0.0, |n| n as f64);
        let lower = least.max(rule.max_skew_nm.map_or(0.0, |skew| longest - skew as f64));
        let mut order: Vec<usize> = (0..members.len()).filter(|&i| lengths[i] < lower).collect();
        order.sort_by(|&a, &b| lengths[a].total_cmp(&lengths[b]));
        let before: Vec<Option<Copper>> = members.iter().map(|&net| routes[net].clone()).collect();
        let mut changes = Vec::new();
        for index in order {
            let Some(tracks) = lengthen(request, routes, members[index], [lower, upper]) else {
                break;
            };
            changes.push(index);
            routes[members[index]]
                .as_mut()
                .expect("a measured route")
                .set_tracks(tracks);
        }
        let after: Vec<f64> = members
            .iter()
            .map(|&net| measure(routes, unresolved, net).unwrap_or_default())
            .collect();
        if failure(rule, &after).is_none() {
            tuned.extend(changes.into_iter().map(|index| LengthTuning {
                net: request.nets[members[index]].name.clone(),
                before_nm: lengths[index],
                after_nm: after[index],
            }));
        } else {
            for (&net, copper) in members.iter().zip(before) {
                routes[net] = copper;
            }
        }
    }

    let mut results: Vec<LengthMatchResult> = Vec::new();
    for (rule, members) in request.length_matches.iter().zip(&groups) {
        let lengths: Vec<Option<f64>> = members
            .iter()
            .map(|&net| measure(routes, unresolved, net))
            .collect();
        let complete: Option<Vec<f64>> = lengths.iter().copied().collect();
        let reason = match &complete {
            None => Some("not_one_path"),
            Some(lengths) => failure(rule, lengths),
        };
        results.push(LengthMatchResult {
            nets: rule.nets.clone(),
            status: if reason.is_some() {
                "unresolved"
            } else {
                "matched"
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
            result.status = "unresolved";
            result.reason = Some("related_net_failed");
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

fn failure(rule: &crate::protocol::LengthMatch, lengths: &[f64]) -> Option<&'static str> {
    let past = |length: f64, limit: Option<i64>, sign: f64| {
        limit.is_some_and(|limit| sign * (length - limit as f64) > TOLERANCE_NM)
    };
    if lengths.iter().any(|&n| past(n, rule.max_length_nm, 1.0)) {
        Some("too_long")
    } else if lengths.iter().any(|&n| past(n, rule.min_length_nm, -1.0)) {
        Some("too_short")
    } else if past(spread(lengths), rule.max_skew_nm, 1.0) {
        Some("too_different")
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
    request: &Request,
    routes: &[Option<Copper>],
    index: usize,
    limits: [f64; 2],
) -> Option<Vec<Track>> {
    let net = &request.nets[index];
    let mut tracks = routes[index].as_ref()?.tracks.clone();
    let fixed = path_length(request, net, routes[index].as_ref()?)?
        - tracks.iter().map(length).sum::<f64>()
        + net.length_offset_nm as f64;
    let [lower, upper] = limits.map(|limit| limit - fixed);
    let mut geometry = Geometry::new(request);
    let others = routes
        .iter()
        .enumerate()
        .filter(|(other, _)| *other != index);
    add_accepted(request, &mut geometry, others);
    for _ in 0..MAX_BUMPS {
        let now: f64 = tracks.iter().map(length).sum();
        if now + TOLERANCE_NM >= lower {
            return Some(tracks);
        }
        if !bump(
            request,
            &geometry,
            net,
            &mut tracks,
            lower - now,
            upper - now,
        ) {
            return None;
        }
    }
    None
}

/// Adds the one bump that brings the most of the missing length, and not more than there is room for.
fn bump(
    request: &Request,
    geometry: &Geometry<'_>,
    net: &Net,
    tracks: &mut Vec<Track>,
    missing: f64,
    headroom: f64,
) -> bool {
    let [x, y] = request.track_pitch();
    let step = lcm(x, y);
    let mut order: Vec<usize> = (0..tracks.len()).collect();
    order.sort_by(|&a, &b| length(&tracks[b]).total_cmp(&length(&tracks[a])));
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

fn lcm(a: i64, b: i64) -> i64 {
    let (mut x, mut y) = (a, b);
    while y != 0 {
        (x, y) = (y, x % y);
    }
    a / x * b
}
