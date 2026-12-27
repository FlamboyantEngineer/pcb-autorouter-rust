//! Lengths of nets that belong together: short ones get teeth, and a group that misses its limits goes.

use std::collections::{BTreeSet, HashMap, HashSet};

use super::meander::{self, Teeth};
use super::{Copper, Net, Point, Prepared, Request, Track, add_accepted, distance_between};
use crate::geometry::{covers, distance_squared, edges};
use crate::protocol::{LengthFailure, LengthMatchResult, LengthStatus, LengthTuning, Terminal};

/// The highest tooth.
const HIGHEST: f64 = 4_000_000.0;
/// Above the least length, for the rounding of all points of a track.
const ROOM: f64 = 500.0;
/// Times that one group is looked at. A group comes back when another one made a net of it longer.
const MAX_ROUNDS: usize = 16;
const TOLERANCE_NM: f64 = 1e-3;

/// Lays a pair again with both nets at least as long as the first number and at most as the second.
pub(super) type Stretch<'a> =
    dyn FnMut(&[Option<Copper>], usize, [f64; 2]) -> Option<([Copper; 2], [f64; 2])> + 'a;

/// Makes the nets of each group as long as they have to be. The nets of a group that cannot meet its
/// limits, and of the pairs in it, lose their copper; `unresolved` says why.
pub(super) fn match_lengths(
    board: &Prepared<'_>,
    pairs: &[[usize; 2]],
    pair_lengths: &mut HashMap<usize, f64>,
    stretch: &mut Stretch<'_>,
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
    let members: BTreeSet<usize> = groups.iter().flatten().copied().collect();
    let in_pairs: BTreeSet<usize> = pairs.iter().flatten().copied().collect();
    for &net in members.difference(&in_pairs) {
        let more = (routes[net].as_ref().filter(|_| unresolved[net].is_none()))
            .map(|copper| to_the_middle(board, routes, net, copper));
        if let (Some(copper), Some(more)) = (&mut routes[net], more) {
            copper.tracks.extend(more);
        }
    }
    let measure = |routes: &[Option<Copper>],
                   unresolved: &[Option<String>],
                   pair_lengths: &HashMap<usize, f64>,
                   net: usize| {
        let copper = routes[net].as_ref().filter(|_| unresolved[net].is_none())?;
        if let Some(&length) = pair_lengths.get(&net) {
            return Some(length);
        }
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
                .map(|&net| measure(routes, unresolved, pair_lengths, net))
                .collect();
            let Some(mut lengths) = lengths else { continue };
            let longest = lengths.iter().copied().fold(0.0, f64::max);
            let least = rule.min_length_nm.map_or(0.0, |n| n as f64);
            let skew = rule.max_skew_nm.map_or(f64::INFINITY, |n| n as f64);
            let lower = least.max(longest - skew);
            let mut order: Vec<usize> =
                (0..members.len()).filter(|&i| lengths[i] < lower).collect();
            order.sort_by(|&a, &b| lengths[a].total_cmp(&lengths[b]));
            // The other half of a pair changes too, also when it is not in the group.
            let halves = pairs
                .iter()
                .filter(|pair| pair.iter().any(|net| members.contains(net)));
            let affected: BTreeSet<usize> =
                members.iter().chain(halves.flatten()).copied().collect();
            let before: Vec<(usize, Option<Copper>, Option<f64>)> = affected
                .into_iter()
                .map(|net| (net, routes[net].clone(), pair_lengths.get(&net).copied()))
                .collect();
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
                if let Some(pair) = pairs.iter().position(|pair| pair.contains(&net)) {
                    if lengths[member] + TOLERANCE_NM >= lower {
                        continue; // The other half took it along.
                    }
                    let nets = pairs[pair];
                    let most = limits[1].min(limit[nets[0]]).min(limit[nets[1]]);
                    let old = nets.map(|net| routes[net].take());
                    let was = nets.map(|net| pair_lengths.get(&net).copied().unwrap_or_default());
                    let Some((copper, long)) = stretch(routes, pair, [lower, most]) else {
                        for (net, copper) in nets.into_iter().zip(old) {
                            routes[net] = copper;
                        }
                        break;
                    };
                    for (index, (net, (old, new))) in nets
                        .into_iter()
                        .zip(old.into_iter().zip(copper))
                        .enumerate()
                    {
                        if changed.iter().all(|(other, ..)| *other != net)
                            && let Some(old) = old
                        {
                            changed.push((net, old, was[index]));
                        }
                        longer.push(net);
                        routes[net] = Some(new);
                        pair_lengths.insert(net, long[index]);
                        if let Some(place) = members.iter().position(|&other| other == net) {
                            lengths[place] = long[index];
                        }
                    }
                    continue;
                }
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
                if let Some(route) = routes[net].as_mut() {
                    route.set_tracks(tracks);
                    route.off_grid = true;
                }
                lengths[member] =
                    measure(routes, unresolved, pair_lengths, net).unwrap_or_default();
            }
            if failure(rule, &lengths).is_none() {
                for group in longer.into_iter().flat_map(|net| &groups_of[net]) {
                    waiting[*group] |= *group != index;
                }
            } else {
                changed.truncate(known);
                for (net, copper, length) in before {
                    routes[net] = copper;
                    if let Some(length) = length {
                        pair_lengths.insert(net, length);
                    }
                }
            }
        }
    }
    let mut tuned: Vec<LengthTuning> = changed
        .into_iter()
        .map(|(net, _, before_nm)| LengthTuning {
            net: request.nets[net].name.clone(),
            before_nm,
            after_nm: measure(routes, unresolved, pair_lengths, net).unwrap_or_default(),
        })
        .collect();

    let mut results: Vec<LengthMatchResult> = Vec::new();
    for (rule, members) in request.length_matches.iter().zip(&groups) {
        let lengths: Vec<Option<f64>> = members
            .iter()
            .map(|&net| measure(routes, unresolved, pair_lengths, net))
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

fn length(points: &[Point]) -> f64 {
    points
        .windows(2)
        .map(|ends| distance_between(ends[0], ends[1]))
        .sum()
}

/// The way of a net from one of its two groups to the other, layer by layer.
struct Way {
    legs: Vec<(usize, Vec<Point>)>,
    /// The ways inside the pads at both ends, and the heights of the vias.
    rest: f64,
    /// The terminals at the first and the last point.
    terminals: [Point; 2],
}

/// The way of a net that is one path between its two groups, up to the terminals.
fn way(request: &Request, net: &Net, copper: &Copper) -> Option<Way> {
    let [from, to] = net.groups.as_slice() else {
        return None;
    };
    let layer_of = |name: &String| request.layers.iter().position(|layer| layer == name);
    let tracks: Vec<(usize, [Point; 2])> = copper
        .tracks
        .iter()
        .map(|track| Some((layer_of(&track.layer)?, [track.start, track.end])))
        .collect::<Option<_>>()?;
    // A via joins what ends at it on all layers.
    let via = |at: Point| copper.vias.iter().any(|via| via.at == at);
    let place = |layer: usize, at: Point| (if via(at) { usize::MAX } else { layer }, at);
    let mut ends: HashMap<(usize, Point), Vec<usize>> = HashMap::new();
    for (index, (layer, both)) in tracks.iter().enumerate() {
        for &at in both {
            ends.entry(place(*layer, at)).or_default().push(index);
        }
    }
    // From an end to the terminal: nothing, or the rest of the way inside the pad.
    let rest = |group: &[Terminal], layer: usize, at: Point| {
        let name = &request.layers[layer];
        let own = group
            .iter()
            .filter(|terminal| terminal.layers.contains(name));
        own.filter(|terminal| {
            terminal.position() == at
                || terminal.pad_id.is_some()
                    && request.obstacles.iter().any(|item| {
                        item.pad_id == terminal.pad_id
                            && item.layer == *name
                            && covers(&item.polygon, at)
                    })
        })
        .map(|terminal| {
            (
                distance_between(terminal.position(), at),
                terminal.position(),
            )
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
    };
    let mut loose: Vec<(usize, Point)> = ends
        .iter()
        .filter(|(_, tracks)| tracks.len() == 1)
        .map(|(&at, _)| at)
        .collect();
    loose.sort_unstable();
    let &[first, last] = loose.as_slice() else {
        return None;
    };
    if first.0 == usize::MAX || last.0 == usize::MAX || ends.values().any(|at| at.len() > 2) {
        return None;
    }
    let both = |from: &[Terminal], to: &[Terminal]| {
        let (a, b) = (rest(from, first.0, first.1)?, rest(to, last.0, last.1)?);
        Some((a.0 + b.0, [a.1, b.1]))
    };
    let (mut rest, terminals) = both(from, to).or_else(|| both(to, from))?;
    let height = |layer: usize| {
        let heights = &request.layer_heights_nm;
        heights.get(layer).copied().unwrap_or_default()
    };
    let (mut at, mut previous, mut steps) = (first, usize::MAX, 0);
    let mut legs: Vec<(usize, Vec<Point>)> = Vec::new();
    while let Some(&index) = ends[&at].iter().find(|&&index| index != previous) {
        let (layer, [start, end]) = tracks[index];
        let next = if start == at.1 { end } else { start };
        match legs.last_mut() {
            Some((same, points)) if *same == layer => points.push(next),
            before => {
                rest += before.map_or(0, |leg| (height(leg.0) - height(layer)).abs()) as f64;
                legs.push((layer, vec![at.1, next]));
            }
        }
        at = place(layer, next);
        previous = index;
        steps += 1;
        if steps > tracks.len() {
            return None;
        }
    }
    (steps == tracks.len()).then_some(Way {
        legs,
        rest,
        terminals,
    })
}

/// The length of a net that is one path between its two groups, up to the terminals.
fn path_length(request: &Request, net: &Net, copper: &Copper) -> Option<f64> {
    let way = way(request, net, copper)?;
    Some(
        way.rest
            + way
                .legs
                .iter()
                .map(|(_, points)| length(points))
                .sum::<f64>(),
    )
}

/// What a net needs to end at its terminals. ECAD tools count no more than the tracks, so a track that ends at the edge
/// of a pad is shorter there.
fn to_the_middle(
    board: &Prepared<'_>,
    routes: &[Option<Copper>],
    index: usize,
    copper: &Copper,
) -> Vec<Track> {
    let request = board.request;
    let net = &request.nets[index];
    let Some(way) = way(request, net, copper) else {
        return Vec::new();
    };
    let (Some((first, start)), Some((last, end))) = (way.legs.first(), way.legs.last()) else {
        return Vec::new();
    };
    let ends = [(*first, start.first()), (*last, end.last())];
    if ends
        .iter()
        .zip(way.terminals)
        .all(|((_, at), to)| *at == Some(&to))
    {
        return Vec::new();
    }
    let mut geometry = board.geometry();
    let others = routes.iter().enumerate();
    add_accepted(
        request,
        &mut geometry,
        others.filter(|(other, _)| *other != index),
    );
    let mut out = Vec::new();
    for ((layer, at), to) in ends.into_iter().zip(way.terminals) {
        let Some(&at) = at.filter(|at| **at != to) else {
            continue;
        };
        let [dx, dy] = [to[0] - at[0], to[1] - at[1]];
        let both = dx.abs().min(dy.abs());
        let diagonal = [both * dx.signum(), both * dy.signum()];
        let corners = [
            [at[0] + diagonal[0], at[1] + diagonal[1]],
            [to[0] - diagonal[0], to[1] - diagonal[1]],
        ];
        let clear = |[a, b]: [Point; 2]| a == b || geometry.track_clear(net, layer, a, b);
        let legs = corners.map(|corner| [[at, corner], [corner, to]]);
        let Some(legs) = legs.into_iter().find(|legs| legs.iter().all(|&l| clear(l))) else {
            continue;
        };
        out.extend(
            legs.into_iter()
                .filter(|[a, b]| a != b)
                .map(|[start, end]| Track {
                    net: net.name.clone(),
                    layer: request.layers[layer].clone(),
                    start,
                    end,
                    width_nm: net.width_nm,
                }),
        );
    }
    out
}

/// The tracks of a net with teeth, so that its length is within the limits.
fn lengthen(
    board: &Prepared<'_>,
    routes: &[Option<Copper>],
    index: usize,
    copper: &Copper,
    [lower, upper]: [f64; 2],
) -> Option<Vec<Track>> {
    let request = board.request;
    let net = &request.nets[index];
    let mut way = way(request, net, copper)?;
    let mut geometry = board.geometry();
    let others = routes
        .iter()
        .enumerate()
        .filter(|(other, _)| *other != index);
    add_accepted(request, &mut geometry, others);
    let now = |way: &Way| {
        let tracks: f64 = way.legs.iter().map(|(_, points)| length(points)).sum();
        way.rest + tracks + net.length_offset_nm as f64
    };
    for (_, points) in &mut way.legs {
        *points = super::coupled::simple(std::mem::take(points));
    }
    let mut missing = (lower + ROOM).min(f64::midpoint(lower, upper)) - now(&way);
    let mut order: Vec<usize> = (0..way.legs.len()).collect();
    order.sort_by(|&a, &b| length(&way.legs[b].1).total_cmp(&length(&way.legs[a].1)));
    for part in order {
        if missing <= 0.0 {
            break;
        }
        let layer = way.legs[part].0;
        let width = net.width_on(&request.layers[layer]);
        let teeth = Teeth {
            pitch: (width + net.clearance_nm.max(3 * width)) as f64,
            most: HIGHEST,
        };
        let others: Vec<Vec<Point>> = way
            .legs
            .iter()
            .enumerate()
            .filter(|(other, leg)| *other != part && leg.0 == layer)
            .map(|(_, leg)| leg.1.clone())
            .collect();
        let space = (width + net.clearance_nm) as f64;
        let via_space = (net.via_diameter_nm + width) as f64 / 2.0 + net.clearance_nm as f64;
        let clear = |line: &[Point], own: [Point; 2], shape: &[Point]| {
            shape.windows(2).all(|ends| {
                let off = |line: &[Point]| {
                    line.windows(2).filter(|other| **other != own).all(|other| {
                        distance_squared(ends[0], ends[1], other[0], other[1]) >= space * space
                    })
                };
                geometry.track_clear(net, layer, ends[0], ends[1])
                    && clear_of_own_copper(request, net, &request.layers[layer], [ends[0], ends[1]])
                    && off(line)
                    && others.iter().all(|line| off(line))
                    && copper.vias.iter().all(|via| {
                        distance_squared(ends[0], ends[1], via.at, via.at) >= via_space * via_space
                    })
            })
        };
        let line = &mut way.legs[part].1;
        missing = meander::lengthen(line, missing, teeth, &clear);
        let height = net.clearance_nm.max(2 * width) as f64;
        missing = meander::bump(line, missing, height, &[1.0, -1.0], &clear);
    }
    for (_, points) in &mut way.legs {
        *points = super::coupled::simple(std::mem::take(points));
    }
    let long = now(&way);
    if long + TOLERANCE_NM < lower || long > upper + TOLERANCE_NM {
        return None;
    }
    let tracks = way.legs.iter().flat_map(|(layer, points)| {
        points.windows(2).map(|ends| Track {
            net: net.name.clone(),
            layer: request.layers[*layer].clone(),
            start: ends[0],
            end: ends[1],
            width_nm: net.width_nm,
        })
    });
    Some(tracks.collect())
}

/// Whether a part of a tooth keeps the clearance to the pads and the other existing copper of its own net. On a pad it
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
