//! Rank by the change to the whole trace, including turns at the two joins.

use super::{
    Copper, Edit, LENGTH_TOLERANCE_NM, MAX_CHAIN, Point, Request, Stop, Track, can_follow, heading,
    lead_ins, other_end, segment_length, track_between,
};
use crate::geometry::cross;
use crate::octilinear::{DIRECTIONS, NO_HEADING};

pub(super) fn rank(
    request: &Request,
    copper: &Copper<'_>,
    fixed: &[bool],
    stop: &Stop,
    limit: usize,
) -> Vec<Edit> {
    let next = |index: usize, at| {
        let track = &copper.tracks[index];
        let peer = copper.neighboring_track(&track.layer, at, index)?;
        (!fixed[peer] && track.width_nm == copper.tracks[peer].width_nm).then_some(peer)
    };
    let mut best = Vec::new();
    let mut chain = Vec::new();
    let mut points = Vec::new();
    for (index, track) in copper.tracks.iter().enumerate() {
        if fixed[index] {
            continue;
        }
        for start in [track.start, track.end] {
            if next(index, start).is_some() {
                continue;
            }
            // Walk from a fixed end. A closed loop has no such end.
            chain.clear();
            chain.push(index);
            points.clear();
            points.push(start);
            let mut last = index;
            let mut at = start;
            loop {
                at = other_end(&copper.tracks[last], at);
                points.push(at);
                let Some(peer) = next(last, at) else { break };
                last = peer;
                chain.push(last);
            }
            if index >= last {
                continue;
            }
            // Try the whole run even when a long staircase exceeds the local window.
            for i in 0..chain.len() - 1 {
                if stop.ended() {
                    return Vec::new();
                }
                let local = i + 2..=chain.len().min(i + MAX_CHAIN);
                let whole = (i == 0 && chain.len() > MAX_CHAIN).then_some(chain.len());
                for j in local.chain(whole) {
                    let span = Span::new(copper, &chain[i..j], &points[i..=j]);
                    span.propose(request, &mut best, limit);
                }
            }
        }
    }
    best.into_iter().map(|(_, edit)| edit).collect()
}

// Bends saved, length saved in hundredths of a nanometre, then tracks saved.
type Gain = (usize, i64, usize);

struct Span<'a> {
    track: &'a Track,
    indices: &'a [usize],
    points: &'a [Point],
    incoming: usize,
    outgoing: usize,
}

impl<'a> Span<'a> {
    fn new(copper: &'a Copper<'_>, indices: &'a [usize], points: &'a [Point]) -> Self {
        let track = &copper.tracks[indices[0]];
        let peer = |at, index| {
            copper
                .neighboring_track(&track.layer, at, index)
                .map(|i| other_end(&copper.tracks[i], at))
        };
        let last = indices.len();
        let (a, b) = (points[0], points[last]);
        Self {
            track,
            indices,
            points,
            incoming: peer(a, indices[0]).map_or(NO_HEADING, |p| heading(p, a)),
            outgoing: peer(b, indices[last - 1]).map_or(NO_HEADING, |p| heading(b, p)),
        }
    }

    fn bends(&self, path: &[Point]) -> Option<usize> {
        let mut previous = self.incoming;
        let mut bends = 0;
        for edge in path.windows(2) {
            let direction = heading(edge[0], edge[1]);
            if !can_follow(previous, direction) {
                return None;
            }
            bends += usize::from(previous != NO_HEADING && previous != direction);
            previous = direction;
        }
        can_follow(self.outgoing, previous).then_some(
            bends + usize::from(self.outgoing != NO_HEADING && self.outgoing != previous),
        )
    }

    fn propose(&self, request: &Request, best: &mut Vec<(Gain, Edit)>, limit: usize) {
        let count = self.indices.len();
        let (a, b) = (self.points[0], self.points[count]);
        let Some(bends) = self.bends(self.points) else {
            return;
        };
        if a == b {
            return;
        }
        let length = |path: &[Point]| {
            path.windows(2)
                .map(|e| segment_length(e[0], e[1]))
                .sum::<f64>()
        };
        let before = length(self.points);
        let mut offer = |path: &[Point]| {
            let Some(after) = self.bends(path) else {
                return;
            };
            let saved = before - length(path);
            let fewer = count + 1 - path.len();
            if after > bends
                || saved < -LENGTH_TOLERANCE_NM
                || (after == bends && saved <= LENGTH_TOLERANCE_NM && fewer == 0)
                || !path.iter().all(|&p| request.on_grid(p))
            {
                return;
            }
            let gain = (
                bends - after,
                (saved / LENGTH_TOLERANCE_NM).round() as i64,
                fewer,
            );
            // Keep only as many as can reach the exact clearance checks. Equal
            // gains stay in traversal order, independent of the hash tables.
            let slot = best.partition_point(|(old, _)| *old >= gain);
            if slot < limit {
                let edit = Edit {
                    remove_tracks: self.indices.to_vec(),
                    remove_vias: Vec::new(),
                    tracks: path
                        .windows(2)
                        .map(|p| track_between(self.track, &self.track.layer, p[0], p[1]))
                        .collect(),
                };
                best.insert(slot, (gain, edit));
                best.truncate(limit);
            }
        };
        for path in lead_ins(a, b) {
            offer(&path);
            if count >= 3 && bends >= 2 {
                two_turns(
                    request,
                    self.points,
                    path[1],
                    before - length(&path),
                    &mut offer,
                );
            }
        }
    }
}

fn advance(p: Point, direction: Point, steps: i64) -> Point {
    [p[0] + steps * direction[0], p[1] + steps * direction[1]]
}

fn two_turns(
    request: &Request,
    points: &[Point],
    corner: Point,
    excess: f64,
    offer: &mut impl FnMut(&[Point]),
) {
    let a = points[0];
    let b = points[points.len() - 1];
    let steps = |p: Point, q: Point| (p[0] - q[0]).abs().max((p[1] - q[1]).abs());
    let direction = |i: usize| [i64::from(DIRECTIONS[i].0), i64::from(DIRECTIONS[i].1)];
    let h = heading(a, corner);
    let middle = direction(h);
    let side = direction(if corner == b {
        (h + 1) % 8
    } else {
        heading(corner, b)
    });
    let [px, py] = request.track_pitch();
    let pitch = match side {
        [0, _] => py,
        [_, 0] => px,
        _ => request.diagonal_pitch(),
    };
    let offset = steps(corner, b);
    if offset > pitch {
        // Split the side leg between the two ends. Every position of the
        // parallel middle leg has the same minimum octilinear length.
        let mut splits = Vec::new();
        let mut slide = |t| {
            if t > 0 && t < offset && !splits.contains(&t) {
                splits.push(t);
                offer(&[a, advance(a, side, t), advance(b, side, t - offset), b]);
            }
        };
        let cells = offset / pitch;
        slide(cells / 2 * pitch);
        // Adjacent grid directions have determinant +1 or -1. Project
        // existing corners along the middle leg to reuse narrow clear lanes.
        let sign = cross([0, 0], middle, side);
        let interior = &points[1..points.len() - 1];
        for &p in interior.iter().step_by(interior.len().div_ceil(MAX_CHAIN)) {
            slide((cross(a, advance(a, middle, 1), p) * sign) as i64);
        }
        for part in [2, 6, 1, 3, 5, 7] {
            slide(cells * part / 8 * pitch);
        }
    }
    if excess <= LENGTH_TOLERANCE_NM {
        return;
    }
    // A blocked chord can still be approached by a shallower detour.
    // The two neighbouring unit directions add up to one diagonal step
    // or two axial steps, so the shortened middle leg remains parallel.
    let factor = if middle.contains(&0) { 2 } else { 1 };
    let opposite = [factor * middle[0] - side[0], factor * middle[1] - side[1]];
    let extra = 2.0 * segment_length([0, 0], side) - factor as f64 * segment_length([0, 0], middle);
    let max =
        ((steps(a, corner) - 1) / factor).min(((excess + LENGTH_TOLERANCE_NM) / extra) as i64);
    let step = request.diagonal_pitch();
    let cells = max / step;
    let mut previous = 0;
    for part in 1..=8 {
        let t = ((cells * part + 7) / 8) * step;
        if t != previous {
            offer(&[a, advance(a, side, offset + t), advance(b, opposite, -t), b]);
            offer(&[a, advance(a, opposite, t), advance(b, side, -offset - t), b]);
            previous = t;
        }
    }
}
