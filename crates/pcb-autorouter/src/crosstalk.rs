//! Same-layer spacing and the length over which two tracks run close together.
//!
//! Set [`Request::track_spacing_nm`] before routing to keep tracks apart.
//! [`Request::crosstalk`] measures geometry after routing. It does not estimate a voltage.

use std::collections::{BTreeMap, HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::geometry::nearly_parallel;
use crate::{Blocks, MovementPosition, Point, Reply, Request, Track};

/// Where to find a segment in the job or its reply. Indices start at zero.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum TrackSource {
    /// Index in [`Request::obstacles`], after applying any move in the reply.
    Existing(usize),
    /// Index in [`Reply::tracks`].
    Routed(usize),
    /// An alternative that will replace a net's original copper.
    Simplified {
        /// Index in [`Reply::quality_routes`].
        route: usize,
        /// Index in [`crate::QualityRoute::tracks`].
        track: usize,
    },
}

/// One pair of segments that run close together on the same layer.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct Exposure {
    /// Layer shared by both segments.
    pub layer: String,
    /// The two nets in the same order as [`Self::tracks`].
    pub nets: [String; 2],
    /// Both segments, in source order.
    pub tracks: [TrackSource; 2],
    /// Smallest edge gap along the common run. Zero when the copper overlaps.
    pub gap_nm: f64,
    /// Length of the common projection that is closer than the requested gap.
    pub parallel_nm: f64,
}

#[derive(Clone, Copy)]
pub(crate) struct Segment<'a> {
    source: TrackSource,
    pub(crate) net: &'a str,
    pub(crate) start: Point,
    pub(crate) end: Point,
    pub(crate) width: i64,
}

impl<'a> Segment<'a> {
    fn routed(source: TrackSource, track: &'a Track) -> Self {
        Self {
            source,
            net: &track.net,
            start: track.start,
            end: track.end,
            width: track.width_nm,
        }
    }

    fn low(self, axis: usize) -> i64 {
        self.start[axis]
            .min(self.end[axis])
            .saturating_sub(self.width / 2 + self.width % 2)
    }

    fn high(self, axis: usize) -> i64 {
        self.start[axis]
            .max(self.end[axis])
            .saturating_add(self.width / 2 + self.width % 2)
    }
}

impl Request {
    pub(crate) fn partner_nets(&self) -> HashMap<&str, &str> {
        self.differential_pairs
            .iter()
            .flat_map(|pair| {
                let a = pair.positive_net.as_str();
                let b = pair.negative_net.as_str();
                [(a, b), (b, a)]
            })
            .collect()
    }

    /// Finds segments of different nets within five degrees of parallel, in either direction.
    /// Compares the existing straight tracks and the final proposed tracks, including shifts
    /// and [`Reply::quality_routes`]. The two nets in a differential pair are exempt from each other.
    ///
    /// Each run must have positive projected length of at least `min_parallel_nm` and an edge gap
    /// strictly below `gap_nm`. A nonpositive gap gives an empty report. A negative minimum
    /// counts as zero. The result is ordered by layer and segment source.
    pub fn crosstalk(&self, reply: &Reply, gap_nm: i64, min_parallel_nm: i64) -> Vec<Exposure> {
        if gap_nm <= 0 {
            return Vec::new();
        }
        let partners = self.partner_nets();
        let mut exposures = Vec::new();
        for (layer, mut tracks) in segments(self, reply) {
            // Sweep across the short dimension of a bus, so distant parallel
            // lanes fall outside the window before any trigonometry is needed.
            let extents = [0, 1].map(|i| {
                tracks
                    .iter()
                    .map(|t| u128::from(t.start[i].abs_diff(t.end[i])))
                    .sum::<u128>()
            });
            let axis = usize::from(extents[0] > extents[1]);
            let other = 1 - axis;
            tracks.sort_unstable_by_key(|t| (t.low(axis), t.source));
            for (i, &a) in tracks.iter().enumerate() {
                for &b in &tracks[i + 1..] {
                    if b.low(axis) >= a.high(axis).saturating_add(gap_nm) {
                        break;
                    }
                    if a.net == b.net
                        || partners.get(a.net) == Some(&b.net)
                        || b.low(other) >= a.high(other).saturating_add(gap_nm)
                        || a.low(other) >= b.high(other).saturating_add(gap_nm)
                        || !nearly_parallel(a.start, a.end, b.start, b.end)
                    {
                        continue;
                    }
                    let (a, b) = if a.source < b.source { (a, b) } else { (b, a) };
                    if let Some((gap, parallel_nm)) = run(a, b, gap_nm)
                        && parallel_nm >= min_parallel_nm as f64
                    {
                        exposures.push(Exposure {
                            layer: layer.to_owned(),
                            nets: [a.net.to_owned(), b.net.to_owned()],
                            tracks: [a.source, b.source],
                            gap_nm: gap,
                            parallel_nm,
                        });
                    }
                }
            }
        }
        exposures.sort_unstable_by(|a, b| a.layer.cmp(&b.layer).then(a.tracks.cmp(&b.tracks)));
        exposures
    }
}

/// The tracks of the finished board, by layer.
pub(crate) fn segments<'a>(
    request: &'a Request,
    reply: &'a Reply,
) -> BTreeMap<&'a str, Vec<Segment<'a>>> {
    let moves: HashMap<_, _> = reply
        .moves
        .iter()
        .map(|edit| (edit.id.as_str(), edit.after))
        .collect();
    let mut layers = BTreeMap::<&str, Vec<_>>::new();
    for (index, item) in request.obstacles.iter().enumerate() {
        let Some(track) = &item.straight_track else {
            continue;
        };
        if item.net.is_empty() || item.zone || item.blocks != Blocks::All {
            continue;
        }
        let (start, end) = match item.item_id.as_deref().and_then(|id| moves.get(id)) {
            Some(&MovementPosition::Track { start, end }) => (start, end),
            _ => (track.start, track.end),
        };
        layers.entry(&item.layer).or_default().push(Segment {
            source: TrackSource::Existing(index),
            net: &item.net,
            start,
            end,
            width: track.width_nm,
        });
    }
    let mut replaced = HashSet::new();
    for (route, alternative) in reply.quality_routes.iter().enumerate() {
        replaced.insert(alternative.net.as_str());
        for (track, item) in alternative.tracks.iter().enumerate() {
            let source = TrackSource::Simplified { route, track };
            layers
                .entry(&item.layer)
                .or_default()
                .push(Segment::routed(source, item));
        }
    }
    for (index, track) in reply.tracks.iter().enumerate() {
        if !replaced.contains(track.net.as_str()) {
            let source = TrackSource::Routed(index);
            layers
                .entry(&track.layer)
                .or_default()
                .push(Segment::routed(source, track));
        }
    }
    layers
}

fn unit(x: f64, y: f64) -> [f64; 2] {
    let length = x.hypot(y);
    [x / length, y / length]
}

/// The part of two segments that lies side by side, on the line halfway between their directions. The distance across
/// that line changes evenly along it.
#[derive(Clone, Copy)]
pub(crate) struct Beside {
    origin: Point,
    direction: [f64; 2],
    /// How far the first segment leaves the line for each nanometre along it.
    slope: f64,
    /// Where the run within reach begins and how far it extends.
    start: f64,
    pub(crate) length: f64,
    /// Distance between the middles there, with a sign for the side.
    apart: [f64; 2],
}

impl Beside {
    /// Clips the common projection to where the centre lines are less than `limit` apart.
    pub(crate) fn new([a0, a1]: [Point; 2], [b0, b1]: [Point; 2], limit: f64) -> Option<Self> {
        if a0 == a1 || b0 == b1 {
            return None;
        }
        let delta = |from: Point, to: Point| [0, 1].map(|i| to[i] as f64 - from[i] as f64);
        let direction = |from, to| {
            let [x, y] = delta(from, to);
            unit(x, y)
        };
        let [ax, ay] = direction(a0, a1);
        let [bx, by] = direction(b0, b1);
        let sign = (ax * bx + ay * by).signum();
        let [dx, dy] = unit(ax + sign * bx, ay + sign * by);
        let project = |point| {
            let [x, y] = delta(a0, point);
            [x * dx + y * dy, y * dx - x * dy]
        };
        let [end, rise] = project(a1);
        let [x0, y0] = project(b0);
        let [x1, y1] = project(b1);
        let left = 0.0_f64.max(x0.min(x1));
        let right = end.min(x0.max(x1));
        if right <= left {
            return None;
        }
        let separation = |x| y0 + (y1 - y0) * (x - x0) / (x1 - x0) - rise * x / end;
        let [first, last] = [left, right].map(separation);
        let (low, high) = (first.min(last), first.max(last));
        if low >= limit || high <= -limit {
            return None;
        }
        // A slant can enter or leave reach anywhere along the projection, on either side.
        let apart = [first, last].map(|distance| distance.clamp(-limit, limit));
        let (start, fraction) = if high > low {
            let enter = (apart[0] - first) / (last - first);
            let fraction = (high.min(limit) - low.max(-limit)) / (high - low);
            (left + (right - left) * enter, fraction)
        } else {
            (left, 1.0)
        };
        Some(Self {
            origin: a0,
            direction: [dx, dy],
            slope: rise / end,
            start,
            length: (right - left) * fraction,
            apart,
        })
    }

    /// A change of sign means that the centres meet somewhere in the run.
    pub(crate) fn gap([first, last]: [f64; 2], radii: f64) -> f64 {
        (first.min(last).max(-first.max(last)) - radii).max(0.0)
    }

    /// The point between both middles at this part of the length, from 0 to 1.
    pub(crate) fn middle(&self, part: f64) -> Point {
        let along = self.start + part * self.length;
        let across = self.slope * along + self.separation(part) / 2.0;
        let [dx, dy] = self.direction;
        [
            self.origin[0] + (along * dx - across * dy).round() as i64,
            self.origin[1] + (along * dy + across * dx).round() as i64,
        ]
    }

    /// Distance between the middles at this part of the length.
    pub(crate) fn separation(&self, part: f64) -> f64 {
        self.apart[0] + part * (self.apart[1] - self.apart[0])
    }
}

/// Project onto the angle bisector so exchanging the two segments gives the
/// same overlap. The signed distance across that axis varies linearly, so we
/// can clip the overlap to the requested spacing even for a slight taper.
fn run(a: Segment<'_>, b: Segment<'_>, gap_nm: i64) -> Option<(f64, f64)> {
    let radii = f64::midpoint(a.width as f64, b.width as f64);
    let limit = radii + gap_nm as f64;
    let beside = Beside::new([a.start, a.end], [b.start, b.end], limit)?;
    Some((Beside::gap(beside.apart, radii), beside.length))
}
