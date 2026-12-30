use std::collections::HashMap;

use crate::geometry::{
    Bounds, Geometry, covers, crosses_boundary, distance_squared, inside, track_segment_legal,
};
use crate::octilinear::{can_follow, is_segment};
use crate::protocol::{
    CornerGuard, Drill, Net, Obstacle, Pass, Point, QualityMetrics, QualityRoute, Request, Track,
    Via,
};
use crate::router::Stop;
use crate::search::{heading, lead_ins};

mod shortcuts;

const MAX_TRACKS: usize = 512;
const MAX_EDITS: usize = 8;
const MAX_PROBES: usize = 64;
const MAX_CHAIN: usize = 8;
const LENGTH_TOLERANCE_NM: f64 = 0.01;

type Joint<'a> = (&'a str, Point);

struct Edit {
    remove_tracks: Vec<usize>,
    remove_vias: Vec<usize>,
    tracks: Vec<Track>,
}

struct Copper<'a> {
    tracks: &'a [Track],
    vias: &'a [Via],
    ends: HashMap<Joint<'a>, Vec<usize>>,
    barrels: HashMap<Point, Vec<usize>>,
}

impl<'a> Copper<'a> {
    fn new(tracks: &'a [Track], vias: &'a [Via]) -> Self {
        let mut ends = HashMap::<_, Vec<_>>::new();
        let mut barrels = HashMap::<_, Vec<_>>::new();
        for (index, track) in tracks.iter().enumerate() {
            for at in [track.start, track.end] {
                ends.entry((track.layer.as_str(), at))
                    .or_default()
                    .push(index);
            }
        }
        for (index, via) in vias.iter().enumerate() {
            barrels.entry(via.at).or_default().push(index);
        }
        Self {
            tracks,
            vias,
            ends,
            barrels,
        }
    }

    fn neighboring_track(&self, layer: &str, at: Point, exclude: usize) -> Option<usize> {
        if self.barrels.contains_key(&at) {
            return None;
        }
        let ends = self.ends.get(&(layer, at))?;
        (ends.len() == 2)
            .then(|| ends.iter().copied().find(|&index| index != exclude))
            .flatten()
    }
}

/// A net with what it has on the board.
struct Native<'a> {
    request: &'a Request,
    net: &'a Net,
    obstacles: Vec<&'a Obstacle>,
    drills: Vec<&'a Drill>,
    guards: Vec<&'a CornerGuard>,
}

impl<'a> Native<'a> {
    fn new(request: &'a Request, net: &'a Net) -> Self {
        let (obstacles, drills) = (request.obstacles.iter(), request.drills.iter());
        let guards = request.corner_guards.iter();
        Self {
            request,
            net,
            obstacles: obstacles.filter(|item| item.net == net.name).collect(),
            drills: drills.filter(|drill| drill.net == net.name).collect(),
            guards: guards.filter(|guard| guard.net == net.name).collect(),
        }
    }

    fn touches_track(&self, track: &Track) -> bool {
        touches_native(
            self,
            Some(&track.layer),
            track.start,
            track.end,
            track.width_nm,
        )
    }
}

/// Looks for simpler copper of a net. `probes` is how many ideas the job may still check. It counts them, so that the
/// result does not depend on how fast the machine is.
pub fn simplify(
    request: &Request,
    net: &Net,
    geometry: &Geometry<'_>,
    tracks: &[Track],
    vias: &[Via],
    stop: &Stop,
    probes: &mut usize,
) -> Option<QualityRoute> {
    if stop.ended()
        || *probes == 0
        || tracks.is_empty()
        || tracks.len() > MAX_TRACKS
        || vias.len() > MAX_TRACKS
        || tracks.iter().any(|track| track.net != net.name)
        || vias.iter().any(|via| via.net != net.name)
    {
        return None;
    }
    let native = Native::new(request, net);
    let mut tracks = tracks.to_vec();
    let mut vias = vias.to_vec();
    let mut changed = false;
    let mut budget = MAX_PROBES.min(*probes);
    *probes -= budget;
    for _ in 0..MAX_EDITS {
        if budget == 0 || stop.ended() {
            break;
        }
        let copper = Copper::new(&tracks, &vias);
        let Some(edit) = pad_tail_prune(&native, &copper, stop).or_else(|| {
            if tracks.len() < 2 && vias.len() < 2 {
                return None;
            }
            // Overlapping shortcuts can cover the same long run. Test its
            // original contacts only once, before spending the probe budget.
            let mut fixed = Vec::with_capacity(tracks.len());
            for track in &tracks {
                if stop.ended() {
                    return None;
                }
                fixed.push(native.touches_track(track));
            }
            let limit = budget;
            let bypasses = (0..tracks.len())
                .flat_map(|index| via_bypasses(&copper, index))
                .filter(|edit| !edit.remove_tracks.iter().any(|&i| fixed[i]));
            let shortcuts =
                std::iter::once_with(|| shortcuts::rank(request, &copper, &fixed, stop, limit));
            bypasses
                .chain(shortcuts.flatten())
                .take(limit)
                .take_while(|_| !stop.ended())
                .find(|edit| {
                    budget -= 1;
                    legal(&native, geometry, &copper, edit)
                })
        }) else {
            break;
        };
        tracks = tracks
            .into_iter()
            .enumerate()
            .filter_map(|(index, track)| (!edit.remove_tracks.contains(&index)).then_some(track))
            .chain(edit.tracks)
            .collect();
        vias = vias
            .into_iter()
            .enumerate()
            .filter_map(|(index, via)| (!edit.remove_vias.contains(&index)).then_some(via))
            .collect();
        changed = true;
    }
    *probes += budget;
    changed.then(|| QualityRoute {
        net: net.name.clone(),
        tracks,
        vias,
    })
}

fn pad_tail_prune(native: &Native<'_>, copper: &Copper<'_>, stop: &Stop) -> Option<Edit> {
    let Native { request, net, .. } = *native;
    if net.pass != Pass::Other {
        return None;
    }
    for (index, track) in copper.tracks.iter().enumerate() {
        for leaf in [track.start, track.end] {
            if stop.ended() {
                return None;
            }
            if copper.ends[&(track.layer.as_str(), leaf)].len() != 1 || !request.on_grid(leaf) {
                continue;
            }
            for obstacle in &native.obstacles {
                if obstacle.layer != track.layer {
                    continue;
                }
                let Some((pad_id, polygon)) =
                    obstacle.pad_id.as_deref().zip(obstacle.contact_polygon())
                else {
                    continue;
                };
                // Deletions have no replacement segment to check against the
                // selected outline. A pad can belong to another panel board.
                if !covers(&obstacle.polygon, leaf)
                    || !covers(&request.outline, leaf)
                    || request.cutouts.iter().any(|hole| covers(hole, leaf))
                {
                    continue;
                }
                let mut tail = vec![index];
                let mut root = other_end(track, leaf);
                let mut best = None;
                while request.on_grid(root) && covers(&obstacle.polygon, root) {
                    let Some(keep) = next_track(copper, track, &tail, root) else {
                        break;
                    };
                    let retained = &copper.tracks[keep];
                    let radius = (retained.width_nm + 1) / 2;
                    // A retained endpoint completely inside the pad has its own
                    // copper connection even after all of the tail is removed.
                    if covers(polygon, root)
                        && !crosses_boundary(root, root, polygon, radius)
                        && track_segment_legal(
                            request,
                            &net.name,
                            &retained.layer,
                            retained.start,
                            retained.end,
                        )
                        && !tail_has_other_attachment(native, copper, &tail, keep, pad_id)
                    {
                        best = Some(tail.clone());
                    }
                    tail.push(keep);
                    root = other_end(retained, root);
                }
                if let Some(remove_tracks) = best {
                    return Some(Edit {
                        remove_tracks,
                        remove_vias: Vec::new(),
                        tracks: Vec::new(),
                    });
                }
            }
        }
    }
    None
}

fn tail_has_other_attachment(
    native: &Native<'_>,
    copper: &Copper<'_>,
    tail: &[usize],
    retained: usize,
    pad_id: &str,
) -> bool {
    tail.iter().any(|&removed| {
        let track = &copper.tracks[removed];
        touches_other_native(
            native,
            Some(&track.layer),
            track.start,
            track.end,
            track.width_nm,
            Some(pad_id),
        ) || copper
            .vias
            .iter()
            .any(|via| disk_contact(track, via.at, via.diameter_nm))
            || copper.tracks.iter().enumerate().any(|(peer, other)| {
                peer != retained
                    && !tail.contains(&peer)
                    && other.layer == track.layer
                    && contact(track, other)
            })
    })
}

fn other_end(track: &Track, at: Point) -> Point {
    if track.start == at {
        track.end
    } else {
        track.start
    }
}

fn track_between(template: &Track, layer: &str, a: Point, b: Point) -> Track {
    Track {
        net: template.net.clone(),
        layer: layer.to_owned(),
        start: a,
        end: b,
        width_nm: template.width_nm,
    }
}

fn next_track(copper: &Copper<'_>, first: &Track, chain: &[usize], at: Point) -> Option<usize> {
    if chain.len() >= MAX_CHAIN {
        return None;
    }
    let index = copper.neighboring_track(&first.layer, at, *chain.last()?)?;
    (copper.tracks[index].width_nm == first.width_nm && !chain.contains(&index)).then_some(index)
}

fn via_bypasses(copper: &Copper<'_>, index: usize) -> Vec<Edit> {
    let bridge = &copper.tracks[index];
    [(bridge.start, bridge.end), (bridge.end, bridge.start)]
        .into_iter()
        .filter_map(|(start, end)| via_bypass(copper, index, start, end))
        .flatten()
        .collect()
}

fn via_bypass(
    copper: &Copper<'_>,
    index: usize,
    start: Point,
    mut end: Point,
) -> Option<Vec<Edit>> {
    let bridge = &copper.tracks[index];
    let a = *copper.barrels.get(&start)?.first()?;
    let mut chain = vec![index];
    while let Some(next) = next_track(copper, bridge, &chain, end) {
        chain.push(next);
        end = other_end(&copper.tracks[next], end);
    }
    let b = *copper.barrels.get(&end)?.first()?;
    if a >= b {
        return None;
    }
    let continuation = |at, excluded| {
        if copper.barrels.get(&at)?.len() != 1 {
            return None;
        }
        let mut attached = copper
            .ends
            .iter()
            .filter(|((_, point), _)| *point == at)
            .flat_map(|(_, ends)| ends.iter().copied())
            .filter(|&other| other != excluded);
        let only = attached.next()?;
        attached.next().is_none().then_some(&copper.tracks[only])
    };
    let left = continuation(start, index)?;
    let right = continuation(end, *chain.last()?)?;
    (left.layer == right.layer
        && left.layer != bridge.layer
        && left.width_nm == bridge.width_nm
        && right.width_nm == bridge.width_nm)
        .then(|| {
            lead_ins(start, end)
                .into_iter()
                .map(|path| Edit {
                    remove_tracks: chain.clone(),
                    remove_vias: vec![a, b],
                    tracks: path
                        .windows(2)
                        .map(|ends| track_between(bridge, &left.layer, ends[0], ends[1]))
                        .collect(),
                })
                .collect()
        })
}

pub fn measure(tracks: &[Track], vias: &[Via]) -> QualityMetrics {
    let copper = Copper::new(tracks, vias);
    let bends = copper
        .ends
        .iter()
        .filter(|&((_, at), connected)| {
            let [first, second] = connected.as_slice() else {
                return false;
            };
            if copper.barrels.contains_key(at) {
                return false;
            }
            let first = &tracks[*first];
            let second = &tracks[*second];
            heading(other_end(first, *at), *at) != heading(*at, other_end(second, *at))
        })
        .count();
    QualityMetrics {
        tracks: tracks.len(),
        vias: vias.len(),
        bends,
        length_nm: tracks.iter().map(track_length).sum(),
    }
}

fn track_length(track: &Track) -> f64 {
    segment_length(track.start, track.end)
}

fn segment_length(a: Point, b: Point) -> f64 {
    ((a[0] - b[0]) as f64).hypot((a[1] - b[1]) as f64)
}

fn contact(a: &Track, b: &Track) -> bool {
    distance_squared(a.start, a.end, b.start, b.end)
        <= ((a.width_nm + b.width_nm) as f64 / 2.0).powi(2)
}

fn disk_contact(track: &Track, center: Point, diameter: i64) -> bool {
    distance_squared(track.start, track.end, center, center)
        <= ((track.width_nm + diameter) as f64 / 2.0).powi(2)
}

fn shared_endpoint(a: &Track, b: &Track) -> Option<Point> {
    [a.start, a.end]
        .into_iter()
        .find(|point| *point == b.start || *point == b.end)
}

fn valid_join(at: Point, a: &Track, b: &Track) -> bool {
    can_follow(heading(other_end(a, at), at), heading(at, other_end(b, at)))
}

fn touches_native(
    native: &Native<'_>,
    layer: Option<&str>,
    a: Point,
    b: Point,
    diameter: i64,
) -> bool {
    touches_other_native(native, layer, a, b, diameter, None)
}

fn touches_other_native(
    native: &Native<'_>,
    layer: Option<&str>,
    a: Point,
    b: Point,
    diameter: i64,
    pad: Option<&str>,
) -> bool {
    let radius = (diameter + 1) / 2;
    let relevant = |item_layer: &str| layer.is_none_or(|layer| layer == item_layer);
    native.net.groups.iter().flatten().any(|port| {
        (port.via_only || pad.is_none() || port.pad_id.as_deref() != pad)
            && (port.via_only || port.layers.iter().any(|layer| relevant(layer)))
            && distance_squared(a, b, port.position(), port.position()) <= (radius as f64).powi(2)
    }) || native.obstacles.iter().any(|obstacle| {
        relevant(&obstacle.layer)
            && (pad.is_none() || obstacle.pad_id.as_deref() != pad)
            && (inside(a, &obstacle.polygon)
                || inside(b, &obstacle.polygon)
                || crosses_boundary(a, b, &obstacle.polygon, radius)
                || obstacle.contact_polygon().is_some_and(|polygon| {
                    inside(a, polygon)
                        || inside(b, polygon)
                        || crosses_boundary(a, b, polygon, radius)
                })
                || obstacle.straight_track.as_ref().is_some_and(|track| {
                    distance_squared(a, b, track.start, track.end)
                        <= ((diameter + track.width_nm) as f64 / 2.0).powi(2)
                }))
    }) || native.drills.iter().any(|drill| {
        distance_squared(a, b, drill.at, drill.at)
            <= ((diameter + drill.diameter_nm) as f64 / 2.0).powi(2)
    }) || native.guards.iter().any(|guard| {
        relevant(&guard.layer)
            && distance_squared(a, b, guard.at, guard.at) <= (radius as f64).powi(2)
    })
}

fn legal(native: &Native<'_>, geometry: &Geometry<'_>, copper: &Copper<'_>, edit: &Edit) -> bool {
    let Native { request, net, .. } = *native;
    let length_before: f64 = edit
        .remove_tracks
        .iter()
        .map(|&index| track_length(&copper.tracks[index]))
        .sum();
    let length_after: f64 = edit.tracks.iter().map(track_length).sum();
    // The price of the layers. Without prices all are 0.
    let layers = &request.costs.layers;
    let price = |track: &Track| {
        track_length(track) * layers.get(&track.layer).map_or(0.0, |&price| price.into())
    };
    let price_before: f64 = (edit.remove_tracks.iter())
        .map(|&index| price(&copper.tracks[index]))
        .sum();
    if edit.tracks.iter().map(price).sum::<f64>() > price_before + LENGTH_TOLERANCE_NM {
        return false;
    }
    let shorter = length_after < length_before - LENGTH_TOLERANCE_NM;
    if length_after > length_before + LENGTH_TOLERANCE_NM
        || edit.tracks.len() > edit.remove_tracks.len()
    {
        return false;
    }
    let removed_tracks: Vec<_> = edit
        .remove_tracks
        .iter()
        .map(|&index| &copper.tracks[index])
        .collect();
    if edit.tracks.iter().any(|track| native.touches_track(track)) {
        return false;
    }
    for &index in &edit.remove_vias {
        let via = &copper.vias[index];
        if touches_native(native, None, via.at, via.at, via.diameter_nm)
            || copper.tracks.iter().any(|track| {
                disk_contact(track, via.at, via.diameter_nm)
                    && via.at != track.start
                    && via.at != track.end
            })
            || copper.vias.iter().enumerate().any(|(peer, other)| {
                index != peer
                    && distance_squared(via.at, via.at, other.at, other.at)
                        <= ((via.diameter_nm + other.diameter_nm) as f64 / 2.0).powi(2)
            })
        {
            return false;
        }
    }
    for trace in &edit.tracks {
        let Some(layer) = request.layers.iter().position(|name| *name == trace.layer) else {
            return false;
        };
        if !request.routing_layers.contains(&trace.layer)
            || net
                .allowed_layers
                .as_ref()
                .is_some_and(|layers| !layers.contains(&trace.layer))
            || !is_segment(trace.start, trace.end)
            || [trace.start, trace.end]
                .into_iter()
                .any(|point| !request.on_grid(point))
            || request.refill_risks.iter().any(|risk| {
                let [xmin, ymin, xmax, ymax] = risk.bounds;
                risk.layer == trace.layer
                    && (risk.nets.is_empty() || risk.nets.contains(&net.name))
                    && Bounds::between(trace.start, trace.end)
                        .grow((trace.width_nm + 1) / 2)
                        .intersects(Bounds::between([xmin, ymin], [xmax, ymax]))
            })
        {
            return false;
        }
        let precise_net = (trace.width_nm != net.width_nm).then(|| Net {
            width_nm: trace.width_nm,
            ..net.clone()
        });
        if !geometry.track_clear(
            precise_net.as_ref().unwrap_or(net),
            layer,
            trace.start,
            trace.end,
        ) {
            return false;
        }
    }

    let peers = copper
        .tracks
        .iter()
        .enumerate()
        .filter_map(|(index, track)| (!edit.remove_tracks.contains(&index)).then_some(track));
    for peer in peers {
        let before: Vec<_> = removed_tracks
            .iter()
            .filter(|track| track.layer == peer.layer && contact(track, peer))
            .collect();
        let after: Vec<_> = edit
            .tracks
            .iter()
            .filter(|track| track.layer == peer.layer && contact(track, peer))
            .collect();
        if before.is_empty() && after.is_empty() {
            continue;
        }
        // A removed barrel now joins its unchanged lead directly at the same endpoint.
        let old_via = edit
            .remove_vias
            .iter()
            .map(|&index| copper.vias[index].at)
            .find(|at| *at == peer.start || *at == peer.end);
        let before_at = match before.as_slice() {
            [] => old_via,
            [track] => shared_endpoint(track, peer),
            _ => return false,
        };
        if let [track] = after.as_slice()
            && let Some(at) = shared_endpoint(track, peer)
            && before_at == Some(at)
            && valid_join(at, track, peer)
        {
            continue;
        }
        return false;
    }
    for (index, via) in copper.vias.iter().enumerate() {
        if edit.remove_vias.contains(&index) {
            continue;
        }
        let joints = |tracks: &[&Track]| {
            tracks
                .iter()
                .filter(|track| disk_contact(track, via.at, via.diameter_nm))
                .map(|track| (&track.layer, via.at == track.start || via.at == track.end))
                .map(|(layer, deliberate)| {
                    (
                        request.layers.iter().position(|name| name == layer),
                        deliberate,
                    )
                })
                .collect::<Vec<_>>()
        };
        let before = joints(&removed_tracks);
        let after = joints(&edit.tracks.iter().collect::<Vec<_>>());
        if before != after || before.iter().any(|(_, deliberate)| !deliberate) {
            return false;
        }
    }
    let edited_tracks: Vec<_> = copper
        .tracks
        .iter()
        .enumerate()
        .filter_map(|(index, track)| (!edit.remove_tracks.contains(&index)).then_some(track))
        .chain(&edit.tracks)
        .cloned()
        .collect();
    let edited_vias: Vec<_> = copper
        .vias
        .iter()
        .enumerate()
        .filter_map(|(index, via)| (!edit.remove_vias.contains(&index)).then_some(via))
        .cloned()
        .collect();
    let before = measure(copper.tracks, copper.vias);
    let after = measure(&edited_tracks, &edited_vias);
    after.bends <= before.bends
        && (after.bends < before.bends
            || shorter
            || after.tracks < before.tracks
            || after.vias < before.vias)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn simplify(
        request: &Request,
        net: &Net,
        geometry: &Geometry<'_>,
        tracks: &[Track],
        vias: &[Via],
    ) -> Option<QualityRoute> {
        super::simplify(
            request,
            net,
            geometry,
            tracks,
            vias,
            &Stop::default(),
            &mut 1000,
        )
    }

    fn request() -> Request {
        serde_json::from_value(json!({
            "version": 1, "backend": "cpu", "grid_nm": 100_000,
            "layers": ["F.Cu", "B.Cu"], "routing_layers": ["F.Cu", "B.Cu"],
            "outline": [[0,0], [10_000_000,0], [10_000_000,10_000_000], [0,10_000_000]],
            "nets": [{
                "name": "signal", "pass": "other", "width_nm": 100_000,
                "clearance_nm": 100_000, "via_diameter_nm": 300_000, "via_drill_nm": 150_000,
                "groups": [[{"x_nm": 1_000_000, "y_nm": 2_000_000, "layers": ["F.Cu"]}],
                           [{"x_nm": 8_000_000, "y_nm": 2_000_000, "layers": ["F.Cu"]}]]
            }]
        }))
        .unwrap()
    }

    fn point(x: i64, y: i64) -> Point {
        [x * 1_000_000, y * 1_000_000]
    }

    fn segment(layer: &str, a: Point, b: Point) -> Track {
        Track {
            net: "signal".to_owned(),
            layer: layer.to_owned(),
            start: a,
            end: b,
            width_nm: 100_000,
        }
    }

    fn jog() -> Vec<Track> {
        [
            point(1, 2),
            point(2, 2),
            point(3, 3),
            point(5, 3),
            point(6, 2),
            point(8, 2),
        ]
        .windows(2)
        .map(|xy| segment("F.Cu", xy[0], xy[1]))
        .collect()
    }

    fn via(at: Point) -> Via {
        Via {
            net: "signal".to_owned(),
            at,
            diameter_nm: 300_000,
            drill_nm: 150_000,
        }
    }

    #[test]
    fn removes_a_double_bend_without_altering_pad_escapes() {
        let board = request();
        let tracks = jog();
        let alternative =
            simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).unwrap();
        assert_eq!(
            alternative.tracks,
            vec![
                tracks[0].clone(),
                tracks[4].clone(),
                segment("F.Cu", point(2, 2), point(6, 2))
            ]
        );
        assert_eq!(alternative.vias, []);
    }

    #[test]
    fn spends_one_probe_on_the_whole_zigzag_before_local_fixes() {
        let board = request();
        let mut path = vec![point(1, 2)];
        for i in 0..12 {
            let height = if matches!(i % 4, 1 | 2) { 400_000 } else { 0 };
            path.push([2_000_000 + i * 400_000, 2_000_000 + height]);
        }
        path.push(point(8, 2));
        let mut tracks: Vec<_> = path
            .windows(2)
            .map(|p| segment("F.Cu", p[0], p[1]))
            .collect();
        // Track storage order and orientation need not follow the path.
        tracks.swap(2, 9);
        for track in tracks.iter_mut().step_by(2) {
            std::mem::swap(&mut track.start, &mut track.end);
        }
        let mut budget = 1;
        let result = super::simplify(
            &board,
            &board.nets[0],
            &Geometry::new(&board),
            &tracks,
            &[],
            &Stop::default(),
            &mut budget,
        )
        .unwrap();
        assert_eq!(budget, 0);
        assert_eq!(measure(&tracks, &[]).bends, 12);
        let after = measure(&result.tracks, &result.vias);
        assert_eq!((after.bends, after.tracks), (0, 3));
        assert!((after.length_nm - 7_000_000.0).abs() < LENGTH_TOLERANCE_NM);
    }

    #[test]
    fn tightens_a_detour_only_as_far_as_the_clearance_allows() {
        let mut board = request();
        board.grid_nm = 1_000_000;
        board.track_grid_nm = Some([250_000, 500_000]);
        let tracks = jog();
        let blocked = |height| Obstacle {
            net: "fixed".to_owned(),
            layer: "F.Cu".to_owned(),
            polygon: vec![
                [3_500_000, 1_000_000],
                [4_500_000, 1_000_000],
                [4_500_000, height],
                [3_500_000, height],
            ],
            ..Obstacle::default()
        };
        board.obstacles.push(blocked(2_350_000));
        let result =
            simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).unwrap();
        let after = measure(&result.tracks, &result.vias);
        assert_eq!(after.bends, 4);
        assert!(after.length_nm < measure(&tracks, &[]).length_nm);
        assert!(
            result
                .tracks
                .iter()
                .any(|track| track.start[1] == 2_500_000 && track.end[1] == 2_500_000)
        );

        board.obstacles[0] = blocked(2_850_000);
        assert!(simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).is_none());
    }

    #[test]
    fn keeps_the_required_detour_and_flattens_the_next_one() {
        let mut board = request();
        board.outline = vec![point(0, 0), point(16, 0), point(16, 6), point(0, 6)];
        board.nets[0].groups[1][0].x_nm = 14_000_000;
        let mut tracks = jog();
        tracks.extend(jog().into_iter().skip(1).map(|mut track| {
            track.start[0] += 6_000_000;
            track.end[0] += 6_000_000;
            track
        }));
        for (x, bottom, top) in [(4_000_000, 0, 2_850_000), (7_000_000, 2_150_000, 6_000_000)] {
            board.obstacles.push(Obstacle {
                net: "fixed".to_owned(),
                layer: "F.Cu".to_owned(),
                polygon: vec![
                    [x - 100_000, bottom],
                    [x + 100_000, bottom],
                    [x + 100_000, top],
                    [x - 100_000, top],
                ],
                ..Obstacle::default()
            });
        }
        let result =
            simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).unwrap();
        assert_eq!(measure(&result.tracks, &result.vias).bends, 4);
        assert!(result.tracks.contains(&tracks[2]));
        assert!(!result.tracks.contains(&tracks[6]));
    }

    #[test]
    fn removes_a_through_via_pair_only_when_the_direct_layer_clears() {
        let mut board = request();
        let tracks = vec![
            segment("F.Cu", point(1, 2), point(3, 2)),
            segment("B.Cu", point(3, 2), point(6, 2)),
            segment("F.Cu", point(6, 2), point(8, 2)),
        ];
        let vias = vec![via(point(3, 2)), via(point(6, 2))];
        let alternative = simplify(
            &board,
            &board.nets[0],
            &Geometry::new(&board),
            &tracks,
            &vias,
        )
        .unwrap();
        assert_eq!(
            alternative.tracks.last(),
            Some(&segment("F.Cu", point(3, 2), point(6, 2)))
        );
        assert_eq!(alternative.vias, []);
        board.obstacles.push(
            serde_json::from_value(json!({
                "layer": "F.Cu", "net": "fixed", "clearance_nm": 100_000,
                "polygon": [point(4, 1), point(5, 1), point(5, 3), point(4, 3)]
            }))
            .unwrap(),
        );
        assert!(
            simplify(
                &board,
                &board.nets[0],
                &Geometry::new(&board),
                &tracks,
                &vias
            )
            .is_none()
        );
    }

    #[test]
    fn leaves_tees_and_ambiguous_native_junctions_alone() {
        let mut board = request();
        let mut tracks = jog();
        tracks.push(segment("F.Cu", point(3, 3), point(3, 4)));
        assert!(simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).is_none());
        tracks = jog();
        board.obstacles.push(
            serde_json::from_value(json!({
                "layer": "F.Cu", "net": "signal",
                "polygon": [point(3, 3), point(4, 3), point(4, 4), point(3, 4)]
            }))
            .unwrap(),
        );
        assert!(simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).is_none());
    }

    #[test]
    fn preserves_a_midspan_tee_and_intermediate_layer_via_contact() {
        let mut board = request();
        let mut tracks = jog();
        tracks.push(segment("F.Cu", point(4, 3), point(4, 4)));
        assert!(simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).is_none());

        board.layers.insert(1, "In1.Cu".to_owned());
        let tracks = vec![
            segment("F.Cu", point(1, 2), point(3, 2)),
            segment("B.Cu", point(3, 2), point(6, 2)),
            segment("F.Cu", point(6, 2), point(8, 2)),
            segment("In1.Cu", point(3, 1), point(3, 3)),
        ];
        let vias = vec![via(point(3, 2)), via(point(6, 2))];
        assert!(
            simplify(
                &board,
                &board.nets[0],
                &Geometry::new(&board),
                &tracks,
                &vias
            )
            .is_none()
        );
    }

    #[test]
    fn removes_a_via_pair_around_a_multi_segment_excursion() {
        let board = request();
        let mut tracks = jog();
        tracks[1..4]
            .iter_mut()
            .for_each(|track| track.layer = "B.Cu".to_owned());
        let vias = vec![via(point(2, 2)), via(point(6, 2))];
        let candidate = simplify(
            &board,
            &board.nets[0],
            &Geometry::new(&board),
            &tracks,
            &vias,
        )
        .unwrap();
        let before = measure(&tracks, &vias);
        let after = measure(&candidate.tracks, &candidate.vias);
        assert_eq!((after.tracks, after.vias, after.bends), (3, 0, 0));
        assert!(after.length_nm < before.length_nm);
    }

    fn development_pad_tail() -> (Request, Vec<Track>) {
        let at = [21_900_000, 47_100_000];
        let rounded_rectangle = |adjustment: i64| {
            let mut contour = Vec::new();
            for (index, (x, y)) in [
                (600_000, 600_000),
                (-600_000, 600_000),
                (-600_000, -600_000),
                (600_000, -600_000),
            ]
            .into_iter()
            .enumerate()
            {
                for corner in 0..=16 {
                    let angle =
                        (index as f64 + f64::from(corner) / 16.0) * std::f64::consts::FRAC_PI_2;
                    let radius = (600_000 + adjustment) as f64;
                    contour.push([
                        at[0] + x + (angle.cos() * radius).round() as i64,
                        at[1] + y + (angle.sin() * radius).round() as i64,
                    ]);
                }
            }
            contour
        };
        let mut board = request();
        board.outline = vec![point(0, 0), point(110, 0), point(110, 110), point(0, 110)];
        board.nets[0].groups = serde_json::from_value(json!([
            [{"x_nm": at[0], "y_nm": at[1], "layers": ["F.Cu"], "pad_id": "dev-pad"}],
            [{"x_nm": 83_100_000, "y_nm": 92_700_000, "layers": ["F.Cu"]}]
        ]))
        .unwrap();
        board.obstacles.push(
            serde_json::from_value(json!({
                "layer": "F.Cu", "net": "signal", "pad_id": "dev-pad",
                "polygon": rounded_rectangle(2_000), "pad_contact": rounded_rectangle(-2),
            }))
            .unwrap(),
        );
        let tracks = [
            [83_200_000, 92_800_000],
            [38_400_000, 48_000_000],
            [22_400_000, 48_000_000],
            [22_300_000, 48_100_000],
            [22_300_000, 48_200_000],
            [22_400_000, 48_300_000],
            [22_500_000, 48_300_000],
            [22_600_000, 48_200_000],
        ]
        .windows(2)
        .map(|xy| Track {
            width_nm: 300_000,
            ..segment("F.Cu", xy[0], xy[1])
        })
        .collect();
        (board, tracks)
    }

    #[test]
    fn trims_the_redundant_development_board_pad_tail() {
        let (board, tracks) = development_pad_tail();
        let result =
            simplify(&board, &board.nets[0], &Geometry::new(&board), &tracks, &[]).unwrap();
        assert_eq!(result.tracks, tracks[..2]);
        let before = measure(&tracks, &[]);
        let after = measure(&result.tracks, &result.vias);
        assert_eq!(before.bends - after.bends, 5);
        assert!((before.length_nm - after.length_nm - 624_264.07).abs() < 0.1);
    }

    #[test]
    fn preserves_a_pad_tail_with_another_pad_or_midspan_branch() {
        let (mut board, mut tracks) = development_pad_tail();
        tracks.push(Track {
            width_nm: 300_000,
            ..segment("F.Cu", [22_200_000, 47_900_000], [22_500_000, 48_200_000])
        });
        assert!(
            pad_tail_prune(
                &Native::new(&board, &board.nets[0]),
                &Copper::new(&tracks, &[]),
                &Stop::default()
            )
            .is_none()
        );
        tracks.pop();
        let second_pad = [
            [22_550_000, 48_150_000],
            [22_650_000, 48_150_000],
            [22_650_000, 48_250_000],
            [22_550_000, 48_250_000],
        ];
        board.obstacles.push(
            serde_json::from_value(json!({
                "layer": "F.Cu", "net": "signal", "pad_id": "second-pad",
                "polygon": second_pad, "pad_contact": second_pad,
            }))
            .unwrap(),
        );
        assert!(
            pad_tail_prune(
                &Native::new(&board, &board.nets[0]),
                &Copper::new(&tracks, &[]),
                &Stop::default()
            )
            .is_none()
        );
    }
}
