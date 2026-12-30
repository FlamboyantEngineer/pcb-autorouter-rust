//! Through connections between two filled ground layers. Place them last so
//! neither a reroute nor a shorter alternative can strand a row of vias.

use std::collections::{BTreeMap, BTreeSet};

use crate::geometry::{Boundary, Geometry};
use crate::router::Stop;
use crate::{
    GroundViaReport, GroundViaRule, GroundViaStatus, Net, Point, Reply, Request, Via, ViaFence,
};

const MAX_SITES: usize = 32_768;
const MAX_CHECKS: usize = 500_000;
const SEARCH_STEPS: i64 = 32;

pub(crate) fn finish(request: &Request, reply: &mut Reply, stop: &Stop) {
    let members: BTreeSet<_> = reply
        .differential_pairs
        .iter()
        .flat_map(|pair| [&pair.positive_net, &pair.negative_net])
        .collect();
    let signals: Vec<_> = reply
        .vias
        .iter()
        .filter(|via| members.contains(&via.net))
        .map(|via| (via.net.clone(), via.at))
        .collect();
    let rule = request
        .ground_vias
        .as_ref()
        .expect("stitching was requested");
    let planes = rule.reference_layers.each_ref().map(|layer| {
        request
            .obstacles
            .iter()
            .filter(|item| item.zone && item.net == rule.net && &item.layer == layer)
            .map(|item| Boundary::new(&item.polygon))
            .collect::<Vec<_>>()
    });
    let coverage = reference(&planes, Boundary::inside);
    let (vias, reports) = place(request, &signals, Some(reply), coverage.as_ref(), stop);
    reply.vias.extend(vias);
    reply.ground_vias = reports;
}

/// Index the original polygons on a checked board. Passing them through a
/// request would turn each plane and all its holes into one very long ring.
pub(crate) fn reference<T>(
    planes: &[Vec<T>; 2],
    contains: fn(&T, Point) -> bool,
) -> Option<impl Fn(Point) -> bool + '_> {
    planes
        .iter()
        .all(|plane| !plane.is_empty())
        .then_some(move |at| {
            planes
                .iter()
                .all(|plane| plane.iter().any(|area| contains(area, at)))
        })
}

struct Stitcher<'a, F> {
    request: &'a Request,
    rule: &'a GroundViaRule,
    ground: &'a Net,
    coverage: Option<&'a F>,
    geometry: Geometry<'a>,
    max_gap: i64,
    lands: BTreeMap<Point, i64>,
    vias: Vec<Via>,
    reports: Vec<GroundViaReport>,
    checks: usize,
    stop: &'a Stop,
}

/// A checked board already includes the final routes as obstacles. A plain
/// job needs both the proposed and the original tracks in the clearance index.
pub(crate) fn place<F: Fn(Point) -> bool>(
    request: &Request,
    signals: &[(String, Point)],
    reply: Option<&Reply>,
    coverage: Option<&F>,
    stop: &Stop,
) -> (Vec<Via>, Vec<GroundViaReport>) {
    let rule = request
        .ground_vias
        .as_ref()
        .expect("stitching was requested");
    let nets: BTreeMap<_, _> = request
        .nets
        .iter()
        .map(|net| (net.name.as_str(), net))
        .collect();
    let ground = Net {
        name: rule.net.clone(),
        clearance_nm: rule.clearance_nm.max(
            nets.get(rule.net.as_str())
                .map_or(0, |net| net.clearance_nm),
        ),
        via_diameter_nm: rule.diameter_nm,
        via_drill_nm: rule.drill_nm,
        ..Net::default()
    };
    let mut geometry = Geometry::new(request);
    let mut lands: BTreeMap<_, _> = request
        .drills
        .iter()
        .filter(|drill| drill.net == rule.net && drill.reusable)
        .filter_map(|drill| Some((drill.at, drill.land_diameter_nm?)))
        .collect();
    let mut fenced = Vec::new();
    for item in &request.obstacles {
        if !item.zone
            && let Some(track) = &item.straight_track
            && let Some(&fence) = rule.fences.get(&item.net)
        {
            fenced.push((&item.net, track.start, track.end, track.width_nm, fence));
        }
    }
    if let Some(reply) = reply {
        let alternatives: BTreeSet<_> = reply
            .quality_routes
            .iter()
            .map(|route| &route.net)
            .collect();
        let original = reply
            .tracks
            .iter()
            .map(|t| (t, !alternatives.contains(&t.net)));
        let improved = reply
            .quality_routes
            .iter()
            .flat_map(|route| &route.tracks)
            .map(|t| (t, true));
        for (track, chosen) in original.chain(improved) {
            geometry.add_net(nets[track.net.as_str()], std::slice::from_ref(track), &[]);
            if chosen && let Some(&fence) = rule.fences.get(&track.net) {
                fenced.push((&track.net, track.start, track.end, track.width_nm, fence));
            }
        }
        for via in &reply.vias {
            geometry.add_net(nets[via.net.as_str()], &[], std::slice::from_ref(via));
            if via.net == rule.net {
                lands.insert(via.at, via.diameter_nm);
            }
        }
    }
    let mut stitch = Stitcher {
        request,
        rule,
        ground: &ground,
        coverage,
        geometry,
        max_gap: rule.fences.values().map(|f| f.gap_nm).max().unwrap_or(0),
        lands,
        vias: Vec::new(),
        reports: Vec::new(),
        checks: 0,
        stop,
    };
    if let Some(radius) = rule.pair_max_distance_nm {
        for (name, at) in signals {
            if !stitch.site(name, *at, None, radius) {
                return (stitch.vias, stitch.reports);
            }
        }
    }
    for (name, a, b, width, fence) in fenced {
        if !stitch.fence(name, a, b, width, fence) {
            break;
        }
    }
    (stitch.vias, stitch.reports)
}

/// The signed normal keeps a snapped site on its requested side and at
/// least the requested edge gap away, including along diagonal tracks.
#[derive(Clone, Copy)]
struct Target {
    at: Point,
    normal: [f64; 2],
    offset: f64,
    origin: [f64; 2],
}

impl Target {
    fn accepts(self, at: Point) -> bool {
        let [x, y] = at.map(|n| n as f64);
        (x - self.origin[0]) * self.normal[0] + (y - self.origin[1]) * self.normal[1] >= self.offset
    }
}

impl<F: Fn(Point) -> bool> Stitcher<'_, F> {
    fn fence(&mut self, name: &str, a: Point, b: Point, width: i64, fence: ViaFence) -> bool {
        let [dx, dy] = [0, 1].map(|i| (b[i] - a[i]) as f64);
        let length = dx.hypot(dy);
        let intervals = (length / fence.pitch_nm as f64).ceil() as u64;
        let offset = (width + self.rule.diameter_nm) as f64 / 2.0 + fence.gap_nm as f64;
        let [px, py] = self.pitch();
        let radius = (fence.pitch_nm / 3).min(px.max(py) * 2);
        for i in 0..=intervals {
            let fraction = i as f64 / intervals as f64;
            let origin = [a[0] as f64 + dx * fraction, a[1] as f64 + dy * fraction];
            for side in [-1.0, 1.0] {
                let normal = [-side * dy / length, side * dx / length];
                let at = [0, 1].map(|axis| (origin[axis] + offset * normal[axis]).round() as i64);
                let target = Target {
                    at,
                    normal,
                    offset,
                    origin,
                };
                if !self.site(name, origin.map(|v| v.round() as i64), Some(target), radius) {
                    return false;
                }
            }
        }
        true
    }

    fn pitch(&self) -> Point {
        self.request
            .via_grid_nm
            .unwrap_or([self.request.grid_nm; 2])
    }

    fn covered(&self, at: Point, diameter: i64) -> bool {
        self.coverage.is_some_and(|covers| covers(at))
            && self
                .geometry
                .clears_fences(at, diameter, self.rule, self.max_gap)
    }

    fn site(&mut self, name: &str, signal: Point, target: Option<Target>, radius: i64) -> bool {
        let fence_at = target.map(|t| t.at);
        let (status, ground_at) = if self.reports.len() >= MAX_SITES || self.stop.ended() {
            (GroundViaStatus::Stopped, None)
        } else if self.coverage.is_none() {
            (GroundViaStatus::MissingReference, None)
        } else {
            self.find(fence_at.unwrap_or(signal), target, radius)
        };
        self.reports.push(GroundViaReport {
            signal_net: name.to_owned(),
            signal_at: signal,
            fence_at,
            ground_at,
            status,
        });
        status != GroundViaStatus::Stopped
    }

    fn find(
        &mut self,
        centre: Point,
        target: Option<Target>,
        radius: i64,
    ) -> (GroundViaStatus, Option<Point>) {
        let distance = |at: Point| {
            let [x, y] = [0, 1].map(|i| i128::from(at[i] - centre[i]));
            x * x + y * y
        };
        let fits =
            |at| distance(at) <= i128::from(radius).pow(2) && target.is_none_or(|t| t.accepts(at));
        let nearby = self
            .geometry
            .reusable_near(&self.rule.net, centre, radius)
            .filter(|&at| {
                if !fits(at) {
                    return false;
                }
                if self.rule.fences.is_empty() {
                    return self.covered(at, self.rule.diameter_nm);
                }
                self.lands
                    .get(&at)
                    .is_some_and(|&d| d <= crate::validate::MAX_SIZE && self.covered(at, d))
            })
            .min_by_key(|&at| (distance(at), at));
        if let Some(at) = nearby {
            return (GroundViaStatus::Reused, Some(at));
        }
        // Large radii on a fine grid use a coarser subset of legal via sites.
        let pitch = self.pitch();
        let base = [0, 1].map(|i| {
            let origin = self.request.grid_origin_nm[i];
            origin + (centre[i] - origin + pitch[i] / 2).div_euclid(pitch[i]) * pitch[i]
        });
        let [sx, sy] = pitch.map(|step| {
            let cells = (radius + step - 1) / step;
            ((cells + SEARCH_STEPS - 1) / SEARCH_STEPS).max(1) * step
        });
        let mut sites = Vec::new();
        let extent = |step| (radius + step - 1) / step;
        for x in -extent(sx)..=extent(sx) {
            for y in -extent(sy)..=extent(sy) {
                let at = [base[0] + x * sx, base[1] + y * sy];
                if fits(at) {
                    sites.push((distance(at), at));
                }
            }
        }
        sites.sort_unstable();
        for (_, at) in sites {
            if self.checks >= MAX_CHECKS || self.stop.ended() {
                return (GroundViaStatus::Stopped, None);
            }
            self.checks += 1;
            if self
                .geometry
                .fresh_via_clear(self.ground, at, false, |_| self.ground)
                && self.covered(at, self.rule.diameter_nm)
            {
                let via = Via {
                    net: self.rule.net.clone(),
                    at,
                    diameter_nm: self.rule.diameter_nm,
                    drill_nm: self.rule.drill_nm,
                };
                self.geometry
                    .add_net(self.ground, &[], std::slice::from_ref(&via));
                self.lands.insert(at, via.diameter_nm);
                self.vias.push(via);
                return (GroundViaStatus::Placed, Some(at));
            }
        }
        (GroundViaStatus::NoSite, None)
    }
}
