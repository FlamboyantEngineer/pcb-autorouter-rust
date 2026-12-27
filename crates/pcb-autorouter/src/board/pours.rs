//! Makes ground planes and copper pours, and fills them.

use std::collections::{BTreeMap, BTreeSet};

use ecad_model::Point as ModelPoint;
use ecad_model::board::{self as model, Board, NetId, Zone};
use ecad_model::geometry::Contour;
use ecad_model::layer::Layer;
use serde::{Deserialize, Serialize};

use super::areas::{Area, ROUNDING};
use super::shapes::{self, point, ring};
use super::{BoardError, BoardOptions, NetKind, Planner, is_pour};
use crate::error::Error;
use crate::geometry::Bounds;
use crate::protocol::{Obstacle, Point, Polygon};

/// A pour is a teardrop of a pad that is not this many times smaller.
const TEARDROP: u128 = 3;

/// How pours are filled.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct PourRules {
    /// How pads of the net are connected. `None`: the pour covers them. Vias are always covered.
    pub thermal: Option<Thermal>,
    /// Copper that is narrower than this is left out, in nanometres.
    pub min_width: i64,
    /// Keep parts of a pour that nothing of its net touches.
    pub keep_islands: bool,
}

impl Default for PourRules {
    /// Thermal reliefs, no copper narrower than 0.2 mm, no islands.
    fn default() -> Self {
        Self {
            thermal: Some(Thermal::default()),
            min_width: 200_000,
            keep_islands: false,
        }
    }
}

/// What a host wants for one pour. `None` takes the value that the zone has in [`Zone::settings`], or else that of
/// [`BoardOptions::pours`].
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct PourSettings {
    /// Its distance to copper of other nets, in nanometres. The larger one of this and those of the two nets counts.
    pub clearance: Option<i64>,
    /// See [`PourRules::min_width`].
    pub min_width: Option<i64>,
    /// How pads of its net are connected.
    pub pads: Option<PadJoin>,
    /// See [`PourRules::keep_islands`].
    pub keep_islands: Option<bool>,
}

/// How a pour is connected with the pads of its net.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum PadJoin {
    /// It covers them.
    Solid,
    /// With a gap and bridges.
    Thermal(Thermal),
}

/// A gap around a pad with up to four bridges, so that the pad can be soldered.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct Thermal {
    /// Width of the gap, in nanometres.
    pub gap: i64,
    /// Width of a bridge.
    pub spoke: i64,
}

impl Default for Thermal {
    /// A gap of 0.25 mm with bridges of 0.25 mm.
    fn default() -> Self {
        Self {
            gap: 250_000,
            spoke: 250_000,
        }
    }
}

/// A ground plane or another area of copper to make.
#[derive(Clone, Debug, PartialEq)]
pub struct Pour {
    /// Its layer.
    pub layer: Layer,
    /// Its net. Several nets share the area: each gets the part that is nearest to the centre of its pads.
    pub nets: Vec<NetId>,
    /// Where it goes. `None`: the whole board.
    pub area: Option<Contour>,
    /// Where pours overlap, the one with the higher number wins, and then the one that came first.
    pub priority: i32,
}

impl Pour {
    /// A plane of one net over the whole board.
    pub fn plane(layer: Layer, net: NetId) -> Self {
        Self {
            layer,
            nets: vec![net],
            area: None,
            priority: 0,
        }
    }
}

/// Usual planes for a board. With four or more copper layers: ground on the second one from the top, and the
/// supplies on the second one from the bottom. With fewer: ground on the outer layers.
///
/// A layer that has a pour already gets none, nor does an inner one with tracks. The ground is the ground net
/// with the most pads. What a net is comes from its name, or from [`BoardOptions::kinds`].
pub fn suggest_pours(board: &Board, options: &BoardOptions) -> Vec<Pour> {
    let kinds = options.net_kinds(board);
    let mut pads: BTreeMap<NetId, usize> = BTreeMap::new();
    for net in board.pads.iter().filter_map(|pad| pad.net) {
        *pads.entry(net).or_default() += 1;
    }
    pads.retain(|_, count| *count > 1);
    let is = |net: NetId, kind| kinds.get(net) == Some(&kind);
    let ground: Vec<NetId> = pads
        .iter()
        .filter(|&(&net, _)| is(net, NetKind::Ground))
        .max_by_key(|&(&net, &count)| (count, std::cmp::Reverse(net)))
        .map(|(&net, _)| net)
        .into_iter()
        .collect();
    let supplies: Vec<NetId> = pads
        .into_keys()
        .filter(|&net| is(net, NetKind::Supply))
        .collect();
    let layers = board.copper_layers();
    let rows = match layers.as_slice() {
        [_, second, .., last, _] => vec![(*second, ground), (*last, supplies)],
        [top, .., bottom] => vec![(*top, ground.clone()), (*bottom, ground)],
        _ => Vec::new(),
    };
    let taken = |layer: Layer| {
        board.negative_planes.contains(&layer)
            || board
                .zones
                .iter()
                .any(|zone| zone.layer == layer && is_pour(zone))
            || layer.side().is_none() && board.tracks.iter().any(|track| track.layer == layer)
    };
    rows.into_iter()
        .filter(|(layer, nets)| !nets.is_empty() && !taken(*layer))
        .map(|(layer, nets)| Pour {
            layer,
            nets,
            area: None,
            priority: 0,
        })
        .collect()
}

/// Adds pours to a board, without a fill. [`fill_pours`] fills them.
///
/// The whole board is the area in all its outlines, or without an outline the box of its copper.
/// A pour stays [`edge_clearance`](BoardOptions::edge_clearance) away from the board edge, and out of the pours
/// that the layer has with the same or a higher priority.
///
/// # Errors
///
/// [`Error::Board`] when an outline is no area, when a layer or net does not exist, when a
/// net of a shared pour has no pads or the same centre as another, or when nothing is left of the area. The board
/// is not changed then.
pub fn add_pours(board: &mut Board, pours: &[Pour], options: &BoardOptions) -> Result<(), Error> {
    let before = board.zones.len();
    for pour in pours {
        match zones(board, pour, options) {
            Ok(zones) => board.zones.extend(zones),
            Err(error) => {
                board.zones.truncate(before);
                return Err(error);
            }
        }
    }
    Ok(())
}

fn zones(board: &Board, pour: &Pour, options: &BoardOptions) -> Result<Vec<Zone>, Error> {
    let mut planner = Planner::new(board, options);
    if !planner.layers.contains(&pour.layer) || planner.is_negative(pour.layer) {
        let layer = pour.layer;
        return Err(BoardError::PourLayer { layer }.into());
    }
    if pour.nets.is_empty() || pour.nets.iter().any(|&net| net >= board.nets.len()) {
        return Err(BoardError::PourNet.into());
    }
    let area = (pour.area.as_ref()).map(|area| Area::union([ring(area).as_slice()]));
    let mut free = match area {
        // There is no edge to stay in.
        Some(area) if board.outlines.is_empty() => area,
        Some(area) => planner.inside()?.within(&area),
        None => {
            if board.outlines.is_empty() {
                planner.copper();
            }
            planner.inside()?
        }
    };
    let others = board
        .zones
        .iter()
        .filter(|zone| zone.layer == pour.layer && is_pour(zone) && zone.priority >= pour.priority);
    for zone in others {
        free = free.minus(&drawn(zone));
    }
    let gap = pour
        .nets
        .iter()
        .map(|&net| planner.rules(net).clearance)
        .max()
        .unwrap_or_default();
    let mut zones = Vec::new();
    for (net, area) in split(board, &pour.nets, &free, gap)? {
        let parts = area.model();
        if parts.is_empty() {
            let (net, layer) = (board.nets[net].name.clone(), pour.layer);
            return Err(BoardError::PourArea { net, layer }.into());
        }
        zones.extend(parts.into_iter().map(|part| Zone {
            settings: None,
            layer: pour.layer,
            net: Some(net),
            outline: part.outline,
            holes: part.holes,
            fill: Vec::new(),
            priority: pour.priority,
            keepout: None,
            component: None,
            name: None,
            id: None,
        }));
    }
    Ok(zones)
}

/// Gives each net the part of an area that is nearer to the centre of its pads than to those of the others.
fn split(
    board: &Board,
    nets: &[NetId],
    free: &Area,
    gap: i64,
) -> Result<Vec<(NetId, Area)>, Error> {
    if let [net] = nets {
        return Ok(vec![(*net, free.clone())]);
    }
    let mut centers: Vec<(NetId, [f64; 2])> = Vec::new();
    for &net in nets {
        let pads: BTreeSet<Point> = board
            .pads
            .iter()
            .filter(|pad| pad.net == Some(net))
            .map(|pad| point(pad.position))
            .collect();
        let sum = pads.iter().fold([0.0; 2], |sum, at| {
            [sum[0] + at[0] as f64, sum[1] + at[1] as f64]
        });
        let mean = sum.map(|n| (n / pads.len() as f64).round());
        let mut choices: Vec<[f64; 2]> = pads.iter().map(|at| at.map(|n| n as f64)).collect();
        choices.sort_by(|a, b| away(*a, mean).total_cmp(&away(*b, mean)));
        // Two nets with one centre: the second takes its pad beside it.
        let center = std::iter::once(mean).chain(choices).find(|at| {
            !pads.is_empty() && centers.iter().all(|(_, other)| away(*at, *other) > 1.0)
        });
        let Some(center) = center else {
            let net = board.nets[net].name.clone();
            return Err(BoardError::PourPads { net }.into());
        };
        centers.push((net, center));
    }
    let bounds = board.outlines.iter().fold(0.0f64, |reach, outline| {
        let bounds = outline.bbox();
        reach.max(ModelPoint::distance(bounds.min, bounds.max))
    });
    let far = 4.0 * bounds;
    Ok(centers
        .iter()
        .map(|&(net, [x, y])| {
            let mut area = free.clone();
            for &(other, [u, v]) in &centers {
                if other == net {
                    continue;
                }
                let length = away([x, y], [u, v]);
                let (dx, dy) = ((u - x) / length, (v - y) / length);
                // The side of the middle line that faces away from the other centre.
                let from = length / 2.0 - gap as f64 / 2.0;
                let corner = |along: f64, across: f64| {
                    [
                        (x + dx * along - dy * across).round() as i64,
                        (y + dy * along + dx * across).round() as i64,
                    ]
                };
                let side = [
                    corner(from, -far),
                    corner(from, far),
                    corner(-far, far),
                    corner(-far, -far),
                ];
                area = area.within(&Area::union([side.as_slice()]));
            }
            (net, area)
        })
        .collect())
}

fn away(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Fills all pours of a board anew, around the pads, tracks, vias, holes, drawings and keep-outs on it.
///
/// A board can have several outlines, as a panel has: pours stay inside each. One without an outline has no edge
/// to keep from.
///
/// Clearances are those of the nets in [`BoardOptions`]. The rest comes for each pour from
/// [`BoardOptions::zone_pours`], or else from its [`Zone::settings`], or else from [`BoardOptions::pours`]. Fixed
/// areas, whose one fill is their outline, and the zones of parts stay as they are.
///
/// # Errors
///
/// [`Error::Board`] when an outline is no area, or reaches more than 2 m from the origin.
pub fn fill_pours(board: &mut Board, options: &BoardOptions) -> Result<(), Error> {
    let mut order: Vec<usize> = (0..board.zones.len())
        .filter(|&index| is_pour(&board.zones[index]))
        .collect();
    order.sort_by_key(|&index| std::cmp::Reverse(board.zones[index].priority));
    if order.is_empty() {
        return Ok(());
    }
    let mut planner = Planner::new(board, options);
    planner.copper();
    let rules = std::iter::once(&options.rules)
        .chain(options.class_rules.values())
        .chain(options.net_rules.values());
    let own = order
        .iter()
        .map(|&index| ZoneRules::of(options, index, &board.zones[index]));
    let gap = own.fold(0, |gap, own| {
        gap.max(own.clearance)
            .max(own.relief(true).map_or(0, |relief| relief.gap))
    });
    let obstacles = &planner.request.obstacles;
    let theirs = obstacles.iter().map(|item| item.clearance_nm);
    let widest = rules.map(|rules| rules.clearance).chain(theirs);
    let reach = widest.fold(gap, i64::max) + 2 * ROUNDING;
    let filler = Filler {
        inside: planner.inside()?,
        bounds: obstacles
            .iter()
            .map(|item| Bounds::polygon(&item.polygon))
            .collect(),
        reach,
        planner: &planner,
    };
    let mut out = Vec::new();
    let mut fills = filler.fill_all(&order, &out);
    let mut islands = filler.islands(&fills);
    if !islands.is_empty() {
        // What was beside them can be larger now.
        out = islands;
        fills = filler.fill_all(&order, &out);
        islands = filler.islands(&fills);
    }
    for (index, area) in &mut fills {
        for (_, island) in islands.iter().filter(|(zone, _)| zone == index) {
            *area = area.minus(island);
        }
    }
    let fills: Vec<_> = fills
        .into_iter()
        .map(|(index, area)| (index, area.model()))
        .collect();
    for (index, mut fill) in fills {
        let zone = &mut board.zones[index];
        if let [only] = fill.as_mut_slice()
            && only.outline == zone.outline
            && only.holes == zone.holes
        {
            // A fill that is the outline means a fixed area. The same ring from another corner does not.
            let mut points = only.outline.flatten(1.0);
            points.dedup();
            points.rotate_left(1);
            only.outline = Contour::from_points(&points);
        }
        zone.fill = fill;
    }
    Ok(())
}

/// How one pour is filled.
pub(super) struct ZoneRules {
    /// The clearance that it has of its own, or 0.
    pub clearance: i64,
    pub min_width: i64,
    pads: model::PadJoin,
    islands: model::Islands,
}

impl ZoneRules {
    /// Each value is that of the options for this pour, else that of the zone, else that of the options for all pours.
    pub fn of(options: &BoardOptions, index: usize, zone: &Zone) -> Self {
        let wanted = options.zone_pours.get(&index).cloned().unwrap_or_default();
        let stated = zone.settings.clone().unwrap_or_default();
        let all = &options.pours;
        let relief = |thermal: Thermal| {
            model::PadJoin::Thermal(model::Thermal {
                gap: thermal.gap,
                spoke: thermal.spoke,
            })
        };
        let wanted_pads = wanted.pads.map(|pads| match pads {
            PadJoin::Solid => model::PadJoin::Solid,
            PadJoin::Thermal(thermal) => relief(thermal),
        });
        let islands = |keep| {
            if keep {
                model::Islands::Keep
            } else {
                model::Islands::Remove
            }
        };
        Self {
            clearance: wanted.clearance.or(stated.clearance).unwrap_or_default(),
            min_width: wanted
                .min_width
                .or(stated.min_width)
                .unwrap_or(all.min_width),
            pads: wanted_pads
                .or(stated.pads)
                .unwrap_or_else(|| all.thermal.map_or(model::PadJoin::Solid, relief)),
            islands: (wanted.keep_islands.map(islands))
                .or(stated.islands)
                .unwrap_or_else(|| islands(all.keep_islands)),
        }
    }

    /// Whether pads of its net are kept away like other copper.
    pub fn is_apart(&self) -> bool {
        self.pads == model::PadJoin::Apart
    }

    /// The gap and the bridges of a pad, with a plated hole or without. `None`: it is covered.
    fn relief(&self, plated: bool) -> Option<model::Thermal> {
        match self.pads {
            model::PadJoin::Thermal(thermal) => Some(thermal),
            model::PadJoin::ThermalHoles(thermal) if plated => Some(thermal),
            _ => None,
        }
    }

    fn keeps_all_islands(&self) -> bool {
        self.islands == model::Islands::Keep
    }

    /// Whether a part stays that nothing of the net reaches.
    fn keeps(&self, part: &Area) -> bool {
        match self.islands {
            model::Islands::Keep => true,
            model::Islands::RemoveBelow { area } => part.size() >= area as f64,
            _ => false,
        }
    }
}

/// The area of a zone before anything is kept out of it.
fn drawn(zone: &Zone) -> Area {
    Area::polygon(&ecad_model::geometry::Polygon {
        outline: zone.outline.clone(),
        holes: zone.holes.clone(),
    })
}

fn pad_index(item: &Obstacle) -> Option<usize> {
    item.item_id.as_deref()?.strip_prefix("pad:")?.parse().ok()
}

struct Filler<'a> {
    planner: &'a Planner<'a>,
    inside: Area,
    /// Around each obstacle of the planner.
    bounds: Vec<Bounds>,
    /// No clearance or gap is wider.
    reach: i64,
}

impl Filler<'_> {
    fn clearance(&self, net: Option<NetId>) -> i64 {
        net.map_or(self.planner.options.rules.clearance, |net| {
            self.planner.rules(net).clearance
        })
    }

    fn rules(&self, zone: usize) -> ZoneRules {
        ZoneRules::of(self.planner.options, zone, &self.planner.board.zones[zone])
    }

    /// The clearance of a zone: that of its net, or its own when that is larger.
    fn zone_clearance(&self, zone: usize) -> i64 {
        let net = self.planner.board.zones[zone].net;
        self.clearance(net).max(self.rules(zone).clearance)
    }

    /// The fill of each pour, those of a higher priority first. `out` are islands to leave out, with their pours.
    fn fill_all(&self, order: &[usize], out: &[(usize, Area)]) -> Vec<(usize, Area)> {
        let mut fills: Vec<(usize, Area)> = Vec::new();
        for &index in order {
            let zone = &self.planner.board.zones[index];
            let mut area = match self.planner.indices(zone.layer).as_slice() {
                &[layer] if !self.planner.is_negative(zone.layer) => {
                    self.fill(index, layer, &fills)
                }
                _ => continue,
            };
            for (_, island) in out.iter().filter(|(zone, _)| *zone == index) {
                area = area.minus(island);
            }
            fills.push((index, area));
        }
        fills
    }

    /// The other pours of the net that share a layer and some room with this one.
    fn neighbours(&self, index: usize) -> impl Iterator<Item = usize> {
        let zones = &self.planner.board.zones;
        let zone = &zones[index];
        let bounds = Bounds::polygon(&ring(&zone.outline)).grow(1);
        let named = !self.planner.name(zone.net).is_empty();
        zones.iter().enumerate().filter_map(move |(at, other)| {
            let beside = named
                && at != index
                && other.layer == zone.layer
                && other.net == zone.net
                && is_pour(other)
                && bounds.intersects(Bounds::polygon(&ring(&other.outline)));
            beside.then_some(at)
        })
    }

    /// The obstacles that are copper of the net of a zone, and its fixed areas.
    fn contacts(&self, index: usize) -> Vec<Polygon> {
        let board = self.planner.board;
        let zone = &board.zones[index];
        let own = self.planner.name(zone.net);
        let near = Bounds::polygon(&ring(&zone.outline)).grow(self.reach);
        let layers = self.planner.indices(zone.layer);
        let on_layer = |item: &Obstacle| {
            let mut names = layers
                .iter()
                .map(|&layer| &self.planner.request.layers[layer]);
            names.any(|name| *name == item.layer)
        };
        let items = self.planner.request.obstacles.iter().zip(&self.bounds);
        let items = items
            .filter(|(item, bounds)| {
                !own.is_empty() && item.net == own && near.intersects(**bounds) && on_layer(item)
            })
            .map(|(item, _)| item.polygon.clone());
        let fixed = board
            .zones
            .iter()
            .filter(|other| other.layer == zone.layer && other.net == zone.net && !is_pour(other));
        items
            .chain(fixed.flat_map(|other| other.fill.iter().map(shapes::slit)))
            .collect()
    }

    /// Parts of pours that nothing of their net reaches, also not through the pours beside them. A pour that nothing
    /// reaches at all has none: its vias are still to come.
    fn islands(&self, fills: &[(usize, Area)]) -> Vec<(usize, Area)> {
        if (fills.iter()).all(|(zone, _)| self.rules(*zone).keeps_all_islands()) {
            return Vec::new();
        }
        let shared: BTreeMap<usize, Vec<usize>> = fills
            .iter()
            .map(|(index, _)| (*index, self.neighbours(*index).collect::<Vec<_>>()))
            .filter(|(_, beside)| !beside.is_empty())
            .collect();
        let mut parts: Vec<(usize, Area, bool)> = Vec::new();
        for (index, area) in fills.iter().filter(|(index, _)| shared.contains_key(index)) {
            let contacts = self.contacts(*index);
            for part in area.clone().parts() {
                let reached = contacts.iter().any(|contact| part.touches(contact));
                parts.push((*index, part, reached));
            }
        }
        let mut open: Vec<usize> = (0..parts.len()).filter(|&part| parts[part].2).collect();
        while let Some(from) = open.pop() {
            let (zone, around) = (parts[from].0, parts[from].1.grow(1));
            for (at, (other, part, reached)) in parts.iter_mut().enumerate() {
                if !*reached && shared[&zone].contains(other) && !part.within(&around).is_empty() {
                    *reached = true;
                    open.push(at);
                }
            }
        }
        let alive: BTreeSet<usize> = parts.iter().filter(|row| row.2).map(|row| row.0).collect();
        parts
            .into_iter()
            .filter(|(zone, part, reached)| {
                !reached && alive.contains(zone) && !self.rules(*zone).keeps(part)
            })
            .map(|(zone, part, _)| (zone, part))
            .collect()
    }

    fn fill(&self, index: usize, layer: usize, before: &[(usize, Area)]) -> Area {
        let board = self.planner.board;
        let zone = &board.zones[index];
        let rules = self.rules(index);
        let own = self.planner.name(zone.net);
        let clearance = self.zone_clearance(index);
        let layer_name = &self.planner.request.layers[layer];

        // Copper of the net, and by its distance everything else.
        let mut joined: Vec<&Obstacle> = Vec::new();
        let mut away: BTreeMap<i64, Vec<Polygon>> = BTreeMap::new();
        let near = Bounds::polygon(&ring(&zone.outline)).grow(self.reach);
        for (item, bounds) in self.planner.request.obstacles.iter().zip(&self.bounds) {
            if !near.intersects(*bounds) || item.layer != *layer_name || self.is_keepout(item) {
                continue;
            }
            let apart = rules.is_apart() && pad_index(item).is_some();
            if !own.is_empty() && item.net == own && !apart {
                joined.push(item);
            } else {
                let theirs = self.clearances(&item.net).max(item.clearance_nm);
                away.entry(clearance.max(theirs))
                    .or_default()
                    .push(item.polygon.clone());
            }
        }
        for keepout in self.keepouts(layer) {
            away.entry(0).or_default().push(keepout);
        }
        for (at, other) in board.zones.iter().enumerate() {
            if other.layer == zone.layer
                && other.keepout.is_none()
                && !is_pour(other)
                && (own.is_empty() || other.net != zone.net)
            {
                let distance = clearance.max(self.zone_clearance(at));
                let fills = other.fill.iter().map(shapes::slit);
                away.entry(distance).or_default().extend(fills);
            }
        }
        let mut allowed = drawn(zone).within(&self.inside);
        for (distance, polygons) in &away {
            let area = Area::union(polygons.iter().map(Vec::as_slice));
            let reach = if *distance == 0 {
                0
            } else {
                distance + ROUNDING
            };
            allowed = allowed.minus(&area.grow(reach));
        }
        for (index, fill) in before {
            let other = &board.zones[*index];
            if other.layer == zone.layer && (own.is_empty() || other.net != zone.net) {
                let distance = clearance.max(self.zone_clearance(*index));
                allowed = allowed.minus(&fill.grow(distance + ROUNDING));
            }
        }

        let size = shapes::double_area(&ring(&zone.outline));
        let pads: Vec<(&Obstacle, model::Thermal)> = joined
            .iter()
            .filter_map(|&item| {
                let pad = &board.pads[pad_index(item)?];
                // A pour that is hardly larger than the pad, such as a teardrop, is there to cover it.
                let covers = size <= TEARDROP * shapes::double_area(&item.polygon);
                let relief = rules.relief(pad.has_plated_hole());
                Some((item, relief.filter(|_| !covers)?))
            })
            .collect();
        let mut copper = allowed.clone();
        if let Some((_, relief)) = pads.first() {
            let gaps = Area::union(pads.iter().map(|(pad, _)| pad.polygon.as_slice()));
            copper = copper.minus(&gaps.grow(relief.gap));
        }
        let half = rules.min_width / 2;
        copper = copper.grow(-half).grow(half).within(&allowed);

        let spokes: Vec<Polygon> = pads
            .iter()
            .flat_map(|(pad, relief)| self.spokes(pad, *relief, half, &copper))
            .collect();
        let bridges = Area::union(spokes.iter().map(Vec::as_slice)).within(&allowed);
        copper = copper.plus(&bridges);
        if rules.keeps_all_islands() || own.is_empty() {
            return copper;
        }
        let contacts = self.contacts(index);
        if self.neighbours(index).next().is_some() {
            // One of them can be the way to it. `islands` looks at them together.
            return copper;
        }
        let mut kept = Area::default();
        let mut joined = false;
        for part in copper.clone().parts() {
            let reached = contacts.iter().any(|contact| part.touches(contact));
            joined |= reached;
            if reached || rules.keeps(&part) {
                kept.append(part);
            }
        }
        // Nothing of the net is there yet: its vias are still to come.
        if joined { kept } else { copper }
    }

    fn clearances(&self, net: &str) -> i64 {
        let id = self
            .planner
            .names
            .iter()
            .position(|name| *name == Some(net) && !net.is_empty());
        self.clearance(id)
    }

    /// Whether an obstacle is a drawn keep-out. Those for tracks and those for pours are not the same.
    fn is_keepout(&self, item: &Obstacle) -> bool {
        item.item_id
            .as_deref()
            .and_then(|id| id.strip_prefix("graphic:")?.parse::<usize>().ok())
            .is_some_and(|index| self.planner.board.graphics[index].keepout.is_some())
    }

    fn keepouts(&self, layer: usize) -> Vec<Polygon> {
        let board = self.planner.board;
        let here = |other: Layer| self.planner.indices(other).contains(&layer);
        let zones = board
            .zones
            .iter()
            .filter(|zone| zone.keepout.is_some_and(|keepout| keepout.pours) && here(zone.layer))
            .map(|zone| {
                shapes::slit(&ecad_model::geometry::Polygon {
                    outline: zone.outline.clone(),
                    holes: zone.holes.clone(),
                })
            });
        let drawings = board
            .graphics
            .iter()
            .filter(|item| item.keepout.is_some_and(|keepout| keepout.pours) && here(item.layer))
            .flat_map(shapes::graphic);
        zones.chain(drawings).collect()
    }

    /// The bridges of a pad that reach the pour: along its sides, from its centre to just past the gap.
    fn spokes(
        &self,
        item: &Obstacle,
        thermal: model::Thermal,
        half_width: i64,
        copper: &Area,
    ) -> Vec<Polygon> {
        let Some(pad) = pad_index(item).map(|index| &self.planner.board.pads[index]) else {
            return Vec::new();
        };
        let bounds = Bounds::polygon(&item.polygon);
        let center: Point =
            std::array::from_fn(|axis| i64::midpoint(bounds.min[axis], bounds.max[axis]));
        let (sin, cos) = pad.rotation.to_radians().sin_cos();
        let half = thermal.spoke as f64 / 2.0;
        // Far enough into the pour for the whole end of the bridge to be inside it.
        let past = (thermal.gap + half_width) as f64;
        [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]
            .into_iter()
            .filter_map(|(x, y)| {
                let (dx, dy) = (x * cos - y * sin, x * sin + y * cos);
                let reach = item
                    .polygon
                    .iter()
                    .map(|at| (at[0] - center[0]) as f64 * dx + (at[1] - center[1]) as f64 * dy)
                    .fold(0.0, f64::max);
                let corner = |along: f64, across: f64| {
                    [
                        center[0] + (dx * along - dy * across).round() as i64,
                        center[1] + (dy * along + dx * across).round() as i64,
                    ]
                };
                let end = reach + past;
                copper.covers(corner(end, 0.0)).then(|| {
                    vec![
                        corner(0.0, -half),
                        corner(end, -half),
                        corner(end, half),
                        corner(0.0, half),
                    ]
                })
            })
            .collect()
    }
}
