//! From a board of `ecad-model` to a routing job, and from the reply back to tracks and vias.

mod areas;
mod checked;
#[cfg(feature = "edit")]
mod edit;
mod islands;
mod lengths;
mod movable;
mod packages;
mod pours;
mod select;
mod shapes;

use std::collections::{BTreeMap, BTreeSet, HashMap};

use ecad_model::board::{
    Board, DiffPair, LengthRuleKind, NetId, Track, Via, ViaMask, ViaProtection,
};
use ecad_model::geometry::Shape;
use ecad_model::layer::{Layer, LayerSpan};
use ecad_model::length::infer_diff_pairs;
use ecad_model::outline::board_regions;

#[cfg(feature = "edit")]
pub use edit::Autoroute;

use crate::error::Error;
use crate::geometry::{Bounds, Geometry};
use crate::protocol::{
    Backend, Blocks, CornerGuard, Decoupling, DifferentialPair, Drill, Net, Obstacle, Pass, Point,
    Polygon, Reply, Request, StraightTrack, Terminal,
};
use areas::Area;
pub use checked::{Routed, route_board, route_board_with};
use islands::{Claim, Piece, stronger};
pub use lengths::Impedance;
pub use movable::Movable;
pub use pours::{Pour, PourRules, Thermal, add_pours, fill_pours, suggest_pours};
pub use select::{NetKind, NetSelect, Unmatched, UnmatchedKind};
use shapes::{Region, point};

const MAX_GROUPS: usize = 1024;
const MAX_TERMINALS: usize = 4096;
const MAX_CAPACITORS: usize = 256;
/// What the request can hold, see `specs/REQUEST.md`.
const MAX_COORDINATE: i64 = 2_000_000_000;
const MAX_TRACK: i64 = 20_000_000;
/// Where the request can hold copper. What is further away is no obstacle.
const LIMIT: Bounds = Bounds {
    min: [-MAX_COORDINATE; 2],
    max: [MAX_COORDINATE; 2],
};

/// Sizes of new copper, in nanometres. The board model has none, so they come from you.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rules {
    /// Track width.
    pub width: i64,
    /// Clearance to other nets.
    pub clearance: i64,
    /// Copper diameter of vias.
    pub via_diameter: i64,
    /// Hole diameter of vias.
    pub via_drill: i64,
    /// Sizes of differential pairs, for [`Pairs::ByRules`].
    pub pair: Option<PairSize>,
}

/// Sizes of a differential pair, in nanometres.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PairSize {
    /// Width of each track.
    pub width: i64,
    /// Space between the two, edge to edge.
    pub gap: i64,
}

impl Default for Rules {
    /// 0.2 mm tracks and clearance, 0.6 mm vias with a 0.3 mm hole.
    fn default() -> Self {
        Self {
            width: 200_000,
            clearance: 200_000,
            via_diameter: 600_000,
            via_drill: 300_000,
            pair: None,
        }
    }
}

/// What to do with differential pairs. They come from [`Board::diff_pairs`], or from the net names when
/// that is empty.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Pairs {
    /// Leave them open. [`Plan::skipped`] names them.
    #[default]
    Skip,
    /// Side by side, with this space between the tracks.
    Coupled {
        /// Edge to edge, in nanometres.
        gap: i64,
    },
    /// Side by side, with the [width and the space](Rules::pair) of their rules.
    ByRules,
    /// As two nets that have nothing to do with each other.
    Single,
}

/// How to route a board.
#[derive(Clone, Debug, PartialEq)]
pub struct BoardOptions {
    /// Sizes for nets without their own.
    pub rules: Rules,
    /// Sizes for net classes, by [`Net::class`](ecad_model::board::Net::class).
    pub class_rules: BTreeMap<String, Rules>,
    /// Sizes for nets, by name. They win over those of the class.
    pub net_rules: BTreeMap<String, Rules>,
    /// Net classes to route first within a pass, in this order.
    pub class_order: Vec<String>,
    /// The nets to route. The copper of all others stays and is in the way.
    pub nets: NetSelect,
    /// Route only between these two pads, as indices into [`Board::pads`], in place of `nets`. The rest of their
    /// net stays as it is.
    pub connection: Option<[usize; 2]>,
    /// Tracks and vias on the board that may shift to make room.
    pub movable: Option<Movable>,
    /// The pass of nets where the choice by name is wrong.
    pub passes: BTreeMap<NetId, Pass>,
    /// Layers for new tracks. `None`: all without a plane. An inner layer with a pour and no tracks is a plane.
    pub routing_layers: Option<Vec<Layer>>,
    /// Pitch of the grid for tracks and vias.
    pub grid: i64,
    /// A point of the grid.
    pub grid_origin: ecad_model::Point,
    /// Least distance to the board edge.
    pub edge_clearance: i64,
    /// Least distance between the walls of two holes.
    pub hole_to_hole: i64,
    /// Least distance from the wall of a hole to copper of other nets, also where the hole has no copper of its own.
    pub hole_to_copper: i64,
    /// Pads that may take a via, as indices into [`Board::pads`], such as the one under a power part. All
    /// others keep vias out.
    pub vias_in_pads: Vec<usize>,
    /// Differential pairs.
    pub pairs: Pairs,
    /// A supply pin and its capacitor, as indices into [`Board::pads`], to connect with each other first. They are in
    /// addition to those that `capacitors_first` finds.
    pub capacitors: Vec<[usize; 2]>,
    /// Connect a supply pin to the capacitor beside it first.
    pub capacitors_first: bool,
    /// Nets with a set impedance, by name, with the sizes for each layer that they may use.
    pub impedance: BTreeMap<String, Vec<Impedance>>,
    /// Do not look at the length rules of the board, except for pairs.
    pub ignore_length_rules: bool,
    /// Where the search runs.
    pub backend: Backend,
    /// How many times the job may take up its own copper. At most 64.
    pub max_ripups: usize,
    /// Lay the nets at once and let them give way to each other, before what is left is tried one by one.
    pub negotiate: bool,
    /// Look for simpler routes afterwards.
    pub optimize: bool,
    /// Keep fast nets on layers beside a ground plane, when the board has one. All tracks of a net use the same
    /// plane, so a via does not change it.
    pub fast_beside_ground: bool,
    /// How [`fill_pours`] fills pours.
    pub pours: PourRules,
}

impl Default for BoardOptions {
    /// [`Rules::default`], all nets on a 0.1 mm grid, 0.3 mm to the edge, 0.25 mm between holes and from holes to
    /// copper, no pairs.
    fn default() -> Self {
        Self {
            rules: Rules::default(),
            class_rules: BTreeMap::new(),
            net_rules: BTreeMap::new(),
            class_order: Vec::new(),
            nets: NetSelect::All,
            connection: None,
            movable: None,
            passes: BTreeMap::new(),
            routing_layers: None,
            grid: 100_000,
            grid_origin: ecad_model::Point::ZERO,
            edge_clearance: 300_000,
            hole_to_hole: 250_000,
            hole_to_copper: 250_000,
            vias_in_pads: Vec::new(),
            pairs: Pairs::Skip,
            capacitors: Vec::new(),
            capacitors_first: true,
            impedance: BTreeMap::new(),
            ignore_length_rules: false,
            backend: Backend::Auto,
            max_ripups: 3,
            negotiate: true,
            optimize: true,
            fast_beside_ground: true,
            pours: PourRules::default(),
        }
    }
}

impl BoardOptions {
    /// Gives the tracks of all nets this width, in nanometres, whatever their class or their own sizes say. Those with
    /// an [`impedance`](Self::impedance) keep the width of that.
    pub fn set_width(&mut self, width: i64) {
        let own = self.class_rules.values_mut();
        let own = own.chain(self.net_rules.values_mut());
        for rules in std::iter::once(&mut self.rules).chain(own) {
            rules.width = width;
            if let Some(pair) = &mut rules.pair {
                pair.width = width;
            }
        }
    }
}

/// A net that has open connections and is not in the job.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Skipped {
    /// The net.
    pub net: NetId,
    /// Why.
    pub reason: String,
}

/// A routing job for a board.
///
/// Ids in the request say what an item is: `pad:4`, `track:0`, `via:2`, `zone:1`, `graphic:7`, `text:3` and
/// `hole:5` are indices into the lists of the board.
#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    /// The job. Change it as you like before you route it.
    pub request: Request,
    /// Nets that stay as they are.
    pub skipped: Vec<Skipped>,
}

impl Plan {
    /// Makes the job for all connections of a board that are still open.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] when the board has no outline or several, or when nothing can be routed on it.
    pub fn new(board: &Board, options: &BoardOptions) -> Result<Self, Error> {
        Planner::new(board, options)?.plan()
    }

    /// The new tracks and vias of a reply, with the simpler version of a net where there is one.
    pub fn copper(&self, board: &Board, reply: &Reply) -> (Vec<Track>, Vec<Via>) {
        let layers: HashMap<&str, Layer> = self
            .request
            .layers
            .iter()
            .map(String::as_str)
            .zip(board.copper_layers())
            .collect();
        let nets: HashMap<&str, NetId> = board
            .nets
            .iter()
            .enumerate()
            .map(|(id, net)| (net.name.as_str(), id))
            .collect();
        let mut reply = reply.clone();
        reply.apply_quality_routes();
        let tracks = reply.tracks.iter().filter_map(|track| {
            Some(Track {
                layer: *layers.get(track.layer.as_str())?,
                width: track.width_nm,
                shape: Shape::Line {
                    start: shapes::model_point(track.start),
                    end: shapes::model_point(track.end),
                },
                net: Some(*nets.get(track.net.as_str())?),
                component: None,
            })
        });
        let vias = reply.vias.iter().filter_map(|via| {
            Some(Via {
                position: shapes::model_point(via.at),
                diameter: via.diameter_nm,
                drill: via.drill_nm,
                span: LayerSpan::THROUGH,
                net: Some(*nets.get(via.net.as_str())?),
                mask: [ViaMask::Covered; 2],
                layer_diameters: Vec::new(),
                protection: ViaProtection::default(),
            })
        });
        (tracks.collect(), vias.collect())
    }

    /// Names of nets that are routed together or not at all: the two of each differential pair, and those of each
    /// length group. Who takes back the new copper of one has to take back that of the others.
    pub fn bonds(&self) -> Vec<Vec<String>> {
        let pairs = self.request.differential_pairs.iter();
        let pairs = pairs.map(|pair| vec![pair.positive_net.clone(), pair.negative_net.clone()]);
        let groups = self.request.length_matches.iter();
        let groups = groups.map(|group| group.nets.clone());
        pairs.chain(groups).filter(|nets| nets.len() > 1).collect()
    }

    /// Adds the new tracks and vias of a reply to the board, and shifts those that made room.
    pub fn apply(&self, board: &mut Board, reply: &Reply) {
        movable::apply(board, &reply.moves);
        let (tracks, vias) = self.copper(board, reply);
        board.tracks.extend(tracks);
        board.vias.extend(vias);
    }
}

struct Planner<'a> {
    board: &'a Board,
    options: &'a BoardOptions,
    layers: Vec<Layer>,
    request: Request,
    /// Net names that belong to one net only. Copper of other nets keeps everything away.
    names: Vec<Option<&'a str>>,
    /// Copper with a net.
    pieces: Vec<Piece>,
    claims: Vec<Claim>,
    skipped: BTreeMap<NetId, String>,
    /// Nets in one piece that only need a via to their plane.
    loose: BTreeSet<NetId>,
    kinds: Vec<NetKind>,
}

impl<'a> Planner<'a> {
    fn new(board: &'a Board, options: &'a BoardOptions) -> Result<Self, Error> {
        let layers = board.copper_layers();
        let regions = board_regions(&board.outlines, &board.cutouts);
        let [region] = regions.as_slice() else {
            return Err(Error::Invalid(format!(
                "the board needs one outline, it has {}",
                regions.len()
            )));
        };
        let outline = &board.outlines[region.outline];
        // A notch is a cut-out that crosses the edge.
        let cutouts: Vec<_> = (region.cutouts.iter())
            .chain(&region.notches)
            .map(|&index| &board.cutouts[index])
            .collect();
        let edge = shapes::ring(outline);
        if edge.len() < 3 || !edge.iter().all(|&at| LIMIT.contains(at)) {
            return Err(Error::Invalid(
                "the board outline is not an area within 2 m of the origin".to_owned(),
            ));
        }
        let mut request = Request::new(edge, layers.iter().map(|layer| layer.key()).collect());
        request.cutouts = cutouts.iter().map(|cutout| shapes::ring(cutout)).collect();
        request.backend = options.backend;
        request.grid_nm = options.grid;
        if options.grid % 10 == 0 {
            // For pads beside each other that have their middle off the grid.
            request.track_grid_nm = Some([options.grid / 10; 2]);
        }
        request.grid_origin_nm = point(options.grid_origin);
        request.edge_clearance_nm = options.edge_clearance;
        if shapes::has_arcs(outline) || cutouts.iter().any(|cutout| shapes::has_arcs(cutout)) {
            request.edge_clearance_nm = options.edge_clearance.saturating_add(shapes::TOLERANCE);
        }
        let heights = ecad_model::length::copper_heights(board);
        let depth = |layer: &Layer| {
            let found = heights.iter().find(|(other, _)| other == layer);
            found.map(|(_, depth)| depth.round() as i64)
        };
        let depths: Option<Vec<i64>> = layers.iter().map(depth).collect();
        request.layer_heights_nm = depths.unwrap_or_default();
        request.min_hole_to_hole_nm = options.hole_to_hole;
        request.min_hole_to_copper_nm = options.hole_to_copper;
        request.max_ripups = options.max_ripups;
        request.optimize = options.optimize;
        request.negotiate = options.negotiate;
        let mut counts: HashMap<&str, usize> = HashMap::new();
        for net in &board.nets {
            *counts.entry(&net.name).or_default() += 1;
        }
        let names = board
            .nets
            .iter()
            .map(|net| {
                (!net.name.is_empty() && counts[net.name.as_str()] == 1)
                    .then_some(net.name.as_str())
            })
            .collect();
        let mut planner = Self {
            board,
            options,
            layers,
            request,
            names,
            pieces: Vec::new(),
            claims: Vec::new(),
            skipped: BTreeMap::new(),
            loose: BTreeSet::new(),
            kinds: NetKind::all(board),
        };
        planner.request.routing_layers = planner.routing_layers();
        Ok(planner)
    }

    fn is_negative(&self, layer: Layer) -> bool {
        self.board.negative_planes.contains(&layer)
    }

    fn routing_layers(&self) -> Vec<String> {
        let board = self.board;
        let plane = |layer: Layer| {
            self.is_negative(layer)
                || layer.side().is_none()
                    && board
                        .zones
                        .iter()
                        .any(|zone| zone.layer == layer && zone.net.is_some() && is_pour(zone))
                    && !board.tracks.iter().any(|track| track.layer == layer)
        };
        self.layers
            .iter()
            .filter(|&&layer| match &self.options.routing_layers {
                Some(chosen) => chosen.contains(&layer),
                None => !plane(layer),
            })
            .map(|layer| layer.key())
            .collect()
    }

    fn name(&self, net: Option<NetId>) -> &'a str {
        net.and_then(|net| self.names.get(net).copied().flatten())
            .unwrap_or("")
    }

    /// Layers that an item on `layer` is on: one, or all copper for a keep-out layer.
    fn indices(&self, layer: Layer) -> Vec<usize> {
        if layer == Layer::KeepOut {
            return (0..self.layers.len()).collect();
        }
        self.layers
            .iter()
            .position(|&own| own == layer)
            .into_iter()
            .collect()
    }

    fn obstacle(
        &mut self,
        id: &str,
        layer: usize,
        net: Option<NetId>,
        polygon: Polygon,
    ) -> Option<&mut Obstacle> {
        let polygon = shapes::clip(polygon, LIMIT)?;
        if polygon.len() < 3 || shapes::double_area(&polygon) == 0 {
            return None;
        }
        let clearance_nm = net.map_or(0, |net| self.rules(net).clearance);
        let net = self.name(net).to_owned();
        self.request.obstacles.push(Obstacle {
            clearance_nm,
            layer: self.request.layers[layer].clone(),
            item_id: Some(id.to_owned()),
            net,
            polygon,
            ..Obstacle::default()
        });
        self.request.obstacles.last_mut()
    }

    /// The wall of a hole, which may have no copper around it.
    fn hole(&mut self, id: &str, layer: usize, net: Option<NetId>, wall: Polygon) {
        let least = self.options.hole_to_copper;
        if let Some(obstacle) = self.obstacle(id, layer, net, wall) {
            obstacle.clearance_nm = obstacle.clearance_nm.max(least);
        }
    }

    fn piece(&mut self, net: Option<NetId>, piece: Piece) {
        if let Some(net) = net.filter(|&net| !self.name(Some(net)).is_empty())
            && !piece.copper.is_empty()
        {
            self.pieces.push(Piece { net, ..piece });
        }
    }

    fn drill(
        &mut self,
        at: ecad_model::Point,
        drill: &ecad_model::board::Drill,
        net: Option<NetId>,
        reusable: bool,
        item_id: Option<&str>,
    ) {
        let net = self.name(net).to_owned();
        let at = point(at);
        if drill.diameter <= 0 || !LIMIT.contains(at) {
            return;
        }
        let diameter = drill.slot_length.unwrap_or(0).max(drill.diameter);
        self.request.drills.push(Drill {
            at,
            diameter_nm: diameter.min(2 * MAX_COORDINATE),
            reusable: reusable && !net.is_empty() && drill.slot_length.is_none(),
            net,
            item_id: item_id.map(str::to_owned),
        });
    }

    fn pads(&mut self) {
        for (index, pad) in self.board.pads.iter().enumerate() {
            let id = format!("pad:{index}");
            let mut copper = Vec::new();
            let mut full = true;
            let barrel = pad.has_plated_hole();
            let hole = (pad.drill.as_ref())
                .filter(|drill| drill.diameter > 0)
                .map(|drill| shapes::hole(drill, pad.position, pad.rotation));
            for layer in 0..self.layers.len() {
                if let Some(shape) = pad.copper_on(self.layers[layer]) {
                    let polygons = shapes::pad(pad, &shape);
                    full &= pad.drill.is_none_or(|drill| !shape.within_hole(&drill));
                    // A hole that is not all in its land is in the way by itself. Tracks do not end there.
                    let beside = hole.as_ref().filter(|hole| {
                        !polygons
                            .iter()
                            .any(|(land, _)| shapes::contains(land, hole))
                    });
                    if let Some(hole) = beside {
                        self.hole(&id, layer, pad.net.filter(|_| barrel), hole.clone());
                        if barrel {
                            copper.push((layer, hole.clone()));
                        }
                    }
                    let least = self.options.hole_to_copper;
                    for (polygon, contact) in polygons {
                        let ring = (pad.drill.as_ref())
                            .filter(|drill| drill.diameter > 0)
                            .map(|drill| shapes::ring_width(&polygon, drill, pad));
                        if let Some(obstacle) = self.obstacle(&id, layer, pad.net, polygon.clone())
                        {
                            if let Some(ring) = ring {
                                let around_hole = least.saturating_sub(ring);
                                obstacle.clearance_nm = obstacle.clearance_nm.max(around_hole);
                            }
                            obstacle.pad_id = Some(id.clone());
                            obstacle.pad_contact = Some(contact.unwrap_or_default());
                            copper.push((layer, polygon));
                        }
                    }
                } else {
                    full = false;
                    if let Some(hole) = &hole {
                        self.hole(&id, layer, pad.net.filter(|_| barrel), hole.clone());
                        if barrel {
                            copper.push((layer, hole.clone()));
                        }
                    }
                }
            }
            let center = pad
                .drill
                .map(|drill| drill.center(pad.position, pad.rotation));
            if let Some((drill, center)) = pad.drill.as_ref().zip(center) {
                self.drill(
                    center,
                    drill,
                    pad.net,
                    full && barrel && center == pad.position,
                    None,
                );
            }
            self.piece(
                pad.net,
                Piece {
                    copper: regions(copper),
                    pad: Some(index),
                    barrel: center.filter(|_| barrel).map(point),
                    ..Piece::default()
                },
            );
        }
    }

    fn tracks(&mut self) {
        for (index, track) in self.board.tracks.iter().enumerate() {
            if self.is_negative(track.layer) {
                continue;
            }
            let id = format!("track:{index}");
            let (line, polygons) = shapes::track(track);
            for layer in self.indices(track.layer) {
                let straight = match (&track.shape, line.as_slice()) {
                    (Shape::Line { .. }, &[start, end])
                        if start != end
                            && (1..=MAX_TRACK).contains(&track.width)
                            && [start, end].iter().all(|&at| LIMIT.contains(at)) =>
                    {
                        Some(StraightTrack {
                            start,
                            end,
                            width_nm: track.width,
                        })
                    }
                    _ => None,
                };
                for polygon in &polygons {
                    if let Some(obstacle) = self.obstacle(&id, layer, track.net, polygon.clone()) {
                        obstacle.straight_track.clone_from(&straight);
                    }
                }
                let ends = line.first().into_iter().chain(line.last());
                self.piece(
                    track.net,
                    Piece {
                        copper: regions(polygons.iter().map(|polygon| (layer, polygon))),
                        ends: ends.map(|&at| (at, vec![layer])).collect(),
                        ..Piece::default()
                    },
                );
                let name = self.name(track.net);
                if line.len() < 2 || name.is_empty() {
                    continue;
                }
                let last = line.len() - 1;
                for (at, next) in [(line[0], line[1]), (line[last], line[last - 1])] {
                    let direction = [next[0] - at[0], next[1] - at[1]];
                    if direction != [0, 0] && LIMIT.contains(at) && LIMIT.contains(next) {
                        self.request.corner_guards.push(CornerGuard {
                            net: name.to_owned(),
                            layer: self.request.layers[layer].clone(),
                            at,
                            direction,
                        });
                    }
                }
            }
        }
    }

    fn vias(&mut self) {
        for (index, via) in self.board.vias.iter().enumerate() {
            let id = format!("via:{index}");
            let at = point(via.position);
            let mut copper = Vec::new();
            let mut lands = Vec::new();
            for layer in 0..self.layers.len() {
                if !via.span.contains(self.layers[layer]) {
                    continue;
                }
                let land = via.land_on(self.layers[layer]);
                let diameter = land.unwrap_or(0).max(via.drill);
                if diameter <= 0 {
                    continue;
                }
                let polygon = shapes::capsule(at, at, diameter as f64 / 2.0);
                let around_hole =
                    (self.options.hole_to_copper).saturating_sub((diameter - via.drill) / 2);
                if let Some(obstacle) = self.obstacle(&id, layer, via.net, polygon.clone()) {
                    obstacle.clearance_nm = obstacle.clearance_nm.max(around_hole);
                }
                copper.push((layer, polygon));
                lands.extend(land.map(|_| layer));
            }
            let through = lands.len() == self.layers.len();
            let drill = ecad_model::board::Drill {
                diameter: via.drill,
                plated: true,
                ..Default::default()
            };
            self.drill(via.position, &drill, via.net, through, Some(&id));
            self.piece(
                via.net,
                Piece {
                    copper: regions(copper),
                    ends: if lands.is_empty() {
                        Vec::new()
                    } else {
                        vec![(at, lands)]
                    },
                    barrel: Some(at),
                    ..Piece::default()
                },
            );
        }
    }

    fn zones(&mut self) {
        for (index, zone) in self.board.zones.iter().enumerate() {
            let id = format!("zone:{index}");
            let drawn = || ecad_model::geometry::Polygon {
                outline: zone.outline.clone(),
                holes: zone.holes.clone(),
            };
            for layer in self.indices(zone.layer) {
                if let Some(keepout) = zone.keepout {
                    if let Some(blocks) = blocks(keepout)
                        && let Some(area) = self.obstacle(&id, layer, None, shapes::slit(&drawn()))
                    {
                        area.blocks = blocks;
                    }
                    continue;
                }
                let pour = is_pour(zone);
                let unfilled = zone.fill.is_empty();
                if pour && let Some(region) = Region::polygon(&drawn()) {
                    let size = shapes::double_area(&shapes::ring(&zone.outline));
                    self.claims.push(Claim {
                        zone: index,
                        net: zone.net,
                        layer,
                        region,
                        rank: (zone.priority, std::cmp::Reverse(size)),
                    });
                }
                if unfilled
                    && self
                        .request
                        .routing_layers
                        .contains(&self.request.layers[layer])
                {
                    continue; // Nobody knows yet what the pour will reach between the tracks.
                }
                let areas = if unfilled {
                    vec![drawn()]
                } else {
                    zone.fill.clone()
                };
                for area in areas {
                    let Some(region) = Region::polygon(&area) else {
                        continue;
                    };
                    if !pour {
                        self.obstacle(&id, layer, zone.net, shapes::slit(&area));
                    }
                    self.piece(
                        zone.net,
                        Piece {
                            copper: vec![(layer, region)],
                            pour: pour.then_some(index),
                            unfilled,
                            ..Piece::default()
                        },
                    );
                }
            }
        }
    }

    fn drawings(&mut self) {
        for (index, graphic) in self.board.graphics.iter().enumerate() {
            let blocks = if let Some(keepout) = graphic.keepout {
                blocks(keepout)
            } else {
                let copper =
                    graphic.layer.is_copper() && !graphic.clear && !self.is_negative(graphic.layer);
                copper.then_some(Blocks::All)
            };
            let Some(blocks) = blocks else {
                continue;
            };
            let id = format!("graphic:{index}");
            let net = graphic.net.filter(|_| graphic.keepout.is_none());
            let polygons = shapes::graphic(graphic);
            for layer in self.indices(graphic.layer) {
                for polygon in &polygons {
                    if let Some(obstacle) = self.obstacle(&id, layer, net, polygon.clone()) {
                        obstacle.blocks = blocks;
                    }
                }
                self.piece(
                    net,
                    Piece {
                        copper: regions(polygons.iter().map(|polygon| (layer, polygon))),
                        ..Piece::default()
                    },
                );
            }
        }
        for (index, text) in self.board.texts.iter().enumerate() {
            if !text.layer.is_copper() || self.is_negative(text.layer) || !text.text.visible {
                continue;
            }
            let bounds = text.estimated_bbox();
            if bounds.is_empty() {
                continue;
            }
            let polygon =
                shapes::ring(&ecad_model::geometry::Contour::rect(bounds.min, bounds.max));
            for layer in self.indices(text.layer) {
                self.obstacle(&format!("text:{index}"), layer, None, polygon.clone());
            }
        }
        for (index, hole) in self.board.holes.iter().enumerate() {
            if hole.drill.diameter <= 0 {
                continue;
            }
            let polygon = shapes::hole(&hole.drill, hole.position, 0.0);
            for layer in 0..self.layers.len() {
                if hole
                    .span
                    .is_none_or(|span| span.contains(self.layers[layer]))
                {
                    self.hole(&format!("hole:{index}"), layer, None, polygon.clone());
                }
            }
            self.drill(
                hole.drill.center(hole.position, 0.0),
                &hole.drill,
                None,
                false,
                None,
            );
        }
    }

    fn pass(&self, net: NetId) -> Pass {
        if let Some(&pass) = self.options.passes.get(&net) {
            return pass;
        }
        match self.kinds.get(net) {
            Some(NetKind::Ground | NetKind::Supply) => Pass::Power,
            Some(NetKind::Fast) => Pass::Fast,
            Some(NetKind::Pair) if select::is_fast(self.board, net) => Pass::Fast,
            Some(NetKind::Pair | NetKind::Signal) | None => Pass::Other,
        }
    }

    /// The board without its edge.
    fn inside(&self) -> Area {
        let request = &self.request;
        let cutouts = Area::union(request.cutouts.iter().map(Vec::as_slice));
        Area::union([request.outline.as_slice()])
            .minus(&cutouts)
            .grow(-request.edge_clearance_nm)
    }

    /// The layers for fast nets: for each ground plane, those beside it.
    fn beside_ground(&self) -> Vec<Vec<String>> {
        let ground = |layer: Layer| {
            let mut nets = self
                .board
                .zones
                .iter()
                .filter(|zone| zone.layer == layer && is_pour(zone))
                .map(|zone| zone.net);
            let first = nets.next().flatten();
            first.is_some_and(|net| self.kinds.get(net) == Some(&NetKind::Ground))
                && nets.all(|net| net == first)
        };
        let routing = |layer: usize| {
            let name = self.request.layers.get(layer)?;
            self.request
                .routing_layers
                .contains(name)
                .then(|| name.clone())
        };
        (0..self.layers.len())
            .filter(|&index| routing(index).is_none() && ground(self.layers[index]))
            .map(|index| {
                let above = index.checked_sub(1).and_then(routing);
                above.into_iter().chain(routing(index + 1)).collect()
            })
            .filter(|layers: &Vec<String>| !layers.is_empty())
            .collect()
    }

    /// The sizes of a net. One that the board does not have gets those of the board.
    fn rules(&self, net: NetId) -> Rules {
        let Some(net) = self.board.nets.get(net) else {
            return self.options.rules;
        };
        let class = net.class.as_ref();
        *self
            .options
            .net_rules
            .get(&net.name)
            .or_else(|| self.options.class_rules.get(class?))
            .unwrap_or(&self.options.rules)
    }

    fn plan(mut self) -> Result<Plan, Error> {
        if self.request.routing_layers.is_empty() {
            return Err(Error::Invalid(
                "the board has no layer for tracks".to_owned(),
            ));
        }
        // Before anything is measured with these numbers.
        crate::validate::validate(&self.request).map_err(Error::Invalid)?;
        self.pads();
        let pads: BTreeSet<&str> = self
            .request
            .obstacles
            .iter()
            .filter_map(|obstacle| obstacle.pad_id.as_deref())
            .collect();
        let approved = self
            .options
            .vias_in_pads
            .iter()
            .map(|pad| format!("pad:{pad}"))
            .filter(|id| pads.contains(id.as_str()));
        self.request.via_in_pad_approved = approved.collect();
        self.tracks();
        self.vias();
        self.zones();
        self.drawings();
        self.nets()?;
        self.pairs();
        self.impedances();
        self.length_rules();
        self.pours();
        self.capacitors();
        self.movable();
        let skipped = &self.skipped;
        let names = &self.names;
        let out: BTreeSet<&str> = skipped.keys().filter_map(|&net| names[net]).collect();
        self.request
            .differential_pairs
            .retain(|pair| !out.contains(pair.positive_net.as_str()));
        self.request
            .protected_nets
            .retain(|net| !out.contains(net.as_str()));
        self.request
            .length_matches
            .retain(|group| !group.nets.iter().any(|net| out.contains(net.as_str())));
        self.request
            .nets
            .retain(|net| !out.contains(net.name.as_str()));
        Ok(Plan {
            request: self.request,
            skipped: self
                .skipped
                .into_iter()
                .map(|(net, reason)| Skipped { net, reason })
                .collect(),
        })
    }

    /// The open nets, each with its islands.
    fn nets(&mut self) -> Result<(), Error> {
        let fanouts = packages::fanouts(self.board);
        let islands = islands::islands(&self.pieces, &self.claims);
        // Pads that should have copper, but whose shape is nothing or far away.
        let known: BTreeSet<usize> = self.pieces.iter().filter_map(|piece| piece.pad).collect();
        let mut shapeless: BTreeSet<NetId> = BTreeSet::new();
        for (index, pad) in self.board.pads.iter().enumerate() {
            let copper = self
                .layers
                .iter()
                .any(|&layer| pad.copper_on(layer).is_some());
            let meant = match self.options.connection {
                Some(pads) => pads.contains(&index),
                None => copper,
            };
            let there = known.contains(&index) && LIMIT.contains(point(pad.position));
            shapeless.extend(pad.net.filter(|_| meant && !there));
        }
        let chosen: BTreeSet<NetId> = match self.options.connection {
            Some(pads) => self.connected_net(pads)?.into_iter().collect(),
            None => self.options.nets.nets(self.board).into_iter().collect(),
        };
        let beside_ground = if self.options.fast_beside_ground {
            self.beside_ground()
        } else {
            Vec::new()
        };
        for (id, net) in self.board.nets.iter().enumerate() {
            let wanted = chosen.contains(&id);
            if wanted
                && self.names[id].is_none()
                && self
                    .board
                    .pads
                    .iter()
                    .filter(|pad| pad.net == Some(id))
                    .count()
                    > 1
            {
                self.skipped.insert(
                    id,
                    "The net has no name, or shares it with another".to_owned(),
                );
            }
            if wanted && self.names[id].is_some() && shapeless.contains(&id) {
                let reason = "A pad has no copper on the board".to_owned();
                self.skipped.insert(id, reason);
                continue;
            }
            let Some(all) = islands.get(&id).filter(|_| wanted) else {
                continue;
            };
            // Copper without a pad is no reason to route.
            let islands: Vec<&Vec<usize>> =
                all.iter().filter(|island| self.wants(island)).collect();
            if islands.is_empty() || islands.len() == 1 && !self.is_loose(all, islands[0]) {
                continue;
            }
            if islands.len() == 1 {
                self.loose.insert(id);
            }
            let mut groups: Vec<Vec<Terminal>> = islands
                .iter()
                .map(|island| self.terminals(island, &fanouts))
                .collect();
            if groups.iter().any(Vec::is_empty) {
                self.skipped
                    .insert(id, "A pad has no copper on a layer for tracks".to_owned());
                continue;
            }
            let points: Vec<Vec<Point>> = groups
                .iter()
                .map(|group| group.iter().map(Terminal::position).collect())
                .collect();
            for (index, group) in groups.iter_mut().enumerate() {
                let others: Vec<Point> = points
                    .iter()
                    .enumerate()
                    .filter(|(other, _)| *other != index)
                    .flat_map(|(_, points)| points.iter().copied())
                    .collect();
                group.extend(islands::ends(
                    &self.request,
                    &self.pieces,
                    islands[index],
                    &others,
                ));
            }
            if groups.len() > MAX_GROUPS || groups.iter().any(|group| group.len() > MAX_TERMINALS) {
                self.skipped
                    .insert(id, "The net has too many pads for one job".to_owned());
                continue;
            }
            let rules = self.rules(id);
            let class = net.class.as_deref();
            let order = self
                .options
                .class_order
                .iter()
                .position(|name| Some(name.as_str()) == class)
                .unwrap_or(self.options.class_order.len());
            self.request.netclass_order.insert(net.name.clone(), order);
            let pass = self.pass(id);
            // The plane that the most islands can be reached beside.
            let reached = |layers: &Vec<String>| {
                let within = |terminal: &Terminal| {
                    terminal.layers.iter().any(|layer| layers.contains(layer))
                };
                groups
                    .iter()
                    .filter(|group| group.iter().any(within))
                    .count()
            };
            let allowed_layers = beside_ground
                .iter()
                .filter(|_| pass == Pass::Fast)
                .rev()
                .max_by_key(|layers| (reached(layers), layers.len()))
                .cloned();
            self.request.nets.push(Net {
                name: net.name.clone(),
                pass,
                allowed_layers,
                width_nm: rules.width,
                clearance_nm: rules.clearance,
                via_diameter_nm: rules.via_diameter,
                via_drill_nm: rules.via_drill,
                groups,
                ..Net::default()
            });
        }
        Ok(())
    }

    /// Whether a net has a plane that its only island with pads does not reach.
    fn is_loose(&self, all: &[Vec<usize>], island: &[usize]) -> bool {
        let planes = |pieces: &[usize]| -> BTreeSet<usize> {
            let planes = pieces
                .iter()
                .map(|&piece| &self.pieces[piece])
                .filter(|piece| {
                    piece.copper.iter().all(|(layer, _)| {
                        let layer = &self.request.layers[*layer];
                        !self.request.routing_layers.contains(layer)
                    })
                });
            planes.filter_map(|piece| piece.pour).collect()
        };
        let reached = planes(island);
        self.options.connection.is_none()
            && all
                .iter()
                .flat_map(|pieces| planes(pieces))
                .any(|zone| !reached.contains(&zone))
    }

    /// The net that two pads share.
    fn connected_net(&self, pads: [usize; 2]) -> Result<Option<NetId>, Error> {
        let [from, to] = pads.map(|pad| self.board.pads.get(pad).and_then(|pad| pad.net));
        if from.is_none() || from != to || pads[0] == pads[1] {
            return Err(Error::Invalid(format!(
                "pads {} and {} are not two pads of one net",
                pads[0], pads[1]
            )));
        }
        Ok(from)
    }

    /// Whether an island has a pad that is to be connected.
    fn wants(&self, island: &[usize]) -> bool {
        island.iter().any(|&piece| {
            let pad = self.pieces[piece].pad;
            pad.is_some_and(|pad| {
                let chosen = self.options.connection;
                chosen.is_none_or(|pads| pads.contains(&pad))
            })
        })
    }

    fn terminals(
        &self,
        island: &[usize],
        fanouts: &BTreeMap<usize, crate::protocol::Fanout>,
    ) -> Vec<Terminal> {
        let board = self.board;
        island
            .iter()
            .filter_map(|&piece| self.pieces[piece].pad)
            .filter_map(|index| {
                let pad = &board.pads[index];
                let layers: Vec<String> = self
                    .layers
                    .iter()
                    .filter(|&&layer| pad.copper_on(layer).is_some())
                    .map(|layer| layer.key())
                    .collect();
                let usable = layers
                    .iter()
                    .any(|layer| self.request.routing_layers.contains(layer));
                usable.then(|| Terminal {
                    x_nm: pad.position.x,
                    y_nm: pad.position.y,
                    pad_id: Some(format!("pad:{index}")),
                    breakout_axis: packages::breakout(board, index),
                    fanout: fanouts.get(&index).copied().filter(|_| layers.len() == 1),
                    layers,
                    via_only: false,
                })
            })
            .collect()
    }

    fn skip(&mut self, net: NetId, reason: &str) {
        let name = self.name(Some(net));
        if !name.is_empty() && self.request.nets.iter().any(|other| other.name == name) {
            self.skipped.entry(net).or_insert_with(|| reason.to_owned());
        }
    }

    fn pairs(&mut self) {
        if self.options.pairs == Pairs::Single {
            return;
        }
        let pairs = if self.board.diff_pairs.is_empty() {
            infer_diff_pairs(self.board)
        } else {
            self.board.diff_pairs.clone()
        };
        let mut used = BTreeSet::new();
        for pair in pairs {
            let members = [pair.positive, pair.negative];
            let nets = members.map(|member| {
                let name = self.name(Some(member));
                self.request
                    .nets
                    .iter()
                    .position(|net| net.name == name && !name.is_empty())
            });
            let reason = match (self.options.pairs, nets) {
                (_, [None, None]) => continue,
                (Pairs::Skip | Pairs::Single, _) => {
                    "Half of a differential pair, and the options have no gap for pairs"
                }
                (Pairs::Coupled { .. } | Pairs::ByRules, [Some(positive), Some(negative)])
                    if members.iter().all(|&member| used.insert(member)) =>
                {
                    let copper = self
                        .pieces
                        .iter()
                        .any(|piece| piece.pad.is_none() && members.contains(&piece.net));
                    if copper {
                        "Half of a differential pair that is partly routed"
                    } else {
                        let result = self.couple(&pair, [positive, negative]);
                        if let Err(reason) = result {
                            for member in members {
                                self.skip(member, &reason);
                            }
                        }
                        continue;
                    }
                }
                _ => "Half of a differential pair whose other half is not in the job",
            };
            for member in members {
                self.skip(member, reason);
            }
        }
    }

    /// Makes a pair of two nets, or says why the rules of the board do not allow it.
    fn couple(&mut self, pair: &DiffPair, nets: [usize; 2]) -> Result<(), String> {
        let members = [pair.positive, pair.negative];
        let sizes = members.map(|member| self.rules(member).pair);
        let given = nets.map(|net| self.options.impedance.get(&self.request.nets[net].name));
        let gaps = given.map(|sizes| {
            let gap = |size: &Impedance| Some((size.layer.key(), size.gap?));
            let sizes = sizes.into_iter().flatten();
            sizes.filter_map(gap).collect::<BTreeMap<String, i64>>()
        });
        if gaps[0] != gaps[1] {
            return Err("Its two nets have different gaps for their impedance".to_owned());
        }
        let [layer_gaps_nm, _] = gaps;
        let gap = match (self.options.pairs, sizes) {
            (Pairs::Coupled { gap }, _) => gap,
            (_, [Some(first), Some(second)]) if first == second => {
                for net in nets {
                    self.request.nets[net].width_nm = first.width;
                }
                first.gap
            }
            (_, [Some(_), Some(_)]) => {
                return Err("The rules of its two nets have different sizes for pairs".to_owned());
            }
            _ => match layer_gaps_nm.values().max() {
                Some(&gap) => gap,
                None => {
                    return Err(
                        "Half of a differential pair, and its rules have no width and gap for pairs"
                            .to_owned(),
                    );
                }
            },
        };
        let mut request = DifferentialPair {
            id: format!("pair:{}", self.request.differential_pairs.len()),
            positive_net: self.request.nets[nets[0]].name.clone(),
            negative_net: self.request.nets[nets[1]].name.clone(),
            gap_nm: gap,
            layer_gaps_nm,
            ..DifferentialPair::default()
        };
        let applied = lengths::applied(self.board);
        for (rule, governed) in &applied {
            let covered = members
                .iter()
                .filter(|member| governed.contains(member))
                .count();
            let is_length = rule.kind == LengthRuleKind::Length;
            // A rule within pairs has no say over how long they are.
            if covered == 0 || is_length && rule.within_pairs || !is_length && covered < 2 {
                continue;
            }
            let limits = lengths::Limits::of(rule)
                .map_err(|reason| format!("The rule {} is not met: {reason}", rule.name))?;
            match rule.kind {
                LengthRuleKind::Length => {
                    request.min_length_nm = request.min_length_nm.max(limits.min);
                    request.max_length_nm = least(request.max_length_nm, limits.max);
                }
                LengthRuleKind::Skew | LengthRuleKind::Matched => {
                    request.max_skew_nm =
                        least(request.max_skew_nm, limits.max.or(limits.tolerance));
                }
                LengthRuleKind::Delay => {}
            }
        }
        if let (Some(min), Some(max)) = (request.min_length_nm, request.max_length_nm)
            && min > max
        {
            return Err("The length rules of its two nets contradict each other".to_owned());
        }
        for net in nets {
            let offset = self.length_inside(&self.request.nets[net].groups);
            let net = &mut self.request.nets[net];
            net.pass = Pass::Fast;
            net.length_offset_nm = offset;
        }
        self.request
            .protected_nets
            .extend([request.positive_net.clone(), request.negative_net.clone()]);
        self.request.differential_pairs.push(request);
        Ok(())
    }

    /// Lets nets join their pours with a via.
    fn pours(&mut self) {
        let islands = islands::islands(&self.pieces, &self.claims);
        let geometry = Geometry::new(&self.request);
        let mut additions = Vec::new();
        for (index, net) in self.request.nets.iter().enumerate() {
            let Some(id) = self
                .names
                .iter()
                .position(|name| *name == Some(net.name.as_str()))
            else {
                continue;
            };
            let mut search = islands::Taps::new(&self.request, &geometry, net);
            let points: Vec<Vec<Point>> = net
                .groups
                .iter()
                .map(|group| group.iter().map(Terminal::position).collect())
                .collect();
            let mut group = 0;
            for island in islands.get(&id).into_iter().flatten() {
                let has_pad = self.wants(island);
                if !has_pad && self.options.connection.is_some() {
                    continue;
                }
                let own = has_pad.then_some(group);
                group += usize::from(has_pad);
                for &piece in island {
                    let piece = &self.pieces[piece];
                    let (Some(zone), Some((layer, area))) = (piece.pour, piece.copper.first())
                    else {
                        continue;
                    };
                    let forbidden = if piece.unfilled {
                        stronger(&self.claims, zone, *layer)
                    } else {
                        Vec::new()
                    };
                    let others = points.iter().enumerate();
                    let others = others.filter(|(other, _)| Some(*other) != own);
                    let taps = search.find(
                        *layer,
                        area,
                        &forbidden,
                        others.map(|(_, points)| points.as_slice()),
                    );
                    if !taps.is_empty() {
                        additions.push((index, own, taps));
                    }
                }
            }
        }
        drop(geometry);
        for (net, own, taps) in additions {
            let groups = &mut self.request.nets[net].groups;
            match own {
                Some(group) => {
                    let room = MAX_TERMINALS.saturating_sub(groups[group].len());
                    groups[group].extend(taps.into_iter().take(room));
                }
                None if groups.len() < MAX_GROUPS => groups.push(taps),
                None => {}
            }
        }
        for net in std::mem::take(&mut self.loose) {
            let name = self.name(Some(net));
            let mut nets = self.request.nets.iter();
            if nets.any(|other| other.name == name && other.groups.len() == 1) {
                self.skip(net, "There is no place for a via to its plane");
            }
        }
    }

    fn capacitors(&mut self) {
        let mut pairs: Vec<(usize, usize)> = self
            .options
            .capacitors
            .iter()
            .map(|&[pin, capacitor]| (pin, capacitor))
            .filter(|(pin, _)| *pin < self.board.pads.len())
            .collect();
        if self.options.capacitors_first {
            let found = packages::capacitors(self.board, |net| self.pass(net) == Pass::Power);
            let free = |&(a, b): &(usize, usize)| {
                let taken = pairs.iter().flat_map(|&(pin, capacitor)| [pin, capacitor]);
                !taken.clone().any(|pad| pad == a) && !taken.clone().any(|pad| pad == b)
            };
            let found: Vec<_> = found.into_iter().filter(free).collect();
            pairs.extend(found);
        }
        let mut seen = BTreeSet::new();
        for (pin, capacitor) in pairs {
            if !seen.insert((pin, capacitor)) {
                continue;
            }
            let name = self.name(self.board.pads[pin].net);
            let on_top = packages::surface_layer(self.board, pin).map(Layer::key);
            if !on_top.is_some_and(|layer| self.request.routing_layers.contains(&layer)) {
                continue;
            }
            let ids = [pin, capacitor].map(|pad| format!("pad:{pad}"));
            let Some(net) = self.request.nets.iter_mut().find(|net| net.name == name) else {
                continue;
            };
            let groups = ids.each_ref().map(|id| {
                net.groups.iter().position(|group| {
                    group
                        .iter()
                        .any(|terminal| terminal.pad_id.as_ref() == Some(id))
                })
            });
            if groups[0].is_some()
                && groups[1].is_some()
                && groups[0] != groups[1]
                && net.decoupling.len() < MAX_CAPACITORS
            {
                let [ic_pad_id, capacitor_pad_id] = ids;
                net.decoupling.push(Decoupling {
                    id: format!("{ic_pad_id}/{capacitor_pad_id}"),
                    ic_pad_id,
                    capacitor_pad_id,
                });
            }
        }
    }
}

/// The shapes that have points.
fn regions<P: AsRef<[Point]>>(
    copper: impl IntoIterator<Item = (usize, P)>,
) -> Vec<(usize, Region)> {
    copper
        .into_iter()
        .filter_map(|(layer, ring)| Some((layer, Region::ring(ring.as_ref())?)))
        .collect()
}

fn least(a: Option<i64>, b: Option<i64>) -> Option<i64> {
    a.into_iter().chain(b).min()
}

/// What a keep-out is for. `None`: neither tracks nor vias.
fn blocks(keepout: ecad_model::board::KeepOut) -> Option<Blocks> {
    match (keepout.tracks, keepout.vias) {
        (true, true) => Some(Blocks::All),
        (true, false) => Some(Blocks::Tracks),
        (false, true) => Some(Blocks::Vias),
        (false, false) => None,
    }
}

/// Whether a zone is a pour that gives way to new tracks. A fixed area of copper is stored as a zone
/// whose fill is its outline, with the same holes.
fn is_pour(zone: &ecad_model::board::Zone) -> bool {
    let fixed = matches!(
        zone.fill.as_slice(),
        [only] if only.outline == zone.outline && only.holes == zone.holes
    );
    zone.keepout.is_none() && zone.component.is_none() && !fixed
}
