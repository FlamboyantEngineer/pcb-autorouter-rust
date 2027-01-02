//! From a board of `ecad-model` to a routing job, and from the reply back to tracks and vias.

mod areas;
mod checked;
mod connect;
#[cfg(feature = "edit")]
mod edit;
mod electrical;
mod islands;
mod lengths;
mod movable;
#[cfg(feature = "edit")]
mod optimize;
mod packages;
mod pins;
mod pours;
mod reason;
mod select;
mod shapes;
mod stitch_checks;

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashMap};

use ecad_model::board::{
    Board, ComponentId, DiffPair, LengthRuleKind, NetId, Track, Via, ViaMask, ViaProtection,
};
use ecad_model::geometry::{Contour, Shape};
use ecad_model::layer::{Layer, LayerSpan};
use ecad_model::length::infer_diff_pairs;
use ecad_model::outline::{board_polygons, board_regions};
pub use ecad_model::rules::NetRule;
use ecad_model::rules::Rules;

use serde::{Deserialize, Serialize};

#[cfg(feature = "edit")]
pub use edit::{Autoroute, OnProgress};
pub use electrical::electrical_report;

use crate::error::Error;
use crate::geometry::{Bounds, Geometry};
use crate::protocol::{
    Backend, Blocks, CornerGuard, Costs, Decoupling, DifferentialPair, Drill, Electrical, Net,
    Obstacle, Pass, Point, Polygon, Reply, Request, StraightTrack, Terminal,
};
use areas::Area;
pub use checked::{Routed, route_board, route_board_with};
pub use connect::NoConnection;
use islands::{Claim, Piece, stronger};
pub use lengths::Impedance;
pub use movable::Movable;
#[cfg(feature = "edit")]
pub use optimize::{TrackOptimization, optimize_tracks};
pub use packages::PackageKind;
pub use pins::{PadDistance, RoutedDistance, closest_pads, pin_distance};
use pours::ZoneRules;
pub use pours::{
    PadJoin, Pour, PourRules, PourSettings, Thermal, add_pours, fill_pours, suggest_pours,
};
pub use reason::{BoardError, LengthRuleProblem, OpenReason, PathProblem, SizeProblem};
pub use select::{NetKind, NetSelect, Unmatched, UnmatchedIn, UnmatchedKind};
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

fn board_pairs(board: &Board) -> Cow<'_, [DiffPair]> {
    if board.diff_pairs.is_empty() {
        Cow::Owned(infer_diff_pairs(board))
    } else {
        Cow::Borrowed(&board.diff_pairs)
    }
}

/// What to do with differential pairs. They come from [`Board::diff_pairs`], or from the net names when
/// that is empty.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Pairs {
    /// Leave them open. [`Plan::skipped`] names them.
    #[default]
    Skip,
    /// Side by side, with a space between the tracks.
    Coupled {
        /// The space of all pairs, edge to edge, in nanometres. `None`: that of the class of each pair in
        /// [`BoardOptions::class_gaps`], or else the width and the space in the [rules](NetRule::pair) of its nets.
        gap: Option<i64>,
    },
    /// As two nets that have nothing to do with each other.
    Single,
}

/// How to route a board.
///
/// As JSON it is an object with these fields. One that is not there has its default, and an unknown one is an error.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct BoardOptions {
    /// Sizes for nets without their own. The board model has none, so they come from you or from the
    /// [`Rules`] of a reader.
    pub rules: NetRule,
    /// Sizes for net classes, by name. The first of [`Net::all_classes`](ecad_model::board::Net::all_classes) that has
    /// some counts. The names of nets and classes here and below can have `*` and `?` as in [`NetSelect::Name`], and
    /// a net can be named by the part after the last `/`: the whole name counts first, then that part, then the
    /// pattern with the most letters. [`unmatched`](Self::unmatched) has the names that no net has.
    pub class_rules: BTreeMap<String, NetRule>,
    /// Sizes for nets, by name. They win over those of the class.
    pub net_rules: BTreeMap<String, NetRule>,
    /// The space between the two tracks of a pair, by net class, in nanometres.
    pub class_gaps: BTreeMap<String, i64>,
    /// Net classes to route first within a pass, in this order.
    pub class_order: Vec<String>,
    /// The outline to route in, as an index into [`Board::outlines`], for a panel or a file with several boards. Pads
    /// and copper on the others do not count as open. `None` is an error when there are several. Pours are filled on
    /// all of them.
    pub outline: Option<usize>,
    /// The nets to route. The copper of all others stays and is in the way.
    pub nets: NetSelect,
    /// Route only between these two pads, as indices into [`Board::pads`], in place of `nets`. The rest of their
    /// net stays as it is.
    pub connection: Option<[usize; 2]>,
    /// Tracks and vias on the board that may shift to make room.
    pub movable: Option<Movable>,
    /// What nets are for, where their names do not say it, such as a ground with a name of its own. It counts for
    /// everything that looks at the kind: the passes, planes, capacitors, [`NetSelect::Kind`] and [`suggest_pours`].
    pub kinds: BTreeMap<NetId, NetKind>,
    /// The pass of nets where that of their kind is wrong.
    pub passes: BTreeMap<NetId, Pass>,
    /// Layers for new tracks. `None`: all without a plane. An inner layer with a pour and no tracks is a plane.
    pub routing_layers: Option<Vec<Layer>>,
    /// Pitch of the grid for tracks and vias.
    pub grid: i64,
    /// Pitch for the corners of tracks, for X and Y. Each must divide `grid`. A pair whose gap does not fit the grid
    /// needs a finer one here. `None`: a tenth of `grid`, when that is a whole number.
    pub track_grid: Option<[i64; 2]>,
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
    /// Additional track-to-track separation, by exact signal name, in nanometres.
    pub track_spacing_nm: BTreeMap<String, i64>,
    /// Connect ground fills beside pair transitions or along named signals.
    pub ground_vias: Option<crate::GroundViaRule>,
    /// A supply pin and its capacitor, as indices into [`Board::pads`], to connect with each other first. They are in
    /// addition to those that `capacitors_first` finds.
    pub capacitors: Vec<[usize; 2]>,
    /// What parts are, as indices into [`Board::components`], where the names of their footprints and the places of
    /// their pads do not say it. The way out of their pads depends on it.
    pub packages: BTreeMap<ComponentId, PackageKind>,
    /// Connect a supply pin to the capacitor beside it first.
    pub capacitors_first: bool,
    /// Nets with a set impedance, by name, with the sizes for each layer that they may use.
    pub impedance: BTreeMap<String, Vec<Impedance>>,
    /// Do not look at the length rules of the board, except for pairs.
    pub ignore_length_rules: bool,
    /// Where the search runs.
    pub backend: Backend,
    /// What vias, turns and layers cost. The names of layers are those of [`Layer::key`].
    pub costs: Costs,
    /// How many times the job may take up its own copper. At most 64.
    pub max_ripups: usize,
    /// Lay the nets at once and let them give way to each other, before what is left is tried one by one.
    pub negotiate: bool,
    /// Look for simpler routes afterwards.
    pub optimize: bool,
    /// Time for the routing, in milliseconds: see [`Request::time_limit_ms`]. [`route_board`] shares it between its
    /// jobs, and when it is over it only makes sure that the pours stay whole. `None`: no limit.
    pub time_limit_ms: Option<u32>,
    /// Keep fast nets on layers beside a ground plane, when the board has one. All tracks of a net use the same
    /// plane, so a via does not change it.
    pub fast_beside_ground: bool,
    /// The solder mask over new vias, on top and at the bottom.
    pub via_mask: [ViaMask; 2],
    /// How the holes of new vias are closed.
    pub via_protection: ViaProtection,
    /// How [`fill_pours`] fills pours that say nothing else in [`Zone::settings`](ecad_model::board::Zone::settings).
    pub pours: PourRules,
    /// What is different for single pours, as indices into [`Board::zones`]. It counts before what the zones say.
    pub zone_pours: BTreeMap<usize, PourSettings>,
    /// What is known about the signals, by exact net name, so that tracks keep away from those that disturb them. The
    /// layers across and the planes come from the board when [`Electrical::stack`] has none.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub electrical: Option<Electrical>,
}

impl Default for BoardOptions {
    /// [`NetRule::default`], all nets on a 0.1 mm grid, 0.3 mm to the edge, 0.25 mm between holes and from holes to
    /// copper, no pairs.
    fn default() -> Self {
        Self {
            rules: NetRule::default(),
            class_rules: BTreeMap::new(),
            net_rules: BTreeMap::new(),
            class_gaps: BTreeMap::new(),
            class_order: Vec::new(),
            outline: None,
            nets: NetSelect::All,
            connection: None,
            movable: None,
            kinds: BTreeMap::new(),
            passes: BTreeMap::new(),
            routing_layers: None,
            grid: 100_000,
            track_grid: None,
            grid_origin: ecad_model::Point::ZERO,
            edge_clearance: 300_000,
            hole_to_hole: 250_000,
            hole_to_copper: 250_000,
            vias_in_pads: Vec::new(),
            pairs: Pairs::Skip,
            track_spacing_nm: BTreeMap::new(),
            ground_vias: None,
            capacitors: Vec::new(),
            packages: BTreeMap::new(),
            capacitors_first: true,
            impedance: BTreeMap::new(),
            ignore_length_rules: false,
            backend: Backend::Auto,
            costs: Costs::default(),
            max_ripups: 3,
            negotiate: true,
            optimize: true,
            time_limit_ms: None,
            fast_beside_ground: true,
            via_mask: [ViaMask::Covered; 2],
            via_protection: ViaProtection::default(),
            pours: PourRules::default(),
            zone_pours: BTreeMap::new(),
            electrical: None,
        }
    }
}

impl From<&Rules> for BoardOptions {
    /// The defaults with the sizes and distances of a board.
    fn from(rules: &Rules) -> Self {
        Self {
            rules: rules.default,
            class_rules: rules.classes.clone(),
            edge_clearance: rules.edge_clearance,
            hole_to_hole: rules.hole_to_hole,
            ..Self::default()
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
            rules.track_width = width;
            if let Some(pair) = &mut rules.pair {
                pair.width = width;
            }
        }
    }
}

/// A net that has open connections and is not in the job.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct Skipped {
    /// The net.
    pub net: NetId,
    /// Why.
    pub reason: OpenReason,
}

/// A routing job for a board.
///
/// Ids in the request say what an item is: `pad:4`, `track:0`, `via:2`, `zone:1`, `graphic:7`, `text:3` and
/// `hole:5` are indices into the lists of the board.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct Plan {
    /// The job. Change it as you like before you route it.
    pub request: Request,
    /// Nets that stay as they are.
    pub skipped: Vec<Skipped>,
    /// Names in the options that no net of the board has, see [`BoardOptions::unmatched`].
    pub unmatched: Vec<Unmatched>,
    /// [`BoardOptions::via_mask`].
    pub via_mask: [ViaMask; 2],
    /// [`BoardOptions::via_protection`].
    pub via_protection: ViaProtection,
}

fn model_via(via: &crate::Via, net: NetId, mask: [ViaMask; 2], protection: ViaProtection) -> Via {
    Via {
        position: shapes::model_point(via.at),
        diameter: via.diameter_nm,
        drill: via.drill_nm,
        span: LayerSpan::THROUGH,
        net: Some(net),
        mask,
        layer_diameters: Vec::new(),
        protection,
        component: None,
        id: None,
    }
}

impl Plan {
    /// Makes the job for all connections of a board that are still open.
    ///
    /// # Errors
    ///
    /// [`Error::Board`] when the board has no outline, or several and [`BoardOptions::outline`] names none of them, or
    /// when nothing can be routed on it.
    pub fn new(board: &Board, options: &BoardOptions) -> Result<Self, Error> {
        Planner::new(board, options).plan(true)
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
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        reply.visit_copper(
            |_, _, track| {
                let (Some(&layer), Some(&net)) = (
                    layers.get(track.layer.as_str()),
                    nets.get(track.net.as_str()),
                ) else {
                    return;
                };
                tracks.push(Track {
                    layer,
                    width: track.width_nm,
                    shape: Shape::Line {
                        start: shapes::model_point(track.start),
                        end: shapes::model_point(track.end),
                    },
                    net: Some(net),
                    component: None,
                    id: None,
                });
            },
            |via| {
                if let Some(&net) = nets.get(via.net.as_str()) {
                    vias.push(model_via(via, net, self.via_mask, self.via_protection));
                }
            },
        );
        (tracks, vias)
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

/// The corners of an outline that can be in a request.
fn edge(outline: &Contour) -> Result<Polygon, BoardError> {
    let edge = shapes::ring(outline);
    if edge.len() < 3 || !edge.iter().all(|&at| LIMIT.contains(at)) {
        return Err(BoardError::OutlineShape);
    }
    Ok(edge)
}

struct Planner<'a> {
    board: &'a Board,
    options: &'a BoardOptions,
    layers: Vec<Layer>,
    request: Request,
    /// Net names that belong to one net only. Copper of other nets keeps everything away.
    names: Vec<Option<&'a str>>,
    /// The sizes of each net.
    sizes: Vec<NetRule>,
    /// Copper with a net.
    pieces: Vec<Piece>,
    claims: Vec<Claim>,
    skipped: BTreeMap<NetId, OpenReason>,
    /// Nets in one piece that only need a via to their plane.
    loose: BTreeSet<NetId>,
    kinds: Vec<NetKind>,
    /// The boards beside the one of [`BoardOptions::outline`].
    others: Vec<Region>,
}

impl<'a> Planner<'a> {
    /// Without an outline. [`edge`](Self::edge) adds it.
    fn new(board: &'a Board, options: &'a BoardOptions) -> Self {
        let layers = board.copper_layers();
        let mut request =
            Request::new(Vec::new(), layers.iter().map(|layer| layer.key()).collect());
        request.backend = options.backend;
        request.grid_nm = options.grid;
        // For pads beside each other that have their middle off the grid.
        let finer = (options.grid % 10 == 0).then_some([options.grid / 10; 2]);
        request.track_grid_nm = options.track_grid.or(finer);
        request.grid_origin_nm = point(options.grid_origin);
        request.edge_clearance_nm = options.edge_clearance;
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
        request.costs = options.costs.clone();
        request
            .track_spacing_nm
            .clone_from(&options.track_spacing_nm);
        request.time_limit_ms = options.time_limit_ms;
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
        let others = options.outline.map(|own| {
            let regions = board_polygons(&board.outlines, &board.cutouts);
            let others = regions.iter().enumerate();
            others
                .filter(|(index, _)| *index != own)
                .filter_map(|(_, polygon)| Region::polygon(polygon))
                .collect()
        });
        let mut planner = Self {
            board,
            options,
            layers,
            request,
            names,
            sizes: board.nets.iter().map(|net| options.sizes(net)).collect(),
            pieces: Vec::new(),
            claims: Vec::new(),
            skipped: BTreeMap::new(),
            loose: BTreeSet::new(),
            kinds: options.net_kinds(board),
            others: others.unwrap_or_default(),
        };
        planner.request.routing_layers = planner.routing_layers();
        planner
    }

    /// Puts the outline to route in into the request.
    fn edge(&mut self) -> Result<(), BoardError> {
        let board = self.board;
        let regions = board_regions(&board.outlines, &board.cutouts);
        let count = regions.len();
        let region = match (self.options.outline, regions.as_slice()) {
            (None, [region]) => region,
            (None, _) => return Err(BoardError::Outlines { count }),
            (Some(outline), regions) => {
                (regions.get(outline)).ok_or(BoardError::NoSuchOutline { outline, count })?
            }
        };
        let outline = &board.outlines[region.outline];
        // A notch is a cut-out that crosses the edge.
        let cutouts: Vec<_> = (region.cutouts.iter())
            .chain(&region.notches)
            .map(|&index| &board.cutouts[index])
            .collect();
        self.request.outline = edge(outline)?;
        self.request.cutouts = cutouts.iter().map(|cutout| shapes::ring(cutout)).collect();
        if shapes::has_arcs(outline) || cutouts.iter().any(|cutout| shapes::has_arcs(cutout)) {
            let clearance = self
                .options
                .edge_clearance
                .saturating_add(shapes::TOLERANCE);
            self.request.edge_clearance_nm = clearance;
        }
        Ok(())
    }

    /// Whether a pad is on another board than the one to route.
    fn is_elsewhere(&self, pad: usize) -> bool {
        let at = self.board.pads.get(pad).map(|pad| point(pad.position));
        at.is_some_and(|at| self.others.iter().any(|other| other.covers(at)))
    }

    /// The copper of the board as obstacles, without its pours.
    fn copper(&mut self) {
        self.pads();
        self.tracks();
        self.vias();
        self.drawings();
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
        // A number that no request can hold is no reason to refuse the board.
        let clearance_nm = net.map_or(0, |net| self.rules(net).clearance.clamp(0, MAX_TRACK));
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
            && !(self.others.iter()).any(|other| {
                let mut copper = piece.copper.iter();
                copper.all(|(_, area)| area.corners_in(other))
            })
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
        land_diameter_nm: Option<i64>,
        id: Option<&str>,
    ) {
        let net = self.name(net).to_owned();
        let at = point(at);
        if drill.diameter <= 0 || !LIMIT.contains(at) {
            return;
        }
        let diameter = drill.slot_length.unwrap_or(0).max(drill.diameter);
        self.request.drills.push(Drill {
            at,
            land_diameter_nm,
            diameter_nm: diameter.min(2 * MAX_COORDINATE),
            reusable: reusable && !net.is_empty() && drill.slot_length.is_none(),
            net,
            item_id: id.map(str::to_owned),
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
                    Some(&id),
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
            let land = self
                .options
                .ground_vias
                .as_ref()
                .filter(|rule| through && rule.net == self.name(via.net))
                .and_then(|_| {
                    self.layers
                        .iter()
                        .filter_map(|&layer| via.land_on(layer))
                        .max()
                })
                .filter(|&size| (via.drill..=2 * MAX_COORDINATE).contains(&size));
            self.drill(via.position, &drill, via.net, through, land, Some(&id));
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
                            apart: ZoneRules::of(self.options, index, zone).is_apart(),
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
            let polygon = shapes::ring(&Contour::rect(bounds.min, bounds.max));
            for layer in self.indices(text.layer) {
                self.obstacle(&format!("text:{index}"), layer, None, polygon.clone());
            }
        }
        for (index, hole) in self.board.holes.iter().enumerate() {
            if hole.drill.diameter <= 0 {
                continue;
            }
            let id = format!("hole:{index}");
            let polygon = shapes::hole(&hole.drill, hole.position, 0.0);
            for layer in 0..self.layers.len() {
                if hole
                    .span
                    .is_none_or(|span| span.contains(self.layers[layer]))
                {
                    self.hole(&id, layer, None, polygon.clone());
                }
            }
            self.drill(
                hole.drill.center(hole.position, 0.0),
                &hole.drill,
                None,
                false,
                None,
                Some(&id),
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

    /// All boards without their edges. Without an outline it is the box of the copper and of the pours.
    fn inside(&self) -> Result<Area, BoardError> {
        let board = self.board;
        let mut inside = Area::default();
        if board.outlines.is_empty() {
            let pours = board.zones.iter().filter(|zone| is_pour(zone));
            let pours = pours.map(|zone| shapes::ring(&zone.outline));
            let copper = self.request.obstacles.iter().map(|item| &item.polygon);
            let corners: Polygon = copper.flatten().copied().chain(pours.flatten()).collect();
            if !corners.is_empty() {
                let Bounds { min, max } = Bounds::polygon(&corners);
                let sides = [min, [max[0], min[1]], max, [min[0], max[1]]];
                inside = Area::union([sides.as_slice()]);
            }
            return Ok(inside);
        }
        for polygon in board_polygons(&board.outlines, &board.cutouts) {
            edge(&polygon.outline)?;
            let arcs = std::iter::once(&polygon.outline)
                .chain(&polygon.holes)
                .any(shapes::has_arcs);
            let slack = if arcs { shapes::TOLERANCE } else { 0 };
            let clearance = self.options.edge_clearance.saturating_add(slack);
            inside = inside.plus(&Area::polygon(&polygon).grow(-clearance));
        }
        Ok(inside)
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
    fn rules(&self, net: NetId) -> NetRule {
        *self.sizes.get(net).unwrap_or(&self.options.rules)
    }

    fn approve_vias_in_pads(&mut self) {
        if self.options.vias_in_pads.is_empty() {
            return;
        }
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
    }

    fn plan(mut self, include_fills: bool) -> Result<Plan, Error> {
        if self.request.routing_layers.is_empty() {
            return Err(BoardError::NoTrackLayer.into());
        }
        self.edge()?;
        self.signals();
        // Before anything is measured with these numbers.
        crate::validate::validate(&self.request).map_err(Error::Invalid)?;
        self.pads();
        self.approve_vias_in_pads();
        self.tracks();
        self.vias();
        self.zones();
        self.drawings();
        self.nets()?;
        let rules = if self.options.ignore_length_rules
            && !matches!(self.options.pairs, Pairs::Coupled { .. })
        {
            Vec::new()
        } else {
            lengths::applied(self.board)
        };
        self.pairs(&rules);
        self.impedances();
        self.length_rules(&rules);
        self.pours();
        self.capacitors();
        self.movable();
        self.ground_rules()?;
        if include_fills {
            self.ground_planes();
        }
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
            unmatched: self.options.unmatched(self.board),
            via_mask: self.options.via_mask,
            via_protection: self.options.via_protection,
            request: self.request,
            skipped: self
                .skipped
                .into_iter()
                .map(|(net, reason)| Skipped { net, reason })
                .collect(),
        })
    }

    fn ground_rules(&mut self) -> Result<(), Error> {
        let Some(rule) = &self.options.ground_vias else {
            return Ok(());
        };
        for name in std::iter::once(&rule.net).chain(rule.fences.keys()) {
            if !self.names.contains(&Some(name.as_str())) {
                return Err(Error::Invalid(crate::Invalid::new(
                    crate::RequestPart::GroundVias,
                    format!("ground stitching needs one board net named {name}"),
                )));
            }
        }
        let mut rule = rule.clone();
        if rule.clearance_nm >= 0
            && let Some(index) = self.names.iter().position(|&name| name == Some(&rule.net))
        {
            rule.clearance_nm = rule.clearance_nm.max(self.rules(index).clearance);
        }
        self.request.ground_vias = Some(rule);
        Ok(())
    }

    /// Keep the actual fill, including voids. A zone outline alone cannot
    /// tell whether a via would connect two planes.
    fn ground_planes(&mut self) {
        let Some(rule) = &self.request.ground_vias else {
            return;
        };
        for (layer, area) in ground_fills(self.board, rule) {
            let Some(polygon) = shapes::clip(shapes::slit(area), LIMIT) else {
                continue;
            };
            if polygon.len() < 3 || shapes::double_area(&polygon) == 0 {
                continue;
            }
            self.request.obstacles.push(Obstacle {
                net: rule.net.clone(),
                layer,
                polygon,
                zone: true,
                ..Obstacle::default()
            });
        }
    }

    /// The open nets, each with its islands.
    fn nets(&mut self) -> Result<(), Error> {
        let fanouts = packages::fanouts(self.board, &self.options.packages);
        let islands = islands::islands(&self.pieces, &self.claims);
        // Pads that should have copper, but whose shape is nothing or far away.
        let known: BTreeSet<usize> = self.pieces.iter().filter_map(|piece| piece.pad).collect();
        let mut shapeless: BTreeMap<NetId, usize> = BTreeMap::new();
        for (index, pad) in self.board.pads.iter().enumerate() {
            let copper = self
                .layers
                .iter()
                .any(|&layer| pad.copper_on(layer).is_some());
            let meant = match self.options.connection {
                Some(pads) => pads.contains(&index),
                None => copper && !self.is_elsewhere(index),
            };
            let there = known.contains(&index) && LIMIT.contains(point(pad.position));
            if let Some(net) = pad.net.filter(|_| meant && !there) {
                shapeless.entry(net).or_insert(index);
            }
        }
        let chosen: BTreeSet<NetId> = match self.options.connection {
            Some(pads) => [self.connected_net(pads)?].into(),
            None => self.options.nets.find(self.board, &self.kinds),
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
                self.skipped.insert(id, OpenReason::NoName);
            }
            let place = |pad: usize| self.board.pads[pad].position;
            if wanted
                && self.names[id].is_some()
                && let Some(&pad) = shapeless.get(&id)
            {
                let at = place(pad);
                (self.skipped).insert(id, OpenReason::PadWithoutCopper { pad, at });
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
            if let Some(empty) = groups.iter().position(Vec::is_empty) {
                let mut pads = islands[empty].iter().map(|&piece| self.pieces[piece].pad);
                if let Some(pad) = pads.find_map(|pad| pad) {
                    let at = place(pad);
                    (self.skipped).insert(id, OpenReason::NoTrackLayer { pad, at });
                }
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
                self.skipped.insert(id, OpenReason::TooManyPads);
                continue;
            }
            let mut rules = self.rules(id);
            if self.layers.len() == 1 {
                // There are no vias, and so nothing that their sizes can say.
                rules.via_diameter = NetRule::default().via_diameter;
                rules.via_drill = NetRule::default().via_drill;
            }
            if let Some(problem) = impossible(&rules) {
                self.skipped.insert(id, OpenReason::Sizes { problem });
                continue;
            }
            let mut order = self.options.class_order.iter();
            let order = order
                .position(|class| net.all_classes().any(|own| select::matches(class, own)))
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
                width_nm: rules.track_width,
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
    fn connected_net(&self, pads: [usize; 2]) -> Result<NetId, Error> {
        let net = connect::shared_net(self.board, pads).ok_or(BoardError::Connection { pads })?;
        if let Some(pad) = pads.into_iter().find(|&pad| self.is_elsewhere(pad)) {
            return Err(BoardError::OtherBoard { pad }.into());
        }
        Ok(net)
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

    fn skip(&mut self, net: NetId, reason: &OpenReason) {
        let name = self.name(Some(net));
        if !name.is_empty() && self.request.nets.iter().any(|other| other.name == name) {
            self.skipped.entry(net).or_insert_with(|| reason.clone());
        }
    }

    fn pairs(&mut self, rules: &[lengths::Applied<'_>]) {
        if self.options.pairs == Pairs::Single {
            return;
        }
        let mut used = BTreeSet::new();
        for pair in board_pairs(self.board).iter() {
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
                (Pairs::Skip | Pairs::Single, _) => OpenReason::PairsNotAsked,
                (Pairs::Coupled { .. }, [Some(positive), Some(negative)])
                    if members.iter().all(|&member| used.insert(member)) =>
                {
                    let copper = self
                        .pieces
                        .iter()
                        .any(|piece| piece.pad.is_none() && members.contains(&piece.net));
                    if copper {
                        OpenReason::PairPartlyRouted
                    } else {
                        let result = self.couple(pair, [positive, negative], rules);
                        if let Err(reason) = result {
                            for member in members {
                                self.skip(member, &reason);
                            }
                        }
                        continue;
                    }
                }
                _ => {
                    for (member, other) in [(0, 1), (1, 0)] {
                        let net = self.name(Some(members[other])).to_owned();
                        self.skip(members[member], &OpenReason::OtherHalfMissing { net });
                    }
                    continue;
                }
            };
            for member in members {
                self.skip(member, &reason);
            }
        }
    }

    /// The space between two nets that the first of their classes has.
    fn gap(&self, members: [NetId; 2]) -> Option<i64> {
        let nets = members.iter().filter_map(|&net| self.board.nets.get(net));
        let mut classes = nets.flat_map(ecad_model::board::Net::all_classes);
        classes
            .find_map(|class| select::find(&self.options.class_gaps, &[class]))
            .copied()
    }

    /// Makes a pair of two nets, or says why the rules of the board do not allow it.
    fn couple(
        &mut self,
        pair: &DiffPair,
        nets: [usize; 2],
        rules: &[lengths::Applied<'_>],
    ) -> Result<(), OpenReason> {
        let members = [pair.positive, pair.negative];
        let sizes = members.map(|member| self.rules(member).pair);
        let gaps = nets.map(|net| {
            let names = select::names(&self.request.nets[net].name);
            let sizes = select::find(&self.options.impedance, &names);
            let gap = |size: &Impedance| Some((size.layer.key(), size.gap?));
            let sizes = sizes.into_iter().flatten();
            sizes.filter_map(gap).collect::<BTreeMap<String, i64>>()
        });
        if gaps[0] != gaps[1] {
            return Err(OpenReason::PairSizesDiffer);
        }
        let [layer_gaps_nm, _] = gaps;
        let own = match self.options.pairs {
            Pairs::Coupled { gap: Some(gap) } => Some(gap),
            Pairs::Coupled { gap: None } | Pairs::Skip | Pairs::Single => self.gap(members),
        };
        let mut width = None;
        let gap = match (own, sizes) {
            (Some(gap), _) => gap,
            (None, [Some(first), Some(second)]) if first == second => {
                width = Some(first.width);
                first.gap
            }
            (None, [Some(_), Some(_)]) => return Err(OpenReason::PairSizesDiffer),
            (None, _) => *layer_gaps_nm.values().max().ok_or(OpenReason::NoPairGap)?,
        };
        let possible = 1..=MAX_TRACK;
        let mut all = layer_gaps_nm.values().copied().chain([gap]);
        let wrong = all.find(|gap| !possible.contains(gap));
        if let Some(gap) = wrong {
            let problem = SizeProblem::Gap { gap };
            return Err(OpenReason::Sizes { problem });
        }
        if let Some(width) = width {
            if !possible.contains(&width) {
                let problem = SizeProblem::TrackWidth { width };
                return Err(OpenReason::Sizes { problem });
            }
            for net in nets {
                self.request.nets[net].width_nm = width;
            }
        }
        let mut request = DifferentialPair {
            id: format!("pair:{}", self.request.differential_pairs.len()),
            positive_net: self.request.nets[nets[0]].name.clone(),
            negative_net: self.request.nets[nets[1]].name.clone(),
            gap_nm: gap,
            layer_gaps_nm,
            ..DifferentialPair::default()
        };
        for (rule, governed) in rules {
            let covered = members
                .iter()
                .filter(|member| governed.contains(member))
                .count();
            let is_length = matches!(rule.kind, LengthRuleKind::Length | LengthRuleKind::Delay);
            // A rule within pairs has no say over how long they are.
            if covered == 0 || is_length && rule.within_pairs || !is_length && covered < 2 {
                continue;
            }
            let problem = |problem| lengths::not_kept(rule, problem);
            let limits = lengths::Limits::of(rule).map_err(problem)?;
            match rule.kind {
                LengthRuleKind::Length => {
                    request.min_length_nm = request.min_length_nm.max(limits.min);
                    request.max_length_nm = least(request.max_length_nm, limits.max);
                }
                LengthRuleKind::Skew | LengthRuleKind::Matched => {
                    let skew = limits
                        .max
                        .or(limits.tolerance)
                        .ok_or_else(|| problem(LengthRuleProblem::NoTolerance))?;
                    request.max_skew_nm = least(request.max_skew_nm, Some(skew));
                }
                LengthRuleKind::Delay => return Err(problem(LengthRuleProblem::Delay)),
            }
        }
        if let (Some(min), Some(max)) = (request.min_length_nm, request.max_length_nm)
            && min > max
        {
            return Err(OpenReason::PairLengthRules);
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
                self.skip(net, &OpenReason::NoPlaneVia);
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
            let found = packages::capacitors(
                self.board,
                |net| self.pass(net) == Pass::Power,
                |net| self.kinds.get(net) == Some(&NetKind::Ground),
            );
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

/// Why no copper can have these sizes.
fn impossible(rules: &NetRule) -> Option<SizeProblem> {
    let size = |n: i64| (1..=MAX_TRACK).contains(&n);
    if !size(rules.track_width) {
        let width = rules.track_width;
        Some(SizeProblem::TrackWidth { width })
    } else if !(0..=MAX_TRACK).contains(&rules.clearance) {
        let clearance = rules.clearance;
        Some(SizeProblem::Clearance { clearance })
    } else if !size(rules.via_diameter) || !(1..rules.via_diameter).contains(&rules.via_drill) {
        Some(SizeProblem::Via {
            diameter: rules.via_diameter,
            drill: rules.via_drill,
        })
    } else {
        None
    }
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

fn ground_fills<'a>(
    board: &'a Board,
    rule: &'a crate::GroundViaRule,
) -> impl Iterator<Item = (String, &'a ecad_model::geometry::Polygon)> {
    board
        .zones
        .iter()
        .filter(move |zone| {
            zone.keepout.is_none()
                && zone
                    .net
                    .and_then(|id| board.nets.get(id))
                    .is_some_and(|net| net.name == rule.net)
                && rule.reference_layers.contains(&zone.layer.key())
        })
        .flat_map(|zone| zone.fill.iter().map(|area| (zone.layer.key(), area)))
}

fn ground_regions(board: &Board, rule: &crate::GroundViaRule) -> [Vec<Region>; 2] {
    // Index the new fill once even for long fences with thousands of sites.
    let mut planes = [Vec::new(), Vec::new()];
    for (layer, area) in ground_fills(board, rule) {
        if let Some(region) = Region::polygon(area) {
            planes[usize::from(layer == rule.reference_layers[1])].push(region);
        }
    }
    planes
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
