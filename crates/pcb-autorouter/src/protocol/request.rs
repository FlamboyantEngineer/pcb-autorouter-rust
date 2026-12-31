use std::collections::{BTreeMap, HashMap, HashSet};

use serde::{Deserialize, Serialize};

use super::{Electrical, Point, Polygon, VERSION};
use crate::octilinear::{TURN_COST, VIA_COST};

/// Where the search runs.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Backend {
    /// The router chooses. It takes the CPU: no measured board was reliably faster on a GPU.
    #[default]
    Auto,
    /// The CPU.
    Cpu,
    /// A GPU. It needs the crate feature `gpu` and an adapter with compute shaders; without
    /// them routing fails with [`Error::Gpu`](crate::Error::Gpu).
    Gpu,
}

/// The three rounds of a job, in the order they run.
#[derive(
    Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize,
)]
#[serde(rename_all = "lowercase")]
pub enum Pass {
    /// Supplies and grounds.
    Power,
    /// Differential pairs, clocks and other signals that need the best layers.
    Fast,
    /// Everything else.
    #[default]
    Other,
}

/// One routing job: the board, the copper on it, the rules and the nets to connect.
///
/// Start from [`Request::new`] and fill in what the board has.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct Request {
    /// Must be [`VERSION`].
    pub version: u32,
    /// Where the search runs.
    pub backend: Backend,
    /// Pitch of the square search grid, 10 µm to 5 mm.
    pub grid_nm: i64,
    /// A point of the grid.
    #[serde(default)]
    pub grid_origin_nm: Point,
    /// Pitch that track corners must keep, for X and Y. Each must divide `grid_nm`. `None`: `grid_nm`.
    #[serde(default)]
    pub track_grid_nm: Option<Point>,
    /// Pitch that via centres must keep, for X and Y. `None`: `grid_nm`.
    #[serde(default)]
    pub via_grid_nm: Option<Point>,
    /// Least distance from copper to the outline and the cut-outs.
    #[serde(default)]
    pub edge_clearance_nm: i64,
    /// Names of all copper layers, top first. At most 32.
    pub layers: Vec<String>,
    /// The layers new tracks may use.
    pub routing_layers: Vec<String>,
    /// How deep each of the `layers` lies, for the length of tracks that change layer. Empty: a change of layer adds
    /// no length.
    #[serde(default)]
    pub layer_heights_nm: Vec<i64>,
    /// The board edge.
    pub outline: Polygon,
    /// Holes in the board area.
    #[serde(default)]
    pub cutouts: Vec<Polygon>,
    /// Copper and keep-outs already on the board.
    #[serde(default)]
    pub obstacles: Vec<Obstacle>,
    /// Extra minimum edge gap to tracks of other nets on the same layer, by net name.
    /// A differential partner keeps its own gap. Pads, vias and the board edge keep their usual rules.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub track_spacing_nm: BTreeMap<String, i64>,
    /// Least distance between the walls of two drilled holes, also on one net.
    #[serde(default)]
    pub min_hole_to_hole_nm: i64,
    /// Least distance from the wall of the hole of a new via to copper of other nets, where the ring and the clearance
    /// are less. For a hole that is on the board, set [`Obstacle::clearance_nm`].
    #[serde(default)]
    pub min_hole_to_copper_nm: i64,
    /// Holes already in the board.
    #[serde(default)]
    pub drills: Vec<Drill>,
    /// Pads that may take a new via, by [`Obstacle::pad_id`]. All other pads keep vias out.
    #[serde(default)]
    pub via_in_pad_approved: Vec<String>,
    /// Ends of existing tracks that a new track must not meet at a sharp angle.
    #[serde(default)]
    pub corner_guards: Vec<CornerGuard>,
    /// Areas that cost more, such as those where copper would cut a pour, so that routes avoid them.
    #[serde(default)]
    pub refill_risks: Vec<RefillRisk>,
    /// What vias, turns and layers cost against the length of a track.
    #[serde(default)]
    pub costs: Costs,
    /// The nets to route.
    pub nets: Vec<Net>,
    /// Order of nets within a pass, by net name: lower first.
    #[serde(default)]
    pub netclass_order: HashMap<String, usize>,
    /// Nets with controlled geometry. The clean-up after routing leaves them alone.
    #[serde(default)]
    pub protected_nets: HashSet<String>,
    /// Pairs of `nets` to route side by side.
    #[serde(default)]
    pub differential_pairs: Vec<DifferentialPair>,
    /// Through vias between two ground pours, beside pair transitions or along selected tracks.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ground_vias: Option<GroundViaRule>,
    /// Lay all nets but pairs and those with capacitors at once before the others are tried one by one. They
    /// may cross at first, and give way to each other round by round. Not with a GPU.
    #[serde(default)]
    pub negotiate: bool,
    /// Nets with a length to keep, together or on their own.
    #[serde(default)]
    pub length_matches: Vec<LengthMatch>,
    /// How many times the job may take up its own copper to make room. At most 64.
    #[serde(default = "default_ripups")]
    pub max_ripups: usize,
    /// Existing copper that may move to make room. `None`: it all stays.
    #[serde(default)]
    pub movement: Option<MovementScope>,
    /// Look for shorter routes with fewer vias and corners afterwards, in [`Reply::quality_routes`](super::Reply::quality_routes).
    #[serde(default)]
    pub optimize: bool,
    /// Time for the whole job. When it is over, no new search starts and the reply has the copper that is laid. The
    /// other nets are in [`Reply::unresolved`](super::Reply::unresolved), with the failure `search_budget`. `None`: no
    /// limit. With one, the result depends on how fast the machine is.
    #[serde(default)]
    pub time_limit_ms: Option<u32>,
    /// Time for that clean-up, beside its limit on the work. With one, the result depends on how fast the machine is.
    #[serde(default)]
    pub optimization_budget_ms: Option<u32>,
    /// What is known about the signals, so that tracks keep away from those that disturb them. The mode on needs the
    /// CPU: a request for a GPU runs there too, see [`Metrics::selection_reason`](super::Metrics::selection_reason).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub electrical: Option<Electrical>,
}

impl Request {
    /// A job for an empty board: every layer takes tracks, the grid is 0.1 mm, and there are no nets yet.
    pub fn new(outline: Polygon, layers: Vec<String>) -> Self {
        Self {
            version: VERSION,
            backend: Backend::Auto,
            grid_nm: 100_000,
            grid_origin_nm: [0, 0],
            track_grid_nm: None,
            via_grid_nm: None,
            edge_clearance_nm: 0,
            routing_layers: layers.clone(),
            layers,
            layer_heights_nm: Vec::new(),
            outline,
            cutouts: Vec::new(),
            obstacles: Vec::new(),
            track_spacing_nm: BTreeMap::new(),
            min_hole_to_hole_nm: 0,
            min_hole_to_copper_nm: 0,
            drills: Vec::new(),
            via_in_pad_approved: Vec::new(),
            corner_guards: Vec::new(),
            refill_risks: Vec::new(),
            costs: Costs::default(),
            nets: Vec::new(),
            netclass_order: HashMap::new(),
            protected_nets: HashSet::new(),
            differential_pairs: Vec::new(),
            ground_vias: None,
            negotiate: false,
            length_matches: Vec::new(),
            max_ripups: default_ripups(),
            movement: None,
            optimize: false,
            time_limit_ms: None,
            optimization_budget_ms: None,
            electrical: None,
        }
    }

    pub(crate) fn has_length(&self, net: &str) -> bool {
        let mut nets = self.length_matches.iter().flat_map(|group| &group.nets);
        nets.any(|name| name == net)
    }

    pub(crate) fn track_spacing(&self, name: &str) -> i64 {
        self.track_spacing_nm.get(name).copied().unwrap_or(0)
    }

    /// The clearance around the ring of a via that keeps its hole far enough from copper too.
    pub(crate) fn via_clearance(&self, clearance: i64, diameter: i64, drill: i64) -> i64 {
        clearance.max(self.min_hole_to_copper_nm - (diameter - drill) / 2)
    }

    pub(crate) fn on_grid(&self, point: Point) -> bool {
        let pitch = self.track_pitch();
        (0..2).all(|i| (point[i] - self.grid_origin_nm[i]).rem_euclid(pitch[i]) == 0)
    }

    pub(crate) fn track_pitch(&self) -> Point {
        self.track_grid_nm.unwrap_or([self.grid_nm; 2])
    }

    /// A diagonal advances both coordinates by the least common multiple
    /// of the two pitches. Both divide the search pitch.
    pub(crate) fn diagonal_pitch(&self) -> i64 {
        let [x, y] = self.track_pitch();
        let (mut a, mut b) = (x, y);
        while b != 0 {
            (a, b) = (b, a % b);
        }
        x / a * y
    }

    pub(crate) fn on_via_grid(&self, point: Point) -> bool {
        let pitch = self.via_grid_nm.unwrap_or([self.grid_nm; 2]);
        (0..2).all(|i| (point[i] - self.grid_origin_nm[i]).rem_euclid(pitch[i]) == 0)
    }
}

fn default_ripups() -> usize {
    3
}

/// Where to stitch two ground layers. Give the filled ground polygons on both
/// layers as [zones](Obstacle::zone). A site outside either fill is skipped.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct GroundViaRule {
    /// Name of the ground net. It need not be a net to route.
    pub net: String,
    /// Two different copper layers carrying this ground.
    pub reference_layers: [String; 2],
    /// Outside diameter of the ground via.
    pub diameter_nm: i64,
    /// Diameter of its hole.
    pub drill_nm: i64,
    /// Minimum distance to foreign copper. The larger clearance of the two nets wins.
    pub clearance_nm: i64,
    /// Maximum centre distance to a ground via for each new differential-pair via.
    /// Omit to place fences alone.
    #[serde(default)]
    pub pair_max_distance_nm: Option<i64>,
    /// Signal net names and the rows of ground vias along both sides of their tracks.
    #[serde(default)]
    pub fences: BTreeMap<String, ViaFence>,
}

/// Dimensions of a ground via fence on a signal net.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ViaFence {
    /// Target spacing between successive centres along each track.
    pub pitch_nm: i64,
    /// Minimum space from the signal track edge to the ground via land.
    pub gap_nm: i64,
}

/// Two nets that run side by side.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct DifferentialPair {
    /// Any unique name of at most 128 bytes.
    pub id: String,
    /// Name of the positive net.
    pub positive_net: String,
    /// Name of the negative net.
    pub negative_net: String,
    /// Space between the two tracks, edge to edge.
    pub gap_nm: i64,
    /// Other spaces on some layers, by layer name.
    #[serde(default)]
    pub layer_gaps_nm: BTreeMap<String, i64>,
    /// Length both nets should have.
    #[serde(default)]
    pub target_length_nm: Option<i64>,
    /// Allowed difference from `target_length_nm`.
    #[serde(default)]
    pub length_tolerance_nm: Option<i64>,
    /// Least length of either net.
    #[serde(default)]
    pub min_length_nm: Option<i64>,
    /// Greatest length of either net.
    #[serde(default)]
    pub max_length_nm: Option<i64>,
    /// Greatest difference between the two lengths.
    #[serde(default)]
    pub max_skew_nm: Option<i64>,
}

/// Limits for the length of nets, measured along the middle of their tracks. Each of the nets joins two groups on
/// one layer. Short ones get bumps. When a limit cannot be met, none of the nets is routed.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct LengthMatch {
    /// Names of the nets, at least one.
    pub nets: Vec<String>,
    /// Least length of each.
    #[serde(default)]
    pub min_length_nm: Option<i64>,
    /// Greatest length of each.
    #[serde(default)]
    pub max_length_nm: Option<i64>,
    /// Greatest difference between the longest and the shortest.
    #[serde(default)]
    pub max_skew_nm: Option<i64>,
}

/// What a route costs. The router takes the cheapest one it finds. A straight step of the grid costs 1000, so each
/// price is in thousandths of the pitch: at 0.1 mm, a via for 500,000 is worth a detour of 50 mm.
///
/// ```
/// use pcb_autorouter::Costs;
///
/// // Each via is a wire that someone solders, and tracks shall run on the bottom.
/// let mut costs = Costs::default();
/// costs.via = 500_000;
/// costs.layers.insert("F.Cu".to_owned(), 1_000);
/// ```
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(default)]
#[non_exhaustive]
pub struct Costs {
    /// A via, up to 1,000,000. By default 6000. In the step that lays [all nets at once](Request::negotiate) it costs
    /// 4/3 of this more, since it takes room on all layers. A detour that saves vias is found up to 400 steps of the grid
    /// to the side there, and up to 64 for a net on its own.
    pub via: u32,
    /// A turn of 45 degrees, up to 100,000. By default 500.
    pub turn: u32,
    /// What a step costs more on a layer, by its name, up to 16,000. By default nothing.
    pub layers: BTreeMap<String, u32>,
}

impl Default for Costs {
    fn default() -> Self {
        Self {
            via: VIA_COST,
            turn: TURN_COST,
            layers: BTreeMap::new(),
        }
    }
}

/// A box in which new copper costs more, for example since it would cut a pour or leave a sliver.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct RefillRisk {
    /// Its layer.
    pub layer: String,
    /// `[x min, y min, x max, y max]`.
    #[serde(rename = "box")]
    pub bounds: [i64; 4],
    /// Extra cost of a step inside the box, 1 to 16000. A straight step costs 1000.
    #[serde(default = "default_refill_penalty")]
    pub penalty: u32,
    /// Nets it applies to. Empty: all.
    #[serde(default)]
    pub nets: Vec<String>,
}

fn default_refill_penalty() -> u32 {
    4000
}

fn movement_version() -> u32 {
    1
}

/// Existing copper that the router may push aside.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct MovementScope {
    /// Must be 1, or left out.
    #[serde(default = "movement_version")]
    pub version: u32,
    /// `[x min, y min, x max, y max]`. Nothing moves outside it.
    pub region: [i64; 4],
    /// Greatest travel of any point.
    pub max_displacement_nm: i64,
    /// The tracks and vias that may move.
    pub items: Vec<MovementItem>,
}

/// One track or via that may move.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct MovementItem {
    /// The [`Obstacle::item_id`] of its copper.
    pub id: String,
    /// Any text. It comes back in [`MovementEdit::fingerprint`](super::MovementEdit::fingerprint), to check that
    /// the item is still the one that was planned. It may be empty.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub fingerprint: String,
    /// Net name.
    pub net: String,
    /// Where it is now.
    #[serde(flatten)]
    pub geometry: MovementGeometry,
}

/// The present shape of a [`MovementItem`].
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum MovementGeometry {
    /// A straight track.
    Track {
        /// Layer name.
        layer: String,
        /// One end.
        start: Point,
        /// The other end.
        end: Point,
        /// Width.
        width_nm: i64,
    },
    /// A via.
    Via {
        /// Centre.
        at: Point,
        /// Layers it has copper on.
        layers: Vec<String>,
        /// Copper diameter.
        diameter_nm: i64,
        /// Hole diameter.
        drill_nm: i64,
    },
}

/// The end of an existing track. A new track of the net must not leave it at a right angle.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct CornerGuard {
    /// Net name.
    pub net: String,
    /// Layer name.
    pub layer: String,
    /// The end point.
    pub at: Point,
    /// From the end point into the existing track.
    pub direction: Point,
}

/// A hole in the board. It keeps only new holes away: tracks need an [`Obstacle`] to go around it.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct Drill {
    /// Centre.
    pub at: Point,
    /// Diameter. For a slot, the diameter of a circle around it.
    pub diameter_nm: i64,
    /// Largest circular land diameter across the stack. A ground via fence
    /// needs this to check the edge gap before counting a reusable barrel.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub land_diameter_nm: Option<i64>,
    /// Net name, empty for none.
    #[serde(default)]
    pub net: String,
    /// The hole is plated and joins all copper layers, so a route may change layer there.
    #[serde(default)]
    pub reusable: bool,
    /// The [`Obstacle::item_id`] of its copper or wall, or another id to find it by in
    /// [`Blocker::item_id`](super::Blocker::item_id). A via that can move needs it.
    #[serde(default)]
    pub item_id: Option<String>,
}

/// What an [`Obstacle`] is in the way of.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Blocks {
    /// Tracks and vias, as all copper is.
    #[default]
    All,
    /// Tracks. A via may stand in it.
    Tracks,
    /// Vias. A track may cross it.
    Vias,
}

/// An area on one layer that new copper of other nets keeps away from.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct Obstacle {
    /// Layer name.
    pub layer: String,
    /// Your name for the item, at most 128 bytes. It comes back in [`Blocker`](super::Blocker).
    #[serde(default)]
    pub item_id: Option<String>,
    /// Net name. Copper of the same net can touch it. Empty: no net can.
    #[serde(default)]
    pub net: String,
    /// The copper, or a slightly larger area.
    pub polygon: Polygon,
    /// Clearance this item asks for. The larger of this and the net's own holds.
    #[serde(default)]
    pub clearance_nm: i64,
    /// What it keeps away. Anything but [`Blocks::All`] is for keep-outs.
    #[serde(default)]
    pub blocks: Blocks,
    /// A pour that is filled again after routing, so it is no obstacle.
    #[serde(default)]
    pub zone: bool,
    /// Set for a pad: its name, at most 128 bytes, as in [`Terminal::pad_id`].
    #[serde(default)]
    pub pad_id: Option<String>,
    /// The part of a pad where a track may end. Empty: unknown.
    #[serde(default)]
    pub pad_contact: Option<Polygon>,
    /// Exact shape, when the item is a straight track.
    #[serde(default)]
    pub straight_track: Option<StraightTrack>,
}

impl Obstacle {
    pub(crate) fn contact_polygon(&self) -> Option<&[Point]> {
        self.pad_id.as_ref()?;
        let points = self.pad_contact.as_deref()?;
        (!points.is_empty()).then_some(points)
    }
}

/// The centre line and width of a straight track.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct StraightTrack {
    /// One end.
    pub start: Point,
    /// The other end.
    pub end: Point,
    /// Width.
    pub width_nm: i64,
}

/// A net to route.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct Net {
    /// Unique name.
    pub name: String,
    /// When it is routed.
    pub pass: Pass,
    /// Track width.
    pub width_nm: i64,
    /// Smaller widths on some layers, by layer name, such as those that give the same impedance.
    #[serde(default)]
    pub layer_widths_nm: BTreeMap<String, i64>,
    /// Clearance to other nets.
    pub clearance_nm: i64,
    /// Copper diameter of new vias.
    pub via_diameter_nm: i64,
    /// Hole diameter of new vias.
    pub via_drill_nm: i64,
    /// Layers for its tracks. `None`: all [`Request::routing_layers`].
    #[serde(default)]
    pub allowed_layers: Option<Vec<String>>,
    /// Layers for its tracks when `allowed_layers` leave no way.
    #[serde(default)]
    pub fallback_layers: Option<Vec<String>>,
    /// The islands to join. The terminals of one group are already connected with each other.
    pub groups: Vec<Vec<Terminal>>,
    /// Supply pins to connect to their capacitor first.
    #[serde(default)]
    pub decoupling: Vec<Decoupling>,
    /// Length inside the parts at both ends, which counts for [`Request::length_matches`] and
    /// [`Request::differential_pairs`].
    #[serde(default)]
    pub length_offset_nm: i64,
}

impl Net {
    pub(crate) fn width_on(&self, layer: &str) -> i64 {
        let own = self.layer_widths_nm.get(layer).copied();
        own.unwrap_or(self.width_nm)
    }
}

/// A supply pin and its capacitor: they are joined on their own layer, then fed from the rail.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct Decoupling {
    /// Any name that is unique in the net.
    pub id: String,
    /// Pad of the supply pin.
    pub ic_pad_id: String,
    /// Pad of the capacitor.
    pub capacitor_pad_id: String,
}

/// A place where a route may start or end.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct Terminal {
    /// X position.
    pub x_nm: i64,
    /// Y position.
    pub y_nm: i64,
    /// Layers with copper there.
    pub layers: Vec<String>,
    /// Only a via or a plated hole can reach it, such as a point of an inner plane.
    #[serde(default)]
    pub via_only: bool,
    /// The [`Obstacle::pad_id`] of its pad.
    #[serde(default)]
    pub pad_id: Option<String>,
    /// Long axis of the pad. A track leaves along it when it can.
    #[serde(default)]
    pub breakout_axis: Option<Point>,
    /// How to get away from a pad of a dense package.
    #[serde(default)]
    pub fanout: Option<Fanout>,
}

impl Terminal {
    pub(crate) fn position(&self) -> Point {
        [self.x_nm, self.y_nm]
    }
}

/// The way out of a package.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Fanout {
    /// A pad at the edge of the package.
    Peripheral {
        /// Outward, at most 3 mm long.
        direction: Point,
    },
    /// A pad inside a grid of balls.
    BgaInterior {
        /// From the ball to the four gaps around it, where a via fits. At most 3 mm each.
        offsets: [Point; 4],
    },
}

impl Fanout {
    pub(crate) fn valid(self) -> bool {
        let valid_offset = |offset: Point| {
            offset != [0, 0] && offset.into_iter().all(|n| n.unsigned_abs() <= 3_000_000)
        };
        match self {
            Self::Peripheral { direction } => valid_offset(direction),
            Self::BgaInterior { offsets } => offsets.into_iter().all(valid_offset),
        }
    }
}
