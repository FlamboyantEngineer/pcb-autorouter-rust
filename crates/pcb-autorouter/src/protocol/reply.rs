use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use super::{
    Backend, BlockReason, BreakoutStatus, DecouplingStatus, ElectricalReport, Failure,
    LengthFailure, LengthStatus, MoveReason, PairFailure, PairStatus, Pass, Point, SearchMode,
};

/// What the router proposes. Nothing here has been checked by the design tool: run its own
/// design rule check on the board with the new copper before you keep it.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct Reply {
    /// [`VERSION`](super::VERSION).
    pub version: u32,
    /// Where the search ran: [`Backend::Cpu`] or [`Backend::Gpu`].
    pub backend: Backend,
    /// New tracks.
    pub tracks: Vec<Track>,
    /// New vias, from the top to the bottom layer.
    pub vias: Vec<Via>,
    /// Return paths beside pair transitions and along fenced tracks. New vias are also in [vias](Self::vias).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ground_vias: Vec<GroundViaReport>,
    /// Existing copper that must move for the new tracks to fit.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub moves: Vec<MovementEdit>,
    /// Simpler copper for some nets, when [`Request::optimize`](super::Request::optimize) is set. Each entry replaces
    /// all of `tracks` and `vias` of its net, see [`Reply::apply_quality_routes`].
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub quality_routes: Vec<QualityRoute>,
    /// The version of the movement scope in the request.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub movement_version: Option<u32>,
    /// Nets that are not fully connected.
    pub unresolved: Vec<Unresolved>,
    /// Tracks this job had laid and then took up again. For display.
    pub displaced_tracks: Vec<Track>,
    /// Vias this job had placed and then took up again. For display.
    pub displaced_vias: Vec<Via>,
    /// One entry for each [`Decoupling`](super::Decoupling) pair.
    pub decoupling: Vec<DecouplingResult>,
    /// How the tracks leave the pads.
    pub pad_breakouts: Vec<PadBreakout>,
    /// One entry for each differential pair.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub differential_pairs: Vec<DifferentialPairResult>,
    /// One entry for each of [`Request::length_matches`](super::Request::length_matches).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub length_matches: Vec<LengthMatchResult>,
    /// Nets that were made longer for them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub length_tuning: Vec<LengthTuning>,
    /// The coupling of the finished board, when [`Request::electrical`](super::Request::electrical) has its mode on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub electrical: Option<ElectricalReport>,
    /// Counts and times.
    pub metrics: Metrics,
}

impl Reply {
    /// Puts the copper of [`Reply::quality_routes`] in place of the first version and empties
    /// the list. All of them fit together; keep the first version to fall back on when the
    /// design tool rejects the result.
    pub fn apply_quality_routes(&mut self) {
        if self.quality_routes.is_empty() {
            return;
        }
        let keep = self.survives();
        self.tracks.retain(|track| keep(&track.net, None));
        self.vias.retain(|via| keep(&via.net, None));
        for (i, route) in self.quality_routes.drain(..).enumerate() {
            self.tracks
                .extend(route.tracks.into_iter().filter(|t| keep(&t.net, Some(i))));
            self.vias
                .extend(route.vias.into_iter().filter(|v| keep(&v.net, Some(i))));
        }
    }

    /// A later route replaces all earlier copper of its net, including a previous alternative.
    fn survives(&self) -> impl Fn(&str, Option<usize>) -> bool + use<> {
        let last: HashMap<_, _> = self
            .quality_routes
            .iter()
            .enumerate()
            .map(|(i, route)| (route.net.clone(), i))
            .collect();
        move |net, route| last.get(net).copied() <= route
    }

    /// Read the result of applying the alternatives without cloning or modifying this reply.
    pub(crate) fn visit_copper<'a>(
        &'a self,
        mut track: impl FnMut(Option<usize>, usize, &'a Track),
        mut via: impl FnMut(&'a Via),
    ) {
        let keep = self.survives();
        let original = (None, &self.tracks, &self.vias);
        let alternatives = self
            .quality_routes
            .iter()
            .enumerate()
            .map(|(i, route)| (Some(i), &route.tracks, &route.vias));
        for (route, tracks, vias) in std::iter::once(original).chain(alternatives) {
            for (index, item) in tracks.iter().enumerate() {
                if keep(&item.net, route) {
                    track(route, index, item);
                }
            }
            for item in vias {
                if keep(&item.net, route) {
                    via(item);
                }
            }
        }
    }
}

/// A straight track, at a multiple of 45 degrees.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct Track {
    /// Net name.
    pub net: String,
    /// Layer name.
    pub layer: String,
    /// One end.
    pub start: Point,
    /// The other end.
    pub end: Point,
    /// Width.
    pub width_nm: i64,
}

/// A via through the whole board.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct Via {
    /// Net name.
    pub net: String,
    /// Centre.
    pub at: Point,
    /// Copper diameter.
    pub diameter_nm: i64,
    /// Hole diameter.
    pub drill_nm: i64,
}

/// One requested ground connection.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct GroundViaReport {
    /// Signal whose return path was checked.
    pub signal_net: String,
    /// Signal via or sampled point on the track centre line.
    pub signal_at: Point,
    /// Target position for a fence. Absent for a pair transition.
    pub fence_at: Option<Point>,
    /// Actual ground connection, if found.
    pub ground_at: Option<Point>,
    /// Whether the connection could be made.
    pub status: GroundViaStatus,
}

/// Result of looking for one ground connection.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum GroundViaStatus {
    /// A new via was added.
    Placed,
    /// A nearby through connection already serves this location.
    Reused,
    /// No valid site was found in the search window.
    NoSite,
    /// At least one reference layer has no ground fill.
    MissingReference,
    /// The check stopped at the work or time limit. Later sites were not checked.
    Stopped,
    /// The board refill lost a connection, so the new stitches were withdrawn.
    RefillRejected,
}

/// A new place for a [`MovementItem`](super::MovementItem).
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct MovementEdit {
    /// Id of the item.
    pub id: String,
    /// The fingerprint from the request. An empty one is left out of the JSON.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub fingerprint: String,
    /// Why it moves.
    pub reason: MoveReason,
    /// Where it goes.
    pub after: MovementPosition,
}

/// Where a moved item ends up.
#[derive(Clone, Copy, Debug, Hash, Deserialize, PartialEq, Eq, Serialize)]
#[serde(untagged)]
pub enum MovementPosition {
    /// A track.
    Track {
        /// One end.
        start: Point,
        /// The other end.
        end: Point,
    },
    /// A via.
    Via {
        /// Centre.
        at: Point,
    },
}

/// A net that is not fully connected. Its copper, if any, is still in the reply.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct Unresolved {
    /// Net name.
    pub net: String,
    /// What went wrong, in words.
    pub reason: String,
    /// The kind of failure.
    pub failure: Failure,
    /// What stopped the search, most frequent first. At most 24.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blockers: Vec<Blocker>,
    /// Which groups are joined: each list has the indices of groups in [`Net::groups`](super::Net::groups) that hang
    /// together with the copper of the reply, and a group that nothing joins is alone in its list. Empty for a net with
    /// supply pin and capacitor pairs.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub islands: Vec<Vec<usize>>,
}

/// Something in the way of a net.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct Blocker {
    /// Its net, empty for none.
    pub net: String,
    /// The [`Obstacle::item_id`](super::Obstacle::item_id) or [`Obstacle::pad_id`](super::Obstacle::pad_id), or the
    /// [`Drill::item_id`](super::Drill::item_id) of a hole that is too near.
    pub item_id: Option<String>,
    /// Layer name.
    pub layer: String,
    /// The rule that keeps the net away.
    pub reason: BlockReason,
    /// How often the search met it.
    pub hits: usize,
    /// The end of the step, or the place of the via, where the search met it first.
    pub at: Point,
}

/// What happened to a supply pin and its capacitor.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct DecouplingResult {
    /// Net name.
    pub net: String,
    /// The id from the request.
    pub id: String,
    /// Pad of the supply pin.
    pub ic_pad_id: String,
    /// Pad of the capacitor.
    pub capacitor_pad_id: String,
    /// How far it got.
    pub status: DecouplingStatus,
    /// Layer of the direct track.
    pub layer: Option<String>,
    /// The tracks between the two pads.
    pub direct_tracks: Vec<Track>,
    /// The vias on the way that feeds them. Usually one; several or none when the rail was too far for one short way.
    pub rail_vias: Vec<Via>,
    /// Why it failed, in words.
    pub reason: Option<String>,
}

/// How a track leaves a pad.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct PadBreakout {
    /// Net name.
    pub net: String,
    /// The pad.
    pub pad_id: String,
    /// Layer name.
    pub layer: String,
    /// Which way.
    pub status: BreakoutStatus,
}

/// What happened to a differential pair.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct DifferentialPairResult {
    /// The id from the request.
    pub id: String,
    /// Name of the positive net.
    pub positive_net: String,
    /// Name of the negative net.
    pub negative_net: String,
    /// Whether it was routed.
    pub status: PairStatus,
    /// Why it failed.
    pub reason: Option<PairFailure>,
    /// Layer of both nets. `None` when they change layer.
    pub layer: Option<String>,
    /// Length of the positive net, with the rest of the way inside its pads and its
    /// [`length_offset_nm`](super::Net::length_offset_nm).
    pub positive_length_nm: Option<f64>,
    /// Length of the negative net, measured in the same way.
    pub negative_length_nm: Option<f64>,
    /// Difference between the two.
    pub skew_nm: Option<f64>,
}

/// What happened to a [`LengthMatch`](super::LengthMatch).
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct LengthMatchResult {
    /// The nets from the request.
    pub nets: Vec<String>,
    /// Whether the limits are met.
    pub status: LengthStatus,
    /// Why it failed.
    pub reason: Option<LengthFailure>,
    /// The length of each net that was one path.
    pub lengths_nm: Vec<Option<f64>>,
    /// Longest minus shortest, when all of several nets have a length.
    pub skew_nm: Option<f64>,
}

/// A net that got bumps.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct LengthTuning {
    /// Net name.
    pub net: String,
    /// Its length before.
    pub before_nm: f64,
    /// Its length now.
    pub after_nm: f64,
}

/// Simpler copper for one net.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct QualityRoute {
    /// Net name.
    pub net: String,
    /// All its new tracks.
    pub tracks: Vec<Track>,
    /// All its new vias.
    pub vias: Vec<Via>,
}

/// Size of a set of routes.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct QualityMetrics {
    /// Number of tracks.
    pub tracks: usize,
    /// Number of vias.
    pub vias: usize,
    /// Number of corners.
    pub bends: usize,
    /// Length of all tracks.
    pub length_nm: f64,
}

impl std::ops::AddAssign for QualityMetrics {
    fn add_assign(&mut self, other: Self) {
        self.tracks += other.tracks;
        self.vias += other.vias;
        self.bends += other.bends;
        self.length_nm += other.length_nm;
    }
}

/// What the clean-up after routing would gain.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct OptimizationMetrics {
    /// The routes in [`Reply::tracks`] and [`Reply::vias`].
    pub before: QualityMetrics,
    /// The routes with [`Reply::quality_routes`] in place.
    pub after: QualityMetrics,
    /// Number of nets it improves.
    pub proposed_nets: usize,
    /// Time it took.
    pub elapsed_us: u128,
    /// Ideas for simpler routes that it checked. A job has at most 20,000.
    pub probes: usize,
    /// It ran out of time. Only a job with a time limit can.
    pub deadline_reached: bool,
}

/// Nets started in each pass.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct PassMetrics {
    /// [`Pass::Power`].
    pub power: usize,
    /// [`Pass::Fast`].
    pub fast: usize,
    /// [`Pass::Other`].
    pub other: usize,
}

impl PassMetrics {
    pub(crate) fn record(&mut self, pass: Pass) {
        match pass {
            Pass::Power => self.power += 1,
            Pass::Fast => self.fast += 1,
            Pass::Other => self.other += 1,
        }
    }
}

/// How far a net got.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct NetOutcome {
    /// Net name.
    pub net: String,
    /// Connections it needs: one less than its groups.
    pub required_group_links: usize,
    /// Connections the new copper makes.
    pub proposed_group_links: usize,
    /// Everything is connected.
    pub complete: bool,
}

/// A net whose copper was taken up and laid again to make room.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct Ripup {
    /// The net that needed the room.
    pub triggered_by: String,
    /// The net that was laid again.
    pub displaced_net: String,
    /// Tracks before.
    pub previous_tracks: usize,
    /// Vias before.
    pub previous_vias: usize,
    /// Tracks after.
    pub replacement_tracks: usize,
    /// Vias after.
    pub replacement_vias: usize,
}

/// One search window.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct WindowProfile {
    /// Its number in the attempt.
    pub window: usize,
    /// Grid columns.
    pub columns: usize,
    /// Grid rows.
    pub rows: usize,
    /// Layers searched.
    pub layers: usize,
    /// Time to build the grid.
    pub grid_prepare_us: u128,
    /// Time to search it. `None` for an empty search or one in a shared GPU batch.
    pub search_us: Option<u128>,
}

/// One attempt at a net.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct AttemptProfile {
    /// Its number for the net.
    pub attempt: usize,
    /// Where it was searched.
    pub mode: SearchMode,
    /// Windows with a grid.
    pub windows_built: usize,
    /// Windows skipped before a grid was built.
    pub windows_skipped: usize,
    /// Windows searched.
    pub windows_searched: usize,
    /// Windows that were too much for the GPU.
    pub gpu_limited_windows: usize,
    /// Grid nodes in all windows.
    pub grid_nodes: usize,
    /// Grid nodes in the largest window.
    pub peak_window_nodes: usize,
    /// Time to build grids.
    pub grid_prepare_us: u128,
    /// Time to search. Zero in a GPU batch, whose time is only in [`Metrics::search_us`].
    pub search_us: u128,
    /// Time of the attempt; in a GPU batch, of its preparation.
    pub elapsed_us: u128,
    /// The slowest windows.
    pub slowest_windows: Vec<WindowProfile>,
}

/// All attempts at one net.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct NetProfile {
    /// Net name.
    pub net: String,
    /// Number of attempts.
    pub attempt_count: usize,
    /// Windows with a grid.
    pub windows_built: usize,
    /// Windows skipped before a grid was built.
    pub windows_skipped: usize,
    /// Windows searched.
    pub windows_searched: usize,
    /// Grid nodes in all windows.
    pub grid_nodes: usize,
    /// Time to build grids.
    pub grid_prepare_us: u128,
    /// Time to search.
    pub search_us: u128,
    /// Time of all attempts.
    pub elapsed_us: u128,
    /// The slowest attempts. The totals above count all of them.
    pub slowest_attempts: Vec<AttemptProfile>,
}

/// Counts and times of a job. In a browser all times are zero.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct Metrics {
    /// The clean-up, when it was asked for.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub optimization: Option<OptimizationMetrics>,
    /// Attempts at whole nets.
    pub net_attempts: usize,
    /// Nets fully connected.
    pub routed_nets: usize,
    /// Nets with some of their connections.
    pub partial_nets: usize,
    /// How far each net got.
    pub net_outcomes: Vec<NetOutcome>,
    /// Nets started in each pass.
    pub passes: PassMetrics,
    /// Attempts at single connections.
    pub connection_attempts: usize,
    /// Search states the CPU looked at.
    pub cpu_expanded: u64,
    /// Search states looked at only to find what is in the way.
    pub diagnostic_cpu_expanded: u64,
    /// Time for that.
    pub diagnostic_us: u128,
    /// Time to start the GPU. Zero on the CPU and for a reused device.
    pub gpu_init_ms: u128,
    /// The device came from an earlier job.
    pub gpu_device_reused: bool,
    /// Time to build grids.
    pub grid_prepare_us: u128,
    /// Time to search, with the transfers to and from the GPU.
    pub search_us: u128,
    /// Compute dispatches.
    pub gpu_dispatches: u64,
    /// Windows that were too much for the GPU.
    pub gpu_limited_windows: usize,
    /// Groups of nets searched together.
    pub gpu_batches: usize,
    /// Nets in those groups.
    pub gpu_batch_searches: usize,
    /// Their results that were used.
    pub gpu_batch_accepted: usize,
    /// Their results that collided with other new copper, so the net was routed again.
    pub gpu_batch_retries: usize,
    /// The largest group.
    pub gpu_max_batch_size: usize,
    /// [`GpuOptions::reuse_grids`](crate::GpuOptions::reuse_grids) was on.
    pub gpu_grid_reuse: bool,
    /// Windows that took over part of an earlier grid.
    pub gpu_grid_reuse_windows: usize,
    /// Track checks taken over.
    pub gpu_grid_reused_track_edges: usize,
    /// Via checks taken over.
    pub gpu_grid_reused_via_sites: usize,
    /// Windows with a grid.
    pub windows_built: usize,
    /// Windows skipped before a grid was built.
    pub windows_skipped: usize,
    /// Windows searched.
    pub windows_searched: usize,
    /// Grid nodes in all windows.
    pub grid_nodes: usize,
    /// Nets that `slowest_nets` was chosen from.
    pub profiled_net_count: usize,
    /// The slowest nets, with failed attempts.
    pub slowest_nets: Vec<NetProfile>,
    /// Attempts to make room by taking up copper of this job.
    pub ripup_attempts: usize,
    /// Those that worked.
    pub ripups: usize,
    /// Attempts with two nets at once.
    pub pair_ripup_attempts: usize,
    /// Attempts with one branch of a net.
    pub branch_ripup_attempts: usize,
    /// Attempts skipped because the same one had failed.
    pub repeated_ripups_skipped: usize,
    /// Attempts to move existing copper.
    pub movement_attempts: usize,
    /// Time to find the nets with few ways out.
    pub scarcity_planning_us: u128,
    /// Number of such nets.
    pub constrained_nets: usize,
    /// Time to plan corridors.
    pub corridor_planning_us: u128,
    /// Board tiles with expected traffic.
    pub estimated_corridor_tiles: usize,
    /// Time in corridors.
    pub corridor_elapsed_us: u128,
    /// Long connections tried in a coarse corridor first.
    pub corridor_attempts: usize,
    /// Those that worked.
    pub corridor_completed: usize,
    /// Windows used to refine them.
    pub corridor_refinement_windows: usize,
    /// Number of [`Request::refill_risks`](super::Request::refill_risks).
    pub refill_risk_sites: usize,
    /// Fine windows priced for them.
    pub refill_risk_fine_windows: usize,
    /// Coarse windows priced for them.
    pub refill_risk_coarse_windows: usize,
    /// The GPU does not price them: check the pours afterwards.
    pub refill_risk_deferred_to_gpu_validation: bool,
    /// Windows too large to search.
    pub oversized_windows: usize,
    /// Windows skipped because they were the same as an earlier one.
    pub duplicate_windows_avoided: usize,
    /// Windows where a pad had no way out.
    pub blocked_pad_windows: usize,
    /// Windows where the search ran into something.
    pub blocked_frontier_windows: usize,
    /// What was taken up for whom.
    pub ripup_history: Vec<Ripup>,
    /// [`Reply::displaced_tracks`] and [`Reply::displaced_vias`] are not complete.
    pub displaced_geometry_truncated: bool,
    /// GPU name.
    pub adapter: Option<String>,
    /// GPU interface.
    pub gpu_api: Option<String>,
    /// Why this backend.
    pub selection_reason: String,
    /// Time of the job.
    pub elapsed_ms: u128,
    /// What [`Request::negotiate`](super::Request::negotiate) did.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub negotiation: Option<NegotiationMetrics>,
    /// What the last look at the open nets did, when some were open. `routed` counts all complete nets then.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rescue: Option<NegotiationMetrics>,
}

/// Counts of the rounds in which nets give way to each other.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct NegotiationMetrics {
    /// Grid nodes that were checked against the copper of the board to get ready.
    pub grid_nodes: usize,
    /// Nets that took part.
    pub nets: usize,
    /// Nets that got their route from it.
    pub routed: usize,
    /// Rounds.
    pub rounds: usize,
    /// Pairs of nets that still crossed at the end.
    pub crossings: usize,
    /// Search states that were expanded.
    pub expanded: u64,
    /// Time.
    pub elapsed_us: u128,
}
