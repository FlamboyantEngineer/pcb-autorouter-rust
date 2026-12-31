use std::collections::{BTreeMap, BTreeSet};

use ecad_model::electrical::NetElectrical;
use serde::{Deserialize, Serialize};

use super::Polygon;
use crate::em::{Regime, Validity};

/// Whether coupling between tracks counts in the search.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ElectricalMode {
    /// The job is the same as without [`Electrical`].
    #[default]
    Off,
    /// Tracks keep away from those that they would disturb, or that would disturb them, where that costs little.
    On,
}

/// How much work goes into it. Each has fixed limits, see `specs/EM-AWARE.md`.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ElectricalPreset {
    /// Prices half as high and few nets laid again.
    Light,
    /// The usual one.
    #[default]
    Balanced,
    /// Prices twice as high, a wider look around and more nets laid again.
    Thorough,
}

/// How coupling counts. What is `None` comes from the preset.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct ElectricalOptions {
    /// Off unless you ask for it.
    pub mode: ElectricalMode,
    /// Where the limits below start.
    pub preset: ElectricalPreset,
    /// Price of a step beside a net where 10 mm would use up the whole noise budget, in lengths of that step, from 0 to
    /// 10. 1 makes the step twice as long.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub strength: Option<f64>,
    /// Space between two tracks, edge to edge, up to which they count, at most 5 mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reach_nm: Option<i64>,
    /// What the risk between two nets weighs when a value of them is not known, from 0 to 1. 0 leaves such pairs out.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unknown_weight: Option<f64>,
    /// How many nets are laid again at most when all are done, to lower the risk. At most 256.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reroutes: Option<usize>,
    /// How many pairs of nets the report has at most. At most 256.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub worst: Option<usize>,
}

/// What is known about the signals, for tracks that keep their distance where it matters.
///
/// Everything can be missing. What is not known is no error and never turns into a voltage in the report.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct Electrical {
    /// Whether it counts, and how much.
    pub options: ElectricalOptions,
    /// The nets by name, also those of copper that is on the board already.
    pub nets: BTreeMap<String, NetElectrical>,
    /// Nets that carry power and no signal. One of them without a value in `nets` is no unknown neighbour: it is left
    /// out. Those of the power pass and those of planes count as such anyway.
    #[serde(skip_serializing_if = "BTreeSet::is_empty")]
    pub supplies: BTreeSet<String>,
    /// The layers across. `None`: that of the board, or a guess when the job is no board.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stack: Option<ElectricalStack>,
}

/// The board across.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct ElectricalStack {
    /// Thickness of each of [`Request::layers`](super::Request::layers).
    pub copper_nm: Vec<i64>,
    /// What is between each layer and the next.
    pub dielectrics: Vec<Dielectric>,
    /// Copper that carries return currents and shields: the fills of supplies and grounds.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub planes: Vec<PlaneCopper>,
    /// The heights are a guess. Then nothing is given in volts.
    pub assumed: bool,
}

/// The material between two layers of copper.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Dielectric {
    /// Its thickness.
    pub height_nm: i64,
    /// Permittivity against vacuum, from 1 to 50. `None`: not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub permittivity: Option<f64>,
}

/// The copper of one net on one layer that is a plane or a part of one.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PlaneCopper {
    /// Layer name.
    pub layer: String,
    /// Net name.
    #[serde(default)]
    pub net: String,
    /// Where it has copper. Empty: not known. Then it is a reference, but it shields nothing.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub areas: Vec<PlaneArea>,
}

/// One filled area of a plane.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PlaneArea {
    /// Its edge.
    pub outline: Polygon,
    /// Openings in it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub holes: Vec<Polygon>,
}

/// Why coupling did not count in a job that asked for it. The routes are those of a job without it.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum ElectricalFallback {
    /// No net has a value.
    NoData,
    /// Values are there, but none for a net of the job or of the copper on the board.
    NoKnownNet,
    /// The strength or the weights of all nets are 0.
    NoWeight,
}

/// Something that an estimate rests on without having been told.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum Assumed {
    /// The voltage step is not known: 3.3 V, or none for a source with a current alone.
    NominalSwing,
    /// The edge is not known: 5 ns.
    NominalEdge,
    /// The edge is known but not between which points. It counts as the whole ramp.
    EdgeBasis,
    /// The current step is not known: what the impedance of the track takes.
    CurrentFromLine,
    /// Neither end of the victim is known: 50 Ω.
    NominalImpedance,
    /// The noise budget is not known: 0.4 V.
    NominalBudget,
    /// The heights or the permittivity of the board are not known.
    StackUp,
    /// There is no plane that the formulas need, or it has gaps under more than a tenth of the run.
    NoReference,
    /// The run is long against the edge and the ends of the victim do not match the track, or are not known.
    Unmatched,
    /// The coupling is so strong, or the run so long, that the formulas for weak coupling end.
    PastWeakCoupling,
}

/// Whether a plane lies between two nets on different layers.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Shielding {
    /// No layer between them has a plane, or both are on one layer.
    #[default]
    None,
    /// A plane covers a part of the run. That part does not count, the rest counts in full.
    Partial,
    /// There is a plane, but not over this run: a split, a void or an edge.
    Open,
    /// There is a plane and nobody knows where it has copper. It counts as if it were not there.
    Unknown,
}

/// What one net does to another.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct ElectricalPair {
    /// The net that switches.
    pub aggressor: String,
    /// The net that it disturbs.
    pub victim: String,
    /// The induced voltage over the noise budget. Without all values it is only good to compare, see `quantitative`.
    pub risk: f64,
    /// All values are known and the formulas hold. Only then are there volts.
    pub quantitative: bool,
    /// Voltage at the end of the victim beside the driver of the other net.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub near_end_v: Option<f64>,
    /// Voltage at the other end. Negative when the inductive part is the greater one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub far_end_v: Option<f64>,
    /// Which formulas it comes from.
    pub regime: Regime,
    /// How far the figures of the copper can be trusted.
    pub validity: Validity,
    /// The layers of both, the first that of the aggressor.
    pub layers: Vec<[String; 2]>,
    /// Length beside each other, without what a plane shields.
    pub parallel_nm: f64,
    /// Least space between them there, edge to edge and to the side. 0 when they lie over each other.
    pub gap_nm: f64,
    /// Capacitance between them for each metre, on average, in F/m.
    pub mutual_capacitance: f64,
    /// Inductance between them for each metre, on average, in H/m.
    pub mutual_inductance: f64,
    /// Whether a plane helps.
    pub shielding: Shielding,
    /// Length that a plane shields. It counts as no coupling.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub shielded_nm: f64,
    /// Places where one crosses over the other. The estimate leaves them out.
    #[serde(default, skip_serializing_if = "is_no_count")]
    pub crossings: usize,
    /// The greatest product of levels where the frequencies meet, 0 when they do not. `None`: one is not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overlap: Option<f64>,
    /// What the job multiplied the risk with to compare routes.
    pub weight: f64,
    /// What it rests on.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub assumed: BTreeSet<Assumed>,
}

#[expect(
    clippy::trivially_copy_pass_by_ref,
    reason = "serde passes a reference"
)]
fn is_zero(value: &f64) -> bool {
    *value == 0.0
}

#[expect(
    clippy::trivially_copy_pass_by_ref,
    reason = "serde passes a reference"
)]
fn is_no_count(value: &usize) -> bool {
    *value == 0
}

/// How much is known about the nets.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct ElectricalCoverage {
    /// Nets of the job and of tracks on the board.
    pub nets: usize,
    /// Those with something known.
    pub known: usize,
    /// Those known as a source.
    pub aggressors: usize,
    /// Those known as a victim.
    pub victims: usize,
    /// Nets with values that are neither in the job nor on the board.
    pub elsewhere: usize,
}

/// Work that went into it. The counts are the same for each run of a job without a time limit.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
pub struct ElectricalWork {
    /// Tables of coupling that were made, one for two layers and two widths.
    pub tables: usize,
    /// How often one was there already.
    pub table_hits: u64,
    /// Search windows with prices for coupling.
    pub windows: u64,
    /// Neighbours that were priced in them.
    pub neighbours: u64,
    /// Neighbours that were left out, since a window prices 64 nets at most.
    pub neighbours_left: u64,
    /// Pairs of tracks that were compared.
    pub comparisons: u64,
    /// Nets that were laid again.
    pub reroutes: usize,
    /// Those whose new route stayed.
    pub reroutes_kept: usize,
}

/// What coupling the finished board has, as an estimate to compare routes by. It is no measurement and no proof that a
/// board keeps a limit for emission or immunity.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Serialize)]
pub struct ElectricalReport {
    /// Whether coupling counted in the search.
    pub active: bool,
    /// Why not.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fallback: Option<ElectricalFallback>,
    /// How much is known.
    pub coverage: ElectricalCoverage,
    /// The heights of the board are a guess.
    pub assumed_stack: bool,
    /// Pairs of nets that run beside each other within reach and of which something is known. Each direction counts.
    pub pairs: usize,
    /// Those with all values known.
    pub quantitative: usize,
    /// Those of them where the voltage is above the noise budget.
    pub over_budget: usize,
    /// Pairs of nets beside each other of which nothing is known. They have no estimate.
    pub unknown_pairs: usize,
    /// Pairs that a plane shields over the whole length.
    pub shielded_pairs: usize,
    /// The greatest risk.
    pub worst_risk: f64,
    /// All risks with their weights, the figure that the job lowers.
    pub total_risk: f64,
    /// The same before nets were laid again to lower it. `None`: none was.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub total_risk_before: Option<f64>,
    /// Length of all runs beside each other in these pairs.
    pub parallel_nm: f64,
    /// The pairs with the greatest risk.
    pub worst: Vec<ElectricalPair>,
    /// What was done for it.
    pub work: ElectricalWork,
    /// The comparison stopped at its limit, so pairs are missing.
    pub truncated: bool,
}
