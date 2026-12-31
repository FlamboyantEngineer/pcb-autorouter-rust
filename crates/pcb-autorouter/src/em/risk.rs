//! From what is known about two nets to a number that routes can be compared by.

use std::collections::BTreeSet;

use ecad_model::electrical::{Band, EdgeBasis, NetElectrical};

use super::noise::{Ends, Induced, Regime, Step, Stretch, induced};
use super::{Assumed, Validity};

/// What stands in for a value that nobody gave: an ordinary 3.3 V logic output and input.
pub(crate) const NOMINAL_SWING: f64 = 3.3;
pub(crate) const NOMINAL_RAMP: f64 = 5e-9;
pub(crate) const NOMINAL_IMPEDANCE: f64 = 50.0;
pub(crate) const NOMINAL_BUDGET: f64 = 0.4;

/// Bands of a net that are compared. A net with more takes the nearest together.
const BANDS: usize = 64;
/// What is left of the weight when no frequencies meet, since bands never tell all.
const APART: f64 = 0.1;
/// The most that levels add to a weight.
const LOUD: f64 = 4.0;
/// The greatest weight of all together.
const MOST_WEIGHT: f64 = 100.0;

/// What is known about a net, ready to compare.
#[derive(Clone, Debug, Default)]
pub(crate) struct Facts {
    swing: Option<f64>,
    current: Option<f64>,
    ramp: Option<f64>,
    unknown_basis: bool,
    source: Option<f64>,
    load: Option<f64>,
    input: Option<f64>,
    budget: Option<f64>,
    emits: Option<Vec<[f64; 3]>>,
    hears: Option<Vec<[f64; 3]>>,
    aggressiveness: f64,
    susceptibility: f64,
    pub(crate) priority: Option<f64>,
    /// Something is known about it as a source.
    pub(crate) aggressor: bool,
    /// Something is known about it as a victim.
    pub(crate) victim: bool,
    /// A supply that nobody said anything about. It does not count as an unknown neighbour.
    pub(crate) quiet: bool,
}

impl Facts {
    pub(crate) fn unknown(quiet: bool) -> Self {
        Self {
            aggressiveness: 1.0,
            susceptibility: 1.0,
            quiet,
            ..Self::default()
        }
    }

    pub(crate) fn new(net: &NetElectrical) -> Self {
        let (source, victim) = (&net.aggressor, &net.victim);
        // The whole ramp from the part between the points that it was measured at.
        let (part, unknown_basis) = match source.edge_time_basis {
            Some(EdgeBasis::From10To90) => (0.8, false),
            Some(EdgeBasis::From20To80) => (0.6, false),
            // A time that covers less than the whole ramp makes the estimate too high, not too low.
            _ => (1.0, true),
        };
        let edge = source.edge_time_s().filter(|&time| time > 0.0);
        Self {
            swing: source.voltage_swing_v,
            current: source.current_swing_a,
            ramp: edge.map(|time| time / part),
            unknown_basis: unknown_basis && edge.is_some(),
            source: source.source_impedance_ohm,
            load: victim.load_impedance_ohm,
            input: victim.input_capacitance_f,
            budget: victim.allowable_noise_v.filter(|&volts| volts > 0.0),
            emits: source.spectrum.as_deref().map(bands),
            hears: victim.susceptibility_spectrum.as_deref().map(bands),
            aggressiveness: net.aggressiveness.unwrap_or(1.0),
            susceptibility: net.susceptibility.unwrap_or(1.0),
            priority: net.routing_priority,
            aggressor: source.voltage_swing_v.is_some()
                || source.current_swing_a.is_some()
                || edge.is_some()
                || source.repetition_frequency_hz.is_some()
                || source.spectrum.is_some()
                || net.aggressiveness.is_some(),
            victim: victim.load_impedance_ohm.is_some()
                || victim.input_capacitance_f.is_some()
                || victim.allowable_noise_v.is_some()
                || victim.susceptibility_spectrum.is_some()
                || net.susceptibility.is_some(),
            quiet: false,
        }
    }

    /// Whether anything here can say how much two nets disturb each other.
    pub(crate) fn known(&self) -> bool {
        self.aggressor || self.victim
    }

    /// Whether it changes a job at all: with a value to compare or a priority.
    pub(crate) fn usable(&self) -> bool {
        self.known() || self.priority.is_some()
    }

    /// What it weighs as a source and as a victim.
    pub(crate) fn weights(&self) -> [f64; 2] {
        [self.aggressiveness, self.susceptibility]
    }

    /// How far its routing comes before that of others, from -8 to 8. 0 is usual.
    pub(crate) fn criticality(&self) -> i8 {
        let priority = self.priority.unwrap_or(1.0).clamp(1.0 / 16.0, 16.0);
        let stated = priority.log2() * 2.0;
        // A small budget at a high impedance, or a fast and large step, comes before a net without either.
        let budget = self
            .budget
            .map_or(0.0, |volts| (NOMINAL_BUDGET / volts).log2().clamp(0.0, 4.0));
        let impedance = self.load.map_or(0.0, |ohms| {
            ((ohms / 1e4).log10().clamp(0.0, 2.0)) * f64::from(self.budget.is_some())
        });
        let victim = (budget + impedance) * self.susceptibility.min(1.0);
        let slew = self.swing.zip(self.ramp).map_or(0.0, |(volts, time)| {
            let usual = NOMINAL_SWING / NOMINAL_RAMP;
            (volts / time / usual).log2().clamp(0.0, 3.0)
        });
        let source = slew * self.aggressiveness.min(1.0);
        (stated + victim.max(source)).round().clamp(-8.0, 8.0) as i8
    }
}

/// `[from, to, level]`, in order, at most [`BANDS`].
fn bands(given: &[Band]) -> Vec<[f64; 3]> {
    let mut bands: Vec<[f64; 3]> = given
        .iter()
        .map(|band| [band.f_min_hz, band.f_max_hz, band.level()])
        .collect();
    bands.sort_by(|a, b| {
        a[0].total_cmp(&b[0])
            .then(a[1].total_cmp(&b[1]))
            .then(a[2].total_cmp(&b[2]))
    });
    while bands.len() > BANDS {
        let nearest = (1..bands.len())
            .min_by(|&a, &b| {
                let gap = |i: usize| bands[i][0] - bands[i - 1][1];
                gap(a).total_cmp(&gap(b))
            })
            .unwrap_or(1);
        let [_, to, level] = bands.remove(nearest);
        let before = &mut bands[nearest - 1];
        *before = [before[0], before[1].max(to), before[2].max(level)];
    }
    bands
}

/// The greatest product of levels where two spectra meet, 0 when they do not. `None`: one is not known. Bands that lie
/// over each other in one spectrum do not add up.
fn overlap(from: &Facts, to: &Facts) -> Option<f64> {
    let (emits, hears) = (from.emits.as_ref()?, to.hears.as_ref()?);
    let mut most: f64 = 0.0;
    for a in emits {
        for b in hears {
            if b[0] > a[1] {
                break;
            }
            if a[0] <= b[1] {
                most = most.max((a[2] * b[2]).min(f64::MAX));
            }
        }
    }
    Some(most)
}

/// What one net does to another.
#[derive(Clone, Debug, Default)]
pub(crate) struct Risk {
    /// The induced voltage over the noise budget, or the same with nominal values.
    pub(crate) value: f64,
    /// Every value was given and the formulas hold, so that `induced` is an estimate in volts.
    pub(crate) quantitative: bool,
    pub(crate) induced: Induced,
    pub(crate) assumed: BTreeSet<Assumed>,
    /// What it counts for in a choice between routes.
    pub(crate) weight: f64,
    pub(crate) overlap: Option<f64>,
}

impl Risk {
    pub(crate) fn weighted(&self) -> f64 {
        self.value * self.weight
    }
}

/// The values of a pair of nets, before a geometry is known.
pub(crate) struct Directed {
    step: Step,
    ends: Ends,
    budget: f64,
    assumed: BTreeSet<Assumed>,
    /// No nominal value is among them.
    given: bool,
    weight: f64,
    unknown_weight: f64,
    overlap: Option<f64>,
}

impl Directed {
    pub(crate) fn new(from: &Facts, to: &Facts, unknown_weight: f64) -> Self {
        let mut assumed = BTreeSet::new();
        let mut take = |value: Option<f64>, nominal: f64, why: Assumed| {
            value.unwrap_or_else(|| {
                assumed.insert(why);
                nominal
            })
        };
        // A source of current alone has no swing to speak of.
        let swing = if from.swing.is_none() && from.current.is_some() {
            take(None, 0.0, Assumed::NominalSwing)
        } else {
            take(from.swing, NOMINAL_SWING, Assumed::NominalSwing)
        };
        let ramp = take(from.ramp, NOMINAL_RAMP, Assumed::NominalEdge);
        let budget = take(to.budget, NOMINAL_BUDGET, Assumed::NominalBudget);
        let mut ends = Ends {
            source: to.source,
            load: to.load,
            input: to.input.unwrap_or(0.0),
        };
        if to.source.is_none() && to.load.is_none() {
            ends.load = Some(take(None, NOMINAL_IMPEDANCE, Assumed::NominalImpedance));
        }
        let given = assumed.is_empty();
        if from.unknown_basis {
            assumed.insert(Assumed::EdgeBasis);
        }
        if from.current.is_none() {
            assumed.insert(Assumed::CurrentFromLine);
        }
        let overlap = overlap(from, to);
        let spectral = overlap.map_or(1.0, |level| level.clamp(APART, LOUD));
        Self {
            step: Step {
                swing,
                current: from.current,
                ramp,
            },
            ends,
            budget,
            assumed,
            given,
            // Values have no greatest, so their product can be past every number. The least it can be is 0.
            weight: if from.aggressiveness <= 0.0 || to.susceptibility <= 0.0 {
                0.0
            } else {
                (from.aggressiveness * to.susceptibility * spectral).min(MOST_WEIGHT)
            },
            unknown_weight,
            overlap,
        }
    }

    /// `solid`: the heights and permittivities are those of the board and not a guess.
    pub(crate) fn risk(&self, runs: &[Stretch], solid: bool) -> Risk {
        let induced = induced(runs, &self.step, &self.ends);
        let mut assumed = self.assumed.clone();
        let supported = (runs.iter()).all(|run| run.coupling.validity != Validity::Unsupported);
        for (holds, why) in [
            (solid, Assumed::StackUp),
            (supported, Assumed::NoReference),
            (induced.regime != Regime::Long, Assumed::Unmatched),
            (!induced.bounded, Assumed::PastWeakCoupling),
        ] {
            if !holds {
                assumed.insert(why);
            }
        }
        let quantitative = self.given
            && solid
            && supported
            && induced.regime != Regime::Long
            && !induced.bounded
            && induced.near.is_finite()
            && induced.far.is_finite();
        Risk {
            value: (induced.peak() / self.budget).min(1e6),
            quantitative,
            induced,
            assumed,
            weight: self.weight(self.given),
            overlap: self.overlap,
        }
    }

    fn weight(&self, given: bool) -> f64 {
        let known = if given { 1.0 } else { self.unknown_weight };
        self.weight * known
    }

    /// The weighted risk of one run, without what a report needs.
    pub(crate) fn price(&self, run: Stretch) -> f64 {
        let induced = induced(&[run], &self.step, &self.ends);
        (induced.peak() / self.budget).min(1e6) * self.weight(self.given)
    }
}
