//! What a step on one line induces on another.
//!
//! Three cases, chosen by the time `t` that the step takes along the common run against its ramp `T`:
//!
//! - **Short**, `t <= T/4`: capacitance and inductance act as one part each. The current `Cm dV/dt` flows through the
//!   ends of the victim in parallel and the voltage `M dI/dt` divides over them in series. With `R` the ends in
//!   parallel and `Ct` all capacitance of the victim, the capacitive part is
//!   `dV Cm/Ct (1 - exp(-x))/x`, `x = T/(R Ct)`: `R Cm dV/T` for a low `R`, and the capacitive divider for a high one.
//! - **Matched**, longer and with ends near the impedance of the line: `NEXT = dV/4 (kC + kL) min(1, 2t/T)` and
//!   `FEXT = dV/2 (kC - kL) t/T`, for weak coupling and no loss. `FEXT` is negative where the inductive part is
//!   greater, as over a plane with air above, and 0 between two planes.
//! - **Long**, with other ends: reflections add up in ways that these formulas do not tell. The first case with the
//!   length that a step passes in half its ramp stands in, for comparisons only.
//!
//! The first case leaves out that the inductance of the victim and a capacitance at its end can ring. With a low driver
//! and an open receiver the true peak was up to 1.8 times the estimate in a simulation of the line.
//!
//! The first two agree where they meet: with both ends at the impedance of the line the parts of the first are the
//! terms of the second. See C. R. Paul, "Introduction to Electromagnetic Compatibility", for the first and
//! S. C. Thierauf, "High-Speed Circuit Board Signal Integrity", section 8.5, for the second.

use serde::{Deserialize, Serialize};

use super::Coupling;

/// Both ends of a matched line are within this part of its impedance.
const MATCHED: std::ops::RangeInclusive<f64> = 0.7..=1.4;
/// Coupling above which a line changes the signal of its neighbour enough to come back.
const WEAK: f64 = 0.25;

/// A run of two lines beside each other. The first of [`coupling`](Self::coupling) is the source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stretch {
    /// Its length in metres.
    pub length: f64,
    /// What a metre does.
    pub coupling: Coupling,
}

/// A step on the source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// Its height in volts, peak to peak.
    pub swing: f64,
    /// The current that comes with it, in amperes. `None`: what the impedance of the line takes.
    pub current: Option<f64>,
    /// Time from the beginning to the end of the ramp in seconds, not from 10 to 90 %.
    pub ramp: f64,
}

/// The victim at its ends.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ends {
    /// Impedance of its driver, in ohms.
    pub source: Option<f64>,
    /// Impedance of its receiver, in ohms.
    pub load: Option<f64>,
    /// Capacitance of the receiver, in farads.
    pub input: f64,
}

/// Which formulas an estimate comes from, see the [module](self).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Regime {
    /// The run is short against the ramp.
    #[default]
    Short,
    /// It is long and both ends of the victim match it.
    Matched,
    /// It is long and they do not, or nobody knows. Not a voltage to rely on.
    Long,
}

/// An estimate of the induced voltage, in volts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Induced {
    /// At the end of the victim beside the driver of the source.
    pub near: f64,
    /// At the other end. Negative when the inductive part is the greater one.
    pub far: f64,
    /// Where it comes from.
    pub regime: Regime,
    /// The far end is past a quarter of the step, where its formula ends, or the coupling is not weak.
    pub bounded: bool,
}

impl Induced {
    /// The greater of the two, without a sign.
    pub fn peak(&self) -> f64 {
        self.near.abs().max(self.far.abs())
    }
}

/// The voltage that a step induces over these runs. Runs of 0 length, or none, give 0.
pub fn induced(runs: &[Stretch], step: &Step, ends: &Ends) -> Induced {
    // Every sample of a search price is a single run. Its window fits on the stack.
    if let [run] = runs {
        return if run.length > 0.0 {
            estimate(&mut [(run, 0.0)], step, ends)
        } else {
            Induced::default()
        };
    }
    let mut window: Vec<_> = runs
        .iter()
        .filter(|run| run.length > 0.0)
        .map(|run| (run, 0.0))
        .collect();
    estimate(&mut window, step, ends)
}

fn estimate(window: &mut [(&Stretch, f64)], step: &Step, ends: &Ends) -> Induced {
    let flight = |run: &Stretch| {
        let [source, victim] = run.coupling.delay();
        run.length * f64::midpoint(source, victim)
    };
    let strength = |run: &Stretch| run.coupling.capacitive() + run.coupling.inductive();
    let strong = window.iter().any(|(run, _)| strength(run) > 2.0 * WEAK);
    let time: f64 = window.iter().map(|(run, _)| flight(run)).sum();
    if time <= 0.0 || step.ramp <= 0.0 {
        return Induced::default();
    }
    let short = time <= step.ramp / 4.0;
    // The near end sees a ramp from both ends of half its length. The runs that couple most count first.
    window.sort_by(|(a, _), (b, _)| strength(b).total_cmp(&strength(a)));
    let mut left = if short { time } else { step.ramp / 2.0 };
    for (run, part) in &mut *window {
        let delay = flight(run);
        *part = (left / delay).clamp(0.0, 1.0);
        left -= delay * *part;
    }
    let matched = || {
        let line = window
            .iter()
            .map(|(run, _)| run.coupling.impedance()[1] * flight(run))
            .sum::<f64>()
            / time;
        let matches = |end: Option<f64>| end.is_some_and(|end| MATCHED.contains(&(end / line)));
        matches(ends.source) && matches(ends.load)
    };
    if !short && matched() {
        let near = window
            .iter()
            .map(|(run, part)| strength(run) * flight(run) * part * 2.0 / step.ramp)
            .sum::<f64>();
        let far = window
            .iter()
            .map(|(run, _)| (run.coupling.capacitive() - run.coupling.inductive()) * flight(run))
            .sum::<f64>();
        let far = step.swing / 2.0 * far / step.ramp;
        let most = step.swing / 2.0;
        return Induced {
            near: step.swing / 4.0 * near,
            far: far.clamp(-most, most),
            regime: Regime::Matched,
            bounded: strong || far.abs() > most / 2.0,
        };
    }
    let over = |value: &dyn Fn(&Stretch) -> f64| -> f64 {
        window
            .iter()
            .map(|(run, part)| value(run) * run.length * part)
            .sum()
    };
    let between = over(&|run| run.coupling.mutual_capacitance);
    // All capacitance of the victim along the run. The rest of its track would only take from the voltage.
    let all = over(&|run| run.coupling.self_capacitance[1]) + ends.input;
    let conductance: f64 = [ends.source, ends.load]
        .into_iter()
        .flatten()
        .map(|end| 1.0 / end.max(1e-3))
        .sum();
    let x = step.ramp * conductance / all;
    let settled = if x > 1e-9 { -(-x).exp_m1() / x } else { 1.0 };
    let capacitive = step.swing * between / all * settled;
    let inductive = over(&|run| {
        let current = step.current;
        let current = current.unwrap_or_else(|| step.swing / run.coupling.impedance()[0]);
        run.coupling.mutual_inductance * current
    }) / step.ramp;
    // An end that nobody knows gets all of it.
    let shares = match (ends.source, ends.load) {
        (Some(source), Some(load)) if source + load > 0.0 => {
            [source, load].map(|end| end / (source + load))
        }
        _ => [1.0, 1.0],
    };
    Induced {
        near: capacitive + shares[0] * inductive,
        far: capacitive - shares[1] * inductive,
        regime: if short { Regime::Short } else { Regime::Long },
        bounded: strong,
    }
}
