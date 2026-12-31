//! The coupling of a finished board, for a person.

use std::cmp::Reverse;
use std::collections::BTreeMap;

use super::noise::Stretch;
use super::price::Field;
use super::risk::{Facts, Risk};
use super::runs::{Index, Survey, Together, survey};
use super::{Assumed, Validity};
use crate::protocol::{
    Electrical, ElectricalCoverage, ElectricalFallback, ElectricalMode, ElectricalPair,
    ElectricalReport, ElectricalWork, Reply, Request, Shielding,
};

impl Request {
    /// Estimates the coupling between all tracks of the finished board, from [`Request::electrical`], also when its
    /// mode is off. `None`: the request has none. The reports of two replies to
    /// one request, such as with and without the mode, tell what it changed.
    pub fn electrical_report(&self, reply: &Reply) -> Option<ElectricalReport> {
        self.report_of(|field| field.finished(self, reply))
    }

    /// The same for the board before the job.
    #[cfg(feature = "board")]
    pub(crate) fn board_report(&self, pairs: &[[&str; 2]]) -> Option<ElectricalReport> {
        self.report_of(|field| {
            // Routed pairs are no longer in the job, but still couple on purpose.
            for [positive, negative] in pairs {
                field.pair_nets(positive, negative);
            }
            Index::new(field.on_board(self))
        })
    }

    fn report_of(&self, tracks: impl FnOnce(&mut Field) -> Index) -> Option<ElectricalReport> {
        let electrical = self.electrical.as_ref()?;
        let (mut field, state) = Field::new(self, electrical);
        let tracks = tracks(&mut field);
        let mut report = field.report(electrical, state, &tracks);
        report.active &= electrical.options.mode == ElectricalMode::On;
        Some(report)
    }
}

impl Field {
    pub(crate) fn report(
        &self,
        electrical: &Electrical,
        state: Result<(), ElectricalFallback>,
        tracks: &Index,
    ) -> ElectricalReport {
        let count = |holds: fn(&Facts) -> bool| self.facts.iter().filter(|own| holds(own)).count();
        let elsewhere = (electrical.nets.keys())
            .filter(|name| !self.has(name))
            .count();
        let mut report = ElectricalReport {
            active: state.is_ok(),
            fallback: state.err(),
            coverage: ElectricalCoverage {
                nets: self.facts.len(),
                known: count(Facts::known),
                aggressors: count(|own| own.aggressor),
                victims: count(|own| own.victim),
                elsewhere,
            },
            assumed_stack: !self.stack.solid,
            ..ElectricalReport::default()
        };
        // Pairs of which nothing is known are compared too, to say how many there are.
        let quiet =
            |a: usize, b: usize| self.facts[a].quiet || self.facts[b].quiet || self.paired(a, b);
        if self.facts.iter().any(Facts::known) {
            let found = survey(&self.stack, tracks, None, &quiet);
            self.count(&found);
            self.fill(&mut report, &found);
        }
        let (tables, table_hits) = self.stack.work();
        let [windows, neighbours, neighbours_left, comparisons] = self.work();
        report.work = ElectricalWork {
            tables,
            table_hits,
            windows,
            neighbours,
            neighbours_left,
            comparisons,
            ..ElectricalWork::default()
        };
        report
    }

    fn fill(&self, report: &mut ElectricalReport, found: &Survey) {
        let mut worst = BTreeMap::new();
        report.truncated = found.truncated;
        for (&[a, b], together) in &found.pairs {
            if together.parallel <= 0.0 {
                report.shielded_pairs += usize::from(together.shielded > 0.0);
                continue;
            }
            let mut risks = self.risks([a, b], together).peekable();
            if risks.peek().is_none() {
                report.unknown_pairs += 1;
                continue;
            }
            report.parallel_nm += together.parallel;
            for (nets, risk) in risks {
                report.pairs += 1;
                report.quantitative += usize::from(risk.quantitative);
                report.over_budget += usize::from(risk.quantitative && risk.value > 1.0);
                report.worst_risk = report.worst_risk.max(risk.value);
                report.total_risk += risk.weighted();

                // Keep only the requested rows, ordered by weighted risk to nine places, then by name.
                let score = (risk.weighted() * 1e9).min(1e18) as u64;
                let rank = (Reverse(score), nets.map(|net| self.names[net].as_str()));
                if worst.len() == self.limits.worst {
                    if worst.last_key_value().is_none_or(|(last, _)| *last <= rank) {
                        continue;
                    }
                    worst.pop_last();
                }
                worst.insert(rank, self.pair(risk, nets, together));
            }
        }
        report.worst = worst.into_values().collect();
    }

    fn pair(&self, risk: Risk, [from, to]: [usize; 2], together: &Together) -> ElectricalPair {
        let runs = &together.runs;
        let length: f64 = runs.iter().map(|run| run.length).sum();
        let mean = |value: fn(&Stretch) -> f64| {
            runs.iter().map(|run| value(run) * run.length).sum::<f64>() / length
        };
        let mut layers: Vec<_> = together.layers.iter().copied().collect();
        if from > to {
            for pair in &mut layers {
                pair.swap(0, 1);
            }
            layers.sort_unstable();
        }
        let validity = runs.iter().map(|run| run.coupling.validity).max();
        let mut validity = validity.unwrap_or(Validity::Unsupported);
        if risk.assumed.contains(&Assumed::StackUp) || risk.induced.bounded {
            validity = validity.max(Validity::Approximate);
        }
        ElectricalPair {
            aggressor: self.names[from].clone(),
            victim: self.names[to].clone(),
            risk: risk.value,
            quantitative: risk.quantitative,
            near_end_v: risk.quantitative.then_some(risk.induced.near),
            far_end_v: risk.quantitative.then_some(risk.induced.far),
            regime: risk.induced.regime,
            validity,
            layers: layers
                .into_iter()
                .map(|pair| pair.map(|layer| self.layer(layer).to_owned()))
                .collect(),
            parallel_nm: together.parallel,
            gap_nm: together.gap,
            mutual_capacitance: mean(|run| run.coupling.mutual_capacitance),
            mutual_inductance: mean(|run| run.coupling.mutual_inductance),
            shielding: if together.shielded > 0.0 {
                Shielding::Partial
            } else if together.unknown > 0.0 {
                Shielding::Unknown
            } else if together.open > 0.0 {
                Shielding::Open
            } else {
                Shielding::None
            },
            shielded_nm: together.shielded,
            crossings: together.crossings,
            overlap: risk.overlap,
            weight: risk.weight,
            assumed: risk.assumed,
        }
    }
}
