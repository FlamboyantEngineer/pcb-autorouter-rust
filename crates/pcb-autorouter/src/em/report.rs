//! The coupling of a finished board, for a person.

use std::cmp::Reverse;
use std::collections::BTreeSet;

use super::noise::Stretch;
use super::price::Field;
use super::risk::{Directed, Facts};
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
    pub(crate) fn board_report(&self) -> Option<ElectricalReport> {
        self.report_of(|field| Index::new(field.on_board(self)))
    }

    fn report_of(&self, tracks: impl Fn(&Field) -> Index) -> Option<ElectricalReport> {
        let electrical = self.electrical.as_ref()?;
        let (field, state) = Field::new(self, electrical);
        let mut report = field.report(electrical, state, &tracks(&field));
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
        let mut pairs = Vec::new();
        report.truncated = found.truncated;
        for (&[a, b], together) in &found.pairs {
            if together.parallel <= 0.0 {
                report.shielded_pairs += usize::from(together.shielded > 0.0);
                continue;
            }
            let directions = self.directions(a, b);
            if directions.iter().all(Option::is_none) {
                report.unknown_pairs += 1;
                continue;
            }
            report.parallel_nm += together.parallel;
            let [there, back] = directions;
            let rows = [
                (there, [a, b], together.runs.clone()),
                (back, [b, a], together.turned()),
            ];
            for (directed, nets, runs) in rows {
                if let Some(directed) = directed {
                    pairs.push(self.pair(&directed, nets, &runs, together));
                }
            }
        }
        report.pairs = pairs.len();
        for pair in &pairs {
            report.quantitative += usize::from(pair.quantitative);
            report.over_budget += usize::from(pair.quantitative && pair.risk > 1.0);
            report.worst_risk = report.worst_risk.max(pair.risk);
            report.total_risk += pair.risk * pair.weight;
        }
        // A total order: the risk to nine places, then the names.
        let rank = |pair: &ElectricalPair| {
            let risk = (pair.risk * pair.weight * 1e9).min(1e18) as u64;
            (Reverse(risk), pair.aggressor.clone(), pair.victim.clone())
        };
        pairs.sort_by_cached_key(rank);
        pairs.truncate(self.limits.worst);
        report.worst = pairs;
    }

    fn pair(
        &self,
        directed: &Directed,
        [from, to]: [usize; 2],
        runs: &[Stretch],
        together: &Together,
    ) -> ElectricalPair {
        let risk = directed.risk(runs, together.known_stack);
        let length: f64 = runs.iter().map(|run| run.length).sum();
        let mean = |value: fn(&Stretch) -> f64| {
            runs.iter().map(|run| value(run) * run.length).sum::<f64>() / length
        };
        let mut layers: BTreeSet<[usize; 2]> = together.layers.clone();
        if from > to {
            layers = layers.into_iter().map(|[a, b]| [b, a]).collect();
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
