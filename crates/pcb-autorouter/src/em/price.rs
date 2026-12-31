//! What coupling costs in a search.

use std::cmp::Reverse;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::atomic::{AtomicU64, Ordering};

use super::noise::Stretch;
use super::risk::{Directed, Facts, Risk};
pub(crate) use super::runs::Segment;
use super::runs::{Index, Survey, Together, survey};
use super::stack::{LAYERS_APART, Shield, Stack};
use crate::crosstalk;
use crate::geometry::Bounds;
use crate::grid::Grid;
use crate::octilinear::ORTHO_COST;
use crate::protocol::{
    Electrical, ElectricalFallback, ElectricalMode, ElectricalOptions, ElectricalPreset, Net, Pass,
    Point, Reply, Request, Track,
};

/// Neighbouring nets that a window is priced for. The others are counted.
const NEIGHBOURS: usize = 64;
/// The run that a risk is priced for, in metres.
const PRICED_RUN: f64 = 10e-3;
/// A step beside one net costs at most this many steps more, and beside all of them at most twice that.
const MOST_STEPS: f64 = 4.0;
/// Distances at which the price beside one net is known. Between them it is a straight line.
const BINS: usize = 32;
/// Pieces of a track beside a plane are priced on their own when they are longer than this.
const PIECE: i64 = 2_000_000;

/// The options with those of the preset filled in.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Limits {
    pub(crate) strength: f64,
    pub(crate) reach: i64,
    pub(crate) unknown_weight: f64,
    pub(crate) reroutes: usize,
    /// Nets laid again without a gain before it stops.
    pub(crate) patience: usize,
    pub(crate) worst: usize,
}

impl Limits {
    pub(crate) fn new(options: &ElectricalOptions) -> Self {
        let (strength, reach, reroutes, patience, worst) = match options.preset {
            ElectricalPreset::Light => (1.0, 1_000_000, 8, 8, 16),
            ElectricalPreset::Balanced => (2.0, 1_500_000, 24, 12, 16),
            ElectricalPreset::Thorough => (4.0, 2_500_000, 64, 16, 64),
        };
        Self {
            strength: options.strength.unwrap_or(strength),
            reach: options.reach_nm.unwrap_or(reach),
            unknown_weight: options.unknown_weight.unwrap_or(0.5),
            reroutes: options.reroutes.unwrap_or(reroutes),
            patience,
            worst: options.worst.unwrap_or(worst),
        }
    }
}

/// Counts of the searches, which can run on several threads.
#[derive(Default)]
struct Counts {
    windows: AtomicU64,
    neighbours: AtomicU64,
    left: AtomicU64,
    comparisons: AtomicU64,
}

/// What a job knows about coupling. Nothing in it changes with the routes but `laid`.
pub(crate) struct Field {
    pub(crate) limits: Limits,
    pub(crate) stack: Stack,
    /// Those of the request come first, in its order, then those that only have copper on the board.
    pub(crate) names: Vec<String>,
    pub(crate) facts: Vec<Facts>,
    numbers: HashMap<String, usize>,
    layers: Vec<String>,
    layer_numbers: HashMap<String, usize>,
    partners: Vec<Option<usize>>,
    /// Tracks that were there before the job.
    fixed: Index,
    /// Those of the other nets of the job, while one is laid.
    laid: Vec<Segment>,
    counts: Counts,
}

impl Field {
    /// The field of a request and whether it counts in the search. `None`: the mode is off.
    pub(crate) fn of(request: &Request) -> Option<(Self, Result<(), ElectricalFallback>)> {
        let electrical = request.electrical.as_ref()?;
        if electrical.options.mode == ElectricalMode::Off {
            return None;
        }
        let (mut field, state) = Self::new(request, electrical);
        // Only searches need the old track index. Reports build one for the finished board.
        if state.is_ok() {
            field.fixed = Index::new(field.on_board(request));
        }
        Some((field, state))
    }

    pub(crate) fn new(
        request: &Request,
        electrical: &Electrical,
    ) -> (Self, Result<(), ElectricalFallback>) {
        let limits = Limits::new(&electrical.options);
        let planes = electrical.stack.iter().flat_map(|stack| &stack.planes);
        let planes: HashSet<&str> = planes.map(|plane| plane.net.as_str()).collect();
        let known = |name: &str, supply: bool| {
            let given = electrical.nets.get(name).map(Facts::new);
            given.filter(Facts::usable).unwrap_or_else(|| {
                Facts::unknown(
                    supply || planes.contains(&name) || electrical.supplies.contains(name),
                )
            })
        };
        let mut names: Vec<String> = Vec::new();
        let mut facts = Vec::new();
        let mut numbers = HashMap::new();
        for net in &request.nets {
            numbers.insert(net.name.clone(), names.len());
            names.push(net.name.clone());
            facts.push(known(&net.name, net.pass == Pass::Power));
        }
        let mut widths: Vec<i64> = (request.nets.iter())
            .flat_map(|net| {
                std::iter::once(net.width_nm).chain(net.layer_widths_nm.values().copied())
            })
            .collect();
        for item in &request.obstacles {
            if let Some(track) = item
                .straight_track
                .as_ref()
                .filter(|_| !item.net.is_empty())
            {
                widths.push(track.width_nm);
                if !numbers.contains_key(&item.net) {
                    numbers.insert(item.net.clone(), names.len());
                    names.push(item.net.clone());
                    facts.push(known(&item.net, false));
                }
            }
        }
        let partners = vec![None; names.len()];
        let layer_numbers = request.layers.iter().cloned().zip(0..).collect();
        let stack = Stack::new(request, electrical.stack.as_ref(), &widths, limits.reach);
        // With all sources or all victims at 0 there is no price, and only a priority can change something.
        let weightless = |side: usize| {
            let mut loud = facts.iter().filter(|own| !own.quiet);
            loud.all(|own| own.weights()[side] <= 0.0)
        };
        let weightless = (weightless(0) || weightless(1))
            && facts.iter().any(Facts::known)
            && facts.iter().all(|own| own.priority.is_none());
        let state = if limits.strength <= 0.0 || weightless {
            Err(ElectricalFallback::NoWeight)
        } else if facts.iter().any(Facts::usable) {
            Ok(())
        } else if electrical
            .nets
            .values()
            .map(Facts::new)
            .any(|facts| facts.usable())
        {
            Err(ElectricalFallback::NoKnownNet)
        } else {
            Err(ElectricalFallback::NoData)
        };
        let mut field = Self {
            limits,
            stack,
            names,
            facts,
            numbers,
            layers: request.layers.clone(),
            layer_numbers,
            partners,
            fixed: Index::default(),
            laid: Vec::new(),
            counts: Counts::default(),
        };
        for pair in &request.differential_pairs {
            field.pair_nets(&pair.positive_net, &pair.negative_net);
        }
        (field, state)
    }

    pub(super) fn pair_nets(&mut self, positive: &str, negative: &str) {
        if let (Some(&a), Some(&b)) = (self.numbers.get(positive), self.numbers.get(negative)) {
            (self.partners[a], self.partners[b]) = (Some(b), Some(a));
        }
    }

    pub(crate) fn on_board(&self, request: &Request) -> Vec<Segment> {
        let tracks = request.obstacles.iter().filter_map(|item| {
            let track = item.straight_track.as_ref()?;
            self.segment(
                &item.net,
                &item.layer,
                [track.start, track.end],
                track.width_nm,
            )
        });
        tracks.collect()
    }

    fn segment(
        &self,
        net: &str,
        layer: &str,
        [start, end]: [Point; 2],
        width: i64,
    ) -> Option<Segment> {
        Some(Segment {
            net: *self.numbers.get(net)?,
            layer: *self.layer_numbers.get(layer)?,
            start,
            end,
            width,
        })
    }

    /// All tracks of the finished board.
    pub(crate) fn finished(&self, request: &Request, reply: &Reply) -> Index {
        let mut all = Vec::new();
        for (layer, tracks) in crosstalk::segments(request, reply) {
            all.extend(tracks.iter().filter_map(|track| {
                self.segment(track.net, layer, [track.start, track.end], track.width)
            }));
        }
        Index::new(all)
    }

    /// Those tracks of a job as they are compared, with the widths that they get in the end.
    pub(crate) fn segments<'a>(
        &'a self,
        net: &'a Net,
        tracks: &'a [Track],
    ) -> impl Iterator<Item = Segment> + 'a {
        tracks.iter().filter_map(move |track| {
            let width = net.width_on(&track.layer).min(track.width_nm);
            self.segment(&net.name, &track.layer, [track.start, track.end], width)
        })
    }

    /// Takes the tracks of the other nets as they are now, for the searches that follow.
    pub(crate) fn set_laid(&mut self, laid: Vec<Segment>) {
        self.laid = laid;
    }

    pub(crate) fn price_laid(&self, net: &Net, grid: &Grid) -> Vec<u32> {
        self.price(net, grid, &self.laid, true)
    }

    /// Whether two nets have nothing to say about each other.
    pub(crate) fn apart(&self, a: usize, b: usize) -> bool {
        let (first, second) = (&self.facts[a], &self.facts[b]);
        self.paired(a, b) || first.quiet || second.quiet || !first.known() && !second.known()
    }

    /// How far a net comes before others, as [`Facts::criticality`] has it.
    pub(crate) fn criticality(&self, net: usize) -> i8 {
        self.facts.get(net).map_or(0, Facts::criticality)
    }

    /// Both directions between two nets. A direction of which neither side is known is left out.
    fn directions(&self, own: usize, other: usize) -> [Option<Directed>; 2] {
        [(own, other), (other, own)].map(|(from, to)| {
            let (from, to) = (&self.facts[from], &self.facts[to]);
            let counts = from.aggressor || to.victim;
            counts.then(|| Directed::new(from, to, self.limits.unknown_weight))
        })
    }

    /// The tracks of other nets that can have a price in a window.
    fn neighbours<'a>(
        &'a self,
        net: &Net,
        window: Bounds,
        laid: &'a [Segment],
        with_fixed: bool,
    ) -> Vec<&'a Segment> {
        let own = self.numbers.get(&net.name).copied();
        let Some(own) = own.filter(|&own| !self.facts[own].quiet) else {
            return Vec::new();
        };
        let reach = self.stack.reach + net.width_nm;
        let near = |segment: &&Segment| {
            Bounds::between(segment.start, segment.end)
                .grow(reach + segment.width)
                .intersects(window)
        };
        let mut tracks: Vec<&Segment> = laid.iter().filter(near).collect();
        if with_fixed {
            let distance = self.fixed.distance(self.stack.reach, net.width_nm);
            tracks.extend(self.fixed.within(window.grow(distance)).filter(near));
        }
        tracks.retain(|segment| segment.net != own && !self.apart(own, segment.net));
        tracks
    }

    /// How far a track of this width has to move from the line of another one until they no longer count for each other.
    pub(crate) fn way_out(&self, width: i64) -> i64 {
        self.stack.reach + width
    }

    /// The room that a window needs on each side, so that its net can keep away from the tracks that are there now. 0: none.
    pub(crate) fn room(&self, net: &Net, window: Bounds) -> i64 {
        if self.neighbours(net, window, &self.laid, true).is_empty() {
            0
        } else {
            self.way_out(net.width_nm)
        }
    }

    /// What it costs more to enter each node of a grid for the coupling with tracks around it, in thousandths of a step.
    /// Empty: nothing.
    ///
    /// The price of a step is that of a 10 mm run at its distance, so a route pays for the length that it stays beside a
    /// track. The dearest track of a net counts, not all of them, and the nets add up. It is never negative and has a
    /// limit, so the least cost of the way to the target stays a lower bound.
    pub(crate) fn price(
        &self,
        net: &Net,
        grid: &Grid,
        laid: &[Segment],
        with_fixed: bool,
    ) -> Vec<u32> {
        let mut tracks = self.neighbours(net, grid.extent(), laid, with_fixed);
        let Some(&own) = self.numbers.get(&net.name).filter(|_| !tracks.is_empty()) else {
            return Vec::new();
        };
        tracks.sort_by_key(|segment| segment.net);
        let mut nets: Vec<Neighbour<'_>> = tracks
            .chunk_by(|a, b| a.net == b.net)
            .map(|tracks| {
                let directions = self.directions(own, tracks[0].net);
                Neighbour { tracks, directions }
            })
            .collect();
        self.counts.windows.fetch_add(1, Ordering::Relaxed);
        if nets.len() > NEIGHBOURS {
            // Those that matter most, whatever their distance.
            let left = nets.len() - NEIGHBOURS;
            self.counts.left.fetch_add(left as u64, Ordering::Relaxed);
            nets.sort_by_cached_key(|row| (Reverse(row.importance()), row.tracks[0].net));
            nets.truncate(NEIGHBOURS);
        }
        self.counts
            .neighbours
            .fetch_add(nets.len() as u64, Ordering::Relaxed);
        let plane = grid.plane();
        let most = (2.0 * MOST_STEPS * f64::from(ORTHO_COST)) as u32;
        let mut prices = vec![0_u32; grid.edges.len()];
        let mut dearest = vec![0_u32; grid.edges.len()];
        let mut touched: Vec<usize> = Vec::new();
        for neighbour in &nets {
            let mut curves: Vec<(usize, usize, i64, Option<Curve>)> = Vec::new();
            for track in neighbour.tracks {
                for (local, &layer) in grid.layers.iter().enumerate() {
                    if layer.abs_diff(track.layer) > LAYERS_APART {
                        continue;
                    }
                    let known = curves.iter().position(|(own, theirs, width, _)| {
                        (*own, *theirs, *width) == (layer, track.layer, track.width)
                    });
                    let place = known.unwrap_or_else(|| {
                        let widths = [net.width_on(self.layer(layer)), track.width];
                        let curve = self.curve(neighbour, [layer, track.layer], widths);
                        curves.push((layer, track.layer, track.width, curve));
                        curves.len() - 1
                    });
                    let Some(curve) = &curves[place].3 else {
                        continue;
                    };
                    let mut visit = |start, end| {
                        grid.visit_apart(start, end, curve.reach, |node, squared| {
                            let node = local * plane + node;
                            let price = curve.at(squared.sqrt());
                            if price > dearest[node] {
                                if dearest[node] == 0 {
                                    touched.push(node);
                                }
                                dearest[node] = price;
                            }
                        });
                    };
                    if self.stack.planes_between(layer, track.layer) {
                        for (start, end) in pieces(track) {
                            let radius = (track.width / 2).max(net.width_nm);
                            let shield =
                                self.stack.shield(layer, track.layer, [start, end], radius);
                            if shield != Shield::Covered {
                                visit(start, end);
                            }
                        }
                    } else {
                        visit(track.start, track.end);
                    }
                }
            }
            for node in touched.drain(..) {
                let price = std::mem::take(&mut dearest[node]);
                prices[node] = (prices[node] + price).min(most);
            }
        }
        prices
    }

    pub(crate) fn layer(&self, number: usize) -> &str {
        &self.layers[number]
    }

    pub(crate) fn has(&self, net: &str) -> bool {
        self.numbers.contains_key(net)
    }

    /// Whether two nets are a differential pair, which couples on purpose.
    pub(crate) fn paired(&self, a: usize, b: usize) -> bool {
        self.partners[a] == Some(b)
    }

    /// The price beside a track for each distance. `None`: it has none.
    fn curve(
        &self,
        neighbour: &Neighbour<'_>,
        layers: [usize; 2],
        widths: [i64; 2],
    ) -> Option<Curve> {
        let (table, turned) = self.stack.table(layers, widths)?;
        let reach = self.stack.reach + widths[0].midpoint(widths[1]);
        let step = f64::from(ORTHO_COST);
        let prices: Vec<f64> = (0..BINS)
            .map(|bin| {
                let apart = reach as f64 * bin as f64 / (BINS - 1) as f64;
                let coupling = table.at(Stack::offset(table, apart, widths));
                let coupling = if turned { coupling.swapped() } else { coupling };
                let risk: f64 = [(0, coupling), (1, coupling.swapped())]
                    .into_iter()
                    .filter_map(|(side, coupling)| {
                        let run = Stretch {
                            length: PRICED_RUN,
                            coupling,
                        };
                        Some(neighbour.directions[side].as_ref()?.price(run))
                    })
                    .sum();
                (self.limits.strength * risk).min(MOST_STEPS) * step
            })
            .collect();
        // Below a thousandth of a step nothing changes.
        (prices.iter().any(|&price| price >= 1.0)).then_some(Curve { reach, prices })
    }

    /// The weighted risk of everything that a net has beside others, in both directions.
    pub(crate) fn exposure(&self, own: Vec<Segment>, others: &Index) -> f64 {
        let own = Index::new(own);
        let found = survey(&self.stack, others, Some(&own.segments), &|a, b| {
            self.apart(a, b)
        });
        self.count(&found);
        self.total(&found)
    }

    /// Everything that is beside each other among these tracks and of which something is known.
    pub(crate) fn survey(&self, tracks: &Index) -> Survey {
        let found = survey(&self.stack, tracks, None, &|a, b| self.apart(a, b));
        self.count(&found);
        found
    }

    pub(crate) fn count(&self, survey: &Survey) {
        self.counts
            .comparisons
            .fetch_add(survey.comparisons, Ordering::Relaxed);
    }

    /// The weighted risk of all pairs.
    fn total(&self, survey: &Survey) -> f64 {
        survey
            .pairs
            .iter()
            .map(|(&nets, own)| self.weighted(nets, own))
            .sum()
    }

    /// A pair counts once in the total and for both nets in the shares.
    pub(crate) fn shares(&self, survey: &Survey) -> (f64, BTreeMap<usize, f64>) {
        let mut total = 0.0;
        let mut shares = BTreeMap::new();
        for (&nets, together) in &survey.pairs {
            let risk = self.weighted(nets, together);
            total += risk;
            for net in nets {
                *shares.entry(net).or_default() += risk;
            }
        }
        (total, shares)
    }

    fn weighted(&self, nets: [usize; 2], together: &Together) -> f64 {
        self.risks(nets, together)
            .map(|(_, risk)| risk.weighted())
            .sum()
    }

    /// The first track is the source. Only reverse the runs when that direction counts.
    pub(super) fn risks(
        &self,
        [a, b]: [usize; 2],
        together: &Together,
    ) -> impl Iterator<Item = ([usize; 2], Risk)> {
        self.directions(a, b)
            .into_iter()
            .zip([[a, b], [b, a]])
            .filter_map(move |(directed, nets)| {
                let directed = directed?;
                let risk = if nets[0] == a {
                    directed.risk(&together.runs, together.known_stack)
                } else {
                    directed.risk(&together.turned(), together.known_stack)
                };
                Some((nets, risk))
            })
    }

    /// An index of tracks that were there before and of these.
    pub(crate) fn beside_fixed(&self, laid: impl Iterator<Item = Segment>) -> Index {
        Index::new(self.fixed.segments.iter().copied().chain(laid).collect())
    }

    /// Windows, neighbours, neighbours left out and comparisons so far.
    pub(crate) fn work(&self) -> [u64; 4] {
        let counts = &self.counts;
        [
            &counts.windows,
            &counts.neighbours,
            &counts.left,
            &counts.comparisons,
        ]
        .map(|count| count.load(Ordering::Relaxed))
    }
}

/// The tracks of one net near a window, and what it and the net of the window do to each other.
struct Neighbour<'a> {
    tracks: &'a [&'a Segment],
    directions: [Option<Directed>; 2],
}

impl Neighbour<'_> {
    /// How much this neighbour matters at a usual distance, to compare it with others.
    fn importance(&self) -> u64 {
        let run = Stretch {
            length: PRICED_RUN,
            coupling: super::Coupling {
                self_capacitance: [120e-12; 2],
                mutual_capacitance: 6e-12,
                self_inductance: [300e-9; 2],
                mutual_inductance: 30e-9,
                validity: super::Validity::Valid,
            },
        };
        let risk = self
            .directions
            .iter()
            .flatten()
            .map(|own| own.price(run))
            .sum::<f64>();
        (risk * 1e6) as u64
    }
}

struct Curve {
    reach: i64,
    prices: Vec<f64>,
}

impl Curve {
    fn at(&self, apart: f64) -> u32 {
        let place = apart / self.reach as f64 * (self.prices.len() - 1) as f64;
        let bin = (place as usize).min(self.prices.len() - 2);
        let part = (place - bin as f64).min(1.0);
        let (from, to) = (self.prices[bin], self.prices[bin + 1]);
        (from + part * (to - from)).round() as u32
    }
}

fn pieces(track: &Segment) -> impl Iterator<Item = (Point, Point)> {
    let [dx, dy] = [0, 1].map(|i| track.end[i] - track.start[i]);
    let count = dx.abs().max(dy.abs()) / PIECE + 1;
    let start = track.start;
    let at = move |step: i64| [start[0] + dx * step / count, start[1] + dy * step / count];
    (0..count).map(move |step| (at(step), at(step + 1)))
}
