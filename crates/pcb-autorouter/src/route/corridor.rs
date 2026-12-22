use std::collections::HashMap;

use crate::octilinear::{HEADINGS, INF, NO_HEADING, VIA_COST};
use crate::search::heading;

use super::{
    Anchor, Bounds, Connection, Copper, Duration, Error, Geometry, Grid, HashSet, Instant, Job,
    Limits, Path, Point, Request, Search, Terminal, Track, anchors, cross, distance,
    routing_layers,
};

const COARSE_NODES: usize = 12_000;
/// The same in the second round: a finer grid has more lines between close pads and the copper that is
/// there by then. A search in it takes some tens of milliseconds.
const SECOND_COARSE_NODES: usize = 48_000;
const MAX_COARSE_PITCH_MULTIPLE: i64 = 128;
/// Fine windows of all plans of a connection in the first round.
const FIRST_REFINEMENT_WINDOWS: usize = 48;
/// Windows a plan of the second round may use beyond one for each of its pieces: second tries with more room.
const SPARE_REFINEMENT_WINDOWS: usize = 16;
/// Terminals of one side that look for a way to the coarse grid, the nearest first. Each costs one
/// or two fine windows and a search in them.
const ESCAPE_TERMINALS: usize = 4;
/// Coarse steps around a pad where its way to the coarse grid is looked for.
const ESCAPE_REACH: [i64; 2] = [2, 1];
const CORRIDOR_ALTERNATIVES: usize = 3;
const CORRIDOR_TIME_LIMIT: Duration = Duration::from_secs(4);
const DEMAND_TILE_NM: i64 = 2_000_000;

#[derive(Clone, Copy)]
struct Join {
    position: Point,
    layer: usize,
    heading: usize,
}

type DemandTile = (usize, i64, i64);
pub(super) type Demand = HashMap<DemandTile, u16>;

fn tile(layer: usize, [x, y]: Point) -> DemandTile {
    (
        layer,
        x.div_euclid(DEMAND_TILE_NM),
        y.div_euclid(DEMAND_TILE_NM),
    )
}

pub(super) fn batch_demand(request: &Request) -> Demand {
    let mut demand = Demand::new();
    for net in &request.nets {
        let layers = routing_layers(request, net);
        let mut groups: Vec<_> = net
            .groups
            .iter()
            .take(32)
            .filter_map(|group| group.iter().find(|terminal| !terminal.via_only))
            .collect();
        groups.sort_by_key(|terminal| terminal.position());
        let mut uses = HashSet::new();
        for group in groups.windows(2) {
            let [first, second] = [group[0], group[1]];
            let Some(&layer) = layers
                .iter()
                .find(|&&layer| {
                    first.layers.contains(&request.layers[layer])
                        && second.layers.contains(&request.layers[layer])
                })
                .or_else(|| layers.first())
            else {
                continue;
            };
            let [a, b] = [first.position(), second.position()];
            let steps = (distance(first, second) / DEMAND_TILE_NM).clamp(1, 64);
            for sample in 0..=steps {
                let location = [
                    a[0] + (b[0] - a[0]) * sample / steps,
                    a[1] + (b[1] - a[1]) * sample / steps,
                ];
                uses.insert(tile(layer, location));
            }
        }
        for location in uses {
            let load = demand.entry(location).or_default();
            *load = load.saturating_add(1);
        }
    }
    demand
}

/// A way over the coarse grid.
struct Plan {
    path: Path,
    joins: Vec<(Point, usize)>,
    pitch: i64,
    /// Whether the first and the last piece leave their pad by a way of the fine grid.
    escapes: [bool; 2],
}

impl Job {
    pub(super) fn route_corridor<'a>(
        &mut self,
        corridor: &Connection<'a, '_>,
        limits: Limits,
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<bool, Error> {
        let Connection {
            request,
            net,
            index,
            bounds,
            layers,
            start,
            end,
            ..
        } = *corridor;
        let started = Instant::now();
        let Some((first, last)) = start
            .iter()
            .flat_map(|first| end.iter().map(move |last| (*first, *last)))
            .min_by_key(|(first, last)| distance(first, last))
        else {
            return Ok(false);
        };
        let direct = Bounds::between(first.position(), last.position());
        let local = direct.grow((request.grid_nm * 64).max(distance(first, last) / 6));
        let mut avoid = Vec::new();
        let mut attempted = HashSet::new();
        let mut previous_coarse = None;
        let mut first_budget = FIRST_REFINEMENT_WINDOWS;
        for alternative in 0..CORRIDOR_ALTERNATIVES {
            if self.cancel.is_cancelled() {
                return Err(Error::Cancelled);
            }
            if started.elapsed() >= CORRIDOR_TIME_LIMIT || self.spent(limits) {
                break;
            }
            let planning = Instant::now();
            let range = if alternative == 0 { local } else { bounds };
            let nodes = if self.second_round {
                SECOND_COARSE_NODES
            } else {
                COARSE_NODES
            };
            let Some(preference_pitch) = coarse_pitch(bounds, range, request, layers.len(), nodes)
            else {
                continue;
            };
            let Some(mut grid) = self.prepare_serial_grid(
                bounds,
                range,
                preference_pitch,
                layers,
                geometry,
                net,
                previous_coarse.as_ref(),
            ) else {
                continue;
            };
            // The second round has more windows and ways out of a pad.
            self.postpone(corridor.index);
            let spacing = (net.width_nm + net.clearance_nm).max(1);
            grid.price_entries(|grid, node| {
                let point = grid.point(node);
                let layer = grid.layers[grid.xyz(node).2];
                // The planar degree estimates available approaches. Scale the
                // score by copper spacing and accumulated accepted demand.
                let approaches: i64 = (grid.edges[node] & 255).count_ones().into();
                let capacity = ((approaches * preference_pitch) / (8 * spacing)).max(1);
                let demand =
                    i64::from(*self.corridor_demand.get(&tile(layer, point)).unwrap_or(&0));
                let failed_join = avoid.iter().any(|&position| {
                    Bounds::between(position, position)
                        .grow(preference_pitch * 2)
                        .contains(point)
                });
                ((demand * 125 / capacity).min(5000) + if failed_join { 8000 } else { 0 }) as u32
            });
            if grid.price_refill_risks(request, net) {
                self.metrics.refill_risk_coarse_windows += 1;
            }
            if !self.second_round {
                grid.lead_pitch = request.grid_nm;
            }
            // Between close pads a straight lead gets to no coarse node, or only to one without a
            // way on. The second round looks for the way out on the fine grid.
            let mut sides = [start, end].map(|terminals| {
                let anchors = anchors(request, geometry, net, &grid, terminals);
                (terminals, anchors, false)
            });
            for (terminals, anchors, escape) in &mut sides {
                if self.second_round {
                    let reached = self.escape(corridor, geometry, &grid, terminals)?;
                    if !reached.is_empty() {
                        *anchors = reached;
                        *escape = true;
                    }
                }
            }
            let [(_, sources, first), (_, targets, second)] = sides;
            let search = Search::new(&grid, sources, targets);
            let preparation = planning.elapsed().as_micros();
            self.metrics.grid_prepare_us += preparation;
            let search_started = Instant::now();
            // Weighted coarse guidance is CPU-only. Actual fine windows use
            // the selected backend and its existing hardware bounds.
            let (mut path, mut expanded, frontier) = search.cpu_search(self.second_round, u64::MAX);
            if self.second_round && path.is_none() {
                for (anchors, terminals) in [(&search.sources, start), (&search.targets, end)] {
                    if anchors.is_empty() {
                        self.evidence[index].inspect_pad(request, geometry, net, layers, terminals);
                    }
                }
                self.evidence[index].inspect_frontier(&grid, geometry, net, frontier);
            }
            let searched = !search.is_empty();
            if !self.second_round
                && let Some(found) = &mut path
                && let vias = layer_changes(&grid, found)
                && vias > 0
            {
                // The first plan takes the ways out of the pads for much longer than they are, which
                // can turn the net away from its target. Then it needs vias to come back.
                grid.lead_pitch = grid.pitch();
                let [sources, targets] =
                    [start, end].map(|ends| anchors(request, geometry, net, &grid, ends));
                let (direct, more) = Search::new(&grid, sources, targets).cpu();
                expanded += more;
                if let Some(direct) = direct.filter(|path| layer_changes(&grid, path) < vias) {
                    *found = direct;
                }
            }
            let duration = search_started.elapsed().as_micros();
            self.metrics.search_us += duration;
            self.metrics.corridor_planning_us += preparation + duration;
            self.metrics.cpu_expanded += expanded;
            self.metrics.corridor_attempts += 1;
            self.record_serial_window(&grid, preparation, searched.then_some(duration));
            let Some(path) = path else {
                if alternative > 0 {
                    // The next plan sees the same grid of the whole board with other prices.
                    break;
                }
                if self.metrics.gpu_grid_reuse {
                    previous_coarse = Some(grid);
                }
                continue;
            };
            let joins: Vec<_> = path
                .nodes
                .iter()
                .map(|&node| (grid.point(node), grid.layers[grid.xyz(node).2]))
                .collect();
            if self.metrics.gpu_grid_reuse {
                previous_coarse = Some(grid);
            }
            if !attempted.insert(joins.clone()) {
                continue;
            }
            let plan = Plan {
                path,
                joins,
                pitch: preference_pitch,
                escapes: [first, second],
            };
            let failed = self.refine_corridor(
                corridor,
                &plan,
                &mut first_budget,
                limits,
                started,
                copper,
                geometry,
            )?;
            if let Some(failed) = failed {
                avoid.push(failed);
                if first_budget == 0 {
                    break;
                }
            } else {
                let tiles: HashSet<_> = plan
                    .joins
                    .into_iter()
                    .map(|(point, layer)| tile(layer, point))
                    .collect();
                for key in tiles {
                    let demand = self.corridor_demand.entry(key).or_default();
                    *demand = demand.saturating_add(1);
                }
                self.metrics.corridor_completed += 1;
                self.metrics.corridor_elapsed_us += started.elapsed().as_micros();
                return Ok(true);
            }
        }
        self.metrics.corridor_elapsed_us += started.elapsed().as_micros();
        Ok(false)
    }

    /// The coarse nodes that a pad reaches on the fine grid, with what the way there costs.
    fn escape(
        &mut self,
        corridor: &Connection<'_, '_>,
        geometry: &Geometry<'_>,
        coarse: &Grid,
        terminals: &[&Terminal],
    ) -> Result<Vec<Anchor>, Error> {
        let Connection {
            request,
            net,
            bounds,
            layers,
            ..
        } = *corridor;
        let pitch = coarse.pitch();
        let mut reached = Vec::new();
        for (terminal_index, terminal) in terminals.iter().enumerate().take(ESCAPE_TERMINALS) {
            if self.cancel.is_cancelled() {
                return Err(Error::Cancelled);
            }
            let at = terminal.position();
            let prepare = Instant::now();
            let Some((reach, mut grid)) = ESCAPE_REACH.into_iter().find_map(|reach| {
                let range = Bounds::between(at, at).grow(pitch * reach);
                Grid::build(bounds, range, request.grid_nm, layers, geometry, net)
                    .map(|grid| (reach, grid))
            }) else {
                self.skip_window(prepare.elapsed().as_micros());
                continue;
            };
            self.price_fine_grid(request, net, &mut grid);
            let sources = anchors(request, geometry, net, &grid, &[*terminal]);
            let elapsed = prepare.elapsed().as_micros();
            if sources.is_empty() {
                self.record_serial_window(&grid, elapsed, None);
                continue;
            }
            let searching = Instant::now();
            let costs = Search::new(&grid, sources, Vec::new()).costs();
            self.record_serial_window(&grid, elapsed, Some(searching.elapsed().as_micros()));
            let (x, y) = coarse.nearest_xy(at);
            for (local, &layer) in layers.iter().enumerate() {
                // A via costs the same number of steps on both grids, so what the scale below takes off comes back.
                let via = if terminal.layers.contains(&request.layers[layer]) {
                    0
                } else {
                    i64::from(VIA_COST) * (pitch - request.grid_nm)
                };
                for dy in -reach..=reach {
                    for dx in -reach..=reach {
                        let Some(node) = coarse.node_if_in_grid(x + dx, y + dy, local) else {
                            continue;
                        };
                        let point = coarse.point(node);
                        let (fine_x, fine_y) = grid.nearest_xy(point);
                        let Some(fine) = grid
                            .node_if_in_grid(fine_x, fine_y, local)
                            .filter(|&fine| grid.point(fine) == point)
                        else {
                            continue;
                        };
                        for heading in 0..HEADINGS {
                            let cost = costs[fine * HEADINGS + heading];
                            if cost < INF {
                                reached.push(Anchor {
                                    terminal_index,
                                    node,
                                    heading,
                                    points: vec![at],
                                    cost: ((i64::from(cost) * request.grid_nm + via) / pitch)
                                        as u32,
                                    via_at: None,
                                    breakout: None,
                                    lead_layer: None,
                                });
                            }
                        }
                    }
                }
            }
        }
        Ok(reached)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the plan, its budget and the copper it grows"
    )]
    fn refine_corridor<'a>(
        &mut self,
        corridor: &Connection<'a, '_>,
        plan: &Plan,
        first_budget: &mut usize,
        limits: Limits,
        started: Instant,
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<Option<Point>, Error> {
        let Connection {
            request,
            net,
            index,
            bounds,
            layers,
            start,
            end,
            ..
        } = *corridor;
        let coarse = &plan.path;
        let start_point = coarse.source.points[0];
        let end_point = coarse.target.points[0];
        // A coarse search may land anywhere inside the pad. Refine from its
        // original terminal even when the copper contact differs from its center.
        let start = [start[coarse.source.terminal_index]];
        let end = [end[coarse.target.terminal_index]];
        let mut trial = Copper {
            tracks: copper.tracks.clone(),
            vias: copper.vias.clone(),
            ..Copper::default()
        };
        let mut trial_geometry = geometry.clone();
        let mut seam = None;
        // Each consecutive window overlaps its neighbor at a fixed grid
        // position and layer. Limit the distance between seams at fine pitch.
        let stride = (64 * request.grid_nm / plan.pitch).clamp(1, 8) as usize;
        let mut seams: Vec<_> = plan.joins.iter().step_by(stride).copied().collect();
        seams.extend(plan.joins.last().copied());
        seams.dedup();
        let mut refinements: Vec<_> = seams.into_iter().map(Some).collect();
        refinements.push(None);
        let mut plan_budget = refinements.len() + SPARE_REFINEMENT_WINDOWS;
        let budget = if self.second_round {
            &mut plan_budget
        } else {
            first_budget
        };
        // The way that an escape found can use all of the window it was found in.
        let escape = ESCAPE_REACH[0] * plan.pitch / request.grid_nm;
        for next in refinements {
            let a = seam.map_or(start_point, |join: Join| join.position);
            let b = next.map_or(end_point, |join| join.0);
            let mut accepted = false;
            // Each successful refinement adds staged copper. Only alternate
            // windows for the same unmodified segment may share a mask.
            let mut previous_grid = None;
            let widest = (seam.is_none() && plan.escapes[0] || next.is_none() && plan.escapes[1])
                .then_some(escape);
            for margin in [8, 20].into_iter().chain(widest) {
                if *budget == 0 || started.elapsed() >= CORRIDOR_TIME_LIMIT || self.spent(limits) {
                    return Ok(Some(b));
                }
                *budget -= 1;
                let prepare = Instant::now();
                let area = Bounds::between(a, b).grow(request.grid_nm * margin);
                let Some(mut grid) = self.prepare_serial_grid(
                    bounds,
                    area,
                    request.grid_nm,
                    layers,
                    &trial_geometry,
                    net,
                    previous_grid.as_ref(),
                ) else {
                    self.skip_window(prepare.elapsed().as_micros());
                    continue;
                };
                self.price_fine_grid(request, net, &mut grid);
                let sources = seam.map_or_else(
                    || anchors(request, &trial_geometry, net, &grid, &start),
                    |join| join_anchor(&grid, join),
                );
                let targets = next.map_or_else(
                    || anchors(request, &trial_geometry, net, &grid, &end),
                    |(position, layer)| {
                        join_anchor(
                            &grid,
                            Join {
                                position,
                                layer,
                                heading: NO_HEADING,
                            },
                        )
                    },
                );
                let search = Search::new(&grid, sources, targets);
                let elapsed = prepare.elapsed().as_micros();
                self.metrics.grid_prepare_us += elapsed;
                self.metrics.connection_attempts += 1;
                self.metrics.corridor_refinement_windows += 1;
                let (path, frontier) = self.find_window(&search, elapsed, self.second_round)?;
                self.evidence[index].inspect_frontier(&grid, &trial_geometry, net, frontier);
                let Search {
                    sources, targets, ..
                } = search;
                if let Some(path) = self.settle(
                    corridor,
                    &mut grid,
                    [sources, targets],
                    path,
                    &mut trial,
                    &mut trial_geometry,
                )? {
                    seam = next.map(|(position, layer)| {
                        let last_heading = path.nodes.last_chunk::<2>().map_or(
                            path.source.heading,
                            |[from, to]| {
                                if grid.xyz(*from).2 == grid.xyz(*to).2 {
                                    heading(grid.point(*from), grid.point(*to))
                                } else {
                                    NO_HEADING
                                }
                            },
                        );
                        Join {
                            position,
                            layer,
                            heading: last_heading,
                        }
                    });
                    accepted = true;
                    break;
                }
                if self.metrics.gpu_grid_reuse {
                    previous_grid = Some(grid);
                }
            }
            if !accepted {
                return Ok(Some(b));
            }
        }
        coalesce_seams(request, &mut trial.tracks, copper.tracks.len());
        copper.tracks = trial.tracks;
        copper.vias = trial.vias;
        copper.breakouts.extend(trial.breakouts);
        *geometry = trial_geometry;
        Ok(None)
    }
}

fn layer_changes(grid: &Grid, path: &Path) -> usize {
    path.nodes
        .windows(2)
        .filter(|pair| grid.xyz(pair[0]).2 != grid.xyz(pair[1]).2)
        .count()
}

fn coarse_pitch(
    bounds: Bounds,
    window: Bounds,
    request: &Request,
    layers: usize,
    limit: usize,
) -> Option<i64> {
    let pitch = request.grid_nm;
    let mut multiple = 4;
    while multiple <= MAX_COARSE_PITCH_MULTIPLE {
        if Grid::window_nodes(
            bounds,
            window,
            pitch * multiple,
            layers,
            request.grid_origin_nm,
        )
        .is_some_and(|nodes| nodes <= limit)
        {
            return Some(pitch * multiple);
        }
        multiple *= 2;
    }
    None
}

fn coalesce_seams(request: &Request, tracks: &mut Vec<Track>, previous: usize) {
    let appended = tracks.split_off(previous);
    for track in appended {
        if tracks.len() > previous {
            let last = tracks.last_mut().expect("appended corridor track");
            // As in emit_path, an off-grid pad attachment stays a separate short segment.
            if last.layer == track.layer
                && last.end == track.start
                && request.on_grid(last.start)
                && request.on_grid(track.end)
                && cross(last.start, last.end, track.end) == 0
                && (0..2).any(|axis| {
                    (last.end[axis] - last.start[axis]).signum()
                        * (track.end[axis] - track.start[axis]).signum()
                        > 0
                })
            {
                last.end = track.end;
                continue;
            }
        }
        tracks.push(track);
    }
}

fn join_anchor(grid: &Grid, join: Join) -> Vec<Anchor> {
    let Some(local) = grid.layers.iter().position(|&layer| layer == join.layer) else {
        return Vec::new();
    };
    let (x, y) = grid.nearest_xy(join.position);
    grid.node_if_in_grid(x, y, local)
        .filter(|&node| grid.point(node) == join.position)
        .map(|node| Anchor {
            terminal_index: 0,
            node,
            heading: join.heading,
            points: vec![join.position],
            cost: 0,
            via_at: None,
            breakout: None,
            lead_layer: None,
        })
        .into_iter()
        .collect()
}
