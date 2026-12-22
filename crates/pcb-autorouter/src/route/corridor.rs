use std::collections::HashMap;

use crate::octilinear::NO_HEADING;
use crate::search::heading;

use super::{
    Anchor, Bounds, Copper, Duration, Error, Geometry, Grid, HashSet, Instant, Job, Net, Path,
    Point, Request, Search, Terminal, Track, accept_path, anchors, cross, distance, routing_layers,
};

const COARSE_NODES: usize = 12_000;
const MAX_COARSE_PITCH_MULTIPLE: i64 = 128;
const MAX_REFINEMENT_WINDOWS: usize = 48;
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

struct Corridor<'a, 'b> {
    request: &'a Request,
    net: &'a Net,
    bounds: Bounds,
    layers: &'b [usize],
    start: &'b [&'b Terminal],
    end: &'b [&'b Terminal],
}

impl Job {
    #[allow(clippy::too_many_arguments)] // the job, the connection and the copper it grows
    pub(super) fn route_corridor<'a>(
        &mut self,
        request: &'a Request,
        net: &'a Net,
        bounds: Bounds,
        layers: &[usize],
        start: &[&Terminal],
        end: &[&Terminal],
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<bool, Error> {
        let corridor = Corridor {
            request,
            net,
            bounds,
            layers,
            start,
            end,
        };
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
        let mut budget = MAX_REFINEMENT_WINDOWS;
        let mut attempted = HashSet::new();
        let mut previous_coarse = None;
        for alternative in 0..CORRIDOR_ALTERNATIVES {
            if started.elapsed() >= CORRIDOR_TIME_LIMIT {
                break;
            }
            let planning = Instant::now();
            let range = if alternative == 0 { local } else { bounds };
            let Some(preference_pitch) = coarse_pitch(bounds, range, request, layers.len()) else {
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
            let search = Search::new(
                &grid,
                anchors(request, geometry, net, &grid, corridor.start),
                anchors(request, geometry, net, &grid, corridor.end),
            );
            let preparation = planning.elapsed().as_micros();
            self.metrics.grid_prepare_us += preparation;
            let search_started = Instant::now();
            // Weighted coarse guidance is CPU-only. Actual fine windows use
            // the selected backend and its existing hardware bounds.
            let (path, expanded) = search.cpu();
            let duration = search_started.elapsed().as_micros();
            self.metrics.search_us += duration;
            self.metrics.corridor_planning_us += preparation + duration;
            self.metrics.cpu_expanded += expanded;
            self.metrics.corridor_attempts += 1;
            self.record_serial_window(&grid, preparation, (!search.is_empty()).then_some(duration));
            let Some(path) = path else {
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
            let failed = self.refine_corridor(
                &corridor,
                &path,
                &joins,
                preference_pitch,
                &mut budget,
                started,
                copper,
                geometry,
            )?;
            if let Some(failed) = failed {
                avoid.push(failed);
            } else {
                let tiles: HashSet<_> = joins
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
            if budget == 0 {
                break;
            }
        }
        self.metrics.corridor_elapsed_us += started.elapsed().as_micros();
        Ok(false)
    }

    #[allow(clippy::too_many_arguments)] // the plan, its budget and the copper it grows
    fn refine_corridor<'a>(
        &mut self,
        corridor: &Corridor<'a, '_>,
        coarse: &Path,
        joins: &[(Point, usize)],
        pitch: i64,
        budget: &mut usize,
        started: Instant,
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<Option<Point>, Error> {
        let Corridor {
            request,
            net,
            bounds,
            layers,
            start,
            end,
        } = *corridor;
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
        let stride = (64 * request.grid_nm / pitch).clamp(1, 8) as usize;
        let mut seams: Vec<_> = joins.iter().step_by(stride).copied().collect();
        seams.extend(joins.last().copied());
        seams.dedup();
        let mut refinements: Vec<_> = seams.into_iter().map(Some).collect();
        refinements.push(None);
        for next in refinements {
            let a = seam.map_or(start_point, |join: Join| join.position);
            let b = next.map_or(end_point, |join| join.0);
            let mut accepted = false;
            // Each successful refinement adds staged copper. Only alternate
            // windows for the same unmodified segment may share a mask.
            let mut previous_grid = None;
            for margin in [8, 20] {
                if *budget == 0 || started.elapsed() >= CORRIDOR_TIME_LIMIT {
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
                if let Some(path) = self.find(&search, elapsed)? {
                    let next_seam = next.map(|(position, layer)| {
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
                    if accept_path(request, net, &grid, path, &mut trial, &mut trial_geometry) {
                        accepted = true;
                        seam = next_seam;
                        break;
                    }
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

fn coarse_pitch(bounds: Bounds, window: Bounds, request: &Request, layers: usize) -> Option<i64> {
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
        .is_some_and(|nodes| nodes <= COARSE_NODES)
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
