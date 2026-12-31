//! All nets at once: tracks may cross at first, and the crossings get dearer until the nets agree.
//!
//! This is negotiated congestion, from "`PathFinder`: A Negotiation-Based Performance-Driven Router for FPGAs" (1995),
//! on windows of the exact routing grid.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::{Mutex, PoisonError};
use std::thread;

use super::{
    Copper, Geometry, Net, Pass, Point, Request, Terminal, Track, Via, component, copper_clear,
    emit_checked, group_distance, new_drills_clear, route_window, routing_layers, usable_groups,
};
use crate::em::price::Field as Coupling;
use crate::geometry::{Bounds, drills_separate, trace_clearance_violated};
use crate::grid::Grid;
use crate::octilinear::ORTHO_COST;
use crate::protocol::NegotiationMetrics;
use crate::router::{Progress, Stop};
use crate::search::{Scratch, Search, anchors, quick};

/// Free space around the two groups of a link, in steps of the grid. The second is for links that found no way.
const REACH: [i64; 2] = [40, 120];
/// The same at most where vias are dear, so that a way without them is seen, or where tracks keep away from others.
const WIDEST_REACH: i64 = 400;
/// The largest window, in nodes.
const WINDOW_NODES: usize = 6_000_000;
/// Nodes of all windows that are kept from round to round.
const KEPT_NODES: usize = 40_000_000;
/// Nodes of the whole board, for all combinations of sizes. A net with sizes that have no room here only has the windows
/// that are kept.
const BOARD_NODES: usize = 80_000_000;
/// Columns and rows that one thread checks at a time.
const TILE: [usize; 2] = [128, 64];
/// The largest window for a second look with the full search.
const EXACT_NODES: usize = 180_000;
const ROUNDS: usize = 40;
/// Rounds without fewer crossings before it stops, for a first go and for one that goes on from laid copper.
const PATIENCE: [usize; 2] = [10, 20];
/// Where a go on from laid copper starts, in rounds: there, crossings are dear from the start.
const LATE: usize = 8;
/// A net with this many links, such as a supply, moves only those that cross others.
const MANY_LINKS: usize = 8;
/// Expanded search states of all rounds.
const EXPANSIONS: u64 = 600_000_000;
/// Nets searched at the same time. It is fixed, so that the result does not depend on the machine.
const BATCH: usize = 8;
/// Extra cost of a step over a track of another net in the first round, and how much it grows.
const CROSSING: f64 = 700.0;
const GROWTH: f64 = 1.35;
const MAX_CROSSING: f64 = 30_000.0;
/// Extra cost of a step where nets crossed before, for each time.
const MEMORY: u32 = 700;

/// Rounds with the full price for coupling. After them it falls by half every other round, since nets that still cross
/// need a way more than a quiet one.
const FULL_PRICE: usize = 6;

/// Extra cost of a step beside another link of the same net, for each try.
const OWN_PRICES: [u32; 3] = [500, 5_000, 30_000];

/// Two groups of a net to join.
struct Link<'a> {
    groups: [usize; 2],
    start: Vec<&'a Terminal>,
    end: Vec<&'a Terminal>,
    range: Bounds,
    /// What fixed copper allows, if it is kept.
    grid: Option<Grid>,
    /// Where that differs from the grid of the board, if only this is kept.
    changes: Option<Vec<(u32, u32)>>,
    stage: usize,
    /// It found no way in its largest window.
    given_up: bool,
}

struct Task<'a> {
    index: usize,
    net: &'a Net,
    track_spacing: i64,
    layers: Vec<usize>,
    links: Vec<Link<'a>>,
    window: Bounds,
    /// Where it has copper on the board.
    own: Vec<Bounds>,
    /// Whether a link is not laid and can still be tried.
    open: bool,
}

/// Extra cost of a via, which takes room on all layers. With it, boards got a third fewer.
fn via_price(request: &Request) -> u32 {
    request.costs.via / 3 * 4
}

/// [`REACH`], and more where a via is worth a longer detour or on a grid so fine that a net could not get away from what
/// it couples with.
fn reach(request: &Request, coupling: Option<&Coupling>) -> [i64; 2] {
    let detour = i64::from(request.costs.via / ORTHO_COST);
    let width = request.nets.iter().map(|net| net.width_nm).max();
    let way_out = coupling.zip(width).map_or(0, |(coupling, width)| {
        coupling.way_out(width) / request.grid_nm + 1
    });
    REACH.map(|reach| reach.max(detour.max(way_out).min(WIDEST_REACH)))
}

/// Pairs of nets that cross, the lower one first.
type Conflicts = BTreeSet<(usize, usize)>;

#[derive(Default)]
struct Found {
    copper: Copper,
    expanded: u64,
    /// Where it crosses others: layer and place.
    crossings: Vec<(usize, Point)>,
    /// Links without a way.
    failed: Vec<usize>,
}

struct Field<'a> {
    boards: BTreeMap<Sizes, Grid>,
    request: &'a Request,
    geometry: &'a Geometry<'a>,
    /// What tracks do to each other, when it counts.
    coupling: Option<&'a Coupling>,
    /// How often its price between these nets is halved by now.
    halved: u32,
    /// See [`reach`].
    reach: [i64; 2],
    bounds: Bounds,
    memory: HashMap<(usize, Point), u32>,
    crossing: u32,
    /// Room for the searches that run at the same time. It stays for as long as the field.
    scratch: Mutex<Vec<Scratch>>,
}

/// What the fixed copper of a board leaves free, to look at again as long as that stays the same.
pub(super) struct Boards {
    bounds: Bounds,
    grids: BTreeMap<Sizes, Grid>,
}

/// The copper of the nets that took part, by their index in the request.
type Laid = Vec<(usize, Option<Copper>)>;

/// Lays the nets of `order` that [`takes_part`] lets in. With `laid`, the copper of each net of the request, it goes on
/// from there. The result has only copper that is clear of all other, for a net that is not complete some of its links.
/// `None`: with fewer than two nets, or when it leaves no fewer links open than `laid`. `boards` are from an earlier go
/// with the same `geometry` and at least these nets, and are there for the next one afterwards. The price of `coupling`
/// starts halved this many times.
#[expect(
    clippy::too_many_arguments,
    reason = "the board, its nets, and what limits and watches the job"
)]
pub(super) fn negotiate(
    request: &Request,
    geometry: &Geometry<'_>,
    coupling: Option<(&Coupling, u32)>,
    bounds: Bounds,
    order: &[usize],
    laid: Option<&[Option<Copper>]>,
    boards: &mut Option<Boards>,
    stop: &Stop,
    threads: usize,
    progress: &mut dyn FnMut(Progress<'_>),
) -> (Option<Laid>, NegotiationMetrics) {
    let started = crate::clock::Instant::now();
    let (coupling, halved) = coupling.map_or((None, 0), |(own, halved)| (Some(own), halved));
    let reach = reach(request, coupling);
    let mut metrics = NegotiationMetrics::default();
    let groups: Vec<_> = order
        .iter()
        .filter(|&&index| takes_part(request, &request.nets[index]))
        .map(|&index| (index, places(&request.nets[index], geometry)))
        .collect();
    let mut tasks: Vec<Task<'_>> = groups
        .iter()
        .map(|(index, groups)| task(request, reach, *index, groups))
        .collect();
    if tasks.len() < if laid.is_some() { 1 } else { 2 } {
        return (None, metrics);
    }
    progress(Progress::Negotiating {
        round: 0,
        crossings: 0,
        nets: tasks.len(),
    });
    let known = boards.take().unwrap_or_else(|| {
        let area = area(request, reach, bounds, &tasks);
        let (grids, looked_at) = free(request, reach, geometry, area, &tasks, stop, threads);
        metrics.grid_nodes = looked_at;
        Boards {
            bounds: area,
            grids,
        }
    });
    metrics.nets = tasks.len();
    let mut field = Field {
        bounds: known.bounds,
        boards: known.grids,
        request,
        geometry,
        coupling,
        halved,
        reach,
        memory: HashMap::new(),
        crossing: CROSSING as u32,
        scratch: Mutex::default(),
    };
    let mut routes: Vec<Option<Copper>> = tasks
        .iter_mut()
        .map(|task| {
            let copper = laid?.get(task.index)?.clone()?;
            for track in &copper.tracks {
                task.window = task.window.union(Bounds::between(track.start, track.end));
            }
            task.open = copper.incomplete;
            Some(copper)
        })
        .collect();
    metrics.grid_nodes += keep(&field, &mut tasks, stop, threads);
    let missing = |tasks: &[Task<'_>], routes: &[Option<Copper>]| -> usize {
        tasks
            .iter()
            .zip(routes)
            .map(|row| row.0.missing(row.1.as_ref()))
            .sum()
    };
    let before = missing(&tasks, &routes);
    let mut conflicts: Conflicts = BTreeSet::new();
    let mut best = (before, routes.clone(), conflicts.clone());
    let mut since_best = 0;
    let (first_round, patience) = if laid.is_some() {
        (LATE, PATIENCE[1])
    } else {
        (0, PATIENCE[0])
    };
    for round in 0..ROUNDS {
        field.crossing =
            (CROSSING * GROWTH.powi((first_round + round) as i32)).min(MAX_CROSSING) as u32;
        field.halved = halved + (round.saturating_sub(FULL_PRICE) / 2) as u32;
        let crosses =
            |conflicts: &Conflicts, task| conflicts.iter().any(|&(a, b)| a == task || b == task);
        let mut waiting: Vec<usize> = (0..tasks.len())
            .filter(|&task| tasks[task].open || crosses(&conflicts, task))
            .collect();
        if waiting.is_empty() || stop.ended() || metrics.expanded > EXPANSIONS {
            break;
        }
        metrics.rounds += 1;
        progress(Progress::Negotiating {
            round: metrics.rounds,
            crossings: conflicts.len(),
            nets: tasks.len(),
        });
        while !waiting.is_empty() && !stop.ended() {
            // Two nets that cross do not move at the same time: both would give way.
            let mut batch: Vec<usize> = Vec::new();
            waiting.retain(|&task| {
                let alone = !batch
                    .iter()
                    .any(|&other| conflicts.contains(&(task.min(other), task.max(other))));
                let take = batch.len() < BATCH && alone;
                if take {
                    batch.push(task);
                }
                !take
            });
            batch.retain(|&task| tasks[task].open || crosses(&conflicts, task));
            let results = parallel(&batch, threads, |&task| {
                let kept = kept(request, &tasks, &routes, &conflicts, task);
                search(&field, &tasks[task], &tasks, &routes, task, &kept)
            });
            for (&task, found) in batch.iter().zip(results) {
                conflicts.retain(|&(a, b)| a != task && b != task);
                metrics.expanded += found.expanded;
                for place in found.crossings {
                    *field.memory.entry(place).or_default() += MEMORY;
                }
                widen(&field, &mut tasks[task], &found.failed);
                for (other, route) in routes.iter().enumerate() {
                    if other != task
                        && let Some(route) = route
                        && meet(
                            request,
                            &tasks[task],
                            whole(&found.copper),
                            &tasks[other],
                            whole(route),
                        )
                    {
                        conflicts.insert((task.min(other), task.max(other)));
                    }
                }
                routes[task] = Some(found.copper);
            }
        }
        let score = conflicts.len() + missing(&tasks, &routes);
        if score < best.0 {
            best = (score, routes.clone(), conflicts.clone());
            since_best = 0;
        } else {
            since_best += 1;
        }
        if conflicts.is_empty() && !tasks.iter().any(|task| task.open) || since_best >= patience {
            break;
        }
    }
    *boards = Some(Boards {
        bounds: field.bounds,
        grids: field.boards,
    });
    let (_, mut routes, conflicts) = best;
    metrics.crossings = conflicts.len();
    part(request, coupling, &tasks, &mut routes, &conflicts);
    let routes = exact(request, geometry, &tasks, routes);
    let improved = missing(&tasks, &routes) < before;
    if improved {
        let complete =
            |route: &&Option<Copper>| route.as_ref().is_some_and(|copper| !copper.incomplete);
        metrics.routed = routes.iter().filter(complete).count();
    }
    metrics.elapsed_us = started.elapsed().as_micros();
    let indices = tasks.iter().map(|task| task.index);
    (improved.then(|| indices.zip(routes).collect()), metrics)
}

/// Whether a net can be laid together with others. One with supply pins and capacitors has an order of its own.
pub(super) fn takes_part(request: &Request, net: &Net) -> bool {
    net.groups.len() > 1
        && net.decoupling.is_empty()
        && !net.groups.iter().any(Vec::is_empty)
        && !routing_layers(request, net).is_empty()
}

/// The groups of a net without the via places that are blocked. A group with no other keeps them.
fn places<'a>(net: &'a Net, geometry: &Geometry<'_>) -> Cow<'a, [Vec<Terminal>]> {
    if !net
        .groups
        .iter()
        .flatten()
        .any(|terminal| terminal.via_only)
    {
        return Cow::Borrowed(&net.groups);
    }
    let usable = usable_groups(net, &net.groups, geometry);
    Cow::Owned(
        usable
            .into_iter()
            .zip(&net.groups)
            .map(|(usable, all)| {
                if usable.is_empty() {
                    all.clone()
                } else {
                    usable
                }
            })
            .collect(),
    )
}

/// Everything that the largest windows of the nets can reach.
fn area(request: &Request, reach: [i64; 2], bounds: Bounds, tasks: &[Task<'_>]) -> Bounds {
    let [first, last] = reach;
    let more = request.grid_nm * (last - first);
    let all = tasks
        .iter()
        .map(|task| task.window)
        .reduce(Bounds::union)
        .map_or(bounds, |window| window.grow(more));
    Bounds {
        min: [0, 1].map(|axis| all.min[axis].max(bounds.min[axis])),
        max: [0, 1].map(|axis| all.max[axis].min(bounds.max[axis])),
    }
}

/// The tracks and vias of a net, or of one of its branches.
type Pieces<'a> = (&'a [Track], &'a [Via]);

fn whole(copper: &Copper) -> Pieces<'_> {
    (&copper.tracks, &copper.vias)
}

/// Its branches. Copper that has none counts as one.
fn branches(copper: &Copper) -> Vec<Pieces<'_>> {
    if copper.branches.is_empty() {
        return vec![whole(copper)];
    }
    let rows = copper.branches.iter();
    rows.map(|row| {
        (
            &copper.tracks[row.tracks.clone()],
            &copper.vias[row.vias.clone()],
        )
    })
    .collect()
}

/// The links of a net with many that can stay when it is laid again: those that cross no other net. Of a net with few,
/// all move, so that it can take another way as a whole.
fn kept(
    request: &Request,
    tasks: &[Task<'_>],
    routes: &[Option<Copper>],
    conflicts: &Conflicts,
    task: usize,
) -> Copper {
    let Some(copper) = routes[task]
        .as_ref()
        .filter(|copper| copper.branches.len() >= MANY_LINKS)
    else {
        return Copper::default();
    };
    let rivals: Vec<usize> = conflicts
        .iter()
        .filter(|&&(a, b)| a == task || b == task)
        .map(|&(a, b)| if a == task { b } else { a })
        .collect();
    let pieces = branches(copper);
    let clear = |branch: usize| {
        !rivals.iter().any(|&rival| {
            routes[rival].as_ref().is_some_and(|other| {
                meet(
                    request,
                    &tasks[task],
                    pieces[branch],
                    &tasks[rival],
                    whole(other),
                )
            })
        })
    };
    copper.with_branches(clear)
}

/// Takes out links until none cross, the one with the most crossings first. Of links with as many, one of a net that
/// matters less goes.
fn part(
    request: &Request,
    coupling: Option<&Coupling>,
    tasks: &[Task<'_>],
    routes: &mut [Option<Copper>],
    conflicts: &Conflicts,
) {
    let mut crossings = Vec::new();
    for &(a, b) in conflicts {
        let (Some(first), Some(second)) = (&routes[a], &routes[b]) else {
            continue;
        };
        for (i, &one) in branches(first).iter().enumerate() {
            for (j, &other) in branches(second).iter().enumerate() {
                if meet(request, &tasks[a], one, &tasks[b], other) {
                    crossings.push([(a, i), (b, j)]);
                }
            }
        }
    }
    let mut dropped = BTreeSet::new();
    loop {
        let mut counts: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for link in crossings.iter().flatten() {
            *counts.entry(*link).or_default() += 1;
        }
        let rank = |&(&link, &count): &(&(usize, usize), &usize)| {
            let net = tasks[link.0].index;
            let criticality = coupling.map_or(0, |coupling| coupling.criticality(net));
            (count, std::cmp::Reverse(criticality), link)
        };
        let Some((&worst, _)) = counts.iter().max_by_key(rank) else {
            break;
        };
        crossings.retain(|pair| !pair.contains(&worst));
        dropped.insert(worst);
    }
    let nets: BTreeSet<usize> = dropped.iter().map(|link| link.0).collect();
    for net in nets {
        routes[net] = routes[net].take().map(|copper| Copper {
            incomplete: true,
            ..copper.with_branches(|branch| !dropped.contains(&(net, branch)))
        });
    }
}

/// Runs a function for each item, on this many threads. One thread is the one that calls.
fn parallel<T: Sync, R: Send>(items: &[T], threads: usize, run: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = threads.min(items.len());
    if threads < 2 {
        return items.iter().map(run).collect();
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut results: Vec<(usize, R)> = thread::scope(|scope| {
        let workers: Vec<_> = (0..threads)
            .map(|_| {
                scope.spawn(|| {
                    let mut own = Vec::new();
                    loop {
                        let index = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        let Some(item) = items.get(index) else {
                            return own;
                        };
                        own.push((index, run(item)));
                    }
                })
            })
            .collect();
        workers
            .into_iter()
            .flat_map(|worker| worker.join().expect("a routing thread"))
            .collect()
    });
    results.sort_unstable_by_key(|(index, _)| *index);
    results.into_iter().map(|(_, result)| result).collect()
}

impl Task<'_> {
    fn sizes(&self) -> Sizes {
        [
            self.net.width_nm,
            self.net.clearance_nm,
            self.track_spacing,
            self.net.via_diameter_nm,
            self.net.via_drill_nm,
        ]
    }

    /// How many links have no copper.
    fn missing(&self, route: Option<&Copper>) -> usize {
        route.map_or(self.links.len(), |copper| {
            if copper.incomplete {
                self.links.len().saturating_sub(copper.branches.len())
            } else {
                0
            }
        })
    }
}

fn task<'a>(
    request: &'a Request,
    reach: [i64; 2],
    index: usize,
    groups: &'a [Vec<Terminal>],
) -> Task<'a> {
    let net = &request.nets[index];
    let layers = routing_layers(request, net);
    // The shortest tree over the groups.
    let mut pairs: Vec<_> = (0..groups.len())
        .flat_map(|a| (a + 1..groups.len()).map(move |b| (a, b)))
        .map(|(a, b)| (group_distance(&groups[a], &groups[b]), a, b))
        .collect();
    pairs.sort_unstable();
    let mut parents: Vec<usize> = (0..groups.len()).collect();
    let mut links = Vec::new();
    for (_, a, b) in pairs {
        let (first, second) = (component(&mut parents, a), component(&mut parents, b));
        if first != second {
            parents[second] = first;
            let (range, start, end) =
                route_window(&groups[a], &groups[b], request.grid_nm * reach[0]);
            links.push(Link {
                groups: [a, b],
                start,
                end,
                range,
                grid: None,
                changes: None,
                stage: 0,
                given_up: false,
            });
        }
    }
    let window = around(&links);
    Task {
        index,
        net,
        track_spacing: request.track_spacing(&net.name),
        layers,
        links,
        window,
        own: own_places(request, net),
        open: true,
    }
}

fn around(links: &[Link<'_>]) -> Bounds {
    links
        .iter()
        .map(|link| link.range)
        .reduce(Bounds::union)
        .expect("a net has a link")
}

/// Width, clearance, track spacing, via and hole determine which nets share a grid.
type Sizes = [i64; 5];

/// The board as a net without copper of its own sees it, for each combination of sizes that there is room for. Places
/// that no window of these nets can reach are closed. And the number of nodes that were looked at.
fn free(
    request: &Request,
    reach: [i64; 2],
    geometry: &Geometry<'_>,
    bounds: Bounds,
    tasks: &[Task<'_>],
    stop: &Stop,
    threads: usize,
) -> (BTreeMap<Sizes, Grid>, usize) {
    let mut boards = BTreeMap::new();
    let mut looked_at = 0;
    let layers: Vec<usize> = (0..request.layers.len())
        .filter(|&layer| tasks.iter().any(|task| task.layers.contains(&layer)))
        .collect();
    let mut room = BOARD_NODES;
    for task in tasks {
        let key = task.sizes();
        if boards.contains_key(&key) {
            continue;
        }
        let net = Net {
            name: "\0".to_owned(),
            groups: Vec::new(),
            ..task.net.clone()
        };
        let Some(mut board) = Grid::closed(
            bounds,
            request.grid_nm,
            &layers,
            request.grid_origin_nm,
            &request.costs,
            room,
        ) else {
            continue;
        };
        room -= board.edges.len();
        let extent = board.extent();
        let [first, last] = reach;
        let more = request.grid_nm * (last - first);
        let windows: Vec<Bounds> = (tasks.iter())
            .filter(|task| task.sizes() == key)
            .flat_map(|task| task.links.iter().map(|link| link.range.grow(more)))
            .collect();
        // One row and one column more, for the steps into the next tile.
        let tile = |corner: [usize; 2]| {
            let place = |axis: usize, step: usize| extent.min[axis] + step as i64 * request.grid_nm;
            let last = [board.width - 1, board.height - 1];
            Bounds {
                min: [0, 1].map(|axis| place(axis, corner[axis])),
                max: [0, 1].map(|axis| place(axis, (corner[axis] + TILE[axis]).min(last[axis]))),
            }
        };
        // Only what a link can look at. The rest stays closed.
        let tiles: Vec<[usize; 2]> = (0..board.height)
            .step_by(TILE[1])
            .flat_map(|y| (0..board.width).step_by(TILE[0]).map(move |x| [x, y]))
            .filter(|&corner| {
                let place = tile(corner);
                windows.iter().any(|window| window.intersects(place))
            })
            .collect();
        let grids = parallel(&tiles, threads, |&corner| {
            if stop.ended() {
                return None;
            }
            Grid::build_large(
                bounds,
                tile(corner),
                request.grid_nm,
                &layers,
                geometry,
                (&net, task.track_spacing),
                usize::MAX,
            )
        });
        for (corner, grid) in tiles.into_iter().zip(grids) {
            if let Some(grid) = grid {
                looked_at += grid.edges.len();
                board.add_tile(&grid, corner);
            }
        }
        boards.insert(key, board);
    }
    (boards, looked_at)
}

/// Around the copper and the holes of a net on the board.
fn own_places(request: &Request, net: &Net) -> Vec<Bounds> {
    let reach = net.width_nm.max(net.via_diameter_nm)
        + net.clearance_nm.max(request.track_spacing(&net.name))
        + net.via_drill_nm
        + request.min_hole_to_hole_nm
        + request.min_hole_to_copper_nm;
    let copper = request
        .obstacles
        .iter()
        .filter(|item| item.net == net.name && !item.zone)
        .map(|item| Bounds::polygon(&item.polygon).grow(reach + item.clearance_nm));
    let holes = request
        .drills
        .iter()
        .filter(|hole| hole.net == net.name)
        .map(|hole| Bounds::between(hole.at, hole.at).grow(reach + hole.diameter_nm));
    copper.chain(holes).collect()
}

fn cut(field: &Field<'_>, task: &Task<'_>, link: &Link<'_>) -> Option<Grid> {
    match field.boards.get(&task.sizes()) {
        Some(board) => Grid::cut(board, link.range, &task.layers, WINDOW_NODES),
        None => Grid::build_large(
            field.bounds,
            link.range,
            field.request.grid_nm,
            &task.layers,
            field.geometry,
            (task.net, task.track_spacing),
            WINDOW_NODES,
        ),
    }
}

fn build(field: &Field<'_>, task: &Task<'_>, link: &Link<'_>) -> Option<Grid> {
    let mut grid = cut(field, task, link)?;
    match &link.changes {
        Some(changes) => grid.apply(changes),
        None => grid.check_own(field.geometry, task.net, &task.own),
    }
    if !field.geometry.takes_vias(task.net) {
        // The grid of the board is for all nets of these sizes.
        grid.block_vias(|_| true);
    }
    grid.price_layers(field.request);
    grid.price_refill_risks(field.request, task.net);
    if let Some(coupling) = field.coupling {
        let prices = coupling.price_laid(task.net, &grid).into_iter();
        grid.add_prices(prices.map(|price| price >> field.halved).collect());
    }
    Some(grid)
}

/// What the copper of the net itself changes in its window.
fn changes(field: &Field<'_>, task: &Task<'_>, link: &Link<'_>) -> Option<Vec<(u32, u32)>> {
    let closed = cut(field, task, link)?;
    let mut grid = cut(field, task, link)?;
    grid.check_own(field.geometry, task.net, &task.own);
    Some(grid.changes(&closed))
}

/// Builds the windows that fit in memory. Of the others it keeps what is not in the grid of the board, or gives them up
/// when there is none. Returns the number of nodes that it had to look at without such a grid.
fn keep(field: &Field<'_>, tasks: &mut [Task<'_>], stop: &Stop, threads: usize) -> usize {
    let mut jobs = Vec::new();
    let mut total = 0;
    let mut looked_at = 0;
    for (index, task) in tasks.iter_mut().enumerate() {
        let on_board = field.boards.contains_key(&task.sizes());
        for (link, row) in task.links.iter_mut().enumerate() {
            let size = crate::grid::grid_extent(
                field.bounds,
                row.range,
                field.request.grid_nm,
                field.request.grid_origin_nm,
            )
            .map_or(0, |(_, width, height)| width * height * task.layers.len());
            let fits = total + size <= KEPT_NODES;
            if fits {
                total += size;
            }
            if !on_board {
                looked_at += if fits { size } else { 0 };
                row.given_up = !fits;
            }
            jobs.push((index, link, fits));
        }
    }
    let kept = parallel(&jobs, threads, |&(task, link, fits)| {
        let task = &tasks[task];
        let link = &task.links[link];
        if stop.ended() || link.given_up {
            return (None, None);
        }
        if fits {
            (build(field, task, link), None)
        } else {
            (None, changes(field, task, link))
        }
    });
    for ((task, link, _), (grid, changes)) in jobs.into_iter().zip(kept) {
        let link = &mut tasks[task].links[link];
        (link.grid, link.changes) = (grid, changes);
    }
    looked_at
}

/// Gives the links without a way more room, or gives up those that have had all.
fn widen(field: &Field<'_>, task: &mut Task<'_>, failed: &[usize]) {
    task.open = false;
    let reaches = field.reach;
    let on_board = field.boards.contains_key(&task.sizes());
    for &index in failed {
        let link = &mut task.links[index];
        if on_board && link.stage + 1 < reaches.len() {
            link.stage += 1;
            let extra = field.request.grid_nm * (reaches[link.stage] - reaches[link.stage - 1]);
            link.range = link.range.grow(extra);
            link.grid = None;
            link.changes = None;
            let known = changes(field, task, &task.links[index]);
            task.links[index].changes = known;
            task.open = true;
        } else {
            link.given_up = true;
        }
    }
    task.window = around(&task.links);
}

fn search(
    field: &Field<'_>,
    task: &Task<'_>,
    tasks: &[Task<'_>],
    routes: &[Option<Copper>],
    own: usize,
    kept: &Copper,
) -> Found {
    let mut expanded = 0;
    let mut last = Found::default();
    for own_price in OWN_PRICES {
        last = search_apart(field, task, tasks, routes, own, kept, own_price);
        expanded += last.expanded;
        if own_branches_clear(field.request, field.geometry, task.net, &last.copper)
            && new_drills_clear(field.request, &last.copper.vias)
        {
            break;
        }
    }
    last.expanded = expanded;
    last
}

/// One try, with this much to pay for a step beside a link of the same net.
fn search_apart(
    field: &Field<'_>,
    task: &Task<'_>,
    tasks: &[Task<'_>],
    routes: &[Option<Copper>],
    own: usize,
    kept: &Copper,
    own_price: u32,
) -> Found {
    let mut found = Found {
        copper: kept.clone(),
        ..Found::default()
    };
    let mut parents: Vec<usize> = (0..=task.links.len()).collect();
    for branch in &kept.branches {
        let [a, b] = branch.groups.map(|group| component(&mut parents, group));
        parents[b] = a;
    }
    for (index, link) in task.links.iter().enumerate() {
        let [a, b] = link.groups.map(|group| component(&mut parents, group));
        if link.given_up || a == b {
            continue;
        }
        match lay(field, task, link, tasks, routes, own, own_price, &mut found) {
            Some(()) => parents[b] = a,
            None => found.failed.push(index),
        }
    }
    found.copper.incomplete = found.copper.branches.len() < task.links.len();
    found
}

/// Lays one link beside the others that are found. `None`: there is no way.
#[expect(
    clippy::too_many_arguments,
    reason = "the link, its net and what is laid"
)]
fn lay(
    field: &Field<'_>,
    task: &Task<'_>,
    link: &Link<'_>,
    tasks: &[Task<'_>],
    routes: &[Option<Copper>],
    own: usize,
    own_price: u32,
    found: &mut Found,
) -> Option<()> {
    let built;
    let fixed = if let Some(grid) = &link.grid {
        grid
    } else {
        built = build(field, task, link)?;
        &built
    };
    let [(entry, crossed), (via, crossed_by_via)] = prices(
        field,
        task,
        fixed,
        tasks,
        routes,
        own,
        &found.copper,
        own_price,
    );
    let grid = fixed.priced(&entry, &via);
    let sources = anchors(field.request, field.geometry, task.net, &grid, &link.start);
    let targets = anchors(field.request, field.geometry, task.net, &grid, &link.end);
    let spare = || field.scratch.lock().unwrap_or_else(PoisonError::into_inner);
    let mut scratch = spare().pop().unwrap_or_default();
    let (path, expanded) = quick(
        &grid,
        &sources,
        &targets,
        via_price(field.request),
        &mut scratch,
    );
    spare().push(scratch);
    found.expanded += expanded;
    let path = match path {
        Some(path) => path,
        // The quick search can miss one.
        None if grid.edges.len() <= EXACT_NODES => Search::new(&grid, sources, targets).cpu().0?,
        None => return None,
    };
    let mut crossings = Vec::new();
    for pair in path.nodes.windows(2) {
        let (_, _, layer) = grid.xyz(pair[1]);
        let changes = grid.xyz(pair[0]).2 != layer;
        if crossed[pair[1]] || changes && crossed_by_via[pair[1] % grid.plane()] {
            crossings.push((grid.layers[layer], grid.point(pair[1])));
        }
    }
    let sizes = found.copper.sizes();
    let laid = emit_checked(
        field.request,
        task.net,
        &grid,
        path,
        &mut found.copper,
        field.geometry,
    );
    laid.then(|| {
        found.crossings.append(&mut crossings);
        found.copper.record_branch(link.groups, sizes);
    })
}

/// What it costs to enter each node and whether it is taken, and the same for placing a via there: for the copper of the other nets and what was
/// learnt in earlier rounds.
#[expect(
    clippy::too_many_arguments,
    reason = "the net, its window and what is laid"
)]
fn prices(
    field: &Field<'_>,
    task: &Task<'_>,
    grid: &Grid,
    tasks: &[Task<'_>],
    routes: &[Option<Copper>],
    own: usize,
    laid: &Copper,
    own_price: u32,
) -> [(Vec<u32>, Vec<bool>); 2] {
    let net = task.net;
    let mut entry = vec![0_u32; grid.edges.len()];
    let mut vias = vec![0_u32; grid.plane()];
    let plane = grid.plane();
    let window = grid.extent();
    let local = |name: &str| {
        grid.layers
            .iter()
            .position(|&layer| field.request.layers[layer] == *name)
    };
    let mut add = |copper: &Copper, other: &Task<'_>, price: u32| {
        let clearance = net.clearance_nm.max(other.net.clearance_nm);
        let track_gap = clearance.max(task.track_spacing).max(other.track_spacing);
        // visit_near uses a strict distance. Include touching copper at zero clearance.
        let reach = |width: i64, clearance: i64| {
            half_of(width)
                + if clearance == 0 {
                    i64::from(width % 2 == 0)
                } else {
                    clearance
                }
        };
        let around_via = |diameter, drill| field.request.via_clearance(clearance, diameter, drill);
        let own_via = around_via(net.via_diameter_nm, net.via_drill_nm);
        for track in &copper.tracks {
            let tracks = reach(track.width_nm + net.width_nm, track_gap);
            let via_reach = reach(track.width_nm + net.via_diameter_nm, own_via);
            let around = Bounds::between(track.start, track.end);
            if !window.intersects(around.grow(tracks.max(via_reach))) {
                continue;
            }
            if let Some(layer) = local(&track.layer) {
                grid.visit_near(track.start, track.end, tracks, |node| {
                    entry[layer * plane + node] += price;
                });
            }
            grid.visit_near(track.start, track.end, via_reach, |node| {
                vias[node] += price;
            });
        }
        for via in &copper.vias {
            let around = Bounds::between(via.at, via.at);
            let holes =
                half_of(net.via_drill_nm + via.drill_nm) + field.request.min_hole_to_hole_nm;
            let their_via = around_via(via.diameter_nm, via.drill_nm);
            let tracks = reach(via.diameter_nm + net.width_nm, their_via);
            let between = reach(
                via.diameter_nm + net.via_diameter_nm,
                own_via.max(their_via),
            );
            let far = between.max(holes);
            if !window.intersects(around.grow(far.max(tracks))) {
                continue;
            }
            for layer in 0..grid.layers.len() {
                grid.visit_near(via.at, via.at, tracks, |node| {
                    entry[layer * plane + node] += price;
                });
            }
            grid.visit_near(via.at, via.at, far, |node| vias[node] += price);
        }
    };
    for (other, route) in routes.iter().enumerate() {
        if other != own
            && let Some(route) = route
        {
            let index = tasks[other].index;
            let price = field.coupling.map_or(field.crossing, |coupling| {
                // A net that matters more is dearer to push aside, up to twice.
                let more = coupling.criticality(index).max(0) as u32;
                field.crossing + field.crossing / 8 * more
            });
            add(route, &tasks[other], price);
        }
    }
    // Only nearby foreign copper counts as a crossing for future rounds. A via's
    // base price, our own branches and earlier crossings are search costs alone.
    let taken = |prices: &[u32]| prices.iter().map(|&price| price > 0).collect();
    let (crossed, crossed_by_via) = (taken(&entry), taken(&vias));
    if let Some(coupling) = field.coupling {
        let others = routes.iter().enumerate().filter(|(other, _)| *other != own);
        let others = others.filter_map(|(other, route)| Some((other, route.as_ref()?)));
        let others: Vec<_> = others
            .flat_map(|(other, route)| coupling.segments(tasks[other].net, &route.tracks))
            .collect();
        let more = coupling.price(net, grid, &others, false);
        entry
            .iter_mut()
            .zip(more)
            .for_each(|(price, more)| *price += more >> field.halved);
    }
    for price in &mut vias {
        *price += via_price(field.request);
    }
    // The links of a net only meet at its pads. Those of a supply may meet anywhere.
    let width = net.width_nm;
    for track in &laid.tracks {
        if net.pass != Pass::Power
            && let Some(layer) = local(&track.layer)
        {
            grid.visit_near(track.start, track.end, width, |node| {
                entry[layer * plane + node] += own_price;
            });
        }
    }
    for via in &laid.vias {
        let holes = net.via_drill_nm + field.request.min_hole_to_hole_nm;
        grid.visit_near(via.at, via.at, holes, |node| vias[node] += own_price);
        // Its own via is free to use.
        let (x, y) = grid.nearest_xy(via.at);
        if let Some(node) = grid.node_if_in_grid(x, y, 0) {
            vias[node] = 0;
        }
    }
    for (&(layer, at), &price) in &field.memory {
        if window.contains(at)
            && let Some(layer) = grid.layers.iter().position(|&own| own == layer)
        {
            let (x, y) = grid.nearest_xy(at);
            if let Some(node) = grid.node_if_in_grid(x, y, layer) {
                entry[node] += price;
            }
        }
    }
    [(entry, crossed), (vias, crossed_by_via)]
}

fn half_of(width: i64) -> i64 {
    width / 2 + width % 2
}

/// Whether the copper of two nets comes too near.
fn meet(
    request: &Request,
    a: &Task<'_>,
    (tracks_a, vias_a): Pieces<'_>,
    b: &Task<'_>,
    (tracks_b, vias_b): Pieces<'_>,
) -> bool {
    let clearance = a.net.clearance_nm.max(b.net.clearance_nm);
    let track_gap = clearance.max(a.track_spacing).max(b.track_spacing);
    let widest = |net: &Net| net.width_nm.max(net.via_diameter_nm);
    let around_via =
        |net: &Net| request.via_clearance(clearance, net.via_diameter_nm, net.via_drill_nm);
    let copper = half_of(widest(a.net) + widest(b.net))
        + around_via(a.net).max(around_via(b.net)).max(track_gap);
    let holes = half_of(a.net.via_drill_nm + b.net.via_drill_nm) + request.min_hole_to_hole_nm;
    if !a.window.grow(copper.max(holes)).intersects(b.window) {
        return false;
    }
    let near = |p: Point, q: Point, r: Point, s: Point, width: i64, clearance: i64| {
        Bounds::between(p, q)
            .grow(half_of(width) + clearance)
            .intersects(Bounds::between(r, s))
            && trace_clearance_violated(p, q, r, s, width, clearance)
    };
    let tracks = |x: &Track, y: &Track| {
        x.layer == y.layer
            && near(
                x.start,
                x.end,
                y.start,
                y.end,
                x.width_nm + y.width_nm,
                track_gap,
            )
    };
    let around = |via: &Via| request.via_clearance(clearance, via.diameter_nm, via.drill_nm);
    let mixed = |via: &Via, track: &Track| {
        near(
            via.at,
            via.at,
            track.start,
            track.end,
            via.diameter_nm + track.width_nm,
            around(via),
        )
    };
    let vias = |x: &Via, y: &Via| {
        near(
            x.at,
            x.at,
            y.at,
            y.at,
            x.diameter_nm + y.diameter_nm,
            around(x).max(around(y)),
        ) || !drills_separate(
            x.at,
            x.drill_nm,
            y.at,
            y.drill_nm,
            request.min_hole_to_hole_nm,
        )
    };
    tracks_a
        .iter()
        .any(|x| tracks_b.iter().any(|y| tracks(x, y)) || vias_b.iter().any(|via| mixed(via, x)))
        || vias_a
            .iter()
            .any(|x| vias_b.iter().any(|y| vias(x, y)) || tracks_b.iter().any(|y| mixed(x, y)))
}

/// Keeps what passes the exact check of the router, one net after the other. Of a net that does not, it keeps the
/// links that do.
fn exact(
    request: &Request,
    fixed: &Geometry<'_>,
    tasks: &[Task<'_>],
    routes: Vec<Option<Copper>>,
) -> Vec<Option<Copper>> {
    let mut accepted: Vec<Option<Copper>> = Vec::with_capacity(tasks.len());
    let mut peers = fixed.emptied();
    for (task, copper) in tasks.iter().zip(routes) {
        let Some(copper) = copper else {
            accepted.push(None);
            continue;
        };
        let passes = |copper: &Copper| {
            copper_clear(request, task.net, fixed, copper)
                && copper_clear(request, task.net, &peers, copper)
                && new_drills_clear(request, &copper.vias)
                && own_branches_clear(request, fixed, task.net, copper)
        };
        let kept = if passes(&copper) {
            copper
        } else {
            let mut good: Vec<usize> = Vec::new();
            for branch in 0..copper.branches.len() {
                good.push(branch);
                if !passes(&copper.with_branches(|index| good.contains(&index))) {
                    good.pop();
                }
            }
            Copper {
                incomplete: copper.incomplete || good.len() < copper.branches.len().max(1),
                ..copper.with_branches(|index| good.contains(&index))
            }
        };
        peers.add_net(task.net, &kept.tracks, &kept.vias);
        let empty = kept.tracks.is_empty() && kept.vias.is_empty();
        accepted.push((!kept.incomplete || !empty).then_some(kept));
    }
    accepted
}

/// Whether the links of a net meet each other as the rules want.
fn own_branches_clear(request: &Request, fixed: &Geometry<'_>, net: &Net, copper: &Copper) -> bool {
    if copper.branches.len() < 2 || net.pass == Pass::Power {
        return true;
    }
    let mut geometry = fixed.emptied();
    copper.branches.iter().all(|branch| {
        let tracks = &copper.tracks[branch.tracks.clone()];
        let clear = tracks.iter().all(|track| {
            let layer = request.layers.iter().position(|name| *name == track.layer);
            layer.is_some_and(|layer| geometry.track_clear(net, layer, track.start, track.end))
        });
        for track in tracks {
            geometry.add_current_branch(track, net);
        }
        clear
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::Obstacle;

    fn pair(gap: i64, spacing: i64, holes: i64) -> Request {
        let mut request = Request::new(
            vec![
                [-10_000_000, -10_000_000],
                [10_000_000, -10_000_000],
                [10_000_000, 10_000_000],
                [-10_000_000, 10_000_000],
            ],
            vec!["F".into(), "B".into()],
        );
        request.grid_nm = 10_000;
        request.min_hole_to_hole_nm = holes;
        request.nets = [0, gap]
            .map(|y| Net {
                name: format!("S{y}"),
                width_nm: 200_000,
                clearance_nm: spacing,
                via_diameter_nm: 400_000,
                via_drill_nm: 200_000,
                groups: [0, 1_000_000]
                    .map(|x| {
                        vec![Terminal {
                            x_nm: x,
                            y_nm: y,
                            layers: vec!["F".into()],
                            ..Terminal::default()
                        }]
                    })
                    .into(),
                ..Net::default()
            })
            .into();
        request
    }

    fn copper(net: &Net, via: bool) -> Copper {
        let start = net.groups[0][0].position();
        let mut copper = Copper::default();
        if via {
            copper.vias.push(Via {
                net: net.name.clone(),
                at: start,
                diameter_nm: net.via_diameter_nm,
                drill_nm: net.via_drill_nm,
            });
        } else {
            copper.tracks.push(Track {
                net: net.name.clone(),
                layer: "F".into(),
                start,
                end: net.groups[1][0].position(),
                width_nm: net.width_nm,
            });
        }
        copper
    }

    #[test]
    fn negotiation_counts_contacts_and_spacing_beyond_the_search_windows() {
        for (gap, spacing, holes, via, conflict) in [
            (200_000, 0, 0, false, true),
            (200_001, 0, 0, false, false),
            (3_100_000, 3_000_000, 0, false, true),
            (3_200_000, 3_000_000, 0, false, false),
            (3_100_000, 0, 3_000_000, true, true),
            (3_200_000, 0, 3_000_000, true, false),
        ] {
            let request = pair(gap, spacing, holes);
            let [a, b] =
                [0, 1].map(|index| task(&request, REACH, index, &request.nets[index].groups));
            assert_eq!(
                meet(
                    &request,
                    &a,
                    whole(&copper(a.net, via)),
                    &b,
                    whole(&copper(b.net, via))
                ),
                conflict,
                "spacing {spacing}, holes {holes}, gap {gap}"
            );
        }
    }

    #[test]
    fn extra_track_spacing_applies_between_tasks_only_for_two_tracks() {
        let mut request = pair(3_100_000, 0, 0);
        request.track_spacing_nm.insert("S0".into(), 3_000_000);
        let [a, b] = [0, 1].map(|index| task(&request, REACH, index, &request.nets[index].groups));
        assert_ne!(a.sizes(), b.sizes());
        for (via_a, via_b) in [(false, false), (false, true), (true, false), (true, true)] {
            let first = copper(a.net, via_a);
            let second = copper(b.net, via_b);
            assert_eq!(
                meet(&request, &a, whole(&first), &b, whole(&second)),
                !via_a && !via_b
            );
        }
    }

    /// The board is cut into tiles, and only those that a net can reach are looked at.
    #[test]
    fn a_window_of_the_board_is_like_one_built_on_its_own() {
        let mut request = pair(5_000_000, 100_000, 0);
        request.obstacles = [
            [-300_000, 200_000],
            [600_000, -400_000],
            [1_200_000, 900_000],
        ]
        .map(|[x, y]| Obstacle {
            net: "other".into(),
            layer: "F".into(),
            polygon: vec![
                [x, y],
                [x + 250_000, y],
                [x + 250_000, y + 330_000],
                [x, y + 330_000],
            ],
            ..Obstacle::default()
        })
        .into();
        let geometry = Geometry::new(&request);
        let task = task(&request, REACH, 0, &request.nets[0].groups);
        let net = task.net;
        let link = task.links[0].range;
        let window = link.grow(request.grid_nm * (REACH[1] - REACH[0]));
        let board = Bounds::polygon(&request.outline);
        let never = Stop::default();
        let sizes = task.sizes();
        let (free, _) = free(&request, REACH, &geometry, board, &[task], &never, 2);
        let whole = &free[&sizes];
        assert_eq!([whole.width, whole.height], [2001, 2001]);
        assert_eq!(whole.edges[0], 0, "the far corner is not looked at");
        for part in [link, window] {
            let cut = Grid::cut(whole, part, &[0, 1], WINDOW_NODES).unwrap();
            let alone = Grid::build_large(
                board,
                part,
                10_000,
                &[0, 1],
                &geometry,
                geometry.track_rules(net),
                WINDOW_NODES,
            );
            assert_eq!(cut.edges, alone.unwrap().edges);
        }
    }

    #[test]
    fn only_other_nets_can_add_to_crossing_history() {
        let request = pair(500_000, 100_000, 0);
        let tasks = [0, 1].map(|i| task(&request, REACH, i, &request.nets[i].groups));
        let bounds = Bounds::between([0, 0], [1_000_000, 1_000_000]);
        let grid = Grid::closed(
            bounds,
            request.grid_nm,
            &[0, 1],
            [0, 0],
            &request.costs,
            25_000,
        )
        .unwrap();
        let field = Field {
            boards: BTreeMap::new(),
            request: &request,
            geometry: &Geometry::new(&request),
            bounds,
            coupling: None,
            halved: 0,
            reach: REACH,
            memory: [((0, [0, 0]), MEMORY)].into(),
            crossing: CROSSING as u32,
            scratch: Mutex::default(),
        };
        let cost = |other, laid: &Copper| {
            prices(
                &field,
                &tasks[0],
                &grid,
                &tasks,
                &[None, other],
                0,
                laid,
                OWN_PRICES[0],
            )
        };
        let [(entry, taken), (vias, blocked)] = cost(None, &Copper::default());
        assert_eq!(entry[0], MEMORY);
        assert_eq!(vias[0], 8_000);
        assert!(!taken.contains(&true) && !blocked.contains(&true));

        let mut own = copper(tasks[0].net, false);
        own.vias = copper(tasks[0].net, true).vias;
        let [(entry, taken), (vias, blocked)] = cost(None, &own);
        assert!(entry[0] > MEMORY && vias[1] > 8_000);
        assert!(!taken.contains(&true) && !blocked.contains(&true));

        let other = copper(tasks[1].net, false);
        let [(_, taken), (_, blocked)] = cost(Some(other), &own);
        let at = grid.node(0, 50, 0);
        assert!(taken[at] && blocked[at]);
        assert!(!taken[0] && !blocked[0]);
    }
}
