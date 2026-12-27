//! All nets at once: tracks may cross at first, and the crossings get dearer until the nets agree.
//!
//! This is negotiated congestion, from "`PathFinder`: A Negotiation-Based Performance-Driven Router for FPGAs" (1995),
//! on windows of the exact routing grid.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::thread;

use super::{
    Copper, Geometry, Net, Pass, Point, Request, Terminal, Track, Via, component, copper_clear,
    emit_checked, group_distance, new_drills_clear, power_forest, route_window, routing_layers,
};
use crate::geometry::{Bounds, drills_separate, trace_clearance_violated};
use crate::grid::Grid;
use crate::protocol::NegotiationMetrics;
use crate::router::CancelToken;
use crate::search::{Scratch, Search, anchors, quick};

/// Free space around the two groups of a link, in steps of the grid. The second is for links that found no way.
const REACH: [i64; 2] = [40, 120];
/// The largest window, in nodes.
const WINDOW_NODES: usize = 6_000_000;
/// Nodes of all windows that are kept from round to round.
const KEPT_NODES: usize = 40_000_000;
/// Nodes of the whole board, for all combinations of sizes.
const BOARD_NODES: usize = 80_000_000;
/// Rows that one thread checks at a time.
const STRIP: usize = 64;
/// The largest window for a second look with the full search.
const EXACT_NODES: usize = 180_000;
const ROUNDS: usize = 40;
/// Rounds without fewer crossings before it stops.
const PATIENCE: usize = 10;
/// Expanded search states of all rounds.
const EXPANSIONS: u64 = 600_000_000;
/// Nets searched at the same time. It is fixed, so that the result does not depend on the machine.
const BATCH: usize = 8;
/// Extra cost of a step over a track of another net in the first round, and how much it grows.
const CROSSING: f64 = 700.0;
const GROWTH: f64 = 1.35;
const MAX_CROSSING: f64 = 30_000.0;
/// Extra cost of a via, which takes room on all layers. With it, boards got a third fewer.
const VIA: u32 = 8_000;
/// Extra cost of a step where nets crossed before, for each time.
const MEMORY: u32 = 350;

thread_local! {
    static SCRATCH: std::cell::RefCell<Scratch> = std::cell::RefCell::default();
}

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
    stage: usize,
}

struct Task<'a> {
    index: usize,
    net: &'a Net,
    layers: Vec<usize>,
    links: Vec<Link<'a>>,
    window: Bounds,
    /// Where it has copper on the board.
    own: Vec<Bounds>,
}

/// Pairs of nets that cross, the lower one first.
type Conflicts = BTreeSet<(usize, usize)>;

struct Found {
    copper: Copper,
    expanded: u64,
    /// Where it crosses others: layer and place.
    crossings: Vec<(usize, Point)>,
}

struct Field<'a> {
    boards: BTreeMap<Sizes, Grid>,
    request: &'a Request,
    geometry: &'a Geometry<'a>,
    bounds: Bounds,
    memory: HashMap<(usize, Point), u32>,
    crossing: u32,
}

/// Lays the nets of `order` that have two or more groups and none of which another part of the router takes care of.
/// The result has only nets that are complete and clear of each other.
pub(super) fn negotiate(
    request: &Request,
    geometry: &Geometry<'_>,
    bounds: Bounds,
    order: &[usize],
    cancel: &CancelToken,
) -> (Vec<(usize, Copper)>, NegotiationMetrics) {
    let started = crate::clock::Instant::now();
    let mut metrics = NegotiationMetrics::default();
    let mut tasks: Vec<Task<'_>> = order
        .iter()
        .filter_map(|&index| task(request, index))
        .collect();
    metrics.nets = tasks.len();
    if tasks.len() < 2 {
        return (Vec::new(), metrics);
    }
    let Some(boards) = boards(request, geometry, bounds, &tasks) else {
        return (Vec::new(), metrics);
    };
    let mut field = Field {
        boards,
        request,
        geometry,
        bounds,
        memory: HashMap::new(),
        crossing: CROSSING as u32,
    };
    keep(&field, &mut tasks);
    let mut routes: Vec<Option<Copper>> = tasks.iter().map(|_| None).collect();
    let mut conflicts: Conflicts = BTreeSet::new();
    let mut best: Option<(usize, Vec<Option<Copper>>, Conflicts)> = None;
    let mut since_best = 0;
    let mut hopeless = vec![false; tasks.len()];
    for round in 0..ROUNDS {
        field.crossing = (CROSSING * GROWTH.powi(round as i32)).min(MAX_CROSSING) as u32;
        let mut waiting: Vec<usize> = (0..tasks.len())
            .filter(|&task| {
                !hopeless[task]
                    && (routes[task].is_none()
                        || conflicts.iter().any(|&(a, b)| a == task || b == task))
            })
            .collect();
        if waiting.is_empty() || cancel.is_cancelled() || metrics.expanded > EXPANSIONS {
            break;
        }
        metrics.rounds += 1;
        while !waiting.is_empty() && !cancel.is_cancelled() {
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
            batch.retain(|&task| {
                routes[task].is_none() || conflicts.iter().any(|&(a, b)| a == task || b == task)
            });
            let results = parallel(&batch, |&task| {
                search(&field, &tasks[task], &tasks, &routes, task)
            });
            for (&task, found) in batch.iter().zip(results) {
                conflicts.retain(|&(a, b)| a != task && b != task);
                let Some(found) = found else {
                    routes[task] = None;
                    hopeless[task] = !widen(&field, &mut tasks[task]);
                    continue;
                };
                metrics.expanded += found.expanded;
                for place in found.crossings {
                    *field.memory.entry(place).or_default() += MEMORY;
                }
                for (other, route) in routes.iter().enumerate() {
                    if other != task
                        && let Some(route) = route
                        && meet(request, &tasks[task], &found.copper, &tasks[other], route)
                    {
                        conflicts.insert((task.min(other), task.max(other)));
                    }
                }
                routes[task] = Some(found.copper);
            }
        }
        let open = routes.iter().filter(|route| route.is_none()).count();
        let score = conflicts.len() + open;
        if best.as_ref().is_none_or(|(least, ..)| score < *least) {
            best = Some((score, routes.clone(), conflicts.clone()));
            since_best = 0;
        } else {
            since_best += 1;
        }
        if conflicts.is_empty() && open == hopeless.iter().filter(|&&no| no).count()
            || since_best >= PATIENCE
        {
            break;
        }
    }
    let Some((_, mut routes, mut conflicts)) = best else {
        return (Vec::new(), metrics);
    };
    metrics.crossings = conflicts.len();
    // Of nets that still cross, the one with the most crossings goes first.
    while !conflicts.is_empty() {
        let mut counts: BTreeMap<usize, usize> = BTreeMap::new();
        for &(a, b) in &conflicts {
            *counts.entry(a).or_default() += 1;
            *counts.entry(b).or_default() += 1;
        }
        let (&worst, _) = counts
            .iter()
            .max_by_key(|&(&task, &count)| (count, task))
            .expect("nets that cross");
        routes[worst] = None;
        conflicts.retain(|&(a, b)| a != worst && b != worst);
    }
    let accepted = exact(request, geometry, &tasks, routes);
    metrics.routed = accepted.len();
    metrics.elapsed_us = started.elapsed().as_micros();
    (accepted, metrics)
}

/// Runs a function for each item, on as many threads as there are.
fn parallel<T: Sync, R: Send>(items: &[T], run: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = thread::available_parallelism()
        .map_or(1, std::num::NonZero::get)
        .min(items.len());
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

fn task(request: &Request, index: usize) -> Option<Task<'_>> {
    let net = &request.nets[index];
    if net.groups.len() < 2
        || power_forest(net)
        || !net.decoupling.is_empty()
        || net.groups.iter().any(Vec::is_empty)
    {
        return None;
    }
    let layers = routing_layers(request, net);
    if layers.is_empty() {
        return None;
    }
    // The shortest tree over the groups.
    let mut pairs: Vec<_> = (0..net.groups.len())
        .flat_map(|a| (a + 1..net.groups.len()).map(move |b| (a, b)))
        .map(|(a, b)| (group_distance(&net.groups[a], &net.groups[b]), a, b))
        .collect();
    pairs.sort_unstable();
    let mut parents: Vec<usize> = (0..net.groups.len()).collect();
    let mut links = Vec::new();
    for (_, a, b) in pairs {
        let (first, second) = (component(&mut parents, a), component(&mut parents, b));
        if first != second {
            parents[second] = first;
            let (range, start, end) =
                route_window(&net.groups[a], &net.groups[b], request.grid_nm * REACH[0]);
            links.push(Link {
                groups: [a, b],
                start,
                end,
                range,
                grid: None,
                stage: 0,
            });
        }
    }
    let window = around(&links);
    Some(Task {
        index,
        net,
        layers,
        links,
        window,
        own: own_places(request, net),
    })
}

fn around(links: &[Link<'_>]) -> Bounds {
    let mut links = links.iter().map(|link| link.range);
    let first = links.next().expect("a net has a link");
    links.fold(first, |all, range| Bounds {
        min: [all.min[0].min(range.min[0]), all.min[1].min(range.min[1])],
        max: [all.max[0].max(range.max[0]), all.max[1].max(range.max[1])],
    })
}

/// Sizes that make a difference for where a net fits: width, clearance, via and hole.
type Sizes = [i64; 4];

fn sizes(net: &Net) -> Sizes {
    [
        net.width_nm,
        net.clearance_nm,
        net.via_diameter_nm,
        net.via_drill_nm,
    ]
}

/// The board as a net without copper of its own sees it, for each combination of sizes.
fn boards(
    request: &Request,
    geometry: &Geometry<'_>,
    bounds: Bounds,
    tasks: &[Task<'_>],
) -> Option<BTreeMap<Sizes, Grid>> {
    let mut boards = BTreeMap::new();
    let layers: Vec<usize> = (0..request.layers.len())
        .filter(|&layer| tasks.iter().any(|task| task.layers.contains(&layer)))
        .collect();
    let mut room = BOARD_NODES;
    for task in tasks {
        let key = sizes(task.net);
        if boards.contains_key(&key) {
            continue;
        }
        let net = Net {
            name: "\0".to_owned(),
            groups: Vec::new(),
            ..task.net.clone()
        };
        let mut board = Grid::closed(
            bounds,
            request.grid_nm,
            &layers,
            request.grid_origin_nm,
            room,
        )?;
        room -= board.edges.len();
        let height = board.height;
        let strips: Vec<usize> = (0..height).step_by(STRIP).collect();
        let extent = board.extent();
        let grids = parallel(&strips, |&first| {
            // One row more, for the steps into the next strip.
            let y = |row: usize| extent.min[1] + row as i64 * request.grid_nm;
            let rows = Bounds {
                min: [extent.min[0], y(first)],
                max: [extent.max[0], y((first + STRIP).min(height - 1))],
            };
            Grid::build_large(
                bounds,
                rows,
                request.grid_nm,
                &layers,
                geometry,
                &net,
                usize::MAX,
            )
        });
        for (first, rows) in strips.into_iter().zip(grids) {
            board.add_rows(&rows?, first);
        }
        boards.insert(key, board);
    }
    Some(boards)
}

/// Around the copper and the holes of a net on the board.
fn own_places(request: &Request, net: &Net) -> Vec<Bounds> {
    let reach = net.width_nm.max(net.via_diameter_nm)
        + net.clearance_nm
        + net.via_drill_nm
        + request.min_hole_to_hole_nm;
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

fn build(field: &Field<'_>, task: &Task<'_>, range: Bounds) -> Option<Grid> {
    let mut grid = Grid::cut(
        &field.boards[&sizes(task.net)],
        range,
        &task.layers,
        field.geometry,
        task.net,
        &task.own,
        WINDOW_NODES,
    )?;
    grid.price_refill_risks(field.request, task.net);
    Some(grid)
}

/// Builds the windows that fit in memory. The others are built each time.
fn keep(field: &Field<'_>, tasks: &mut [Task<'_>]) {
    let mut jobs = Vec::new();
    let mut total = 0;
    for (index, task) in tasks.iter().enumerate() {
        for (link, row) in task.links.iter().enumerate() {
            let size = crate::grid::grid_extent(
                field.bounds,
                row.range,
                field.request.grid_nm,
                field.request.grid_origin_nm,
            )
            .map_or(0, |(_, width, height)| width * height * task.layers.len());
            if total + size <= KEPT_NODES {
                total += size;
                jobs.push((index, link));
            }
        }
    }
    let grids = parallel(&jobs, |&(task, link)| {
        build(field, &tasks[task], tasks[task].links[link].range)
    });
    for ((task, link), grid) in jobs.into_iter().zip(grids) {
        tasks[task].links[link].grid = grid;
    }
}

/// Gives a net more room. False when it has had all.
fn widen(field: &Field<'_>, task: &mut Task<'_>) -> bool {
    let mut wider = false;
    for link in &mut task.links {
        if link.stage + 1 < REACH.len() {
            link.stage += 1;
            let extra = field.request.grid_nm * (REACH[link.stage] - REACH[link.stage - 1]);
            link.range = link.range.grow(extra);
            link.grid = None;
            wider = true;
        }
    }
    task.window = around(&task.links);
    wider
}

fn search(
    field: &Field<'_>,
    task: &Task<'_>,
    tasks: &[Task<'_>],
    routes: &[Option<Copper>],
    own: usize,
) -> Option<Found> {
    let mut expanded = 0;
    let mut last = None;
    for own_price in OWN_PRICES {
        let mut found = search_apart(field, task, tasks, routes, own, own_price)?;
        expanded += found.expanded;
        found.expanded = expanded;
        let clear = own_branches_clear(field.request, task.net, &found.copper)
            && new_drills_clear(field.request, &found.copper.vias);
        last = Some(found);
        if clear {
            break;
        }
    }
    last
}

/// One try, with this much to pay for a step beside a link of the same net.
fn search_apart(
    field: &Field<'_>,
    task: &Task<'_>,
    tasks: &[Task<'_>],
    routes: &[Option<Copper>],
    own: usize,
    own_price: u32,
) -> Option<Found> {
    let mut found = Found {
        copper: Copper::default(),
        expanded: 0,
        crossings: Vec::new(),
    };
    for link in &task.links {
        let built;
        let fixed = if let Some(grid) = &link.grid {
            grid
        } else {
            built = build(field, task, link.range)?;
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
        let (path, expanded) =
            SCRATCH.with_borrow_mut(|scratch| quick(&grid, &sources, &targets, scratch));
        found.expanded += expanded;
        let path = match path {
            Some(path) => path,
            // The quick search can miss one.
            None if grid.edges.len() <= EXACT_NODES => {
                Search::new(&grid, sources, targets).cpu().0?
            }
            None => return None,
        };
        for pair in path.nodes.windows(2) {
            let (_, _, layer) = grid.xyz(pair[1]);
            let changes = grid.xyz(pair[0]).2 != layer;
            let taken = crossed[pair[1]] || changes && crossed_by_via[pair[1] % grid.plane()];
            if taken {
                found
                    .crossings
                    .push((grid.layers[layer], grid.point(pair[1])));
            }
        }
        let sizes = found.copper.sizes();
        if !emit_checked(
            field.request,
            task.net,
            &grid,
            path,
            &mut found.copper,
            field.geometry,
        ) {
            return None;
        }
        found.copper.record_branch(link.groups, sizes);
    }
    Some(found)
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
    let mut add = |copper: &Copper, other: &Net, price: u32| {
        let clearance = net.clearance_nm.max(other.clearance_nm);
        // visit_near uses a strict distance. Include touching copper at zero clearance.
        let reach = |width| {
            half_of(width)
                + if clearance == 0 {
                    i64::from(width % 2 == 0)
                } else {
                    clearance
                }
        };
        for track in &copper.tracks {
            let tracks = reach(track.width_nm + net.width_nm);
            let via_reach = reach(track.width_nm + net.via_diameter_nm);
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
            let tracks = reach(via.diameter_nm + net.width_nm);
            let around = Bounds::between(via.at, via.at);
            let holes =
                half_of(net.via_drill_nm + via.drill_nm) + field.request.min_hole_to_hole_nm;
            let far = reach(via.diameter_nm + net.via_diameter_nm).max(holes);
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
            add(route, tasks[other].net, field.crossing);
        }
    }
    // Only nearby foreign copper counts as a crossing for future rounds. A via's
    // base price, our own branches and earlier crossings are search costs alone.
    let taken = |prices: &[u32]| prices.iter().map(|&price| price > 0).collect();
    let (crossed, crossed_by_via) = (taken(&entry), taken(&vias));
    for price in &mut vias {
        *price += VIA;
    }
    // The links of a net only meet at its pads.
    let width = net.width_nm;
    for track in &laid.tracks {
        if let Some(layer) = local(&track.layer) {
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
fn meet(request: &Request, a: &Task<'_>, first: &Copper, b: &Task<'_>, second: &Copper) -> bool {
    let clearance = a.net.clearance_nm.max(b.net.clearance_nm);
    let widest = |net: &Net| net.width_nm.max(net.via_diameter_nm);
    let copper = half_of(widest(a.net) + widest(b.net)) + clearance;
    let holes = half_of(a.net.via_drill_nm + b.net.via_drill_nm) + request.min_hole_to_hole_nm;
    if !a.window.grow(copper.max(holes)).intersects(b.window) {
        return false;
    }
    let near = |p: Point, q: Point, r: Point, s: Point, width: i64| {
        Bounds::between(p, q)
            .grow(half_of(width) + clearance)
            .intersects(Bounds::between(r, s))
            && trace_clearance_violated(p, q, r, s, width, clearance)
    };
    let tracks = |x: &Track, y: &Track| {
        x.layer == y.layer && near(x.start, x.end, y.start, y.end, x.width_nm + y.width_nm)
    };
    let mixed = |via: &Via, track: &Track| {
        near(
            via.at,
            via.at,
            track.start,
            track.end,
            via.diameter_nm + track.width_nm,
        )
    };
    let vias = |x: &Via, y: &Via| {
        near(x.at, x.at, y.at, y.at, x.diameter_nm + y.diameter_nm)
            || !drills_separate(
                x.at,
                x.drill_nm,
                y.at,
                y.drill_nm,
                request.min_hole_to_hole_nm,
            )
    };
    first.tracks.iter().any(|x| {
        second.tracks.iter().any(|y| tracks(x, y)) || second.vias.iter().any(|via| mixed(via, x))
    }) || first.vias.iter().any(|x| {
        second.vias.iter().any(|y| vias(x, y)) || second.tracks.iter().any(|y| mixed(x, y))
    })
}

/// Keeps the routes that pass the exact check of the router, one after the other.
fn exact(
    request: &Request,
    fixed: &Geometry<'_>,
    tasks: &[Task<'_>],
    routes: Vec<Option<Copper>>,
) -> Vec<(usize, Copper)> {
    let mut accepted: Vec<(usize, Copper)> = Vec::new();
    for (task, copper) in tasks.iter().zip(routes) {
        let Some(copper) = copper else { continue };
        let mut peers = Geometry::without_obstacles(request);
        for (index, other) in &accepted {
            let clearance = request.nets[*index].clearance_nm;
            for track in &other.tracks {
                peers.add_track(track, clearance);
            }
            for via in &other.vias {
                peers.add_via(via, clearance);
            }
        }
        if copper_clear(request, task.net, fixed, &copper)
            && copper_clear(request, task.net, &peers, &copper)
            && new_drills_clear(request, &copper.vias)
            && own_branches_clear(request, task.net, &copper)
        {
            drop(peers);
            accepted.push((task.index, copper));
        }
    }
    accepted
}

/// Whether the links of a net meet each other as the rules want.
fn own_branches_clear(request: &Request, net: &Net, copper: &Copper) -> bool {
    if copper.branches.len() < 2 || net.pass == Pass::Power {
        return true;
    }
    let mut geometry = Geometry::without_obstacles(request);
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
            let [a, b] = [0, 1].map(|index| task(&request, index).unwrap());
            assert_eq!(
                meet(&request, &a, &copper(a.net, via), &b, &copper(b.net, via)),
                conflict,
                "spacing {spacing}, holes {holes}, gap {gap}"
            );
        }
    }

    #[test]
    fn only_other_nets_can_add_to_crossing_history() {
        let request = pair(500_000, 100_000, 0);
        let tasks = [0, 1].map(|i| task(&request, i).unwrap());
        let bounds = Bounds::between([0, 0], [1_000_000, 1_000_000]);
        let grid = Grid::closed(bounds, request.grid_nm, &[0, 1], [0, 0], 25_000).unwrap();
        let field = Field {
            boards: BTreeMap::new(),
            request: &request,
            geometry: &Geometry::new(&request),
            bounds,
            memory: [((0, [0, 0]), MEMORY)].into(),
            crossing: CROSSING as u32,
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
        assert_eq!(vias[0], VIA);
        assert!(!taken.contains(&true) && !blocked.contains(&true));

        let mut own = copper(tasks[0].net, false);
        own.vias = copper(tasks[0].net, true).vias;
        let [(entry, taken), (vias, blocked)] = cost(None, &own);
        assert!(entry[0] > MEMORY && vias[1] > VIA);
        assert!(!taken.contains(&true) && !blocked.contains(&true));

        let other = copper(tasks[1].net, false);
        let [(_, taken), (_, blocked)] = cost(Some(other), &own);
        let at = grid.node(0, 50, 0);
        assert!(taken[at] && blocked[at]);
        assert!(!taken[0] && !blocked[0]);
    }
}
