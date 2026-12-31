use std::{
    borrow::Cow,
    cell::OnceCell,
    cmp::Reverse,
    collections::{BTreeMap, BinaryHeap, HashMap, HashSet, VecDeque, hash_map::DefaultHasher},
    hash::{Hash, Hasher},
    panic::{AssertUnwindSafe, catch_unwind},
    sync::Arc,
    thread,
};

use crate::clock::Instant;
use crate::em::price::Field as Coupling;
use crate::error::Error;
use crate::geometry::{Bounds, Geometry, Prepared, cross, drills_separate, track_segment_legal};
use crate::gpu::{Gpu, GpuOptions, WindowResult};
use crate::grid::{Grid, MAX_NODES, grid_extent};
use crate::octilinear::{ORTHO_COST, VIA_COST};
use crate::protocol::{
    AttemptProfile, Backend, DecouplingResult, DecouplingStatus, DifferentialPairResult,
    ElectricalFallback, Failure, Metrics, MovementEdit, NegotiationMetrics, Net, NetOutcome,
    NetProfile, OptimizationMetrics, PadBreakout, PairFailure, PairStatus, Pass, Point,
    QualityRoute, Reply, Request, Ripup, SearchMode, Terminal, Track, Unresolved, VERSION, Via,
    WindowProfile,
};
use crate::router::{Progress, Stop};
use crate::search::{Anchor, Frontier, Path, Search, anchors};

const BATCH_NETS: usize = 32;
const BATCH_NODES: usize = 120_000;
const SEARCH_REACH: [i64; 3] = [8, 24, 64];
/// Grid nodes of the largest window for a net that is laid again for its coupling. A net gets one such try, so it can be
/// larger than the others.
const ROOMY_NODES: usize = 4 * MAX_NODES;
const POWER_WINDOW_LIMIT: usize = 320;
const POWER_NODE_LIMIT: usize = 4_000_000;
/// What each group adds to the two limits above in the second round, since each needs a link: a
/// request may have 1,024.
const POWER_WINDOWS_PER_GROUP: usize = 2;
const POWER_NODES_PER_GROUP: usize = 20_000;
/// Coarse plans of a net in the first round.
const FIRST_CORRIDORS: usize = 4;
/// In the second round, coarse plans without a result that a net, and each of its groups, gets. One that is blocked fails
/// in some milliseconds, one that is only large can take some seconds.
const CORRIDOR_FAILURES: usize = 16;
const CORRIDOR_FAILURES_PER_GROUP: usize = 4;
/// Further searches of a window whose path has two holes too close to each other.
const VIA_SPACING_RETRIES: usize = 6;
/// Times that all pairs are laid, each time with those first that did not fit, and the time after which there is no other round.
const PAIR_ROUNDS: usize = 4;
const PAIR_TIME_LIMIT_MS: u32 = 30_000;
const PROFILE_NETS: usize = 12;
const PROFILE_ATTEMPTS: usize = 4;
const PROFILE_WINDOWS: usize = 2;
const MOVEMENT_JOB_LIMIT: usize = 16;
const SIGNAL_NODE_LIMIT: usize = 20_000_000;
const SIGNAL_WINDOW_LIMIT: usize = 512;
/// Grid nodes of all tries of a net. In the second round a try gets what is left of them.
const NET_NODES: usize = 60_000_000;
/// Ideas that the clean-up checks in one job. One takes some microseconds.
pub(crate) const CLEANUP_PROBES: usize = 20_000;
const GPU_DIAGNOSTIC_EXPANSIONS: u64 = 4096;
/// The run that a price for coupling stands for.
const PRICED_NM: f64 = 10_000_000.0;
/// A net with less weighted risk than this is not laid again for it.
const LEAST_RISK: f64 = 0.05;
/// A new route stays when it leaves at most this part of the risk.
const ENOUGH_LESS: f64 = 0.9;
/// Weighted risk that no choice depends on.
const NO_RISK: f64 = 1e-3;
/// Other starts for nets that stay open: how far around such a net the nets are that move with it, `None` for all, and how
/// often the price for coupling is halved, `None` for no price. The first ones keep the rest of a quiet board.
const RESTARTS: [(Option<i64>, Option<u32>); 3] = [
    (Some(2_000_000), Some(2)),
    (Some(6_000_000), None),
    (None, None),
];
/// A start for a part of the board has at most a quarter of its nets, or this many.
const FEW_NETS: usize = 24;
const NOT_REACHED: &str = "the job ended before this net was done";
mod circuit;
mod corridor;
mod coupled;
mod differential;
#[cfg(test)]
pub(crate) use differential::PAST_PADS;
mod length;
mod meander;
mod negotiate;
mod planner;
mod repair;

#[derive(Clone, Default)]
struct Copper {
    tracks: Vec<Track>,
    vias: Vec<Via>,
    incomplete: bool,
    decoupling: Vec<DecouplingResult>,
    breakouts: Vec<PadBreakout>,
    branches: Vec<repair::Branch>,
    locked_recipe: bool,
    /// Its points are not on the grid.
    off_grid: bool,
}

/// Two groups of a net that a track shall join.
struct Connection<'a, 'b> {
    request: &'a Request,
    net: &'a Net,
    index: usize,
    bounds: Bounds,
    layers: &'b [usize],
    start: &'b [&'b Terminal],
    end: &'b [&'b Terminal],
}

/// Where the work on a net ends. The counts are those of `Job::attempt`.
#[derive(Clone, Copy)]
struct Limits {
    windows: usize,
    nodes: usize,
}

/// The coarse plans of a net that led to nothing.
struct CorridorFailures {
    total: usize,
    groups: Vec<usize>,
}

impl CorridorFailures {
    fn new(groups: usize) -> Self {
        Self {
            total: 0,
            groups: vec![0; groups],
        }
    }

    fn allows(&self, pair: [usize; 2]) -> bool {
        self.total < CORRIDOR_FAILURES
            && pair
                .iter()
                .all(|&group| self.groups[group] < CORRIDOR_FAILURES_PER_GROUP)
    }

    fn add(&mut self, pair: [usize; 2]) {
        self.total += 1;
        for group in pair {
            self.groups[group] += 1;
        }
    }
}

struct BatchWindow<'a> {
    index: usize,
    net: &'a Net,
    layers: Vec<usize>,
    range: Bounds,
    start: Vec<&'a Terminal>,
    end: Vec<&'a Terminal>,
}

struct BatchGrid {
    grid: Grid,
    sources: Vec<Anchor>,
    targets: Vec<Anchor>,
    prepare_us: u128,
}

pub(crate) struct Job {
    gpu: Option<Arc<Gpu>>,
    metrics: Metrics,
    profiles: Vec<NetProfile>,
    attempt: AttemptProfile,
    displaced: Copper,
    evidence: Vec<planner::Evidence>,
    corridor_demand: corridor::Demand,
    failed_repairs: HashSet<(u64, usize, Vec<repair::Displacement>)>,
    repaired_pairs: HashSet<(usize, usize)>,
    overlay_revision: usize,
    /// Whether the nets that stayed open are tried again with more effort. Doing so only when every
    /// net had its first try keeps what they need from the nets that are easy.
    second_round: bool,
    /// The nets for which a second round has more to try.
    postponed: Vec<bool>,
    stop: Stop,
    threads: usize,
    /// The coupling between tracks, when it was asked for, and whether it counts.
    coupling: Option<(Coupling, Result<(), ElectricalFallback>)>,
    /// The searches look for any way at all, whatever its coupling.
    any_way: bool,
    /// Nets are laid again for less coupling, in windows with room for that.
    roomy: bool,
    #[cfg(test)]
    simulate_batches: bool,
}

impl Copper {
    /// Puts other tracks along the same way. They are no longer in branches.
    fn set_tracks(&mut self, tracks: Vec<Track>) {
        self.tracks = tracks;
        self.branches.clear();
    }
}

impl Job {
    #[cfg(test)]
    pub(crate) fn new(backend: Backend) -> Result<Self, Error> {
        let options = crate::gpu::test_options(|key| std::env::var(key).ok());
        Self::start(backend, None, &options, Stop::default(), 4)
    }

    pub(crate) fn start(
        backend: Backend,
        cached: Option<Arc<Gpu>>,
        options: &GpuOptions,
        stop: Stop,
        threads: usize,
    ) -> Result<Self, Error> {
        let selection_reason = match backend {
            Backend::Auto => {
                "CPU selected because no supported board class has met the GPU speedup threshold"
            }
            Backend::Cpu => "CPU explicitly requested",
            Backend::Gpu => "hardware GPU explicitly requested",
        };
        let init_started = Instant::now();
        let gpu_device_reused = backend == Backend::Gpu && cached.is_some();
        let gpu = match (backend, cached) {
            (Backend::Gpu, Some(gpu)) => Some(gpu),
            (Backend::Gpu, None) => Some(Arc::new(
                catch_unwind(AssertUnwindSafe(|| Gpu::new(options)))
                    .map_err(|_| Error::Gpu("hardware GPU initialization panicked".to_owned()))??,
            )),
            _ => None,
        };
        let metrics = Metrics {
            adapter: gpu.as_ref().map(|gpu| gpu.name.clone()),
            gpu_api: gpu.as_ref().map(|gpu| gpu.api.clone()),
            gpu_init_ms: if gpu.is_some() && !gpu_device_reused {
                init_started.elapsed().as_millis()
            } else {
                0
            },
            gpu_device_reused,
            gpu_grid_reuse: gpu.is_some() && options.reuse_grids,
            selection_reason: selection_reason.to_owned(),
            ..Metrics::default()
        };
        Ok(Self {
            gpu,
            metrics,
            profiles: Vec::new(),
            attempt: AttemptProfile::default(),
            displaced: Copper::default(),
            evidence: Vec::new(),
            corridor_demand: corridor::Demand::default(),
            failed_repairs: HashSet::new(),
            repaired_pairs: HashSet::new(),
            overlay_revision: 0,
            second_round: false,
            postponed: Vec::new(),
            stop,
            threads,
            coupling: None,
            any_way: false,
            roomy: false,
            #[cfg(test)]
            simulate_batches: false,
        })
    }

    /// Lets coupling count in the searches. The job has to run on the CPU then.
    pub(crate) fn with_coupling(
        mut self,
        coupling: Option<(Coupling, Result<(), ElectricalFallback>)>,
        asked: Backend,
    ) -> Self {
        self.coupling = coupling;
        if asked == Backend::Gpu && self.gpu.is_none() {
            "CPU selected because the GPU does not price coupling between tracks"
                .clone_into(&mut self.metrics.selection_reason);
        }
        self
    }

    fn active_coupling(&self) -> Option<&Coupling> {
        let (coupling, state) = self.coupling.as_ref()?;
        state.is_ok().then_some(coupling)
    }

    /// What counts in the search that comes next.
    fn priced_coupling(&self) -> Option<&Coupling> {
        self.active_coupling().filter(|_| !self.any_way)
    }

    pub(crate) fn gpu_context(&self) -> Option<Arc<Gpu>> {
        self.gpu.clone()
    }

    #[cfg(test)]
    pub(crate) fn with_simulated_batches(mut self) -> Self {
        self.simulate_batches = true;
        self
    }

    fn batches_enabled(&self) -> bool {
        #[cfg(test)]
        if self.simulate_batches {
            return true;
        }
        self.gpu.is_some()
    }

    fn skip_window(&mut self, elapsed_us: u128) {
        self.attempt.windows_skipped += 1;
        self.attempt.grid_prepare_us += elapsed_us;
    }

    fn add_window_profile(
        attempt: &mut AttemptProfile,
        grid: &Grid,
        prepare_us: u128,
        search_us: Option<u128>,
    ) {
        attempt.slowest_windows.push(WindowProfile {
            window: attempt.windows_built,
            columns: grid.width,
            rows: grid.height,
            layers: grid.layers.len(),
            grid_prepare_us: prepare_us,
            search_us,
        });
        attempt.slowest_windows.sort_by_key(|row| {
            (
                Reverse(row.grid_prepare_us + row.search_us.unwrap_or(0)),
                row.window,
            )
        });
        attempt.slowest_windows.truncate(PROFILE_WINDOWS);
    }

    fn record_serial_window(&mut self, grid: &Grid, prepare_us: u128, search_us: Option<u128>) {
        let attempt = &mut self.attempt;
        let nodes = grid.edges.len();
        attempt.grid_prepare_us += prepare_us;
        attempt.windows_built += 1;
        attempt.grid_nodes += nodes;
        attempt.peak_window_nodes = attempt.peak_window_nodes.max(nodes);
        attempt.windows_searched += usize::from(search_us.is_some());
        attempt.search_us += search_us.unwrap_or(0);
        Self::add_window_profile(attempt, grid, prepare_us, search_us);
    }

    fn record_attempt(&mut self, index: usize, mut attempt: AttemptProfile) {
        self.metrics.windows_built += attempt.windows_built;
        self.metrics.windows_skipped += attempt.windows_skipped;
        self.metrics.windows_searched += attempt.windows_searched;
        self.metrics.grid_nodes += attempt.grid_nodes;
        self.metrics.gpu_limited_windows += attempt.gpu_limited_windows;
        let net = &mut self.profiles[index];
        net.attempt_count += 1;
        attempt.attempt = net.attempt_count;
        net.windows_built += attempt.windows_built;
        net.windows_skipped += attempt.windows_skipped;
        net.windows_searched += attempt.windows_searched;
        net.grid_nodes += attempt.grid_nodes;
        net.grid_prepare_us += attempt.grid_prepare_us;
        net.search_us += attempt.search_us;
        net.elapsed_us += attempt.elapsed_us;
        net.slowest_attempts.push(attempt);
        net.slowest_attempts
            .sort_by_key(|row| (Reverse(row.elapsed_us), row.attempt));
        net.slowest_attempts.truncate(PROFILE_ATTEMPTS);
    }

    fn candidates(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        remaining: &[usize],
        routes: &[Option<Copper>],
    ) -> Result<Vec<Option<Copper>>, Error> {
        let request = board.request;
        if !self.batches_enabled() || remaining.len() < 2 {
            return Ok(Vec::new());
        }
        let pass = request.nets[remaining[0]].pass;
        let mut windows = Vec::new();
        let mut total_nodes = 0;
        for &index in remaining.iter().take(BATCH_NETS) {
            let net = &request.nets[index];
            if net.pass != pass
                || net.groups.len() != 2
                || !net.decoupling.is_empty()
                || net.groups.iter().any(|group| group.len() > 4)
            {
                break;
            }
            let layers = routing_layers(request, net);
            if layers.is_empty() {
                break;
            }
            let a = first_group(&net.groups);
            let (range, start, end) = route_window(
                &net.groups[a],
                &net.groups[1 - a],
                request.grid_nm * SEARCH_REACH[0],
            );
            let Some(nodes) = Grid::window_nodes(
                bounds,
                range,
                request.grid_nm,
                layers.len(),
                request.grid_origin_nm,
            ) else {
                break;
            };
            if total_nodes + nodes > BATCH_NODES {
                break;
            }
            total_nodes += nodes;
            windows.push(BatchWindow {
                index,
                net,
                layers,
                range,
                start,
                end,
            });
        }
        if windows.len() < 2 {
            return Ok(Vec::new());
        }
        let geometry = accepted_geometry(board, routes);
        let worker_count = self.threads.min(4).min(windows.len());
        let prepare = |window: &BatchWindow<'_>| {
            let started = Instant::now();
            let grid = Grid::build(
                bounds,
                window.range,
                request.grid_nm,
                &window.layers,
                &geometry,
                window.net,
            )
            .expect("batch window size was checked against the same bounds");
            let sources = anchors(request, &geometry, window.net, &grid, &window.start);
            let targets = anchors(request, &geometry, window.net, &grid, &window.end);
            BatchGrid {
                grid,
                sources,
                targets,
                prepare_us: started.elapsed().as_micros(),
            }
        };
        let preparation = Instant::now();
        let mut grids = if worker_count == 1 || total_nodes < 8_000 {
            windows.iter().map(prepare).collect::<Vec<_>>()
        } else {
            thread::scope(|scope| {
                let pending = windows
                    .chunks(windows.len().div_ceil(worker_count))
                    .map(|chunk| scope.spawn(move || chunk.iter().map(prepare).collect::<Vec<_>>()))
                    .collect::<Vec<_>>();
                let mut grids = Vec::with_capacity(windows.len());
                for worker in pending {
                    grids.extend(worker.join().map_err(|_| {
                        Error::Gpu("hardware GPU routing grid preparation panicked".to_owned())
                    })?);
                }
                Ok::<_, Error>(grids)
            })?
        };
        let mut prepare_times = Vec::with_capacity(grids.len());
        let searches: Vec<_> = grids
            .iter_mut()
            .map(|item| {
                let started = Instant::now();
                let search = Search::new(
                    &item.grid,
                    std::mem::take(&mut item.sources),
                    std::mem::take(&mut item.targets),
                );
                prepare_times.push(item.prepare_us + started.elapsed().as_micros());
                search
            })
            .collect();
        self.metrics.grid_prepare_us += preparation.elapsed().as_micros();
        let search_started = Instant::now();
        let (paths, dispatches) = if let Some(gpu) = &self.gpu {
            catch_unwind(AssertUnwindSafe(|| gpu.search_batch(&searches)))
                .map_err(|_| Error::Gpu("hardware GPU batch routing panicked".to_owned()))??
        } else {
            (
                searches
                    .iter()
                    .map(|search| WindowResult {
                        path: search.cpu().0,
                        limited: false,
                    })
                    .collect(),
                0,
            )
        };
        self.metrics.search_us += search_started.elapsed().as_micros();
        if paths.len() != windows.len() {
            return Err(Error::Gpu(
                "hardware GPU batch returned the wrong number of paths".to_owned(),
            ));
        }
        self.metrics.gpu_dispatches += dispatches;
        self.metrics.gpu_batches += 1;
        self.metrics.gpu_batch_searches += windows.len();
        self.metrics.connection_attempts += windows.len();
        self.metrics.gpu_max_batch_size = self.metrics.gpu_max_batch_size.max(windows.len());
        for (((window, prepare_us), search), result) in
            windows.iter().zip(prepare_times).zip(&searches).zip(&paths)
        {
            let nodes = search.grid.edges.len();
            let mut attempt = AttemptProfile {
                mode: SearchMode::GpuBatch,
                windows_built: 1,
                windows_searched: usize::from(!search.is_empty()),
                gpu_limited_windows: usize::from(result.limited),
                grid_nodes: nodes,
                peak_window_nodes: nodes,
                grid_prepare_us: prepare_us,
                elapsed_us: prepare_us,
                ..AttemptProfile::default()
            };
            Self::add_window_profile(&mut attempt, search.grid, prepare_us, None);
            self.record_attempt(window.index, attempt);
        }
        Ok(paths
            .into_iter()
            .zip(windows)
            .zip(&grids)
            .map(|((path, window), grid)| {
                path.path.and_then(|path| {
                    let mut copper = Copper::default();
                    emit_path(request, window.net, &grid.grid, path, &mut copper);
                    (copper_clear(request, window.net, &geometry, &copper)
                        && new_drills_clear(request, &copper.vias))
                    .then_some(copper)
                })
            })
            .collect())
    }

    /// Lays the links that a net still misses, beside those that it has.
    fn finish_net(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        index: usize,
        routes: &[Option<Copper>],
    ) -> Result<(Copper, Option<String>), Error> {
        let request = board.request;
        let net = &request.nets[index];
        let Some(laid) = routes[index]
            .as_ref()
            .filter(|copper| !copper.branches.is_empty())
        else {
            return self.route_net(board, bounds, index, routes);
        };
        let mut parents: Vec<usize> = (0..net.groups.len()).collect();
        for branch in &laid.branches {
            let [a, b] = branch.groups.map(|group| component(&mut parents, group));
            parents[b] = a;
        }
        let mut joined: BTreeMap<usize, Vec<Terminal>> = BTreeMap::new();
        for (group, terminals) in net.groups.iter().enumerate() {
            let own = joined.entry(component(&mut parents, group)).or_default();
            own.extend_from_slice(terminals);
        }
        let (names, groups): (Vec<usize>, Vec<_>) = joined.into_iter().unzip();
        let known = laid.branches.len();
        let rest = Net {
            groups,
            ..net.clone()
        };
        let (mut copper, mut reason) =
            self.route_net_for(board, bounds, index, routes, Some(&rest))?;
        for branch in &mut copper.branches[known..] {
            branch.groups = branch.groups.map(|group| names[group]);
        }
        copper.incomplete = reason.is_some();
        if let Some(reason) = &mut reason {
            let total = net.groups.len() - 1;
            *reason = with_links(reason, copper.branches.len(), total);
        }
        Ok((copper, reason))
    }

    /// Lays the nets that are open across the others once more and lets those give way. It stays only when fewer
    /// links are open afterwards.
    #[expect(
        clippy::too_many_arguments,
        reason = "the board, what is laid on it, and who watches"
    )]
    fn rescue(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        shared: &[usize],
        routes: &mut [Option<Copper>],
        unresolved: &mut [Option<String>],
        boards: Option<negotiate::Boards>,
        progress: &mut dyn FnMut(Progress<'_>),
    ) {
        let request = board.request;
        let moves = |index: usize| {
            let closed = unresolved[index].is_none();
            shared.contains(&index)
                && !(closed && request.protected_nets.contains(&request.nets[index].name))
        };
        let nets: Vec<usize> = shared
            .iter()
            .copied()
            .filter(|&index| moves(index))
            .collect();
        if !nets.iter().any(|&index| unresolved[index].is_some()) {
            return;
        }
        let fixed: Vec<Option<Copper>> = routes
            .iter()
            .enumerate()
            .map(|(index, copper)| copper.clone().filter(|_| !moves(index)))
            .collect();
        let geometry = accepted_geometry(board, &fixed);
        self.show_routes(request, &[], &fixed);
        let (laid, metrics) = negotiate::negotiate(
            request,
            &geometry,
            self.priced_coupling().map(|own| (own, 0)),
            bounds,
            &nets,
            Some(routes),
            &mut boards.filter(|_| fixed.iter().all(Option::is_none)),
            &self.stop,
            self.threads,
            progress,
        );
        self.metrics.rescue = Some(metrics);
        for (index, copper) in laid.into_iter().flatten() {
            let total = request.nets[index].groups.len() - 1;
            let linked = copper.as_ref().map_or(0, |copper| copper.branches.len());
            let open = copper.as_ref().is_none_or(|copper| copper.incomplete);
            unresolved[index] = open.then(|| {
                let reason = unresolved[index].take();
                let reason = reason
                    .as_deref()
                    .unwrap_or("it gave way to nets with more open connections");
                with_links(reason, linked, total)
            });
            routes[index] = copper;
        }
    }

    /// Lays these nets together from the beginning, with a lower price for coupling or none, and takes the result when
    /// it has fewer open links than what is there. To connect comes before the risk.
    fn start_over(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        (nets, halved): (&[usize], Option<u32>),
        routes: &mut [Option<Copper>],
        unresolved: &mut [Option<String>],
        progress: &mut dyn FnMut(Progress<'_>),
    ) {
        let request = board.request;
        let missing = |index: usize, copper: Option<&Copper>| {
            let links = request.nets[index].groups.len() - 1;
            copper.map_or(links, |copper| {
                if copper.incomplete {
                    links.saturating_sub(copper.branches.len())
                } else {
                    0
                }
            })
        };
        let mut fixed = routes.to_vec();
        for &net in nets {
            fixed[net] = None;
        }
        let geometry = accepted_geometry(board, &fixed);
        self.show_routes(request, &[], &fixed);
        let (laid, mut metrics) = negotiate::negotiate(
            request,
            &geometry,
            self.active_coupling().zip(halved),
            bounds,
            nets,
            None,
            &mut None,
            &self.stop,
            self.threads,
            progress,
        );
        let before: usize = nets
            .iter()
            .map(|&net| missing(net, routes[net].as_ref()))
            .sum();
        let laid = laid.unwrap_or_default();
        let after: usize = laid
            .iter()
            .map(|(net, copper)| missing(*net, copper.as_ref()))
            .sum();
        // The work of all of them, also of those without a gain.
        let rescue = self.metrics.rescue.take();
        metrics.expanded += rescue.as_ref().map_or(0, |own| own.expanded);
        if laid.len() < nets.len() || after >= before {
            let expanded = metrics.expanded;
            self.metrics.rescue = Some(NegotiationMetrics {
                expanded,
                ..rescue.unwrap_or(metrics)
            });
            return;
        }
        self.metrics.rescue = Some(metrics);
        for (net, copper) in laid {
            let open = missing(net, copper.as_ref());
            let total = request.nets[net].groups.len() - 1;
            unresolved[net] = (open > 0).then(|| {
                let reason = unresolved[net].take();
                let reason = reason.as_deref();
                let reason = reason.unwrap_or("it gave way to nets with more open connections");
                with_links(reason, total - open, total)
            });
            routes[net] = copper;
        }
    }

    /// Starts over for the nets that are open, first with those around them and then with all. `nets` has all that can
    /// take part, in the order of the job and in that of a job without coupling.
    fn restart(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        [nets, plain]: [&[usize]; 2],
        routes: &mut [Option<Copper>],
        unresolved: &mut [Option<String>],
        progress: &mut dyn FnMut(Progress<'_>),
    ) {
        let request = board.request;
        for (around, halved) in RESTARTS {
            let open = |net: usize| unresolved[net].is_some();
            if self.stop.ended() || !nets.iter().any(|&net| open(net)) {
                return;
            }
            let areas: Option<Vec<Bounds>> = around.map(|around| {
                let open = nets.iter().filter(|&&net| open(net));
                open.map(|&net| {
                    let ends = request.nets[net].groups.iter().flatten();
                    let ends: Vec<Point> = ends.map(|end| [end.x_nm, end.y_nm]).collect();
                    Bounds::polygon(&ends).grow(around)
                })
                .collect()
            });
            let near = |net: usize| {
                let Some(areas) = &areas else {
                    return true;
                };
                let tracks = routes[net].iter().flat_map(|copper| &copper.tracks);
                let mut boxes = tracks.map(|track| Bounds::between(track.start, track.end));
                boxes.any(|own| areas.iter().any(|area| area.intersects(own)))
            };
            let fixed = |net: usize| request.protected_nets.contains(&request.nets[net].name);
            let order = if around.is_some() { nets } else { plain };
            let order = order.iter().copied();
            let own: Vec<usize> = order
                .filter(|&net| open(net) || !fixed(net) && near(net))
                .collect();
            if around.is_some() && own.len() > FEW_NETS.max(nets.len() / 4) {
                continue;
            }
            self.start_over(board, bounds, (&own, halved), routes, unresolved, progress);
            if let Some(rescue) = &mut self.metrics.rescue {
                rescue.routed = nets.iter().filter(|&&n| unresolved[n].is_none()).count();
            }
        }
    }

    fn postpone(&mut self, index: usize) {
        self.postponed[index] = true;
    }

    /// The grid nodes for a try of a net that may use `limit` of them.
    fn nodes_left(&self, index: usize, limit: usize) -> usize {
        if !self.second_round {
            return limit;
        }
        limit.min(NET_NODES.saturating_sub(self.profiles[index].grid_nodes))
    }

    fn spent(&self, limits: Limits) -> bool {
        self.attempt.windows_built >= limits.windows
            || self.attempt.grid_nodes >= limits.nodes
            || self.stop.finished()
    }

    /// Searches one window and lays the path. A failure adds to the evidence of the net. Returns
    /// whether the path was laid, and whether both sides had a way into the window.
    fn search_window<'a>(
        &mut self,
        connection: &Connection<'a, '_>,
        grid: &mut Grid,
        preparation: Instant,
        distance: i64,
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<(bool, bool), Error> {
        let Connection {
            request,
            net,
            index,
            bounds,
            layers,
            start,
            end,
        } = *connection;
        self.price_fine_grid(request, net, grid);
        let search = Search::new(
            grid,
            anchors(request, geometry, net, grid, start),
            anchors(request, geometry, net, grid, end),
        );
        let elapsed_us = preparation.elapsed().as_micros();
        self.metrics.grid_prepare_us += elapsed_us;
        self.metrics.connection_attempts += 1;
        let (path, frontier) = self.find_window(&search, elapsed_us, true)?;
        let anchored = !search.is_empty();
        if anchored {
            self.evidence[index].searched += 1;
            self.metrics.blocked_frontier_windows += usize::from(!frontier.is_empty());
            self.evidence[index].inspect_frontier(grid, geometry, net, frontier);
            if path.is_none() && distance >= 4_000_000 {
                for (anchors, terminals) in [(&search.sources, start), (&search.targets, end)] {
                    if search.enclosed_anchors(anchors, bounds, request.grid_nm) {
                        self.evidence[index].enclosed_anchors += 1;
                        self.metrics.blocked_pad_windows += 1;
                        self.evidence[index].inspect_pad(request, geometry, net, layers, terminals);
                    }
                }
            }
        } else {
            self.metrics.blocked_pad_windows += 1;
            self.evidence[index].empty_anchors += 1;
            for (anchors, terminals) in [(&search.sources, start), (&search.targets, end)] {
                if anchors.is_empty() {
                    self.evidence[index].inspect_pad(request, geometry, net, layers, terminals);
                }
            }
        }
        let Search {
            sources, targets, ..
        } = search;
        let path = self.settle(connection, grid, [sources, targets], path, copper, geometry)?;
        Ok((path.is_some(), anchored))
    }

    /// Lays a path. When two of its holes are too close to each other, it keeps the place of one,
    /// closes those around it and searches again, then the same with the other.
    fn settle<'a>(
        &mut self,
        &Connection { request, net, .. }: &Connection<'a, '_>,
        grid: &mut Grid,
        [sources, targets]: [Vec<Anchor>; 2],
        path: Option<Path>,
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<Option<Path>, Error> {
        let Some(first) = path else {
            return Ok(None);
        };
        if crowded_vias(request, net, grid, &first, geometry).is_none() {
            return Ok(
                accept_path(request, net, grid, first.clone(), copper, geometry).then_some(first),
            );
        }
        let edges = grid.edges.clone();
        for keep in [0, 1] {
            grid.edges.clone_from(&edges);
            let mut path = first.clone();
            for _ in 0..VIA_SPACING_RETRIES / 2 {
                let Some(places) = crowded_vias(request, net, grid, &path, geometry) else {
                    break;
                };
                let kept = places[keep];
                grid.block_vias(|at| {
                    at != kept
                        && !geometry.reuses_drill(net, at)
                        && !drills_separate(
                            at,
                            net.via_drill_nm,
                            kept,
                            net.via_drill_nm,
                            request.min_hole_to_hole_nm,
                        )
                });
                let search = Search::new(grid, sources.clone(), targets.clone());
                let Some(next) = self.find(&search, 0)? else {
                    break;
                };
                path = next;
            }
            if accept_path(request, net, grid, path.clone(), copper, geometry) {
                return Ok(Some(path));
            }
        }
        Ok(None)
    }

    /// The grid nodes that a window can have.
    fn window_limit(&self) -> usize {
        if self.roomy { ROOMY_NODES } else { MAX_NODES }
    }

    /// How far a window goes around two groups: `reach`, or for a net that is laid again for its coupling up to where
    /// the tracks around it no longer count. The first way of a net gets no such room: on a full board it would take
    /// the place of others.
    fn window_reach(
        &self,
        request: &Request,
        net: &Net,
        bounds: Bounds,
        layers: usize,
        [a, b]: [&[Terminal]; 2],
        reach: i64,
    ) -> i64 {
        let Some(coupling) = self.priced_coupling().filter(|_| self.roomy) else {
            return reach;
        };
        let room = coupling.room(net, route_window(a, b, reach).0);
        let fits = || {
            let range = route_window(a, b, room).0;
            let (grid, origin) = (request.grid_nm, request.grid_origin_nm);
            Grid::nodes_up_to(bounds, range, grid, layers, origin, ROOMY_NODES).is_some()
        };
        if room > reach && fits() { room } else { reach }
    }

    fn find(&mut self, search: &Search<'_>, prepare_us: u128) -> Result<Option<Path>, Error> {
        self.find_window(search, prepare_us, false)
            .map(|(path, _)| path)
    }

    fn price_fine_grid(&mut self, request: &Request, net: &Net, grid: &mut Grid) {
        grid.price_layers(request);
        if self.gpu.is_none() && grid.price_refill_risks(request, net) {
            self.metrics.refill_risk_fine_windows += 1;
        }
        self.price_coupling(net, grid);
    }

    fn price_coupling(&self, net: &Net, grid: &mut Grid) {
        if let Some(coupling) = self.priced_coupling() {
            grid.add_prices(coupling.price_laid(net, grid));
        }
    }

    /// Takes the routes as they are for the prices of the searches that follow.
    fn show_routes(&mut self, request: &Request, except: &[usize], routes: &[Option<Copper>]) {
        if let Some((coupling, Ok(()))) = &mut self.coupling {
            let others = routes.iter().enumerate();
            let others = others.filter(|(index, _)| !except.contains(index));
            let laid = others.filter_map(|(index, copper)| Some((index, copper.as_ref()?)));
            let laid = laid
                .flat_map(|(index, copper)| coupling.segments(&request.nets[index], &copper.tracks))
                .collect();
            coupling.set_laid(laid);
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the window, the rules and the grid to reuse"
    )]
    fn prepare_serial_grid(
        &mut self,
        bounds: Bounds,
        range: Bounds,
        pitch: i64,
        layers: &[usize],
        geometry: &Geometry<'_>,
        net: &Net,
        previous: Option<&Grid>,
    ) -> Option<Grid> {
        if !self.metrics.gpu_grid_reuse {
            let rules = geometry.track_rules(net);
            let limit = self.window_limit();
            return Grid::build_large(bounds, range, pitch, layers, geometry, rules, limit);
        }
        let (grid, reused) =
            Grid::build_reusing(bounds, range, pitch, layers, geometry, net, previous)?;
        self.metrics.gpu_grid_reuse_windows += usize::from(reused.tracks + reused.vias > 0);
        self.metrics.gpu_grid_reused_track_edges += reused.tracks;
        self.metrics.gpu_grid_reused_via_sites += reused.vias;
        Some(grid)
    }

    fn find_window(
        &mut self,
        search: &Search<'_>,
        prepare_us: u128,
        inspect_frontier: bool,
    ) -> Result<(Option<Path>, Vec<Frontier>), Error> {
        if self.stop.cancelled() {
            return Err(Error::Cancelled);
        }
        if search.is_empty() {
            self.record_serial_window(search.grid, prepare_us, None);
            return Ok((None, Vec::new()));
        }
        let started = Instant::now();
        if let Some(gpu) = &self.gpu {
            let (result, dispatches) = catch_unwind(AssertUnwindSafe(|| gpu.search(search)))
                .map_err(|_| Error::Gpu("hardware GPU routing panicked".to_owned()))??;
            self.metrics.gpu_dispatches += dispatches;
            let elapsed_us = started.elapsed().as_micros();
            self.metrics.search_us += elapsed_us;
            self.record_serial_window(search.grid, prepare_us, Some(elapsed_us));
            self.attempt.gpu_limited_windows += usize::from(result.limited);
            let frontier = if inspect_frontier && result.path.is_none() {
                let started = Instant::now();
                let (_, expanded, frontier) = search.cpu_search(true, GPU_DIAGNOSTIC_EXPANSIONS);
                self.metrics.diagnostic_cpu_expanded += expanded;
                self.metrics.diagnostic_us += started.elapsed().as_micros();
                frontier
            } else {
                Vec::new()
            };
            return Ok((result.path, frontier));
        }
        let (path, expanded, frontier) = search.cpu_search(inspect_frontier, u64::MAX);
        self.metrics.cpu_expanded += expanded;
        let elapsed_us = started.elapsed().as_micros();
        self.metrics.search_us += elapsed_us;
        self.record_serial_window(search.grid, prepare_us, Some(elapsed_us));
        Ok((path, frontier))
    }

    pub(crate) fn route(
        mut self,
        request: &Request,
        progress: &mut dyn FnMut(Progress<'_>),
    ) -> Result<Reply, Error> {
        let started = Instant::now();
        let bounds = Bounds::polygon(&request.outline);
        self.metrics.refill_risk_sites = request.refill_risks.len();
        self.metrics.refill_risk_deferred_to_gpu_validation =
            self.gpu.is_some() && !request.refill_risks.is_empty();
        let board = Prepared::new(request);
        let criticality = |net: usize| {
            self.active_coupling()
                .map_or(0, |coupling| coupling.criticality(net))
        };
        let criticality: Vec<i8> = (0..request.nets.len()).map(criticality).collect();
        let mut order = planner::order(&board, &criticality, &mut self.metrics);
        let demand_started = Instant::now();
        self.corridor_demand = corridor::batch_demand(request);
        self.metrics.estimated_corridor_tiles = self.corridor_demand.len();
        self.metrics.corridor_planning_us += demand_started.elapsed().as_micros();
        self.evidence = order.iter().map(|_| planner::Evidence::default()).collect();
        self.postponed = vec![false; order.len()];
        self.profiles = request
            .nets
            .iter()
            .map(|net| NetProfile {
                net: net.name.clone(),
                ..NetProfile::default()
            })
            .collect();
        let mut routes: Vec<Option<Copper>> = order.iter().map(|_| None).collect();
        let mut unresolved: Vec<Option<String>> = order.iter().map(|_| None).collect();
        let mut pair_for_net = vec![None; request.nets.len()];
        let mut pair_members = Vec::new();
        for (pair_index, pair) in request.differential_pairs.iter().enumerate() {
            let members = [&pair.positive_net, &pair.negative_net].map(|name| {
                request
                    .nets
                    .iter()
                    .position(|net| net.name == *name)
                    .expect("validated differential pair member")
            });
            for member in members {
                pair_for_net[member] = Some(pair_index);
            }
            pair_members.push(members);
        }
        let negotiates = request.negotiate && self.gpu.is_none();
        let shared: Vec<bool> = (request.nets.iter().zip(&pair_for_net))
            .map(|(net, pair)| negotiates && pair.is_none() && negotiate::takes_part(request, net))
            .collect();
        // Pairs go first in the pass of fast nets. A supply that is laid together with the signals comes after them.
        let turn = |index: &usize| match request.nets[*index].pass {
            Pass::Power if shared[*index] => (Pass::Fast, 1),
            Pass::Power => (Pass::Power, 0),
            _ if pair_for_net[*index].is_some() => (Pass::Fast, 0),
            pass => (pass, 2),
        };
        order.sort_by_key(turn);
        let mut pair_results = Vec::new();
        let mut pair_order = Vec::new();
        let mut pair_attempted = vec![false; pair_members.len()];
        // The board with the copper that nets have shifted so far. Each version stays for as long as the job.
        let shifted: Vec<OnceCell<Request>> = vec![OnceCell::new(); MOVEMENT_JOB_LIMIT];
        let has_shifted = || shifted.iter().any(|place| place.get().is_some());
        let mut active = board.clone();
        let mut moves = Vec::new();
        let mut remaining = order.as_slice();
        let mut negotiated = false;
        // What the copper of the board alone leaves free.
        let mut boards = None;
        let mut done = 0;
        let mut start = |net: &Net, progress: &mut dyn FnMut(Progress<'_>)| {
            done += 1;
            progress(Progress::Net {
                name: &net.name,
                pass: net.pass,
                done,
                total: request.nets.len(),
            });
        };
        while let Some(&next) = remaining.first() {
            if !negotiated && shared[next] && !self.stop.finished() {
                negotiated = true;
                // A net before these can have shifted copper of the board.
                let geometry = accepted_geometry(&active, &routes);
                let nets: Vec<usize> = remaining.iter().copied().filter(|&n| shared[n]).collect();
                self.show_routes(request, &nets, &routes);
                let (laid, metrics) = negotiate::negotiate(
                    active.request,
                    &geometry,
                    self.priced_coupling().map(|own| (own, 0)),
                    bounds,
                    &nets,
                    None,
                    &mut boards,
                    &self.stop,
                    self.threads,
                    progress,
                );
                drop(geometry);
                if has_shifted() || routes.iter().any(Option::is_some) {
                    boards = None;
                }
                self.metrics.negotiation = Some(metrics);
                for (index, copper) in laid.into_iter().flatten() {
                    routes[index] = copper;
                }
                if self.stop.cancelled() {
                    return Err(Error::Cancelled);
                }
            }
            if pair_for_net[next].is_none()
                && routes[next]
                    .as_ref()
                    .is_some_and(|copper| !copper.incomplete)
            {
                remaining = &remaining[1..];
                self.metrics.passes.record(request.nets[next].pass);
                start(&request.nets[next], progress);
                continue;
            }
            if self.stop.cancelled() {
                return Err(Error::Cancelled);
            }
            if self.stop.finished() {
                break;
            }
            if pair_for_net[next].is_some() {
                remaining = &remaining[1..];
                if pair_attempted.contains(&false) {
                    pair_attempted.fill(true);
                    let pairs: Vec<usize> = {
                        let mut seen = HashSet::new();
                        let all = order.iter().filter_map(|&index| pair_for_net[index]);
                        all.filter(|&pair| seen.insert(pair)).collect()
                    };
                    for member in pairs.iter().flat_map(|&pair| pair_members[pair]) {
                        start(&request.nets[member], progress);
                    }
                    let laid =
                        self.lay_pairs(&active, bounds, &pairs, &pair_members, &mut routes)?;
                    for (pair, result) in pairs.into_iter().zip(laid) {
                        for member in pair_members[pair] {
                            self.metrics.passes.record(request.nets[member].pass);
                            let id = &request.differential_pairs[pair].id;
                            unresolved[member] = result
                                .reason
                                .map(|reason| format!("The pair {id} was not routed: {reason}"));
                            self.evidence[member].budget_limited =
                                result.reason == Some(PairFailure::SearchBudget);
                        }
                        pair_results.push(result);
                        pair_order.push(pair_members[pair]);
                    }
                }
                continue;
            }
            let batch_limit = remaining
                .iter()
                .take(BATCH_NETS)
                .position(|&index| pair_for_net[index].is_some())
                .unwrap_or(remaining.len().min(BATCH_NETS));
            let mut candidates = self
                .candidates(&active, bounds, &remaining[..batch_limit], &routes)?
                .into_iter();
            let count = candidates.len().max(1);
            let mut geometry_changed = false;
            for (offset, &index) in remaining[..count].iter().enumerate() {
                let net = &request.nets[index];
                self.metrics.passes.record(net.pass);
                start(net, progress);
                if let Some(candidate) = candidates.next() {
                    // No grid is shared across accepted candidates. Each candidate
                    // was solved against the same starting copper, then verified
                    // against the serially updated routes before it can be used.
                    if let Some(copper) = candidate.filter(|copper| {
                        !geometry_changed
                            && peers_clear(&active, net, &routes, &remaining[..offset], copper)
                    }) {
                        self.metrics.net_attempts += 1;
                        self.metrics.gpu_batch_accepted += 1;
                        routes[index] = Some(copper);
                        continue;
                    }
                    self.metrics.gpu_batch_retries += 1;
                }
                let (copper, reason) = self.finish_net(&active, bounds, index, &routes)?;
                if reason.is_some()
                    && !power_forest(net)
                    && net.decoupling.is_empty()
                    && self.reroute(&active, bounds, index, &mut routes)?
                {
                    geometry_changed = true;
                } else {
                    if reason.is_some()
                        && request.movement.is_some()
                        && let Some(candidate) =
                            self.try_movement(request, bounds, index, &mut routes, &moves)?
                    {
                        moves = candidate.moves;
                        // No job makes more moves than there are places.
                        if let Some(place) = shifted.iter().find(|place| place.get().is_none()) {
                            active = Prepared::new(place.get_or_init(|| candidate.request));
                        }
                        geometry_changed = true;
                        continue;
                    }
                    unresolved[index] = reason;
                    routes[index] = (!copper.incomplete
                        || !copper.tracks.is_empty()
                        || !copper.vias.is_empty()
                        || !copper.decoupling.is_empty())
                    .then_some(copper);
                }
            }
            remaining = &remaining[count..];
        }
        // The job ended early. What is left has no copper, or only what was laid together with others.
        for &index in remaining {
            let net = &request.nets[index];
            if let Some(pair_index) = pair_for_net[index] {
                if !std::mem::replace(&mut pair_attempted[pair_index], true) {
                    let pair = &request.differential_pairs[pair_index];
                    let members = pair_members[pair_index];
                    let reason = PairFailure::SearchBudget;
                    for member in members {
                        self.evidence[member].budget_limited = true;
                        unresolved[member] =
                            Some(format!("The pair {} was not routed: {reason}", pair.id));
                    }
                    pair_results.push(differential::unresolved(pair, reason));
                    pair_order.push(members);
                }
                continue;
            }
            let copper = routes[index].as_ref();
            let nothing_to_lay = net.groups.len() == 1 && net.decoupling.is_empty();
            if copper.is_some_and(|copper| !copper.incomplete) || nothing_to_lay {
                continue;
            }
            self.evidence[index].budget_limited = true;
            let linked = copper.map_or(0, |copper| copper.branches.len());
            let links = net.groups.len().saturating_sub(1);
            unresolved[index] = Some(with_links(NOT_REACHED, linked, links));
        }
        // A later accepted reroute can free a corridor an earlier failed net needed.
        if self.metrics.ripups > 0 || !moves.is_empty() {
            for &index in &order {
                if unresolved[index].is_some()
                    && pair_for_net[index].is_none()
                    && !power_forest(&request.nets[index])
                    && request.nets[index].decoupling.is_empty()
                    && self.reroute(&active, bounds, index, &mut routes)?
                {
                    unresolved[index] = None;
                }
            }
        }
        self.second_round = true;
        // To connect what is left comes before the coupling. `calm` looks at that again.
        self.any_way = true;
        self.failed_repairs.clear();
        for &index in &order {
            if self.stop.finished() {
                break;
            }
            let net = &request.nets[index];
            let ripup = net.decoupling.is_empty() && request.max_ripups > 0;
            if pair_for_net[index].is_some()
                || unresolved[index].is_none()
                || !(self.postponed[index] || ripup && power_forest(net))
            {
                continue;
            }
            self.try_again(&active, bounds, index, &mut routes, &mut unresolved)?;
            if ripup
                && unresolved[index].is_some()
                && self.reroute(&active, bounds, index, &mut routes)?
            {
                unresolved[index] = None;
            }
        }
        if request.max_ripups > 0 && !self.stop.finished() {
            let together: Vec<usize> = order.iter().copied().filter(|&n| shared[n]).collect();
            self.rescue(
                &active,
                bounds,
                &together,
                &mut routes,
                &mut unresolved,
                boards.filter(|_| !has_shifted()),
                progress,
            );
        }
        if self.active_coupling().is_some() {
            let together: Vec<usize> = order.iter().copied().filter(|&n| shared[n]).collect();
            // As if nobody had said anything about the nets.
            let none = vec![0; request.nets.len()];
            let mut plain = planner::order(&board, &none, &mut Metrics::default());
            plain.retain(|&net| shared[net]);
            plain.sort_by_key(turn);
            self.restart(
                &active,
                bounds,
                [&together, &plain],
                &mut routes,
                &mut unresolved,
                progress,
            );
        }
        let more: Vec<usize> = order
            .iter()
            .copied()
            .filter(|&index| {
                let net = &request.nets[index];
                unresolved[index].is_some()
                    && pair_for_net[index].is_none()
                    && net.fallback_layers.is_some()
            })
            .collect();
        if !more.is_empty() {
            let mut wide = active.request.clone();
            for &index in &more {
                let net = &mut wide.nets[index];
                net.allowed_layers = net.fallback_layers.take();
            }
            let wide = Prepared::new(&wide);
            self.failed_repairs.clear();
            for index in more {
                if self.stop.finished() {
                    break;
                }
                self.try_again(&wide, bounds, index, &mut routes, &mut unresolved)?;
                if request.max_ripups > 0
                    && unresolved[index].is_some()
                    && self.reroute(&wide, bounds, index, &mut routes)?
                {
                    unresolved[index] = None;
                }
            }
        }
        if self.stop.cancelled() {
            return Err(Error::Cancelled);
        }
        self.any_way = false;
        let calmed = {
            let movable = |index: usize| {
                let net = &request.nets[index];
                unresolved[index].is_none()
                    && pair_for_net[index].is_none()
                    && net.decoupling.is_empty()
                    && !request.protected_nets.contains(&net.name)
                    && !request.has_length(&net.name)
            };
            let movable: Vec<usize> = order.iter().copied().filter(|&n| movable(n)).collect();
            self.calm(&active, bounds, &movable, &mut routes)?
        };
        if self.stop.cancelled() {
            return Err(Error::Cancelled);
        }
        let routed: Vec<bool> = unresolved.iter().map(Option::is_none).collect();
        let mut pair_lengths = HashMap::new();
        for (result, members) in pair_results.iter().zip(&pair_order) {
            let lengths = [result.positive_length_nm, result.negative_length_nm];
            for (net, length) in members.iter().zip(lengths) {
                pair_lengths.extend(length.map(|length| (*net, length)));
            }
        }
        let mut stretched: Vec<(usize, DifferentialPairResult)> = Vec::new();
        let (length_matches, length_tuning) = length::match_lengths(
            &active,
            &pair_members,
            &mut pair_lengths,
            &mut |routes, pair, within| {
                let nets = pair_members[pair];
                let laid = self.route_pair(&active, bounds, pair, nets, routes, within);
                let (result, copper) = laid.ok()?;
                let lengths = [result.positive_length_nm?, result.negative_length_nm?];
                stretched.push((pair, result));
                Some((copper?, lengths))
            },
            &mut routes,
            &mut unresolved,
        );
        for (result, members) in pair_results.iter_mut().zip(&pair_order) {
            let lengths = members.map(|net| pair_lengths.get(&net).copied());
            // A group that failed goes back to what was there before.
            let now = stretched.iter().rev().find(|(pair, stretched)| {
                pair_members[*pair] == *members
                    && [stretched.positive_length_nm, stretched.negative_length_nm] == lengths
            });
            if let Some((_, stretched)) = now {
                *result = stretched.clone();
            }
        }
        for (result, members) in pair_results.iter_mut().zip(&pair_order) {
            if result.reason.is_none() && routes[members[0]].is_none() {
                result.status = PairStatus::Unresolved;
                result.reason = Some(PairFailure::PairLengthOrSkewUnmet);
            }
        }
        let mut final_position = None;
        // One net's copper can go back only after that of another, so ask again after each step.
        for _ in 0..MOVEMENT_JOB_LIMIT {
            // All copper first, then that of each net, then a few steps on the way back.
            let choices = moves.len() + 4;
            let cleanup = crate::shove::cleanup_candidates(request, &moves)
                .take(choices)
                .find(|candidate| {
                    movement_clear(&candidate.request, &routes, &moves, &candidate.moves)
                });
            let Some(candidate) = cleanup else { break };
            moves = candidate.moves;
            if request.ground_vias.is_some() {
                final_position = Some(candidate.request);
            }
        }
        let backend = if self.gpu.is_some() {
            Backend::Gpu
        } else {
            Backend::Cpu
        };
        self.metrics.profiled_net_count = self.profiles.len();
        let mut profiles = std::mem::take(&mut self.profiles);
        profiles.sort_by(|a, b| {
            b.elapsed_us
                .cmp(&a.elapsed_us)
                .then_with(|| a.net.cmp(&b.net))
        });
        profiles.truncate(PROFILE_NETS);
        self.metrics.slowest_nets = profiles;
        let quality_routes = if request.optimize {
            let index = self.active_coupling().map(|coupling| {
                coupling.beside_fixed(laid_segments(coupling, request, &routes).into_iter())
            });
            // A simpler route that comes closer to what it disturbs is no better one.
            let keeps = |net: usize, candidate: &QualityRoute| {
                let Some((coupling, index)) = self.active_coupling().zip(index.as_ref()) else {
                    return true;
                };
                let risk = |tracks: &[Track]| {
                    let own = coupling.segments(&request.nets[net], tracks).collect();
                    coupling.exposure(own, index)
                };
                let before = routes[net]
                    .as_ref()
                    .map_or(0.0, |copper| risk(&copper.tracks));
                risk(&candidate.tracks) <= before * 1.02 + NO_RISK
            };
            let (alternatives, metrics) = optimize_routes(
                &board,
                &order,
                &routes,
                moves.is_empty() && unresolved.iter().all(Option::is_none),
                &keeps,
                &self.stop,
            );
            if self.stop.cancelled() {
                return Err(Error::Cancelled);
            }
            self.metrics.optimization = Some(metrics);
            alternatives
        } else {
            Vec::new()
        };
        let mut quality_routes = quality_routes;
        for route in &mut quality_routes {
            if let Some(net) = request.nets.iter().find(|net| net.name == route.net) {
                narrow(net, &mut route.tracks);
            }
        }
        let mut reply = Reply {
            version: VERSION,
            backend,
            tracks: Vec::new(),
            vias: Vec::new(),
            ground_vias: Vec::new(),
            unresolved: Vec::new(),
            displaced_tracks: self.displaced.tracks,
            displaced_vias: self.displaced.vias,
            decoupling: Vec::new(),
            pad_breakouts: Vec::new(),
            differential_pairs: pair_results,
            length_matches,
            length_tuning,
            moves,
            quality_routes,
            electrical: None,
            movement_version: request.movement.as_ref().map(|scope| scope.version),
            metrics: self.metrics,
        };
        for index in order {
            let net = &request.nets[index];
            let required = net.groups.len().saturating_sub(1);
            let complete = unresolved[index].is_none();
            let proposed = if complete {
                required
            } else {
                routes[index]
                    .as_ref()
                    .map_or(0, |route| route.branches.len().min(required))
            };
            reply.metrics.partial_nets += usize::from(!complete && proposed > 0);
            reply.metrics.net_outcomes.push(NetOutcome {
                net: net.name.clone(),
                required_group_links: required,
                proposed_group_links: proposed,
                complete,
            });
            let islands = if complete {
                Vec::new()
            } else {
                joined_groups(net, routes[index].as_ref())
            };
            if let Some(mut copper) = routes[index].take() {
                reply.metrics.routed_nets += usize::from(!copper.incomplete);
                narrow(net, &mut copper.tracks);
                reply.tracks.append(&mut copper.tracks);
                reply.vias.append(&mut copper.vias);
                reply.decoupling.append(&mut copper.decoupling);
                reply.pad_breakouts.append(&mut copper.breakouts);
            }
            if let Some(reason) = unresolved[index].take() {
                reply.unresolved.push(Unresolved {
                    net: net.name.clone(),
                    reason,
                    failure: if pair_for_net[index].is_some()
                        && !self.evidence[index].budget_limited
                    {
                        Failure::DifferentialPair
                    } else if routed[index] {
                        Failure::LengthMatch
                    } else {
                        self.evidence[index].kind()
                    },
                    blockers: self.evidence[index].blockers(request),
                    islands,
                });
            }
        }
        if request.ground_vias.is_some() {
            let layout = final_position.as_ref().unwrap_or(active.request);
            crate::stitch::finish(layout, &mut reply, &self.stop);
            if self.stop.cancelled() {
                return Err(Error::Cancelled);
            }
        }
        if let (Some((coupling, state)), Some(electrical)) = (&self.coupling, &request.electrical) {
            let tracks = coupling.finished(request, &reply);
            let mut report = coupling.report(electrical, *state, &tracks);
            report.work.reroutes = calmed.tries;
            report.work.reroutes_kept = calmed.kept;
            report.total_risk_before = (calmed.tries > 0).then_some(calmed.before);
            reply.electrical = Some(report);
        }
        reply.metrics.elapsed_ms = started.elapsed().as_millis();
        Ok(reply)
    }

    /// Lays complete nets again, those with the greatest risk first, and keeps a route that lowers the risk by more
    /// than it costs. Nothing else changes, so no link gets lost. Each net gets one try, and it ends at the limits of
    /// the preset.
    fn calm(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        movable: &[usize],
        routes: &mut [Option<Copper>],
    ) -> Result<Calmed, Error> {
        let request = board.request;
        let mut result = Calmed::default();
        let Some((coupling, Ok(()))) = &self.coupling else {
            return Ok(result);
        };
        let limits = coupling.limits;
        if limits.reroutes == 0 || self.stop.finished() {
            return Ok(result);
        }
        let mut index = coupling.beside_fixed(laid_segments(coupling, request, routes).into_iter());
        let found = coupling.survey(&index);
        result.before = coupling.total(&found);
        let shares = coupling.shares(&found);
        let share = |net: usize| shares.get(&net).copied().unwrap_or(0.0);
        let mut nets: Vec<usize> = (movable.iter().copied())
            .filter(|&net| {
                let copper = routes[net].as_ref();
                share(net) > LEAST_RISK
                    && copper.is_some_and(|copper| {
                        !copper.incomplete && !copper.locked_recipe && !copper.tracks.is_empty()
                    })
            })
            .collect();
        // Stable, so that equal ones stay in the order of the job.
        nets.sort_by(|&a, &b| share(b).total_cmp(&share(a)));
        let mut vain = 0;
        for net in nets.into_iter().take(limits.reroutes) {
            if self.stop.finished() || vain >= limits.patience {
                break;
            }
            let Some(before) = routes[net].take() else {
                continue;
            };
            let demand = self.corridor_demand.clone();
            let evidence = self.evidence[net].clone();
            self.roomy = true;
            let laid = self.route_net(board, bounds, net, routes);
            self.roomy = false;
            result.tries += 1;
            let better = match &laid {
                Ok((copper, None)) if !copper.incomplete => {
                    self.active_coupling().is_some_and(|coupling| {
                        let risk = |copper: &Copper| {
                            let own = coupling.segments(&request.nets[net], &copper.tracks);
                            coupling.exposure(own.collect(), &index)
                        };
                        let (was, now) = (risk(&before), risk(copper));
                        // What the search would pay for the risk that is gone.
                        let priced = PRICED_NM / request.grid_nm as f64 * f64::from(ORTHO_COST);
                        let gain = limits.strength * (was - now) * priced;
                        now <= was * ENOUGH_LESS
                            && route_cost(request, copper) - route_cost(request, &before) <= gain
                    })
                }
                _ => false,
            };
            if better && let Ok((copper, _)) = laid {
                routes[net] = Some(copper);
                self.overlay_revision += 1;
                result.kept += 1;
                vain = 0;
                if let Some(coupling) = self.active_coupling() {
                    let all = laid_segments(coupling, request, routes);
                    index = coupling.beside_fixed(all.into_iter());
                }
                continue;
            }
            routes[net] = Some(before);
            self.corridor_demand = demand;
            self.evidence[net] = evidence;
            vain += 1;
            laid?;
        }
        Ok(result)
    }

    /// Lays all pairs, in this order. When some do not fit, they go first in another round.
    fn lay_pairs(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        pairs: &[usize],
        members: &[[usize; 2]],
        routes: &mut [Option<Copper>],
    ) -> Result<Vec<DifferentialPairResult>, Error> {
        type Laid = (DifferentialPairResult, Option<[Copper; 2]>);
        // Another round is only for boards that take little time.
        let rounds = self.stop.within(Some(PAIR_TIME_LIMIT_MS));
        let mut best: Option<Vec<(usize, Laid)>> = None;
        let mut order = pairs.to_vec();
        for _ in 0..PAIR_ROUNDS {
            let mut laid: Vec<(usize, Laid)> = Vec::new();
            for &pair in &order {
                if self.stop.cancelled() {
                    return Err(Error::Cancelled);
                }
                let nets = members[pair];
                self.metrics.net_attempts += nets.len();
                self.metrics.connection_attempts += nets.len();
                let (result, copper) =
                    self.route_pair(board, bounds, pair, nets, routes, [0.0, f64::INFINITY])?;
                for (net, copper) in nets.into_iter().zip(copper.iter().flatten()) {
                    routes[net] = Some(copper.clone());
                }
                laid.push((pair, (result, copper)));
            }
            for &pair in &order {
                for net in members[pair] {
                    routes[net] = None;
                }
            }
            let failed = |laid: &[(usize, Laid)]| -> Vec<usize> {
                let open = laid.iter().filter(|(_, (_, copper))| copper.is_none());
                open.map(|(pair, _)| *pair).collect()
            };
            let open = failed(&laid);
            if best
                .as_ref()
                .is_none_or(|best| open.len() < failed(best).len())
            {
                best = Some(laid);
            }
            // The first one has no other pair in its way.
            let first = open.iter().zip(&order).all(|(open, laid)| open == laid);
            if first || rounds.finished() {
                break;
            }
            order.retain(|pair| !open.contains(pair));
            order.splice(0..0, open);
        }
        let mut results: Vec<(usize, DifferentialPairResult)> = Vec::new();
        for (pair, (result, copper)) in best.into_iter().flatten() {
            for (net, copper) in members[pair].into_iter().zip(copper.into_iter().flatten()) {
                routes[net] = Some(copper);
            }
            results.push((pair, result));
        }
        results.sort_by_key(|(pair, _)| pairs.iter().position(|other| other == pair));
        Ok(results.into_iter().map(|(_, result)| result).collect())
    }

    /// Lays one pair, with the lengths of both nets within its own limits and `within`.
    fn route_pair(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        pair: usize,
        nets: [usize; 2],
        routes: &[Option<Copper>],
        within: [f64; 2],
    ) -> Result<(DifferentialPairResult, Option<[Copper; 2]>), Error> {
        let request = board.request;
        let pair = &request.differential_pairs[pair];
        if self.stop.ended() {
            return Ok((
                differential::unresolved(pair, PairFailure::SearchBudget),
                None,
            ));
        }
        let (mut result, copper) =
            differential::route(board, pair, nets, routes, within, &self.stop);
        let hopeless = [PairFailure::ExistingPairCopper, PairFailure::SearchBudget];
        if copper.is_some()
            || result
                .reason
                .is_some_and(|reason| hopeless.contains(&reason))
        {
            return Ok((result, copper));
        }
        let mut limits = differential::limits(pair);
        limits.least = limits.least.max(within[0]);
        limits.most = limits.most.min(within[1]);
        let laid = coupled::route(request, pair, nets, routes, limits, &self.stop);
        let mut laid = match laid {
            Ok(laid) => laid,
            Err(reason) => {
                result.reason = Some(reason);
                return Ok((result, None));
            }
        };
        let mut joined = false;
        for (order, on_tracks) in [
            ([0, 1], false),
            ([1, 0], false),
            ([0, 1], true),
            ([1, 0], true),
        ] {
            let mut copper = laid.copper.clone();
            joined = true;
            for member in order {
                joined = joined
                    && self.join_rest(
                        board,
                        bounds,
                        (nets, member),
                        &laid.rest[member],
                        &mut copper,
                        routes,
                        on_tracks,
                    )?;
            }
            if joined {
                laid.copper = copper;
                break;
            }
        }
        if !joined {
            result.reason = Some(PairFailure::PairPadsNotJoined);
            return Ok((result, None));
        }
        let first = laid.copper[0].tracks.first().map(|track| &track.layer);
        let mut tracks = laid.copper.iter().flat_map(|copper| &copper.tracks);
        result.layer = first
            .filter(|layer| tracks.all(|track| track.layer == **layer))
            .cloned();
        let [positive, negative] = laid.lengths;
        result.status = PairStatus::Routed;
        result.reason = None;
        result.positive_length_nm = Some(positive);
        result.negative_length_nm = Some(negative);
        result.skew_nm = Some((positive - negative).abs());
        Ok((result, Some(laid.copper)))
    }

    /// Joins the groups without a partner to the others as in any other net.
    #[expect(
        clippy::too_many_arguments,
        reason = "all of them describe one net of the job"
    )]
    fn join_rest(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        (nets, member): ([usize; 2], usize),
        rest: &[usize],
        copper: &mut [Copper; 2],
        routes: &[Option<Copper>],
        on_tracks: bool,
    ) -> Result<bool, Error> {
        if rest.is_empty() {
            return Ok(true);
        }
        let net = nets[member];
        let mut rejoin = board.request.clone();
        let mut groups = vec![Vec::new()];
        for (index, group) in std::mem::take(&mut rejoin.nets[net].groups)
            .into_iter()
            .enumerate()
        {
            if rest.contains(&index) {
                groups.push(group);
            } else {
                groups[0].extend(group);
            }
        }
        if on_tracks {
            let near: Vec<Point> = groups
                .iter()
                .skip(1)
                .flatten()
                .map(Terminal::position)
                .collect();
            let points = track_points(&copper[member].tracks, &near);
            groups[0].extend(points);
            rejoin.grid_nm = (rejoin.grid_nm / 2).max(rejoin.grid_nm.min(LEAST_GRID));
        }
        rejoin.nets[net].groups = groups;
        let mut others = routes.to_vec();
        others[net] = None;
        others[nets[1 - member]] = Some(copper[1 - member].clone());
        let (more, reason) = self.finish_net(&Prepared::new(&rejoin), bounds, net, &others)?;
        copper[member].tracks.extend(more.tracks);
        copper[member].vias.extend(more.vias);
        Ok(reason.is_none())
    }

    /// Routes an open net again and keeps what gets further than before.
    fn try_again(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        index: usize,
        routes: &mut [Option<Copper>],
        unresolved: &mut [Option<String>],
    ) -> Result<(), Error> {
        let progress = |copper: &Copper| {
            let fed = |pair: &&DecouplingResult| pair.status == DecouplingStatus::Connected;
            copper.branches.len() + copper.decoupling.iter().filter(fed).count()
        };
        let previous = routes[index].take();
        let demand = self.corridor_demand.clone();
        self.evidence[index] = planner::Evidence::default();
        let (copper, reason) = self.route_net(board, bounds, index, routes)?;
        if reason.is_none() || progress(&copper) > previous.as_ref().map_or(0, progress) {
            routes[index] = Some(copper);
            unresolved[index] = reason;
        } else {
            routes[index] = previous;
            self.corridor_demand = demand;
        }
        Ok(())
    }

    fn try_movement(
        &mut self,
        request: &Request,
        bounds: Bounds,
        index: usize,
        routes: &mut [Option<Copper>],
        moves: &[MovementEdit],
    ) -> Result<Option<crate::shove::Candidate>, Error> {
        let items: Vec<_> = self.evidence[index]
            .blockers(request)
            .into_iter()
            .filter_map(|blocker| blocker.item_id)
            .collect();
        let net = &request.nets[index];
        for candidate in crate::shove::candidates(request, net, moves, &items).take(12) {
            if self.metrics.movement_attempts >= MOVEMENT_JOB_LIMIT || self.stop.finished() {
                break;
            }
            if !movement_clear(&candidate.request, routes, moves, &candidate.moves) {
                continue;
            }
            self.metrics.movement_attempts += 1;
            let demand = self.corridor_demand.clone();
            let evidence = self.evidence[index].clone();
            let board = Prepared::new(&candidate.request);
            let (copper, reason) = self.route_net(&board, bounds, index, routes)?;
            if reason.is_none() {
                routes[index] = Some(copper);
                self.overlay_revision += 1;
                return Ok(Some(candidate));
            }
            self.corridor_demand = demand;
            self.evidence[index] = evidence;
        }
        Ok(None)
    }

    fn reroute(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        index: usize,
        routes: &mut [Option<Copper>],
    ) -> Result<bool, Error> {
        let request = board.request;
        let net = &request.nets[index];
        if net.groups.len() < 2 || self.metrics.ripup_attempts >= request.max_ripups {
            return Ok(false);
        }
        let mut positions = net.groups.iter().flatten().map(Terminal::position);
        let Some(first) = positions.next() else {
            return Ok(false);
        };
        let mut focus = Bounds::between(first, first);
        for point in positions {
            focus.min = [focus.min[0].min(point[0]), focus.min[1].min(point[1])];
            focus.max = [focus.max[0].max(point[0]), focus.max[1].max(point[1])];
        }
        let mut candidates = self.repair_candidates(request, routes, index, focus);
        candidates.truncate(3);
        let mut trials: Vec<_> = candidates
            .iter()
            .map(|&(_, _, other)| vec![other])
            .collect();
        if candidates.len() > 1 {
            let (_, _, first) = candidates[0];
            let (_, _, second) = candidates[1];
            trials.insert(2, vec![first, second]);
            if candidates.len() == 3 {
                trials.push(vec![first, candidates[2].2]);
                trials.push(vec![second, candidates[2].2]);
            }
            // Reserve a trial for joint blockers when the configured budget
            // cannot fit both singleton attempts before the pair.
            if request.max_ripups - self.metrics.ripup_attempts == 2 {
                trials.swap(1, 2);
            }
        }
        let previous_partial = routes[index].take();
        let revision = local_revision(
            routes,
            focus.grow(request.grid_nm * 64),
            self.overlay_revision,
        );
        let mut trials = VecDeque::from(trials);
        while let Some(mut blockers) = trials.pop_front() {
            if self.metrics.ripup_attempts >= request.max_ripups || self.stop.finished() {
                break;
            }
            // By name, so that the order of the nets in the request does not matter.
            blockers.sort_unstable_by_key(|row| (&request.nets[row.net].name, row.branch));
            let signature = (revision, index, blockers.clone());
            let exchange = |other: usize| (index.min(other), index.max(other));
            if self.failed_repairs.contains(&signature)
                || blockers
                    .iter()
                    .any(|other| self.repaired_pairs.contains(&exchange(other.net)))
            {
                self.metrics.repeated_ripups_skipped += 1;
                continue;
            }
            self.metrics.ripup_attempts += 1;
            self.metrics.pair_ripup_attempts += usize::from(blockers.len() == 2);
            let saved_demand = self.corridor_demand.clone();
            let initial_evidence = std::mem::take(&mut self.evidence[index]);
            let blocked_evidence: Vec<_> = blockers
                .iter()
                .map(|other| (other.net, std::mem::take(&mut self.evidence[other.net])))
                .collect();
            let prior: Vec<_> = blockers
                .iter()
                .map(|&other| {
                    let original = routes[other.net]
                        .take()
                        .expect("selected provisional route");
                    let removed = if let Some(branch) = other.branch {
                        let (retained, removed) = original.separate_branch(branch);
                        routes[other.net] = Some(retained);
                        self.metrics.branch_ripup_attempts += 1;
                        removed
                    } else {
                        original.clone()
                    };
                    (other, original, removed)
                })
                .collect();
            let result = self.try_repair(board, bounds, index, routes, &prior);
            if matches!(result, Ok(true)) {
                for (other, original, previous) in prior {
                    let replacement = routes[other.net].as_ref().expect("reconnected branch");
                    let retained_tracks = original.tracks.len() - previous.tracks.len();
                    let retained_vias = original.vias.len() - previous.vias.len();
                    self.metrics.ripup_history.push(Ripup {
                        triggered_by: net.name.clone(),
                        displaced_net: request.nets[other.net].name.clone(),
                        previous_tracks: previous.tracks.len(),
                        previous_vias: previous.vias.len(),
                        replacement_tracks: replacement.tracks.len() - retained_tracks,
                        replacement_vias: replacement.vias.len() - retained_vias,
                    });
                    self.record_displaced(previous);
                    self.repaired_pairs.insert(exchange(other.net));
                }
                self.metrics.ripups += 1;
                return Ok(true);
            }
            let needs_target = routes[index].is_none();
            self.corridor_demand = saved_demand;
            self.failed_repairs.insert(signature);
            routes[index] = None;
            for (other, previous, _) in prior {
                routes[other.net] = Some(previous);
            }
            // A nearby second blocker can be completely hidden behind the
            // first. Prefer the frontier after that first branch was lifted.
            if needs_target
                && blockers.len() == 1
                && let Some((_, _, second)) = self
                    .repair_candidates(request, routes, index, focus)
                    .into_iter()
                    .find(|row| row.2.net != blockers[0].net && row.0.0 > 0)
            {
                trials.push_front(vec![blockers[0], second]);
            }
            self.evidence[index] = initial_evidence;
            for (other, evidence) in blocked_evidence {
                self.evidence[other] = evidence;
            }
            if let Err(error) = result {
                routes[index] = previous_partial;
                return Err(error);
            }
        }
        routes[index] = previous_partial;
        Ok(false)
    }

    fn repair_candidates(
        &self,
        request: &Request,
        routes: &[Option<Copper>],
        index: usize,
        focus: Bounds,
    ) -> Vec<(Reverse<usize>, i64, repair::Displacement)> {
        let distance = |geometry: Bounds| -> i64 {
            (0..2)
                .map(|axis| {
                    (geometry.min[axis] - focus.max[axis])
                        .max(focus.min[axis] - geometry.max[axis])
                        .max(0)
                })
                .sum()
        };
        let ranked = self.evidence[index].ranked_provisional();
        let mut candidates: Vec<_> = routes
            .iter()
            .enumerate()
            .filter_map(|(other, route)| {
                if other == index
                    || !request.nets[other].decoupling.is_empty()
                    || request.protected_nets.contains(&request.nets[other].name)
                {
                    return None;
                }
                let route = route.as_ref()?;
                if route.incomplete || route.locked_recipe {
                    return None;
                }
                let nearest_geometry = |tracks: &[Track], vias: &[Via]| {
                    tracks
                        .iter()
                        .map(|track| Bounds::between(track.start, track.end))
                        .chain(vias.iter().map(|via| Bounds::between(via.at, via.at)))
                        .map(distance)
                        .min()
                };
                if request.nets[other].groups.len() > 2 {
                    return route
                        .branches
                        .iter()
                        .enumerate()
                        .filter_map(|(branch, row)| {
                            let hits = self.evidence[index].branch_hits(
                                request,
                                &request.nets[other],
                                route,
                                row,
                            );
                            let distance = nearest_geometry(
                                &route.tracks[row.tracks.clone()],
                                &route.vias[row.vias.clone()],
                            )?;
                            (hits > 0).then_some((
                                Reverse(hits),
                                distance,
                                repair::Displacement {
                                    net: other,
                                    branch: Some(branch),
                                },
                            ))
                        })
                        .min();
                }
                let distance = nearest_geometry(&route.tracks, &route.vias)?;
                let hits = ranked
                    .iter()
                    .find_map(|&(name, hits)| (name == request.nets[other].name).then_some(hits))
                    .unwrap_or_default();
                (hits > 0 || distance <= request.grid_nm * 24).then_some((
                    Reverse(hits),
                    distance,
                    repair::Displacement {
                        net: other,
                        branch: None,
                    },
                ))
            })
            .collect();
        candidates.sort_by_key(|&(hits, distance, other)| {
            (hits, distance, &request.nets[other.net].name)
        });
        candidates
    }

    fn try_repair(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        target: usize,
        routes: &mut [Option<Copper>],
        blockers: &[(repair::Displacement, Copper, Copper)],
    ) -> Result<bool, Error> {
        let request = board.request;
        let (copper, reason) = self.route_net(board, bounds, target, routes)?;
        if reason.is_some() {
            return Ok(false);
        }
        routes[target] = Some(copper);
        for (blocker, original, _) in blockers {
            let net = &request.nets[blocker.net];
            let groups = blocker
                .branch
                .map(|branch| original.branches[branch].groups);
            let scoped = groups.map(|groups| Net {
                groups: groups.map(|group| net.groups[group].clone()).into(),
                ..net.clone()
            });
            let (mut copper, reason) =
                self.route_net_for(board, bounds, blocker.net, routes, scoped.as_ref())?;
            if reason.is_some() {
                return Ok(false);
            }
            if let Some(groups) = groups {
                let Some(branch) = copper.branches.last_mut() else {
                    return Ok(false);
                };
                branch.groups = groups;
                if !repair::all_groups_connected(request, net, &copper) {
                    return Ok(false);
                }
            }
            routes[blocker.net] = Some(copper);
        }
        Ok(true)
    }

    fn record_displaced(&mut self, previous: Copper) {
        const GEOMETRY_LIMIT: usize = 512;
        let remaining = GEOMETRY_LIMIT - self.displaced.tracks.len() - self.displaced.vias.len();
        let tracks = previous.tracks.len().min(remaining);
        let vias = previous.vias.len().min(remaining - tracks);
        self.metrics.displaced_geometry_truncated |=
            tracks != previous.tracks.len() || vias != previous.vias.len();
        self.displaced
            .tracks
            .extend(previous.tracks.into_iter().take(tracks));
        self.displaced
            .vias
            .extend(previous.vias.into_iter().take(vias));
    }

    fn route_net(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        index: usize,
        routes: &[Option<Copper>],
    ) -> Result<(Copper, Option<String>), Error> {
        self.route_net_for(board, bounds, index, routes, None)
    }

    fn route_net_for(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        index: usize,
        routes: &[Option<Copper>],
        branch: Option<&Net>,
    ) -> Result<(Copper, Option<String>), Error> {
        let started = Instant::now();
        let result = self.route_net_inner(board, bounds, index, routes, branch);
        let mut attempt = std::mem::take(&mut self.attempt);
        attempt.mode = if self.gpu.is_some() {
            SearchMode::Gpu
        } else {
            SearchMode::Cpu
        };
        attempt.elapsed_us = started.elapsed().as_micros();
        self.record_attempt(index, attempt);
        result
    }

    fn route_net_inner(
        &mut self,
        board: &Prepared<'_>,
        bounds: Bounds,
        index: usize,
        routes: &[Option<Copper>],
        branch: Option<&Net>,
    ) -> Result<(Copper, Option<String>), Error> {
        let request = board.request;
        let net = branch.unwrap_or(&request.nets[index]);
        self.metrics.net_attempts += 1;
        if net.groups.is_empty() {
            return Ok(incomplete("no routable terminal groups"));
        }
        if net.groups.len() == 1 && net.decoupling.is_empty() {
            return Ok((Copper::default(), None));
        }
        let layers = routing_layers(request, net);
        if layers.is_empty() {
            return Ok(incomplete("no permitted track layers"));
        }
        let mut geometry = accepted_geometry(board, routes);
        self.show_routes(request, &[index], routes);
        let mut copper = branch
            .and(routes[index].as_ref())
            .cloned()
            .unwrap_or_default();
        let circuit =
            self.prepare_circuit(request, net, bounds, &layers, &mut geometry, &mut copper)?;
        let Some(circuit::Circuit { groups, stranded }) = circuit else {
            let reason = self.route_groups(
                request,
                net,
                index,
                bounds,
                &layers,
                &net.groups,
                &mut copper,
                &mut geometry,
            )?;
            return Ok((copper, reason));
        };
        protect_pairs(&mut geometry, &copper.decoupling, &HashSet::new());
        let mut reason = self.route_groups(
            request,
            net,
            index,
            bounds,
            &layers,
            &groups,
            &mut copper,
            &mut geometry,
        )?;
        copper.branches.clear();
        let rail = groups.concat();
        if !self.second_round && !stranded.is_empty() {
            self.postpone(index);
        }
        for island in &stranded {
            if !self.second_round
                || !self.attach_island(
                    board,
                    net,
                    index,
                    bounds,
                    &layers,
                    routes,
                    island,
                    &rail,
                    &mut copper,
                )?
            {
                copper.incomplete = true;
                reason = Some("a decoupling island could not reach the rail".to_owned());
            }
        }
        Ok((copper, reason))
    }

    /// Takes an island that no short way with one via joins to the rail there like any other branch.
    #[expect(
        clippy::too_many_arguments,
        reason = "the net, the island and the copper it grows"
    )]
    fn attach_island(
        &mut self,
        board: &Prepared<'_>,
        net: &Net,
        index: usize,
        bounds: Bounds,
        layers: &[usize],
        routes: &[Option<Copper>],
        island: &circuit::Island,
        rail: &[Terminal],
        copper: &mut Copper,
    ) -> Result<bool, Error> {
        let request = board.request;
        // The island and the end at the rail are open here. The other pairs stay closed.
        let ends: HashSet<_> = island
            .terminals
            .iter()
            .chain(rail)
            .filter_map(|terminal| terminal.pad_id.as_deref())
            .collect();
        let mut geometry = accepted_geometry(board, routes);
        for via in &copper.vias {
            geometry.add_drill(via.at, via.drill_nm, Some(&net.name));
        }
        if net.pass != Pass::Power {
            for track in &copper.tracks {
                geometry.add_current_branch(track, net);
            }
        }
        protect_pairs(&mut geometry, &copper.decoupling, &ends);
        let vias = copper.vias.len();
        let groups = [island.terminals.clone(), rail.to_vec()];
        let reason = self.route_power_forest(
            request,
            net,
            index,
            &groups,
            bounds,
            layers,
            copper,
            &mut geometry,
        )?;
        copper.branches.clear();
        if reason.is_some() {
            return Ok(false);
        }
        for &report in &island.reports {
            let rail_vias = copper.vias[vias..].to_vec();
            let result = &mut copper.decoupling[report];
            result.status = DecouplingStatus::Connected;
            result.reason = None;
            result.rail_vias = rail_vias;
        }
        Ok(true)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the net, its groups and the copper it grows"
    )]
    fn route_groups<'a>(
        &mut self,
        request: &'a Request,
        net: &'a Net,
        index: usize,
        bounds: Bounds,
        layers: &[usize],
        groups: &[Vec<Terminal>],
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<Option<String>, Error> {
        if groups.len() < 2 {
            return Ok(None);
        }
        if power_forest(net) {
            return self.route_power_forest(
                request, net, index, groups, bounds, layers, copper, geometry,
            );
        }
        let filtered;
        let groups = if groups.iter().flatten().any(|terminal| terminal.via_only) {
            filtered = usable_groups(net, groups, geometry)
                .into_iter()
                .zip(groups)
                // Without a free place, the search says what blocks them.
                .map(|(usable, all)| {
                    if usable.is_empty() {
                        all.clone()
                    } else {
                        usable
                    }
                })
                .collect::<Vec<_>>();
            &filtered
        } else {
            groups
        };
        let limits = Limits {
            windows: SIGNAL_WINDOW_LIMIT,
            nodes: self.nodes_left(index, SIGNAL_NODE_LIMIT),
        };
        let whole_board = grid_extent(bounds, bounds, request.grid_nm, request.grid_origin_nm);
        let required = groups.len() - 1;
        let mut linked = 0;
        let mut connected = vec![false; groups.len()];
        let mut newly_connected = Some(first_group(groups));
        let mut pairs = BinaryHeap::new();
        let mut had_window = false;
        let mut corridor_failures = CorridorFailures::new(groups.len());
        let mut corridors = 0;
        while linked < required {
            if let Some(a) = newly_connected.take() {
                connected[a] = true;
                // Each pair enters the frontier once. Keep the established
                // distance and group-index order, skipping targets linked since.
                pairs.extend(
                    (0..groups.len())
                        .filter(|&b| !connected[b])
                        .map(|b| Reverse((group_distance(&groups[a], &groups[b]), a, b))),
                );
            }
            let next = std::iter::from_fn(|| pairs.pop()).find(|Reverse((_, _, b))| !connected[*b]);
            let Some(Reverse((distance, a, b))) = next else {
                let reason = if self.attempt.gpu_limited_windows > 0 {
                    self.evidence[index].budget_limited = true;
                    "GPU window budget exhausted before routing the net"
                } else if self.evidence[index].kind() == Failure::PadExit {
                    "no clearance-safe pad exit to the routing grid using horizontal, vertical, or 45-degree segments"
                } else if had_window {
                    "no clearance-safe path found on the permitted layers within the bounded search"
                } else {
                    "no terminal pair fit the bounded routing window"
                };
                let reason = if linked > 0 {
                    format!("{reason}; linked {linked} of {required} required group connections")
                } else {
                    reason.to_owned()
                };
                copper.incomplete = true;
                return Ok(Some(reason));
            };
            let original_sizes = copper.sizes();
            'connection: for pad_fallback in [false, true] {
                // A close but stranded track tip can exclude the original pads
                // from every bounded window. Prefer the tips first, then try
                // the original pads against the same copper and clearance rules.
                let (source, target) = if pad_fallback {
                    (pad_terminals(&groups[a]), pad_terminals(&groups[b]))
                } else {
                    (
                        Cow::Borrowed(groups[a].as_slice()),
                        Cow::Borrowed(groups[b].as_slice()),
                    )
                };
                if pad_fallback
                    && matches!((&source, &target), (Cow::Borrowed(_), Cow::Borrowed(_)))
                {
                    break;
                }
                let mut oversized = false;
                let mut has_anchor_pair = false;
                let mut built_window = false;
                let mut saw_board = false;
                let distance = if pad_fallback {
                    group_distance(&source, &target)
                } else {
                    distance
                };
                let long_connection = distance > request.grid_nm * 256;
                let mut previous = None;
                // Clearance masks remain valid for this pad pair until a
                // path is accepted and adds copper to the geometry.
                let mut previous_grid = None;
                let mut reaches = SEARCH_REACH;
                if request.costs.via > VIA_COST {
                    // The smallest window has no room for a detour that saves a via.
                    reaches.reverse();
                }
                for reach in reaches {
                    if self.spent(limits) {
                        self.evidence[index].budget_limited = true;
                        copper.incomplete = true;
                        let reason = format!(
                            "signal routing search budget reached; linked {linked} of {required} required group connections"
                        );
                        return Ok(Some(reason));
                    }
                    let reach = self.window_reach(
                        request,
                        net,
                        bounds,
                        layers.len(),
                        [&source, &target],
                        request.grid_nm * reach,
                    );
                    let (range, start, end) = route_window(&source, &target, reach);
                    let extent =
                        grid_extent(bounds, range, request.grid_nm, request.grid_origin_nm);
                    if previous.as_ref().is_some_and(
                        |(old_extent, old_start, old_end): &(_, Vec<&Terminal>, Vec<&Terminal>)| {
                            extent == *old_extent
                                && same_terminals(old_start, &start)
                                && same_terminals(old_end, &end)
                        },
                    ) {
                        self.metrics.duplicate_windows_avoided += 1;
                        continue;
                    }
                    previous = Some((extent, start.clone(), end.clone()));
                    let preparation = Instant::now();
                    let Some(mut grid) = self.prepare_serial_grid(
                        bounds,
                        range,
                        request.grid_nm,
                        layers,
                        geometry,
                        net,
                        previous_grid.as_ref(),
                    ) else {
                        let elapsed_us = preparation.elapsed().as_micros();
                        self.metrics.grid_prepare_us += elapsed_us;
                        self.skip_window(elapsed_us);
                        self.metrics.oversized_windows += 1;
                        self.evidence[index].oversized += 1;
                        oversized = true;
                        continue;
                    };
                    had_window = true;
                    built_window = true;
                    saw_board |= extent == whole_board;
                    let connection = Connection {
                        request,
                        net,
                        index,
                        bounds,
                        layers,
                        start: &start,
                        end: &end,
                    };
                    let (laid, anchored) = self.search_window(
                        &connection,
                        &mut grid,
                        preparation,
                        distance,
                        copper,
                        geometry,
                    )?;
                    has_anchor_pair |= anchored;
                    if laid {
                        copper.record_branch([a, b], original_sizes);
                        linked += 1;
                        newly_connected = Some(b);
                        break 'connection;
                    }
                    if self.metrics.gpu_grid_reuse {
                        previous_grid = Some(grid);
                    }
                }
                let large = oversized || long_connection;
                // A window on the whole board leaves nothing for a coarse plan to find.
                if (large || !saw_board) && (has_anchor_pair || !built_window) {
                    let allowed = if self.second_round {
                        corridor_failures.allows([a, b])
                    } else {
                        large && corridors < FIRST_CORRIDORS
                    };
                    if allowed {
                        corridors += 1;
                        let (_, start, end) = route_window(&source, &target, request.grid_nm * 64);
                        let connection = Connection {
                            request,
                            net,
                            index,
                            bounds,
                            layers,
                            start: &start,
                            end: &end,
                        };
                        if self.route_corridor(&connection, limits, copper, geometry)? {
                            copper.record_branch([a, b], original_sizes);
                            linked += 1;
                            newly_connected = Some(b);
                            break 'connection;
                        }
                        corridor_failures.add([a, b]);
                    } else {
                        self.postpone(index);
                    }
                    self.evidence[index].budget_limited |= large;
                }
            }
        }
        Ok(None)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the net, its groups and the copper it grows"
    )]
    fn route_power_forest<'a>(
        &mut self,
        request: &'a Request,
        net: &'a Net,
        index: usize,
        terminals: &[Vec<Terminal>],
        bounds: Bounds,
        layers: &[usize],
        copper: &mut Copper,
        geometry: &mut Geometry<'a>,
    ) -> Result<Option<String>, Error> {
        let started = Instant::now();
        let groups = usable_groups(net, terminals, geometry);
        let mut pairs = BinaryHeap::new();
        for (a, first) in groups.iter().enumerate() {
            if self.stop.finished() {
                break;
            }
            if first.is_empty() {
                let blocked: Vec<_> = terminals[a].iter().collect();
                self.evidence[index].empty_anchors += 1;
                self.evidence[index].inspect_pad(request, geometry, net, layers, &blocked);
                continue;
            }
            for (b, second) in groups
                .iter()
                .enumerate()
                .skip(a + 1)
                .filter(|(_, group)| !group.is_empty())
            {
                let distance = group_distance(first, second);
                pairs.push(Reverse((false, distance, a, b, 0)));
            }
        }
        self.metrics.grid_prepare_us += started.elapsed().as_micros();
        let whole_board = grid_extent(bounds, bounds, request.grid_nm, request.grid_origin_nm);
        let mut parents: Vec<_> = (0..groups.len()).collect();
        let mut missing = groups.len() - 1;
        let total = missing;
        let extra = if self.second_round { groups.len() } else { 0 };
        let limits = Limits {
            windows: self.attempt.windows_built
                + POWER_WINDOW_LIMIT
                + extra * POWER_WINDOWS_PER_GROUP,
            nodes: self.attempt.grid_nodes
                + self.nodes_left(index, POWER_NODE_LIMIT + extra * POWER_NODES_PER_GROUP),
        };
        let mut corridor_failures = CorridorFailures::new(groups.len());
        let mut budget_hit = false;
        // Coarse plans come last, when every pair had its windows: a link that a window finds is
        // shorter to search and does not depend on a coarse grid.
        while let Some(Reverse((coarse, priority, a, b, stage))) = pairs.pop() {
            if missing == 0 {
                return Ok(None);
            }
            let first = component(&mut parents, a);
            let second = component(&mut parents, b);
            if first == second {
                continue;
            }
            if self.spent(limits) {
                budget_hit = true;
                break;
            }
            let original_sizes = copper.sizes();
            let reach = self.window_reach(
                request,
                net,
                bounds,
                layers.len(),
                [&groups[a], &groups[b]],
                request.grid_nm * SEARCH_REACH[stage],
            );
            let (range, start, end) = route_window(&groups[a], &groups[b], reach);
            let connection = Connection {
                request,
                net,
                index,
                bounds,
                layers,
                start: &start,
                end: &end,
            };
            if coarse && !self.second_round {
                self.postpone(index);
                break;
            }
            if coarse {
                if corridor_failures.allows([a, b]) {
                    if self.route_corridor(&connection, limits, copper, geometry)? {
                        copper.record_branch([a, b], original_sizes);
                        parents[second] = first;
                        missing -= 1;
                        continue;
                    }
                    corridor_failures.add([a, b]);
                }
                self.evidence[index].budget_limited |= priority > request.grid_nm * 256;
                continue;
            }
            let preparation = Instant::now();
            let widest = SEARCH_REACH.len() - 1;
            let Some(nodes) = Grid::nodes_up_to(
                bounds,
                range,
                request.grid_nm,
                layers.len(),
                request.grid_origin_nm,
                self.window_limit(),
            ) else {
                let elapsed_us = preparation.elapsed().as_micros();
                self.metrics.grid_prepare_us += elapsed_us;
                self.skip_window(elapsed_us);
                self.metrics.oversized_windows += 1;
                self.evidence[index].oversized += 1;
                pairs.push(Reverse((true, priority, a, b, widest)));
                continue;
            };
            if self.attempt.grid_nodes + nodes > limits.nodes {
                let elapsed_us = preparation.elapsed().as_micros();
                self.metrics.grid_prepare_us += elapsed_us;
                self.skip_window(elapsed_us);
                budget_hit = true;
                continue;
            }
            let mut grid = Grid::build_large(
                bounds,
                range,
                request.grid_nm,
                layers,
                geometry,
                geometry.track_rules(net),
                self.window_limit(),
            )
            .expect("prepared routing window fits the fixed node limit");
            let (laid, anchored) = self.search_window(
                &connection,
                &mut grid,
                preparation,
                group_distance(&groups[a], &groups[b]),
                copper,
                geometry,
            )?;
            if laid {
                copper.record_branch([a, b], original_sizes);
                parents[second] = first;
                missing -= 1;
            } else if let Some((next, wider)) = (SEARCH_REACH.iter().enumerate())
                .map(|(next, steps)| (next, steps * request.grid_nm))
                .find(|&(next, wider)| next > stage && wider > reach)
            {
                pairs.push(Reverse((false, priority + wider - reach, a, b, next)));
            } else if anchored
                && grid_extent(bounds, range, request.grid_nm, request.grid_origin_nm)
                    != whole_board
            {
                pairs.push(Reverse((true, priority, a, b, widest)));
            }
        }
        if missing == 0 {
            return Ok(None);
        }
        copper.incomplete = true;
        budget_hit |= self.spent(limits);
        if budget_hit {
            self.postpone(index);
        }
        self.evidence[index].budget_limited |= budget_hit;
        let detail = if budget_hit {
            "power routing search budget reached"
        } else {
            "remaining groups have no clearance-safe route in the searched windows"
        };
        let linked = total - missing;
        Ok(Some(format!(
            "{detail}; linked {linked} of {total} required group connections"
        )))
    }
}

/// What laying nets again for less coupling did.
#[derive(Default)]
struct Calmed {
    tries: usize,
    kept: usize,
    /// Weighted risk of the board before.
    before: f64,
}

fn laid_segments(
    coupling: &Coupling,
    request: &Request,
    routes: &[Option<Copper>],
) -> Vec<crate::em::price::Segment> {
    let laid = routes.iter().zip(&request.nets);
    laid.filter_map(|(copper, net)| Some((copper.as_ref()?, net)))
        .flat_map(|(copper, net)| coupling.segments(net, &copper.tracks))
        .collect()
}

/// What a route costs without its surroundings, in thousandths of a step.
fn route_cost(request: &Request, copper: &Copper) -> f64 {
    let size = crate::quality::measure(&copper.tracks, &copper.vias);
    size.length_nm / request.grid_nm as f64 * f64::from(ORTHO_COST)
        + size.vias as f64 * f64::from(request.costs.via)
        + size.bends as f64 * f64::from(request.costs.turn)
}

fn optimize_routes(
    board: &Prepared<'_>,
    order: &[usize],
    routes: &[Option<Copper>],
    eligible: bool,
    keeps: &dyn Fn(usize, &QualityRoute) -> bool,
    stop: &Stop,
) -> (Vec<QualityRoute>, OptimizationMetrics) {
    let request = board.request;
    let started = Instant::now();
    let stop = stop.within(request.optimization_budget_ms);
    let mut probes = CLEANUP_PROBES;
    let mut alternatives = Vec::new();
    let mut geometry = None;
    let mut metrics = OptimizationMetrics::default();
    // Keep the baseline intact so native validation can fall back safely.
    // Check later candidates against both versions of every peer's copper.
    for &index in order {
        let Some(copper) = &routes[index] else {
            continue;
        };
        let before = crate::quality::measure(&copper.tracks, &copper.vias);
        metrics.before += before;
        metrics.after += before;
        let net = &request.nets[index];
        if !eligible
            || copper.incomplete
            || copper.locked_recipe
            || net.pass != Pass::Other
            || !net.decoupling.is_empty()
            || request.protected_nets.contains(&net.name)
            || request
                .ground_vias
                .as_ref()
                .is_some_and(|rule| rule.net == net.name)
            || request.has_length(&net.name)
            || copper.tracks.is_empty()
        {
            continue;
        }
        if stop.ended() || probes == 0 {
            metrics.deadline_reached |= stop.ended();
            continue;
        }
        // Track clearance ignores the net's own generated copper, so all
        // candidates can share one index of the accepted routes.
        let geometry = geometry.get_or_insert_with(|| accepted_geometry(board, routes));
        let candidate = crate::quality::simplify(
            request,
            net,
            geometry,
            &copper.tracks,
            &copper.vias,
            &stop,
            &mut probes,
        );
        metrics.deadline_reached |= stop.ended();
        if let Some(candidate) = candidate.filter(|candidate| keeps(index, candidate)) {
            let after = crate::quality::measure(&candidate.tracks, &candidate.vias);
            metrics.after.tracks -= before.tracks - after.tracks;
            metrics.after.vias -= before.vias - after.vias;
            metrics.after.bends -= before.bends - after.bends;
            metrics.after.length_nm -= before.length_nm - after.length_nm;
            geometry.add_net(net, &candidate.tracks, &candidate.vias);
            alternatives.push(candidate);
        }
    }
    metrics.proposed_nets = alternatives.len();
    metrics.probes = CLEANUP_PROBES - probes;
    metrics.elapsed_us = started.elapsed().as_micros();
    (alternatives, metrics)
}

#[cfg(test)]
fn optimization_fixture() -> (Request, Vec<Track>) {
    let request: Request = serde_json::from_value(serde_json::json!({
        "version": 1, "backend": "cpu", "optimize": true, "grid_nm": 100_000,
        "layers": ["F.Cu", "B.Cu"], "routing_layers": ["F.Cu", "B.Cu"],
        "outline": [[0, 0], [10_000_000, 0], [10_000_000, 10_000_000], [0, 10_000_000]],
        "nets": [{"name": "signal", "pass": "other", "width_nm": 100_000,
                  "clearance_nm": 100_000, "via_diameter_nm": 300_000, "via_drill_nm": 150_000,
                  "groups": [[{"x_nm": 1_000_000, "y_nm": 2_000_000, "layers": ["F.Cu"]}],
                             [{"x_nm": 8_000_000, "y_nm": 2_000_000, "layers": ["F.Cu"]}]]}]
    }))
    .unwrap();
    let tracks: Vec<_> = [1, 2, 4, 6, 8]
        .windows(2)
        .map(|x| Track {
            net: "signal".to_owned(),
            layer: "F.Cu".to_owned(),
            start: [x[0] * 1_000_000, 2_000_000],
            end: [x[1] * 1_000_000, 2_000_000],
            width_nm: 100_000,
        })
        .collect();
    (request, tracks)
}

#[test]
fn shared_cleanup_index_matches_rebuilding_with_only_peers() {
    let (mut request, tracks) = optimization_fixture();
    let mut peer = request.nets[0].clone();
    peer.name = "peer".into();
    request.nets.push(peer);
    let routes = request
        .nets
        .iter()
        .zip([2_000_000, 5_000_000])
        .map(|(net, y)| {
            let mut tracks = tracks.clone();
            for track in &mut tracks {
                track.net.clone_from(&net.name);
                track.start[1] = y;
                track.end[1] = y;
            }
            Some(Copper {
                tracks,
                vias: vec![Via {
                    net: net.name.clone(),
                    at: [4_000_000, y],
                    diameter_nm: net.via_diameter_nm,
                    drill_nm: net.via_drill_nm,
                }],
                ..Copper::default()
            })
        })
        .collect::<Vec<_>>();
    let board = Prepared::new(&request);
    let shared = accepted_geometry(&board, &routes);
    for (index, net) in request.nets.iter().enumerate() {
        let mut peers = board.geometry();
        add_accepted(
            &request,
            &mut peers,
            routes.iter().enumerate().filter(|(i, _)| *i != index),
        );
        for layer in 0..request.layers.len() {
            for row in 10..=60 {
                let y = row * request.grid_nm;
                let clear = |index: &Geometry<'_>| {
                    index.track_clear(net, layer, [2_000_000, y], [6_000_000, y])
                };
                assert_eq!(clear(&shared), clear(&peers));
            }
        }
    }
}

#[test]
fn optimization_budget_preserves_the_worker_baseline_for_native_validation() {
    let (mut request, tracks) = optimization_fixture();
    let routes = [Some(Copper {
        tracks: tracks.clone(),
        ..Copper::default()
    })];
    request.optimization_budget_ms = Some(0);
    let (alternatives, metrics) = optimize_routes(
        &Prepared::new(&request),
        &[0],
        &routes,
        true,
        &|_, _| true,
        &Stop::default(),
    );
    assert!(alternatives.is_empty() && metrics.deadline_reached);
    assert_eq!(metrics.before.tracks, metrics.after.tracks);

    request.optimization_budget_ms = Some(5_000);
    let (alternatives, metrics) = optimize_routes(
        &Prepared::new(&request),
        &[0],
        &routes,
        true,
        &|_, _| true,
        &Stop::default(),
    );
    assert_eq!(metrics.proposed_nets, 1);
    assert_eq!((metrics.before.tracks, metrics.after.tracks), (4, 3));
    assert_eq!(metrics.before.length_nm, metrics.after.length_nm);
    assert_eq!(alternatives[0].tracks.len(), 3);
    assert_eq!(routes[0].as_ref().unwrap().tracks, tracks);

    request.nets[0].pass = Pass::Fast;
    let (alternatives, _) = optimize_routes(
        &Prepared::new(&request),
        &[0],
        &routes,
        true,
        &|_, _| true,
        &Stop::default(),
    );
    assert_eq!(alternatives, []);
}

fn local_revision(routes: &[Option<Copper>], scope: Bounds, overlay_revision: usize) -> u64 {
    let mut state = DefaultHasher::new();
    overlay_revision.hash(&mut state);
    for (index, route) in routes.iter().enumerate() {
        let Some(route) = route else { continue };
        for track in &route.tracks {
            if scope.intersects(Bounds::between(track.start, track.end)) {
                (index, &track.layer, track.start, track.end, track.width_nm).hash(&mut state);
            }
        }
        for via in &route.vias {
            if scope.contains(via.at) {
                (index, via.at, via.diameter_nm, via.drill_nm).hash(&mut state);
            }
        }
    }
    state.finish()
}

fn incomplete(reason: &str) -> (Copper, Option<String>) {
    (
        Copper {
            incomplete: true,
            ..Copper::default()
        },
        Some(reason.to_owned()),
    )
}

/// A reason with the number of links that a net has now.
fn with_links(reason: &str, linked: usize, total: usize) -> String {
    let reason = reason.split("; linked ").next().unwrap_or(reason);
    if linked == 0 {
        reason.to_owned()
    } else {
        format!("{reason}; linked {linked} of {total} required group connections")
    }
}

/// The groups that the branches of a net join. The branches of one with capacitor pairs are not known.
fn joined_groups(net: &Net, copper: Option<&Copper>) -> Vec<Vec<usize>> {
    if !net.decoupling.is_empty() {
        return Vec::new();
    }
    let mut parents: Vec<usize> = (0..net.groups.len()).collect();
    for branch in copper.into_iter().flat_map(|copper| &copper.branches) {
        let [a, b] = branch.groups.map(|group| component(&mut parents, group));
        parents[b.max(a)] = a.min(b);
    }
    let mut islands: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for group in 0..net.groups.len() {
        let island = component(&mut parents, group);
        islands.entry(island).or_default().push(group);
    }
    islands.into_values().collect()
}

fn power_forest(net: &Net) -> bool {
    net.pass == Pass::Power && net.groups.len() > 2
}

/// The groups without the via places that are blocked, before a window takes only the nearest ones.
fn usable_groups(
    net: &Net,
    groups: &[Vec<Terminal>],
    geometry: &Geometry<'_>,
) -> Vec<Vec<Terminal>> {
    groups
        .iter()
        .map(|group| {
            group
                .iter()
                .filter(|port| !port.via_only || geometry.terminal_via_clear(net, port.position()))
                .cloned()
                .collect()
        })
        .collect()
}

/// Closes the joined pairs to other branches, but for the pads in `open` and the tracks to them.
fn protect_pairs(geometry: &mut Geometry<'_>, pairs: &[DecouplingResult], open: &HashSet<&str>) {
    let closed: Vec<_> = pairs
        .iter()
        .filter(|pair| {
            !pair.direct_tracks.is_empty()
                && !open.contains(pair.ic_pad_id.as_str())
                && !open.contains(pair.capacitor_pad_id.as_str())
        })
        .collect();
    let tracks: Vec<_> = closed.iter().flat_map(|pair| &pair.direct_tracks).collect();
    let pads = closed
        .iter()
        .flat_map(|pair| [pair.ic_pad_id.as_str(), pair.capacitor_pad_id.as_str()])
        .collect();
    geometry.protect_decoupling(&tracks, &pads);
}

fn component(parents: &mut [usize], mut index: usize) -> usize {
    while parents[index] != index {
        parents[index] = parents[parents[index]];
        index = parents[index];
    }
    index
}

fn routing_layers(request: &Request, net: &Net) -> Vec<usize> {
    request
        .layers
        .iter()
        .enumerate()
        .filter_map(|(layer, name)| {
            (request.routing_layers.contains(name)
                && net
                    .allowed_layers
                    .as_ref()
                    .is_none_or(|allowed| allowed.contains(name)))
            .then_some(layer)
        })
        .collect()
}

fn accepted_geometry<'a>(board: &Prepared<'a>, routes: &'a [Option<Copper>]) -> Geometry<'a> {
    let mut geometry = board.geometry();
    add_accepted(board.request, &mut geometry, routes.iter().enumerate());
    geometry
}

fn add_accepted<'a>(
    request: &'a Request,
    geometry: &mut Geometry<'a>,
    routes: impl Iterator<Item = (usize, &'a Option<Copper>)>,
) {
    for (index, copper) in routes.filter_map(|(i, r)| Some((i, r.as_ref()?))) {
        geometry.add_net(&request.nets[index], &copper.tracks, &copper.vias);
    }
}

fn peers_clear(
    board: &Prepared<'_>,
    net: &Net,
    routes: &[Option<Copper>],
    peers: &[usize],
    copper: &Copper,
) -> bool {
    if peers.is_empty() {
        return true;
    }
    let request = board.request;
    let mut geometry = board.geometry().emptied();
    add_accepted(
        request,
        &mut geometry,
        peers.iter().map(|&i| (i, &routes[i])),
    );
    copper_clear(request, net, &geometry, copper)
}

fn copper_clear(request: &Request, net: &Net, geometry: &Geometry<'_>, copper: &Copper) -> bool {
    (copper.off_grid || routing_geometry_legal(request, &copper.tracks, &copper.vias))
        && copper.tracks.iter().all(|track| {
            let layer = request
                .layers
                .iter()
                .position(|layer| *layer == track.layer)
                .expect("route layer");
            geometry.track_clear(net, layer, track.start, track.end)
        })
        && copper
            .vias
            .iter()
            .all(|via| geometry.via_clear(net, via.at))
}

fn routing_geometry_legal(request: &Request, tracks: &[Track], vias: &[Via]) -> bool {
    let mut contacts = HashSet::new();
    tracks.iter().all(|track| {
        track_segment_legal(request, &track.net, &track.layer, track.start, track.end)
            && [track.start, track.end].into_iter().all(|point| {
                request.on_grid(point) || contacts.insert((track.layer.as_str(), point))
            })
    }) && vias
        .iter()
        .all(|via| request.on_grid(via.at) && request.on_via_grid(via.at))
}

fn movement_clear(
    request: &Request,
    routes: &[Option<Copper>],
    previous: &[MovementEdit],
    proposed: &[MovementEdit],
) -> bool {
    let Some(scope) = &request.movement else {
        return false;
    };
    let positions = |edits: &[MovementEdit], id: &str| {
        edits
            .iter()
            .find(|edit| edit.id == id)
            .map(|edit| edit.after)
    };
    let changed_nets: HashSet<_> = scope
        .items
        .iter()
        .filter(|item| positions(previous, &item.id) != positions(proposed, &item.id))
        .map(|item| item.net.as_str())
        .collect();
    let geometry = Geometry::new(request);
    routes.iter().enumerate().all(|(index, route)| {
        route.as_ref().is_none_or(|route| {
            let net = &request.nets[index];
            // Existing copper can be an attachment point for any accepted
            // branch of its net. Keep those joints fixed during an overlay.
            !changed_nets.contains(net.name.as_str())
                && copper_clear(request, net, &geometry, route)
        })
    })
}

fn first_group(groups: &[Vec<Terminal>]) -> usize {
    groups
        .iter()
        .position(|group| group.iter().any(|terminal| !terminal.via_only))
        .unwrap_or(0)
}

fn pad_terminals(group: &[Terminal]) -> Cow<'_, [Terminal]> {
    let pads = group.iter().filter(|terminal| terminal.pad_id.is_some());
    let count = pads.clone().count();
    if count == 0 || count == group.len() {
        Cow::Borrowed(group)
    } else {
        Cow::Owned(pads.cloned().collect())
    }
}

fn route_window<'a>(
    a: &'a [Terminal],
    b: &'a [Terminal],
    expansion: i64,
) -> (Bounds, Vec<&'a Terminal>, Vec<&'a Terminal>) {
    let (start, end) = local_terminals(a, b, expansion);
    let positions: Vec<_> = start
        .iter()
        .chain(&end)
        .map(|terminal| terminal.position())
        .collect();
    (Bounds::polygon(&positions).grow(expansion), start, end)
}

/// Gives the tracks the width that their net has on each layer. The search uses the widest one.
fn narrow(net: &Net, tracks: &mut [Track]) {
    if net.layer_widths_nm.is_empty() {
        return;
    }
    for track in tracks {
        track.width_nm = net.width_on(&track.layer);
    }
}

fn distance_between(a: Point, b: Point) -> f64 {
    let [x, y] = [0, 1].map(|axis| (b[axis] - a[axis]) as f64);
    x.hypot(y)
}

fn distance(a: &Terminal, b: &Terminal) -> i64 {
    (a.x_nm - b.x_nm).abs() + (a.y_nm - b.y_nm).abs()
}

fn group_distance(a: &[Terminal], b: &[Terminal]) -> i64 {
    a.iter()
        .flat_map(|left| b.iter().map(move |right| distance(left, right)))
        .min()
        .expect("non-empty terminal groups")
}

fn same_terminals(a: &[&Terminal], b: &[&Terminal]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(&a, &b)| std::ptr::eq(a, b))
}

fn local_terminals<'a>(
    a: &'a [Terminal],
    b: &'a [Terminal],
    expansion: i64,
) -> (Vec<&'a Terminal>, Vec<&'a Terminal>) {
    let best = group_distance(a, b);
    let select = |group: &'a [Terminal], other: &'a [Terminal]| {
        let mut terminals: Vec<_> = group
            .iter()
            .enumerate()
            .filter_map(|(index, terminal)| {
                let distance = other.iter().map(|other| distance(terminal, other)).min()?;
                (distance <= best + expansion).then_some((distance, index, terminal))
            })
            .collect();
        terminals.sort_by_key(|&(distance, index, _)| (distance, index));
        terminals
            .into_iter()
            .take(24)
            .map(|(_, _, terminal)| terminal)
            .collect()
    };
    (select(a, b), select(b, a))
}

fn emit_path(request: &Request, net: &Net, grid: &Grid, path: Path, copper: &mut Copper) {
    for anchor in [&path.source, &path.target] {
        if let Some((pad_id, status)) = &anchor.breakout {
            let local = anchor.lead_layer.unwrap_or_else(|| grid.xyz(anchor.node).2);
            copper.breakouts.push(PadBreakout {
                net: net.name.clone(),
                pad_id: pad_id.clone(),
                layer: request.layers[grid.layers[local]].clone(),
                status: *status,
            });
        }
    }
    let mut add_via = |at| {
        if !copper.vias.iter().any(|via| via.at == at)
            && !request
                .drills
                .iter()
                .any(|drill| drill.reusable && drill.at == at && drill.net == net.name)
        {
            copper.vias.push(Via {
                net: net.name.clone(),
                at,
                diameter_nm: net.via_diameter_nm,
                drill_nm: net.via_drill_nm,
            });
        }
    };
    let mut add_tracks = |local: usize, points: &[Point]| {
        let layer = &request.layers[grid.layers[local]];
        let mut segments: Vec<(Point, Point)> = Vec::new();
        for p in points.windows(2).filter(|p| p[0] != p[1]) {
            if let Some(last) = segments.last_mut() {
                let (a, b) = *last;
                let [x, y] = [i128::from(b[0] - a[0]), i128::from(b[1] - a[1])];
                let [u, v] = [i128::from(p[1][0] - p[0][0]), i128::from(p[1][1] - p[0][1])];
                if b == p[0]
                    && x * v == y * u
                    && x * u + y * v > 0
                    && request.on_grid(a)
                    && request.on_grid(p[1])
                {
                    last.1 = p[1];
                    continue;
                }
            }
            segments.push((p[0], p[1]));
        }
        for (start, end) in segments {
            let uncovered = uncovered_parts(start, end, layer, net.width_nm, &copper.tracks);
            let pieces = if uncovered
                .iter()
                .any(|&(a, b)| !request.on_grid(a) || !request.on_grid(b))
                && (request.on_grid(start) && request.on_grid(end) || uncovered != [(start, end)])
            {
                // Clipping to an earlier pad contact would create an off-grid junction.
                vec![(start, end)]
            } else {
                uncovered
            };
            for (start, end) in pieces {
                copper.tracks.push(Track {
                    net: net.name.clone(),
                    layer: layer.clone(),
                    start,
                    end,
                    width_nm: net.width_nm,
                });
            }
        }
    };
    if let Some(at) = path.source.via_at {
        add_via(at);
    }
    if let Some(at) = path.target.via_at {
        add_via(at);
    }
    let mut local = grid.xyz(path.source.node).2;
    let mut points = path.source.points;
    if let Some(layer) = path.source.lead_layer {
        add_tracks(layer, &points);
        points = vec![grid.point(path.source.node)];
    }
    for node in path.nodes.into_iter().skip(1) {
        let next_layer = grid.xyz(node).2;
        let at = grid.point(node);
        if next_layer != local {
            add_tracks(local, &points);
            add_via(at);
            local = next_layer;
            points.clear();
        }
        points.push(at);
    }
    if let Some(layer) = path.target.lead_layer {
        add_tracks(layer, &path.target.points);
    } else {
        points.extend(path.target.points.into_iter().rev().skip(1));
    }
    add_tracks(local, &points);
}

fn uncovered_parts(
    start: Point,
    end: Point,
    layer: &str,
    width: i64,
    existing: &[Track],
) -> Vec<(Point, Point)> {
    let axis = usize::from(start[0] == end[0]);
    let reverse = start[axis] > end[axis];
    let ordered = |a: Point, b: Point| if a[axis] <= b[axis] { (a, b) } else { (b, a) };
    let (lower, upper) = ordered(start, end);
    let mut covered: Vec<_> = existing
        .iter()
        .filter_map(|track| {
            if track.layer != layer
                || track.width_nm != width
                || cross(start, end, track.start) != 0
                || cross(start, end, track.end) != 0
            {
                return None;
            }
            let (a, b) = ordered(track.start, track.end);
            (a[axis] < upper[axis] && b[axis] > lower[axis]).then_some((a, b))
        })
        .collect();
    covered.sort_unstable_by_key(|(a, _)| a[axis]);
    let mut result = Vec::new();
    let mut next = lower;
    for (a, b) in covered {
        if a[axis] > next[axis] {
            result.push((next, a));
        }
        if b[axis] > next[axis] {
            next = b;
        }
    }
    if next[axis] < upper[axis] {
        result.push((next, upper));
    }
    if reverse {
        result.reverse();
        for (a, b) in &mut result {
            std::mem::swap(a, b);
        }
    }
    result
}

#[cfg(test)]
#[test]
fn reusing_collinear_tracks_emits_only_uncovered_intervals_in_path_order() {
    let track = |a, b, layer: &str, width_nm| Track {
        net: "SIGNAL".into(),
        layer: layer.into(),
        start: [a, a],
        end: [b, b],
        width_nm,
    };
    let existing = [
        track(4, 2, "B.Cu", 2),
        track(3, 6, "B.Cu", 2),
        track(8, 11, "B.Cu", 2),
        track(0, 12, "F.Cu", 2),
        track(0, 12, "B.Cu", 1),
    ];
    assert_eq!(
        uncovered_parts([10, 10], [0, 0], "B.Cu", 2, &existing),
        [([8, 8], [6, 6]), ([2, 2], [0, 0])]
    );
}

fn new_drills_clear(request: &Request, vias: &[Via]) -> bool {
    vias.iter().enumerate().all(|(index, via)| {
        vias[index + 1..].iter().all(|other| {
            drills_separate(
                via.at,
                via.drill_nm,
                other.at,
                other.drill_nm,
                request.min_hole_to_hole_nm,
            )
        })
    })
}

/// The first two new vias of a path whose holes are too close to each other.
fn crowded_vias(
    request: &Request,
    net: &Net,
    grid: &Grid,
    path: &Path,
    geometry: &Geometry<'_>,
) -> Option<[Point; 2]> {
    let changes = path
        .nodes
        .windows(2)
        .filter(|pair| grid.xyz(pair[0]).2 != grid.xyz(pair[1]).2)
        .map(|pair| grid.point(pair[0]));
    let vias: Vec<_> = path
        .source
        .via_at
        .into_iter()
        .chain(changes)
        .chain(path.target.via_at)
        .filter(|&at| !geometry.reuses_drill(net, at))
        .collect();
    let drill = net.via_drill_nm;
    vias.iter().enumerate().find_map(|(index, &first)| {
        vias[index + 1..]
            .iter()
            .find(|&&second| {
                first != second
                    && !drills_separate(first, drill, second, drill, request.min_hole_to_hole_nm)
            })
            .map(|&second| [first, second])
    })
}

/// Adds the tracks and vias of a path. Nothing is added when they break a rule.
fn emit_checked(
    request: &Request,
    net: &Net,
    grid: &Grid,
    path: Path,
    copper: &mut Copper,
    geometry: &Geometry<'_>,
) -> bool {
    let initial_tracks = copper.tracks.len();
    let initial_vias = copper.vias.len();
    let initial_breakouts = copper.breakouts.len();
    emit_path(request, net, grid, path, copper);
    let appended = copper.vias.split_off(initial_vias);
    copper.vias.extend(
        appended
            .into_iter()
            .filter(|via| !geometry.reuses_drill(net, via.at)),
    );
    let new_vias = &copper.vias[initial_vias..];
    if !routing_geometry_legal(request, &copper.tracks[initial_tracks..], new_vias)
        || copper.tracks[initial_tracks..].iter().any(|track| {
            let layer = request
                .layers
                .iter()
                .position(|layer| *layer == track.layer)
                .expect("route layer");
            [track.start, track.end]
                .into_iter()
                .any(|point| !request.on_grid(point) && geometry.track_ends_at(layer, point))
        })
        || !new_drills_clear(request, new_vias)
    {
        copper.tracks.truncate(initial_tracks);
        copper.vias.truncate(initial_vias);
        copper.breakouts.truncate(initial_breakouts);
        return false;
    }
    true
}

fn accept_path<'a>(
    request: &Request,
    net: &'a Net,
    grid: &Grid,
    path: Path,
    copper: &mut Copper,
    geometry: &mut Geometry<'a>,
) -> bool {
    let initial_tracks = copper.tracks.len();
    let initial_vias = copper.vias.len();
    if !emit_checked(request, net, grid, path, copper, geometry) {
        return false;
    }
    let new_vias = &copper.vias[initial_vias..];
    for via in new_vias {
        geometry.add_drill(via.at, via.drill_nm, Some(&net.name));
    }
    if net.pass != Pass::Power {
        for track in &copper.tracks[initial_tracks..] {
            geometry.add_current_branch(track, net);
        }
    }
    true
}

#[test]
fn both_rounds_of_a_net_share_its_grid_nodes() {
    let square = |side: i64| vec![[0, 0], [side, 0], [side, side], [0, side]];
    let end = |x_nm| {
        vec![Terminal {
            x_nm,
            y_nm: 5_000_000,
            layers: vec!["F".to_owned()],
            ..Terminal::default()
        }]
    };
    let mut request = Request::new(square(10_000_000), vec!["F".to_owned()]);
    let bounds = Bounds::polygon(&request.outline);
    for groups in [
        vec![end(2_000_000), end(8_000_000)],
        vec![end(2_000_000), end(5_000_000), end(8_000_000)],
    ] {
        let power = groups.len() > 2;
        request.nets = vec![Net {
            name: "A".to_owned(),
            pass: if power { Pass::Power } else { Pass::Other },
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_diameter_nm: 600_000,
            via_drill_nm: 300_000,
            groups,
            ..Net::default()
        }];
        for (second_round, used, routed) in [
            (false, NET_NODES, true),
            (true, NET_NODES / 2, true),
            (true, NET_NODES, false),
        ] {
            let mut job = Job::new(Backend::Cpu).unwrap();
            job.second_round = second_round;
            job.evidence = vec![planner::Evidence::default()];
            job.postponed = vec![false];
            job.profiles = vec![NetProfile {
                grid_nodes: used,
                ..NetProfile::default()
            }];
            let (_, reason) = job
                .route_net(&Prepared::new(&request), bounds, 0, &[None])
                .unwrap();
            assert_eq!(reason.is_none(), routed, "{reason:?}");
            assert!(reason.is_none_or(|reason| reason.contains("budget reached")));
            assert_eq!(job.evidence[0].budget_limited, !routed);
        }
    }
}

/// AR-EM-13: a net that stayed open is laid again with those around it alone. The rest of the board stays.
#[test]
fn a_restart_links_an_open_net_and_leaves_the_rest_of_the_board() {
    const MM: i64 = 1_000_000;
    let mut request = Request::new(
        vec![[0, 0], [60 * MM, 0], [60 * MM, 20 * MM], [0, 20 * MM]],
        vec!["F".to_owned()],
    );
    let end = |x: i64, y: i64| {
        vec![Terminal {
            x_nm: x * MM / 10,
            y_nm: y * MM / 10,
            layers: vec!["F".to_owned()],
            ..Terminal::default()
        }]
    };
    // Between its ends at the edge of the board the track of A goes around one end of B. C is far away.
    let ends = [
        ("A", [end(50, 3), end(150, 3)]),
        ("B", [end(100, 50), end(100, 150)]),
        ("C", [end(450, 50), end(550, 50)]),
    ];
    let nets = ends.map(|(name, groups)| Net {
        name: name.to_owned(),
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_diameter_nm: 600_000,
        via_drill_nm: 300_000,
        groups: groups.into(),
        ..Net::default()
    });
    request.nets = nets.into();
    let known = ecad_model::electrical::NetElectrical {
        aggressiveness: Some(2.0),
        ..Default::default()
    };
    let mut electrical = crate::protocol::Electrical::default();
    electrical.options.mode = crate::protocol::ElectricalMode::On;
    electrical.nets.insert("A".to_owned(), known);
    request.electrical = Some(electrical);

    let laid = |net: &str, points: &[[i64; 2]]| {
        let at = |point: [i64; 2]| point.map(|side| side * MM / 10);
        let tracks = points.windows(2).map(|ends| Track {
            net: net.to_owned(),
            layer: "F".to_owned(),
            start: at(ends[0]),
            end: at(ends[1]),
            width_nm: 200_000,
        });
        Some(Copper {
            tracks: tracks.collect(),
            ..Copper::default()
        })
    };
    let around = laid("A", &[[50, 3], [50, 100], [150, 100], [150, 3]]);
    // A straight way would be shorter, so C shows whether it was laid again.
    let far = laid("C", &[[450, 50], [450, 90], [550, 90], [550, 50]]);
    let start = [around, None, far];
    let restart = |request: &Request| {
        let mut routes = start.to_vec();
        let mut unresolved = vec![None, Some("no way".to_owned()), None];
        let mut job = Job::new(Backend::Cpu)
            .unwrap()
            .with_coupling(Coupling::of(request), Backend::Cpu);
        job.restart(
            &Prepared::new(request),
            Bounds::polygon(&request.outline),
            [&[0, 1, 2]; 2],
            &mut routes,
            &mut unresolved,
            &mut |_| {},
        );
        (routes, unresolved, job.metrics.rescue)
    };
    let tracks = |copper: &Option<Copper>| copper.as_ref().map(|copper| copper.tracks.clone());

    let (routes, unresolved, rescue) = restart(&request);
    assert_eq!(unresolved, [None, None, None]);
    assert!(routes[1].as_ref().is_some_and(|copper| !copper.incomplete));
    assert_ne!(tracks(&routes[0]), tracks(&start[0]));
    assert_eq!(tracks(&routes[2]), tracks(&start[2]));
    assert_eq!(rescue.map(|own| (own.nets, own.routed)), Some((2, 3)));

    // A net that has to stay is not laid again for another.
    request.protected_nets.insert("A".to_owned());
    let (routes, unresolved, _) = restart(&request);
    assert_eq!(tracks(&routes[0]), tracks(&start[0]));
    assert!(unresolved[1].is_some() && unresolved[0].is_none());
}

/// A finer grid than this takes too long.
const LEAST_GRID: i64 = 25_000;

/// Places on tracks near some pads where another track may begin.
fn track_points(tracks: &[Track], near: &[Point]) -> Vec<Terminal> {
    const EVERY: f64 = 400_000.0;
    const REACH: f64 = 3_000_000.0;
    let mut points = Vec::new();
    for track in tracks {
        let long = distance_between(track.start, track.end);
        let steps = (long / EVERY).ceil().max(1.0) as i64;
        for step in 0..=steps {
            let part = step as f64 / steps as f64;
            let at = [0, 1].map(|axis| {
                let [a, b] = [track.start[axis], track.end[axis]].map(|n| n as f64);
                (a + (b - a) * part).round() as i64
            });
            if near.iter().any(|&pad| distance_between(pad, at) < REACH) {
                points.push(Terminal {
                    x_nm: at[0],
                    y_nm: at[1],
                    layers: vec![track.layer.clone()],
                    via_only: false,
                    pad_id: None,
                    breakout_axis: None,
                    fanout: None,
                });
            }
        }
    }
    points
}
