use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap, HashSet, VecDeque};

use crate::geometry::{Bounds, Geometry, covers, legal_corner_departure, pad_access_segment};
use crate::grid::Grid;
use crate::octilinear::{
    DIRECTIONS, HEADINGS, INF, NO_HEADING, OpenEntry, can_follow, heuristic, is_segment,
};
use crate::protocol::{BreakoutStatus, Fanout, Net, Point, Request, Terminal};

#[derive(Clone, Debug)]
pub struct Anchor {
    pub node: usize,
    /// Index into the originating terminal group, including off-center pad landings.
    pub terminal_index: usize,
    pub heading: usize,
    pub points: Vec<Point>,
    pub cost: u32,
    pub via_at: Option<Point>,
    pub breakout: Option<(String, BreakoutStatus)>,
    /// A via anchor can reach the search node from a pad on another layer.
    pub lead_layer: Option<usize>,
}

pub struct Search<'a> {
    pub grid: &'a Grid,
    pub sources: Vec<Anchor>,
    pub targets: Vec<Anchor>,
    pub start_costs: Vec<u32>,
    start_states: Vec<usize>,
    goal_indices: Vec<u32>,
    goal_states: Vec<usize>,
    target_bounds: Option<(usize, usize, usize, usize, u32)>,
}

#[derive(Clone)]
pub struct Path {
    pub source: Anchor,
    pub target: Anchor,
    pub nodes: Vec<usize>,
}

pub(crate) struct Frontier {
    pub node: usize,
    pub rejected: u32,
}

impl<'a> Search<'a> {
    pub fn new(grid: &'a Grid, sources: Vec<Anchor>, targets: Vec<Anchor>) -> Self {
        let states = grid.edges.len() * HEADINGS;
        let mut start_costs = vec![INF; states];
        let mut start_states = Vec::new();
        let mut goal_indices = vec![u32::MAX; states];
        let mut goal_states = Vec::new();
        let mut target_bounds = None;
        for anchor in &sources {
            let state = anchor.node * HEADINGS + anchor.heading;
            if anchor.cost < start_costs[state] {
                if start_costs[state] == INF {
                    start_states.push(state);
                }
                start_costs[state] = anchor.cost;
            }
        }
        start_states.sort_unstable();
        for (index, anchor) in targets.iter().enumerate() {
            let (x, y, layer) = grid.xyz(anchor.node);
            let (min_x, min_y, max_x, max_y, layers) = target_bounds.unwrap_or((x, y, x, y, 0_u32));
            target_bounds = Some((
                min_x.min(x),
                min_y.min(y),
                max_x.max(x),
                max_y.max(y),
                layers | (1 << layer),
            ));
            for incoming in 0..HEADINGS {
                let next = (anchor.heading + 4) % 8;
                if anchor.heading == NO_HEADING || can_follow(incoming, next) {
                    let state = anchor.node * HEADINGS + incoming;
                    let previous = goal_indices[state];
                    if previous == u32::MAX {
                        goal_states.push(state);
                    }
                    if previous == u32::MAX || anchor.cost < targets[previous as usize].cost {
                        goal_indices[state] = u32::try_from(index)
                            .expect("anchor index fits the bounded routing window");
                    }
                }
            }
        }
        Self {
            grid,
            sources,
            targets,
            start_costs,
            start_states,
            goal_indices,
            goal_states,
            target_bounds,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.sources.is_empty() || self.targets.is_empty()
    }

    pub(crate) fn enclosed_anchors(&self, anchors: &[Anchor], board: Bounds, pitch: i64) -> bool {
        const PROBE_NODES: usize = 768;
        let Some(at) = anchors.first().map(|anchor| anchor.points[0]) else {
            return false;
        };
        let radius = (pitch * 4).max(1_500_000);
        let scope = Bounds::between(at, at).grow(radius);
        let grid_bounds =
            Bounds::between(self.grid.point(0), self.grid.point(self.grid.plane() - 1));
        if (0..2).any(|axis| {
            grid_bounds.min[axis] > scope.min[axis].max(board.min[axis]) + pitch
                || grid_bounds.max[axis] < scope.max[axis].min(board.max[axis]) - pitch
        }) {
            return false;
        }
        let mut visited: HashSet<_> = anchors.iter().map(|anchor| anchor.node).collect();
        let mut open: VecDeque<_> = anchors.iter().map(|anchor| anchor.node).collect();
        while let Some(from) = open.pop_front() {
            if !scope.contains(self.grid.point(from)) || visited.len() > PROBE_NODES {
                return false;
            }
            // Forget heading between steps. If even this more permissive
            // flood cannot escape the neighborhood, the launch is enclosed.
            self.grid.successors(from * HEADINGS + NO_HEADING, |to, _| {
                let to = to / HEADINGS;
                if visited.insert(to) {
                    open.push_back(to);
                }
            });
        }
        true
    }

    #[cfg(feature = "gpu")]
    pub fn append_goal_costs(&self, costs: &mut Vec<u32>) {
        let offset = costs.len();
        costs.resize(offset + self.goal_indices.len(), INF);
        for &state in &self.goal_states {
            costs[offset + state] = self.targets[self.goal_indices[state] as usize].cost;
        }
    }

    fn heuristic(&self, state: usize) -> u32 {
        let (x, y, layer) = self.grid.xyz(state / HEADINGS);
        let (min_x, min_y, max_x, max_y, layers) = self.target_bounds.expect("non-empty targets");
        heuristic(
            x.abs_diff(x.clamp(min_x, max_x)) as u32,
            y.abs_diff(y.clamp(min_y, max_y)) as u32,
            layers & (1 << layer) != 0,
            self.grid.via_price,
        )
    }

    pub fn cpu(&self) -> (Option<Path>, u64) {
        let (path, expanded, _) = self.cpu_search(false, u64::MAX);
        (path, expanded)
    }

    pub(crate) fn cpu_search(
        &self,
        inspect_frontier: bool,
        expansion_limit: u64,
    ) -> (Option<Path>, u64, Vec<Frontier>) {
        if self.is_empty() {
            return (None, 0, Vec::new());
        }
        let mut distances = self.start_costs.clone();
        let mut open = BinaryHeap::new();
        let mut counter = 0;
        for &state in &self.start_states {
            let cost = distances[state];
            open.push(OpenEntry {
                state,
                g_score: cost,
                f_score: cost + self.heuristic(state),
                counter,
            });
            counter += 1;
        }
        let mut best = INF;
        let mut expanded = 0;
        while let Some(entry) = open.pop() {
            if entry.g_score != distances[entry.state] {
                continue;
            }
            if entry.f_score > best || expanded >= expansion_limit {
                break;
            }
            expanded += 1;
            if let Some(goal) = self.targets.get(self.goal_indices[entry.state] as usize) {
                best = best.min(entry.g_score + goal.cost);
            }
            self.grid.successors(entry.state, |next, cost| {
                let g_score = entry.g_score + cost;
                if g_score < distances[next] {
                    distances[next] = g_score;
                    open.push(OpenEntry {
                        state: next,
                        g_score,
                        f_score: g_score + self.heuristic(next),
                        counter,
                    });
                    counter += 1;
                }
            });
        }
        let path = self.read_path(&distances);
        let frontier = if inspect_frontier && path.is_none() {
            self.failed_frontier(&distances)
        } else {
            Vec::new()
        };
        (path, expanded, frontier)
    }

    /// What it costs from the sources to each state of the grid. It needs no targets.
    pub(crate) fn costs(&self) -> Vec<u32> {
        let mut distances = self.start_costs.clone();
        let mut open: BinaryHeap<_> = self
            .start_states
            .iter()
            .map(|&state| Reverse((distances[state], state)))
            .collect();
        while let Some(Reverse((reached, state))) = open.pop() {
            if reached != distances[state] {
                continue;
            }
            self.grid.successors(state, |next, cost| {
                if reached + cost < distances[next] {
                    distances[next] = reached + cost;
                    open.push(Reverse((reached + cost, next)));
                }
            });
        }
        distances
    }

    fn failed_frontier(&self, distances: &[u32]) -> Vec<Frontier> {
        const LIMIT: usize = 96;
        let mut nearest = BinaryHeap::new();
        for (node, states) in distances.as_chunks::<HEADINGS>().0.iter().enumerate() {
            let missing = !self.grid.edges[node] & 255;
            let mut rejected = 0;
            for (heading, &distance) in states.iter().enumerate() {
                if distance == INF {
                    continue;
                }
                for direction in 0..8 {
                    if missing & (1 << direction) != 0
                        && can_follow(heading, direction)
                        && self.grid.transition(node, direction).is_some()
                    {
                        rejected |= 1 << direction;
                    }
                }
                if self.grid.layers.len() > 1 && !self.grid.has_via(node) {
                    rejected |= 1 << 8;
                }
            }
            if rejected == 0 {
                continue;
            }
            let candidate = (self.heuristic(node * HEADINGS), node, rejected);
            if nearest.len() < LIMIT {
                nearest.push(candidate);
            } else if nearest.peek().is_some_and(|worst| candidate < *worst) {
                *nearest.peek_mut().expect("nonempty frontier") = candidate;
            }
        }
        nearest
            .into_sorted_vec()
            .into_iter()
            .map(|(_, node, rejected)| Frontier { node, rejected })
            .collect()
    }

    pub fn read_path(&self, distances: &[u32]) -> Option<Path> {
        let (_, mut state, target) = self
            .goal_states
            .iter()
            .filter_map(|&state| {
                let target = self.goal_indices[state] as usize;
                let cost = self.targets[target].cost;
                (distances[state] < INF).then_some((distances[state] + cost, state, target))
            })
            .min()?;
        let mut nodes = vec![state / HEADINGS];
        while distances[state] < self.start_costs[state] {
            let mut previous = None;
            self.grid.predecessors(state, |candidate, cost| {
                if distances[candidate] + cost == distances[state]
                    && previous.is_none_or(|current| candidate < current)
                {
                    previous = Some(candidate);
                }
            });
            state = previous?;
            nodes.push(state / HEADINGS);
        }
        nodes.reverse();
        Some(Path {
            target: self.targets[target].clone(),
            source: self
                .sources
                .iter()
                .find(|anchor| {
                    anchor.node * HEADINGS + anchor.heading == state
                        && anchor.cost == self.start_costs[state]
                })?
                .clone(),
            nodes,
        })
    }
}

/// Costs that stay allocated from one [`quick`] search to the next.
#[derive(Default)]
pub(crate) struct Scratch {
    nodes: Vec<Seen>,
    touched: Vec<u32>,
}

/// The best way to a node so far.
#[derive(Clone, Copy)]
struct Seen {
    cost: u32,
    /// The heading it was entered with.
    heading: u8,
    /// The step that led there: a direction, `VIA_FROM` and the layer before, or `START`.
    step: u8,
}

/// Nodes of a window from which [`quick`] trades a little length for time: it overrates the way that is left.
const LARGE: usize = 300_000;
const GREED: [u32; 2] = [19, 16];
const VIA_FROM: u8 = 16;
const START: u8 = 255;
const UNSEEN: Seen = Seen {
    cost: INF,
    heading: NO_HEADING as u8,
    step: START,
};

/// A search like [`Search::cpu`] for large windows. It keeps one heading for each node, not all nine, and so it can
/// miss a path or find one that is a little longer. `via_price` is what each via costs more than usual. It returns the
/// number of expanded nodes too.
pub(crate) fn quick(
    grid: &Grid,
    sources: &[Anchor],
    targets: &[Anchor],
    via_price: u32,
    scratch: &mut Scratch,
) -> (Option<Path>, u64) {
    let mut goals: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut area: Option<(usize, usize, usize, usize, u32)> = None;
    for (index, anchor) in targets.iter().enumerate() {
        let (x, y, layer) = grid.xyz(anchor.node);
        let (min_x, min_y, max_x, max_y, layers) = area.unwrap_or((x, y, x, y, 0));
        area = Some((
            min_x.min(x),
            min_y.min(y),
            max_x.max(x),
            max_y.max(y),
            layers | (1 << layer),
        ));
        goals.entry(anchor.node).or_default().push(index);
    }
    let Some((min_x, min_y, max_x, max_y, layers)) = area else {
        return (None, 0);
    };
    let [above, below] = if grid.edges.len() > LARGE {
        GREED
    } else {
        [1, 1]
    };
    let estimate = |x: usize, y: usize, layer: usize| {
        let there = layers & (1 << layer) != 0;
        let way = heuristic(
            x.abs_diff(x.clamp(min_x, max_x)) as u32,
            y.abs_diff(y.clamp(min_y, max_y)) as u32,
            there,
            grid.via_price,
        );
        way / below * above + if there { 0 } else { via_price }
    };
    let Scratch { nodes, touched } = scratch;
    for node in touched.drain(..) {
        nodes[node as usize] = UNSEEN;
    }
    if nodes.len() < grid.edges.len() {
        nodes.resize(grid.edges.len(), UNSEEN);
    }
    // Nearest first, and of those the one that has come furthest.
    let mut open = BinaryHeap::new();
    let entry = |node: usize, cost: u32, rest: u32| {
        let order = (u64::from(cost + rest) << 32) | u64::from(INF - cost);
        Reverse((order, node as u32))
    };
    let mut origins: BTreeMap<usize, usize> = BTreeMap::new();
    for (index, anchor) in sources.iter().enumerate() {
        let seen = &mut nodes[anchor.node];
        if anchor.cost < seen.cost {
            if seen.cost == INF {
                touched.push(anchor.node as u32);
            }
            *seen = Seen {
                cost: anchor.cost,
                heading: anchor.heading as u8,
                step: START,
            };
            origins.insert(anchor.node, index);
            let (x, y, layer) = grid.xyz(anchor.node);
            open.push(entry(anchor.node, anchor.cost, estimate(x, y, layer)));
        }
    }
    let mut best: Option<(u32, usize, usize)> = None;
    let mut expanded = 0;
    while let Some(Reverse((order, node))) = open.pop() {
        let (cost, node) = (INF - (order as u32), node as usize);
        let seen = nodes[node];
        if cost != seen.cost {
            continue;
        }
        if best.is_some_and(|(least, ..)| (order >> 32) as u32 >= least) {
            break;
        }
        expanded += 1;
        let heading = usize::from(seen.heading);
        let (x, y, layer) = grid.xyz(node);
        let near = (min_x..=max_x).contains(&x) && (min_y..=max_y).contains(&y);
        for &goal in goals.get(&node).filter(|_| near).into_iter().flatten() {
            let anchor = &targets[goal];
            let fits =
                anchor.heading == NO_HEADING || can_follow(heading, (anchor.heading + 4) % 8);
            let total = cost + anchor.cost;
            if fits && best.is_none_or(|(least, ..)| total < least) {
                best = Some((total, node, goal));
            }
        }
        grid.successors(node * HEADINGS + heading, |next, step| {
            let (next, heading) = (next / HEADINGS, next % HEADINGS);
            let total = cost + step;
            let known = &mut nodes[next];
            if total >= known.cost {
                return;
            }
            if known.cost == INF {
                touched.push(next as u32);
            }
            let (step, rest) = if heading == NO_HEADING {
                let rest = estimate(x, y, next / grid.plane());
                (VIA_FROM + layer as u8, rest)
            } else {
                let (dx, dy) = DIRECTIONS[heading];
                let x = x.wrapping_add_signed(dx as isize);
                let y = y.wrapping_add_signed(dy as isize);
                (heading as u8, estimate(x, y, layer))
            };
            *known = Seen {
                cost: total,
                heading: heading as u8,
                step,
            };
            open.push(entry(next, total, rest));
        });
    }
    let Some((_, mut node, target)) = best else {
        return (None, expanded);
    };
    let mut way = vec![node];
    while nodes[node].step != START {
        let step = nodes[node].step;
        node = if step >= VIA_FROM {
            usize::from(step - VIA_FROM) * grid.plane() + node % grid.plane()
        } else {
            let (dx, dy) = DIRECTIONS[usize::from(step)];
            node.wrapping_add_signed(-(dx as isize) - dy as isize * grid.width as isize)
        };
        way.push(node);
    }
    way.reverse();
    let path = Path {
        source: sources[origins[&node]].clone(),
        target: targets[target].clone(),
        nodes: way,
    };
    (Some(path), expanded)
}

pub(crate) fn heading(a: Point, b: Point) -> usize {
    let dx = (b[0] - a[0]) as f64;
    let dy = (b[1] - a[1]) as f64;
    if dx == 0.0 && dy == 0.0 {
        return NO_HEADING;
    }
    ((-dy.atan2(dx) / std::f64::consts::FRAC_PI_4).round() as i32).rem_euclid(8) as usize
}

pub(crate) fn lead_ins(from: Point, to: Point) -> Vec<Vec<Point>> {
    if from == to {
        return vec![vec![from]];
    }
    let delta = [to[0] - from[0], to[1] - from[1]];
    if delta.contains(&0) || delta[0].abs() == delta[1].abs() {
        return vec![vec![from, to]];
    }
    let diagonal = delta[0].abs().min(delta[1].abs());
    let diagonal_step = delta.map(|d| diagonal * d.signum());
    vec![
        vec![
            from,
            [from[0] + diagonal_step[0], from[1] + diagonal_step[1]],
            to,
        ],
        vec![
            from,
            [to[0] - diagonal_step[0], to[1] - diagonal_step[1]],
            to,
        ],
    ]
}

/// Find pad copper along a legal ray from a grid node. Each candidate is
/// integer-valued by construction and checked against the contact contour.
fn pad_contacts(request: &Request, at: Point, node: Point, polygon: &[Point]) -> Vec<Point> {
    if covers(polygon, node) {
        return vec![node];
    }
    let mut contacts = Vec::new();
    for (dx, dy) in DIRECTIONS[..4].iter().copied() {
        let [dx, dy] = [i64::from(dx), i64::from(dy)];
        let point = |step: i64| [node[0] + dx * step, node[1] + dy * step];
        let project = |vertex: Point| {
            ((vertex[0] - node[0]) * dx + (vertex[1] - node[1]) * dy) as f64
                / (dx * dx + dy * dy) as f64
        };
        let near = project(at).round() as i64;
        let legal =
            |step| pad_access_segment(request, point(step), node) && covers(polygon, point(step));
        contacts.extend(legal(near).then(|| point(near)));
        let side = |vertex: Point| (vertex[1] - node[1]) * dx - (vertex[0] - node[0]) * dy;
        contacts.extend(
            polygon
                .iter()
                .copied()
                .zip(polygon.iter().copied().cycle().skip(1))
                .filter_map(|(a, b)| {
                    let (u, v) = (side(a), side(b));
                    if u == v || u.signum() * v.signum() > 0 {
                        return None;
                    }
                    let step = project(a) + (project(b) - project(a)) * u as f64 / (u - v) as f64;
                    Some(step.floor() as i64)
                })
                .flat_map(|step| [step - 1, step, step + 1, step + 2])
                .filter(|&step| legal(step))
                .map(point),
        );
    }
    contacts.sort_unstable();
    contacts.dedup();
    contacts
}

// The search lattice is a subset of a rectangular native track grid. Sample
// the intervening native cells around the pad center and its contour vertices.
fn pad_vertices(request: &Request, at: Point, polygon: &[Point]) -> Vec<Point> {
    let [px, py] = request.track_pitch();
    let [ox, oy] = request.grid_origin_nm;
    let mut vertices = Vec::new();
    for [x, y] in std::iter::once(at).chain(polygon.iter().copied()) {
        let left = x - (x - ox).rem_euclid(px);
        let top = y - (y - oy).rem_euclid(py);
        for x in [left - px, left, left + px] {
            for y in [top - py, top, top + py] {
                vertices.push([x, y]);
            }
        }
    }
    vertices.sort_unstable();
    vertices.dedup();
    vertices
}

fn grid_leads(request: &Request, from: Point, to: Point) -> Vec<Vec<Point>> {
    let mut leads = lead_ins(from, to);
    let [dx, dy] = [to[0] - from[0], to[1] - from[1]];
    let step = request.grid_nm;
    if request.track_pitch() != [step; 2] && dx.abs().min(dy.abs()) > step {
        let x = dx.signum() * step;
        let y = dy.signum() * step;
        // Use a common diagonal between the two orthogonal legs. Its native
        // grid endpoints keep both turns at 45 degrees.
        leads.push(vec![from, [to[0] - x, from[1]], [to[0], from[1] + y], to]);
        leads.push(vec![from, [from[0], to[1] - y], [from[0] + x, to[1]], to]);
    }
    leads
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Access {
    Fallback,
    Lengthwise,
    Peripheral,
    Dogbone,
}

impl Access {
    fn status(self) -> BreakoutStatus {
        match self {
            Self::Fallback => BreakoutStatus::Fallback,
            Self::Lengthwise => BreakoutStatus::Lengthwise,
            Self::Peripheral => BreakoutStatus::Peripheral,
            Self::Dogbone => BreakoutStatus::Dogbone,
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "the board, the pad and where it stands"
)]
fn package_sites(
    request: &Request,
    geometry: &Geometry<'_>,
    net: &Net,
    grid: &Grid,
    pad: &str,
    at: Point,
    local: usize,
    hint: Fanout,
) -> Vec<(usize, Access)> {
    match hint {
        Fanout::Peripheral {
            direction: [dx, dy],
        } => {
            let norm = (dx as f64).hypot(dy as f64);
            let direction = [dx as f64 / norm, dy as f64 / norm];
            let outer = geometry.pad_exit_distance(grid.layers[local], pad, at, direction);
            let step = request.grid_nm as f64;
            let reach = outer + step;
            let center = std::array::from_fn(|i| at[i] + (direction[i] * reach).round() as i64);
            grid.nodes_near(center, local)
                .filter(|&node| {
                    let [x, y] = grid.point(node);
                    let delta = [(x - at[0]) as f64, (y - at[1]) as f64];
                    let along = delta[0] * direction[0] + delta[1] * direction[1];
                    let across = delta[0] * direction[1] - delta[1] * direction[0];
                    along > outer && across.abs() <= step * 0.8
                })
                .map(|node| (node, Access::Peripheral))
                .collect()
        }
        Fanout::BgaInterior { offsets } if grid.layers.len() > 1 => {
            let mut nodes: Vec<_> = offsets
                .into_iter()
                .flat_map(|[dx, dy]| {
                    let site = [at[0] + dx, at[1] + dy];
                    let tolerance =
                        (dx as f64).hypot(dy as f64).min(request.grid_nm as f64) / 2.0_f64.sqrt();
                    grid.nodes_near(site, local).filter(move |&node| {
                        let [x, y] = grid.point(node);
                        ((x - site[0]) as f64).hypot((y - site[1]) as f64) <= tolerance
                            && grid.has_via(node)
                            && geometry.off_pad_via(net, [x, y])
                    })
                })
                .collect();
            nodes.sort_unstable();
            nodes.dedup();
            nodes
                .into_iter()
                .map(|node| (node, Access::Dogbone))
                .collect()
        }
        Fanout::BgaInterior { .. } => Vec::new(),
    }
}

/// Ways out of a pad on the points of a finer grid for tracks, when those of the search grid gave none.
#[derive(Clone, Copy)]
enum Finer {
    /// [`long_exits`].
    Long,
    /// From around its middle and its corners.
    Corners,
}

/// How far a track may go straight on from a pad before it turns to the grid.
const LONG_EXIT: i64 = 3_000_000;

/// Ways out of a pad with neighbours so near that only the line through its middle is free, and that is not on the
/// grid: straight on along the fine grid for tracks until the next point of the grid is in reach.
fn long_exits(
    request: &Request,
    geometry: &Geometry<'_>,
    net: &Net,
    grid: &Grid,
    polygon: &[Point],
    at: Point,
    local: usize,
) -> Vec<(usize, Vec<Point>)> {
    let pitch = request.track_pitch();
    let start = [0, 1].map(|axis| {
        let past = at[axis] - request.grid_origin_nm[axis] + pitch[axis] / 2;
        at[axis] + pitch[axis] / 2 - past.rem_euclid(pitch[axis])
    });
    let layer = grid.layers[local];
    let clear = |a: Point, b: Point| geometry.track_clear(net, layer, a, b);
    if !covers(polygon, start) {
        return Vec::new();
    }
    let mut exits = Vec::new();
    for (dx, dy) in DIRECTIONS {
        for step in 0..=LONG_EXIT / request.grid_nm {
            let way = step * request.grid_nm;
            let tip = [
                start[0] + i64::from(dx) * way,
                start[1] + i64::from(dy) * way,
            ];
            if !clear(start, tip) {
                break;
            }
            let reached = exits.len();
            for node in grid.nodes_near(tip, local) {
                for lead in grid_leads(request, tip, grid.point(node)) {
                    let mut points: Vec<Point> = std::iter::once(start).chain(lead).collect();
                    points.dedup();
                    let smooth = points
                        .windows(3)
                        .all(|p| can_follow(heading(p[0], p[1]), heading(p[1], p[2])));
                    let on_grid = points.iter().all(|&point| request.on_grid(point));
                    if grid.edges[node] != 0
                        && smooth
                        && on_grid
                        && points.windows(2).all(|p| clear(p[0], p[1]))
                    {
                        exits.push((node, points));
                    }
                }
            }
            if exits.len() > reached {
                break;
            }
        }
    }
    exits
}

pub fn anchors(
    request: &Request,
    geometry: &Geometry<'_>,
    net: &Net,
    grid: &Grid,
    terminals: &[&Terminal],
) -> Vec<Anchor> {
    let mut anchors = Vec::new();
    let finer = request.track_pitch() != [request.grid_nm; 2];
    for (terminal_index, terminal) in terminals.iter().enumerate() {
        let at = terminal.position();
        if terminal.via_only && !geometry.terminal_via_clear(net, at) {
            continue;
        }
        for (local, &layer) in grid.layers.iter().enumerate() {
            if !terminal.via_only && !terminal.layers.contains(&request.layers[layer]) {
                continue;
            }
            let axis = terminal.breakout_axis.zip(terminal.pad_id.as_deref());
            let mut candidates = Vec::new();
            let fallback_penalty = match terminal.fanout {
                Some(Fanout::BgaInterior { .. }) => 3_000,
                Some(Fanout::Peripheral { .. }) => 6_000,
                None if axis.is_some() => 6_000,
                None => 0,
            };
            let polygons: Vec<_> = terminal
                .pad_id
                .as_deref()
                .filter(|_| !terminal.via_only)
                .into_iter()
                .flat_map(|pad| geometry.pad_polygons(net, layer, pad, at))
                .collect();
            let at_legal = request.on_grid(at)
                && (polygons.is_empty() || polygons.iter().any(|polygon| covers(polygon, at)));
            if at_legal {
                for node in grid.nodes_near(at, local) {
                    for points in grid_leads(request, at, grid.point(node)) {
                        candidates.push((node, points, Access::Fallback, fallback_penalty));
                    }
                }
            }
            if let Some(([dx, dy], pad)) = axis
                .filter(|(axis, _)| is_segment([0, 0], *axis))
                .filter(|_| terminal.fanout.is_none() && at_legal && !polygons.is_empty())
            {
                let norm = (dx as f64).hypot(dy as f64);
                for sign in [-1.0, 1.0] {
                    let direction = [sign * dx as f64 / norm, sign * dy as f64 / norm];
                    let outer = geometry.pad_exit_distance(layer, pad, at, direction);
                    let distance = outer + (net.width_nm.max(request.grid_nm) as f64 / 2.0);
                    let nearby = [
                        at[0] + (direction[0] * distance).round() as i64,
                        at[1] + (direction[1] * distance).round() as i64,
                    ];
                    for node in grid.nodes_near(nearby, local) {
                        let tip = grid.point(node);
                        let delta = [tip[0] - at[0], tip[1] - at[1]];
                        if !is_segment(at, tip)
                            || delta.map(i64::signum)
                                != [sign as i64 * dx.signum(), sign as i64 * dy.signum()]
                            || ((delta[0] as f64).hypot(delta[1] as f64)) <= outer
                        {
                            continue;
                        }
                        candidates.push((node, vec![at, tip], Access::Lengthwise, 0));
                    }
                }
            }
            if let Some((hint, pad)) = terminal.fanout.zip(terminal.pad_id.as_deref()) {
                for (node, access) in
                    package_sites(request, geometry, net, grid, pad, at, local, hint)
                {
                    let tip = grid.point(node);
                    if at_legal && at != tip {
                        for points in grid_leads(request, at, tip) {
                            candidates.push((node, points, access, 0));
                        }
                    }
                    for polygon in &polygons {
                        for contact in pad_contacts(request, at, tip, polygon) {
                            if contact != tip
                                && (request.on_grid(contact)
                                    || !geometry.track_ends_at(layer, contact))
                            {
                                candidates.push((node, vec![contact, tip], access, 1_000));
                            }
                        }
                    }
                }
            }
            let contact_leads = |vertices: Vec<Point>, polygon: &[Point]| {
                let mut candidates = Vec::new();
                for vertex in vertices {
                    let contacts = pad_contacts(request, at, vertex, polygon);
                    if contacts.is_empty() {
                        continue;
                    }
                    for node in grid.nodes_near(vertex, local) {
                        let tip = grid.point(node);
                        // Contacts already on the search lattice can start there.
                        if tip != vertex
                            && vertex.into_iter().zip(request.grid_origin_nm).all(
                                |(coord, origin)| (coord - origin).rem_euclid(request.grid_nm) == 0,
                            )
                        {
                            continue;
                        }
                        for lead in grid_leads(request, vertex, tip) {
                            for &contact in &contacts {
                                let off_grid = contact != vertex;
                                if off_grid && geometry.track_ends_at(layer, contact) {
                                    continue;
                                }
                                let mut points = lead.clone();
                                if off_grid {
                                    points.insert(0, contact);
                                }
                                let penalty = if off_grid {
                                    8_000
                                } else if vertex == at {
                                    0
                                } else {
                                    1_000
                                };
                                candidates.push((
                                    node,
                                    points,
                                    Access::Fallback,
                                    fallback_penalty + penalty,
                                ));
                            }
                        }
                    }
                }
                candidates
            };
            for &polygon in &polygons {
                let nodes: HashSet<_> = std::iter::once(at)
                    .chain(polygon.iter().copied())
                    .flat_map(|point| grid.nodes_near(point, local))
                    .collect();
                let mut nodes: Vec<_> = nodes.into_iter().collect();
                nodes.sort_unstable();
                let vertices = nodes.into_iter().map(|node| grid.point(node)).collect();
                candidates.extend(contact_leads(vertices, polygon));
            }
            let found = anchors.len();
            for next in [Some(Finer::Long), Some(Finer::Corners), None] {
                for (node, points, access, penalty) in std::mem::take(&mut candidates) {
                    let corner_directions = geometry.corner_directions(net, layer, points[0]);
                    if let (Access::Peripheral, Some(Fanout::Peripheral { direction })) =
                        (access, terminal.fanout)
                    {
                        let [x, y] = direction.map(|n| n as f64);
                        let dx = (points[1][0] - points[0][0]) as f64;
                        let dy = (points[1][1] - points[0][1]) as f64;
                        if dx * x + dy * y < (dx * y - dy * x).abs() {
                            continue;
                        }
                    }
                    if points.iter().skip(1).any(|&point| !request.on_grid(point))
                        || !legal_corner_departure(&corner_directions, &points)
                        || !points
                            .windows(3)
                            .all(|p| can_follow(heading(p[0], p[1]), heading(p[1], p[2])))
                        || !points.windows(2).all(|p| {
                            is_segment(p[0], p[1]) && geometry.track_clear(net, layer, p[0], p[1])
                        })
                        || (points.len() == 1
                            && grid.edges[node] == 0
                            && !geometry.track_clear(net, layer, points[0], points[0]))
                    {
                        continue;
                    }
                    let cost = points
                        .windows(2)
                        .map(|p| {
                            let dx = p[1][0].abs_diff(p[0][0]) as f64;
                            let dy = p[1][1].abs_diff(p[0][1]) as f64;
                            (dx.hypot(dy) * 1000.0 / grid.lead_pitch as f64).ceil() as u32
                        })
                        .sum::<u32>()
                        + if terminal.via_only { grid.via_price } else { 0 }
                        // A penalty is a detour in steps of the fine grid.
                        + (i64::from(penalty) * request.grid_nm / grid.lead_pitch) as u32;
                    let heading = if points.len() == 1 {
                        NO_HEADING
                    } else {
                        heading(points[points.len() - 2], points[points.len() - 1])
                    };
                    let breakout = terminal
                        .pad_id
                        .as_ref()
                        .filter(|_| axis.is_some() || terminal.fanout.is_some())
                        .map(|pad| (pad.clone(), access.status()));
                    let anchor = Anchor {
                        terminal_index,
                        node,
                        heading,
                        points,
                        cost,
                        via_at: terminal.via_only.then_some(at),
                        breakout,
                        lead_layer: None,
                    };
                    if access == Access::Dogbone {
                        grid.successors(node * HEADINGS + heading, |state, transition_cost| {
                            let to = state / HEADINGS;
                            if grid.xyz(to).2 != local && grid.has_via(to) {
                                anchors.push(Anchor {
                                    node: to,
                                    heading: NO_HEADING,
                                    cost: cost + transition_cost,
                                    via_at: Some(grid.point(node)),
                                    lead_layer: Some(local),
                                    ..anchor.clone()
                                });
                            }
                        });
                    } else {
                        anchors.push(anchor);
                    }
                }
                let Some(next) = next.filter(|_| anchors.len() == found && finer) else {
                    break;
                };
                for &polygon in &polygons {
                    match next {
                        Finer::Long => {
                            let exits =
                                long_exits(request, geometry, net, grid, polygon, at, local);
                            candidates.extend(exits.into_iter().map(|(node, points)| {
                                (node, points, Access::Fallback, fallback_penalty + 1_000)
                            }));
                        }
                        Finer::Corners => {
                            let vertices = pad_vertices(request, at, polygon);
                            candidates.extend(contact_leads(vertices, polygon));
                        }
                    }
                }
            }
        }
    }
    anchors
}
