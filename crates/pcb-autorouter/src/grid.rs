use crate::geometry::{Bounds, Geometry};
use crate::octilinear::{DIRECTIONS, HEADINGS, NO_HEADING, VIA_COST, step_cost};
use crate::protocol::{Net, Point, Request};

const VIA_OUT: u32 = 1 << 8;
const VIA_IN: u32 = 1 << 9;
const MAX_NODES: usize = 180_000;

pub(crate) fn grid_extent(
    board: Bounds,
    window: Bounds,
    pitch: i64,
    grid_origin: Point,
) -> Option<(Point, usize, usize)> {
    let origin = [
        grid_origin[0] + ceil_grid(window.min[0].max(board.min[0]) - grid_origin[0], pitch),
        grid_origin[1] + ceil_grid(window.min[1].max(board.min[1]) - grid_origin[1], pitch),
    ];
    let maximum = [
        window.max[0].min(board.max[0]),
        window.max[1].min(board.max[1]),
    ];
    if origin[0] > maximum[0] || origin[1] > maximum[1] {
        return None;
    }
    let width = ((maximum[0] - origin[0]) / pitch + 1) as usize;
    let height = ((maximum[1] - origin[1]) / pitch + 1) as usize;
    Some((origin, width, height))
}

pub struct Grid {
    pub width: usize,
    pub height: usize,
    pub layers: Vec<usize>,
    pub edges: Vec<u32>,
    // Optional CPU cost fields change preference without changing legality.
    entry_costs: Vec<u32>,
    via_costs: Vec<u32>,
    origin: Point,
    pitch: i64,
    static_key: Option<StaticGridKey>,
}

#[derive(PartialEq, Eq)]
struct StaticGridKey {
    geometry: usize,
    revision: usize,
    net: String,
    rules: [i64; 4],
}

#[derive(Default)]
pub(crate) struct GridReuse {
    pub tracks: usize,
    pub vias: usize,
}

impl Grid {
    pub fn window_nodes(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: usize,
        grid_origin: Point,
    ) -> Option<usize> {
        let (_, width, height) = grid_extent(board, window, pitch, grid_origin)?;
        let nodes = width.checked_mul(height)?.checked_mul(layers)?;
        (nodes <= MAX_NODES).then_some(nodes)
    }

    pub fn build(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: &[usize],
        geometry: &Geometry<'_>,
        net: &Net,
    ) -> Option<Self> {
        Self::prepare::<false>(board, window, pitch, layers, geometry, net, None)
            .map(|(grid, _)| grid)
    }

    /// Reuse edges from a grid built for the same net on the same unchanged
    /// geometry. Window boundaries can change; only wholly overlapping edges
    /// carry a previously computed clearance result.
    pub(crate) fn build_reusing(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: &[usize],
        geometry: &Geometry<'_>,
        net: &Net,
        previous: Option<&Self>,
    ) -> Option<(Self, GridReuse)> {
        Self::prepare::<true>(board, window, pitch, layers, geometry, net, previous)
    }

    fn prepare<const REUSE: bool>(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: &[usize],
        geometry: &Geometry<'_>,
        net: &Net,
        previous: Option<&Self>,
    ) -> Option<(Self, GridReuse)> {
        let (origin, width, height) = grid_extent(board, window, pitch, geometry.grid_origin())?;
        let cells = width.checked_mul(height)?.checked_mul(layers.len())?;
        if cells > MAX_NODES {
            return None;
        }
        let static_key = REUSE.then(|| StaticGridKey {
            geometry: std::ptr::from_ref(geometry) as usize,
            revision: geometry.legality_revision(),
            net: net.name.clone(),
            rules: [
                net.width_nm,
                net.clearance_nm,
                net.via_diameter_nm,
                net.via_drill_nm,
            ],
        });
        let previous = previous.filter(|cached| {
            REUSE
                && cached.static_key == static_key
                && cached.pitch == pitch
                && cached.layers == layers
        });
        let mut grid = Self {
            width,
            height,
            layers: layers.to_vec(),
            edges: vec![0; cells],
            entry_costs: Vec::new(),
            via_costs: Vec::new(),
            origin,
            pitch,
            static_key,
        };
        let offset = previous.map_or([0, 0], |cached| {
            [
                (origin[0] - cached.origin[0]) / pitch,
                (origin[1] - cached.origin[1]) / pitch,
            ]
        });
        let mut reused = GridReuse::default();
        let extent = Bounds::between(origin, grid.point_xy(width - 1, height - 1));
        let board_clear = geometry.board_window_clear(net, extent, layers.len() > 1);
        for y in 0..height {
            for x in 0..width {
                let at = grid.point_xy(x, y);
                let old_x = x as i64 + offset[0];
                let old_y = y as i64 + offset[1];
                let overlap = previous.and_then(|cached| {
                    cached
                        .node_if_in_grid(old_x, old_y, 0)
                        .map(|node| (cached, node))
                });
                let can_via = layers.len() > 1
                    && match overlap {
                        Some((cached, node)) => {
                            reused.vias += 1;
                            cached.has_via(node)
                        }
                        None => {
                            geometry.routing_via_at(net, at)
                                && geometry.grid_via_clear(net, at, board_clear)
                        }
                    };
                for (local, &layer) in layers.iter().enumerate() {
                    let from = grid.node(x, y, local);
                    if can_via {
                        grid.edges[from] |= VIA_OUT | VIA_IN;
                    }
                    // Each undirected planar edge only needs one clearance check.
                    for (direction, &(dx, dy)) in DIRECTIONS[..4].iter().enumerate() {
                        let Some(to) = grid.node_if_in_grid(
                            x as i64 + i64::from(dx),
                            y as i64 + i64::from(dy),
                            local,
                        ) else {
                            continue;
                        };
                        let clear = match overlap {
                            Some((cached, node))
                                if cached
                                    .node_if_in_grid(
                                        old_x + i64::from(dx),
                                        old_y + i64::from(dy),
                                        local,
                                    )
                                    .is_some() =>
                            {
                                reused.tracks += 1;
                                cached.edges[node + local * cached.plane()] & (1 << direction) != 0
                            }
                            _ => {
                                let next =
                                    [at[0] + i64::from(dx) * pitch, at[1] + i64::from(dy) * pitch];
                                geometry.grid_track_clear(net, layer, at, next, board_clear)
                            }
                        };
                        if clear {
                            grid.edges[from] |= 1 << direction;
                            grid.edges[to] |= 1 << ((direction + 4) % 8);
                        }
                    }
                }
            }
        }
        Some((grid, reused))
    }

    pub fn plane(&self) -> usize {
        self.width * self.height
    }

    pub(crate) fn price_entries(&mut self, cost: impl Fn(&Self, usize) -> u32) {
        let prices: Vec<_> = (0..self.edges.len()).map(|node| cost(self, node)).collect();
        if self.entry_costs.is_empty() {
            self.entry_costs = prices;
        } else {
            for (existing, price) in self.entry_costs.iter_mut().zip(prices) {
                *existing += price;
            }
        }
    }

    fn entry_cost(&self, node: usize) -> u32 {
        self.entry_costs.get(node).copied().unwrap_or_default()
    }

    fn via_cost(&self, node: usize) -> u32 {
        if self.via_costs.is_empty() {
            0
        } else {
            self.via_costs[node % self.plane()]
        }
    }

    pub(crate) fn price_refill_risks(&mut self, request: &Request, net: &Net) -> bool {
        if request.refill_risks.is_empty() {
            return false;
        }
        let track_margin = (net.width_nm + self.pitch + 1) / 2;
        let via_margin = (net.via_diameter_nm + 1) / 2;
        let extent = Bounds::between(self.origin, self.point_xy(self.width - 1, self.height - 1))
            .grow(track_margin.max(via_margin));
        let risks: Vec<_> = request
            .refill_risks
            .iter()
            .filter_map(|risk| {
                let [xmin, ymin, xmax, ymax] = risk.bounds;
                let bounds = Bounds::between([xmin, ymin], [xmax, ymax]);
                let layer = request
                    .layers
                    .iter()
                    .position(|layer| *layer == risk.layer)?;
                (extent.intersects(bounds)
                    && (risk.nets.is_empty() || risk.nets.contains(&net.name)))
                .then_some((
                    layer,
                    bounds.grow(track_margin),
                    bounds.grow(via_margin),
                    risk.penalty,
                ))
            })
            .collect();
        if risks.is_empty() {
            return false;
        }
        self.price_entries(|grid, node| {
            let point = grid.point(node);
            let layer = grid.layers[grid.xyz(node).2];
            risks
                .iter()
                .filter(|(risk_layer, area, _, _)| *risk_layer == layer && area.contains(point))
                .map(|risk| risk.3)
                .sum::<u32>()
                .min(16_000)
        });
        if self.layers.len() > 1 {
            self.via_costs = (0..self.plane())
                .map(|node| {
                    let point = self.point(node);
                    risks
                        .iter()
                        .filter(|(_, _, area, _)| area.contains(point))
                        .map(|risk| risk.3)
                        .sum::<u32>()
                        .min(16_000)
                })
                .collect();
        }
        true
    }

    pub(crate) fn transition(&self, node: usize, direction: usize) -> Option<usize> {
        self.step(node, direction)
    }

    pub(crate) fn has_via(&self, node: usize) -> bool {
        self.edges[node] & VIA_OUT != 0
    }

    /// A local uplink can switch from layer zero to layer one exactly once.
    pub fn limit_to_forward_via(&mut self) {
        assert_eq!(self.layers.len(), 2);
        self.static_key = None;
        let plane = self.plane();
        let (from, to) = self.edges.split_at_mut(plane);
        for edge in from {
            *edge &= !VIA_IN;
        }
        for edge in to {
            *edge &= !VIA_OUT;
        }
    }

    pub fn node(&self, x: usize, y: usize, layer: usize) -> usize {
        layer * self.plane() + y * self.width + x
    }

    pub fn xyz(&self, node: usize) -> (usize, usize, usize) {
        let in_plane = node % self.plane();
        (
            in_plane % self.width,
            in_plane / self.width,
            node / self.plane(),
        )
    }

    pub fn point(&self, node: usize) -> Point {
        let (x, y, _) = self.xyz(node);
        self.point_xy(x, y)
    }

    fn point_xy(&self, x: usize, y: usize) -> Point {
        [
            self.origin[0] + x as i64 * self.pitch,
            self.origin[1] + y as i64 * self.pitch,
        ]
    }

    pub fn nearest_xy(&self, point: Point) -> (i64, i64) {
        (
            (point[0] - self.origin[0] + self.pitch / 2).div_euclid(self.pitch),
            (point[1] - self.origin[1] + self.pitch / 2).div_euclid(self.pitch),
        )
    }

    pub fn nodes_near(&self, point: Point, layer: usize) -> impl Iterator<Item = usize> + '_ {
        let (x, y) = self.nearest_xy(point);
        (-1..=1).flat_map(move |dx| {
            (-1..=1).filter_map(move |dy| self.node_if_in_grid(x + dx, y + dy, layer))
        })
    }

    pub fn node_if_in_grid(&self, x: i64, y: i64, layer: usize) -> Option<usize> {
        if x >= 0 && y >= 0 && x < self.width as i64 && y < self.height as i64 {
            Some(self.node(x as usize, y as usize, layer))
        } else {
            None
        }
    }

    fn step(&self, node: usize, direction: usize) -> Option<usize> {
        let (x, y, layer) = self.xyz(node);
        let (dx, dy) = DIRECTIONS[direction];
        self.node_if_in_grid(x as i64 + i64::from(dx), y as i64 + i64::from(dy), layer)
    }

    /// The node across a planar edge bit, which is only set for in-grid neighbors.
    /// Index arithmetic avoids the divisions in `step` on the search hot path.
    fn neighbor(&self, node: usize, direction: usize) -> usize {
        let (dx, dy) = DIRECTIONS[direction];
        let next = node.wrapping_add_signed(dx as isize + dy as isize * self.width as isize);
        debug_assert_eq!(Some(next), self.step(node, direction));
        next
    }

    pub fn successors(&self, state: usize, mut visit: impl FnMut(usize, u32)) {
        let node = state / HEADINGS;
        let heading = state % HEADINGS;
        let edge = self.edges[node];
        for direction in 0..8 {
            if edge & (1 << direction) != 0
                && let Some(cost) = step_cost(heading, direction)
            {
                let next = self.neighbor(node, direction);
                visit(next * HEADINGS + direction, cost + self.entry_cost(next));
            }
        }
        if edge & VIA_OUT != 0 {
            let plane = self.plane();
            for to in 0..self.layers.len() {
                let next = to * plane + node % plane;
                if to != node / plane && self.edges[next] & VIA_IN != 0 {
                    visit(
                        next * HEADINGS + NO_HEADING,
                        VIA_COST + self.entry_cost(next) + self.via_cost(next),
                    );
                }
            }
        }
    }

    pub fn predecessors(&self, state: usize, mut visit: impl FnMut(usize, u32)) {
        let node = state / HEADINGS;
        let heading = state % HEADINGS;
        let edge = self.edges[node];
        if heading == NO_HEADING {
            if edge & VIA_IN != 0 {
                let plane = self.plane();
                for from in 0..self.layers.len() {
                    let previous_node = from * plane + node % plane;
                    if from != node / plane && self.edges[previous_node] & VIA_OUT != 0 {
                        let previous = previous_node * HEADINGS;
                        for direction in 0..HEADINGS {
                            visit(
                                previous + direction,
                                VIA_COST + self.entry_cost(node) + self.via_cost(node),
                            );
                        }
                    }
                }
            }
        } else {
            let opposite = (heading + 4) % 8;
            if edge & (1 << opposite) != 0 {
                let previous = self.step(node, opposite).expect("validated edge") * HEADINGS;
                for direction in 0..HEADINGS {
                    if let Some(cost) = step_cost(direction, heading) {
                        visit(previous + direction, cost + self.entry_cost(node));
                    }
                }
            }
        }
    }
}

fn ceil_grid(coordinate: i64, pitch: i64) -> i64 {
    -(-coordinate).div_euclid(pitch) * pitch
}
