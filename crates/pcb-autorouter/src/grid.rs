use crate::geometry::{Bounds, Geometry};
use crate::octilinear::{DIRECTIONS, HEADINGS, NO_HEADING, step_cost};
use crate::protocol::{Costs, Net, Point, Request};

const VIA_OUT: u32 = 1 << 8;
const VIA_IN: u32 = 1 << 9;
pub(crate) const MAX_NODES: usize = 180_000;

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
    pub(crate) via_price: u32,
    turn_price: u32,
    origin: Point,
    pitch: i64,
    /// The length that costs a step in the ways out of the pads.
    pub(crate) lead_pitch: i64,
    static_key: Option<StaticGridKey>,
}

#[derive(PartialEq, Eq)]
struct StaticGridKey {
    geometry: usize,
    revision: usize,
    net: String,
    rules: [i64; 5],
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
        Self::nodes_up_to(board, window, pitch, layers, grid_origin, MAX_NODES)
    }

    /// The nodes of a window. `None`: more than `limit`.
    pub(crate) fn nodes_up_to(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: usize,
        grid_origin: Point,
        limit: usize,
    ) -> Option<usize> {
        let (_, width, height) = grid_extent(board, window, pitch, grid_origin)?;
        let nodes = width.checked_mul(height)?.checked_mul(layers)?;
        (nodes <= limit).then_some(nodes)
    }

    pub fn build(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: &[usize],
        geometry: &Geometry<'_>,
        net: &Net,
    ) -> Option<Self> {
        Self::prepare::<false>(
            board,
            window,
            pitch,
            layers,
            geometry,
            geometry.track_rules(net),
            None,
            MAX_NODES,
        )
        .map(|(grid, _)| grid)
    }

    /// [`build`](Self::build) with another limit for the number of nodes.
    pub(crate) fn build_large(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: &[usize],
        geometry: &Geometry<'_>,
        rules: (&Net, i64),
        limit: usize,
    ) -> Option<Self> {
        Self::prepare::<false>(board, window, pitch, layers, geometry, rules, None, limit)
            .map(|(grid, _)| grid)
    }

    /// A part of `whole`, a grid of the board for a net that owns no copper. The places with copper of a net are as
    /// closed as for any other until [`check_own`](Self::check_own) or [`apply`](Self::apply) opens them.
    pub(crate) fn cut(
        whole: &Self,
        window: Bounds,
        layers: &[usize],
        limit: usize,
    ) -> Option<Self> {
        let pitch = whole.pitch;
        let (origin, width, height) = grid_extent(whole.extent(), window, pitch, whole.origin)?;
        let cells = width.checked_mul(height)?.checked_mul(layers.len())?;
        if cells > limit {
            return None;
        }
        let mut grid = Self {
            width,
            height,
            layers: layers.to_vec(),
            edges: Vec::with_capacity(cells),
            entry_costs: Vec::new(),
            via_costs: Vec::new(),
            via_price: whole.via_price,
            turn_price: whole.turn_price,
            origin,
            pitch,
            lead_pitch: pitch,
            static_key: None,
        };
        let [left, top] = [0, 1].map(|axis| ((origin[axis] - whole.origin[axis]) / pitch) as usize);
        // Steps out of the window.
        let toward = |wanted: fn((i32, i32)) -> bool| {
            let bits = DIRECTIONS.iter().enumerate();
            bits.filter(|(_, step)| wanted(**step))
                .fold(0_u32, |mask, (bit, _)| mask | 1 << bit)
        };
        let (west, east) = (toward(|(x, _)| x < 0), toward(|(x, _)| x > 0));
        let (north, south) = (toward(|(_, y)| y < 0), toward(|(_, y)| y > 0));
        let vias = if layers.len() > 1 {
            u32::MAX
        } else {
            !(VIA_OUT | VIA_IN)
        };
        for layer in layers {
            let source = whole.layers.iter().position(|own| own == layer)?;
            for y in 0..height {
                let from = whole.node(left, top + y, source);
                let row = grid.edges.len();
                grid.edges
                    .extend_from_slice(&whole.edges[from..from + width]);
                let mut out = !vias;
                if y == 0 {
                    out |= north;
                }
                if y + 1 == height {
                    out |= south;
                }
                if out != 0 {
                    grid.edges[row..].iter_mut().for_each(|edge| *edge &= !out);
                }
                grid.edges[row] &= !west;
                grid.edges[row + width - 1] &= !east;
            }
        }
        Some(grid)
    }

    /// Checks again what touches `own`: the places with copper of this net, with the distance that other nets keep
    /// from it.
    pub(crate) fn check_own(&mut self, geometry: &Geometry<'_>, net: &Net, own: &[Bounds]) {
        let (pitch, origin, width, height) = (self.pitch, self.origin, self.width, self.height);
        let extent = self.extent();
        let board_clear = geometry.board_window_clear(net, extent, self.layers.len() > 1);
        let rules = geometry.track_rules(net);
        let mut seen = vec![false; self.plane()];
        for place in own.iter().filter(|place| place.intersects(extent)) {
            let place = place.grow(pitch);
            let steps = |axis: usize, count: usize| {
                let step = |at: i64| (at - origin[axis]).div_euclid(pitch);
                let last = step(place.max[axis]).min(count as i64 - 1);
                step(place.min[axis]).max(0)..=last
            };
            for y in steps(1, height) {
                for x in steps(0, width) {
                    let (x, y) = (x as usize, y as usize);
                    if !std::mem::replace(&mut seen[y * width + x], true) {
                        self.check(x, y, geometry, rules, board_clear);
                    }
                }
            }
        }
    }

    /// The nodes that differ from those of `other`, a grid of the same size, as they are here.
    pub(crate) fn changes(&self, other: &Self) -> Vec<(u32, u32)> {
        let pairs = self.edges.iter().zip(&other.edges).enumerate();
        pairs
            .filter(|(_, (own, old))| own != old)
            .map(|(node, (own, _))| (node as u32, *own))
            .collect()
    }

    /// Puts [`changes`](Self::changes) into a grid like the one they were compared with.
    pub(crate) fn apply(&mut self, changes: &[(u32, u32)]) {
        for &(node, edges) in changes {
            self.edges[node as usize] = edges;
        }
    }

    /// Finds out again where one can go from a node, and by a via.
    fn check(
        &mut self,
        x: usize,
        y: usize,
        geometry: &Geometry<'_>,
        rules: (&Net, i64),
        board_clear: bool,
    ) {
        let (net, _) = rules;
        let at = self.point_xy(x, y);
        let can_via = self.layers.len() > 1
            && geometry.takes_vias(net)
            && geometry.routing_via_at(net, at)
            && geometry.grid_via_clear(net, at, board_clear);
        for local in 0..self.layers.len() {
            let from = self.node(x, y, local);
            self.edges[from] &= !(VIA_OUT | VIA_IN);
            if can_via {
                self.edges[from] |= VIA_OUT | VIA_IN;
            }
            for (direction, &(dx, dy)) in DIRECTIONS[..4].iter().enumerate() {
                let (next_x, next_y) = (x as i64 + i64::from(dx), y as i64 + i64::from(dy));
                let Some(to) = self.node_if_in_grid(next_x, next_y, local) else {
                    continue;
                };
                let next = self.point_xy(next_x as usize, next_y as usize);
                let bits = [(from, direction), (to, (direction + 4) % 8)];
                let clear =
                    geometry.grid_track_clear(rules, self.layers[local], at, next, board_clear);
                for (node, bit) in bits {
                    self.edges[node] &= !(1 << bit);
                    self.edges[node] |= u32::from(clear) << bit;
                }
            }
        }
    }

    /// Adds a grid whose first node is `left` columns and `top` rows into this one.
    pub(crate) fn add_tile(&mut self, tile: &Self, [left, top]: [usize; 2]) {
        for layer in 0..self.layers.len() {
            for y in 0..tile.height {
                let from = tile.node(0, y, layer);
                let to = self.node(left, top + y, layer);
                for (own, more) in self.edges[to..to + tile.width]
                    .iter_mut()
                    .zip(&tile.edges[from..from + tile.width])
                {
                    *own |= more;
                }
            }
        }
    }

    /// A grid of this size without any way through.
    pub(crate) fn closed(
        board: Bounds,
        pitch: i64,
        layers: &[usize],
        grid_origin: Point,
        costs: &Costs,
        limit: usize,
    ) -> Option<Self> {
        let (origin, width, height) = grid_extent(board, board, pitch, grid_origin)?;
        let cells = width.checked_mul(height)?.checked_mul(layers.len())?;
        (cells <= limit).then(|| Self {
            width,
            height,
            layers: layers.to_vec(),
            edges: vec![0; cells],
            entry_costs: Vec::new(),
            via_costs: Vec::new(),
            via_price: costs.via,
            turn_price: costs.turn,
            origin,
            pitch,
            lead_pitch: pitch,
            static_key: None,
        })
    }

    /// The same grid with more to pay on entering a node and on placing a via.
    pub(crate) fn priced(&self, entry: &[u32], vias: &[u32]) -> Self {
        let sum = |own: &[u32], more: &[u32]| {
            let own = own.iter().copied().chain(std::iter::repeat(0));
            more.iter().zip(own).map(|(more, own)| more + own).collect()
        };
        Self {
            width: self.width,
            height: self.height,
            layers: self.layers.clone(),
            edges: self.edges.clone(),
            entry_costs: sum(&self.entry_costs, entry),
            via_costs: sum(&self.via_costs, vias),
            via_price: self.via_price,
            turn_price: self.turn_price,
            origin: self.origin,
            pitch: self.pitch,
            lead_pitch: self.lead_pitch,
            static_key: None,
        }
    }

    pub(crate) fn extent(&self) -> Bounds {
        Bounds::between(self.origin, self.point_xy(self.width - 1, self.height - 1))
    }

    /// Calls `visit` for the nodes of a plane that are nearer than `reach` to a line.
    pub(crate) fn visit_near(&self, a: Point, b: Point, reach: i64, mut visit: impl FnMut(usize)) {
        self.visit_apart(a, b, reach, |node, _| visit(node));
    }

    /// The same, with the square of the distance of each node.
    pub(crate) fn visit_apart(
        &self,
        a: Point,
        b: Point,
        reach: i64,
        mut visit: impl FnMut(usize, f64),
    ) {
        let (low, high) = if a[1] <= b[1] { (a, b) } else { (b, a) };
        let clamp = |value: i64, count: usize| value.clamp(0, count as i64);
        let first = clamp(
            (low[1] - reach - self.origin[1]).div_euclid(self.pitch),
            self.height,
        );
        let last = clamp(
            (high[1] + reach - self.origin[1]).div_euclid(self.pitch) + 1,
            self.height,
        );
        let squared = (reach as f64).powi(2);
        let [dx, dy] = [(high[0] - low[0]) as f64, (high[1] - low[1]) as f64];
        for y in first..last {
            let at = self.origin[1] + y * self.pitch;
            // The part of the line that is near enough to this row.
            let (from, to) = if dy == 0.0 {
                (low[0], high[0])
            } else {
                let x = |y: i64| {
                    let part = ((y - low[1]) as f64 / dy).clamp(0.0, 1.0);
                    low[0] + (dx * part).round() as i64
                };
                (x(at - reach), x(at + reach))
            };
            let start = clamp(
                (from.min(to) - reach - self.origin[0]).div_euclid(self.pitch),
                self.width,
            );
            let end = clamp(
                (from.max(to) + reach - self.origin[0]).div_euclid(self.pitch) + 1,
                self.width,
            );
            for x in start..end {
                let [px, py] = self.point_xy(x as usize, y as usize);
                let [ux, uy] = [(px - low[0]) as f64, (py - low[1]) as f64];
                let length = dx * dx + dy * dy;
                let part = if length == 0.0 {
                    0.0
                } else {
                    ((ux * dx + uy * dy) / length).clamp(0.0, 1.0)
                };
                let distance = (ux - part * dx).powi(2) + (uy - part * dy).powi(2);
                if distance < squared {
                    visit(self.node(x as usize, y as usize, 0), distance);
                }
            }
        }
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
        Self::prepare::<true>(
            board,
            window,
            pitch,
            layers,
            geometry,
            geometry.track_rules(net),
            previous,
            MAX_NODES,
        )
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the window, the rules and the grid to reuse"
    )]
    fn prepare<const REUSE: bool>(
        board: Bounds,
        window: Bounds,
        pitch: i64,
        layers: &[usize],
        geometry: &Geometry<'_>,
        rules: (&Net, i64),
        previous: Option<&Self>,
        limit: usize,
    ) -> Option<(Self, GridReuse)> {
        let (net, track_spacing) = rules;
        let (origin, width, height) = grid_extent(board, window, pitch, geometry.grid_origin())?;
        let cells = width.checked_mul(height)?.checked_mul(layers.len())?;
        if cells > limit {
            return None;
        }
        let static_key = REUSE.then(|| StaticGridKey {
            geometry: std::ptr::from_ref(geometry) as usize,
            revision: geometry.legality_revision(),
            net: net.name.clone(),
            rules: [
                net.width_nm,
                net.clearance_nm,
                track_spacing,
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
            via_price: geometry.costs().via,
            turn_price: geometry.costs().turn,
            origin,
            pitch,
            lead_pitch: pitch,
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
        let takes_vias = layers.len() > 1 && geometry.takes_vias(net);
        let board_clear = geometry.board_window_clear(net, extent, takes_vias);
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
                let can_via = takes_vias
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
                                geometry.grid_track_clear(rules, layer, at, next, board_clear)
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
        let prices = (0..self.edges.len()).map(|node| cost(self, node));
        self.add_prices(prices.collect());
    }

    /// Adds a price for each node. An empty list has none.
    pub(crate) fn add_prices(&mut self, prices: Vec<u32>) {
        if self.entry_costs.is_empty() {
            self.entry_costs = prices;
        } else {
            for (existing, price) in self.entry_costs.iter_mut().zip(prices) {
                *existing += price;
            }
        }
    }

    /// Adds what a step on each layer costs more.
    pub(crate) fn price_layers(&mut self, request: &Request) {
        let prices = &request.costs.layers;
        let prices: Vec<u32> = (self.layers.iter())
            .map(|&layer| prices.get(&request.layers[layer]).copied().unwrap_or(0))
            .collect();
        if prices.iter().any(|&price| price > 0) {
            self.price_entries(|grid, node| prices[grid.xyz(node).2]);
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

    pub(crate) fn pitch(&self) -> i64 {
        self.pitch
    }

    /// Takes away the via places that `blocked` names.
    pub(crate) fn block_vias(&mut self, blocked: impl Fn(Point) -> bool) {
        self.static_key = None;
        let plane = self.plane();
        for node in 0..plane {
            if self.has_via(node) && blocked(self.point(node)) {
                for layer in 0..self.layers.len() {
                    self.edges[layer * plane + node] &= !(VIA_OUT | VIA_IN);
                }
            }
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
                && let Some(cost) = step_cost(heading, direction, self.turn_price)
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
                        self.via_price + self.entry_cost(next) + self.via_cost(next),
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
                                self.via_price + self.entry_cost(node) + self.via_cost(node),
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
                    if let Some(cost) = step_cost(direction, heading, self.turn_price) {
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
