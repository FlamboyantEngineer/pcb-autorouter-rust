//! Grid directions, costs and heap ordering adapted from `KiCadRoutingTools`.

use std::cmp::Ordering;

use crate::protocol::Point;

pub fn is_segment(a: Point, b: Point) -> bool {
    let dx = a[0].abs_diff(b[0]);
    let dy = a[1].abs_diff(b[1]);
    a != b && (dx == 0 || dy == 0 || dx == dy)
}

// Clockwise in 45-degree increments in screen coordinates.
pub const DIRECTIONS: [(i32, i32); 8] = [
    (1, 0),
    (1, -1),
    (0, -1),
    (-1, -1),
    (-1, 0),
    (-1, 1),
    (0, 1),
    (1, 1),
];

pub const ORTHO_COST: u32 = 1000;
pub const DIAG_COST: u32 = 1414;
pub const DEFAULT_TURN_COST: u32 = 1000;
pub const VIA_COST: u32 = 6000;
pub const NO_HEADING: usize = 8;
pub const HEADINGS: usize = 9;
pub const INF: u32 = 0x3fff_ffff;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct OpenEntry {
    pub f_score: u32,
    pub g_score: u32,
    pub state: usize,
    pub counter: usize,
}

impl Ord for OpenEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .cmp(&self.f_score)
            .then_with(|| other.counter.cmp(&self.counter))
    }
}

impl PartialOrd for OpenEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub fn heuristic(dx: u32, dy: u32, same_layer: bool) -> u32 {
    let diagonal = dx.min(dy);
    let straight = dx.abs_diff(dy);
    let via = if same_layer { 0 } else { VIA_COST };
    diagonal * DIAG_COST + straight * ORTHO_COST + via
}

pub fn step_cost(previous: usize, direction: usize) -> Option<u32> {
    let base = if direction.is_multiple_of(2) {
        ORTHO_COST
    } else {
        DIAG_COST
    };
    if previous == NO_HEADING || previous == direction {
        Some(base)
    } else if (previous + 1) % 8 == direction || (direction + 1) % 8 == previous {
        Some(base + DEFAULT_TURN_COST / 2)
    } else {
        None
    }
}
