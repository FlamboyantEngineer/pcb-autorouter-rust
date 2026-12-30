//! Pin centre measurements independent of a board or routing grid.

use std::f64::consts::SQRT_2;

use serde::{Deserialize, Serialize};

use crate::{Point, Terminal};

/// Planar distances between pin centres, in nanometres. The paths assume open space.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
pub struct PinDistance {
    /// Signed X offset from the first pin to the second.
    pub dx_nm: i128,
    /// Signed Y offset from the first pin to the second.
    pub dy_nm: i128,
    /// Straight-line distance, at any angle.
    pub straight_nm: f64,
    /// Length using only horizontal and vertical steps.
    pub manhattan_nm: u128,
    /// Minimum length with horizontal, vertical and 45 degree steps.
    pub octilinear_nm: f64,
}

impl PinDistance {
    /// Measures from one centre to another. The offsets are wide enough for
    /// coordinates at opposite extremes of the board model.
    pub fn between(from: Point, to: Point) -> Self {
        let [dx_nm, dy_nm] = [0, 1].map(|i| i128::from(to[i]) - i128::from(from[i]));
        let [x, y] = [dx_nm, dy_nm].map(i128::unsigned_abs);
        Self {
            dx_nm,
            dy_nm,
            straight_nm: (x as f64).hypot(y as f64),
            manhattan_nm: x + y,
            octilinear_nm: x.abs_diff(y) as f64 + x.min(y) as f64 * SQRT_2,
        }
    }
}

impl Terminal {
    /// Planar distances to another terminal, independent of its net and layers.
    pub fn distance_to(&self, other: &Self) -> PinDistance {
        PinDistance::between(self.position(), other.position())
    }
}
