//! Physical pin separation and the path between the selected pads.

use ecad_model::board::Board;
use ecad_model::length::{LengthOptions, compute_nets};
use serde::{Deserialize, Serialize};

use super::NoConnection;
use super::connect::{nearest, pads, shared_net};
use crate::PinDistance;

/// The selected pads and their geometric and routed distances.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
pub struct PadDistance {
    /// Indices into [`Board::pads`], from the first pin to the second.
    pub pads: [usize; 2],
    /// Planar distances between the pad centres.
    pub geometry: PinDistance,
    /// Distance through copper currently on the board.
    pub routed: RoutedDistance,
}

/// A pad-to-pad path or the reason its length is unavailable. The board
/// model measures along tracks, arcs, vias and pads. Pours carry no length.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "status", rename_all = "snake_case")]
#[non_exhaustive]
pub enum RoutedDistance {
    /// The two centres are connected by a measured path.
    Connected {
        /// Planar copper plus vertical travel in nanometres, excluding
        /// branches and lengths inside components.
        length_nm: u64,
        /// The part of that length through barrels, in nanometres.
        via_nm: u64,
    },
    /// The two pads do not share a valid board net.
    NoSharedNet,
    /// At least one pad has no copper.
    NoCopper,
    /// No track and via path joins these pads.
    NoPath,
    /// The net exceeds the model's [pad limit](ecad_model::length::DEFAULT_MAX_PADS).
    TooManyPads,
    /// The model had to limit the joints examined on this net.
    LimitedJoints,
}

fn routed(board: &Board, pair: [usize; 2]) -> RoutedDistance {
    let Some(net) = shared_net(board, pair) else {
        return RoutedDistance::NoSharedNet;
    };
    if pair.iter().any(|&i| board.pads[i].copper.is_none()) {
        return RoutedDistance::NoCopper;
    }
    // A stored report can precede the most recent routing edit. Recompute
    // just this net, including small power nets when explicitly queried.
    let options = LengthOptions {
        skip_power: false,
        ..LengthOptions::default()
    };
    let lengths = compute_nets(board, options, &[net])
        .pop()
        .expect("two copper pads on this net");
    if lengths.skipped.is_some() {
        return RoutedDistance::TooManyPads;
    }
    if lengths.joints_limited {
        return RoutedDistance::LimitedJoints;
    }
    let [a, b] = pair;
    let path = lengths
        .pairs
        .iter()
        .find(|path| path.from.pad == a.min(b) && path.to.pad == a.max(b));
    match path {
        Some(path) => {
            let via_nm = path.via_length.unsigned_abs();
            RoutedDistance::Connected {
                length_nm: path.track_length.unsigned_abs() + via_nm,
                via_nm,
            }
        }
        None => RoutedDistance::NoPath,
    }
}

/// Measures between named pins such as `U1.A3` and `J2.5`, even on
/// different nets. Duplicate names select the nearest distinct pads.
///
/// # Errors
///
/// When a name is malformed, absent or both ends resolve to one pad.
pub fn pin_distance(board: &Board, from: &str, to: &str) -> Result<PadDistance, NoConnection> {
    closest_pads(board, &pads(board, from)?, &pads(board, to)?)
        .ok_or_else(|| NoConnection::SamePad { name: from.into() })
}

/// Measures the distinct pair with the smallest straight-line distance
/// between centres, taking one pad index from each slice. Ties follow
/// input order. Missing indices are ignored. Without a pair, returns `None`.
pub fn closest_pads(board: &Board, starts: &[usize], ends: &[usize]) -> Option<PadDistance> {
    let pads = nearest(board, starts, ends, |_| true)?;
    let [from, to] = pads.map(|index| {
        let position = board.pads[index].position;
        [position.x, position.y]
    });
    Some(PadDistance {
        pads,
        geometry: PinDistance::between(from, to),
        routed: routed(board, pads),
    })
}
