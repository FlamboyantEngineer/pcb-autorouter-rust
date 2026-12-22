//! What the parts on a board say about the way out of their pads and about capacitors.

use std::collections::BTreeMap;

use ecad_model::board::{Board, Component, NetId, PadKind};
use ecad_model::layer::Layer;

use super::shapes::{long_axis, point, squared};
use crate::protocol::{Fanout, Point};

/// Distances are rounded to this before pads count as one row.
const ROW: i64 = 1_000;
const MIN_PITCH: i64 = 150_000;
const MAX_PITCH: i64 = 2_540_000;
/// A pad belongs to an edge of its package from this part of the way out.
const EDGE_RATIO: f64 = 0.8;
/// Greatest distance between a supply pin and its capacitor.
const CAPACITOR_REACH: i64 = 4_000_000;

/// The one layer of a surface pad.
pub(super) fn surface_layer(board: &Board, pad: usize) -> Option<Layer> {
    let pad = &board.pads[pad];
    let span = pad.copper?;
    (pad.kind == PadKind::Smd && pad.drill.is_none() && span.from == span.to).then_some(span.from)
}

fn pads_by_component(board: &Board) -> BTreeMap<usize, Vec<usize>> {
    let mut pads: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (index, pad) in board.pads.iter().enumerate() {
        if let Some(component) = pad.component {
            pads.entry(component).or_default().push(index);
        }
    }
    pads
}

/// Ways out of the pads of grid arrays and of packages without leads.
pub(super) fn fanouts(board: &Board) -> BTreeMap<usize, Fanout> {
    let mut result = BTreeMap::new();
    for (component, mut pads) in pads_by_component(board) {
        let Some(component) = board.components.get(component) else {
            continue;
        };
        pads.retain(|&pad| surface_layer(board, pad).is_some());
        let Some(array) = package(&component.footprint) else {
            continue;
        };
        if pads.len() < 4 {
            continue;
        }
        let local: Vec<Point> = pads
            .iter()
            .map(|&pad| {
                let at = board.pads[pad]
                    .position
                    .rotated(component.position, -component.rotation)
                    - component.position;
                point(at).map(|n| (n + ROW / 2).div_euclid(ROW) * ROW)
            })
            .collect();
        let rows = [0, 1].map(|axis| {
            let mut row: Vec<i64> = local.iter().map(|at| at[axis]).collect();
            row.sort_unstable();
            row.dedup();
            row
        });
        if rows.iter().any(|row| row.len() < 2) {
            continue;
        }
        if array {
            grid_array(component, &pads, &local, &rows, &mut result);
        } else {
            leadless(board, component, &pads, &local, &rows, &mut result);
        }
    }
    result
}

/// Whether a footprint name is that of a grid array (`true`) or a package without leads.
fn package(name: &str) -> Option<bool> {
    let lower = name.to_ascii_lowercase();
    lower
        .split(|c: char| !c.is_ascii_alphabetic())
        .find_map(|word| {
            if word.ends_with("bga") {
                Some(true)
            } else if word.ends_with("qfn") || word.ends_with("dfn") || word == "son" {
                Some(false)
            } else {
                None
            }
        })
}

fn on_board(component: &Component, vector: [f64; 2]) -> Point {
    let (sin, cos) = component.rotation.to_radians().sin_cos();
    [
        (vector[0] * cos - vector[1] * sin).round() as i64,
        (vector[0] * sin + vector[1] * cos).round() as i64,
    ]
}

fn grid_array(
    component: &Component,
    pads: &[usize],
    local: &[Point],
    rows: &[Vec<i64>; 2],
    result: &mut BTreeMap<usize, Fanout>,
) {
    let mut pitch = [0; 2];
    for (axis, row) in rows.iter().enumerate() {
        let gaps = || row.windows(2).map(|pair| pair[1] - pair[0]);
        let step = gaps().min().unwrap_or(0);
        let regular = |gap: i64| {
            let rest = gap.rem_euclid(step);
            rest.min(step - rest) <= ROW
        };
        // A grid can miss balls, but not have some between the rows.
        if row.len() < 3 || !(MIN_PITCH..=MAX_PITCH).contains(&step) || !gaps().all(regular) {
            return;
        }
        pitch[axis] = step;
    }
    for (&pad, at) in pads.iter().zip(local) {
        let (distance, outward) = (0..2)
            .flat_map(|axis| {
                let row = &rows[axis];
                let mut out = [0.0; 2];
                out[axis] = 1000.0;
                [
                    (at[axis] - row[0], out.map(|n: f64| -n)),
                    (row[row.len() - 1] - at[axis], out),
                ]
            })
            .min_by_key(|side| side.0)
            .expect("four sides");
        let fanout = if distance == 0 {
            Fanout::Peripheral {
                direction: on_board(component, outward),
            }
        } else {
            let half = pitch.map(|step| step as f64 / 2.0);
            Fanout::BgaInterior {
                offsets: [[-1.0, -1.0], [-1.0, 1.0], [1.0, -1.0], [1.0, 1.0]]
                    .map(|[x, y]| on_board(component, [x * half[0], y * half[1]])),
            }
        };
        result.insert(pad, fanout);
    }
}

fn leadless(
    board: &Board,
    component: &Component,
    pads: &[usize],
    local: &[Point],
    rows: &[Vec<i64>; 2],
    result: &mut BTreeMap<usize, Fanout>,
) {
    for (&pad, at) in pads.iter().zip(local) {
        let radial = [0, 1].map(|axis| {
            let (low, high) = (rows[axis][0], rows[axis][rows[axis].len() - 1]);
            (2 * at[axis] - low - high) as f64 / (high - low) as f64
        });
        let mut sides: Vec<usize> = (0..2)
            .filter(|&axis| radial[axis].abs() >= EDGE_RATIO)
            .collect();
        sides.sort_by(|&a, &b| radial[b].abs().total_cmp(&radial[a].abs()));
        let normals = sides.iter().map(|&axis| {
            let mut out = [0.0; 2];
            out[axis] = 1000.0 * radial[axis].signum();
            on_board(component, out)
        });
        let axis = board.pads[pad]
            .copper
            .and_then(|span| long_axis(&board.pads[pad], span.from));
        let direction = match axis {
            None => normals.into_iter().next(),
            Some(axis) => normals
                .map(|normal| axis[0] * normal[0] + axis[1] * normal[1])
                .max_by_key(|dot| dot.abs())
                .filter(|dot| dot.abs() >= 700_000)
                .map(|dot| axis.map(|n| n * dot.signum())),
        };
        if let Some(direction) = direction {
            result.insert(pad, Fanout::Peripheral { direction });
        }
    }
}

pub(super) fn is_ground(name: &str) -> bool {
    let name = name.rsplit('/').next().unwrap_or(name).to_ascii_uppercase();
    matches!(
        name.as_str(),
        "GND" | "AGND" | "DGND" | "PGND" | "VSS" | "0V"
    )
}

fn designated(component: Option<&Component>, letter: char) -> bool {
    component.is_some_and(|component| {
        component
            .designator
            .strip_prefix(letter)
            .is_some_and(|rest| !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()))
    })
}

/// Supply pins with the one capacitor that is clearly theirs, as pad indices.
pub(super) fn capacitors(board: &Board, rail: impl Fn(NetId) -> bool) -> Vec<(usize, usize)> {
    let part = |pad: usize| {
        board.pads[pad]
            .component
            .and_then(|component| board.components.get(component))
    };
    let ground = |net: Option<NetId>| {
        net.and_then(|net| board.nets.get(net))
            .is_some_and(|net| is_ground(&net.name))
    };
    let by_component = pads_by_component(board);
    let mut capacitors = Vec::new();
    for pads in by_component.values() {
        let &[a, b] = pads.as_slice() else { continue };
        let layer = surface_layer(board, a);
        if layer.is_none() || layer != surface_layer(board, b) || !designated(part(a), 'C') {
            continue;
        }
        for (supply, back) in [(a, b), (b, a)] {
            if ground(board.pads[back].net) && !ground(board.pads[supply].net) {
                capacitors.push(supply);
            }
        }
    }
    let mut claims: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (pin, pad) in board.pads.iter().enumerate() {
        let Some(net) = pad.net.filter(|&net| rail(net)) else {
            continue;
        };
        if ground(pad.net) || !designated(part(pin), 'U') {
            continue;
        }
        let Some(layer) = surface_layer(board, pin) else {
            continue;
        };
        let mut near: Vec<(i64, usize)> = capacitors
            .iter()
            .filter(|&&other| {
                board.pads[other].net == Some(net) && surface_layer(board, other) == Some(layer)
            })
            .map(|&other| {
                let squared = squared(point(pad.position), point(board.pads[other].position));
                ((squared as f64).sqrt() as i64, other)
            })
            .filter(|&(distance, _)| distance <= CAPACITOR_REACH)
            .collect();
        near.sort_unstable();
        let Some(&(nearest, first)) = near.first() else {
            continue;
        };
        // Two at nearly the same distance: the placement does not say which one is meant.
        let margin = (nearest * 15 / 100).max(200_000);
        if near.get(1).is_none_or(|next| next.0 - nearest > margin) {
            claims.entry(first).or_default().push(pin);
        }
    }
    claims
        .into_iter()
        .filter_map(|(capacitor, pins)| match pins.as_slice() {
            [pin] => Some((*pin, capacitor)),
            _ => None,
        })
        .collect()
}

/// The way out of a pad on its own: along its long side.
pub(super) fn breakout(board: &Board, pad: usize) -> Option<Point> {
    long_axis(&board.pads[pad], board.pads[pad].copper?.from)
}

#[cfg(test)]
mod tests {
    use super::super::shapes::direction;
    use super::*;

    #[test]
    fn package_names() {
        assert_eq!(package("BGA-64_8x8_0.8mm"), Some(true));
        assert_eq!(package("Texas_VQFN-16"), Some(false));
        assert_eq!(package("SON50P200X200"), Some(false));
        assert_eq!(package("SOIC-8"), None);
        assert_eq!(package("Sonar"), None);
        assert_eq!(direction(90.0), [0, 1000]);
    }
}
