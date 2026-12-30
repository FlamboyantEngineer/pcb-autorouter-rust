//! A filler may know the usual clearance of a net without knowing that a
//! particular return via needs more room. Check the fill that will be kept.

use ecad_model::board::Board;

use super::shapes::{self, Region};
use super::{BoardOptions, MAX_COORDINATE, ZoneRules};
use crate::{GroundViaRule, Via};

pub(super) fn clear_of_pours(
    board: &Board,
    options: &BoardOptions,
    rule: &GroundViaRule,
    vias: &[Via],
) -> bool {
    let Some(ground) = board.nets.iter().position(|net| net.name == rule.net) else {
        return false;
    };
    let own = rule
        .clearance_nm
        .max(options.sizes(&board.nets[ground]).clearance);
    let radius = rule.diameter_nm as f64 / 2.0;
    let hole = rule.drill_nm as f64 / 2.0 + options.hole_to_copper as f64;
    let layers = board.copper_layers();
    let mut sites: Vec<_> = vias.iter().map(|via| via.at).collect();
    sites.sort_unstable();
    for (index, zone) in board.zones.iter().enumerate() {
        if zone.net == Some(ground) || zone.keepout.is_some() || !layers.contains(&zone.layer) {
            continue;
        }
        let net = zone.net.and_then(|id| board.nets.get(id));
        let theirs = net.map_or(options.rules.clearance, |net| options.sizes(net).clearance);
        let gap = own
            .max(theirs)
            .max(ZoneRules::of(options, index, zone).clearance);
        let required = (radius + gap as f64).max(hole);
        for polygon in &zone.fill {
            let Some(area) = Region::polygon(polygon) else {
                continue;
            };
            // Flattened arcs can leave a chord just inside the true copper.
            let arcs =
                shapes::has_arcs(&polygon.outline) || polygon.holes.iter().any(shapes::has_arcs);
            let reach = required + if arcs { shapes::TOLERANCE as f64 } else { 0.0 };
            // is_near includes equality. Exactly the specified gap is legal,
            // but with no gap the land must still not touch another net.
            let reach = if required > radius {
                reach.next_down()
            } else {
                reach
            };
            let margin = reach.ceil() as i64;
            // Imported zone rules need not have passed request validation.
            if margin > i64::MAX - MAX_COORDINATE {
                return false;
            }
            let left = area.bounds.min[0].saturating_sub(margin);
            let right = area.bounds.max[0].saturating_add(margin);
            let first = sites.partition_point(|at| at[0] < left);
            let end = sites.partition_point(|at| at[0] <= right);
            if sites[first..end]
                .iter()
                .any(|&at| area.is_near([at, at], reach))
            {
                return false;
            }
        }
    }
    true
}
