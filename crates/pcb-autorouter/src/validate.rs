use std::collections::HashSet;

use crate::protocol::{Backend, Costs, LengthMatch, Point, Request, VERSION};
use crate::shove;

const MAX_COORD: i64 = 2_000_000_000;

/// The start of a name, in quotes, so that a message stays short.
fn shown(name: &str) -> String {
    format!("{:?}", name.chars().take(128).collect::<String>())
}

/// An id and a net for a message.
fn named(id: Option<&String>, net: &str) -> String {
    let id = id.map_or_else(|| "without an id".to_owned(), |id| shown(id));
    format!("{id} of net {}", shown(net))
}

/// Checks every limit the router relies on, so that a search cannot overflow or run away.
pub(crate) fn validate(request: &Request) -> Result<(), String> {
    let layer_set: HashSet<_> = request.layers.iter().collect();
    let routes: HashSet<_> = request.routing_layers.iter().collect();
    let point = |point: &Point| point.iter().all(|n| (-MAX_COORD..=MAX_COORD).contains(n));
    let id = |value: &str| !value.is_empty() && value.len() <= 128;
    let polygon = |vertices: &[Point]| {
        vertices.len() >= 3
            && vertices.len() <= 65_536
            && vertices.iter().all(point)
            && vertices
                .iter()
                .zip(vertices.iter().cycle().skip(1))
                .map(|(a, b)| {
                    i128::from(a[0]) * i128::from(b[1]) - i128::from(a[1]) * i128::from(b[0])
                })
                .sum::<i128>()
                != 0
    };
    if request.version != VERSION {
        return Err("unsupported protocol version".to_owned());
    }
    if !(10_000..=5_000_000).contains(&request.grid_nm)
        || !point(&request.grid_origin_nm)
        || request.track_grid_nm.is_some_and(|pitch| {
            pitch
                .iter()
                .any(|&step| step <= 0 || request.grid_nm % step != 0)
        })
        || request
            .via_grid_nm
            .is_some_and(|pitch| pitch.iter().any(|value| !(1..=MAX_COORD).contains(value)))
        || !(0..=MAX_COORD).contains(&request.edge_clearance_nm)
        || !(0..=20_000_000).contains(&request.min_hole_to_hole_nm)
        || !(0..=20_000_000).contains(&request.min_hole_to_copper_nm)
        || request.max_ripups > 64
    {
        return Err("invalid grid pitch, board edge clearance or rip-up limit".to_owned());
    }
    if layer_set.is_empty()
        || layer_set.len() > 32
        || layer_set.len() != request.layers.len()
        || layer_set.iter().any(|name| name.is_empty())
        || routes.is_empty()
        || routes.len() != request.routing_layers.len()
        || !routes.is_subset(&layer_set)
    {
        return Err("invalid board and track layer sets".to_owned());
    }
    if !polygon(&request.outline) || request.cutouts.iter().any(|vertices| !polygon(vertices)) {
        return Err("invalid board outline or cutout".to_owned());
    }
    if request.refill_risks.len() > 64
        || request.refill_risks.iter().any(|risk| {
            let [xmin, ymin, xmax, ymax] = risk.bounds;
            !layer_set.contains(&risk.layer)
                || xmin > xmax
                || ymin > ymax
                || !point(&[xmin, ymin])
                || !point(&[xmax, ymax])
                || !(1..=16_000).contains(&risk.penalty)
                || risk.nets.len() > 64
                || risk
                    .nets
                    .iter()
                    .any(|net| net.is_empty() || net.len() > 1024)
        })
    {
        return Err("invalid refill risk layer, box, or penalty".to_owned());
    }
    let costs = &request.costs;
    if costs.via > 1_000_000 || costs.turn > 100_000 {
        return Err("a via costs at most 1000000 and a turn at most 100000".to_owned());
    }
    let bad =
        (costs.layers.iter()).find(|&(layer, &price)| !layer_set.contains(layer) || price > 16_000);
    if let Some((layer, _)) = bad {
        return Err(format!(
            "invalid cost of layer {}: it has to be a layer of the board and cost at most 16000",
            shown(layer)
        ));
    }
    if request.backend == Backend::Gpu && *costs != Costs::default() {
        return Err("a GPU has fixed costs: leave out `costs` or use the CPU".to_owned());
    }
    let bad = request.obstacles.iter().position(|obstacle| {
        !layer_set.contains(&obstacle.layer)
            || obstacle.item_id.as_deref().is_some_and(|item| !id(item))
            || !(0..=20_000_000).contains(&obstacle.clearance_nm)
            || !polygon(&obstacle.polygon)
            || obstacle.pad_contact.as_ref().is_some_and(|contact| {
                obstacle.pad_id.is_none() || (!contact.is_empty() && !polygon(contact))
            })
            || obstacle
                .pad_id
                .as_deref()
                .is_some_and(|pad| !id(pad) || obstacle.zone)
            || obstacle.straight_track.as_ref().is_some_and(|track| {
                obstacle.zone
                    || obstacle.pad_id.is_some()
                    || !point(&track.start)
                    || !point(&track.end)
                    || track.start == track.end
                    || !(1..=20_000_000).contains(&track.width_nm)
            })
    });
    if let Some(index) = bad {
        let item = &request.obstacles[index];
        let kind = item.pad_id.as_ref().map_or("item", |_| "pad");
        let name = named(item.pad_id.as_ref().or(item.item_id.as_ref()), &item.net);
        return Err(format!(
            "invalid obstacle geometry, layer or clearance: obstacle {index}, {kind} {name}"
        ));
    }
    let pads: HashSet<_> = request
        .obstacles
        .iter()
        .filter_map(|obstacle| obstacle.pad_id.as_deref())
        .collect();
    let mut approved = request.via_in_pad_approved.iter();
    if let Some(pad) = approved.find(|pad| !pads.contains(pad.as_str())) {
        return Err(format!(
            "via-in-pad approval refers to an uncaptured pad: {}",
            shown(pad)
        ));
    }
    let bad = request.drills.iter().position(|drill| {
        !point(&drill.at)
            || !(1..=2 * MAX_COORD).contains(&drill.diameter_nm)
            || (drill.reusable && drill.net.is_empty())
    });
    if let Some(index) = bad {
        let drill = &request.drills[index];
        let name = named(drill.item_id.as_ref(), &drill.net);
        return Err(format!(
            "invalid existing drill geometry: drill {index}, item {name}"
        ));
    }
    if request.corner_guards.iter().any(|guard| {
        !layer_set.contains(&guard.layer)
            || !point(&guard.at)
            || guard.direction == [0, 0]
            || guard.net.is_empty()
            || guard
                .direction
                .iter()
                .any(|n| !(-2 * MAX_COORD..=2 * MAX_COORD).contains(n))
    }) {
        return Err("invalid existing routing corner guard".to_owned());
    }
    let mut nets = HashSet::new();
    for net in &request.nets {
        let size = |n| (1..=20_000_000).contains(&n);
        let mut pairs = HashSet::new();
        if net.name.is_empty()
            || !nets.insert(&net.name)
            || !size(net.width_nm)
            || !(0..=MAX_COORD).contains(&net.length_offset_nm)
            || !size(net.via_diameter_nm)
            || !size(net.via_drill_nm)
            || net.via_drill_nm >= net.via_diameter_nm
            || !(0..=20_000_000).contains(&net.clearance_nm)
            || net
                .allowed_layers
                .as_ref()
                .is_some_and(|layers| layers.iter().any(|layer| !routes.contains(layer)))
            || net.groups.len() > 1024
            || net.decoupling.len() > 256
            || net.decoupling.iter().any(|pair| {
                !id(&pair.id)
                    || !id(&pair.ic_pad_id)
                    || !id(&pair.capacitor_pad_id)
                    || pair.ic_pad_id == pair.capacitor_pad_id
                    || !pairs.insert(&pair.id)
            })
            || net
                .groups
                .iter()
                .any(|group| group.is_empty() || group.len() > 4096)
            || net.groups.iter().flatten().any(|terminal| {
                !point(&terminal.position())
                    || terminal.pad_id.as_deref().is_some_and(|pad| !id(pad))
                    || terminal.breakout_axis.is_some_and(|axis| {
                        axis == [0, 0]
                            || !point(&axis)
                            || terminal.pad_id.is_none()
                            || terminal.via_only
                    })
                    || terminal.fanout.is_some_and(|hint| {
                        !hint.valid()
                            || terminal.pad_id.is_none()
                            || terminal.via_only
                            || terminal.layers.len() != 1
                    })
                    || terminal.layers.is_empty()
                    || terminal
                        .layers
                        .iter()
                        .any(|layer| !layer_set.contains(layer))
            })
        {
            return Err(format!(
                "invalid routing rules or terminal groups for {}",
                net.name
            ));
        }
    }
    let mut pair_ids = HashSet::new();
    let mut pair_members = HashSet::new();
    if request.differential_pairs.len() > 256
        || request.differential_pairs.iter().any(|pair| {
            !id(&pair.id)
                || !pair_ids.insert(&pair.id)
                || !nets.contains(&pair.positive_net)
                || !nets.contains(&pair.negative_net)
                || !pair_members.insert(&pair.positive_net)
                || !pair_members.insert(&pair.negative_net)
                || !(1..=20_000_000).contains(&pair.gap_nm)
                || [
                    pair.target_length_nm,
                    pair.length_tolerance_nm,
                    pair.min_length_nm,
                    pair.max_length_nm,
                    pair.max_skew_nm,
                ]
                .into_iter()
                .flatten()
                .any(|value| !(0..=MAX_COORD * 2).contains(&value))
                || pair.length_tolerance_nm.is_some() && pair.target_length_nm.is_none()
                || pair
                    .min_length_nm
                    .zip(pair.max_length_nm)
                    .is_some_and(|(min, max)| min > max)
        })
    {
        return Err("invalid differential pair rules or member nets".to_owned());
    }
    let invalid_match = |group: &LengthMatch| {
        let limits = [group.min_length_nm, group.max_length_nm, group.max_skew_nm];
        let members: HashSet<_> = group.nets.iter().collect();
        members.is_empty()
            || members.len() != group.nets.len()
            || !members.is_subset(&nets)
            || limits
                .iter()
                .flatten()
                .any(|limit| !(0..=MAX_COORD * 2).contains(limit))
            || limits.iter().all(Option::is_none)
            || group
                .min_length_nm
                .zip(group.max_length_nm)
                .is_some_and(|(min, max)| min > max)
    };
    if request.length_matches.len() > 4096 {
        return Err("too many groups with length limits".to_owned());
    }
    let mut groups = request.length_matches.iter();
    if let Some(group) = groups.find(|group| invalid_match(group)) {
        let names: Vec<_> = group.nets.iter().take(4).map(|net| shown(net)).collect();
        return Err(format!(
            "invalid length limits or their nets: {} nets, {}",
            group.nets.len(),
            names.join(", ")
        ));
    }
    shove::validate(request, point, id)
}
