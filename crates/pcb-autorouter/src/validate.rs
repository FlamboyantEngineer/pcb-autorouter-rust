use std::collections::HashSet;
use std::ops::RangeInclusive;

use ecad_model::electrical::{MAX_BANDS, Property};

use crate::error::{Invalid, RequestPart as Part};
use crate::protocol::{
    Backend, CornerGuard, Costs, DifferentialPair, Drill, Electrical, LengthMatch, Net, Obstacle,
    Point, RefillRisk, Request, Terminal, VERSION,
};
use crate::shove;

const MAX_COORD: i64 = 2_000_000_000;
pub(crate) const MAX_SIZE: i64 = 20_000_000;
/// Widths and diameters.
const SIZE: RangeInclusive<i64> = 1..=MAX_SIZE;
const CLEARANCE: RangeInclusive<i64> = 0..=MAX_SIZE;
const HEIGHT: RangeInclusive<i64> = 0..=100_000_000;
const LENGTH: RangeInclusive<i64> = 0..=2 * MAX_COORD;
const MAX_LAYERS: usize = 32;
const MAX_CORNERS: usize = 65_536;
const MAX_RISKS: usize = 64;
const MAX_RISK_NETS: usize = 64;
const MAX_NET_NAME: usize = 1_024;
const MAX_PENALTY: u32 = 16_000;
const MAX_VIA_COST: u32 = 1_000_000;
const MAX_TURN_COST: u32 = 100_000;
const MAX_RIPUPS: usize = 64;
const MAX_GROUPS: usize = 1_024;
const MAX_TERMINALS: usize = 4_096;
const MAX_CAPACITORS: usize = 256;
const MAX_PAIRS: usize = 256;
const MAX_LENGTH_GROUPS: usize = 4_096;
const MAX_STRENGTH: f64 = 10.0;
const REACH: RangeInclusive<i64> = 1..=5_000_000;
const MAX_ELECTRICAL_ROWS: usize = 256;
const MAX_ELECTRICAL_NETS: usize = 65_536;
const MAX_PERMITTIVITY: f64 = 50.0;
const MAX_PLANES: usize = 4_096;

type Check<T = ()> = Result<T, String>;

/// The start of a name, in quotes, so that a message stays short.
fn shown(name: &str) -> String {
    format!("{:?}", name.chars().take(128).collect::<String>())
}

/// An id and a net for a message.
fn named(id: Option<&String>, net: &str) -> String {
    let id = id.map_or_else(|| "without an id".to_owned(), |id| shown(id));
    format!("{id} of net {}", shown(net))
}

fn point(point: Point) -> bool {
    point.iter().all(|n| (-MAX_COORD..=MAX_COORD).contains(n))
}

fn id(value: &str) -> bool {
    !value.is_empty() && value.len() <= 128
}

fn check(holds: bool, message: impl FnOnce() -> String) -> Check {
    if holds { Ok(()) } else { Err(message()) }
}

fn within(what: &str, value: i64, range: &RangeInclusive<i64>) -> Check {
    check(range.contains(&value), || {
        let (low, high) = (range.start(), range.end());
        format!("{what} is {value} nm and has to be from {low} to {high}")
    })
}

fn at_most(what: &str, count: usize, most: usize) -> Check {
    check(count <= most, || {
        format!("{what} has {count} entries and can have {most}")
    })
}

fn place(what: &str, at: Point) -> Check {
    check(point(at), || {
        format!("{what} is more than 2 m from the origin")
    })
}

fn polygon(what: &str, corners: &[Point]) -> Check {
    check((3..=MAX_CORNERS).contains(&corners.len()), || {
        let count = corners.len();
        format!("{what} has {count} corners and has to have from 3 to {MAX_CORNERS}")
    })?;
    check(corners.iter().all(|&at| point(at)), || {
        format!("{what} has a corner more than 2 m from the origin")
    })?;
    let area: i128 = (corners.iter())
        .zip(corners.iter().cycle().skip(1))
        .map(|(a, b)| i128::from(a[0]) * i128::from(b[1]) - i128::from(a[1]) * i128::from(b[0]))
        .sum();
    check(area != 0, || format!("{what} has no area"))
}

fn known<'a>(layers: &HashSet<&'a String>, layer: &'a String) -> Check {
    check(layers.contains(layer), || {
        format!("the request has no layer {}", shown(layer))
    })
}

fn costs(costs: &Costs, backend: Backend, layers: &HashSet<&String>) -> Check {
    check(
        costs.via <= MAX_VIA_COST && costs.turn <= MAX_TURN_COST,
        || format!("a via costs at most {MAX_VIA_COST} and a turn at most {MAX_TURN_COST}"),
    )?;
    for (layer, &price) in &costs.layers {
        check(layers.contains(layer) && price <= MAX_PENALTY, || {
            format!(
                "invalid cost of layer {}: it has to be a layer of the board and cost at most {MAX_PENALTY}",
                shown(layer)
            )
        })?;
    }
    check(
        backend != Backend::Gpu || *costs == Costs::default(),
        || "a GPU has fixed costs: leave out `costs` or use the CPU".to_owned(),
    )
}

impl Request {
    /// Looks at every limit, without routing anything. [`route`](crate::route) does the same first.
    ///
    /// # Errors
    ///
    /// The first value that is outside its limit.
    pub fn validate(&self) -> Result<(), Invalid> {
        validate(self)
    }
}

/// Checks every limit the router relies on, so that a search cannot overflow or run away.
pub(crate) fn validate(request: &Request) -> Result<(), Invalid> {
    let of = |part: Part| move |message: String| Invalid::new(part, message);
    check(request.version == VERSION, || {
        format!(
            "version is {} and this program knows {VERSION}",
            request.version
        )
    })
    .map_err(of(Part::Version))?;
    within("grid_nm", request.grid_nm, &(10_000..=5_000_000)).map_err(of(Part::Grid))?;
    place("grid_origin_nm", request.grid_origin_nm).map_err(of(Part::GridOrigin))?;
    for step in request.track_grid_nm.into_iter().flatten() {
        check(step > 0 && request.grid_nm % step == 0, || {
            format!("track_grid_nm has {step} nm, which does not divide grid_nm")
        })
        .map_err(of(Part::TrackGrid))?;
    }
    for step in request.via_grid_nm.into_iter().flatten() {
        within("via_grid_nm", step, &(1..=MAX_COORD)).map_err(of(Part::ViaGrid))?;
    }
    let heights = &request.layer_heights_nm;
    check(
        heights.is_empty() || heights.len() == request.layers.len(),
        || {
            format!(
                "layer_heights_nm has {} entries and has to have one for each layer",
                heights.len()
            )
        },
    )
    .map_err(of(Part::LayerHeights))?;
    for &height in heights {
        within("layer_heights_nm", height, &HEIGHT).map_err(of(Part::LayerHeights))?;
    }
    for (field, value, range) in [
        (
            Part::EdgeClearance,
            request.edge_clearance_nm,
            0..=MAX_COORD,
        ),
        (Part::HoleToHole, request.min_hole_to_hole_nm, CLEARANCE),
        (Part::HoleToCopper, request.min_hole_to_copper_nm, CLEARANCE),
    ] {
        within(&field.to_string(), value, &range).map_err(of(field))?;
    }
    check(request.max_ripups <= MAX_RIPUPS, || {
        let own = request.max_ripups;
        format!("max_ripups is {own} and can be at most {MAX_RIPUPS}")
    })
    .map_err(of(Part::MaxRipups))?;

    let layers = names("layers", &request.layers).map_err(of(Part::Layers))?;
    let routes =
        names("routing_layers", &request.routing_layers).map_err(of(Part::RoutingLayers))?;
    each(
        Part::RoutingLayers,
        &request.routing_layers,
        |index, _| format!("routing layer {index}"),
        |layer| known(&layers, layer),
    )?;
    polygon("the outline", &request.outline).map_err(of(Part::Outline))?;
    each(
        Part::Cutouts,
        &request.cutouts,
        |index, _| format!("cut-out {index}"),
        |ring| polygon("it", ring),
    )?;
    at_most("refill_risks", request.refill_risks.len(), MAX_RISKS)
        .map_err(of(Part::RefillRisks))?;
    each(
        Part::RefillRisks,
        &request.refill_risks,
        |index, _| format!("refill risk {index}"),
        |risk| refill_risk(risk, &layers),
    )?;
    costs(&request.costs, request.backend, &layers).map_err(of(Part::Costs))?;
    for (name, &gap) in &request.track_spacing_nm {
        check((1..=MAX_NET_NAME).contains(&name.len()), || {
            "track_spacing_nm has an empty or overlong net name".to_owned()
        })
        .map_err(of(Part::TrackSpacing))?;
        within(
            &format!("track spacing for {}", shown(name)),
            gap,
            &CLEARANCE,
        )
        .map_err(of(Part::TrackSpacing))?;
    }
    each(
        Part::Obstacles,
        &request.obstacles,
        |index, item| {
            let kind = item.pad_id.as_ref().map_or("item", |_| "pad");
            let name = named(item.pad_id.as_ref().or(item.item_id.as_ref()), &item.net);
            format!("obstacle {index}, {kind} {name}")
        },
        |item| obstacle(item, &layers),
    )?;
    let pads: HashSet<_> = (request.obstacles.iter())
        .filter_map(|obstacle| obstacle.pad_id.as_ref())
        .collect();
    each(
        Part::ViaInPadApproved,
        &request.via_in_pad_approved,
        |index, pad| format!("approved pad {index}, {}", shown(pad)),
        |pad| {
            check(pads.contains(pad), || {
                "no obstacle has that pad_id".to_owned()
            })
        },
    )?;
    each(
        Part::Drills,
        &request.drills,
        |index, drill| {
            let name = named(drill.item_id.as_ref(), &drill.net);
            format!("drill {index}, item {name}")
        },
        drill,
    )?;
    each(
        Part::CornerGuards,
        &request.corner_guards,
        |index, guard| format!("corner guard {index} of net {}", shown(&guard.net)),
        |guard| corner_guard(guard, &layers),
    )?;
    let mut nets = HashSet::new();
    each(
        Part::Nets,
        &request.nets,
        |index, net| format!("net {index}, {}", shown(&net.name)),
        |net| {
            check(!net.name.is_empty(), || "it has no name".to_owned())?;
            check(nets.insert(&net.name), || {
                "another net has its name".to_owned()
            })?;
            rules(net, &layers, &routes)
        },
    )?;
    if let Some(rule) = &request.ground_vias {
        ground_vias(request, rule, &layers).map_err(of(Part::GroundVias))?;
    }
    at_most(
        "differential_pairs",
        request.differential_pairs.len(),
        MAX_PAIRS,
    )
    .map_err(of(Part::DifferentialPairs))?;
    let (mut ids, mut members) = (HashSet::new(), HashSet::new());
    each(
        Part::DifferentialPairs,
        &request.differential_pairs,
        |index, pair| format!("differential pair {index}, {}", shown(&pair.id)),
        |pair| {
            check(id(&pair.id), || "its id is empty or too long".to_owned())?;
            check(ids.insert(&pair.id), || {
                "another pair has its id".to_owned()
            })?;
            for net in [&pair.positive_net, &pair.negative_net] {
                check(nets.contains(net), || {
                    format!("the request has no net {}", shown(net))
                })?;
                check(members.insert(net), || {
                    format!("the net {} is in a pair twice", shown(net))
                })?;
            }
            differential_pair(pair, &layers)
        },
    )?;
    at_most(
        "length_matches",
        request.length_matches.len(),
        MAX_LENGTH_GROUPS,
    )
    .map_err(of(Part::LengthMatches))?;
    each(
        Part::LengthMatches,
        &request.length_matches,
        |index, group| {
            let names: Vec<_> = group.nets.iter().take(4).map(|net| shown(net)).collect();
            let count = group.nets.len();
            format!("length group {index} of {count} nets, {}", names.join(", "))
        },
        |group| length_match(group, &nets),
    )?;
    shove::validate(request, |at| point(*at), id).map_err(of(Part::Movement))?;
    let own = request.electrical.as_ref();
    own.map_or(Ok(()), |own| electrical(own, &layers))
        .map_err(of(Part::Electrical))
}

/// Refuses what no signal and no board can have. What is missing is no error.
fn electrical(own: &Electrical, layers: &HashSet<&String>) -> Check {
    let options = &own.options;
    for (what, value, most) in [
        ("strength", options.strength, MAX_STRENGTH),
        ("unknown_weight", options.unknown_weight, 1.0),
    ] {
        let value = value.unwrap_or(0.0);
        check((0.0..=most).contains(&value), || {
            format!("electrical.options.{what} is {value} and has to be from 0 to {most}")
        })?;
    }
    if let Some(reach) = options.reach_nm {
        within("electrical.options.reach_nm", reach, &REACH)?;
    }
    for (what, count) in [("reroutes", options.reroutes), ("worst", options.worst)] {
        let count = count.unwrap_or(0);
        check(count <= MAX_ELECTRICAL_ROWS, || {
            format!("electrical.options.{what} is {count} and can be at most {MAX_ELECTRICAL_ROWS}")
        })?;
    }
    at_most("electrical.nets", own.nets.len(), MAX_ELECTRICAL_NETS)?;
    for (name, net) in &own.nets {
        check((1..=MAX_NET_NAME).contains(&name.len()), || {
            "electrical.nets has an empty or overlong net name".to_owned()
        })?;
        for (what, spectrum) in [
            ("aggressor.spectrum", &net.aggressor.spectrum),
            (
                "victim.susceptibility_spectrum",
                &net.victim.susceptibility_spectrum,
            ),
        ] {
            let count = spectrum.as_ref().map_or(0, Vec::len);
            at_most(
                &format!("electrical.nets[{}].{what}", shown(name)),
                count,
                MAX_BANDS,
            )?;
        }
        net.check().map_err(|(property, why)| {
            let side = side_of(property);
            format!("electrical.nets[{}].{side}{property}: {why}", shown(name))
        })?;
    }
    let Some(stack) = &own.stack else {
        return Ok(());
    };
    let count = layers.len();
    let copper = &stack.copper_nm;
    check(copper.is_empty() || copper.len() == count, || {
        format!(
            "electrical.stack.copper_nm has {} entries and has to have one for each layer",
            copper.len()
        )
    })?;
    for &height in copper {
        within("electrical.stack.copper_nm", height, &(1..=1_000_000))?;
    }
    let spaces = &stack.dielectrics;
    check(spaces.is_empty() || spaces.len() + 1 == count, || {
        format!(
            "electrical.stack.dielectrics has {} entries and has to have one between each two layers",
            spaces.len()
        )
    })?;
    for space in spaces {
        within(
            "electrical.stack.dielectrics.height_nm",
            space.height_nm,
            &SIZE,
        )?;
        let permittivity = space.permittivity.unwrap_or(1.0);
        check((1.0..=MAX_PERMITTIVITY).contains(&permittivity), || {
            format!(
                "electrical.stack.dielectrics.permittivity is {permittivity} and has to be from 1 to {MAX_PERMITTIVITY}"
            )
        })?;
    }
    at_most("electrical.stack.planes", stack.planes.len(), MAX_PLANES)?;
    for (index, plane) in stack.planes.iter().enumerate() {
        let of = |why: String| format!("electrical.stack.planes[{index}]: {why}");
        known(layers, &plane.layer).map_err(of)?;
        for area in &plane.areas {
            polygon("its outline", &area.outline).map_err(of)?;
            for hole in &area.holes {
                polygon("a hole of it", hole).map_err(of)?;
            }
        }
    }
    Ok(())
}

/// Where a property is in the values of a net.
fn side_of(property: Property) -> &'static str {
    match property {
        Property::VoltageSwingV
        | Property::CurrentSwingA
        | Property::RiseTimeS
        | Property::FallTimeS
        | Property::EdgeTimeBasis
        | Property::SourceImpedanceOhm
        | Property::RepetitionFrequencyHz
        | Property::Spectrum => "aggressor.",
        Property::LoadImpedanceOhm
        | Property::InputCapacitanceF
        | Property::AllowableNoiseV
        | Property::SusceptibilitySpectrum => "victim.",
        _ => "",
    }
}

/// Checks a list, and says which entry is wrong and what it is called.
fn each<'a, T>(
    part: Part,
    list: &'a [T],
    name: impl Fn(usize, &T) -> String,
    mut check: impl FnMut(&'a T) -> Check,
) -> Result<(), Invalid> {
    for (index, item) in list.iter().enumerate() {
        check(item)
            .map_err(|why| Invalid::at(index, part, format!("{}: {why}", name(index, item))))?;
    }
    Ok(())
}

/// The names of a list of layers, which cannot have one twice.
fn names<'a>(what: &str, layers: &'a [String]) -> Check<HashSet<&'a String>> {
    check((1..=MAX_LAYERS).contains(&layers.len()), || {
        let count = layers.len();
        format!("{what} has {count} entries and has to have from 1 to {MAX_LAYERS}")
    })?;
    let mut names = HashSet::new();
    for layer in layers {
        check(!layer.is_empty(), || format!("{what} has an empty name"))?;
        check(names.insert(layer), || {
            format!("{what} has {} twice", shown(layer))
        })?;
    }
    Ok(names)
}

fn refill_risk(risk: &RefillRisk, layers: &HashSet<&String>) -> Check {
    known(layers, &risk.layer)?;
    let [left, low, right, high] = risk.bounds;
    check(left <= right && low <= high, || {
        "the first corner of its box has to be the lower one".to_owned()
    })?;
    place("a corner of its box", [left, low])?;
    place("a corner of its box", [right, high])?;
    check((1..=MAX_PENALTY).contains(&risk.penalty), || {
        let own = risk.penalty;
        format!("its penalty is {own} and has to be from 1 to {MAX_PENALTY}")
    })?;
    at_most("its list of nets", risk.nets.len(), MAX_RISK_NETS)?;
    let named = |net: &String| (1..=MAX_NET_NAME).contains(&net.len());
    check(risk.nets.iter().all(named), || {
        "the name of a net is empty or too long".to_owned()
    })
}

fn obstacle(item: &Obstacle, layers: &HashSet<&String>) -> Check {
    known(layers, &item.layer)?;
    let ids = [item.item_id.as_deref(), item.pad_id.as_deref()];
    check(ids.into_iter().flatten().all(id), || {
        "its id is empty or too long".to_owned()
    })?;
    within("its clearance", item.clearance_nm, &CLEARANCE)?;
    polygon("its polygon", &item.polygon)?;
    if let Some(contact) = &item.pad_contact {
        check(item.pad_id.is_some(), || {
            "it has a pad_contact and is no pad".to_owned()
        })?;
        if !contact.is_empty() {
            polygon("its pad_contact", contact)?;
        }
    }
    check(!item.zone || item.pad_id.is_none(), || {
        "it is a pad and a zone at once".to_owned()
    })?;
    let Some(track) = &item.straight_track else {
        return Ok(());
    };
    check(!item.zone && item.pad_id.is_none(), || {
        "a pad or zone has no straight_track".to_owned()
    })?;
    place("the start of its track", track.start)?;
    place("the end of its track", track.end)?;
    check(track.start != track.end, || {
        "its track has no length".to_owned()
    })?;
    within("the width of its track", track.width_nm, &SIZE)
}

fn drill(drill: &Drill) -> Check {
    place("it", drill.at)?;
    within("its diameter", drill.diameter_nm, &(1..=2 * MAX_COORD))?;
    if let Some(land) = drill.land_diameter_nm {
        within(
            "its land diameter",
            land,
            &(drill.diameter_nm..=2 * MAX_COORD),
        )?;
    }
    check(!drill.reusable || !drill.net.is_empty(), || {
        "it is reusable and has no net".to_owned()
    })
}

fn corner_guard(guard: &CornerGuard, layers: &HashSet<&String>) -> Check {
    check(!guard.net.is_empty(), || "it has no net".to_owned())?;
    known(layers, &guard.layer)?;
    place("it", guard.at)?;
    check(guard.direction != [0, 0], || {
        "its direction has no length".to_owned()
    })?;
    let far = |n: &i64| (-2 * MAX_COORD..=2 * MAX_COORD).contains(n);
    check(guard.direction.iter().all(far), || {
        "its direction is too long".to_owned()
    })
}

fn via_sizes(diameter: i64, drill: i64) -> Check {
    within("its via diameter", diameter, &SIZE)?;
    within("its via drill", drill, &SIZE)?;
    check(drill < diameter, || {
        format!("its via drill of {drill} nm is not smaller than the via of {diameter} nm")
    })
}

fn ground_vias(request: &Request, rule: &crate::GroundViaRule, layers: &HashSet<&String>) -> Check {
    let valid_name = |name: &str| !name.is_empty() && name.len() <= MAX_NET_NAME;
    check(valid_name(&rule.net), || {
        "invalid ground net name".to_owned()
    })?;
    check(
        !request.has_length(&rule.net)
            && !request
                .differential_pairs
                .iter()
                .any(|pair| pair.positive_net == rule.net || pair.negative_net == rule.net),
        || {
            format!(
                "ground net {} is in a pair or length group",
                shown(&rule.net)
            )
        },
    )?;
    for layer in &rule.reference_layers {
        known(layers, layer)?;
    }
    check(rule.reference_layers[0] != rule.reference_layers[1], || {
        "ground vias need two different reference layers".to_owned()
    })?;
    via_sizes(rule.diameter_nm, rule.drill_nm)?;
    within("ground via clearance", rule.clearance_nm, &CLEARANCE)?;
    if let Some(radius) = rule.pair_max_distance_nm {
        within("pair ground via distance", radius, &SIZE)?;
    } else {
        check(!rule.fences.is_empty(), || {
            "no pair distance or via fence requested".to_owned()
        })?;
    }
    for (net, fence) in &rule.fences {
        check(valid_name(net) && net != &rule.net, || {
            format!("invalid fence signal {}", shown(net))
        })?;
        within("fence pitch", fence.pitch_nm, &SIZE)?;
        within("fence gap", fence.gap_nm, &CLEARANCE)?;
    }
    Ok(())
}

fn rules(net: &Net, layers: &HashSet<&String>, routes: &HashSet<&String>) -> Check {
    within("its width", net.width_nm, &SIZE)?;
    within("its clearance", net.clearance_nm, &CLEARANCE)?;
    via_sizes(net.via_diameter_nm, net.via_drill_nm)?;
    within("its length offset", net.length_offset_nm, &(0..=MAX_COORD))?;
    for (layer, &width) in &net.layer_widths_nm {
        known(layers, layer)?;
        within("its width on a layer", width, &(1..=net.width_nm))?;
    }
    for layer in [&net.allowed_layers, &net.fallback_layers]
        .into_iter()
        .flatten()
        .flatten()
    {
        check(routes.contains(layer), || {
            format!("its layer {} is not in routing_layers", shown(layer))
        })?;
    }
    at_most("its list of groups", net.groups.len(), MAX_GROUPS)?;
    for (index, group) in net.groups.iter().enumerate() {
        check(!group.is_empty(), || format!("its group {index} is empty"))?;
        at_most(&format!("its group {index}"), group.len(), MAX_TERMINALS)?;
        for (at, end) in group.iter().enumerate() {
            terminal(end, layers)
                .map_err(|why| format!("terminal {at} of its group {index}: {why}"))?;
        }
    }
    at_most("its decoupling", net.decoupling.len(), MAX_CAPACITORS)?;
    let mut ids = HashSet::new();
    for pair in &net.decoupling {
        let why = if ![&pair.id, &pair.ic_pad_id, &pair.capacitor_pad_id]
            .into_iter()
            .all(|own| id(own))
        {
            "has an id that is empty or too long"
        } else if pair.ic_pad_id == pair.capacitor_pad_id {
            "has one pad twice"
        } else if !ids.insert(&pair.id) {
            "has the id of another"
        } else {
            continue;
        };
        return Err(format!("its decoupling {} {why}", shown(&pair.id)));
    }
    Ok(())
}

fn terminal(end: &Terminal, layers: &HashSet<&String>) -> Check {
    place("it", end.position())?;
    check(end.pad_id.as_deref().is_none_or(id), || {
        "its pad_id is empty or too long".to_owned()
    })?;
    check(!end.layers.is_empty(), || "it has no layer".to_owned())?;
    for layer in &end.layers {
        known(layers, layer)?;
    }
    let is_pad = end.pad_id.is_some() && !end.via_only;
    if let Some(axis) = end.breakout_axis {
        check(is_pad, || {
            "it has a breakout_axis and is no pad that a track can reach".to_owned()
        })?;
        check(axis != [0, 0] && point(axis), || {
            "its breakout_axis has no length or is too long".to_owned()
        })?;
    }
    if let Some(fanout) = end.fanout {
        check(is_pad && end.layers.len() == 1, || {
            "it has a fanout and is no pad on one layer that a track can reach".to_owned()
        })?;
        check(fanout.valid(), || {
            "a way of its fanout has no length or is longer than 3 mm".to_owned()
        })?;
    }
    Ok(())
}

fn differential_pair(pair: &DifferentialPair, layers: &HashSet<&String>) -> Check {
    within("its gap", pair.gap_nm, &SIZE)?;
    for (layer, &gap) in &pair.layer_gaps_nm {
        known(layers, layer)?;
        within("its gap on a layer", gap, &SIZE)?;
    }
    for (what, limit) in [
        ("its target length", pair.target_length_nm),
        ("its length tolerance", pair.length_tolerance_nm),
        ("its least length", pair.min_length_nm),
        ("its greatest length", pair.max_length_nm),
        ("its greatest skew", pair.max_skew_nm),
    ] {
        limit.map_or(Ok(()), |limit| within(what, limit, &LENGTH))?;
    }
    check(
        pair.length_tolerance_nm.is_none() || pair.target_length_nm.is_some(),
        || "it has a length tolerance without a target".to_owned(),
    )?;
    in_order(pair.min_length_nm, pair.max_length_nm)
}

fn length_match(group: &LengthMatch, nets: &HashSet<&String>) -> Check {
    check(!group.nets.is_empty(), || "it has no net".to_owned())?;
    let mut members = HashSet::new();
    for net in &group.nets {
        check(nets.contains(net), || {
            format!("the request has no net {}", shown(net))
        })?;
        check(members.insert(net), || {
            format!("it has the net {} twice", shown(net))
        })?;
    }
    let limits = [
        ("its least length", group.min_length_nm),
        ("its greatest length", group.max_length_nm),
        ("its greatest skew", group.max_skew_nm),
    ];
    check(limits.iter().any(|(_, limit)| limit.is_some()), || {
        "it has no limit".to_owned()
    })?;
    for (what, limit) in limits {
        limit.map_or(Ok(()), |limit| within(what, limit, &LENGTH))?;
    }
    in_order(group.min_length_nm, group.max_length_nm)
}

fn in_order(min: Option<i64>, max: Option<i64>) -> Check {
    check(min.zip(max).is_none_or(|(min, max)| min <= max), || {
        "its least length is above its greatest".to_owned()
    })
}
