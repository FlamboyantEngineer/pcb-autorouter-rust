use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::geometry::{
    Bounds, Geometry, crosses_boundary, distance_squared, inside, track_segment_legal,
};
use crate::protocol::{
    MoveReason, MovementEdit, MovementGeometry, MovementItem, MovementPosition, MovementScope, Net,
    Pass, Point, Request,
};

const MAX_SCOPE_ITEMS: usize = 512;
const MAX_MOVED_ITEMS: usize = 16;
const MAX_SEEDS: usize = 8;
const MAX_PROBES: usize = 48;
const MAX_DISPLACEMENT_NM: i64 = 5_000_000;

pub struct Candidate {
    pub request: Request,
    pub moves: Vec<MovementEdit>,
}

pub fn validate(
    request: &Request,
    valid_point: impl Fn(&Point) -> bool,
    valid_id: impl Fn(&str) -> bool,
) -> Result<(), String> {
    let Some(scope) = &request.movement else {
        return Ok(());
    };
    let [left, top, right, bottom] = scope.region;
    if scope.version != 1 {
        return Err("invalid movement version: it is 1".to_owned());
    }
    if !valid_point(&[left, top])
        || !valid_point(&[right, bottom])
        || left >= right
        || top >= bottom
        || !(1..=MAX_DISPLACEMENT_NM).contains(&scope.max_displacement_nm)
        || scope.items.len() > MAX_SCOPE_ITEMS
    {
        return Err("invalid movement region, displacement or item limit".to_owned());
    }
    let mut ids = HashSet::new();
    let mut obstacles = HashMap::<&str, Vec<_>>::new();
    let mut drills = HashMap::<&str, Vec<_>>::new();
    for item in &request.obstacles {
        if let Some(id) = item.item_id.as_deref() {
            obstacles.entry(id).or_default().push(item);
        }
    }
    for drill in &request.drills {
        if let Some(id) = drill.item_id.as_deref() {
            drills.entry(id).or_default().push(drill);
        }
    }
    for item in &scope.items {
        let refuse = |problem: &str| Err(format!("invalid movement item {}: {problem}", item.id));
        if !valid_id(&item.id) {
            return refuse("its id is empty or longer than 128 bytes");
        }
        if !ids.insert(&item.id) {
            return refuse("another item has this id");
        }
        if item.net.is_empty() {
            return refuse("it has no net");
        }
        if request.nets.iter().any(|net| net.name == item.net) {
            return refuse("its net is routed in this job");
        }
        let Some(projections) = obstacles.remove(item.id.as_str()) else {
            return refuse("no obstacle has it as its item_id");
        };
        if projections.iter().any(|obstacle| obstacle.net != item.net) {
            return refuse("its obstacle has another net");
        }
        if projections
            .iter()
            .any(|obstacle| obstacle.zone || obstacle.pad_id.is_some())
        {
            return refuse("its obstacle is a zone or a pad");
        }
        let position = item.position();
        if !position.points().iter().all(&valid_point) || !inside_scope(item, position, scope) {
            return refuse("it is not in the region");
        }
        match &item.geometry {
            MovementGeometry::Track {
                layer,
                start,
                end,
                width_nm,
            } => {
                let [obstacle] = projections[..] else {
                    return refuse("a track has one obstacle");
                };
                if obstacle.layer != *layer {
                    return refuse("its obstacle has another layer");
                }
                if !obstacle.straight_track.as_ref().is_some_and(|track| {
                    track.start == *start && track.end == *end && track.width_nm == *width_nm
                }) {
                    return refuse("the straight_track of its obstacle is missing or another one");
                }
                if drills.contains_key(item.id.as_str()) {
                    return refuse("a track has no drill");
                }
            }
            MovementGeometry::Via {
                at,
                layers,
                diameter_nm,
                drill_nm,
            } => {
                if request.layers.len() < 2 || *layers != request.layers {
                    return refuse("a via has all layers of the board, in their order");
                }
                let projected_layers: HashSet<_> = projections
                    .iter()
                    .map(|projection| &projection.layer)
                    .collect();
                if projections.len() != layers.len() || projected_layers.len() != layers.len() {
                    return refuse("a via has one obstacle on each layer");
                }
                if projections
                    .iter()
                    .any(|projection| projection.straight_track.is_some())
                {
                    return refuse("the obstacle of a via has no straight_track");
                }
                if !(1..=20_000_000).contains(diameter_nm) || drill_nm >= diameter_nm {
                    return refuse("invalid diameter or drill size");
                }
                let Some([drill]) = drills.get(item.id.as_str()).map(Vec::as_slice) else {
                    return refuse("a via has one drill with its id as item_id");
                };
                if drill.net != item.net || drill.at != *at || drill.diameter_nm != *drill_nm {
                    return refuse("its drill has another net, place or diameter");
                }
            }
        }
    }
    Ok(())
}

impl MovementItem {
    fn position(&self) -> MovementPosition {
        match self.geometry {
            MovementGeometry::Track { start, end, .. } => MovementPosition::Track { start, end },
            MovementGeometry::Via { at, .. } => MovementPosition::Via { at },
        }
    }

    fn radius(&self) -> i64 {
        let diameter = match self.geometry {
            MovementGeometry::Track { width_nm, .. } => width_nm,
            MovementGeometry::Via { diameter_nm, .. } => diameter_nm,
        };
        diameter / 2 + diameter % 2
    }
}

impl MovementPosition {
    fn points(self) -> [Point; 2] {
        match self {
            Self::Track { start, end } => [start, end],
            Self::Via { at } => [at, at],
        }
    }
}

fn inside_scope(item: &MovementItem, position: MovementPosition, scope: &MovementScope) -> bool {
    let radius = item.radius();
    if !(1..=10_000_000).contains(&radius) {
        return false;
    }
    let [left, top, right, bottom] = scope.region;
    position.points().iter().all(|&[x, y]| {
        (left + radius..=right - radius).contains(&x)
            && (top + radius..=bottom - radius).contains(&y)
    })
}

fn difference(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

fn translate(point: Point, delta: Point) -> Point {
    [point[0] + delta[0], point[1] + delta[1]]
}

fn length_squared([x, y]: Point) -> i128 {
    i128::from(x).pow(2) + i128::from(y).pow(2)
}

fn cross([x, y]: Point, [u, v]: Point) -> i128 {
    i128::from(x) * i128::from(v) - i128::from(y) * i128::from(u)
}

type Node<'a> = (&'a str, Point);

struct Joint {
    tracks: Vec<usize>,
    vias: Vec<usize>,
}

fn joints<'a>(
    items: &'a [MovementItem],
    positions: &[MovementPosition],
    net: &'a str,
) -> BTreeMap<Node<'a>, Joint> {
    let mut joints = BTreeMap::new();
    for (index, (item, &position)) in items.iter().zip(positions).enumerate() {
        if item.net != net {
            continue;
        }
        let mut add = |layer: &'a str, point, via| {
            let joint = joints.entry((layer, point)).or_insert_with(|| Joint {
                tracks: Vec::new(),
                vias: Vec::new(),
            });
            if via {
                joint.vias.push(index);
            } else {
                joint.tracks.push(index);
            }
        };
        match (&item.geometry, position) {
            (MovementGeometry::Track { layer, .. }, MovementPosition::Track { start, end }) => {
                add(layer, start, false);
                add(layer, end, false);
            }
            (MovementGeometry::Via { layers, .. }, MovementPosition::Via { at }) => {
                for layer in layers {
                    add(layer, at, true);
                }
            }
            _ => unreachable!(),
        }
    }
    joints
}

fn pinned(request: &Request, movable: &HashSet<&str>, (layer, at): Node<'_>, net: &str) -> bool {
    request.obstacles.iter().any(|obstacle| {
        if obstacle
            .item_id
            .as_deref()
            .is_some_and(|id| movable.contains(id))
            || obstacle.net != net
            || obstacle.layer != layer
        {
            return false;
        }
        let bounds = Bounds::polygon(&obstacle.polygon);
        (bounds.min[0]..=bounds.max[0]).contains(&at[0])
            && (bounds.min[1]..=bounds.max[1]).contains(&at[1])
    })
}

fn plan(
    request: &Request,
    scope: &MovementScope,
    current: &[MovementPosition],
    seed: usize,
    delta: Point,
) -> Option<Vec<MovementPosition>> {
    let item = &scope.items[seed];
    let joints = joints(&scope.items, current, &item.net);
    let movable = scope.items.iter().map(|item| item.id.as_str()).collect();
    let mut moving_nodes = BTreeSet::new();
    match (&item.geometry, current[seed]) {
        (MovementGeometry::Track { layer, .. }, MovementPosition::Track { start, end }) => {
            let direction = difference(end, start);
            if cross(direction, delta) == 0 {
                return None;
            }
            let mut chain = vec![seed];
            let mut visited = BTreeSet::new();
            while let Some(index) = chain.pop() {
                if !visited.insert(index) {
                    continue;
                }
                if visited.len() > MAX_MOVED_ITEMS {
                    return None;
                }
                for point in current[index].points() {
                    let node = (layer.as_str(), point);
                    let joint = &joints[&node];
                    if !joint.vias.is_empty()
                        || joint.tracks.len() != 2
                        || pinned(request, &movable, node, &item.net)
                    {
                        return None;
                    }
                    moving_nodes.insert(node);
                    chain.extend(joint.tracks.iter().copied().filter(|&peer| {
                        let [a, b] = current[peer].points();
                        peer != index && cross(direction, difference(b, a)) == 0
                    }));
                }
            }
        }
        (MovementGeometry::Via { layers, .. }, MovementPosition::Via { at }) => {
            for (index, layer) in layers.iter().enumerate() {
                let node = (layer.as_str(), at);
                let joint = &joints[&node];
                let outer = index == 0 || index + 1 == layers.len();
                if joint.vias.as_slice() != [seed]
                    || joint.tracks.len() > 1
                    || (outer && joint.tracks.is_empty())
                    || pinned(request, &movable, node, &item.net)
                {
                    return None;
                }
                moving_nodes.insert(node);
            }
        }
        _ => return None,
    }

    let shifted = moving_nodes
        .iter()
        .map(|&node| (node, translate(node.1, delta)))
        .collect();
    shift(request, scope, current, seed, delta, &shifted).or_else(|| {
        let slid = slide(scope, current, seed, delta, &moving_nodes, &joints)?;
        shift(request, scope, current, seed, delta, &slid)
    })
}

/// Where the ends of a track go when it shifts by `delta` and each end stays on the line of the track that it meets
/// there. That one gets longer or shorter and keeps its direction.
fn slide<'a>(
    scope: &MovementScope,
    current: &[MovementPosition],
    seed: usize,
    delta: Point,
    nodes: &BTreeSet<Node<'a>>,
    joints: &BTreeMap<Node<'a>, Joint>,
) -> Option<BTreeMap<Node<'a>, Point>> {
    let MovementGeometry::Track { .. } = scope.items[seed].geometry else {
        return None;
    };
    let [start, end] = current[seed].points();
    let direction = difference(end, start);
    let mut slid = BTreeMap::new();
    for &node in nodes {
        // A node of a longer straight chain is not an end of the seed, or has a peer in line with it.
        let peer = joints[&node].tracks.iter().find(|&&peer| peer != seed)?;
        let [a, b] = current[*peer].points();
        let far = if a == node.1 { b } else { a };
        let line = difference(node.1, far);
        let across = cross(direction, line);
        if across == 0 || ![start, end].contains(&node.1) {
            return None;
        }
        let along = |value: i64| {
            let product = i128::from(value) * cross(direction, delta);
            (product % across == 0).then(|| i64::try_from(product / across).ok())?
        };
        let to = translate(node.1, [along(line[0])?, along(line[1])?]);
        if dot(difference(to, far), line) <= 0 {
            return None;
        }
        slid.insert(node, to);
    }
    let at = |point| {
        slid.iter()
            .find(|(node, _)| node.1 == point)
            .map(|(_, to)| *to)
    };
    (dot(difference(at(end)?, at(start)?), direction) > 0).then_some(slid)
}

fn dot([x, y]: Point, [u, v]: Point) -> i128 {
    i128::from(x) * i128::from(u) + i128::from(y) * i128::from(v)
}

/// The new positions when joints move as told.
fn shift(
    request: &Request,
    scope: &MovementScope,
    current: &[MovementPosition],
    seed: usize,
    delta: Point,
    moving_nodes: &BTreeMap<Node<'_>, Point>,
) -> Option<Vec<MovementPosition>> {
    let mut planned = current.to_vec();
    let max_distance = i128::from(scope.max_displacement_nm).pow(2);
    let mut moved = 0;
    let at_via = matches!(scope.items[seed].geometry, MovementGeometry::Via { .. });
    let budget_point = |before, after| length_squared(difference(before, after)) <= max_distance;
    for (index, item) in scope.items.iter().enumerate() {
        if item.net != scope.items[seed].net {
            continue;
        }
        let after = match (&item.geometry, current[index]) {
            (MovementGeometry::Track { layer, .. }, MovementPosition::Track { start, end }) => {
                let move_endpoint = |point| {
                    if let Some(&to) = moving_nodes.get(&(layer.as_str(), point)) {
                        to
                    } else {
                        point
                    }
                };
                let line = difference(end, start);
                let start = move_endpoint(start);
                let end = move_endpoint(end);
                let after = MovementPosition::Track { start, end };
                if after != current[index] {
                    let to = difference(end, start);
                    // A track keeps the direction of those that it meets. A chamfer that is shorter than the shift would
                    // turn around. At a via they may turn, and the corners are checked below.
                    let turned = cross(line, to) != 0 || dot(line, to) <= 0;
                    if turned && !at_via
                        || !track_segment_legal(request, &item.net, layer, start, end)
                    {
                        return None;
                    }
                }
                after
            }
            (MovementGeometry::Via { .. }, MovementPosition::Via { at }) if index == seed => {
                let at = translate(at, delta);
                if !request.on_via_grid(at) {
                    return None;
                }
                MovementPosition::Via { at }
            }
            _ => continue,
        };
        if after == current[index] {
            continue;
        }
        moved += 1;
        if moved > MAX_MOVED_ITEMS
            || !inside_scope(item, after, scope)
            || !item
                .position()
                .points()
                .into_iter()
                .zip(after.points())
                .all(|(before, after)| budget_point(before, after))
        {
            return None;
        }
        planned[index] = after;
    }
    (moved != 0 && (!at_via || corners_kept(request, scope, current, &planned))).then_some(planned)
}

/// Whether no corner of a changed track is sharper than before and than 45 degrees.
fn corners_kept(
    request: &Request,
    scope: &MovementScope,
    current: &[MovementPosition],
    planned: &[MovementPosition],
) -> bool {
    let places: HashMap<_, _> = scope
        .items
        .iter()
        .zip(current.iter().zip(planned))
        .map(|(item, positions)| (item.id.as_str(), positions))
        .collect();
    let line = |[a, b]: [Point; 2], from: Point| {
        let far = if a == from { b } else { a };
        [far[0] - from[0], far[1] - from[1]]
    };
    // The cosine of the turn from one track into the other, 1 for straight on.
    let turn = |a: Point, b: Point| {
        -(dot(a, b) as f64)
            / ((length_squared(a) as f64).sqrt() * (length_squared(b) as f64).sqrt())
    };
    scope.items.iter().enumerate().all(|(index, item)| {
        let MovementGeometry::Track { layer, .. } = &item.geometry else {
            return true;
        };
        if current[index] == planned[index] {
            return true;
        }
        let (before, after) = (current[index].points(), planned[index].points());
        let peers = request.obstacles.iter().filter(|obstacle| {
            obstacle.net == item.net
                && obstacle.layer == *layer
                && obstacle.item_id.as_ref() != Some(&item.id)
        });
        peers
            .filter_map(|obstacle| {
                let track = obstacle.straight_track.as_ref()?;
                let moved = obstacle.item_id.as_deref().and_then(|id| places.get(id));
                Some(
                    moved.map_or([[track.start, track.end]; 2], |(before, after)| {
                        [before.points(), after.points()]
                    }),
                )
            })
            .all(|[peer_before, peer_after]| {
                (0..2).all(|end| {
                    let Some(peer_end) = (0..2).find(|&other| peer_before[other] == before[end])
                    else {
                        return true;
                    };
                    let was = turn(line(before, before[end]), line(peer_before, before[end]));
                    let now = turn(
                        line(after, after[end]),
                        line(peer_after, peer_after[peer_end]),
                    );
                    now + 1e-9 >= was.min(std::f64::consts::FRAC_1_SQRT_2)
                })
            })
    })
}

fn overlay(
    base: &Request,
    scope: &MovementScope,
    planned: &[MovementPosition],
    previous: &[MovementEdit],
    reason: MoveReason,
) -> Option<Candidate> {
    let mut changes = HashMap::new();
    let previous: HashMap<_, _> = previous
        .iter()
        .map(|edit| (edit.id.as_str(), edit))
        .collect();
    let mut moves = Vec::new();
    for (item, &after) in scope.items.iter().zip(planned) {
        if after == item.position() {
            continue;
        }
        changes.insert(item.id.as_str(), (item, after));
        let previous_reason = previous
            .get(item.id.as_str())
            .filter(|edit| edit.after == after)
            .map_or(reason, |edit| edit.reason);
        moves.push(MovementEdit {
            id: item.id.clone(),
            fingerprint: item.fingerprint.clone(),
            reason: previous_reason,
            after,
        });
    }
    if changes.len() > MAX_MOVED_ITEMS {
        return None;
    }
    if !contacts_preserved(base, scope, planned, &changes) {
        return None;
    }

    let mut request = base.clone();
    let mut clearances = HashMap::new();
    for obstacle in &mut request.obstacles {
        let Some(&(item, after)) = obstacle.item_id.as_deref().and_then(|id| changes.get(id))
        else {
            continue;
        };
        let clearance = clearances.entry(item.id.as_str()).or_insert(0);
        *clearance = (*clearance).max(obstacle.clearance_nm);
        match after {
            MovementPosition::Track { start, end } => {
                let track = obstacle.straight_track.as_mut()?;
                track.start = start;
                track.end = end;
                let bounds = Bounds::between(start, end).grow(item.radius());
                let [x, y] = bounds.min;
                let [right, bottom] = bounds.max;
                obstacle.polygon = vec![[x, y], [right, y], [right, bottom], [x, bottom]];
            }
            MovementPosition::Via { at } => {
                let delta = difference(at, item.position().points()[0]);
                for point in &mut obstacle.polygon {
                    *point = translate(*point, delta);
                }
            }
        }
    }
    for drill in &mut request.drills {
        if let Some(&(_, MovementPosition::Via { at })) =
            drill.item_id.as_deref().and_then(|id| changes.get(id))
        {
            drill.at = at;
        }
    }

    // Retain all moved copper for cross-net checks. Remove moved holes from the
    // probe index so each via cannot reuse its own hole to bypass copper checks.
    let mut probe = request.clone();
    probe.drills.retain(|drill| {
        drill
            .item_id
            .as_deref()
            .is_none_or(|id| !changes.contains_key(id))
    });
    let geometry = Geometry::new(&probe);
    for (&id, &(item, after)) in &changes {
        let mut net = Net {
            layer_widths_nm: BTreeMap::new(),
            fallback_layers: None,
            name: item.net.clone(),
            pass: Pass::Other,
            width_nm: 0,
            clearance_nm: clearances[id],
            via_diameter_nm: 0,
            via_drill_nm: 0,
            allowed_layers: None,
            groups: Vec::new(),
            decoupling: Vec::new(),
            length_offset_nm: 0,
        };
        match (&item.geometry, after) {
            (
                MovementGeometry::Track {
                    layer, width_nm, ..
                },
                MovementPosition::Track { start, end },
            ) => {
                net.width_nm = *width_nm;
                let layer = base.layers.iter().position(|name| name == layer)?;
                if !geometry.track_clear(&net, layer, start, end) {
                    return None;
                }
            }
            (
                MovementGeometry::Via {
                    diameter_nm,
                    drill_nm,
                    ..
                },
                MovementPosition::Via { at },
            ) => {
                net.via_diameter_nm = *diameter_nm;
                net.via_drill_nm = *drill_nm;
                if !geometry.via_clear(&net, at)
                    || request.drills.iter().any(|drill| {
                        drill.item_id.as_deref() != Some(id)
                            && !crate::geometry::drills_separate(
                                at,
                                *drill_nm,
                                drill.at,
                                drill.diameter_nm,
                                base.min_hole_to_hole_nm,
                            )
                    })
                {
                    return None;
                }
            }
            _ => return None,
        }
    }
    moves.sort_by(|a, b| a.id.cmp(&b.id));
    Some(Candidate { request, moves })
}

fn pair_joint(
    a: MovementPosition,
    b: MovementPosition,
    radii: i64,
) -> Result<Option<(usize, usize)>, ()> {
    let [start, end] = a.points();
    let [other_start, other_end] = b.points();
    if distance_squared(start, end, other_start, other_end) > (radii as f64).powi(2) {
        return Ok(None);
    }
    let len = |point: MovementPosition| match point {
        MovementPosition::Via { .. } => 1,
        MovementPosition::Track { .. } => 2,
    };
    let mut contact = None;
    for (i, point) in a.points().into_iter().take(len(a)).enumerate() {
        for (j, peer) in b.points().into_iter().take(len(b)).enumerate() {
            if point == peer && contact.replace((i, j)).is_some() {
                return Err(());
            }
        }
    }
    contact.map(Some).ok_or(())
}

fn same_joint(
    before: MovementPosition,
    after: MovementPosition,
    other_before: MovementPosition,
    other_after: MovementPosition,
    radii: i64,
) -> bool {
    pair_joint(before, other_before, radii)
        .is_ok_and(|joint| pair_joint(after, other_after, radii) == Ok(joint))
}

fn contacts_preserved(
    base: &Request,
    scope: &MovementScope,
    planned: &[MovementPosition],
    changes: &HashMap<&str, (&MovementItem, MovementPosition)>,
) -> bool {
    let authorized: HashMap<_, _> = scope
        .items
        .iter()
        .zip(planned)
        .map(|(item, &after)| (item.id.as_str(), (item, after)))
        .collect();
    for (&id, &(item, after)) in changes {
        let before = item.position();
        for obstacle in base.obstacles.iter().filter(|obstacle| {
            obstacle.net == item.net
                && obstacle.item_id.as_deref() != Some(id)
                && match &item.geometry {
                    MovementGeometry::Track { layer, .. } => *layer == obstacle.layer,
                    MovementGeometry::Via { .. } => true,
                }
        }) {
            if let Some(&(peer, peer_after)) = obstacle
                .item_id
                .as_deref()
                .and_then(|id| authorized.get(id))
            {
                if !same_joint(
                    before,
                    after,
                    peer.position(),
                    peer_after,
                    item.radius() + peer.radius(),
                ) {
                    return false;
                }
            } else if let Some(track) = &obstacle.straight_track {
                let peer = MovementPosition::Track {
                    start: track.start,
                    end: track.end,
                };
                if !same_joint(
                    before,
                    after,
                    peer,
                    peer,
                    item.radius() + (track.width_nm + 1) / 2,
                ) {
                    return false;
                }
            } else {
                let touches = |a, b| {
                    inside(a, &obstacle.polygon)
                        || inside(b, &obstacle.polygon)
                        || crosses_boundary(a, b, &obstacle.polygon, item.radius())
                };
                let [a, b] = before.points();
                let [c, d] = after.points();
                if (touches(a, b) || touches(c, d))
                    && (obstacle.zone
                        || matches!(before, MovementPosition::Via { .. })
                        || !((a == c && touches(a, a)) || (b == d && touches(b, b))))
                {
                    return false;
                }
            }
        }
    }
    true
}

fn current_positions(scope: &MovementScope, edits: &[MovementEdit]) -> Vec<MovementPosition> {
    let edits: HashMap<_, _> = edits
        .iter()
        .map(|edit| (edit.id.as_str(), edit.after))
        .collect();
    scope
        .items
        .iter()
        .map(|item| {
            edits
                .get(item.id.as_str())
                .copied()
                .unwrap_or_else(|| item.position())
        })
        .collect()
}

fn displacements(pitch: i64, limit: i64) -> impl Iterator<Item = Point> {
    let directions = [
        [1, 0],
        [-1, 0],
        [0, 1],
        [0, -1],
        [1, 1],
        [-1, 1],
        [1, -1],
        [-1, -1],
    ];
    let step = pitch.min(limit);
    let sizes = [1, 2, 4, 8].map(|times| (times * step).min(limit));
    let sizes = [sizes[0], sizes[1], sizes[2], sizes[3], limit];
    sizes
        .into_iter()
        .enumerate()
        .filter(move |&(index, amount)| index == 0 || amount > sizes[index - 1])
        .flat_map(move |(_, amount)| directions.map(|[x, y]| [x * amount, y * amount]))
        .filter(move |&delta| length_squared(delta) <= i128::from(limit).pow(2))
}

fn squared_gap(a: Bounds, b: Bounds) -> i128 {
    let gap = |i: usize| (a.min[i] - b.max[i]).max(b.min[i] - a.max[i]).max(0);
    length_squared([gap(0), gap(1)])
}

pub fn candidates<'a>(
    base: &'a Request,
    net: &'a Net,
    current_moves: &'a [MovementEdit],
    ranked_items: &'a [String],
) -> impl Iterator<Item = Candidate> + 'a {
    base.movement.iter().flat_map(move |scope| {
        let current = current_positions(scope, current_moves);
        let route_box = net
            .groups
            .iter()
            .flatten()
            .map(crate::protocol::Terminal::position)
            .fold(None, |bounds: Option<Bounds>, [x, y]| {
                Some(match bounds {
                    Some(bounds) => Bounds {
                        min: [bounds.min[0].min(x), bounds.min[1].min(y)],
                        max: [bounds.max[0].max(x), bounds.max[1].max(y)],
                    },
                    None => Bounds::between([x, y], [x, y]),
                })
            });
        let mut nearby = Vec::new();
        let ranks: HashMap<_, _> = ranked_items
            .iter()
            .enumerate()
            .map(|(rank, id)| (id.as_str(), rank))
            .collect();
        if let Some(route_box) = route_box {
            let radius = 2 * scope.max_displacement_nm + net.clearance_nm;
            for (seed, &position) in current.iter().enumerate() {
                let [start, end] = position.points();
                let gap = squared_gap(
                    route_box,
                    Bounds::between(start, end).grow(scope.items[seed].radius()),
                );
                let id = &scope.items[seed].id;
                let rank = ranks.get(id.as_str()).copied().unwrap_or(usize::MAX);
                if rank < usize::MAX || gap <= i128::from(radius).pow(2) {
                    nearby.push((rank, gap, id, seed));
                }
            }
        }
        nearby.sort();
        let directions = displacements(base.grid_nm, scope.max_displacement_nm).collect::<Vec<_>>();
        let trials = directions.into_iter().flat_map(move |delta| {
            nearby
                .iter()
                .take(MAX_SEEDS)
                .map(|&(_, _, _, seed)| (seed, delta))
                .collect::<Vec<_>>()
        });
        let mut seen = HashSet::new();
        trials
            .filter_map(move |(seed, delta)| plan(base, scope, &current, seed, delta))
            .filter(move |positions| seen.insert(positions.clone()))
            .take(MAX_PROBES)
            .filter_map(move |positions| {
                overlay(base, scope, &positions, current_moves, MoveReason::Shove)
            })
    })
}

fn total_length(positions: &[MovementPosition]) -> f64 {
    positions
        .iter()
        .map(|position| {
            let [a, b] = position.points();
            let [dx, dy] = difference(a, b);
            (dx as f64).hypot(dy as f64)
        })
        .sum()
}

/// Less movement than now: first all copper back where it was, then that of one net, then steps on the way back.
pub fn cleanup_candidates<'a>(
    base: &'a Request,
    current_moves: &'a [MovementEdit],
) -> impl Iterator<Item = Candidate> + 'a {
    put_back(base, current_moves).chain(steps_back(base, current_moves))
}

/// The net that made room necessary can be gone, because of its length for example.
fn put_back<'a>(
    base: &'a Request,
    current_moves: &'a [MovementEdit],
) -> impl Iterator<Item = Candidate> + 'a {
    base.movement.iter().flat_map(move |scope| {
        let current = current_positions(scope, current_moves);
        let nets: BTreeSet<_> = scope
            .items
            .iter()
            .zip(&current)
            .filter(|(item, position)| item.position() != **position)
            .map(|(item, _)| item.net.as_str())
            .collect();
        let single = nets.iter().copied().map(Some).filter(|_| nets.len() > 1);
        let choices: Vec<Option<&str>> = std::iter::once(None).chain(single).collect();
        choices.into_iter().filter_map(move |net| {
            let planned: Vec<_> = scope
                .items
                .iter()
                .zip(&current)
                .map(|(item, &position)| {
                    if net.is_none_or(|net| net == item.net) {
                        item.position()
                    } else {
                        position
                    }
                })
                .collect();
            overlay(base, scope, &planned, current_moves, MoveReason::Cleanup)
        })
    })
}

fn steps_back<'a>(
    base: &'a Request,
    current_moves: &'a [MovementEdit],
) -> impl Iterator<Item = Candidate> + 'a {
    base.movement.iter().flat_map(move |scope| {
        let current = current_positions(scope, current_moves);
        let current_length = total_length(&current);
        let moved_ids: HashSet<_> = current_moves.iter().map(|edit| edit.id.as_str()).collect();
        let seeds: Vec<_> = scope
            .items
            .iter()
            .enumerate()
            .filter_map(|(index, item)| moved_ids.contains(item.id.as_str()).then_some(index))
            .collect();
        displacements(base.grid_nm, scope.max_displacement_nm)
            .take(8)
            .flat_map(move |delta| seeds.iter().map(|&seed| (seed, delta)).collect::<Vec<_>>())
            .filter_map(move |(seed, delta)| {
                let planned = plan(base, scope, &current, seed, delta)?;
                if total_length(&planned) >= current_length - 1.0
                    || planned
                        .iter()
                        .zip(&current)
                        .zip(&scope.items)
                        .any(|((a, b), item)| a != b && !moved_ids.contains(item.id.as_str()))
                {
                    return None;
                }
                Some(planned)
            })
            .take(MAX_PROBES)
            .filter_map(move |positions| {
                overlay(base, scope, &positions, current_moves, MoveReason::Cleanup)
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{Value, json};

    #[expect(
        clippy::needless_pass_by_value,
        reason = "JSON values go into the request"
    )]
    fn scope(items: Vec<Value>, obstacles: Vec<Value>, drills: Vec<Value>) -> Request {
        let request = serde_json::from_value(json!({
            "version": 1,
            "backend": "cpu",
            "grid_nm": 100_000,
            "layers": ["F.Cu", "B.Cu"],
            "routing_layers": ["F.Cu", "B.Cu"],
            "outline": [[0,0],[6_000_000,0],[6_000_000,6_000_000],[0,6_000_000]],
            "obstacles": obstacles,
            "drills": drills,
            "nets": [{
                "name": "signal", "pass": "other", "width_nm": 100_000,
                "clearance_nm": 40_000, "via_diameter_nm": 200_000,
                "via_drill_nm": 80_000,
                "groups": [
                    [{"x_nm": 2_000_000, "y_nm": 1_500_000, "layers": ["F.Cu"]}],
                    [{"x_nm": 2_000_000, "y_nm": 2_500_000, "layers": ["F.Cu"]}]
                ]
            }],
            "movement": {
                "version": 1, "region": [500_000,500_000,5_500_000,5_500_000],
                "max_displacement_nm": 250_000, "items": items
            }
        }))
        .unwrap();
        crate::validate::validate(&request).unwrap();
        request
    }

    fn box_around(a: Point, b: Point, radius: i64) -> [Point; 4] {
        let bounds = Bounds::between(a, b).grow(radius);
        let [x, y] = bounds.min;
        let [right, bottom] = bounds.max;
        [[x, y], [right, y], [right, bottom], [x, bottom]]
    }

    fn track(id: &str, layer: &str, a: Point, b: Point) -> (Value, Value) {
        let straight_track = json!({"start": a, "end": b, "width_nm": 100_000});
        (
            json!({
                "id": id, "fingerprint": format!("fingerprint-{id}"), "kind": "track",
                "net": "collateral", "layer": layer, "start": a, "end": b, "width_nm": 100_000
            }),
            json!({
                "item_id": id, "net": "collateral", "layer": layer, "clearance_nm": 40_000,
                "polygon": box_around(a, b, 50_000), "straight_track": straight_track
            }),
        )
    }

    fn chain() -> Request {
        let endpoints = [
            [1_000_000, 1_000_000],
            [2_000_000, 2_000_000],
            [3_000_000, 2_000_000],
            [4_000_000, 2_000_000],
            [5_000_000, 3_000_000],
        ];
        let (items, obstacles) = endpoints
            .windows(2)
            .enumerate()
            .map(|(index, pair)| track(&format!("segment-{index}"), "F.Cu", pair[0], pair[1]))
            .unzip();
        scope(items, obstacles, Vec::new())
    }

    fn via() -> Request {
        let at = [2_000_000, 2_000_000];
        let (front, front_copper) = track("front", "F.Cu", [1_000_000, 2_000_000], at);
        let (back, back_copper) = track("back", "B.Cu", [1_000_000, 2_000_000], at);
        let item = json!({
            "id": "via", "fingerprint": "fingerprint-via", "net": "collateral", "kind": "via",
            "at": at, "diameter_nm": 220_000, "drill_nm": 100_000, "layers": ["F.Cu", "B.Cu"]
        });
        let mut obstacles = vec![front_copper, back_copper];
        for layer in ["F.Cu", "B.Cu"] {
            obstacles.push(json!({
                "item_id": "via", "net": "collateral", "layer": layer,
                "polygon": box_around(at, at, 110_000)
            }));
        }
        scope(
            vec![front, back, item],
            obstacles,
            vec![json!({
                "item_id":"via", "net":"collateral", "at": at, "diameter_nm": 100_000, "reusable": true
            })],
        )
    }

    #[test]
    fn track_chain_translates_in_one_overlay_with_stationary_outer_anchors() {
        let request = chain();
        let translated = candidates(&request, &request.nets[0], &[], &[])
            .find(|candidate| {
                candidate.moves.iter().any(|edit| {
                    edit.id == "segment-1" && edit.after.points()[0] == [2_100_000, 2_100_000]
                })
            })
            .unwrap();
        assert_eq!(translated.moves.len(), 4);
        let positions: Vec<_> = translated
            .request
            .obstacles
            .iter()
            .map(|obstacle| obstacle.straight_track.as_ref().unwrap())
            .collect();
        assert_eq!(positions[0].start, [1_000_000, 1_000_000]);
        assert_eq!(positions[3].end, [5_000_000, 3_000_000]);
        assert_eq!(positions[1].end, [3_100_000, 2_100_000]);
        for pair in positions.windows(2) {
            assert_eq!(pair[0].end, pair[1].start);
        }
        assert_eq!(
            request.obstacles[1].straight_track.as_ref().unwrap().start,
            [2_000_000, 2_000_000]
        );
    }

    #[test]
    fn via_translation_carries_copper_and_drill_and_cleanup_shortens_it() {
        let request = via();
        let at = [2_100_000, 2_000_000];
        let translated = candidates(&request, &request.nets[0], &[], &[])
            .find(|candidate| candidate.request.drills[0].at == at)
            .unwrap();
        assert_eq!(translated.moves.len(), 3);
        assert_eq!(
            translated.request.obstacles[2].polygon,
            box_around(at, at, 110_000)
        );
        assert_eq!(
            translated.request.obstacles[3].polygon,
            box_around(at, at, 110_000)
        );
        for track in &translated.request.obstacles[..2] {
            assert_eq!(track.straight_track.as_ref().unwrap().end, at);
        }
        assert!(
            cleanup_candidates(&request, &translated.moves)
                .any(|candidate| candidate.moves.is_empty())
        );
    }

    #[test]
    fn movement_rejects_fixed_anchors_excess_displacement_and_foreign_drills() {
        let mut request = chain();
        request.movement.as_mut().unwrap().items.remove(0);
        crate::validate::validate(&request).unwrap();
        assert!(
            candidates(&request, &request.nets[0], &[], &[])
                .next()
                .is_none()
        );

        let mut request = via();
        request.movement.as_mut().unwrap().max_displacement_nm = 100_000;
        request.drills.push(
            serde_json::from_value(json!({
                "net": "fixed", "at": [2_150_000,2_000_000], "diameter_nm": 60_000
            }))
            .unwrap(),
        );
        let scope = request.movement.as_ref().unwrap();
        let current = current_positions(scope, &[]);
        assert!(plan(&request, scope, &current, 2, [200_000, 0]).is_none());
        assert!(plan(&request, scope, &current, 2, [50_000, 0]).is_none());
        let allowed = plan(&request, scope, &current, 2, [100_000, 0]).unwrap();
        assert!(overlay(&request, scope, &allowed, &[], MoveReason::Shove).is_none());
        assert_eq!(request.drills[0].at, [2_000_000, 2_000_000]);
    }

    #[test]
    fn a_via_does_not_turn_the_track_that_it_takes_along() {
        let at = [2_000_000, 2_200_000];
        let bend = [1_800_000, 2_000_000];
        let (lead, lead_copper) = track("lead", "F.Cu", [1_000_000, 2_000_000], bend);
        let (front, front_copper) = track("front", "F.Cu", bend, at);
        let (back, back_copper) = track("back", "B.Cu", [1_000_000, 1_200_000], at);
        let mut request = via();
        let mut value = serde_json::to_value(&request).unwrap();
        value["movement"]["items"][0] = lead;
        value["movement"]["items"][1] = front;
        value["movement"]["items"][2]["at"] = json!(at);
        value["movement"]["items"]
            .as_array_mut()
            .unwrap()
            .push(back);
        value["movement"]["max_displacement_nm"] = json!(1_000_000);
        let land = |layer: &str| {
            json!({"item_id": "via", "net": "collateral", "layer": layer,
                "polygon": box_around(at, at, 110_000)})
        };
        value["obstacles"] = json!([
            lead_copper,
            front_copper,
            back_copper,
            land("F.Cu"),
            land("B.Cu")
        ]);
        value["drills"][0]["at"] = json!(at);
        request = serde_json::from_value(value).unwrap();
        crate::validate::validate(&request).unwrap();
        let scope = request.movement.as_ref().unwrap();
        let current = current_positions(scope, &[]);
        // Past the bend, the short track points backwards.
        assert!(plan(&request, scope, &current, 2, [-300_000, -300_000]).is_none());
        assert!(plan(&request, scope, &current, 2, [-100_000, -100_000]).is_some());
    }

    #[test]
    fn router_recovers_a_blocked_terminal_and_only_commits_the_working_overlay() {
        let mut request = via();
        request.nets[0].groups[0][0].x_nm = 2_100_000;
        request.nets[0].groups[0][0].y_nm = 2_000_000;
        request.nets[0].groups[1][0].x_nm = 3_100_000;
        request.nets[0].groups[1][0].y_nm = 2_000_000;

        let mut fixed = request.clone();
        fixed.movement = None;
        let route = |request: &Request| {
            crate::route::Job::new(crate::protocol::Backend::Cpu)
                .unwrap()
                .route(request, &mut |_| {})
                .unwrap()
        };
        let blocked = route(&fixed);
        assert_eq!(blocked.unresolved.len(), 1);
        assert_eq!(blocked.moves, []);

        let opened = route(&request);
        assert_eq!(opened.unresolved, []);
        assert_ne!(opened.tracks, []);
        assert_eq!(opened.moves.len(), 3);
        assert_eq!(opened.movement_version, Some(1));
        assert_eq!(request.drills[0].at, [2_000_000, 2_000_000]);
    }
}
