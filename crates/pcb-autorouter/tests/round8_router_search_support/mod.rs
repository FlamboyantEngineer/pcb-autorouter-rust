//! Made-up boards and an independent check of the copper that comes back.
#![allow(dead_code, reason = "each test file uses its own part")]

use std::collections::BTreeMap;
use std::f64::consts::PI;

use pcb_autorouter::{
    Decoupling, DifferentialPair, Drill, Fanout, Net, Obstacle, Pass, Point, RefillRisk, Reply,
    Request, Terminal, route,
};

pub const MM: i64 = 1_000_000;
pub const F: &str = "F.Cu";
pub const B: &str = "B.Cu";

pub fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Vec<Point> {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

/// An empty board of this size with 1 to 4 copper layers.
pub fn board(width: i64, height: i64, layers: usize) -> Request {
    let names: &[&str] = match layers {
        1 => &[F],
        2 => &[F, B],
        3 => &[F, "In1.Cu", B],
        _ => &[F, "In1.Cu", "In2.Cu", B],
    };
    Request::new(
        rect(0, 0, width, height),
        names.iter().map(|&name| name.to_owned()).collect(),
    )
}

pub fn terminal(x: i64, y: i64, layer: &str) -> Terminal {
    Terminal {
        x_nm: x,
        y_nm: y,
        layers: vec![layer.to_owned()],
        ..Terminal::default()
    }
}

/// A net with one terminal in each group.
pub fn net(name: &str, pass: Pass, ends: Vec<Terminal>) -> Net {
    Net {
        name: name.to_owned(),
        pass,
        width_nm: 200_000,
        clearance_nm: 150_000,
        via_diameter_nm: 600_000,
        via_drill_nm: 300_000,
        groups: ends.into_iter().map(|end| vec![end]).collect(),
        ..Net::default()
    }
}

pub fn pair() -> Request {
    let mut request = board(40 * MM, 20 * MM, 2);
    for (index, name) in ["P", "N"].into_iter().enumerate() {
        let y = 5 * MM + index as i64 * 400_000;
        let ends = vec![terminal(5 * MM, y, F), terminal(35 * MM, y, F)];
        request.nets.push(net(name, Pass::Fast, ends));
    }
    request.differential_pairs.push(DifferentialPair {
        id: "PN".to_owned(),
        positive_net: "P".to_owned(),
        negative_net: "N".to_owned(),
        gap_nm: 200_000,
        ..DifferentialPair::default()
    });
    request
}

pub fn obstacle(net: &str, layer: &str, polygon: Vec<Point>) -> Obstacle {
    Obstacle {
        layer: layer.to_owned(),
        net: net.to_owned(),
        polygon,
        ..Obstacle::default()
    }
}

/// The two gaps force the search onto x - y = 3 mm and 4 mm in turn.
/// The finer track grid admits a single diagonal at 3.5 mm through both.
pub fn two_gaps() -> Request {
    let mut request = board(20 * MM, 12 * MM, 1);
    request.grid_nm = MM;
    request.track_grid_nm = Some([MM / 2; 2]);
    let ends = [[2, 2], [16, 8]].map(|[x, y]| terminal(x * MM, y * MM, F));
    request.nets.push(net("signal", Pass::Other, ends.into()));
    for [x0, y0, x1, y1] in [[0, 3, 5, 4], [6, 1, 10, 2], [4, 6, 9, 8], [12, 6, 16, 7]] {
        request
            .obstacles
            .push(obstacle("", F, rect(x0 * MM, y0 * MM, x1 * MM, y1 * MM)));
    }
    request
}

/// Puts a rectangular pad on the board and returns its terminal.
pub fn pad(
    request: &mut Request,
    id: &str,
    net: &str,
    [x, y]: Point,
    [half_width, half_height]: Point,
) -> Terminal {
    let polygon = rect(
        x - half_width,
        y - half_height,
        x + half_width,
        y + half_height,
    );
    request.obstacles.push(Obstacle {
        pad_id: Some(id.to_owned()),
        pad_contact: Some(polygon.clone()),
        ..obstacle(net, F, polygon)
    });
    Terminal {
        pad_id: Some(id.to_owned()),
        ..terminal(x, y, F)
    }
}

/// 16 nets between two rows of long pads at 0.5 mm pitch, 110 mm apart. The second row is `shift` higher.
pub fn bus(shift: i64, layers: usize) -> Request {
    let mut request = board(130 * MM, 110 * MM, layers);
    for bit in 0..16 {
        let name = format!("D{bit}");
        let ends = [(10, 20), (120, 20 + shift)].map(|(x, y)| Terminal {
            breakout_axis: Some([MM, 0]),
            ..pad(
                &mut request,
                &format!("U{x}.{bit}"),
                &name,
                [x * MM, y * MM + bit * 500_000],
                [700_000, 125_000],
            )
        });
        request.nets.push(Net {
            width_nm: 150_000,
            via_diameter_nm: 500_000,
            ..net(&name, Pass::Other, ends.into())
        });
    }
    request
}

/// Routes a request and checks everything that came back.
pub fn routed(request: &Request) -> Reply {
    let reply = route(request).unwrap();
    let errors = violations(request, &reply);
    assert!(errors.is_empty(), "{errors:#?}");
    reply
}

/// Routes a request and checks that no net is open.
pub fn complete(request: &Request) -> Reply {
    let reply = routed(request);
    assert!(reply.unresolved.is_empty(), "{:?}", reply.unresolved);
    reply
}

pub fn length(reply: &Reply) -> f64 {
    reply
        .tracks
        .iter()
        .map(|track| {
            ((track.start[0] - track.end[0]) as f64).hypot((track.start[1] - track.end[1]) as f64)
        })
        .sum()
}

struct Random(u64);

impl Random {
    fn bits(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn range(&mut self, first: i64, last: i64) -> i64 {
        first + (self.bits() % (last - first + 1) as u64) as i64
    }

    fn chance(&mut self, percent: i64) -> bool {
        self.range(0, 99) < percent
    }
}

/// A board that this seed makes up. Its size is `size` mm, plus or minus a half.
pub fn random(seed: u64, size: i64, most_nets: i64) -> Request {
    let mut random = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for _ in 0..5 {
        random.bits();
    }
    let r = &mut random;
    let grid = [100_000, 100_000, 50_000, 200_000, 250_000][r.range(0, 4) as usize];
    let corner = [
        r.range(-30_000_000, 30_000_000),
        r.range(-30_000_000, 30_000_000),
    ];
    let [width, height] = [(); 2].map(|()| r.range(size / 2, size * 3 / 2) * MM);
    let count = r.range(1, 4) as usize;
    let mut request = board(width, height, count);
    let names = request.layers.clone();
    let within = |[x, y]: Point| [corner[0] + x, corner[1] + y];
    request.outline = rect(0, 0, width, height).into_iter().map(within).collect();
    request.grid_nm = grid;
    if r.chance(40) {
        request.grid_origin_nm = [
            r.range(-9_000_000, 9_000_000),
            r.range(-9_000_000, 9_000_000),
        ];
    }
    if r.chance(30) {
        let pitch = [grid / [1, 2, 5][r.range(0, 2) as usize]; 2];
        request.track_grid_nm = Some(pitch);
    }
    if r.chance(20) {
        request.via_grid_nm = Some([grid * r.range(1, 3), grid * r.range(1, 3)]);
    }
    request.edge_clearance_nm = r.range(0, 3) * 100_000;
    request.min_hole_to_hole_nm = r.range(0, 3) * 150_000;
    request.max_ripups = r.range(0, 12) as usize;
    if r.chance(30) {
        let [x, y] = within([
            r.range(2 * MM, width - 2 * MM),
            r.range(2 * MM, height - 2 * MM),
        ]);
        request.cutouts.push(vec![
            [x, y],
            [x + 1_500_000, y],
            [x + 700_000, y + 1_800_000],
        ]);
    }
    let mut placed: Vec<Point> = Vec::new();
    for index in 0..r.range(1, most_nets) {
        let name = format!("N{index}");
        let ends = if r.chance(60) { 2 } else { r.range(1, 5) };
        let mut groups = Vec::new();
        for end in 0..ends {
            let place = (0..60).find_map(|_| {
                let mut at = within([
                    r.range(700_000, width - 700_000),
                    r.range(700_000, height - 700_000),
                ]);
                if r.chance(60) {
                    for (coordinate, origin) in at.iter_mut().zip(request.grid_origin_nm) {
                        *coordinate = (*coordinate - origin).div_euclid(grid) * grid + origin;
                    }
                }
                placed
                    .iter()
                    .all(|other| (0..2).any(|axis| (other[axis] - at[axis]).abs() > MM))
                    .then_some(at)
            });
            if let Some(at) = place {
                placed.push(at);
                let id = format!("P{index}.{end}");
                groups.push(vec![random_pad(r, &mut request, &names, &name, id, at)]);
            }
        }
        let pass = [Pass::Power, Pass::Fast, Pass::Other][r.range(0, 2) as usize];
        let via = r.range(4, 12) * 50_000;
        let mut decoupling = Vec::new();
        if pass == Pass::Power && groups.len() > 1 && r.chance(50) {
            let id = |group: &Vec<Terminal>| group[0].pad_id.clone().unwrap();
            decoupling.push(Decoupling {
                id: "pair".to_owned(),
                ic_pad_id: id(&groups[0]),
                capacitor_pad_id: id(&groups[1]),
            });
        }
        request.nets.push(Net {
            name,
            pass,
            width_nm: r.range(1, 6) * 50_000,
            clearance_nm: r.range(0, 4) * 50_000,
            via_diameter_nm: via,
            via_drill_nm: via / 2,
            groups,
            decoupling,
            ..Net::default()
        });
    }
    for _ in 0..r.range(0, 6) {
        let [x, y] = within([r.range(0, width), r.range(0, height)]);
        let size = [r.range(1, 30) * 100_000, r.range(1, 30) * 100_000];
        request.obstacles.push(Obstacle {
            clearance_nm: r.range(0, 3) * 100_000,
            zone: r.chance(10),
            ..obstacle(
                if r.chance(50) { "" } else { "OLD" },
                &names[r.range(0, count as i64 - 1) as usize],
                rect(x, y, x + size[0], y + size[1]),
            )
        });
    }
    if r.chance(20) {
        let [x, y] = corner;
        request.refill_risks.push(RefillRisk {
            layer: names[0].clone(),
            bounds: [x, y, x + width / 2, y + height / 2],
            penalty: r.range(1, 16_000) as u32,
            nets: Vec::new(),
        });
    }
    request
}

fn random_pad(
    r: &mut Random,
    request: &mut Request,
    names: &[String],
    net: &str,
    id: String,
    at: Point,
) -> Terminal {
    let through = r.chance(20);
    let [a, b] = [r.range(100, 400) * 1000, r.range(100, 400) * 1000];
    let angle = if r.chance(70) {
        0.0
    } else {
        r.range(0, 359) as f64 * PI / 180.0
    };
    let turned = |x: i64, y: i64| {
        let [x, y] = [x as f64, y as f64];
        [
            at[0] + (x * angle.cos() - y * angle.sin()).round() as i64,
            at[1] + (x * angle.sin() + y * angle.cos()).round() as i64,
        ]
    };
    let polygon = vec![turned(-a, -b), turned(a, -b), turned(a, b), turned(-a, b)];
    let layers = if through {
        names.to_vec()
    } else {
        vec![names[if r.chance(70) { 0 } else { names.len() - 1 }].clone()]
    };
    for layer in &layers {
        request.obstacles.push(Obstacle {
            pad_id: Some(id.clone()),
            pad_contact: Some(polygon.clone()),
            clearance_nm: r.range(0, 1) * 100_000,
            ..obstacle(net, layer, polygon.clone())
        });
    }
    if through {
        request.drills.push(Drill {
            at,
            diameter_nm: 200_000,
            net: net.to_owned(),
            reusable: true,
            land_diameter_nm: None,
            item_id: None,
        });
    }
    let fanout = if through {
        None
    } else if r.chance(15) {
        let direction = [[MM, 0], [0, MM], [-MM, 0], [0, -MM]][r.range(0, 3) as usize];
        Some(Fanout::Peripheral { direction })
    } else {
        let o = 500_000;
        let offsets = [[o, o], [-o, o], [o, -o], [-o, -o]];
        r.chance(15).then_some(Fanout::BgaInterior { offsets })
    };
    let tip = turned(MM, 0);
    Terminal {
        x_nm: at[0],
        y_nm: at[1],
        layers,
        pad_id: Some(id),
        breakout_axis: r.chance(30).then_some([tip[0] - at[0], tip[1] - at[1]]),
        fanout,
        ..Terminal::default()
    }
}

fn cross(a: Point, b: Point, c: Point) -> i128 {
    i128::from(b[0] - a[0]) * i128::from(c[1] - a[1])
        - i128::from(b[1] - a[1]) * i128::from(c[0] - a[0])
}

fn point_to_segment(p: Point, a: Point, b: Point) -> f64 {
    let [dx, dy] = [(b[0] - a[0]) as f64, (b[1] - a[1]) as f64];
    let [px, py] = [(p[0] - a[0]) as f64, (p[1] - a[1]) as f64];
    let squared = dx * dx + dy * dy;
    let t = if squared > 0.0 {
        ((px * dx + py * dy) / squared).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (px - t * dx).hypot(py - t * dy)
}

type Segment = (Point, Point);

fn gap((a, b): Segment, (c, d): Segment) -> f64 {
    let sides = |a, b, c, d| cross(a, b, c).signum() * cross(a, b, d).signum();
    if sides(a, b, c, d) < 0 && sides(c, d, a, b) < 0 {
        return 0.0;
    }
    point_to_segment(a, c, d)
        .min(point_to_segment(b, c, d))
        .min(point_to_segment(c, a, b))
        .min(point_to_segment(d, a, b))
}

fn sides(polygon: &[Point]) -> impl Iterator<Item = Segment> + '_ {
    let next = polygon.iter().cycle().skip(1);
    polygon.iter().copied().zip(next.copied())
}

fn covers(polygon: &[Point], p: Point) -> bool {
    let mut inside = false;
    for (a, b) in sides(polygon) {
        if point_to_segment(p, a, b) < 1.0 {
            return true;
        }
        if (a[1] > p[1]) != (b[1] > p[1]) && (cross(a, b, p) > 0) == (b[1] > a[1]) {
            inside = !inside;
        }
    }
    inside
}

fn polygon_gap(segment: Segment, polygon: &[Point]) -> f64 {
    if covers(polygon, segment.0) {
        return 0.0;
    }
    sides(polygon)
        .map(|side| gap(segment, side))
        .fold(f64::MAX, f64::min)
}

/// New copper of a net: a track on one layer, or a via on all of them.
struct Item<'a> {
    net: &'a Net,
    layer: Option<&'a str>,
    line: Segment,
    radius: f64,
}

/// What is wrong with the copper of a reply, by an independent check: clearances to copper, the
/// edge and holes, angles, layers, grids, and that each net that is not open is connected.
pub fn violations(request: &Request, reply: &Reply) -> Vec<String> {
    const TOLERANCE: f64 = 1.5;
    let mut errors = Vec::new();
    let nets: BTreeMap<_, _> = request
        .nets
        .iter()
        .map(|net| (net.name.as_str(), net))
        .collect();
    let pitch = request.track_grid_nm.unwrap_or([request.grid_nm; 2]);
    let on = |at: Point, pitch: Point| {
        (0..2).all(|axis| (at[axis] - request.grid_origin_nm[axis]).rem_euclid(pitch[axis]) == 0)
    };
    let mut items = Vec::new();
    for track in &reply.tracks {
        let net = nets[track.net.as_str()];
        let [dx, dy] = [0, 1].map(|axis| (track.end[axis] - track.start[axis]).abs());
        if track.width_nm != net.width_nm
            || dx + dy == 0
            || !(dx == 0 || dy == 0 || dx == dy)
            || !on(track.start, pitch) && !on(track.end, pitch)
            || !request.routing_layers.contains(&track.layer)
            || net
                .allowed_layers
                .as_ref()
                .is_some_and(|allowed| !allowed.contains(&track.layer))
        {
            errors.push(format!("shape, grid or layer: {track:?}"));
        }
        items.push(Item {
            net,
            layer: Some(&track.layer),
            line: (track.start, track.end),
            radius: track.width_nm as f64 / 2.0,
        });
    }
    for (index, via) in reply.vias.iter().enumerate() {
        let sites = request.via_grid_nm.unwrap_or([request.grid_nm; 2]);
        if !on(via.at, pitch) || !on(via.at, sites) {
            errors.push(format!("grid: {via:?}"));
        }
        let holes = request
            .drills
            .iter()
            .map(|drill| (drill.at, drill.diameter_nm));
        let vias = reply.vias[..index].iter().map(|via| (via.at, via.drill_nm));
        for (at, diameter) in holes.chain(vias) {
            let space = point_to_segment(via.at, at, at) - (diameter + via.drill_nm) as f64 / 2.0;
            if space < request.min_hole_to_hole_nm as f64 - TOLERANCE {
                errors.push(format!("hole at {at:?}: {via:?}"));
            }
        }
        items.push(Item {
            net: nets[via.net.as_str()],
            layer: None,
            line: (via.at, via.at),
            radius: via.diameter_nm as f64 / 2.0,
        });
    }
    for (index, item) in items.iter().enumerate() {
        let what = || format!("{} {:?} {:?}", item.net.name, item.layer, item.line);
        let own = item.net.clearance_nm;
        let edge = own.max(request.edge_clearance_nm) as f64 + item.radius - TOLERANCE;
        if !covers(&request.outline, item.line.0)
            || sides(&request.outline).any(|side| gap(item.line, side) < edge)
            || request
                .cutouts
                .iter()
                .any(|cutout| polygon_gap(item.line, cutout) < edge)
        {
            errors.push(format!("edge: {}", what()));
        }
        for other in &request.obstacles {
            let need = if other.zone || item.layer.is_some_and(|layer| layer != other.layer) {
                continue;
            } else if other.net != item.net.name {
                item.radius + own.max(other.clearance_nm) as f64
            } else if item.layer.is_none() && other.pad_id.is_some() {
                item.radius
            } else {
                continue;
            };
            if polygon_gap(item.line, &other.polygon) < need - TOLERANCE {
                errors.push(format!("copper of {:?}: {}", other.net, what()));
            }
        }
        for other in &items[..index] {
            let shared = item
                .layer
                .zip(other.layer)
                .is_none_or(|(first, second)| first == second);
            let need = item.radius + other.radius + own.max(other.net.clearance_nm) as f64;
            if shared
                && item.net.name != other.net.name
                && gap(item.line, other.line) < need - TOLERANCE
            {
                errors.push(format!("{} {:?}: {}", other.net.name, other.line, what()));
            }
        }
    }
    for net in &request.nets {
        if reply.unresolved.iter().all(|open| open.net != net.name) {
            let own: Vec<_> = items
                .iter()
                .filter(|item| item.net.name == net.name)
                .collect();
            if !connected(request, net, &own) {
                errors.push(format!("not connected: {}", net.name));
            }
        }
    }
    errors
}

fn root(parents: &mut [usize], mut index: usize) -> usize {
    while parents[index] != index {
        parents[index] = parents[parents[index]];
        index = parents[index];
    }
    index
}

fn connected(request: &Request, net: &Net, items: &[&Item<'_>]) -> bool {
    let groups = net.groups.len();
    let holes: Vec<_> = request
        .drills
        .iter()
        .filter(|drill| drill.reusable && drill.net == net.name)
        .map(|drill| drill.at)
        .collect();
    let mut parents: Vec<_> = (0..groups + items.len() + holes.len()).collect();
    let mut join = |a, b| {
        let (a, b) = (root(&mut parents, a), root(&mut parents, b));
        parents[a] = b;
    };
    for (index, item) in items.iter().enumerate() {
        for (other_index, other) in items[..index].iter().enumerate() {
            let shared = item
                .layer
                .zip(other.layer)
                .is_none_or(|(first, second)| first == second);
            if shared && gap(item.line, other.line) == 0.0 {
                join(groups + index, groups + other_index);
            }
        }
        for (hole, &at) in holes.iter().enumerate() {
            if gap(item.line, (at, at)) == 0.0 {
                join(groups + index, groups + items.len() + hole);
            }
        }
    }
    for (group, terminals) in net.groups.iter().enumerate() {
        for terminal in terminals {
            let at = [terminal.x_nm, terminal.y_nm];
            let on_pad = |layer: &str, end: Point| {
                request.obstacles.iter().any(|obstacle| {
                    obstacle.net == net.name
                        && obstacle.pad_id.is_some()
                        && obstacle.pad_id == terminal.pad_id
                        && obstacle.layer == layer
                        && covers(&obstacle.polygon, end)
                })
            };
            for (index, item) in items.iter().enumerate() {
                let touches = match item.layer {
                    Some(layer) => {
                        !terminal.via_only
                            && terminal.layers.iter().any(|name| name == layer)
                            && (gap(item.line, (at, at)) == 0.0
                                || on_pad(layer, item.line.0)
                                || on_pad(layer, item.line.1))
                    }
                    None => item.line.0 == at,
                };
                if touches {
                    join(group, groups + index);
                }
            }
            for (hole, _) in holes.iter().enumerate().filter(|(_, hole)| **hole == at) {
                join(group, groups + items.len() + hole);
            }
        }
    }
    let first = root(&mut parents, 0);
    (1..groups).all(|group| root(&mut parents, group) == first)
}
