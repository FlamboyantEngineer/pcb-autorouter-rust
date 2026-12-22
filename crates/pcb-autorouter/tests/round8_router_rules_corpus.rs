//! Routes many made-up boards with round sizes, where gaps of exactly the clearance are common, and checks the copper
//! with rules of its own. `CORPUS_JOBS` sets how many boards, and `CORPUS_OUT` a file for the replies, to compare two
//! versions of the router.

use std::fmt::Write as _;

use pcb_autorouter::{
    Backend, DifferentialPair, LengthMatch, MovementGeometry, MovementItem, MovementPosition,
    MovementScope, Net, Obstacle, Pass, Point, Polygon, Reply, Request, StraightTrack, Terminal,
    Track, route,
};

const MM: i64 = 1_000_000;
const SIZE: i64 = 14 * MM;

struct Random(u64);

impl Random {
    /// A multiple of `step` from `low` to `high`.
    fn pick(&mut self, low: i64, high: i64, step: i64) -> i64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        low + (self.0 % ((high - low) / step + 1) as u64) as i64 * step
    }

    fn chance(&mut self, percent: i64) -> bool {
        self.pick(1, 100, 1) <= percent
    }
}

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn pad(request: &mut Request, net: &str, at: Point, half: Point) -> Vec<Terminal> {
    let id = format!("pad{}", request.obstacles.len());
    let polygon = rect(
        at[0] - half[0],
        at[1] - half[1],
        at[0] + half[0],
        at[1] + half[1],
    );
    request.obstacles.push(Obstacle {
        layer: "F.Cu".into(),
        net: net.into(),
        pad_id: Some(id.clone()),
        pad_contact: Some(polygon.clone()),
        polygon,
        ..Obstacle::default()
    });
    vec![Terminal {
        x_nm: at[0],
        y_nm: at[1],
        layers: vec!["F.Cu".into()],
        pad_id: Some(id),
        ..Terminal::default()
    }]
}

/// Existing tracks of one net that can move: straight, a chamfer up, straight.
fn movable(request: &mut Request, random: &mut Random) {
    let (y, chamfer) = (
        random.pick(5 * MM, 9 * MM, 100_000),
        random.pick(200_000, MM, 100_000),
    );
    let ends = [
        [MM, y],
        [4 * MM, y],
        [4 * MM + chamfer, y + chamfer],
        [10 * MM, y + chamfer],
        [11 * MM, y + chamfer + MM],
    ];
    let mut items = Vec::new();
    for (index, edge) in ends.windows(2).enumerate() {
        let id = format!("old{index}");
        let (a, b) = (edge[0], edge[1]);
        request.obstacles.push(Obstacle {
            layer: "F.Cu".into(),
            item_id: Some(id.clone()),
            net: "OLD".into(),
            polygon: rect(
                a[0].min(b[0]) - 100_000,
                a[1].min(b[1]) - 100_000,
                a[0].max(b[0]) + 100_000,
                a[1].max(b[1]) + 100_000,
            ),
            clearance_nm: 200_000,
            straight_track: Some(StraightTrack {
                start: a,
                end: b,
                width_nm: 200_000,
            }),
            ..Obstacle::default()
        });
        items.push(MovementItem {
            fingerprint: id.clone(),
            id,
            net: "OLD".into(),
            geometry: MovementGeometry::Track {
                layer: "F.Cu".into(),
                start: a,
                end: b,
                width_nm: 200_000,
            },
        });
    }
    request.movement = Some(MovementScope {
        version: 1,
        region: [0, 0, SIZE, SIZE],
        max_displacement_nm: random.pick(500_000, 1_500_000, 500_000),
        items,
    });
}

fn board(seed: u64) -> Request {
    let mut random = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for _ in 0..5 {
        random.pick(0, 9, 1);
    }
    let layers = vec!["F.Cu".to_owned(), "B.Cu".to_owned()];
    let mut request = Request::new(rect(0, 0, SIZE, SIZE), layers);
    request.backend = Backend::Cpu;
    request.edge_clearance_nm = random.pick(0, 300_000, 100_000);
    request.min_hole_to_hole_nm = 200_000;
    if random.chance(50) {
        request.routing_layers.truncate(1);
    }
    let rule = random.pick(100_000, 200_000, 100_000);
    if random.chance(20) {
        movable(&mut request, &mut random);
    }
    if random.chance(40) {
        // A wall with a gap that takes one track with exactly the clearance.
        let (x, y) = (
            random.pick(4 * MM, 9 * MM, 100_000),
            random.pick(3 * MM, 11 * MM, 100_000),
        );
        let half = rule + rule / 2;
        for wall in [
            rect(x, -MM, x + MM, y - half),
            rect(x, y + half, x + MM, SIZE + MM),
        ] {
            if seed.is_multiple_of(2) {
                request.cutouts.push(wall);
            } else {
                request.obstacles.push(Obstacle {
                    layer: "F.Cu".into(),
                    net: "X".into(),
                    polygon: wall,
                    ..Obstacle::default()
                });
            }
        }
    }
    // Two rows of pads that face each other, each net with one pad in both.
    let count = random.pick(2, 9, 1);
    let pitch = random.pick(500_000, 1_000_000, 100_000);
    let half = [
        random.pick(200_000, 500_000, 50_000),
        (pitch - rule).min(400_000) / 2,
    ];
    let shift = random.pick(-2, 2, 1);
    let (left, right) = (
        [
            random.pick(1_500_000, 2_500_000, 50_000),
            random.pick(2 * MM, 5 * MM, 50_000),
        ],
        [
            random.pick(11 * MM, 12 * MM, 50_000),
            random.pick(2 * MM, 5 * MM, 50_000),
        ],
    );
    for index in 0..count {
        let name = format!("N{index}");
        let other = (index + shift).rem_euclid(count);
        let from = pad(
            &mut request,
            &name,
            [left[0], left[1] + index * pitch],
            half,
        );
        let to = pad(
            &mut request,
            &name,
            [right[0], right[1] + other * pitch],
            half,
        );
        request.nets.push(Net {
            name,
            pass: Pass::Other,
            width_nm: rule,
            clearance_nm: rule,
            via_diameter_nm: 500_000,
            via_drill_nm: 200_000,
            groups: vec![from, to],
            ..Net::default()
        });
    }
    if count > 3 && shift == 0 && random.chance(40) {
        request.differential_pairs.push(DifferentialPair {
            id: "pair".into(),
            positive_net: "N0".into(),
            negative_net: "N1".into(),
            gap_nm: rule,
            max_skew_nm: random.chance(50).then_some(200_000),
            ..DifferentialPair::default()
        });
    } else if random.chance(40) {
        for net in &mut request.nets[..2] {
            net.allowed_layers = Some(vec!["F.Cu".into()]);
        }
        request.length_matches.push(LengthMatch {
            nets: vec!["N0".into(), "N1".into()],
            max_skew_nm: Some(random.pick(50_000, 300_000, 50_000)),
            ..LengthMatch::default()
        });
    }
    request
}

fn point_to_segment(p: Point, [a, b]: [Point; 2]) -> f64 {
    let d = [0, 1].map(|axis| (b[axis] - a[axis]) as f64);
    let q = [0, 1].map(|axis| (p[axis] - a[axis]) as f64);
    let square = d[0] * d[0] + d[1] * d[1];
    let t = if square > 0.0 {
        ((q[0] * d[0] + q[1] * d[1]) / square).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (q[0] - t * d[0]).hypot(q[1] - t * d[1])
}

fn side([a, b]: [Point; 2], p: Point) -> i128 {
    (i128::from(b[0] - a[0]) * i128::from(p[1] - a[1])
        - i128::from(b[1] - a[1]) * i128::from(p[0] - a[0]))
    .signum()
}

fn between(a: [Point; 2], b: [Point; 2]) -> f64 {
    if side(a, b[0]) * side(a, b[1]) < 0 && side(b, a[0]) * side(b, a[1]) < 0 {
        return 0.0;
    }
    [
        point_to_segment(a[0], b),
        point_to_segment(a[1], b),
        point_to_segment(b[0], a),
        point_to_segment(b[1], a),
    ]
    .into_iter()
    .fold(f64::INFINITY, f64::min)
}

/// To an upright rectangle and what is in it.
fn to_area(line: [Point; 2], area: &[Point]) -> f64 {
    let within = |p: Point| (0..2).all(|axis| area[0][axis] <= p[axis] && p[axis] <= area[2][axis]);
    if line.into_iter().any(within) {
        return 0.0;
    }
    to_edge(line, area)
}

fn to_edge(line: [Point; 2], area: &[Point]) -> f64 {
    (0..4)
        .map(|index| between(line, [area[index], area[(index + 1) % 4]]))
        .fold(f64::INFINITY, f64::min)
}

struct Line<'a> {
    net: &'a str,
    layer: &'a str,
    ends: [Point; 2],
    width: i64,
    clearance: i64,
}

/// The least space beyond the clearance, and what is wrong.
fn check(request: &Request, reply: &Reply) -> (f64, Vec<String>) {
    let mut faults = Vec::new();
    let mut least = f64::INFINITY;
    let mut space = |what: String, distance: f64, needed: f64| {
        least = least.min(distance - needed);
        if distance - needed < -0.01 {
            faults.push(format!("{what}: {distance} below {needed}"));
        }
    };
    let clearance = |name: &str| {
        let net = request.nets.iter().find(|net| net.name == name);
        net.map_or(200_000, |net| net.clearance_nm)
    };
    let moved = |id: &str| reply.moves.iter().find(|edit| edit.id == id);
    let mut lines: Vec<Line> = Vec::new();
    for item in request.movement.iter().flat_map(|movement| &movement.items) {
        if let MovementGeometry::Track { start, end, .. } = &item.geometry {
            let ends = match moved(&item.id).map(|edit| edit.after) {
                Some(MovementPosition::Track { start, end }) => [start, end],
                _ => [*start, *end],
            };
            lines.push(Line {
                net: "OLD",
                layer: "F.Cu",
                ends,
                width: 200_000,
                clearance: 200_000,
            });
        }
    }
    let old = lines.len();
    lines.extend(reply.tracks.iter().map(|track: &Track| Line {
        net: &track.net,
        layer: &track.layer,
        ends: [track.start, track.end],
        width: track.width_nm,
        clearance: clearance(&track.net),
    }));
    for via in &reply.vias {
        lines.extend(request.layers.iter().map(|layer| Line {
            net: &via.net,
            layer,
            ends: [via.at; 2],
            width: via.diameter_nm,
            clearance: clearance(&via.net),
        }));
    }
    for (index, a) in lines.iter().enumerate() {
        let name = format!("{} {} {:?}", a.net, a.layer, a.ends);
        let [dx, dy] = [0, 1].map(|axis| (a.ends[0][axis] - a.ends[1][axis]).abs());
        assert!(dx == 0 || dy == 0 || dx == dy, "{name}: no multiple of 45°");
        let half = a.width as f64 / 2.0;
        for b in &lines[..index] {
            if a.net != b.net && a.layer == b.layer {
                space(
                    format!("{name} to {} {:?}", b.net, b.ends),
                    between(a.ends, b.ends) - half - b.width as f64 / 2.0,
                    a.clearance.max(b.clearance) as f64,
                );
            }
        }
        if index < old {
            continue; // Its place on the board is the caller's.
        }
        let edge = a.clearance.max(request.edge_clearance_nm) as f64;
        space(
            format!("{name} to the edge"),
            to_edge(a.ends, &request.outline) - half,
            edge,
        );
        for area in &request.cutouts {
            space(
                format!("{name} to a cut-out"),
                to_area(a.ends, area) - half,
                edge,
            );
        }
        for item in &request.obstacles {
            if item.net != a.net && item.layer == a.layer && item.straight_track.is_none() {
                space(
                    format!("{name} to {:?}", item.polygon),
                    to_area(a.ends, &item.polygon) - half,
                    a.clearance.max(item.clearance_nm) as f64,
                );
            }
        }
    }
    for tracks in lines[..old].windows(2) {
        let turn: i64 = (0..2)
            .map(|axis| {
                let along = |line: &Line| (line.ends[1][axis] - line.ends[0][axis]).signum();
                along(&tracks[0]) * along(&tracks[1])
            })
            .sum();
        assert!(
            turn > 0,
            "existing copper turns back at {:?}",
            tracks[1].ends
        );
    }
    (least, faults)
}

#[test]
fn copper_keeps_every_clearance_on_many_boards() {
    let number = |name: &str| std::env::var(name).ok().and_then(|text| text.parse().ok());
    let jobs: u64 = number("CORPUS_JOBS").unwrap_or(60);
    let mut out = String::new();
    let (mut nets, mut open, mut exact) = (0, 0, 0);
    let mut faults = Vec::new();
    for seed in 1..=jobs {
        let request = board(seed);
        let reply = route(&request).unwrap();
        nets += request.nets.len();
        open += reply.unresolved.len();
        let (least, wrong) = check(&request, &reply);
        exact += usize::from(least.abs() < 0.01);
        faults.extend(
            wrong
                .into_iter()
                .map(|text| format!("board {seed}: {text}")),
        );
        let open: Vec<_> = reply.unresolved.iter().map(|net| &net.net).collect();
        writeln!(
            out,
            "R{seed} open {open:?} {}",
            serde_json::json!([
                reply.tracks,
                reply.vias,
                reply.moves,
                reply.differential_pairs,
                reply.length_matches,
                reply.length_tuning
            ])
        )
        .unwrap();
    }
    println!("{jobs} boards, {nets} nets, {open} open, {exact} boards with exactly the clearance");
    if let Ok(path) = std::env::var("CORPUS_OUT") {
        std::fs::write(path, out).unwrap();
    }
    assert!(faults.is_empty(), "{faults:#?}");
}
