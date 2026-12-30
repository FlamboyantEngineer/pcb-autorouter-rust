//! Pairs that bend, change layer and get equal lengths.

use std::collections::BTreeMap;

use pcb_autorouter::{
    Backend, DifferentialPair, GroundViaRule, GroundViaStatus, LengthMatch, LengthStatus, Net,
    Obstacle, Pass, Point, Polygon, Reply, Request, RequestPart, Terminal, route,
};

const GAP: i64 = 150_000;
const WIDTH: i64 = 200_000;
const CLEARANCE: i64 = 200_000;

fn rectangle(x: i64, y: i64, half: Point) -> Polygon {
    let [w, h] = half;
    vec![
        [x - w, y - h],
        [x + w, y - h],
        [x + w, y + h],
        [x - w, y + h],
    ]
}

fn board(layers: &[&str]) -> Request {
    let layers = layers.iter().map(|name| (*name).to_owned()).collect();
    let mut request = Request::new(rectangle(20_000_000, 20_000_000, [20_000_000; 2]), layers);
    request.backend = Backend::Cpu;
    request.edge_clearance_nm = 300_000;
    request.min_hole_to_hole_nm = 250_000;
    request.min_hole_to_copper_nm = 250_000;
    request
}

fn wall(request: &mut Request, layer: &str, x: i64, y: i64, half: Point) {
    request.obstacles.push(Obstacle {
        layer: layer.to_owned(),
        polygon: rectangle(x, y, half),
        clearance_nm: CLEARANCE,
        ..Obstacle::default()
    });
}

/// A pad and the group that it makes.
fn pad(request: &mut Request, net: &str, at: Point, layers: &[&str]) -> Vec<Terminal> {
    let id = format!("pad:{}", request.obstacles.len());
    for layer in layers {
        request.obstacles.push(Obstacle {
            layer: (*layer).to_owned(),
            net: net.to_owned(),
            polygon: rectangle(at[0], at[1], [150_000; 2]),
            pad_contact: Some(rectangle(at[0], at[1], [100_000; 2])),
            clearance_nm: CLEARANCE,
            pad_id: Some(id.clone()),
            ..Obstacle::default()
        });
    }
    vec![Terminal {
        x_nm: at[0],
        y_nm: at[1],
        layers: layers.iter().map(|name| (*name).to_owned()).collect(),
        pad_id: Some(id),
        ..Terminal::default()
    }]
}

/// Pads of the positive and the negative net, each with its layer, at both ends.
fn pair(request: &mut Request, name: &str, ends: &[([Point; 2], &str)]) {
    let names = ["P", "N"].map(|end| format!("{name}_{end}"));
    for (net, name) in names.iter().enumerate() {
        let groups = ends
            .iter()
            .map(|(at, layer)| pad(request, name, at[net], &[*layer]))
            .collect();
        request.nets.push(Net {
            name: name.clone(),
            pass: Pass::Fast,
            width_nm: WIDTH,
            clearance_nm: CLEARANCE,
            via_diameter_nm: 600_000,
            via_drill_nm: 300_000,
            groups,
            ..Net::default()
        });
    }
    let [positive_net, negative_net] = names;
    request.differential_pairs.push(DifferentialPair {
        id: name.to_owned(),
        positive_net,
        negative_net,
        gap_nm: GAP,
        ..DifferentialPair::default()
    });
}

fn segment_distance(a: [Point; 2], b: [Point; 2]) -> f64 {
    let point = |p: Point, [c, d]: [Point; 2]| {
        let [cx, cy, dx, dy, px, py] = [c[0], c[1], d[0], d[1], p[0], p[1]].map(|n| n as f64);
        let long = (dx - cx).powi(2) + (dy - cy).powi(2);
        let t = if long > 0.0 {
            (((px - cx) * (dx - cx) + (py - cy) * (dy - cy)) / long).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (px - cx - t * (dx - cx)).hypot(py - cy - t * (dy - cy))
    };
    let side = |a: Point, b: Point, c: Point| {
        ((b[0] - a[0]) as f64 * (c[1] - a[1]) as f64 - (b[1] - a[1]) as f64 * (c[0] - a[0]) as f64)
            .signum()
    };
    if side(a[0], a[1], b[0]) * side(a[0], a[1], b[1]) < 0.0
        && side(b[0], b[1], a[0]) * side(b[0], b[1], a[1]) < 0.0
    {
        return 0.0;
    }
    point(a[0], b)
        .min(point(a[1], b))
        .min(point(b[0], a))
        .min(point(b[1], a))
}

/// Every net is one piece, and all copper keeps its distance: measured apart from the code of the router.
fn expect_routed(request: &Request, reply: &Reply) {
    assert!(reply.unresolved.is_empty(), "{:?}", reply.unresolved);
    let partner = |net: &str| {
        let found = request.differential_pairs.iter().find_map(|pair| {
            let both = [&pair.positive_net, &pair.negative_net];
            let at = both.iter().position(|name| *name == net)?;
            Some((both[1 - at].clone(), pair))
        });
        found.expect("a pair")
    };
    let sides = |polygon: &Polygon| -> Vec<[Point; 2]> {
        (0..polygon.len())
            .map(|index| [polygon[index], polygon[(index + 1) % polygon.len()]])
            .collect()
    };
    for track in &reply.tracks {
        let (other, pair) = partner(&track.net);
        let gap = pair
            .layer_gaps_nm
            .get(&track.layer)
            .copied()
            .unwrap_or(pair.gap_nm);
        let ends = [track.start, track.end];
        let delta = [0, 1].map(|axis| (ends[1][axis] - ends[0][axis]).abs());
        assert!(
            delta[0].min(delta[1]) <= 5 || (delta[0] - delta[1]).abs() <= 5,
            "{track:?} has an odd angle"
        );
        for item in request
            .obstacles
            .iter()
            .filter(|item| item.layer == track.layer && item.net != track.net)
        {
            let least = if item.net == other {
                gap.min(CLEARANCE)
            } else {
                CLEARANCE
            };
            for side in sides(&item.polygon) {
                let space = segment_distance(ends, side) - track.width_nm as f64 / 2.0;
                assert!(
                    space + 2.0 >= least as f64,
                    "{track:?} is {space} from {item:?}"
                );
            }
        }
        for near in reply
            .tracks
            .iter()
            .filter(|near| near.layer == track.layer && near.net != track.net)
        {
            let least = if near.net == other {
                gap.min(CLEARANCE)
            } else {
                CLEARANCE
            };
            let space = segment_distance(ends, [near.start, near.end])
                - (track.width_nm + near.width_nm) as f64 / 2.0;
            assert!(
                space + 2.0 >= least as f64,
                "{track:?} is {space} from {near:?}"
            );
        }
        for via in reply.vias.iter().filter(|via| via.net != track.net) {
            let least = if via.net == other {
                gap.min(CLEARANCE)
            } else {
                CLEARANCE
            };
            let space = segment_distance(ends, [via.at; 2])
                - (track.width_nm + via.diameter_nm) as f64 / 2.0;
            assert!(
                space + 2.0 >= least as f64,
                "{track:?} is {space} from {via:?}"
            );
        }
    }
    for net in &request.nets {
        expect_joined(net, reply);
    }
}

/// All pads of a net are reached from the first one.
fn expect_joined(net: &Net, reply: &Reply) {
    // A track that ends on the contact of a pad is joined to it.
    let on = |terminal: &Terminal, layer: &String, at: Point| {
        let near = [terminal.x_nm - at[0], terminal.y_nm - at[1]];
        near.iter().all(|far| far.abs() <= 100_000) && terminal.layers.contains(layer)
    };
    let pads: Vec<&Terminal> = net.groups.iter().flatten().collect();
    let tracks: Vec<_> = reply
        .tracks
        .iter()
        .filter(|track| track.net == net.name)
        .collect();
    let vias: Vec<_> = reply
        .vias
        .iter()
        .filter(|via| via.net == net.name)
        .collect();
    let mut reached = vec![false; tracks.len()];
    let mut done = vec![false; pads.len()];
    done[0] = true;
    loop {
        let before = (reached.clone(), done.clone());
        for (index, track) in tracks.iter().enumerate() {
            let ends = [track.start, track.end];
            let pad = pads
                .iter()
                .zip(&done)
                .any(|(pad, done)| *done && ends.iter().any(|&at| on(pad, &track.layer, at)));
            let other = tracks.iter().zip(&reached).any(|(other, reached)| {
                let shared = |at: &Point| *at == other.start || *at == other.end;
                let via = |at: &&Point| vias.iter().any(|via| via.at == **at);
                *reached
                    && (track.layer == other.layer && ends.iter().any(shared)
                        || ends.iter().filter(via).any(shared))
            });
            reached[index] |= pad || other;
        }
        for (pad, done) in pads.iter().zip(&mut done) {
            *done |= tracks.iter().zip(&reached).any(|(track, reached)| {
                *reached
                    && [track.start, track.end]
                        .iter()
                        .any(|&at| on(pad, &track.layer, at))
            });
        }
        if before == (reached.clone(), done.clone()) {
            break;
        }
    }
    assert!(!done.contains(&false), "pads of {}: {done:?}", net.name);
    assert!(
        !reached.contains(&false),
        "a track of {} is loose",
        net.name
    );
}

/// The length of both nets as the reply has it, checked against the tracks.
fn lengths(reply: &Reply, index: usize) -> [f64; 2] {
    let result = &reply.differential_pairs[index];
    [
        (result.positive_length_nm, &result.positive_net),
        (result.negative_length_nm, &result.negative_net),
    ]
    .map(|(length, net)| {
        let tracks = reply.tracks.iter().filter(|track| track.net == *net);
        let sum: f64 = tracks
            .map(|track| {
                ((track.end[0] - track.start[0]) as f64)
                    .hypot((track.end[1] - track.start[1]) as f64)
            })
            .sum();
        let length = length.expect("a routed pair");
        assert!((sum - length).abs() < 1.0, "{net}: {sum}, not {length}");
        length
    })
}

fn run(request: &Request) -> Reply {
    let reply = route(request).unwrap();
    expect_routed(request, &reply);
    reply
}

/// AR-DP-11, AR-DP-13
#[test]
fn a_pair_goes_around_a_corner() {
    let mut request = board(&["Top"]);
    pair(
        &mut request,
        "USB",
        &[
            ([[5_000_000, 5_000_000], [5_000_000, 5_500_000]], "Top"),
            ([[30_250_000, 30_000_000], [29_750_000, 30_000_000]], "Top"),
        ],
    );
    let reply = run(&request);
    let [a, b] = lengths(&reply, 0);
    assert!((a - b).abs() <= 100_000.0, "{a} {b}");
}

/// AR-DP-11, AR-DP-17
#[test]
fn a_pair_changes_layer_where_the_way_is_blocked() {
    let mut request = board(&["Top", "Inner", "Bottom"]);
    request.layer_heights_nm = vec![0, 800_000, 1_600_000];
    wall(
        &mut request,
        "Top",
        20_000_000,
        20_000_000,
        [500_000, 20_000_000],
    );
    wall(
        &mut request,
        "Inner",
        20_000_000,
        20_000_000,
        [500_000, 20_000_000],
    );
    let ends = [
        ([[5_000_000, 20_000_000], [5_000_000, 20_500_000]], "Top"),
        ([[35_000_000, 22_000_000], [35_000_000, 22_500_000]], "Top"),
    ];
    pair(&mut request, "CLK", &ends);
    let reply = run(&request);
    assert_eq!(reply.vias.len(), 4);
}

fn through_pair() -> Request {
    let mut request = board(&["Top", "Bottom"]);
    let ends = [
        ([[5_000_000, 20_000_000], [5_000_000, 20_500_000]], "Top"),
        (
            [[35_000_000, 20_000_000], [35_000_000, 20_500_000]],
            "Bottom",
        ),
    ];
    pair(&mut request, "CLK", &ends);
    request
}

/// Keep the outer layers for tracks. The two inner layers are filled planes.
fn pair_over_ground(radius: i64) -> Request {
    let mut request = through_pair();
    request.layers = ["Top", "Plane1", "Plane2", "Bottom"]
        .map(str::to_owned)
        .into();
    request.layer_heights_nm = vec![0, 200_000, 1_400_000, 1_600_000];
    let reference_layers = ["Plane1", "Plane2"].map(str::to_owned);
    for layer in &reference_layers {
        request.obstacles.push(Obstacle {
            net: "GND".to_owned(),
            layer: layer.clone(),
            polygon: request.outline.clone(),
            zone: true,
            ..Obstacle::default()
        });
    }
    request.ground_vias = Some(GroundViaRule {
        net: "GND".to_owned(),
        reference_layers,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        clearance_nm: CLEARANCE,
        pair_max_distance_nm: Some(radius),
        fences: BTreeMap::new(),
    });
    request
}

#[test]
fn ground_vias_stay_near_both_signals_without_changing_the_pair() {
    let radius = 1_500_000;
    let mut request = pair_over_ground(radius);
    let rule = request.ground_vias.take();
    let signals = run(&request);
    assert_eq!(signals.vias.len(), 2);
    request.ground_vias = rule;
    let reply = run(&request);
    assert_eq!(reply.tracks, signals.tracks);
    assert_eq!(reply.differential_pairs, signals.differential_pairs);
    assert!(reply.vias.starts_with(&signals.vias));
    let ground = &reply.vias[signals.vias.len()..];
    assert_ne!(ground, []);
    assert_eq!(reply.ground_vias.len(), signals.vias.len());
    for signal in &signals.vias {
        let report = reply
            .ground_vias
            .iter()
            .find(|report| report.signal_net == signal.net)
            .unwrap();
        assert_eq!(report.signal_at, signal.at);
        assert_eq!(report.fence_at, None);
        assert!(matches!(
            report.status,
            GroundViaStatus::Placed | GroundViaStatus::Reused
        ));
        let at = report.ground_at.unwrap();
        assert!(ground.iter().any(|via| via.at == at));
        assert!(segment_distance([at; 2], [signal.at; 2]) <= radius as f64);
    }
    for via in ground {
        assert_eq!(via.net, "GND");
        assert_eq!((via.diameter_nm, via.drill_nm), (600_000, 300_000));
        assert!(reply.ground_vias.iter().any(|report| {
            report.status == GroundViaStatus::Placed && report.ground_at == Some(via.at)
        }));
        for signal in &signals.vias {
            let distance = segment_distance([via.at; 2], [signal.at; 2]);
            let gap = distance - (via.diameter_nm + signal.diameter_nm) as f64 / 2.0;
            assert!(
                gap >= CLEARANCE as f64,
                "{gap} nm between {via:?} and {signal:?}"
            );
        }
    }
}

#[test]
fn unavailable_ground_returns_leave_both_signals_connected() {
    // Two 0.6 mm lands need at least 0.8 mm between centres at this clearance.
    let near = pair_over_ground(750_000);
    let mut missing = pair_over_ground(1_500_000);
    missing.obstacles.retain(|item| item.layer != "Plane2");
    for (request, status) in [
        (near, GroundViaStatus::NoSite),
        (missing, GroundViaStatus::MissingReference),
    ] {
        let reply = run(&request);
        assert_eq!(reply.vias.len(), 2);
        assert_eq!(reply.ground_vias.len(), 2);
        for report in &reply.ground_vias {
            assert_eq!(report.status, status);
            assert_eq!(report.ground_at, None);
            assert!(
                reply
                    .vias
                    .iter()
                    .any(|via| via.net == report.signal_net && via.at == report.signal_at)
            );
        }
    }
}

#[test]
fn invalid_ground_returns_are_rejected_before_routing() {
    let reject = |change: fn(&mut GroundViaRule)| {
        let mut request = pair_over_ground(1_500_000);
        change(request.ground_vias.as_mut().unwrap());
        assert_eq!(
            request.validate().unwrap_err().part,
            RequestPart::GroundVias
        );
    };
    reject(|rule| "CLK_P".clone_into(&mut rule.net));
    reject(|rule| "Plane1".clone_into(&mut rule.reference_layers[1]));
    reject(|rule| "Unknown".clone_into(&mut rule.reference_layers[1]));
    reject(|rule| rule.drill_nm = rule.diameter_nm);
    reject(|rule| rule.pair_max_distance_nm = Some(0));
    reject(|rule| rule.pair_max_distance_nm = None);
}

/// AR-DP-3, AR-GEO-12
#[test]
fn the_bend_before_a_via_keeps_away_from_the_other_hole() {
    let mut request = through_pair();
    request.min_hole_to_copper_nm = 500_000;
    let reply = run(&request);
    assert_eq!(reply.vias.len(), 2);
    for via in &reply.vias {
        for track in reply.tracks.iter().filter(|track| track.net != via.net) {
            let distance = segment_distance([track.start, track.end], [via.at; 2]);
            let space = distance - (track.width_nm + via.drill_nm) as f64 / 2.0;
            assert!(
                space >= request.min_hole_to_copper_nm as f64,
                "{space} nm beside {track:?}"
            );
        }
    }
}

/// AR-DP-3, AR-DP-12, AR-GEO-3
#[test]
fn a_change_of_layer_keeps_both_gaps_to_the_other_via() {
    let mut request = through_pair();
    request.differential_pairs[0].layer_gaps_nm =
        [("Top".to_owned(), 100_000), ("Bottom".to_owned(), 200_000)].into();
    // run checks each track against the opposite via on the track's layer.
    let reply = run(&request);
    assert_eq!(reply.vias.len(), 2);
    let a = &reply.vias[0];
    let b = &reply.vias[1];
    let space =
        segment_distance([a.at; 2], [b.at; 2]) - (a.diameter_nm + b.diameter_nm) as f64 / 2.0;
    assert!(space >= 200_000.0, "{space} nm between the via lands");
}

/// AR-DP-11
#[test]
fn a_pair_with_its_ends_the_other_way_round() {
    let mut request = board(&["Top", "Bottom"]);
    let ends = [
        ([[5_000_000, 20_000_000], [5_000_000, 20_500_000]], "Top"),
        ([[35_000_000, 20_500_000], [35_000_000, 20_000_000]], "Top"),
    ];
    pair(&mut request, "CLK", &ends);
    run(&request);
}

/// AR-DP-15, AR-LEN-6
#[test]
fn pairs_of_a_bus_get_the_same_length() {
    let mut request = board(&["Top", "Bottom"]);
    let mut nets = Vec::new();
    for index in 0..3 {
        let name = format!("LANE{index}");
        let (y, x) = (
            8_000_000 + index * 6_000_000,
            35_000_000 - index * 4_000_000,
        );
        let ends = [
            ([[5_000_000, y], [5_000_000, y + 500_000]], "Top"),
            ([[x, y + 2_000_000], [x, y + 2_500_000]], "Top"),
        ];
        pair(&mut request, &name, &ends);
        nets.extend([format!("{name}_P"), format!("{name}_N")]);
    }
    request.length_matches.push(LengthMatch {
        nets,
        max_skew_nm: Some(200_000),
        ..LengthMatch::default()
    });
    for pair in &mut request.differential_pairs {
        pair.max_skew_nm = Some(20_000);
    }
    let reply = run(&request);
    let mut all: Vec<f64> = (0..3).flat_map(|index| lengths(&reply, index)).collect();
    all.sort_by(f64::total_cmp);
    assert!(all[5] - all[0] <= 200_000.0, "{all:?}");
    assert_eq!(reply.length_matches[0].status, LengthStatus::Matched);
    assert_eq!(reply.length_tuning.len(), 4);
}

/// AR-DP-12, AR-REQ-11
#[test]
fn each_layer_has_its_own_width_and_gap() {
    let mut request = board(&["Top", "Inner", "Bottom"]);
    request.layer_heights_nm = vec![0, 800_000, 1_600_000];
    let ends = [
        ([[5_000_000, 20_000_000], [5_000_000, 20_500_000]], "Top"),
        ([[35_000_000, 22_000_000], [35_000_000, 22_500_000]], "Top"),
    ];
    pair(&mut request, "CLK", &ends);
    for net in &mut request.nets {
        net.layer_widths_nm = [("Inner".to_owned(), 120_000)].into();
        net.allowed_layers = Some(vec!["Inner".to_owned()]);
    }
    request.differential_pairs[0].layer_gaps_nm = [("Inner".to_owned(), 180_000)].into();
    let reply = run(&request);
    assert_eq!(reply.vias.len(), 4);
    let mut coupled = 0.0;
    for track in &reply.tracks {
        let inner = track.layer == "Inner";
        assert_eq!(track.width_nm, if inner { 120_000 } else { WIDTH });
        if inner {
            coupled += (track.end[0] - track.start[0]).abs() as f64;
        }
    }
    assert!(
        coupled > 50_000_000.0,
        "most of the way is on the inner layer: {coupled}"
    );
}

/// AR-DP-14
#[test]
fn a_pair_with_more_than_two_ends_is_joined_everywhere() {
    // A connector with both nets twice, in turn. Whatever the order at the other end, two of its pads fit without a twist.
    let far = [[35_000_000, 24_000_000], [35_000_000, 24_500_000]];
    for far in [far, [far[1], far[0]]] {
        let mut request = board(&["Top", "Bottom"]);
        let ends = [
            ([[5_000_000, 20_000_000], [5_000_000, 20_500_000]], "Top"),
            ([[5_000_000, 21_000_000], [5_000_000, 19_500_000]], "Top"),
            (far, "Top"),
        ];
        pair(&mut request, "USB", &ends);
        let reply = run(&request);
        assert!(reply.vias.len() <= 2, "{:?}", reply.vias);
    }
}

/// AR-DP-16
#[test]
fn pairs_that_block_each_other_are_tried_in_another_order() {
    let mut request = board(&["Top"]);
    // Two gaps in a wall. The second pair starts in a corridor that leads to the first gap only.
    wall(
        &mut request,
        "Top",
        20_000_000,
        9_200_000,
        [500_000, 9_200_000],
    );
    wall(
        &mut request,
        "Top",
        20_000_000,
        27_250_000,
        [500_000, 7_750_000],
    );
    wall(
        &mut request,
        "Top",
        20_000_000,
        38_250_000,
        [500_000, 1_750_000],
    );
    for y in [16_500_000, 21_400_000] {
        wall(&mut request, "Top", 14_000_000, y, [6_000_000, 100_000]);
    }
    let ends = |x: i64, y: i64, to: i64| {
        [
            ([[x, y], [x, y + 500_000]], "Top"),
            ([[35_000_000, to], [35_000_000, to + 500_000]], "Top"),
        ]
    };
    pair(&mut request, "A", &ends(5_000_000, 18_700_000, 18_700_000));
    pair(&mut request, "B", &ends(12_000_000, 17_300_000, 12_000_000));
    let reply = run(&request);
    let above = |net: &str| {
        let own = reply.tracks.iter().filter(|track| track.net == net);
        own.map(|track| track.end[1]).max().unwrap() > 34_000_000
    };
    assert!(above("A_P") && !above("B_P"));
}
