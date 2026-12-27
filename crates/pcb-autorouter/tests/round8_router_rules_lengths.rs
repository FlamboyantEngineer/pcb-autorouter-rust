//! Nets with a length to keep.

use pcb_autorouter::{
    Backend, DifferentialPair, LengthFailure, LengthMatch, LengthStatus, Net, Obstacle, Pass,
    Point, Polygon, Reply, Request, Terminal, route,
};

const MM: i64 = 1_000_000;

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn board() -> Request {
    let mut request = Request::new(rect(0, 0, 24 * MM, 12 * MM), vec!["F".into()]);
    request.backend = Backend::Cpu;
    request
}

fn net(name: &str, ends: [Point; 2]) -> Net {
    let groups = ends.map(|[x, y]| {
        vec![Terminal {
            x_nm: x,
            y_nm: y,
            layers: vec!["F".into()],
            ..Terminal::default()
        }]
    });
    Net {
        name: name.into(),
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_diameter_nm: 600_000,
        via_drill_nm: 300_000,
        groups: groups.to_vec(),
        ..Net::default()
    }
}

/// A net from x = 2 mm to the right.
fn straight(name: &str, y: i64, length: i64) -> Net {
    net(name, [[2 * MM, y], [2 * MM + length, y]])
}

fn group(nets: &[&str]) -> LengthMatch {
    LengthMatch {
        nets: nets.iter().map(|&name| name.into()).collect(),
        ..LengthMatch::default()
    }
}

fn skew(nets: &[&str], limit: i64) -> LengthMatch {
    LengthMatch {
        max_skew_nm: Some(limit),
        ..group(nets)
    }
}

fn matched(reply: &Reply) -> bool {
    reply.unresolved.is_empty()
        && reply
            .length_matches
            .iter()
            .all(|group| group.status == LengthStatus::Matched)
}

#[test]
fn the_order_of_the_groups_does_not_matter() {
    let mut request = board();
    request.nets = vec![
        straight("A", 2 * MM, 10 * MM),
        straight("B", 5 * MM, 10 * MM),
        straight("C", 8 * MM, 12 * MM),
    ];
    let shortest = LengthMatch {
        min_length_nm: Some(12 * MM),
        ..group(&["A"])
    };
    let cases = [
        vec![skew(&["A", "B"], 200_000), skew(&["B", "C"], 200_000)],
        vec![skew(&["A", "B"], 200_000), shortest],
    ];
    for mut groups in cases {
        let mut results = Vec::new();
        for _ in 0..2 {
            request.length_matches.clone_from(&groups);
            let reply = route(&request).unwrap();
            assert!(matched(&reply), "{:?}", reply.length_matches);
            let mut nets: Vec<_> = reply.length_tuning;
            nets.sort_by(|a, b| a.net.cmp(&b.net));
            assert_eq!(nets.len(), 2, "{nets:?}");
            assert!(
                nets.iter()
                    .all(|net| net.before_nm.to_bits() == 1e7f64.to_bits())
            );
            assert_ne!(nets[0].net, nets[1].net);
            results.push(nets);
            groups.reverse();
        }
        assert_eq!(results[0], results[1]);
    }
}

#[test]
fn a_net_stays_within_the_greatest_length_of_all_its_groups() {
    let mut request = board();
    request.nets = vec![
        straight("A", 2 * MM, 10 * MM),
        straight("C", 8 * MM, 12 * MM),
    ];
    let longest = LengthMatch {
        max_length_nm: Some(11 * MM),
        ..group(&["A"])
    };
    request.length_matches = vec![skew(&["A", "C"], 1_100_000), longest];
    let reply = route(&request).unwrap();
    assert!(matched(&reply), "{:?}", reply.length_matches);
}

/// A pad of a net.
fn pad(request: &mut Request, name: &str, id: &str, at: Point, half: Point) {
    let polygon = rect(
        at[0] - half[0],
        at[1] - half[1],
        at[0] + half[0],
        at[1] + half[1],
    );
    request.obstacles.push(Obstacle {
        layer: "F".into(),
        net: name.into(),
        pad_id: Some(id.into()),
        pad_contact: Some(polygon.clone()),
        polygon,
        ..Obstacle::default()
    });
}

fn between_pads(length: i64, half: Point) -> Request {
    let mut request = board();
    let ends = [[5 * MM, 6 * MM], [5 * MM + length, 6 * MM]];
    let mut signal = net("S", ends);
    for (group, (id, at)) in signal
        .groups
        .iter_mut()
        .zip(["a", "b"].into_iter().zip(ends))
    {
        group[0].pad_id = Some(id.into());
        pad(&mut request, "S", id, at, half);
    }
    request.nets.push(signal);
    request
}

#[test]
fn a_bump_adds_length_between_the_pads() {
    // Only 1 mm of board between two large pads: there is no room for a bump.
    let mut request = between_pads(5 * MM, [2 * MM, 2 * MM]);
    request.length_matches = vec![LengthMatch {
        min_length_nm: Some(5_400_000),
        ..group(&["S"])
    }];
    let reply = route(&request).unwrap();
    assert_eq!(
        reply.length_matches[0].reason,
        Some(LengthFailure::TooShort)
    );
    assert_eq!(reply.tracks, []);
    // With 6 mm there is.
    let mut request = between_pads(10 * MM, [2 * MM, 2 * MM]);
    request.length_matches = vec![LengthMatch {
        min_length_nm: Some(10_400_000),
        ..group(&["S"])
    }];
    let reply = route(&request).unwrap();
    assert!(matched(&reply), "{:?}", reply.length_matches);
    let middles = [[5 * MM, 6 * MM], [15 * MM, 6 * MM]];
    for track in &reply.tracks {
        let at_a_middle = middles
            .iter()
            .any(|at| [track.start, track.end].contains(at));
        if track.start[1] != track.end[1] && !at_a_middle {
            for x in [track.start[0], track.end[0]] {
                assert!((7_300_000..=12_700_000).contains(&x), "{track:?}");
            }
        }
    }
}

#[test]
fn ar_len_9_the_tracks_alone_have_the_length() {
    for (long, half) in [(10 * MM, 2 * MM), (10_030_000, MM), (9_970_000, 700_000)] {
        let mut request = between_pads(long, [half, half]);
        request.length_matches = vec![LengthMatch {
            min_length_nm: Some(13 * MM),
            ..group(&["S"])
        }];
        let reply = route(&request).unwrap();
        assert!(matched(&reply), "{:?}", reply.length_matches);
        for at in [[5 * MM, 6 * MM], [5 * MM + long, 6 * MM]] {
            let ends = (reply.tracks.iter()).filter(|t| [t.start, t.end].contains(&at));
            assert_eq!(ends.count(), 1, "{at:?}: {:?}", reply.tracks);
        }
        let copper: f64 = (reply.tracks.iter())
            .map(|t| ((t.start[0] - t.end[0]) as f64).hypot((t.start[1] - t.end[1]) as f64))
            .sum();
        assert!(copper >= 13e6, "{copper}");
        let told = reply.length_matches[0].lengths_nm[0].unwrap();
        assert!((copper - told).abs() < 1.0, "{copper}, not {told}");
    }
}

#[test]
fn a_bump_stays_off_another_pad_of_its_net() {
    for name in ["S", "X"] {
        let mut request = between_pads(10 * MM, [400_000, 100_000]);
        pad(
            &mut request,
            name,
            "c",
            [10 * MM, 6_550_000],
            [3 * MM, 200_000],
        );
        request.length_matches = vec![LengthMatch {
            min_length_nm: Some(11 * MM),
            ..group(&["S"])
        }];
        let reply = route(&request).unwrap();
        assert!(matched(&reply), "{:?}", reply.length_matches);
        for track in &reply.tracks {
            let beside =
                |axis: usize, side: fn(i64, i64) -> i64| side(track.start[axis], track.end[axis]);
            // With half of the width and the clearance.
            let clear = beside(1, i64::max) <= 6_150_000
                || beside(0, i64::max) <= 6_800_000
                || beside(0, i64::min) >= 13_200_000;
            assert!(clear, "{name}: {track:?}");
        }
    }
}

#[test]
fn a_bump_does_not_overshoot_the_allowed_difference() {
    for limit in [30_000, 35_000, 40_000] {
        for step in 0..12 {
            let mut request = board();
            request.nets = vec![
                straight("L", 11 * MM, 15_800_000 + step * 100_000),
                net("S", [[2 * MM, MM], [15 * MM, 6 * MM]]),
            ];
            request.length_matches = vec![skew(&["L", "S"], limit)];
            let free = route(&request).unwrap();
            // Walls that leave room at the diagonal part only.
            for polygon in [
                rect(2 * MM, 0, 9 * MM, 500_000),
                rect(2 * MM, 1_600_000, 9_200_000, 1_700_000),
                rect(1_900_000, 5 * MM, 8 * MM, 5_100_000),
            ] {
                request.obstacles.push(Obstacle {
                    layer: "F".into(),
                    net: "GND".into(),
                    polygon,
                    ..Obstacle::default()
                });
            }
            let tight = route(&request).unwrap();
            assert!(
                matched(&free) || !matched(&tight),
                "{limit} {step}: {:?}, with less room {:?}",
                free.length_matches,
                tight.length_matches
            );
            for tuned in &free.length_tuning {
                let longest = free.length_matches[0].lengths_nm[0].unwrap();
                assert!(tuned.after_nm <= longest + limit as f64, "{tuned:?}");
            }
        }
    }
}

#[test]
fn single_nets_and_pairs_of_a_group_get_longer() {
    let mut request = board();
    request.nets = vec![
        straight("P", 2_000_000, 12 * MM),
        straight("N", 2_400_000, 12 * MM),
        straight("CLK", 7 * MM, 11 * MM),
    ];
    for net in &mut request.nets {
        net.pass = Pass::Fast;
    }
    request.differential_pairs = vec![DifferentialPair {
        id: "D".into(),
        positive_net: "P".into(),
        negative_net: "N".into(),
        gap_nm: 200_000,
        ..DifferentialPair::default()
    }];
    let within = |low: i64, high: i64| LengthMatch {
        min_length_nm: Some(low),
        max_length_nm: Some(high),
        ..group(&["P", "CLK"])
    };
    request.length_matches = vec![within(11_800_000, 12_200_000)];
    let reply = route(&request).unwrap();
    assert!(matched(&reply), "{:?}", reply.length_matches);
    assert_eq!(reply.length_tuning.len(), 1);
    assert_eq!(reply.length_tuning[0].net, "CLK");
    // The pair gets longer too, with both of its nets.
    request.length_matches = vec![within(12_500_000, 13_000_000)];
    let reply = route(&request).unwrap();
    assert!(matched(&reply), "{:?}", reply.length_matches);
    let tuned: Vec<_> = (reply.length_tuning.iter())
        .map(|change| change.net.as_str())
        .collect();
    assert_eq!(tuned, ["CLK", "P", "N"]);
    let pair = &reply.differential_pairs[0];
    assert!(pair.positive_length_nm.unwrap() >= 12_500_000.0);
    assert!(pair.skew_nm.unwrap() < 1_000.0);
}

/// With two vias under the wall the way would be shorter, but it would not count.
#[test]
fn ar_len_2_a_net_with_a_length_goes_around_a_wall_on_its_layer() {
    let mut request = Request::new(rect(0, 0, 40 * MM, 40 * MM), vec!["F".into(), "B".into()]);
    request.nets = vec![
        net("A", [[10 * MM, 20 * MM], [30 * MM, 20 * MM]]),
        net("Z", [[10 * MM, 36 * MM], [30 * MM, 36 * MM]]),
    ];
    request.obstacles.push(Obstacle {
        layer: "F".into(),
        net: "W".into(),
        polygon: rect(19 * MM, 10 * MM, 21 * MM, 30 * MM),
        ..Obstacle::default()
    });
    request.length_matches = vec![LengthMatch {
        max_length_nm: Some(200 * MM),
        ..group(&["A"])
    }];
    for negotiate in [false, true] {
        request.negotiate = negotiate;
        let reply = route(&request).unwrap();
        assert!(matched(&reply), "{:?}", reply.unresolved);
        assert_eq!(reply.vias, []);
        assert!(reply.tracks.iter().all(|track| track.layer == "F"));
    }
}
