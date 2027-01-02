//! Spacing rules and measured parallel runs on small, single-purpose boards.

mod round8_router_search_support;

use pcb_autorouter::crosstalk::TrackSource;
use pcb_autorouter::{
    DifferentialPair, MoveReason, MovementEdit, MovementPosition, Obstacle, Pass, Point,
    QualityRoute, Request, RequestPart, StraightTrack, Track, route,
};
use round8_router_search_support::{B, F, MM, board, complete, net, obstacle, pad, rect, terminal};

fn track(name: &str, start: Point, end: Point) -> Track {
    Track {
        net: name.into(),
        layer: F.into(),
        start,
        end,
        width_nm: 200_000,
    }
}

fn beside_existing() -> Request {
    let mut request = board(20 * MM, 12 * MM, 1);
    request.obstacles.push(Obstacle {
        straight_track: Some(StraightTrack {
            start: [6 * MM, 5 * MM],
            end: [14 * MM, 5 * MM],
            width_nm: 200_000,
        }),
        ..obstacle("old", F, rect(5_900_000, 4_900_000, 14_100_000, 5_100_000))
    });
    for (name, y) in [("clock", 5_500_000), ("data", 10 * MM)] {
        let ends = [2, 18].map(|x| terminal(x * MM, y, F));
        request.nets.push(net(name, Pass::Other, ends.into()));
    }
    request
}

#[test]
fn spacing_can_protect_the_new_or_existing_track() {
    let mut request = beside_existing();
    request.optimize = true;
    for negotiate in [false, true] {
        request.negotiate = negotiate;
        let before = request.crosstalk(&complete(&request), 800_000, 4 * MM);
        assert_eq!(before.len(), 1);
        assert_eq!(before[0].nets, ["old", "clock"]);
        for protected in ["old", "clock"] {
            request.track_spacing_nm.insert(protected.into(), 800_000);
            let reply = complete(&request);
            assert!(
                reply
                    .tracks
                    .iter()
                    .any(|t| t.net == "clock" && t.start[1] != t.end[1])
            );
            assert_eq!(request.crosstalk(&reply, 800_000, 0), []);
            request.track_spacing_nm.clear();
        }
    }
}

#[test]
fn the_larger_gap_wins_even_when_the_protected_net_was_routed_first() {
    let mut request = beside_existing();
    request.obstacles.clear();
    let ends = [6, 14].map(|x| terminal(x * MM, 5 * MM, F));
    request.nets.push(net("fast", Pass::Fast, ends.into()));
    request.track_spacing_nm.insert("fast".into(), 800_000);
    request.track_spacing_nm.insert("clock".into(), 200_000);
    let reply = complete(&request);
    assert_eq!(request.crosstalk(&reply, 800_000, 0), []);
    let report = request.crosstalk(&reply, MM, 4 * MM);
    assert_eq!(report.len(), 1);
    assert!(report[0].gap_nm >= 800_000.0);
}

#[test]
fn extra_track_spacing_does_not_block_the_board_edge_or_neighboring_pads() {
    let mut request = board(15 * MM, 8 * MM, 1);
    let ends = [2, 13].map(|x| terminal(x * MM, MM / 2, F));
    request.nets.push(net("clock", Pass::Other, ends.into()));
    pad(&mut request, "A", "other", [7 * MM, MM], [100_000; 2]);
    request.track_spacing_nm.insert("clock".into(), MM);
    let reply = complete(&request);
    assert_eq!(reply.tracks.len(), 1);
}

#[test]
fn intentional_pair_gap_takes_precedence() {
    let mut request = board(20 * MM, 10 * MM, 1);
    for (name, y) in [("plus", 4 * MM), ("minus", 4_400_000)] {
        let ends = [2, 18].map(|x| {
            pad(
                &mut request,
                &format!("{name}{x}"),
                name,
                [x * MM, y],
                [100_000; 2],
            )
        });
        request.nets.push(net(name, Pass::Other, ends.into()));
        request.track_spacing_nm.insert(name.into(), MM);
    }
    request.differential_pairs.push(DifferentialPair {
        id: "signal".into(),
        positive_net: "plus".into(),
        negative_net: "minus".into(),
        gap_nm: 200_000,
        ..DifferentialPair::default()
    });
    let reply = complete(&request);
    assert_eq!(request.crosstalk(&reply, MM, MM), []);
    request.differential_pairs.clear();
    assert_eq!(request.crosstalk(&reply, MM, MM).len(), 1);
}

#[test]
fn empty_rules_are_optional_and_unusable_rules_are_rejected() {
    let mut request = beside_existing();
    assert!(
        serde_json::to_value(&request)
            .unwrap()
            .get("track_spacing_nm")
            .is_none()
    );
    for (name, gap) in [("clock", -1), ("clock", 20 * MM + 1), ("", MM)] {
        request.track_spacing_nm.insert(name.into(), gap);
        assert_eq!(
            request.validate().unwrap_err().part,
            RequestPart::TrackSpacing
        );
        request.track_spacing_nm.clear();
    }
    request.track_spacing_nm.insert("old".into(), 20 * MM);
    let json = serde_json::to_string(&request).unwrap();
    let decoded: Request = serde_json::from_str(&json).unwrap();
    decoded.validate().unwrap();
    assert_eq!(decoded.track_spacing_nm["old"], 20 * MM);
}

#[test]
fn report_counts_only_the_parallel_overlap_and_preserves_half_nanometers() {
    let request = board(15 * MM, 10 * MM, 2);
    let mut reply = route(&request).unwrap();
    let a = track("a", [2 * MM, 4 * MM], [10 * MM, 4 * MM]);
    let b = track("b", [9 * MM, 4_500_000], [4 * MM, 4_500_000]);
    reply.tracks = vec![
        a.clone(),
        b,
        track("crossing", [8 * MM, 3 * MM], [8 * MM, 6 * MM]),
        Track {
            layer: B.into(),
            ..a
        },
        track("a", [2 * MM, 4_200_000], [4 * MM, 4_200_000]),
    ];
    assert_eq!(request.crosstalk(&reply, 300_000, 0), []);
    assert_eq!(request.crosstalk(&reply, MM, 5 * MM + 1), []);
    reply.tracks[1].width_nm += 1;
    let report = request.crosstalk(&reply, 300_000, 5 * MM);
    assert_eq!(report.len(), 1);
    assert_eq!(
        report[0].tracks,
        [TrackSource::Routed(0), TrackSource::Routed(1)]
    );
    assert!((report[0].gap_nm - 299_999.5).abs() < 0.01);
    assert!((report[0].parallel_nm - 5_000_000.0).abs() < 0.01);
    assert_eq!(request.crosstalk(&reply, 0, 0), []);
    assert_eq!(request.crosstalk(&reply, 300_000, -1), report);
}

#[test]
fn taper_counts_only_the_part_inside_the_gap() {
    let request = board(15 * MM, 10 * MM, 1);
    let mut reply = route(&request).unwrap();
    reply.tracks = vec![
        track("a", [2 * MM, 4 * MM], [10 * MM, 4 * MM]),
        track("b", [2 * MM, 4_300_000], [10 * MM, 4_700_000]),
    ];
    let report = request.crosstalk(&reply, 300_000, MM);
    assert_eq!(report.len(), 1);
    assert!((3_900_000.0..4_100_000.0).contains(&report[0].parallel_nm));
    assert_eq!(request.crosstalk(&reply, 300_000, 5 * MM), []);
}

#[test]
fn report_follows_moved_and_replaced_tracks_once() {
    let mut request = beside_existing();
    let mut reply = complete(&request);
    request.obstacles[0].item_id = Some("wire".into());
    reply.moves.push(MovementEdit {
        id: "wire".into(),
        fingerprint: String::new(),
        reason: MoveReason::Shove,
        after: MovementPosition::Track {
            start: [6 * MM, 7 * MM],
            end: [14 * MM, 7 * MM],
        },
    });
    assert_eq!(request.crosstalk(&reply, MM, MM), []);
    reply.quality_routes = vec![QualityRoute {
        net: "clock".into(),
        tracks: vec![track("clock", [2 * MM, 7_500_000], [18 * MM, 7_500_000])],
        vias: Vec::new(),
    }];
    let report = request.crosstalk(&reply, MM, MM);
    assert_eq!(report.len(), 1);
    assert_eq!(
        report[0].tracks,
        [
            TrackSource::Existing(0),
            TrackSource::Simplified { route: 0, track: 0 }
        ]
    );
    // A later replacement supersedes both the original and the first one.
    reply.quality_routes.push(QualityRoute {
        net: "clock".into(),
        tracks: vec![track("clock", [2 * MM, 4 * MM], [18 * MM, 4 * MM])],
        vias: Vec::new(),
    });
    assert_eq!(request.crosstalk(&reply, MM, MM), []);
    reply.apply_quality_routes();
    assert_eq!(request.crosstalk(&reply, MM, MM), []);
}
