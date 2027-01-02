//! Whole jobs, written as the JSON a caller sends.
#![expect(
    clippy::needless_pass_by_value,
    reason = "JSON values go into the request"
)]

use serde_json::{Value, json};

use crate::protocol::{
    Backend, BreakoutStatus, DecouplingStatus, Failure, LengthFailure, LengthStatus, Net, Obstacle,
    PairFailure, PairStatus, Reply, Request, Terminal,
};
use crate::route::Job;

fn terminal(x: i64, y: i64, layer: &str) -> Value {
    json!({"x_nm": x, "y_nm": y, "layers": [layer]})
}

fn net(name: &str, pass: &str, a: Value, b: Value) -> Value {
    json!({
        "name": name, "pass": pass, "width_nm": 200_000, "clearance_nm": 150_000,
        "via_diameter_nm": 600_000, "via_drill_nm": 300_000, "groups": [[a], [b]]
    })
}

fn fixture() -> Value {
    json!({
        "version": 1, "backend": "cpu", "grid_nm": 250_000, "edge_clearance_nm": 250_000,
        "layers": ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"], "routing_layers": ["F.Cu", "B.Cu"],
        "outline": [[0, 0], [9_000_000, 0], [9_000_000, 9_000_000], [0, 9_000_000]],
        "nets": [],
        "max_ripups": 0
    })
}

#[test]
fn interior_bga_fanout_routes_to_a_clear_interstitial_via() {
    let mut input = fixture();
    input["via_grid_nm"] = json!([500_000, 500_000]);
    let mut source = pad_terminal(4_000_000, 4_000_000, "F.Cu", "bga-center");
    source["fanout"] = json!({"kind": "bga_interior", "offsets": [
        [-500_000, -500_000], [500_000, -500_000], [-500_000, 500_000], [500_000, 500_000]
    ]});
    let mut pads = Vec::new();
    for x in [3_000_000, 4_000_000, 5_000_000] {
        for y in [3_000_000, 4_000_000, 5_000_000] {
            let center = [x, y] == [4_000_000, 4_000_000];
            let outline = json!([
                [x - 150_000, y - 150_000],
                [x + 150_000, y - 150_000],
                [x + 150_000, y + 150_000],
                [x - 150_000, y + 150_000]
            ]);
            let mut row =
                json!({"layer": "F.Cu", "net": if center {"BGA"} else {""}, "polygon": outline});
            if center {
                row["pad_id"] = json!("bga-center");
                row["pad_contact"] = outline;
            }
            pads.push(row);
        }
    }
    pads.push(
        json!({"layer": "B.Cu", "item_id": "existing-copper", "polygon": [
            [4_300_000, 4_300_000], [4_700_000, 4_300_000],
            [4_700_000, 4_700_000], [4_300_000, 4_700_000]
        ]}),
    );
    input["obstacles"] = json!(pads);
    input["nets"] = json!([net(
        "BGA",
        "other",
        source,
        terminal(7_000_000, 6_000_000, "B.Cu")
    )]);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.vias.len(), 1);
    let site = reply.vias[0].at;
    assert!(
        [
            [3_500_000, 3_500_000],
            [3_500_000, 4_500_000],
            [4_500_000, 3_500_000]
        ]
        .contains(&site)
    );
    assert!(
        reply
            .tracks
            .iter()
            .any(|track| track.layer == "F.Cu" && [track.start, track.end].contains(&site))
    );
    assert!(
        reply
            .tracks
            .iter()
            .any(|track| track.layer == "B.Cu" && [track.start, track.end].contains(&site))
    );
    assert!(
        reply
            .pad_breakouts
            .iter()
            .any(|exit| exit.pad_id == "bga-center"
                && exit.status == BreakoutStatus::Dogbone
                && exit.layer == "F.Cu")
    );
}

#[test]
fn qfn_peripheral_exit_starts_outward_on_the_signal_layer() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    let mut source = pad_terminal(4_000_000, 4_000_000, "F.Cu", "qfn-signal");
    source["breakout_axis"] = json!([1_000, 0]);
    source["fanout"] = json!({"kind": "peripheral", "direction": [1_000, 0]});
    let pad = json!([
        [3_600_000, 3_850_000],
        [4_400_000, 3_850_000],
        [4_400_000, 4_150_000],
        [3_600_000, 4_150_000]
    ]);
    input["obstacles"] = json!([
        {"layer": "F.Cu", "net": "QFN", "pad_id": "qfn-signal", "polygon": pad, "pad_contact": pad},
        {"layer": "F.Cu", "net": "EP", "pad_id": "exposed", "polygon":
            [[2_000_000, 2_000_000], [3_400_000, 2_000_000], [3_400_000, 6_000_000], [2_000_000, 6_000_000]]}
    ]);
    input["nets"] = json!([net(
        "QFN",
        "other",
        source,
        terminal(7_000_000, 5_000_000, "F.Cu")
    )]);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.vias, []);
    assert!(
        reply
            .pad_breakouts
            .iter()
            .any(|exit| exit.pad_id == "qfn-signal" && exit.status == BreakoutStatus::Peripheral)
    );
    assert!(reply.tracks.iter().any(|track| track.start[1] == 4_000_000
        && track.end[1] == 4_000_000
        && track.start[0].min(track.end[0]) <= 4_400_000
        && track.start[0].max(track.end[0]) > 4_400_000));
}

fn run(value: Value) -> Reply {
    let request: Request = serde_json::from_value(value).unwrap();
    crate::validate::validate(&request).unwrap();
    Job::new(request.backend)
        .unwrap()
        .route(&request, &mut |_| {})
        .unwrap()
}

fn simulate_batches(value: Value) -> Reply {
    let request: Request = serde_json::from_value(value).unwrap();
    crate::validate::validate(&request).unwrap();
    Job::new(request.backend)
        .unwrap()
        .with_simulated_batches()
        .route(&request, &mut |_| {})
        .unwrap()
}

fn differential_fixture() -> Value {
    let mut input = fixture();
    input["nets"] = json!([
        net(
            "TX-",
            "fast",
            terminal(6_500_000, 3_500_000, "F.Cu"),
            terminal(1_500_000, 3_500_000, "F.Cu")
        ),
        net(
            "TX+",
            "fast",
            terminal(1_500_000, 3_000_000, "F.Cu"),
            terminal(6_500_000, 3_000_000, "F.Cu")
        )
    ]);
    input["differential_pairs"] = json!([{
        "id": "TX", "positive_net": "TX+", "negative_net": "TX-",
        "gap_nm": 300_000, "max_skew_nm": 0
    }]);
    input
}

#[test]
fn differential_pair_routes_both_members_at_the_requested_gap() {
    let reply = simulate_batches(differential_fixture());
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.tracks.len(), 2);
    assert_eq!(reply.vias, []);
    let gap_nm = reply.tracks[0].start[1].abs_diff(reply.tracks[1].start[1])
        - (reply.tracks[0].width_nm + reply.tracks[1].width_nm) as u64 / 2;
    assert_eq!(gap_nm, 300_000);
    assert_eq!(reply.differential_pairs[0].skew_nm, Some(0.0));
    assert_eq!(
        reply.differential_pairs[0].positive_length_nm,
        Some(5_000_000.0)
    );
}

#[test]
fn differential_pair_length_target_adds_outward_tuning_to_both_members() {
    let mut input = differential_fixture();
    input["optimize"] = json!(true);
    input["nets"][0]["pass"] = json!("other");
    input["nets"][1]["pass"] = json!("other");
    let pair = &mut input["differential_pairs"][0];
    pair["target_length_nm"] = json!(5_414_214);
    pair["length_tolerance_nm"] = json!(1);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    assert!(reply.tracks.len() > 2);
    assert_eq!(reply.quality_routes, []);
    let result = &reply.differential_pairs[0];
    assert!((result.positive_length_nm.unwrap() - 5_414_214.0).abs() <= 1.0);
    assert_eq!(result.skew_nm, Some(0.0));
    assert!(reply.tracks.iter().any(|track| track.start[1] == 2_500_000));
    assert!(reply.tracks.iter().any(|track| track.start[1] == 4_000_000));
}

#[test]
fn differential_pair_skew_rule_extends_only_the_shorter_member() {
    let mut input = differential_fixture();
    input["nets"][0]["groups"][0][0]["x_nm"] = json!(6_750_000);
    input["differential_pairs"][0]["max_skew_nm"] = json!(50_000);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    let result = &reply.differential_pairs[0];
    assert_eq!(result.negative_length_nm, Some(5_250_000.0));
    assert!(result.positive_length_nm.unwrap() > 5_000_000.0);
    assert!(result.skew_nm.unwrap() <= 50_000.0);
    assert_eq!(
        reply
            .tracks
            .iter()
            .filter(|track| track.net == "TX-")
            .count(),
        1
    );
}

/// The obstacles are read once for each layer and direction, not for each place that is tried.
#[test]
fn a_pair_that_does_not_fit_looks_for_the_end_of_its_pads_once() {
    let mut input = differential_fixture();
    input["obstacles"] = ["F.Cu", "B.Cu"]
        .map(|layer| {
            json!({"layer": layer, "polygon": [
                [3_900_000, 0], [4_100_000, 0], [4_100_000, 8_000_000], [3_900_000, 8_000_000]
            ]})
        })
        .into();
    let before = crate::route::PAST_PADS.get();
    let reply = run(input);
    assert_eq!(
        reply.differential_pairs[0].reason,
        Some(PairFailure::NoClearCoupledCorridor)
    );
    let [layers, directions, rounds] = [2, 2, 2];
    let count = crate::route::PAST_PADS.get() - before;
    assert!(
        (1..=layers * directions * rounds).contains(&count),
        "{count}"
    );
}

#[test]
fn differential_pair_never_routes_the_other_member_alone() {
    let mut input = differential_fixture();
    input["obstacles"] = json!([{"layer": "F.Cu", "polygon": [
        [6_250_000, 3_250_000], [6_750_000, 3_250_000],
        [6_750_000, 3_750_000], [6_250_000, 3_750_000]
    ]}]);
    let reply = run(input);
    assert_eq!(reply.tracks, []);
    assert_eq!(reply.unresolved.len(), 2);
    assert_eq!(
        reply.differential_pairs[0].reason,
        Some(PairFailure::PairPadsClosedIn)
    );
    assert!(
        reply
            .unresolved
            .iter()
            .all(|entry| entry.failure == Failure::DifferentialPair)
    );
}

#[test]
fn differential_pair_unmet_target_is_reported_without_copper() {
    let mut input = differential_fixture();
    input["differential_pairs"][0]["max_length_nm"] = json!(4_950_000);
    let reply = run(input);
    assert_eq!(reply.tracks, []);
    assert_eq!(
        reply.differential_pairs[0].reason,
        Some(PairFailure::PairLengthOrSkewUnmet)
    );
}

#[test]
fn fast_net_keeps_its_clear_branches_when_one_terminal_is_unreachable() {
    let mut input = fixture();
    input["routing_layers"] = json!(["B.Cu"]);
    input["obstacles"] = json!([{"layer":"B.Cu","polygon":[
        [5_750_000,2_750_000],[7_250_000,2_750_000],
        [7_250_000,4_250_000],[5_750_000,4_250_000]
    ]}]);
    let mut incomplete = net(
        "OPEN",
        "fast",
        terminal(1_000_000, 3_500_000, "B.Cu"),
        terminal(3_000_000, 3_500_000, "B.Cu"),
    );
    incomplete["groups"]
        .as_array_mut()
        .unwrap()
        .push(json!([terminal(6_500_000, 3_500_000, "B.Cu")]));
    input["nets"] = json!([
        incomplete,
        net(
            "READY",
            "fast",
            terminal(1_000_000, 6_500_000, "B.Cu"),
            terminal(3_000_000, 6_500_000, "B.Cu"),
        )
    ]);
    let reply = run(input);
    assert_eq!(reply.metrics.routed_nets, 1);
    assert_eq!(reply.unresolved.len(), 1);
    assert_eq!(reply.unresolved[0].net, "OPEN");
    assert!(reply.unresolved[0].reason.contains("linked 1 of 2"));
    assert_eq!(
        reply
            .tracks
            .iter()
            .map(|t| t.net.as_str())
            .collect::<Vec<_>>(),
        ["OPEN", "READY"]
    );
    assert_eq!(reply.tracks[0].start, [1_000_000, 3_500_000]);
    assert_eq!(reply.tracks[0].end, [3_000_000, 3_500_000]);
}

#[test]
fn long_exact_net_list_keeps_routing_after_an_unreachable_middle_net() {
    let mut input = fixture();
    input["outline"] = json!([
        [0, 0],
        [9_000_000, 0],
        [9_000_000, 100_000_000],
        [0, 100_000_000]
    ]);
    input["routing_layers"] = json!(["F.Cu"]);
    let names: Vec<_> = (0..128).map(|i| format!("/bank {i:03}/FB:+µ{i}")).collect();
    let middle = 64;
    let y = 750_000 * (middle as i64 + 1);
    input["obstacles"] = json!([{"layer":"F.Cu", "polygon":[
        [6_500_000,y-500_000], [7_500_000,y-500_000], [7_500_000,y+500_000], [6_500_000,y+500_000]
    ]}]);
    input["nets"] = json!(
        names
            .iter()
            .enumerate()
            .rev()
            .map(|(i, name)| {
                let y = 750_000 * (i as i64 + 1);
                let x = if i == middle { 7_000_000 } else { 2_500_000 };
                net(
                    name,
                    "other",
                    terminal(1_000_000, y, "F.Cu"),
                    terminal(x, y, "F.Cu"),
                )
            })
            .collect::<Vec<_>>()
    );
    let expected: Vec<_> = names
        .iter()
        .enumerate()
        .filter_map(|(i, name)| (i != middle).then_some(name))
        .collect();
    let serial = run(input.clone());
    let batch = simulate_batches(input);
    assert!(batch.metrics.gpu_batches > 1);
    for reply in [serial, batch] {
        assert_eq!(reply.metrics.routed_nets, 127);
        assert_eq!(reply.metrics.passes.other, 128);
        assert_eq!(reply.metrics.profiled_net_count, 128);
        assert_eq!(reply.unresolved.len(), 1);
        assert_eq!(reply.unresolved[0].net, names[middle]);
        assert_eq!(
            reply
                .tracks
                .iter()
                .map(|track| &track.net)
                .collect::<Vec<_>>(),
            expected
        );
    }
}

#[test]
#[ignore = "requires a DX12 or Vulkan hardware adapter"]
fn gpu_window_budget_does_not_discard_settled_or_later_routes() {
    let mut input = fixture();
    input["backend"] = json!("gpu");
    input["grid_nm"] = json!(10_000);
    input["edge_clearance_nm"] = json!(20_000);
    input["outline"] = json!([[0, 0], [20_000_000, 0], [20_000_000, 900_000], [0, 900_000]]);
    input["layers"] = json!(["F.Cu"]);
    input["routing_layers"] = json!(["F.Cu"]);
    input["nets"] = json!(
        [
            ("01-short", 1_350_000, 200_000),
            ("02-long", 17_000_000, 450_000),
            ("03-short", 1_350_000, 700_000)
        ]
        .map(|(name, end, y)| json!({
            "name":name, "pass":"other", "width_nm":20_000, "clearance_nm":20_000,
            "via_diameter_nm":80_000, "via_drill_nm":30_000,
            "groups":[[terminal(1_000_000,y,"F.Cu")],[terminal(end,y,"F.Cu")]]
        }))
    );
    let gpu = run(input.clone());
    assert_eq!(gpu.backend, Backend::Gpu);
    assert_eq!(gpu.metrics.gpu_batch_accepted, 2);
    assert!(gpu.metrics.gpu_limited_windows > 0);
    // The long net is too much for a window on the GPU. The second round lays it piece by piece.
    assert_eq!(gpu.unresolved, []);
    assert_eq!(gpu.metrics.routed_nets, 3);
    assert_eq!(gpu.metrics.corridor_completed, 1);
    assert_eq!(
        gpu.tracks
            .iter()
            .map(|track| track.net.as_str())
            .filter(|&net| net != "02-long")
            .collect::<Vec<_>>(),
        ["01-short", "03-short"]
    );
    input["backend"] = json!("cpu");
    assert_eq!(run(input).metrics.routed_nets, 3);
}

#[test]
fn native_same_net_track_blocks_parallel_overlap_but_accepts_contacts() {
    use crate::geometry::Geometry;

    let mut input = fixture();
    input["obstacles"] = json!([straight_obstacle("signal", 6_000_000)]);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(7_000_000, 4_000_000, "F.Cu")
    )]);
    let request: Request = serde_json::from_value(input).unwrap();
    crate::validate::validate(&request).unwrap();
    let geometry = Geometry::new(&request);
    let net = &request.nets[0];
    assert!(!geometry.track_clear(net, 0, [2_000_000, 4_160_000], [2_100_000, 4_160_000]));
    assert!(!geometry.track_clear(net, 0, [2_100_000, 4_000_000], [2_000_000, 4_000_000]));
    assert!(geometry.track_clear(net, 0, [2_000_000, 4_200_000], [2_100_000, 4_200_000]));
    assert!(geometry.track_clear(net, 3, [2_000_000, 4_160_000], [2_100_000, 4_160_000]));
    assert!(geometry.track_clear(net, 0, [3_000_000, 3_500_000], [3_000_000, 4_000_000]));
    assert!(geometry.track_clear(net, 0, [6_000_000, 4_000_000], [7_000_000, 4_000_000]));
    assert!(geometry.via_clear(net, [3_000_000, 4_000_000]));
}

fn straight_obstacle(net: &str, end_x: i64) -> Value {
    json!({
        "net": net, "layer": "F.Cu",
        "polygon": [[898_000, 3_898_000], [end_x + 102_000, 3_898_000],
                    [end_x + 102_000, 4_102_000], [898_000, 4_102_000]],
        "straight_track": {"start": [1_000_000, 4_000_000], "end": [end_x, 4_000_000],
                           "width_nm": 200_000}
    })
}

#[test]
fn native_foreign_track_allows_exact_positive_clearance() {
    use crate::geometry::Geometry;

    let mut input = fixture();
    input["obstacles"] = json!([straight_obstacle("foreign", 6_000_000)]);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(7_000_000, 4_000_000, "F.Cu")
    )]);
    let mut request: Request = serde_json::from_value(input).unwrap();
    crate::validate::validate(&request).unwrap();
    let geometry = Geometry::new(&request);
    let net = &request.nets[0];
    assert!(geometry.track_clear(net, 0, [2_000_000, 4_350_000], [2_100_000, 4_350_000]));
    assert!(!geometry.track_clear(net, 0, [2_000_000, 4_349_999], [2_100_000, 4_349_999]));
    assert!(geometry.via_clear(net, [3_000_000, 4_550_000]));
    assert!(!geometry.via_clear(net, [3_000_000, 4_549_999]));

    request.nets[0].clearance_nm = 0;
    let geometry = Geometry::new(&request);
    let net = &request.nets[0];
    assert!(!geometry.track_clear(net, 0, [2_000_000, 4_200_000], [2_100_000, 4_200_000]));
    assert!(geometry.track_clear(net, 0, [2_000_000, 4_200_001], [2_100_000, 4_200_001]));

    let provisional = crate::protocol::Track {
        net: "foreign".to_owned(),
        layer: "F.Cu".to_owned(),
        width_nm: 200_000,
        start: [1_000_000, 4_000_000],
        end: [6_000_000, 4_000_000],
    };
    let mut geometry = Geometry::new(&request).emptied();
    let foreign = Net {
        name: "foreign".to_owned(),
        clearance_nm: 150_000,
        ..Net::default()
    };
    geometry.add_net(&foreign, &[provisional], &[]);
    assert!(geometry.track_clear(net, 0, [2_000_000, 4_350_000], [2_100_000, 4_350_000]));
    assert!(!geometry.track_clear(net, 0, [2_000_000, 4_349_999], [2_100_000, 4_349_999]));
}

#[test]
fn routes_from_the_native_track_tip_without_retracing_to_the_pad() {
    let mut input = fixture();
    let mut signal = net(
        "signal",
        "other",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(7_000_000, 4_000_000, "F.Cu"),
    );
    signal["groups"][0]
        .as_array_mut()
        .unwrap()
        .push(terminal(5_000_000, 4_000_000, "F.Cu"));
    input["nets"] = json!([signal]);
    input["obstacles"] = json!([straight_obstacle("signal", 5_000_000)]);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.vias, []);
    assert_eq!(reply.tracks.len(), 1);
    assert_eq!(reply.tracks[0].layer, "F.Cu");
    assert_eq!(reply.tracks[0].start, [5_000_000, 4_000_000]);
    assert_eq!(reply.tracks[0].end, [7_000_000, 4_000_000]);
}

#[test]
fn stranded_native_tip_can_fall_back_to_the_original_pad() {
    let mut input = fixture();
    input["grid_nm"] = json!(200_000);
    input["outline"] = json!([
        [0, 0],
        [24_000_000, 0],
        [24_000_000, 10_000_000],
        [0, 10_000_000]
    ]);
    input["routing_layers"] = json!(["F.Cu"]);
    let mut signal = net(
        "signal",
        "other",
        pad_terminal(2_000_000, 5_000_000, "F.Cu", "source"),
        pad_terminal(20_000_000, 5_000_000, "F.Cu", "target"),
    );
    signal["groups"][0]
        .as_array_mut()
        .unwrap()
        .push(terminal(17_000_000, 5_000_000, "F.Cu"));
    input["nets"] = json!([signal]);
    input["obstacles"] = json!([{"layer": "F.Cu", "polygon": [
        [16_750_000, 4_500_000], [17_250_000, 4_500_000],
        [17_250_000, 5_500_000], [16_750_000, 5_500_000]
    ]}]);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.tracks.first().unwrap().start, [2_000_000, 5_000_000]);
    assert_eq!(reply.tracks.last().unwrap().end, [20_000_000, 5_000_000]);
    assert!(reply.metrics.windows_built > 3);
}

#[test]
fn interior_grid_uses_the_same_edges_and_vias_as_exact_clearance() {
    use crate::geometry::{Bounds, Geometry};
    use crate::grid::Grid;
    use crate::octilinear::{DIRECTIONS, HEADINGS, NO_HEADING};

    let mut input = fixture();
    input["cutouts"] = json!([[
        [6_000_000, 4_000_000],
        [7_000_000, 4_000_000],
        [7_000_000, 6_000_000],
        [6_000_000, 6_000_000]
    ]]);
    input["obstacles"] = json!([{"layer":"F.Cu","net":"foreign","pad_id":"pad","polygon":[
        [2_750_000,2_750_000],[3_250_000,2_750_000],[3_250_000,3_250_000],[2_750_000,3_250_000]
    ]}]);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(2_000_000, 2_000_000, "F.Cu"),
        terminal(4_000_000, 4_000_000, "B.Cu")
    )]);
    let request: Request = serde_json::from_value(input).unwrap();
    let geometry = Geometry::new(&request);
    let board = Bounds::polygon(&request.outline);
    let net = &request.nets[0];
    let near_edge = Bounds::between([500_000, 3_000_000], [2_000_000, 5_000_000]);
    assert!(geometry.board_window_clear(net, near_edge, false));
    for (window, interior) in [
        (
            Bounds::between([2_000_000, 2_000_000], [4_000_000, 4_000_000]),
            true,
        ),
        (
            Bounds::between([4_000_000, 4_000_000], [6_000_000, 6_000_000]),
            false,
        ),
        (
            Bounds::between([0, 3_000_000], [2_000_000, 5_000_000]),
            false,
        ),
        (near_edge, false),
    ] {
        assert_eq!(geometry.board_window_clear(net, window, true), interior);
        let grid = Grid::build(board, window, request.grid_nm, &[0, 3], &geometry, net).unwrap();
        for node in 0..grid.edges.len() {
            let (x, y, layer) = grid.xyz(node);
            let at = grid.point(node);
            let mut expected = Vec::new();
            for (direction, &(dx, dy)) in DIRECTIONS.iter().enumerate() {
                if let Some(to) =
                    grid.node_if_in_grid(x as i64 + i64::from(dx), y as i64 + i64::from(dy), layer)
                    && geometry.track_clear(net, grid.layers[layer], at, grid.point(to))
                {
                    expected.push(to * HEADINGS + direction);
                }
            }
            if geometry.via_clear(net, at) {
                expected.push(grid.node(x, y, 1 - layer) * HEADINGS + NO_HEADING);
            }
            let mut actual = Vec::new();
            grid.successors(node * HEADINGS + NO_HEADING, |state, _| actual.push(state));
            assert_eq!(actual, expected, "grid node {at:?} on layer {layer}");
        }
    }
}

#[test]
fn overlapping_static_grid_masks_match_fresh_geometry_and_invalidate_after_an_edit() {
    use crate::geometry::{Bounds, Geometry};
    use crate::grid::Grid;
    use crate::protocol::Track;

    let mut input = fixture();
    input["obstacles"] = json!([{"layer":"F.Cu","net":"fixed","polygon":[
        [3_000_000,3_000_000],[3_600_000,3_000_000],[3_600_000,4_600_000],[3_000_000,4_600_000]
    ]}]);
    input["drills"] = json!([{"at":[4_250_000,4_250_000],"diameter_nm":450_000}]);
    input["nets"] = json!([
        net(
            "signal",
            "other",
            terminal(1_000_000, 4_500_000, "F.Cu"),
            terminal(8_000_000, 4_500_000, "F.Cu")
        ),
        net(
            "other",
            "other",
            terminal(1_000_000, 6_500_000, "F.Cu"),
            terminal(8_000_000, 6_500_000, "F.Cu")
        )
    ]);
    let request: Request = serde_json::from_value(input).unwrap();
    let mut geometry = Geometry::new(&request);
    let net = &request.nets[0];
    let pitch = request.grid_nm;
    let board = Bounds::polygon(&request.outline);
    let first = Bounds::between([2_000_000, 2_000_000], [6_000_000, 6_000_000]);
    let second = Bounds::between([3_000_000, 1_000_000], [8_000_000, 7_000_000]);
    let layers = [0, 3];
    let (cached, _) =
        Grid::build_reusing(board, first, pitch, &layers, &geometry, net, None).unwrap();
    let (overlap, reused) =
        Grid::build_reusing(board, second, pitch, &layers, &geometry, net, Some(&cached)).unwrap();
    let fresh = Grid::build(board, second, pitch, &layers, &geometry, net).unwrap();
    assert!(reused.tracks > 0 && reused.vias > 0);
    assert_eq!(overlap.edges, fresh.edges);

    let (_, different_net) = Grid::build_reusing(
        board,
        second,
        pitch,
        &layers,
        &geometry,
        &request.nets[1],
        Some(&cached),
    )
    .unwrap();
    assert_eq!(different_net.tracks + different_net.vias, 0);
    let mut different_rules = net.clone();
    different_rules.clearance_nm *= 2;
    let (_, netclass_changed) = Grid::build_reusing(
        board,
        second,
        pitch,
        &layers,
        &geometry,
        &different_rules,
        Some(&cached),
    )
    .unwrap();
    assert_eq!(netclass_changed.tracks + netclass_changed.vias, 0);
    let (_, different_layers) =
        Grid::build_reusing(board, second, pitch, &[3, 0], &geometry, net, Some(&cached)).unwrap();
    assert_eq!(different_layers.tracks + different_layers.vias, 0);
    let addition = Track {
        net: "other".to_owned(),
        layer: "F.Cu".to_owned(),
        width_nm: 200_000,
        start: [4_500_000, 2_000_000],
        end: [4_500_000, 6_000_000],
    };
    geometry.add_current_branch(&addition, &request.nets[1]);
    let (changed, rejected) = Grid::build_reusing(
        board,
        second,
        pitch,
        &layers,
        &geometry,
        net,
        Some(&overlap),
    )
    .unwrap();
    let fresh_changed = Grid::build(board, second, pitch, &layers, &geometry, net).unwrap();
    assert_eq!(rejected.tracks + rejected.vias, 0);
    assert_eq!(changed.edges, fresh_changed.edges);
    assert_ne!(changed.edges, fresh.edges);
}

#[test]
fn worker_profiles_counts_and_caps_slowest_nets() {
    let mut input = fixture();
    input["nets"] = json!(
        (0..15)
            .map(|i| net(
                &format!("net-{i}"),
                "other",
                terminal(1_000_000, 250_000 + i * 500_000, "F.Cu"),
                terminal(1_500_000, 250_000 + i * 500_000, "F.Cu")
            ))
            .collect::<Vec<_>>()
    );
    let metrics = run(input).metrics;
    assert_eq!(metrics.profiled_net_count, 15);
    assert_eq!(metrics.slowest_nets.len(), 12);
    assert_eq!(metrics.windows_built, metrics.connection_attempts);
    assert!(metrics.windows_built >= metrics.windows_searched && metrics.windows_searched > 0);
    assert!(metrics.grid_nodes > metrics.windows_built);
    for net in metrics.slowest_nets {
        let attempt = &net.slowest_attempts[0];
        assert_eq!(net.attempt_count, 1);
        assert_eq!(attempt.windows_built, net.windows_built);
        assert!(attempt.slowest_windows.len() <= 2);
    }
}

#[test]
fn new_via_annulus_cannot_intersect_same_net_pad_without_that_pad_approval() {
    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["routing_layers"] = json!(["F.Cu"]);
    input["obstacles"] = json!([
        {"layer":"F.Cu","net":"+5V","pad_id":"landing","polygon":[
            [5_000_000,3_750_000],[5_150_000,3_750_000],[5_150_000,4_250_000],[5_000_000,4_250_000]
        ]},
        {"layer":"B.Cu","net":"+5V","pad_id":"different","polygon":[
            [1_250_000,1_250_000],[1_750_000,1_250_000],[1_750_000,1_750_000],[1_250_000,1_750_000]
        ]}
    ]);
    input["nets"] = json!([net(
        "+5V",
        "power",
        terminal(1_500_000, 4_000_000, "F.Cu"),
        json!({"x_nm":5_400_000,"y_nm":4_000_000,"layers":["In1.Cu"],"via_only":true})
    )]);
    let default = run(input.clone());
    assert_eq!(default.unresolved.len(), 1);
    assert_eq!(default.vias, []);
    input["via_in_pad_approved"] = json!(["different"]);
    assert_eq!(run(input.clone()).unresolved.len(), 1);
    input["via_in_pad_approved"] = json!(["landing"]);
    let approved = run(input.clone());
    assert_eq!(approved.unresolved, []);
    assert_eq!(approved.vias[0].at, [5_400_000, 4_000_000]);
    input["via_in_pad_approved"] = json!([]);
    input["drills"] =
        json!([{"at":[5_400_000,4_000_000],"net":"+5V","diameter_nm":300_000,"reusable":true}]);
    let reused = run(input);
    assert_eq!(reused.unresolved, []);
    assert_ne!(reused.tracks, []);
    assert_eq!(reused.vias, []);
}

fn pad_terminal(x: i64, y: i64, layer: &str, id: &str) -> Value {
    let mut value = terminal(x, y, layer);
    value["pad_id"] = json!(id);
    value
}

fn decoupling_fixture() -> Value {
    let mut input = fixture();
    let mut rail = net(
        "+5V",
        "power",
        pad_terminal(2_000_000, 3_000_000, "F.Cu", "ic"),
        pad_terminal(3_250_000, 3_000_000, "F.Cu", "cap1"),
    );
    rail["groups"].as_array_mut().unwrap().extend(
        json!([
            [pad_terminal(1_000_000, 3_000_000, "F.Cu", "cap2")],
            [pad_terminal(7_500_000, 3_000_000, "B.Cu", "rail")]
        ])
        .as_array()
        .unwrap()
        .iter()
        .cloned(),
    );
    rail["decoupling"] = json!([
        {"id":"c1","ic_pad_id":"ic","capacitor_pad_id":"cap1"},
        {"id":"c2","ic_pad_id":"ic","capacitor_pad_id":"cap2"}
    ]);
    input["nets"] = json!([rail]);
    input
}

#[test]
fn decouplers_route_direct_first_and_share_one_rail_via() {
    let result = run(decoupling_fixture());
    assert_eq!(result.unresolved, []);
    assert_eq!(result.decoupling.len(), 2);
    assert_eq!(result.vias.len(), 1);
    for (index, witness) in result.decoupling.iter().enumerate() {
        assert_eq!(witness.status, DecouplingStatus::Connected);
        assert_eq!(witness.layer.as_deref(), Some("F.Cu"));
        assert_eq!(witness.direct_tracks, result.tracks[index..=index]);
        assert_eq!(witness.rail_vias, result.vias);
    }
    assert_eq!(result.tracks[0].start, [2_000_000, 3_000_000]);
    assert_eq!(result.tracks[0].end, [3_250_000, 3_000_000]);
}

#[test]
fn blocked_rail_preserves_direct_decoupling_with_explicit_failure() {
    let mut input = decoupling_fixture();
    input["obstacles"] = json!([{"layer":"B.Cu","polygon":[
        [0,0],[9_000_000,0],[9_000_000,9_000_000],[0,9_000_000]
    ]}]);
    let result = run(input);
    assert_eq!(result.unresolved.len(), 1);
    assert_eq!(result.tracks.len(), 2);
    assert_eq!(result.vias, []);
    assert!(
        result
            .decoupling
            .iter()
            .all(|witness| witness.status == DecouplingStatus::RailFailed)
    );
}

#[test]
fn decoupler_with_existing_rail_contact_needs_no_additional_uplink_via() {
    let mut input = decoupling_fixture();
    let rail = &mut input["nets"][0];
    let groups = rail["groups"].as_array_mut().unwrap();
    let existing = groups.pop().unwrap();
    groups[0].as_array_mut().unwrap().push(existing[0].clone());
    let result = run(input);
    assert_eq!(result.unresolved, []);
    assert_eq!(result.tracks.len(), 2);
    assert_eq!(result.vias, []);
    assert!(result.decoupling.iter().all(|witness| {
        witness.status == DecouplingStatus::Connected && witness.rail_vias.is_empty()
    }));
}

#[test]
#[ignore = "requires a DX12 or Vulkan hardware adapter"]
fn directed_decoupling_uplink_agrees_between_gpu_and_cpu() {
    let mut input = decoupling_fixture();
    let cpu = run(input.clone());
    input["backend"] = json!("gpu");
    let gpu = run(input);
    assert_eq!(gpu.unresolved, []);
    assert!(gpu.metrics.gpu_dispatches > 0);
    assert_eq!(gpu.tracks, cpu.tracks);
    assert_eq!(gpu.vias, cpu.vias);
    assert_eq!(gpu.vias.len(), 1);
}

#[test]
fn ordinary_rail_cannot_add_another_via_or_feeder_stub_to_a_protected_local_branch() {
    let mut input = fixture();
    input["nets"] = json!([net(
        "+5V",
        "power",
        terminal(2_000_000, 3_000_000, "B.Cu"),
        terminal(5_000_000, 3_000_000, "B.Cu")
    )]);
    let request: Request = serde_json::from_value(input).unwrap();
    let rail = &request.nets[0];
    let mut geometry = crate::geometry::Geometry::new(&request);
    let branch = crate::protocol::Track {
        net: rail.name.clone(),
        layer: "B.Cu".to_owned(),
        start: [2_000_000, 3_000_000],
        end: [5_000_000, 3_000_000],
        width_nm: rail.width_nm,
    };
    let point = [3_000_000, 3_000_000];
    let later_via = [3_000_000, 3_300_000];
    assert!(geometry.via_clear(rail, later_via));
    geometry.protect_decoupling(&[&branch], &std::collections::HashSet::default());
    assert!(!geometry.via_clear(rail, later_via));
    assert!(!geometry.track_clear(rail, 3, [3_000_000, 4_000_000], point));
    assert!(geometry.track_clear(rail, 0, [3_000_000, 4_000_000], point));
    geometry.add_drill(point, rail.via_drill_nm, Some(&rail.name));
    assert!(geometry.via_clear(rail, point));
}

#[test]
fn a_real_guarded_endpoint_gets_a_chamfer_instead_of_an_orthogonal_approach() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    let at = [5_000_000, 4_000_000];
    input["nets"] = json!([net(
        "+5V",
        "power",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(at[0], at[1], "F.Cu")
    )]);
    let control = run(input.clone());
    assert_eq!(control.unresolved, []);
    assert_eq!(control.tracks.len(), 1);
    assert_eq!(control.tracks[0].start[1], control.tracks[0].end[1]);

    input["corner_guards"] = json!([{
        "net":"+5V","layer":"F.Cu","at":[5_000_500,4_000_000],"direction":[0,500_000]
    }]);
    let guarded = run(input);
    assert_eq!(guarded.unresolved, []);
    assert_eq!(guarded.vias, []);
    let approach = guarded
        .tracks
        .iter()
        .find_map(|track| {
            if track.end == at {
                Some(track.start)
            } else if track.start == at {
                Some(track.end)
            } else {
                None
            }
        })
        .expect("the exact authorized endpoint remains attached");
    assert!(crate::geometry::legal_corner_departure(
        &[[0, 500_000]],
        &[at, approach]
    ));
    assert_ne!(approach[1], at[1]);
}

#[test]
fn a_submicron_segment_cannot_hide_the_effective_corner_direction() {
    let guards = [[0, 500_000]];
    assert!(!crate::geometry::legal_corner_departure(
        &guards,
        &[[0, 0], [0, 20], [300_000, 20]]
    ));
    assert!(!crate::geometry::legal_corner_departure(
        &guards,
        &[[0, 0], [300_000, 350]]
    ));
    assert!(crate::geometry::legal_corner_departure(
        &guards,
        &[[0, 0], [300_000, 300_000]]
    ));
}

#[test]
fn arbitrarily_rotated_pad_falls_back_to_an_octilinear_exit() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    let pad = [
        [1_720_000, 2_540_000],
        [2_520_000, 3_140_000],
        [2_280_000, 3_460_000],
        [1_480_000, 2_860_000],
    ];
    input["obstacles"] =
        json!([{"layer":"F.Cu","net":"signal","pad_id":"rotated","polygon":pad,"pad_contact":pad}]);
    let origin = [2_000_000, 3_000_000];
    let mut source = pad_terminal(origin[0], origin[1], "F.Cu", "rotated");
    source["breakout_axis"] = json!([800_000, 600_000]);
    input["nets"] = json!([net(
        "signal",
        "other",
        source,
        terminal(6_000_000, 6_000_000, "F.Cu")
    )]);
    let result = run(input);
    assert_eq!(result.unresolved, []);
    assert_eq!(result.pad_breakouts[0].status, BreakoutStatus::Fallback);
    let first = &result.tracks[0];
    assert!(crate::geometry::covers(&pad, first.start));
    assert!(crate::octilinear::is_segment(first.start, first.end));
}

#[test]
fn rotated_off_grid_pad_uses_only_actual_contact_copper_to_reach_the_override_grid() {
    use crate::geometry::covers;
    use crate::octilinear::is_segment;

    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["grid_origin_nm"] = json!([-30_000, 40_000]);
    input["routing_layers"] = json!(["F.Cu"]);
    let center = [2_013_000, 3_022_000];
    let pad = [
        [1_810_000, 2_840_000],
        [2_270_000, 3_135_000],
        [2_220_000, 3_205_000],
        [1_760_000, 2_910_000],
    ];
    input["obstacles"] = json!([{
        "layer": "F.Cu", "net": "signal", "pad_id": "pad",
        "polygon": pad, "pad_contact": pad,
    }]);
    let mut source = pad_terminal(center[0], center[1], "F.Cu", "pad");
    source["breakout_axis"] = json!([460_000, 295_000]);
    input["nets"] = json!([net(
        "signal",
        "other",
        source,
        terminal(6_070_000, 6_040_000, "F.Cu")
    )]);

    let result = run(input.clone());
    assert_eq!(result.unresolved, []);
    assert_eq!(result.pad_breakouts[0].status, BreakoutStatus::Fallback);
    let request: Request = serde_json::from_value(input.clone()).unwrap();
    for track in &result.tracks {
        assert!(is_segment(track.start, track.end));
        for at in [track.start, track.end] {
            assert!(request.on_grid(at) || covers(&pad, at));
        }
    }
    let launch = result.tracks.first().unwrap().start;
    assert!(covers(&pad, launch));
    assert_ne!(launch, center);
    input["obstacles"][0]["pad_contact"] = json!([]);
    let unknown = run(input);
    assert_eq!(unknown.tracks, []);
    assert_eq!(unknown.unresolved[0].failure, Failure::PadExit);
    assert!(unknown.unresolved[0].reason.contains("routing grid"));
}

#[test]
fn layer_change_satisfies_both_override_pitches_and_the_board_origin() {
    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["grid_origin_nm"] = json!([20_000, -40_000]);
    input["via_grid_nm"] = json!([150_000, 250_000]);
    input["nets"] = json!([net(
        "signal",
        "fast",
        terminal(1_020_000, 1_060_000, "F.Cu"),
        terminal(7_020_000, 7_060_000, "B.Cu")
    )]);
    let result = run(input.clone());
    let request: Request = serde_json::from_value(input).unwrap();
    assert_eq!(result.unresolved, []);
    assert_eq!(result.vias.len(), 1);
    let via = &result.vias[0];
    assert!(request.on_grid(via.at) && request.on_via_grid(via.at));
    assert!(result.tracks.iter().all(|track| {
        request.on_grid(track.start)
            && request.on_grid(track.end)
            && crate::octilinear::is_segment(track.start, track.end)
    }));
}

#[test]
fn narrow_off_grid_pads_use_one_short_attachment_at_each_end() {
    use crate::geometry::{covers, pad_access_segment, track_segment_legal};

    let mut input = fixture();
    input["grid_nm"] = json!(300_000);
    input["track_grid_nm"] = json!([100_000, 150_000]);
    input["grid_origin_nm"] = json!([-10_000, 20_000]);
    input["routing_layers"] = json!(["F.Cu"]);
    let first = [
        [1_943_000, 3_124_000],
        [1_953_000, 3_124_000],
        [1_953_000, 3_132_000],
        [1_943_000, 3_132_000],
    ];
    let second = [
        [6_534_000, 4_970_000],
        [6_544_000, 4_970_000],
        [6_544_000, 4_980_000],
        [6_534_000, 4_980_000],
    ];
    input["obstacles"] = json!([
        {"layer": "F.Cu", "net": "signal", "pad_id": "first", "polygon": first, "pad_contact": first},
        {"layer": "F.Cu", "net": "signal", "pad_id": "second", "polygon": second, "pad_contact": second},
    ]);
    input["nets"] = json!([net(
        "signal",
        "other",
        pad_terminal(1_948_000, 3_128_000, "F.Cu", "first"),
        pad_terminal(6_539_000, 4_975_000, "F.Cu", "second"),
    )]);
    let request: Request = serde_json::from_value(input.clone()).unwrap();
    let result = run(input);
    assert_eq!(result.unresolved, []);
    let mut contacts = Vec::new();
    for track in &result.tracks {
        assert!(track_segment_legal(
            &request,
            &track.net,
            &track.layer,
            track.start,
            track.end
        ));
        for (a, b) in [(track.start, track.end), (track.end, track.start)] {
            if !request.on_grid(a) {
                assert!(pad_access_segment(&request, a, b));
                contacts.push(a);
            }
        }
    }
    assert_eq!(contacts.len(), 2);
    assert!(contacts.iter().any(|&point| covers(&first, point)));
    assert!(contacts.iter().any(|&point| covers(&second, point)));
}

#[test]
fn rectangular_pad_reports_clearance_safe_fallback_if_lengthwise_exits_are_blocked() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    input["obstacles"] = json!([
        {"layer":"F.Cu","net":"signal","pad_id":"rect","polygon":[
            [1_650_000,3_900_000],[2_350_000,3_900_000],[2_350_000,4_100_000],[1_650_000,4_100_000]
        ]},
        {"layer":"F.Cu","polygon":[[1_000_000,3_650_000],[1_600_000,3_650_000],[1_600_000,4_350_000],[1_000_000,4_350_000]]},
        {"layer":"F.Cu","polygon":[[2_400_000,3_650_000],[3_000_000,3_650_000],[3_000_000,4_350_000],[2_400_000,4_350_000]]}
    ]);
    input["obstacles"][0]["pad_contact"] = input["obstacles"][0]["polygon"].clone();
    let mut source = pad_terminal(2_000_000, 4_000_000, "F.Cu", "rect");
    source["breakout_axis"] = json!([1, 0]);
    input["nets"] = json!([net(
        "signal",
        "other",
        source,
        terminal(2_000_000, 6_000_000, "F.Cu")
    )]);
    let result = run(input);
    assert_eq!(result.unresolved, []);
    assert_eq!(result.pad_breakouts[0].status, BreakoutStatus::Fallback);
    assert_eq!(result.tracks[0].start[0], result.tracks[0].end[0]);
}

#[test]
fn power_forest_keeps_clear_routes_when_the_first_group_is_isolated() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    input["max_ripups"] = json!(3);
    input["obstacles"] = json!([{"layer":"F.Cu","polygon":[
        [2_500_000,0],[3_200_000,0],[3_200_000,9_000_000],[2_500_000,9_000_000]
    ]}]);
    let mut rail = net(
        "+5V",
        "power",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(5_000_000, 4_000_000, "F.Cu"),
    );
    rail["groups"]
        .as_array_mut()
        .unwrap()
        .push(json!([terminal(7_500_000, 4_000_000, "F.Cu")]));
    input["nets"] = json!([rail]);
    let result = run(input);
    assert_eq!(result.metrics.routed_nets, 0);
    assert_eq!(result.metrics.ripup_attempts, 0);
    assert_eq!(result.unresolved.len(), 1);
    assert_eq!(result.unresolved[0].net, "+5V");
    assert!(result.unresolved[0].reason.contains("linked 1 of 2"));
    assert_eq!(result.tracks.len(), 1);
    assert_eq!(result.tracks[0].start, [5_000_000, 4_000_000]);
    assert_eq!(result.tracks[0].end, [7_500_000, 4_000_000]);
}

#[test]
fn power_forest_removes_obstructed_plane_taps_before_applying_the_anchor_cap() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    input["obstacles"] = json!([{"layer":"In1.Cu","polygon":[
        [1_200_000,1_200_000],[4_200_000,1_200_000],[4_200_000,4_200_000],[1_200_000,4_200_000]
    ]}]);
    let mut rail = net(
        "+5V",
        "power",
        terminal(2_000_000, 3_000_000, "F.Cu"),
        terminal(2_000_000, 6_000_000, "F.Cu"),
    );
    let mut taps: Vec<_> = (0..6)
        .flat_map(|x| {
            (0..6).map(move |y| {
                json!({"x_nm":1_750_000+250_000*x,"y_nm":1_750_000+250_000*y,
               "layers":["In1.Cu"],"via_only":true})
            })
        })
        .collect();
    taps.push(json!({"x_nm":7_250_000,"y_nm":5_000_000,"layers":["In1.Cu"],"via_only":true}));
    rail["groups"].as_array_mut().unwrap().push(json!(taps));
    input["nets"] = json!([rail]);
    let result = run(input);
    assert_eq!(result.metrics.routed_nets, 1);
    assert_eq!(result.unresolved, []);
    assert!(
        result
            .vias
            .iter()
            .any(|via| via.at == [7_250_000, 5_000_000])
    );
}

#[test]
fn through_vias_respect_same_net_drills_and_reuse_existing_barrels() {
    let mut input = fixture();
    input["min_hole_to_hole_nm"] = json!(300_000);
    input["drills"] = json!([{
        "at":[4_000_000,4_000_000], "diameter_nm":300_000, "net":"+5V", "reusable":false
    }]);
    input["nets"] = json!([net(
        "+5V",
        "power",
        terminal(4_000_000, 4_000_000, "F.Cu"),
        terminal(4_000_000, 4_000_000, "B.Cu")
    )]);
    let avoided = run(input.clone());
    assert_eq!(avoided.unresolved, []);
    assert_eq!(avoided.vias.len(), 1);
    let via = &avoided.vias[0];
    assert!(crate::geometry::drills_separate(
        via.at,
        via.drill_nm,
        [4_000_000, 4_000_000],
        300_000,
        300_000
    ));
    input["drills"][0]["reusable"] = json!(true);
    let reused = run(input);
    assert_eq!(reused.unresolved, []);
    assert_eq!(reused.tracks, []);
    assert_eq!(reused.vias, []);
}

#[test]
fn off_center_pad_contact_can_escape_when_the_pad_center_is_blocked() {
    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["routing_layers"] = json!(["B.Cu"]);
    input["obstacles"] = json!([{"layer":"B.Cu","polygon":[
        [2_670_000,3_700_000],[3_200_000,3_700_000],[3_200_000,5_000_000],[2_670_000,5_000_000]
    ]}]);
    let mut rail = net(
        "+5V",
        "power",
        pad_terminal(2_520_000, 4_300_000, "B.Cu", "rail"),
        terminal(1_000_000, 4_300_000, "B.Cu"),
    );
    rail["width_nm"] = json!(500_000);
    rail["clearance_nm"] = json!(100_000);
    input["nets"] = json!([rail]);
    assert_eq!(run(input.clone()).unresolved.len(), 1);
    let pad = [
        [2_245_000, 4_276_000],
        [2_535_000, 4_276_000],
        [2_535_000, 4_324_000],
        [2_245_000, 4_324_000],
    ];
    input["obstacles"].as_array_mut().unwrap().push(json!({
        "layer": "B.Cu", "net": "+5V", "pad_id": "rail", "polygon": pad, "pad_contact": pad,
    }));
    let result = run(input);
    assert_eq!(result.unresolved, []);
    let contact = result.tracks[0].start;
    assert!(crate::geometry::covers(&pad, contact));
    assert_ne!(contact, [2_520_000, 4_300_000]);
    assert!(
        result
            .tracks
            .iter()
            .any(|track| track.start[0] % 100_000 == 0 && track.end[0] % 100_000 == 0)
    );
    assert_eq!(result.vias, []);
}

#[test]
fn same_pass_independent_batch_matches_serial_and_does_not_cross_priorities() {
    let mut input = fixture();
    input["nets"] = json!([
        net(
            "z-data",
            "other",
            terminal(1_000_000, 7_500_000, "F.Cu"),
            terminal(7_000_000, 7_500_000, "F.Cu")
        ),
        net(
            "a-power",
            "power",
            terminal(1_000_000, 1_500_000, "F.Cu"),
            terminal(7_000_000, 1_500_000, "F.Cu")
        ),
        net(
            "b-data",
            "other",
            terminal(1_000_000, 4_500_000, "F.Cu"),
            terminal(7_000_000, 4_500_000, "F.Cu")
        ),
        net(
            "clock",
            "fast",
            terminal(1_000_000, 3_000_000, "F.Cu"),
            terminal(7_000_000, 3_000_000, "F.Cu")
        )
    ]);
    let serial = run(input.clone());
    let batch = simulate_batches(input);
    assert_eq!(batch.unresolved, []);
    assert_eq!(batch.metrics.gpu_batches, 1);
    assert_eq!(batch.metrics.gpu_max_batch_size, 2);
    assert_eq!(batch.metrics.gpu_batch_searches, 2);
    assert_eq!(batch.metrics.gpu_batch_accepted, 2);
    assert_eq!(batch.metrics.gpu_batch_retries, 0);
    assert_eq!(serial.metrics.gpu_batches, 0);
    assert_eq!(
        serde_json::to_value(batch.tracks).unwrap(),
        serde_json::to_value(serial.tracks).unwrap()
    );
    assert_eq!(
        serde_json::to_value(batch.vias).unwrap(),
        serde_json::to_value(serial.vias).unwrap()
    );
}

#[test]
fn batch_retries_the_later_crossing_candidate_against_accepted_copper() {
    let mut input = fixture();
    input["nets"] = json!([
        net(
            "z-vertical",
            "other",
            terminal(4_500_000, 1_000_000, "F.Cu"),
            terminal(4_500_000, 8_000_000, "F.Cu")
        ),
        net(
            "a-horizontal",
            "other",
            terminal(1_000_000, 4_500_000, "F.Cu"),
            terminal(8_000_000, 4_500_000, "F.Cu")
        )
    ]);
    let serial = run(input.clone());
    let batch = simulate_batches(input);
    assert_eq!(batch.unresolved, []);
    assert_eq!(batch.metrics.gpu_batch_searches, 2);
    assert_eq!(batch.metrics.gpu_batch_accepted, 1);
    assert_eq!(batch.metrics.gpu_batch_retries, 1);
    assert_eq!(
        serde_json::to_value(batch.tracks).unwrap(),
        serde_json::to_value(serial.tracks).unwrap()
    );
    assert_eq!(
        serde_json::to_value(batch.vias).unwrap(),
        serde_json::to_value(serial.vias).unwrap()
    );
}

#[test]
fn batch_size_is_bounded_and_broad_terminal_groups_use_the_normal_router() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    input["outline"] = json!([
        [0, 0],
        [9_000_000, 0],
        [9_000_000, 75_000_000],
        [0, 75_000_000]
    ]);
    let mut nets: Vec<_> = (0..34)
        .map(|index| {
            let y = 1_500_000 + index * 2_000_000;
            net(
                &format!("pair-{index:02}"),
                "other",
                terminal(1_000_000, y, "F.Cu"),
                terminal(7_000_000, y, "F.Cu"),
            )
        })
        .collect();
    let mut broad = net(
        "z-broad",
        "other",
        terminal(1_000_000, 70_000_000, "F.Cu"),
        terminal(7_000_000, 70_000_000, "F.Cu"),
    );
    broad["groups"][0] = json!(
        (0..5)
            .map(|offset| terminal(1_000_000 + offset * 25_000, 70_000_000, "F.Cu"))
            .collect::<Vec<_>>()
    );
    nets.push(broad);
    input["nets"] = json!(nets);
    let result = simulate_batches(input);
    assert_eq!(result.unresolved, []);
    assert_eq!(result.metrics.routed_nets, 35);
    assert_eq!(result.metrics.gpu_batches, 2);
    assert_eq!(result.metrics.gpu_max_batch_size, 32);
    assert_eq!(result.metrics.gpu_batch_searches, 34);
    assert_eq!(result.metrics.gpu_batch_accepted, 34);
}

#[test]
fn refillable_surface_pour_is_passable_but_fixed_copper_is_not() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    input["nets"] = json!([net(
        "logic",
        "other",
        terminal(1_000_000, 4_500_000, "F.Cu"),
        terminal(8_000_000, 4_500_000, "F.Cu")
    )]);
    input["obstacles"] = json!([{
        "layer": "F.Cu", "net": "GND", "zone": true,
        "polygon": [[3_500_000, 0], [5_500_000, 0], [5_500_000, 9_000_000], [3_500_000, 9_000_000]]
    }]);
    let refillable = run(input.clone());
    assert_eq!(refillable.unresolved, []);
    assert_ne!(refillable.tracks, []);
    input["obstacles"][0]["zone"] = json!(false);
    let fixed = run(input);
    assert_eq!(fixed.unresolved.len(), 1);
    assert_eq!(fixed.tracks, []);
}

#[test]
fn passes_reserve_planes_and_preserve_off_grid_endpoints() {
    let mut fixture = fixture();
    let pad = [
        [1_037_000, 1_247_000],
        [1_043_000, 1_247_000],
        [1_043_000, 1_253_000],
        [1_037_000, 1_253_000],
    ];
    fixture["obstacles"] = json!([{"layer":"F.Cu", "net":"supply", "pad_id":"supply-pad", "polygon":pad, "pad_contact":pad}, {
        "layer": "In1.Cu", "net": "GND", "zone": true,
        "polygon": [[500_000, 500_000], [8_500_000, 500_000], [8_500_000, 8_500_000], [500_000, 8_500_000]]
    }]);
    fixture["nets"] = json!([
        net(
            "logic",
            "other",
            terminal(750_000, 7_000_000, "F.Cu"),
            terminal(8_250_000, 7_000_000, "F.Cu")
        ),
        net(
            "clock",
            "fast",
            terminal(750_000, 4_000_000, "F.Cu"),
            terminal(8_250_000, 4_000_000, "F.Cu")
        ),
        net(
            "supply",
            "power",
            pad_terminal(1_040_000, 1_250_000, "F.Cu", "supply-pad"),
            json!({"x_nm": 7_750_000, "y_nm": 1_000_000, "layers": ["In2.Cu"], "via_only": true})
        ),
    ]);
    fixture["nets"][1]["allowed_layers"] = json!(["F.Cu"]);
    let result = run(fixture);
    assert_eq!(result.unresolved, []);
    assert_eq!(result.metrics.routed_nets, 3);
    assert_eq!(result.tracks.first().unwrap().net, "supply");
    assert!(result.tracks.iter().all(|track| track.layer == "F.Cu"));
    assert!(
        result
            .tracks
            .iter()
            .any(|track| crate::geometry::covers(&pad, track.start))
    );
    assert!(
        result
            .vias
            .iter()
            .any(|via| via.at == [7_750_000, 1_000_000])
    );
    assert!(result.metrics.cpu_expanded > 0);
}

#[test]
fn hard_obstacle_obeys_layer_allowlist_and_forces_real_layer_transitions() {
    let mut fixture = fixture();
    fixture["obstacles"] = json!([{
        "layer": "F.Cu", "polygon": [[4_000_000, 0], [5_000_000, 0], [5_000_000, 9_000_000], [4_000_000, 9_000_000]]
    }]);
    fixture["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(8_000_000, 4_000_000, "F.Cu")
    )]);
    let result = run(fixture.clone());
    assert_eq!(result.unresolved, []);
    assert_eq!(result.vias.len(), 2);
    assert!(result.tracks.iter().any(|track| track.layer == "B.Cu"));
    fixture["nets"][0]["allowed_layers"] = json!(["F.Cu"]);
    let restricted = run(fixture);
    assert_eq!(restricted.unresolved.len(), 1);
    assert_eq!(restricted.tracks, []);
    assert_eq!(restricted.vias, []);
}

#[test]
fn exact_cutout_clearance_checks_segments_as_well_as_grid_points() {
    let mut fixture = fixture();
    fixture["routing_layers"] = json!(["F.Cu"]);
    fixture["cutouts"] = json!([[
        [4_100_000, 1_250_000],
        [4_120_000, 1_250_000],
        [4_120_000, 7_750_000],
        [4_100_000, 7_750_000]
    ]]);
    fixture["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(8_000_000, 4_000_000, "F.Cu")
    )]);
    let result = run(fixture);
    assert_eq!(result.unresolved, []);
    assert!(
        result
            .tracks
            .iter()
            .any(|track| track.start[1] < 1_000_000 || track.start[1] > 8_000_000)
    );
}

#[test]
fn auto_uses_cpu_until_a_board_class_has_a_measured_gpu_speedup() {
    let mut fixture = fixture();
    fixture["backend"] = json!("auto");
    let result = run(fixture);
    assert_eq!(result.backend, Backend::Cpu);
    assert!(result.metrics.adapter.is_none());
    assert!(
        result
            .metrics
            .selection_reason
            .contains("speedup threshold")
    );
}

#[test]
fn later_pass_ripup_keeps_both_nets_or_restores_earlier_copper() {
    let mut fixture = fixture();
    fixture["obstacles"] = json!([
        {"layer":"F.Cu", "net":"power", "polygon":[[0,3_300_000],[1_100_000,3_300_000],[1_100_000,5_700_000],[0,5_700_000]]},
        {"layer":"F.Cu", "net":"power", "polygon":[[7_900_000,3_300_000],[9_000_000,3_300_000],[9_000_000,5_700_000],[7_900_000,5_700_000]]},
        {"layer":"F.Cu", "net":"clock", "polygon":[[3_300_000,0],[5_700_000,0],[5_700_000,1_100_000],[3_300_000,1_100_000]]},
        {"layer":"F.Cu", "net":"clock", "polygon":[[3_300_000,7_900_000],[5_700_000,7_900_000],[5_700_000,9_000_000],[3_300_000,9_000_000]]}
    ]);
    fixture["nets"] = json!([
        net(
            "power",
            "power",
            terminal(1_000_000, 4_500_000, "F.Cu"),
            terminal(8_000_000, 4_500_000, "F.Cu")
        ),
        net(
            "clock",
            "fast",
            terminal(4_500_000, 1_000_000, "F.Cu"),
            terminal(4_500_000, 8_000_000, "F.Cu")
        )
    ]);
    fixture["nets"][1]["allowed_layers"] = json!(["F.Cu"]);
    let baseline = run(fixture.clone());
    assert_eq!(baseline.unresolved[0].net, "clock");
    fixture["max_ripups"] = json!(1);
    let recovered = run(fixture.clone());
    assert_eq!(recovered.unresolved, []);
    assert_eq!(recovered.metrics.ripups, 1);
    assert_eq!(recovered.metrics.ripup_history[0].displaced_net, "power");
    assert_eq!(recovered.displaced_tracks, baseline.tracks);
    assert!(
        recovered
            .tracks
            .iter()
            .any(|track| track.net == "power" && track.layer == "B.Cu")
    );

    fixture["nets"][0]["allowed_layers"] = json!(["F.Cu"]);
    let restored = run(fixture);
    assert_eq!(restored.metrics.ripup_attempts, 1);
    assert_eq!(restored.metrics.ripups, 0);
    assert_eq!(restored.displaced_tracks, []);
    assert_eq!(restored.unresolved[0].net, "clock");
    assert_eq!(restored.tracks, baseline.tracks);
}

#[test]
fn scarce_single_layer_escape_routes_first_regardless_of_net_names_or_input_order() {
    let mut input = fixture();
    input["obstacles"] = json!([
        {"layer":"F.Cu","net":"wide","polygon":[[0,4_200_000],[900_000,4_200_000],[900_000,4_800_000],[0,4_800_000]]},
        {"layer":"F.Cu","net":"wide","polygon":[[8_100_000,4_200_000],[9_000_000,4_200_000],[9_000_000,4_800_000],[8_100_000,4_800_000]]},
        {"layer":"F.Cu","net":"wall","polygon":[[3_200_000,0],[4_060_000,0],[4_060_000,1_500_000],[3_200_000,1_500_000]]},
        {"layer":"F.Cu","net":"wall","polygon":[[4_940_000,0],[5_800_000,0],[5_800_000,1_500_000],[4_940_000,1_500_000]]}
    ]);
    input["nets"] = json!([
        net(
            "wide",
            "other",
            terminal(500_000, 4_500_000, "F.Cu"),
            terminal(8_500_000, 4_500_000, "F.Cu")
        ),
        net(
            "z-escape",
            "other",
            terminal(4_500_000, 500_000, "F.Cu"),
            terminal(4_500_000, 8_500_000, "F.Cu")
        )
    ]);
    input["nets"][1]["allowed_layers"] = json!(["F.Cu"]);
    let first = run(input.clone());
    assert_eq!(first.unresolved, []);
    assert_eq!(first.tracks[0].net, "z-escape");
    assert!(
        first
            .tracks
            .iter()
            .any(|track| track.net == "wide" && track.layer == "B.Cu")
    );
    input["nets"][1]["name"] = json!("a-escape");
    input["nets"].as_array_mut().unwrap().reverse();
    let second = run(input.clone());
    let repeats = run(input);
    assert_eq!(second.unresolved, []);
    assert_eq!(second.tracks, repeats.tracks);
    assert_eq!(second.vias, repeats.vias);
    let shape = |reply: Reply| {
        reply
            .tracks
            .into_iter()
            .map(|track| (track.layer, track.start, track.end))
            .collect::<Vec<_>>()
    };
    assert_eq!(shape(first), shape(second));
}

#[test]
fn corridor_refinement_retains_the_terminal_for_an_off_center_pad_contact() {
    // Three spread-out pads from the PCBWorld development failure on NET1.
    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["layers"] = json!(["F.Cu", "B.Cu"]);
    input["outline"] = json!([
        [0, 0],
        [100_000_000, 0],
        [100_000_000, 110_000_000],
        [0, 110_000_000]
    ]);
    let mut groups = Vec::new();
    let mut obstacles = Vec::new();
    for (id, x, y, layers) in [
        ("a", 80_100_000, 51_900_000, vec!["F.Cu"]),
        ("b", 5_700_000, 34_500_000, vec!["F.Cu", "B.Cu"]),
        ("c", 21_300_000, 93_300_000, vec!["B.Cu"]),
    ] {
        let r = 1_200_000;
        let copper = [
            [x - r, y - r],
            [x + r, y - r],
            [x + r, y + r],
            [x - r, y + r],
        ];
        for layer in &layers {
            obstacles.push(json!({"layer":layer,"net":"NET1","pad_id":id,"polygon":copper,"pad_contact":copper}));
        }
        groups.push(json!([{"x_nm":x, "y_nm":y, "layers":layers, "pad_id":id}]));
    }
    input["obstacles"] = json!(obstacles);
    input["nets"] = json!([{"name":"NET1", "pass":"other", "width_nm":300_000, "clearance_nm":300_000,
                            "via_diameter_nm":1_200_000, "via_drill_nm":600_000, "groups":groups}]);
    let result = run(input);
    assert!(
        result.unresolved.is_empty(),
        "{}",
        serde_json::to_string(&result.unresolved).unwrap()
    );
    assert_eq!(result.metrics.corridor_completed, 2);
}

#[test]
fn oversized_fine_grid_is_refined_around_a_board_cutout() {
    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["routing_layers"] = json!(["F.Cu"]);
    input["outline"] = json!([
        [0, 0],
        [78_000_000, 0],
        [78_000_000, 48_000_000],
        [0, 48_000_000]
    ]);
    input["cutouts"] = json!([[
        [31_000_000, 350_000],
        [48_000_000, 350_000],
        [48_000_000, 37_000_000],
        [31_000_000, 37_000_000]
    ]]);
    input["nets"] = json!([net(
        "detour",
        "other",
        terminal(2_000_000, 3_000_000, "F.Cu"),
        terminal(75_000_000, 43_000_000, "F.Cu")
    )]);
    let result = run(input);
    assert!(
        result.unresolved.is_empty(),
        "{}",
        serde_json::to_string(&result.unresolved).unwrap()
    );
    assert_eq!(result.metrics.corridor_completed, 1);
    assert!(result.metrics.oversized_windows > 0);
    assert!((2..=48).contains(&result.metrics.corridor_refinement_windows));
    let profile = &result.metrics.slowest_nets[0].slowest_attempts[0];
    assert!(profile.peak_window_nodes <= 180_000);
    assert!(
        result
            .tracks
            .iter()
            .any(|track| track.start[0].min(track.end[0]) <= 39_000_000
                && track.start[0].max(track.end[0]) >= 39_000_000
                && track.start[1].min(track.end[1]) > 37_000_000)
    );
    let route = result.tracks;
    for pair in route.windows(2) {
        assert_eq!(pair[0].end, pair[1].start);
        let u = [
            pair[0].end[0] - pair[0].start[0],
            pair[0].end[1] - pair[0].start[1],
        ];
        let v = [
            pair[1].end[0] - pair[1].start[0],
            pair[1].end[1] - pair[1].start[1],
        ];
        let dot = i128::from(u[0]) * i128::from(v[0]) + i128::from(u[1]) * i128::from(v[1]);
        let cross = i128::from(u[0]) * i128::from(v[1]) - i128::from(u[1]) * i128::from(v[0]);
        assert!(dot > 0 && cross.abs() <= dot);
    }
}

#[test]
fn frontier_identifies_both_provisional_blockers_and_pair_repair_restores_or_reconnects() {
    let mut input = fixture();
    let mut obstacles = Vec::new();
    let mut nets = Vec::new();
    for (name, y) in [("rail-a", 3_000_000), ("rail-b", 6_000_000)] {
        obstacles.push(json!({"layer":"F.Cu","net":name,"polygon":[
            [0,y-400_000],[900_000,y-400_000],[900_000,y+400_000],[0,y+400_000]]}));
        obstacles.push(json!({"layer":"F.Cu","net":name,"polygon":[
            [8_100_000,y-400_000],[9_000_000,y-400_000],[9_000_000,y+400_000],[8_100_000,y+400_000]]}));
        nets.push(net(
            name,
            "power",
            terminal(500_000, y, "F.Cu"),
            terminal(8_500_000, y, "F.Cu"),
        ));
    }
    let mut signal = net(
        "signal",
        "fast",
        terminal(4_500_000, 1_000_000, "F.Cu"),
        terminal(4_500_000, 8_000_000, "F.Cu"),
    );
    signal["allowed_layers"] = json!(["F.Cu"]);
    obstacles.extend([
        json!({"layer":"F.Cu","net":"signal","polygon":[[4_100_000,0],[4_900_000,0],[4_900_000,1_100_000],[4_100_000,1_100_000]]}),
        json!({"layer":"F.Cu","net":"signal","polygon":[[4_100_000,7_900_000],[4_900_000,7_900_000],[4_900_000,9_000_000],[4_100_000,9_000_000]]}),
    ]);
    nets.push(signal);
    input["obstacles"] = json!(obstacles);
    input["nets"] = json!(nets);
    let baseline = run(input.clone());
    assert_eq!(baseline.unresolved[0].failure, Failure::BlockedFrontier);
    assert!(
        baseline.unresolved[0]
            .blockers
            .iter()
            .any(|row| row.net == "rail-a" && row.layer == "F.Cu")
    );
    input["max_ripups"] = json!(3);
    let restored_input = {
        let mut restored_input = input.clone();
        restored_input["nets"][1]["allowed_layers"] = json!(["F.Cu"]);
        restored_input["max_ripups"] = json!(5);
        restored_input
    };
    let improved = run(input);
    assert!(
        improved.unresolved.is_empty(),
        "{}",
        serde_json::to_string(&improved.unresolved).unwrap()
    );
    assert_eq!(improved.metrics.pair_ripup_attempts, 1);
    assert_eq!(improved.metrics.ripup_history.len(), 2);
    assert_eq!(improved.displaced_tracks, baseline.tracks);
    let restored = run(restored_input);
    assert_eq!(restored.unresolved[0].net, "signal");
    assert_eq!(restored.metrics.pair_ripup_attempts, 1);
    assert!(restored.metrics.repeated_ripups_skipped > 0);
    assert_eq!(restored.displaced_tracks, []);
    assert_eq!(restored.tracks, baseline.tracks);
    assert_eq!(restored.vias, baseline.vias);
}

#[test]
fn search_budget_has_a_distinct_failure_from_a_blocked_pad_exit() {
    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["routing_layers"] = json!(["F.Cu"]);
    let mut blocked = input.clone();
    blocked["obstacles"] = json!([{"layer":"F.Cu","net":"fixed","item_id":"blocked-pad-exit","polygon":[
        [500_000,500_000],[1_500_000,500_000],[1_500_000,1_500_000],[500_000,1_500_000]]}]);
    blocked["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 1_000_000, "F.Cu"),
        terminal(6_000_000, 6_000_000, "F.Cu")
    )]);
    let blocked = run(blocked);
    assert_eq!(blocked.unresolved[0].failure, Failure::PadExit);
    assert!(
        blocked.unresolved[0]
            .blockers
            .iter()
            .any(|row| row.item_id.as_deref() == Some("blocked-pad-exit"))
    );
    input["outline"] = json!([
        [0, 0],
        [1_800_000_000, 0],
        [1_800_000_000, 1_800_000_000],
        [0, 1_800_000_000]
    ]);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 1_000_000, "F.Cu"),
        terminal(1_750_000_000, 1_750_000_000, "F.Cu")
    )]);
    let budget = run(input);
    assert_eq!(budget.unresolved[0].failure, Failure::SearchBudget);
    assert_eq!(budget.metrics.oversized_windows, 3);
}

#[test]
fn a_pad_with_legal_grid_nodes_but_no_exit_reports_the_enclosure() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(2_000_000, 4_500_000, "F.Cu"),
        terminal(8_000_000, 4_500_000, "F.Cu")
    )]);
    input["obstacles"] = json!([
        {"layer":"F.Cu","net":"north","item_id":"north-id","polygon":[[1_050_000,3_550_000],[2_950_000,3_550_000],[2_950_000,3_800_000],[1_050_000,3_800_000]]},
        {"layer":"F.Cu","net":"south","item_id":"south-id","polygon":[[1_050_000,5_200_000],[2_950_000,5_200_000],[2_950_000,5_450_000],[1_050_000,5_450_000]]},
        {"layer":"F.Cu","net":"west","item_id":"west-id","polygon":[[1_050_000,3_800_000],[1_300_000,3_800_000],[1_300_000,5_200_000],[1_050_000,5_200_000]]},
        {"layer":"F.Cu","net":"east","item_id":"east-id","polygon":[[2_700_000,3_800_000],[2_950_000,3_800_000],[2_950_000,5_200_000],[2_700_000,5_200_000],[2_700_000,3_800_000]]}
    ]);
    let result = run(input);
    assert_eq!(result.unresolved[0].failure, Failure::PadExit);
    assert!(result.metrics.blocked_pad_windows > 0);
    assert!(result.metrics.blocked_frontier_windows > 0);
    for id in ["north-id", "south-id", "west-id", "east-id"] {
        assert!(
            result.unresolved[0]
                .blockers
                .iter()
                .any(|row| row.item_id.as_deref() == Some(id))
        );
    }
}

#[test]
fn multigroup_ripup_replaces_only_the_blocking_branch() {
    let mut input = fixture();
    input["obstacles"] = json!([
        {"layer":"F.Cu","net":"trunk","polygon":[[0,4_200_000],[900_000,4_200_000],[900_000,4_800_000],[0,4_800_000]]},
        {"layer":"F.Cu","net":"trunk","polygon":[[8_100_000,4_200_000],[9_000_000,4_200_000],[9_000_000,4_800_000],[8_100_000,4_800_000]]},
        {"layer":"F.Cu","net":"signal","polygon":[[4_100_000,0],[4_900_000,0],[4_900_000,1_100_000],[4_100_000,1_100_000]]},
        {"layer":"F.Cu","net":"signal","polygon":[[4_100_000,7_900_000],[4_900_000,7_900_000],[4_900_000,9_000_000],[4_100_000,9_000_000]]}
    ]);
    let mut trunk = net(
        "trunk",
        "fast",
        terminal(500_000, 4_500_000, "F.Cu"),
        terminal(8_500_000, 4_500_000, "F.Cu"),
    );
    trunk["groups"]
        .as_array_mut()
        .unwrap()
        .push(json!([terminal(8_500_000, 6_500_000, "F.Cu")]));
    let mut signal = net(
        "signal",
        "other",
        terminal(4_500_000, 1_000_000, "F.Cu"),
        terminal(4_500_000, 8_000_000, "F.Cu"),
    );
    signal["allowed_layers"] = json!(["F.Cu"]);
    input["nets"] = json!([trunk, signal]);
    let baseline = run(input.clone());
    assert_eq!(baseline.unresolved[0].net, "signal");
    let unaffected = baseline
        .tracks
        .iter()
        .find(|track| track.start == [8_500_000, 4_500_000] && track.end == [8_500_000, 6_500_000])
        .expect("untouched branch from the second pad");
    input["max_ripups"] = json!(1);
    let improved = run(input);
    assert!(
        improved.unresolved.is_empty(),
        "{}",
        serde_json::to_string(&improved.unresolved).unwrap()
    );
    assert_eq!(improved.metrics.branch_ripup_attempts, 1);
    assert!(improved.tracks.contains(unaffected));
    assert!(!improved.displaced_tracks.contains(unaffected));
    assert!(
        improved
            .tracks
            .iter()
            .any(|track| track.net == "trunk" && track.layer == "B.Cu")
    );
}

#[test]
fn refill_risk_prices_a_detour_without_making_the_geometry_illegal() {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 4_500_000, "F.Cu"),
        terminal(8_000_000, 4_500_000, "F.Cu")
    )]);
    let baseline = run(input.clone());
    assert_eq!(baseline.tracks.len(), 1);
    input["refill_risks"] = json!([{
        "layer": "F.Cu",
        "box": [3_800_000, 3_650_000, 5_100_000, 5_350_000],
        "penalty": 12_000,
        "nets": ["signal"]
    }]);
    let avoided = run(input.clone());
    assert_eq!(avoided.unresolved, []);
    assert!(avoided.metrics.refill_risk_fine_windows > 0);
    assert!(avoided.tracks.iter().any(|track| {
        [track.start[1], track.end[1]]
            .into_iter()
            .any(|y| (y - 4_500_000).abs() > 850_000)
    }));
    input["refill_risks"][0]["nets"] = json!(["unrelated"]);
    let unrelated = run(input.clone());
    assert_eq!(baseline.tracks, unrelated.tracks);
    assert_eq!(unrelated.metrics.refill_risk_fine_windows, 0);
    input["refill_risks"][0]["nets"] = json!([]);
    input["refill_risks"][0]["box"] = json!([3_800_000, 0, 5_100_000, 9_000_000]);
    let no_alternative = run(input);
    assert_eq!(no_alternative.unresolved, []);
    assert_eq!(no_alternative.tracks, baseline.tracks);
}

#[test]
#[ignore = "requires a DX12 or Vulkan hardware adapter"]
fn gpu_converges_to_cpu_path_cost() {
    let mut fixture = fixture();
    fixture["nets"] = json!([net(
        "signal",
        "other",
        terminal(1_000_000, 4_000_000, "F.Cu"),
        terminal(8_000_000, 4_000_000, "B.Cu")
    )]);
    let cpu = run(fixture.clone());
    fixture["backend"] = json!("gpu");
    let gpu = run(fixture);
    assert_eq!(gpu.unresolved, []);
    assert!(gpu.metrics.gpu_dispatches > 0);
    assert_eq!(gpu.metrics.cpu_expanded, 0);
    let length = |result: Reply| {
        result
            .tracks
            .iter()
            .map(|track| {
                let x = (track.start[0] - track.end[0]) as f64;
                let y = (track.start[1] - track.end[1]) as f64;
                x.hypot(y)
            })
            .sum::<f64>()
    };
    assert_eq!(length(cpu), length(gpu));
}

#[test]
fn corridor_seams_keep_off_grid_pad_attachments_short() {
    use crate::geometry::track_segment_legal;

    // A diagonal connection too large for any fine window. Both narrow pads
    // sit between native grid lines, so each needs a short off-grid lead.
    let mut input = fixture();
    input["grid_nm"] = json!(100_000);
    input["layers"] = json!(["F.Cu", "B.Cu"]);
    input["routing_layers"] = json!(["F.Cu"]);
    input["outline"] = json!([
        [0, 0],
        [100_000_000, 0],
        [100_000_000, 100_000_000],
        [0, 100_000_000]
    ]);
    let pad = |x: i64, y: i64| {
        json!([
            [x - 20_000, y - 100_000],
            [x + 20_000, y - 100_000],
            [x + 20_000, y + 100_000],
            [x - 20_000, y + 100_000]
        ])
    };
    let (first, second) = (pad(4_750_000, 4_800_000), pad(64_850_000, 47_200_000));
    input["obstacles"] = json!([
        {"layer": "F.Cu", "net": "signal", "pad_id": "first", "polygon": first, "pad_contact": first},
        {"layer": "F.Cu", "net": "signal", "pad_id": "second", "polygon": second, "pad_contact": second},
    ]);
    input["nets"] = json!([net(
        "signal",
        "other",
        pad_terminal(4_750_000, 4_800_000, "F.Cu", "first"),
        pad_terminal(64_850_000, 47_200_000, "F.Cu", "second"),
    )]);
    let request: Request = serde_json::from_value(input.clone()).unwrap();
    let result = run(input);
    assert_eq!(result.unresolved, []);
    assert_eq!(result.metrics.corridor_completed, 1);
    // The lead leaves the first pad in the direction the corridor continues.
    // Merging it across a seam produced one long segment from an off-grid point.
    for track in &result.tracks {
        assert!(
            track_segment_legal(&request, &track.net, &track.layer, track.start, track.end),
            "{:?} -> {:?}",
            track.start,
            track.end
        );
    }
    assert_eq!(
        result
            .tracks
            .iter()
            .filter(|track| !request.on_grid(track.start) || !request.on_grid(track.end))
            .count(),
        2
    );
}

#[test]
fn banded_board_edges_match_a_scan_of_every_outline_and_cutout_edge() {
    use crate::geometry::{Geometry, crosses_boundary, inside};
    use crate::protocol::Point;

    let mut input = fixture();
    let arc = |center: Point, radius: f64, from: f64, to: f64, steps: i32| {
        (0..=steps)
            .map(|step| {
                let angle = (from + (to - from) * f64::from(step) / f64::from(steps)).to_radians();
                [
                    center[0] + (radius * angle.cos()).round() as i64,
                    center[1] + (radius * angle.sin()).round() as i64,
                ]
            })
            .collect::<Vec<_>>()
    };
    // Rounded corners, a notch on exact band boundaries and a diagonal edge.
    let mut outline = arc([7_000_000, 1_000_000], 1_000_000.0, -90.0, 0.0, 12);
    outline.extend([
        [8_000_000, 4_000_000],
        [6_000_000, 4_000_000],
        [6_000_000, 6_000_000],
    ]);
    outline.extend(arc([7_000_000, 8_000_000], 1_000_000.0, 0.0, 90.0, 12));
    outline.extend([[2_500_000, 9_000_000], [0, 6_500_000]]);
    outline.extend(arc([1_000_000, 1_000_000], 1_000_000.0, 180.0, 270.0, 12));
    input["outline"] = json!(outline);
    input["cutouts"] = json!([
        arc([3_000_000, 3_000_000], 700_000.0, 0.0, 354.375, 63),
        [
            [2_000_000, 6_000_000],
            [4_000_000, 6_000_000],
            [4_000_000, 8_000_000],
            [2_000_000, 8_000_000]
        ],
        [
            [4_500_000, 6_500_000],
            [5_500_000, 7_000_000],
            [4_800_000, 7_600_000]
        ]
    ]);
    input["nets"] = json!([net(
        "edge",
        "other",
        terminal(1_000_000, 1_000_000, "F.Cu"),
        terminal(2_000_000, 1_000_000, "F.Cu")
    )]);
    let request: Request = serde_json::from_value(input).unwrap();
    crate::validate::validate(&request).unwrap();
    let geometry = Geometry::new(&request);
    let net = &request.nets[0];
    let reference = |a: Point, b: Point, margin: i64| {
        inside(a, &request.outline)
            && inside(b, &request.outline)
            && !crosses_boundary(a, b, &request.outline, margin)
            && !request.cutouts.iter().any(|polygon| {
                inside(a, polygon) || inside(b, polygon) || crosses_boundary(a, b, polygon, margin)
            })
    };
    let edge = request.edge_clearance_nm.max(net.clearance_nm);
    let track_margin = (net.width_nm + 1) / 2 + edge;
    let via_margin = (net.via_diameter_nm + 1) / 2 + edge;
    let mut points: Vec<Point> = request
        .cutouts
        .iter()
        .chain([&request.outline])
        .flatten()
        .flat_map(|&[x, y]| [[x, y], [x + 1, y], [x, y - 1], [x - 250_000, y + 250_000]])
        .collect();
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut next = |range: i64| {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        ((seed >> 33) as i64).rem_euclid(range)
    };
    for _ in 0..3_000 {
        points.push([next(10_000_000) - 500_000, next(10_000_000) - 500_000]);
    }
    let (mut clear, mut blocked) = (0, 0);
    for &a in &points {
        let b = [
            a[0] + next(1_500_000) - 750_000,
            a[1] + next(1_500_000) - 750_000,
        ];
        for (expected, actual) in [
            (
                reference(a, b, track_margin),
                geometry.track_clear(net, 0, a, b),
            ),
            (reference(a, a, via_margin), geometry.via_clear(net, a)),
        ] {
            assert_eq!(expected, actual, "{a:?} -> {b:?}");
            clear += usize::from(actual);
            blocked += usize::from(!actual);
        }
    }
    assert!(clear > 1_000 && blocked > 1_000, "{clear} {blocked}");
}

#[test]
fn a_30_mm_mounting_hole_routes_and_keeps_its_hole_and_copper_clearance() {
    use crate::geometry::{distance_squared, drills_separate};

    let mut input = fixture();
    input["outline"] = json!([
        [0, 0],
        [60_000_000, 0],
        [60_000_000, 60_000_000],
        [0, 60_000_000]
    ]);
    input["min_hole_to_hole_nm"] = json!(1_000_000);
    let hole = [30_000_000, 30_000_000];
    input["drills"] = json!([{"at": hole, "diameter_nm": 30_000_000}]);
    // The hole's copper keep-out on every layer, as captured for a drilled pad.
    let keepout = json!([
        [15_000_000, 15_000_000],
        [45_000_000, 15_000_000],
        [45_000_000, 45_000_000],
        [15_000_000, 45_000_000]
    ]);
    input["obstacles"] = json!([
        {"layer": "F.Cu", "polygon": keepout},
        {"layer": "B.Cu", "polygon": keepout}
    ]);
    // A via at the shared terminal would clear the keep-out but not the hole spacing.
    input["nets"] = json!([
        net(
            "ACROSS",
            "other",
            terminal(10_000_000, 10_000_000, "F.Cu"),
            terminal(50_000_000, 50_000_000, "F.Cu")
        ),
        net(
            "BESIDE",
            "other",
            terminal(45_500_000, 30_000_000, "F.Cu"),
            terminal(45_500_000, 30_000_000, "B.Cu")
        )
    ]);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    assert!(reply.tracks.iter().any(|track| track.net == "ACROSS"));
    let [via] = reply.vias.as_slice() else {
        panic!("{:?}", reply.vias)
    };
    assert_eq!(via.net, "BESIDE");
    assert!(drills_separate(
        via.at,
        via.drill_nm,
        hole,
        30_000_000,
        1_000_000
    ));
    let copper = 15_000_000.0 + 100_000.0 + 150_000.0;
    assert!(
        reply
            .tracks
            .iter()
            .all(|track| distance_squared(track.start, track.end, hole, hole) >= copper * copper)
    );
}

#[test]
fn via_sites_keep_hole_spacing_from_drills_of_any_size() {
    use crate::geometry::Geometry;

    let mut input = fixture();
    let edge: i64 = 2_000_000_000;
    input["outline"] = json!([[-edge, -edge], [edge, -edge], [edge, edge], [-edge, edge]]);
    input["min_hole_to_hole_nm"] = json!(250_000);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(0, 0, "F.Cu"),
        terminal(0, 0, "B.Cu")
    )]);
    let center = [1_000_000, -3_000_000];
    // Small holes use the cell index; holes over 256 cells use the large-hole list.
    for diameter in [300_000, 30_000_000, 100_000_000, 1_000_000_000, 2 * edge] {
        input["drills"] = json!([{"at": center, "diameter_nm": diameter}]);
        let request: Request = serde_json::from_value(input.clone()).unwrap();
        crate::validate::validate(&request).unwrap();
        let geometry = Geometry::new(&request);
        let net = &request.nets[0];
        let reach = (diameter + net.via_drill_nm) as f64 / 2.0 + 250_000.0;
        assert!(!geometry.via_clear(net, center));
        for [dx, dy] in [[1.0, 0.0], [0.0, -1.0], [-0.6, 0.8], [0.8, 0.6]] {
            for (distance, clear) in [(reach - 1_000.0, false), (reach + 1_000.0, true)] {
                let at = [
                    center[0] + (dx * distance).round() as i64,
                    center[1] + (dy * distance).round() as i64,
                ];
                if at.iter().all(|n| n.abs() < edge - 1_000_000) {
                    assert_eq!(geometry.via_clear(net, at), clear, "{diameter} {at:?}");
                }
            }
        }
    }
    input["drills"] = json!([{"at": center, "diameter_nm": 2 * edge + 1}]);
    assert!(crate::validate::validate(&serde_json::from_value(input).unwrap()).is_err());
}

#[test]
fn board_edge_clearance_beyond_20_mm_is_kept_instead_of_rejected() {
    let mut input = fixture();
    input["outline"] = json!([
        [0, 0],
        [60_000_000, 0],
        [60_000_000, 60_000_000],
        [0, 60_000_000]
    ]);
    input["edge_clearance_nm"] = json!(25_000_000);
    input["routing_layers"] = json!(["F.Cu"]);
    input["nets"] = json!([net(
        "signal",
        "other",
        terminal(27_000_000, 27_000_000, "F.Cu"),
        terminal(33_000_000, 33_000_000, "F.Cu")
    )]);
    let reply = run(input.clone());
    assert!(reply.unresolved.is_empty() && !reply.tracks.is_empty());
    let inner = 25_000_000 + 100_000;
    assert!(
        reply
            .tracks
            .iter()
            .flat_map(|track| [track.start, track.end])
            .all(|point| point
                .iter()
                .all(|&n| (inner..=60_000_000 - inner).contains(&n)))
    );
    input["nets"][0]["groups"][1][0]["x_nm"] = json!(40_000_000);
    assert_eq!(run(input).unresolved.len(), 1);
}

#[test]
fn a_cancelled_job_stops_before_its_first_search() {
    let mut input = fixture();
    input["nets"] = json!([net(
        "A",
        "other",
        terminal(1_000_000, 1_000_000, "F.Cu"),
        terminal(7_000_000, 6_000_000, "F.Cu")
    )]);
    let request: Request = serde_json::from_value(input).unwrap();
    let cancel = crate::CancelToken::new();
    let mut started = Vec::new();
    let result = crate::Router::new().route_with(&request, &cancel, |event| {
        if let crate::Progress::Net {
            name, done, total, ..
        } = event
        {
            started.push((name.to_owned(), done, total));
            cancel.cancel();
        }
    });
    assert_eq!(result.unwrap_err(), crate::Error::Cancelled);
    assert_eq!(started, [("A".to_owned(), 1, 1)]);
}

#[test]
fn a_request_that_breaks_a_rule_is_an_error() {
    let mut request: Request = serde_json::from_value(fixture()).unwrap();
    request.grid_nm = 1;
    assert!(matches!(
        crate::route(&request),
        Err(crate::Error::Invalid(_))
    ));
}

#[cfg(not(feature = "gpu"))]
#[test]
fn a_build_without_gpu_support_says_so() {
    let mut request: Request = serde_json::from_value(fixture()).unwrap();
    request.backend = Backend::Gpu;
    assert!(matches!(crate::route(&request), Err(crate::Error::Gpu(_))));
}

#[test]
fn a_request_survives_its_json_form() {
    let mut input = fixture();
    input["obstacles"] = json!([{"layer": "F.Cu", "net": "A", "polygon": [[0, 0], [1, 0], [0, 1]],
        "straight_track": {"start": [0, 0], "end": [1, 0], "width_nm": 1}}]);
    let mut source = pad_terminal(4_000_000, 4_000_000, "F.Cu", "pad");
    source["fanout"] = json!({"kind": "peripheral", "direction": [1_000, 0]});
    input["nets"] = json!([net("A", "fast", source, terminal(1, 1, "B.Cu"))]);
    let request: Request = serde_json::from_value(input).unwrap();
    let text = serde_json::to_string(&request).unwrap();
    assert_eq!(serde_json::from_str::<Request>(&text).unwrap(), request);
}

#[test]
fn quality_routes_replace_the_copper_of_their_net_only() {
    let mut input = fixture();
    input["optimize"] = json!(true);
    input["nets"] = json!([net(
        "A",
        "other",
        terminal(1_000_000, 1_000_000, "F.Cu"),
        terminal(7_000_000, 6_000_000, "F.Cu")
    )]);
    let mut reply = run(input);
    let track = |net: &str, x| crate::Track {
        net: net.to_owned(),
        layer: "F.Cu".to_owned(),
        start: [x, 0],
        end: [x, 1],
        width_nm: 1,
    };
    reply.tracks = vec![track("A", 1), track("B", 2)];
    let via = |net: &str, x| crate::Via {
        net: net.to_owned(),
        at: [x, 0],
        diameter_nm: 10,
        drill_nm: 4,
    };
    reply.vias = vec![via("B", 2), via("A", 1)];
    reply.quality_routes = [0, 3]
        .map(|x| crate::QualityRoute {
            net: "A".to_owned(),
            tracks: vec![track("A", x)],
            vias: vec![via("A", x)],
        })
        .into();
    let (mut tracks, mut vias) = (Vec::new(), Vec::new());
    reply.visit_copper(|_, _, t| tracks.push(t.clone()), |v| vias.push(v.clone()));
    reply.apply_quality_routes();
    assert_eq!(reply.tracks, [track("B", 2), track("A", 3)]);
    assert_eq!(reply.vias, [via("B", 2), via("A", 3)]);
    assert_eq!(reply.tracks, tracks);
    assert_eq!(reply.vias, vias);
    assert_eq!(reply.quality_routes, []);
}

fn bus_fixture() -> Value {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    let row = |name, y, end| {
        net(
            name,
            "fast",
            terminal(1_000_000, y, "F.Cu"),
            terminal(end, y, "F.Cu"),
        )
    };
    input["nets"] = json!([
        row("D0", 3_000_000, 8_000_000),
        row("D1", 6_000_000, 6_500_000)
    ]);
    input["length_matches"] = json!([{"nets": ["D0", "D1"], "max_skew_nm": 100_000}]);
    input
}

#[test]
fn a_short_net_of_a_group_gets_a_bump() {
    let mut input = bus_fixture();
    input["optimize"] = json!(true);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    let result = &reply.length_matches[0];
    assert_eq!(
        (result.status, result.reason),
        (LengthStatus::Matched, None)
    );
    assert!(result.skew_nm.unwrap() <= 100_000.0);
    assert_eq!(result.lengths_nm[0], Some(7_000_000.0));
    assert_eq!(reply.length_tuning.len(), 1);
    let change = &reply.length_tuning[0];
    assert_eq!((change.net.as_str(), change.before_nm), ("D1", 5_500_000.0));
    let sum: f64 = reply
        .tracks
        .iter()
        .filter(|track| track.net == "D1")
        .map(|track| {
            (0..2)
                .map(|i| (track.end[i] - track.start[i]) as f64)
                .fold(0.0, f64::hypot)
        })
        .sum();
    assert!((sum - change.after_nm).abs() < 1.0);
    assert_eq!(reply.quality_routes, []);
}

#[test]
fn a_bump_goes_to_the_side_with_room() {
    for (low, high) in [(6_300_000, 8_700_000), (3_300_000, 5_700_000)] {
        let mut input = bus_fixture();
        input["obstacles"] = json!([{"layer": "F.Cu", "polygon":
            [[500_000, low], [8_500_000, low], [8_500_000, high], [500_000, high]]}]);
        let reply = run(input);
        assert_eq!(reply.unresolved, []);
        let above = reply
            .tracks
            .iter()
            .filter(|track| track.net == "D1")
            .any(|track| track.start[1] > 6_000_000);
        assert_eq!(above, low < 6_000_000);
    }
}

#[test]
fn a_bump_works_on_a_diagonal_track() {
    let mut input = bus_fixture();
    input["nets"] = json!([net(
        "D1",
        "fast",
        terminal(2_000_000, 2_000_000, "F.Cu"),
        terminal(7_000_000, 7_000_000, "F.Cu")
    )]);
    input["length_matches"] =
        json!([{"nets": ["D1"], "min_length_nm": 8_000_000, "max_length_nm": 8_200_000}]);
    let reply = run(input);
    assert_eq!(reply.unresolved, []);
    let length = reply.length_matches[0].lengths_nm[0].unwrap();
    assert!((8_000_000.0..=8_200_000.0).contains(&length));
}

#[test]
fn a_group_that_does_not_fit_is_taken_out_whole() {
    let mut input = bus_fixture();
    input["length_matches"][0]["min_length_nm"] = json!(60_000_000);
    input["nets"].as_array_mut().unwrap().push(net(
        "OTHER",
        "other",
        terminal(1_000_000, 8_000_000, "F.Cu"),
        terminal(8_000_000, 8_000_000, "F.Cu"),
    ));
    let reply = run(input);
    assert_eq!(
        reply.length_matches[0].reason,
        Some(LengthFailure::TooShort)
    );
    assert_eq!(reply.length_tuning, []);
    let mut open: Vec<_> = reply
        .unresolved
        .iter()
        .map(|net| (net.net.as_str(), net.failure))
        .collect();
    open.sort_unstable();
    assert_eq!(
        open,
        [("D0", Failure::LengthMatch), ("D1", Failure::LengthMatch)]
    );
    assert!(reply.tracks.iter().all(|track| track.net == "OTHER"));
    assert_eq!(reply.metrics.routed_nets, 1);
}

#[test]
fn a_failed_group_takes_the_other_half_of_a_pair_with_it() {
    let mut input = differential_fixture();
    input["length_matches"] = json!([{"nets": ["TX+"], "max_length_nm": 1_000_000}]);
    let reply = run(input);
    assert_eq!(reply.tracks, []);
    assert_eq!(reply.unresolved.len(), 2);
    assert_eq!(reply.length_matches[0].reason, Some(LengthFailure::TooLong));
    assert_eq!(reply.differential_pairs[0].status, PairStatus::Unresolved);
}

#[test]
fn length_limits_are_checked() {
    for group in [
        json!({"nets": [], "max_skew_nm": 0}),
        json!({"nets": ["D0"]}),
        json!({"nets": ["D0", "D0"], "max_skew_nm": 0}),
        json!({"nets": ["NONE"], "max_skew_nm": 0}),
        json!({"nets": ["D0"], "max_length_nm": -1}),
        json!({"nets": ["D0"], "min_length_nm": 2, "max_length_nm": 1}),
    ] {
        let mut input = bus_fixture();
        input["length_matches"] = json!([group]);
        let request: Request = serde_json::from_value(input).unwrap();
        assert!(crate::validate::validate(&request).is_err());
    }
}

/// A wall with two gaps on one layer. Both nets are shortest through the lower one, and only the upper net can take
/// the other.
fn two_gaps() -> Value {
    let mut input = fixture();
    input["routing_layers"] = json!(["F.Cu"]);
    let wall = |min: [i64; 2], max: [i64; 2]| {
        json!({"layer": "F.Cu", "polygon":
            [[min[0], min[1]], [max[0], min[1]], [max[0], max[1]], [min[0], max[1]]]})
    };
    input["obstacles"] = json!([
        wall([4_300_000, 0], [4_700_000, 2_600_000]),
        wall([4_300_000, 3_400_000], [4_700_000, 6_600_000]),
        wall([4_300_000, 7_400_000], [4_700_000, 9_000_000]),
        wall([0, 3_800_000], [1_500_000, 4_200_000]),
    ]);
    let across = |name, y| {
        net(
            name,
            "other",
            terminal(2_000_000, y, "F.Cu"),
            terminal(7_000_000, y, "F.Cu"),
        )
    };
    input["nets"] = json!([across("a upper", 4_000_000), across("lower", 2_000_000)]);
    input
}

#[test]
fn nets_that_negotiate_give_way_to_one_with_no_other_way() {
    let alone = run(two_gaps());
    assert_eq!(alone.unresolved.len(), 1);
    assert!(alone.metrics.negotiation.is_none());

    let mut input = two_gaps();
    input["negotiate"] = json!(true);
    let reply = run(input.clone());
    assert_eq!(reply.unresolved, []);
    let counts = reply.metrics.negotiation.clone().unwrap();
    assert_eq!((counts.nets, counts.routed, counts.crossings), (2, 2, 0));
    assert!(counts.rounds > 1);
    let again = run(input);
    assert_eq!((again.tracks, again.vias), (reply.tracks, reply.vias));
}

#[test]
fn a_net_that_finds_no_way_among_the_others_is_left_out() {
    let mut input = two_gaps();
    input["negotiate"] = json!(true);
    // Without the upper gap one net has to stay open.
    let obstacles = input["obstacles"].as_array_mut().unwrap();
    obstacles.push(json!({"layer": "F.Cu", "polygon": [
        [4_300_000, 6_600_000], [4_700_000, 6_600_000], [4_700_000, 7_400_000], [4_300_000, 7_400_000]
    ]}));
    let reply = run(input);
    assert_eq!(reply.unresolved.len(), 1);
    assert_eq!(reply.metrics.negotiation.unwrap().routed, 1);
}

#[test]
fn a_part_of_the_grid_of_the_board_is_the_same_as_one_made_for_its_window() {
    use crate::geometry::{Bounds, Geometry};
    use crate::grid::Grid;

    let mut input = two_gaps();
    input["obstacles"].as_array_mut().unwrap().push(
        json!({"layer": "F.Cu", "net": "lower", "polygon": [
            [6_600_000, 1_600_000], [7_400_000, 1_600_000], [7_400_000, 2_400_000], [6_600_000, 2_400_000]
        ]}),
    );
    let request: Request = serde_json::from_value(input).unwrap();
    let geometry = Geometry::new(&request);
    let board = Bounds {
        min: [0, 0],
        max: [9_000_000, 9_000_000],
    };
    let window = Bounds {
        min: [3_000_000, 500_000],
        max: [8_500_000, 5_000_000],
    };
    let net = &request.nets[1];
    let nobody = Net {
        name: "\0".to_owned(),
        ..net.clone()
    };
    let (pitch, layers) = (request.grid_nm, [0]);
    let whole = Grid::build(board, board, pitch, &layers, &geometry, &nobody).unwrap();
    let own = [Bounds {
        min: [6_600_000, 1_600_000],
        max: [7_400_000, 2_400_000],
    }
    .grow(net.width_nm + net.clearance_nm)];
    let cut = || Grid::cut(&whole, window, &layers, 1_000_000).unwrap();
    let mut part = cut();
    part.check_own(&geometry, net, &own);
    let made = Grid::build(board, window, pitch, &layers, &geometry, net).unwrap();
    assert_eq!(part.edges, made.edges);
    let foreign = Grid::build(board, window, pitch, &layers, &geometry, &nobody).unwrap();
    assert_ne!(part.edges, foreign.edges);
    assert_eq!(cut().edges, foreign.edges);
    let mut again = cut();
    again.apply(&part.changes(&again));
    assert_eq!(again.edges, part.edges);
    assert!(Grid::cut(&whole, window, &layers, 100).is_none());
}

/// `count` nets from left to right on a board of two layers, 1 mm apart, with a wall on the top across the way of all.
fn rows(count: i64) -> Request {
    let mm = 1_000_000;
    let (width, height) = (30 * mm, (count + 2) * mm);
    let layers = vec!["F".to_owned(), "B".to_owned()];
    let mut request = Request::new(
        vec![[0, 0], [width, 0], [width, height], [0, height]],
        layers,
    );
    request.obstacles.push(Obstacle {
        layer: "F".to_owned(),
        net: "wall".to_owned(),
        polygon: vec![
            [14 * mm, 0],
            [15 * mm, 0],
            [15 * mm, height],
            [14 * mm, height],
        ],
        ..Obstacle::default()
    });
    let end = |x, y| {
        vec![Terminal {
            x_nm: x * mm,
            y_nm: y * mm,
            layers: vec!["F".to_owned()],
            ..Terminal::default()
        }]
    };
    request.nets = (0..count)
        .map(|row| Net {
            name: format!("N{row}"),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_diameter_nm: 600_000,
            via_drill_nm: 300_000,
            groups: vec![end(3, row + 1), end(27, row + 1)],
            ..Net::default()
        })
        .collect();
    request
}

#[test]
fn a_job_indexes_the_copper_of_the_board_once() {
    for negotiate in [false, true] {
        let mut request = rows(20);
        request.negotiate = negotiate;
        request.optimize = true;
        // One net has no way at all, so everything is tried.
        request.nets[7].allowed_layers = Some(vec!["F".to_owned()]);
        let before = crate::geometry::INDEXED.get();
        let reply = crate::route(&request).unwrap();
        assert_eq!(reply.unresolved.len(), 1);
        assert_eq!(crate::geometry::INDEXED.get() - before, 1);
    }
}
