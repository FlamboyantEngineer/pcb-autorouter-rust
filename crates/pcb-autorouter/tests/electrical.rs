//! Tracks that keep away from those that disturb them: `specs/EM-AWARE.md`.

mod electrical_fixture;
mod round8_router_search_support;

use std::num::NonZeroUsize;

use ecad_model::electrical::{Aggressor, Band, NetElectrical, Victim};
use electrical_fixture::switch;
use pcb_autorouter::em::{Regime, Validity};
use pcb_autorouter::{
    Assumed, Dielectric, Electrical, ElectricalFallback, ElectricalMode, ElectricalOptions,
    ElectricalPair, ElectricalPreset, ElectricalReport, ElectricalStack, Failure, LengthMatch,
    LengthStatus, Obstacle, PairStatus, Pass, PlaneArea, PlaneCopper, Polygon, Reply, Request,
    RequestPart, Router, Shielding, StraightTrack, route,
};
use round8_router_search_support::{
    B, F, MM, board, bus, complete, length, net, obstacle, rect, routed, terminal, violations,
};

const L2: &str = "In1.Cu";

fn feedback() -> NetElectrical {
    electrical_fixture::feedback(Some(5e-12))
}

/// An input that takes a lot.
fn robust() -> NetElectrical {
    NetElectrical {
        victim: Victim {
            load_impedance_ohm: Some(50.0),
            allowable_noise_v: Some(1.5),
            ..Victim::default()
        },
        ..NetElectrical::default()
    }
}

fn plane(layer: &str, outline: Polygon) -> PlaneCopper {
    PlaneCopper {
        layer: layer.to_owned(),
        net: "GND".to_owned(),
        areas: vec![PlaneArea {
            outline,
            holes: Vec::new(),
        }],
    }
}

/// 0.2 mm between all layers, and these planes.
fn stack(request: &Request, planes: Vec<PlaneCopper>) -> ElectricalStack {
    let count = request.layers.len();
    ElectricalStack {
        copper_nm: vec![35_000; count],
        dielectrics: vec![
            Dielectric {
                height_nm: 200_000,
                permittivity: Some(4.3),
            };
            count - 1
        ],
        planes,
        assumed: false,
    }
}

fn know(request: &mut Request, nets: &[(&str, NetElectrical)], planes: Vec<PlaneCopper>) {
    request.electrical = Some(Electrical {
        options: ElectricalOptions {
            mode: ElectricalMode::On,
            ..ElectricalOptions::default()
        },
        nets: nets
            .iter()
            .map(|(name, own)| ((*name).to_owned(), own.clone()))
            .collect(),
        stack: Some(stack(request, planes)),
        ..Electrical::default()
    });
}

fn set_mode(request: &mut Request, mode: ElectricalMode) {
    request.electrical.as_mut().unwrap().options.mode = mode;
}

/// A straight track that is on the board already.
fn track(net: &str, layer: &str, start: [i64; 2], end: [i64; 2]) -> Obstacle {
    track_with_width(net, layer, start, end, 200_000)
}

fn track_with_width(
    net: &str,
    layer: &str,
    [x0, y0]: [i64; 2],
    [x1, y1]: [i64; 2],
    width_nm: i64,
) -> Obstacle {
    let half = width_nm / 2;
    Obstacle {
        straight_track: Some(StraightTrack {
            start: [x0, y0],
            end: [x1, y1],
            width_nm,
        }),
        item_id: Some(format!("{net} {x0} {y0}")),
        ..obstacle(
            net,
            layer,
            rect(
                x0.min(x1) - half,
                y0.min(y1) - half,
                x0.max(x1) + half,
                y0.max(y1) + half,
            ),
        )
    }
}

fn pair<'a>(report: &'a ElectricalReport, from: &str, to: &str) -> &'a ElectricalPair {
    let mut worst = report.worst.iter();
    worst
        .find(|pair| pair.aggressor == from && pair.victim == to)
        .unwrap_or_else(|| panic!("no pair {from} {to} in {report:#?}"))
}

/// The report of tracks that are on a board of 60 by 20 mm with a plane on its last layer.
fn measured(
    tracks: Vec<Obstacle>,
    nets: &[(&str, NetElectrical)],
    layers: usize,
) -> ElectricalReport {
    let mut request = board(60 * MM, 20 * MM, layers);
    request.obstacles = tracks;
    know(
        &mut request,
        nets,
        vec![plane(B, rect(0, 0, 60 * MM, 20 * MM))],
    );
    report_before(&request)
}

/// The report of a board as it is.
fn report_before(request: &Request) -> ElectricalReport {
    let reply = route(request).unwrap();
    assert_eq!(reply.tracks, []);
    reply.electrical.unwrap()
}

fn known() -> [(&'static str, NetElectrical); 2] {
    [("SW", switch()), ("FB", feedback())]
}

/// AR-EM-6, AR-EM-8, AR-EM-15: length, partial overlap, direction and joined pieces.
#[test]
fn the_length_beside_each_other_counts_once_whatever_the_pieces_and_the_direction() {
    let at = |y: i64, from: i64, to: i64| ([from * MM, y], [to * MM, y]);
    let long = |tracks: Vec<Obstacle>| {
        let report = measured(tracks, &known(), 2);
        let row = pair(&report, "SW", "FB").clone();
        (row.parallel_nm, row.risk, row)
    };
    let straight = |net, (from, to)| track(net, F, from, to);
    let (y0, y1) = (10 * MM, 10 * MM + 400_000);
    let (length, whole, row) = long(vec![
        straight("SW", at(y0, 5, 45)),
        straight("FB", at(y1, 25, 55)),
    ]);
    assert!((length - 20e6).abs() < 1.0, "{length}");
    assert!((row.gap_nm - 200_000.0).abs() < 1.0);
    assert_eq!(row.layers, [[F.to_owned(), F.to_owned()]]);
    // The other way round, in pieces that touch and overlap, and with a repeat.
    for tracks in [
        vec![
            straight("SW", at(y0, 45, 5)),
            straight("FB", at(y1, 25, 55)),
        ],
        vec![
            straight("SW", at(y0, 5, 30)),
            straight("SW", at(y0, 45, 28)),
            straight("SW", at(y0, 28, 40)),
            straight("FB", at(y1, 25, 33)),
            straight("FB", at(y1, 33, 55)),
        ],
    ] {
        let (other, risk, _) = long(tracks);
        assert!((other - length).abs() < 1.0, "{other}");
        assert!((risk / whole - 1.0).abs() < 1e-6, "{risk} {whole}");
    }
    let (half, less, _) = long(vec![
        straight("SW", at(y0, 5, 35)),
        straight("FB", at(y1, 25, 55)),
    ]);
    assert!((half - 10e6).abs() < 1.0);
    assert!(less < 0.62 * whole, "{less} {whole}");
}

/// AR-EM-6: the edge of a wide track can be within reach even when its centre is in a distant cell.
#[test]
fn unequal_widths_count_in_either_order() {
    let line = |name, y, width| track_with_width(name, F, [5 * MM, y], [45 * MM, y], width);
    let mut tracks = vec![
        line("SW", 10_100_000, 200_000),
        line("FB", 12_500_000, 2 * MM),
    ];
    let first = measured(tracks.clone(), &known(), 2);
    tracks.reverse();
    let other = measured(tracks, &known(), 2);
    assert_eq!(first.worst, other.worst);
    let row = pair(&first, "SW", "FB");
    assert!((row.gap_nm - 1_300_000.0).abs() < 1.0);
    assert!((row.parallel_nm - 40e6).abs() < 1.0);
}

/// AR-EM-6: only the wider parts in the middle of a track are within reach.
#[test]
fn overlapping_widths_follow_the_outer_edge_without_counting_a_length_twice() {
    let line = |a: i64, b: i64, width| {
        track_with_width("SW", F, [a * MM, 10 * MM], [b * MM, 10 * MM], width)
    };
    let other = track("FB", F, [5 * MM, 12_400_000], [45 * MM, 12_400_000]);
    let split = vec![
        line(5, 15, 200_000),
        line(15, 20, 2 * MM),
        line(20, 30, 2_400_000),
        line(30, 40, 2 * MM),
        line(40, 45, 200_000),
        other.clone(),
    ];
    let expected = measured(split, &known(), 2);
    let row = pair(&expected, "SW", "FB");
    assert!((row.gap_nm - 1_100_000.0).abs() < 1.0);
    assert!((row.parallel_nm - 25e6).abs() < 1.0);
    let mut overlapping = vec![
        line(5, 45, 200_000),
        line(15, 35, 2 * MM),
        line(30, 20, 2_400_000),
        line(25, 40, 2 * MM),
        other,
    ];
    for _ in 0..2 {
        assert_eq!(
            measured(overlapping.clone(), &known(), 2).worst,
            expected.worst
        );
        overlapping[..4].reverse();
    }
}

/// AR-EM-6: less than half a millimetre at one end of a taper is within reach.
#[test]
fn a_taper_counts_up_to_the_limit_and_reports_its_closest_gap() {
    let mut request = board(60 * MM, 20 * MM, 2);
    request.obstacles = vec![
        track("SW", F, [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
        track("FB", F, [5 * MM, 11_675_000], [45 * MM, 13_675_000]),
    ];
    know(&mut request, &known(), Vec::new());
    for _ in 0..2 {
        let reply = route(&request).unwrap();
        let exposure = &request.crosstalk(&reply, 1_500_000, 0)[0];
        let row = pair(reply.electrical.as_ref().unwrap(), "SW", "FB");
        assert!((480_000.0..510_000.0).contains(&row.parallel_nm), "{row:?}");
        assert!((row.gap_nm - 1_475_000.0).abs() < 1_000.0);
        assert!((row.parallel_nm - exposure.parallel_nm).abs() < 1.0);
        assert!((row.gap_nm - exposure.gap_nm).abs() < 1.0);
        request.obstacles.reverse();
    }
}

/// AR-EM-6: lines that cross at a right angle.
#[test]
fn crossings_are_counted_and_not_taken_for_length() {
    let report = measured(
        vec![
            track("SW", F, [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
            track("FB", L2, [20 * MM, 4 * MM], [20 * MM, 16 * MM]),
            track("FB", L2, [20 * MM, 16 * MM], [40 * MM, 16 * MM]),
        ],
        &known(),
        3,
    );
    assert_eq!((report.pairs, report.total_risk), (0, 0.0), "{report:#?}");

    // With something beside each other too, the crossing is in the row.
    let report = measured(
        vec![
            track("SW", F, [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
            track("FB", L2, [20 * MM, 4 * MM], [20 * MM, 10 * MM + 500_000]),
            track(
                "FB",
                L2,
                [20 * MM, 10 * MM + 500_000],
                [30 * MM, 10 * MM + 500_000],
            ),
        ],
        &known(),
        3,
    );
    let row = pair(&report, "SW", "FB");
    assert_eq!(row.crossings, 1);
    assert!((row.parallel_nm - 10e6).abs() < 1.0);
}

/// AR-EM-7: only copper that is really there shields.
#[test]
fn a_plane_between_shields_where_it_has_copper() {
    let tracks = || {
        vec![
            track("SW", F, [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
            track("FB", "In2.Cu", [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
        ]
    };
    let with = |between: Vec<PlaneCopper>| {
        let mut request = board(60 * MM, 20 * MM, 4);
        request.obstacles = tracks();
        let mut planes = vec![plane(B, rect(0, 0, 60 * MM, 20 * MM))];
        planes.extend(between);
        know(&mut request, &known(), planes);
        report_before(&request)
    };
    let row = |report: &ElectricalReport| pair(report, "SW", "FB").clone();
    let open = with(Vec::new());
    assert_eq!(row(&open).shielding, Shielding::None);

    let whole = with(vec![plane(L2, rect(0, 0, 60 * MM, 20 * MM))]);
    assert_eq!((whole.pairs, whole.shielded_pairs), (0, 1), "{whole:#?}");
    assert_eq!(whole.total_risk.total_cmp(&0.0), std::cmp::Ordering::Equal);

    // Half of the way.
    let half = with(vec![plane(L2, rect(0, 0, 25 * MM, 20 * MM))]);
    let found = row(&half);
    assert_eq!(found.shielding, Shielding::Partial);
    assert!((18e6..=24e6).contains(&found.parallel_nm), "{found:?}");
    assert!((found.parallel_nm + found.shielded_nm - 40e6).abs() < 1.0);

    // A slot right between the two, along all of their length.
    let mut slotted = plane(L2, rect(0, 0, 60 * MM, 20 * MM));
    slotted.areas[0].holes = vec![rect(2 * MM, 9 * MM, 50 * MM, 11 * MM)];
    let slotted = with(vec![slotted]);
    assert_eq!(row(&slotted).shielding, Shielding::Open);
    assert!(row(&slotted).risk > 1.0);

    // A plane of which nobody knows the copper is no shield.
    let unknown = with(vec![PlaneCopper {
        areas: Vec::new(),
        ..plane(L2, rect(0, 0, MM, MM))
    }]);
    assert_eq!(row(&unknown).shielding, Shielding::Unknown);
    assert!(row(&unknown).risk > 1.0);
}

/// AR-EM-7: a slot at the outer edge of the wider track breaks the shield.
#[test]
fn a_plane_must_cover_both_track_widths() {
    let mut request = board(60 * MM, 20 * MM, 4);
    request.obstacles = vec![
        track("SW", F, [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
        track_with_width(
            "FB",
            "In2.Cu",
            [5 * MM, 10 * MM],
            [45 * MM, 10 * MM],
            2 * MM,
        ),
    ];
    let mut ground = plane(L2, request.outline.clone());
    ground.areas[0]
        .holes
        .push(rect(2 * MM, 10_650_000, 50 * MM, 11_100_000));
    know(&mut request, &known(), vec![ground]);
    let report = report_before(&request);
    assert_eq!(report.shielded_pairs, 0);
    assert_eq!(pair(&report, "SW", "FB").shielding, Shielding::Open);
}

/// AR-EM-3, AR-EM-8, AR-EM-9: volts only with all values, and each direction on its own.
#[test]
fn volts_need_every_value_and_the_two_directions_differ() {
    let tracks = || {
        vec![
            track("SW", F, [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
            track(
                "FB",
                F,
                [5 * MM, 10 * MM + 400_000],
                [45 * MM, 10 * MM + 400_000],
            ),
        ]
    };
    let report = measured(tracks(), &known(), 2);
    assert_eq!(
        (report.pairs, report.quantitative, report.over_budget),
        (1, 1, 1)
    );
    let row = pair(&report, "SW", "FB");
    assert!(row.quantitative && row.regime == Regime::Short && row.validity == Validity::Valid);
    let peak = row
        .near_end_v
        .unwrap()
        .abs()
        .max(row.far_end_v.unwrap().abs());
    assert!((peak / 0.01 - row.risk).abs() < 1e-9);
    // About the share of the capacitive divider: tenths of a volt of 12.
    assert!((0.2..2.5).contains(&peak), "{peak}");
    assert_eq!(row.assumed, [Assumed::CurrentFromLine].into());

    // Both are sources and victims now.
    let mut both = known();
    both[0].1.victim = robust().victim;
    both[1].1.aggressor = Aggressor {
        voltage_swing_v: Some(0.1),
        rise_time_s: Some(1e-6),
        ..Aggressor::default()
    };
    let report = measured(tracks(), &both, 2);
    let there = pair(&report, "SW", "FB").risk;
    let back = pair(&report, "FB", "SW").risk;
    assert!(there > 1_000.0 * back, "{there} {back}");

    // Without the budget, or a known board, there is a risk to compare and no volt.
    let mut unknown = known();
    unknown[1].1.victim.allowable_noise_v = None;
    let report = measured(tracks(), &unknown, 2);
    let row = pair(&report, "SW", "FB");
    assert!(!row.quantitative && row.near_end_v.is_none() && row.far_end_v.is_none());
    assert!(row.assumed.contains(&Assumed::NominalBudget) && row.risk > 0.0);
    let mut request = board(60 * MM, 20 * MM, 2);
    request.obstacles = tracks();
    know(&mut request, &known(), Vec::new());
    request.electrical.as_mut().unwrap().stack = None;
    let report = report_before(&request);
    assert!(report.assumed_stack && report.quantitative == 0);
    let row = pair(&report, "SW", "FB");
    assert_eq!(row.validity, Validity::Unsupported);
    assert!(
        row.assumed
            .is_superset(&[Assumed::StackUp, Assumed::NoReference].into())
    );
}

/// AR-EM-2, AR-EM-17: the greatest product counts once, however the bands lie.
#[test]
fn frequencies_that_do_not_meet_weigh_less_and_overlapping_bands_do_not_add_up() {
    let weight = |emits: &[Band], hears: &[Band]| {
        let mut nets = known();
        nets[0].1.aggressor.spectrum = Some(emits.to_vec());
        nets[1].1.victim.susceptibility_spectrum = Some(hears.to_vec());
        let tracks = vec![
            track("SW", F, [5 * MM, 10 * MM], [45 * MM, 10 * MM]),
            track(
                "FB",
                F,
                [5 * MM, 10 * MM + 400_000],
                [45 * MM, 10 * MM + 400_000],
            ),
        ];
        let report = measured(tracks, &nets, 2);
        let row = pair(&report, "SW", "FB");
        (row.overlap, row.weight, row.risk)
    };
    let level = |from, to, level| Band {
        level: Some(level),
        ..Band::new(from, to)
    };
    let (none, apart, risk) = weight(&[Band::new(1e6, 2e6)], &[Band::new(3e6, 4e6)]);
    assert_eq!((none, apart), (Some(0.0), 0.1));
    let (once, met, same) = weight(&[Band::new(1e6, 3e6)], &[Band::new(3e6, 4e6)]);
    assert_eq!((once, met), (Some(1.0), 1.0));
    assert!((risk - same).abs() < 1e-12, "the bands change no voltage");
    let many = [
        level(1e6, 5e6, 0.5),
        level(2e6, 4e6, 2.0),
        level(3e6, 3e6, 1.5),
    ];
    let (most, _, _) = weight(&many, &[level(3e6, 3e6, 0.5), Band::new(0.0, 0.0)]);
    assert_eq!(most, Some(1.0));
    // More bands than are compared: the nearest go together, so nothing that meets gets lost.
    let comb: Vec<Band> = (0..200)
        .map(|n| Band::new(f64::from(n) * 1e6, f64::from(n) * 1e6))
        .collect();
    assert_eq!(weight(&comb, &[Band::new(77e6, 77e6)]).0, Some(1.0));
}

/// A net that has to get past a switching node, with room to go around it.
fn beside_a_switch(name: &str, own: NetElectrical) -> Request {
    let mut request = board(60 * MM, 20 * MM, 2);
    request.routing_layers = vec![F.to_owned()];
    request
        .obstacles
        .push(track("SW", F, [10 * MM, 10 * MM], [50 * MM, 10 * MM]));
    let y = 10 * MM + 400_000;
    let ends = vec![terminal(8 * MM, y, F), terminal(52 * MM, y, F)];
    request.nets.push(net(name, Pass::Other, ends));
    let planes = vec![plane(B, rect(0, 0, 60 * MM, 20 * MM))];
    know(&mut request, &[("SW", switch()), (name, own)], planes);
    request
}

/// With the mode off and on.
fn both_ways(request: &mut Request) -> [(Reply, ElectricalReport); 2] {
    [ElectricalMode::Off, ElectricalMode::On].map(|mode| {
        set_mode(request, mode);
        let reply = complete(request);
        assert_eq!(reply.electrical.is_some(), mode == ElectricalMode::On);
        let report = request.electrical_report(&reply).unwrap();
        (reply, report)
    })
}

/// AR-EM-11, AR-EM-13, AR-EM-17.
#[test]
fn a_sensitive_net_goes_around_the_switching_node_and_a_robust_one_stays() {
    for negotiate in [false, true] {
        let mut request = beside_a_switch("FB", feedback());
        request.negotiate = negotiate;
        let [(off, before), (on, after)] = both_ways(&mut request);
        assert!(before.worst_risk > 1.0);
        assert!(
            after.total_risk < 0.2 * before.total_risk,
            "{before:#?} {after:#?}"
        );
        assert!(
            length(&on) < 1.15 * length(&off),
            "{} {}",
            length(&on),
            length(&off)
        );
        assert_eq!(on.vias.len(), off.vias.len());

        let mut request = beside_a_switch("LED", robust());
        request.negotiate = negotiate;
        let [(off, _), (on, _)] = both_ways(&mut request);
        assert!(length(&on) < 1.02 * length(&off));
    }
}

/// Nets of 40 mm side by side at this pitch, the first a source and the others sensitive, with a lot of
/// room around them and no plane, so that coupling reaches far.
fn side_by_side(count: i64, pitch: i64, preset: ElectricalPreset) -> Request {
    let mut request = board(60 * MM, 30 * MM, 1);
    let mut nets = Vec::new();
    for (index, name) in ["SW", "FB", "FB2"][..count as usize].iter().enumerate() {
        let y = 14 * MM + index as i64 * pitch;
        let ends = vec![terminal(10 * MM, y, F), terminal(50 * MM, y, F)];
        request.nets.push(net(name, Pass::Other, ends));
        nets.push((*name, if index == 0 { switch() } else { feedback() }));
    }
    know(&mut request, &nets, Vec::new());
    let own = request.electrical.as_mut().unwrap();
    own.stack = None;
    own.options.preset = preset;
    request
}

/// The risk of a job with this preset, up to the distance that `thorough` looks at.
fn risk_far_out(request: &Request) -> f64 {
    let reply = complete(request);
    let mut far = request.clone();
    far.electrical.as_mut().unwrap().options.reach_nm = Some(2_500_000);
    far.electrical_report(&reply).unwrap().total_risk
}

/// AR-EM-13: a net that is laid again has room for the way around a neighbour.
#[test]
fn a_track_can_move_as_far_as_coupling_counts() {
    for (negotiate, grid) in [
        (false, 100_000),
        (false, 50_000),
        (false, 25_000),
        (true, 100_000),
    ] {
        let mut request = side_by_side(2, MM, ElectricalPreset::Thorough);
        request.negotiate = negotiate;
        request.grid_nm = grid;
        let on = risk_far_out(&request);
        set_mode(&mut request, ElectricalMode::Off);
        let off = risk_far_out(&request);
        assert!(on < 0.1 * off, "{negotiate} {grid}: {on} of {off}");
    }
}

/// AR-EM-11: nets that are laid at once have the same room on a fine grid, without the tries at the end.
#[test]
fn nets_laid_at_once_get_away_on_a_fine_grid() {
    let mut request = beside_a_switch("FB", feedback());
    request.negotiate = true;
    request.grid_nm = 25_000;
    let ends = [8, 12].map(|x| terminal(x * MM, 2 * MM, F));
    request.nets.push(net("LED", Pass::Other, ends.into()));
    let own = request.electrical.as_mut().unwrap();
    own.stack = None;
    own.options.preset = ElectricalPreset::Thorough;
    own.options.reroutes = Some(0);
    let on = risk_far_out(&request);
    set_mode(&mut request, ElectricalMode::Off);
    let off = risk_far_out(&request);
    assert!(on < 0.1 * off, "{on} of {off}");
}

/// AR-EM-11: a preset that looks further and pays more leaves no more risk.
#[test]
fn thorough_is_not_worse_than_balanced_on_a_small_board() {
    for (count, pitch) in [(2, MM), (3, MM), (3, 1_300_000)] {
        for negotiate in [false, true] {
            let [balanced, thorough] = [ElectricalPreset::Balanced, ElectricalPreset::Thorough]
                .map(|preset| {
                    let mut request = side_by_side(count, pitch, preset);
                    request.negotiate = negotiate;
                    risk_far_out(&request)
                });
            assert!(
                thorough <= balanced,
                "{count} {pitch} {negotiate}: {thorough} {balanced}"
            );
        }
    }
}

/// AR-EM-7, AR-EM-11: the price is that of the board without a plane between, or with one.
#[test]
fn another_layer_costs_nothing_behind_a_plane() {
    let length_with = |between: Option<PlaneCopper>| {
        let mut request = board(60 * MM, 20 * MM, 4);
        request.routing_layers = vec!["In2.Cu".to_owned()];
        request
            .obstacles
            .push(track("SW", F, [10 * MM, 10 * MM], [50 * MM, 10 * MM]));
        let ends = [8, 52].map(|x| terminal(x * MM, 10 * MM, "In2.Cu"));
        request.nets.push(net("FB", Pass::Other, ends.into()));
        let mut planes = vec![plane(B, rect(0, 0, 60 * MM, 20 * MM))];
        planes.extend(between);
        know(&mut request, &known(), planes);
        length(&complete(&request))
    };
    let straight = 44e6;
    let shielded = length_with(Some(plane(L2, rect(0, 0, 60 * MM, 20 * MM))));
    assert!((shielded - straight).abs() < 1.0, "{shielded}");
    assert!(length_with(None) > straight + 0.4e6);
}

/// AR-EM-4, AR-EM-11: no risk makes a net impossible.
#[test]
fn a_net_with_no_other_way_is_still_laid() {
    let mut request = beside_a_switch("FB", feedback());
    for y in [9 * MM, 11 * MM] {
        // Walls that leave one lane right beside the switching node.
        let wall = rect(2 * MM, y - 300_000, 58 * MM, y + 300_000);
        request.obstacles.push(obstacle("", F, wall));
    }
    let [(off, before), (on, after)] = both_ways(&mut request);
    assert!((length(&on) / length(&off) - 1.0).abs() < 0.05);
    assert!(after.worst_risk > 1.0 && after.worst_risk <= before.worst_risk * 1.001);
    assert!(on.electrical.unwrap().active);
}

/// AR-EM-12, AR-EM-17: pairs and lengths keep their rules, and the two of a pair are no risk to each other.
#[test]
fn pairs_and_matched_lengths_keep_their_rules() {
    let mut request = round8_router_search_support::pair();
    let mut nets = vec![("P", switch()), ("N", switch())];
    for (index, name) in ["A0", "A1"].into_iter().enumerate() {
        let y = 9 * MM + index as i64 * 2 * MM;
        let ends = vec![
            terminal(5 * MM, y, F),
            terminal((30 + 4 * index as i64) * MM, y, F),
        ];
        request.nets.push(net(name, Pass::Other, ends));
        nets.push((name, feedback()));
    }
    request.length_matches.push(LengthMatch {
        nets: vec!["A0".to_owned(), "A1".to_owned()],
        max_skew_nm: Some(200_000),
        ..LengthMatch::default()
    });
    know(
        &mut request,
        &nets,
        vec![plane(B, rect(0, 0, 40 * MM, 20 * MM))],
    );
    let reply = route(&request).unwrap();
    assert!(reply.unresolved.is_empty(), "{:?}", reply.unresolved);
    // The bumps that make a net longer are off the grid of the other tracks.
    let errors = violations(&request, &reply);
    let bumps = |error: &String| error.starts_with("shape, grid or layer: Track { net: \"A");
    assert!(errors.iter().all(bumps), "{errors:#?}");
    assert_eq!(reply.differential_pairs[0].status, PairStatus::Routed);
    assert_eq!(reply.length_matches[0].status, LengthStatus::Matched);
    assert!(reply.length_matches[0].skew_nm.unwrap() <= 200_000.0);
    let report = reply.electrical.unwrap();
    let partners = |row: &ElectricalPair| {
        ["P", "N"].contains(&row.aggressor.as_str()) && ["P", "N"].contains(&row.victim.as_str())
    };
    assert!(!report.worst.iter().any(partners), "{report:#?}");
}

/// AR-EM-12, AR-EM-17: copper of the board stays, and its nets count as neighbours without being in the job.
#[test]
fn copper_on_the_board_stays_where_it_is() {
    let mut request = beside_a_switch("FB", feedback());
    let before = request.obstacles.clone();
    let reply = complete(&request);
    assert_eq!(reply.moves, []);
    assert!(reply.tracks.iter().all(|track| track.net == "FB"));
    assert_eq!(request.obstacles, before);
    let coverage = reply.electrical.unwrap().coverage;
    assert_eq!((coverage.nets, coverage.known), (2, 2));
    assert_eq!(
        (coverage.aggressors, coverage.victims, coverage.elsewhere),
        (1, 1, 0)
    );
    request
        .obstacles
        .push(track("OLD", F, [2 * MM, 15 * MM], [9 * MM, 15 * MM]));
    let own = request.electrical.as_mut().unwrap();
    own.nets.insert("GONE".to_owned(), switch());
    let coverage = route(&request).unwrap().electrical.unwrap().coverage;
    assert_eq!(
        (coverage.nets, coverage.known, coverage.elsewhere),
        (3, 2, 1)
    );
}

/// AR-EM-2, AR-EM-4, AR-EM-17: what is missing is no error, and impossible values name their field.
#[test]
fn missing_values_are_accepted_and_impossible_ones_name_their_field() {
    let mut request = beside_a_switch("FB", NetElectrical::default());
    let nets = &mut request.electrical.as_mut().unwrap().nets;
    nets.insert(
        "SW".to_owned(),
        NetElectrical {
            aggressor: Aggressor {
                repetition_frequency_hz: Some(1e6),
                ..Aggressor::default()
            },
            ..NetElectrical::default()
        },
    );
    let report = complete(&request).electrical.unwrap();
    assert!(report.active && report.quantitative == 0 && report.coverage.known == 1);

    let refused = |change: &dyn Fn(&mut Electrical)| {
        let mut request = beside_a_switch("FB", feedback());
        change(request.electrical.as_mut().unwrap());
        let invalid = request.validate().unwrap_err();
        assert_eq!(invalid.part, RequestPart::Electrical);
        invalid.message
    };
    let sw = |own: &mut Electrical, change: fn(&mut NetElectrical)| {
        change(own.nets.get_mut("SW").unwrap());
    };
    for (message, field) in [
        (
            refused(&|own| sw(own, |net| net.aggressor.rise_time_s = Some(0.0))),
            "nets[\"SW\"].aggressor.rise_time_s",
        ),
        (
            refused(&|own| sw(own, |net| net.victim.allowable_noise_v = Some(f64::NAN))),
            "nets[\"SW\"].victim.allowable_noise_v",
        ),
        (
            refused(&|own| {
                sw(own, |net| {
                    net.aggressor.spectrum = Some(vec![Band::new(2.0, 1.0)]);
                });
            }),
            "nets[\"SW\"].aggressor.spectrum",
        ),
        (
            refused(&|own| sw(own, |net| net.susceptibility = Some(-1.0))),
            "nets[\"SW\"].susceptibility",
        ),
        (
            refused(&|own| own.options.strength = Some(f64::INFINITY)),
            "options.strength",
        ),
        (
            refused(&|own| own.options.reach_nm = Some(6 * MM)),
            "options.reach_nm",
        ),
        (
            refused(&|own| own.options.reroutes = Some(257)),
            "options.reroutes",
        ),
        (
            refused(&|own| own.stack.as_mut().unwrap().copper_nm.push(1)),
            "stack.copper_nm",
        ),
        (
            refused(&|own| own.stack.as_mut().unwrap().dielectrics[0].permittivity = Some(0.2)),
            "stack.dielectrics.permittivity",
        ),
        (
            refused(&|own| own.stack.as_mut().unwrap().planes[0].layer = "X".to_owned()),
            "stack.planes[0]",
        ),
    ] {
        assert!(
            message.contains(&format!("electrical.{field}")),
            "{message}"
        );
    }
}

/// AR-EM-12: a net that matters more goes first, unless the request has an order of its own.
#[test]
fn a_priority_decides_who_gets_the_only_lane() {
    let lane = |priorities: [f64; 2]| {
        let mut request = board(30 * MM, 20 * MM, 1);
        request.max_ripups = 0;
        for (index, name) in ["A", "B"].into_iter().enumerate() {
            let y = (9 + 2 * index as i64) * MM;
            let ends = vec![terminal(5 * MM, y, F), terminal(25 * MM, y, F)];
            request.nets.push(net(name, Pass::Other, ends));
        }
        // One gap for both.
        for (from, to) in [(0, 9_700_000), (10_300_000, 20 * MM)] {
            request
                .obstacles
                .push(obstacle("", F, rect(14 * MM, from, 16 * MM, to)));
        }
        let nets = ["A", "B"].map(|name| {
            let priority = priorities[usize::from(name == "B")];
            let own = NetElectrical {
                routing_priority: Some(priority),
                ..NetElectrical::default()
            };
            (name, own)
        });
        know(&mut request, &nets, Vec::new());
        let reply = routed(&request);
        assert_eq!(reply.unresolved.len(), 1);
        assert_ne!(reply.unresolved[0].failure, Failure::LengthMatch);
        reply.unresolved[0].net.clone()
    };
    assert_eq!(lane([4.0, 1.0]), "B");
    assert_eq!(lane([1.0, 4.0]), "A");
}

/// A bus of critical nets that has no other way, on a full board.
fn stress() -> Request {
    let mut request = bus(5, 2);
    let nets: Vec<String> = request.nets.iter().map(|net| net.name.clone()).collect();
    let mut own = switch();
    own.victim = feedback().victim;
    let nets: Vec<_> = nets
        .iter()
        .map(|name| (name.as_str(), own.clone()))
        .collect();
    know(
        &mut request,
        &nets,
        vec![plane(B, rect(0, 0, 130 * MM, 110 * MM))],
    );
    request
}

/// AR-EM-13, AR-EM-14, AR-EM-18: all nets critical and no alternative.
#[test]
fn a_board_of_critical_nets_ends_at_its_limits_with_every_link() {
    let mut request = stress();
    let [(off, before), (on, after)] = both_ways(&mut request);
    assert_eq!(on.metrics.routed_nets, off.metrics.routed_nets);
    assert!(
        after.total_risk <= before.total_risk,
        "{} {}",
        after.total_risk,
        before.total_risk
    );
    let work = on.electrical.unwrap().work;
    assert!(work.reroutes <= 24 && work.reroutes_kept <= work.reroutes);
    assert!(work.tables <= 1_024 && work.comparisons <= 5_000_000 * 32);
    let electrical = request.electrical.as_mut().unwrap();
    electrical.options.reroutes = Some(0);
    let work = route(&request).unwrap().electrical.unwrap().work;
    assert_eq!((work.reroutes, work.reroutes_kept), (0, 0));
}

/// AR-EM-14, AR-EM-18.
#[test]
fn the_reply_is_the_same_each_time_and_on_any_number_of_threads() {
    for negotiate in [false, true] {
        let mut request = stress();
        request.negotiate = negotiate;
        let text = |threads: usize| {
            let mut router = Router::new();
            router.set_clock(|| std::time::Duration::ZERO);
            router.set_threads(NonZeroUsize::new(threads).unwrap());
            let mut reply = router.route(&request).unwrap();
            reply.metrics.elapsed_ms = 0;
            (reply.tracks, reply.vias, reply.electrical)
        };
        let one = text(1);
        assert_eq!(one, text(1));
        assert_eq!(one, text(4));
    }
}

/// AR-EM-14: a job that has to end early has a legal reply.
#[test]
fn a_time_limit_and_a_token_end_the_job_as_before() {
    let mut request = stress();
    request.time_limit_ms = Some(0);
    let reply = routed(&request);
    assert_eq!(reply.unresolved.len(), request.nets.len());
    assert!(reply.electrical.is_some());
    let cancel = pcb_autorouter::CancelToken::new();
    cancel.cancel();
    request.time_limit_ms = None;
    let reply = Router::new().route_with(&request, &cancel, |_| {});
    assert_eq!(reply, Err(pcb_autorouter::Error::Cancelled));
}

/// AR-EM-4: weights of 0 leave nothing to count, so the job is the one without the mode.
#[test]
fn nets_that_weigh_nothing_change_nothing() {
    for source in [true, false] {
        let mut request = beside_a_switch("FB", feedback());
        for own in request.electrical.as_mut().unwrap().nets.values_mut() {
            *(if source {
                &mut own.aggressiveness
            } else {
                &mut own.susceptibility
            }) = Some(0.0);
        }
        let on = route(&request).unwrap();
        let report = on.electrical.unwrap();
        assert!(!report.active);
        assert_eq!(report.fallback, Some(ElectricalFallback::NoWeight));
        set_mode(&mut request, ElectricalMode::Off);
        assert_eq!(on.tracks, route(&request).unwrap().tracks);
    }
}

/// AR-EM-2, AR-EM-11, AR-EM-15: any finite value is allowed, and none makes a number in the report that is none.
#[test]
fn extreme_values_give_finite_numbers() {
    let mut request = beside_a_switch("FB", feedback());
    let nets = &mut request.electrical.as_mut().unwrap().nets;
    let loud = |level| {
        Some(vec![Band {
            level: Some(level),
            ..Band::new(1.0, 1e12)
        }])
    };
    let sw = nets.get_mut("SW").unwrap();
    sw.aggressor.voltage_swing_v = Some(1e308);
    sw.aggressor.rise_time_s = Some(1e-300);
    sw.aggressor.spectrum = loud(1e300);
    sw.aggressiveness = Some(1e300);
    let fb = nets.get_mut("FB").unwrap();
    fb.victim.susceptibility_spectrum = loud(1e300);
    fb.victim.allowable_noise_v = Some(1e-300);
    fb.susceptibility = Some(1e300);
    for unknown_weight in [0.0, 1.0] {
        for swing in [Some(1e308), None] {
            let own = request.electrical.as_mut().unwrap();
            own.options.unknown_weight = Some(unknown_weight);
            own.nets.get_mut("SW").unwrap().aggressor.voltage_swing_v = swing;
            let report = complete(&request).electrical.unwrap();
            assert!(report.total_risk.is_finite() && report.worst_risk.is_finite());
            assert_eq!(report.quantitative, 0);
            // JSON has no infinity. What is none comes back as something else.
            let text = serde_json::to_string(&report).unwrap();
            assert_eq!(
                serde_json::from_str::<ElectricalReport>(&text).unwrap(),
                report
            );
        }
    }
}

/// AR-EM-10, AR-EM-15: a preset is what its options say, and the list of the worst has its length.
#[test]
fn the_report_is_bounded_and_the_presets_differ() {
    let mut request = stress();
    let own = request.electrical.as_mut().unwrap();
    own.options.worst = Some(3);
    own.options.preset = ElectricalPreset::Light;
    let reply = route(&request).unwrap();
    let report = reply.electrical.as_ref().unwrap();
    assert_eq!(report.worst.len(), 3);
    assert!(report.pairs > 3);
    let risks: Vec<f64> = report
        .worst
        .iter()
        .map(|row| row.risk * row.weight)
        .collect();
    assert!(risks.is_sorted_by(|a, b| a >= b));
    assert!(report.work.reroutes <= 8);

    // Changing the row limit cannot affect totals, or which rows come first.
    request.electrical.as_mut().unwrap().options.worst = Some(256);
    let mut full = request.electrical_report(&reply).unwrap();
    assert_eq!(full.worst.len(), full.pairs);
    assert_eq!(report.worst, full.worst[..3]);
    request.electrical.as_mut().unwrap().options.worst = Some(0);
    full.worst.clear();
    assert_eq!(request.electrical_report(&reply).unwrap(), full);
}

/// AR-EM-1, AR-EM-19: the values that the shared model makes of a design are those of a request.
#[test]
fn the_shared_example_goes_through_json_unchanged_and_routes() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../pcb-viewer-rust/crates/ecad-project/tests/data/electrical/requests.json"
    );
    let text = std::fs::read_to_string(path).unwrap();
    let given: serde_json::Value = serde_json::from_str(&text).unwrap();
    let mut request = board(60 * MM, 40 * MM, 2);
    for (index, name) in given.as_object().unwrap().keys().enumerate() {
        let y = 10 * MM + index as i64 * 500_000;
        let ends = vec![terminal(5 * MM, y, F), terminal(55 * MM, y, F)];
        request.nets.push(net(name, Pass::Other, ends));
    }
    know(
        &mut request,
        &[],
        vec![plane(B, rect(0, 0, 60 * MM, 40 * MM))],
    );
    request.electrical.as_mut().unwrap().nets = serde_json::from_value(given.clone()).unwrap();
    let json = serde_json::to_value(&request).unwrap();
    // Numbers can lose their fraction of zero, so compare them as numbers.
    let back: Request = serde_json::from_value(json).unwrap();
    assert_eq!(back, request);
    let again: std::collections::BTreeMap<String, NetElectrical> =
        serde_json::from_value(given).unwrap();
    assert_eq!(back.electrical.unwrap().nets, again);

    let reply = complete(&request);
    let report = reply.electrical.as_ref().unwrap();
    assert!(report.active);
    assert_eq!(report.coverage.nets, 6);
    // The swing of FAULT is known and its edge is not, so there is no voltage to give.
    let row = pair(report, "FAULT", "MODE");
    assert!(row.assumed.contains(&Assumed::NominalEdge) && !row.quantitative);
    let text = serde_json::to_string(&reply).unwrap();
    assert_eq!(
        serde_json::from_str::<Reply>(&text).unwrap().electrical,
        reply.electrical
    );
}
