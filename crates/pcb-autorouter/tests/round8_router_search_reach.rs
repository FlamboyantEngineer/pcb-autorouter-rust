//! Nets that have an easy way are not left open (`specs/ROUTING.md`).

mod round8_router_search_support;

use pcb_autorouter::{
    Decoupling, DecouplingStatus, Failure, Net, Obstacle, Pass, Point, Request, Terminal,
};
use round8_router_search_support::{
    B, F, MM, board, bus, complete, length, net, obstacle, pad, rect, routed, terminal,
};

const HALF: Point = [300_000, 300_000];

fn with(mut request: Request, net: Net) -> Request {
    request.nets.push(net);
    request
}

fn decoupling(id: &str, ic: &str, capacitor: &str) -> Decoupling {
    Decoupling {
        id: id.to_owned(),
        ic_pad_id: ic.to_owned(),
        capacitor_pad_id: capacitor.to_owned(),
    }
}

#[test]
fn ar_rt_8_a_power_net_with_three_pads_gets_a_coarse_plan() {
    for layers in [2, 4] {
        for pads in [
            [[5, 5], [7, 5], [40, 40]],
            [[5, 5], [25, 25], [45, 45]],
            [[5, 45], [5, 5], [45, 5]],
        ] {
            let ends = pads.map(|[x, y]| terminal(x * MM, y * MM, F));
            let request = with(
                board(50 * MM, 50 * MM, layers),
                net("VCC", Pass::Power, ends.into()),
            );
            complete(&request);
        }
    }
}

#[test]
fn ar_rt_8_every_far_pad_of_a_net_gets_a_coarse_plan() {
    for (layers, hop) in [(4, 25), (2, 45)] {
        let side = (hop * 7 + 10) * MM;
        let ends = (0..8)
            .map(|index| terminal((5 + hop * index) * MM, (5 + hop * index) * MM, F))
            .collect();
        let request = with(board(side, side, layers), net("RESET", Pass::Other, ends));
        let reply = complete(&request);
        assert!(reply.metrics.corridor_completed >= 7);
    }
}

#[test]
fn ar_rt_8_a_short_net_gets_a_coarse_plan_around_a_long_bar() {
    for pass in [Pass::Other, Pass::Power] {
        for half in [8, 12] {
            let mut request = board(60 * MM, 60 * MM, 1);
            let bar = rect(29_900_000, (30 - half) * MM, 30_100_000, (30 + half) * MM);
            request.obstacles.push(obstacle("GND", F, bar));
            let mut ends = vec![terminal(27 * MM, 30 * MM, F), terminal(33 * MM, 30 * MM, F)];
            if pass == Pass::Power {
                ends.push(terminal(35 * MM, 30 * MM, F));
            }
            complete(&with(request, net("A", pass, ends)));
        }
    }
}

#[test]
fn ar_rt_8_pads_at_a_fine_pitch_reach_the_coarse_grid() {
    let reply = complete(&bus(30, 4));
    assert!(reply.metrics.corridor_completed >= 16);
}

#[test]
fn ar_rt_8_a_plan_is_finished_however_many_pieces_it_has() {
    for (width, height, grid) in [(350, 100, 100_000), (450, 300, 100_000), (160, 100, 50_000)] {
        let mut request = board(width * MM, height * MM, 2);
        request.grid_nm = grid;
        let ends = vec![
            terminal(2 * MM, 2 * MM, F),
            terminal((width - 2) * MM, (height - 2) * MM, F),
        ];
        let reply = complete(&with(request, net("A", Pass::Other, ends)));
        assert_eq!(reply.metrics.corridor_completed, 1);
    }
    let mut strip = board(500 * MM, 10 * MM, 2);
    for layer in [F, B] {
        let slot = rect(250 * MM, 2 * MM, 252 * MM, 8 * MM);
        strip.obstacles.push(obstacle("", layer, slot));
    }
    let ends = vec![terminal(2 * MM, 5 * MM, F), terminal(498 * MM, 5 * MM, F)];
    complete(&with(strip, net("A", Pass::Other, ends)));
}

/// The coarse plan counted the way out of a pad in fine steps and all else in coarse ones, so that
/// it left a pad away from its target.
#[test]
fn ar_rt_6_a_long_net_on_an_empty_board_goes_straight() {
    for (grid, first, last) in [
        (50_000, [2 * MM, 2 * MM], [118 * MM, 98 * MM]),
        (50_000, [10_300_000, 10_900_000], [109_100_000, 89_700_000]),
        (100_000, [11_400_000, 10_200_000], [100_200_000, 81_400_000]),
    ] {
        let mut request = board(120 * MM, 100 * MM, 2);
        request.grid_nm = grid;
        let ends = [first, last].map(|[x, y]| terminal(x, y, F));
        let reply = complete(&with(request, net("A", Pass::Other, ends.into())));
        assert!(reply.vias.is_empty(), "{:?}", reply.vias);
        let [dx, dy] = [0, 1].map(|axis| (last[axis] - first[axis]) as f64);
        let shortest = dx.max(dy) - dx.min(dy) + dx.min(dy) * 2f64.sqrt();
        let ratio = length(&reply) / shortest;
        assert!(ratio < 1.05, "{ratio} times the shortest way");
    }
}

#[test]
fn ar_rt_11_a_pair_is_fed_from_a_rail_that_is_far_away() {
    for layers in [2, 4] {
        for distance in [20, 45] {
            let mut request = board(60 * MM, 60 * MM, layers);
            let far = (5 + distance) * MM;
            let ends = [("U1.1", [5 * MM, 5 * MM]), ("C1.1", [7_500_000, 5 * MM])]
                .into_iter()
                .chain([("REG.3", [far, far])])
                .map(|(id, at)| pad(&mut request, id, "VCC", at, HALF))
                .collect();
            let mut supply = net("VCC", Pass::Power, ends);
            supply.decoupling.push(decoupling("1", "U1.1", "C1.1"));
            let reply = complete(&with(request, supply));
            assert_eq!(reply.decoupling[0].status, DecouplingStatus::Connected);
            assert_eq!(reply.decoupling[0].reason, None);
            assert_eq!(reply.decoupling[0].rail_vias, reply.vias);
            assert_eq!(reply.metrics.routed_nets, 1);
        }
    }
}

#[test]
fn ar_rt_11_every_pair_has_searches_of_its_own() {
    for pairs in [60, 256] {
        let mut request = board(130 * MM, 215 * MM, 3);
        request.routing_layers = vec![F.to_owned(), B.to_owned()];
        let mut supply = net("VCC", Pass::Power, Vec::new());
        let mut plane = Vec::new();
        for index in 0..pairs {
            let [x, y] = [5 * MM + index % 10 * 12 * MM, 5 * MM + index / 10 * 8 * MM];
            let [ic, capacitor] = [format!("U1.{index}"), format!("C{index}.1")];
            for (id, x) in [(&ic, x), (&capacitor, x + 2 * MM)] {
                supply
                    .groups
                    .push(vec![pad(&mut request, id, "VCC", [x, y], HALF)]);
            }
            plane.push(Terminal {
                via_only: true,
                ..terminal(x + 4 * MM, y, "In1.Cu")
            });
            let pair = decoupling(&index.to_string(), &ic, &capacitor);
            supply.decoupling.push(pair);
        }
        supply.groups.push(plane);
        let reply = complete(&with(request, supply));
        assert_eq!(reply.decoupling.len(), pairs as usize);
        assert!(
            reply
                .decoupling
                .iter()
                .all(|pair| pair.status == DecouplingStatus::Connected && pair.rail_vias.len() == 1)
        );
    }
}

#[test]
fn ar_rt_7_a_pad_takes_a_free_place_on_its_plane_when_the_nearest_are_blocked() {
    for pass in [Pass::Power, Pass::Other] {
        let mut request = board(40 * MM, 40 * MM, 3);
        request.routing_layers = vec![F.to_owned(), B.to_owned()];
        let foreign = rect(18 * MM, 18 * MM, 22 * MM, 22 * MM);
        request.obstacles.push(obstacle("X", B, foreign));
        let start = pad(&mut request, "J1.1", "GND", [20 * MM, 20 * MM], HALF);
        let plane = (0..17 * 17)
            .map(|index| Terminal {
                via_only: true,
                ..terminal(
                    16 * MM + index % 17 * 500_000,
                    16 * MM + index / 17 * 500_000,
                    "In1.Cu",
                )
            })
            .collect();
        let mut ground = net("GND", pass, vec![start]);
        ground.groups.push(plane);
        let reply = complete(&with(request.clone(), ground.clone()));
        assert_eq!(reply.vias.len(), 1);

        // Without any free place the reply says what is in the way.
        request.obstacles[0].polygon = rect(10 * MM, 10 * MM, 30 * MM, 30 * MM);
        let reply = routed(&with(request, ground));
        assert_eq!(reply.unresolved.len(), 1);
        assert_eq!(reply.unresolved[0].failure, Failure::PadExit);
        assert!(
            reply.unresolved[0]
                .blockers
                .iter()
                .any(|row| row.net == "X")
        );
    }
}

#[test]
fn ar_core_4_a_power_net_says_what_is_in_its_way() {
    let mut request = board(20 * MM, 20 * MM, 1);
    request.obstacles.push(Obstacle {
        item_id: Some("wall".to_owned()),
        ..obstacle("GND", F, rect(12 * MM, 0, 13 * MM, 20 * MM))
    });
    let ends = [5, 8, 16].map(|x| terminal(x * MM, 5 * MM, F));
    let reply = routed(&with(request, net("VCC", Pass::Power, ends.into())));
    assert_eq!(reply.unresolved.len(), 1);
    assert_eq!(reply.unresolved[0].failure, Failure::BlockedFrontier);
    assert!(
        reply.unresolved[0]
            .blockers
            .iter()
            .any(|row| row.item_id.as_deref() == Some("wall"))
    );
}

#[test]
fn a_power_net_has_windows_for_all_its_groups() {
    let ends = (0..400)
        .map(|index| terminal((3 + 2 * (index % 20)) * MM, (3 + 2 * (index / 20)) * MM, F))
        .collect();
    complete(&with(
        board(50 * MM, 50 * MM, 2),
        net("GND", Pass::Power, ends),
    ));
}

#[test]
fn ar_rt_13_a_power_net_with_three_pads_takes_up_copper_in_its_way() {
    let mut request = board(9 * MM, 9 * MM, 2);
    request.grid_nm = 200_000;
    for (x0, x1) in [(0, 1_100_000), (7_900_000, 9 * MM)] {
        let shape = rect(x0, 3_300_000, x1, 5_700_000);
        request.obstacles.push(obstacle("A", F, shape));
    }
    let ends = |points: &[Point]| points.iter().map(|&[x, y]| terminal(x, y, F)).collect();
    request.nets.push(net(
        "A",
        Pass::Power,
        ends(&[[MM, 4_600_000], [8 * MM, 4_600_000]]),
    ));
    request.nets.push(Net {
        allowed_layers: Some(vec![F.to_owned()]),
        ..net(
            "B",
            Pass::Power,
            ends(&[[4_600_000, MM], [4_600_000, 8 * MM], [6 * MM, 8 * MM]]),
        )
    });
    request.max_ripups = 8;
    let reply = complete(&request);
    assert_eq!(reply.metrics.ripups, 1);
}

#[test]
fn ar_geo_4_a_path_keeps_its_own_holes_apart() {
    for spacing in [0, 500_000, 700_000] {
        let mut request = board(20 * MM, 20 * MM, 2);
        request.min_hole_to_hole_nm = spacing;
        let walls = [
            (F, rect(9_950_000, 0, 10_050_000, 20 * MM)),
            (B, rect(5 * MM, 6 * MM, 9_300_000, 14 * MM)),
            (B, rect(10_700_000, 6 * MM, 15 * MM, 14 * MM)),
        ];
        for (layer, wall) in walls {
            request.obstacles.push(obstacle("W", layer, wall));
        }
        request.nets.push(Net {
            width_nm: 100_000,
            clearance_nm: 100_000,
            via_diameter_nm: 300_000,
            via_drill_nm: 200_000,
            ..net(
                "A",
                Pass::Other,
                vec![terminal(8 * MM, 10 * MM, F), terminal(12 * MM, 10 * MM, F)],
            )
        });
        let reply = complete(&request);
        assert_eq!(reply.vias.len(), 2);
    }
}
