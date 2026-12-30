//! Through ground vias along the track centre line, in a low-level job.

mod round8_router_search_support;

use pcb_autorouter::{
    Blocks, Drill, GroundViaRule, GroundViaStatus, Obstacle, Pass, Request, StraightTrack,
    ViaFence, route,
};
use round8_router_search_support::{F, MM, board, net, obstacle, rect, terminal};

fn line() -> Request {
    let mut request = board(20 * MM, 15 * MM, 4);
    request.grid_nm = 100_000;
    request.routing_layers = vec![F.to_owned()];
    let layers = ["In1.Cu", "In2.Cu"];
    request.ground_vias = Some(GroundViaRule {
        net: "GND".into(),
        reference_layers: layers.map(str::to_owned),
        diameter_nm: 600_000,
        drill_nm: 300_000,
        clearance_nm: 200_000,
        pair_max_distance_nm: None,
        fences: [(
            "RF".into(),
            ViaFence {
                pitch_nm: 2 * MM,
                gap_nm: 600_000,
            },
        )]
        .into(),
    });
    for layer in layers {
        request.obstacles.push(Obstacle {
            zone: true,
            ..obstacle("GND", layer, request.outline.clone())
        });
    }
    let ends = [2, 10].map(|x| terminal(x * MM, 5 * MM, F));
    request.nets.push(net("RF", Pass::Other, ends.into()));
    request
}

#[test]
fn new_track_skips_blocked_sites_and_counts_only_lands_that_fit() {
    let mut request = line();
    request.obstacles.push(Obstacle {
        blocks: Blocks::Vias,
        ..obstacle("", F, rect(5_500_000, 3_500_000, 6_500_000, 4_500_000))
    });
    for (x, diameter) in [(2, Some(600_000)), (4, Some(MM)), (8, None)] {
        request.drills.push(Drill {
            at: [x * MM, 4 * MM],
            net: "GND".into(),
            diameter_nm: 300_000,
            land_diameter_nm: diameter,
            reusable: true,
            ..Drill::default()
        });
    }
    let reply = route(&request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(reply.tracks.len(), 1);
    assert_eq!(reply.ground_vias.len(), 10);
    assert_eq!(reply.vias.len(), 6);
    for site in reply.ground_vias {
        let [x, y] = site.fence_at.unwrap().map(|n| n / MM);
        let expected = match (x, y) {
            (2, 4) => GroundViaStatus::Reused,
            (4 | 6 | 8, 4) => GroundViaStatus::NoSite,
            _ => GroundViaStatus::Placed,
        };
        assert_eq!(site.status, expected, "{site:?}");
        assert_eq!(
            site.ground_at.is_some(),
            expected != GroundViaStatus::NoSite
        );
    }
}

#[test]
fn snapped_fence_keeps_the_gap_to_both_legs_of_a_bend() {
    let mut request = line();
    request.nets.clear();
    request.grid_origin_nm = [15_000, -35_000];
    request.via_grid_nm = Some([100_000, 125_000]);
    let corner = [10 * MM, 5 * MM];
    for (start, end) in [([2 * MM, 5 * MM], corner), (corner, [16 * MM, 11 * MM])] {
        request.obstacles.push(Obstacle {
            straight_track: Some(StraightTrack {
                start,
                end,
                width_nm: 200_000,
            }),
            ..obstacle(
                "RF",
                F,
                rect(
                    start[0] - 100_000,
                    start[1] - 100_000,
                    end[0] + 100_000,
                    end[1] + 100_000,
                ),
            )
        });
    }
    let reply = route(&request).unwrap();
    assert_eq!(reply.ground_vias.len(), 22);
    assert_eq!(reply.ground_vias, route(&request).unwrap().ground_vias);
    assert!(
        reply
            .ground_vias
            .iter()
            .any(|r| r.signal_at == corner && r.status == GroundViaStatus::NoSite)
    );
    assert!(reply.vias.iter().any(|v| v.at[0] > 14 * MM));
    for via in reply.vias {
        let [x, y] = via.at;
        assert_eq!((x - 15_000) % 100_000, 0);
        assert_eq!((y + 35_000) % 125_000, 0);
        let dx = x - corner[0];
        let dy = y - corner[1];
        // Compare to the closest point on each segment, including the joint.
        let d = (dx + dy).clamp(0, 12 * MM);
        assert!(dx.max(0).pow(2) + dy.pow(2) >= MM.pow(2));
        assert!((2 * dx - d).pow(2) + (2 * dy - d).pow(2) >= (2 * MM).pow(2));
    }
}
