//! What a reply says about a net that stays open.

mod round8_router_search_support;

use pcb_autorouter::{BlockReason, Drill, Pass, Terminal};
use round8_router_search_support::{F, MM, board, net, obstacle, rect, routed, terminal};

#[test]
fn ar_core_4_a_blocker_has_the_place_where_it_was_met() {
    let mut request = board(40 * MM, 20 * MM, 1);
    let wall = rect(20 * MM, 0, 21 * MM, 20 * MM);
    request.obstacles.push(obstacle("W", F, wall));
    let ends = vec![terminal(5 * MM, 10 * MM, F), terminal(35 * MM, 10 * MM, F)];
    request.nets.push(net("A", Pass::Other, ends));
    let reply = routed(&request);
    let wall = reply.unresolved[0].blockers.iter().find(|b| b.net == "W");
    let [x, _] = wall.unwrap().at;
    // Half the track and the clearance away from the wall, and a step of the grid.
    let reach = 100_000 + 150_000 + request.grid_nm;
    assert!((20 * MM - reach..=21 * MM + reach).contains(&x), "{x}");
}

#[test]
fn ar_core_4_a_hole_that_is_too_near_has_its_id() {
    let mut request = board(40 * MM, 20 * MM, 2);
    request.min_hole_to_hole_nm = 250_000;
    request.drills.push(Drill {
        at: [10_600_000, 10 * MM],
        diameter_nm: 500_000,
        item_id: Some("hole:0".to_owned()),
        ..Drill::default()
    });
    let place = Terminal {
        via_only: true,
        ..terminal(10 * MM, 10 * MM, F)
    };
    let ends = vec![place, terminal(30 * MM, 10 * MM, F)];
    request.nets.push(net("A", Pass::Other, ends));
    let reply = routed(&request);
    let blockers = &reply.unresolved[0].blockers;
    let hole = blockers
        .iter()
        .find(|b| b.reason == BlockReason::DrillSpacing);
    assert_eq!(hole.unwrap().item_id.as_deref(), Some("hole:0"));
}

#[test]
fn ar_core_4_an_open_net_says_which_groups_are_joined() {
    let mut request = board(40 * MM, 20 * MM, 1);
    for x in [20, 30] {
        let wall = rect(x * MM, 0, (x + 1) * MM, 20 * MM);
        request.obstacles.push(obstacle("W", F, wall));
    }
    let ends = [5, 10, 25, 15, 35].map(|x| terminal(x * MM, 10 * MM, F));
    for pass in [Pass::Other, Pass::Power] {
        request.nets = vec![net("A", pass, ends.to_vec())];
        let reply = routed(&request);
        let islands = &reply.unresolved[0].islands;
        assert_eq!(*islands, [vec![0, 1, 3], vec![2], vec![4]]);
    }
}
