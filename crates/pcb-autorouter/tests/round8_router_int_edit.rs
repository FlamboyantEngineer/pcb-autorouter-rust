//! `Autoroute` gives only new copper, so it must not count on copper that shifts.
#![cfg(feature = "edit")]

pub mod board_fixture;

use board_fixture::{shift_options, shift_with_pours_allowed};
use ecad_edit::{BoardIds, Rules, Snapshot, merge};
use pcb_autorouter::board::{Autoroute, Plan};
use pcb_autorouter::route;

/// AR-BRD-24
#[test]
fn changes_do_not_count_on_copper_that_shifts() {
    let start = Snapshot::new(
        shift_with_pours_allowed(),
        BoardIds::default(),
        Rules::default(),
    );
    let options = shift_options();
    let plan = Plan::new(&start.board, &options).unwrap();
    let reply = route(&plan.request).unwrap();
    assert!(!reply.moves.is_empty(), "{:?}", reply.unresolved);

    let mut router = Autoroute::new(options);
    let changes = router.route(&start).unwrap();
    assert_eq!(merge(&start, &start, &changes).conflicts, []);
    assert_eq!(changes, []);
    assert_eq!(router.open.keys().collect::<Vec<_>>(), ["A"]);
}
