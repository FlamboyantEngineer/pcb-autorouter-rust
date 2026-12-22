//! What a job does as a whole: progress, cancelling and the order of its nets.

mod round8_router_search_support;

use pcb_autorouter::{CancelToken, DifferentialPair, Error, Pass, Router};
use round8_router_search_support::{F, MM, board, net, terminal};

#[test]
fn ar_core_5_pairs_report_progress_and_can_be_cancelled() {
    let mut request = board(40 * MM, 20 * MM, 2);
    for (index, name) in ["P", "N", "A"].into_iter().enumerate() {
        let y = 5 * MM + index as i64 * 400_000;
        let ends = vec![terminal(5 * MM, y, F), terminal(35 * MM, y, F)];
        request.nets.push(net(name, Pass::Fast, ends));
    }
    request.differential_pairs.push(DifferentialPair {
        id: "PN".to_owned(),
        positive_net: "P".to_owned(),
        negative_net: "N".to_owned(),
        gap_nm: 200_000,
        ..DifferentialPair::default()
    });
    let mut started = Vec::new();
    let mut router = Router::new();
    router
        .route_with(&request, &CancelToken::new(), |name, pass| {
            started.push((name.to_owned(), pass));
        })
        .unwrap();
    assert_eq!(
        started,
        ["P", "N", "A"].map(|name| (name.to_owned(), Pass::Fast))
    );

    request.nets.truncate(2);
    let cancel = CancelToken::new();
    cancel.cancel();
    let reply = router.route_with(&request, &cancel, |_, _| panic!("a cancelled net starts"));
    assert_eq!(reply.unwrap_err(), Error::Cancelled);

    // Asked for during the last net, which needs no search.
    let cancel = CancelToken::new();
    let reply = router.route_with(&request, &cancel, |_, _| cancel.cancel());
    assert_eq!(reply.unwrap_err(), Error::Cancelled);
}
