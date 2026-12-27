//! What a job does as a whole: progress, cancelling and the order of its nets.

mod round8_router_search_support;

use std::time::{Duration, Instant};

use pcb_autorouter::{CancelToken, DifferentialPair, Error, Pass, Progress, Router};
use round8_router_search_support::{F, MM, board, net, obstacle, random, rect, routed, terminal};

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
        .route_with(&request, &CancelToken::new(), |event| {
            if let Progress::Net { name, pass, .. } = event {
                started.push((name.to_owned(), pass));
            }
        })
        .unwrap();
    assert_eq!(
        started,
        ["P", "N", "A"].map(|name| (name.to_owned(), Pass::Fast))
    );

    request.nets.truncate(2);
    let cancel = CancelToken::new();
    cancel.cancel();
    let reply = router.route_with(&request, &cancel, |_| panic!("a cancelled net starts"));
    assert_eq!(reply.unwrap_err(), Error::Cancelled);

    // Asked for during the last net, which needs no search.
    let cancel = CancelToken::new();
    let reply = router.route_with(&request, &cancel, |_| cancel.cancel());
    assert_eq!(reply.unwrap_err(), Error::Cancelled);
}

#[test]
fn ar_rt_13_the_order_of_the_nets_in_a_request_does_not_matter() {
    for seed in [27, 83, 323, 444, 978] {
        let mut request = random(seed, 12, 14);
        request.max_ripups = 20;
        let reply = routed(&request);
        request.nets.reverse();
        let reversed = routed(&request);
        assert_eq!(reversed.tracks, reply.tracks, "seed {seed}");
        assert_eq!(reversed.vias, reply.vias, "seed {seed}");
        assert_eq!(reversed.unresolved, reply.unresolved, "seed {seed}");
    }
}

/// 80 nets that a wall parts. All of them are tried a second time, which takes long.
#[test]
fn ar_core_5_a_second_round_can_be_cancelled() {
    let mut request = board(100 * MM, 100 * MM, 4);
    for layer in request.layers.clone() {
        let wall = rect(50 * MM, 0, 51 * MM, 100 * MM);
        request.obstacles.push(obstacle("W", &layer, wall));
    }
    for index in 0..80 {
        let y = 5 * MM + index * MM;
        let ends = vec![terminal(20 * MM, y, F), terminal(80 * MM, y, F)];
        request
            .nets
            .push(net(&format!("N{index}"), Pass::Other, ends));
    }
    let cancel = CancelToken::new();
    let mut started = 0;
    let mut asked = None;
    std::thread::scope(|scope| {
        let result = Router::new().route_with(&request, &cancel, |_| {
            started += 1;
            if started == 80 {
                asked = Some(Instant::now());
                // The last net of the first round starts now and needs less than this.
                scope.spawn(|| {
                    // anti-slop: allow(sleep-in-test) -- cancels in the middle of the last net
                    std::thread::sleep(Duration::from_secs(2));
                    cancel.cancel();
                });
            }
        });
        assert_eq!(result.unwrap_err(), Error::Cancelled);
    });
    let waited = asked.unwrap().elapsed();
    assert!(waited < Duration::from_secs(10), "{waited:?}");
}
