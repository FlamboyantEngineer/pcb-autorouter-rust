//! What a host can say about a running job: how long it may take, on how many threads, and that it shall end.

mod round8_router_search_support;

use std::num::NonZeroUsize;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread;
use std::time::Duration;

use pcb_autorouter::{
    CancelToken, DifferentialPair, Error, Pass, Progress, Reply, Request, Router,
};
use round8_router_search_support::{F, MM, board, net, terminal, violations};

/// Nets that a wall of nothing parts: each goes from the left to the right and a bit up.
fn rows(count: usize) -> Request {
    let mut request = board(40 * MM, (count as i64 + 6) * MM, 2);
    for index in 0..count {
        let y = (index as i64 + 2) * MM;
        let ends = vec![terminal(5 * MM, y, F), terminal(30 * MM, y + 1_300_000, F)];
        let name = format!("N{index:02}");
        request.nets.push(net(&name, Pass::Other, ends));
    }
    request
}

fn pair() -> Request {
    let mut request = board(40 * MM, 20 * MM, 2);
    for (index, name) in ["P", "N"].into_iter().enumerate() {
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
    request
}

/// Every net is laid or open, and none is missing.
fn check(request: &Request, reply: &Reply) {
    assert_eq!(violations(request, reply), [""; 0]);
    for net in &request.nets {
        let laid = reply.tracks.iter().any(|track| track.net == net.name);
        let open = reply.unresolved.iter().filter(|row| row.net == net.name);
        assert!(laid || open.count() == 1, "{} is lost", net.name);
    }
}

fn hours() -> Duration {
    static CALLS: AtomicU64 = AtomicU64::new(0);
    Duration::from_hours(CALLS.fetch_add(1, Ordering::Relaxed))
}

fn milliseconds() -> Duration {
    static CALLS: AtomicU64 = AtomicU64::new(0);
    Duration::from_millis(CALLS.fetch_add(1, Ordering::Relaxed))
}

#[test]
fn ar_core_2_the_copper_does_not_depend_on_how_long_it_takes() {
    let mut request = rows(12);
    request.negotiate = true;
    request.optimize = true;
    let quick = Router::new().route(&request).unwrap();
    let mut router = Router::new();
    router.set_clock(hours);
    let slow = router.route(&request).unwrap();
    assert_eq!(slow.tracks, quick.tracks);
    assert_eq!(slow.vias, quick.vias);
    assert_eq!(slow.quality_routes, quick.quality_routes);
    assert_eq!(slow.unresolved, []);
    let cleanup = slow.metrics.optimization.unwrap();
    assert!(!cleanup.deadline_reached);
    assert!(cleanup.probes > 0);
}

#[test]
fn ar_core_7_a_job_that_is_out_of_time_gives_what_it_has() {
    for negotiate in [false, true] {
        let mut request = rows(50);
        request.negotiate = negotiate;
        request.time_limit_ms = Some(if negotiate { 1 } else { 40 });
        let mut router = Router::new();
        router.set_clock(milliseconds);
        let reply = router.route(&request).unwrap();
        check(&request, &reply);
        assert_ne!(reply.unresolved, []);
        assert_eq!(reply.tracks.is_empty(), negotiate);
        for row in &reply.unresolved {
            assert_eq!(row.failure, "search_budget");
        }
        let last = reply.unresolved.last().unwrap();
        assert_eq!(last.reason, "the job ended before this net was done");
    }
}

#[test]
fn ar_core_7_a_job_that_is_finished_from_outside_keeps_the_nets_that_are_done() {
    let request = rows(20);
    let cancel = CancelToken::new();
    let reply = Router::new()
        .route_with(&request, &cancel, |event| {
            if matches!(event, Progress::Net { done: 11, .. }) {
                cancel.finish();
            }
        })
        .unwrap();
    check(&request, &reply);
    let laid = request.nets.iter().filter(|net| {
        let mut open = reply.unresolved.iter();
        !open.any(|row| row.net == net.name)
    });
    assert_eq!(laid.count(), 10);
}

#[test]
fn ar_core_7_a_pair_ends_with_the_job() {
    let request = pair();
    let end = |stop: fn(&CancelToken)| {
        let cancel = CancelToken::new();
        Router::new().route_with(&request, &cancel, |event| {
            if matches!(event, Progress::Net { done: 2, .. }) {
                stop(&cancel);
            }
        })
    };
    assert_eq!(end(CancelToken::cancel).unwrap_err(), Error::Cancelled);
    let reply = end(CancelToken::finish).unwrap();
    assert_eq!(reply.tracks, []);
    assert_eq!(reply.differential_pairs[0].reason, Some("search_budget"));
    assert_eq!(reply.unresolved.len(), 2);

    let cancel = CancelToken::new();
    cancel.finish();
    let reply = Router::new()
        .route_with(&request, &cancel, |event| panic!("{event:?} after the end"))
        .unwrap();
    assert_eq!(reply.differential_pairs[0].reason, Some("search_budget"));
    let failures = reply.unresolved.iter().map(|row| row.failure);
    assert_eq!(failures.collect::<Vec<_>>(), ["search_budget"; 2]);
}

#[test]
fn ar_core_5_a_flag_that_the_host_has_already_cancels() {
    let flag = Arc::new(AtomicBool::new(false));
    let cancel = CancelToken::from(Arc::clone(&flag));
    assert!(!cancel.is_cancelled());
    flag.store(true, Ordering::Relaxed);
    let reply = Router::new().route_with(&rows(2), &cancel, |_| {});
    assert_eq!(reply.unwrap_err(), Error::Cancelled);
}

#[test]
fn ar_core_8_the_copper_is_the_same_on_any_number_of_threads() {
    let mut request = rows(20);
    request.negotiate = true;
    let caller = thread::current().id();
    let [one, four] = [1, 4].map(|threads| {
        let mut router = Router::new();
        router.set_threads(NonZeroUsize::new(threads).unwrap());
        router
            .route_with(&request, &CancelToken::new(), |_| {
                assert_eq!(thread::current().id(), caller);
            })
            .unwrap()
    });
    assert_eq!(one.tracks, four.tracks);
    assert_eq!(one.vias, four.vias);
    assert_eq!(one.unresolved, four.unresolved);
    assert!(one.metrics.negotiation.unwrap().routed > 0);
}

#[test]
fn ar_core_9_nets_that_are_laid_at_once_report_their_rounds_first() {
    let mut request = rows(20);
    request.negotiate = true;
    let mut rounds = Vec::new();
    let mut nets = Vec::new();
    Router::new()
        .route_with(&request, &CancelToken::new(), |event| match event {
            Progress::Negotiating {
                round, nets: 20, ..
            } if nets.is_empty() => rounds.push(round),
            Progress::Net {
                done, total: 20, ..
            } => nets.push(done),
            other => panic!("{other:?}"),
        })
        .unwrap();
    assert_eq!(rounds[..2], [0, 1]);
    assert_eq!(nets, (1..=20).collect::<Vec<_>>());
}
