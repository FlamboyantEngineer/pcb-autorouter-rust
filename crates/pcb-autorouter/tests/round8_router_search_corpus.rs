//! What the second round of the search (AR-RT-20) adds: no net that was complete without it is open.

mod round8_router_search_support;

use std::collections::BTreeMap;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use pcb_autorouter::Request;
use round8_router_search_support::{bus, random, routed};

/// The boards that had open nets before the second round came, and these nets. All others were complete.
#[rustfmt::skip]
const OPEN_BEFORE: &[(&str, &str)] = &[
    ("small 2", "N2"),
    ("small 3", "N5 N6"),
    ("small 5", "N3 N6"),
    ("small 6", "N5 N6"),
    ("small 9", "N5"),
    ("small 11", "N0 N2 N3 N4 N5 N6 N7 N8"),
    ("small 13", "N4"),
    ("small 15", "N1"),
    ("small 17", "N0"),
    ("small 21", "N2 N3"),
    ("small 26", "N1"),
    ("small 27", "N7 N9"),
    ("small 30", "N6"),
    ("small 34", "N2 N6 N7"),
    ("small 40", "N4"),
    ("small 50", "N6 N7 N8"),
    ("small 51", "N0 N5"),
    ("small 54", "N0 N1"),
    ("small 67", "N0"),
    ("small 73", "N10 N2 N7"),
    ("small 76", "N1"),
    ("small 77", "N2 N3"),
    ("small 79", "N5"),
    ("small 81", "N8"),
    ("small 83", "N0 N2 N6"),
    ("small 86", "N1"),
    ("small 87", "N4 N7 N8 N9"),
    ("small 89", "N10"),
    ("small 90", "N1 N5 N6"),
    ("small 92", "N5"),
    ("small 93", "N0 N4"),
    ("small 98", "N3 N7"),
    ("small 100", "N1"),
    ("small 103", "N1 N10 N3 N6"),
    ("small 104", "N1"),
    ("small 105", "N5"),
    ("small 106", "N1 N3 N9"),
    ("small 107", "N3"),
    ("small 108", "N1"),
    ("small 110", "N3 N7 N8"),
    ("small 111", "N0 N7"),
    ("small 121", "N0"),
    ("small 127", "N0"),
    ("small 129", "N0 N5 N7"),
    ("small 130", "N0"),
    ("small 132", "N0"),
    ("small 135", "N3"),
    ("small 136", "N0 N5"),
    ("small 138", "N0 N10 N2 N3 N4 N6 N8"),
    ("small 140", "N4 N6"),
    ("large 2", "N4"),
    ("large 3", "N12 N15 N16 N17 N19 N20 N8"),
    ("large 4", "N0 N20 N21 N22 N3 N6"),
    ("large 5", "N1 N12 N13 N15 N18 N5 N6 N7 N8"),
    ("large 6", "N1 N15 N16 N17 N2 N4 N5 N6"),
    ("large 10", "N3 N4"),
    ("large 11", "N15 N4 N9"),
    ("large 12", "N1 N11 N12 N13 N16 N17 N19 N20 N21 N3 N4 N7"),
    ("large 13", "N0 N1 N13 N15 N19 N7 N9"),
    ("large 18", "N10 N11 N12 N14 N16 N17 N21 N22 N3"),
    ("large 19", "N11 N6"),
    ("large 21", "N4 N5"),
    ("large 22", "N0 N1"),
    ("large 24", "N1 N4"),
    ("large 27", "N10 N4"),
    ("bus 30 2", "D10 D11 D12 D13 D5 D8"),
    ("bus 60 2", "D10 D11 D13 D14 D4 D7"),
    ("bus 30 4", "D10 D11 D12 D13 D15 D4 D5 D6 D8 D9"),
    ("bus 60 4", "D10 D13 D14 D15 D4 D7 D8 D9"),
];

/// Made-up boards of 15 and of 70 mm, and six with a bus, by name.
fn boards() -> Vec<(String, Request)> {
    let mut boards = Vec::new();
    boards.extend((1..=150).map(|seed| (format!("small {seed}"), random(seed, 15, 12))));
    boards.extend((1..=30).map(|seed| (format!("large {seed}"), random(seed, 70, 25))));
    for shift in [0, 30, 60] {
        for layers in [2, 4] {
            boards.push((format!("bus {shift} {layers}"), bus(shift, layers)));
        }
    }
    boards
}

#[test]
fn ar_rt_20_no_net_that_was_complete_is_lost() {
    let boards = boards();
    let before: BTreeMap<_, _> = OPEN_BEFORE.iter().copied().collect();
    let next = AtomicUsize::new(0);
    let open = AtomicUsize::new(0);
    let lost = Mutex::new(Vec::new());
    thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                while let Some((name, request)) = boards.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let known = before.get(name.as_str()).copied().unwrap_or_default();
                    for row in routed(request).unresolved {
                        open.fetch_add(1, Ordering::Relaxed);
                        if known.split(' ').all(|net| net != row.net) {
                            lost.lock().unwrap().push(format!("{name}: {}", row.net));
                        }
                    }
                }
            });
        }
    });
    let lost = lost.into_inner().unwrap();
    assert!(lost.is_empty(), "{lost:?}");
    let before: usize = before.values().map(|nets| nets.split(' ').count()).sum();
    let open = open.into_inner();
    assert!(
        open * 5 < before * 4,
        "{open} nets are open, {before} before"
    );
}
