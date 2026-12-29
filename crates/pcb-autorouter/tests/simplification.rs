//! Track cleanup after routing (`specs/ROUTING.md`).

mod round8_router_search_support;

use round8_router_search_support::{complete, two_gaps, violations};

#[test]
fn ar_rt_24_one_diagonal_fits_between_two_blocked_ones() {
    let mut request = two_gaps();
    let first = complete(&request);
    request.optimize = true;
    let mut reply = complete(&request);
    assert_eq!(reply.tracks, first.tracks);
    let metrics = reply.metrics.optimization.as_ref().unwrap();
    assert_eq!((metrics.before.bends, metrics.after.bends), (4, 2));
    assert!((metrics.after.length_nm - metrics.before.length_nm).abs() < 0.01);

    reply.apply_quality_routes();
    assert!(reply.tracks.iter().any(|track| {
        track.start[0].abs_diff(track.end[0]) == 6_000_000
            && track.start[0] - track.start[1] == 3_500_000
            && track.end[0] - track.end[1] == 3_500_000
    }));
    assert_eq!(violations(&request, &reply), Vec::<String>::new());

    request.protected_nets.insert("signal".to_owned());
    assert_eq!(complete(&request).quality_routes, []);
    request.protected_nets.clear();
    request.track_grid_nm = None;
    assert_eq!(complete(&request).quality_routes, []);
}
