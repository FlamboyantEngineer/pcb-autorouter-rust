//! Nets that give way to each other, ways out of pads off the grid, and pairs with a step (`specs/ROUTING.md`).

mod round8_router_search_support;

use pcb_autorouter::{Backend, DifferentialPair, PairStatus, Pass, Reply, Request};
use round8_router_search_support::{
    F, MM, board, complete, net, obstacle, pad, rect, routed, terminal,
};

fn one_layer(width: i64, height: i64) -> Request {
    let mut request = board(width, height, 1);
    request.backend = Backend::Cpu;
    request.negotiate = true;
    request
}

/// A wall at `x` that is open between each two heights of `gaps`.
fn wall(request: &mut Request, x: [i64; 2], gaps: &[[i64; 2]]) {
    let top = request.outline.iter().map(|point| point[1]).max().unwrap();
    let mut from = 0;
    for &[start, end] in gaps.iter().chain([&[top, top]]) {
        request
            .obstacles
            .push(obstacle("", F, rect(x[0], from, x[1], start)));
        from = end;
    }
}

/// Two gaps in a wall: a wide one, and a narrow one that only the net `narrow` fits through. The way of `wide` is
/// shorter in the first, which it needs, and so is that of `narrow`.
fn two_gaps(pass: Pass) -> Reply {
    let mut request = one_layer(14 * MM, 30 * MM);
    request.max_ripups = 8;
    let gaps = [[27_150_000, 28_050_000], [28_550_000, 29_050_000]];
    wall(&mut request, [6_300_000, 6_700_000], &gaps);
    let ends = |x: [i64; 2], y: i64| x.map(|x| terminal(x, y, F)).to_vec();
    let mut wide = net("wide", pass, ends([5 * MM, 8 * MM], 15 * MM));
    wide.width_nm = 500_000;
    let mut narrow = net("narrow", Pass::Other, ends([3_500_000, 9_500_000], 17 * MM));
    narrow.width_nm = 150_000;
    request.nets = vec![wide, narrow];
    complete(&request)
}

#[test]
fn ar_rt_13_a_net_can_take_up_one_of_another_pass() {
    for pass in [Pass::Fast, Pass::Other] {
        let reply = two_gaps(pass);
        let laid = |name| reply.tracks.iter().any(|track| track.net == name);
        assert!(laid("wide") && laid("narrow"));
    }
}

#[test]
fn ar_rt_19_one_net_alone_gets_through_a_gap_far_from_both_ends() {
    let mut request = one_layer(80 * MM, 60 * MM);
    wall(
        &mut request,
        [39_500_000, 40_500_000],
        &[[29_800_000, 30_600_000]],
    );
    let ends = [[5, 5], [75, 55]].map(|[x, y]| terminal(x * MM, y * MM, F));
    let mut long = net("A", Pass::Other, ends.to_vec());
    long.clearance_nm = 200_000;
    request.nets = vec![long];
    let reply = complete(&request);
    assert_eq!(reply.metrics.negotiation.unwrap().rounds, 0);
    assert_eq!(reply.metrics.rescue.unwrap().routed, 1);
    // Without attempts to make room there is no last look either.
    request.max_ripups = 0;
    let reply = routed(&request);
    assert_eq!((reply.unresolved.len(), reply.metrics.rescue), (1, None));
}

#[test]
fn ar_rt_18_a_net_with_a_link_that_cannot_be_laid_keeps_the_others() {
    let mut request = one_layer(20 * MM, 10 * MM);
    // The third pad is behind a wall without a gap.
    wall(&mut request, [14 * MM, 14_400_000], &[]);
    let at = |x: i64, y: i64| terminal(x * MM, y * MM, F);
    request.nets = vec![
        net("three", Pass::Other, vec![at(2, 5), at(8, 5), at(18, 5)]),
        net("across", Pass::Other, vec![at(5, 2), at(5, 8)]),
    ];
    let reply = routed(&request);
    let [open] = reply.unresolved.as_slice() else {
        panic!("{:?}", reply.unresolved)
    };
    assert_eq!(open.net, "three");
    assert!(
        open.reason
            .ends_with("linked 1 of 2 required group connections"),
        "{}",
        open.reason
    );
    assert!(reply.tracks.iter().any(|track| track.net == "three"));
    let counts = reply.metrics.negotiation.unwrap();
    assert_eq!((counts.nets, counts.crossings), (2, 0));
}

/// Eight pads at 0.4 mm pitch. Between two others, a track of 0.15 mm fits only within 0.025 mm of the middle.
#[test]
fn ar_rt_22_pads_in_a_narrow_row_need_not_be_on_the_grid() {
    for shift in [0, 30_000, 50_000, 70_000] {
        let mut request = one_layer(20 * MM, 20 * MM);
        request.track_grid_nm = Some([10_000; 2]);
        for index in 0..8 {
            let name = format!("N{index}");
            let at = [8 * MM + shift + index * 400_000, 5 * MM];
            let start = pad(&mut request, &name, &name, at, [100_000, 400_000]);
            let end = terminal((3 + index * 2) * MM, 15 * MM, F);
            let mut net = net(&name, Pass::Other, vec![start, end]);
            net.width_nm = 150_000;
            net.clearance_nm = 200_000;
            request.nets.push(net);
        }
        complete(&request);
        request.track_grid_nm = None;
        let coarse = routed(&request).unresolved.len();
        assert_eq!(coarse > 0, shift != 0, "shift {shift}: {coarse} open");
    }
}

#[test]
fn ar_dp_10_a_pair_with_a_small_step_at_a_pad_can_have_a_bump() {
    let mut request = one_layer(20 * MM, 20 * MM);
    let heights = [
        ("P", [10_000_000, 10_200_000]),
        ("N", [10_500_000, 10_700_000]),
    ];
    for (name, heights) in heights {
        let ends = [3 * MM, 15 * MM].into_iter().zip(heights).enumerate();
        let ends = ends
            .map(|(end, (x, y))| {
                let id = format!("{name}{end}");
                pad(&mut request, &id, name, [x, y], [600_000, 125_000])
            })
            .collect();
        request.nets.push(net(name, Pass::Fast, ends));
    }
    // It leaves no room for a larger step.
    wall(
        &mut request,
        [4_500_000, 5 * MM],
        &[[9_700_000, 10_950_000]],
    );
    request.differential_pairs.push(DifferentialPair {
        id: "D".into(),
        positive_net: "P".into(),
        negative_net: "N".into(),
        gap_nm: 200_000,
        min_length_nm: Some(12_300_000),
        ..DifferentialPair::default()
    });
    let reply = complete(&request);
    let pair = &reply.differential_pairs[0];
    assert_eq!((pair.status, pair.reason), (PairStatus::Routed, None));
    assert!(pair.positive_length_nm.unwrap() >= 12_300_000.0);
}

#[test]
fn ar_rt_1_a_pair_without_a_pass_is_laid_before_the_fast_nets() {
    for negotiate in [false, true] {
        let mut request = one_layer(20 * MM, 20 * MM);
        request.negotiate = negotiate;
        let across = [("P", 10_000_000), ("N", 10_500_000)];
        for (name, y) in across {
            let ends = [3 * MM, 15 * MM].map(|x| {
                let id = format!("{name}{x}");
                pad(&mut request, &id, name, [x, y], [600_000, 125_000])
            });
            request.nets.push(net(name, Pass::Other, ends.to_vec()));
        }
        let ends = [5 * MM, 15 * MM].map(|y| terminal(9 * MM, y, F));
        request.nets.push(net("fast", Pass::Fast, ends.to_vec()));
        request.differential_pairs.push(DifferentialPair {
            id: "D".into(),
            positive_net: "P".into(),
            negative_net: "N".into(),
            gap_nm: 200_000,
            ..DifferentialPair::default()
        });
        let reply = complete(&request);
        assert_eq!(reply.differential_pairs[0].status, PairStatus::Routed);
    }
}
