//! Differential pairs between the pads of real parts.

use pcb_autorouter::{
    Backend, DifferentialPair, DifferentialPairResult, Drill, Net, Obstacle, PairFailure,
    PairStatus, Pass, Point, Polygon, Reply, Request, Terminal, route,
};

const MM: i64 = 1_000_000;

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn board(width: i64, height: i64) -> Request {
    let layers = vec!["F".into(), "B".into()];
    let mut request = Request::new(rect(0, 0, width, height), layers);
    request.backend = Backend::Cpu;
    request.routing_layers.truncate(1);
    request
}

/// A pair of nets with a pad at each of the two points. The pads are `half` wide on each side.
fn pair(request: &mut Request, ends: [[Point; 2]; 2], half: Point, layers: &[&str]) {
    for (name, ends) in ["P", "N"].into_iter().zip(ends) {
        let groups = ends.into_iter().enumerate().map(|(index, [x, y])| {
            let id = format!("{name}{index}");
            let polygon = rect(x - half[0], y - half[1], x + half[0], y + half[1]);
            for layer in layers {
                request.obstacles.push(Obstacle {
                    layer: (*layer).into(),
                    net: name.into(),
                    pad_id: Some(id.clone()),
                    pad_contact: Some(polygon.clone()),
                    polygon: polygon.clone(),
                    ..Obstacle::default()
                });
            }
            vec![Terminal {
                x_nm: x,
                y_nm: y,
                layers: layers.iter().map(|layer| (*layer).into()).collect(),
                pad_id: Some(id),
                ..Terminal::default()
            }]
        });
        let groups = groups.collect();
        request.nets.push(Net {
            name: name.into(),
            pass: Pass::Fast,
            width_nm: 200_000,
            clearance_nm: 150_000,
            via_diameter_nm: 600_000,
            via_drill_nm: 300_000,
            groups,
            ..Net::default()
        });
    }
    request.differential_pairs.push(DifferentialPair {
        id: "D".into(),
        positive_net: "P".into(),
        negative_net: "N".into(),
        gap_nm: 200_000,
        ..DifferentialPair::default()
    });
}

fn result(reply: &Reply) -> &DifferentialPairResult {
    &reply.differential_pairs[0]
}

/// The tracks of a net, and the ways inside its pads from the ends of the copper to the middle.
fn length(reply: &Reply, net: &str, pads: [Point; 2]) -> f64 {
    let distance = |a: Point, b: Point| ((a[0] - b[0]) as f64).hypot((a[1] - b[1]) as f64);
    let tracks: Vec<_> = reply
        .tracks
        .iter()
        .filter(|track| track.net == net)
        .collect();
    let ends = |pad: Point| {
        tracks
            .iter()
            .flat_map(|track| [track.start, track.end])
            .map(|at| distance(at, pad))
            .fold(f64::INFINITY, f64::min)
    };
    tracks
        .iter()
        .map(|track| distance(track.start, track.end))
        .sum::<f64>()
        + ends(pads[0])
        + ends(pads[1])
}

#[test]
fn a_pair_leaves_pads_that_are_off_the_grid() {
    let shifts = [
        [0, 0],
        [50_000, 0],
        [0, 50_000],
        [30_000, 30_000],
        [25_000, 40_000],
        [99_999, 1],
    ];
    for track_grid in [None, Some([50_000, 50_000]), Some([20_000, 50_000])] {
        for [dx, dy] in shifts {
            // The last pads are too thin to have a grid point on them.
            for (half, pitch) in [(140_000, 500_000), (140_000, 650_000), (20_000, 400_000)] {
                if track_grid == Some([20_000, 50_000]) && pitch == 650_000 {
                    continue; // At 45 degrees there is a grid point every 0.1 mm only.
                }
                for upright in [false, true] {
                    let mut request = board(20 * MM, 20 * MM);
                    request.track_grid_nm = track_grid;
                    let turn = |[x, y]: Point| if upright { [y, x] } else { [x, y] };
                    let ends = [0, pitch]
                        .map(|aside| [3, 15].map(|x| turn([x * MM + dx, 5 * MM + dy + aside])));
                    pair(&mut request, ends, turn([400_000, half]), &["F"]);
                    let reply = route(&request).unwrap();
                    let result = result(&reply);
                    let case =
                        format!("{track_grid:?} {dx} {dy} {half} {pitch} {upright}: {result:?}");
                    assert_eq!(result.status, PairStatus::Routed, "{case}");
                    assert_eq!(reply.unresolved, [], "{case}");
                    let lengths = [result.positive_length_nm, result.negative_length_nm];
                    for ((net, pads), reported) in ["P", "N"].into_iter().zip(ends).zip(lengths) {
                        let measured = length(&reply, net, pads);
                        assert!(
                            (measured - reported.unwrap()).abs() < 1.0,
                            "{case} {measured}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn a_plated_pad_hole_is_not_copper_of_the_pair() {
    let ends = [4 * MM, 6 * MM].map(|y| [[3 * MM, y], [16 * MM, y]]);
    for loose in [false, true] {
        let mut request = board(20 * MM, 10 * MM);
        pair(&mut request, ends, [750_000, 750_000], &["F", "B"]);
        for (net, [at, _]) in ["P", "N"].into_iter().zip(ends) {
            request.drills.push(Drill {
                at,
                diameter_nm: 900_000,
                net: net.into(),
                reusable: true,
                land_diameter_nm: None,
                item_id: None,
            });
        }
        if loose {
            request.drills.push(Drill {
                at: [10 * MM, 2 * MM],
                diameter_nm: 300_000,
                net: "P".into(),
                reusable: true,
                land_diameter_nm: None,
                item_id: None,
            });
        }
        let reply = route(&request).unwrap();
        let expected = if loose {
            (
                PairStatus::Unresolved,
                Some(PairFailure::ExistingPairCopper),
            )
        } else {
            (PairStatus::Routed, None)
        };
        assert_eq!((result(&reply).status, result(&reply).reason), expected);
    }
}

#[test]
fn the_length_inside_the_parts_counts_for_a_pair() {
    let ends = [4_800_000, 5_200_000].map(|y| [[3 * MM, y], [16 * MM, y]]);
    let mut request = board(20 * MM, 10 * MM);
    pair(&mut request, ends, [300_000, 100_000], &["F"]);
    request.differential_pairs[0].max_skew_nm = Some(100_000);
    request.nets[0].length_offset_nm = MM;
    let reply = route(&request).unwrap();
    let result = result(&reply);
    assert_eq!(result.status, PairStatus::Routed, "{result:?}");
    assert!(result.skew_nm.unwrap() <= 100_000.0, "{result:?}");
    // The net without a way inside a part has the bump.
    let [positive, negative] =
        [("P", ends[0]), ("N", ends[1])].map(|(net, pads)| length(&reply, net, pads));
    assert!((positive - 13e6).abs() < 1.0, "{positive}");
    assert!(negative > 13.8e6, "{negative}");
    assert!((positive + 1e6 - result.positive_length_nm.unwrap()).abs() < 1.0);
    assert!((negative - result.negative_length_nm.unwrap()).abs() < 1.0);
}

#[test]
fn a_bump_of_a_pair_stays_off_its_own_pads() {
    let half = 750_000;
    let ends = [9 * MM, 11 * MM].map(|y| [[5 * MM, y], [15 * MM, y]]);
    let mut request = board(20 * MM, 20 * MM);
    pair(&mut request, ends, [half, half], &["F"]);
    request.differential_pairs[0].gap_nm = 1_800_000;
    request.differential_pairs[0].min_length_nm = Some(10_500_000);
    let reply = route(&request).unwrap();
    assert_eq!(
        result(&reply).status,
        PairStatus::Routed,
        "{:?}",
        result(&reply)
    );
    let slanted: Vec<_> = reply
        .tracks
        .iter()
        .filter(|track| track.start[1] != track.end[1])
        .collect();
    assert_eq!(slanted.len(), 4, "{slanted:?}");
    // Half the width and the clearance beside the pads.
    let space = half + 100_000 + 150_000;
    for x in slanted
        .iter()
        .flat_map(|track| [track.start[0], track.end[0]])
    {
        assert!((5 * MM + space..=15 * MM - space).contains(&x), "{x}");
    }
}

#[test]
fn a_pair_goes_around_a_wide_obstacle() {
    for half in [300_000, 600_000, 900_000, 1_200_000, 3 * MM] {
        let mut request = board(20 * MM, 20 * MM);
        let ends = [10_000_000, 10_400_000].map(|y| [[2 * MM, y], [18 * MM, y]]);
        pair(&mut request, ends, [100_000, 100_000], &["F"]);
        request.obstacles.push(Obstacle {
            layer: "F".into(),
            net: "GND".into(),
            polygon: rect(9 * MM, 10_200_000 - half, 11 * MM, 10_200_000 + half),
            ..Obstacle::default()
        });
        let reply = route(&request).unwrap();
        assert_eq!(
            result(&reply).status,
            PairStatus::Routed,
            "{half} {:?}",
            result(&reply)
        );
    }
}

#[test]
fn a_pair_joins_pads_that_are_a_little_aside() {
    for aside in (-5..=5).map(|steps| steps * 100_000) {
        let mut request = board(20 * MM, 20 * MM);
        let ends = [10 * MM, 10_500_000].map(|y| [[3 * MM, y], [12 * MM, y + aside]]);
        pair(&mut request, ends, [600_000, 125_000], &["F"]);
        let reply = route(&request).unwrap();
        assert_eq!(
            result(&reply).status,
            PairStatus::Routed,
            "{aside} {:?}",
            result(&reply)
        );
    }
}
