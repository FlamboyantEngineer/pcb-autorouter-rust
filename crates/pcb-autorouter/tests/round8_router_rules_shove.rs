//! Existing copper that makes room.

use pcb_autorouter::{
    Backend, Error, Failure, LengthMatch, MovementGeometry, MovementItem, MovementPosition,
    MovementScope, Net, Obstacle, Pass, Point, Polygon, Reply, Request, StraightTrack, Terminal,
    route,
};

const MM: i64 = 1_000_000;

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn wall(polygon: Polygon) -> Obstacle {
    Obstacle {
        layer: "F".into(),
        net: "GND".into(),
        polygon,
        ..Obstacle::default()
    }
}

/// Four existing tracks: straight, a short one up at 45 degrees, straight, and up again.
fn existing(chamfer: i64) -> Vec<[Point; 2]> {
    let y = 5 * MM + chamfer;
    let corners = [
        [MM, 5 * MM],
        [4 * MM, 5 * MM],
        [4 * MM + chamfer, y],
        [14 * MM, y],
        [16 * MM, y + 2 * MM],
    ];
    corners.windows(2).map(|ends| [ends[0], ends[1]]).collect()
}

/// A net above the long existing track, under a wall that leaves `need` too little room.
fn board(chamfer: i64, need: i64, travel: i64) -> Request {
    let mut request = Request::new(rect(0, 0, 20 * MM, 10 * MM), vec!["F".into()]);
    request.backend = Backend::Cpu;
    let width_nm = 100_000;
    let mut items = Vec::new();
    for (index, [start, end]) in existing(chamfer).into_iter().enumerate() {
        let id = format!("track{index}");
        request.obstacles.push(Obstacle {
            item_id: Some(id.clone()),
            net: "OLD".into(),
            clearance_nm: 100_000,
            straight_track: Some(StraightTrack {
                start,
                end,
                width_nm,
            }),
            ..wall(rect(
                start[0] - 50_000,
                start[1] - 50_000,
                end[0] + 50_000,
                end[1] + 50_000,
            ))
        });
        items.push(MovementItem {
            fingerprint: id.clone(),
            id,
            net: "OLD".into(),
            geometry: MovementGeometry::Track {
                layer: "F".into(),
                start,
                end,
                width_nm,
            },
        });
    }
    request.movement = Some(MovementScope {
        version: 1,
        region: [0, 0, 20 * MM, 10 * MM],
        max_displacement_nm: travel,
        items,
    });
    let y = 5 * MM + chamfer;
    let low = y + 499_000 - need;
    request.obstacles.extend([
        wall(rect(6 * MM, low, 12 * MM, 10 * MM)),
        wall(rect(-MM, 0, 700_000, 10 * MM)),
        wall(rect(16_300_000, 0, 21 * MM, 10 * MM)),
    ]);
    let end = |x| {
        vec![Terminal {
            x_nm: x,
            y_nm: y + 900_000,
            layers: vec!["F".into()],
            ..Terminal::default()
        }]
    };
    request.nets.push(Net {
        name: "NEW".into(),
        width_nm,
        clearance_nm: 100_000,
        via_diameter_nm: 600_000,
        via_drill_nm: 300_000,
        groups: vec![end(5 * MM), end(13 * MM)],
        ..Net::default()
    });
    request
}

fn after(reply: &Reply, chamfer: i64) -> Vec<[Point; 2]> {
    let mut tracks = existing(chamfer);
    for edit in &reply.moves {
        let index: usize = edit.id.trim_start_matches("track").parse().unwrap();
        let MovementPosition::Track { start, end } = edit.after else {
            panic!("{edit:?}")
        };
        tracks[index] = [start, end];
    }
    tracks
}

fn directions(tracks: &[[Point; 2]]) -> Vec<Point> {
    tracks
        .iter()
        .map(|[a, b]| [(b[0] - a[0]).signum(), (b[1] - a[1]).signum()])
        .collect()
}

#[test]
fn shifted_copper_keeps_its_directions_and_joints() {
    let mut shifted = 0;
    for chamfer in [200_000, 300_000, 500_000, MM] {
        for need in [100_000, 200_000, 400_000, 600_000, 800_000] {
            for travel in [500_000, 1_500_000] {
                let reply = route(&board(chamfer, need, travel)).unwrap();
                let tracks = after(&reply, chamfer);
                let case = format!("chamfer {chamfer}, need {need}, travel {travel}: {tracks:?}");
                assert_eq!(
                    directions(&tracks),
                    directions(&existing(chamfer)),
                    "{case}"
                );
                assert!(
                    tracks.windows(2).all(|pair| pair[0][1] == pair[1][0]),
                    "{case}"
                );
                if !reply.moves.is_empty() {
                    assert_eq!(reply.unresolved, [], "{case}");
                    shifted += 1;
                }
            }
        }
    }
    assert!(shifted > 10, "{shifted}");
}

#[test]
fn copper_goes_back_when_the_net_that_needed_room_is_taken_out() {
    let mut request = board(MM, 400_000, 1_500_000);
    let reply = route(&request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_ne!(reply.moves, []);
    request.length_matches = vec![LengthMatch {
        nets: vec!["NEW".into()],
        max_length_nm: Some(MM),
        ..LengthMatch::default()
    }];
    let reply = route(&request).unwrap();
    assert_eq!(reply.unresolved[0].failure, Failure::LengthMatch);
    assert_eq!(reply.tracks, []);
    assert_eq!(reply.moves, []);
}

/// Of three nets that each needed room, the second one is still there in the end.
#[test]
fn the_copper_of_each_net_goes_back_when_it_can() {
    let mut request = Request::new(rect(0, 0, 20 * MM, 30 * MM), vec!["F".into()]);
    request.backend = Backend::Cpu;
    let mut items = Vec::new();
    for row in 0..3 {
        // No way around through the next row.
        let border = wall(rect(-MM, row * 10 * MM - 300_000, 21 * MM, row * 10 * MM));
        request.obstacles.push(border);
        let up = |[x, y]: Point| [x, y + row * 10 * MM];
        let part = board(MM, 400_000, 1_500_000);
        for mut item in part.obstacles {
            item.polygon = item.polygon.into_iter().map(up).collect();
            if let Some(track) = &mut item.straight_track {
                [track.start, track.end] = [up(track.start), up(track.end)];
                item.net = format!("OLD{row}");
                item.item_id = item.item_id.map(|id| format!("{row}{id}"));
            }
            request.obstacles.push(item);
        }
        for mut item in part.movement.unwrap().items {
            item.id = format!("{row}{}", item.id);
            item.fingerprint.clone_from(&item.id);
            item.net = format!("OLD{row}");
            if let MovementGeometry::Track { start, end, .. } = &mut item.geometry {
                [*start, *end] = [up(*start), up(*end)];
            }
            items.push(item);
        }
        let mut net = part.nets[0].clone();
        net.name = format!("NEW{row}");
        for end in net.groups.iter_mut().flatten() {
            end.y_nm += row * 10 * MM;
        }
        request.nets.push(net);
    }
    request.movement = Some(MovementScope {
        version: 1,
        region: [0, 0, 20 * MM, 30 * MM],
        max_displacement_nm: 1_500_000,
        items,
    });
    let rows = |reply: &Reply| {
        let rows = reply.moves.iter().map(|edit| edit.id[..1].to_owned());
        rows.collect::<std::collections::BTreeSet<_>>()
    };
    let reply = route(&request).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_eq!(rows(&reply), ["0", "1", "2"].map(str::to_owned).into());
    for name in ["NEW0", "NEW2"] {
        request.length_matches.push(LengthMatch {
            nets: vec![name.into()],
            max_length_nm: Some(MM),
            ..LengthMatch::default()
        });
    }
    let reply = route(&request).unwrap();
    assert_eq!(reply.unresolved.len(), 2);
    assert_eq!(rows(&reply), ["1".to_owned()].into());
}

/// The least distance between two segments, taken along both in small steps.
fn distance(a: [Point; 2], b: [Point; 2]) -> f64 {
    let along = |[from, to]: [Point; 2]| {
        (0..=200).map(move |step| {
            let part = f64::from(step) / 200.0;
            [0, 1].map(|axis| from[axis] as f64 + (to[axis] - from[axis]) as f64 * part)
        })
    };
    along(a)
        .flat_map(|p| along(b).map(move |q| (p[0] - q[0]).hypot(p[1] - q[1])))
        .fold(f64::INFINITY, f64::min)
}

/// AR-RT-14: a net that is laid together with others sees shifted copper where it is by then.
#[test]
fn nets_laid_at_once_keep_away_from_copper_that_was_shifted_before() {
    let mut request = board(MM, 100_000, 250_000);
    let corners =
        [[10, 10], [20, 20], [30, 20], [40, 20], [50, 30]].map(|p| p.map(|n| n * 100_000));
    let scope = request.movement.as_mut().unwrap();
    scope.region = [0, 0, 6 * MM, 6 * MM];
    let first = scope.items[0].clone();
    scope.items.clear();
    let pattern = request.obstacles[0].clone();
    request.obstacles.clear();
    request.outline = rect(0, 0, 6 * MM, 6 * MM);
    for (index, ends) in corners.windows(2).enumerate() {
        let (start, end) = (ends[0], ends[1]);
        let id = format!("track{index}");
        request.obstacles.push(Obstacle {
            item_id: Some(id.clone()),
            clearance_nm: 40_000,
            polygon: rect(
                start[0] - 50_000,
                start[1] - 50_000,
                end[0] + 50_000,
                end[1] + 50_000,
            ),
            straight_track: Some(StraightTrack {
                start,
                end,
                width_nm: 100_000,
            }),
            ..pattern.clone()
        });
        let geometry = MovementGeometry::Track {
            layer: "F".into(),
            start,
            end,
            width_nm: 100_000,
        };
        scope.items.push(MovementItem {
            fingerprint: id.clone(),
            id,
            geometry,
            ..first.clone()
        });
    }
    let sample = request.nets.remove(0);
    for (name, pass, ends) in [
        ("SUPPLY", Pass::Power, [[22, 21], [38, 21]]),
        ("A", Pass::Other, [[22, 18], [38, 18]]),
        ("B", Pass::Other, [[10, 45], [20, 45]]),
    ] {
        let end = |[x, y]: Point| Terminal {
            x_nm: x * 100_000,
            y_nm: y * 100_000,
            ..sample.groups[0][0].clone()
        };
        request.nets.push(Net {
            name: name.into(),
            pass,
            clearance_nm: 40_000,
            groups: ends.map(|at| vec![end(at)]).to_vec(),
            ..sample.clone()
        });
    }
    for negotiate in [false, true] {
        request.negotiate = negotiate;
        let reply = route(&request).unwrap();
        let mut old: Vec<[Point; 2]> = corners.windows(2).map(|p| [p[0], p[1]]).collect();
        for edit in &reply.moves {
            let index: usize = edit.id.trim_start_matches("track").parse().unwrap();
            let MovementPosition::Track { start, end } = edit.after else {
                panic!("{edit:?}")
            };
            old[index] = [start, end];
        }
        for track in &reply.tracks {
            for &there in &old {
                let gap = distance([track.start, track.end], there);
                assert!(
                    gap >= 139_999.0,
                    "negotiate {negotiate}: {track:?} beside {there:?}"
                );
            }
        }
        assert!(reply.tracks.iter().any(|track| track.net == "B"));
    }
}

#[test]
fn ar_req_12_a_movement_needs_no_fingerprint_and_no_version() {
    let request = board(MM, 400_000, 1_500_000);
    let mut value = serde_json::to_value(&request).unwrap();
    let scope = value["movement"].as_object_mut().unwrap();
    scope.remove("version");
    for item in scope["items"].as_array_mut().unwrap() {
        item.as_object_mut().unwrap().remove("fingerprint");
    }
    let reply = route(&serde_json::from_value(value).unwrap()).unwrap();
    assert_eq!(reply.unresolved, []);
    assert_ne!(reply.moves, []);
    let json = serde_json::to_value(&reply).unwrap();
    assert!(json["moves"][0].get("fingerprint").is_none());
}

#[test]
fn ar_req_9_a_wrong_movement_item_says_what_is_wrong() {
    let message = |change: fn(&mut Request)| {
        let mut request = board(MM, 400_000, 1_500_000);
        change(&mut request);
        let Err(Error::Invalid(invalid)) = route(&request) else {
            panic!("not refused");
        };
        invalid.message
    };
    let straight = message(|request| {
        for item in &mut request.obstacles {
            item.straight_track = None;
        }
    });
    assert!(straight.contains("track0") && straight.contains("straight_track"));
    let net = message(|request| {
        for item in &mut request.obstacles {
            item.net = "ELSE".into();
        }
    });
    assert!(net.contains("another net"), "{net}");
    let missing = message(|request| {
        for item in &mut request.obstacles {
            item.item_id = None;
        }
    });
    assert!(missing.contains("item_id"), "{missing}");
    let region = message(|request| {
        request.movement.as_mut().unwrap().region = [0, 0, 1, 1];
    });
    assert!(region.contains("region"), "{region}");
}
