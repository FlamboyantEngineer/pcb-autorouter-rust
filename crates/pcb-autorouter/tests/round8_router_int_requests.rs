//! Contacts in stacked pads, and what the refusal of a request says.

use pcb_autorouter::{
    Drill, Error, LengthMatch, Net, Obstacle, Pass, Point, Request, Terminal, route,
};

const MM: i64 = 1_000_000;

fn square([x, y]: Point, half: i64) -> Vec<Point> {
    vec![
        [x - half, y - half],
        [x + half, y - half],
        [x + half, y + half],
        [x - half, y + half],
    ]
}

fn board() -> Request {
    let mut request = Request::new(square([10 * MM, 10 * MM], 10 * MM), vec!["F".into()]);
    let end = |x: i64, pad: Option<&str>| {
        vec![Terminal {
            x_nm: x,
            y_nm: 5 * MM,
            layers: vec!["F".into()],
            pad_id: pad.map(str::to_owned),
            ..Terminal::default()
        }]
    };
    request.nets.push(Net {
        name: "A".into(),
        pass: Pass::Other,
        width_nm: 100_000,
        clearance_nm: 100_000,
        via_diameter_nm: 500_000,
        via_drill_nm: 200_000,
        groups: vec![end(5_050_000, Some("P1")), end(9 * MM, None)],
        ..Net::default()
    });
    request
}

fn pad(id: &str, half: i64) -> Obstacle {
    let polygon = square([5_050_000, 5 * MM], half);
    Obstacle {
        layer: "F".into(),
        net: "A".into(),
        pad_id: Some(id.into()),
        pad_contact: Some(polygon.clone()),
        polygon,
        ..Obstacle::default()
    }
}

/// AR-GEO-10
#[test]
fn a_track_can_end_where_two_pads_of_its_net_lie_on_each_other() {
    let mut request = board();
    request.obstacles.push(pad("P1", 40_000));
    assert_eq!(route(&request).unwrap().unresolved, []);
    request.obstacles.push(pad("P2", 45_000));
    assert_eq!(route(&request).unwrap().unresolved, []);
}

/// AR-REQ-9
#[test]
fn a_refused_request_names_the_item() {
    let refused = |change: fn(&mut Request)| {
        let mut request = board();
        request.obstacles.push(pad("P1", 40_000));
        change(&mut request);
        let Err(Error::Invalid(invalid)) = route(&request) else {
            panic!("the request is accepted")
        };
        assert_eq!(request.validate(), Err(invalid.clone()));
        invalid.message
    };
    let reason = refused(|request| request.obstacles[0].clearance_nm = -1);
    assert!(reason.contains("pad \"P1\" of net \"A\""), "{reason}");
    let reason = refused(|request| request.obstacles[0].polygon.truncate(2));
    assert!(reason.contains("obstacle 0"), "{reason}");
    let reason = refused(|request| request.via_in_pad_approved = vec!["P7".to_owned()]);
    assert!(reason.contains("\"P7\""), "{reason}");
    let reason = refused(|request| {
        request.drills.push(Drill {
            net: "A".into(),
            item_id: Some("via:3".into()),
            ..Drill::default()
        });
    });
    assert!(
        reason.contains("drill 0, item \"via:3\" of net \"A\""),
        "{reason}"
    );
    let reason = refused(|request| {
        request.length_matches.push(LengthMatch {
            nets: vec!["A".into(), "B".into()],
            ..LengthMatch::default()
        });
    });
    assert!(reason.contains("\"A\", \"B\""), "{reason}");
}
