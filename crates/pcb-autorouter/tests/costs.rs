//! What a route costs is for the host to say.

mod round8_router_search_support;

use pcb_autorouter::{Backend, Costs, Error, Pass, Request, RequestPart, Terminal, route};
use round8_router_search_support::{B, F, MM, board, complete, net, obstacle, rect, terminal};

/// Two pads on the top with a wall between them that reaches this far to both sides.
fn wall(half: i64) -> Request {
    let mut request = board(40 * MM, 40 * MM, 2);
    let wall = rect(19 * MM, 20 * MM - half, 21 * MM, 20 * MM + half);
    request.obstacles.push(obstacle("W", F, wall));
    for (name, y) in [("A", 20), ("Z", 36)] {
        let ends = [10, 30].map(|x| terminal(x * MM, y * MM, F));
        request.nets.push(net(name, Pass::Other, ends.into()));
    }
    request
}

#[test]
fn ar_rt_6_a_dear_via_is_worth_a_detour() {
    for (negotiate, half) in [(false, 4 * MM), (true, 12 * MM)] {
        let mut request = wall(half);
        request.optimize = true;
        request.negotiate = negotiate;
        assert_eq!(complete(&request).vias.len(), 2);
        request.costs.via = 200_000;
        assert_eq!(complete(&request).vias, []);
    }
}

#[test]
fn ar_rt_6_tracks_keep_off_a_dear_layer() {
    let mut request = board(40 * MM, 20 * MM, 2);
    request.optimize = true;
    let ends = [[5, 5], [35, 12]].map(|[x, y]| Terminal {
        layers: vec![F.to_owned(), B.to_owned()],
        ..terminal(x * MM, y * MM, F)
    });
    for (name, shift) in [("A", 0), ("Z", 2 * MM)] {
        let ends = ends.clone().map(|end| Terminal {
            y_nm: end.y_nm + shift,
            ..end
        });
        request.nets.push(net(name, Pass::Other, ends.into()));
    }
    for negotiate in [false, true] {
        for (dear, free) in [(F, B), (B, F)] {
            request.negotiate = negotiate;
            request.costs = Costs::default();
            request.costs.layers.insert(dear.to_owned(), 1_000);
            let mut reply = complete(&request);
            reply.apply_quality_routes();
            assert!(reply.tracks.iter().all(|track| track.layer == free));
        }
    }
}

#[test]
fn ar_req_11_costs_have_limits_and_defaults() {
    let mut request = wall(MM);
    let mut old = serde_json::to_value(&request).unwrap();
    old.as_object_mut().unwrap().remove("costs");
    assert_eq!(serde_json::from_value::<Request>(old).unwrap(), request);
    let some: Costs = serde_json::from_str(r#"{"via": 1}"#).unwrap();
    assert_eq!((some.via, some.turn), (1, Costs::default().turn));

    let message = |request: &Request| match route(request) {
        Err(Error::Invalid(invalid)) => {
            assert_eq!(invalid.part, RequestPart::Costs);
            invalid.message
        }
        other => panic!("{other:?}"),
    };
    request.costs.layers.insert("X.Cu".to_owned(), 1);
    assert!(message(&request).contains("X.Cu"));
    request.costs = Costs::default();
    request.costs.via = 1_000_001;
    assert!(message(&request).contains("1000000"));
    request.costs.via = 1;
    request.backend = Backend::Gpu;
    assert!(message(&request).contains("GPU"));
}
