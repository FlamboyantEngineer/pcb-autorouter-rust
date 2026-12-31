//! Without electrical data the replies are those of the router before it knew any (AR-EM-4, AR-EM-17).
#![cfg(feature = "board")]

mod demo;
mod round8_router_search_support;

use std::collections::BTreeMap;

use ecad_model::electrical::{Aggressor, NetElectrical};
use pcb_autorouter::board::Plan;
use pcb_autorouter::{Electrical, ElectricalFallback, ElectricalMode, Reply, Request, route};
use round8_router_search_support::{bus, pair, random, two_gaps};

/// The reply as JSON without what depends on the clock.
fn text(reply: &Reply) -> String {
    fn still(value: &mut serde_json::Value) {
        match value {
            serde_json::Value::Object(fields) => {
                fields.retain(|name, _| {
                    let timed = name.ends_with("_us") || name.ends_with("_ms");
                    !timed && !name.starts_with("slowest_")
                });
                fields.values_mut().for_each(still);
            }
            serde_json::Value::Array(items) => items.iter_mut().for_each(still),
            _ => {}
        }
    }
    let mut value = serde_json::to_value(reply).unwrap();
    still(&mut value);
    value.to_string()
}

/// FNV-1a.
fn digest(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    })
}

fn boards() -> Vec<(String, Request)> {
    let mut boards: Vec<(String, Request)> = (0..24)
        .map(|seed| {
            let mut request = random(seed, 16, 10);
            request.negotiate = seed % 2 == 1;
            request.optimize = seed % 3 == 0;
            (format!("random {seed}"), request)
        })
        .collect();
    boards.push(("bus".to_owned(), bus(5, 2)));
    boards.push(("pair".to_owned(), pair()));
    boards.push(("two gaps".to_owned(), two_gaps()));
    let plan = Plan::new(&demo::board(), &demo::options()).unwrap();
    boards.push(("demo".to_owned(), plan.request));
    boards
}

/// What the router said to these boards before it knew electrical data.
const BEFORE: [(&str, u64); 28] = [
    ("random 0", 0xf719_7977_091b_fb8b),
    ("random 1", 0xf706_dc01_f157_4fc6),
    ("random 2", 0x0af1_7ad4_62ce_7680),
    ("random 3", 0x5835_deb6_8552_c20b),
    ("random 4", 0x0976_730a_0de1_f537),
    ("random 5", 0x4787_3c43_36a6_10b2),
    ("random 6", 0x8ac7_3f5e_d267_7cbf),
    ("random 7", 0xd1ae_0278_b7a5_07b1),
    ("random 8", 0x46c5_549f_f7e7_1b27),
    ("random 9", 0x505d_9d35_dda0_5d8b),
    ("random 10", 0x3fad_1f71_7a77_8ec2),
    ("random 11", 0xb3d5_9243_df80_f1dd),
    ("random 12", 0x3200_a44d_88ec_9776),
    ("random 13", 0x8f0d_48c2_47e9_558a),
    ("random 14", 0xe720_232e_2d2b_d75e),
    ("random 15", 0xcf00_97e6_6f9e_b89b),
    ("random 16", 0x485b_23e7_6999_34fb),
    ("random 17", 0x8423_1d4b_3ccd_eaa5),
    ("random 18", 0x50b6_766a_599e_ebec),
    ("random 19", 0x11a8_b32f_63b9_894a),
    ("random 20", 0xed99_3fd3_81b1_7069),
    ("random 21", 0xf79b_6496_332b_12fd),
    ("random 22", 0x78d1_c3f3_d716_912f),
    ("random 23", 0x01f5_7e7b_ed09_41d1),
    ("bus", 0x3f0b_49c5_404d_c640),
    ("pair", 0xc4c8_fc0d_b9c7_7c6e),
    ("two gaps", 0x993d_cc70_188e_a085),
    ("demo", 0xbc0e_0eea_bb55_6f4b),
];

#[test]
fn replies_without_electrical_data_are_those_from_before() {
    let boards = boards();
    assert_eq!(boards.len(), BEFORE.len());
    for ((name, mut request), (known, before)) in boards.into_iter().zip(BEFORE) {
        assert_eq!(name, known);
        let absent = text(&route(&request).unwrap());
        assert_eq!(digest(&absent), before, "{name} without the field");

        // The same with a value, and the mode off as it is by default.
        let net = NetElectrical {
            aggressor: Aggressor {
                voltage_swing_v: Some(3.3),
                rise_time_s: Some(1e-9),
                ..Aggressor::default()
            },
            ..NetElectrical::default()
        };
        let first = request.nets[0].name.clone();
        request.electrical = Some(Electrical {
            nets: [(first, net.clone())].into(),
            ..Electrical::default()
        });
        assert_eq!(
            text(&route(&request).unwrap()),
            absent,
            "{name} with the mode off"
        );

        // The mode on, and nothing to go by. Only the report is new.
        for (nets, fallback) in [
            (BTreeMap::new(), ElectricalFallback::NoData),
            (
                BTreeMap::from([("ELSEWHERE".to_owned(), net)]),
                ElectricalFallback::NoKnownNet,
            ),
        ] {
            let electrical = request.electrical.as_mut().unwrap();
            electrical.options.mode = ElectricalMode::On;
            electrical.nets = nets;
            let mut reply = route(&request).unwrap();
            let report = reply.electrical.take().unwrap();
            assert_eq!((report.active, report.fallback), (false, Some(fallback)));
            assert_eq!(text(&reply), absent, "{name} with {fallback:?}");
        }
    }
}
