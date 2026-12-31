//! Coupling between the tracks of `ecad-model` boards: the stack-up and planes that the router takes from a board
//! (`specs/EM-AWARE.md`, `specs/BOARD.md`).
#![cfg(feature = "board")]

pub mod board_fixture;
mod demo;
mod electrical_fixture;

use board_fixture::{pad, track};

use ecad_model::Point;
use ecad_model::board::{Board, Net, Pad};
use ecad_model::geometry::{Contour, Polygon, Size, mm};
use ecad_model::layer::{StackEntry, StackMaterial};
use electrical_fixture::{feedback, switch};
use pcb_autorouter::board::{
    BoardOptions, NetSelect, Pairs, Plan, Pour, add_pours, electrical_report, fill_pours,
    route_board,
};
use pcb_autorouter::{
    Backend, Electrical, ElectricalFallback, ElectricalMode, ElectricalOptions, Error, Request,
    RequestPart, Shielding, route,
};

/// A switching node on top, a net to lay beside it, and ground on the two inner layers.
fn board() -> Board {
    let pad_at = |x| Pad {
        size: Size::new(mm(0.4), mm(0.2)),
        ..pad(1, x, 10.4)
    };
    let foil = |layer| StackEntry {
        layer: Some(layer),
        material: StackMaterial::Copper,
        thickness: 35_000,
        ..StackEntry::default()
    };
    let space = |thickness| StackEntry {
        material: StackMaterial::Dielectric,
        thickness,
        dielectric_constant: Some(4.3),
        ..StackEntry::default()
    };
    let mut board = Board {
        copper_layer_count: 4,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(60.0, 20.0))],
        nets: ["SW", "FB", "GND"].map(Net::new).into(),
        pads: vec![pad_at(8.0), pad_at(52.0)],
        tracks: vec![track(0, [10.0, 10.0], [50.0, 10.0])],
        ..Board::default()
    };
    let [first, second, third, last] = board.copper_layers()[..] else {
        panic!("four layers");
    };
    board.stackup = vec![
        foil(first),
        space(200_000),
        foil(second),
        space(1_065_000),
        foil(third),
        space(200_000),
        foil(last),
    ];
    let ground = [second, third].map(|layer| Pour::plane(layer, 2));
    add_pours(&mut board, &ground, &options()).unwrap();
    board
}

fn options() -> BoardOptions {
    BoardOptions {
        nets: NetSelect::prefix("FB"),
        electrical: Some(Electrical {
            options: ElectricalOptions {
                mode: ElectricalMode::On,
                ..ElectricalOptions::default()
            },
            nets: [
                ("SW".to_owned(), switch()),
                ("FB".to_owned(), feedback(None)),
            ]
            .into(),
            ..Electrical::default()
        }),
        ..BoardOptions::default()
    }
}

/// AR-EM-7: heights, permittivity and fills come from the board, and supplies are told apart.
#[test]
fn the_plan_has_the_stack_up_and_the_fills_of_the_board() {
    let mut board = board();
    fill_pours(&mut board, &options()).unwrap();
    let plan = Plan::new(&board, &options()).unwrap();
    let own = plan.request.electrical.unwrap();
    let stack = own.stack.unwrap();
    assert!(!stack.assumed);
    assert_eq!(stack.copper_nm, [35_000; 4]);
    let heights: Vec<i64> = stack
        .dielectrics
        .iter()
        .map(|space| space.height_nm)
        .collect();
    assert_eq!(heights, [200_000, 1_065_000, 200_000]);
    assert!((stack.dielectrics[0].permittivity.unwrap() - 4.3).abs() < 1e-9);
    let layers: Vec<&str> = stack
        .planes
        .iter()
        .map(|plane| plane.layer.as_str())
        .collect();
    assert_eq!(
        layers,
        [
            plan.request.layers[1].as_str(),
            plan.request.layers[2].as_str()
        ]
    );
    assert!(
        stack
            .planes
            .iter()
            .all(|plane| plane.net == "GND" && !plane.areas.is_empty())
    );
    assert!(own.supplies.contains("GND") && own.supplies.len() == 1);

    // Without a build of its own the board gets an ordinary one, and no volt rests on that.
    board.stackup.clear();
    let report = electrical_report(&board, &options()).unwrap().unwrap();
    assert!(report.assumed_stack);
}

/// AR-BRD-56: a ground fill with the same boundary as its zone is fixed copper.
#[test]
fn fixed_ground_copper_shields_between_layers() {
    let mut board = board();
    let inner = board.copper_layers()[2];
    board.tracks.push(ecad_model::board::Track {
        layer: inner,
        ..track(1, [10.0, 10.0], [50.0, 10.0])
    });
    let ground = &mut board.zones[0];
    ground.fill = vec![Polygon::simple(ground.outline.clone())];
    let report = electrical_report(&board, &options()).unwrap().unwrap();
    assert_eq!((report.shielded_pairs, report.pairs), (1, 0));
}

/// AR-EM-12: the members of a finished pair no longer have a routing job.
#[test]
fn board_reports_exempt_both_listed_and_inferred_pairs() {
    let mut board = board();
    board.tracks.push(track(1, [10.0, 10.4], [50.0, 10.4]));
    board.nets[0] = Net::new("DATA_P");
    board.nets[1] = Net::new("DATA_N");
    let mut options = options();
    options.electrical.as_mut().unwrap().nets = [
        ("DATA_P".to_owned(), switch()),
        ("DATA_N".to_owned(), feedback(None)),
    ]
    .into();
    for listed in [false, true] {
        if listed {
            board.diff_pairs = ecad_model::length::infer_diff_pairs(&board);
            assert_eq!(board.diff_pairs.len(), 1);
        }
        for (mode, count) in [
            (Pairs::Coupled { gap: None }, 0),
            (Pairs::Skip, 0),
            (Pairs::Single, 1),
        ] {
            options.pairs = mode;
            let report = electrical_report(&board, &options).unwrap().unwrap();
            assert_eq!(report.pairs, count, "{listed} {mode:?}");
        }
    }
}

/// AR-EM-13, AR-EM-15, AR-EM-17.
#[test]
fn a_routed_board_has_a_report_to_compare_with_one_without_the_mode() {
    let reports = [ElectricalMode::Off, ElectricalMode::On].map(|mode| {
        let mut options = options();
        options.electrical.as_mut().unwrap().options.mode = mode;
        let mut board = board();
        let routed = route_board(&mut board, &options).unwrap();
        assert_eq!(routed.open, []);
        assert_eq!(routed.electrical.is_some(), mode == ElectricalMode::On);
        let report = electrical_report(&board, &options).unwrap().unwrap();
        if let Some(own) = routed.electrical {
            assert!(own.active && own.work.windows > 0);
            assert_eq!(own.worst, report.worst);
        }
        report
    });
    let [off, on] = reports;
    let worst = &off.worst[0];
    assert_eq!(
        (worst.aggressor.as_str(), worst.victim.as_str()),
        ("SW", "FB")
    );
    assert!(worst.quantitative && worst.near_end_v.is_some());
    assert_eq!(worst.shielding, Shielding::None);
    assert!(on.total_risk < 0.2 * off.total_risk, "{on:#?} {off:#?}");
    assert_eq!(
        electrical_report(&board(), &BoardOptions::default()).unwrap(),
        None
    );
}

/// AR-EM-4: a whole made-up board with the mode on is as complete as without.
#[test]
fn the_demo_board_stays_complete_with_electrical_data() {
    let board = demo::board();
    let mut options = demo::options();
    let open = |options: &BoardOptions| {
        let plan = Plan::new(&board, options).unwrap();
        let reply = route(&plan.request).unwrap();
        (reply.unresolved.len(), reply.electrical)
    };
    let (before, none) = open(&options);
    assert_eq!(none, None);
    let nets = board.nets.iter().enumerate().map(|(index, net)| {
        let own = if index % 2 == 0 {
            switch()
        } else {
            feedback(None)
        };
        (net.name.clone(), own)
    });
    let usual = self::options();
    options.electrical = Some(Electrical {
        nets: nets.collect(),
        ..usual.electrical.unwrap()
    });
    let (after, report) = open(&options);
    assert!(after <= before, "{after} {before}");
    assert!(report.unwrap().pairs > 0);
}

/// AR-EM-4: names that the board lacks are counted, and a value that cannot be is refused before any work.
#[test]
fn names_of_other_boards_are_counted_and_impossible_values_refused() {
    let mut unknown = options();
    let nets = &mut unknown.electrical.as_mut().unwrap().nets;
    nets.clear();
    nets.insert("OTHER".to_owned(), switch());
    let mut own = board();
    let report = route_board(&mut own, &unknown).unwrap().electrical.unwrap();
    assert_eq!(report.fallback, Some(ElectricalFallback::NoKnownNet));
    assert_eq!(report.coverage.elsewhere, 1);
    let nets = &mut unknown.electrical.as_mut().unwrap().nets;
    nets.get_mut("OTHER").unwrap().aggressor.rise_time_s = Some(-1.0);
    let Err(Error::Invalid(invalid)) = route_board(&mut own, &unknown) else {
        panic!("a negative time was taken");
    };
    assert_eq!(invalid.part, RequestPart::Electrical);
}

/// AR-EM-14: the GPU has no prices for coupling, so the job says that it runs on the CPU.
#[test]
fn a_job_for_the_gpu_runs_on_the_cpu_when_coupling_counts() {
    let mut request: Request = Plan::new(&board(), &options()).unwrap().request;
    request.backend = Backend::Gpu;
    let reply = route(&request).unwrap();
    assert_eq!(reply.backend, Backend::Cpu);
    assert!(reply.metrics.selection_reason.contains("coupling"));
    assert!(reply.metrics.adapter.is_none());
}

/// AR-EM-15: a host that merges changes gets the same report.
#[cfg(feature = "edit")]
#[test]
fn a_router_of_changes_reports_the_coupling_too() {
    let snapshot = ecad_edit::Snapshot::new(
        board(),
        ecad_edit::BoardIds::default(),
        ecad_edit::Rules::default(),
    );
    let mut router = pcb_autorouter::board::Autoroute::new(options());
    let changes = router.route(&snapshot).unwrap();
    assert_ne!(changes, []);
    let routed = router.routed.unwrap();
    let report = electrical_report(&routed, &options()).unwrap().unwrap();
    assert_eq!(router.electrical.unwrap().worst, report.worst);
}
