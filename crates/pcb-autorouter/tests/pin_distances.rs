//! Pad selection and distance measurements (`specs/DISTANCES.md`).

use pcb_autorouter::{PinDistance, Terminal};

#[test]
fn ar_dist_1_open_space_needs_one_diagonal_and_one_straight_leg() {
    let from = Terminal {
        x_nm: 2_000_000,
        y_nm: -2_000_000,
        ..Terminal::default()
    };
    let to = Terminal {
        x_nm: -1_000_000,
        y_nm: 2_000_000,
        ..Terminal::default()
    };
    let distance = from.distance_to(&to);
    assert_eq!((distance.dx_nm, distance.dy_nm), (-3_000_000, 4_000_000));
    assert_eq!(distance.manhattan_nm, 7_000_000);
    assert!((distance.straight_nm - 5_000_000.0).abs() < 0.01);
    assert!((distance.octilinear_nm - 5_242_640.687).abs() < 0.01);
    assert_eq!(from.distance_to(&from).manhattan_nm, 0);
    let extremes = PinDistance::between([i64::MIN; 2], [i64::MAX; 2]);
    assert_eq!(extremes.manhattan_nm, 2 * u128::from(u64::MAX));
}

#[cfg(feature = "board")]
mod board {
    use ecad_model::Point;
    use ecad_model::board::{Board, Component, Net, Pad, PinLength, Track, Via};
    use ecad_model::geometry::{Shape, Size, mm};
    use ecad_model::layer::{Layer, LayerSpan};
    use pcb_autorouter::board::{
        BoardOptions, NoConnection, PadDistance, RoutedDistance, closest_pads, pin_distance,
    };

    fn board() -> Board {
        let mut board = Board {
            copper_layer_count: 2,
            thickness: mm(1.6),
            nets: vec![Net::new("signal")],
            ..Board::default()
        };
        for (designator, number, position) in [
            ("U1", "A3", Point::ZERO),
            ("J.1", "2", Point::from_mm(3.0, 4.0)),
        ] {
            board.pads.push(Pad {
                component: Some(board.components.len()),
                number: number.into(),
                position,
                size: Size::new(mm(1.0), mm(1.0)),
                net: Some(0),
                ..Pad::default()
            });
            board.components.push(Component {
                designator: designator.into(),
                ..Component::default()
            });
        }
        board
    }

    #[test]
    fn ar_dist_2_nearest_named_pads_can_belong_to_different_nets() {
        let mut board = board();
        board.nets.push(Net::new("other"));
        board.pads.push(Pad {
            position: Point::from_mm(1.0, 0.0),
            net: Some(1),
            ..board.pads[1].clone()
        });
        let distance = pin_distance(&board, "U1.A3", "J.1.2").unwrap();
        assert_eq!(distance.pads, [0, 2]);
        assert_eq!(distance.routed, RoutedDistance::NoSharedNet);
        assert_eq!(closest_pads(&board, &[99, 0], &[0, 1, 2]), Some(distance));
        assert_eq!(closest_pads(&board, &[0], &[0, 99]), None);
        let mut options = BoardOptions::default();
        options.connect(&board, "U1.A3", "J.1.2").unwrap();
        assert_eq!(options.connection, Some([0, 1]));
        assert!(matches!(
            pin_distance(&board, "U1.A3", "U1.A3"),
            Err(NoConnection::SamePad { .. })
        ));
        assert!(matches!(
            pin_distance(&board, "U1.", "J.1.2"),
            Err(NoConnection::NotAPadName { .. })
        ));
        assert!(matches!(
            pin_distance(&board, "V1.3", "J.1.2"),
            Err(NoConnection::NoPart { .. })
        ));
        assert!(matches!(
            pin_distance(&board, "U1.A3", "J.1.1"),
            Err(NoConnection::NoPad { .. })
        ));
    }

    #[test]
    fn ar_dist_2_resolves_subnanometre_differences_before_breaking_ties() {
        let mut board = board();
        // One more square nanometre is lost if the distance is rounded to f64.
        board.pads[1].position = Point::new(1_000_000_000, 1);
        board.pads.push(Pad {
            position: Point::new(1_000_000_000, 0),
            ..board.pads[1].clone()
        });
        let mut options = BoardOptions::default();
        assert_eq!(options.connect_pads(&board, &[0], &[1, 2]), Some(0));
        assert_eq!(options.connection, Some([0, 2]));
        board.pads[1].position.y = 0;
        assert_eq!(closest_pads(&board, &[0], &[2, 1]).unwrap().pads, [0, 2]);
        assert_eq!(closest_pads(&board, &[0], &[1, 2]).unwrap().pads, [0, 1]);
        board.pads[0].net = None;
        board.pads[0].position = Point::new(i64::MIN, i64::MIN);
        board.pads[1].position = Point::new(i64::MAX, i64::MAX);
        board.pads[2].position = Point::new(i64::MAX, i64::MIN);
        assert_eq!(closest_pads(&board, &[0], &[1, 2]).unwrap().pads, [0, 2]);
    }

    #[test]
    fn ar_dist_3_routed_length_follows_the_selected_path_through_a_via() {
        let mut board = board();
        let top = Layer::TOP_COPPER;
        let bottom = Layer::BOTTOM_COPPER;
        board.pads[0].copper = Some(LayerSpan::on(top));
        board.pads[1].copper = Some(LayerSpan::on(bottom));
        board.pads[0].die = Some(PinLength {
            length: mm(0.3),
            ..PinLength::default()
        });
        let distance = |board: &Board| pin_distance(board, "J.1.2", "U1.A3").unwrap();
        assert_eq!(distance(&board).routed, RoutedDistance::NoPath);
        let turn = Point::from_mm(3.0, 0.0);
        for (layer, start, end) in [
            (top, Point::ZERO, turn),
            (bottom, turn, board.pads[1].position),
            (bottom, Point::from_mm(3.0, 2.0), Point::from_mm(6.0, 2.0)),
        ] {
            board.tracks.push(Track {
                net: Some(0),
                ..Track::new(layer, mm(0.2), Shape::Line { start, end })
            });
        }
        board.vias.push(Via {
            net: Some(0),
            ..Via::new(turn, mm(0.6), mm(0.3))
        });
        let report = distance(&board);
        assert_eq!(report.pads, [1, 0]);
        assert_eq!(
            report.routed,
            RoutedDistance::Connected {
                length_nm: 8_600_000,
                via_nm: 1_600_000
            }
        );
        let text = serde_json::to_string(&report).unwrap();
        let decoded: PadDistance = serde_json::from_str(&text).unwrap();
        assert_eq!(decoded.routed, report.routed);
        board.vias.clear();
        assert_eq!(distance(&board).routed, RoutedDistance::NoPath);
    }

    #[test]
    fn ar_dist_3_unmeasured_paths_have_a_reason() {
        let mut board = board();
        let status = |board: &Board| closest_pads(board, &[0], &[1]).unwrap().routed;
        let copper = board.pads[0].copper.take();
        assert_eq!(status(&board), RoutedDistance::NoCopper);
        board.pads[0].copper = copper;
        board.pads.resize(
            ecad_model::length::DEFAULT_MAX_PADS + 1,
            Pad {
                net: Some(0),
                ..Pad::default()
            },
        );
        assert_eq!(status(&board), RoutedDistance::TooManyPads);
    }
}
