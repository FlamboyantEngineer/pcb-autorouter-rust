//! The formulas against numbers from elsewhere, and the laws that they have to keep (AR-EM-5, AR-EM-8, AR-EM-16).

use std::f64::consts::PI;

use super::noise::{Ends, Induced, Regime, Step, Stretch, induced};
use super::{Coupling, Cover, CrossSection, VACUUM_PERMEABILITY, VACUUM_PERMITTIVITY, Validity};

const MM: f64 = 1e-3;

/// Two tracks of 0.15 mm, 0.15 mm apart and 0.2 mm over a plane.
fn microstrip() -> CrossSection {
    CrossSection {
        widths: [0.15 * MM; 2],
        copper: [35e-6; 2],
        heights: [0.2 * MM; 2],
        offset: 0.3 * MM,
        cover: Cover::Air(0.2 * MM),
        permittivity: 4.3,
    }
}

/// The same in the middle between two planes.
fn stripline() -> CrossSection {
    CrossSection {
        cover: Cover::Plane(0.4 * MM),
        ..microstrip()
    }
}

/// One over the other between two planes.
fn broadside() -> CrossSection {
    CrossSection {
        heights: [0.4 * MM, 0.2 * MM],
        offset: 0.0,
        cover: Cover::Plane(0.6 * MM),
        ..microstrip()
    }
}

fn of(section: CrossSection) -> Coupling {
    section.coupling().expect("possible sizes")
}

fn close(value: f64, wanted: f64, part: f64) {
    assert!(
        (value / wanted - 1.0).abs() <= part,
        "{value} is not within {part} of {wanted}"
    );
}

/// The least and the greatest error of each figure, over all 200 cross-sections.
#[test]
fn errors_against_the_field_solver_stay_in_the_stated_envelope() {
    let mut errors = [[0.0_f64; 2]; 5];
    let mut cases = 0;
    for line in include_str!("reference.csv").lines() {
        if line.starts_with('#') {
            continue;
        }
        let (cover, numbers) = line.split_once(',').expect("columns");
        let numbers: Vec<f64> = numbers
            .split(',')
            .map(|n| n.parse().expect("a number"))
            .collect();
        let &[
            top,
            permittivity,
            copper,
            w1,
            w2,
            h1,
            h2,
            offset,
            c1,
            _,
            cm,
            l1,
            _,
            lm,
        ] = numbers.as_slice()
        else {
            panic!("{line} has other columns");
        };
        let coupling = of(CrossSection {
            widths: [w1 * MM, w2 * MM],
            copper: [copper * MM; 2],
            heights: [h1 * MM, h2 * MM],
            offset: offset * MM,
            cover: match cover {
                "air" => Cover::Air(top * MM),
                _ => Cover::Plane(top * MM),
            },
            permittivity,
        });
        let (c2, l2) = (numbers[9], numbers[12]);
        let solved = cm / (c1 * c2).sqrt() + lm / (l1 * l2).sqrt();
        let found = [
            coupling.self_capacitance[0] * 1e12 / c1,
            coupling.self_inductance[0] * 1e9 / l1,
            coupling.mutual_capacitance * 1e12 / cm,
            coupling.mutual_inductance * 1e9 / lm,
            (coupling.capacitive() + coupling.inductive()) / solved,
        ];
        for ([least, most], ratio) in errors.iter_mut().zip(found) {
            *least = least.min(ratio - 1.0);
            *most = most.max(ratio - 1.0);
        }
        cases += 1;
    }
    assert_eq!(cases, 200);
    // The table in specs/EM-AWARE.md.
    let stated = [
        [-0.17, 0.10],
        [-0.09, 0.21],
        [-0.22, 0.14],
        [-0.06, 0.12],
        [-0.12, 0.12],
    ];
    for (found, stated) in errors.iter().zip(stated) {
        assert!(
            found[0] >= stated[0] && found[1] <= stated[1],
            "{errors:.3?}"
        );
    }
}

/// The complete elliptic integral of the first kind.
fn elliptic(k: f64) -> f64 {
    let (mut a, mut b) = (1.0, (1.0 - k * k).sqrt());
    for _ in 0..40 {
        (a, b) = (f64::midpoint(a, b), (a * b).sqrt());
    }
    PI / 2.0 / a
}

/// S. B. Cohn's exact result for thin strips halfway between two planes.
#[test]
fn thin_striplines_have_the_impedances_of_the_exact_solution() {
    for (width, gap) in [(0.1, 0.1), (0.2, 0.1), (0.2, 0.3), (0.5, 0.2)] {
        let height = 0.4;
        let coupling = of(CrossSection {
            widths: [width * MM; 2],
            copper: [1e-9; 2],
            offset: (width + gap) * MM,
            ..stripline()
        });
        let [alone, beside] = [width, width + gap].map(|size| (PI * size / (2.0 * height)).tanh());
        let impedance = |k: f64| {
            let vacuum = (VACUUM_PERMEABILITY / VACUUM_PERMITTIVITY / 4.3_f64).sqrt();
            vacuum / 4.0 * elliptic((1.0 - k * k).sqrt()) / elliptic(k)
        };
        let (even, odd) = (impedance(alone * beside), impedance(alone / beside));
        close(coupling.capacitive(), (even - odd) / (even + odd), 0.06);
        let mean = f64::midpoint(even, odd);
        close(coupling.impedance()[0], mean, 0.03);
    }
}

#[test]
fn coefficients_are_passive_and_the_same_from_both_sides() {
    for section in [microstrip(), stripline(), broadside()] {
        for (widths, permittivity) in [([0.15, 0.15], 4.3), ([0.1, 0.8], 2.2), ([0.5, 0.12], 10.0)]
        {
            let level = section.heights[0].total_cmp(&section.heights[1]).is_eq();
            let own = CrossSection {
                widths: widths.map(|width| width * MM),
                permittivity,
                offset: if level { 0.7 * MM } else { 0.1 * MM },
                ..section
            };
            let coupling = of(own);
            let [a, b] = coupling.self_capacitance;
            let [c, d] = coupling.self_inductance;
            assert!(coupling.mutual_capacitance > 0.0 && coupling.mutual_inductance > 0.0);
            assert!(coupling.mutual_capacitance.powi(2) < a * b, "{own:?}");
            assert!(coupling.mutual_inductance.powi(2) < c * d, "{own:?}");
            // No signal is faster than light.
            assert!(coupling.delay().iter().all(|&time| time > 1.0 / 2.998e8));
            let other = of(CrossSection {
                widths: [own.widths[1], own.widths[0]],
                heights: [own.heights[1], own.heights[0]],
                ..own
            });
            close(other.mutual_capacitance, coupling.mutual_capacitance, 1e-6);
            close(other.mutual_inductance, coupling.mutual_inductance, 1e-6);
            close(other.self_capacitance[0], b, 1e-6);
            assert_eq!(
                other.swapped().self_inductance[0].total_cmp(&other.self_inductance[1]),
                std::cmp::Ordering::Equal
            );
        }
    }
}

#[test]
fn coupling_falls_with_distance_and_with_a_nearer_plane() {
    let strength = |section: CrossSection| {
        let coupling = of(section);
        coupling.capacitive() + coupling.inductive()
    };
    for section in [microstrip(), stripline(), broadside()] {
        let mut before = f64::INFINITY;
        for step in 0..12 {
            let offset = section.offset + f64::from(step) * 0.15 * MM;
            let now = strength(CrossSection { offset, ..section });
            assert!(now < before, "{section:?} at {offset}");
            before = now;
        }
        let far = strength(CrossSection {
            offset: 20.0 * MM,
            ..section
        });
        assert!(far < 2e-3, "{far}");
    }
    let near = CrossSection {
        heights: [0.1 * MM; 2],
        cover: Cover::Air(0.1 * MM),
        ..microstrip()
    };
    assert!(strength(near) < 0.6 * strength(microstrip()));
    assert!(strength(stripline()) < strength(microstrip()));
}

#[test]
fn sizes_outside_the_comparison_are_marked_and_impossible_ones_have_no_result() {
    assert_eq!(of(microstrip()).validity, Validity::Valid);
    for own in [
        CrossSection {
            permittivity: 14.0,
            ..microstrip()
        },
        CrossSection {
            widths: [8.0 * MM; 2],
            offset: 9.0 * MM,
            ..microstrip()
        },
        CrossSection {
            offset: 0.16 * MM,
            ..microstrip()
        },
        CrossSection {
            copper: [0.18 * MM; 2],
            offset: 0.6 * MM,
            ..microstrip()
        },
    ] {
        assert_eq!(of(own).validity, Validity::Approximate, "{own:?}");
    }
    for own in [
        CrossSection {
            offset: 0.1 * MM,
            ..microstrip()
        },
        CrossSection {
            offset: f64::NAN,
            ..microstrip()
        },
        CrossSection {
            widths: [0.0, 1e-3],
            ..microstrip()
        },
        CrossSection {
            heights: [0.5 * MM; 2],
            ..microstrip()
        },
        CrossSection {
            permittivity: 0.5,
            ..microstrip()
        },
        CrossSection {
            cover: Cover::Plane(0.2 * MM),
            ..microstrip()
        },
    ] {
        assert_eq!(own.coupling(), None, "{own:?}");
    }
}

fn step(ramp: f64) -> Step {
    Step {
        swing: 3.3,
        current: None,
        ramp,
    }
}

fn run(section: CrossSection, length: f64) -> [Stretch; 1] {
    [Stretch {
        length,
        coupling: of(section),
    }]
}

/// Ends that match the victim.
fn matched(section: CrossSection) -> Ends {
    let line = of(section).impedance()[1];
    Ends {
        source: Some(line),
        load: Some(line),
        input: 0.0,
    }
}

#[test]
fn short_runs_are_linear_in_length_and_amplitude() {
    let ends = Ends {
        source: Some(30.0),
        load: Some(1e6),
        input: 5e-12,
    };
    let at = |length, swing| {
        let step = Step {
            swing,
            ..step(5e-9)
        };
        induced(&run(microstrip(), length), &step, &ends)
    };
    let one = at(5.0 * MM, 1.0);
    assert_eq!(one.regime, Regime::Short);
    close(at(10.0 * MM, 1.0).near, 2.0 * one.near, 0.02);
    close(at(5.0 * MM, 5.0).near, 5.0 * one.near, 1e-9);
    assert_eq!(at(0.0, 1.0), Induced::default());
    // Two halves are as much as the whole.
    let [half] = run(microstrip(), 2.5 * MM);
    let step = Step {
        swing: 1.0,
        ..step(5e-9)
    };
    close(induced(&[half, half], &step, &ends).near, one.near, 1e-9);
}

#[test]
fn near_end_noise_of_a_matched_line_stops_growing_with_length() {
    let section = stripline();
    let at = |length| induced(&run(section, length), &step(1e-9), &matched(section));
    let coupling = of(section);
    let most = 3.3 / 4.0 * (coupling.capacitive() + coupling.inductive());
    // The ramp is as long as twice the way.
    let enough = 1e-9 / 2.0 / coupling.delay()[0];
    assert_eq!(at(enough * 1.5).regime, Regime::Matched);
    close(at(enough * 0.8).near, 0.8 * most, 1e-6);
    close(at(enough * 1.5).near, most, 1e-6);
    close(at(enough * 6.0).near, most, 1e-6);
}

#[test]
fn far_end_noise_cancels_between_planes_and_grows_over_one() {
    for section in [stripline(), broadside()] {
        let far = induced(&run(section, 200.0 * MM), &step(1e-9), &matched(section)).far;
        assert!(far.abs() < 1e-9, "{far}");
    }
    let at = |length| {
        induced(
            &run(microstrip(), length),
            &step(1e-9),
            &matched(microstrip()),
        )
    };
    let (one, two) = (at(60.0 * MM), at(120.0 * MM));
    assert!(one.far < 0.0 && !one.bounded);
    close(two.far, 2.0 * one.far, 1e-6);
    // Far outside its range the formula stops at half the step and says so.
    let long = at(100.0);
    close(long.far, -1.65, 1e-6);
    assert!(long.bounded);
}

/// The lumped formulas and those of the line are one where the first end.
#[test]
fn short_and_long_runs_agree_where_they_meet() {
    for section in [microstrip(), stripline()] {
        let length = 1e-9 / 4.0 / of(section).delay()[0];
        let at = |length| induced(&run(section, length), &step(1e-9), &matched(section));
        let (short, long) = (at(length * 0.999), at(length * 1.001));
        assert_eq!(
            (short.regime, long.regime),
            (Regime::Short, Regime::Matched)
        );
        close(short.near, long.near, 0.12);
        assert!((short.far - long.far).abs() < 0.12 * long.near);
    }
}

#[test]
fn a_high_impedance_and_a_fast_edge_are_worse_and_other_ends_are_not_exact() {
    let at = |load, ramp, length| {
        let ends = Ends {
            source: None,
            load: Some(load),
            input: 0.0,
        };
        induced(&run(microstrip(), length), &step(ramp), &ends)
    };
    assert!(at(1e5, 5e-9, 0.01).peak() > 5.0 * at(50.0, 5e-9, 0.01).peak());
    assert!(at(50.0, 1e-9, 0.005).peak() > 3.0 * at(50.0, 5e-9, 0.005).peak());
    // An open victim takes no more than its share of the divider.
    let coupling = of(microstrip());
    let divider = 3.3 * coupling.mutual_capacitance / coupling.self_capacitance[1];
    let step = Step {
        current: Some(0.0),
        ..step(1e-9)
    };
    let open = Ends {
        source: None,
        load: Some(1e12),
        input: 0.0,
    };
    close(
        induced(&run(microstrip(), 0.01), &step, &open).near,
        divider,
        1e-3,
    );
    assert_eq!(at(1e6, 1e-9, 0.2).regime, Regime::Long);
}

/// AR-EM-8: two tracks that couple strongly change each other's signal, however short the run.
#[test]
fn strong_coupling_is_marked_in_every_regime() {
    let near = CrossSection {
        widths: [0.5 * MM; 2],
        heights: [0.8 * MM, 0.7 * MM],
        cover: Cover::Plane(1.5 * MM),
        ..broadside()
    };
    let coupling = of(near);
    assert!(coupling.capacitive() + coupling.inductive() > 0.5);
    for length in [5.0 * MM, 300.0 * MM] {
        let ends = matched(near);
        assert!(induced(&run(near, length), &step(1e-9), &ends).bounded);
        assert!(!induced(&run(stripline(), length), &step(1e-9), &ends).bounded);
    }
}
