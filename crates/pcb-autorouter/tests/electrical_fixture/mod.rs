//! Signals shared by the request and board examples.

use ecad_model::electrical::{Aggressor, EdgeBasis, NetElectrical, Victim};

/// A fast switching node.
pub fn switch() -> NetElectrical {
    NetElectrical {
        aggressor: Aggressor {
            voltage_swing_v: Some(12.0),
            rise_time_s: Some(4e-9),
            edge_time_basis: Some(EdgeBasis::From10To90),
            ..Aggressor::default()
        },
        ..NetElectrical::default()
    }
}

/// The feedback of a regulator: a high impedance and a small budget.
pub fn feedback(input_capacitance_f: Option<f64>) -> NetElectrical {
    NetElectrical {
        victim: Victim {
            load_impedance_ohm: Some(100_000.0),
            input_capacitance_f,
            allowable_noise_v: Some(0.01),
            ..Victim::default()
        },
        ..NetElectrical::default()
    }
}
