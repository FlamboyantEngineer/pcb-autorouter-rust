//! Coupling between tracks, from closed formulas: what the [electrical mode](crate::Electrical) of a job counts with.
//!
//! [`CrossSection`] gives the capacitance and inductance between two tracks for each metre, [`noise`] what a step on
//! one induces on the other. Both are plain functions of their numbers, in SI units, and need no request:
//!
//! ```
//! use pcb_autorouter::em::noise::{Ends, Step, Stretch, induced};
//! use pcb_autorouter::em::{Cover, CrossSection};
//!
//! // Two tracks of 0.15 mm with 0.15 mm between them, 0.2 mm over a plane.
//! let tracks = CrossSection {
//!     widths: [0.15e-3; 2],
//!     copper: [35e-6; 2],
//!     heights: [0.2e-3; 2],
//!     offset: 0.3e-3,
//!     cover: Cover::Air(0.2e-3),
//!     permittivity: 4.3,
//! };
//! let coupling = tracks.coupling().ok_or("no such tracks")?;
//! let run = Stretch { length: 20e-3, coupling };
//! let step = Step { swing: 3.3, current: None, ramp: 2e-9 };
//! let ends = Ends { source: Some(40.0), load: Some(1e6), input: 5e-12 };
//! let volts = induced(&[run], &step, &ends).peak();
//! assert!((0.01..0.5).contains(&volts));
//! # Ok::<(), &str>(())
//! ```
//!
//! No field is solved, here or in a search. `specs/EM-AWARE.md` has the errors against a field solver and what the
//! formulas leave out.

mod coupling;
pub mod noise;
pub(crate) mod price;
mod report;
mod risk;
mod runs;
mod stack;
#[cfg(test)]
mod tests;

pub use coupling::{
    Coupling, Cover, CrossSection, VACUUM_PERMEABILITY, VACUUM_PERMITTIVITY, Validity,
};
pub use noise::Regime;

pub(crate) use crate::protocol::Assumed;
