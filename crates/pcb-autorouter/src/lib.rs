//! An autorouter for printed circuit boards.
//!
//! It connects the islands of each net with 45-degree tracks and through vias, keeps the
//! clearances of the board, and takes up or moves copper to make room. A job is a [`Request`]: the
//! board edge, the copper that is there, the rules and the nets. The [`Reply`] has the new copper,
//! the nets that stay open and what was in their way.
//!
//! For a board of `ecad-model`, the module `board` (a default feature) makes the request and puts the
//! result back.
//!
//! ```
//! use pcb_autorouter::{Net, Request, Terminal, route};
//!
//! let mm = 1_000_000;
//! let layers = vec!["F.Cu".to_owned(), "B.Cu".to_owned()];
//! let mut request = Request::new(vec![[0, 0], [20 * mm, 0], [20 * mm, 10 * mm], [0, 10 * mm]], layers);
//! let end = |x, y| {
//!     vec![Terminal { x_nm: x * mm, y_nm: y * mm, layers: vec!["F.Cu".to_owned()], ..Terminal::default() }]
//! };
//! request.nets.push(Net {
//!     name: "CLK".to_owned(),
//!     width_nm: 200_000,
//!     clearance_nm: 150_000,
//!     via_diameter_nm: 600_000,
//!     via_drill_nm: 300_000,
//!     groups: vec![end(2, 2), end(18, 7)],
//!     ..Net::default()
//! });
//! let reply = route(&request)?;
//! assert_eq!(reply.unresolved, []);
//! assert_eq!(reply.vias.len(), 0);
//! # Ok::<(), pcb_autorouter::Error>(())
//! ```
//!
//! The router checks clearances to everything in the request, but it does not know every rule of a
//! design tool. Fill the pours again and run the tool's own check before you keep the result.

#![cfg_attr(
    not(test),
    warn(
        clippy::print_stderr,
        clippy::print_stdout,
        clippy::unwrap_in_result,
        clippy::unwrap_used
    )
)]

#[cfg(feature = "board")]
pub mod board;
mod clock;
pub mod crosstalk;
mod distance;
pub mod em;
mod error;
mod geometry;
mod gpu;
mod grid;
mod octilinear;
mod protocol;
mod quality;
mod route;
mod router;
mod search;
mod shove;
mod stitch;
#[cfg(test)]
mod tests;
mod validate;

#[cfg(doctest)]
#[doc = include_str!("../../../README.md")]
struct Readme;

pub use distance::PinDistance;
pub use error::{Error, Invalid, RequestPart};
pub use gpu::{GpuApi, GpuOptions};
pub use protocol::*;
pub use router::{CancelToken, Progress, Router, route};
