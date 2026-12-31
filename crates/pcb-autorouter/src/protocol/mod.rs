//! The request the router takes and the reply it gives.
//!
//! Both are plain data. Their JSON form is the wire format of the `pcb-autorouter` program:
//! lengths are integer nanometres, a point is `[x, y]`, and a field with a default can be left
//! out. The router does not care which way Y points.

mod codes;
mod electrical;
mod reply;
mod request;

pub use codes::*;
pub use electrical::*;
pub use reply::*;
pub use request::*;

/// Version of the JSON format, in [`Request::version`] and [`Reply::version`].
pub const VERSION: u32 = 1;

/// A position or a vector, `[x, y]` in nanometres.
pub type Point = [i64; 2];

/// A closed ring of at least three points. The last point is not repeated.
pub type Polygon = Vec<Point>;
