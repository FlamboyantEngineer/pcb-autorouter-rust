use std::fmt;

use serde::{Deserialize, Serialize};

/// Why a job gave no reply. A net that cannot be routed is not an error: it is in
/// [`Reply::unresolved`](crate::Reply::unresolved).
///
/// [`Display`](fmt::Display) gives the message. An error also converts into it, so `?` works in a
/// function that returns `Result<_, String>`.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The request breaks a rule of [`Request`](crate::Request).
    Invalid(Invalid),
    /// The board does not allow what was asked for.
    #[cfg(feature = "board")]
    Board(crate::board::BoardError),
    /// The GPU is missing or failed. Holds the message.
    Gpu(String),
    /// The job was stopped with a [`CancelToken`](crate::CancelToken).
    Cancelled,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(invalid) => invalid.fmt(f),
            #[cfg(feature = "board")]
            Self::Board(error) => error.fmt(f),
            Self::Gpu(text) => f.write_str(text),
            Self::Cancelled => f.write_str("routing was cancelled"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Invalid(invalid) => Some(invalid),
            #[cfg(feature = "board")]
            Self::Board(error) => Some(error),
            Self::Gpu(_) | Self::Cancelled => None,
        }
    }
}

impl From<Error> for String {
    fn from(error: Error) -> Self {
        error.to_string()
    }
}

/// The value of a [`Request`](crate::Request) that is outside its limit.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[non_exhaustive]
pub struct Invalid {
    /// The field that has it.
    pub part: RequestPart,
    /// The entry of that field, when it is a list.
    pub index: Option<usize>,
    /// What is wrong, as a sentence that names the item and the value.
    pub message: String,
}

impl Invalid {
    pub(crate) fn new(part: RequestPart, message: impl Into<String>) -> Self {
        Self {
            part,
            index: None,
            message: message.into(),
        }
    }

    pub(crate) fn at(index: usize, part: RequestPart, message: impl Into<String>) -> Self {
        Self {
            index: Some(index),
            ..Self::new(part, message)
        }
    }
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Invalid {}

macro_rules! parts {
    ($($variant:ident $name:literal,)*) => {
        /// A field of [`Request`](crate::Request). Its text and its JSON form are the name of the field.
        #[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
        #[non_exhaustive]
        pub enum RequestPart {
            $(
                #[doc = concat!("`", $name, "`")]
                #[serde(rename = $name)]
                $variant,
            )*
        }

        impl fmt::Display for RequestPart {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(match self {
                    $(Self::$variant => $name,)*
                })
            }
        }
    };
}

parts!(
    Version "version",
    Grid "grid_nm",
    GridOrigin "grid_origin_nm",
    TrackGrid "track_grid_nm",
    ViaGrid "via_grid_nm",
    LayerHeights "layer_heights_nm",
    EdgeClearance "edge_clearance_nm",
    HoleToHole "min_hole_to_hole_nm",
    HoleToCopper "min_hole_to_copper_nm",
    MaxRipups "max_ripups",
    Layers "layers",
    RoutingLayers "routing_layers",
    Outline "outline",
    Cutouts "cutouts",
    RefillRisks "refill_risks",
    Costs "costs",
    Obstacles "obstacles",
    TrackSpacing "track_spacing_nm",
    GroundVias "ground_vias",
    ViaInPadApproved "via_in_pad_approved",
    Drills "drills",
    CornerGuards "corner_guards",
    Nets "nets",
    DifferentialPairs "differential_pairs",
    LengthMatches "length_matches",
    Movement "movement",
    Electrical "electrical",
);
