//! Why a net stays open, and why a board does not allow what was asked for, as data. The sentences are made from it.

use std::fmt;

use ecad_model::Point;
use ecad_model::layer::Layer;
use serde::{Deserialize, Serialize};

use crate::protocol::{Blocker, LengthFailure, PairFailure, Unresolved};

/// Why a net stays open. Nets are named, since they can have another place in the list of the next board.
///
/// As JSON it is an object with its `kind` in snake case. The text is a sentence for a person.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[non_exhaustive]
pub enum OpenReason {
    /// The net has no name, or shares it with another.
    NoName,
    /// A pad has no copper, or is more than 2 m from the origin.
    PadWithoutCopper {
        /// Index into [`Board::pads`](ecad_model::board::Board::pads).
        pad: usize,
        /// Where it is.
        at: Point,
    },
    /// Pads that are connected with each other have no copper on a layer for tracks.
    NoTrackLayer {
        /// Index of the first of them.
        pad: usize,
        /// Where it is.
        at: Point,
    },
    /// More pads than a request can hold.
    TooManyPads,
    /// No copper can have the sizes of the net.
    Sizes {
        /// The one that is wrong.
        problem: SizeProblem,
    },
    /// The options say to leave pairs open.
    PairsNotAsked,
    /// The options have no gap for its pair: neither one for all pairs nor one for its class.
    NoPairGap,
    /// The rules or the impedance of the two nets of its pair have other sizes.
    PairSizesDiffer,
    /// A pair with tracks or vias on the board.
    PairPartlyRouted,
    /// The other half of its pair is not chosen, has nothing to connect or is left out.
    OtherHalfMissing {
        /// The other half.
        net: String,
    },
    /// The length rules of the two nets of a pair contradict each other.
    PairLengthRules,
    /// A length rule of the board cannot be kept.
    LengthRule {
        /// The name of the rule.
        rule: String,
        /// Why.
        problem: LengthRuleProblem,
    },
    /// The impedance of the net, or of the other half of its pair, cannot be kept.
    Impedance {
        /// The net with the impedance.
        net: String,
        /// Why.
        problem: PathProblem,
    },
    /// A net that has to be as long stays open.
    MatchedNetOpen {
        /// The other net.
        net: String,
    },
    /// The other half of its pair stays open.
    OtherHalfOpen {
        /// The other half.
        net: String,
    },
    /// There is no room for a via to a plane that no other pad reaches.
    NoPlaneVia,
    /// Its new tracks parted pads that a pour joins, and no other way was found.
    WouldCutPour {
        /// Some of its connections are on the board.
        partly: bool,
    },
    /// The fill of its pour leaves out some of its pads.
    PourTooSmall,
    /// The router found no way. The [blockers](Self::blockers) are what was in its way.
    Router(Unresolved),
    /// The router could not lay its pair.
    Pair {
        /// Why.
        problem: PairFailure,
    },
    /// The router could not keep the limits of its length group.
    Length {
        /// Why.
        problem: LengthFailure,
    },
    /// Its new copper is among the conflicts that are left.
    #[cfg(feature = "edit")]
    LeftOut {
        /// The conflict.
        conflict: ecad_edit::Reason,
    },
    /// Its new copper was taken back, since the design tool's check found new errors.
    TakenBack,
}

impl OpenReason {
    /// What was in the way of the router, most frequent first. An [`item_id`](Blocker::item_id) is an id as those of
    /// [`Plan`](super::Plan).
    pub fn blockers(&self) -> &[Blocker] {
        match self {
            Self::Router(unresolved) => &unresolved.blockers,
            _ => &[],
        }
    }
}

impl fmt::Display for OpenReason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoName => f.write_str("The net has no name, or shares it with another"),
            Self::PadWithoutCopper { .. } => f.write_str("A pad has no copper on the board"),
            Self::NoTrackLayer { .. } => f.write_str("A pad has no copper on a layer for tracks"),
            Self::TooManyPads => f.write_str("The net has too many pads for one job"),
            Self::Sizes { problem } => write!(f, "Its sizes are not possible: {problem}"),
            Self::PairsNotAsked => {
                f.write_str("Half of a differential pair, and the options have no gap for pairs")
            }
            Self::NoPairGap => f.write_str(
                "Half of a differential pair, and the options have no gap for its class",
            ),
            Self::PairSizesDiffer => {
                f.write_str("The two nets of its pair have different sizes for pairs")
            }
            Self::PairPartlyRouted => {
                f.write_str("Half of a differential pair that is partly routed")
            }
            Self::OtherHalfMissing { .. } => {
                f.write_str("Half of a differential pair whose other half is not in the job")
            }
            Self::PairLengthRules => {
                f.write_str("The length rules of its two nets contradict each other")
            }
            Self::LengthRule { rule, problem } => {
                write!(f, "The rule {rule} is not met: {problem}")
            }
            Self::Impedance { net, problem } => {
                write!(f, "The impedance of {net} is not kept: {problem}")
            }
            Self::MatchedNetOpen { net } => {
                write!(f, "It has to be as long as {net}, which stays open")
            }
            Self::OtherHalfOpen { net } => write!(f, "It is a pair with {net}, which stays open"),
            Self::NoPlaneVia => f.write_str("There is no place for a via to its plane"),
            Self::WouldCutPour { partly: true } => {
                f.write_str("Some of its tracks would cut a pour that connects other pads")
            }
            Self::WouldCutPour { partly: false } => {
                f.write_str("Its tracks would cut a pour that connects other pads")
            }
            Self::PourTooSmall => f.write_str("Its pour does not reach all of its pads"),
            Self::Router(unresolved) => f.write_str(&unresolved.reason),
            Self::Pair { problem } => {
                write!(f, "Its differential pair was not routed: {problem}")
            }
            Self::Length { problem } => {
                write!(f, "The lengths of its group do not fit: {problem}")
            }
            #[cfg(feature = "edit")]
            Self::LeftOut { conflict } => write!(f, "Its new copper was left out: {conflict}"),
            Self::TakenBack => f.write_str(
                "Its new copper was taken back, since the design tool's check found new errors",
            ),
        }
    }
}

/// A size that no copper can have, in nanometres.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[non_exhaustive]
pub enum SizeProblem {
    /// 0, or more than 20 mm.
    TrackWidth {
        /// The width.
        width: i64,
    },
    /// Below 0, or more than 20 mm.
    Clearance {
        /// The clearance.
        clearance: i64,
    },
    /// The space between the tracks of a pair: 0, or more than 20 mm.
    Gap {
        /// The space.
        gap: i64,
    },
    /// 0, more than 20 mm, or a hole that is not smaller than the via.
    Via {
        /// Copper diameter.
        diameter: i64,
        /// Hole diameter.
        drill: i64,
    },
}

impl fmt::Display for SizeProblem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mm = |n: i64| n as f64 / 1e6;
        match *self {
            Self::TrackWidth { width } => write!(f, "a track width of {} mm", mm(width)),
            Self::Clearance { clearance } => write!(f, "a clearance of {} mm", mm(clearance)),
            Self::Gap { gap } => write!(f, "a gap of {} mm in a pair", mm(gap)),
            Self::Via { diameter, drill } => {
                let (diameter, drill) = (mm(diameter), mm(drill));
                write!(f, "a via of {diameter} mm with a hole of {drill} mm")
            }
        }
    }
}

/// Why a net cannot be one track from pad to pad.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[non_exhaustive]
pub enum PathProblem {
    /// The layer that was asked for is not beside a ground plane.
    NoGroundPlane {
        /// The layer.
        layer: Layer,
    },
    /// It has tracks or vias on the board.
    HasCopper,
    /// It has other than two parts to join.
    NotTwoPads,
    /// No layer for tracks that both of its pads are on, or not the one that was asked for.
    NoCommonLayer,
    /// No layer has a width for its impedance.
    NoLayer,
    /// One of its pads is on none of the layers that have a width for its impedance.
    PadOnOtherLayer,
    /// The width that was asked for is not possible.
    Width {
        /// The width, in nanometres.
        width: i64,
    },
}

impl fmt::Display for PathProblem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoGroundPlane { layer } => {
                write!(f, "there is no ground plane beside {}", layer.key())
            }
            Self::HasCopper => f.write_str("it has copper already"),
            Self::NotTwoPads => f.write_str("it does not join two pads"),
            Self::NoCommonLayer => f.write_str("its pads have no layer for tracks in common"),
            Self::NoLayer => f.write_str("it has no layer"),
            Self::PadOnOtherLayer => {
                f.write_str("one of its pads is on none of the layers that have a width for it")
            }
            &Self::Width { width } => {
                write!(f, "it asks for {}", SizeProblem::TrackWidth { width })
            }
        }
    }
}

/// Why a length rule of a board cannot be kept.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[non_exhaustive]
pub enum LengthRuleProblem {
    /// A limit is below 0.
    NegativeLimit,
    /// The least is above the most.
    Contradiction,
    /// It asks for more than 4 m.
    TooLong,
    /// It limits the delay.
    Delay,
    /// It has no tolerance.
    NoTolerance,
    /// Another net of the rule is open and not in the job.
    WaitsFor {
        /// The other net.
        net: String,
    },
    /// The nets of the rule that are routed already differ by more than its tolerance.
    RoutedNetsDiffer,
    /// A net of the rule is not one track.
    Net {
        /// The net.
        net: String,
        /// Why.
        problem: PathProblem,
    },
}

impl fmt::Display for LengthRuleProblem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NegativeLimit => f.write_str("a limit of it is below 0"),
            Self::Contradiction => f.write_str("its limits contradict each other"),
            Self::TooLong => f.write_str("no track can be that long"),
            Self::Delay => f.write_str("it limits the delay"),
            Self::NoTolerance => f.write_str("it has no tolerance"),
            Self::WaitsFor { net } => write!(f, "{net} has to be routed in the same call"),
            Self::RoutedNetsDiffer => {
                f.write_str("the nets that are routed already differ too much")
            }
            Self::Net { net, problem } => write!(f, "{net}: {problem}"),
        }
    }
}

/// Why a board does not allow what was asked for.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[non_exhaustive]
pub enum BoardError {
    /// It has no outline, or several and the options say none.
    Outlines {
        /// How many it has.
        count: usize,
    },
    /// [`BoardOptions::outline`](super::BoardOptions::outline) is none of its outlines.
    NoSuchOutline {
        /// The index that was given.
        outline: usize,
        /// How many outlines it has.
        count: usize,
    },
    /// A pad of the connection is on another board than the one to route.
    OtherBoard {
        /// Its index.
        pad: usize,
    },
    /// Its outline is no area, or reaches more than 2 m from the origin.
    OutlineShape,
    /// No layer is left for tracks.
    NoTrackLayer,
    /// The two pads of a connection are not two pads of one net.
    Connection {
        /// Their indices.
        pads: [usize; 2],
    },
    /// A pad of the connection is gone or no longer on the chosen net.
    ConnectionGone,
    /// The layer of a pour is none of the board, or a negative plane.
    PourLayer {
        /// The layer.
        layer: Layer,
    },
    /// A pour has no net, or one that the board does not have.
    PourNet,
    /// Nothing is left of the area of a pour.
    PourArea {
        /// The net of the part that is empty.
        net: String,
        /// The layer.
        layer: Layer,
    },
    /// A net of a shared pour has no pads of its own to place its part by.
    PourPads {
        /// The net.
        net: String,
    },
    /// The function that fills the pours failed.
    Fill {
        /// Its message.
        message: String,
    },
}

impl fmt::Display for BoardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Outlines { count } => {
                write!(f, "the board needs one outline, it has {count}")?;
                if *count > 1 {
                    f.write_str(". Say which one to route in with `outline`")?;
                }
                Ok(())
            }
            Self::NoSuchOutline { outline, count } => {
                write!(f, "there is no outline {outline}, the board has {count}")
            }
            Self::OtherBoard { pad } => {
                write!(f, "pad {pad} is not on the board to route")
            }
            Self::OutlineShape => {
                f.write_str("the board outline is not an area within 2 m of the origin")
            }
            Self::NoTrackLayer => f.write_str("the board has no layer for tracks"),
            Self::Connection { pads: [a, b] } => {
                write!(f, "pads {a} and {b} are not two pads of one net")
            }
            Self::ConnectionGone => {
                f.write_str("a pad of the connection is gone or has changed nets")
            }
            Self::PourLayer { layer } => write!(f, "{} cannot have a pour", layer.key()),
            Self::PourNet => f.write_str("a pour needs a net of the board"),
            Self::PourArea { net, layer } => {
                write!(f, "nothing is left for {net} on {}", layer.key())
            }
            Self::PourPads { net } => {
                write!(
                    f,
                    "{net} has no pads of its own to place its part of the pour by"
                )
            }
            Self::Fill { message } => f.write_str(message),
        }
    }
}

impl std::error::Error for BoardError {}

impl From<BoardError> for crate::Error {
    fn from(error: BoardError) -> Self {
        Self::Board(error)
    }
}
