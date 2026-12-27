//! What a reply says in one word. In JSON each is that word in lower case; its text is a clause for a person.

use std::fmt;

use serde::{Deserialize, Serialize};

/// Enums whose JSON form is their name in snake case, some with a clause for a person.
macro_rules! codes {
    ($(#[$meta:meta])* $name:ident {
        $($(#[$doc:meta])* $variant:ident $(= $words:literal)?,)*
    }) => {
        $(#[$meta])*
        #[derive(
            Clone, Copy, Debug, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize,
        )]
        #[serde(rename_all = "snake_case")]
        #[non_exhaustive]
        pub enum $name {
            $($(#[$doc])* $variant,)*
        }
        codes!(@display $name $($variant $(= $words)?,)*);
    };
    (@display $name:ident $($variant:ident = $words:literal,)*) => {
        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(match self {
                    $(Self::$variant => $words,)*
                })
            }
        }
    };
    (@display $name:ident $($variant:ident,)*) => {};
}

codes!(
    /// Why a net is not fully connected.
    Failure {
        /// No way out of a pad.
        PadExit = "there is no way out of a pad",
        /// Something is in the way.
        BlockedFrontier = "something is in the way",
        /// Too large or too slow.
        SearchBudget = "the search was too large or took too long",
        /// Nothing in particular is in the way, and yet there is no way.
        NoPath = "there is no way",
        /// It is half of a pair that was not routed. [`DifferentialPairResult::reason`](super::DifferentialPairResult::reason)
        /// says why.
        DifferentialPair = "its differential pair was not routed",
        /// It was routed, but its group missed a limit. [`LengthMatchResult::reason`](super::LengthMatchResult::reason)
        /// says which.
        LengthMatch = "the lengths of its group do not fit",
    }
);

codes!(
    /// The rule that keeps a net away from something.
    BlockReason {
        /// The distance to the outline or a cut-out.
        BoardEdgeOrCutout = "too near the board edge or a cut-out",
        /// The clearance to a pad.
        PadClearance = "too near a pad",
        /// The clearance to other copper.
        CopperClearance = "too near other copper",
        /// A via would stand on a pad that takes none.
        AnnulusOnPad = "a via would stand on a pad",
        /// The clearance of a via to other copper.
        ViaClearance = "a via would be too near other copper",
        /// The distance between two holes.
        DrillSpacing = "a hole would be too near another one",
    }
);

codes!(
    /// What became of a supply pin and its capacitor.
    DecouplingStatus {
        /// Joined, and fed from the rail.
        Connected,
        /// They were joined before.
        AlreadyConnected,
        /// No direct track between the two.
        LocalFailed,
        /// Joined, but not fed from the rail.
        RailFailed,
    }
);

codes!(
    /// How a track leaves a pad.
    BreakoutStatus {
        /// Along the pad.
        Lengthwise,
        /// Outward from the package.
        Peripheral,
        /// To a via between the balls.
        Dogbone,
        /// Any way that is clear.
        Fallback,
    }
);

codes!(
    /// What became of a differential pair.
    PairStatus {
        /// Both nets have their tracks.
        Routed,
        /// Neither has.
        Unresolved,
    }
);

codes!(
    /// Why a differential pair was not routed.
    PairFailure {
        /// Each of its nets has to join two pads or more, and has no capacitor of its own.
        UnsupportedPairTopology = "each of its nets has to join pads, without capacitors that it feeds",
        /// One of its nets has tracks or vias.
        ExistingPairCopper = "it has copper already",
        /// No layer for tracks that all of its pads are on.
        NoCommonPairLayer = "its pads have no layer for tracks in common",
        /// The gap is smaller than the clearance of its nets.
        PairGapBelowClearance = "its gap is smaller than the clearance of its nets",
        /// Gap and width together are no multiple of the [track grid](super::Request::track_grid_nm).
        PairGapOffGrid = "its gap and a track width together are no multiple of the grid for tracks",
        /// Two tracks at this distance do not meet its pads.
        PairPadOffGrid = "no two tracks on the grid meet its pads",
        /// No clear way for two tracks side by side.
        NoClearCoupledCorridor = "there is no clear way for two tracks side by side",
        /// No way out of its pads for two tracks side by side.
        PairPadsClosedIn = "there is no way out of its pads for two tracks side by side",
        /// Pads that are left over, such as the second ones of a connector, cannot be joined with the rest.
        PairPadsNotJoined = "its pads without a partner cannot be joined with the others",
        /// A limit of the length, or of the difference between the two.
        PairLengthOrSkewUnmet = "it misses a limit for its length or for the difference between its nets",
        /// The job had no time left for it.
        SearchBudget = "the job ended before it was done",
    }
);

codes!(
    /// What became of a group with length limits.
    LengthStatus {
        /// All limits are met.
        Matched,
        /// One is not, and none of the nets is routed.
        Unresolved,
    }
);

codes!(
    /// Why a group with length limits was not routed.
    LengthFailure {
        /// A net is longer than the most.
        TooLong = "a net is too long",
        /// A net is shorter than the least.
        TooShort = "a net is too short",
        /// The difference between the longest and the shortest.
        TooDifferent = "the lengths differ too much",
        /// A net is open, has a via or a branch.
        NotOnePath = "a net is not one path on one layer",
        /// The limits are met, but a net is also in a group or pair that failed.
        RelatedNetFailed = "a net is also in a group or pair that was not routed",
    }
);

codes!(
    /// Why existing copper moves.
    MoveReason {
        /// To make room.
        Shove,
        /// Back towards its place, after the room was not needed.
        Cleanup,
    }
);

codes!(
    /// Where the windows of an attempt were searched.
    #[derive(Default)]
    SearchMode {
        /// On the CPU.
        #[default]
        Cpu,
        /// On the GPU.
        Gpu,
        /// On the GPU, together with other nets.
        GpuBatch,
    }
);
