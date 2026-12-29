//! One connection between two pads that are given by name.

use std::fmt;

use ecad_model::board::{Board, NetId};
use serde::{Deserialize, Serialize};

use super::{BoardOptions, NetSelect};

/// Why two names are not one connection.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[non_exhaustive]
pub enum NoConnection {
    /// The name is not a part and a number with a dot between them.
    NotAPadName {
        /// The name.
        name: String,
    },
    /// The board has no such part.
    NoPart {
        /// The part.
        part: String,
    },
    /// The part has no such pad.
    NoPad {
        /// The name of the pad.
        name: String,
    },
    /// No two of the pads with these names are on one net.
    NotOneNet {
        /// The one name.
        from: String,
        /// The other name.
        to: String,
    },
}

impl fmt::Display for NoConnection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotAPadName { name } => {
                write!(f, "a pad is a part and a number, such as U1.3: {name}")
            }
            Self::NoPart { part } => write!(f, "the board has no part {part}"),
            Self::NoPad { name } => write!(f, "the board has no pad {name}"),
            Self::NotOneNet { from, to } => {
                write!(f, "{from} and {to} are not two pads of one net")
            }
        }
    }
}

impl std::error::Error for NoConnection {}

/// The pads with a name. A part can have several with one number, and parts can share a designator.
fn pads(board: &Board, name: &str) -> Result<Vec<usize>, NoConnection> {
    let (part, number) = name
        .rsplit_once('.')
        .filter(|(part, number)| !part.is_empty() && !number.is_empty())
        .ok_or_else(|| NoConnection::NotAPadName { name: name.into() })?;
    let parts = board.components.iter().enumerate();
    let parts: Vec<_> = parts
        .filter(|(_, component)| component.designator == part)
        .map(|(id, _)| id)
        .collect();
    if parts.is_empty() {
        return Err(NoConnection::NoPart { part: part.into() });
    }
    let pads = parts.iter().flat_map(|&id| board.pads_named(id, number));
    let pads: Vec<_> = pads.collect();
    if pads.is_empty() {
        return Err(NoConnection::NoPad { name: name.into() });
    }
    Ok(pads)
}

/// Two distinct pads must share a net that is still on the board.
pub(super) fn shared_net(board: &Board, [a, b]: [usize; 2]) -> Option<NetId> {
    let net = board.pads.get(a)?.net?;
    (a != b && net < board.nets.len() && board.pads.get(b)?.net == Some(net)).then_some(net)
}

impl BoardOptions {
    /// Routes only between two pads, by names such as `U1.3`: sets [`connection`](Self::connection) and
    /// [`nets`](Self::nets), and gives the net. Of several pads with one name the two nearest on one net count.
    ///
    /// # Errors
    ///
    /// When there are no such two pads. The options stay as they are then.
    pub fn connect(&mut self, board: &Board, from: &str, to: &str) -> Result<NetId, NoConnection> {
        let (starts, ends) = (pads(board, from)?, pads(board, to)?);
        self.connect_pads(board, &starts, &ends)
            .ok_or_else(|| NoConnection::NotOneNet {
                from: from.into(),
                to: to.into(),
            })
    }

    /// Like [`connect`](Self::connect), with candidate pad indices for each end. Chooses the nearest
    /// distinct pads on one board net. Ignores invalid indices. With no such pair, returns `None`
    /// and leaves the options unchanged.
    pub fn connect_pads(
        &mut self,
        board: &Board,
        starts: &[usize],
        ends: &[usize],
    ) -> Option<NetId> {
        let pad = |index: usize| &board.pads[index];
        let pairs = starts.iter().flat_map(|a| ends.iter().map(|b| [*a, *b]));
        let joined = pairs.filter_map(|pair| Some((pair, shared_net(board, pair)?)));
        let length = |[a, b]: [usize; 2]| pad(a).position.distance(pad(b).position);
        let (pads, net) = joined.min_by(|(a, _), (b, _)| length(*a).total_cmp(&length(*b)))?;
        self.connection = Some(pads);
        self.nets = NetSelect::Nets(vec![net]);
        Some(net)
    }
}
