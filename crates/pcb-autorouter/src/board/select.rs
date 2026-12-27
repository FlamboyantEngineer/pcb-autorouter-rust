//! Which nets a call routes.

use std::collections::BTreeSet;
use std::fmt;

use ecad_model::board::{Board, NetId};
use ecad_model::length::{infer_diff_pairs, is_power_net};
use ecad_model::nets::is_ground;
use serde::{Deserialize, Serialize};

/// What a net is for, by its name and its class.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum NetKind {
    /// `GND`, `AGND`, `GND1`, `VSSA`, `EARTH` and the like, see [`is_ground`].
    Ground,
    /// Any other rail, such as `+3V3` or `VBUS`.
    Supply,
    /// Half of a differential pair.
    Pair,
    /// A clock, or a net whose class has `fast`, `high speed` or `clock` in its name.
    Fast,
    /// Everything else.
    Signal,
}

impl NetKind {
    /// The kind of every net of a board, by net id.
    pub fn all(board: &Board) -> Vec<Self> {
        let pairs = if board.diff_pairs.is_empty() {
            infer_diff_pairs(board)
        } else {
            board.diff_pairs.clone()
        };
        let paired: BTreeSet<NetId> = pairs
            .iter()
            .flat_map(|pair| [pair.positive, pair.negative])
            .collect();
        board
            .nets
            .iter()
            .enumerate()
            .map(|(id, net)| {
                if is_ground(&net.name) {
                    Self::Ground
                } else if is_power_net(&net.name, net.class.as_deref()) {
                    Self::Supply
                } else if paired.contains(&id) {
                    Self::Pair
                } else if is_fast(board, id) {
                    Self::Fast
                } else {
                    Self::Signal
                }
            })
            .collect()
    }
}

/// A choice of nets.
///
/// ```
/// use pcb_autorouter::board::{NetKind, NetSelect};
///
/// // The memory bus without its clock.
/// let bus = NetSelect::prefix("DDR_").except(NetSelect::Kind(NetKind::Fast));
/// // Everything of one part that is not a rail.
/// let part = NetSelect::Component("U3".into())
///     .except(NetSelect::Any(vec![
///         NetSelect::Kind(NetKind::Ground),
///         NetSelect::Kind(NetKind::Supply),
///     ]));
/// # let _ = (bus, part);
/// ```
///
/// As JSON it is `"all"`, or an object with the kind of choice in lower case:
/// `{"any": [{"name": "DDR_*"}, {"kind": "fast"}]}`.
#[derive(Clone, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum NetSelect {
    /// All nets.
    #[default]
    All,
    /// These nets.
    Nets(Vec<NetId>),
    /// Nets by name. `*` stands for any text and `?` for one character. The name can be the whole one or the
    /// part after the last `/`, so `D?` finds `/cpu/D0` too.
    Name(String),
    /// Nets by the name of their class, with `*` and `?` as in [`Name`](Self::Name).
    Class(String),
    /// Nets by what they are for.
    Kind(NetKind),
    /// Nets with a pad on a part, by its designator, with `*` and `?`.
    Component(String),
    /// Nets that at least one of these has.
    Any(Vec<NetSelect>),
    /// Nets that each of these has.
    Every(Vec<NetSelect>),
    /// The nets that this does not have.
    Not(Box<NetSelect>),
}

impl NetSelect {
    /// Nets whose name, or the part of it after the last `/`, starts with this.
    pub fn prefix(prefix: &str) -> Self {
        Self::Name(format!("{prefix}*"))
    }

    /// Nets by several names, as in [`Name`](Self::Name).
    pub fn names<S: Into<String>>(names: impl IntoIterator<Item = S>) -> Self {
        Self::Any(
            names
                .into_iter()
                .map(|name| Self::Name(name.into()))
                .collect(),
        )
    }

    /// These nets without the others.
    #[must_use]
    pub fn except(self, others: Self) -> Self {
        Self::Every(vec![self, Self::Not(Box::new(others))])
    }

    /// The nets of a board that it has, in the order of the board.
    pub fn nets(&self, board: &Board) -> Vec<NetId> {
        let kinds = NetKind::all(board);
        self.find(board, &kinds).into_iter().collect()
    }

    /// The names, classes and parts in this choice, also those it leaves out, that no net of the board has: typing
    /// errors, most likely. In the order of the choice.
    pub fn unmatched(&self, board: &Board) -> Vec<Unmatched> {
        let (what, name) = match self {
            Self::All | Self::Nets(_) | Self::Kind(_) => return Vec::new(),
            Self::Any(parts) | Self::Every(parts) => {
                let parts = parts.iter();
                return parts.flat_map(|part| part.unmatched(board)).collect();
            }
            Self::Not(part) => return part.unmatched(board),
            Self::Name(name) => (UnmatchedKind::Name, name),
            Self::Class(name) => (UnmatchedKind::Class, name),
            Self::Component(name) => (UnmatchedKind::Component, name),
        };
        // None of these three looks at the kinds.
        if self.find(board, &[]).is_empty() {
            let name = name.clone();
            return vec![Unmatched { what, name }];
        }
        Vec::new()
    }

    fn find(&self, board: &Board, kinds: &[NetKind]) -> BTreeSet<NetId> {
        let all = 0..board.nets.len();
        match self {
            Self::All => all.collect(),
            Self::Nets(nets) => nets
                .iter()
                .copied()
                .filter(|net| all.contains(net))
                .collect(),
            Self::Name(pattern) => all
                .filter(|&net| {
                    let name = &board.nets[net].name;
                    matches(pattern, name)
                        || name
                            .rsplit_once('/')
                            .is_some_and(|(_, last)| matches(pattern, last))
                })
                .collect(),
            Self::Class(pattern) => all
                .filter(|&net| {
                    let class = board.nets[net].class.as_deref();
                    class.is_some_and(|class| matches(pattern, class))
                })
                .collect(),
            Self::Kind(kind) => all.filter(|&net| kinds[net] == *kind).collect(),
            Self::Component(pattern) => board
                .pads
                .iter()
                .filter(|pad| {
                    pad.component
                        .and_then(|part| board.components.get(part))
                        .is_some_and(|part| matches(pattern, &part.designator))
                })
                .filter_map(|pad| pad.net)
                .filter(|net| all.contains(net))
                .collect(),
            Self::Any(parts) => parts
                .iter()
                .flat_map(|part| part.find(board, kinds))
                .collect(),
            Self::Every(parts) => {
                let mut nets: BTreeSet<NetId> = all.collect();
                for part in parts {
                    let found = part.find(board, kinds);
                    nets.retain(|net| found.contains(net));
                }
                nets
            }
            Self::Not(part) => {
                let found = part.find(board, kinds);
                all.filter(|net| !found.contains(net)).collect()
            }
        }
    }
}

/// What a pattern of a [`NetSelect`] is compared with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnmatchedKind {
    /// Names of nets, by [`NetSelect::Name`].
    Name,
    /// Names of net classes, by [`NetSelect::Class`].
    Class,
    /// Designators of parts, by [`NetSelect::Component`].
    Component,
}

/// A pattern of a [`NetSelect`] that no net of the board fits. Its text says so: `no net is called DDR_X*`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Unmatched {
    /// What the pattern is for.
    pub what: UnmatchedKind,
    /// The pattern.
    pub name: String,
}

impl fmt::Display for Unmatched {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let what = match self.what {
            UnmatchedKind::Name => "is called",
            UnmatchedKind::Class => "is in the class",
            UnmatchedKind::Component => "is on the part",
        };
        write!(f, "no net {what} {}", self.name)
    }
}

impl From<Vec<NetId>> for NetSelect {
    fn from(nets: Vec<NetId>) -> Self {
        Self::Nets(nets)
    }
}

/// Whether a net is a clock or in a fast class.
pub(super) fn is_fast(board: &Board, net: NetId) -> bool {
    let net = &board.nets[net];
    let name = net.name.rsplit('/').next().unwrap_or_default();
    let clock = name.to_ascii_uppercase();
    let class = net
        .class
        .as_deref()
        .unwrap_or_default()
        .to_ascii_lowercase();
    clock
        .split('_')
        .any(|word| matches!(word, "CLK" | "SCLK" | "SCK" | "MCLK"))
        || [
            "fast",
            "highspeed",
            "high speed",
            "high_speed",
            "high-speed",
            "clock",
        ]
        .iter()
        .any(|word| class.contains(word))
}

/// Whether a text fits a pattern with `*` and `?`.
fn matches(pattern: &str, text: &str) -> bool {
    let (pattern, text): (Vec<char>, Vec<char>) =
        (pattern.chars().collect(), text.chars().collect());
    let (mut at, mut from) = (0, 0);
    // Where the last star is, and the text it stands for so far.
    let mut star: Option<(usize, usize)> = None;
    while from < text.len() {
        match pattern.get(at) {
            Some('*') => {
                star = Some((at, from));
                at += 1;
            }
            Some(&c) if c == '?' || c == text[from] => {
                at += 1;
                from += 1;
            }
            _ => {
                let Some((position, end)) = star else {
                    return false;
                };
                star = Some((position, end + 1));
                at = position + 1;
                from = end + 1;
            }
        }
    }
    pattern[at..].iter().all(|&c| c == '*')
}

#[cfg(test)]
mod tests {
    use super::matches;

    #[test]
    fn patterns() {
        for (pattern, text, expected) in [
            ("D?", "D0", true),
            ("D?", "D10", false),
            ("D*", "D", true),
            ("*_P", "USB_D_P", true),
            ("*_P", "USB_P_N", false),
            ("a*b*c", "a-b-b-c", true),
            ("", "", true),
            ("", "x", false),
            ("**", "é", true),
            ("d0", "D0", false),
        ] {
            assert_eq!(matches(pattern, text), expected, "{pattern} {text}");
        }
    }
}
