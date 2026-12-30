//! Which nets a call routes.

use std::cell::LazyCell;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use ecad_model::board::{Board, Net, NetId};
use ecad_model::length::{infer_diff_pairs, is_power_net};
use ecad_model::nets::is_ground;
use serde::{Deserialize, Serialize};

use super::{BoardOptions, NetRule};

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
    /// The kind of every net of a board by its name, by net id. See [`BoardOptions::net_kinds`].
    pub fn all(board: &Board) -> Vec<Self> {
        let inferred = board.diff_pairs.is_empty().then(|| infer_diff_pairs(board));
        let pairs = inferred.as_ref().unwrap_or(&board.diff_pairs);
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
                } else if is_power_net(&net.name, None)
                    || (net.all_classes()).any(|class| is_power_net("", Some(class)))
                {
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

    /// The nets of a board that it has, in the order of the board. What they are for comes from their names; see
    /// [`BoardOptions::chosen`].
    pub fn nets(&self, board: &Board) -> Vec<NetId> {
        self.selected(board, || NetKind::all(board))
    }

    fn selected(&self, board: &Board, classify: impl FnOnce() -> Vec<NetKind>) -> Vec<NetId> {
        // Inferring pairs and classifying every net is only needed for a choice by kind.
        let kinds = LazyCell::new(classify);
        self.find_with(board, &|| kinds.as_slice())
            .into_iter()
            .collect()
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
            let within = UnmatchedIn::Nets;
            return vec![Unmatched { what, within, name }];
        }
        Vec::new()
    }

    pub(super) fn find(&self, board: &Board, kinds: &[NetKind]) -> BTreeSet<NetId> {
        self.find_with(board, &|| kinds)
    }

    fn find_with<'a>(
        &self,
        board: &Board,
        kinds: &'a dyn Fn() -> &'a [NetKind],
    ) -> BTreeSet<NetId> {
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
                    let names = names(&board.nets[net].name);
                    distinct(&names).iter().any(|name| matches(pattern, name))
                })
                .collect(),
            Self::Class(pattern) => all
                .filter(|&net| {
                    let mut classes = board.nets[net].all_classes();
                    classes.any(|class| matches(pattern, class))
                })
                .collect(),
            Self::Kind(kind) => {
                let kinds = kinds();
                all.filter(|&net| kinds[net] == *kind).collect()
            }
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
                .flat_map(|part| part.find_with(board, kinds))
                .collect(),
            Self::Every(parts) => {
                let Some((first, rest)) = parts.split_first() else {
                    return all.collect();
                };
                let mut nets = first.find_with(board, kinds);
                for part in rest {
                    if nets.is_empty() {
                        break;
                    }
                    let found = part.find_with(board, kinds);
                    nets.retain(|net| found.contains(net));
                }
                nets
            }
            Self::Not(part) => {
                let found = part.find_with(board, kinds);
                all.filter(|net| !found.contains(net)).collect()
            }
        }
    }
}

/// What a pattern of a [`NetSelect`] is compared with.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum UnmatchedKind {
    /// Names of nets, by [`NetSelect::Name`].
    Name,
    /// Names of net classes, by [`NetSelect::Class`].
    Class,
    /// Designators of parts, by [`NetSelect::Component`].
    Component,
}

/// The field of [`BoardOptions`] that a name is in.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum UnmatchedIn {
    /// [`BoardOptions::nets`], or any other [`NetSelect`].
    Nets,
    /// [`BoardOptions::movable`].
    Movable,
    /// [`BoardOptions::net_rules`].
    NetRules,
    /// [`BoardOptions::class_rules`]. The design rules of a board can have classes without nets.
    ClassRules,
    /// [`BoardOptions::class_gaps`].
    ClassGaps,
    /// [`BoardOptions::class_order`].
    ClassOrder,
    /// [`BoardOptions::impedance`].
    Impedance,
}

/// A name or pattern in the options that no net of the board fits. Its text says so: `no net is called DDR_X*`.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Serialize)]
pub struct Unmatched {
    /// What the pattern is for.
    pub what: UnmatchedKind,
    /// Where it is.
    pub within: UnmatchedIn,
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

impl BoardOptions {
    /// The kind of every net of a board, by net id: that of [`kinds`](Self::kinds), else what its name says.
    pub fn net_kinds(&self, board: &Board) -> Vec<NetKind> {
        let mut kinds = NetKind::all(board);
        for (&net, &kind) in &self.kinds {
            if let Some(own) = kinds.get_mut(net) {
                *own = kind;
            }
        }
        kinds
    }

    /// The nets of a board that [`nets`](Self::nets) has, in the order of the board.
    pub fn chosen(&self, board: &Board) -> Vec<NetId> {
        self.nets.selected(board, || self.net_kinds(board))
    }

    /// The names, classes and parts in these options that no net of the board has: typing errors, most likely. With a
    /// [`connection`](Self::connection), those in `nets` do not count.
    pub fn unmatched(&self, board: &Board) -> Vec<Unmatched> {
        let nets = self.connection.is_none().then_some(&self.nets);
        let movable = self.movable.as_ref().map(|movable| &movable.nets);
        let net = |name: &String| NetSelect::Name(name.clone());
        let class = |name: &String| NetSelect::Class(name.clone());
        let choices = nets
            .map(|choice| (UnmatchedIn::Nets, choice.clone()))
            .into_iter()
            .chain(movable.map(|choice| (UnmatchedIn::Movable, choice.clone())))
            .chain((self.net_rules.keys()).map(|name| (UnmatchedIn::NetRules, net(name))))
            .chain((self.class_rules.keys()).map(|name| (UnmatchedIn::ClassRules, class(name))))
            .chain((self.class_gaps.keys()).map(|name| (UnmatchedIn::ClassGaps, class(name))))
            .chain((self.class_order.iter()).map(|name| (UnmatchedIn::ClassOrder, class(name))))
            .chain((self.impedance.keys()).map(|name| (UnmatchedIn::Impedance, net(name))));
        let found = choices.map(|(within, choice)| {
            let found = choice.unmatched(board).into_iter();
            found.map(move |other| Unmatched { within, ..other })
        });
        found.flatten().collect()
    }

    /// The sizes of a net: its own, else those of the first of its classes that has some.
    pub(super) fn sizes(&self, net: &Net) -> NetRule {
        let of_class = || (net.all_classes()).find_map(|class| find(&self.class_rules, &[class]));
        *find(&self.net_rules, &names(&net.name))
            .or_else(of_class)
            .unwrap_or(&self.rules)
    }
}

/// The whole name of a net, and the part of it after the last `/`.
pub(super) fn names(net: &str) -> [&str; 2] {
    [net, net.rsplit('/').next().unwrap_or(net)]
}

fn distinct<'a>(names: &'a [&'a str]) -> &'a [&'a str] {
    match names {
        [full, short] if full == short => std::slice::from_ref(full),
        _ => names,
    }
}

/// The entry for the first of these names that has one, else that of the longest pattern that fits one.
pub(super) fn find<'a, T>(entries: &'a BTreeMap<String, T>, names: &[&str]) -> Option<&'a T> {
    let names = distinct(names);
    let own = names.iter().find_map(|name| entries.get(*name));
    own.or_else(|| {
        let fits = |pattern: &String| names.iter().any(|name| matches(pattern, name));
        let fitting = entries.iter().filter(|(pattern, _)| fits(pattern));
        let letters = |pattern: &String| pattern.chars().filter(|c| !"*?".contains(*c)).count();
        let longest = fitting.max_by_key(|(pattern, _)| letters(pattern));
        longest.map(|(_, entry)| entry)
    })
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
    let mut classes = net.all_classes().map(str::to_ascii_lowercase);
    clock
        .split(|c: char| !c.is_ascii_alphanumeric())
        .map(|word| word.trim_end_matches(|c: char| c.is_ascii_digit()))
        .any(|word| matches!(word, "CLK" | "SCLK" | "SCK" | "MCLK"))
        || classes.any(|class| {
            [
                "fast",
                "highspeed",
                "high speed",
                "high_speed",
                "high-speed",
                "clock",
            ]
            .iter()
            .any(|word| class.contains(word))
        })
}

/// Whether a text fits a pattern with `*` and `?`.
pub(super) fn matches(mut pattern: &str, mut text: &str) -> bool {
    if !pattern.contains(['*', '?']) {
        return pattern == text;
    }
    let mut retry = None;
    while let Some(c) = text.chars().next() {
        let next = &text[c.len_utf8()..];
        if let Some(rest) = pattern.strip_prefix('*') {
            // Try the empty match first. On a mismatch, extend this star by one character.
            retry = Some((pattern, next));
            pattern = rest;
        } else if let Some(rest) = pattern
            .strip_prefix('?')
            .or_else(|| pattern.strip_prefix(c))
        {
            pattern = rest;
            text = next;
        } else if let Some(saved) = retry {
            (pattern, text) = saved;
        } else {
            return false;
        }
    }
    pattern.trim_start_matches('*').is_empty()
}

#[cfg(test)]
mod tests {
    use super::{Board, BoardOptions, Net, NetKind, NetSelect, infer_diff_pairs, matches};

    // AR-BRD-9, AR-BRD-11, AR-BRD-15
    #[test]
    fn nested_choices_keep_board_order_with_inferred_and_listed_pairs() {
        let names = [
            "GND", "D1", "/amp/D0", "CLK", "/amp/β", "LANE_P", "LANE_N", "OTHER",
        ];
        let choice = NetSelect::names(["D?", "/amp/β", "LANE_*", "CLK", "GND"]).except(
            NetSelect::Any(vec![
                NetSelect::Kind(NetKind::Ground),
                NetSelect::Kind(NetKind::Pair),
            ]),
        );
        let options = BoardOptions {
            nets: choice,
            kinds: [(0, NetKind::Ground)].into(),
            ..BoardOptions::default()
        };
        for subset in 0..1_usize << names.len() {
            let mut board = Board::default();
            for (i, name) in names.iter().enumerate() {
                if subset & (1 << i) != 0 {
                    board.nets.push(Net::new(*name));
                }
            }
            let paired =
                board.net_by_name("LANE_P").is_some() && board.net_by_name("LANE_N").is_some();
            let mut expected = Vec::new();
            for (i, net) in board.nets.iter().enumerate() {
                let name = net.name.as_str();
                if matches!(name, "D1" | "/amp/D0" | "/amp/β" | "CLK")
                    || !paired && matches!(name, "LANE_P" | "LANE_N")
                {
                    expected.push(i);
                }
            }
            assert_eq!(options.nets.nets(&board), expected, "{subset}");
            board.diff_pairs = infer_diff_pairs(&board);
            assert_eq!(options.nets.nets(&board), expected, "{subset}");
            expected.retain(|&net| net != 0);
            assert_eq!(options.chosen(&board), expected, "{subset}");
        }
    }

    // AR-BRD-15
    #[test]
    fn every_starts_with_all_nets_and_stops_at_an_empty_intersection() {
        let board = Board {
            nets: vec![Net::new("/amp/β"), Net::new("β")],
            ..Board::default()
        };
        assert_eq!(NetSelect::Every(vec![]).nets(&board), [0, 1]);
        let choice = NetSelect::Every(vec![
            NetSelect::Name("β".into()),
            NetSelect::Name("missing".into()),
            NetSelect::Kind(NetKind::Signal),
        ]);
        let mut classified = false;
        let result = choice.selected(&board, || {
            classified = true;
            NetKind::all(&board)
        });
        assert_eq!(result, [] as [usize; 0]);
        assert!(!classified);
    }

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
            ("R?", "RΩ", true),
            ("R??", "RΩ", false),
            ("Σ", "Σ", true),
            ("Σ", "σ", false),
            ("d0", "D0", false),
        ] {
            assert_eq!(matches(pattern, text), expected, "{pattern} {text}");
        }
    }

    /// AR-BRD-15
    #[test]
    fn wildcard_choices_agree_with_trying_every_star_length() {
        fn fits(pattern: &[char], text: &[char]) -> bool {
            match pattern {
                [] => text.is_empty(),
                ['*', rest @ ..] => (0..=text.len()).any(|i| fits(rest, &text[i..])),
                [c, rest @ ..] => text
                    .split_first()
                    .is_some_and(|(head, tail)| (*c == '?' || c == head) && fits(rest, tail)),
            }
        }

        let mut words = vec![String::new()];
        let mut start = 0;
        for _ in 0..4 {
            let end = words.len();
            for i in start..end {
                for c in ['a', 'Ω', '*', '?'] {
                    words.push(format!("{}{c}", words[i]));
                }
            }
            start = end;
        }
        for names in words.chunks(9) {
            let board = Board {
                nets: names.iter().map(Net::new).collect(),
                ..Board::default()
            };
            let texts: Vec<Vec<char>> = names.iter().map(|s| s.chars().collect()).collect();
            for word in &words {
                let pattern: Vec<_> = word.chars().collect();
                let expected: Vec<_> = texts
                    .iter()
                    .enumerate()
                    .filter_map(|(i, text)| fits(&pattern, text).then_some(i))
                    .collect();
                assert_eq!(
                    NetSelect::Name(word.clone()).nets(&board),
                    expected,
                    "{word:?} {names:?}"
                );
            }
        }
    }
}
