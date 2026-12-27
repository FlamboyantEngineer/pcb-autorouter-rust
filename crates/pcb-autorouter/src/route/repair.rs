use std::ops::Range;

use super::{Bounds, Copper, Hash, Net, Point, Request, Track, component, cross};

#[derive(Clone)]
pub(super) struct Branch {
    pub groups: [usize; 2],
    pub tracks: Range<usize>,
    pub vias: Range<usize>,
    pub breakouts: Range<usize>,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(super) struct Displacement {
    pub net: usize,
    pub branch: Option<usize>,
}

impl Copper {
    pub(super) fn sizes(&self) -> [usize; 3] {
        [self.tracks.len(), self.vias.len(), self.breakouts.len()]
    }

    pub(super) fn record_branch(
        &mut self,
        groups: [usize; 2],
        [tracks, vias, breakouts]: [usize; 3],
    ) {
        self.branches.push(Branch {
            groups,
            tracks: tracks..self.tracks.len(),
            vias: vias..self.vias.len(),
            breakouts: breakouts..self.breakouts.len(),
        });
    }

    pub(super) fn separate_branch(&self, branch: usize) -> (Self, Self) {
        (
            self.with_branches(|index| index != branch),
            self.with_branches(|index| index == branch),
        )
    }

    /// The copper of some of the branches.
    pub(super) fn with_branches(&self, keep: impl Fn(usize) -> bool) -> Self {
        let mut kept = Self::default();
        for (_, row) in self.branches.iter().enumerate().filter(|row| keep(row.0)) {
            let start = kept.sizes();
            kept.tracks
                .extend_from_slice(&self.tracks[row.tracks.clone()]);
            kept.vias.extend_from_slice(&self.vias[row.vias.clone()]);
            kept.breakouts
                .extend_from_slice(&self.breakouts[row.breakouts.clone()]);
            kept.record_branch(row.groups, start);
        }
        kept
    }
}

// A detailed path between the removed branch's two logical groups can still
// leave another branch detached if it formerly touched that path. Verify the
// complete replacement against every original native terminal group.
pub(super) fn all_groups_connected(request: &Request, net: &Net, copper: &Copper) -> bool {
    const MAX_TRACKS: usize = 768;
    const MAX_VIAS: usize = 256;
    const MAX_TERMINALS: usize = 4096;
    if copper.tracks.len() > MAX_TRACKS
        || copper.vias.len() > MAX_VIAS
        || net.groups.iter().map(Vec::len).sum::<usize>() > MAX_TERMINALS
    {
        return false;
    }
    let track_offset = net.groups.len();
    let via_offset = track_offset + copper.tracks.len();
    let mut parent: Vec<_> = (0..via_offset + copper.vias.len()).collect();
    for (i, track) in copper.tracks.iter().enumerate() {
        for (j, other) in copper.tracks[..i].iter().enumerate() {
            if track.layer == other.layer && intersects(track, other) {
                join(&mut parent, i + track_offset, j + track_offset);
            }
        }
        for (via_index, via) in copper.vias.iter().enumerate() {
            if on_track(via.at, track) {
                join(&mut parent, i + track_offset, via_index + via_offset);
            }
        }
    }
    for (group, terminals) in net.groups.iter().enumerate() {
        for terminal in terminals {
            let position = terminal.position();
            let native_barrel = terminal.via_only
                && request
                    .drills
                    .iter()
                    .any(|drill| drill.reusable && drill.net == net.name && drill.at == position);
            for (track_index, track) in copper.tracks.iter().enumerate() {
                if (native_barrel || terminal.layers.contains(&track.layer))
                    && on_track(position, track)
                {
                    join(&mut parent, group, track_index + track_offset);
                }
            }
            for (via_index, via) in copper.vias.iter().enumerate() {
                if via.at == position {
                    join(&mut parent, group, via_index + via_offset);
                }
            }
        }
    }
    let first = component(&mut parent, 0);
    (1..net.groups.len()).all(|group| component(&mut parent, group) == first)
}

fn join(parent: &mut [usize], a: usize, b: usize) {
    let a = component(parent, a);
    let b = component(parent, b);
    parent[a] = b;
}

fn on_track(point: Point, track: &Track) -> bool {
    Bounds::between(track.start, track.end).contains(point)
        && cross(track.start, track.end, point) == 0
}

fn intersects(a: &Track, b: &Track) -> bool {
    if [b.start, b.end].into_iter().any(|point| on_track(point, a))
        || [a.start, a.end].into_iter().any(|point| on_track(point, b))
    {
        return true;
    }
    let opposite = |a: i128, b: i128| a.signum() * b.signum() == -1;
    opposite(cross(a.start, a.end, b.start), cross(a.start, a.end, b.end))
        && opposite(cross(b.start, b.end, a.start), cross(b.start, b.end, a.end))
}
