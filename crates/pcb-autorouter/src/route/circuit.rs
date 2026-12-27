use crate::protocol::DecouplingStatus;

use super::{
    Bounds, Copper, DecouplingResult, Error, Geometry, Grid, HashSet, Instant, Job, Net, Request,
    Search, Terminal, accept_path, anchors, component, group_distance, route_window,
};

const CIRCUIT_WINDOW_NODES: usize = 30_000;
/// Searches that each pair, and each island on its way to the rail, has for itself.
const CIRCUIT_ATTEMPTS_EACH: usize = 8;
/// Further searches that the pairs of a net share, so that blocked ones stay cheap.
const CIRCUIT_ATTEMPTS_SHARED: usize = 96;
const LOCAL_DISTANCE_NM: i64 = 12_000_000;

/// The groups of a net after its supply pins and capacitors are joined.
pub(super) struct Circuit {
    pub(super) groups: Vec<Vec<Terminal>>,
    pub(super) stranded: Vec<Island>,
}

/// Joined pads that no short way with one via takes to the rail.
pub(super) struct Island {
    pub(super) terminals: Vec<Terminal>,
    /// Its pairs in `Copper::decoupling`.
    pub(super) reports: Vec<usize>,
}

struct CircuitSearch<'a, 'b> {
    request: &'a Request,
    net: &'a Net,
    bounds: Bounds,
    layers: &'b [usize],
    geometry: &'b mut Geometry<'a>,
    copper: &'b mut Copper,
    deadline: Instant,
    attempts: usize,
    shared_attempts: usize,
}

impl Job {
    #[expect(
        clippy::too_many_arguments,
        reason = "the job, the net and the copper it grows"
    )]
    pub(super) fn prepare_circuit<'a>(
        &mut self,
        request: &'a Request,
        net: &'a Net,
        bounds: Bounds,
        layers: &[usize],
        geometry: &mut Geometry<'a>,
        copper: &mut Copper,
        deadline: Instant,
    ) -> Result<Option<Circuit>, Error> {
        if net.decoupling.is_empty() {
            return Ok(None);
        }
        CircuitSearch {
            request,
            net,
            bounds,
            layers,
            geometry,
            copper,
            deadline,
            attempts: 0,
            shared_attempts: CIRCUIT_ATTEMPTS_SHARED,
        }
        .prepare(self)
        .map(Some)
    }
}

fn pad_group(groups: &[Vec<Terminal>], id: &str) -> Option<(usize, Vec<Terminal>)> {
    groups.iter().enumerate().find_map(|(index, group)| {
        let terminals: Vec<_> = group
            .iter()
            .filter(|port| !port.via_only && port.pad_id.as_deref() == Some(id))
            .cloned()
            .collect();
        (!terminals.is_empty()).then_some((index, terminals))
    })
}

impl CircuitSearch<'_, '_> {
    fn prepare(&mut self, router: &mut Job) -> Result<Circuit, Error> {
        let mut groups = self.net.groups.clone();
        let mut parents: Vec<_> = (0..groups.len()).collect();
        let mut local = Vec::new();
        for pair in &self.net.decoupling {
            self.attempts = CIRCUIT_ATTEMPTS_EACH;
            let mut result = DecouplingResult {
                net: self.net.name.clone(),
                id: pair.id.clone(),
                ic_pad_id: pair.ic_pad_id.clone(),
                capacitor_pad_id: pair.capacitor_pad_id.clone(),
                status: DecouplingStatus::LocalFailed,
                layer: None,
                direct_tracks: Vec::new(),
                rail_vias: Vec::new(),
                reason: Some("no bounded clearance-safe direct same-layer path".to_owned()),
            };
            let before = self.copper.tracks.len();
            if let (Some((a, source)), Some((b, target))) = (
                pad_group(&self.net.groups, &pair.ic_pad_id),
                pad_group(&self.net.groups, &pair.capacitor_pad_id),
            ) {
                if group_distance(&source, &target) <= LOCAL_DISTANCE_NM {
                    result.layer = self.same_layer(router, &source, &target, false)?;
                }
                if result.layer.is_some() && self.copper.tracks.len() > before {
                    result.status = DecouplingStatus::Connected;
                    result.reason = None;
                    result.direct_tracks = self.copper.tracks[before..].to_vec();
                    let a = component(&mut parents, a);
                    let b = component(&mut parents, b);
                    if a != b {
                        let joined = std::mem::take(&mut groups[b]);
                        groups[a].extend(joined);
                        parents[b] = a;
                    }
                    local.push((a, self.copper.decoupling.len()));
                } else if a == b {
                    result.status = DecouplingStatus::AlreadyConnected;
                    result.reason = Some(
                        "native group is connected; no new direct local path was proven".to_owned(),
                    );
                }
            } else {
                result.reason =
                    Some("one or both specified physical pads lack a captured terminal".to_owned());
            }
            self.copper.decoupling.push(result);
        }

        let mut islands: Vec<_> = local
            .into_iter()
            .map(|(group, report)| (component(&mut parents, group), report))
            .collect();
        islands.sort_unstable();
        let paired_pads: HashSet<_> = self
            .net
            .decoupling
            .iter()
            .flat_map(|pair| [pair.ic_pad_id.as_str(), pair.capacitor_pad_id.as_str()])
            .collect();
        let external_contact = |port: &Terminal| {
            port.via_only
                || port
                    .pad_id
                    .as_deref()
                    .is_none_or(|id| !paired_pads.contains(id))
        };
        let mut rail: Vec<_> = groups
            .iter()
            .enumerate()
            .filter_map(|(index, group)| {
                (!group.is_empty()
                    && (!islands.iter().any(|&(island, _)| island == index)
                        || group.iter().any(external_contact)))
                .then_some(index)
            })
            .collect();
        if rail.is_empty() {
            // A net containing only decoupling islands still needs a common
            // root. Keep one island as the rail connection point.
            if let Some((index, _)) = groups
                .iter()
                .enumerate()
                .filter(|(_, group)| !group.is_empty())
                .max_by_key(|(_, group)| group.len())
            {
                rail.push(index);
            }
        }
        let mut stranded = Vec::new();
        for chunk in islands.chunk_by(|first, second| first.0 == second.0) {
            let island = chunk[0].0;
            if rail.contains(&island) {
                if groups[island].iter().any(external_contact) {
                    // The native component already reaches copper outside the
                    // requested pair. Continue from those existing rail contacts.
                    groups[island].retain(external_contact);
                }
                continue;
            }
            let mut targets: Vec<_> = rail
                .iter()
                .copied()
                .map(|index| (group_distance(&groups[island], &groups[index]), index))
                .collect();
            targets.sort_unstable();
            let via_start = self.copper.vias.len();
            let mut attached = false;
            self.attempts = CIRCUIT_ATTEMPTS_EACH;
            for (_, index) in targets.into_iter().take(4) {
                if self.uplink(router, &groups[island], &groups[index])? {
                    attached = true;
                    break;
                }
            }
            for &(_, report) in chunk {
                let result = &mut self.copper.decoupling[report];
                if attached {
                    result.rail_vias = self.copper.vias[via_start..].to_vec();
                } else {
                    result.status = DecouplingStatus::RailFailed;
                    result.reason = Some(
                        "direct copper retained; no clearance-safe rail connection".to_owned(),
                    );
                }
            }
            // Do not expose a merged island's pads for independent future rail
            // branches. A successful island is represented by its rail root.
            let terminals = std::mem::take(&mut groups[island]);
            if !attached {
                stranded.push(Island {
                    terminals,
                    reports: chunk.iter().map(|&(_, report)| report).collect(),
                });
            }
        }
        groups.retain(|group| !group.is_empty());
        Ok(Circuit { groups, stranded })
    }

    fn same_layer(
        &mut self,
        router: &mut Job,
        sources: &[Terminal],
        targets: &[Terminal],
        plane: bool,
    ) -> Result<Option<String>, Error> {
        let layers = self.layers.to_vec();
        for layer in layers {
            let source = self.contacts(sources, layer, false);
            let target = self.contacts(targets, layer, plane);
            if self.path(router, &source, &target, &[layer])? {
                return Ok(Some(self.request.layers[layer].clone()));
            }
        }
        Ok(None)
    }

    fn contacts(&self, ports: &[Terminal], layer: usize, plane: bool) -> Vec<Terminal> {
        ports
            .iter()
            .filter(|port| {
                if plane {
                    port.via_only && self.geometry.terminal_via_clear(self.net, port.position())
                } else {
                    !port.via_only && port.layers.contains(&self.request.layers[layer])
                }
            })
            .cloned()
            .collect()
    }

    fn uplink(
        &mut self,
        router: &mut Job,
        source: &[Terminal],
        target: &[Terminal],
    ) -> Result<bool, Error> {
        // A via beside the pads is a shorter way to the rail than a track to a distant pad.
        if self.same_layer(router, source, target, true)?.is_some()
            || self.same_layer(router, source, target, false)?.is_some()
        {
            return Ok(true);
        }
        let layers = self.layers.to_vec();
        for &from in &layers {
            let source = self.contacts(source, from, false);
            for &to in layers.iter().filter(|&&to| to != from) {
                let target = self.contacts(target, to, false);
                if self.path(router, &source, &target, &[from, to])? {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    fn path(
        &mut self,
        router: &mut Job,
        sources: &[Terminal],
        targets: &[Terminal],
        layers: &[usize],
    ) -> Result<bool, Error> {
        if sources.is_empty()
            || targets.is_empty()
            || self.attempts + self.shared_attempts == 0
            || Instant::now() >= self.deadline
        {
            return Ok(false);
        }
        let started = Instant::now();
        let (range, start, end) = route_window(sources, targets, self.request.grid_nm * 8);
        let Some(nodes) = Grid::window_nodes(
            self.bounds,
            range,
            self.request.grid_nm,
            layers.len(),
            self.request.grid_origin_nm,
        ) else {
            router.skip_window(started.elapsed().as_micros());
            return Ok(false);
        };
        if nodes > CIRCUIT_WINDOW_NODES {
            router.skip_window(started.elapsed().as_micros());
            return Ok(false);
        }
        if self.attempts > 0 {
            self.attempts -= 1;
        } else {
            self.shared_attempts -= 1;
        }
        let mut grid = Grid::build(
            self.bounds,
            range,
            self.request.grid_nm,
            layers,
            self.geometry,
            self.net,
        )
        .expect("a checked local circuit window");
        router.price_fine_grid(self.request, self.net, &mut grid);
        let mut sources = anchors(self.request, self.geometry, self.net, &grid, &start);
        let mut targets = anchors(self.request, self.geometry, self.net, &grid, &end);
        if layers.len() == 2 {
            // Anchors reporting multiple native layers still start and end on
            // the selected ordered layers, respectively.
            sources.retain(|anchor| grid.xyz(anchor.node).2 == 0);
            targets.retain(|anchor| grid.xyz(anchor.node).2 == 1);
            grid.limit_to_forward_via();
        }
        let search = Search::new(&grid, sources, targets);
        let elapsed_us = started.elapsed().as_micros();
        router.metrics.grid_prepare_us += elapsed_us;
        router.metrics.connection_attempts += 1;
        Ok(router.find(&search, elapsed_us)?.is_some_and(|path| {
            accept_path(
                self.request,
                self.net,
                &grid,
                path,
                self.copper,
                self.geometry,
            )
        }))
    }
}
