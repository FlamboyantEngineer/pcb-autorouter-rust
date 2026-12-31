//! `--board`: routes a whole board and fills its pours.

use ecad_model::board::{Board, NetId, Track, Via, Zone};
use ecad_model::geometry::Polygon;
use pcb_autorouter::board::{
    BoardOptions, OpenReason, Unmatched, electrical_report, fill_pours, route_board_with,
};
use pcb_autorouter::{CancelToken, ElectricalReport, Error, GroundViaReport, MovementEdit, Router};
use serde::{Deserialize, Serialize};

use crate::announce;

/// What the program reads.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Job {
    board: Board,
    #[serde(default)]
    options: BoardOptions,
}

/// What the program answers. Numbers of nets and zones are those of the board that it read.
#[derive(Serialize)]
pub struct Answer {
    version: u32,
    /// New tracks.
    tracks: Vec<Track>,
    /// New vias.
    vias: Vec<Via>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    ground_vias: Vec<GroundViaReport>,
    /// Tracks and vias of the board that shifted.
    moves: Vec<MovementEdit>,
    /// The new fill of each pour.
    fills: Vec<Fill>,
    /// Chosen nets that are not connected.
    open: Vec<Open>,
    /// Nets that got copper because a new track parted their pour.
    mended: Vec<NetId>,
    /// Names in the options that no net has.
    unmatched: Vec<Unmatched>,
    /// The coupling of the finished board, when the options ask for it.
    #[serde(skip_serializing_if = "Option::is_none")]
    electrical: Option<ElectricalReport>,
}

#[derive(Serialize)]
struct Fill {
    zone: usize,
    fill: Vec<Polygon>,
}

#[derive(Serialize)]
struct Open {
    net: NetId,
    name: String,
    reason: OpenReason,
    message: String,
}

pub fn route(router: &mut Router, job: Job) -> Result<Answer, Error> {
    let Job { mut board, options } = job;
    let before: Vec<Vec<Polygon>> = board.zones.iter().map(|zone| zone.fill.clone()).collect();
    let mut fill = |board: &mut Board| fill_pours(board, &options);
    let cancel = CancelToken::new();
    let routed = route_board_with(
        &mut board,
        &options,
        router,
        &cancel,
        &mut fill,
        &mut announce,
    )?;
    let name = |net: NetId| board.nets.get(net).map(|net| net.name.clone());
    let open = routed.open.into_iter().map(|open| Open {
        net: open.net,
        name: name(open.net).unwrap_or_default(),
        message: open.reason.to_string(),
        reason: open.reason,
    });
    let open = open.collect();
    let changed = |(zone, (now, before)): (usize, (Zone, Vec<Polygon>))| {
        let fill = now.fill;
        (fill != before).then_some(Fill { zone, fill })
    };
    let zones = board.zones.into_iter().zip(before).enumerate();
    Ok(Answer {
        version: 1,
        tracks: board.tracks.split_off(routed.first_track),
        vias: board.vias.split_off(routed.first_via),
        ground_vias: routed.ground_vias,
        moves: routed.reply.moves,
        fills: zones.filter_map(changed).collect(),
        open,
        mended: routed.mended,
        unmatched: routed.unmatched,
        electrical: routed.electrical,
    })
}

/// What the program answers to `--electrical`.
#[derive(Serialize)]
pub struct Coupling {
    version: u32,
    /// `None` when the options have no `electrical`.
    electrical: Option<ElectricalReport>,
}

/// Estimates the coupling on a board as it is.
pub fn electrical(job: &Job) -> Result<Coupling, Error> {
    let electrical = electrical_report(&job.board, &job.options)?;
    Ok(Coupling {
        version: 1,
        electrical,
    })
}
