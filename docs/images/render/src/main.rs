//! Draws the pictures of the README: the board of the tests, before and after routing.
//!
//! Usage: `render-docs-images <output folder>`, see `docs/images/README.md`.

#[path = "../../../../crates/pcb-autorouter/tests/demo/mod.rs"]
mod demo;

use std::error::Error;
use std::path::Path;

use ecad_model::board::Board;
use ecad_model::layer::Layer;
use ecad_raster::{CaptureRequest, FrameSpec, ImageSpec, capture};
use pcb_autorouter::board::Plan;
use pcb_autorouter::route;

fn main() -> Result<(), Box<dyn Error>> {
    let out = std::env::args()
        .nth(1)
        .ok_or("usage: render-docs-images <output folder>")?;
    let out = Path::new(&out);
    let mut board = demo::board();
    draw(&board, &[], &out.join("open.png"))?;

    let plan = Plan::new(&board, &demo::options())?;
    let reply = route(&plan.request)?;
    for net in &reply.unresolved {
        println!("{} stays open: {}", net.net, net.reason);
    }
    plan.apply(&mut board, &reply);
    println!("{} tracks, {} vias", board.tracks.len(), board.vias.len());
    draw(&board, &[], &out.join("routed.png"))?;
    draw(&board, &["+3V3"], &out.join("supply.png"))
}

/// The outer copper layers, with some nets in full colour.
fn draw(board: &Board, nets: &[&str], file: &Path) -> Result<(), Box<dyn Error>> {
    let nets = (0..board.nets.len())
        .filter(|&i| nets.contains(&board.nets[i].name.as_str()))
        .collect();
    let request = CaptureRequest {
        frame: FrameSpec {
            margin_mm: 0.8,
            max_width: 1400,
            max_height: 1200,
            ..FrameSpec::default()
        },
        images: vec![ImageSpec {
            layers: Some(vec![
                Layer::TOP_COPPER,
                Layer::BOTTOM_COPPER,
                Layer::BoardOutline,
            ]),
            nets,
            ..ImageSpec::default()
        }],
    };
    let captured = capture(board, &request).map_err(|e| format!("{e:?}"))?;
    std::fs::write(
        file,
        captured.images[0].to_png().map_err(|e| format!("{e:?}"))?,
    )?;
    println!("{}", file.display());
    Ok(())
}
