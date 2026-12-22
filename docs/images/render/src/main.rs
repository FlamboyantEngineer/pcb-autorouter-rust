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
use pcb_autorouter::board::{Plan, Pour, add_pours, fill_pours};
use pcb_autorouter::route;

fn main() -> Result<(), Box<dyn Error>> {
    let out = std::env::args()
        .nth(1)
        .ok_or("usage: render-docs-images <output folder>")?;
    let out = Path::new(&out);
    let mut board = demo::board();
    let outer = [Layer::TOP_COPPER, Layer::BOTTOM_COPPER];
    draw(&board, &outer, &[], &out.join("open.png"))?;

    let plan = Plan::new(&board, &demo::options())?;
    let reply = route(&plan.request)?;
    for net in &reply.unresolved {
        println!("{} stays open: {}", net.net, net.reason);
    }
    plan.apply(&mut board, &reply);
    println!("{} tracks, {} vias", board.tracks.len(), board.vias.len());
    draw(&board, &outer, &[], &out.join("routed.png"))?;
    draw(&board, &outer, &["+3V3"], &out.join("supply.png"))?;

    let ground = board.nets.iter().position(|net| net.name == "GND");
    let pour = Pour::plane(Layer::TOP_COPPER, ground.ok_or("no ground")?);
    add_pours(&mut board, &[pour], &demo::options())?;
    fill_pours(&mut board, &demo::options())?;
    draw(&board, &outer[..1], &[], &out.join("poured.png"))
}

/// Copper layers, with some nets in full colour.
fn draw(board: &Board, layers: &[Layer], nets: &[&str], file: &Path) -> Result<(), Box<dyn Error>> {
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
            layers: Some([layers, &[Layer::BoardOutline]].concat()),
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
