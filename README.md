# PCB Autorouter Rust

[![CI](https://github.com/FlamboyantEngineer/pcb-autorouter-rust/actions/workflows/ci.yml/badge.svg)](https://github.com/FlamboyantEngineer/pcb-autorouter-rust/actions/workflows/ci.yml)

A Rust library that routes circuit boards. It takes the
[`ecad-model`](https://github.com/FlamboyantEngineer/pcb-viewer-rust) board that the KiCad and Altium readers
of this family produce, or a plain list of copper, rules and nets, and returns tracks and vias, with a reason
for every net it could not finish. It knows no design tool, has no unsafe code and also runs in a browser (WebAssembly). A small program
gives the same to other languages, as JSON.

<img src="docs/images/routed.webp" width="640" alt="A small board after routing: a square controller in the middle, tracks to a ball grid array on the right, tracks to a pin header on the left, and a differential pair to four pads at the bottom">

*Red is the top layer, blue the bottom. The two inner layers are planes for ground and supply.*

| | |
| --- | --- |
| <img src="docs/images/open.webp" width="400" alt="The same board before routing: only pads"> | <img src="docs/images/supply.webp" width="400" alt="The supply net in full colour: each supply pin runs straight to its capacitor, with one via on the way"> |
| The board as it came in. | The supply net: each pin goes to its capacitor first, and one via takes both to the plane. |

<img src="docs/images/poured.webp" width="640" alt="The top layer with a ground pour: it flows around tracks and pads of other nets, and joins the ground pads with narrow bridges">

*The top layer with a ground pour.*

[How the pictures are made](docs/images/README.md).

## What it does

| | |
| --- | --- |
| Tracks | Horizontal, vertical and 45 degrees, on a grid, with exact clearances to the copper, the board edge and other holes |
| Vias | Through all layers. Never in a pad, unless the job approves that pad |
| Ways out of pads | Along a long pad, outward from a package, or to a via between the balls of a grid array |
| Choice of nets | One connection between two pads, one net, or many by name, prefix, class, kind or part. Call it again for the next group |
| Pours | Ground planes, supplies that share a plane, and copper areas, filled with clearances and thermal reliefs |
| Check | Fills the pours again after routing, and repairs or takes back what cut a connection |
| Order | Power, then fast signals, then the others; the nets with the fewest ways out first |
| Many nets | Laid at once, crossing at first, and giving way to each other round by round until none cross |
| Differential pairs | Side by side on one layer, with limits on length and difference in length |
| Lengths | Limits for one net, or equal lengths over a group, with bumps where a net is too short |
| Impedance | One width on one layer beside a ground plane, when you give the width |
| Capacitors | Supply pin to capacitor first, then one via for both |
| No room | Takes up tracks that it laid itself, and can shift tracks and vias that the job allows to move |
| Clean-up | Fewer vias, corners and tracks where the connection stays the same |
| GPU | Optional search with DirectX 12, Vulkan or Metal |

It does not do buried or blind vias, rounded corners, or pairs and length-matched nets that change layer. It does not replace the design rule check of the design tool: run that on the
result.

## Install

The crate is not on crates.io. It finds the board model in a checkout beside it:

```sh
git clone https://github.com/FlamboyantEngineer/pcb-viewer-rust
git clone https://github.com/FlamboyantEngineer/pcb-autorouter-rust
```

```toml
[dependencies]
pcb-autorouter = { path = "../pcb-autorouter-rust/crates/pcb-autorouter" }
ecad-model = { path = "../pcb-viewer-rust/crates/ecad-model" }
```

Rust 1.95 or newer.

| Feature | Default | Adds |
| --- | --- | --- |
| `board` | yes | Jobs from boards of `ecad-model`, and pours, with `i_overlay`. Without it, `serde` is the only dependency |
| `edit` | no | `board::Autoroute`: routes for a board that may change in the design tool meanwhile, with `ecad-edit` |
| `gpu` | no | GPU search, with `wgpu` |

## Use

Route a board. The model has no widths or clearances, so they come from you.

```rust
# #[cfg(feature = "board")]
# fn main() -> Result<(), pcb_autorouter::Error> {
use ecad_model::Point;
use ecad_model::board::{Board, Net, Pad};
use ecad_model::geometry::{Contour, Size, mm};
use pcb_autorouter::board::{BoardOptions, Plan, Rules};

let mut board = Board { copper_layer_count: 2, ..Board::default() }; // or from a reader
board.outlines.push(Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0)));
board.nets.push(Net::new("CLK"));
for x in [2.0, 18.0] {
    let size = Size::new(mm(1.0), mm(1.0));
    board.pads.push(Pad { position: Point::from_mm(x, 5.0), size, net: Some(0), ..Pad::default() });
}

let options = BoardOptions {
    rules: Rules { width: mm(0.15), clearance: mm(0.15), ..Rules::default() },
    ..BoardOptions::default()
};
let plan = Plan::new(&board, &options)?;
let reply = pcb_autorouter::route(&plan.request)?;
for net in &reply.unresolved {
    println!("{} is open: {}", net.net, net.reason);
}
plan.apply(&mut board, &reply);
assert_eq!(board.tracks.len(), 1);
# Ok(())
# }
# #[cfg(not(feature = "board"))]
# fn main() {}
```

`BoardOptions` also has sizes for net classes and nets, the grid, the layers, the nets to route and what to do
with differential pairs. `Plan::skipped` names the nets that were left out.

Choose the nets of each call to route in the order you want, and make pours between two calls:

```rust
# #[cfg(feature = "board")]
# fn step(mut board: ecad_model::board::Board) -> Result<(), pcb_autorouter::Error> {
use pcb_autorouter::board::{BoardOptions, NetKind, NetSelect, Plan, add_pours, fill_pours, suggest_pours};

let mut options = BoardOptions::default();
let ground = NetSelect::Kind(NetKind::Ground);
for nets in [NetSelect::prefix("DDR_"), NetSelect::Component("U3".into()), NetSelect::All.except(ground)] {
    options.nets = nets;
    let plan = Plan::new(&board, &options)?;
    let reply = pcb_autorouter::route(&plan.request)?;
    plan.apply(&mut board, &reply);
}
let pours = suggest_pours(&board); // ground on the free layers, or your own list
add_pours(&mut board, &pours, &options)?;
fill_pours(&mut board, &options)?;
# Ok(())
# }
```

Once there are pours, `route_board` does a whole call. It fills the pours again after routing, and new tracks
that would part a pour take another way or are left out:

```rust
# #[cfg(feature = "board")]
# fn step(mut board: ecad_model::board::Board) -> Result<(), pcb_autorouter::Error> {
use pcb_autorouter::board::{BoardOptions, NetSelect, route_board};

let options = BoardOptions { nets: NetSelect::Class("SPI".into()), ..BoardOptions::default() };
for net in route_board(&mut board, &options)?.open {
    println!("{} is open: {}", board.nets[net.net].name, net.reason);
}
# Ok(())
# }
```

Or describe the job yourself, without a board.

```rust
use pcb_autorouter::{Net, Obstacle, Request, Terminal, route};

let mm = 1_000_000; // lengths are in nanometres
let top = "F.Cu".to_owned();
let edge = vec![[0, 0], [20 * mm, 0], [20 * mm, 10 * mm], [0, 10 * mm]];
let mut request = Request::new(edge, vec![top.clone(), "B.Cu".to_owned()]);
// A track of another net, right across the top.
request.obstacles.push(Obstacle {
    layer: top.clone(),
    net: "GND".to_owned(),
    polygon: vec![[10 * mm, 0], [11 * mm, 0], [11 * mm, 10 * mm], [10 * mm, 10 * mm]],
    ..Obstacle::default()
});
let end = |x, y| vec![Terminal { x_nm: x * mm, y_nm: y * mm, layers: vec![top.clone()], ..Terminal::default() }];
request.nets.push(Net {
    name: "CLK".to_owned(),
    width_nm: 200_000,
    clearance_nm: 150_000,
    via_diameter_nm: 600_000,
    via_drill_nm: 300_000,
    groups: vec![end(2, 2), end(18, 7)],
    ..Net::default()
});

let reply = route(&request)?;
assert_eq!(reply.unresolved, []);
assert_eq!(reply.vias.len(), 2); // under the GND track, on the bottom
# Ok::<(), pcb_autorouter::Error>(())
```

`Router` keeps a GPU open between jobs and tells how far a job is. `Request::time_limit_ms` or `CancelToken::finish` end a job
with the copper that is laid; `CancelToken::cancel` ends it without a reply. `Router::set_threads` limits the threads.

From another language, write the same request as JSON to the program:

```sh
python3 ../pcb-dev.py autorouter run --release --bin pcb-autorouter < request.json
```

[specs/PROGRAM.md](specs/PROGRAM.md) describes it, with a mode for many jobs in one process.

## Documentation

- [Specification](specs/README.md): how a board is read, what a job holds, the rules that every result keeps, the order, the costs
  and the limits.
- API: `python3 ../pcb-dev.py autorouter doc --no-deps --open`.
- [CI](.github/workflows/ci.yml) checks format, Clippy, tests (the GPU search too, on a software driver),
  documentation, the WebAssembly build and Rust 1.95.

## Building

### Local development

Run `python ../pcb-dev.py --help` from this checkout. With v2 installed beside
the repositories, use the following commands (`python3` on Linux and WSL).

```sh
python ../pcb-dev.py autorouter --preview check
python ../pcb-dev.py autorouter check ::: test --workspace
python ../pcb-dev.py autorouter check --workspace --all-features
python ../pcb-dev.py autorouter test -p pcb-autorouter --no-default-features ::: test -p autorouter-cli
python ../pcb-dev.py autorouter bench --workspace --no-run
```

The launcher checks disk space and locks the shared `../.pcb-cache` through the
last stage. It reuses compatible Cargo outputs across invocations and supplies
`--locked`. Launcher v2.2 makes both dev and test builds incremental with
`debug = 0`. Use `python ../pcb-dev.py autorouter --full-debug test` for breakpoints.
Inspect storage with `python ../pcb-dev.py storage`.
Release settings are unchanged. Only PCB Copilot maintains the
shared cache. If the launcher is absent, explicitly choose the cold workflow
below. Resolve safety errors before retrying.

Repeat the same check to measure warm reuse. Both the Cargo target and intermediate
directory should stay under the shared cache. The standalone tests route made-up
boards and exercise the JSON worker. The benchmark command compiles the Cargo test
harnesses in the bench profile. Keep PCBWorld data,
input boards, reference routes, measurement histories and exported replies outside
`target`. The corpus test writes a report only if `CORPUS_OUT` names a destination.
Choose a new path for each report.

The viewer runner creates a marked `.pcb-test-*` directory for synthetic file
tests. Tests hold a shared file lock. The runner removes known outputs on
success or failure and checks interrupted runs again on the next test.
Busy, redirected, unmarked or unexpected files stay in place. Only synthetic
`request.json`, `result.json` and `result.json.part` belong in a job directory.
On older runners, each test creates its own marked folder in the OS temporary
directory and checks the files before removing them on exit. An interrupted
legacy test can leave an unclaimed folder. Preserve it for inspection.

### Cold verification and CI

Use Rust 1.95 or newer and Python 3.11 or newer. Keep a checkout of
[pcb-viewer-rust](https://github.com/FlamboyantEngineer/pcb-viewer-rust) beside this one: Cargo finds
`ecad-model` there, and the build script is a launcher for the one in it. In PowerShell, use `python` in place of `python3`.

```sh
python3 -B scripts/test-clean-build.py
python3 scripts/clean-build.py --preview check --locked --workspace
python3 scripts/clean-build.py build --locked --release
python3 scripts/clean-build.py clippy --locked --workspace --all-targets -- -D warnings ::: test --locked --workspace
```

Every call starts with a clean local `target` and holds a lock until its last stage ends. `:::` separates
stages that share one cleanup, and `--preview` shows what would be cleaned. Formatting alone can use
`cargo fmt --check`. Use a real sibling checkout for the delegated runner. A
symlink or junction that redirects it stops the command before it runs.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option. Part of the grid search derives from
[KiCadRoutingTools](https://github.com/drandyhaas/KiCadRoutingTools) (MIT, Copyright (c) 2026 drandyhaas). Its
notice is in [THIRD-PARTY.md](THIRD-PARTY.md) and must go with every copy.

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion
in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above,
without any additional terms or conditions.
