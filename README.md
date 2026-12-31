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
| Differential pairs | Side by side around corners and through pairs of vias, with limits on length and difference in length |
| Ground vias | Return connections beside pair transitions and rows along both sides of selected tracks |
| Crosstalk | Extra track spacing by net and a report of close parallel runs |
| Coupling | Optional: tracks keep away from those that they would disturb, from what you know about the signals, with a report of what is left |
| Pin distances | Straight, Manhattan, 45 degree and routed lengths between two pads |
| Lengths | Limits for one net, or equal lengths over a group of nets and pairs, with meanders where one is too short |
| Impedance | A width, and a gap for pairs, on each layer beside a ground plane, when you give them |
| Capacitors | Supply pin to capacitor first, then one via for both |
| No room | Takes up tracks that it laid itself, and can shift tracks and vias that the job allows to move |
| Clean-up | Straighten zigzags, slide diagonals through gaps and shorten detours while keeping the same connections |
| GPU | Optional search with DirectX 12, Vulkan or Metal |

It does not do buried or blind vias, or rounded corners. It does not replace the design rule check of the design tool: run that on the
result.

## Install

The crate is not on crates.io. It finds the board model in a checkout beside it:

```sh
git clone https://github.com/FlamboyantEngineer/pcb-viewer-rust
git clone https://github.com/FlamboyantEngineer/pcb-autorouter-rust
cd pcb-autorouter-rust
cargo build --locked --release
```

In a project beside them:

```toml
[dependencies]
pcb-autorouter = { path = "../pcb-autorouter-rust/crates/pcb-autorouter" }
ecad-model = { path = "../pcb-viewer-rust/crates/ecad-model" }
```

Rust 1.95 or newer.

| Feature | Default | Adds |
| --- | --- | --- |
| `board` | yes | Jobs from boards of `ecad-model`, and pours, with `i_overlay`. Without it, `serde` and `ecad-model` are the only dependencies |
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
use pcb_autorouter::board::{BoardOptions, NetRule, Plan};

let mut board = Board { copper_layer_count: 2, ..Board::default() }; // or from a reader
board.outlines.push(Contour::rect(Point::ZERO, Point::from_mm(20.0, 10.0)));
board.nets.push(Net::new("CLK"));
for x in [2.0, 18.0] {
    let size = Size::new(mm(1.0), mm(1.0));
    board.pads.push(Pad { position: Point::from_mm(x, 5.0), size, net: Some(0), ..Pad::default() });
}

let options = BoardOptions {
    rules: NetRule { track_width: mm(0.15), clearance: mm(0.15), ..NetRule::default() },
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
with differential pairs. `outline` chooses one board of a panel, and `zone_pours` has the clearance and the bridges of
single pours. All of it can be read from JSON. `Plan::skipped` names the nets that were left out.

`BoardOptions::optimize` is on by default. After a complete job with no moves, the router looks for
shortcuts on ordinary signals. It counts bends at both ends of each shortcut and checks the new copper
against the board and the other routes. `Plan::apply` uses the simpler tracks automatically.
For a plain `Request`, set `optimize = true` and call `reply.apply_quality_routes()` to use the alternatives.
`reply.metrics.optimization` gives the bend counts and lengths before and after.

For tracks already on a board, enable `edit` and call `board::optimize_tracks(&snapshot, &options, &cancel)`.
Choose whole nets with `options.nets`. The router looks for shortcuts on connected signals and keeps vias
in place. It can preserve original coordinates at 1 nm resolution unless you supply an explicit `track_grid`.
Differential pairs and nets with length rules keep their routes. The router skips optimization when an
enabled length rule has ambiguous or unresolved scope. The result gives the measurements
before and after in `improved` and a reason for each net in `skipped`. Review the proposed `changes` with
`ecad_edit::preview` before applying them with `ecad_edit::run` on the same snapshot.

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
let pours = suggest_pours(&board, &options); // ground on the free layers, or your own list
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
cargo run --locked --release --bin pcb-autorouter < request.json
```

With `--board` it takes a whole board and its options and gives back tracks, vias and fills. With `--lines` it takes
many requests, one on each line. [specs/PROGRAM.md](specs/PROGRAM.md) describes it.

### Measuring pins and controlling signal spacing

Use `board::pin_distance(&board, "U1.A1", "J1.2")` or pass a JSON object with
`board`, `from` and `to` to `pcb-autorouter --pin-distance`. The result includes
the nearest distinct pads, signed offsets and straight, Manhattan and 45 degree
distances. It also gives the [routed length](specs/DISTANCES.md) through tracks
and barrels when the board has a measurable connection.

Set `track_spacing_nm` on a request or board options to give individual signals
more room. To screen a route for [close parallel runs](specs/CROSSTALK.md), use
`request.crosstalk(&reply, 800_000, 3_000_000)` or send `request`, `gap_nm`
and `min_parallel_nm` to `pcb-autorouter --crosstalk`. These example thresholds
look for at least 3 mm of same-layer tracks less than 0.8 mm apart.

### Differential pairs and RF via fences

These example `--board` options couple the board's differential pairs, ask for
a ground return within 1.5 mm of each new pair via and add two rows of ground
vias along the full length of the RF signal. Dimensions are in nanometres.

```json
{
  "pairs": {"coupled": {"gap": 200000}},
  "track_spacing_nm": {"CLK": 800000, "RF": 1000000},
  "ground_vias": {
    "net": "GND",
    "reference_layers": ["inner1_copper", "inner2_copper"],
    "diameter_nm": 600000,
    "drill_nm": 300000,
    "clearance_nm": 200000,
    "pair_max_distance_nm": 1500000,
    "fences": {"RF": {"pitch_nm": 2000000, "gap_nm": 600000}}
  }
}
```

Use `Pairs::Coupled` in Rust or list the two net names and gap in each
`Request::differential_pairs` entry. Both APIs accept the same `GroundViaRule`.
Omit `pair_max_distance_nm` for fences alone, or omit `fences` for pair returns alone.
Both reference layers need **filled ground copper** at each site. The checked
board API verifies the pours again after adding the vias. Inspect
`Routed::ground_vias` for gaps, reused vias and rejected sites. See
[ground stitching](specs/STITCHING.md) for the raw request format and limits.

Choose widths, pair gaps, fence pitch and clearance for your stackup and signal
requirements. The router checks geometry. Verify impedance, return paths and
crosstalk with your electrical model and run the board tool's design checks.

### Signals that disturb each other

When you know what the signals are, tracks can keep away from those that they would disturb. It is off by default. In
`BoardOptions` (also as JSON):

```json
{
  "electrical": {
    "options": {"mode": "on"},
    "nets": {
      "SW": {"aggressor": {"voltage_swing_v": 12.0, "rise_time_s": 4e-9, "edge_time_basis": "10_90"}},
      "FB": {"victim": {"load_impedance_ohm": 100000.0, "allowable_noise_v": 0.01}}
    }
  }
}
```

Heights and planes come from the board. `Routed::electrical` has the pairs of nets with the greatest risk that are left, in
volts where everything needed for that is known. `board::electrical_report` measures a board before or after. These are
estimates from closed formulas to compare routes by, and no proof that a board keeps a limit for emission. A job
takes up to about three times as long, on a full board five times. See
[the specification](specs/EM-AWARE.md) for the formulas, their errors and what is left out.

## Documentation

- [Specification](specs/README.md): how a board is read, what a job holds, the rules that every result keeps, the order, the costs
  and the limits.
- API: `cargo doc --locked --no-deps --open`.
- [CI](.github/workflows/ci.yml) checks format, Clippy, tests (the GPU search too, on a software driver),
  documentation, the WebAssembly build and Rust 1.95.

## Building

With `pcb-viewer-rust` beside this checkout, plain Cargo is all it takes:

```sh
cargo test --locked --workspace
cargo check --locked --workspace --all-features
cargo test --locked -p pcb-autorouter --no-default-features
cargo bench --locked --workspace --no-run
```

The standalone tests route made-up
boards and run the program. The benchmark command compiles the Cargo test
harnesses in the bench profile. Keep PCBWorld data,
input boards, reference routes, measurement histories and exported replies outside
`target`. The corpus test writes a report only if `CORPUS_OUT` names a destination.
Choose a new path for each report.

### Clean builds, as in CI

CI builds through a script that starts each build with a clean `target`. It needs Python 3.11 or newer, and is a launcher for the
one in `pcb-viewer-rust`. In PowerShell, use `python` in place of `python3`.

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
