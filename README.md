# PCB Autorouter Rust

[![CI](https://github.com/FlamboyantEngineer/pcb-autorouter-rust/actions/workflows/ci.yml/badge.svg)](https://github.com/FlamboyantEngineer/pcb-autorouter-rust/actions/workflows/ci.yml)

A Rust library that routes circuit boards. It gets the board edge, the copper that is there, the rules and the
nets to connect, and returns tracks and vias, with a reason for every net it could not finish. It knows no
design tool and no file format, has no unsafe code and also runs in a browser (WebAssembly). A small program
gives the same to other languages, as JSON.

## What it does

| | |
| --- | --- |
| Tracks | Horizontal, vertical and 45 degrees, on a grid, with exact clearances to the copper, the board edge and other holes |
| Vias | Through all layers. Never in a pad, unless the job approves that pad |
| Ways out of pads | Along a long pad, outward from a package, or to a via between the balls of a grid array |
| Order | Power, then fast signals, then the others; the nets with the fewest ways out first |
| Differential pairs | Side by side on one layer, with limits on length and difference in length |
| Capacitors | Supply pin to capacitor first, then one via for both |
| No room | Takes up tracks that it laid itself, and can shift tracks and vias that the job allows to move |
| Clean-up | Fewer vias, corners and tracks where the connection stays the same |
| GPU | Optional search with DirectX 12, Vulkan or Metal |

It does not do buried or blind vias, rounded corners, pairs that change layer, or lengths matched over a group of
nets. It does not fill pours and does not replace the design rule check of the design tool: run that on the
result.

## Install

The crate is not on crates.io.

```toml
[dependencies]
pcb-autorouter = { git = "https://github.com/FlamboyantEngineer/pcb-autorouter-rust" }
```

Rust 1.95 or newer. The only dependency is `serde`. The feature `gpu`, off by default, adds the GPU search and
`wgpu`.

## Use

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

`Router` keeps a GPU open between jobs, reports each net it starts and can be cancelled.

From another language, write the same request as JSON to the program:

```sh
cargo run --release --bin pcb-autorouter < request.json > reply.json
```

[specs/PROGRAM.md](specs/PROGRAM.md) describes it, with a mode for many jobs in one process.

## Documentation

- [Specification](specs/README.md): what a job holds, the rules that every result keeps, the order, the costs
  and the limits.
- API: `cargo doc --no-deps --open`.
- [CI](.github/workflows/ci.yml) checks format, Clippy, tests (the GPU search too, on a software driver),
  documentation, the WebAssembly build and Rust 1.95.

## Building

Use Rust 1.95 or newer and Python 3.11 or newer. The build script is a launcher for the one in
[pcb-viewer-rust](https://github.com/FlamboyantEngineer/pcb-viewer-rust), so keep a checkout of that repository
beside this one. In PowerShell, use `python` in place of `python3`.

```sh
python3 scripts/clean-build.py build --locked --release
python3 scripts/clean-build.py clippy --locked --workspace --all-targets -- -D warnings ::: test --locked --workspace
```

Every call starts with a clean local `target` and holds a lock until its last stage ends. `:::` separates
stages that share one cleanup, and `--preview` shows what would be cleaned. Formatting alone can use
`cargo fmt --all --check`.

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
