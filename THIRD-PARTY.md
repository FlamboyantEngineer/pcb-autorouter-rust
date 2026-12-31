# Third-party material

This repository is under the licenses in [LICENSE-MIT](LICENSE-MIT) and
[LICENSE-APACHE](LICENSE-APACHE), except for the part below.

## In the library

### KiCadRoutingTools

The grid directions, the movement costs, the distance estimate and the order of the search queue in
[`octilinear.rs`](crates/pcb-autorouter/src/octilinear.rs), and the search that uses them in
[`search.rs`](crates/pcb-autorouter/src/search.rs), derive from
[KiCadRoutingTools](https://github.com/drandyhaas/KiCadRoutingTools) by drandyhaas, release v0.24.3,
[revision ecf659c](https://github.com/drandyhaas/KiCadRoutingTools/tree/ecf659cb2ef255bb6d93e079eac89224492da40b)
(`rust_router/src/types.rs` and `rust_router/src/router.rs`). Changes: whole-number costs, sharp
turns forbidden instead of priced, a graph that knows the direction of travel and is shared with the
GPU, exact board geometry instead of the obstacle map, and no Python interface.

> MIT License
>
> Copyright (c) 2026 drandyhaas
>
> Permission is hereby granted, free of charge, to any person obtaining a copy
> of this software and associated documentation files (the "Software"), to deal
> in the Software without restriction, including without limitation the rights
> to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
> copies of the Software, and to permit persons to whom the Software is
> furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in all
> copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
> IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
> FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
> LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
> OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
> SOFTWARE.

A program that contains the library must carry this notice.

## Dependencies

Cargo fetches them; no source is committed here. `ecad-model` comes from a checkout of pcb-viewer-rust.

| Crate | Use | License |
| --- | --- | --- |
| `ecad-model` | The board, and what is known about signals | MIT OR Apache-2.0 |
| `serde` | The JSON form of requests and replies | MIT OR Apache-2.0 |
| `serde_json` | JSON in the program and the tests | MIT OR Apache-2.0 |
| `wgpu` | GPU search, only with the feature `gpu` | MIT OR Apache-2.0 |
| `pollster` | Waiting for the GPU, only with `gpu` | MIT OR Apache-2.0 |
| `bytemuck` | Buffers for the GPU, only with `gpu` | Zlib OR Apache-2.0 OR MIT |
