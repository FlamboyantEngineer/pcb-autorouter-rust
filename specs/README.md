# Specifications

Each file specifies one area. A requirement has an id, `AR-<AREA>-<n>`. A change of behaviour updates
its requirement and its tests in the same pull request.

| File | Area | Main code | Tests |
| --- | --- | --- | --- |
| [BOARD.md](BOARD.md) | From a board of `ecad-model` to a job, and back | `board/` | `tests/board.rs`, `tests/pours.rs`, `tests/select.rs`, `tests/reasons.rs`, `tests/pairs_and_parts.rs`, `tests/panels.rs`, `tests/edit.rs`, `tests/holes_and_keep_outs.rs` |
| [POURS.md](POURS.md) | Ground planes and pours: making and filling them | `board/pours.rs` | `tests/pours.rs`, `tests/panels.rs` |
| [CHECKED.md](CHECKED.md) | Routing that keeps the pours whole | `board/checked.rs` | `tests/checked.rs` |
| [REQUEST.md](REQUEST.md) | What a job holds, and its limits | `protocol/`, `validate.rs` | `tests.rs` |
| [GEOMETRY.md](GEOMETRY.md) | Clearances, angles and grids that every track and via keeps | `geometry.rs`, `grid.rs` | `tests.rs` |
| [ROUTING.md](ROUTING.md) | Order of nets, ways out of pads, search, making room, clean-up | `route/`, `search.rs`, `shove.rs`, `quality.rs` | `tests.rs`, `quality.rs`, `shove.rs`, `tests/give_way.rs` |
| [PAIRS.md](PAIRS.md) | Differential pairs | `route/differential.rs` | `tests.rs` |
| [LENGTHS.md](LENGTHS.md) | Lengths of nets, on their own or in a group | `route/length.rs`, `board/lengths.rs` | `tests.rs`, `tests/board.rs` |
| [GPU.md](GPU.md) | The optional GPU search | `gpu/` | `gpu/device/tests.rs`, `tests.rs` |
| [PROGRAM.md](PROGRAM.md) | The program `pcb-autorouter` | `crates/autorouter-cli` | `crates/autorouter-cli/tests` |

## Conventions

- **AR-CORE-1** Lengths are whole nanometres. The router does not care which way Y points.
- **AR-CORE-2** The same request gives the same tracks and vias, as long as no time limit is reached.
  The time limits are in [ROUTING.md](ROUTING.md#limits).
- **AR-CORE-3** The library opens no file, starts no program, reads no environment variable and uses no
  network. Without the feature `gpu` it builds for `wasm32-unknown-unknown`. There is no clock there:
  time limits do not end a job, and all times in the metrics are zero.
- **AR-CORE-4** A net that cannot be routed is not an error. It is in `Reply::unresolved`, with what
  was in its way, and the copper it did get stays in the reply.
- **AR-CORE-5** A `CancelToken` ends a job before its next search window. No partial reply is given.
- **AR-CORE-6** The router proposes. It does not know every rule of a design
  tool, so the tool's own check has to run on the result.
