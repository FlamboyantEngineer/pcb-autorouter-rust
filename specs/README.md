# Specifications

Each file specifies one area. A requirement has an id, `AR-<AREA>-<n>`. A change of behaviour updates
its requirement and its tests in the same pull request.

| File | Area | Main code | Tests |
| --- | --- | --- | --- |
| [BOARD.md](BOARD.md) | From a board of `ecad-model` to a job, and back | `board/` | `tests/board.rs`, `tests/pours.rs`, `tests/select.rs`, `tests/reasons.rs`, `tests/pairs_and_parts.rs`, `tests/panels.rs`, `tests/edit.rs`, `tests/optimize_tracks.rs`, `tests/holes_and_keep_outs.rs` |
| [POURS.md](POURS.md) | Ground planes and pours: making and filling them | `board/pours.rs` | `tests/pours.rs`, `tests/panels.rs` |
| [CHECKED.md](CHECKED.md) | Routing that keeps the pours whole | `board/checked.rs` | `tests/checked.rs` |
| [REQUEST.md](REQUEST.md) | What a job holds, and its limits | `protocol/`, `validate.rs` | `tests.rs` |
| [GEOMETRY.md](GEOMETRY.md) | Clearances, angles and grids that every track and via keeps | `geometry.rs`, `grid.rs` | `tests.rs` |
| [ROUTING.md](ROUTING.md) | Order of nets, ways out of pads, search, making room, clean-up | `route/`, `search.rs`, `shove.rs`, `quality.rs`, `quality/` | `tests.rs`, `quality.rs`, `shove.rs`, `tests/give_way.rs`, `tests/simplification.rs` |
| [DISTANCES.md](DISTANCES.md) | Pin separation and existing routed length | `distance.rs`, `board/pins.rs` | `tests/pin_distances.rs` |
| [CROSSTALK.md](CROSSTALK.md) | Track spacing and close parallel runs | `geometry.rs`, `crosstalk.rs` | `tests/crosstalk.rs` |
| [EM-AWARE.md](EM-AWARE.md) | Coupling between tracks: estimate, prices in the search, report | `em/`, `protocol/electrical.rs`, `board/electrical.rs` | `em/tests.rs`, `tests/electrical.rs`, `tests/electrical_board.rs`, `tests/electrical_off.rs` |
| [PAIRS.md](PAIRS.md) | Differential pairs | `route/differential.rs`, `route/coupled.rs` | `tests.rs`, `tests/coupled.rs` |
| [STITCHING.md](STITCHING.md) | Ground returns and via fences | `stitch.rs`, `board/checked.rs`, `board/stitch_checks.rs` | `tests/ground_vias.rs`, `tests/via_fence.rs`, `tests/coupled.rs` |
| [LENGTHS.md](LENGTHS.md) | Lengths of nets, on their own or in a group | `route/length.rs`, `board/lengths.rs` | `tests.rs`, `tests/board.rs` |
| [GPU.md](GPU.md) | The optional GPU search | `gpu/` | `gpu/device/tests.rs`, `tests.rs` |
| [PROGRAM.md](PROGRAM.md) | The program `pcb-autorouter` | `crates/autorouter-cli` | `crates/autorouter-cli/tests` |

## Conventions

- **AR-CORE-1** Lengths are whole nanometres. The router does not care which way Y points.
- **AR-CORE-2** The same request gives the same tracks and vias, however fast the machine is: the
  [limits](ROUTING.md#limits) count work. Only a time limit that the host sets, and the 15 s after which a GPU counts as
  failed, look at a clock.
- **AR-CORE-3** The library opens no file, starts no program, reads no environment variable and uses no
  network. Without the feature `gpu` it builds for `wasm32-unknown-unknown`. There is no clock there:
  time limits end a job only when `Router::set_clock` got one, and all times in the metrics are zero.
- **AR-CORE-4** A net that cannot be routed is not an error. It is in `Reply::unresolved`, with what
  was in its way and where the search first met that, and with the groups that are joined. The copper it did get stays in
  the reply.
- **AR-CORE-5** A `CancelToken` ends a job before its next search window. No partial reply is given.
  It can be made from a flag that the host has already.
- **AR-CORE-7** With `time_limit_ms`, and after `CancelToken::finish`, a job comes to an end with what it has. No new search
  starts. The reply has the copper that is laid, and each net that is not done is in `Reply::unresolved` with the
  failure `search_budget`; a pair has it as its reason too. Matched lengths are still checked, so a group with a net that is not done is open.
- **AR-CORE-8** `Router::set_threads` says how many threads a job may use. With one, all work is on the thread that calls. The
  copper is the same with any number.
- **AR-CORE-9** A job reports its `Progress` on the thread that calls: each net once, with the number of nets so far and
  in all, and before that the rounds in which nets are [laid at once](ROUTING.md#all-nets-at-once).
- **AR-CORE-6** The router proposes. It does not know every rule of a design
  tool, so the tool's own check has to run on the result.
