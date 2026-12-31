# Program

`pcb-autorouter` runs jobs for a program in another language.

- **AR-PRG-1** Without arguments it reads one request as JSON from standard input and writes the reply as one
  line of JSON to standard output. A request can have any size.
- **AR-PRG-2** For each net it starts, it writes `{"event":"route_net","net":…,"pass":…}` to standard error. The caller
  has to read or discard standard error, else the program waits when the pipe is full. When it is closed, the lines are
  lost and the job goes on.
- **AR-PRG-3** On an error it writes `{"event":"error","message":…,"code":…}` to standard error and ends with code 1.
  The code says what is wrong: `usage` the arguments or the environment, `json` the text of the input, `invalid` a
  value in a request, `board` a board or its options, `gpu` the GPU, `io` a pipe, `failed` anything else.
- **AR-PRG-5** The types `Request` and `Reply` of the library read and write this JSON. Fields of version 1 are only added, never removed or given another meaning.

## Many jobs

- **AR-PRG-6** With `--lines` the program answers each line of standard input, one request as in AR-PRG-1 without line
  breaks, with one line, in the same order. A GPU stays open between them. It ends with code 0 when standard input
  closes. Killing the process stops a job.
- **AR-PRG-7** The answer to a job that fails is `{"version":1,"error":…,"code":…}`, and the next line is read. An
  empty line gets no answer.

## Boards

- **AR-PRG-8** With `--board` the program does what `route_board` does, and writes the lines of AR-PRG-2; a net that takes
  another way later has one more. It reads
  `{"board":…,"options":…}`: a `Board` of `ecad-model` and a [`BoardOptions`](BOARD.md), both as JSON. Fields that are
  not there have their defaults.
- **AR-PRG-9** The answer is one line, `{"version":1,…}` with these fields. Nets and zones are their numbers in the
  lists of the board.

| Field | Meaning |
| --- | --- |
| `tracks`, `vias` | New ones, as in the board |
| `ground_vias` | [Ground connection results](STITCHING.md) after the last refill, omitted when empty. New barrels are also in `vias` |
| `moves` | Tracks and vias of the board that shifted, as in a reply; `track:3` is the one with the number 3 |
| `fills` | `{"zone":…,"fill":…}` for each pour whose fill is another one now |
| `open` | `{"net":…,"name":…,"reason":…,"message":…}` for each chosen net that is not connected |
| `mended` | Nets that got copper because a new track parted their pour |
| `unmatched` | Names in the options that no net has |
| `electrical` | [Coupling](EM-AWARE.md#report) on the routed board, omitted unless the options turn it on |

## Measurements

- **AR-PRG-10** With `--pin-distance` the input holds a board and two names in `from` and `to`.
  The answer has `version` 1 and the [pin measurement](DISTANCES.md) fields `pads`, `geometry`
  and `routed`. No job or outline is needed. A failed lookup gives the error code `board`.
- **AR-PRG-11** With `--crosstalk` the input holds a `request`, positive `gap_nm` and nonnegative
  `min_parallel_nm`. The program routes it as in AR-PRG-1 and returns both `reply` and
  `exposures` as in [AR-XT-6](CROSSTALK.md). Bad thresholds give the error code `invalid`.
- **AR-PRG-12** With `--electrical` the input is that of `--board`. Nothing is routed. The answer has `version` 1 and
  `electrical`, the [report](EM-AWARE.md#report) on the board as it is, or `null` when the options have no `electrical`.

## Environment

| Variable | Meaning |
| --- | --- |
| `PCB_AUTOROUTER_GPU_ADAPTER` | Part of the name of the GPU to use |
| `PCB_AUTOROUTER_GPU_API` | `dx12`, `vulkan` or `metal` |
| `PCB_AUTOROUTER_GPU_GRID_REUSE` | `1` turns on `GpuOptions::reuse_grids` |

They matter only in a build with the feature `gpu`.
