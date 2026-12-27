# Program

`pcb-autorouter` runs jobs for a program in another language.

- **AR-PRG-1** Without arguments it reads one request as JSON from standard input and writes the reply as one
  line of JSON to standard output. A request is at most 32 MiB.
- **AR-PRG-2** For each net it starts, it writes `{"event":"route_net","net":…,"pass":…}` to standard error. The caller
  has to read or discard standard error, else the program waits when the pipe is full. When it is closed, the lines are
  lost and the job goes on.
- **AR-PRG-3** On an error it writes `{"event":"error","message":…}` to standard error and ends with code 1.
- **AR-PRG-4** `--session-probe` prints `session-v1` and ends.
- **AR-PRG-5** The types `Request` and `Reply` of the library read and write this JSON. Fields of version 1 are only added, never removed or given another meaning.

## Session

`--session` runs many jobs in one process, so that a GPU stays open. The files are in the working directory.

- **AR-PRG-6** The program writes `ready`. For each job the caller writes `request.json` and sends the line
  `route`. The program writes `result.json` and answers `ok` or `error`. In the second case the file has
  `{"version":1,"error":…}`.
- **AR-PRG-7** After each job it writes the line `session-job-end` to standard error.
- **AR-PRG-8** `request.json` must be a regular file, and the caller must have removed the last `result.json`.
  A `result.json` or `result.json.part` that is there ends the session.
- **AR-PRG-9** `result.json` appears complete: it is written under the name `result.json.part` first. It is
  at most 128 MiB; a larger reply fails its job only.
- **AR-PRG-10** The session ends when standard input closes. Killing the process stops a job.

## Environment

| Variable | Meaning |
| --- | --- |
| `PCB_AUTOROUTER_GPU_ADAPTER` | Part of the name of the GPU to use |
| `PCB_AUTOROUTER_GPU_API` | `dx12`, `vulkan` or `metal` |
| `PCB_AUTOROUTER_GPU_GRID_REUSE` | `1` turns on `GpuOptions::reuse_grids` |

They matter only in a build with the feature `gpu`.
