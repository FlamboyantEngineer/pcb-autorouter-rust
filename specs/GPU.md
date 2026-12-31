# GPU search

- **AR-GPU-1** The crate feature `gpu` adds a search in compute shaders with DirectX 12, Vulkan or Metal. Without
  it, `Backend::Gpu` gives `Error::Gpu`.
- **AR-GPU-2** `Backend::Auto` takes the CPU. On the boards measured so far a GPU was not faster by enough to be
  worth its start-up time.
- **AR-GPU-3** `Backend::Gpu` never falls back to the CPU: a missing or failing GPU is an error. AR-GPU-9 has the one job that never asks for it.
- **AR-GPU-4** A path from the GPU costs the same as one from the CPU. Where several paths cost the same, it can
  be another one.
- **AR-GPU-5** Up to 32 nets with two groups each can be searched together. A result that collides with a net
  before it is thrown away, and the net is routed again on its own.
- **AR-GPU-6** `refill_risks` are not priced on the GPU. `Metrics::refill_risk_deferred_to_gpu_validation` says so.
- **AR-GPU-9** Coupling between tracks is not priced on the GPU. A job with an active [`electrical`](EM-AWARE.md) block runs on the
  CPU from the start, and `Metrics::selection_reason` says so. The device does not have to be there for it.
- **AR-GPU-7** A `Router` keeps the device for its next job. After a failure it opens a new one.
- **AR-GPU-8** A software adapter is used only when `GpuOptions::adapter` names it.

## Testing

The tests that need a GPU are ignored by default. They run on Mesa's software driver as well:

```sh
sudo apt-get install mesa-vulkan-drivers
PCB_AUTOROUTER_GPU_ADAPTER=llvmpipe python3 scripts/clean-build.py test --locked --workspace --all-features -- --include-ignored
```

Set `PCB_AUTOROUTER_GPU_API` to `dx12`, `vulkan` or `metal` to test a specific API. The hardware
tests check which API opened. With the variable unset, the device chooses in its usual order.

### Windows hardware measurements

On Windows 11 24H2, an NVIDIA RTX A2000 8GB Laptop GPU with driver 32.0.15.9671 ran the
ignored search tests with both DX12 and Vulkan. The packed search matched CPU path costs.
The machine also had Intel UHD Graphics with driver 32.0.101.7088. No run selected that adapter.

These are single elapsed times in milliseconds for `Router::route_with` on generated boards.
Each process started with a fresh router, so times include device startup. The router crate
used optimization level 1. Other builds were running on the same machine.

| Copper layers | Chosen connections | CPU | DX12 | Vulkan |
| --- | --- | --- | --- | --- |
| 2 | 1 | 94 | 3386 | 2710 |
| 4 | 1 | 112 | 4254 | 1404 |
| 6 | 3 | 771 | 1629 | 1407 |

For each row the track and via lists were identical across all three runs. On a larger
board both GPU APIs left more nets unresolved than the CPU. Equal path costs in a search
do not guarantee identical routing of an entire board. `Backend::Auto` still uses the CPU.
