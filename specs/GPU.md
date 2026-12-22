# GPU search

- **AR-GPU-1** The crate feature `gpu` adds a search in compute shaders with DirectX 12, Vulkan or Metal. Without
  it, `Backend::Gpu` gives `Error::Gpu`.
- **AR-GPU-2** `Backend::Auto` takes the CPU. On the boards measured so far a GPU was not faster by enough to be
  worth its start-up time.
- **AR-GPU-3** `Backend::Gpu` never falls back to the CPU: a missing or failing GPU is an error.
- **AR-GPU-4** A path from the GPU costs the same as one from the CPU. Where several paths cost the same, it can
  be another one.
- **AR-GPU-5** Up to 32 nets with two groups each can be searched together. A result that collides with a net
  before it is thrown away, and the net is routed again on its own.
- **AR-GPU-6** `refill_risks` are not priced on the GPU. `Metrics::refill_risk_deferred_to_gpu_validation` says so.
- **AR-GPU-7** A `Router` keeps the device for its next job. After a failure it opens a new one.
- **AR-GPU-8** A software adapter is used only when `GpuOptions::adapter` names it.

## Testing

The tests that need a GPU are ignored by default. They run on Mesa's software driver as well:

```sh
sudo apt-get install mesa-vulkan-drivers
PCB_AUTOROUTER_GPU_ADAPTER=llvmpipe python3 scripts/clean-build.py test --locked --workspace --all-features -- --include-ignored
```
