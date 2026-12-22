//! The search on a GPU, and what is left of it in a build without the feature `gpu`.

#[cfg(feature = "gpu")]
mod device;
#[cfg(not(feature = "gpu"))]
mod none;

#[cfg(feature = "gpu")]
pub(crate) use device::Gpu;
#[cfg(not(feature = "gpu"))]
pub(crate) use none::Gpu;

use crate::search::Path;

/// Which GPU to use, and how. Without the feature `gpu` it has no effect.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct GpuOptions {
    /// Part of the adapter's name, in any case. `None`: a discrete GPU first, then an integrated
    /// one. A software adapter is used only when it is named here.
    pub adapter: Option<String>,
    /// The interface to use. `None`: DirectX 12 where it exists, then Vulkan, then Metal.
    pub api: Option<GpuApi>,
    /// Take clearance checks over from one search window to the next of a net. The result is the
    /// same; it was not measurably faster.
    pub reuse_grids: bool,
}

/// An interface to a GPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpuApi {
    /// DirectX 12, on Windows.
    Dx12,
    /// Vulkan, on Windows and Linux.
    Vulkan,
    /// Metal, on macOS.
    Metal,
}

#[cfg(test)]
pub(crate) fn test_options(read: impl Fn(&str) -> Option<String>) -> GpuOptions {
    let api = read("PCB_AUTOROUTER_GPU_API").map(|name| match name.to_ascii_lowercase().as_str() {
        "dx12" => GpuApi::Dx12,
        "vulkan" => GpuApi::Vulkan,
        "metal" => GpuApi::Metal,
        _ => panic!("unknown PCB_AUTOROUTER_GPU_API, use dx12, vulkan or metal"),
    });
    GpuOptions {
        adapter: read("PCB_AUTOROUTER_GPU_ADAPTER"),
        api,
        ..GpuOptions::default()
    }
}

#[test]
fn gpu_tests_honor_the_requested_api() {
    for (name, expected) in [
        ("dx12", GpuApi::Dx12),
        ("Vulkan", GpuApi::Vulkan),
        ("metal", GpuApi::Metal),
    ] {
        let options =
            test_options(|key| (key == "PCB_AUTOROUTER_GPU_API").then(|| name.to_owned()));
        assert_eq!(options.api, Some(expected));
    }
    assert_eq!(test_options(|_| None), GpuOptions::default());
    let options =
        test_options(|key| (key == "PCB_AUTOROUTER_GPU_ADAPTER").then(|| "llvmpipe".into()));
    assert_eq!(options.adapter.as_deref(), Some("llvmpipe"));
    assert_eq!(options.api, None);
}

#[derive(Default)]
pub(crate) struct WindowResult {
    pub(crate) path: Option<Path>,
    pub(crate) limited: bool,
}
