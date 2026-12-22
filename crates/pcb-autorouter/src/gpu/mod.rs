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

#[derive(Default)]
pub(crate) struct WindowResult {
    pub(crate) path: Option<Path>,
    pub(crate) limited: bool,
}
