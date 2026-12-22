//! Stands in for the GPU in a build without the feature `gpu`. It cannot be made.

use super::{GpuOptions, WindowResult};
use crate::error::Error;
use crate::search::Search;

pub(crate) struct Gpu {
    pub(crate) name: String,
    pub(crate) api: String,
    never: std::convert::Infallible,
}

impl Gpu {
    pub(crate) fn new(_: &GpuOptions) -> Result<Self, Error> {
        Err(Error::Gpu(
            "this build of the router has no GPU support".to_owned(),
        ))
    }

    pub(crate) fn search(&self, _: &Search<'_>) -> Result<(WindowResult, u64), Error> {
        match self.never {}
    }

    pub(crate) fn search_batch(&self, _: &[Search<'_>]) -> Result<(Vec<WindowResult>, u64), Error> {
        match self.never {}
    }
}
