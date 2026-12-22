use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

use crate::error::Error;
use crate::gpu::{Gpu, GpuOptions};
use crate::protocol::{Backend, Pass, Reply, Request};
use crate::route::Job;
use crate::validate::validate;

/// Stops a running job from another thread.
#[derive(Clone, Debug, Default)]
pub struct CancelToken(Arc<AtomicBool>);

impl CancelToken {
    /// A token that is not cancelled.
    pub fn new() -> Self {
        Self::default()
    }

    /// Asks the job to stop. It ends with [`Error::Cancelled`] before its next search window.
    /// A token stays cancelled: take a new one for the next job.
    pub fn cancel(&self) {
        self.0.store(true, Ordering::Relaxed);
    }

    /// Whether [`cancel`](Self::cancel) was called.
    pub fn is_cancelled(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }
}

/// Runs jobs. It keeps the GPU open between them; on the CPU it holds nothing.
#[derive(Default)]
pub struct Router {
    options: GpuOptions,
    gpu: Option<Arc<Gpu>>,
}

impl Router {
    /// A router with the default GPU choice.
    pub fn new() -> Self {
        Self::default()
    }

    /// A router that picks its GPU by these options. The GPU opens with the first job that asks
    /// for [`Backend::Gpu`].
    pub fn with_gpu_options(options: GpuOptions) -> Self {
        Self { options, gpu: None }
    }

    /// Runs one job.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] for a request that breaks a rule, [`Error::Gpu`] when a GPU was asked
    /// for and is missing or fails.
    pub fn route(&mut self, request: &Request) -> Result<Reply, Error> {
        self.route_with(request, &CancelToken::new(), |_, _| {})
    }

    /// Runs one job, tells `progress` the name and pass of each net it starts, and stops when
    /// `cancel` says so.
    ///
    /// # Errors
    ///
    /// Those of [`route`](Self::route), and [`Error::Cancelled`].
    pub fn route_with(
        &mut self,
        request: &Request,
        cancel: &CancelToken,
        mut progress: impl FnMut(&str, Pass),
    ) -> Result<Reply, Error> {
        validate(request).map_err(Error::Invalid)?;
        // A device that failed is not used again.
        let cached = if request.backend == Backend::Gpu {
            self.gpu.take()
        } else {
            None
        };
        let job = Job::start(request.backend, cached, &self.options, cancel.clone())?;
        let gpu = job.gpu_context();
        let reply = job.route(request, &mut progress);
        if gpu.is_some() && matches!(reply, Ok(_) | Err(Error::Cancelled)) {
            self.gpu = gpu;
        }
        reply
    }
}

/// Runs one job. For several on a GPU keep a [`Router`].
///
/// # Errors
///
/// Those of [`Router::route`].
pub fn route(request: &Request) -> Result<Reply, Error> {
    Router::new().route(request)
}
