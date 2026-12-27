use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use std::time::Duration;

use crate::clock::{self, Clock};
use crate::error::Error;
use crate::gpu::{Gpu, GpuOptions};
use crate::protocol::{Backend, Pass, Reply, Request};
use crate::route::Job;
use crate::validate::validate;

/// Stops a running job from another thread.
#[derive(Clone, Debug, Default)]
pub struct CancelToken {
    cancelled: Arc<AtomicBool>,
    finished: Arc<AtomicBool>,
}

impl CancelToken {
    /// A token that is not cancelled.
    pub fn new() -> Self {
        Self::default()
    }

    /// Asks the job to stop. It ends with [`Error::Cancelled`] before its next search window.
    /// A token stays cancelled: take a new one for the next job.
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Relaxed);
    }

    /// Asks the job to come to an end with what it has. No new search starts, and the reply has the copper that is laid.
    /// The nets that are not done are in [`Reply::unresolved`]. The token stays so, as after [`cancel`](Self::cancel).
    pub fn finish(&self) {
        self.finished.store(true, Ordering::Relaxed);
    }

    /// Whether [`cancel`](Self::cancel) was called.
    pub fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Relaxed)
    }

    /// Whether [`finish`](Self::finish) was called.
    pub fn is_finished(&self) -> bool {
        self.finished.load(Ordering::Relaxed)
    }
}

impl From<Arc<AtomicBool>> for CancelToken {
    /// A token that is cancelled when the flag is set.
    fn from(cancelled: Arc<AtomicBool>) -> Self {
        Self {
            cancelled,
            ..Self::default()
        }
    }
}

/// What can end a job before it is done.
#[derive(Clone)]
pub(crate) struct Stop {
    token: CancelToken,
    clock: Clock,
    /// On that clock.
    deadline: Option<Duration>,
}

impl Stop {
    pub(crate) fn new(token: CancelToken, clock: Clock, limit_ms: Option<u32>) -> Self {
        let stop = Self {
            token,
            clock,
            deadline: None,
        };
        stop.within(limit_ms)
    }

    /// The same, but at most this long from now.
    pub(crate) fn within(&self, limit_ms: Option<u32>) -> Self {
        let end = limit_ms.map(|limit| (self.clock)() + Duration::from_millis(limit.into()));
        Self {
            deadline: self.deadline.into_iter().chain(end).min(),
            ..self.clone()
        }
    }

    /// The job shall end without a reply.
    pub(crate) fn cancelled(&self) -> bool {
        self.token.is_cancelled()
    }

    /// The job shall end with what it has.
    pub(crate) fn finished(&self) -> bool {
        self.token.is_finished() || self.deadline.is_some_and(|end| (self.clock)() >= end)
    }

    pub(crate) fn ended(&self) -> bool {
        self.cancelled() || self.finished()
    }
}

#[cfg(test)]
impl Default for Stop {
    /// Never.
    fn default() -> Self {
        Self::new(CancelToken::new(), clock::system, None)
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
        let stop = Stop::new(cancel.clone(), clock::system, None);
        let job = Job::start(request.backend, cached, &self.options, stop)?;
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
