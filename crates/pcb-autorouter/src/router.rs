use std::num::NonZeroUsize;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use std::thread;
use std::time::Duration;

use crate::clock::{self, Clock};
use crate::em::price::Field;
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

/// How far a job is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Progress<'a> {
    /// Work on a net starts, or it is complete already because it was laid together with others.
    Net {
        /// Its name.
        name: &'a str,
        /// Its pass.
        pass: Pass,
        /// How many nets have started, with this one. A net is counted once in a job.
        done: usize,
        /// The nets of the job.
        total: usize,
    },
    /// The nets that are laid at once give way to each other. See [`Request::negotiate`].
    Negotiating {
        /// 0 while it gets ready, then from 1. It ends when no nets cross or when nothing gets better.
        round: usize,
        /// Pairs of nets that cross before this round.
        crossings: usize,
        /// The nets that take part.
        nets: usize,
    },
    /// [`route_board`](crate::board::route_board): the pours get their new fill.
    #[cfg(feature = "board")]
    FillingPours,
    /// [`route_board`](crate::board::route_board): nets that cut a pour get another way. The nets of the job that
    /// follows are counted anew.
    #[cfg(feature = "board")]
    Detour {
        /// From 1.
        round: u32,
    },
    /// [`route_board`](crate::board::route_board): pads that a pour no longer joins get tracks and vias. The nets of
    /// the job that follows are counted anew.
    #[cfg(feature = "board")]
    Mending,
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

    /// The time that is left. `None`: without a limit.
    #[cfg(feature = "board")]
    pub(crate) fn left_ms(&self) -> Option<u32> {
        let left = self.deadline?.saturating_sub((self.clock)());
        Some(u32::try_from(left.as_millis()).unwrap_or(u32::MAX))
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
pub struct Router {
    options: GpuOptions,
    gpu: Option<Arc<Gpu>>,
    clock: Clock,
    threads: Option<NonZeroUsize>,
}

impl Default for Router {
    fn default() -> Self {
        Self::with_gpu_options(GpuOptions::default())
    }
}

impl Router {
    /// A router with the default GPU choice.
    pub fn new() -> Self {
        Self::default()
    }

    /// A router that picks its GPU by these options. The GPU opens with the first job that asks
    /// for [`Backend::Gpu`].
    pub fn with_gpu_options(options: GpuOptions) -> Self {
        Self {
            options,
            gpu: None,
            clock: clock::system,
            threads: None,
        }
    }

    /// Measures the time limits of jobs with this clock, which gives the time since any fixed moment. A browser needs
    /// it: there the standard library has none, and without one no time passes. The times in
    /// [`Metrics`](crate::Metrics) do not come from it.
    pub fn set_clock(&mut self, clock: fn() -> Duration) {
        self.clock = clock;
    }

    /// Runs jobs on at most this many threads. With one, all work is done on the thread that calls. Without a limit,
    /// a job takes as many as the machine runs at the same time. The copper is the same with any number.
    pub fn set_threads(&mut self, threads: NonZeroUsize) {
        self.threads = Some(threads);
    }

    /// Runs one job.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] for a request that breaks a rule, [`Error::Gpu`] when a GPU was asked
    /// for and is missing or fails.
    pub fn route(&mut self, request: &Request) -> Result<Reply, Error> {
        self.route_with(request, &CancelToken::new(), |_| {})
    }

    /// Runs one job, tells `progress` how far it is, and stops when `cancel` says so. `progress` is called on the
    /// thread that calls this.
    ///
    /// # Errors
    ///
    /// Those of [`route`](Self::route), and [`Error::Cancelled`].
    pub fn route_with(
        &mut self,
        request: &Request,
        cancel: &CancelToken,
        mut progress: impl FnMut(Progress<'_>),
    ) -> Result<Reply, Error> {
        validate(request).map_err(Error::Invalid)?;
        let stop = Stop::new(cancel.clone(), self.clock, request.time_limit_ms);
        let coupling = Field::of(request);
        // The GPU has fixed costs. Without a value to count with, the job is the one without coupling.
        let backend = match &coupling {
            Some((_, Ok(()))) if request.backend == Backend::Gpu => Backend::Cpu,
            _ => request.backend,
        };
        // A device that failed is not used again.
        let cached = if backend == Backend::Gpu {
            self.gpu.take()
        } else {
            None
        };
        let threads = self
            .threads
            .or_else(|| thread::available_parallelism().ok());
        let threads = threads.map_or(1, NonZeroUsize::get);
        let job = Job::start(backend, cached, &self.options, stop, threads)?;
        let job = job.with_coupling(coupling, request.backend);
        let gpu = job.gpu_context();
        let reply = job.route(request, &mut progress);
        if gpu.is_some() && matches!(reply, Ok(_) | Err(Error::Cancelled)) {
            self.gpu = gpu;
        }
        reply
    }
}

#[cfg(feature = "board")]
impl Router {
    /// What ends work that takes several jobs.
    pub(crate) fn stop(&self, cancel: &CancelToken, limit_ms: Option<u32>) -> Stop {
        Stop::new(cancel.clone(), self.clock, limit_ms)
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
