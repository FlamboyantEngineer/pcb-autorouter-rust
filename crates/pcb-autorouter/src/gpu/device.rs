use std::{
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

use wgpu::util::DeviceExt;
use wgpu::{Backend, Backends, Buffer, BufferUsages, ComputePipeline, Device, DeviceType, Queue};

use super::{GpuApi, GpuOptions, WindowResult};
use crate::error::Error;
use crate::octilinear::INF;
use crate::search::Search;

#[cfg(test)]
mod tests;

// An even batch returns the latest distances to the first buffer.
const BATCH_STEPS: u32 = 16;
const GROUP_SIZE: usize = 64;
const PACKED_STATE_LIMIT: usize = 2_000_000;
const PACKED_WINDOW_LIMIT: usize = 64;
const MAX_STEPS: u32 = 1536;

#[derive(Default)]
struct PackedWindows {
    // Output index and original, unpadded distance span per packed window.
    indices: Vec<(usize, usize, usize)>,
    configs: Vec<u32>,
    groups: Vec<u32>,
    edges: Vec<u32>,
    goals: Vec<u32>,
    starts: Vec<u32>,
    earliest_goal: Option<usize>,
}

impl PackedWindows {
    fn group_count(&self) -> usize {
        self.groups.len() / 2
    }

    fn push(&mut self, index: usize, search: &Search<'_>) {
        let start = self.starts.len();
        let states = search.start_costs.len();
        let window = self.indices.len() as u32;
        self.indices.push((index, start, start + states));
        let mut min_x = usize::MAX;
        let mut min_y = usize::MAX;
        let mut max_x = 0;
        let mut max_y = 0;
        let mut target_layers = 0_u32;
        for goal in &search.targets {
            let (x, y, layer) = search.grid.xyz(goal.node);
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
            target_layers |= 1 << layer;
        }
        let earliest = search
            .sources
            .iter()
            .map(|source| {
                let (x, y, layer) = search.grid.xyz(source.node);
                let dx = x.abs_diff(x.clamp(min_x, max_x));
                let dy = y.abs_diff(y.clamp(min_y, max_y));
                dx.max(dy) + usize::from(target_layers & (1 << layer) == 0)
            })
            .min()
            .expect("nonempty GPU sources");
        self.earliest_goal = Some(
            self.earliest_goal
                .map_or(earliest, |current| current.min(earliest)),
        );
        self.configs.extend([
            start as u32,
            self.edges.len() as u32,
            search.grid.width as u32,
            search.grid.plane() as u32,
            search.grid.layers.len() as u32,
            states as u32,
            target_layers,
            min_x as u32,
            min_y as u32,
            max_x as u32,
            max_y as u32,
        ]);
        for first in (0..states).step_by(GROUP_SIZE) {
            self.groups.extend([window, first as u32]);
        }
        self.edges.extend_from_slice(&search.grid.edges);
        search.append_goal_costs(&mut self.goals);
        self.starts.extend_from_slice(&search.start_costs);
    }
}

pub(crate) struct Gpu {
    device: Device,
    queue: Queue,
    expand: ComputePipeline,
    summarize: ComputePipeline,
    pub(crate) name: String,
    pub(crate) api: String,
}

impl Gpu {
    pub(crate) fn new(options: &GpuOptions) -> Result<Self, Error> {
        let selection = options.adapter.as_ref().map(|name| name.to_lowercase());
        let backends = match options.api {
            Some(GpuApi::Dx12) => Backends::DX12,
            Some(GpuApi::Vulkan) => Backends::VULKAN,
            Some(GpuApi::Metal) => Backends::METAL,
            None => Backends::DX12 | Backends::VULKAN | Backends::METAL,
        };
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let mut adapters = pollster::block_on(instance.enumerate_adapters(backends));
        adapters.retain(|adapter| {
            let info = adapter.get_info();
            match &selection {
                Some(name) => info.name.to_lowercase().contains(name),
                None => matches!(
                    info.device_type,
                    DeviceType::DiscreteGpu | DeviceType::IntegratedGpu
                ),
            }
        });
        adapters.sort_by_key(|adapter| {
            let info = adapter.get_info();
            (
                info.device_type != DeviceType::DiscreteGpu,
                info.backend != Backend::Dx12,
                info.name,
            )
        });
        let mut errors = Vec::new();
        for adapter in adapters {
            let info = adapter.get_info();
            let limits = adapter.limits();
            let required_limits = wgpu::Limits {
                max_storage_buffer_binding_size: limits
                    .max_storage_buffer_binding_size
                    .min(128 * 1024 * 1024),
                max_buffer_size: limits.max_buffer_size.min(256 * 1024 * 1024),
                ..Default::default()
            };
            let descriptor = wgpu::DeviceDescriptor {
                required_limits,
                ..Default::default()
            };
            let (device, queue) = match pollster::block_on(adapter.request_device(&descriptor)) {
                Ok(result) => result,
                Err(error) => {
                    errors.push(format!("{} {:?}: {error}", info.name, info.backend));
                    continue;
                }
            };
            let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
            let shader = device.create_shader_module(wgpu::include_wgsl!("wavefront.wgsl"));
            let pipeline = |entry: &str| {
                device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                    label: Some(entry),
                    layout: None,
                    module: &shader,
                    entry_point: Some(entry),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    cache: None,
                })
            };
            let (expand, summarize) = (pipeline("expand"), pipeline("summarize"));
            if let Some(error) = pollster::block_on(scope.pop()) {
                errors.push(format!("{} {:?}: {error}", info.name, info.backend));
                continue;
            }
            return Ok(Self {
                device,
                queue,
                expand,
                summarize,
                name: info.name,
                api: format!("{:?}", info.backend),
            });
        }
        if errors.is_empty() {
            Err(Error::Gpu("no matching hardware GPU adapter".to_owned()))
        } else {
            Err(Error::Gpu(errors.join(" | ")))
        }
    }

    pub(crate) fn search(&self, search: &Search<'_>) -> Result<(WindowResult, u64), Error> {
        let (mut paths, dispatches) = self.search_batch(std::slice::from_ref(search))?;
        Ok((paths.pop().expect("one result for one search"), dispatches))
    }

    /// Return windows in input order and count submitted expansion dispatches.
    /// One dispatch processes every enabled window in its pack for one step.
    /// Buffer partitions contribute separately; summary kernels are excluded.
    pub(crate) fn search_batch(
        &self,
        searches: &[Search<'_>],
    ) -> Result<(Vec<WindowResult>, u64), Error> {
        let limits = self.device.limits();
        let max_states = PACKED_STATE_LIMIT
            .min(limits.max_storage_buffer_binding_size as usize / 4)
            .min(limits.max_buffer_size as usize / 4);
        let max_groups = limits.max_compute_workgroups_per_dimension as usize;
        let mut results: Vec<_> = (0..searches.len())
            .map(|_| WindowResult::default())
            .collect();
        let mut packed = PackedWindows::default();
        let mut dispatches = 0;
        for (index, search) in searches.iter().enumerate() {
            if search.is_empty() {
                continue;
            }
            let states = search.start_costs.len();
            let groups = states.div_ceil(GROUP_SIZE);
            if states > max_states || groups > max_groups {
                results[index].limited = true;
                continue;
            }
            if packed.starts.len() + states > max_states
                || packed.group_count() + groups > max_groups
                || packed.indices.len() == PACKED_WINDOW_LIMIT
            {
                dispatches += self.solve_pack(&packed, searches, &mut results)?;
                packed = PackedWindows::default();
            }
            packed.push(index, search);
        }
        if packed.group_count() > 0 {
            dispatches += self.solve_pack(&packed, searches, &mut results)?;
        }
        Ok((results, dispatches))
    }

    fn solve_pack(
        &self,
        packed: &PackedWindows,
        searches: &[Search<'_>],
        results: &mut [WindowResult],
    ) -> Result<u64, Error> {
        let group_count = packed.group_count() as u32;
        let distance_size = packed.starts.len() as u64 * 4;
        let windows = packed.indices.len();
        let mut enabled = vec![1; windows];
        let status_init = vec![INF; windows * 2];

        let scope = self.device.push_error_scope(wgpu::ErrorFilter::Validation);
        let configs = self.initialized(&packed.configs, BufferUsages::STORAGE);
        let groups = self.initialized(&packed.groups, BufferUsages::STORAGE);
        let edges = self.initialized(&packed.edges, BufferUsages::STORAGE);
        let goals = self.initialized(&packed.goals, BufferUsages::STORAGE);
        let first = self.initialized(
            &packed.starts,
            BufferUsages::STORAGE | BufferUsages::COPY_SRC,
        );
        let second = self.empty(distance_size, BufferUsages::STORAGE);
        let enabled_buffer =
            self.initialized(&enabled, BufferUsages::STORAGE | BufferUsages::COPY_DST);
        let status_size = windows as u64 * 8;
        let status = self.empty(
            status_size,
            BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC,
        );
        let status_readback =
            self.empty(status_size, BufferUsages::COPY_DST | BufferUsages::MAP_READ);
        let cost_readback = self.empty(
            distance_size,
            BufferUsages::COPY_DST | BufferUsages::MAP_READ,
        );
        let expand = |read, write| {
            self.bind(
                &self.expand,
                &[
                    (0, &configs),
                    (1, &groups),
                    (2, &edges),
                    (3, read),
                    (4, write),
                    (5, &enabled_buffer),
                ],
            )
        };
        let expand = [expand(&first, &second), expand(&second, &first)];
        let summarize = self.bind(
            &self.summarize,
            &[
                (0, &configs),
                (1, &groups),
                (3, &second),
                (5, &enabled_buffer),
                (6, &first),
                (7, &goals),
                (8, &status),
            ],
        );
        if let Some(error) = pollster::block_on(scope.pop()) {
            return Err(Error::Gpu(error.to_string()));
        }
        let mut final_costs = vec![INF; windows];
        let mut submitted = 0;
        // A longer initial submission avoids a host readback before any
        // window could reach its goal. Later checks stay at the short cadence.
        let first_steps = (packed.earliest_goal.unwrap_or_default() as u32)
            .next_multiple_of(BATCH_STEPS)
            .clamp(BATCH_STEPS, 64);
        while submitted < MAX_STEPS {
            let steps = if submitted == 0 {
                first_steps
            } else {
                BATCH_STEPS
            };
            self.queue
                .write_buffer(&status, 0, bytemuck::cast_slice(&status_init));
            self.queue
                .write_buffer(&enabled_buffer, 0, bytemuck::cast_slice(&enabled));
            let scope = self.device.push_error_scope(wgpu::ErrorFilter::Validation);
            let mut encoder = self
                .device
                .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
            {
                let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor::default());
                pass.set_pipeline(&self.expand);
                for step in 0..steps {
                    pass.set_bind_group(0, &expand[step as usize % 2], &[]);
                    pass.dispatch_workgroups(group_count, 1, 1);
                }
            }
            {
                let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor::default());
                pass.set_pipeline(&self.summarize);
                pass.set_bind_group(0, &summarize, &[]);
                pass.dispatch_workgroups(group_count, 1, 1);
            }
            encoder.copy_buffer_to_buffer(&status, 0, &status_readback, 0, status_size);
            self.queue.submit([encoder.finish()]);
            submitted += steps;
            if let Some(error) = pollster::block_on(scope.pop()) {
                return Err(Error::Gpu(error.to_string()));
            }
            let counters = self.map(&status_readback)?;
            for (index, &[frontier_bound, best_goal]) in
                counters.as_chunks::<2>().0.iter().enumerate()
            {
                // Any route improving the best goal must cross the last changed
                // frontier, whose remaining cost has this admissible lower bound.
                if enabled[index] != 0 && frontier_bound >= best_goal {
                    enabled[index] = 0;
                    final_costs[index] = best_goal;
                }
            }
            if enabled.iter().all(|&flag| flag == 0) {
                break;
            }
        }
        // A hard window can exhaust its own search budget while other windows
        // in the same pack already have settled, usable results.
        for (window, &(index, _, _)) in packed.indices.iter().enumerate() {
            results[index].limited = enabled[window] != 0;
        }
        if final_costs.iter().any(|&cost| cost < INF) {
            let mut encoder = self
                .device
                .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
            encoder.copy_buffer_to_buffer(&first, 0, &cost_readback, 0, distance_size);
            self.queue.submit([encoder.finish()]);
            let costs = self.map(&cost_readback)?;
            for (window, &(index, start, end)) in packed.indices.iter().enumerate() {
                if final_costs[window] < INF {
                    results[index].path = Some(
                        searches[index]
                            .read_path(&costs[start..end])
                            .ok_or_else(|| {
                                Error::Gpu("the GPU gave a cost without a route".to_owned())
                            })?,
                    );
                }
            }
        }
        Ok(u64::from(submitted))
    }

    fn bind(&self, pipeline: &ComputePipeline, buffers: &[(u32, &Buffer)]) -> wgpu::BindGroup {
        let entries: Vec<_> = buffers
            .iter()
            .map(|(binding, buffer)| wgpu::BindGroupEntry {
                binding: *binding,
                resource: buffer.as_entire_binding(),
            })
            .collect();
        self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &entries,
        })
    }

    fn initialized(&self, words: &[u32], usage: BufferUsages) -> Buffer {
        self.device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: None,
                contents: bytemuck::cast_slice(words),
                usage,
            })
    }

    fn empty(&self, size: u64, usage: BufferUsages) -> Buffer {
        self.device.create_buffer(&wgpu::BufferDescriptor {
            label: None,
            size,
            usage,
            mapped_at_creation: false,
        })
    }

    fn map(&self, buffer: &Buffer) -> Result<Vec<u32>, Error> {
        let slice = buffer.slice(..);
        let (send, recv) = mpsc::sync_channel(1);
        slice.map_async(wgpu::MapMode::Read, move |result| {
            // The receiver is gone when the wait timed out.
            let _ = send.send(result);
        });
        let started = Instant::now();
        let yield_until = started + Duration::from_millis(2);
        let deadline = started + Duration::from_secs(15);
        loop {
            self.device
                .poll(wgpu::PollType::Poll)
                .map_err(|error| Error::Gpu(error.to_string()))?;
            match recv.try_recv() {
                Ok(result) => {
                    result.map_err(|error| Error::Gpu(error.to_string()))?;
                    break;
                }
                Err(mpsc::TryRecvError::Empty) if Instant::now() < yield_until => {
                    thread::yield_now();
                }
                Err(mpsc::TryRecvError::Empty) if Instant::now() < deadline => {
                    thread::sleep(Duration::from_millis(1));
                }
                Err(_) => {
                    return Err(Error::Gpu(
                        "the GPU gave no answer within 15 seconds".to_owned(),
                    ));
                }
            }
        }
        let mapped = slice
            .get_mapped_range()
            .map_err(|error| Error::Gpu(error.to_string()))?;
        let words = bytemuck::cast_slice::<u8, u32>(&mapped).to_vec();
        drop(mapped);
        buffer.unmap();
        Ok(words)
    }
}
