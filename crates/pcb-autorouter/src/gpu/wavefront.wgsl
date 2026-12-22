// Grid states encode the cell followed by its incoming heading (8 = no heading).
struct Window {
    state_offset: u32,
    edge_offset: u32,
    width: u32,
    plane: u32,
    layers: u32,
    states: u32,
    target_layers: u32,
    min_x: u32,
    min_y: u32,
    max_x: u32,
    max_y: u32,
}

struct Workgroup {
    window: u32,
    start: u32,
}

struct Status {
    frontier_bound: atomic<u32>,
    best_goal: atomic<u32>,
}

const INF = 0x3fffffffu;
const DIRECTIONS = array<vec2<i32>, 8>(
    vec2(1, 0), vec2(1, -1), vec2(0, -1), vec2(-1, -1),
    vec2(-1, 0), vec2(-1, 1), vec2(0, 1), vec2(1, 1),
);

@group(0) @binding(0) var<storage, read> windows: array<Window>;
@group(0) @binding(1) var<storage, read> groups: array<Workgroup>;
@group(0) @binding(2) var<storage, read> edges: array<u32>;
@group(0) @binding(3) var<storage, read> previous: array<u32>;
@group(0) @binding(4) var<storage, read_write> current: array<u32>;
@group(0) @binding(5) var<storage, read> enabled: array<u32>;
@group(0) @binding(6) var<storage, read> latest: array<u32>;
@group(0) @binding(7) var<storage, read> goal_costs: array<u32>;
@group(0) @binding(8) var<storage, read_write> status: array<Status>;

@compute @workgroup_size(64)
fn expand(@builtin(workgroup_id) group_id: vec3<u32>, @builtin(local_invocation_index) lane: u32) {
    let group = groups[group_id.x];
    if enabled[group.window] == 0u {
        return;
    }
    let window = windows[group.window];
    let state = group.start + lane;
    if state >= window.states {
        return;
    }
    let node = state / 9u;
    let heading = state % 9u;
    var cost = previous[window.state_offset + state];
    let valid_edges = edges[window.edge_offset + node];
    if heading == 8u {
        if (valid_edges & (1u << 9u)) != 0u {
            for (var layer = 0u; layer < window.layers; layer += 1u) {
                if layer == node / window.plane {
                    continue;
                }
                let predecessor = layer * window.plane + node % window.plane;
                if (edges[window.edge_offset + predecessor] & (1u << 8u)) == 0u {
                    continue;
                }
                let base = window.state_offset + predecessor * 9u;
                for (var direction = 0u; direction < 9u; direction += 1u) {
                    cost = min(cost, previous[base + direction] + 6000u);
                }
            }
        }
    } else {
        let opposite = (heading + 4u) % 8u;
        if (valid_edges & (1u << opposite)) != 0u {
            let delta = DIRECTIONS[opposite];
            let predecessor = u32(i32(node) + delta.x + delta.y * i32(window.width));
            let base = window.state_offset + predecessor * 9u;
            let step = select(1414u, 1000u, heading % 2u == 0u);
            let straight = min(previous[base + heading], previous[base + 8u]);
            let turn = min(previous[base + (heading + 1u) % 8u],
                           previous[base + (heading + 7u) % 8u]) + 500u;
            cost = min(cost, min(straight, turn) + step);
        }
    }
    current[window.state_offset + state] = cost;
}

fn heuristic(window: Window, state: u32) -> u32 {
    let node = state / 9u;
    let cell = node % window.plane;
    let x = cell % window.width;
    let y = cell / window.width;
    let dx = max(x, window.min_x) - min(x, window.max_x);
    let dy = max(y, window.min_y) - min(y, window.max_y);
    let delta = max(dx, dy) - min(dx, dy);
    let via = select(6000u, 0u, (window.target_layers & (1u << (node / window.plane))) != 0u);
    return min(dx, dy) * 1414u + delta * 1000u + via;
}

var<workgroup> local_frontier: atomic<u32>;
var<workgroup> local_goal: atomic<u32>;

@compute @workgroup_size(64)
fn summarize(@builtin(workgroup_id) group_id: vec3<u32>, @builtin(local_invocation_index) lane: u32) {
    let group = groups[group_id.x];
    let window = windows[group.window];
    let state = group.start + lane;
    if lane == 0u {
        atomicStore(&local_frontier, INF);
        atomicStore(&local_goal, INF);
    }
    workgroupBarrier();
    if enabled[group.window] != 0u && state < window.states {
        let index = window.state_offset + state;
        let cost = latest[index];
        if goal_costs[index] < INF {
            atomicMin(&local_goal, cost + goal_costs[index]);
        }
        if cost < previous[index] {
            atomicMin(&local_frontier, cost + heuristic(window, state));
        }
    }
    workgroupBarrier();
    if lane == 0u {
        let frontier = atomicLoad(&local_frontier);
        let goal = atomicLoad(&local_goal);
        if frontier < INF {
            atomicMin(&status[group.window].frontier_bound, frontier);
        }
        if goal < INF {
            atomicMin(&status[group.window].best_goal, goal);
        }
    }
}
