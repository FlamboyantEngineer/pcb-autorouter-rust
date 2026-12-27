//! The router as a program: JSON in, JSON out. See `specs/PROGRAM.md`.

mod session;

use std::{
    env,
    fmt::Display,
    io::{self, Read, Write},
};

use pcb_autorouter::{CancelToken, Error, GpuApi, GpuOptions, Progress, Reply, Request, Router};

const MAX_INPUT: u64 = 32 * 1024 * 1024;

fn main() {
    if let Err(error) = run() {
        report_error(&error);
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let mut args = env::args_os().skip(1);
    match (args.next(), args.next()) {
        (None, None) => {
            let request = read_request(io::stdin().lock())?;
            let reply = route(&mut router()?, &request)?;
            // Stdout is line buffered in 1 KiB chunks, and a reply has no newline.
            let mut output = io::BufWriter::with_capacity(1 << 16, io::stdout().lock());
            serde_json::to_writer(&mut output, &reply).map_err(|error| error.to_string())?;
            output
                .write_all(b"\n")
                .and_then(|()| output.flush())
                .map_err(|error| error.to_string())
        }
        (Some(arg), None) if arg == "--session" => session::run(),
        (Some(arg), None) if arg == "--session-probe" => {
            let mut output = io::stdout().lock();
            writeln!(output, "session-v1")
                .and_then(|()| output.flush())
                .map_err(|error| error.to_string())
        }
        _ => Err(format!(
            "usage: {} [--session | --session-probe]",
            env!("CARGO_BIN_NAME")
        )),
    }
}

/// A router with the GPU that the environment asks for.
fn router() -> Result<Router, String> {
    let api = match env::var("PCB_AUTOROUTER_GPU_API") {
        Ok(name) => Some(match name.to_ascii_lowercase().as_str() {
            "dx12" => GpuApi::Dx12,
            "vulkan" => GpuApi::Vulkan,
            "metal" => GpuApi::Metal,
            _ => return Err("unknown GPU API; use dx12, vulkan or metal".to_owned()),
        }),
        Err(_) => None,
    };
    Ok(Router::with_gpu_options(GpuOptions {
        adapter: env::var("PCB_AUTOROUTER_GPU_ADAPTER").ok(),
        api,
        reuse_grids: env::var("PCB_AUTOROUTER_GPU_GRID_REUSE").as_deref() == Ok("1"),
    }))
}

/// Routes and writes a line to stderr for each net it starts.
fn route(router: &mut Router, request: &Request) -> Result<Reply, Error> {
    router.route_with(request, &CancelToken::new(), |event| {
        if let Progress::Net { name, pass, .. } = event {
            report(&serde_json::json!({"event": "route_net", "net": name, "pass": pass}));
        }
    })
}

fn report_error(error: &str) {
    report(&serde_json::json!({"event": "error", "message": error}));
}

/// Writes a line to stderr. That nobody reads it is no reason to lose the result.
fn report(line: &impl Display) {
    let _ = writeln!(io::stderr(), "{line}");
}

fn read_request(input: impl Read) -> Result<Request, String> {
    let mut bytes = Vec::new();
    input
        .take(MAX_INPUT + 1)
        .read_to_end(&mut bytes)
        .map_err(|error| error.to_string())?;
    if bytes.len() as u64 > MAX_INPUT {
        return Err("request exceeds 32 MiB".to_owned());
    }
    serde_json::from_slice(&bytes).map_err(|error| error.to_string())
}
