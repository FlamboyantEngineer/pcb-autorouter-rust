//! The router as a program: JSON in, JSON out. See `specs/PROGRAM.md`.

mod board;

use std::{
    env,
    fmt::Display,
    io::{self, BufRead, Read, Write},
};

use ecad_model::board::Board;
use pcb_autorouter::board::{PadDistance, pin_distance};
use pcb_autorouter::{CancelToken, Error, GpuApi, GpuOptions, Progress, Reply, Request, Router};
use serde::{Deserialize, Serialize, de::DeserializeOwned};

fn main() {
    if let Err(failure) = run() {
        report(&serde_json::json!({
            "event": "error", "message": failure.message, "code": failure.code
        }));
        std::process::exit(1);
    }
}

/// Why there is no reply.
struct Failure {
    /// What went wrong, for a program.
    code: &'static str,
    message: String,
}

impl Failure {
    fn new(code: &'static str, message: impl Display) -> Self {
        Self {
            code,
            message: message.to_string(),
        }
    }
}

impl From<io::Error> for Failure {
    fn from(error: io::Error) -> Self {
        Self::new("io", error)
    }
}

impl From<Error> for Failure {
    fn from(error: Error) -> Self {
        let code = match error {
            Error::Invalid(_) => "invalid",
            Error::Board(_) => "board",
            Error::Gpu(_) => "gpu",
            _ => "failed",
        };
        Self::new(code, error)
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PinQuery {
    board: Board,
    from: String,
    to: String,
}

#[derive(Serialize)]
struct PinReply {
    version: u32,
    #[serde(flatten)]
    distance: PadDistance,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CrosstalkQuery {
    request: Request,
    gap_nm: i64,
    min_parallel_nm: i64,
}

#[derive(Serialize)]
struct CrosstalkReply {
    reply: Reply,
    exposures: Vec<pcb_autorouter::crosstalk::Exposure>,
}

fn run() -> Result<(), Failure> {
    let mut args = env::args_os().skip(1);
    match (args.next(), args.next()) {
        (None, None) => {
            let request = parse(&read(io::stdin().lock())?)?;
            answer(&route(&mut router()?, &request)?)
        }
        (Some(arg), None) if arg == "--lines" => lines(&mut router()?),
        (Some(arg), None) if arg == "--board" => {
            let job = parse(&read(io::stdin().lock())?)?;
            answer(&board::route(&mut router()?, job)?)
        }
        (Some(arg), None) if arg == "--pin-distance" => {
            let PinQuery { board, from, to } = parse(&read(io::stdin().lock())?)?;
            let distance =
                pin_distance(&board, &from, &to).map_err(|error| Failure::new("board", error))?;
            answer(&PinReply {
                version: 1,
                distance,
            })
        }
        (Some(arg), None) if arg == "--crosstalk" => {
            let CrosstalkQuery {
                request,
                gap_nm,
                min_parallel_nm,
            } = parse(&read(io::stdin().lock())?)?;
            if gap_nm <= 0 || min_parallel_nm < 0 {
                return Err(Failure::new(
                    "invalid",
                    "gap_nm must be positive and min_parallel_nm nonnegative",
                ));
            }
            let reply = route(&mut router()?, &request)?;
            let exposures = request.crosstalk(&reply, gap_nm, min_parallel_nm);
            answer(&CrosstalkReply { reply, exposures })
        }
        (Some(arg), None) if arg == "--electrical" => {
            let job = parse(&read(io::stdin().lock())?)?;
            answer(&board::electrical(&job)?)
        }
        _ => Err(Failure::new(
            "usage",
            format!(
                "usage: {} [--lines | --board | --pin-distance | --crosstalk | --electrical]",
                env!("CARGO_BIN_NAME")
            ),
        )),
    }
}

/// A router with the GPU that the environment asks for.
fn router() -> Result<Router, Failure> {
    let api = match env::var("PCB_AUTOROUTER_GPU_API") {
        Ok(name) => Some(match name.to_ascii_lowercase().as_str() {
            "dx12" => GpuApi::Dx12,
            "vulkan" => GpuApi::Vulkan,
            "metal" => GpuApi::Metal,
            _ => {
                let message = "unknown GPU API; use dx12, vulkan or metal";
                return Err(Failure::new("usage", message));
            }
        }),
        Err(_) => None,
    };
    Ok(Router::with_gpu_options(GpuOptions {
        adapter: env::var("PCB_AUTOROUTER_GPU_ADAPTER").ok(),
        api,
        reuse_grids: env::var("PCB_AUTOROUTER_GPU_GRID_REUSE").as_deref() == Ok("1"),
    }))
}

/// Answers each line of the input with a line, until it closes. Empty lines get no answer.
fn lines(router: &mut Router) -> Result<(), Failure> {
    let mut input = io::stdin().lock();
    let mut line = Vec::new();
    while input.read_until(b'\n', &mut line)? > 0 {
        if !line.trim_ascii().is_empty() {
            let reply = parse(&line).and_then(|request| Ok(route(router, &request)?));
            match reply {
                Ok(reply) => answer(&reply)?,
                Err(failure) => answer(&serde_json::json!({
                    "version": 1, "error": failure.message, "code": failure.code
                }))?,
            }
        }
        line.clear();
    }
    Ok(())
}

/// Routes and writes a line to stderr for each net it starts.
fn route(router: &mut Router, request: &Request) -> Result<Reply, Error> {
    router.route_with(request, &CancelToken::new(), announce)
}

/// Writes a line to stderr for each net.
fn announce(event: Progress<'_>) {
    if let Progress::Net { name, pass, .. } = event {
        report(&serde_json::json!({"event": "route_net", "net": name, "pass": pass}));
    }
}

/// Writes one line of JSON to stdout.
fn answer(reply: &impl Serialize) -> Result<(), Failure> {
    // Stdout is line buffered in 1 KiB chunks, and a reply has no newline.
    let mut output = io::BufWriter::with_capacity(1 << 16, io::stdout().lock());
    serde_json::to_writer(&mut output, reply).map_err(io::Error::from)?;
    output.write_all(b"\n")?;
    Ok(output.flush()?)
}

/// Writes a line to stderr. That nobody reads it is no reason to lose the result.
fn report(line: &impl Display) {
    let _ = writeln!(io::stderr(), "{line}");
}

fn read(mut input: impl Read) -> Result<Vec<u8>, Failure> {
    let mut bytes = Vec::new();
    input.read_to_end(&mut bytes)?;
    Ok(bytes)
}

fn parse<T: DeserializeOwned>(bytes: &[u8]) -> Result<T, Failure> {
    serde_json::from_slice(bytes).map_err(|error| Failure::new("json", error))
}
