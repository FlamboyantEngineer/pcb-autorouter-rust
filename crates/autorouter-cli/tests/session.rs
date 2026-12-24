//! Drives the program as its caller does.

mod fixture;

use std::{
    fs,
    io::{BufRead, BufReader, Write},
    process::{Child, ChildStderr, ChildStdin, ChildStdout, Command, Stdio},
};

use serde_json::{Value, json};

const WORKER: &str = env!("CARGO_BIN_EXE_pcb-autorouter");

#[test]
fn standalone_fixture_only_removes_its_own_synthetic_spool() {
    let fixture = fixture::Fixture::in_root(None);
    let path = fixture.to_path_buf();
    for name in ["request.json", "result.json", "result.json.part"] {
        fs::write(path.join(name), b"{}").unwrap();
    }
    drop(fixture);
    assert!(!path.exists());

    let fixture = fixture::Fixture::in_root(None);
    let path = fixture.to_path_buf();
    let history = path.join("history.csv");
    let request = path.join("request.json");
    fs::write(&history, b"keep").unwrap();
    fs::write(&request, b"{}").unwrap();
    drop(fixture);
    assert_eq!(fs::read(&history).unwrap(), b"keep");
    assert_eq!(fs::read(&request).unwrap(), b"{}");
    fs::remove_file(history).unwrap();
    fs::remove_file(request).unwrap();
    fs::remove_file(path.join(".owner")).unwrap();
    fs::remove_dir(path).unwrap();
}

struct WorkerSession {
    directory: fixture::Fixture,
    child: Child,
    input: Option<ChildStdin>,
    output: BufReader<ChildStdout>,
    errors: BufReader<ChildStderr>,
}

impl WorkerSession {
    fn start() -> Self {
        let directory = fixture::Fixture::new();
        let mut child = Command::new(WORKER)
            .arg("--session")
            .current_dir(&directory)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let mut session = Self {
            directory,
            input: child.stdin.take(),
            output: BufReader::new(child.stdout.take().unwrap()),
            errors: BufReader::new(child.stderr.take().unwrap()),
            child,
        };
        assert_eq!(session.signal(), "ready");
        session
    }

    fn signal(&mut self) -> String {
        let mut line = String::new();
        self.output.read_line(&mut line).unwrap();
        line.trim_end_matches(['\r', '\n']).to_owned()
    }

    fn result(&mut self, expected: &str) -> Value {
        let input = self.input.as_mut().unwrap();
        input.write_all(b"route\n").unwrap();
        input.flush().unwrap();
        assert_eq!(self.signal(), expected);
        loop {
            let mut line = String::new();
            assert!(self.errors.read_line(&mut line).unwrap() > 0);
            if line.trim_end_matches(['\r', '\n']) == "session-job-end" {
                break;
            }
        }
        let result = self.directory.join("result.json");
        let result_part = self.directory.join("result.json.part");
        assert!(!result_part.exists());
        let value = serde_json::from_slice(&fs::read(&result).unwrap()).unwrap();
        fs::remove_file(result).unwrap();
        fs::remove_file(self.directory.join("request.json")).unwrap();
        value
    }

    fn route(&mut self, backend: &str, net: &str, offset: i64) -> Value {
        fs::write(
            self.directory.join("request.json"),
            serde_json::to_vec(&request(backend, net, offset)).unwrap(),
        )
        .unwrap();
        let output = self.result("ok");
        assert_eq!(output["tracks"][0]["net"], net);
        assert_eq!(output["unresolved"], json!([]));
        assert_eq!(output["metrics"]["routed_nets"], 1);
        assert_eq!(output["metrics"]["net_attempts"], 1);
        output
    }

    fn finish(mut self) {
        self.input.take();
        assert!(self.child.wait().unwrap().success());
    }
}

impl Drop for WorkerSession {
    fn drop(&mut self) {
        if self.child.try_wait().ok().flatten().is_none() {
            let _ = self.child.kill();
            let _ = self.child.wait();
        }
    }
}

fn request(backend: &str, net: &str, offset: i64) -> Value {
    let y = 3_000_000 + offset;
    json!({
        "version":1, "backend":backend, "grid_nm":250_000,
        "layers":["F.Cu"], "routing_layers":["F.Cu"],
        "outline":[[0,0],[10_000_000,0],[10_000_000,8_000_000],[0,8_000_000]],
        "nets":[{"name":net,"pass":"other","width_nm":200_000,"clearance_nm":150_000,
            "via_diameter_nm":650_000,"via_drill_nm":300_000,
            "groups":[[{"x_nm":1_000_000,"y_nm":y,"layers":["F.Cu"]}],
                      [{"x_nm":8_000_000,"y_nm":y,"layers":["F.Cu"]}]]}]
    })
}

#[test]
fn session_runs_independent_cpu_jobs_after_recoverable_input_errors() {
    let mut session = WorkerSession::start();
    let first = session.route("cpu", "FirstNet", 0);
    assert_eq!(first["metrics"]["gpu_device_reused"], false);
    assert_eq!(first["metrics"]["gpu_init_ms"], 0);
    fs::write(session.directory.join("request.json"), b"{ incomplete").unwrap();
    assert!(session.result("error")["error"].is_string());
    fs::File::create(session.directory.join("request.json"))
        .unwrap()
        .set_len(32 * 1024 * 1024 + 1)
        .unwrap();
    assert_eq!(session.result("error")["error"], "request exceeds 32 MiB");
    let second = session.route("auto", "SecondNet", 1_000_000);
    assert_eq!(second["backend"], "cpu");
    assert_eq!(second["metrics"]["gpu_device_reused"], false);
    assert_ne!(first["tracks"][0]["start"], second["tracks"][0]["start"]);
    session.finish();
}

#[test]
fn session_rejects_long_commands_and_new_flags_are_validated() {
    let mut session = WorkerSession::start();
    session
        .input
        .as_mut()
        .unwrap()
        .write_all(b"route12345\n")
        .unwrap();
    assert_eq!(session.signal(), "");
    assert!(!session.child.wait().unwrap().success());
    let result = Command::new(WORKER)
        .args(["--session", "extra"])
        .output()
        .unwrap();
    assert!(!result.status.success());
    assert_eq!(result.stdout, [] as [u8; 0]);
    let error: Value = serde_json::from_slice(&result.stderr).unwrap();
    assert_eq!(
        error["message"],
        "usage: pcb-autorouter [--session | --session-probe]"
    );
    let probe = Command::new(WORKER)
        .arg("--session-probe")
        .output()
        .unwrap();
    assert!(probe.status.success());
    assert_eq!(
        String::from_utf8(probe.stdout).unwrap().trim_end(),
        "session-v1"
    );
    assert_eq!(probe.stderr, [] as [u8; 0]);
}

#[test]
#[ignore = "requires a DX12 or Vulkan hardware adapter"]
fn session_reuses_only_completed_gpu_context_and_keeps_metrics_and_routes_fresh() {
    let mut session = WorkerSession::start();
    let first = session.route("gpu", "GpuFirst", 0);
    assert_eq!(first["metrics"]["gpu_device_reused"], false);
    assert!(first["metrics"]["gpu_dispatches"].as_u64().unwrap() > 0);
    let cpu = session.route("cpu", "CpuMiddle", 500_000);
    assert_eq!(cpu["metrics"]["gpu_device_reused"], false);
    assert_eq!(cpu["metrics"]["gpu_dispatches"], 0);
    let second = session.route("gpu", "GpuSecond", 1_000_000);
    assert_eq!(second["metrics"]["gpu_device_reused"], true);
    assert_eq!(second["metrics"]["gpu_init_ms"], 0);
    assert_eq!(first["metrics"]["adapter"], second["metrics"]["adapter"]);
    assert_ne!(first["tracks"][0]["start"], second["tracks"][0]["start"]);
    session.finish();
}
