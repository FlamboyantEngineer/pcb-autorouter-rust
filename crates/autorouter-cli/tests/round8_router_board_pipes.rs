//! The program when its caller does not read everything it writes (`specs/PROGRAM.md`).

use std::{
    fs,
    io::{BufRead, BufReader, Read, Write},
    process::{Command, Stdio},
};

use serde_json::{Value, json};

const WORKER: &str = env!("CARGO_BIN_EXE_pcb-autorouter");

fn request() -> Vec<u8> {
    let end = |x: i64| json!([{"x_nm": x, "y_nm": 3_000_000, "layers": ["F.Cu"]}]);
    serde_json::to_vec(&json!({
        "version": 1, "backend": "cpu", "grid_nm": 250_000,
        "layers": ["F.Cu"], "routing_layers": ["F.Cu"],
        "outline": [[0, 0], [10_000_000, 0], [10_000_000, 8_000_000], [0, 8_000_000]],
        "nets": [{"name": "A", "pass": "other", "width_nm": 200_000, "clearance_nm": 150_000,
            "via_diameter_nm": 650_000, "via_drill_nm": 300_000,
            "groups": [end(1_000_000), end(8_000_000)]}]
    }))
    .unwrap()
}

/// AR-PRG-2
#[test]
fn a_reply_comes_when_nobody_reads_the_progress() {
    let mut child = Command::new(WORKER)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    drop(child.stderr.take());
    child.stdin.take().unwrap().write_all(&request()).unwrap();
    let mut reply = Vec::new();
    child
        .stdout
        .take()
        .unwrap()
        .read_to_end(&mut reply)
        .unwrap();
    assert!(child.wait().unwrap().success());
    let reply: Value = serde_json::from_slice(&reply).unwrap();
    assert_eq!(reply["metrics"]["routed_nets"], 1);
}

/// AR-PRG-2, AR-PRG-3
#[test]
fn a_session_goes_on_when_nobody_reads_the_progress() {
    let directory =
        std::env::temp_dir().join(format!("pcb-autorouter-pipes-{}", std::process::id()));
    fs::create_dir(&directory).unwrap();
    let mut child = Command::new(WORKER)
        .arg("--session")
        .current_dir(&directory)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    drop(child.stderr.take());
    let mut input = child.stdin.take().unwrap();
    let mut output = BufReader::new(child.stdout.take().unwrap()).lines();
    let mut answer = || output.next().unwrap().unwrap();
    assert_eq!(answer(), "ready");
    for (content, expected) in [
        (request(), "ok"),
        (b"{".to_vec(), "error"),
        (request(), "ok"),
    ] {
        fs::write(directory.join("request.json"), content).unwrap();
        input.write_all(b"route\n").unwrap();
        assert_eq!(answer(), expected);
        fs::remove_file(directory.join("result.json")).unwrap();
    }
    drop(input);
    assert!(child.wait().unwrap().success());
    fs::remove_dir_all(&directory).unwrap();
}

/// AR-PRG-3
#[test]
fn an_error_without_a_reader_ends_with_code_1() {
    let mut child = Command::new(WORKER)
        .arg("--nothing")
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    drop(child.stderr.take());
    assert_eq!(child.wait().unwrap().code(), Some(1));
    // The probe line itself is a result: without a reader it is an error, not a panic.
    let mut child = Command::new(WORKER)
        .arg("--session-probe")
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    drop(child.stdout.take());
    assert_ne!(child.wait().unwrap().code(), Some(101));
}
