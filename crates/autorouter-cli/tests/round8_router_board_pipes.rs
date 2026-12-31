//! The program as its caller drives it (`specs/PROGRAM.md`).

#[path = "../../pcb-autorouter/tests/demo/mod.rs"]
mod demo;

use std::{
    io::{BufRead, BufReader, Read, Write},
    process::{Child, ChildStdin, ChildStdout, Command, Output, Stdio},
    thread,
};

use ecad_model::Point;
use ecad_model::board::{Board, Component, Pad, Track, Via};
use ecad_model::geometry::{Contour, Shape};
use ecad_model::layer::Layer;
use pcb_autorouter::board::{BoardOptions, NetSelect, add_pours, route_board, suggest_pours};
use serde_json::{Value, json};

const WORKER: &str = env!("CARGO_BIN_EXE_pcb-autorouter");

fn start(args: &[&str]) -> Child {
    Command::new(WORKER)
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap()
}

/// Runs the program on one input to its end.
fn run(args: &[&str], input: Vec<u8>) -> Output {
    let mut child = start(args);
    let mut pipe = child.stdin.take().unwrap();
    let writer = thread::spawn(move || pipe.write_all(&input));
    let output = child.wait_with_output().unwrap();
    writer.join().unwrap().unwrap();
    output
}

fn job(backend: &str, net: &str, y: i64) -> Value {
    let end = |x: i64| json!([{"x_nm": x, "y_nm": y, "layers": ["F.Cu"]}]);
    json!({
        "version": 1, "backend": backend, "grid_nm": 250_000,
        "layers": ["F.Cu"], "routing_layers": ["F.Cu"],
        "outline": [[0, 0], [10_000_000, 0], [10_000_000, 8_000_000], [0, 8_000_000]],
        "nets": [{"name": net, "pass": "other", "width_nm": 200_000, "clearance_nm": 150_000,
            "via_diameter_nm": 650_000, "via_drill_nm": 300_000,
            "groups": [end(1_000_000), end(8_000_000)]}]
    })
}

fn request() -> Vec<u8> {
    serde_json::to_vec(&job("cpu", "A", 3_000_000)).unwrap()
}

/// The program with `--lines`.
struct Lines {
    child: Child,
    input: ChildStdin,
    output: BufReader<ChildStdout>,
}

impl Lines {
    /// Nobody reads its progress.
    fn start() -> Self {
        let mut child = start(&["--lines"]);
        drop(child.stderr.take());
        Self {
            input: child.stdin.take().unwrap(),
            output: BufReader::new(child.stdout.take().unwrap()),
            child,
        }
    }

    fn ask(&mut self, line: &str) -> Value {
        writeln!(self.input, "{line}").unwrap();
        let mut answer = String::new();
        self.output.read_line(&mut answer).unwrap();
        assert!(answer.ends_with('\n'), "{answer}");
        serde_json::from_str(&answer).unwrap()
    }

    fn route(&mut self, backend: &str, net: &str, y: i64) -> Value {
        let reply = self.ask(&job(backend, net, y).to_string());
        assert_eq!(reply["tracks"][0]["net"], net);
        assert_eq!(reply["unresolved"], json!([]));
        assert_eq!(reply["metrics"]["net_attempts"], 1);
        reply
    }

    fn finish(mut self) {
        drop(self.input);
        let mut rest = String::new();
        self.output.read_to_string(&mut rest).unwrap();
        assert_eq!(rest, "");
        assert_eq!(self.child.wait().unwrap().code(), Some(0));
    }
}

/// AR-PRG-2
#[test]
fn a_reply_comes_when_nobody_reads_the_progress() {
    let mut child = start(&[]);
    drop(child.stderr.take());
    child.stdin.take().unwrap().write_all(&request()).unwrap();
    let output = child.wait_with_output().unwrap();
    assert!(output.status.success());
    let reply: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(reply["metrics"]["routed_nets"], 1);
}

/// AR-PRG-1
#[test]
fn a_request_of_40_mib_is_read() {
    let mut input = request();
    let text = |index: usize| {
        let x = 9_000_000 + index as i64 % 9 * 100_000;
        let polygon = json!([[x, 100], [x + 50_000, 100], [x + 50_000, 50_000]]);
        json!({"layer": "F.Cu", "net": "B", "clearance_nm": 0, "polygon": polygon}).to_string()
    };
    assert_eq!(input.pop(), Some(b'}'));
    input.extend(b",\"obstacles\":[");
    input.extend((0..1_000).map(text).collect::<Vec<_>>().join(",").bytes());
    input.extend(b"]");
    input.resize(40 * 1024 * 1024, b' ');
    input.extend(b"}");
    let output = run(&[], input);
    let error = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "{error}");
    let reply: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(reply["metrics"]["routed_nets"], 1);
}

/// AR-PRG-3
#[test]
fn an_error_is_a_line_with_a_code_and_ends_with_code_1() {
    let error = |args: &[&str], input: &str| {
        let mut child = start(args);
        // A wrong argument is told before anything is read.
        let _ = child.stdin.take().unwrap().write_all(input.as_bytes());
        let output = child.wait_with_output().unwrap();
        assert_eq!(output.status.code(), Some(1));
        assert_eq!(output.stdout, [] as [u8; 0]);
        let error: Value = serde_json::from_slice(&output.stderr).unwrap();
        assert_eq!(error["event"], "error");
        [&error["code"], &error["message"]].map(|text| text.as_str().unwrap().to_owned())
    };
    let usage =
        "usage: pcb-autorouter [--lines | --board | --pin-distance | --crosstalk | --electrical]";
    assert_eq!(error(&["--nothing"], ""), ["usage", usage]);
    assert_eq!(error(&["--lines", "extra"], ""), ["usage", usage]);
    assert_eq!(error(&[], "{ incomplete")[0], "json");
    let mut wrong = job("cpu", "A", 3_000_000);
    wrong["grid_nm"] = json!(0);
    assert_eq!(error(&[], &wrong.to_string())[0], "invalid");
    assert_eq!(error(&["--board"], r#"{"board": {}}"#)[0], "board");
    assert_eq!(
        error(
            &["--pin-distance"],
            r#"{"board": {}, "from": "U1.3", "to": "J1.2"}"#
        )[0],
        "board"
    );
    let bad = json!({"request": wrong, "gap_nm": 0, "min_parallel_nm": 0});
    assert_eq!(error(&["--crosstalk"], &bad.to_string())[0], "invalid");
    assert_eq!(
        error(&["--board"], r#"{"board": {}, "options": {"gird": 1}}"#)[0],
        "json"
    );

    let mut child = start(&["--nothing"]);
    drop(child.stderr.take());
    assert_eq!(child.wait().unwrap().code(), Some(1));
}

/// AR-PRG-11
#[test]
fn crosstalk_reports_parallel_run_alongside_the_route() {
    let mut request = job("cpu", "A", 3_000_000);
    request["nets"]
        .as_array_mut()
        .unwrap()
        .push(job("cpu", "B", 3_500_000)["nets"][0].take());
    let input = json!({"request": request, "gap_nm": 400_000, "min_parallel_nm": 4_000_000});
    let output = run(&["--crosstalk"], serde_json::to_vec(&input).unwrap());
    assert!(output.status.success());
    let answer: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(answer["reply"]["tracks"].as_array().unwrap().len(), 2);
    let exposures = answer["exposures"].as_array().unwrap();
    assert_eq!(exposures.len(), 1);
    assert_eq!(exposures[0]["gap_nm"], 300_000.0);
    assert_eq!(exposures[0]["parallel_nm"], 7_000_000.0);
}

/// AR-PRG-10
#[test]
fn named_pin_distances_need_no_outline_or_routing_job() {
    let mut board = Board::default();
    board.components.push(Component {
        designator: "U1".into(),
        ..Component::default()
    });
    for (number, position) in [("A1", Point::ZERO), ("B2", Point::from_mm(3.0, 4.0))] {
        board.pads.push(Pad {
            component: Some(0),
            number: number.into(),
            position,
            ..Pad::default()
        });
    }
    let input = json!({"board": board, "from": "U1.A1", "to": "U1.B2"});
    let output = run(&["--pin-distance"], serde_json::to_vec(&input).unwrap());
    assert!(output.status.success());
    assert_eq!(output.stderr, [] as [u8; 0]);
    let answer: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(answer["version"], 1);
    assert_eq!(answer["pads"], json!([0, 1]));
    assert_eq!(answer["geometry"]["straight_nm"], 5_000_000.0);
    assert_eq!(answer["routed"]["status"], "no_shared_net");
}

/// AR-PRG-6, AR-PRG-7
#[test]
fn each_line_has_its_answer_and_a_broken_one_ends_nothing() {
    let mut lines = Lines::start();
    let first = lines.route("cpu", "First", 3_000_000);
    assert_eq!(first["metrics"]["gpu_device_reused"], false);
    let error = lines.ask("{ incomplete");
    assert_eq!(error["version"], 1);
    assert_eq!(error["code"], "json");
    assert!(error["error"].as_str().unwrap().contains("key"), "{error}");
    let mut wrong = job("cpu", "A", 3_000_000);
    wrong["version"] = json!(2);
    assert_eq!(lines.ask(&wrong.to_string())["code"], "invalid");
    writeln!(lines.input).unwrap();
    let second = lines.route("auto", "Second", 4_000_000);
    assert_eq!(second["backend"], "cpu");
    assert_ne!(first["tracks"][0]["start"], second["tracks"][0]["start"]);
    lines.finish();
}

/// AR-PRG-6
#[test]
#[ignore = "requires a DX12 or Vulkan hardware adapter"]
fn lines_keep_the_gpu_open_and_the_results_apart() {
    let mut lines = Lines::start();
    let first = lines.route("gpu", "GpuFirst", 3_000_000);
    assert_eq!(first["metrics"]["gpu_device_reused"], false);
    assert!(first["metrics"]["gpu_dispatches"].as_u64().unwrap() > 0);
    let cpu = lines.route("cpu", "CpuMiddle", 3_500_000);
    assert_eq!(cpu["metrics"]["gpu_device_reused"], false);
    assert_eq!(cpu["metrics"]["gpu_dispatches"], 0);
    let second = lines.route("gpu", "GpuSecond", 4_000_000);
    assert_eq!(second["metrics"]["gpu_device_reused"], true);
    assert_eq!(second["metrics"]["gpu_init_ms"], 0);
    assert_eq!(first["metrics"]["adapter"], second["metrics"]["adapter"]);
    assert_ne!(first["tracks"][0]["start"], second["tracks"][0]["start"]);
    lines.finish();
}

/// AR-PRG-8, AR-PRG-9
#[test]
fn a_board_gets_the_copper_that_the_library_gives_it() {
    let mut board = demo::board();
    let options = BoardOptions {
        nets: NetSelect::names(["D?", "SCL", "NONE*"]),
        ..demo::options()
    };
    let pours = suggest_pours(&board, &options);
    add_pours(&mut board, &pours, &options).unwrap();
    let input = serde_json::to_vec(&json!({"board": board, "options": options})).unwrap();
    let output = run(&["--board"], input);
    let error = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "{error}");
    let answer: Value = serde_json::from_slice(&output.stdout).unwrap();
    let started = |net| error.contains(&format!("{{\"event\":\"route_net\",\"net\":\"{net}\""));
    assert!(started("SCL"), "{error}");

    let routed = route_board(&mut board, &options).unwrap();
    let tracks: Vec<Track> = serde_json::from_value(answer["tracks"].clone()).unwrap();
    let vias: Vec<Via> = serde_json::from_value(answer["vias"].clone()).unwrap();
    assert_ne!(tracks, []);
    assert_eq!(tracks, board.tracks[routed.first_track..]);
    assert_eq!(vias, board.vias[routed.first_via..]);
    let open: Vec<_> = answer["open"].as_array().unwrap().iter().collect();
    assert_eq!(open.len(), routed.open.len());
    let fills = answer["fills"].as_array().unwrap();
    assert_eq!(fills.len(), board.zones.len());
    for fill in fills {
        let zone = &board.zones[fill["zone"].as_u64().unwrap() as usize];
        assert_eq!(fill["fill"], serde_json::to_value(&zone.fill).unwrap());
    }
    assert_eq!(answer["unmatched"][0]["name"], "NONE*");
    assert_eq!(answer["moves"], json!([]));
    assert_eq!(answer["mended"], json!(routed.mended));
}

/// AR-PRG-12, AR-EM-15
#[test]
fn electrical_reports_the_coupling_on_a_board_as_it_is() {
    let mut board = Board {
        copper_layer_count: 2,
        outlines: vec![Contour::rect(Point::ZERO, Point::from_mm(30.0, 10.0))],
        ..Board::default()
    };
    for (name, y) in [("SW", 5.0), ("FB", 5.4)] {
        let net = board.intern_net(name);
        board.tracks.push(Track {
            layer: Layer::TOP_COPPER,
            width: 200_000,
            shape: Shape::Line {
                start: Point::from_mm(5.0, y),
                end: Point::from_mm(25.0, y),
            },
            net: Some(net),
            component: None,
            id: None,
        });
    }
    let nets = json!({
        "SW": {"aggressor": {"voltage_swing_v": 5.0, "rise_time_s": 5e-9}},
        "FB": {"victim": {"load_impedance_ohm": 1e5}}
    });
    let input = json!({"board": board, "options": {"electrical": {"nets": nets}}});
    let output = run(&["--electrical"], serde_json::to_vec(&input).unwrap());
    assert!(output.status.success());
    let answer: Value = serde_json::from_slice(&output.stdout).unwrap();
    let report = &answer["electrical"];
    assert_eq!(report["pairs"], 1);
    assert_eq!(report["worst"][0]["aggressor"], "SW");
    assert_eq!(report["worst"][0]["quantitative"], false);
    assert_eq!(report["worst"][0].get("near_end_v"), None);
    let none = run(
        &["--electrical"],
        serde_json::to_vec(&json!({"board": board})).unwrap(),
    );
    let none: Value = serde_json::from_slice(&none.stdout).unwrap();
    assert_eq!(none, json!({"version": 1, "electrical": null}));
}
