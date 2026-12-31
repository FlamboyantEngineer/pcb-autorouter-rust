//! What the electrical mode costs and gains on made-up boards of growing size.
//!
//! ```sh
//! cargo run --release --example electrical_benchmark -- 40 80 160
//! ```
//!
//! Each number is a count of nets. A row has the time, the search states, the open nets, the vias, the length and the
//! weighted risk without the mode and with it. `--critical` makes a source and a victim of every net. `--light` and
//! `--thorough` take another preset, `--seed 1` places the pads in another way, and `--memory` runs one size in one mode and tells the most memory it took:
//! `--memory off 80`.

use std::error::Error;
use std::time::{Duration, Instant};

use ecad_model::electrical::{Aggressor, EdgeBasis, NetElectrical, Victim};
use pcb_autorouter::{
    Dielectric, Electrical, ElectricalMode, ElectricalOptions, ElectricalPreset, ElectricalStack,
    Net, PlaneArea, PlaneCopper, Request, Router, Terminal,
};

const MM: i64 = 1_000_000;
/// Space up to which coupling counts in the risk that is shown, that of `thorough`.
const REACH: i64 = 2_500_000;

/// A small generator of numbers that are the same on every machine.
struct Numbers(u64);

impl Numbers {
    fn below(&mut self, most: i64) -> i64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % most.unsigned_abs()) as i64
    }
}

/// Two layers of tracks around two planes. The board grows with the nets, so that it stays as full.
fn board(count: i64, seed: u64, critical: bool, options: ElectricalOptions) -> Request {
    let names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"].map(str::to_owned);
    let columns = ((count * 2) as f64).sqrt().ceil() as i64;
    let side = (columns + 2) * 3;
    let outline = vec![
        [0, 0],
        [side * MM, 0],
        [side * MM, side * MM],
        [0, side * MM],
    ];
    let mut request = Request::new(outline.clone(), names.to_vec());
    request.routing_layers = vec![names[0].clone(), names[3].clone()];
    request.negotiate = true;
    request.optimize = true;
    let mut places: Vec<[i64; 2]> = (0..count * 2)
        .map(|n| [(n % columns + 1) * 3 * MM, (n / columns + 1) * 3 * MM])
        .collect();
    let mut numbers = Numbers(0x9E37_79B9_7F4A_7C15 ^ (seed << 20));
    let mut nets = std::collections::BTreeMap::new();
    for index in 0..count {
        let name = format!("N{index}");
        let first = places.swap_remove(numbers.below(places.len() as i64) as usize);
        // The nearer of some, as parts that belong together are.
        let second = (0..6.min(places.len()))
            .map(|_| numbers.below(places.len() as i64) as usize)
            .min_by_key(|&place| {
                let [x, y] = places[place];
                ((x - first[0]).abs() + (y - first[1]).abs(), place)
            })
            .map_or(first, |place| places.swap_remove(place));
        let end = |[x_nm, y_nm]: [i64; 2]| {
            vec![Terminal {
                x_nm,
                y_nm,
                layers: vec![names[0].clone()],
                ..Terminal::default()
            }]
        };
        request.nets.push(Net {
            name: name.clone(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_diameter_nm: 600_000,
            via_drill_nm: 300_000,
            groups: vec![end(first), end(second)],
            ..Net::default()
        });
        let mut own = NetElectrical::default();
        if critical || index % 5 == 0 {
            own.aggressor = Aggressor {
                voltage_swing_v: Some(5.0),
                rise_time_s: Some(2e-9),
                edge_time_basis: Some(EdgeBasis::From10To90),
                source_impedance_ohm: Some(20.0),
                ..Aggressor::default()
            };
        }
        if critical || index % 5 == 1 {
            own.victim = Victim {
                load_impedance_ohm: Some(100_000.0),
                input_capacitance_f: Some(5e-12),
                allowable_noise_v: Some(0.05),
                ..Victim::default()
            };
        }
        nets.insert(name, own);
    }
    let plane = |layer: &String| PlaneCopper {
        layer: layer.clone(),
        net: "GND".to_owned(),
        areas: vec![PlaneArea {
            outline: outline.clone(),
            holes: Vec::new(),
        }],
    };
    let space = |height_nm| Dielectric {
        height_nm,
        permittivity: Some(4.3),
    };
    request.electrical = Some(Electrical {
        options,
        nets,
        stack: Some(ElectricalStack {
            copper_nm: vec![35_000; 4],
            dielectrics: vec![space(200_000), space(1_065_000), space(200_000)],
            planes: names[1..3].iter().map(plane).collect(),
            assumed: false,
        }),
        ..Electrical::default()
    });
    request
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut options = ElectricalOptions::default();
    let mut critical = false;
    let mut memory = None;
    let mut seed = 0;
    let mut sizes = Vec::new();
    let mut words = std::env::args().skip(1);
    while let Some(word) = words.next() {
        match word.as_str() {
            "--critical" => critical = true,
            "--light" => options.preset = ElectricalPreset::Light,
            "--thorough" => options.preset = ElectricalPreset::Thorough,
            "--memory" => memory = words.next(),
            "--seed" => seed = words.next().ok_or("--seed needs a number")?.parse()?,
            size => sizes.push(size.parse::<i64>()?),
        }
    }
    println!(
        "nets mode   ms expanded(M) open vias length(mm) risk worst reroutes tables neighbours"
    );
    for size in sizes {
        for mode in [ElectricalMode::Off, ElectricalMode::On] {
            let name = if mode == ElectricalMode::On {
                "on"
            } else {
                "off"
            };
            if memory.as_ref().is_some_and(|only| only != name) {
                continue;
            }
            let mut request = board(size, seed, critical, ElectricalOptions { mode, ..options });
            let mut best = Duration::MAX;
            let mut last = None;
            for _ in 0..if size > 100 { 1 } else { 3 } {
                let started = Instant::now();
                let reply = Router::new().route(&request)?;
                best = best.min(started.elapsed());
                last = Some(reply);
            }
            let mut reply = last.ok_or("no run")?;
            let work = reply
                .electrical
                .as_ref()
                .map(|own| own.work)
                .unwrap_or_default();
            // Each preset looks around as far as it prices. All are measured alike.
            if let Some(own) = &mut request.electrical {
                own.options.reach_nm = Some(REACH);
            }
            let report = request.electrical_report(&reply).ok_or("no report")?;
            reply.apply_quality_routes();
            let length: f64 = (reply.tracks.iter())
                .map(|track| {
                    let [dx, dy] = [0, 1].map(|i| (track.end[i] - track.start[i]) as f64);
                    dx.hypot(dy) / 1e6
                })
                .sum();
            let rounds = [&reply.metrics.negotiation, &reply.metrics.rescue];
            let rounds: u64 = rounds.into_iter().flatten().map(|own| own.expanded).sum();
            let expanded = (reply.metrics.cpu_expanded + rounds) as f64 / 1e6;
            println!(
                "{size:4} {name:4} {:5} {expanded:8.2} {:4} {:4} {length:8.1} {:8.2} {:6.2} {:3}/{:<3} {:4} {:7}",
                best.as_millis(),
                reply.unresolved.len(),
                reply.vias.len(),
                report.total_risk,
                report.worst_risk,
                work.reroutes_kept,
                work.reroutes,
                work.tables,
                work.neighbours,
            );
        }
    }
    if memory.is_some() {
        let status = std::fs::read_to_string("/proc/self/status")?;
        let peak = status.lines().find(|line| line.starts_with("VmHWM"));
        println!("{}", peak.unwrap_or("no figure for memory"));
    }
    Ok(())
}
