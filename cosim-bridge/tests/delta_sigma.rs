//! The delta-sigma example through `cosim-bridge run`: the average of its
//! output bit against its DC input, within the bound derived in
//! `examples/delta_sigma/README.md`.
#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;

use cosim_bridge::trace::{RAW_FILE, VCD_FILE};
use std::fs;
use std::path::Path;
use std::process::Command;
use std::time::Duration;

const MANIFEST: &str = include_str!("../examples/delta_sigma/manifest.toml");
const INVENTORY: &str = include_str!("../examples/delta_sigma/inventory.json");
const DESIGN: &str = include_str!("../examples/delta_sigma/modulator.v");
const DECK: &str = include_str!("../examples/delta_sigma/plant.cir");
const DECISION: &str = "q <= (above === 1'b1);";

/// The clocks of the manifest's `stop_time`.
const CLOCKS: u64 = 64;
/// The circuit of `plant.cir` and the supply of the manifest.
const VIN: f64 = 1.237;
const VDD: f64 = 3.3;
const VTH: f64 = 1.65;
const GM_OVER_C: f64 = 100e-6 / 10e-12;
/// The clock period, and the first rising edge.
const PERIOD_FS: u64 = 10_000_000;
const EDGE_FS: u64 = 5_000_000;
/// The allowance for the analog solution: how far `v(int)` may be from the
/// exact integral of the output bit.
const ANALOG_V: f64 = 1e-3;

/// The bound on `|mean - VIN / VDD|` after `n` clocks.
fn bound(n: u64) -> f64 {
    let step_v = GM_OVER_C * PERIOD_FS as f64 * 1e-15 * VDD;
    (2.0 + 2.0 * ANALOG_V / step_v) / n as f64
}

/// The changes of `q` in the VCD, as `(tick_fs, value)`.
fn q_changes(vcd: &str) -> Result<Vec<(u64, bool)>, String> {
    let id = vcd
        .lines()
        .find_map(|line| {
            let words: Vec<_> = line.split_whitespace().collect();
            match words[..] {
                ["$var", "wire", "1", id, "q", "$end"] => Some(id),
                _ => None,
            }
        })
        .ok_or("no output `q` in the VCD")?;
    let mut tick = 0;
    let mut changes = Vec::new();
    for line in vcd.lines() {
        if let Some(time) = line.strip_prefix('#') {
            tick = time.parse().map_err(|_| "bad VCD time")?;
        } else if line.get(1..) == Some(id) {
            // The unknown of `$dumpvars` comes before the value at tick zero.
            match line.as_bytes()[0] {
                b'0' => changes.push((tick, false)),
                b'1' => changes.push((tick, true)),
                _ if tick == 0 => {}
                _ => return Err(format!("`q` is unknown at {tick} fs")),
            }
        }
    }
    if changes.first().is_none_or(|&(tick, _)| tick != 0) {
        return Err("`q` has no value at tick zero".to_owned());
    }
    Ok(changes)
}

/// The points of the rawfile as `(seconds, v(int))`.
fn integrator(raw: &[u8]) -> Result<Vec<(f64, f64)>, String> {
    let marker = b"Binary:\n";
    let at = raw
        .windows(marker.len())
        .position(|window| window == marker)
        .ok_or("no binary points")?;
    let header = std::str::from_utf8(&raw[..at]).map_err(|_| "bad header")?;
    let names: Vec<_> = header
        .lines()
        .skip_while(|line| *line != "Variables:")
        .skip(1)
        .filter_map(|line| line.split_whitespace().nth(1))
        .collect();
    let column = names
        .iter()
        .position(|name| *name == "v(int)")
        .ok_or("no v(int)")?;
    Ok(raw[at + marker.len()..]
        .chunks_exact(8 * names.len())
        .map(|point| {
            let value = |i: usize| f64::from_le_bytes(point[8 * i..8 * i + 8].try_into().unwrap());
            (value(0), value(column))
        })
        .collect())
}

/// Hold a run of `clocks` clocks to the bound at every prefix, and its
/// integrator to the exact integral of its output bit.
fn check(vcd: &str, raw: &[u8], clocks: u64) -> Result<(), String> {
    let changes = q_changes(vcd)?;
    let points = integrator(raw)?;
    let end_fs = EDGE_FS + clocks * PERIOD_FS;
    if points
        .last()
        .is_none_or(|&(t, _)| t * 1e15 < end_fs as f64 - 0.5)
    {
        return Err(format!("the run is shorter than {clocks} clocks"));
    }
    // The exact integral, segment by segment of the output bit.
    let (mut next, mut from_s, mut volts, mut q) = (0, 0.0, VTH, false);
    let slope = |q: bool| GM_OVER_C * (VIN - if q { VDD } else { 0.0 });
    for (t, solved) in points {
        while let Some(&(tick, value)) = changes.get(next) {
            let at = tick as f64 * 1e-15;
            if at >= t {
                break;
            }
            volts += slope(q) * (at - from_s);
            (from_s, q, next) = (at, value, next + 1);
        }
        let exact = volts + slope(q) * (t - from_s);
        if (solved - exact).abs() > ANALOG_V {
            return Err(format!(
                "analog: v(int) is {solved} V at {t} s, not {exact} V"
            ));
        }
    }
    // Reading one value per clock is the mean of the DAC only if the bit is
    // held from edge to edge.
    if let Some(&(tick, _)) = changes
        .iter()
        .find(|&&(tick, _)| tick != 0 && tick % PERIOD_FS != EDGE_FS)
    {
        return Err(format!("edge: `q` changes off a rising edge, at {tick} fs"));
    }
    let mut ones = 0;
    for n in 1..=clocks {
        // The bit of the clock that starts at edge n - 1, read mid-period.
        let at = EDGE_FS + (n - 1) * PERIOD_FS + PERIOD_FS / 2;
        let bit = changes
            .iter()
            .rev()
            .find(|&&(tick, _)| tick <= at)
            .unwrap()
            .1;
        ones += u64::from(bit);
        let error = ones as f64 / n as f64 - VIN / VDD;
        if error.abs() > bound(n) {
            return Err(format!(
                "mean: off by {error} after {n} clocks, bound {}",
                bound(n)
            ));
        }
    }
    Ok(())
}

fn simulators_available() -> bool {
    let timeout = Duration::from_secs(10);
    let ngspice = oracle::required_ngspice(
        Some("ngspice-47"),
        timeout,
        "the delta-sigma example cannot run",
    );
    let icarus = ["iverilog", "vvp"]
        .iter()
        .all(|tool| oracle::probe(tool, &["-V"], timeout).unwrap().is_some());
    if !icarus {
        assert!(
            std::env::var_os("COSIM_BRIDGE_REQUIRE_IVERILOG").is_none_or(|v| v.is_empty()),
            "the delta-sigma example requires both iverilog and vvp"
        );
        eprintln!("skipped: iverilog or vvp missing");
    }
    ngspice.is_some() && icarus
}

/// Run `design` in `dir` through the command and read its two traces.
fn simulate(dir: &Path, design: &str) -> (String, Vec<u8>) {
    for (name, text) in [
        ("manifest.toml", MANIFEST),
        ("inventory.json", INVENTORY),
        ("modulator.v", design),
        ("plant.cir", DECK),
    ] {
        fs::write(dir.join(name), text).unwrap();
    }
    let result = Command::new(env!("CARGO_BIN_EXE_cosim-bridge"))
        .current_dir(dir)
        .env("TMPDIR", dir)
        .args(["run", "manifest.toml", "--inventory", "inventory.json"])
        .args(["--top", "modulator", "--verilog", "modulator.v"])
        .args(["--spice", "plant.cir", "--out", "out"])
        .output()
        .unwrap();
    assert!(result.status.success(), "{result:?}");
    (
        fs::read_to_string(dir.join("out").join(VCD_FILE)).unwrap(),
        fs::read(dir.join("out").join(RAW_FILE)).unwrap(),
    )
}

#[test]
fn the_average_output_follows_the_input_and_wrong_outputs_fail() {
    if !simulators_available() {
        return;
    }
    let dir = oracle::unique_dir("delta-sigma", "run");
    let (vcd, raw) = simulate(&dir, DESIGN);
    check(&vcd, &raw, CLOCKS).unwrap();

    // Missing output: no `q`, no values for it, or too short a run.
    let unnamed = vcd.replace(" q $end", " p $end");
    assert!(check(&unnamed, &raw, CLOCKS)
        .unwrap_err()
        .contains("no output"));
    let header = &vcd[..vcd.find("#0").unwrap()];
    assert!(check(header, &raw, CLOCKS)
        .unwrap_err()
        .contains("no value"));
    assert!(check(&vcd, &raw, CLOCKS + 1)
        .unwrap_err()
        .contains("shorter"));
    // An output that the integrator did not see.
    let stuck = vcd.replace("\n1!", "\n0!");
    assert!(check(&stuck, &raw, CLOCKS)
        .unwrap_err()
        .starts_with("analog"));

    // Wrong designs run to the end, and their average is off.
    assert!(DESIGN.contains(DECISION));
    for wrong in ["q <= 1'b0;", "q <= (above !== 1'b1);", "q <= ~q;"] {
        let (vcd, raw) = simulate(&dir, &DESIGN.replace(DECISION, wrong));
        let error = check(&vcd, &raw, CLOCKS).unwrap_err();
        assert!(error.starts_with("mean"), "{wrong}: {error}");
    }
    // Half-period pulses read as the right bits in the middle of each clock,
    // and drive the DAC for half as long.
    let flip_flop = format!("always @(posedge clk) {DECISION}");
    assert!(DESIGN.contains(&flip_flop));
    let pulses = "integer phase = 0;
    always @(posedge clk) q <= 1'b0;
    always @(negedge clk) begin
        if (phase == 0 || phase == 3 || phase == 5) q <= 1'b1;
        phase = (phase + 1) % 8;
    end";
    let (vcd, raw) = simulate(&dir, &DESIGN.replace(&flip_flop, pulses));
    let error = check(&vcd, &raw, CLOCKS).unwrap_err();
    assert!(error.starts_with("edge"), "{error}");
    fs::remove_dir_all(dir).unwrap();
}
