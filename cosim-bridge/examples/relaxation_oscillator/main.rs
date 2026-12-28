//! A relaxation oscillator closed through both engines: a Verilog inverter in
//! Icarus Verilog charges and discharges a capacitor in an ngspice netlist,
//! and the receiver on that capacitor switches the inverter.
//!
//! ```text
//! cargo run --example relaxation_oscillator [OUTPUT_DIR]
//! ```
//!
//! It needs `ngspice`, `iverilog`, `vvp` and a C compiler (`cc`, or `$CC`).
//! The trace bundle goes to `OUTPUT_DIR`, `target/relaxation_oscillator` of
//! the current directory by default. The exit status is nonzero if the run
//! fails or the measured period is outside [`TOLERANCE`].

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::e2l::Threshold;
use cosim_bridge::connect::Logic;
use cosim_bridge::iverilog::{IcarusDigital, Options as IcarusOptions};
use cosim_bridge::manifest::{Limits, Manifest, Profile};
use cosim_bridge::ngspice::{NgspiceEngine, Options as NgspiceOptions};
use cosim_bridge::scheduler::Coordinator;
use cosim_bridge::trace::{
    write_bundle, BundleOptions, RecordingAnalog, RecordingDigital, RAW_FILE, SUMMARY_FILE,
    VCD_FILE,
};
use std::error::Error;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::Duration;

/// The series resistance and the capacitance of `plant.cir`.
const R1_OHM: f64 = 900.0;
const C1_F: f64 = 10.0e-12;
/// The child's largest time step, 5 ps.
const MAX_STEP_FS: u64 = 5_000;
/// How far the measured period may be from the closed form, as a fraction of
/// it. Each of the two edges of a period is seen up to one 20 ps grid step
/// late, and the capacitor overshoots its threshold meanwhile, which adds at
/// most half a step on the way back: 3 steps of 20 ps in 13.9 ns, 0.43 %.
const TOLERANCE: f64 = 0.005;
const FS_PER_NS: f64 = 1.0e6;

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

/// Fail with the program's name if it cannot be started.
fn require(program: &str, version_flag: &str) -> Result<(), String> {
    Command::new(program)
        .arg(version_flag)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(drop)
        .map_err(|error| format!("this example needs `{program}`, which did not start: {error}"))
}

/// The period of the oscillator from the circuit. The capacitor charges
/// towards `v_high` through `r_out_high + R1` from `v_il` to `v_ih`, then
/// discharges towards 0 V through `r_out_low + R1` back to `v_il`.
fn expected_period_s(manifest: &Manifest) -> Result<f64, String> {
    let (Some(Profile::L2e(driver)), Some(Profile::E2l(receiver))) = (
        manifest.profiles.get("driver"),
        manifest.profiles.get("receiver"),
    ) else {
        return Err("manifest.toml needs the profiles `driver` and `receiver`".into());
    };
    let (Threshold::Fixed(v_il), Threshold::Fixed(v_ih)) = (receiver.v_il, receiver.v_ih) else {
        return Err("the receiver's thresholds must be fixed voltages".into());
    };
    let rise = (driver.r_out_high + R1_OHM) * C1_F;
    let fall = (driver.r_out_low + R1_OHM) * C1_F;
    Ok(rise * ((driver.v_high - v_il) / (driver.v_high - v_ih)).ln() + fall * (v_ih / v_il).ln())
}

/// Run the oscillator, write its traces and report whether the period passed.
fn run() -> Result<bool, Box<dyn Error>> {
    require("ngspice", "--version")?;
    require("iverilog", "-V")?;
    require("vvp", "-V")?;
    let cc = std::env::var("CC").unwrap_or_else(|_| "cc".to_owned());
    require(&cc, "--version")?;

    let files = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/relaxation_oscillator");
    let out = std::env::args_os().nth(1).map_or_else(
        || PathBuf::from("target/relaxation_oscillator"),
        PathBuf::from,
    );

    // The manifest, bound to the design's ports and the netlist's nodes.
    let text = std::fs::read_to_string(files.join("manifest.toml"))?;
    let manifest =
        Manifest::from_toml(&text, Limits::default()).map_err(|report| report.to_json())?;
    let ports = [
        Port {
            name: "sense".to_owned(),
            direction: PortDirection::Input,
            width: 1,
        },
        Port {
            name: "drive".to_owned(),
            direction: PortDirection::Output,
            width: 1,
        },
    ];
    let nodes = ["pin", "cap"];
    let boundary = Boundary::bind(&manifest, &ports, &nodes, Limits::default())
        .map_err(|report| report.to_json())?;
    let coordinator_inputs = boundary.power_on_inputs().to_vec();

    // The two engines, each behind a recorder.
    let digital = IcarusDigital::compile(
        &[files.join("oscillator.v")],
        "oscillator",
        &ports,
        boundary.outputs(),
        boundary.inputs(),
        IcarusOptions {
            poll_fs: manifest.precision_fs,
            ..IcarusOptions::default()
        },
    )?;
    let mut digital =
        RecordingDigital::new(digital, &boundary.output_names(), &boundary.input_names())?;
    let netlist = std::fs::read_to_string(files.join("plant.cir"))?;
    let analog = NgspiceEngine::from_manifest(
        "ngspice",
        &netlist,
        &manifest,
        boundary,
        &nodes,
        NgspiceOptions {
            max_step_fs: MAX_STEP_FS,
            stop_fs: manifest.stop_time_fs,
            timeout: Duration::from_secs(60),
        },
    )?;
    let mut analog = RecordingAnalog::new(analog)?;

    let summary = Coordinator::new(manifest.options())
        .with_power_on(&coordinator_inputs)
        .run_to(&mut digital, &mut analog, manifest.stop_time_fs)?;

    let (mut digital, digital_trace) = digital.finish()?;
    let (analog, analog_trace) = analog.finish()?;
    if let Some(error) = digital.take_failure() {
        return Err(error.into());
    }
    analog.shutdown(Duration::from_secs(5))?;
    write_bundle(
        &out,
        &digital_trace,
        &analog_trace,
        Ok(summary),
        text.as_bytes(),
        BundleOptions::default(),
    )?;
    let out = out.canonicalize()?;
    println!("VCD:          {}", out.join(VCD_FILE).display());
    println!("rawfile:      {}", out.join(RAW_FILE).display());
    println!("run metadata: {}", out.join(SUMMARY_FILE).display());

    // The period, between the rising edges of `drive`, the only output. The
    // edge at tick zero starts from an empty capacitor, not from `v_il`, so
    // it is left out.
    let rises: Vec<u64> = digital_trace
        .values()
        .skip(digital_trace.signal_count())
        .filter(|&(tick_fs, index, value)| tick_fs > 0 && index == 0 && value == [Logic::One])
        .map(|(tick_fs, _, _)| tick_fs)
        .collect();
    let [first, .., last] = rises[..] else {
        return Err(format!("`drive` rose {} times, too few for a period", rises.len()).into());
    };
    let periods = rises.len() - 1;
    let measured_ns = (last - first) as f64 / periods as f64 / FS_PER_NS;
    let expected_ns = expected_period_s(&manifest)? * 1.0e9;
    let error = (measured_ns - expected_ns) / expected_ns;
    let passed = error.abs() <= TOLERANCE;
    println!("expected period: {expected_ns:.4} ns");
    println!("  = (100 + 900) ohm * 10 pF * (ln((3.3 - 1.1) / (3.3 - 2.2)) + ln(2.2 / 1.1))");
    println!("  = 2 * 10 ns * ln 2: charge from 1.1 V to 2.2 V, then discharge back");
    println!("measured period: {measured_ns:.4} ns, mean of {periods}");
    println!(
        "{}: error {:+.3} %, tolerance {:.1} %",
        if passed { "PASS" } else { "FAIL" },
        100.0 * error,
        100.0 * TOLERANCE
    );
    Ok(passed)
}
