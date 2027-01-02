//! Read the switched-RC bundles through the external wavequery CLI (#160).
//! To run the same comparison as CI with the pinned `wq` on PATH, use
//!
//! ```sh
//! cargo install --locked --git https://github.com/2AMLogic/wavequery.git \
//!   --rev b6fb5578fb1e06ee64b49f0f629a73aa075d37df --bin wq wavequery
//! COSIM_BRIDGE_REQUIRE_WQ=1 cargo test --test trace wavequery -- --nocapture
//! ```
//!
//! Without the flag, only a missing executable skips the test.

use super::{
    bundle, logic_text, oracle, simulate, Bundle, RawEncoding, Run, Timescale, FS_PER_SECOND,
    RAW_FILE, STOP_FS, SUMMARY_FILE, VCD_FILE,
};
use serde_json::{json, Value};
use std::fs;
use std::path::Path;
use std::time::Duration;

const TIMEOUT: Duration = Duration::from_secs(10);
const REQUIRE_WQ: &str = "COSIM_BRIDGE_REQUIRE_WQ";
const DIGITAL: [&str; 3] = ["cosim.drive", "cosim.sense", "cosim.edges[1:0]"];
const NODES: [&str; 2] = ["v(pin)", "v(drv)"];

fn query(dir: &Path, args: &[&str]) -> Value {
    let (verb, file) = (args[0], args[1]);
    let log = format!("wq-{verb}-{file}.log");
    let output =
        oracle::run_stage(dir, "wq", args, &log, TIMEOUT).unwrap_or_else(|error| panic!("{error}"));
    let doc: Value = serde_json::from_str(&output)
        .unwrap_or_else(|error| panic!("invalid wq JSON in {}: {error}", dir.join(log).display()));
    assert_eq!(doc["file"], file, "wq {args:?}");
    // VCD info contains only scalars, so it has no truncation flag.
    if verb != "info" || doc.get("truncated").is_some() {
        assert_eq!(doc["truncated"], false, "incomplete wq {args:?}");
    }
    match file {
        VCD_FILE => {
            assert_eq!(doc["format"], "vcd");
            assert_eq!(doc["timescale"], json!({"magnitude": 1, "unit": "fs"}));
        }
        RAW_FILE => {
            assert_eq!(doc["format"], "raw");
            assert_eq!(doc["scale"], json!({"name": "time", "kind": "time"}));
        }
        _ => unreachable!(),
    }
    doc
}

/// Schema v3 counts the declarations. Their names and types come from the
/// fixture, independently of the bundle writer and the in-tree readers.
fn check_inventory(dir: &Path, summary: &Value) -> Result<(), String> {
    let vcd = query(dir, &["signals", VCD_FILE]);
    let signals = vcd["signals"].as_array().unwrap();
    assert_eq!(summary["vcd"]["signal_count"], signals.len());
    assert_eq!(signals.len(), DIGITAL.len());
    for (index, (name, width)) in DIGITAL.into_iter().zip([1, 1, 2]).enumerate() {
        assert_eq!(signals[index]["index"], index);
        assert_eq!(signals[index]["name"], name);
        assert_eq!(signals[index]["kind"], "wire");
        assert_eq!(signals[index]["width"], width);
    }

    let raw = query(dir, &["signals", RAW_FILE]);
    let variables = raw["signals"].as_array().unwrap();
    let expected = [
        ("time", "time"),
        (NODES[0], "voltage"),
        (NODES[1], "voltage"),
        ("i(l2e)", "current"),
    ];
    assert_eq!(summary["raw"]["variable_count"], variables.len());
    assert_eq!(variables.len(), expected.len());
    for (index, (name, kind)) in expected.into_iter().enumerate() {
        let variable = &variables[index];
        assert_eq!(variable["index"], index);
        assert_eq!(variable["kind"], kind);
        if variable["name"] != name {
            return Err(format!("expected {name}, found {}", variable["name"]));
        }
    }
    Ok(())
}

/// Query one closed window per file, sized for all the events including
/// tick zero. The initial values alone cannot prove a raw sample exists.
fn slice(dir: &Path, file: &str, names: &[&str], end: Value, count: usize) -> Value {
    let doc = query(
        dir,
        &[
            "slice",
            file,
            "--signals",
            &names.join(","),
            "--start",
            "0",
            "--end",
            &end.to_string(),
            "--max-events",
            &count.to_string(),
        ],
    );
    assert_eq!(doc["start"].as_f64(), Some(0.0));
    assert_eq!(doc["end"], end);
    assert_eq!(doc["signals"].as_array().unwrap().len(), names.len());
    assert_eq!(doc["initial"].as_array().unwrap().len(), names.len());
    assert_eq!(doc["events"].as_array().unwrap().len(), count, "{file}");
    for (column, name) in names.iter().enumerate() {
        // The first raw variable is the time scale.
        let index = column + usize::from(file == RAW_FILE);
        assert_eq!(
            doc["signals"][column],
            json!({"index": index, "name": name})
        );
        assert_eq!(doc["initial"][column]["index"], index);
        assert_eq!(doc["initial"][column]["signal"], *name);
    }
    doc
}

fn check_digital(dir: &Path, run: &Run, summary: &Value) {
    // The closing timestamp is later than the last value change.
    let info = query(dir, &["info", VCD_FILE]);
    assert_eq!(info["end_time"], STOP_FS);
    assert_eq!(info["signals"], run.digital.signal_count());
    assert_eq!(summary["vcd"]["change_count"], run.digital.change_count());
    let count = run.digital.signal_count() + run.digital.change_count();
    let vcd = slice(dir, VCD_FILE, &DIGITAL, json!(STOP_FS), count);
    let events = vcd["events"].as_array().unwrap();
    for (index, name) in DIGITAL.into_iter().enumerate() {
        let recorded: Vec<_> = run
            .digital
            .values()
            .filter(|&(_, signal, _)| signal == index)
            .map(|(tick, _, bits)| (tick, logic_text(bits)))
            .collect();
        let read: Vec<_> = events
            .iter()
            .filter(|event| event["index"] == index)
            .map(|event| {
                assert_eq!(event["signal"], name);
                (
                    event["at"].as_u64().unwrap(),
                    event["value"].as_str().unwrap().to_owned(),
                )
            })
            .collect();

        // At tick zero the receiver and counter change after $dumpvars.
        // Keep the last write through each tick, including the tick itself.
        for (tick, _) in run.analog.points() {
            let (_, expected) = recorded.iter().rfind(|(at, _)| *at <= tick).unwrap();
            let (_, actual) = read.iter().rfind(|(at, _)| *at <= tick).unwrap();
            assert_eq!(actual, expected, "{name} at {tick} fs");
            if tick == 0 {
                assert_eq!(vcd["initial"][index]["value"], *expected);
            }
        }
        // Also catch an early change between points or a missing same-tick write.
        assert_eq!(read, recorded, "{name}");
    }
}

fn check_voltages(dir: &Path, run: &Run, summary: &Value) {
    // The 1.8 V fixture writes 17 significant digits. Allow 1 pV absolute
    // error for decimal round trips through the rawfile and JSON, even at zero.
    const TOLERANCE_V: f64 = 1e-12;
    let count = run.analog.point_count();
    assert_eq!(summary["raw"]["point_count"], count);
    let end = json!(STOP_FS as f64 / FS_PER_SECOND);
    let raw = slice(dir, RAW_FILE, &NODES, end, count * NODES.len());
    let (pairs, rest) = raw["events"]
        .as_array()
        .unwrap()
        .as_chunks::<{ NODES.len() }>();
    assert!(rest.is_empty());
    // Pin reports every coordinator landing and intermediate grid point.
    assert_eq!(run.analog.points().next().unwrap().0, 0);
    assert_eq!(run.analog.points().last().unwrap().0, STOP_FS);
    for ((tick, values), pair) in run.analog.points().zip(pairs) {
        for (column, name) in NODES.into_iter().enumerate() {
            let event = &pair[column];
            assert_eq!(event["index"], column + 1);
            assert_eq!(event["signal"], name);
            let at_fs = event["at"].as_f64().unwrap() * FS_PER_SECOND;
            // The coordinate must round unambiguously to this tick, even
            // where the preceding sample has exactly the same voltage.
            assert!(
                (at_fs - tick as f64).abs() < 0.5,
                "{name} at {at_fs} fs, expected {tick} fs"
            );
            let voltage = event["value"].as_f64().unwrap();
            let expected = values[column];
            assert!(
                (voltage - expected).abs() <= TOLERANCE_V,
                "{name} at {tick} fs: read {voltage} V, expected {expected} V"
            );
            if tick == 0 {
                assert_eq!(raw["initial"][column]["value"], event["value"]);
            }
        }
    }
}

fn reject_renamed_variable(ascii: &Bundle, summary: &Value) {
    let copy = oracle::unique_dir("trace", "renamed");
    for file in [VCD_FILE, SUMMARY_FILE] {
        fs::copy(ascii.dir.join(file), copy.join(file)).unwrap();
    }
    let raw = std::str::from_utf8(&ascii.raw).unwrap();
    fs::write(copy.join(RAW_FILE), raw.replacen("v(pin)", "v(other)", 1)).unwrap();
    assert_eq!(
        check_inventory(&copy, summary).unwrap_err(),
        "expected v(pin), found \"v(other)\""
    );
    fs::remove_dir_all(copy).unwrap();
}

fn publish(run: &Run, encoding: RawEncoding) -> Bundle {
    let name = format!("wavequery-{encoding:?}");
    bundle(run, &name, Timescale::Femtosecond, encoding)
}

#[test]
fn overlapping_queries_keep_their_own_logs() {
    let run = simulate(false);
    let first = publish(&run, RawEncoding::Ascii);
    let log = "wq-slice-trace.raw.log";
    let truncated = r#"{"truncated":true}"#;
    fs::write(first.dir.join(log), truncated).unwrap();

    // A second run finishes between the first child's write and run_stage
    // reopening its log by path.
    let second = publish(&run, RawEncoding::Ascii);
    fs::write(second.dir.join(log), r#"{"truncated":false}"#).unwrap();
    assert_eq!(fs::read_to_string(first.dir.join(log)).unwrap(), truncated);
}

#[test]
fn reads_both_trace_bundles_at_every_solution_point() {
    if oracle::probe("wq", &["--help"], TIMEOUT).unwrap().is_none() {
        if std::env::var_os(REQUIRE_WQ).is_some_and(|value| !value.is_empty()) {
            panic!("wq is not installed: {REQUIRE_WQ} is set");
        }
        eprintln!("skipped: wq is not installed (set {REQUIRE_WQ}=1 to require wavequery)");
        return;
    }

    let run = simulate(false);
    for encoding in [RawEncoding::Ascii, RawEncoding::Binary] {
        let bundle = publish(&run, encoding);
        let summary: Value = serde_json::from_str(&bundle.json).unwrap();
        assert_eq!(summary["schema_version"], 3);
        assert_eq!(summary["final_fs"], STOP_FS);
        assert_eq!(summary["vcd"]["timescale"], "1fs");
        assert_eq!(summary["raw"]["encoding"], encoding.as_str());
        check_inventory(&bundle.dir, &summary).unwrap();
        check_digital(&bundle.dir, &run, &summary);
        check_voltages(&bundle.dir, &run, &summary);
        eprintln!(
            "wq: {encoding:?} bundle matched at {} points",
            run.analog.point_count()
        );
        if encoding == RawEncoding::Ascii {
            reject_renamed_variable(&bundle, &summary);
        }
    }
}
