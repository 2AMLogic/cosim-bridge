//! Exercise the installed-binary interface, including exit status and streams.
#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;

use cosim_bridge::boundary::{Boundary, Port};
use cosim_bridge::iverilog::{IcarusDigital, Options as IcarusOptions};
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{NgspiceEngine, Options as NgspiceOptions};
use cosim_bridge::scheduler::Coordinator;
use cosim_bridge::trace::{RAW_FILE, SUMMARY_FILE, VCD_FILE};
use serde_json::{json, Value};
use std::fs;
use std::path::PathBuf;
use std::process::{Command, Output};
use std::time::Duration;

const MANIFEST: &str = include_str!("../examples/relaxation_oscillator/manifest.toml");
const INVENTORY: &str = include_str!("../examples/relaxation_oscillator/inventory.json");
const DESIGN: &str = include_str!("../examples/relaxation_oscillator/oscillator.v");
const DECK: &str = include_str!("../examples/relaxation_oscillator/plant.cir");
const TEXT_LIMIT: usize = 1024;

struct Fixture(PathBuf);

impl Fixture {
    fn new(name: &str) -> Self {
        let fixture = Self(oracle::unique_dir("cli", name));
        // Keep the same switching circuit, with fewer polling ticks for these
        // process tests. The period comparison lives in the original example.
        fixture.write(
            "manifest.toml",
            &MANIFEST.replace("precision = 0.02", "precision = 0.5"),
        );
        fixture.write("design.v", DESIGN);
        fixture.write("inventory.json", INVENTORY);
        fixture.write("plant.cir", DECK);
        fixture
    }

    fn write(&self, name: &str, text: &str) {
        fs::write(self.0.join(name), text).unwrap();
    }

    fn cli(&self) -> Command {
        let mut command = Command::new(env!("CARGO_BIN_EXE_cosim-bridge"));
        command.current_dir(&self.0).env("TMPDIR", &self.0);
        command
    }

    fn run(&self, out: &str) -> Command {
        let mut command = self.cli();
        command.args([
            "run",
            "manifest.toml",
            "--inventory",
            "inventory.json",
            "--top",
            "oscillator",
            "--verilog",
            "design.v",
            "--spice",
            "plant.cir",
            "--out",
            out,
        ]);
        command
    }

    fn bundle(&self) -> [Vec<u8>; 3] {
        [VCD_FILE, RAW_FILE, SUMMARY_FILE]
            .map(|name| fs::read(self.0.join("out").join(name)).unwrap())
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            fs::remove_dir_all(&self.0).unwrap();
        }
    }
}

fn invoke(command: &mut Command, status: i32) -> Output {
    let result = command.output().unwrap();
    assert_eq!(
        result.status.code(),
        Some(status),
        "{command:?}: {result:?}"
    );
    result
}

fn document(bytes: &[u8]) -> Value {
    let doc: Value = serde_json::from_slice(bytes).unwrap();
    assert_eq!(doc["schema"], "cosim-bridge/cli/1");
    doc
}

fn repeated(command: &mut Command, status: i32) -> Value {
    let first = invoke(command, status);
    let second = invoke(command, status);
    assert_eq!(first.stdout, second.stdout);
    document(&first.stdout)
}

#[test]
fn check_is_standalone_and_its_diagnostics_are_bounded() {
    let f = Fixture::new("check");
    let mut valid = json!({"timescale": "1ns", "stop_time": 0, "supply_domains": [],
        "profiles": {}, "bindings": []});
    f.write("manifest.json", &valid.to_string());
    for path in ["manifest.json", "manifest.toml"] {
        let checked = repeated(f.cli().args(["check", path]).env("PATH", ""), 0);
        assert_eq!(checked["command"], "check");
        assert_eq!(checked["status"], "ok");
    }

    for i in 0..104 {
        valid[format!("bad_{i:03}")] = json!(0);
    }
    valid["a".repeat(1021) + "測試"] = json!(1);
    f.write("manifest.json", &valid.to_string());
    let errors = repeated(f.cli().args(["check", "manifest.json"]), 1);
    assert_eq!(errors["total"], 105);
    assert_eq!(errors["max_diagnostics"], 100);
    assert_eq!(errors["truncated"], true);
    let list = errors["diagnostics"].as_array().unwrap();
    assert_eq!(list.len(), 100);
    assert!(list.iter().all(|d| d["code"] == "unknown_field"
        && d["message"].as_str().unwrap().len() <= TEXT_LIMIT
        && d["path"].as_str().unwrap().len() <= TEXT_LIMIT));
    assert!(list
        .iter()
        .any(|d| d["path"].as_str().unwrap().ends_with('…')));

    f.write("manifest.toml", "timescale = [");
    assert_eq!(
        repeated(f.cli().args(["check", "manifest.toml"]), 1)["diagnostics"][0]["code"],
        "syntax_error"
    );
}

#[test]
fn bind_checks_the_manifest_against_the_design_inventory() {
    let f = Fixture::new("bind");
    f.write(
        "manifest.toml",
        &MANIFEST
            .replace("digital_port = \"sense\"", "digital_port = \"typo\"")
            .replace("analog_node = \"pin\"", "analog_node = \"missing\""),
    );
    let report = repeated(f.run("out").env("PATH", ""), 1);
    let list = report["diagnostics"].as_array().unwrap();
    for (code, path) in [
        ("unknown_port", "bindings[1].digital_port"),
        ("unknown_node", "bindings[0].analog_node"),
        ("unbound_input", "ports[0]"),
    ] {
        assert!(
            list.iter().any(|d| d["code"] == code && d["path"] == path),
            "{report}"
        );
    }
    f.write("manifest.toml", MANIFEST);
    let mut inventory: Value = serde_json::from_str(INVENTORY).unwrap();
    inventory["ports"][0]["direction"] = json!("output");
    inventory["ports"][1]["width"] = json!(2);
    f.write("inventory.json", &inventory.to_string());
    let report = repeated(f.run("out").env("PATH", ""), 1);
    let codes: Vec<_> = report["diagnostics"]
        .as_array()
        .unwrap()
        .iter()
        .map(|d| d["code"].as_str().unwrap())
        .collect();
    assert_eq!(codes, ["bits_required", "port_direction"]);
    f.write("inventory.json", "{");
    let report = repeated(f.run("out").env("PATH", ""), 1);
    assert_eq!(report["diagnostics"][0]["code"], "invalid_inventory");
    assert!(!f.0.join("out").exists());
}

#[test]
fn invocation_and_file_io_errors_go_to_stderr() {
    let f = Fixture::new("usage");
    for args in [
        &["no-such-command"][..],
        &["check", "manifest.toml", "extra"],
        &["run", "manifest.toml"],
        &["check", "absent.toml"],
    ] {
        let output = invoke(f.cli().args(args), 2);
        assert!(output.stdout.is_empty());
        assert!(!output.stderr.is_empty());
    }
    for flag in ["--unknown", "--max-step-fs"] {
        assert!(invoke(f.run("out").args([flag, "0"]), 2).stdout.is_empty());
    }
    fs::remove_file(f.0.join("design.v")).unwrap();
    let output = invoke(&mut f.run("out"), 2);
    assert!(output.stdout.is_empty());
    assert!(String::from_utf8(output.stderr)
        .unwrap()
        .contains("design.v"));
    assert!(!f.0.join("out").exists());
}

fn simulators_available() -> bool {
    let timeout = Duration::from_secs(10);
    let ngspice =
        oracle::required_ngspice(Some("ngspice-47"), timeout, "the CLI fixture cannot run");
    let iverilog = oracle::probe("iverilog", &["-V"], timeout).unwrap();
    let vvp = oracle::probe("vvp", &["-V"], timeout).unwrap();
    let icarus = iverilog.is_some() && vvp.is_some();
    if !icarus {
        assert!(
            std::env::var_os("COSIM_BRIDGE_REQUIRE_IVERILOG").is_none_or(|v| v.is_empty()),
            "the CLI fixture requires both iverilog and vvp"
        );
        eprintln!("skipped: iverilog or vvp missing");
    }
    ngspice.is_some() && icarus
}

#[test]
fn run_publishes_repeatable_closed_loop_traces_and_counts() {
    if !simulators_available() {
        return;
    }
    let f = Fixture::new("run");
    let mut run = f.run("out");
    run.args(["--max-step-fs", "5000"]);
    let first = invoke(&mut run, 0);
    assert!(first.stderr.is_empty());
    let bundle = f.bundle();
    let second = invoke(&mut run, 0);
    assert_eq!(first.stdout, second.stdout);
    assert_eq!(bundle, f.bundle());
    let report = document(&first.stdout);
    assert_eq!(report["status"], "ok");
    assert_eq!(report["final_fs"], 50_000_000);
    assert_eq!(report["stop_reason"], "stop_tick");
    assert!(report["crossings"].as_u64().unwrap() >= 4);
    assert!(report["change_count"].as_u64().unwrap() >= 8);
    assert!(report["initial_solves"].as_u64().unwrap() >= 1);
    assert_eq!(report["commits"], report["step_count"]);
    let sidecar: Value = serde_json::from_slice(&bundle[2]).unwrap();
    for key in ["final_fs", "stop_reason", "step_count", "breakpoint_count"] {
        assert_eq!(report[key], sidecar[key]);
    }
    assert_eq!(report["initial_solves"], sidecar["initial_solve_count"]);
    assert_eq!(report["change_count"], sidecar["vcd"]["change_count"]);
    // An output publication error belongs to the I/O status as well.
    f.write("occupied", "file");
    let output = invoke(&mut f.run("occupied"), 2);
    assert!(output.stdout.is_empty());
    assert!(!output.stderr.is_empty());
}

/// The same run through the library, for the adapter's own count.
fn library_replays(f: &Fixture) -> u64 {
    let read = |name: &str| fs::read_to_string(f.0.join(name)).unwrap();
    let manifest = Manifest::from_toml(&read("manifest.toml"), Limits::default()).unwrap();
    let inventory: Value = serde_json::from_str(INVENTORY).unwrap();
    let ports: Vec<Port> = serde_json::from_value(inventory["ports"].clone()).unwrap();
    let nodes: Vec<String> = serde_json::from_value(inventory["nodes"].clone()).unwrap();
    let boundary = Boundary::bind(&manifest, &ports, &nodes, Limits::default()).unwrap();
    let inputs = boundary.power_on_inputs().to_vec();
    let mut digital = IcarusDigital::compile(
        &[f.0.join("design.v")],
        "oscillator",
        &ports,
        boundary.outputs(),
        boundary.inputs(),
        IcarusOptions {
            poll_fs: manifest.precision_fs,
            ..IcarusOptions::default()
        },
    )
    .unwrap();
    let mut analog = NgspiceEngine::from_manifest(
        "ngspice",
        &read("plant.cir"),
        &manifest,
        boundary,
        &nodes,
        NgspiceOptions {
            max_step_fs: 5_000,
            stop_fs: manifest.stop_time_fs,
            timeout: Duration::from_secs(60),
        },
    )
    .unwrap();
    Coordinator::new(manifest.options())
        .with_power_on(&inputs)
        .run_to(&mut digital, &mut analog, manifest.stop_time_fs)
        .unwrap();
    analog.statistics().replays
}

#[test]
fn run_reports_the_adapters_replay_count() {
    if !simulators_available() {
        return;
    }
    let f = Fixture::new("replays");
    let report = document(&invoke(f.run("out").args(["--max-step-fs", "5000"]), 0).stdout);
    let replays = library_replays(&f);
    assert!(replays > 0);
    assert_eq!(report["replays"], replays);
}

#[test]
fn a_drive_misspelled_in_both_manifest_and_inventory_publishes_no_bundle() {
    if !simulators_available() {
        return;
    }
    let f = Fixture::new("driven-node");
    f.write("manifest.toml", &MANIFEST.replace("\"pin\"", "\"pim\""));
    f.write("inventory.json", &INVENTORY.replace("\"pin\"", "\"pim\""));
    let report = document(&invoke(&mut f.run("out"), 1).stdout);
    let diagnostic = &report["diagnostics"][0];
    assert_eq!(diagnostic["code"], "ngspice_unknown_node", "{report}");
    assert!(
        diagnostic["message"].as_str().unwrap().contains("pim"),
        "{report}"
    );
    assert!(!f.0.join("out").exists());
}

#[test]
fn a_run_with_unusable_driver_rails_publishes_no_bundle() {
    if !simulators_available() {
        return;
    }
    let f = Fixture::new("rails");
    let fixed = "v_low = 0.0\nv_high = 3.3";
    let manifest = MANIFEST.replace("precision = 0.02", "precision = 0.5");
    assert!(manifest.contains(fixed));
    f.write(
        "manifest.toml",
        &manifest.replace(
            fixed,
            "v_low = { supply_relative = 0 }\nv_high = { supply_relative = 1 }",
        ),
    );
    // The fixture's deck has neither rail; then rails that collapse later.
    let collapsing = DECK.replace(
        ".end",
        "Vdd vdd 0 PWL(0 3.3 20n 3.3 30n -1)\nVss vss 0 0\n.end",
    );
    for (code, deck) in [
        ("ngspice_unknown_node", DECK),
        ("ngspice_invalid_rails", collapsing.as_str()),
    ] {
        f.write("plant.cir", deck);
        let report = repeated(&mut f.run("out"), 1);
        assert_eq!(report["diagnostics"][0]["code"], code, "{report}");
        assert!(!f.0.join("out").exists());
    }
}

#[test]
fn missing_compiler_is_a_stable_setup_failure() {
    let f = Fixture::new("missing");
    let report = repeated(f.run("fresh").env("PATH", &f.0), 1);
    assert_eq!(report["diagnostics"][0]["code"], "iverilog_compile_start");
    assert!(!f.0.join("fresh").exists());
}

#[test]
fn an_unusable_temporary_directory_is_an_io_error() {
    let f = Fixture::new("tmpdir");
    // A regular file refuses the work directory even for a privileged user.
    f.write("occupied", "file");
    let mut run = f.run("fresh");
    run.env("TMPDIR", f.0.join("occupied"));
    for _ in 0..2 {
        let output = invoke(&mut run, 2);
        assert!(output.stdout.is_empty());
        let log = String::from_utf8(output.stderr).unwrap();
        assert!(log.contains("Icarus work directory"), "{log}");
    }
    assert!(!f.0.join("fresh").exists());
}

#[test]
fn includes_resolve_from_the_deck_directory() {
    if !simulators_available() {
        return;
    }
    let f = Fixture::new("include");
    invoke(&mut f.run("out"), 0);
    let inline = f.bundle();

    // Move every card into a file beside the deck, away from the CLI's
    // working directory.
    fs::create_dir(f.0.join("analog")).unwrap();
    let (title, cards) = DECK.split_once('\n').unwrap();
    f.write("analog/parts.inc", &cards.replace(".end\n", ""));
    f.write("plant.cir", &format!("{title}\n.include parts.inc\n.end\n"));
    fs::rename(f.0.join("plant.cir"), f.0.join("analog/plant.cir")).unwrap();
    let mut run = f.cli();
    run.args([
        "run",
        "manifest.toml",
        "--inventory",
        "inventory.json",
        "--top",
        "oscillator",
        "--verilog",
        "design.v",
        "--spice",
        "analog/plant.cir",
        "--out",
        "out",
    ]);
    invoke(&mut run, 0);
    assert_eq!(inline, f.bundle());

    // A file in the working directory does not satisfy the include.
    fs::rename(f.0.join("analog/parts.inc"), f.0.join("parts.inc")).unwrap();
    let output = invoke(&mut run, 2);
    assert!(output.stdout.is_empty());
    let log = String::from_utf8(output.stderr).unwrap();
    assert!(log.contains("analog/parts.inc"), "{log}");
    assert_eq!(inline, f.bundle());

    for (code, deck) in [
        ("ngspice_include_cycle", ".include plant.cir"),
        ("ngspice_library_section", ".lib plant.cir absent"),
    ] {
        f.write("analog/plant.cir", &format!("{title}\n{deck}\n.end\n"));
        assert_eq!(repeated(&mut run, 1)["diagnostics"][0]["code"], code);
    }
}

/// Give the CLI a PATH containing exactly the selected tools. Each wrapper
/// restores the real PATH for the program it execs (and its own helpers).
#[cfg(unix)]
fn watch_children(f: &Fixture, cmd: &mut Command, missing: Option<&str>) {
    use std::os::unix::fs::PermissionsExt;
    let bin = f.0.join(format!("bin-{}", missing.unwrap_or("all")));
    fs::create_dir_all(&bin).unwrap();
    for name in ["iverilog", "cc", "vvp", "ngspice"] {
        if missing == Some(name) {
            continue;
        }
        let record = match name {
            "vvp" | "ngspice" => format!("echo \"{name} $$\" >> \"$PID_FILE\"\n"),
            _ => String::new(),
        };
        let program = if name == "cc" { r#""$REAL_CC""# } else { name };
        let wrapper = bin.join(name);
        fs::write(
            &wrapper,
            format!("#!/bin/sh\nexport PATH=\"$REAL_PATH\"\n{record}exec {program} \"$@\"\n"),
        )
        .unwrap();
        fs::set_permissions(wrapper, fs::Permissions::from_mode(0o755)).unwrap();
    }
    cmd.env("REAL_PATH", std::env::var_os("PATH").unwrap())
        .env(
            "REAL_CC",
            std::env::var_os("CC").unwrap_or_else(|| "cc".into()),
        )
        .env("PID_FILE", f.0.join("pids"))
        .env("PATH", bin)
        .env("CC", "cc");
}

/// kill -0 also detects zombies, so merely terminating a child cannot pass.
#[cfg(unix)]
fn assert_reaped(f: &Fixture, expected: &[&str]) {
    let file = f.0.join("pids");
    if expected.is_empty() {
        assert!(!file.exists());
        return;
    }
    let log = fs::read_to_string(&file).unwrap();
    let mut names = Vec::new();
    for line in log.lines() {
        let (name, pid) = line.split_once(' ').unwrap();
        let pid: u32 = pid.parse().unwrap();
        assert!(
            !Command::new("kill")
                .args(["-0", &pid.to_string()])
                .output()
                .unwrap()
                .status
                .success(),
            "{name} {pid} survived the CLI"
        );
        names.push(name);
    }
    assert_eq!(names, expected);
    fs::remove_file(file).unwrap();
}

#[cfg(unix)]
#[test]
fn failed_runs_reap_children_and_preserve_the_bundle() {
    if !simulators_available() {
        return;
    }
    let f = Fixture::new("failures");
    invoke(&mut f.run("out"), 0);
    let good = f.bundle();
    let singular = DECK.replace(".end", "Vone bad 0 1\nVtwo bad 0 2\n.end");
    let analysis = DECK.replace(".end", ".tran 1n 1u\n.end");
    let fatal = DESIGN.replace("endmodule",
        "initial begin #2; repeat (3000) $write(\"x\"); $fatal(1, \"design stopped\"); end\nendmodule");

    let both = &["ngspice", "vvp"][..];
    for (code, design, deck, missing, children) in [
        ("ngspice_convergence", DESIGN, singular.as_str(), None, both),
        ("vvp_exited", fatal.as_str(), DECK, None, both),
        (
            "ngspice_unsupported_deck_line",
            DESIGN,
            analysis.as_str(),
            None,
            &[],
        ),
        ("ngspice_spawn", DESIGN, DECK, Some("ngspice"), &[]),
        ("vvp_not_found", DESIGN, DECK, Some("vvp"), &["ngspice"]),
    ] {
        f.write("design.v", design);
        f.write("plant.cir", deck);
        let mut previous = None;
        for out in ["out", "out", "fresh"] {
            let mut cmd = f.run(out);
            watch_children(&f, &mut cmd, missing);
            let output = invoke(&mut cmd, 1);
            let report = document(&output.stdout);
            assert_eq!(report["diagnostics"][0]["code"], code, "{report}");
            assert_eq!(report["total"], 1);
            assert_eq!(report["truncated"], false);
            if code == "vvp_exited" {
                let log = std::str::from_utf8(&output.stderr).unwrap();
                assert!(
                    log.starts_with('…') && log.contains("design stopped"),
                    "{log}"
                );
                assert_eq!(log.len(), TEXT_LIMIT + 1);
            }
            if let Some(previous) = &previous {
                assert_eq!(previous, &output.stdout);
            }
            previous = Some(output.stdout);
            assert_reaped(&f, children);
            assert_eq!(f.bundle(), good);
            assert!(!f.0.join("fresh").exists());
        }
    }
}
