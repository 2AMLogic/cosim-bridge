//! Exercise the installed-binary interface, including exit status and streams.
#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;
#[allow(dead_code)]
#[path = "common/rawfile.rs"]
mod rawfile;

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::Logic;
use cosim_bridge::iverilog::{IcarusDigital, Options as IcarusOptions};
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{Error as NgspiceError, NgspiceEngine, Options as NgspiceOptions};
use cosim_bridge::scheduler::{AnalogEngine, Coordinator};
use cosim_bridge::trace::{AnalogProbe, RAW_FILE, SUMMARY_FILE, VCD_FILE};
use serde_json::{json, Value};
use std::fs;
use std::path::{Path, PathBuf};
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

    fn manifest(&self) -> Manifest {
        let text = fs::read_to_string(self.0.join("manifest.toml")).unwrap();
        Manifest::from_toml(&text, Limits::default()).unwrap()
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
    let manifest = f.manifest();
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

/// The relaxation oscillator's receiver alone, on its domain and grid, and a
/// second one on the complement of the ramp when `complement`.
fn receiver_only(name: &str, design: &str, complement: bool) -> Fixture {
    let f = Fixture::new(name);
    let (head, rest) = MANIFEST.split_once("[profiles.driver]").unwrap();
    let receiver = &rest[rest.find("# A receiver").unwrap()..rest.find("[[bindings]]").unwrap()];
    let binding = |port: &str, node: &str| {
        format!(
            "[[bindings]]\ndigital_port = \"{port}\"\ndirection = \"e2l\"\n\
             profile = \"receiver\"\nanalog_node = \"{node}\"\nsupply_domain = \"core\"\n"
        )
    };
    let mut manifest = format!("{head}{receiver}{}", binding("sense", "cap"));
    let mut ports = vec![json!({"name": "sense", "direction": "input", "width": 1})];
    let mut nodes = vec!["cap"];
    let mut deck = "Ramp\nV1 cap 0 PWL(0 0 10n 3.3 20n 0)\n".to_owned();
    if complement {
        manifest += &binding("nsense", "ncap");
        ports.push(json!({"name": "nsense", "direction": "input", "width": 1}));
        nodes.push("ncap");
        deck += "V2 ncap 0 PWL(0 3.3 10n 0 20n 3.3)\n";
    }
    f.write("manifest.toml", &manifest);
    f.write(
        "inventory.json",
        &json!({"ports": ports, "nodes": nodes}).to_string(),
    );
    f.write("plant.cir", &(deck + ".end\n"));
    f.write("design.v", &format!("`timescale 1fs/1fs\n{design}"));
    f
}

fn monitor(f: &Fixture, deck: &str) -> Command {
    let mut command = f.cli();
    command.args([
        "run",
        "manifest.toml",
        "--inventory",
        "inventory.json",
        "--top",
        "monitor",
        "--verilog",
        "design.v",
        "--spice",
        deck,
        "--out",
        "out",
    ]);
    command
}

/// The `(tick, level)` changes of the one-bit VCD variable `name`.
fn vcd_changes(vcd: &str, name: &str) -> Vec<(u64, char)> {
    let id = vcd
        .lines()
        .filter_map(|line| line.strip_prefix("$var wire 1 "))
        .find_map(|var| {
            let mut words = var.split(' ');
            let id = words.next()?;
            (words.next()? == name).then_some(id)
        })
        .unwrap();
    let mut tick = 0;
    let mut changes = Vec::new();
    for line in vcd.lines() {
        if let Some(time) = line.strip_prefix('#') {
            tick = time.parse().unwrap();
        } else if line.get(1..) == Some(id) {
            changes.push((tick, line.chars().next().unwrap()));
        }
    }
    changes
}

/// The ramp climbs and falls at 0.33 V/ns. It reaches `v_ih`, 2.2 V, at
/// 6.667 ns and `v_il`, 1.1 V, at 16.667 ns, so on the 20 ps grid `sense`
/// rises at 6.68 ns and falls at 16.68 ns. The complement crosses the other
/// threshold of each pair at the same instants. The monitor checks each edge
/// against the other input, which a partly applied batch would leave stale.
#[test]
fn a_receiver_only_monitor_sees_each_edge_once_and_repeats_exactly() {
    if !simulators_available() {
        return;
    }
    let design = r#"module monitor(input sense, input nsense);
    integer rises = 0, falls = 0, nrises = 0, nfalls = 0;
    task check(input integer tick, input other, input level);
        if ($time != tick || other !== level)
            $fatal(1, "edge at %0d with the other input %b", $time, other);
    endtask
    always @(posedge sense) begin rises = rises + 1; check(6680000, nsense, 1'b0); end
    always @(negedge sense) if ($time > 0) begin falls = falls + 1; check(16680000, nsense, 1'b1); end
    always @(posedge nsense) if ($time > 0) begin nrises = nrises + 1; check(16680000, sense, 1'b0); end
    always @(negedge nsense) begin nfalls = nfalls + 1; check(6680000, sense, 1'b1); end
    initial begin
        #1 if (sense !== 1'b0 || nsense !== 1'b1) $fatal(1, "startup %b %b", sense, nsense);
        #40000000 if (rises != 1 || falls != 1 || nrises != 1 || nfalls != 1)
            $fatal(1, "counts %0d %0d %0d %0d", rises, falls, nrises, nfalls);
    end
endmodule
"#;
    let f = receiver_only("monitor", design, true);
    let first = invoke(&mut monitor(&f, "plant.cir"), 0);
    let bundle = f.bundle();
    let second = invoke(&mut monitor(&f, "plant.cir"), 0);
    assert_eq!(first.stdout, second.stdout);
    assert_eq!(bundle, f.bundle());
    let report = document(&first.stdout);
    assert_eq!(report["final_fs"], 50_000_000);
    assert_eq!(report["stop_reason"], "stop_tick");
    let vcd = std::str::from_utf8(&bundle[0]).unwrap();
    assert_eq!(vcd.matches("$var ").count(), 2, "no output lane: {vcd}");
    assert_eq!(
        vcd_changes(vcd, "sense")[1..],
        [(0, '0'), (6_680_000, '1'), (16_680_000, '0')]
    );
    assert_eq!(
        vcd_changes(vcd, "nsense")[1..],
        [(0, '1'), (6_680_000, '0'), (16_680_000, '1')]
    );
}

#[test]
fn a_receiver_only_monitor_can_finish_at_a_settled_tick() {
    if !simulators_available() {
        return;
    }
    let f = receiver_only(
        "monitor-finish",
        "module monitor(input sense);\n    always @(negedge sense) if ($time > 0) #13320000 $finish;\nendmodule\n",
        false,
    );
    let report = document(&invoke(&mut monitor(&f, "plant.cir"), 0).stdout);
    assert_eq!(report["final_fs"], 30_000_000);
    assert_eq!(report["stop_reason"], "design_finished");
    let [vcd, raw, summary] = f.bundle();
    assert!(!raw.is_empty());
    let summary: Value = serde_json::from_slice(&summary).unwrap();
    assert_eq!(summary["final_fs"], 30_000_000);
    assert_eq!(summary["stop_reason"], "design_finished");
    assert_eq!(
        vcd_changes(std::str::from_utf8(&vcd).unwrap(), "sense").len(),
        4
    );
}

#[cfg(unix)]
#[test]
fn a_fatal_receiver_only_monitor_publishes_no_bundle_and_reaps_both_children() {
    if !simulators_available() {
        return;
    }
    let f = receiver_only(
        "monitor-fatal",
        "module monitor(input sense);\n    always @(posedge sense) $fatal(1, \"monitor tripped\");\nendmodule\n",
        false,
    );
    let mut command = monitor(&f, "plant.cir");
    watch_children(&f, &mut command, None);
    let output = invoke(&mut command, 1);
    let report = document(&output.stdout);
    assert_eq!(report["diagnostics"][0]["code"], "vvp_exited", "{report}");
    let log = String::from_utf8(output.stderr).unwrap();
    assert!(log.contains("monitor tripped"), "{log}");
    assert_reaped(&f, &["ngspice", "vvp"]);
    assert!(!f.0.join("out").exists());
}

/// The library entry points for the single-input monitor in `receiver_only`.
fn monitor_engine(
    program: &str,
    deck: &str,
    base: Option<&Path>,
    manifest: &Manifest,
) -> Result<NgspiceEngine, NgspiceError> {
    let ports = [Port {
        name: "sense".to_owned(),
        direction: PortDirection::Input,
        width: 1,
    }];
    let nodes = ["cap"];
    let boundary = Boundary::bind(manifest, &ports, &nodes, Limits::default()).unwrap();
    let options = NgspiceOptions {
        max_step_fs: manifest.precision_fs.get(),
        stop_fs: manifest.stop_time_fs,
        timeout: Duration::from_secs(60),
    };
    match base {
        Some(dir) => {
            NgspiceEngine::from_manifest_in(program, deck, dir, manifest, boundary, &nodes, options)
        }
        None => NgspiceEngine::from_manifest(program, deck, manifest, boundary, &nodes, options),
    }
}

const MONITOR: &str = "module monitor(input sense);\nendmodule\n";

#[test]
fn receiver_only_files_are_resolved_and_checked_before_spawn() {
    let f = receiver_only("monitor-files", MONITOR, false);
    let manifest = f.manifest();
    let error = |cards: &str, base| {
        monitor_engine(
            "cosim-bridge-no-such-program",
            &format!("Monitor\n{cards}\n.end\n"),
            base,
            &manifest,
        )
        .expect_err("nonexistent simulator")
    };
    let base = Some(f.0.as_path());
    f.write("analysis.inc", ".tran 1n 2n\n");
    f.write(
        "models.lib",
        ".lib good\nR1 cap 0 1k\n.endl\n.lib bad\n.control\n.endc\n.endl\n",
    );
    f.write("loop.inc", ".include loop.inc\n");
    for (cards, line) in [
        (".include analysis.inc", ".tran 1n 2n"),
        (".lib models.lib bad", ".control"),
    ] {
        assert_eq!(
            error(cards, base),
            NgspiceError::UnsupportedDeckLine {
                line: line.to_owned()
            }
        );
    }
    assert!(matches!(
        error(".lib models.lib good", base),
        NgspiceError::Spawn { .. }
    ));
    assert_eq!(
        error(".lib models.lib missing", base),
        NgspiceError::LibrarySection {
            path: f.0.join("models.lib").display().to_string(),
            section: "missing".to_owned(),
        }
    );
    assert!(matches!(
        error(".include loop.inc", base),
        NgspiceError::IncludeCycle { .. }
    ));

    // Both files exist only relative to Cargo's test working directory.
    for cards in [
        ".include tests/ngspice/include/shared/supply.inc",
        ".lib tests/ngspice/include/corners.lib fast",
    ] {
        assert!(
            matches!(error(cards, None), NgspiceError::Spawn { .. }),
            "{cards}"
        );
        let missing = error(cards, base);
        assert!(
            matches!(missing, NgspiceError::IncludeFile { .. }),
            "{cards}: {missing}"
        );
    }

    // The 65th nested file exists, but exceeds the expansion depth limit.
    for i in 0..64 {
        f.write(&format!("{i}.inc"), &format!(".include {}.inc\n", i + 1));
    }
    f.write("64.inc", "R1 cap 0 1k\n");
    match error(".include 0.inc", base) {
        NgspiceError::IncludeFile { path, message } => {
            assert_eq!(Path::new(&path), f.0.join("64.inc"));
            assert!(message.contains("limit"), "{message}");
        }
        other => panic!("expected the include depth limit, got {other}"),
    }
}

/// Batch ngspice reads the same deck with its own include and section lookup.
fn batch_monitor(dir: &Path, deck: &str) -> rawfile::Raw {
    fs::write(
        dir.join("batch.cir"),
        deck.replace(".end", ".tran 5p 50n 0 5p\n.end"),
    )
    .unwrap();
    oracle::run_stage(
        dir,
        "ngspice",
        &["-n", "-b", "-r", "batch.raw", "batch.cir"],
        "batch.log",
        Duration::from_secs(60),
    )
    .unwrap();
    rawfile::read_raw(&fs::read(dir.join("batch.raw")).unwrap(), "cap").unwrap()
}

/// The ramp's hysteretic receiver crosses high once, then low once.
fn monitor_crossings(batch: &rawfile::Raw) -> [f64; 2] {
    let mut edges = Vec::new();
    let mut high = false;
    for (time, v) in batch.times_s.windows(2).zip(batch.volts.windows(2)) {
        let threshold = if high { 1.1 } else { 2.2 };
        if rawfile::trips(high, v[0], v[1], threshold) {
            let crossing = rawfile::interpolate((time[0], v[0]), (time[1], v[1]), threshold);
            edges.push(crossing * 1e15);
            high = !high;
        }
    }
    edges.try_into().expect("one rise and one fall")
}

#[test]
fn receiver_only_library_and_cli_traces_match_a_batch_multi_file_plant() {
    if !simulators_available() {
        return;
    }
    let f = receiver_only("monitor-include", MONITOR, false);
    let manifest = f.manifest();
    let dir = f.0.join("analog");
    fs::create_dir_all(dir.join("parts")).unwrap();
    let deck = "Ramp\n.lib corners.lib typ\n.include parts/plant.inc\n.end\n";
    f.write("analog/plant.cir", deck);
    // The selected peak also differs from the inline plant in the caller's directory.
    f.write(
        "analog/corners.lib",
        ".lib low\n.param peak=0.5\n.endl\n.lib typ\n.param peak=3.0\n.endl\n",
    );
    f.write("analog/parts/plant.inc", ".include source.inc\n");
    f.write(
        "analog/parts/source.inc",
        "V1 cap 0 PWL(0 0 10n {peak} 20n 0)\n",
    );

    let batch = batch_monitor(&dir, deck);
    let [rise, fall] = monitor_crossings(&batch);
    // The source is piecewise linear. Allow 1 µV of voltage error between
    // batch points, including the initial ramp back to tick zero.
    let check_sample = |time: f64, volts: f64| {
        let hi = batch
            .times_s
            .partition_point(|&t| t < time)
            .clamp(1, batch.len() - 1);
        let lo = hi - 1;
        let fraction = (time - batch.times_s[lo]) / (batch.times_s[hi] - batch.times_s[lo]);
        let expected = batch.volts[lo] + fraction * (batch.volts[hi] - batch.volts[lo]);
        assert!(
            (volts - expected).abs() <= 1e-6,
            "at {time} s: {volts} V, batch {expected} V"
        );
    };

    let mut engine = monitor_engine("ngspice", deck, Some(&dir), &manifest).unwrap();
    engine.try_initialize(&[]).unwrap();
    assert_eq!(engine.comparator_levels(), [Logic::Zero]);
    let mut at = 0;
    let mut commits = vec![at];
    for (crossing, level) in [(rise, Logic::One), (fall, Logic::Zero)] {
        let step = engine.try_advance(at, manifest.stop_time_fs).unwrap();
        at = step.reached_fs;
        commits.push(at);
        // The analog engine reports the crossing rounded up to a femtosecond.
        assert!(
            (at as f64 - crossing).abs() <= 1.0,
            "{at} fs, batch {crossing} fs"
        );
        assert_eq!(step.crossings.len(), 1);
        assert_eq!(engine.comparator_levels(), [level]);
    }
    let last = engine.try_advance(at, manifest.stop_time_fs).unwrap();
    assert_eq!(last.reached_fs, manifest.stop_time_fs);
    assert!(last.crossings.is_empty());
    commits.push(last.reached_fs);
    let mut sampled = Vec::new();
    engine.drain_samples(|fs, values| {
        sampled.push(fs);
        check_sample(fs as f64 / 1e15, values[0]);
    });
    assert_eq!(sampled, commits);
    engine.shutdown(Duration::from_secs(5)).unwrap();

    let report = document(&invoke(&mut monitor(&f, "analog/plant.cir"), 0).stdout);
    let [vcd, raw, summary] = f.bundle();
    let summary: Value = serde_json::from_slice(&summary).unwrap();
    for doc in [&report, &summary] {
        assert_eq!(doc["final_fs"], 50_000_000);
        assert_eq!(doc["stop_reason"], "stop_tick");
    }
    // The coordinator delivers each edge at the first 20 ps grid tick at or
    // after the batch crossing. The VCD also holds the power-on X.
    let grid = manifest.precision_fs.get();
    let delivered = |fs: f64| (fs / grid as f64).ceil() as u64 * grid;
    assert_eq!(
        vcd_changes(std::str::from_utf8(&vcd).unwrap(), "sense"),
        [
            (0, 'x'),
            (0, '0'),
            (delivered(rise), '1'),
            (delivered(fall), '0')
        ],
    );
    let cap = rawfile::read_raw(&raw, "cap").unwrap();
    assert_eq!(summary["raw"]["point_count"], cap.len());
    assert_eq!(
        cap.len() as u64,
        summary["step_count"].as_u64().unwrap() + 1
    );
    assert_eq!(cap.at_tick(0).unwrap(), 0.0);
    assert!((cap.at_tick(10_000_000).unwrap() - 3.0).abs() <= 1e-6);
    assert_eq!(cap.at_tick(manifest.stop_time_fs).unwrap(), 0.0);
    for (time, volts) in cap.times_s.into_iter().zip(cap.volts) {
        check_sample(time, volts);
    }
}

#[test]
fn a_run_with_no_bound_signals_publishes_no_bundle() {
    let f = Fixture::new("unbound");
    f.write(
        "manifest.json",
        &json!({"timescale": "1ns", "stop_time": 0, "supply_domains": [],
            "profiles": {}, "bindings": []})
        .to_string(),
    );
    f.write("inventory.json", r#"{"ports": [], "nodes": []}"#);
    f.write("design.v", "module monitor;\nendmodule\n");
    let report = repeated(
        f.cli().args([
            "run",
            "manifest.json",
            "--inventory",
            "inventory.json",
            "--top",
            "monitor",
            "--verilog",
            "design.v",
            "--spice",
            "plant.cir",
            "--out",
            "out",
        ]),
        1,
    );
    assert_eq!(
        report["diagnostics"][0]["code"], "iverilog_unsupported",
        "{report}"
    );
    assert!(!f.0.join("out").exists());
}
