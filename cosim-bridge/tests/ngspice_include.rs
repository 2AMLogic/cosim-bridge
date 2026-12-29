//! `.include` and `.lib` in a deck with generated drivers
//! (`ngspice.rs`, external files).
//!
//! The refusals are made before the child starts and are asked of a program
//! that does not exist. The multi-file plant runs under the coordinator with
//! a Verilog design in Icarus Verilog, and its committed voltages and
//! crossings are compared with a batch `ngspice` run that reads the same
//! files with its own `.lib`. The live tests skip without the tools and fail
//! instead under the `COSIM_BRIDGE_REQUIRE_*` switches.

#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;
#[allow(dead_code)]
#[path = "common/rawfile.rs"]
mod rawfile;

use cosim_bridge::boundary::{Boundary, Port, PortDirection, Signal};
use cosim_bridge::connect::Logic;
use cosim_bridge::iverilog::{IcarusDigital, Options as AdapterOptions};
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{Error, NgspiceEngine, Options};
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, Options as CoordinatorOptions,
};
use cosim_bridge::trace::{
    write_bundle, AnalogProbe, BundleOptions, Quantity, RecordingAnalog, RecordingDigital,
    RAW_FILE, SUMMARY_FILE, VCD_FILE,
};
use oracle::{required_iverilog, required_ngspice, run_stage, unique_dir};
use std::fs;
use std::num::NonZeroU64;
use std::path::{Path, PathBuf};
use std::time::Duration;

const NS: u64 = 1_000_000;
const STOP_FS: u64 = 40 * NS;
const POLL_FS: u64 = NS / 2;
const MAX_STEP_FS: u64 = 5_000;
const TIMEOUT: Duration = Duration::from_secs(60);
const NO_PROGRAM: &str = "cosim-bridge-no-such-program";
/// Committed voltages against the batch run, interpolated between its points.
const VOLTAGE_TOLERANCE_V: f64 = 1.0e-4;
/// Crossing ticks against the batch run's interpolated crossings.
const TIME_TOLERANCE_FS: f64 = 1_000.0;

const OPTIONS: Options = Options {
    max_step_fs: MAX_STEP_FS,
    stop_fs: STOP_FS,
    timeout: TIMEOUT,
};

/// A directory of the test's own holding `files`.
fn files(files: &[(&str, &str)]) -> PathBuf {
    let dir = unique_dir("ngspice-include", "deck");
    for (name, contents) in files {
        let path = dir.join(name);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, contents).unwrap();
    }
    dir
}

/// One driver on `nc` without ramps: its names are `Vcb0`, `Rcb0`, `cbn0`.
const DRIVER: &str = r#"
timescale = "1ns"
stop_time = 40
[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "vdd"
vss_net = "gnd"
[profiles.push]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 1000.0
r_out_high = 1000.0
r_off = 1.0e9
c_load = 0.0
t_rise = 0
t_fall = 0
x_policy = "mid_rail"
[[bindings]]
digital_port = "d"
direction = "l2e"
profile = "push"
analog_node = "nc"
supply_domain = "core"
"#;

/// The engine of [`DRIVER`] on the netlist of `cards`, relative paths from
/// `base` if there is one.
fn driven(program: &str, cards: &str, base: Option<&Path>) -> Result<NgspiceEngine, Error> {
    let netlist = format!("title\n{cards}\n");
    let manifest = Manifest::from_toml(DRIVER, Limits::default()).expect("a manifest");
    let ports = [port("d", PortDirection::Output)];
    let boundary = Boundary::bind(&manifest, &ports, &["nc"], Limits::default()).expect("bound");
    match base {
        Some(base) => NgspiceEngine::from_manifest_in(
            program,
            &netlist,
            base,
            &manifest,
            boundary,
            &["nc"],
            OPTIONS,
        ),
        None => {
            NgspiceEngine::from_manifest(program, &netlist, &manifest, boundary, &["nc"], OPTIONS)
        }
    }
}

fn refused(cards: &str, base: &Path) -> Error {
    driven(NO_PROGRAM, cards, Some(base))
        .err()
        .unwrap_or_else(|| panic!("{cards:?} was not refused"))
}

/// The deck passed every check: only the program is missing.
fn assert_accepted(cards: &str, base: &Path) {
    let error = refused(cards, base);
    assert!(matches!(error, Error::Spawn { .. }), "{cards:?}: {error}");
}

fn port(name: &str, direction: PortDirection) -> Port {
    Port {
        name: name.to_owned(),
        direction,
        width: 1,
    }
}

#[test]
fn owned_lines_in_loaded_files_are_refused_before_spawn() {
    let dir = files(&[
        ("control.inc", ".control\nshell true\n.endc\n"),
        ("tran.inc", ".tran 1n 2n\n"),
        ("models.lib", ".lib tt\n.control\n.endc\n.endl\n"),
        ("an.lib", ".lib tt\n.tran 1n 2n\n.endl\n"),
        ("nested.inc", ".include tran.inc\n"),
        (
            "scoped.inc",
            ".subckt s a\n.control\n.endc\nR1 a 0 1\n.ends\n",
        ),
        ("quoted.inc", "'.control'\n.endc\n"),
    ]);
    for (cards, line) in [
        (".include control.inc", ".control"),
        (".include tran.inc", ".tran 1n 2n"),
        (".lib models.lib tt", ".control"),
        (".lib an.lib tt", ".tran 1n 2n"),
        (".include nested.inc", ".tran 1n 2n"),
        (".include scoped.inc", ".control"),
        (".include quoted.inc", "'.control'"),
    ] {
        assert_eq!(
            refused(cards, &dir),
            Error::UnsupportedDeckLine {
                line: line.to_owned()
            },
            "{cards}"
        );
    }
}

#[test]
fn generated_names_reached_through_a_file_are_reserved() {
    let dir = files(&[
        // The prohibited card is the fragment's first line: no title.
        ("element.inc", "Vcb0 p 0 1\n"),
        ("terminal.inc", "R1 cbn0 0 1k\n"),
        ("global.inc", ".global cbn0\n"),
        ("local.inc", ".subckt s a\n.global cbn0\n.ends\n"),
        ("first.inc", ".tran 1n 2n\nR1 a 0 1\n"),
    ]);
    for (file, identifier) in [
        ("element.inc", "Vcb0"),
        ("terminal.inc", "cbn0"),
        ("global.inc", "cbn0"),
        ("local.inc", "cbn0"),
    ] {
        match refused(&format!(".include {file}"), &dir) {
            Error::ReservedIdentifier {
                identifier: found, ..
            } => assert_eq!(found, identifier, "{file}"),
            error => panic!("{file}: {error}"),
        }
    }
    assert!(matches!(
        refused(".include first.inc", &dir),
        Error::UnsupportedDeckLine { .. }
    ));
}

#[test]
fn a_model_in_a_file_checks_terminals_as_an_inline_one() {
    for (model, device, reserved) in [
        // A reserved optional terminal before the model.
        (".model q npn", "Q1 a b 0 cbn0 q", true),
        (".model m nmos", "M1 a b 0 0 cbn0 m", true),
        // A model that is spelled like the reserved node.
        (".model cbn0 d", "D1 0 nc cbn0", false),
        (".model cbn0 npn", "Q1 nc b 0 cbn0", false),
    ] {
        let dir = files(&[("model.inc", model), ("model.lib", "")]);
        fs::write(dir.join("model.lib"), format!(".lib tt\n{model}\n.endl\n")).unwrap();
        for models in [model, ".include model.inc", ".lib model.lib tt"] {
            // The model before and after the device that names it.
            for cards in [format!("{models}\n{device}"), format!("{device}\n{models}")] {
                if reserved {
                    assert!(
                        matches!(refused(&cards, &dir), Error::ReservedIdentifier { .. }),
                        "{cards}"
                    );
                } else {
                    assert_accepted(&cards, &dir);
                }
            }
        }
    }
}

#[test]
fn files_that_cannot_be_loaded_are_typed_errors() {
    let dir = files(&[
        ("self.inc", ".include self.inc\n"),
        ("a.inc", ".include sub/b.inc\n"),
        ("sub/b.inc", ".include ../a.inc\n"),
        (
            "loop.lib",
            ".lib x\n.lib loop.lib y\n.endl\n.lib y\n.lib loop.lib x\n.endl\n",
        ),
        ("open.lib", ".lib tt\nR1 a 0 1\n"),
        ("plus.inc", "+ 1k\n"),
        ("sections.lib", ".lib tt\nR1 a 0 1\n.endl\n"),
    ]);
    match refused(".include absent.cir", &dir) {
        Error::IncludeFile { path, .. } => assert!(path.ends_with("absent.cir"), "{path}"),
        error => panic!("{error}"),
    }
    // A directory, a stand-in for whatever is not a regular file.
    assert!(matches!(
        refused(".include sub", &dir),
        Error::IncludeFile { .. }
    ));
    for (library, section) in [("sections.lib", "ss"), ("open.lib", "tt")] {
        match refused(&format!(".lib {library} {section}"), &dir) {
            Error::LibrarySection {
                path,
                section: found,
            } => {
                assert!(path.ends_with(library), "{path}");
                assert_eq!(found, section);
            }
            error => panic!("{error}"),
        }
    }
    for (cards, file, section) in [
        (".include self.inc", "self.inc", None),
        (".include a.inc", "a.inc", None),
        (".lib loop.lib x", "loop.lib", Some("x")),
    ] {
        match refused(cards, &dir) {
            Error::IncludeCycle {
                path,
                section: found,
            } => {
                assert!(path.ends_with(file), "{path}");
                assert_eq!(found.as_deref(), section);
            }
            error => panic!("{cards}: {error}"),
        }
    }
    for cards in [
        ".include plus.inc",
        // A library's sections are only reached by selecting one.
        ".include sections.lib",
        ".lib sections.lib",
        ".endl",
        ".include self.inc\n+ more",
    ] {
        assert!(
            matches!(refused(cards, &dir), Error::UnsupportedDeckLine { .. }),
            "{cards}"
        );
    }
}

#[test]
fn every_spelling_is_resolved_or_refused() {
    let dir = files(&[
        ("plain.inc", "R1 nc 0 1k\n"),
        ("a name.inc", "R1 nc 0 1k\n"),
        ("bad.inc", ".tran 1n 2n\n"),
        ("m.lib", ".lib TT\nR1 nc 0 1k\n.endl\n"),
    ]);
    for cards in [
        ".include plain.inc",
        ".INC plain.inc",
        ".incl plain.inc",
        ".inc 'plain.inc' ; comment",
        ".include \"a name.inc\" $ comment",
        ".include plain.inc // comment",
        ".LIB \"m.lib\" tt",
        ".lib m.lib 'Tt'",
    ] {
        assert_accepted(cards, &dir);
    }
    for cards in [".INC bad.inc", ".incl 'bad.inc'"] {
        assert!(matches!(
            refused(cards, &dir),
            Error::UnsupportedDeckLine { .. }
        ));
    }
    for line in [
        "'.include' plain.inc",
        ".inc\\lude plain.inc",
        ".libx m.lib tt",
        ".include",
        ".include plain.inc extra",
        ".include \"plain.inc",
        ".include $HOME/plain.inc",
        ".include ~/plain.inc",
        ".lib m.lib tt extra",
    ] {
        assert_eq!(
            refused(line, &dir),
            Error::UnsupportedDeckLine {
                line: line.split(" $").next().unwrap().to_owned()
            },
            "{line}"
        );
    }
}

#[test]
fn relative_paths_are_taken_from_the_base_and_the_including_file() {
    let dir = files(&[
        ("sub/mid.inc", ".include leaf.inc\n"),
        ("sub/leaf.inc", "R1 nc 0 1k\n"),
        // The netlist's own directory holds a file of the same name, which a
        // nested path must not reach.
        ("leaf.inc", ".tran 1n 2n\n"),
    ]);
    assert_accepted(".include sub/mid.inc", &dir);
    let absolute = format!(".include '{}'", dir.join("sub/mid.inc").display());
    assert_accepted(&absolute, Path::new("/nonexistent"));
    // Without a directory, the process's working directory: this crate's.
    let here = |cards| driven(NO_PROGRAM, cards, None).err().unwrap();
    assert!(matches!(
        here(".include sub/mid.inc"),
        Error::IncludeFile { .. }
    ));
    assert!(matches!(
        here(".include tests/ngspice/include/cells/load.inc"),
        Error::Spawn { .. }
    ));
}

fn fixtures() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/ngspice/include")
}

fn pinned_ngspice() -> bool {
    required_ngspice(Some("ngspice-47"), TIMEOUT, "the include tests cannot run").is_some()
}

#[test]
fn a_local_reserved_name_in_an_included_subcircuit_loads() {
    let dir = files(&[
        (
            "cells.inc",
            ".subckt s a\nVcb0 cbn0 0 0\nRcb0 a cbn0 1k\n.ends\n.end\n",
        ),
        ("m.lib", ".lib tt\nXload nc s\n.endl\n.lib no\n.op\n.endl\n"),
    ]);
    if !pinned_ngspice() {
        return;
    }
    let mut engine = driven("ngspice", ".include cells.inc\n.lib m.lib tt", Some(&dir))
        .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::One]).unwrap();
    let mut volts = f64::NAN;
    engine.drain_samples(|_, sample| volts = sample[0]);
    assert!((volts - 0.5).abs() < 1e-9, "{volts}");
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

/// A foundry library's `.model` card, its continuations joined, has more
/// words than the child takes in one command.
#[test]
fn a_model_card_longer_than_one_command_loads() {
    let parameters = "+ tc1=0 tc2=0\n".repeat(1_500);
    let dir = files(&[(
        "long.inc",
        &format!(".model rm r rsh=1000\n{parameters}R1 nc 0 rm w=1u l=1u\n"),
    )]);
    if !pinned_ngspice() {
        return;
    }
    let mut engine = driven("ngspice", ".include long.inc", Some(&dir))
        .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::One]).unwrap();
    let mut volts = f64::NAN;
    engine.drain_samples(|_, sample| volts = sample[0]);
    assert!((volts - 0.5).abs() < 1e-9, "{volts}");
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

/// The design: `d` rises at 5 ns, then follows the inverse of `q` after
/// 3 ns, a relaxation oscillator with the load.
const DESIGN: &str = "`timescale 1ns/1ps
module dut(input q, output reg d);
    initial begin
        d = 0;
        #5 d = 1;
    end
    always @(posedge q) d <= #3 1'b0;
    always @(negedge q) if ($time > 0) d <= #3 1'b1;
endmodule
";

/// A ramped driver on `pin`, a supply-relative receiver on `cap`.
const PLANT_TOML: &str = r#"
timescale = "1ns"
stop_time = 40
[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "vdd"
vss_net = "gnd"
[profiles.drive]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 1000.0
r_out_high = 1000.0
r_off = 1.0e9
c_load = 0.0
t_rise = 1
t_fall = 1
x_policy = "mid_rail"
[profiles.sense]
kind = "e2l"
v_il = { supply_relative = 0.4 }
v_ih = { supply_relative = 0.6 }
t_glitch = 0
[[bindings]]
digital_port = "d"
direction = "l2e"
profile = "drive"
analog_node = "pin"
supply_domain = "core"
[[bindings]]
digital_port = "q"
direction = "e2l"
profile = "sense"
analog_node = "cap"
supply_domain = "core"
"#;

const NODES: [&str; 3] = ["pin", "cap", "vdd"];

/// The engine, keeping the driver's values and the crossings with their
/// ticks.
struct Kept {
    inner: NgspiceEngine,
    drives: Vec<(u64, Logic)>,
    crossings: Vec<u64>,
}

impl AnalogEngine for Kept {
    type Checkpoint = <NgspiceEngine as AnalogEngine>::Checkpoint;

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        let step = self.inner.advance(from_fs, until_fs)?;
        self.crossings
            .extend(step.crossings.iter().map(|crossing| crossing.tick_fs));
        Ok(step)
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        self.inner.add_breakpoint(at_fs);
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        self.inner.apply_outputs(at_fs, outputs)?;
        self.drives.push((at_fs, outputs[0]));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.inner.comparator_levels()
    }

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.inner.initialize(outputs)?;
        self.drives.push((0, outputs[0]));
        Ok(())
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.inner.next_wakeup_fs()
    }

    fn checkpoint(&self) -> Option<Self::Checkpoint> {
        self.inner.checkpoint()
    }

    fn restore(&mut self, checkpoint: Self::Checkpoint) {
        self.inner.restore(checkpoint);
    }
}

impl AnalogProbe for Kept {
    fn variables(&self) -> Vec<(String, Quantity)> {
        self.inner.variables()
    }

    fn drain_samples(&mut self, emit: impl FnMut(u64, &[f64])) {
        self.inner.drain_samples(emit);
    }
}

struct Run {
    drives: Vec<(u64, Logic)>,
    crossings: Vec<u64>,
    /// `cap` and `vdd` at every committed tick.
    volts: Vec<(u64, f64, f64)>,
    bundle: [Vec<u8>; 3],
}

fn run(corner: &str) -> Run {
    let dir = files(&[("dut.v", DESIGN)]);
    let manifest = Manifest::from_toml(PLANT_TOML, Limits::default()).expect("a manifest");
    let ports = [
        port("d", PortDirection::Output),
        port("q", PortDirection::Input),
    ];
    let boundary = Boundary::bind(&manifest, &ports, &NODES, Limits::default()).expect("bound");
    let signal = |name: &str| Signal {
        port: name.to_owned(),
        bit: None,
        node: 0,
        reference: None,
        supply_domain: 0,
        name: String::new(),
    };
    let digital = IcarusDigital::compile(
        &[dir.join("dut.v")],
        "dut",
        &ports,
        &[signal("d")],
        &[signal("q")],
        AdapterOptions {
            poll_fs: NonZeroU64::new(POLL_FS).unwrap(),
            timeout: TIMEOUT,
            ..AdapterOptions::default()
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let engine = NgspiceEngine::from_manifest_in(
        "ngspice",
        &format!("plant\n.lib corners.lib {corner}\nX1 pin cap load\n"),
        &fixtures(),
        &manifest,
        boundary,
        &NODES,
        OPTIONS,
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let mut digital = RecordingDigital::new(digital, &["d"], &["q"]).unwrap();
    let mut analog = RecordingAnalog::new(Kept {
        inner: engine,
        drives: Vec::new(),
        crossings: Vec::new(),
    })
    .unwrap();
    let summary = Coordinator::new(CoordinatorOptions {
        precision_fs: NonZeroU64::new(POLL_FS).unwrap(),
        ..CoordinatorOptions::default()
    })
    .run_to(&mut digital, &mut analog, STOP_FS)
    .unwrap_or_else(|error| panic!("{corner}: {error}"));
    let (_, digital_trace) = digital.finish().unwrap();
    let (kept, analog_trace) = analog.finish().unwrap();
    let statistics = kept.inner.statistics();
    assert!(statistics.replays > 0, "no crossing replayed");
    assert_eq!(statistics.replay_mismatches, 0);
    kept.inner.shutdown(Duration::from_secs(5)).unwrap();
    let bundle = dir.join("bundle");
    fs::create_dir(&bundle).unwrap();
    write_bundle(
        &bundle,
        &digital_trace,
        &analog_trace,
        Ok(summary),
        DESIGN.as_bytes(),
        BundleOptions::default(),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    Run {
        drives: kept.drives,
        crossings: kept.crossings,
        volts: analog_trace
            .points()
            .map(|(tick_fs, values)| (tick_fs, values[1], values[2]))
            .collect(),
        bundle: [VCD_FILE, RAW_FILE, SUMMARY_FILE].map(|name| fs::read(bundle.join(name)).unwrap()),
    }
}

/// `ngspice` on its own, reading the corner with its own `.lib`, the driver
/// written out as a source that takes the values the live run gave it.
/// Compare the committed voltages and the crossings, and return the largest
/// differences in volts and femtoseconds.
fn compare_with_batch(corner: &str, live: &Run) -> (f64, f64) {
    let mut source = String::from("0 0");
    let mut level = 0.0;
    for &(tick_fs, value) in &live.drives {
        let next = if value == Logic::One { 1.0 } else { 0.0 };
        if next != level {
            source += &format!(" {tick_fs}f {level} {}f {next}", tick_fs + NS);
            level = next;
        }
    }
    let dir = unique_dir("ngspice-include", "batch");
    let library = fixtures().join("corners.lib");
    fs::write(
        dir.join("deck.cir"),
        format!(
            "batch\n.lib '{}' {corner}\nX1 pin cap load\nVd src 0 pwl({source})\n\
             Rd src pin 1000\n.tran 5p 40n 0 5p\n.end\n",
            library.display()
        ),
    )
    .unwrap();
    run_stage(
        &dir,
        "ngspice",
        &["-n", "-b", "-r", "out.raw", "deck.cir"],
        "batch.log",
        TIMEOUT,
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let bytes = fs::read(dir.join("out.raw")).unwrap();
    let cap = rawfile::read_raw(&bytes, "cap").unwrap();
    let vdd = rawfile::read_raw(&bytes, "vdd").unwrap();

    let at = |volts: &[f64], tick_fs: u64| {
        let time = tick_fs as f64 / 1.0e15;
        let after = cap
            .times_s
            .partition_point(|&t| t < time)
            .clamp(1, cap.len() - 1);
        let before = after - 1;
        let fraction = (time - cap.times_s[before]) / (cap.times_s[after] - cap.times_s[before]);
        volts[before] + fraction * (volts[after] - volts[before])
    };
    let mut volts_apart = 0.0_f64;
    for &(tick_fs, live_cap, live_vdd) in &live.volts {
        for (live, batch) in [(live_cap, &cap), (live_vdd, &vdd)] {
            volts_apart = volts_apart.max((live - at(&batch.volts, tick_fs)).abs());
        }
    }

    let mut high = false;
    let mut crossings = Vec::new();
    for i in 1..cap.len() {
        let alpha = if high { 0.4 } else { 0.6 };
        let excess = |i: usize| cap.volts[i] - alpha * vdd.volts[i];
        if rawfile::trips(high, excess(i - 1), excess(i), 0.0) {
            crossings.push(
                1.0e15
                    * rawfile::interpolate(
                        (cap.times_s[i - 1], excess(i - 1)),
                        (cap.times_s[i], excess(i)),
                        0.0,
                    ),
            );
            high = !high;
        }
    }
    assert_eq!(
        live.crossings.len(),
        crossings.len(),
        "{corner}: {:?} and {crossings:?}",
        live.crossings
    );
    let fs_apart = live
        .crossings
        .iter()
        .zip(&crossings)
        .map(|(&live, batch)| (live as f64 - batch).abs())
        .fold(0.0, f64::max);
    (volts_apart, fs_apart)
}

#[test]
fn a_multi_file_plant_agrees_with_ngspice_at_two_corners() {
    let icarus = required_iverilog(TIMEOUT, None).is_some();
    if !pinned_ngspice() || !icarus {
        return;
    }
    let mut first_crossings = Vec::new();
    for corner in ["fast", "slow"] {
        let live = run(corner);
        assert!(live.crossings.len() >= 4, "{:?}", live.crossings);
        let (volts_apart, fs_apart) = compare_with_batch(corner, &live);
        eprintln!(
            "{corner}: {} crossings within {fs_apart:.0} fs, {} committed ticks within \
             {volts_apart:.1e} V of the batch run",
            live.crossings.len(),
            live.volts.len()
        );
        assert!(volts_apart <= VOLTAGE_TOLERANCE_V, "{volts_apart} V");
        assert!(fs_apart <= TIME_TOLERANCE_FS, "{fs_apart} fs");
        assert!(run(corner).bundle == live.bundle, "{corner}: runs differ");
        first_crossings.push(live.crossings[0]);
    }
    assert!(
        first_crossings[1] > first_crossings[0] + NS,
        "the corners do not differ: {first_crossings:?}"
    );
}
