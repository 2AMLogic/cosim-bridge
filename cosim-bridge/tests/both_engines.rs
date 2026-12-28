//! Both external engines under the coordinator at once: a closed-loop SAR
//! converter whose controller is a Verilog design running in Icarus Verilog
//! ([`cosim_bridge::iverilog`]) and whose plant is a SPICE netlist running
//! in `ngspice` ([`cosim_bridge::ngspice`]). Each adapter's own file checks
//! it against a Rust stand-in on the other side of the boundary; here both
//! sides are a user's design and a user's netlist.
//!
//! # The circuit
//!
//! The controller is [`DECISIONS`]: a 4-bit successive-approximation loop
//! that reads its comparator at each of four clocks 40 ns apart, keeps the
//! trial bit while the DAC is below the input and clears it while above, the
//! trial descending from bit 3. It is bound as `code`, bits `3:0` so that
//! the first bit of the vector is the most significant, and as `cmp`. The
//! plant is the SAR fixture of `common/mod.rs` as a netlist: the DAC code
//! as an ideal source `Vdrive` at one volt per count, 1 kOhm into the
//! fixture's capacitance, a time constant of 14.4 ns, the capacitor at 0 V
//! by `.ic`. The comparator is the engine's, on the capacitor node with
//! `low == high`: the input voltage is its threshold. `Vref` holds the
//! input on a node of its own so the trace shows it.
//!
//! # The lattice
//!
//! The adapter promises the coordinator the next tick of a lattice
//! [`POLL_FS`] apart, 2 ns, and every lattice tick is a committed landing:
//! one command and reply to `vvp`, one advance of the child. The design's
//! clock is a multiple of it, and the coordinator's precision is it. Every
//! crossing replays the child's whole history at one exchange per landing
//! (`ngspice.rs`, `replay`), so a run of 200 ns costs 100 landings a
//! replay, not the 200,000 of the adapter's 1 ps default. The child's
//! largest step is [`MAX_STEP_FS`], 5 ps, at which it honours every interval
//! of a femtosecond or more: a crossing dated one femtosecond before a
//! lattice tick is never refused as too short.
//!
//! # What is compared
//!
//! The closed form is the Rust controller and plant of `common/mod.rs`
//! ([`Fixture::sar_at`]), which solves the same circuit exactly at a
//! precision of one femtosecond. The clock is the fixture's, four
//! half-lives, so each DAC step settles only 15/16 of the way and the code
//! is the closed form's trial by trial, not `floor(Vin)`: at the third
//! decision on the path 8 V, 12 V, 10 V the capacitor stands at 10.107 V,
//! so that is where codes 9 and 10 meet, not at 10 V. Each input's code is
//! also written here from that closed form, so the comparison is against
//! three independent computations, the Verilog design, the child and the
//! hand derivation.
//!
//! - The drive as the child took it: every stamp's tick and code equal the
//!   closed form's, so each decision is made at its clock tick and gives
//!   the same code.
//! - The comparator as the design saw it: the same levels in order, each
//!   delivered at the lattice tick at or after a crossing that lies within
//!   [`TIME_TOLERANCE_FS`] of the closed form's.
//! - The capacitor voltage at every committed tick, within
//!   [`VOLTAGE_TOLERANCE_V`]. The child integrates by the trapezoidal rule,
//!   off by at most `|Vs - v| (T / tau) (tmax / tau)^2 / 12`, 1.7e-6 V for
//!   a swing of 12 V over the 200 ns run at the time constant of 14.4 ns.
//! - The input 1 mV either side of the threshold, which is 100 times the
//!   voltage tolerance; its crossing falls 134 ps before the clock edge on
//!   one side and 13 ps after it on the other, against a crossing dated
//!   to under a femtosecond and a time tolerance of [`TIME_TOLERANCE_FS`].
//! - Two runs write byte-identical VCD, rawfile and sidecar files.
//!
//! # Failures
//!
//! A netlist that cannot converge ends the run with
//! [`SchedulerError::AnalogFailure`] carrying the child's own message; a
//! `$fatal` in the Verilog with [`SchedulerError::DigitalFailure`], the
//! typed adapter error behind it; and a `$finish` between two settled ticks
//! with [`SchedulerError::FinishTickMismatch`]. One at the tick being
//! settled is the design finishing, and the run ends with its last outputs
//! on the analog side. The sides are reaped differently, and the tests hold
//! them to it: a failing settle stops `vvp` itself, an analog failure
//! leaves it until the adapter is dropped, and the child of `ngspice` stays
//! until it is shut down or dropped. After each failure, and once both
//! engines are let go, neither process is left.
//!
//! # Without the tools
//!
//! An ordinary run without `ngspice`, `iverilog` and `vvp` skips. With
//! `COSIM_BRIDGE_REQUIRE_NGSPICE` or `COSIM_BRIDGE_REQUIRE_IVERILOG` set it
//! fails instead, as CI does, each switch for its own engine.

mod common;
#[allow(
    dead_code,
    reason = "the live closed loop uses the probe and the required guard alone"
)]
#[path = "common/oracle.rs"]
mod oracle;

use common::Fixture;
use cosim_bridge::boundary::{Port, PortDirection, Signal};
use cosim_bridge::connect::Logic;
use cosim_bridge::iverilog::{
    Error as IcarusError, IcarusDigital, Options as AdapterOptions, Stage,
};
use cosim_bridge::ngspice::{
    Comparator, Drive, NgspiceEngine, Options as EngineOptions, Statistics,
};
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, DigitalEngine, DigitalFailureKind,
    Error as SchedulerError, Options as CoordinatorOptions, RunSummary, StopReason,
};
use cosim_bridge::trace::{
    write_bundle, AnalogProbe, BundleOptions, Quantity, RecordingAnalog, RecordingDigital,
    RAW_FILE, SUMMARY_FILE, VCD_FILE,
};
use oracle::{probe, required_ngspice, unique_dir};
use std::fs;
use std::num::NonZeroU64;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;

const NS: u64 = 1_000_000;
const FS_PER_SECOND: f64 = 1.0e15;
const RESISTANCE_OHM: f64 = 1.0e3;
/// The controller's clock, the fixture's four half-lives.
const PERIOD_FS: u64 = 4 * common::HALF_LIFE_FS;
/// The fixture's stop, one clock after the last decision.
const STOP_FS: u64 = 5 * PERIOD_FS;
/// The polling lattice, and the coordinator's precision: 2 ns, a 20th of
/// the clock.
const POLL_FS: u64 = 2 * NS;
/// The child's largest step, 5 ps: the largest at which it stops within a
/// femtosecond (`ngspice_engine.rs`).
const MAX_STEP_FS: u64 = 5_000;
/// Either side of the decision threshold between codes 9 and 10.
const NEAR_THRESHOLD_V: f64 = 1.0e-3;
/// How far the capacitor voltage may lie from the closed form at a
/// committed tick: above the child's trapezoidal-rule bound of 1.7e-6 V.
const VOLTAGE_TOLERANCE_V: f64 = 1.0e-5;
/// How far a crossing may be dated from the closed form's, as
/// `ngspice_engine.rs` allows its oracle.
const TIME_TOLERANCE_FS: f64 = 1_000.0;
const TIMEOUT: Duration = Duration::from_secs(60);
const PINNED_ORACLE: &str = "ngspice-47";
const REQUIRE_IVERILOG: &str = "COSIM_BRIDGE_REQUIRE_IVERILOG";

/// The controller's decisions, the module left open: [`controller`] says
/// how it ends.
const DECISIONS: &str = "\
`timescale 1ns/1ps
// A 4-bit successive-approximation controller. At each of four clocks
// 40 ns apart it reads the comparator, keeps the trial bit while the DAC is
// below the input and clears it while above; the trial descends from bit 3.
module sar_dut(input cmp, output reg [3:0] code);
    reg [3:0] trial;
    initial begin
        code = 4'b1000;
        trial = 4'b1000;
        repeat (4) begin
            #40;
            code = (cmp ? code & ~trial : code) | (trial >> 1);
            trial = trial >> 1;
        end
";

/// The controller with `after_decisions` run in its initial block once the
/// four decisions are made, at 160 ns, and `alongside` as a block of its own.
fn controller(after_decisions: &str, alongside: &str) -> String {
    format!("{DECISIONS}{after_decisions}    end\n{alongside}endmodule\n")
}

/// The decision threshold between codes 9 and 10 at the fixture's clock:
/// the capacitor voltage at the third decision on the path 8 V, 12 V, 10 V,
/// each step settled 15/16 of the way in four half-lives.
fn threshold_v() -> f64 {
    let settled = |from: f64, to: f64| to + (from - to) / 16.0;
    settled(settled(settled(0.0, 8.0), 12.0), 10.0)
}

/// The inputs the loop runs at, each with the code the closed form gives
/// and the hand derivation repeats: near either end of the 0 to 15 V range,
/// the fixture's own, and 1 mV either side of the threshold.
fn inputs() -> Vec<(f64, u8)> {
    let threshold = threshold_v();
    vec![
        (0.5, 0),
        (15.5, 15),
        (common::SAR_INPUT_V, 10),
        (threshold - NEAR_THRESHOLD_V, 9),
        (threshold + NEAR_THRESHOLD_V, 10),
    ]
}

fn capacitance_f(tau_fs: f64) -> f64 {
    tau_fs / FS_PER_SECOND / RESISTANCE_OHM
}

/// The plant as a netlist: the drive source, the input on a node of its
/// own, the resistance and capacitance, and the capacitor at 0 V.
fn deck(vin: f64, tau_fs: f64) -> String {
    plant(vin, tau_fs, "")
}

/// The plant with a second source across the drive: the two make the matrix
/// singular, and the child cannot solve the operating point.
fn singular_deck(vin: f64, tau_fs: f64) -> String {
    plant(vin, tau_fs, "V2 in 0 2\n")
}

fn plant(vin: f64, tau_fs: f64, extra: &str) -> String {
    format!(
        "SAR converter plant, live\n\
         Vdrive in 0 0\n\
         {extra}\
         Vref vin 0 {vin}\n\
         R1 in nc {RESISTANCE_OHM}\n\
         C1 nc 0 {:.17e}\n\
         .ic v(nc) = 0",
        capacitance_f(tau_fs)
    )
}

/// Whether Icarus Verilog can run here: an ordinary run without it skips,
/// and under `COSIM_BRIDGE_REQUIRE_IVERILOG` it fails.
fn iverilog_on_path() -> bool {
    let probed =
        |program: &str| probe(program, &["-V"], TIMEOUT).unwrap_or_else(|error| panic!("{error}"));
    let (compiler, runtime) = (probed("iverilog"), probed("vvp"));
    if compiler.is_some() && runtime.is_some() {
        return true;
    }
    let message = "iverilog and vvp are not both installed";
    if std::env::var_os(REQUIRE_IVERILOG).is_some_and(|value| !value.is_empty()) {
        panic!("{message}: {REQUIRE_IVERILOG} is set");
    }
    eprintln!("skipped: {message}");
    false
}

/// Whether both engines can run here. Each missing one has already failed
/// its run under its `COSIM_BRIDGE_REQUIRE_*` switch; both are probed
/// whatever the other said.
fn engines_on_path() -> bool {
    let ngspice = required_ngspice(Some(PINNED_ORACLE), TIMEOUT, "the closed loop cannot run");
    let icarus = iverilog_on_path();
    ngspice.is_some() && icarus
}

fn ports() -> Vec<Port> {
    [
        port("code", PortDirection::Output, 4),
        port("cmp", PortDirection::Input, 1),
    ]
    .into()
}

fn port(name: &str, direction: PortDirection, width: u32) -> Port {
    Port {
        name: name.to_owned(),
        direction,
        width,
    }
}

/// A table entry of the binder's form for one bit of `port`: the adapter
/// reads the port and the bit only.
fn signal(port: &str, bit: Option<u32>) -> Signal {
    Signal {
        port: port.to_owned(),
        bit,
        node: 0,
        reference: None,
        supply_domain: 0,
        name: String::new(),
    }
}

fn scalar(port: &str) -> Vec<Signal> {
    vec![signal(port, None)]
}

/// A slice `msb:lsb` as the binder orders it, first index first.
fn slice(port: &str, msb: u32, lsb: u32) -> Vec<Signal> {
    let step = if msb <= lsb { 1 } else { -1 };
    (0..msb.abs_diff(lsb) + 1)
        .map(|k| signal(port, Some((i64::from(msb) + step * i64::from(k)) as u32)))
        .collect()
}

const OUTPUT_NAMES: [&str; 4] = ["code3", "code2", "code1", "code0"];
const INPUT_NAMES: [&str; 1] = ["cmp"];
/// The index of the comparator among the recorded digital signals.
const CMP: usize = 4;
/// The columns of the analog trace, as the engine orders them: the watched
/// nodes, the capacitor first.
const NC: usize = 0;

fn source(design: &str) -> PathBuf {
    let dir = unique_dir("both-engines", "sar");
    let path = dir.join("sar_controller.v");
    fs::write(&path, design).unwrap();
    path
}

/// The design compiled and the child started, each behind its recorder.
struct Engines {
    digital: RecordingDigital<IcarusDigital>,
    analog: RecordingAnalog<Stamped<NgspiceEngine>>,
}

impl Engines {
    fn start(netlist: &str, vin: f64, design: &str) -> Self {
        let digital = IcarusDigital::compile(
            &[source(design)],
            "sar_dut",
            &ports(),
            &slice("code", 3, 0),
            &scalar("cmp"),
            AdapterOptions {
                poll_fs: NonZeroU64::new(POLL_FS).expect("the lattice is nonzero"),
                timeout: TIMEOUT,
                ..AdapterOptions::default()
            },
        )
        .unwrap_or_else(|error| panic!("{error}"));
        let engine = NgspiceEngine::spawn(
            "ngspice",
            netlist,
            Drive {
                source: "Vdrive".to_owned(),
                volts_per_count: 1.0,
                unknown_voltage: 0.5,
            },
            vec![Comparator {
                node: "nc".to_owned(),
                low: vin,
                high: vin,
            }],
            &["nc".to_owned(), "in".to_owned(), "vin".to_owned()],
            EngineOptions {
                max_step_fs: MAX_STEP_FS,
                stop_fs: STOP_FS,
                timeout: TIMEOUT,
            },
        )
        .unwrap_or_else(|error| panic!("the child could not start: {error}"));
        Self {
            digital: RecordingDigital::new(digital, &OUTPUT_NAMES, &INPUT_NAMES).unwrap(),
            analog: RecordingAnalog::new(Stamped::new(engine)).unwrap(),
        }
    }

    /// The process ids of `vvp` and the child, once both run.
    fn pids(&self) -> (u32, u32) {
        let vvp = self.digital.inner().pid().expect("vvp has started");
        (vvp, self.analog.inner().engine().pid())
    }
}

fn coordinator() -> Coordinator {
    Coordinator::new(CoordinatorOptions {
        precision_fs: NonZeroU64::new(POLL_FS).expect("the lattice is nonzero"),
        ..CoordinatorOptions::default()
    })
}

/// An analog engine that keeps every output vector it is given, with its
/// tick: the drive as the analog side took it.
#[derive(Debug)]
struct Stamped<A> {
    inner: A,
    stamps: Vec<(u64, Vec<Logic>)>,
}

impl<A> Stamped<A> {
    fn new(inner: A) -> Self {
        Self {
            inner,
            stamps: Vec::new(),
        }
    }

    fn engine(&self) -> &A {
        &self.inner
    }
}

impl<A: AnalogEngine> AnalogEngine for Stamped<A> {
    type Checkpoint = A::Checkpoint;

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        self.inner.advance(from_fs, until_fs)
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        self.inner.add_breakpoint(at_fs);
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        self.inner.apply_outputs(at_fs, outputs)?;
        self.stamps.push((at_fs, outputs.to_vec()));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.inner.comparator_levels()
    }

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.inner.initialize(outputs)?;
        self.stamps.push((0, outputs.to_vec()));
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

impl<A: AnalogProbe> AnalogProbe for Stamped<A> {
    fn variables(&self) -> Vec<(String, Quantity)> {
        self.inner.variables()
    }

    fn drain_samples(&mut self, emit: impl FnMut(u64, &[f64])) {
        self.inner.drain_samples(emit);
    }
}

/// The code a binary output vector spells, most significant bit first.
fn code_of(outputs: &[Logic]) -> u8 {
    outputs.iter().fold(0, |code, bit| match bit {
        Logic::Zero => 2 * code,
        Logic::One => 2 * code + 1,
        other => panic!("the controller drives {other:?}"),
    })
}

/// The capacitor voltage of the closed form at `tick_fs`: from rest at tick
/// zero, relaxing towards each stamp's voltage in turn over `tau_fs`.
fn closed_form(stamps: &[(u64, f64)], tick_fs: u64, tau_fs: f64) -> f64 {
    let (mut since_fs, mut voltage, mut source) = (0, 0.0, 0.0);
    for &(at_fs, volts) in stamps {
        if at_fs > tick_fs {
            break;
        }
        voltage = source + (voltage - source) * (-((at_fs - since_fs) as f64) / tau_fs).exp();
        (since_fs, source) = (at_fs, volts);
    }
    source + (voltage - source) * (-((tick_fs - since_fs) as f64) / tau_fs).exp()
}

/// What one live run left behind.
#[derive(Debug)]
struct Live {
    summary: RunSummary,
    /// Each stamp of the drive: its tick and code.
    stamps: Vec<(u64, u8)>,
    /// Each comparator change the design was shown: its tick and level.
    seen: Vec<(u64, Logic)>,
    /// The capacitor voltage at every committed tick.
    volts: Vec<(u64, f64)>,
    /// The code the design settled at last.
    code: u8,
    statistics: Statistics,
    bundle: cosim_bridge::trace::Summary,
}

/// Run the closed loop at `vin` once, write its bundle into `dir`, and read
/// back what crossed the boundary.
fn live(vin: f64, design: &str, dir: &Path) -> Live {
    let tau_fs = Fixture::sar_at(vin).plant.tau_fs;
    let mut engines = Engines::start(&deck(vin, tau_fs), vin, design);
    let summary = coordinator()
        .run_to(&mut engines.digital, &mut engines.analog, STOP_FS)
        .unwrap_or_else(|error| panic!("the closed loop failed at {vin} V: {error}"));
    let (mut digital, digital_trace) = engines.digital.finish().unwrap();
    let (stamped, analog_trace) = engines.analog.finish().unwrap();
    let statistics = stamped.engine().statistics();
    let status = stamped
        .inner
        .shutdown(Duration::from_secs(5))
        .expect("the child was waited for");
    assert!(status.success(), "the child left with {status}");
    assert_eq!(
        digital.take_failure(),
        None,
        "the design reported a failure"
    );
    let bundle = write_bundle(
        dir,
        &digital_trace,
        &analog_trace,
        Ok(summary),
        design.as_bytes(),
        BundleOptions::default(),
    )
    .unwrap_or_else(|error| panic!("the bundle was not written: {error}"));
    Live {
        summary,
        stamps: stamped
            .stamps
            .iter()
            .map(|(tick_fs, bits)| (*tick_fs, code_of(bits)))
            .collect(),
        seen: digital_trace
            .values()
            .skip(digital_trace.signal_count())
            .filter(|&(_, index, _)| index == CMP)
            .map(|(tick_fs, _, value)| (tick_fs, value[0]))
            .collect(),
        volts: analog_trace
            .points()
            .map(|(tick_fs, values)| (tick_fs, values[NC]))
            .collect(),
        code: code_of(&digital.outputs()),
        statistics,
        bundle,
    }
}

/// Hold a live run to the closed form: the drive history, the comparator
/// changes and the capacitor voltage at every committed tick, and the code.
fn check_against_the_closed_form(vin: f64, expected_code: u8, live: &Live) {
    let reference = Fixture::sar_at(vin).run(0);
    let plant = &reference.plant;
    assert_eq!(
        reference.controller.code, expected_code,
        "the closed form's code at {vin} V"
    );
    assert_eq!(
        live.code, expected_code,
        "the code the Verilog controller settled at, at {vin} V"
    );
    assert_eq!(live.summary.initial_solves, 1);
    assert_eq!(
        live.statistics.replay_mismatches, 0,
        "the child is deterministic"
    );
    assert_eq!(
        live.stamps, plant.drives,
        "the drive history at {vin} V: every decision at its clock tick, with the same code"
    );
    let crossings: Vec<_> = reference
        .controller
        .inputs
        .iter()
        .copied()
        .take_while(|&(tick_fs, _)| tick_fs <= live.summary.final_fs)
        .collect();
    assert_eq!(
        live.seen.len(),
        crossings.len(),
        "the comparator changes the design saw at {vin} V"
    );
    for ((seen_fs, level), (crossing_fs, above)) in live.seen.iter().zip(&crossings) {
        assert_eq!(
            *level == Logic::One,
            *above,
            "the level shown at {seen_fs} fs"
        );
        assert_eq!(seen_fs % POLL_FS, 0, "shown on the lattice");
        let late_fs = *seen_fs as f64 - *crossing_fs as f64;
        assert!(
            (-TIME_TOLERANCE_FS..=POLL_FS as f64 + TIME_TOLERANCE_FS).contains(&late_fs),
            "the comparator change shown at {seen_fs} fs, the closed form's crossing at \
             {crossing_fs} fs: {late_fs} fs late at {vin} V"
        );
    }
    let stamps: Vec<_> = live
        .stamps
        .iter()
        .map(|&(tick_fs, code)| (tick_fs, f64::from(code)))
        .collect();
    let mut max_error_v = 0.0_f64;
    for &(tick_fs, measured) in &live.volts {
        let expected = closed_form(&stamps, tick_fs, plant.tau_fs);
        let error_v = (measured - expected).abs();
        max_error_v = max_error_v.max(error_v);
        assert!(
            error_v <= VOLTAGE_TOLERANCE_V,
            "at {tick_fs} fs the child's capacitor voltage is {measured:e} V, the closed \
             form's {expected:e} V at {vin} V: {error_v:e} V apart"
        );
    }
    let replays = live.statistics.replays;
    eprintln!(
        "closed loop at {vin} V: code {}, {} stamps, {} comparator changes within {:.1} fs, \
         {} committed ticks within {:.1e} V, {} crossings and {replays} replays, {} exchanges",
        live.code,
        live.stamps.len(),
        live.seen.len(),
        live.seen
            .iter()
            .zip(&crossings)
            .map(|((seen_fs, _), (crossing_fs, _))| *seen_fs as f64 - *crossing_fs as f64)
            .fold(0.0, f64::max),
        live.volts.len(),
        max_error_v,
        live.summary.crossings,
        live.statistics.exchanges,
    );
}

/// Whether the process `pid` is gone from the table, zombie included.
fn reaped(pid: u32) -> bool {
    !Command::new("kill")
        .args(["-0", &pid.to_string()])
        .stderr(std::process::Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

fn failure_kind(error: &SchedulerError) -> Option<DigitalFailureKind> {
    match error {
        SchedulerError::DigitalFailure { failure, .. } => Some(failure.kind),
        _ => None,
    }
}

/// A SAR converter with its controller in Verilog and its plant in `ngspice`
/// runs closed loop under the coordinator, and agrees with the closed form
/// at every input, the threshold's two sides included.
#[test]
fn the_sar_converter_closes_the_loop_through_both_external_engines() {
    if !engines_on_path() {
        return;
    }
    let design = controller("", "");
    for (vin, code) in inputs() {
        let dir = unique_dir("both-engines", "run");
        let run = live(vin, &design, &dir);
        assert_eq!(run.summary.final_fs, STOP_FS);
        assert_eq!(run.summary.stop_reason, StopReason::StopTick);
        check_against_the_closed_form(vin, code, &run);
        assert_eq!(run.bundle.final_fs, STOP_FS);
        fs::remove_dir_all(dir).unwrap();
    }
    assert_eq!(threshold_v(), 10.107421875);
}

/// Two runs of the closed loop give byte-identical bundles, the three files
/// of each, and the bundle holds the code, the comparator, the drive and
/// the capacitor.
#[test]
fn two_runs_of_the_closed_loop_give_byte_identical_bundles() {
    if !engines_on_path() {
        return;
    }
    let design = controller("", "");
    let first = unique_dir("both-engines", "bundle-a");
    let second = unique_dir("both-engines", "bundle-b");
    live(common::SAR_INPUT_V, &design, &first);
    live(common::SAR_INPUT_V, &design, &second);
    for name in [VCD_FILE, RAW_FILE, SUMMARY_FILE] {
        assert_eq!(
            fs::read(first.join(name)).unwrap(),
            fs::read(second.join(name)).unwrap(),
            "{name}"
        );
    }
    let vcd = fs::read_to_string(first.join(VCD_FILE)).unwrap();
    for (code, name) in ["!", "\"", "#", "$", "%"]
        .into_iter()
        .zip(OUTPUT_NAMES.into_iter().chain(INPUT_NAMES))
    {
        assert!(
            vcd.contains(&format!("$var wire 1 {code} {name} $end")),
            "{name} is not in the VCD file:\n{vcd}"
        );
    }
    let raw = fs::read(first.join(RAW_FILE)).unwrap();
    let header =
        String::from_utf8_lossy(&raw[..raw.windows(7).position(|w| w == b"Binary:").unwrap()])
            .into_owned();
    for variable in ["v(nc)", "v(in)", "v(vin)"] {
        assert!(header.contains(variable), "{header}");
    }
    let sidecar = fs::read_to_string(first.join(SUMMARY_FILE)).unwrap();
    assert!(
        sidecar.contains("\"stop_reason\": \"stop_tick\""),
        "{sidecar}"
    );
}

/// A `$finish` at the tick being settled is the design finishing, not a
/// failure: the last decision reaches the analog side and the run ends
/// there with its code.
#[test]
fn a_finish_at_a_settled_tick_ends_the_run_with_the_design_finished() {
    if !engines_on_path() {
        return;
    }
    let design = controller("        $finish;\n", "");
    let dir = unique_dir("both-engines", "finished");
    let run = live(common::SAR_INPUT_V, &design, &dir);
    assert_eq!(run.summary.final_fs, 4 * PERIOD_FS);
    assert_eq!(run.summary.stop_reason, StopReason::DesignFinished);
    check_against_the_closed_form(common::SAR_INPUT_V, 10, &run);
    let sidecar = fs::read_to_string(dir.join(SUMMARY_FILE)).unwrap();
    assert!(
        sidecar.contains("\"stop_reason\": \"design_finished\""),
        "{sidecar}"
    );
}

/// A netlist the child cannot solve ends the run with the child's own
/// diagnosis. The coordinator calls neither engine again, so `vvp` lives on
/// until the adapter is dropped and the child until it is shut down, and
/// both are gone once they are.
#[test]
fn a_non_converging_netlist_ends_the_run_with_an_analog_failure() {
    if !engines_on_path() {
        return;
    }
    let vin = common::SAR_INPUT_V;
    let tau_fs = Fixture::sar_at(vin).plant.tau_fs;
    let mut engines = Engines::start(&singular_deck(vin, tau_fs), vin, &controller("", ""));
    let error = coordinator()
        .run_to(&mut engines.digital, &mut engines.analog, STOP_FS)
        .expect_err("a singular matrix solved");
    let SchedulerError::AnalogFailure {
        last_committed_fs,
        diagnosis,
    } = &error
    else {
        panic!("{error}")
    };
    assert_eq!(*last_committed_fs, None, "nothing was committed");
    let lower = diagnosis.to_ascii_lowercase();
    assert!(
        lower.contains("timestep too small") || lower.contains("singular"),
        "the diagnosis does not carry the child's message: {error}"
    );
    eprintln!("analog failure: {error}");
    let (vvp, child) = engines.pids();
    let (mut digital, _) = engines.digital.finish().unwrap();
    let (stamped, _) = engines.analog.finish().unwrap();
    assert_eq!(
        digital.take_failure(),
        None,
        "the digital side did not fail"
    );
    let status = stamped.inner.shutdown(Duration::from_secs(5)).unwrap();
    assert!(status.success(), "the child left with {status}");
    assert!(reaped(child), "the child {child} outlived its engine");
    assert!(
        !reaped(vvp),
        "vvp {vvp} was stopped before its adapter was dropped"
    );
    drop(digital);
    assert!(reaped(vvp), "vvp {vvp} outlived the adapter");
}

/// A `$fatal` in the Verilog ends the run with the adapter's typed error
/// behind the coordinator's; the failing settle has already stopped `vvp`,
/// and the child is gone once it is shut down.
#[test]
fn a_verilog_crash_ends_the_run_with_a_digital_failure() {
    if !engines_on_path() {
        return;
    }
    let design = controller(
        "",
        "    initial #(81) $fatal(1, \"the controller gave up\");\n",
    );
    let vin = common::SAR_INPUT_V;
    let tau_fs = Fixture::sar_at(vin).plant.tau_fs;
    let mut engines = Engines::start(&deck(vin, tau_fs), vin, &design);
    let mut coordinator = coordinator();
    coordinator
        .run_to(&mut engines.digital, &mut engines.analog, POLL_FS)
        .unwrap();
    let (vvp, child) = engines.pids();
    assert!(
        !reaped(vvp) && !reaped(child),
        "both run after the first settle"
    );
    let error = coordinator
        .run_to(&mut engines.digital, &mut engines.analog, STOP_FS)
        .expect_err("a $fatal ran on");
    assert_eq!(failure_kind(&error), Some(DigitalFailureKind::Exited));
    let SchedulerError::DigitalFailure {
        last_committed_fs,
        failure,
    } = error
    else {
        unreachable!()
    };
    assert_eq!(last_committed_fs, Some(80 * NS));
    assert_eq!(failure.tick_fs, 82 * NS);
    assert!(
        failure.diagnosis.contains("the controller gave up"),
        "{failure:?}"
    );
    let (mut digital, _) = engines.digital.finish().unwrap();
    let (stamped, _) = engines.analog.finish().unwrap();
    assert!(matches!(
        digital.take_failure(),
        Some(IcarusError::Exited {
            stage: Stage::Settle,
            tick_fs: Some(tick_fs),
            status: Some(status),
            ..
        }) if tick_fs == 82 * NS && !status.success()
    ));
    assert!(digital.exit_status().is_some(), "the simulator was reaped");
    let status = stamped.inner.shutdown(Duration::from_secs(5)).unwrap();
    assert!(status.success(), "the child left with {status}");
    assert!(reaped(vvp), "vvp {vvp} outlived its adapter");
    assert!(reaped(child), "the child {child} outlived its engine");
}

/// A `$finish` between two settled ticks cannot be honoured: the run ends
/// with the mismatch, the last settled outputs stand, and neither process
/// is left.
#[test]
fn a_finish_between_settled_ticks_ends_the_run_with_a_mismatch() {
    if !engines_on_path() {
        return;
    }
    let design = controller("", "    initial #(80.5) $finish;\n");
    let vin = common::SAR_INPUT_V;
    let tau_fs = Fixture::sar_at(vin).plant.tau_fs;
    let mut engines = Engines::start(&deck(vin, tau_fs), vin, &design);
    let mut coordinator = coordinator();
    coordinator
        .run_to(&mut engines.digital, &mut engines.analog, POLL_FS)
        .unwrap();
    let (vvp, child) = engines.pids();
    let error = coordinator
        .run_to(&mut engines.digital, &mut engines.analog, STOP_FS)
        .expect_err("a finish between ticks was honoured");
    assert_eq!(
        error,
        SchedulerError::FinishTickMismatch {
            expected_fs: 82 * NS,
            tick_fs: 80 * NS + 500 * 1_000,
        }
    );
    let (mut digital, digital_trace) = engines.digital.finish().unwrap();
    assert_eq!(
        digital.take_failure(),
        None,
        "a finish is not the adapter's failure"
    );
    assert_eq!(
        digital.outputs(),
        [Logic::One, Logic::Zero, Logic::One, Logic::Zero],
        "the last settled outputs, the code of the 80 ns decision"
    );
    assert_eq!(
        digital_trace.last_fs(),
        80 * NS,
        "the settle that met the finish published nothing"
    );
    let (stamped, _) = engines.analog.finish().unwrap();
    let status = stamped.inner.shutdown(Duration::from_secs(5)).unwrap();
    assert!(status.success(), "the child left with {status}");
    drop(digital);
    assert!(reaped(vvp), "vvp {vvp} outlived its adapter");
    assert!(reaped(child), "the child {child} outlived its engine");
}
