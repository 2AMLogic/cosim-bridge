//! The Icarus Verilog adapter, [`IcarusDigital`], behind the real
//! coordinator: a Verilog design as the digital engine of a coupled run.
//!
//! # The circuits
//!
//! - **The switched RC of `iverilog.rs`, driven from Verilog**
//!   ([`RcPin`]). The design steps its output at 5 ns and at 30 ns from an
//!   `initial` block; the output goes through an `L2eDriver` with no ramp
//!   into a capacitor of time constant [`TAU_FS`] and a receiver with
//!   thresholds [`V_IL`] and [`V_IH`], a glitch filter of [`T_GLITCH`] and
//!   an X grace window of [`T_X_GRACE`]. The receiver's level comes back to
//!   the design as its one input. The closed form puts the receiver's
//!   changes at 9_876_821, 19_862_944, 34_020_316 and 44_006_439 fs after
//!   tick zero (`iverilog.rs` derives them); the coordinator delivers each
//!   at the first grid tick at or after it, so under a precision of
//!   [`POLL_FS`] the design sees Zero at tick zero, `x` at 9_880_000, One
//!   at 19_870_000, `x` at 34_030_000 and Zero at 44_010_000 fs, and the
//!   analog side is stamped at 0, 5_000_000 and 30_000_000 fs.
//! - **The relaxation oscillator of `relaxation_oscillator.rs`, its
//!   inverter in Verilog** ([`RcOscillator`]). The design is `assign #(1 ns)
//!   out = ~in`. The period has the closed form of
//!   [`closed_form`](oscillator::closed_form), 819.2568 ns, and the excess
//!   over it is at most `(2 + 2 kappa) (P + 1 fs)` for precision `P`, as
//!   that file derives. Tick zero settles twice, the second time with the
//!   receiver's Zero, and the inverter's first edge is due 1 ns after it.
//! - **A register and a pulse** ([`Levels`]). An analog engine whose
//!   levels follow a script stands in for the plant: the design samples
//!   them where it says, and what it drives is recorded.
//! - **Four states and bit order**, through the manifest binder: a packed
//!   vector bound `0:3`, another bound `3:0`, a scalar input and a scalar
//!   output, with `x` and `z` on both vectors.
//!
//! # What is measured
//!
//! Each settle is one command and one reply over the pipes. The switched RC
//! and oscillator tests time their settles and print the mean with
//! `--nocapture`. The figure depends on the host and the `vvp` version.
//!
//! # Without the tools
//!
//! The adapter tests require `iverilog`, `vvp` and a C compiler. An ordinary
//! run without Icarus Verilog skips them; under
//! `COSIM_BRIDGE_REQUIRE_IVERILOG` they fail instead.

#[path = "common/oracle.rs"]
#[allow(
    dead_code,
    reason = "the live adapter suite uses discovery and scratch directories"
)]
mod oracle;
#[path = "common/oscillator.rs"]
mod oscillator;

use cosim_bridge::boundary::{Boundary, Port, PortDirection, Signal};
use cosim_bridge::connect::e2l::{E2lReceiver, Parameters as Receiver, Sample, Threshold};
use cosim_bridge::connect::l2e::{L2eDriver, Parameters as Driver, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::iverilog::{
    Error, IcarusDigital, Options as AdapterOptions, Stage, MAX_BOUND_BITS,
};
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::scheduler::{
    commit_tick, AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine,
    DigitalFailure, DigitalFailureKind, DigitalStatus, Error as SchedulerError, Options,
    RunSummary, StopReason,
};
use cosim_bridge::trace::{
    write_bundle, AnalogProbe, DigitalProbe, Quantity, RecordingAnalog, RecordingDigital, RAW_FILE,
    SUMMARY_FILE, VCD_FILE,
};
use oracle::{required_iverilog, unique_dir};
use oscillator::RcOscillator;
use std::fs;
use std::num::NonZeroU64;
use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::ExitStatusExt;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitStatus};
use std::time::{Duration, Instant};

const NS: u64 = 1_000_000;
const PS: u64 = 1_000;
const TIMEOUT: Duration = Duration::from_secs(60);

/// The time constant of the switched RC, 10 ns, in femtoseconds.
const TAU_FS: f64 = 10_000_000.0;
const V_IL: f64 = 0.25;
const V_IH: f64 = 0.75;
/// The glitch filter, 1 ns.
const T_GLITCH: u64 = 1_000_000;
/// The X grace window, 2 ns.
const T_X_GRACE: u64 = 2_000_000;
const V_DD: f64 = 1.0;
const V_SS: f64 = 0.0;
/// R into C is [`TAU_FS`]: 1 kOhm into 10 pF.
const R_OUT: f64 = 1.0e3;
const C_LOAD: f64 = 1.0e-11;
/// The grid of the switched RC: a precision and a polling interval of 10 ps.
const POLL_FS: u64 = 10 * PS;
const RC_STOP_FS: u64 = 50 * NS;

fn port(name: &str, direction: PortDirection, width: u32) -> Port {
    Port {
        name: name.to_owned(),
        direction,
        width,
    }
}

/// A table entry of the binder's form for one bit of `port`, without analog
/// nodes: the adapter reads the port and the bit only.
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

fn label(port: &str, bit: Option<u32>) -> String {
    bit.map_or(port.to_owned(), |bit| format!("{port}[{bit}]"))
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

fn source(name: &str, text: &str) -> PathBuf {
    let dir = unique_dir("iverilog-engine", name);
    let path = dir.join(format!("{name}.v"));
    fs::write(&path, text).unwrap();
    path
}

fn compile(
    sources: &[PathBuf],
    top: &str,
    ports: &[Port],
    outputs: &[Signal],
    inputs: &[Signal],
    options: AdapterOptions,
) -> IcarusDigital {
    IcarusDigital::compile(sources, top, ports, outputs, inputs, options)
        .unwrap_or_else(|error| panic!("{error}"))
}

fn adapter(poll_fs: u64, timeout: Duration) -> AdapterOptions {
    AdapterOptions {
        poll_fs: NonZeroU64::new(poll_fs).unwrap(),
        timeout,
        ..AdapterOptions::default()
    }
}

fn precision(precision_fs: u64) -> Options {
    Options {
        precision_fs: NonZeroU64::new(precision_fs).unwrap(),
        ..Options::default()
    }
}

/// Microseconds per settle of a run that took `elapsed`.
fn per_settle(elapsed: Duration, settles: u64) -> f64 {
    elapsed.as_secs_f64() * 1.0e6 / settles as f64
}

/// The time in femtoseconds at which the capacitor, at `voltage` at
/// `from_fs` and relaxing toward `source_v`, reaches `threshold`.
fn crossing_time(from_fs: u64, voltage: f64, source_v: f64, threshold: f64) -> Option<f64> {
    let head = voltage - source_v;
    let short = threshold - source_v;
    (head * short > 0.0 && short.abs() < head.abs())
        .then(|| from_fs as f64 + TAU_FS * (head / short).ln())
}

/// The analog side of the switched RC: the driver's Thevenin source into its
/// load capacitance, `C dv/dt = g (V - v)`, in closed form, watched by the
/// receiver. The driver does not ramp, so the source steps and the capacitor
/// relaxes with time constant R C = [`TAU_FS`]. The plant is conservative
/// and lands at the first threshold it reaches, rounded up as the
/// coordinator commits it, and at the receiver's timers.
#[derive(Debug)]
struct RcPin {
    driver: L2eDriver,
    receiver: E2lReceiver,
    time_fs: u64,
    voltage: f64,
    /// Every stamp of the source: the tick and its voltage.
    drives: Vec<(u64, f64)>,
    fresh: Vec<(u64, [f64; 2])>,
}

impl RcPin {
    fn new(t_x_grace: Option<u64>) -> Self {
        let driver = L2eDriver::new(Driver {
            levels: cosim_bridge::connect::l2e::Levels::Volts,
            v_low: V_SS,
            v_high: V_DD,
            r_out_low: R_OUT,
            r_out_high: R_OUT,
            r_off: 1.0e9,
            c_load: C_LOAD,
            t_rise: 0,
            t_fall: 0,
            x_policy: XPolicy::MidRail,
        })
        .unwrap();
        let receiver = E2lReceiver::new(Receiver {
            v_il: Threshold::Fixed(V_IL),
            v_ih: Threshold::Fixed(V_IH),
            t_glitch: T_GLITCH,
            t_x_grace,
            delay: 0,
        })
        .unwrap();
        Self {
            driver,
            receiver,
            time_fs: 0,
            voltage: 0.0,
            drives: Vec::new(),
            fresh: Vec::new(),
        }
    }

    fn sample(&self) -> Sample {
        Sample {
            v_in: self.voltage,
            v_dd: V_DD,
            v_ss: V_SS,
        }
    }

    fn source(&self, at_fs: u64) -> f64 {
        self.driver.stamp_at(at_fs).unwrap().voltage
    }

    fn report(&mut self, at_fs: u64) {
        self.fresh.push((at_fs, [self.voltage, self.source(at_fs)]));
    }
}

impl AnalogEngine for RcPin {
    type Checkpoint = ();

    /// The capacitor starts at 0 V, as the design's first level has it, and
    /// the receiver takes that point as its region from tick zero.
    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.driver.initialize(outputs[0]).unwrap();
        self.voltage = 0.0;
        self.time_fs = 0;
        self.drives = vec![(0, self.source(0))];
        self.receiver.initialize(self.sample()).unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let source_v = self.source(from_fs);
        let crossing = [V_IL, V_IH]
            .into_iter()
            .filter_map(|threshold| crossing_time(from_fs, self.voltage, source_v, threshold))
            .filter_map(commit_tick)
            .filter(|&tick_fs| tick_fs <= until_fs)
            .min();
        let reached_fs = crossing.unwrap_or(until_fs);
        let decay = (-((reached_fs - from_fs) as f64) / TAU_FS).exp();
        self.voltage = source_v + (self.voltage - source_v) * decay;
        self.time_fs = reached_fs;
        self.report(reached_fs);
        self.receiver
            .sample(reached_fs, self.sample(), |_, _| {})
            .unwrap();
        Ok(AnalogStep {
            reached_fs,
            crossings: crossing
                .map(|tick_fs| {
                    vec![Crossing {
                        tick_fs,
                        comparator: 0,
                    }]
                })
                .unwrap_or_default(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        assert_eq!(at_fs, self.time_fs, "the drive changes where the plant is");
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        let [level] = outputs else {
            panic!("expected a one-bit drive, got {outputs:?}")
        };
        self.driver.drive(at_fs, *level, |_| {}).unwrap();
        self.drives.push((at_fs, self.source(at_fs)));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.receiver.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the closed-form plant never offers a checkpoint");
    }
}

impl AnalogProbe for RcPin {
    fn variables(&self) -> Vec<(String, Quantity)> {
        vec![
            ("v(n1)".to_owned(), Quantity::Voltage),
            ("v(drv)".to_owned(), Quantity::Voltage),
        ]
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for (tick_fs, values) in self.fresh.drain(..) {
            emit(tick_fs, &values);
        }
    }
}

/// An analog engine whose comparator levels follow a script and whose
/// stamps are recorded: the plant stands aside, and the design's own
/// timing is what runs.
#[derive(Debug)]
struct Levels {
    script: Vec<(u64, Vec<Logic>)>,
    at_fs: u64,
    levels: Vec<Logic>,
    applied: Vec<(u64, Vec<Logic>)>,
}

impl Levels {
    fn new(script: Vec<(u64, Vec<Logic>)>, levels: Vec<Logic>) -> Self {
        Self {
            script,
            at_fs: 0,
            levels,
            applied: Vec::new(),
        }
    }
}

impl AnalogEngine for Levels {
    type Checkpoint = ();

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.at_fs);
        for (_, levels) in self
            .script
            .iter()
            .filter(|(tick_fs, _)| *tick_fs <= until_fs)
        {
            self.levels.clone_from(levels);
        }
        self.at_fs = until_fs;
        Ok(AnalogStep {
            reached_fs: until_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        self.applied.push((at_fs, outputs.to_vec()));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.levels.clone()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.script
            .iter()
            .map(|(tick_fs, _)| *tick_fs)
            .find(|&tick_fs| tick_fs > self.at_fs)
    }

    fn restore(&mut self, _: ()) {
        unreachable!("a scripted plant offers no checkpoint");
    }
}

/// A digital engine that records every batch it is shown, around another
/// one, so the receiver's events as the design sees them can be read.
#[derive(Debug)]
struct Shown<D> {
    inner: D,
    shown: Vec<(u64, Vec<Logic>)>,
}

impl<D: DigitalEngine> DigitalEngine for Shown<D> {
    fn next_event_fs(&self) -> Option<u64> {
        self.inner.next_event_fs()
    }

    fn run_until(&mut self, until_fs: u64, request_breakpoint: impl FnMut(u64)) -> DigitalStatus {
        self.inner.run_until(until_fs, request_breakpoint)
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.shown.push((at_fs, inputs.to_vec()));
        self.inner.drive_inputs(at_fs, inputs);
    }

    fn outputs(&self) -> Vec<Logic> {
        self.inner.outputs()
    }

    fn failure(&mut self) -> Option<DigitalFailure> {
        self.inner.failure()
    }
}

fn failure_kind(error: &SchedulerError) -> Option<DigitalFailureKind> {
    match error {
        SchedulerError::DigitalFailure { failure, .. } => Some(failure.kind),
        _ => None,
    }
}

/// Whether a process with this id still exists, running or a zombie.
fn pid_exists(pid: u32) -> bool {
    Path::new(&format!("/proc/{pid}")).exists()
}

fn signalled(status: ExitStatus) -> bool {
    status.signal() == Some(9)
}

const SWITCHED_RC: &str = "\
`timescale 1ns/1ps
module switched_rc_dut(input rx, output reg drv);
    initial begin
        drv = 1'b0;
        #(5) drv = 1'b1;
        #(25) drv = 1'b0;
    end
endmodule
";

/// The switched RC of `iverilog.rs` with its drive from a Verilog design:
/// the receiver's events reach the design at the grid ticks the closed form
/// gives, rising and falling, `x` included, and the design's steps reach
/// the plant at theirs.
#[test]
fn the_switched_rc_through_a_verilog_design_shows_the_receiver_events_at_their_ticks() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let source = source("switched_rc", SWITCHED_RC);
    let engine = || {
        compile(
            std::slice::from_ref(&source),
            "switched_rc_dut",
            &[
                port("dut.drv", PortDirection::Output, 1),
                port("dut.rx", PortDirection::Input, 1),
            ],
            &scalar("dut.drv"),
            &scalar("dut.rx"),
            adapter(POLL_FS, TIMEOUT),
        )
    };
    let run = || {
        let mut digital = Shown {
            inner: engine(),
            shown: Vec::new(),
        };
        let mut analog = RcPin::new(Some(T_X_GRACE));
        let started = Instant::now();
        let summary = Coordinator::new(precision(POLL_FS))
            .run_to(&mut digital, &mut analog, RC_STOP_FS)
            .unwrap();
        let mean = per_settle(started.elapsed(), RC_STOP_FS / POLL_FS + 1);
        (summary, digital.shown, analog.drives.clone(), mean)
    };
    let (summary, shown, drives, mean) = run();
    assert_eq!(summary.final_fs, RC_STOP_FS);
    assert_eq!(summary.stop_reason, StopReason::StopTick);
    // Zero at tick zero from the second settle there, then each receiver
    // change at the first 10 ps tick at or after it.
    assert_eq!(
        shown,
        [
            (0, vec![Logic::Zero]),
            (9_880_000, vec![Logic::X]),
            (19_870_000, vec![Logic::One]),
            (34_030_000, vec![Logic::X]),
            (44_010_000, vec![Logic::Zero]),
        ]
    );
    assert_eq!(
        drives,
        [(0, V_SS), (5 * NS, V_DD), (30 * NS, V_SS)],
        "the design's steps reach the plant at their ticks"
    );
    eprintln!("switched RC at 10 ps: {mean:.1} us per settle");
}

const INVERTER: &str = "\
`timescale 1ns/1ps
module inverter(input in, output out);
    assign #(1) out = ~in;
endmodule
";

fn inverter(poll_fs: u64) -> IcarusDigital {
    compile(
        &[source("inverter", INVERTER)],
        "inverter",
        &[
            port("out", PortDirection::Output, 1),
            port("in", PortDirection::Input, 1),
        ],
        &scalar("out"),
        &scalar("in"),
        adapter(poll_fs, TIMEOUT),
    )
}

struct Oscillation {
    summary: RunSummary,
    /// Ticks of the inverter's rising edges after tick zero.
    rising: Vec<u64>,
    per_settle: f64,
}

fn oscillate(precision_fs: u64, stop_fs: u64) -> Oscillation {
    let mut digital = RecordingDigital::new(inverter(precision_fs), &["drv"], &["rx"]).unwrap();
    let mut analog = RecordingAnalog::new(RcOscillator::new()).unwrap();
    let started = Instant::now();
    let summary = Coordinator::new(precision(precision_fs))
        .run_to(&mut digital, &mut analog, stop_fs)
        .unwrap();
    let per_settle = per_settle(started.elapsed(), stop_fs / precision_fs + 1);
    let (_, trace) = digital.finish().unwrap();
    let (_, _) = analog.finish().unwrap();
    let rising = trace
        .values()
        .filter(|&(_, index, _)| index == 0)
        .filter(|&(_, _, value)| value == [Logic::One])
        .map(|(tick_fs, _, _)| tick_fs)
        .filter(|&tick_fs| tick_fs > 0)
        .collect();
    Oscillation {
        summary,
        rising,
        per_settle,
    }
}

/// The relaxation oscillator with its inverter in Verilog: the period
/// between steady rising edges is the closed form plus at most the crossing
/// and grid error, at two precisions, for at least two steady periods.
#[test]
fn the_delayed_inverter_loop_through_verilog_oscillates_at_the_closed_form_period() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let (period_ns, kappa) = oscillator::closed_form();
    let period_fs = period_ns * NS as f64;
    for precision_fs in [NS, 100 * PS] {
        let stop_fs = oscillator::STOP_FS;
        let run = oscillate(precision_fs, stop_fs);
        assert_eq!(run.summary.final_fs, stop_fs);
        assert!(run.summary.crossings >= 6, "{:?}", run.summary);
        let periods = run.rising[1..].windows(2).count();
        assert!(
            periods >= 2,
            "only {periods} steady periods in {:?}",
            run.rising
        );
        let bound_fs = (2.0 + 2.0 * kappa) * (precision_fs + 1) as f64;
        for pair in run.rising[1..].windows(2) {
            let excess_fs = (pair[1] - pair[0]) as f64 - period_fs;
            assert!(
                (-1.0e-6..=bound_fs).contains(&excess_fs),
                "precision {precision_fs} fs: period {} fs, closed form {period_fs} fs, \
                 excess {excess_fs} fs outside [0, {bound_fs}] fs",
                pair[1] - pair[0]
            );
        }
        eprintln!(
            "oscillator at {precision_fs} fs: rising edges {:?}, {:.1} us per settle",
            run.rising, run.per_settle
        );
    }
}

const REGISTER: &str = "\
`timescale 1ns/1ps
module reg2(input clk, input [1:0] d, output reg [1:0] q);
    always @(posedge clk) q <= d;
endmodule
";

/// A batch that coincides with a sampling edge the batch itself drives is
/// seen by that edge, and the settled output reaches the analog side at the
/// same tick; the lattice is one poll per interval from wherever the
/// coordinator last settled.
#[test]
fn a_batch_at_a_sampling_edge_is_seen_by_that_edge_and_stamped_at_the_same_tick() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let engine = compile(
        &[source("reg2", REGISTER)],
        "reg2",
        &[
            port("clk", PortDirection::Input, 1),
            port("d", PortDirection::Input, 2),
            port("q", PortDirection::Output, 2),
        ],
        // The table binds q as `0:1`: bit 0 first.
        &slice("q", 0, 1),
        &[
            signal("clk", None),
            signal("d", Some(1)),
            signal("d", Some(0)),
        ],
        adapter(NS, TIMEOUT),
    );
    assert_eq!(engine.next_event_fs(), Some(NS));
    let script = vec![
        (2 * NS, vec![Logic::One, Logic::X, Logic::X]),
        (3 * NS, vec![Logic::Zero, Logic::One, Logic::Zero]),
        // The data changes together with the edge that samples it.
        (4 * NS, vec![Logic::One, Logic::Zero, Logic::One]),
        (5 * NS, vec![Logic::Zero, Logic::Zero, Logic::One]),
    ];
    let mut digital = Shown {
        inner: engine,
        shown: Vec::new(),
    };
    let mut analog = Levels::new(script, vec![Logic::Zero, Logic::X, Logic::X]);
    let summary = Coordinator::new(precision(NS))
        .run_to(&mut digital, &mut analog, 6 * NS)
        .unwrap();
    assert_eq!(summary.final_fs, 6 * NS);
    // A posedge at 2 ns samples xx. At 4 ns the edge and the data land in
    // one batch, the edge samples the new data 01, and the table lists
    // q as [q[0], q[1]] = [One, Zero], stamped at 4 ns. The negedge at 5 ns
    // samples nothing.
    assert_eq!(
        analog.applied,
        [
            (0, vec![Logic::X, Logic::X]),
            (4 * NS, vec![Logic::One, Logic::Zero])
        ]
    );
    assert_eq!(digital.inner.next_event_fs(), Some(7 * NS));
    assert_eq!(
        digital.shown,
        [
            (0, vec![Logic::Zero, Logic::X, Logic::X]),
            (2 * NS, vec![Logic::One, Logic::X, Logic::X]),
            (3 * NS, vec![Logic::Zero, Logic::One, Logic::Zero]),
            (4 * NS, vec![Logic::One, Logic::Zero, Logic::One]),
            (5 * NS, vec![Logic::Zero, Logic::Zero, Logic::One]),
        ]
    );
}

const PULSE: &str = "\
`timescale 1ps/1ps
module pulser(input trig, output reg p);
    initial p = 1'b0;
    always @(posedge trig) begin
        #(250) p = 1'b1;
        #(500) p = 1'b0;
    end
endmodule
";

/// A pulse the design raises and drops between two lattice ticks is
/// reported at its own tick, which no landing can show: the run fails
/// before the adapter reports an output for the next tick, and the analog
/// side is not stamped there.
#[test]
fn a_pulse_between_two_poll_points_fails_before_any_exchange_is_published() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let mut digital = compile(
        &[source("pulser", PULSE)],
        "pulser",
        &[
            port("p", PortDirection::Output, 1),
            port("trig", PortDirection::Input, 1),
        ],
        &scalar("p"),
        &scalar("trig"),
        adapter(NS, TIMEOUT),
    );
    let mut analog = Levels::new(vec![(NS, vec![Logic::One])], vec![Logic::Zero]);
    let error = Coordinator::new(precision(NS))
        .run_to(&mut digital, &mut analog, 3 * NS)
        .unwrap_err();
    assert_eq!(failure_kind(&error), Some(DigitalFailureKind::Protocol));
    assert_eq!(
        digital.take_failure(),
        Some(Error::OffGrid {
            output: "p".to_owned(),
            tick_fs: NS + 250 * PS,
            settled_fs: Some(NS),
            settling_fs: 2 * NS,
        })
    );
    assert_eq!(
        error.to_string(),
        "digital engine failed to settle 2000000 fs after last committed tick 1000000 fs: \
         the design changed output p at 1250000 fs, between the tick 1000000 fs the adapter \
         had settled and 2000000 fs it was settling: every output change must fall on a tick \
         the coordinator lands on, so make each delay from an input change to an output \
         change a multiple of the polling interval"
    );
    // The plant holds the stamps of tick zero only: the settle of 2 ns
    // published nothing.
    assert!(analog.applied.iter().all(|&(at_fs, _)| at_fs == 0));
    assert!(digital.exit_status().is_some(), "the simulator was reaped");
}

/// Both startup batches schedule updates for the same physical tick.
#[test]
fn a_change_the_power_on_batch_schedules_is_shown_at_its_tick_after_tick_zero_settles_twice() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let text = "\
`timescale 1ns/1ps
module follower(input a, output reg y);
    always @(a) y <= #(1) a;
endmodule
";
    let mut digital = compile(
        &[source("follower", text)],
        "follower",
        &[
            port("y", PortDirection::Output, 1),
            port("a", PortDirection::Input, 1),
        ],
        &scalar("y"),
        &scalar("a"),
        adapter(NS, TIMEOUT),
    );
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    let summary = Coordinator::new(precision(NS))
        .with_power_on(&[Logic::One])
        .run_to(&mut digital, &mut analog, 3 * NS)
        .unwrap();
    assert_eq!(summary.final_fs, 3 * NS);
    assert_eq!(summary.initial_solves, 1);
    // The final update at 1 ns is Zero, from the second settle of tick zero.
    assert_eq!(
        analog.applied,
        [(0, vec![Logic::X]), (NS, vec![Logic::Zero])]
    );
    assert_eq!(digital.take_failure(), None);
}

const SHAPES: &str = "\
`timescale 1ns/1ps
module shapes(input [3:0] a, input b, output [3:0] y, output z);
    assign y = {a[0], b, 1'bz, a[1]};
    assign z = a[3] ? 1'bx : 1'bz;
endmodule
";

/// Four states cross the boundary, and a packed vector follows the binder's
/// bit order: the manifest binds `y` as `0:3` and `a` as `3:0`, and the
/// adapter's vectors are the binder's tables.
#[test]
fn vectors_of_the_widest_accepted_width_cross_the_boundary_unshifted() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let width = MAX_BOUND_BITS as u32;
    let msb = width - 1;
    let text = format!(
        "`timescale 1ns/1ps\nmodule wide(input [{msb}:0] a, output [{msb}:0] y);\n    \
         assign y = a;\nendmodule\n"
    );
    let mut digital = compile(
        &[source("wide", &text)],
        "wide",
        &[
            port("a", PortDirection::Input, width),
            port("y", PortDirection::Output, width),
        ],
        &slice("y", msb, 0),
        &slice("a", msb, 0),
        adapter(NS, TIMEOUT),
    );
    // No symmetry and no short period, so a cut or shifted command shows.
    let mut sent = vec![Logic::Zero; MAX_BOUND_BITS];
    sent[0] = Logic::One;
    sent[1] = Logic::X;
    sent[MAX_BOUND_BITS / 2] = Logic::Z;
    sent[MAX_BOUND_BITS - 3] = Logic::One;
    sent[MAX_BOUND_BITS - 1] = Logic::X;
    digital.drive_inputs(NS, &sent);
    assert_eq!(digital.run_until(NS, |_| {}), DigitalStatus::Running);
    assert_eq!(digital.failure(), None);
    let received = digital.outputs();
    assert_eq!(received.len(), sent.len());
    let first_difference = received.iter().zip(&sent).position(|(r, s)| r != s);
    assert_eq!(first_difference, None);
}

#[test]
fn four_states_and_the_binders_bit_order_cross_the_boundary() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let toml = r#"
timescale = "1ns"
stop_time = 40

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "VDD"
vss_net = "VSS"

[profiles.drv]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 1000.0
r_out_high = 1000.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[profiles.cmp]
kind = "e2l"
v_il = 0.25
v_ih = 0.75
t_glitch = 0

[[bindings]]
digital_port = "dut.y"
bits = "0:3"
direction = "l2e"
profile = "drv"
analog_nodes = ["y0", "y1", "y2", "y3"]
supply_domain = "core"

[[bindings]]
digital_port = "dut.z"
direction = "l2e"
profile = "drv"
analog_node = "z"
supply_domain = "core"

[[bindings]]
digital_port = "dut.a"
bits = "3:0"
direction = "e2l"
profile = "cmp"
analog_nodes = ["a3", "a2", "a1", "a0"]
supply_domain = "core"

[[bindings]]
digital_port = "dut.b"
direction = "e2l"
profile = "cmp"
analog_node = "b"
supply_domain = "core"
"#;
    let manifest = Manifest::from_toml(toml, Limits::default()).unwrap();
    let ports = [
        port("dut.a", PortDirection::Input, 4),
        port("dut.b", PortDirection::Input, 1),
        port("dut.y", PortDirection::Output, 4),
        port("dut.z", PortDirection::Output, 1),
    ];
    let nodes = ["y0", "y1", "y2", "y3", "z", "a3", "a2", "a1", "a0", "b"];
    let boundary = Boundary::bind(&manifest, &ports, &nodes, Limits::default()).unwrap();
    let names = |signals: &[Signal]| -> Vec<String> {
        signals.iter().map(|s| label(&s.port, s.bit)).collect()
    };
    assert_eq!(
        names(boundary.outputs()),
        ["dut.y[0]", "dut.y[1]", "dut.y[2]", "dut.y[3]", "dut.z"]
    );
    assert_eq!(
        names(boundary.inputs()),
        ["dut.a[3]", "dut.a[2]", "dut.a[1]", "dut.a[0]", "dut.b"]
    );
    let mut digital = compile(
        &[source("shapes", SHAPES)],
        "shapes",
        &ports,
        boundary.outputs(),
        boundary.inputs(),
        adapter(NS, TIMEOUT),
    );
    // Tick zero: a and b are x, so y = {x, x, z, x} and z = x.
    // At 1 ns: a = 1010 with bit 3 first in the vector, b = x, so
    // y = {a[0] = 0, b = x, z, a[1] = 1} and z = x since a[3] is set.
    // At 2 ns: b = z, and y[2] follows it.
    // At 3 ns: a = 0101, so y[3] = a[0] = 1, y[0] = a[1] = 0 and z = z.
    let script = vec![
        (
            NS,
            vec![Logic::One, Logic::Zero, Logic::One, Logic::Zero, Logic::X],
        ),
        (
            2 * NS,
            vec![Logic::One, Logic::Zero, Logic::One, Logic::Zero, Logic::Z],
        ),
        (
            3 * NS,
            vec![Logic::Zero, Logic::One, Logic::Zero, Logic::One, Logic::One],
        ),
    ];
    let mut analog = Levels::new(script, vec![Logic::X; 5]);
    let summary = Coordinator::new(precision(NS))
        .run_to(&mut digital, &mut analog, 4 * NS)
        .unwrap();
    assert_eq!(summary.final_fs, 4 * NS);
    assert_eq!(
        analog.applied,
        [
            (0, vec![Logic::X, Logic::Z, Logic::X, Logic::X, Logic::X]),
            (
                NS,
                vec![Logic::One, Logic::Z, Logic::X, Logic::Zero, Logic::X]
            ),
            (
                2 * NS,
                vec![Logic::One, Logic::Z, Logic::Z, Logic::Zero, Logic::X]
            ),
            (
                3 * NS,
                vec![Logic::Zero, Logic::Z, Logic::One, Logic::One, Logic::Z]
            ),
        ]
    );
}

/// Two runs of the oscillator through Verilog give byte-identical trace
/// bundles, the three files of each.
#[test]
fn two_runs_of_the_verilog_oscillator_give_byte_identical_bundles() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let stop_fs = 2_500 * NS;
    let run = |dir: &Path| {
        let mut digital = RecordingDigital::new(inverter(NS), &["drv"], &["rx"]).unwrap();
        let mut analog = RecordingAnalog::new(RcOscillator::new()).unwrap();
        let result = Coordinator::new(precision(NS)).run_to(&mut digital, &mut analog, stop_fs);
        let (_, digital_trace) = digital.finish().unwrap();
        let (_, analog_trace) = analog.finish().unwrap();
        write_bundle(
            dir,
            &digital_trace,
            &analog_trace,
            result,
            INVERTER.as_bytes(),
            Default::default(),
        )
        .unwrap();
    };
    let first = unique_dir("iverilog-engine", "bundle-a");
    let second = unique_dir("iverilog-engine", "bundle-b");
    run(&first);
    run(&second);
    for name in [VCD_FILE, RAW_FILE, SUMMARY_FILE] {
        assert_eq!(
            fs::read(first.join(name)).unwrap(),
            fs::read(second.join(name)).unwrap(),
            "{name}"
        );
    }
    let vcd = fs::read_to_string(first.join(VCD_FILE)).unwrap();
    assert!(vcd.contains("$var wire 1 ! drv $end"), "{vcd}");
    assert!(vcd.contains("$var wire 1 \" rx $end"), "{vcd}");
}

fn one_bit_engine(name: &str, text: &str) -> IcarusDigital {
    compile(
        &[source(name, text)],
        name,
        &[
            port("y", PortDirection::Output, 1),
            port("a", PortDirection::Input, 1),
        ],
        &scalar("y"),
        &scalar("a"),
        adapter(NS, Duration::from_secs(2)),
    )
}

fn run_with(
    digital: &mut IcarusDigital,
    analog: &mut Levels,
    stop_fs: u64,
) -> Result<RunSummary, SchedulerError> {
    Coordinator::new(precision(NS)).run_to(digital, analog, stop_fs)
}

/// An input-only top has no output at any settle, is polled through idle
/// ticks, and ends a run as any other design does.
#[test]
fn an_input_only_design_settles_with_no_outputs() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let monitor = |name: &str, body: &str| {
        compile(
            &[source(
                name,
                &format!("`timescale 1ps/1ps\nmodule {name}(input a);\n{body}endmodule\n"),
            )],
            name,
            &[port("a", PortDirection::Input, 1)],
            &[],
            &scalar("a"),
            adapter(NS, TIMEOUT),
        )
    };

    let mut idle = monitor("idle", "");
    for (tick_fs, level) in [(0, Logic::X), (0, Logic::Zero), (NS, Logic::One)]
        .into_iter()
        .chain([(2 * NS, Logic::One), (3 * NS, Logic::One)])
    {
        idle.drive_inputs(tick_fs, &[level]);
        assert_eq!(idle.run_until(tick_fs, |_| {}), DigitalStatus::Running);
        assert_eq!(idle.take_failure(), None);
        assert!(idle.outputs().is_empty());
        idle.drain_events(|_, signal, _| panic!("an output event: {signal:?}"));
        assert_eq!(idle.next_event_fs(), Some(tick_fs + NS));
    }

    let mut finishing = monitor("finishing", "    initial #2000 $finish;\n");
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    let summary = run_with(&mut finishing, &mut analog, 3 * NS).unwrap();
    assert_eq!(summary.final_fs, 2 * NS);
    assert_eq!(summary.stop_reason, StopReason::DesignFinished);
    assert!(analog.applied.iter().all(|(_, bits)| bits.is_empty()));

    let mut early = monitor("early_monitor", "    initial #2500 $finish;\n");
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    assert_eq!(
        run_with(&mut early, &mut analog, 3 * NS).unwrap_err(),
        SchedulerError::FinishTickMismatch {
            expected_fs: 3 * NS,
            tick_fs: 2500 * PS,
        }
    );
}

/// Compile failure, a finish during an incomplete exchange, a finish at the
/// landing, an unexpected exit, a timeout and a dropped run are told apart;
/// each failure ends with the simulator reaped, and none publishes an
/// exchange from stale outputs.
#[test]
fn failures_are_typed_and_each_one_reaps_the_simulator() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }

    // A compile failure keeps the testbench for inspection.
    let broken = source(
        "broken",
        "module broken(output y);\n    assign y = ;\nendmodule\n",
    );
    let work = unique_dir("iverilog-engine", "broken-work");
    let error = IcarusDigital::compile(
        &[broken],
        "broken",
        &[port("y", PortDirection::Output, 1)],
        &scalar("y"),
        &[],
        AdapterOptions {
            work_dir: Some(work.clone()),
            ..adapter(NS, TIMEOUT)
        },
    )
    .unwrap_err();
    assert!(
        matches!(&error, Error::Compile { status: Some(status), .. } if !status.success()),
        "{error}"
    );
    assert!(error.to_string().contains("syntax error"), "{error}");
    let Error::Compile { work_dir, .. } = error else {
        unreachable!()
    };
    assert!(work_dir.starts_with(&work));
    assert!(work_dir.join("harness.v").is_file());
    fs::remove_dir_all(&work).unwrap();

    // A finish at a tick the adapter was not settling cannot be honoured:
    // the analog landing stands and the last settled outputs with it.
    let mut early = one_bit_engine(
        "early",
        "`timescale 1ps/1ps\nmodule early(output reg y, input a);\n    initial y = 1'b0;\n    always @(posedge a) begin #(1500) $finish; end\nendmodule\n",
    );
    let mut analog = Levels::new(vec![(NS, vec![Logic::One])], vec![Logic::Zero]);
    let error = run_with(&mut early, &mut analog, 3 * NS).unwrap_err();
    assert_eq!(
        error,
        SchedulerError::FinishTickMismatch {
            expected_fs: 3 * NS,
            tick_fs: 1500 * PS + NS,
        }
    );
    assert_eq!(early.outputs(), [Logic::Zero], "the last settled outputs");
    assert_eq!(early.next_event_fs(), None);
    assert!(early.exit_status().is_some_and(|status| status.success()));
    // The design never changed its output, so tick zero is the only stamp.
    assert_eq!(analog.applied, [(0, vec![Logic::Zero])]);

    // A finish at the landing is the coordinator's own finished outcome,
    // with the final outputs, when the design schedules it from a batch.
    let mut on_landing = one_bit_engine(
        "on_landing",
        "`timescale 1ps/1ps\nmodule on_landing(output reg y, input a);\n    initial y = 1'b0;\n    always @(posedge a) begin #(1000) y <= 1'b1; $finish; end\nendmodule\n",
    );
    let mut analog = Levels::new(vec![(NS, vec![Logic::One])], vec![Logic::Zero]);
    let summary = run_with(&mut on_landing, &mut analog, 3 * NS).unwrap();
    assert_eq!(summary.final_fs, 2 * NS);
    assert_eq!(summary.stop_reason, StopReason::DesignFinished);
    assert_eq!(analog.applied.last(), Some(&(2 * NS, vec![Logic::One])));
    assert!(on_landing
        .exit_status()
        .is_some_and(|status| status.success()));

    // A finish scheduled in an initial block uses the same time base
    // even when the coordinator settles tick zero again.
    let mut anchored = one_bit_engine(
        "anchored",
        "`timescale 1ps/1ps\nmodule anchored(output reg y, input a);\n    initial begin y = 1'b0; #(2000) y = 1'b1; $finish; end\nendmodule\n",
    );
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    let summary = run_with(&mut anchored, &mut analog, 3 * NS).unwrap();
    assert_eq!(summary.final_fs, 2 * NS);
    assert_eq!(summary.stop_reason, StopReason::DesignFinished);
    assert_eq!(analog.applied.last(), Some(&(2 * NS, vec![Logic::One])));

    let mut immediate = one_bit_engine(
        "immediate",
        "module immediate(output reg y, input a);\n    initial begin y = 1'b1; $finish; end\nendmodule\n",
    );
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    match run_with(&mut immediate, &mut analog, NS) {
        Ok(summary) => {
            assert_eq!(summary.stop_reason, StopReason::DesignFinished);
            assert_eq!(summary.final_fs, 0);
            assert_eq!(analog.applied, [(0, vec![Logic::One])]);
        }
        Err(error) => {
            assert_eq!(failure_kind(&error), Some(DigitalFailureKind::Protocol));
            assert!(analog.applied.is_empty());
        }
    }
    assert!(immediate
        .exit_status()
        .is_some_and(|status| status.success()));

    // A fatal exit is not a finish, and keeps the design's output.
    let mut fatal = one_bit_engine(
        "fatal",
        "`timescale 1ps/1ps\nmodule fatal(output reg y, input a);\n    initial begin $display(\"design says hello\"); #(1500) $fatal(1, \"boom\"); end\nendmodule\n",
    );
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    let error = run_with(&mut fatal, &mut analog, 3 * NS).unwrap_err();
    assert_eq!(failure_kind(&error), Some(DigitalFailureKind::Exited));
    let failure = fatal.take_failure().unwrap();
    assert!(
        matches!(
            &failure,
            Error::Exited { stage: Stage::Settle, tick_fs: Some(tick_fs), status: Some(status), .. }
                if tick_fs == &(2 * NS) && !status.success()
        ),
        "{failure}"
    );
    assert!(
        failure.to_string().contains("design says hello"),
        "{failure}"
    );
    assert!(failure.to_string().contains("boom"), "{failure}");
    assert!(fatal.exit_status().is_some_and(|status| !status.success()));

    // A design that never lets its slot end times out, and is stopped.
    let mut hung = one_bit_engine(
        "hung",
        "`timescale 1ps/1ps\nmodule hung(output y, input a);\n    reg clk = 1'b0;\n    assign y = clk;\n    always @(a) clk <= ~clk;\n    always @(clk) clk <= ~clk;\nendmodule\n",
    );
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    let started = Instant::now();
    let error = run_with(&mut hung, &mut analog, 3 * NS).unwrap_err();
    assert_eq!(failure_kind(&error), Some(DigitalFailureKind::Timeout));
    assert!(matches!(
        hung.take_failure(),
        Some(Error::Timeout { stage: Stage::Settle, tick_fs: Some(0), timeout, .. }) if timeout == Duration::from_secs(2)
    ));
    assert!(error.to_string().contains("vvp did not answer within 2s"));
    assert!(started.elapsed() < Duration::from_secs(10));
    assert!(hung.exit_status().is_some(), "the simulator was reaped");
    assert!(analog.applied.iter().all(|&(at_fs, _)| at_fs == 0));

    // An unexpected exit, here by a signal from outside between settles.
    let mut killed = Shown {
        inner: one_bit_engine(
            "killed",
            "`timescale 1ps/1ps\nmodule killed(output reg y, input a);\n    initial y = 1'b0;\nendmodule\n",
        ),
        shown: Vec::new(),
    };
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    let mut coordinator = Coordinator::new(precision(NS));
    let summary = coordinator.run_to(&mut killed, &mut analog, NS).unwrap();
    assert_eq!(summary.final_fs, NS);
    let pid = killed.inner.pid().unwrap();
    let status = Command::new("kill")
        .args(["-KILL", &pid.to_string()])
        .status()
        .unwrap();
    assert!(status.success());
    let error = coordinator
        .run_to(&mut killed, &mut analog, 3 * NS)
        .unwrap_err();
    assert_eq!(failure_kind(&error), Some(DigitalFailureKind::Exited));
    let failure = killed.inner.take_failure().unwrap();
    assert!(
        matches!(&failure, Error::Exited { stage: Stage::Settle, tick_fs: Some(tick_fs), status: Some(status), .. } if *tick_fs == 2 * NS && signalled(*status)),
        "{failure}"
    );
    assert!(killed.inner.exit_status().is_some());
    assert!(analog.applied.iter().all(|&(at_fs, _)| at_fs <= NS));

    // Dropping a live run stops and reaps the simulator at once, and takes
    // the default work directory with it.
    let mut dropped = one_bit_engine(
        "dropped",
        "`timescale 1ps/1ps\nmodule dropped(output reg y, input a);\n    initial y = 1'b0;\nendmodule\n",
    );
    let work_dir = dropped.work_dir().to_path_buf();
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    run_with(&mut dropped, &mut analog, NS).unwrap();
    let pid = dropped.pid().unwrap();
    assert!(pid_exists(pid));
    let started = Instant::now();
    drop(dropped);
    assert!(!pid_exists(pid), "process {pid} outlived the engine");
    assert!(started.elapsed() < Duration::from_secs(5));
    assert!(!work_dir.exists(), "the default work directory was removed");
}

/// Bindings the adapter cannot run are refused before anything is compiled.
#[test]
fn unsupported_bindings_are_refused_before_anything_is_compiled() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let source = source("shapes", SHAPES);
    let outs = |signals: Vec<Signal>| signals;
    type Case = (Vec<Port>, Vec<Signal>, Vec<Signal>, &'static str);
    let cases: Vec<Case> = vec![
        (
            vec![
                port("y", PortDirection::Output, 1),
                port("a", PortDirection::Inout, 1),
            ],
            outs(scalar("y")),
            outs(scalar("a")),
            "inout bit `a` is bound in one table only",
        ),
        (
            vec![port("y", PortDirection::Output, 1)],
            outs(scalar("y")),
            outs(scalar("a")),
            "port `a` of the tables is not in the port list",
        ),
        (
            vec![
                port("y", PortDirection::Output, 2),
                port("a", PortDirection::Input, 1),
            ],
            outs(vec![signal("y", Some(2))]),
            outs(scalar("a")),
            "bit 2 of port `y` is beyond its width 2",
        ),
        (
            vec![
                port("y", PortDirection::Output, 4),
                port("a", PortDirection::Input, 1),
            ],
            outs(scalar("y")),
            outs(scalar("a")),
            "port `y` is 4 bits wide but bound as a scalar",
        ),
        (
            vec![
                port("y", PortDirection::Output, 1),
                port("a", PortDirection::Input, 1),
            ],
            outs(scalar("y")),
            outs(scalar("y")),
            "port `y` is output but sits in the input table",
        ),
        (
            vec![
                port("y", PortDirection::Output, 1),
                port("a", PortDirection::Input, 1),
            ],
            outs(Vec::new()),
            outs(Vec::new()),
            "no bit is bound",
        ),
        (
            vec![
                port("x.y", PortDirection::Output, 1),
                port("a", PortDirection::Input, 1),
            ],
            outs(scalar("x.y")),
            outs(scalar("a")),
            "port `x.y` names instance `x`, the others `dut`",
        ),
    ];
    for (ports, outputs, inputs, expected) in cases {
        let error = IcarusDigital::compile(
            std::slice::from_ref(&source),
            "shapes",
            &ports,
            &outputs,
            &inputs,
            adapter(NS, TIMEOUT),
        )
        .unwrap_err();
        assert!(
            matches!(&error, Error::Unsupported(why) if why.contains(expected)),
            "{error}"
        );
    }
    // More bits than one command carries, on either side.
    let wide = MAX_BOUND_BITS + 1;
    for (outputs, inputs, expected) in [
        (
            slice("y", 0, wide as u32 - 1),
            scalar("a"),
            "output vector holds 16001 bits",
        ),
        (
            scalar("y"),
            slice("a", 0, wide as u32 - 1),
            "input vector holds 16001 bits",
        ),
    ] {
        let error = IcarusDigital::compile(
            std::slice::from_ref(&source),
            "shapes",
            &[
                port("y", PortDirection::Output, wide as u32),
                port("a", PortDirection::Input, wide as u32),
            ],
            &outputs,
            &inputs,
            adapter(NS, TIMEOUT),
        )
        .unwrap_err();
        assert!(
            matches!(&error, Error::Unsupported(why) if why.contains(expected)),
            "{error}"
        );
    }
}

#[test]
fn power_on_and_internal_sampling_edges_see_the_current_batch() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let mut digital = compile(
        &[source(
            "internal",
            "
`timescale 1ns/1ps
module internal(input a, output reg startup, output reg sampled);
    reg clk = 0;
    initial startup = a;
    initial #1 clk = 1;
    always @(posedge clk) sampled <= a;
endmodule
",
        )],
        "internal",
        &[
            port("a", PortDirection::Input, 1),
            port("startup", PortDirection::Output, 1),
            port("sampled", PortDirection::Output, 1),
        ],
        &[signal("startup", None), signal("sampled", None)],
        &scalar("a"),
        adapter(NS, TIMEOUT),
    );
    let mut analog = Levels::new(vec![(NS, vec![Logic::Zero])], vec![Logic::One]);
    Coordinator::new(precision(NS))
        .with_power_on(&[Logic::One])
        .run_to(&mut digital, &mut analog, NS)
        .unwrap();
    assert_eq!(
        analog.applied,
        [
            (0, vec![Logic::One, Logic::X]),
            (NS, vec![Logic::One, Logic::Zero]),
        ]
    );
}

#[test]
fn a_one_femtosecond_pulse_after_a_repeated_startup_settle_is_off_grid() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let mut digital = compile(
        &[source(
            "pulse_fs",
            "
`timescale 1fs/1fs
module pulse_fs(input a, output reg y);
    initial y = 0;
    always @(posedge a) begin #999 y = 1; #1 y = 0; end
endmodule
",
        )],
        "pulse_fs",
        &[
            port("a", PortDirection::Input, 1),
            port("y", PortDirection::Output, 1),
        ],
        &scalar("y"),
        &scalar("a"),
        adapter(1_000, TIMEOUT),
    );
    let mut analog = Levels::new(vec![(1_000, vec![Logic::One])], vec![Logic::Zero]);
    Coordinator::new(precision(1_000))
        .run_to(&mut digital, &mut analog, 3_000)
        .unwrap_err();
    assert!(matches!(
        digital.take_failure(),
        Some(Error::OffGrid {
            tick_fs: 1_999,
            settled_fs: Some(1_000),
            settling_fs: 2_000,
            ..
        })
    ));
    assert_eq!(analog.applied, [(0, vec![Logic::Zero])]);
}

#[test]
fn ascending_vectors_and_explicit_one_bit_selects_follow_hdl_indices() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let mut digital = compile(
        &[source(
            "ranges",
            "
module ranges(input [0:3] a, input b, output [0:3] y, output [0:0] z);
    assign y = {a[0], a[1], a[2], a[3]};
    assign z = b;
endmodule
",
        )],
        "ranges",
        &[
            port("a", PortDirection::Input, 4),
            port("b", PortDirection::Input, 1),
            port("y", PortDirection::Output, 4),
            port("z", PortDirection::Output, 1),
        ],
        &[
            signal("y", Some(0)),
            signal("y", Some(3)),
            signal("z", Some(0)),
        ],
        &[
            signal("a", Some(3)),
            signal("a", Some(0)),
            signal("b", Some(0)),
        ],
        adapter(NS, TIMEOUT),
    );
    digital.drive_inputs(0, &[Logic::Zero, Logic::One, Logic::Z]);
    digital.run_until(0, |_| {});
    assert_eq!(digital.take_failure(), None);
    assert_eq!(digital.outputs(), [Logic::One, Logic::Zero, Logic::Z]);
    digital.drive_inputs(NS, &[Logic::One, Logic::X, Logic::Zero]);
    digital.run_until(NS, |_| {});
    assert_eq!(digital.take_failure(), None);
    assert_eq!(digital.outputs(), [Logic::X, Logic::One, Logic::Zero]);
}

#[test]
fn compile_timeouts_are_typed_and_artifacts_are_isolated() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let parent = unique_dir("iverilog-engine", "shared-parent");
    let build = |text, timeout| {
        IcarusDigital::compile(
            &[source("constant", text)],
            "constant",
            &[port("y", PortDirection::Output, 1)],
            &scalar("y"),
            &[],
            AdapterOptions {
                work_dir: Some(parent.clone()),
                ..adapter(NS, timeout)
            },
        )
    };
    let zero = "module constant(output y); assign y = 1'b0; endmodule";
    let one = "module constant(output y); assign y = 1'b1; endmodule";
    let timeout = Duration::from_micros(1);
    assert!(matches!(build(zero, timeout), Err(Error::Timeout {
        stage: Stage::Compile, tick_fs: None, timeout: elapsed, ..
    }) if elapsed == timeout));
    let mut first = build(zero, TIMEOUT).unwrap();
    let mut second = build(one, TIMEOUT).unwrap();
    assert_ne!(first.work_dir(), second.work_dir());
    for (digital, expected) in [(&mut first, Logic::Zero), (&mut second, Logic::One)] {
        digital.run_until(0, |_| {});
        assert_eq!(digital.take_failure(), None);
        assert_eq!(digital.outputs(), [expected]);
    }
    drop((first, second));
    fs::remove_dir_all(parent).unwrap();
}

#[test]
fn a_rejected_input_batch_reaps_a_live_simulation() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let mut digital = one_bit_engine(
        "echo",
        "module echo(input a, output y); assign y = a; endmodule",
    );
    digital.drive_inputs(0, &[Logic::One]);
    digital.run_until(0, |_| {});
    let pid = digital.pid().unwrap();
    digital.drive_inputs(NS, &[Logic::Zero, Logic::Zero]);
    digital.run_until(NS, |_| {});
    assert!(matches!(
        digital.take_failure(),
        Some(Error::Protocol {
            tick_fs: Some(NS),
            ..
        })
    ));
    assert_eq!(digital.outputs(), [Logic::One]);
    assert!(!pid_exists(pid));
    assert!(digital.exit_status().is_some());
}

#[test]
fn the_final_representable_tick_settles_without_advancing_time() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let mut digital = compile(
        &[source(
            "last",
            "module last(input a, output y); assign y = a; endmodule",
        )],
        "last",
        &[
            port("a", PortDirection::Input, 1),
            port("y", PortDirection::Output, 1),
        ],
        &scalar("y"),
        &scalar("a"),
        adapter(u64::MAX, TIMEOUT),
    );
    let mut analog = Levels::new(vec![(u64::MAX, vec![Logic::One])], vec![Logic::Zero]);
    let summary = Coordinator::new(precision(1))
        .with_power_on(&[Logic::Zero])
        .run_to(&mut digital, &mut analog, u64::MAX)
        .unwrap();
    assert_eq!(summary.final_fs, u64::MAX);
    assert_eq!(
        analog.applied,
        [(0, vec![Logic::Zero]), (u64::MAX, vec![Logic::One])]
    );
    assert_eq!(digital.next_event_fs(), None);
}

fn executable(name: &str, script: &str) -> PathBuf {
    let path = unique_dir("iverilog-engine", name).join("simulator");
    fs::write(&path, script).unwrap();
    fs::set_permissions(&path, fs::Permissions::from_mode(0o700)).unwrap();
    path
}

#[test]
fn each_ready_or_finished_exchange_requires_its_own_final_outputs() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    for response in [
        "printf 'R 0\\n' >&2",
        "printf 'test.v:1: $finish called at 0 (1fs)\\n'",
    ] {
        let simulator = executable(
            "stale-snapshot",
            &format!(
                "#!/bin/sh
read -r command
printf 'O 0 0\\nR 0\\n' >&2
read -r command
{response}
"
            ),
        );
        let mut digital = compile(
            &[source(
                "stub",
                "module stub(output y); assign y = 0; endmodule",
            )],
            "stub",
            &[port("y", PortDirection::Output, 1)],
            &scalar("y"),
            &[],
            AdapterOptions {
                simulator: simulator.into_os_string(),
                ..adapter(NS, TIMEOUT)
            },
        );
        assert_eq!(digital.run_until(0, |_| {}), DigitalStatus::Running);
        assert_eq!(digital.outputs(), [Logic::Zero]);
        assert_eq!(digital.run_until(0, |_| {}), DigitalStatus::Running);
        assert!(matches!(
            digital.take_failure(),
            Some(Error::Protocol {
                tick_fs: Some(0),
                ..
            })
        ));
        assert_eq!(digital.outputs(), [Logic::Zero]);
        assert!(digital.exit_status().is_some());
    }
}

#[test]
fn a_noisy_finish_is_classified_after_stdout_is_drained() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let text = "
`timescale 1ns/1ps
module noisy(input a, output reg y);
    integer i;
    initial begin
        y = 0;
        #1;
        for (i = 0; i < 1200; i = i + 1) $display(\"diagnostic message %0d\", i);
        y = 1;
        $finish;
    end
endmodule
";
    for _ in 0..12 {
        let mut digital = one_bit_engine("noisy", text);
        let mut analog = Levels::new(vec![], vec![Logic::Zero]);
        let summary = run_with(&mut digital, &mut analog, 2 * NS).unwrap();
        assert_eq!(summary.stop_reason, StopReason::DesignFinished);
        assert_eq!(summary.final_fs, NS);
        assert_eq!(analog.applied.last(), Some(&(NS, vec![Logic::One])));
    }
}

#[cfg(target_os = "linux")]
#[test]
fn pipe_backpressure_is_inside_the_settle_deadline() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let simulator = executable(
        "full-pipe",
        r"#!/usr/bin/env python3
import fcntl
import sys
import time
sys.stdin.readline()
fcntl.fcntl(sys.stdin, fcntl.F_SETPIPE_SZ, 4096)
print('O 0 0\nR 0', file=sys.stderr, flush=True)
time.sleep(30)
",
    );
    let width = MAX_BOUND_BITS as u32;
    let mut digital = compile(
        &[source(
            "wide_in",
            &format!(
                "module wide_in(input [{}:0] a, output y); assign y = a[0]; endmodule",
                width - 1
            ),
        )],
        "wide_in",
        &[
            port("a", PortDirection::Input, width),
            port("y", PortDirection::Output, 1),
        ],
        &scalar("y"),
        &slice("a", width - 1, 0),
        AdapterOptions {
            simulator: simulator.into_os_string(),
            ..adapter(NS, Duration::from_secs(3))
        },
    );
    digital.run_until(0, |_| {});
    assert_eq!(digital.take_failure(), None);
    let pid = digital.pid().unwrap();
    digital.drive_inputs(NS, &vec![Logic::One; MAX_BOUND_BITS]);
    let started = Instant::now();
    digital.run_until(NS, |_| {});
    assert!(matches!(
        digital.take_failure(),
        Some(Error::Timeout {
            stage: Stage::Settle,
            tick_fs: Some(NS),
            ..
        })
    ));
    assert!(started.elapsed() < Duration::from_secs(10));
    assert!(!pid_exists(pid));
}

/// Landings off the precision grid exchange nothing, yet a change passed over
/// on the way to one must fail before the landing is committed.
#[test]
fn a_change_before_an_off_precision_landing_fails_before_it_is_committed() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let text = "
`timescale 1fs/1fs
module early(input a, output reg y);
    initial begin y = 0; #500000 y = 1; #100000 y = 0; end
endmodule
";
    // A stop between the polls, after the pulse and inside it.
    for stop_fs in [650 * PS + 1, 550 * PS + 1] {
        let mut digital = one_bit_engine("early", text);
        let mut analog = Levels::new(vec![], vec![Logic::Zero]);
        let error = Coordinator::new(precision(100 * PS))
            .run_to(&mut digital, &mut analog, stop_fs)
            .unwrap_err();
        assert_eq!(failure_kind(&error), Some(DigitalFailureKind::Protocol));
        assert!(matches!(
            digital.take_failure(),
            Some(Error::OffGrid { tick_fs, .. }) if tick_fs == 500 * PS
        ));
        assert_eq!(analog.applied, [(0, vec![Logic::Zero])]);
    }
    // An analog landing on the way to the poll.
    let mut digital = one_bit_engine("early", text);
    let mut analog = Levels::new(vec![(550 * PS + 1, vec![Logic::Zero])], vec![Logic::Zero]);
    Coordinator::new(precision(100 * PS))
        .run_to(&mut digital, &mut analog, NS)
        .unwrap_err();
    assert!(matches!(
        digital.take_failure(),
        Some(Error::OffGrid { tick_fs, .. }) if tick_fs == 500 * PS
    ));
}

/// A source without a `timescale keeps the compiler's default time unit, as
/// it does in an ordinary compilation, not the testbench's femtosecond.
#[test]
fn a_source_without_a_timescale_does_not_inherit_the_testbenchs() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    const SECOND: u64 = 1_000_000_000_000_000;
    let dut = source(
        "untimed",
        "module untimed(output reg y); initial begin y = 0; #1 y = 1; end endmodule",
    );
    let bench = source(
        "untimed_bench",
        "module bench; wire y; untimed dut(y);
         initial begin @(posedge y) $display(\"rose %0d\", $time); end endmodule",
    );
    let image = bench.with_extension("vvp");
    let built = Command::new("iverilog")
        .arg("-o")
        .arg(&image)
        .args([&dut, &bench])
        .status()
        .unwrap();
    assert!(built.success());
    let ran = Command::new("vvp").arg(&image).output().unwrap();
    assert_eq!(String::from_utf8_lossy(&ran.stdout).trim(), "rose 1");

    let mut digital = compile(
        &[dut],
        "untimed",
        &[port("y", PortDirection::Output, 1)],
        &scalar("y"),
        &[],
        adapter(SECOND, TIMEOUT),
    );
    digital.run_until(0, |_| {});
    digital.run_until(SECOND, |_| {});
    assert_eq!(digital.take_failure(), None);
    assert_eq!(digital.outputs(), [Logic::One]);
}

#[test]
fn a_finish_followed_by_more_output_than_is_retained_is_still_a_finish() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let mut digital = one_bit_engine(
        "final_noise",
        "
`timescale 1ns/1ps
module final_noise(input a, output reg y);
    integer i;
    initial begin y = 0; #1 y <= 1; $finish; end
    final for (i = 0; i < 2000; i = i + 1) $display(\"summary line %0d\", i);
endmodule
",
    );
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    let summary = run_with(&mut digital, &mut analog, 2 * NS).unwrap();
    assert_eq!(summary.stop_reason, StopReason::DesignFinished);
    assert_eq!(analog.applied.last(), Some(&(NS, vec![Logic::One])));
}

#[test]
fn delta_cycle_transitions_reach_the_trace_in_order() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    let engine = one_bit_engine(
        "glitch",
        "
`timescale 1ns/1ps
module glitch(input a, output reg y);
    reg b = 0;
    initial y = 0;
    initial begin #1 y = 1; b <= 1; end
    always @(posedge b) y = 0;
endmodule
",
    );
    let mut digital = RecordingDigital::new(engine, &["y"], &["a"]).unwrap();
    let mut analog = Levels::new(vec![], vec![Logic::Zero]);
    Coordinator::new(precision(NS))
        .run_to(&mut digital, &mut analog, NS)
        .unwrap();
    assert_eq!(analog.applied, [(0, vec![Logic::Zero])]);
    let (_, trace) = digital.finish().unwrap();
    let at_landing: Vec<Logic> = trace
        .values()
        .filter(|&(tick_fs, signal, _)| tick_fs == NS && signal == 0)
        .map(|(_, _, value)| value[0])
        .collect();
    assert_eq!(at_landing, [Logic::One, Logic::Zero]);
}

#[test]
fn a_select_of_a_multidimensional_port_is_refused() {
    if required_iverilog(TIMEOUT, None).is_none() {
        return;
    }
    for (direction, text) in [
        (
            PortDirection::Output,
            "module words(output [1:0][1:0] p); assign p = 4'b0011; endmodule",
        ),
        (
            PortDirection::Input,
            "module words(input [1:0][1:0] p, output y); assign y = p[0][0]; endmodule",
        ),
    ] {
        let input = direction == PortDirection::Input;
        let mut ports = vec![port("p", direction, 4)];
        let bits = slice("p", 1, 0);
        let (outputs, inputs) = if input {
            ports.push(port("y", PortDirection::Output, 1));
            (scalar("y"), bits)
        } else {
            (bits, vec![])
        };
        let mut digital = compile(
            &[source("words", text)],
            "words",
            &ports,
            &outputs,
            &inputs,
            adapter(NS, TIMEOUT),
        );
        digital.run_until(0, |_| {});
        assert!(matches!(
            digital.take_failure(),
            Some(Error::Protocol { reply, .. }) if reply.contains("incompatible HDL declaration")
        ));
    }
}
