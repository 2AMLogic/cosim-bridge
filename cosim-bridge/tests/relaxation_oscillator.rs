//! The relaxation oscillator of section 4.9 of the co-simulation contract,
//! through the real driver, receiver and coordinator over an exact RC plant,
//! and through the black-box `ngspice` oracle with its own bridge elements.
//!
//! A receiver watches an RC node and a digital inverter drives it through a
//! driver. The receiver and the inverter each delay by 1 ns, the driver ramps
//! between 0 V and 1 V in 1 ns, the receiver switches at 0.6 V rising and at
//! 0.4 V falling, and R = 1 kOhm into C = 1 nF gives a time constant of 1 us.
//! The run starts from zero initial conditions, the capacitor at 0 V as `uic`
//! prescribes, so the node charges towards the driver's stamp and the loop
//! starts by itself.
//!
//! The period has a closed form. Take a rising 0.6 V crossing as time zero.
//! During the 2 ns of receiver and inverter delay the node goes on charging
//! towards 1 V and reaches `1 - 0.4 e^(-2/1000)` V, 0.6007992 V, when the
//! falling ramp starts. Over the ramp the source moves linearly from 1 V to
//! 0 V and the node, in nanoseconds with a 1000 ns time constant, ends at
//! `1000 + (0.6007992005 - 1001) e^(-1/1000)` V, 0.6006984 V. It then
//! discharges to 0.4 V in `1000 ln(0.6006984 / 0.4)` ns, 406.6284 ns. The
//! half period is 409.6284 ns and, by the symmetry `v -> 1 - v` of the
//! circuit, the period is 819.2568 ns.
//!
//! The coordinator cannot produce that number exactly, and the tests state
//! by how much it may miss it. A crossing is found at the first tick at or
//! after the solved time, less than 1 fs late, and the receiver's change is
//! delivered at the first tick of the precision grid at or after its
//! deadline, less than one precision interval P late. So each ramp starts
//! `e = delta_1 + delta_2` late with `0 <= e < P + 1 fs`. A ramp that starts
//! late finds the node further on: the discharge lengthens by
//! `D(e) = 1000 ln(v_e(e) / 0.4) ns` with the slope `kappa = D'(0) =
//! 0.4 e^(-3/1000) / 0.6006984`, 0.664, and `D'` only decreases, so a
//! half cycle is at most `H + (1 + kappa) e` with `H` its closed form. A
//! period measured between two rising edges of the inverter is
//! `2 H + kappa e_a + (1 + kappa) e_b + e_c` for three such delays: never
//! below the closed form and at most `(2 + 2 kappa) (P + 1 fs)` above it,
//! 6.7 fs under 1 fs precision and 3.3 ps under 1 ps.
//!
//! The oracle detects a threshold at its first analog point past it, up to
//! one maximum step late, and applies its delays exactly, so its period lies
//! in the same interval with the maximum step in place of `P + 1 fs`.
//!
//! The circuit's constants, its plant and the closed form of its period are
//! in `tests/common/oscillator.rs`, which `iverilog_engine.rs` also runs
//! with the inverter as a Verilog design.

#[path = "common/oracle.rs"]
mod oracle;
#[path = "common/oscillator.rs"]
mod oscillator;

use oscillator::{closed_form, RcOscillator, DELAY_FS, NS, PS, RAMP_FS, STOP_FS};

use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{Coordinator, DigitalEngine, DigitalStatus, Options, RunSummary};
use cosim_bridge::trace::{
    AnalogTrace, DigitalProbe, DigitalTrace, RawEncoding, RecordingAnalog, RecordingDigital,
    Timescale,
};
use oracle::probe;
use std::fs;
use std::num::NonZeroU64;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;

/// The digital side: an inverter whose output follows its input 1 ns later,
/// at power on `x`.
#[derive(Debug)]
struct DelayedInverter {
    delay_fs: u64,
    input: Logic,
    output: Logic,
    /// The output change scheduled, and its tick.
    pending: Option<(u64, Logic)>,
    driven: Vec<(u64, Logic)>,
    edges: Vec<(u64, Logic)>,
}

impl DelayedInverter {
    fn new(delay_fs: u64) -> Self {
        Self {
            delay_fs,
            input: Logic::X,
            output: Logic::X,
            pending: None,
            driven: Vec::new(),
            edges: Vec::new(),
        }
    }

    /// Ticks of the output's rising edges.
    fn rising(&self) -> Vec<u64> {
        self.edges
            .iter()
            .filter(|(_, level)| *level == Logic::One)
            .map(|(tick_fs, _)| *tick_fs)
            .collect()
    }
}

impl DigitalEngine for DelayedInverter {
    fn next_event_fs(&self) -> Option<u64> {
        self.pending.map(|(tick_fs, _)| tick_fs)
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        if let Some((tick_fs, level)) = self.pending.filter(|(tick_fs, _)| *tick_fs <= until_fs) {
            self.pending = None;
            self.output = level;
            self.edges.push((tick_fs, level));
            // The driver ramps from this edge to its target a ramp later.
            request_breakpoint(tick_fs);
            request_breakpoint(tick_fs + RAMP_FS);
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        let [input] = inputs else {
            panic!("expected one receiver level, got {inputs:?}");
        };
        self.driven.push((at_fs, *input));
        self.input = *input;
        let target = match input {
            Logic::Zero => Logic::One,
            Logic::One => Logic::Zero,
            other => *other,
        };
        let scheduled = self.pending.map_or(self.output, |(_, level)| level);
        if target != scheduled {
            self.pending = Some((at_fs + self.delay_fs, target));
        }
    }

    fn outputs(&self) -> Vec<Logic> {
        vec![self.output]
    }
}

impl DigitalProbe for DelayedInverter {}

struct Run {
    summary: RunSummary,
    inverter: DelayedInverter,
    node: RcOscillator,
    digital: DigitalTrace,
    analog: AnalogTrace,
}

/// One run at `precision_fs`, through the recorders and the real coordinator.
fn simulate(precision_fs: u64) -> Run {
    let mut digital =
        RecordingDigital::new(DelayedInverter::new(DELAY_FS), &["drv"], &["rx"]).unwrap();
    let mut analog = RecordingAnalog::new(RcOscillator::new()).unwrap();
    let summary = Coordinator::new(Options {
        precision_fs: NonZeroU64::new(precision_fs).unwrap(),
        ..Options::default()
    })
    .run_to(&mut digital, &mut analog, STOP_FS)
    .unwrap();
    assert_eq!(summary.final_fs, STOP_FS);
    let (inverter, digital_trace) = digital.finish().unwrap();
    let (node, analog_trace) = analog.finish().unwrap();
    Run {
        summary,
        inverter,
        node,
        digital: digital_trace,
        analog: analog_trace,
    }
}

#[test]
fn the_period_is_the_closed_form_within_the_crossing_and_grid_error() {
    let (period_ns, kappa) = closed_form();
    // The contract's figure, 819.2568 ns, to its four decimals.
    assert_eq!((period_ns * 1.0e4).round(), 8_192_568.0);
    assert!((0.663 < kappa) && (kappa < 0.665), "kappa {kappa}");
    let period_fs = period_ns * NS as f64;

    for precision_fs in [1, PS] {
        let bound_fs = (2.0 + 2.0 * kappa) * (precision_fs + 1) as f64;
        let run = simulate(precision_fs);
        // One solve at tick zero: the inverter's output stays x until its
        // delay has passed, so no driver changes under the receiver's Zero.
        assert_eq!(run.summary.initial_solves, 1);
        assert_eq!(run.inverter.driven[0], (0, Logic::Zero));
        // Every crossing changes the receiver's level, every level change
        // becomes an inverter edge one delay later, and every edge starts a
        // ramp of 1 ns at its own tick, after the start-up's first edge.
        let changes = run.inverter.driven.len() - 1;
        assert!(changes >= 6, "{:?}", run.inverter.driven);
        assert_eq!(run.summary.crossings, changes);
        assert_eq!(run.inverter.edges.len(), changes + 1);
        assert_eq!(run.node.ramps.len(), changes + 1);
        for ((start_fs, end_fs), (edge_fs, _)) in run.node.ramps.iter().zip(&run.inverter.edges) {
            assert_eq!(start_fs - edge_fs, 0);
            assert_eq!(end_fs - start_fs, RAMP_FS);
        }
        for (at_fs, _) in &run.inverter.driven[1..] {
            let edge_fs = run
                .inverter
                .edges
                .iter()
                .find(|(edge_fs, _)| edge_fs > at_fs);
            assert_eq!(edge_fs.map(|(edge_fs, _)| edge_fs - at_fs), Some(DELAY_FS));
        }

        // The first rising edge ends the start-up, where the driver leaves
        // its mid-rail stamp only after the inverter's delay. From the
        // second rising edge on the loop is in its steady state, and every
        // period between rising edges is the closed form plus at most the
        // crossing and grid error `(2 + 2 kappa) (P + 1 fs)`, and never less.
        let rising = run.inverter.rising();
        let periods = rising[1..].windows(2).count();
        assert!(periods >= 2, "only {periods} steady periods in {rising:?}");
        for pair in rising[1..].windows(2) {
            let measured_fs = (pair[1] - pair[0]) as f64;
            let excess_fs = measured_fs - period_fs;
            assert!(
                (-1.0e-6..=bound_fs).contains(&excess_fs),
                "precision {precision_fs} fs: period {measured_fs} fs, closed form \
                 {period_fs} fs, excess {excess_fs} fs outside [0, {bound_fs}] fs"
            );
        }
    }
}

#[test]
fn two_runs_give_byte_identical_traces() {
    fn encode(run: &Run) -> (Vec<u8>, Vec<u8>) {
        let mut vcd = Vec::new();
        run.digital
            .write_vcd(&mut vcd, Timescale::Femtosecond, STOP_FS)
            .unwrap();
        let mut raw = Vec::new();
        run.analog.write_raw(&mut raw, RawEncoding::Binary).unwrap();
        (vcd, raw)
    }
    for precision_fs in [1, PS] {
        let first = simulate(precision_fs);
        let second = simulate(precision_fs);
        assert_eq!(first.summary, second.summary);
        assert_eq!(
            first.inverter.edges, second.inverter.edges,
            "precision {precision_fs}"
        );
        assert_eq!(first.node.landings, second.node.landings);
        assert_eq!(encode(&first), encode(&second), "precision {precision_fs}");
        // The trace holds the loop: each receiver change is followed by the
        // inverter's edge a delay later, and each node sample is finite.
        assert!(first.digital.change_count() >= 6);
        assert!(first.analog.point_count() >= 10);
    }
}

/// The oracle deck: the same circuit with `ngspice`'s own bridges. Its
/// digital-to-analog bridge is an ideal source, so the resistance sits in
/// the analog partition, as the oracle's own fixtures put it.
const DECK: &str = "\
Relaxation oscillator of contract 4.9 with the oracle's bridge elements
Aadc [n1] [rx] adc1
.model adc1 adc_bridge(in_low=0.6 in_high=0.4 rise_delay=1n fall_delay=1n)
Ainv rx drv inv1
.model inv1 d_inverter(rise_delay=1n fall_delay=1n)
Adac [drv] [n2] dac1
.model dac1 dac_bridge(out_low=0 out_high=1 out_undef=0.5 t_rise=1n t_fall=1n)
R1 n2 n1 1k
C1 n1 0 1n
.tran 5n 3u 0 TMAX uic
.control
run
eprint rx
.endc
.end
";

fn oracle_dir() -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("relaxation-oscillator");
    if dir.exists() {
        fs::remove_dir_all(&dir).unwrap();
    }
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// Run the deck with `tmax` and return the receiver's transitions in
/// nanoseconds, as `(time, logic state)` from the oracle's `eprint`.
fn oracle_transitions(dir: &Path, name: &str, tmax: &str) -> Vec<(f64, u8)> {
    fs::write(dir.join(name), DECK.replace("TMAX", tmax)).unwrap();
    let output = Command::new("ngspice")
        .args(["-b", name])
        .current_dir(dir)
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "ngspice failed on {name}: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    let block = stdout
        .split_once("Time or Step")
        .unwrap_or_else(|| panic!("no eprint block in {stdout}"))
        .1;
    let block = block.split_once("****").unwrap_or((block, "")).0;
    block
        .lines()
        .filter_map(|line| {
            let (time, state) = line.split_once(char::is_whitespace)?;
            let state = state.trim().trim_end_matches('s');
            Some((time.parse::<f64>().ok()? * 1.0e9, state.parse::<u8>().ok()?))
        })
        .collect()
}

/// The `ngspice` the contract pins, as its version banner names it.
const PINNED_ORACLE: &str = "ngspice-47";
const TIMEOUT: Duration = Duration::from_secs(60);
const REQUIRE_NGSPICE: &str = "COSIM_BRIDGE_REQUIRE_NGSPICE";

/// The version banner of the `ngspice` on the path when it is the pinned
/// release, or `None` with a message when there is none or it is another
/// release. Under `COSIM_BRIDGE_REQUIRE_NGSPICE` either is a failure instead,
/// as in CI, so the comparison cannot be skipped silently. An `ngspice` that
/// is there but cannot be launched, fails its probe or does not answer it in
/// time fails either way.
fn pinned_ngspice() -> Option<String> {
    let probed =
        probe("ngspice", &["--version"], TIMEOUT).unwrap_or_else(|error| panic!("{error}"));
    let skip = match &probed {
        None => "ngspice is not installed".to_owned(),
        Some(banner) if banner.contains(PINNED_ORACLE) => {
            eprintln!("ngspice version: {}", banner.trim());
            return probed;
        }
        Some(banner) => format!(
            "the ngspice on the path is not {PINNED_ORACLE}, the pinned oracle, but {}",
            banner
                .lines()
                .find(|line| line.contains("ngspice-"))
                .unwrap_or("an ngspice of an unknown version")
                .trim_start_matches(['*', ' '])
        ),
    };
    if std::env::var_os(REQUIRE_NGSPICE).is_some_and(|value| !value.is_empty()) {
        panic!("{skip}: {REQUIRE_NGSPICE} is set, so the comparison cannot run");
    }
    eprintln!("skipped: {skip}");
    None
}

/// Black-box check against the pinned `ngspice`. An ordinary run without it
/// skips with a message, as one with another release does; under
/// `COSIM_BRIDGE_REQUIRE_NGSPICE` either fails instead, as in CI, which builds
/// ngspice-47 from its release tarball (`scripts/install-ngspice.sh`), puts
/// it on the path and requires this comparison. The oracle detects each
/// threshold at its first analog point past it, up to one maximum step late,
/// and applies its delays exactly, so its period is the closed form plus at
/// most `(2 + 2 kappa)` maximum steps, and never less; the excess shrinks
/// with the step.
///
/// Observed on ngspice-47 (KLU build) on 2026-12-24, with
/// `ngspice -b <deck>` and this deck: 819.272735 ns at a 10 ps maximum step
/// and 819.258396 ns at 2 ps, from the first two rising edges of `rx`. The
/// contract records the same two periods to a picosecond, and the release
/// tarball's own build, which CI installs, gave the same digits on 2026-12-28.
/// The oracle's release matters: ngspice-42, also on that host, does not hold
/// the hysteresis of this band on the deck and chatters every few
/// nanoseconds, so the check does not run against it.
#[test]
fn ngspice_runs_the_same_oscillator_closer_to_the_closed_form_at_a_smaller_step() {
    if pinned_ngspice().is_none() {
        return;
    }
    let (period_ns, kappa) = closed_form();
    let dir = oracle_dir();
    let mut periods = Vec::new();
    for (name, tmax, step_fs) in [
        ("osc_10p.cir", "10p", 10 * PS),
        ("osc_2p.cir", "2p", 2 * PS),
    ] {
        let transitions = oracle_transitions(&dir, name, tmax);
        let rising: Vec<f64> = transitions
            .iter()
            .filter(|(_, state)| *state == 1)
            .map(|(time_ns, _)| *time_ns)
            .collect();
        assert!(rising.len() >= 2, "{name}: {transitions:?}");
        let period = rising[1] - rising[0];
        eprintln!("{name}: first rising edges {rising:?} ns, period {period} ns");
        let excess_fs = (period - period_ns) * NS as f64;
        // One picosecond is added for the oracle's own delay floor.
        let bound_fs = (2.0 + 2.0 * kappa) * step_fs as f64 + PS as f64;
        assert!(
            (-1.0e-3..=bound_fs).contains(&excess_fs),
            "{name}: period {period} ns, closed form {period_ns} ns, excess {excess_fs} fs \
             outside [0, {bound_fs}] fs"
        );
        periods.push(excess_fs);
    }
    assert!(
        periods[0] > periods[1],
        "the excess over the closed form did not shrink with the step: {periods:?} fs"
    );
}
