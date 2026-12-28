//! The `ngspice` child as the live analog engine of the coordinator, run
//! as an external process over pipes ([`cosim_bridge::ngspice`]).
//!
//! # The circuits
//!
//! The three switched-RC fixtures of `common/mod.rs` (PWM filter,
//! relaxation feedback and SAR converter), the section 4.9 relaxation
//! oscillator of `relaxation_oscillator.rs` and a transistor-level CMOS
//! inverter, each as a netlist the child solves live. The switched-RC
//! decks are a resistance of 1 kOhm into the fixture's capacitance, its
//! initial capacitor voltage prescribed by `.ic` and solved as the
//! operating point the engine's initialisation orders; the drive is an
//! ideal source the engine steps at the committed ticks; the comparator a
//! hysteresis watch on the capacitor node. The digital side is the
//! fixtures' own controller or a delayed buffer, Rust stand-ins for the
//! event-driven kernel of plan item 4. The engine lands every crossing at
//! its tick, dated by interpolation between the child's points and reached
//! by replaying the child to the interval start and stopping it there
//! (`cosim_bridge::ngspice` module docs).
//!
//! # The comparison
//!
//! Each switched-RC run is compared with the closed form the Rust plant
//! solves exactly (`Fixture::run`): the capacitor voltage at every commit
//! tick, the direction and time of every crossing after the initial state,
//! and the initial level. The child's solution is the trapezoidal rule at
//! a step no larger than [`MAX_STEP_FS`], so at a point `T` into a run of
//! swing `|Vs - v|` it is off by at most `|Vs - v| (T / tau) (tmax /
//! tau)^2 / 12` (`ngspice.rs`): 1.3e-7 V for the relaxation fixture over
//! its 45 ns and 6.7e-6 V for the SAR converter over its 160 ns, at a time
//! constant of 14.4 ns. The voltage tolerance is [`VOLTAGE_TOLERANCE_V`],
//! 1e-5 V, above the larger bound.
//!
//! A crossing the engine dates carries the solver's voltage error over the
//! slope at its threshold and the error of the interpolation between two
//! points `h` apart, `h^2 / (8 tau)`, under 1 fs here. The shallowest slope
//! at a threshold is 0.25 V / 14.4 ns on the way down to 0.75 V, where
//! 3.2e-8 V is 2 fs; the time tolerance is [`TIME_TOLERANCE_FS`], 1 ps, as
//! `ngspice.rs` allows its oracle. That is numerical agreement between two
//! solutions of the circuit, kept apart from the scheduler's requirement,
//! which is exact and checked as such: every crossing the engine reports
//! lies at the tick the engine stopped at, and the feedback is applied
//! there, as the coordinator's own checks enforce.
//!
//! # Without the child
//!
//! An ordinary run without `ngspice` on the path skips. With
//! `COSIM_BRIDGE_REQUIRE_NGSPICE` set, it fails instead, as CI does.

// Only the probe is used here, not the batch helpers the other oracle
// targets share it with.
#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;

mod common;

use common::{Fixture, Run};
use cosim_bridge::connect::Logic;
use cosim_bridge::ngspice::{Comparator, Drive, Error, NgspiceEngine, Options, Sample, Statistics};
use cosim_bridge::scheduler::{
    AnalogEngine, Coordinator, DigitalEngine, DigitalStatus, Options as CoordinatorOptions,
};
use cosim_bridge::trace::{
    AnalogProbe, BundleOptions, DigitalProbe, RawEncoding, RecordingAnalog, RecordingDigital,
    Timescale,
};
use oracle::probe;
use std::collections::BTreeMap;
use std::fs;
use std::path::Path;
use std::process::Command;
use std::time::Duration;

const FS_PER_SECOND: f64 = 1.0e15;
const RESISTANCE_OHM: f64 = 1.0e3;
/// The child's largest step in the switched-RC runs, 5 ps, about a 2900th
/// of each fixture's time constant: the largest step at which the child
/// still stops within one femtosecond, the precision the coordinator runs
/// at, so that an interval of one tick is never refused.
const MAX_STEP_FS: u64 = 5_000;
const VOLTAGE_TOLERANCE_V: f64 = 1.0e-5;
const TIME_TOLERANCE_FS: f64 = 1_000.0;
const TIMEOUT: Duration = Duration::from_secs(30);
const REQUIRE_NGSPICE: &str = "COSIM_BRIDGE_REQUIRE_NGSPICE";
const PINNED_ORACLE: &str = "ngspice-47";

fn capacitance_f(tau_fs: f64) -> f64 {
    tau_fs / FS_PER_SECOND / RESISTANCE_OHM
}

/// A switched-RC fixture as a netlist: the drive source, the resistance
/// and capacitance, and the initial capacitor voltage as `.ic`.
fn deck(initial_v: f64, capacitance_f: f64) -> String {
    format!(
        "Switched RC fixture, live\n\
         Vdrive in 0 0\n\
         R1 in nc {RESISTANCE_OHM}\n\
         C1 nc 0 {capacitance_f:.17e}\n\
         .ic v(nc) = {initial_v}"
    )
}

fn comparator(node: &str, low: f64, high: f64) -> Comparator {
    Comparator {
        node: node.to_owned(),
        low,
        high,
    }
}

fn drive(unknown_voltage: f64) -> Drive {
    Drive {
        source: "Vdrive".to_owned(),
        volts_per_count: 1.0,
        unknown_voltage,
    }
}

fn options(stop_fs: u64) -> Options {
    Options {
        max_step_fs: MAX_STEP_FS,
        stop_fs,
        timeout: TIMEOUT,
    }
}

/// The live run of `fixture`: the controller over the child, through the
/// real coordinator, compared with the closed form the Rust plant solves.
fn live(fixture: &Fixture) -> Statistics {
    let reference: Run = fixture.run(0);
    let plant = &reference.plant;
    let engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(plant.initial_voltage(), capacitance_f(plant.tau_fs)),
        drive(0.5),
        vec![comparator("nc", plant.low, plant.high)],
        &["nc".to_owned()],
        options(fixture.stop_fs),
    )
    .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    let mut analog = RecordingAnalog::new(engine).unwrap();
    let mut controller = common::Controller::new(fixture.control, fixture.clock_fs, 0);
    let summary = Coordinator::new(CoordinatorOptions::default())
        .run_to(&mut controller, &mut analog, fixture.stop_fs)
        .unwrap_or_else(|error| panic!("the live run failed: {error}"));
    let (engine, trace) = analog.finish().unwrap();
    let statistics = engine.statistics();
    assert_eq!(summary.final_fs, fixture.stop_fs);
    assert_eq!(
        statistics.replay_mismatches, 0,
        "the child is not deterministic"
    );
    let status = engine.shutdown(Duration::from_secs(5)).unwrap();
    assert!(status.success(), "the child left with {status}");

    let volts: BTreeMap<u64, f64> = trace
        .points()
        .map(|(tick_fs, values)| (tick_fs, values[0]))
        .collect();
    let mut problems = Vec::new();
    let mut max_voltage_error_v: f64 = 0.0;
    for &(tick_fs, expected) in &plant.samples {
        match volts.get(&tick_fs) {
            None => problems.push(format!("the child showed no point at {tick_fs} fs")),
            Some(&measured) => {
                let error_v = (measured - expected).abs();
                max_voltage_error_v = max_voltage_error_v.max(error_v);
                if error_v > VOLTAGE_TOLERANCE_V {
                    problems.push(format!(
                        "at {tick_fs} fs the child's capacitor voltage is {measured:e} V, the \
                         closed form's {expected:e} V: {error_v:e} V apart, over \
                         {VOLTAGE_TOLERANCE_V:e} V"
                    ));
                }
            }
        }
    }
    let crossings = &controller.inputs;
    let expected = &reference.controller.inputs;
    let mut max_time_error_fs: f64 = 0.0;
    if crossings.len() != expected.len() {
        problems.push(format!(
            "the child's comparator changes {} times, the closed form's {}",
            crossings.len(),
            expected.len()
        ));
    }
    for (&(tick_fs, above), &(expected_fs, expected_above)) in crossings.iter().zip(expected) {
        if above != expected_above {
            problems.push(format!(
                "the child's comparator goes {} at {tick_fs} fs, the closed form's {}",
                if above { "up" } else { "down" },
                if expected_above { "up" } else { "down" }
            ));
        }
        let error_fs = (tick_fs as f64 - expected_fs as f64).abs();
        max_time_error_fs = max_time_error_fs.max(error_fs);
        if error_fs > TIME_TOLERANCE_FS {
            problems.push(format!(
                "the child's comparator changes at {tick_fs} fs, the closed form's at \
                 {expected_fs} fs: {error_fs} fs apart, over {TIME_TOLERANCE_FS:e} fs"
            ));
        }
    }
    eprintln!(
        "live: {} commit ticks within {:.1e} V, {} comparator changes within {:.3} fs; \
         {} replays, {} mismatching",
        plant.samples.len(),
        max_voltage_error_v,
        crossings.len(),
        max_time_error_fs,
        statistics.replays,
        statistics.replay_mismatches
    );
    assert!(problems.is_empty(), "{}", problems.join("\n"));
    statistics
}

/// The last sample the engine has not reported yet.
fn last_sample(engine: &mut NgspiceEngine) -> Sample {
    let mut last = None;
    AnalogProbe::drain_samples(engine, |tick_fs, volts| {
        last = Some(Sample {
            tick_fs,
            volts: volts.to_vec(),
        })
    });
    last.expect("a sample at the landing")
}

fn pinned_ngspice() -> bool {
    let probed =
        probe("ngspice", &["--version"], TIMEOUT).unwrap_or_else(|error| panic!("{error}"));
    let skip = match &probed {
        None => "ngspice is not installed".to_owned(),
        Some(banner) if banner.contains(PINNED_ORACLE) => {
            eprintln!("ngspice version: {}", banner.trim());
            return true;
        }
        Some(banner) => format!(
            "the ngspice on the path is not {PINNED_ORACLE}, the pinned release, but {}",
            banner
                .lines()
                .find(|line| line.contains("ngspice-"))
                .unwrap_or("an ngspice of an unknown version")
                .trim_start_matches(['*', ' '])
        ),
    };
    if std::env::var_os(REQUIRE_NGSPICE).is_some_and(|value| !value.is_empty()) {
        panic!("{skip}: {REQUIRE_NGSPICE} is set, so the live engine cannot run");
    }
    eprintln!("skipped: {skip}");
    false
}

#[test]
fn pwm_filter_runs_live_in_ngspice() {
    if !pinned_ngspice() {
        return;
    }
    let statistics = live(&Fixture::pwm());
    assert_eq!(statistics.replays, 0, "the PWM filter has no crossings");
}

#[test]
fn relaxation_feedback_runs_live_in_ngspice() {
    if !pinned_ngspice() {
        return;
    }
    let statistics = live(&Fixture::relaxation());
    assert!(statistics.replays >= 3, "{statistics:?}");
}

#[test]
fn sar_trials_run_live_in_ngspice() {
    if !pinned_ngspice() {
        return;
    }
    let statistics = live(&Fixture::sar());
    assert!(statistics.replays >= 3, "{statistics:?}");
}

/// The issue's feasibility probe, through the engine, at two maximum steps:
/// a requested time pause, a source update and resume, and a threshold
/// crossing that interrupts a proposed advance, each against its closed
/// form. The landing is the tick the crossing rounds up to, and the child's
/// solution stands there when the feedback is applied.
#[test]
fn pipe_mode_landings_against_the_closed_form() {
    if !pinned_ngspice() {
        return;
    }
    let tau_fs: f64 = 1_000_000.0;
    for max_step_fs in [10_000u64, 1_000] {
        let options = Options {
            max_step_fs,
            ..options(5_000_000)
        };
        // A pause at 1.003 ns, the source stepping to 1 V there, and a
        // resume to 2.007 ns: v = 1 - exp(-1.004 ns / 1 ns).
        let mut engine = NgspiceEngine::spawn(
            "ngspice",
            &deck(0.0, 1.0e-12),
            drive(0.5),
            vec![],
            &["nc".to_owned()],
            options,
        )
        .unwrap_or_else(|error| panic!("{error}"));
        engine.try_initialize(&[Logic::Zero]).unwrap();
        let step = engine.try_advance(0, 1_003_000).unwrap();
        assert_eq!((step.reached_fs, step.crossings.len()), (1_003_000, 0));
        let paused = last_sample(&mut engine);
        assert_eq!(paused.volts[0], 0.0, "the capacitor is empty at the pause");
        engine.try_apply_outputs(1_003_000, &[Logic::One]).unwrap();
        let step = engine.try_advance(1_003_000, 2_007_000).unwrap();
        assert_eq!(step.reached_fs, 2_007_000);
        let resumed = last_sample(&mut engine);
        let closed_form_resumed_v = 1.0 - (-(2_007_000.0 - 1_003_000.0) / tau_fs).exp();
        assert_eq!(engine.statistics().replays, 0);
        engine.shutdown(Duration::from_secs(5)).unwrap();

        // A crossing at 1.003 ns + 1 ns ln 2 that interrupts a proposal to
        // 3 ns: the child lands at the tick that rounds up to, where
        // v = 1 - exp(-(t - 1.003 ns) / 1 ns).
        let mut engine = NgspiceEngine::spawn(
            "ngspice",
            &deck(0.0, 1.0e-12),
            drive(0.5),
            vec![comparator("nc", 0.0, 0.5)],
            &["nc".to_owned()],
            options,
        )
        .unwrap_or_else(|error| panic!("{error}"));
        engine.try_initialize(&[Logic::Zero]).unwrap();
        engine.try_advance(0, 1_003_000).unwrap();
        engine.try_apply_outputs(1_003_000, &[Logic::One]).unwrap();
        let crossing_fs = 1_003_000.0 + tau_fs * std::f64::consts::LN_2;
        // The child's own solution crosses 0.5 V within the solver's error
        // over the slope there, `|Vs - v| (T / tau) (tmax / tau)^2 / 12`
        // over 0.5 V / ns, and the interpolation between two points, under
        // 1 fs: 6 fs at a 10 ps step and well under 1 fs at 1 ps.
        let dating_fs = 0.69 * (max_step_fs as f64 / tau_fs).powi(2) / 12.0 * tau_fs / 0.5 + 1.0;
        let step = engine.try_advance(1_003_000, 3_000_000).unwrap();
        let landing_fs = step.reached_fs;
        assert!(
            (landing_fs as f64 - crossing_fs).abs() <= dating_fs,
            "the landing {landing_fs} fs is more than {dating_fs} fs from the closed form's \
             {crossing_fs:.3} fs"
        );
        assert_eq!(step.crossings.len(), 1);
        assert_eq!(
            step.crossings[0].tick_fs, landing_fs,
            "the landing is its own tick"
        );
        assert_eq!(engine.comparator_levels(), vec![Logic::One]);
        let landed = last_sample(&mut engine);
        assert_eq!(
            engine.statistics().replays,
            1,
            "the proposal passed the crossing"
        );
        let closed_form_v = 1.0 - (-(landing_fs as f64 - 1_003_000.0) / tau_fs).exp();
        // The feedback takes effect at the landing: the source returns to
        // 0 V there, and a further advance decays from the landed voltage.
        engine
            .try_apply_outputs(landing_fs, &[Logic::Zero])
            .unwrap();
        let after_fs = landing_fs + 1_000_000;
        let step = engine.try_advance(landing_fs, after_fs).unwrap();
        assert_eq!(step.reached_fs, after_fs);
        let after = last_sample(&mut engine);
        let closed_form_after = landed.volts[0] * (-1_000_000.0 / tau_fs).exp();
        eprintln!(
            "max step {max_step_fs} fs: paused at {} fs ({} V); resumed to {} fs at {:.12} V, \
             closed form {closed_form_v:.12} V, {:+.3e} V; crossing {crossing_fs:.3} fs landed at \
             {} fs, {:.12} V against {closed_form_v:.12} V, {:+.3e} V; {:+.3e} V {} fs after the \
             landing, against the decay from the landed voltage",
            paused.tick_fs,
            paused.volts[0],
            resumed.tick_fs,
            resumed.volts[0],
            resumed.volts[0] - closed_form_resumed_v,
            landed.tick_fs,
            landed.volts[0],
            landed.volts[0] - closed_form_v,
            after.volts[0] - closed_form_after,
            after_fs - landing_fs
        );
        assert!(
            (after.volts[0] - closed_form_after).abs() < 1.0e-5,
            "the decay from the landed voltage is {after:?}"
        );
        engine.shutdown(Duration::from_secs(5)).unwrap();
    }
}

/// Two stamps at tick zero, then a crossing the proposal passes: the replay
/// re-enacts both, so the landing has the second stamp's solution and not
/// that of the source the child's run started from.
#[test]
fn a_replay_re_enacts_every_stamp_of_tick_zero() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(0.0, 1.0e-12),
        drive(0.5),
        vec![comparator("nc", 0.0, 0.5)],
        &["nc".to_owned()],
        options(5_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    engine.try_apply_outputs(0, &[Logic::One]).unwrap();
    let step = engine.try_advance(0, 3_000_000).unwrap();
    assert_eq!(step.crossings.len(), 1);
    assert_eq!(engine.statistics().replays, 1);
    assert_eq!(engine.statistics().replay_mismatches, 0);
    let crossing_fs = tau_ln_ratio(0.5);
    assert!(
        (step.reached_fs as f64 - crossing_fs).abs() <= TIME_TOLERANCE_FS,
        "landed at {} fs, the closed form crosses at {crossing_fs:.3} fs",
        step.reached_fs
    );
    let landed = last_sample(&mut engine);
    assert!(
        (landed.volts[0] - 0.5).abs() <= VOLTAGE_TOLERANCE_V,
        "{landed:?}"
    );
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

/// Two comparators on one node that round to the same landing: both are
/// reported at that tick, and the digital side sees both levels there.
#[test]
fn comparators_crossing_together_land_together() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(0.0, 1.0e-12),
        drive(0.5),
        vec![comparator("nc", 0.0, 0.5), comparator("nc", 0.0, 0.5005)],
        &["nc".to_owned()],
        options(5_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    assert_eq!(engine.comparator_levels(), vec![Logic::Zero, Logic::Zero]);
    engine.try_advance(0, 1_003_000).unwrap();
    engine.try_apply_outputs(1_003_000, &[Logic::One]).unwrap();
    // The second threshold lies 0.5005 / 0.5 of a time constant later, about
    // 1 fs; both crossings round up to the same tick or to neighbouring
    // ones, and the engine reports every comparator that lands on its tick.
    let step = engine.try_advance(1_003_000, 3_000_000).unwrap();
    let second_fs = 1_003_000.0 + tau_ln_ratio(0.5005);
    let first_fs = 1_003_000.0 + tau_ln_ratio(0.5);
    eprintln!(
        "comparators at 0.5 V and 0.5005 V cross at {first_fs:.3} fs and {second_fs:.3} fs; the \
         landing at {} fs reports {:?}",
        step.reached_fs, step.crossings
    );
    if first_fs.ceil() == second_fs.ceil() {
        assert_eq!(step.crossings.len(), 2, "both comparators land together");
        assert_eq!(engine.comparator_levels(), vec![Logic::One, Logic::One]);
    } else {
        assert_eq!(step.crossings.len(), 1);
        assert_eq!(engine.comparator_levels(), vec![Logic::One, Logic::Zero]);
        let step = engine.try_advance(step.reached_fs, 3_000_000).unwrap();
        assert_eq!(step.crossings.len(), 1);
        assert_eq!(step.crossings[0].comparator, 1);
        assert_eq!(engine.comparator_levels(), vec![Logic::One, Logic::One]);
    }
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

fn tau_ln_ratio(threshold_v: f64) -> f64 {
    -1_000_000.0 * (1.0 - threshold_v).ln()
}

/// The digital side of the oscillator: a buffer whose output follows its
/// input [`DELAY_FS`] later, at power on `x`.
#[derive(Debug)]
struct DelayedBuffer {
    delay_fs: u64,
    /// Whether the output is the input's complement.
    inverting: bool,
    input: Logic,
    output: Logic,
    pending: Option<(u64, Logic)>,
    driven: Vec<(u64, Logic)>,
    edges: Vec<(u64, Logic)>,
}

impl DigitalEngine for DelayedBuffer {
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
            request_breakpoint(tick_fs);
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        let [input] = inputs else {
            panic!("expected one comparator level, got {inputs:?}");
        };
        self.driven.push((at_fs, *input));
        self.input = match *input {
            Logic::Zero if self.inverting => Logic::One,
            Logic::One if self.inverting => Logic::Zero,
            other => other,
        };
        let scheduled = self.pending.map_or(self.output, |(_, level)| level);
        if self.input != scheduled {
            self.pending = Some((at_fs + self.delay_fs, self.input));
        }
    }

    fn outputs(&self) -> Vec<Logic> {
        vec![self.output]
    }
}

impl DigitalProbe for DelayedBuffer {}

/// The CMOS inverter with a delayed buffer in the digital side is a ring
/// oscillator: the buffer drives the inverter's input, the comparator
/// watches its output, and the loop has one inversion. Run twice through
/// the recorders and the coordinator; both runs give the same event ticks
/// and byte-identical traces, and the bundle holds the drive and the
/// response.
#[test]
fn transistor_inverter_runs_live_with_a_trace_bundle() {
    if !pinned_ngspice() {
        return;
    }
    const DELAY_FS: u64 = 1_000_000;
    const STOP_FS: u64 = 10_000_000;
    const NETLIST: &str = "\
        Live CMOS inverter with a delayed buffer around it\n\
        Vdd vdd 0 1.0\n\
        Vdrive in 0 0\n\
        M1 out in vdd vdd pm w=2u l=1u\n\
        M2 out in 0 0 nm w=1u l=1u\n\
        C1 out 0 10f\n\
        .model nm nmos (level=1 vto=0.2 kp=120u lambda=0.05 gamma=0.4 phi=0.7)\n\
        .model pm pmos (level=1 vto=-0.2 kp=40u lambda=0.05 gamma=0.4 phi=0.7)\n\
        ";
    let simulate = || {
        let engine = NgspiceEngine::spawn(
            "ngspice",
            NETLIST,
            drive(0.0),
            vec![comparator("out", 0.4, 0.6)],
            &["in".to_owned(), "out".to_owned()],
            options(STOP_FS),
        )
        .unwrap_or_else(|error| panic!("the child could not start: {error}"));
        let mut analog = RecordingAnalog::new(engine).unwrap();
        let mut digital =
            RecordingDigital::new(DelayedBuffer::delaying(DELAY_FS), &["drv"], &["rx"]).unwrap();
        let run = Coordinator::new(CoordinatorOptions::default())
            .run_to(&mut digital, &mut analog, STOP_FS)
            .unwrap_or_else(|error| panic!("the live run failed: {error}"));
        let (engine, analog_trace) = analog.finish().unwrap();
        let (buffer, digital_trace) = digital.finish().unwrap();
        let statistics = engine.statistics();
        assert_eq!(statistics.replay_mismatches, 0);
        let status = engine.shutdown(Duration::from_secs(5)).unwrap();
        assert!(status.success(), "the child left with {status}");
        (run, buffer, digital_trace, analog_trace, statistics)
    };
    let (run, buffer, digital, analog, statistics) = simulate();
    assert_eq!(run.final_fs, STOP_FS);
    assert!(run.crossings >= 4, "the loop did not oscillate: {run:?}");
    assert!(buffer.edges.len() >= 4, "{:?}", buffer.edges);
    // The bundle: the drive and the response, on one time axis.
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("ngspice-engine-bundle");
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let summary = cosim_bridge::trace::write_bundle(
        &dir,
        &digital,
        &analog,
        Ok(run),
        b"ngspice-engine inverter",
        BundleOptions {
            timescale: Timescale::Femtosecond,
            raw_encoding: RawEncoding::Binary,
        },
    )
    .unwrap_or_else(|error| panic!("the bundle was not written: {error}"));
    let vcd = fs::read_to_string(dir.join(cosim_bridge::trace::VCD_FILE)).unwrap();
    let raw = fs::read(dir.join(cosim_bridge::trace::RAW_FILE)).unwrap();
    assert!(
        vcd.contains("$var wire 1 ! drv") || vcd.contains("drv"),
        "{vcd}"
    );
    assert!(vcd.contains("rx"), "{vcd}");
    let header =
        String::from_utf8_lossy(&raw[..raw.windows(7).position(|w| w == b"Binary:").unwrap()])
            .into_owned();
    assert!(header.contains("v(in)"), "{header}");
    assert!(header.contains("v(out)"), "{header}");
    assert!(summary.point_count >= 8, "{summary:?}");
    eprintln!(
        "inverter: {} crossings, {} analog points, {} digital changes, {} replays; the buffer's \
         edges at {:?}",
        run.crossings,
        analog.point_count(),
        digital.change_count(),
        statistics.replays,
        buffer.edges
    );
    // A second run repeats the first tick for tick and byte for byte.
    let (run_again, buffer_again, digital_again, analog_again, _) = simulate();
    assert_eq!(run, run_again);
    assert_eq!(buffer.edges, buffer_again.edges);
    assert_eq!(buffer.driven, buffer_again.driven);
    let mut vcd = Vec::new();
    digital
        .write_vcd(&mut vcd, Timescale::Femtosecond, STOP_FS)
        .unwrap();
    let mut vcd_again = Vec::new();
    digital_again
        .write_vcd(&mut vcd_again, Timescale::Femtosecond, STOP_FS)
        .unwrap();
    assert_eq!(vcd, vcd_again);
    let mut raw = Vec::new();
    analog.write_raw(&mut raw, RawEncoding::Binary).unwrap();
    let mut raw_again = Vec::new();
    analog_again
        .write_raw(&mut raw_again, RawEncoding::Binary)
        .unwrap();
    assert_eq!(raw, raw_again);
}

impl DelayedBuffer {
    fn delaying(delay_fs: u64) -> Self {
        Self {
            delay_fs,
            inverting: false,
            input: Logic::X,
            output: Logic::X,
            pending: None,
            driven: Vec::new(),
            edges: Vec::new(),
        }
    }
}

/// The failures are told apart by type, each carrying the child's output
/// where there is any, and the child is reaped after each.
#[test]
fn failures_are_typed_and_the_child_is_reaped() {
    if !pinned_ngspice() {
        return;
    }
    // A convergence failure: two voltage sources in parallel make the
    // matrix singular, and the child has no point to print.
    let singular = "Singular matrix\nVdrive a 0 1\nV2 a 0 2\nR1 a nc 1k\nC1 nc 0 1p\n";
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        singular,
        drive(0.5),
        vec![],
        &["nc".to_owned()],
        options(5_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let pid = engine.pid();
    let error = engine.try_initialize(&[Logic::Zero]).unwrap_err();
    // The child capitalises these differently from one message to the next,
    // and the bounded diagnosis may hold only one of them.
    assert!(
        matches!(&error, Error::Convergence { diagnosis }
        if {
            let diagnosis = diagnosis.to_ascii_lowercase();
            diagnosis.contains("timestep too small") || diagnosis.contains("singular")
        }),
        "{error}"
    );
    eprintln!("convergence failure: {error}");
    let status = engine.shutdown(Duration::from_secs(5)).unwrap();
    assert!(reaped(pid), "the child {pid} was not reaped: {status:?}");

    // An unknown watched node.
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(0.0, 1.0e-12),
        drive(0.5),
        vec![],
        &["nowhere".to_owned()],
        options(5_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let pid = engine.pid();
    let error = engine.try_initialize(&[Logic::Zero]).unwrap_err();
    assert!(
        matches!(&error, Error::UnknownNode { node, context } if node == "nowhere" && context.contains("nowhere")),
        "{error}"
    );
    eprintln!("unknown node: {error}");
    engine.shutdown(Duration::from_secs(5)).unwrap();
    assert!(reaped(pid));

    // An unknown compared node.
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(0.0, 1.0e-12),
        drive(0.5),
        vec![comparator("elsewhere", 0.0, 1.0)],
        &[],
        options(5_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let error = engine.try_initialize(&[Logic::Zero]).unwrap_err();
    assert!(
        matches!(&error, Error::UnknownNode { node, .. } if node == "elsewhere"),
        "{error}"
    );
    engine.shutdown(Duration::from_secs(5)).unwrap();

    // A premature exit: the child is killed under the engine, which then
    // finds no answer. Its standard error is a pipe of its own, so lines
    // from the exchange before may still be arriving: the kill status is
    // what the error is sure to carry.
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(0.0, 1.0e-12),
        drive(0.5),
        vec![comparator("nc", 0.0, 0.5)],
        &["nc".to_owned()],
        options(5_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let pid = engine.pid();
    engine.try_initialize(&[Logic::Zero]).unwrap();
    let killed = Command::new("kill")
        .args(["-KILL", &pid.to_string()])
        .status()
        .unwrap();
    assert!(killed.success());
    let error = engine.try_advance(0, 1_003_000).unwrap_err();
    assert!(
        matches!(&error, Error::Exited { context } if context.contains("SIGKILL")),
        "{error}"
    );
    eprintln!("premature exit: {error}");
    engine.shutdown(Duration::from_secs(5)).unwrap();
    assert!(reaped(pid));

    // Intervals the child cannot stop within, and a horizon past its
    // analysis end, are refused before anything is proposed.
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(0.0, 1.0e-12),
        drive(0.5),
        vec![],
        &["nc".to_owned()],
        Options {
            max_step_fs: 10_000,
            ..options(5_000_000)
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    let error = engine.try_advance(0, 1).unwrap_err();
    assert_eq!(
        error,
        Error::IntervalTooShort {
            from_fs: 0,
            until_fs: 1,
            min_interval_fs: 2
        }
    );
    let error = engine.try_advance(0, 5_000_001).unwrap_err();
    assert_eq!(
        error,
        Error::BeyondStop {
            until_fs: 5_000_001,
            stop_fs: 5_000_000
        }
    );
    assert!(engine.try_advance(1, 2).is_err());
    engine.shutdown(Duration::from_secs(5)).unwrap();
    assert_eq!(cosim_bridge::ngspice::min_interval_fs(5_000), 1);
}

/// Whether the process `pid` is gone from the table, zombie included.
fn reaped(pid: u32) -> bool {
    !Command::new("kill")
        .args(["-0", &pid.to_string()])
        .stderr(std::process::Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

/// A netlist that carries its own analysis is refused, and its child leaves.
#[test]
fn a_netlist_with_its_own_analysis_is_refused() {
    if probe("ngspice", &["--version"], TIMEOUT).unwrap().is_none() {
        return;
    }
    let error = NgspiceEngine::spawn(
        "ngspice",
        "Own analysis\nV1 in 0 0\n.tran 10p 5n uic\n",
        drive(0.5),
        vec![],
        &[],
        options(5_000_000),
    )
    .expect_err("a netlist with its own analysis started");
    assert_eq!(
        error,
        Error::UnsupportedDeckLine {
            line: ".tran 10p 5n uic".to_owned()
        }
    );
    let error = NgspiceEngine::spawn(
        "no-such-ngspice",
        "Title\n",
        drive(0.5),
        vec![],
        &[],
        options(1),
    )
    .err()
    .unwrap();
    assert!(matches!(error, Error::Spawn { .. }), "{error}");
}

#[test]
fn min_interval_follows_the_maximum_step() {
    assert_eq!(cosim_bridge::ngspice::min_interval_fs(10_000), 2);
    assert_eq!(cosim_bridge::ngspice::min_interval_fs(5_000), 1);
    assert_eq!(cosim_bridge::ngspice::min_interval_fs(1), 1);
}

/// A child that stops answering is reported with what it did emit, the line
/// it never ended included.
#[cfg(unix)]
#[test]
fn a_timeout_carries_what_the_child_emitted() {
    use std::os::unix::fs::PermissionsExt;

    let script = Path::new(env!("CARGO_TARGET_TMPDIR")).join("mute-ngspice.sh");
    fs::write(
        &script,
        "#!/bin/sh\necho banner\necho trouble >&2\nprintf 'ngspice 1 -> '\nexec sleep 30\n",
    )
    .unwrap();
    fs::set_permissions(&script, fs::Permissions::from_mode(0o755)).unwrap();
    let error = NgspiceEngine::spawn(
        script.to_str().unwrap(),
        &deck(0.0, 1.0e-12),
        drive(0.5),
        vec![],
        &[],
        Options {
            timeout: Duration::from_secs(2),
            ..options(5_000_000)
        },
    )
    .unwrap_err();
    let Error::Timeout { context, .. } = &error else {
        panic!("{error}");
    };
    for emitted in ["banner", "trouble", "ngspice 1 -> "] {
        assert!(context.contains(emitted), "{error}");
    }
}

/// Two thresholds crossed inside one tick, the child stopping past the
/// first before it reaches the second: a linear ramp of 1 V over 1000 fs
/// crosses 0.10015 V at 100.15 fs and 0.10075 V at 100.75 fs. Both land
/// together at tick 101, on the solution of that tick.
#[test]
fn crossings_within_one_tick_land_together_on_the_solution_of_that_tick() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        "Ramp\nVtest out 0 PWL(0 0 1000f 1)\nVdrive d 0 0\nR1 d 0 1k",
        drive(0.0),
        vec![
            comparator("out", 0.0, 0.10015),
            comparator("out", 0.0, 0.10075),
        ],
        &["out".to_owned()],
        Options {
            max_step_fs: 1,
            ..options(1_000)
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    let step = engine.try_advance(0, 900).unwrap();
    assert_eq!(step.reached_fs, 101);
    let crossed: Vec<usize> = step.crossings.iter().map(|c| c.comparator).collect();
    assert_eq!(crossed, [0, 1]);
    let landed = last_sample(&mut engine);
    assert!((landed.volts[0] - 0.101).abs() < 1.0e-6, "{landed:?}");
}

/// A comparator that starts between its thresholds resolves at whichever it
/// reaches first: here a discharge from 0.5 V reaches 0.25 V at
/// `ln 2` time constants.
#[test]
fn an_unknown_comparator_resolves_on_a_falling_crossing() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &deck(0.5, 1.0e-12),
        drive(0.0),
        vec![comparator("nc", 0.25, 0.75)],
        &["nc".to_owned()],
        options(5_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    // The stamp is 0.5 V while the operating point is solved, then 0 V.
    engine.try_initialize(&[Logic::Zero]).unwrap();
    assert_eq!(engine.comparator_levels(), vec![Logic::X]);
    let step = engine.try_advance(0, 2_000_000).unwrap();
    assert_eq!(step.crossings.len(), 1);
    assert_eq!(engine.comparator_levels(), vec![Logic::Zero]);
    let crossing_fs = 1_000_000.0 * std::f64::consts::LN_2;
    assert!(
        (step.reached_fs as f64 - crossing_fs).abs() <= TIME_TOLERANCE_FS,
        "{step:?}"
    );
}

/// The first line is the title even when it reads as a comment, so no
/// element after it is taken for the title.
#[test]
fn a_comment_like_title_leaves_every_element_in_the_circuit() {
    if !pinned_ngspice() {
        return;
    }
    for title in ["* Divider", "Divider", ""] {
        let mut engine = NgspiceEngine::spawn(
            "ngspice",
            &format!("{title}\nR1 in out 1k\nR2 out 0 1k\nVdrive in 0 0"),
            drive(0.0),
            vec![],
            &["out".to_owned()],
            options(1_000_000),
        )
        .unwrap_or_else(|error| panic!("{error}"));
        engine.try_initialize(&[Logic::One]).unwrap();
        let initial = last_sample(&mut engine);
        assert_eq!(initial.volts[0], 0.5, "title {title:?}");
    }
}

/// A drive bound to a source the circuit does not have is an error at the
/// first change, not a recorded stamp the circuit never saw.
#[test]
fn a_source_the_circuit_does_not_have_is_rejected() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        "Typo\nVdrive out 0 0\nR1 out 0 1k",
        Drive {
            source: "Vtypo".to_owned(),
            ..drive(0.0)
        },
        vec![],
        &["out".to_owned()],
        options(1_000_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let error = engine.try_initialize(&[Logic::One]).unwrap_err();
    assert!(
        matches!(&error, Error::DriveRejected { source, context }
            if source == "Vtypo" && context.contains("vtypo")),
        "{error}"
    );
}

/// The timeout bounds the whole exchange: a child that never reads its
/// input, and one that never stops writing, are both given up on.
#[cfg(unix)]
#[test]
fn one_deadline_covers_the_whole_exchange() {
    use std::os::unix::fs::PermissionsExt;

    // Far more than a pipe holds, so that the write itself blocks.
    let netlist = format!("Large\n{}", "R1 a 0 1k\n".repeat(100_000));
    for (name, body) in [
        ("deaf-ngspice.sh", "exec sleep 30"),
        (
            "chatty-ngspice.sh",
            "while true; do echo noise || exit; sleep 0.05; done",
        ),
    ] {
        let script = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
        fs::write(&script, format!("#!/bin/sh\n{body}\n")).unwrap();
        fs::set_permissions(&script, fs::Permissions::from_mode(0o755)).unwrap();
        let started = std::time::Instant::now();
        let error = NgspiceEngine::spawn(
            script.to_str().unwrap(),
            &netlist,
            drive(0.5),
            vec![],
            &[],
            Options {
                timeout: Duration::from_secs(1),
                ..options(5_000_000)
            },
        )
        .unwrap_err();
        assert!(matches!(error, Error::Timeout { .. }), "{error}");
        assert!(started.elapsed() < Duration::from_secs(10), "{name}");
    }
}

/// The section 4.9 relaxation oscillator with the child as the live analog
/// side. The receiver's thresholds are the comparator; its 1 ns delay and
/// the inverter's are the digital side's 2 ns. The driver's 1 ns ramp is in
/// the netlist: the ideal step of `Vdrive` is followed at a slew rate of
/// 1 V/ns, a 1 mA limit into 1 pF, with a 1 ps tail over the last 1 mV.
///
/// The closed form of the period is `relaxation_oscillator.rs`'s. A ramp
/// that starts `e` late lengthens a period by at most `(2 + 2 kappa) e`, so
/// the run is held to that with the maximum step for `e`, as that file
/// holds its oracle, plus 1 ps for the tail; the child may also land under
/// the closed form by as much, its ramp being a numerical one.
#[test]
fn the_relaxation_oscillator_runs_live_in_ngspice() {
    if !pinned_ngspice() {
        return;
    }
    const STEP_FS: u64 = 5_000;
    const STOP_FS: u64 = 3_000_000_000;
    const NETLIST: &str = "\
        Relaxation oscillator of contract 4.9, live\n\
        Vdrive cmd 0 0\n\
        Bslew 0 drv I = max(-1m, min(1m, v(cmd) - v(drv)))\n\
        Cslew drv 0 1p\n\
        Bbuffer n2 0 V = v(drv)\n\
        R1 n2 n1 1k\n\
        C1 n1 0 1n\n\
        .ic v(n1)=0";
    let engine = NgspiceEngine::spawn(
        "ngspice",
        NETLIST,
        drive(0.5),
        vec![comparator("n1", 0.4, 0.6)],
        &["n1".to_owned(), "drv".to_owned()],
        Options {
            max_step_fs: STEP_FS,
            ..options(STOP_FS)
        },
    )
    .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    let mut analog = RecordingAnalog::new(engine).unwrap();
    let mut inverter = DelayedBuffer {
        inverting: true,
        ..DelayedBuffer::delaying(2_000_000)
    };
    Coordinator::new(CoordinatorOptions::default())
        .run_to(&mut inverter, &mut analog, STOP_FS)
        .unwrap_or_else(|error| panic!("the live run failed: {error}"));
    let (engine, trace) = analog.finish().unwrap();
    assert_eq!(engine.statistics().replay_mismatches, 0);

    // The first charge, from rest at tick zero. The buffer's output is
    // unknown until 2 ns, so the drive holds 0.5 V, then ramps 1 V/ns to 1 V
    // over 0.5 ns, and the capacitor follows each with tau = 1 us. At the
    // first rising threshold, v = 0.6 V, the drive is 1 V, so a ramp starting
    // `e` late reads low by at most `(1 - v) e / tau`, to which the voltage
    // tolerance of the solver is added.
    let tau_fs: f64 = 1.0e9;
    let (step_fs, ramp_fs) = (2.0e6, 0.5e6);
    let slope = 1.0e-6;
    let at_step_v = 0.5 * (1.0 - (-step_fs / tau_fs).exp());
    let ramp_end_v = 0.5
        + slope * (ramp_fs - tau_fs)
        + (at_step_v - 0.5 + slope * tau_fs) * (-ramp_fs / tau_fs).exp();
    let (tick_fs, volts) = trace
        .points()
        .map(|(tick_fs, values)| (tick_fs, values[0]))
        .find(|&(_, volts)| volts >= 0.6 - VOLTAGE_TOLERANCE_V)
        .expect("the capacitor charges to the rising threshold");
    let since_fs = tick_fs as f64 - step_fs - ramp_fs;
    let expected_v = 1.0 - (1.0 - ramp_end_v) * (-since_fs / tau_fs).exp();
    let tolerance_v = VOLTAGE_TOLERANCE_V + 0.4 * (STEP_FS as f64 + 1_000.0) / tau_fs;
    assert!(
        (volts - expected_v).abs() <= tolerance_v,
        "at {tick_fs} fs v(n1) is {volts} V, the closed form's {expected_v} V"
    );

    let at_ramp_start: f64 = 1.0 - 0.4 * (-2.0e-3_f64).exp();
    let at_ramp_end = 1000.0 + (at_ramp_start - 1001.0) * (-1.0e-3_f64).exp();
    let period_fs = 2.0 * (3.0 + 1000.0 * (at_ramp_end / 0.4).ln()) * 1.0e6;
    let kappa = 0.4 * (-3.0e-3_f64).exp() / at_ramp_end;
    let bound_fs = (2.0 + 2.0 * kappa) * STEP_FS as f64 + 1_000.0;

    let rising: Vec<u64> = inverter
        .edges
        .iter()
        .filter(|(_, level)| *level == Logic::One)
        .map(|(tick_fs, _)| *tick_fs)
        .collect();
    assert!(rising.len() >= 4, "{rising:?}");
    for pair in rising[1..].windows(2) {
        let excess_fs = (pair[1] - pair[0]) as f64 - period_fs;
        eprintln!("live oscillator: period excess {excess_fs:.1} fs, bound {bound_fs:.1} fs");
        assert!(excess_fs.abs() <= bound_fs, "excess {excess_fs} fs");
    }
}

fn ramp(comparators: Vec<Comparator>, max_step_fs: u64, stop_fs: u64) -> NgspiceEngine {
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        &format!("Ramp\nVtest out 0 PWL(0 0 {stop_fs}f 1)\nVdrive d 0 0\nR1 d 0 1k"),
        drive(0.0),
        comparators,
        &["out".to_owned()],
        Options {
            max_step_fs,
            ..options(stop_fs)
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    engine
}

/// A crossing half a thousandth of a femtosecond after a tick belongs to the
/// next one, however close.
#[test]
fn a_crossing_just_after_a_tick_lands_on_the_next() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = ramp(
        vec![
            comparator("out", 0.0, 0.1000005),
            comparator("out", 0.0, 0.10015),
        ],
        1,
        1_000,
    );
    let step = engine.try_advance(0, 900).unwrap();
    assert_eq!(step.reached_fs, 101);
    let crossed: Vec<usize> = step.crossings.iter().map(|c| c.comparator).collect();
    assert_eq!(crossed, [0, 1]);
}

/// The same late in a long run: 0.25 fs after tick 2e12 is tick 2e12 + 1.
#[test]
fn a_late_crossing_is_not_delivered_early() {
    if !pinned_ngspice() {
        return;
    }
    // 2_000_000_000_000.25 fs on a ramp of 1 V over 4 ms.
    let threshold_v = 2_000_000_000_000.25 / 4.0e12;
    let mut engine = ramp(
        vec![comparator("out", 0.0, threshold_v)],
        1_000_000_000,
        4_000_000_000_000,
    );
    let step = engine.try_advance(0, 3_000_000_000_000).unwrap();
    assert_eq!(step.reached_fs, 2_000_000_000_001);
}

/// A netlist whose replay differs from the run it replays ends in a typed
/// error, not in feedback from a history the coordinator never saw.
#[test]
fn a_replay_that_changes_the_committed_solution_is_an_error() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        "Noise\nVtest out 0 PWL(0 0 1000f 1)\nVnoise n 0 TRRANDOM(1 33f 0 1 0)\n\
         Rn n 0 1k\nVdrive d 0 0\nR1 d 0 1k",
        drive(0.0),
        vec![comparator("out", 0.0, 0.1022)],
        &["out".to_owned(), "n".to_owned()],
        Options {
            max_step_fs: 11,
            ..options(1_000)
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    engine.try_advance(0, 75).unwrap();
    let error = engine.try_advance(75, 900).unwrap_err();
    assert!(
        matches!(&error, Error::ReplayMismatch { at_fs: 75, node, .. } if node == "n"),
        "{error}"
    );
}

#[test]
fn a_code_too_wide_for_a_voltage_is_refused() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = ramp(vec![], 1, 1_000);
    for bits in [54, 129] {
        let mut outputs = vec![Logic::Zero; bits];
        outputs[0] = Logic::One;
        let error = engine.try_apply_outputs(0, &outputs).unwrap_err();
        assert_eq!(error, Error::UnsupportedCode { bits });
    }
    // Leading zeros do not count.
    let mut outputs = vec![Logic::Zero; 129];
    outputs[128] = Logic::One;
    engine.try_apply_outputs(0, &outputs).unwrap();
}

#[test]
fn a_name_that_is_not_one_argument_is_refused() {
    for name in ["", "a b", "a;quit", "a\nquit", "a)", "$x", "a-b"] {
        for (comparators, watched) in [
            (vec![comparator(name, 0.0, 1.0)], vec![]),
            (vec![], vec![name.to_owned()]),
        ] {
            let error = NgspiceEngine::spawn(
                "cosim-bridge-no-such-program",
                "Title",
                drive(0.0),
                comparators,
                &watched,
                options(1_000),
            )
            .unwrap_err();
            assert!(
                matches!(error, Error::InvalidParameter { .. }),
                "{name:?}: {error}"
            );
        }
    }
}

#[cfg(unix)]
#[test]
fn an_exit_carries_what_the_child_printed() {
    use std::os::unix::fs::PermissionsExt;

    let script = Path::new(env!("CARGO_TARGET_TMPDIR")).join("leaving-ngspice.sh");
    fs::write(&script, "#!/bin/sh\nread line\necho last words\nexit 23\n").unwrap();
    fs::set_permissions(&script, fs::Permissions::from_mode(0o755)).unwrap();
    let error = NgspiceEngine::spawn(
        script.to_str().unwrap(),
        "Title",
        drive(0.0),
        vec![],
        &[],
        options(1_000),
    )
    .unwrap_err();
    assert!(
        matches!(&error, Error::Exited { context } if context.contains("last words")),
        "{error}"
    );
}

/// Reading samples leaves the circuit's voltages alone, whatever its nodes
/// are called.
#[test]
fn reading_a_sample_overwrites_no_node() {
    if !pinned_ngspice() {
        return;
    }
    for name in ["l", "m"] {
        let mut engine = NgspiceEngine::spawn(
            "ngspice",
            &format!(
                "Divider\nVtest a 0 1\nR1 a {name} 1k\nR2 {name} 0 1k\nVdrive d 0 0\nR3 d 0 1k"
            ),
            drive(0.0),
            vec![comparator(name, 0.1, 0.9)],
            &[name.to_owned()],
            Options {
                max_step_fs: 10,
                ..options(1_000)
            },
        )
        .unwrap_or_else(|error| panic!("{error}"));
        engine.try_initialize(&[Logic::Zero]).unwrap();
        for (from_fs, until_fs) in [(0, 500), (500, 900)] {
            engine.try_advance(from_fs, until_fs).unwrap();
            let sample = last_sample(&mut engine);
            assert!((sample.volts[0] - 0.5).abs() < 1.0e-9, "{name}: {sample:?}");
        }
    }
}

/// A comparator that reaches its threshold and leaves it again before the
/// tick of an earlier crossing is part of that landing.
#[test]
fn a_threshold_passed_before_the_landing_tick_is_kept() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        "Pulse\nVa a 0 PWL(0 0 0.01f 0 0.2f 1 3f 1)\n\
         Vb b 0 PWL(0 0 0.3f 0 0.5f 1 0.9f 0.5 3f 0.5)\nVdrive d 0 0\nR1 d 0 1k",
        drive(0.0),
        vec![comparator("a", 0.25, 0.75), comparator("b", 0.25, 0.75)],
        &[],
        Options {
            max_step_fs: 1,
            ..options(5)
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    let step = engine.try_advance(0, 3).unwrap();
    assert_eq!(step.reached_fs, 1);
    let crossed: Vec<usize> = step.crossings.iter().map(|c| c.comparator).collect();
    assert_eq!(crossed, [0, 1]);
    assert_eq!(engine.comparator_levels(), [Logic::One, Logic::One]);
}

/// A verified time stop is committed at the tick that was asked for, however
/// late in the run, and a tick the child's time cannot resolve is refused.
#[test]
fn a_late_horizon_is_committed_at_its_tick() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        "Constant\nVtest out 0 1\nR1 out 0 1k\nVdrive d 0 0\nR2 d 0 1k",
        drive(0.0),
        vec![],
        &["out".to_owned()],
        Options {
            max_step_fs: 1_000_000_000_000,
            ..options(6_000_000_000_000_000)
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::Zero]).unwrap();
    let mut from_fs = 0;
    for until_fs in [1_500_000_000_000_000, 4_000_000_000_000_000] {
        let step = engine.try_advance(from_fs, until_fs).unwrap();
        assert_eq!(step.reached_fs, until_fs);
        from_fs = until_fs;
    }
    let at_fs = 5_000_000_000_000_000;
    assert_eq!(
        engine.try_advance(from_fs, at_fs),
        Err(Error::TimingPrecision { at_fs })
    );
}

/// A threshold a few units in the last place above the voltage at a tick is
/// crossed after that tick.
#[test]
fn a_threshold_just_above_the_voltage_at_a_tick_lands_on_the_next() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = ramp(
        vec![comparator("out", 0.0, 0.500_000_000_000_000_3)],
        1_000_000_000,
        4_000_000_000_000,
    );
    let step = engine.try_advance(0, 3_000_000_000_000).unwrap();
    assert_eq!(step.reached_fs, 2_000_000_000_001);
}

#[test]
fn outputs_and_advances_before_initialisation_are_refused() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        "Title\nVdrive d 0 0\nR1 d 0 1k",
        drive(0.0),
        vec![],
        &[],
        options(1_000),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(
        engine.try_apply_outputs(0, &[Logic::One]),
        Err(Error::Uninitialized)
    );
    assert_eq!(engine.try_advance(0, 100), Err(Error::Uninitialized));
    engine.try_initialize(&[Logic::Zero]).unwrap();
}
