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
//! # The manifest path
//!
//! [`NgspiceEngine::from_manifest`] binds the child to a
//! [`Boundary`](cosim_bridge::boundary::Boundary) instead: every `l2e` bit
//! is a Thevenin source of its own and every `e2l` bit a receiver with its
//! profile's thresholds. Two switched RC nodes with different time
//! constants run through the coordinator from a manifest with a descending
//! and an ascending bit slice; two drivers of unequal resistance on one
//! node, a manifest built by hand, are followed through `0`, `1`, `z` and
//! `x` with a crossing-triggered replay after both have changed; a node
//! released through its finite off resistance discharges with the closed
//! form's time constant. The voltages are held to [`VOLTAGE_TOLERANCE_V`]
//! and the crossing ticks to [`TIME_TOLERANCE_FS`] as above, each replay
//! must reproduce the committed sample bit for bit, and the three X
//! policies, the reserved identifiers, bidirectional contention and receiver
//! timers, and the low-at-equality rule of a comparator are each checked.
//!
//! # Without the child
//!
//! An ordinary run without `ngspice` on the path skips. With
//! `COSIM_BRIDGE_REQUIRE_NGSPICE` set, it fails instead, as CI does.

// Only the probe and the required guard on it are used here, not the batch
// helpers the other oracle targets share it with.
#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;

mod common;

use common::{Fixture, Run};
use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::e2l::Threshold;
use cosim_bridge::connect::l2e::XPolicy;
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{
    Binding, Direction, E2lProfile, L2eProfile, Limits, Manifest, Profile, SupplyDomain,
    DEFAULT_CROSSING_TIME_BOUND_FS,
};
use cosim_bridge::ngspice::{Comparator, Drive, Error, NgspiceEngine, Options, Sample, Statistics};
use cosim_bridge::scheduler::{
    AnalogEngine, Coordinator, DigitalEngine, DigitalStatus, Options as CoordinatorOptions,
};
use cosim_bridge::trace::{
    AnalogProbe, BundleOptions, DigitalProbe, Quantity, RawEncoding, RecordingAnalog,
    RecordingDigital, Timescale,
};
use oracle::{probe, required_ngspice};
use std::collections::BTreeMap;
use std::f64::consts::LN_2;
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

/// Whether the `ngspice` on the path is the pinned release, printing its
/// banner when it is. The shared policy of `oracle::required_ngspice` decides
/// whether without it an ordinary run skips or, under
/// `COSIM_BRIDGE_REQUIRE_NGSPICE`, fails.
fn pinned_ngspice() -> bool {
    required_ngspice(Some(PINNED_ORACLE), TIMEOUT, "the live engine cannot run").is_some()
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

#[test]
fn replay_preserves_internal_charge_near_a_source_corner() {
    if !pinned_ngspice() {
        return;
    }
    // Each PWL corner follows a committed landing by 1 fs. The comparator
    // crosses before 40 ps, while its voltage is still independent of h.
    // Only the samples after 40 ps reveal the replayed capacitor charge.
    let deck = "Replay near a source corner
Vdrive in 0 1
R1 in h 1k
C1 h 0 1p
.ic v(h)=0
Vadd aux 0 PWL(0 0 5001f 1 15001f 2)
R2 aux h 2k
Bview out 0 V=time*1e10+max(0,time/1p-40)*v(h)";
    let stop_fs = 60_000;
    let start = |comparators| {
        let mut engine = NgspiceEngine::spawn(
            "ngspice",
            deck,
            drive(0.0),
            comparators,
            &["out".to_owned()],
            Options {
                max_step_fs: 10_000,
                ..options(stop_fs)
            },
        )
        .unwrap();
        engine.try_initialize(&[Logic::One]).unwrap();
        engine
    };
    let mut replay = start(vec![comparator("out", 0.03, 0.33333)]);
    // The reference pauses once at every committed tick, including the
    // crossing, without ever overshooting it and replaying its history.
    let mut reference = start(vec![]);
    for horizon in (5_000..=stop_fs).step_by(5_000) {
        while replay.now_fs() < horizon {
            let from = replay.now_fs();
            let tick = replay.try_advance(from, horizon).unwrap().reached_fs;
            assert_eq!(reference.try_advance(from, tick).unwrap().reached_fs, tick);
            assert_eq!(
                last_sample(&mut replay).volts[0].to_bits(),
                last_sample(&mut reference).volts[0].to_bits(),
                "voltage at {tick} fs"
            );
        }
    }
    assert!(replay.statistics().replays > 0);
    assert_eq!(reference.statistics().replays, 0);
}

#[test]
fn comparator_bindings_preserve_sample_and_level_order() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = NgspiceEngine::spawn(
        "ngspice",
        "Column order\nVdrive in 0 0\nVref ref 0 1\nVsense sense 0 0.5\nVbias bias 0 0.25",
        drive(0.0),
        vec![
            comparator("Sense", 0.25, 0.75),
            comparator("ref", 0.25, 0.75),
            comparator("BIAS", 0.25, 0.75),
            comparator("sENSE", 0.25, 0.5),
        ],
        &["Ref".into(), "IN".into(), "REF".into()],
        options(5_000_000),
    )
    .unwrap();
    engine.try_initialize(&[Logic::Zero]).unwrap();
    assert_eq!(
        engine.variables(),
        ["v(ref)", "v(in)", "v(ref)", "v(sense)", "v(bias)"]
            .map(|name| (name.to_owned(), Quantity::Voltage))
    );
    assert_eq!(last_sample(&mut engine).volts, [1.0, 0.0, 1.0, 0.5, 0.25]);
    assert_eq!(
        engine.comparator_levels(),
        [Logic::X, Logic::One, Logic::Zero, Logic::One]
    );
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

// Execute checked-in scripts directly. A script open for writing can fail to
// launch with ETXTBSY.
#[cfg(unix)]
fn stand_in(name: &str) -> String {
    format!("{}/tests/ngspice/{name}", env!("CARGO_MANIFEST_DIR"))
}

/// A child that stops answering is reported with what it did emit, the line
/// it never ended included.
#[cfg(unix)]
#[test]
fn a_timeout_carries_what_the_child_emitted() {
    let error = NgspiceEngine::spawn(
        &stand_in("mute-ngspice.sh"),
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

/// A replay exchange covering several landings has the configured timeout,
/// not one per landing.
#[cfg(unix)]
#[test]
fn a_stalled_replay_of_several_landings_times_out_as_one_exchange() {
    if !pinned_ngspice() {
        return;
    }
    let timeout = Duration::from_secs(5);
    let mut engine = NgspiceEngine::spawn(
        &stand_in("stalling-replay-ngspice.sh"),
        &deck(0.0, 1.0e-12),
        drive(0.0),
        vec![comparator("nc", 0.25, 0.75)],
        &["nc".to_owned()],
        Options {
            timeout,
            ..options(5_000_000)
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));
    engine.try_initialize(&[Logic::One]).unwrap();
    // Quiet landings, then a crossing behind the child.
    for n in 0..8 {
        engine.try_advance(n * 100_000, (n + 1) * 100_000).unwrap();
    }
    let error = engine.try_advance(800_000, 2_000_000).unwrap_err();
    assert!(
        matches!(&error, Error::Timeout { command, timeout: reported, .. }
            if command == "resume" && *reported == timeout),
        "{error}"
    );
    assert_eq!(engine.statistics().replays, 1);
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
    // Far more than a pipe holds, so that the write itself blocks.
    let netlist = format!("Large\n{}", "R1 a 0 1k\n".repeat(100_000));
    for name in ["deaf-ngspice.sh", "chatty-ngspice.sh"] {
        let started = std::time::Instant::now();
        let error = NgspiceEngine::spawn(
            &stand_in(name),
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
    let error = NgspiceEngine::spawn(
        &stand_in("leaving-ngspice.sh"),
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

// The manifest path: the boundary's drivers as Thevenin sources and its
// receivers as comparators, checked against the closed forms above.

const NS: u64 = 1_000_000;

/// One driver profile of a TOML manifest: both driven resistances `r_out`,
/// the least `r_off`, no ramp, no load capacitance and `policy` as written.
fn driver_toml(name: &str, r_out_low: f64, r_out_high: f64, policy: &str) -> String {
    format!(
        "[profiles.{name}]\nkind = \"l2e\"\nv_low = 0.0\nv_high = 1.0\nr_out_low = {r_out_low}\n\
         r_out_high = {r_out_high}\nr_off = 1.0e9\nc_load = 0.0\nt_rise = 0\nt_fall = 0\n\
         x_policy = \"{policy}\"\n\n"
    )
}

/// One receiver profile of a TOML manifest: fixed thresholds and no timer.
fn receiver_toml(name: &str, v_il: f64, v_ih: f64) -> String {
    format!("[profiles.{name}]\nkind = \"e2l\"\nv_il = {v_il}\nv_ih = {v_ih}\nt_glitch = 0\n\n")
}

fn document(profiles: &str, bindings: &str) -> String {
    format!(
        "timescale = \"1ns\"\nstop_time = 60\n\n[[supply_domains]]\nname = \"core\"\n\
         nominal_voltage = 1.0\nvdd_net = \"vdd\"\nvss_net = \"vss\"\n\n{profiles}{bindings}"
    )
}

/// A one-bit binding of a TOML manifest.
fn binding_toml(port: &str, direction: &str, profile: &str, node: &str) -> String {
    format!(
        "[[bindings]]\ndigital_port = \"{port}\"\ndirection = \"{direction}\"\n\
         profile = \"{profile}\"\nanalog_node = \"{node}\"\nsupply_domain = \"core\"\n\n"
    )
}

/// The switched RC nodes of the manifest path: a descending output slice
/// `d[1:0]` on two RC nodes of time constants 1 ns and 2 ns, a comparator
/// on the first capacitor and a band receiver on the second, bound through
/// the ascending bits `q[0]` and `q[1]` of one input port.
const SWITCHED_TOML: &str = r#"
timescale = "1ns"
stop_time = 12

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "vdd"
vss_net = "vss"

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

[profiles.cmp]
kind = "e2l"
v_il = 0.5
v_ih = 0.5
t_glitch = 0

[profiles.band]
kind = "e2l"
v_il = 0.3
v_ih = 0.7
t_glitch = 0

[[bindings]]
digital_port = "dut.d"
bits = "1:0"
direction = "l2e"
profile = "push"
analog_nodes = ["na", "nb"]
supply_domain = "core"

[[bindings]]
digital_port = "dut.q"
bits = "0:0"
direction = "e2l"
profile = "cmp"
analog_node = "nc1"
supply_domain = "core"

[[bindings]]
digital_port = "dut.q"
bits = "1:1"
direction = "e2l"
profile = "band"
analog_node = "nc2"
supply_domain = "core"
"#;

const SWITCHED_NETLIST: &str = "\
    Two switched RC nodes driven from the manifest\n\
    R1 na nc1 1k\n\
    C1 nc1 0 1p\n\
    R2 nb nc2 2k\n\
    C2 nc2 0 1p";
const SWITCHED_NODES: [&str; 4] = ["na", "nb", "nc1", "nc2"];
/// The driver's resistance and each capacitor: 1 kOhm and 1 pF, so the
/// time constants are `(1 kOhm + R) C`, 2 ns and 3 ns.
const R_OUT: f64 = 1.0e3;
const C_PF: f64 = 1.0;

/// A digital side whose outputs follow a script: the levels at each tick
/// of `schedule`, taken when the engine is run to it. Every input batch is
/// recorded with its tick.
#[derive(Debug)]
struct Scripted {
    schedule: Vec<(u64, Vec<Logic>)>,
    outputs: Vec<Logic>,
    inputs: Vec<(u64, Vec<Logic>)>,
}

impl Scripted {
    fn new(schedule: Vec<(u64, Vec<Logic>)>) -> Self {
        let outputs = vec![Logic::Zero; schedule[0].1.len()];
        Self {
            schedule,
            outputs,
            inputs: Vec::new(),
        }
    }
}

impl DigitalEngine for Scripted {
    fn next_event_fs(&self) -> Option<u64> {
        self.schedule.first().map(|&(tick_fs, _)| tick_fs)
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        while self
            .schedule
            .first()
            .is_some_and(|(tick_fs, _)| *tick_fs <= until_fs)
        {
            let (tick_fs, levels) = self.schedule.remove(0);
            self.outputs = levels;
            request_breakpoint(tick_fs);
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.inputs.push((at_fs, inputs.to_vec()));
    }

    fn outputs(&self) -> Vec<Logic> {
        self.outputs.clone()
    }
}

impl DigitalProbe for Scripted {}

fn accepted(text: &str) -> Manifest {
    Manifest::from_toml(text, Limits::default()).expect("the manifest should be accepted")
}

fn port(name: &str, direction: PortDirection, width: u32) -> Port {
    Port {
        name: name.to_owned(),
        direction,
        width,
    }
}

/// `toml` bound to `ports` over `nodes`, and the engine of the manifest
/// path on `netlist`, given the same node list.
fn from_manifest(
    program: &str,
    netlist: &str,
    toml: &str,
    ports: &[Port],
    nodes: &[&str],
    options: Options,
) -> Result<NgspiceEngine, Error> {
    let manifest = accepted(toml);
    let boundary = Boundary::bind(&manifest, ports, nodes, Limits::default())
        .unwrap_or_else(|report| panic!("the manifest should bind: {:?}", report.diagnostics));
    NgspiceEngine::from_manifest(program, netlist, &manifest, boundary, nodes, options)
}

/// Advance `engine` from where it stands to `until_fs`, through every
/// crossing landing on the way, and return the landings' ticks.
fn advance_through(engine: &mut NgspiceEngine, until_fs: u64) -> Vec<u64> {
    let mut landings = Vec::new();
    while engine.now_fs() < until_fs {
        let step = engine
            .try_advance(engine.now_fs(), until_fs)
            .unwrap_or_else(|error| panic!("the advance to {until_fs} fs failed: {error}"));
        assert!(step.reached_fs <= until_fs, "{step:?}");
        if step.reached_fs < until_fs {
            assert!(
                !step.crossings.is_empty(),
                "a landing before the horizon reports its crossing: {step:?}"
            );
            assert_eq!(
                engine.statistics().replay_mismatches,
                0,
                "a replay did not reproduce the committed sample"
            );
            landings.push(step.reached_fs);
        }
    }
    landings
}

/// The voltage of `node` in the last sample the engine has not reported.
fn voltage(engine: &mut NgspiceEngine, node: usize) -> f64 {
    last_sample(engine).volts[node]
}

#[test]
fn a_driver_can_follow_a_receiver_in_the_node_list() {
    if !pinned_ngspice() {
        return;
    }
    let toml = document(
        &format!(
            "{}{}",
            driver_toml("push", 1000.0, 1000.0, "mid_rail"),
            receiver_toml("cmp", 0.5, 0.5)
        ),
        &format!(
            "{}{}",
            binding_toml("dut.d", "l2e", "push", "n"),
            binding_toml("dut.q", "e2l", "cmp", "probe")
        ),
    );
    let ports = [
        port("dut.d", PortDirection::Output, 1),
        port("dut.q", PortDirection::Input, 1),
    ];
    let mut engine = from_manifest(
        "ngspice",
        "Receiver before driver\nVprobe probe 0 0.25\nRload n 0 1k",
        &toml,
        &ports,
        &["probe", "n"],
        options(2 * NS),
    )
    .unwrap();

    engine.try_initialize(&[Logic::One]).unwrap();
    assert_eq!(engine.comparator_levels(), [Logic::Zero]);
    let volts = last_sample(&mut engine).volts;
    assert_eq!(volts[0], 0.25);
    assert!((volts[1] - 0.5).abs() < 1e-12, "{volts:?}");

    advance_through(&mut engine, NS);
    engine.try_apply_outputs(NS, &[Logic::Zero]).unwrap();
    advance_through(&mut engine, 2 * NS);
    assert_eq!(last_sample(&mut engine).volts, [0.25, 0.0]);
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

#[test]
fn ground_is_sampled_in_node_order_at_initialization_and_on_replay() {
    if !pinned_ngspice() {
        return;
    }
    let toml = document(
        &format!(
            "{}{}{}",
            driver_toml("push", 1000.0, 1000.0, "mid_rail"),
            receiver_toml("cmp", 0.5, 0.5),
            receiver_toml("ground", 0.0, 0.0)
        ),
        &format!(
            "{}{}{}",
            binding_toml("dut.d", "l2e", "push", "n"),
            binding_toml("dut.q", "e2l", "cmp", "p"),
            binding_toml("dut.g", "e2l", "ground", "0")
        ),
    );
    let ports = [
        port("dut.d", PortDirection::Output, 1),
        port("dut.q", PortDirection::Input, 1),
        port("dut.g", PortDirection::Input, 1),
    ];
    let mut engine = from_manifest(
        "ngspice",
        "Ground and moving node\nRload n 0 1k\nVp p 0 PWL(0 0 2p 1)",
        &toml,
        &ports,
        &["n", "0", "p"],
        Options {
            max_step_fs: 5,
            ..options(2000)
        },
    )
    .unwrap();
    assert_eq!(
        engine.variables()[1],
        ("v(0)".to_owned(), Quantity::Voltage)
    );
    engine.try_initialize(&[Logic::One]).unwrap();
    let initial = last_sample(&mut engine);
    assert!((initial.volts[0] - 0.5).abs() < 1e-12);
    assert_eq!(initial.volts[1..], [0.0, 0.0]);
    assert_eq!(engine.comparator_levels(), [Logic::Zero, Logic::Zero]);

    let step = engine.try_advance(0, 2000).unwrap();
    assert_eq!(step.reached_fs, 1001);
    assert_eq!(step.crossings.len(), 1);
    assert_eq!(step.crossings[0].comparator, 0);
    assert_eq!(engine.comparator_levels(), [Logic::One, Logic::Zero]);
    assert_eq!(last_sample(&mut engine).volts[1], 0.0);
    assert!(engine.statistics().replays > 0);
    assert_eq!(engine.statistics().replay_mismatches, 0);
}

#[test]
fn a_boundary_with_an_out_of_range_supply_domain_is_refused_before_spawn() {
    let manifest = accepted(&document(
        &receiver_toml("cmp", 0.5, 0.5),
        &binding_toml("dut.q", "e2l", "cmp", "n"),
    ));
    let mut other_manifest = manifest.clone();
    other_manifest.supply_domains.insert(
        0,
        SupplyDomain {
            name: "aux".to_owned(),
            nominal_voltage: 1.0,
            vdd_net: "aux_vdd".to_owned(),
            vss_net: "aux_vss".to_owned(),
        },
    );
    let ports = [port("dut.q", PortDirection::Input, 1)];
    let nodes = ["n"];
    let boundary = Boundary::bind(&other_manifest, &ports, &nodes, Limits::default()).unwrap();
    let error = NgspiceEngine::from_manifest(
        "cosim-bridge-no-such-program",
        "Receiver\nV1 n 0 0.25",
        &manifest,
        boundary,
        &nodes,
        options(NS),
    )
    .err()
    .unwrap();
    assert_eq!(
        error,
        Error::InvalidParameter {
            parameter: "manifest"
        }
    );
}

/// The closed form of one switched RC node: a capacitor of `c_pf` pF
/// driven from its pin through `r_series` by a driver of resistance
/// `r_out` at `v_inf`, switched at `since_fs` when the capacitor held `v0`.
/// The pin node sits between the two resistances.
struct Switched {
    v0: f64,
    v_inf: f64,
    since_fs: u64,
    tau_fs: f64,
    /// `r_series / (r_series + r_out)`, the share of the charging current's
    /// drop that lies before the pin.
    share: f64,
}

impl Switched {
    fn new(v0: f64, v_inf: f64, since_fs: u64, r_out: f64, r_series: f64, c_pf: f64) -> Self {
        Self {
            v0,
            v_inf,
            since_fs,
            tau_fs: (r_out + r_series) * c_pf * 1.0e3,
            share: r_series / (r_out + r_series),
        }
    }

    fn capacitor(&self, tick_fs: u64) -> f64 {
        self.v_inf
            + (self.v0 - self.v_inf) * (-((tick_fs - self.since_fs) as f64) / self.tau_fs).exp()
    }

    /// `v_pin = v_c + R_series C dv_c / dt`, with `C dv_c / dt` the current
    /// through both resistances.
    fn pin(&self, tick_fs: u64) -> f64 {
        let volts = self.capacitor(tick_fs);
        volts + self.share * (self.v_inf - volts)
    }
}

/// Two RC nodes of different time constants, each switched on at 1 ns from
/// the manifest, the first off at 4 ns and the second at 6 ns, through the
/// coordinator: the output vector follows the descending slice `d[1:0]`, so
/// `outputs[0]` is bit 1 on `nc1`, and the input vector the ascending
/// `q[0]`, `q[1]`. A comparator reads `nc1` and a band receiver `nc2`,
/// whose time constant of 3 ns brings it to its high threshold only at
/// 4.61 ns. Each of the four crossings is a landing reached by a replay
/// that reproduced the committed sample. The capacitor voltages follow
/// `v_inf + (v0 - v_inf) exp(-t / tau)` from each switch, with the
/// driver's own resistance in `tau`, and the pin nodes lie between the
/// driven rail and the capacitor.
#[test]
fn two_switched_nodes_run_from_a_manifest_through_the_coordinator() {
    if !pinned_ngspice() {
        return;
    }
    let ports = [
        port("dut.d", PortDirection::Output, 2),
        port("dut.q", PortDirection::Input, 2),
    ];
    let manifest = accepted(SWITCHED_TOML);
    let boundary = Boundary::bind(&manifest, &ports, &SWITCHED_NODES, Limits::default()).unwrap();
    let stop_fs = 11 * NS;
    let engine = NgspiceEngine::from_manifest(
        "ngspice",
        SWITCHED_NETLIST,
        &manifest,
        boundary,
        &SWITCHED_NODES,
        options(stop_fs),
    )
    .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    assert_eq!(
        engine.variables(),
        ["v(na)", "v(nb)", "v(nc1)", "v(nc2)"].map(|name| (name.to_owned(), Quantity::Voltage))
    );
    let mut analog = RecordingAnalog::new(engine).unwrap();
    let mut digital = Scripted::new(vec![
        (NS, vec![Logic::One, Logic::One]),
        (4 * NS, vec![Logic::Zero, Logic::One]),
        (6 * NS, vec![Logic::Zero, Logic::Zero]),
    ]);
    let run = Coordinator::new(CoordinatorOptions::default())
        .run_to(&mut digital, &mut analog, stop_fs)
        .unwrap_or_else(|error| panic!("the live run failed: {error}"));
    let (engine, trace) = analog.finish().unwrap();
    let statistics = engine.statistics();
    let status = engine.shutdown(Duration::from_secs(5)).unwrap();
    assert!(status.success(), "the child left with {status}");
    assert_eq!(run.final_fs, stop_fs);
    assert_eq!(statistics.replay_mismatches, 0);
    assert!(statistics.replays >= 4, "{statistics:?}");

    // The voltage each capacitor holds when its node is switched off, at
    // the end of `tau ln` of a charge towards 1 V: 1 - exp(-3 ns / tau).
    let v4_1 = 1.0 - (-1.5_f64).exp();
    let v6_2 = 1.0 - (-5.0_f64 / 3.0).exp();
    let (tau1, tau2) = (2.0 * NS as f64, 3.0 * NS as f64);
    // Each node: on at 1 ns towards 1 V from 0 V, off at `off_fs` towards
    // 0 V from the voltage reached there. The pin sits between the driven
    // rail and the capacitor, `v_pin = v_c + R_series C dv_c / dt`.
    let node = |tick_fs: u64, r_series: f64, off_fs: u64, v_off: f64| match tick_fs {
        tick_fs if tick_fs <= NS => Switched::new(0.0, 0.0, 0, R_OUT, r_series, C_PF),
        tick_fs if tick_fs <= off_fs => Switched::new(0.0, 1.0, NS, R_OUT, r_series, C_PF),
        _ => Switched::new(v_off, 0.0, off_fs, R_OUT, r_series, C_PF),
    };
    let (r1, r2) = (1.0e3, 2.0e3);
    let mut points = 0;
    let mut max_error_v = 0.0_f64;
    for (tick_fs, volts) in trace.points() {
        points += 1;
        for (measured, expected, what) in [
            (
                volts[0],
                node(tick_fs, r1, 4 * NS, v4_1).pin(tick_fs),
                "v(na)",
            ),
            (
                volts[1],
                node(tick_fs, r2, 6 * NS, v6_2).pin(tick_fs),
                "v(nb)",
            ),
            (
                volts[2],
                node(tick_fs, r1, 4 * NS, v4_1).capacitor(tick_fs),
                "v(nc1)",
            ),
            (
                volts[3],
                node(tick_fs, r2, 6 * NS, v6_2).capacitor(tick_fs),
                "v(nc2)",
            ),
        ] {
            max_error_v = max_error_v.max((measured - expected).abs());
            assert!(
                (measured - expected).abs() <= VOLTAGE_TOLERANCE_V,
                "at {tick_fs} fs {what} is {measured:e} V, the closed form's {expected:e} V"
            );
        }
    }
    assert!(points >= 8, "{points} trace points");

    // The crossings: nc1 through 0.5 V up and down, nc2 through 0.7 V up
    // and 0.3 V down, each at `tau ln` of the ratio of its distances.
    let expected = [
        (NS as f64 + tau1 * LN_2, [Logic::One, Logic::Zero]),
        (
            NS as f64 + tau2 * (1.0_f64 / 0.3).ln(),
            [Logic::One, Logic::One],
        ),
        (
            4.0 * NS as f64 + tau1 * (v4_1 / 0.5).ln(),
            [Logic::Zero, Logic::One],
        ),
        (
            6.0 * NS as f64 + tau2 * (v6_2 / 0.3).ln(),
            [Logic::Zero, Logic::Zero],
        ),
    ];
    // The operating point's levels arrive at tick zero, then each crossing.
    assert_eq!(digital.inputs[0], (0, vec![Logic::Zero, Logic::Zero]));
    let inputs = digital.inputs[1..]
        .iter()
        .map(|(tick, _)| *tick)
        .collect::<Vec<_>>();
    assert_eq!(inputs.len(), expected.len(), "the inputs at {inputs:?}");
    let mut max_time_error_fs = 0.0_f64;
    for ((tick_fs, levels), (crossing_fs, expected_levels)) in
        digital.inputs[1..].iter().zip(&expected)
    {
        assert_eq!(levels, expected_levels, "the batch at {tick_fs} fs");
        let error_fs = (*tick_fs as f64 - crossing_fs).abs();
        max_time_error_fs = max_time_error_fs.max(error_fs);
        assert!(
            error_fs <= TIME_TOLERANCE_FS,
            "the input batch arrives at {tick_fs} fs, the closed form's crossing at \
             {crossing_fs:.3} fs"
        );
    }
    eprintln!(
        "switched nodes: {points} trace points within {max_error_v:.1e} V; inputs at {inputs:?}, \
         within {max_time_error_fs:.3} fs of the closed form; {statistics:?}"
    );
}

/// A manifest built by hand, as a document that the parser would refuse:
/// two `l2e` bindings on one node are `DuplicateL2eDriver` to it, where the
/// boundary keeps one stamp per driver.
fn manual(bindings: Vec<Binding>, profiles: Vec<(&str, Profile)>) -> Manifest {
    let options = CoordinatorOptions::default();
    Manifest {
        timescale_fs: NS,
        precision_fs: options.precision_fs,
        stop_time_fs: 60 * NS,
        max_initial_solves: options.max_initial_solves,
        crossing_time_bound_fs: DEFAULT_CROSSING_TIME_BOUND_FS,
        supply_domains: vec![SupplyDomain {
            name: "core".to_owned(),
            nominal_voltage: 1.0,
            vdd_net: "vdd".to_owned(),
            vss_net: "vss".to_owned(),
        }],
        profiles: profiles
            .into_iter()
            .map(|(name, profile)| (name.to_owned(), profile))
            .collect(),
        bindings,
    }
}

/// A driver of `v_low = 0`, `v_high = 1`, both driven resistances `r_out`,
/// the least `r_off`, no ramp, no load capacitance and the X policy given.
fn driver(r_out: f64, x_policy: XPolicy) -> Profile {
    Profile::L2e(L2eProfile {
        rail_current: false,
        levels: cosim_bridge::connect::l2e::Levels::Volts,
        v_low: 0.0,
        v_high: 1.0,
        r_out_low: r_out,
        r_out_high: r_out,
        r_off: 1.0e9,
        c_load: 0.0,
        t_rise_fs: 0,
        t_fall_fs: 0,
        x_policy,
    })
}

/// A receiver of fixed thresholds and no timer.
fn receiver(v_il: f64, v_ih: f64) -> Profile {
    Profile::E2l(E2lProfile {
        v_il: Threshold::Fixed(v_il),
        v_ih: Threshold::Fixed(v_ih),
        t_glitch_fs: 0,
        t_x_grace_fs: None,
        delay_fs: 0,
    })
}

/// A one-bit binding of `profile` from `port` to `node`.
fn binding(port: &str, direction: Direction, profile: &str, node: &str) -> Binding {
    Binding {
        digital_port: port.to_owned(),
        bits: None,
        direction,
        profile: profile.to_owned(),
        analog_nodes: vec![node.to_owned()],
        reference_nodes: Vec::new(),
        supply_domain: "core".to_owned(),
        power_on: Logic::X,
    }
}

/// The one Thevenin source that several in parallel make: their open-circuit
/// voltages weighted by conductance, and the reciprocal of the summed
/// conductance.
fn thevenin(pins: [(f64, f64); 2]) -> (f64, f64) {
    let conductance = pins.iter().map(|(_, r)| 1.0 / r).sum::<f64>();
    (
        pins.iter().map(|(v, r)| v / r).sum::<f64>() / conductance,
        1.0 / conductance,
    )
}

/// The stamp of a driver of resistance `r`: `(voltage, resistance)` for
/// `0`, `1`, `z` and a mid-rail `x`.
fn stamp(logic: Logic, r: f64) -> (f64, f64) {
    match logic {
        Logic::Zero => (0.0, r),
        Logic::One => (1.0, r),
        Logic::Z => (0.0, 1.0e9),
        Logic::X => (0.5, r),
    }
}

/// The time constant, in femtoseconds, of a resistance in ohms into 1 pF.
fn tau_fs(r: f64) -> f64 {
    r * 1.0e3
}

/// The voltage of a node relaxing from `v0` towards `v_inf` with time
/// constant `tau_fs`, `dt_fs` after the change.
fn relax(v0: f64, v_inf: f64, tau_fs: f64, dt_fs: f64) -> f64 {
    v_inf + (v0 - v_inf) * (-dt_fs / tau_fs).exp()
}

/// Two drivers of unequal resistance, 1 kOhm and 3 kOhm, on one node with
/// a 1 pF capacitor and a comparator at 0.8 V. Each state of the two
/// outputs is one Thevenin source, `v_inf` through `r_eq`, and the node
/// relaxes to it with `tau = r_eq C`: driven one and zero it settles at
/// 0.75 V, where neither driver alone would. The rise crossing at 0.8 V
/// comes after both drivers changed, at 1 ns and 2 ns, and the replay it
/// triggers must re-enact both; the fall crossing comes after four
/// changes. Every sample is held to the closed form, each segment from
/// the voltage the engine last showed, and each replay must reproduce the
/// committed sample bit for bit.
#[test]
fn two_drivers_on_one_node_contribute_through_a_replay() {
    if !pinned_ngspice() {
        return;
    }
    let (strong, weak) = (1.0e3, 3.0e3);
    let manifest = manual(
        vec![
            binding("dut.a", Direction::L2e, "strong", "n"),
            binding("dut.b", Direction::L2e, "weak", "n"),
            binding("dut.q", Direction::E2l, "cmp", "n"),
        ],
        vec![
            ("strong", driver(strong, XPolicy::MidRail)),
            ("weak", driver(weak, XPolicy::MidRail)),
            ("cmp", receiver(0.8, 0.8)),
        ],
    );
    let ports = [
        port("dut.a", PortDirection::Output, 1),
        port("dut.b", PortDirection::Output, 1),
        port("dut.q", PortDirection::Input, 1),
    ];
    let nodes = ["n"];
    let boundary = Boundary::bind(&manifest, &ports, &nodes, Limits::default()).unwrap();
    let mut engine = NgspiceEngine::from_manifest(
        "ngspice",
        "Two drivers on one node\nC1 n 0 1p",
        &manifest,
        boundary,
        &nodes,
        options(12 * NS),
    )
    .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    let mut max_error_v = 0.0_f64;
    let mut at = |engine: &mut NgspiceEngine, tick_fs: u64, expected: f64, what: &str| -> f64 {
        let measured = voltage(engine, 0);
        max_error_v = max_error_v.max((measured - expected).abs());
        assert!(
            (measured - expected).abs() <= VOLTAGE_TOLERANCE_V,
            "{what}: at {tick_fs} fs the node is {measured:e} V, the closed form's {expected:e} V"
        );
        measured
    };

    // Tick zero: both drivers at 0 V, so the node is at 0 V and the
    // comparator reads low.
    engine.try_initialize(&[Logic::Zero, Logic::Zero]).unwrap();
    assert_eq!(engine.comparator_levels(), [Logic::Zero]);
    at(&mut engine, 0, 0.0, "the operating point");
    let mut expected = 0.0;

    // 1 ns: the strong driver at 1 V and the weak at 0 V, a source of
    // 0.75 V through 750 Ohm.
    advance_through(&mut engine, NS);
    engine
        .try_apply_outputs(NS, &[Logic::One, Logic::Zero])
        .unwrap();
    let (v_inf, r_eq) = thevenin([stamp(Logic::One, strong), stamp(Logic::Zero, weak)]);
    assert_eq!((v_inf, r_eq), (0.75, 750.0));
    let mut tau = tau_fs(r_eq);
    let mut since_fs = NS;
    advance_through(&mut engine, 2 * NS);
    expected = relax(expected, v_inf, tau, (2 * NS - since_fs) as f64);
    at(&mut engine, 2 * NS, expected, "driven one and zero");
    since_fs = 2 * NS;

    // 2 ns: both at 1 V; the node rises from `expected` to 1 V and crosses
    // 0.8 V at `tau ln((1 - expected) / 0.2)` after 2 ns.
    engine
        .try_apply_outputs(2 * NS, &[Logic::One, Logic::One])
        .unwrap();
    let (v_inf, r_eq) = thevenin([stamp(Logic::One, strong), stamp(Logic::One, weak)]);
    tau = tau_fs(r_eq);
    let rise_fs = 2.0 * NS as f64 + tau * ((1.0 - expected) / 0.2).ln();
    let step = engine.try_advance(2 * NS, 5 * NS).unwrap();
    let landing_fs = step.reached_fs;
    assert_eq!(step.crossings.len(), 1);
    assert_eq!(step.crossings[0].tick_fs, landing_fs);
    assert_eq!(engine.comparator_levels(), [Logic::One]);
    assert!(
        (landing_fs as f64 - rise_fs).abs() <= TIME_TOLERANCE_FS,
        "landed at {landing_fs} fs, the closed form crosses at {rise_fs:.3} fs"
    );
    assert!(
        engine.statistics().replays >= 1,
        "the crossing after two drivers changed is reached by a replay: {:?}",
        engine.statistics()
    );
    // The segments after a landing start from the voltage landed at, as
    // the engine shows it: the landing tick is the engine's own.
    expected = at(
        &mut engine,
        landing_fs,
        relax(expected, v_inf, tau, (landing_fs - since_fs) as f64),
        "the rise landing",
    );
    since_fs = landing_fs;

    // At the landing: the strong driver released, so the node keeps rising
    // towards 1 V through the weak driver alone.
    engine
        .try_apply_outputs(landing_fs, &[Logic::Z, Logic::One])
        .unwrap();
    let (v_inf, r_eq) = thevenin([stamp(Logic::Z, strong), stamp(Logic::One, weak)]);
    assert!(
        (v_inf - 1.0).abs() < 1.0e-5 && r_eq > 2_999.0,
        "({v_inf}, {r_eq})"
    );
    tau = tau_fs(r_eq);
    assert!(advance_through(&mut engine, 5 * NS).is_empty());
    expected = relax(expected, v_inf, tau, (5 * NS - since_fs) as f64);
    at(&mut engine, 5 * NS, expected, "released and weak");
    since_fs = 5 * NS;

    // 5 ns: both at 0 V; the node falls from `expected` and crosses 0.8 V
    // at `tau ln(expected / 0.8)` after 5 ns.
    engine
        .try_apply_outputs(5 * NS, &[Logic::Zero, Logic::Zero])
        .unwrap();
    let (v_inf, r_eq) = thevenin([stamp(Logic::Zero, strong), stamp(Logic::Zero, weak)]);
    assert_eq!((v_inf, r_eq), (0.0, 750.0));
    tau = tau_fs(r_eq);
    let fall_fs = 5.0 * NS as f64 + tau * (expected / 0.8).ln();
    let step = engine.try_advance(5 * NS, 8 * NS).unwrap();
    assert_eq!(step.crossings.len(), 1);
    assert_eq!(step.crossings[0].tick_fs, step.reached_fs);
    assert_eq!(engine.comparator_levels(), [Logic::Zero]);
    assert!(
        (step.reached_fs as f64 - fall_fs).abs() <= TIME_TOLERANCE_FS,
        "landed at {} fs, the closed form crosses at {fall_fs:.3} fs",
        step.reached_fs
    );
    assert!(
        engine.statistics().replays >= 2,
        "two crossings, two replays: {:?}",
        engine.statistics()
    );
    assert_eq!(engine.statistics().replay_mismatches, 0);
    let fall_landing_fs = step.reached_fs;
    expected = at(
        &mut engine,
        fall_landing_fs,
        relax(expected, v_inf, tau, (fall_landing_fs - since_fs) as f64),
        "the fall landing",
    );
    since_fs = fall_landing_fs;
    advance_through(&mut engine, 8 * NS);
    expected = relax(expected, v_inf, tau, (8 * NS - since_fs) as f64);
    at(&mut engine, 8 * NS, expected, "both at zero");
    since_fs = 8 * NS;

    // 8 ns: a mid-rail x on the strong driver, 0.5 V through 1 kOhm, and
    // the weak at 1 V: 0.625 V through 750 Ohm.
    engine
        .try_apply_outputs(8 * NS, &[Logic::X, Logic::One])
        .unwrap();
    let (v_inf, r_eq) = thevenin([stamp(Logic::X, strong), stamp(Logic::One, weak)]);
    assert_eq!((v_inf, r_eq), (0.625, 750.0));
    tau = tau_fs(r_eq);
    assert!(advance_through(&mut engine, 10 * NS).is_empty());
    expected = relax(expected, v_inf, tau, (10 * NS - since_fs) as f64);
    at(&mut engine, 10 * NS, expected, "mid-rail x and one");
    since_fs = 10 * NS;

    // 10 ns: the weak driver released; the node follows the x alone,
    // 0.5 V through 1 kOhm to within the off resistance's share.
    engine
        .try_apply_outputs(10 * NS, &[Logic::X, Logic::Z])
        .unwrap();
    let (v_inf, r_eq) = thevenin([stamp(Logic::X, strong), stamp(Logic::Z, weak)]);
    tau = tau_fs(r_eq);
    assert!(advance_through(&mut engine, 12 * NS).is_empty());
    expected = relax(expected, v_inf, tau, (12 * NS - since_fs) as f64);
    at(&mut engine, 12 * NS, expected, "mid-rail x and released");
    eprintln!(
        "two drivers: landed at {landing_fs} fs on the rise (closed form {rise_fs:.3} fs) and \
         {fall_landing_fs} fs on the fall ({fall_fs:.3} fs); every sample within {max_error_v:.1e} V \
         of the closed form; {:?}",
        engine.statistics()
    );
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

/// A node released at 1 ns discharges through the driver's finite off
/// resistance, 1 GOhm into 0.1 fF, with the closed form's time constant of
/// 100 ns, `exp(-(t - 1 ns) / 100 ns)`, where a driven discharge takes
/// the 10 ns of the driver's 100 MOhm. The comparator's fall through 0.9 V
/// at `1 ns + 100 ns ln(1 / 0.9)` is a landing reached by a replay after
/// the release, and the samples after it follow the closed form from the
/// landed voltage.
#[test]
fn a_released_node_discharges_through_its_off_resistance() {
    if !pinned_ngspice() {
        return;
    }
    const R_OUT: f64 = 1.0e8;
    const C_F: f64 = 1.0e-16;
    let toml = document(
        &format!(
            "{}{}",
            driver_toml("pull", R_OUT, R_OUT, "mid_rail"),
            receiver_toml("cmp", 0.9, 0.9)
        ),
        &format!(
            "{}{}",
            binding_toml("dut.d", "l2e", "pull", "n"),
            binding_toml("dut.q", "e2l", "cmp", "n")
        ),
    );
    let ports = [
        port("dut.d", PortDirection::Output, 1),
        port("dut.q", PortDirection::Input, 1),
    ];
    let nodes = ["n"];
    let stop_fs = 71 * NS;
    let mut engine = from_manifest(
        "ngspice",
        "A released node\nC1 n 0 0.1f",
        &toml,
        &ports,
        &nodes,
        options(stop_fs),
    )
    .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    let tau = |r: f64| r * C_F * 1.0e15;
    let (tau_off, tau_on) = (tau(1.0e9), tau(R_OUT));
    assert_eq!((tau_off, tau_on), (100.0 * NS as f64, 10.0 * NS as f64));
    engine.try_initialize(&[Logic::One]).unwrap();
    assert_eq!(engine.comparator_levels(), [Logic::One]);
    assert_eq!(
        voltage(&mut engine, 0),
        1.0,
        "the capacitor is charged at tick zero"
    );

    // 1 ns: released; the node decays towards 0 V through 1 GOhm.
    advance_through(&mut engine, NS);
    engine.try_apply_outputs(NS, &[Logic::Z]).unwrap();
    let crossing_fs = NS as f64 + tau_off * (1.0_f64 / 0.9).ln();
    let step = engine.try_advance(NS, 21 * NS).unwrap();
    assert_eq!(step.crossings.len(), 1, "{step:?}");
    assert_eq!(step.crossings[0].tick_fs, step.reached_fs);
    assert_eq!(engine.comparator_levels(), [Logic::Zero]);
    let landing_fs = step.reached_fs;
    assert!(
        (landing_fs as f64 - crossing_fs).abs() <= TIME_TOLERANCE_FS,
        "landed at {landing_fs} fs, the closed form falls through 0.9 V at {crossing_fs:.3} fs"
    );
    assert!(
        engine.statistics().replays >= 1,
        "the crossing after the release is reached by a replay: {:?}",
        engine.statistics()
    );
    assert_eq!(engine.statistics().replay_mismatches, 0);
    let landed = voltage(&mut engine, 0);
    assert!(
        (landed - 0.9).abs() <= VOLTAGE_TOLERANCE_V,
        "landed at {landed} V"
    );
    advance_through(&mut engine, 21 * NS);
    let expected = relax(landed, 0.0, tau_off, (21 * NS - landing_fs) as f64);
    let released = voltage(&mut engine, 0);
    assert!(
        (released - expected).abs() <= VOLTAGE_TOLERANCE_V,
        "20 ns after the release the node is {released:e} V, the closed form's {expected:e} V"
    );
    assert!(
        (released - (-0.2_f64).exp()).abs() < 1.0e-3,
        "an off resistance of 1 GOhm into 0.1 fF gives exp(-0.2) = {:.6} V at 21 ns, where the \
         driven 100 MOhm would give exp(-2): {released} V",
        (-0.2_f64).exp()
    );

    // 21 ns: driven to 0 V; the node discharges with the driven 10 ns, and
    // 50 ns later holds exp(-5) of its voltage.
    engine.try_apply_outputs(21 * NS, &[Logic::Zero]).unwrap();
    advance_through(&mut engine, stop_fs);
    let expected = relax(released, 0.0, tau_on, 50.0 * NS as f64);
    let driven = voltage(&mut engine, 0);
    assert!(
        (driven - expected).abs() <= VOLTAGE_TOLERANCE_V,
        "50 ns after the drive to 0 V the node is {driven:e} V, the closed form's {expected:e} V"
    );
    eprintln!(
        "released node: landed at {landing_fs} fs, the closed form at {crossing_fs:.3} fs; \
         {released:.9} V at 21 ns against {:.9} V; {driven:.6} V at 71 ns against {expected:.6} V \
         driven; {:?}",
        (-0.2_f64).exp(),
        engine.statistics()
    );
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

/// The three X policies through one boundary: a mid-rail `x` is the
/// midpoint of the driven voltages and of the driven conductances, 0.5 V
/// through 1.5 kOhm for 1 kOhm and 3 kOhm, which into 1 kOhm gives 0.2 V
/// where `1` gives 0.25 V; a held `x` keeps the target that stands; and an
/// `x` under the fault policy is a typed fault naming the binding, at the
/// initialisation and at a later update, after which the engine goes on
/// from the tick it stood at with nothing applied.
#[test]
fn the_x_policies_reach_the_drivers() {
    if !pinned_ngspice() {
        return;
    }
    let toml = document(
        &format!(
            "{}{}{}",
            driver_toml("mid", 1000.0, 3000.0, "mid_rail"),
            driver_toml("hold", 1000.0, 3000.0, "hold_previous"),
            driver_toml("fault", 1000.0, 3000.0, "fault")
        ),
        &format!(
            "{}{}{}",
            binding_toml("dut.mid", "l2e", "mid", "nm"),
            binding_toml("dut.hold", "l2e", "hold", "nh"),
            binding_toml("dut.fault", "l2e", "fault", "nf")
        ),
    );
    let ports = [
        port("dut.mid", PortDirection::Output, 1),
        port("dut.hold", PortDirection::Output, 1),
        port("dut.fault", PortDirection::Output, 1),
    ];
    let nodes = ["nm", "nh", "nf"];
    let netlist = "Three drivers into 1 kOhm and 1 pF\n\
                   R1 nm 0 1k\nC1 nm 0 1p\n\
                   R2 nh 0 1k\nC2 nh 0 1p\n\
                   R3 nf 0 1k\nC3 nf 0 1p";
    let stop_fs = 80 * NS;
    let mut engine = from_manifest("ngspice", netlist, &toml, &ports, &nodes, options(stop_fs))
        .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    // The node voltage of a stamp into 1 kOhm, ten nanoseconds on, which
    // is within `exp(-13)` of settling at every time constant here.
    let loaded = |logic: Logic| {
        let (volts, r) = match logic {
            Logic::X => (0.5, 1.5e3),
            Logic::One => (1.0, 3.0e3),
            Logic::Zero | Logic::Z => (0.0, 1.0e3),
        };
        volts * 1.0e3 / (r + 1.0e3)
    };
    // Apply `outputs` at the tick the engine stands at, ten nanoseconds
    // after the last change, and read the three nodes ten nanoseconds on.
    let settled =
        |engine: &mut NgspiceEngine, outputs: [Logic; 3], expected: [f64; 3], what: &str| {
            let at_fs = engine.now_fs() + 10 * NS;
            assert!(advance_through(engine, at_fs).is_empty(), "{what}");
            engine
                .try_apply_outputs(at_fs, &outputs)
                .unwrap_or_else(|error| panic!("{what}: {error}"));
            assert!(
                advance_through(engine, at_fs + 10 * NS).is_empty(),
                "{what}"
            );
            let volts = last_sample(engine).volts;
            for (index, node) in nodes.iter().enumerate() {
                let measured = volts[index];
                assert!(
                    (measured - expected[index]).abs() <= VOLTAGE_TOLERANCE_V,
                    "{what}: v({node}) is {measured:e} V after 10 ns, the closed form's {:e} V",
                    expected[index]
                );
            }
            at_fs + 10 * NS
        };
    // Tick zero: every driver at 0 V.
    engine.try_initialize(&[Logic::Zero; 3]).unwrap();
    assert_eq!(last_sample(&mut engine).volts, [0.0; 3]);

    // `x` on the mid-rail and the holding driver; the fault driver stays at
    // 0. The holding driver holds the 0 V it had.
    settled(
        &mut engine,
        [Logic::X, Logic::X, Logic::Zero],
        [loaded(Logic::X), 0.0, 0.0],
        "a mid-rail x and a held zero",
    );
    // All three at 1 V.
    settled(
        &mut engine,
        [Logic::One; 3],
        [loaded(Logic::One); 3],
        "all one",
    );
    // `x` again; the holding driver holds the 1 V.
    settled(
        &mut engine,
        [Logic::X, Logic::X, Logic::Zero],
        [loaded(Logic::X), loaded(Logic::One), 0.0],
        "a mid-rail x and a held one",
    );

    // An `x` under the fault policy names the binding, and nothing is
    // applied: the engine stands where it did, and the other two drivers
    // are unchanged when the vector without it is applied.
    let at_fs = engine.now_fs();
    let error = engine
        .try_apply_outputs(at_fs, &[Logic::X, Logic::Zero, Logic::X])
        .unwrap_err();
    assert_eq!(
        error,
        Error::UnknownLogic {
            binding: 2,
            port: "dut.fault".to_owned()
        }
    );
    assert_eq!(engine.now_fs(), at_fs);
    assert!(advance_through(&mut engine, at_fs + 10 * NS).is_empty());
    let volts = last_sample(&mut engine).volts;
    for (index, expected) in [loaded(Logic::X), loaded(Logic::One), 0.0]
        .into_iter()
        .enumerate()
    {
        let measured = volts[index];
        assert!(
            (measured - expected).abs() <= VOLTAGE_TOLERANCE_V,
            "after the fault: v({}) is {measured:e} V, the closed form's {expected:e} V",
            nodes[index]
        );
    }
    let at_fs = engine.now_fs();
    engine
        .try_apply_outputs(at_fs, &[Logic::X, Logic::Zero, Logic::Zero])
        .unwrap();
    assert!(advance_through(&mut engine, at_fs + 10 * NS).is_empty());
    let volts = last_sample(&mut engine).volts;
    for (index, expected) in [loaded(Logic::X), 0.0, 0.0].into_iter().enumerate() {
        let measured = volts[index];
        assert!(
            (measured - expected).abs() <= VOLTAGE_TOLERANCE_V,
            "after the fault, the vector without it: v({}) is {measured:e} V, the closed form's \
             {expected:e} V",
            nodes[index]
        );
    }
    engine.shutdown(Duration::from_secs(5)).unwrap();

    // The fault at the initialisation, before anything is solved.
    let mut engine = from_manifest("ngspice", netlist, &toml, &ports, &nodes, options(stop_fs))
        .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    let error = engine
        .try_initialize(&[Logic::Zero, Logic::Zero, Logic::X])
        .unwrap_err();
    assert_eq!(
        error,
        Error::UnknownLogic {
            binding: 2,
            port: "dut.fault".to_owned()
        }
    );
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

/// Only uses of generated identifiers in the same scope and namespace
/// collide, including spellings that differ only in case.
#[test]
fn generated_identifiers_are_reserved() {
    let toml = document(
        &format!(
            "{}{}",
            driver_toml("push", 1000.0, 1000.0, "mid_rail"),
            receiver_toml("cmp", 0.5, 0.5)
        ),
        &format!(
            "{}{}",
            binding_toml("dut.d", "l2e", "push", "nc"),
            binding_toml("dut.q", "e2l", "cmp", "nc")
        ),
    );
    let ports = [
        port("dut.d", PortDirection::Output, 1),
        port("dut.q", PortDirection::Input, 1),
    ];
    let nodes = ["nc"];
    // A program that does not exist: the refusal comes before the spawn.
    for (netlist, identifier, line) in [
        ("Clash\nVcb0 x 0 1\nC1 nc 0 1p", "Vcb0", "Vcb0 x 0 1"),
        ("Clash\nR1 CBN0 0 1k\nC1 nc 0 1p", "cbn0", "R1 CBN0 0 1k"),
        (
            "Clash\nR1 'cbn0' 0 1k\nC1 nc 0 1p",
            "cbn0",
            "R1 'cbn0' 0 1k",
        ),
        (
            "Clash\nR1 cb\\n0 0 1k\nC1 nc 0 1p",
            "cbn0",
            "R1 cb\\n0 0 1k",
        ),
        ("Clash\nrCb0 a b 1\nC1 nc 0 1p", "Rcb0", "rCb0 a b 1"),
        (
            "Clash\nB1 0 y V=v(cbn0)\nC1 nc 0 1p",
            "cbn0",
            "B1 0 y V=v(cbn0)",
        ),
        (
            "Clash\n.global cbn0,other\nC1 nc 0 1p",
            "cbn0",
            ".global cbn0,other",
        ),
        ("Clash\nR1 nc\n+ cbn0 1k", "cbn0", "R1 nc cbn0 1k"),
        (
            "Clash\nRload nc 0 @rcb0[resistance]\nC1 nc 0 1p",
            "Rcb0",
            "Rload nc 0 @rcb0[resistance]",
        ),
        (
            "Clash\nF1 nc 0 VCB0 2\nC1 nc 0 1p",
            "Vcb0",
            "F1 nc 0 VCB0 2",
        ),
        (
            "Clash\n.subckt load input\nR1 input 0 1k\n.ends\nXload CBN0 load",
            "cbn0",
            "Xload CBN0 load",
        ),
    ] {
        let error = from_manifest(
            "cosim-bridge-no-such-program",
            netlist,
            &toml,
            &ports,
            &nodes,
            options(NS),
        )
        .err()
        .unwrap_or_else(|| panic!("{netlist:?} was not refused"));
        assert_eq!(
            error,
            Error::ReservedIdentifier {
                identifier: identifier.to_owned(),
                line: line.to_owned()
            },
            "{netlist:?}"
        );
    }
    // A node of the boundary named like an internal one is refused too.
    let reference = toml.replace(
        "analog_node = \"nc\"\nsupply_domain = \"core\"\n\n",
        "analog_node = \"CBN0\"\nsupply_domain = \"core\"\n\n",
    );
    let error = from_manifest(
        "cosim-bridge-no-such-program",
        "Clash\nC1 nc 0 1p",
        &reference,
        &ports,
        &["nc", "CBN0"],
        options(NS),
    )
    .err()
    .unwrap_or_else(|| panic!("a node named CBN0 was not refused"));
    assert_eq!(
        error,
        Error::ReservedIdentifier {
            identifier: "cbn0".to_owned(),
            line: "analog node CBN0".to_owned()
        }
    );
    if !pinned_ngspice() {
        return;
    }
    for (netlist, nodes) in [
        ("Vcb0 in the title is no element\nRload nc 0 1k", &["nc"][..]),
        ("* Vcb0 Rcb0 cbn0 in a comment\nRload nc 0 1k", &["nc"][..]),
        (
            "Separate namespaces\nV1 vcb0 0 1\nRload nc 0 1k $ internal Vcb0 cbn0\n.param rcb0=1",
            &["nc", "vcb0"][..],
        ),
        (
            "Other names\nV1 vcb01 0 1\nV2 x1.cbn0 0 1\nRload nc 0 1k ; cbn0",
            &["nc"][..],
        ),
        (
            "Other scope\n.subckt load input\nVcb0 cbn0 0 0\nRcb0 input cbn0 1k\n.ends\nXload nc load",
            &["nc"][..],
        ),
        (
            "Parameter name\n.param cbn0=1\nV1 vcb0 0 1\nB1 p 0 V=v(vcb0)+{cbn0}\nRload nc 0 1k // cbn0",
            &["nc", "p"][..],
        ),
        (
            "Model and subcircuit names\n.model cbn0 D\nD1 0 nc cbn0\n.subckt cbn0 input scale=1\nR1 input 0 {scale*1k}\n.ends\nXload nc cbn0 scale = 1",
            &["nc"][..],
        ),
    ] {
        let mut engine = from_manifest("ngspice", netlist, &toml, &ports, nodes, options(NS))
            .unwrap_or_else(|error| panic!("{netlist:?}: {error}"));
        engine.try_initialize(&[Logic::One]).unwrap();
        assert!((voltage(&mut engine, 0) - 0.5).abs() < 1e-9, "{netlist:?}");
        engine.shutdown(Duration::from_secs(5)).unwrap();
    }
}

#[test]
fn generated_drivers_require_a_connection_in_the_users_circuit() {
    if !pinned_ngspice() {
        return;
    }
    // The bidirectional receiver and the driver's own load capacitor both
    // name the binding's node, even when the user has no device there.
    let profile = tristate_profile("pin", "mid_rail", "t_glitch = 0")
        .replace("c_load = 0.0", "c_load = 1e-12");
    let ports = [port("p", PortDirection::Inout, 1)];
    let initialize = |cards: &str, node: &str| {
        let toml = document(&profile, &binding_toml("p", "bidir", "pin", node));
        let mut engine = from_manifest(
            "ngspice",
            &format!("Title\n{cards}"),
            &toml,
            &ports,
            &[node],
            options(NS),
        )?;
        let before = engine.statistics().exchanges;
        let result = engine.try_initialize(&[Logic::One]);
        if matches!(result, Err(Error::UnknownNode { .. })) {
            assert_eq!(
                engine.statistics().exchanges,
                before,
                "a solve was requested for {node}"
            );
        }
        result
    };

    let subcircuit = ".subckt load a\nR1 a out 1k\nR2 out 0 1k\n.ends\nX1 VOUT load";
    let model = ".model dpart d\nD1 0 connected dpart\nR1 connected 0 1700";
    for (cards, absent) in [
        ("V1 rail 0 1", "misspelled"),
        (".ic v(initial)=0\nR1 x 0 1k", "initial"),
        (".nodeset v(guess)=0\nR1 x 0 1k", "guess"),
        (".global unused\nR1 x 0 1k", "unused"),
        (model, "dpart"),
        (model, "1700"),
        ("R1 bus[3] 0 1k", "bus"),
        ("V1 rail 0 1", "v1#branch"),
        ("IcbProbe0 real 0 0\nR1 real 0 1k", "absent"),
        (".param gain=1\nR1 a 0 {gain}", "gain"),
        (subcircuit, "out"),
    ] {
        let result = initialize(cards, absent);
        assert!(
            matches!(&result, Err(Error::UnknownNode { node, .. }) if node == absent),
            "{absent} in {cards}: {result:?}"
        );
    }

    for (cards, present) in [
        ("V1 other 0 0", "0"),
        (subcircuit, "vout"),
        (subcircuit, "x1.out"),
        ("R1 bus[3] pin 1k\nR2 bus[3] 0 1k", "pin"),
        (".model mpart nmos\nM1 0 gate 0 0 mpart", "gate"),
        (".model qpart npn\nQ1 0 0 0 substrate qpart", "substrate"),
        ("IcbProbe0 pin 0 0", "pin"),
        ("B1 pin 0 I=0", "pin"),
        ("B1 sense 0 V=v(pin)", "pin"),
    ] {
        initialize(cards, present).unwrap_or_else(|error| panic!("{present} in {cards}: {error}"));
    }
}

#[test]
fn an_invalid_rail_name_is_refused_before_spawn() {
    let profile =
        receiver_toml("cmp", 0.5, 0.5).replace("v_ih = 0.5", "v_ih = { supply_relative = 0.6 }");
    let toml = document(&profile, &binding_toml("dut.q", "e2l", "cmp", "nc"))
        .replace("vdd_net = \"vdd\"", "vdd_net = \"v dd\"");
    let error = from_manifest(
        "cosim-bridge-no-such-program",
        "Title\nC1 nc 0 1p",
        &toml,
        &[port("dut.q", PortDirection::Input, 1)],
        &["nc"],
        options(NS),
    )
    .unwrap_err();
    assert_eq!(error, Error::InvalidParameter { parameter: "rails" });
}

/// Tri-state pins drive high through 1 kOhm and low through 100 Ohm.
fn tristate_profile(name: &str, policy: &str, timers: &str) -> String {
    format!(
        "[profiles.{name}]\nkind = \"bidir\"\nmode = \"tri_state\"\n\
         [profiles.{name}.driver]\nv_low = 0.0\nv_high = 1.0\nr_out_low = 100.0\n\
         r_out_high = 1000.0\nr_off = 1.0e9\nc_load = 0.0\nt_rise = 0\nt_fall = 0\n\
         x_policy = \"{policy}\"\n[profiles.{name}.receiver]\nv_il = 0.3\nv_ih = 0.7\n{timers}\n"
    )
}

#[test]
fn bidir_contention_and_faults_preserve_the_drivers_intents() {
    use Logic::{One, Zero, X};

    if !pinned_ngspice() {
        return;
    }
    let profiles = [
        receiver_toml("monitor", 0.3, 0.7),
        tristate_profile("a", "hold_previous", "t_glitch = 0"),
        tristate_profile("b", "fault", "t_glitch = 0"),
    ]
    .concat();
    let bindings = [
        binding_toml("q", "e2l", "monitor", "bus"),
        binding_toml("a", "bidir", "a", "bus"),
        binding_toml("b", "bidir", "b", "bus"),
    ]
    .concat();
    let ports = [
        port("q", PortDirection::Input, 1),
        port("a", PortDirection::Inout, 1),
        port("b", PortDirection::Inout, 1),
    ];
    let mut engine = from_manifest(
        "ngspice",
        "Bus with pull-up\nVdd vdd 0 1\nRpull vdd bus 2k",
        &document(&profiles, &bindings),
        &ports,
        &["bus"],
        options(5 * NS),
    )
    .unwrap();
    let fault = Error::UnknownLogic {
        binding: 2,
        port: "b".into(),
    };
    // A failed initial batch must leave A released. X holds that stamp.
    assert_eq!(engine.try_initialize(&[One, X]), Err(fault.clone()));
    engine.try_initialize(&[X, Zero]).unwrap();
    let released = (1.0 / 2000.0) / (1.0 / 2000.0 + 1.0 / 100.0 + 1.0e-9);
    assert!((voltage(&mut engine, 0) - released).abs() < VOLTAGE_TOLERANCE_V);
    advance_through(&mut engine, NS);
    engine.try_apply_outputs(NS, &[One, Zero]).unwrap();
    advance_through(&mut engine, 2 * NS);
    // A drives high, B drives low and the pull-up also sources current.
    let pull_high = 1.0 / 2000.0 + 1.0 / 1000.0;
    let contention = pull_high / (pull_high + 1.0 / 100.0);
    assert!((voltage(&mut engine, 0) - contention).abs() < VOLTAGE_TOLERANCE_V);
    assert_eq!(engine.comparator_levels(), [Zero; 3]);
    // A's rejected low intent must change neither the circuit nor the
    // driver's held target when the caller retries the batch.
    assert_eq!(engine.try_apply_outputs(2 * NS, &[Zero, X]), Err(fault));
    engine.try_apply_outputs(2 * NS, &[X, Zero]).unwrap();
    advance_through(&mut engine, 3 * NS);
    assert!((voltage(&mut engine, 0) - contention).abs() < VOLTAGE_TOLERANCE_V);
}

#[test]
fn bidir_fixed_thresholds_apply_grace_glitch_and_delay() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = from_manifest(
        "ngspice",
        "Linear ramp\nVbus bus 0 PWL(0 0 10n 1)",
        &document(
            &tristate_profile(
                "pin",
                "hold_previous",
                "t_glitch = 3\nt_x_grace = 2\ndelay = 1",
            ),
            &binding_toml("pin", "bidir", "pin", "bus"),
        ),
        &[port("pin", PortDirection::Inout, 1)],
        &["bus"],
        options(12 * NS),
    )
    .unwrap();
    let mut script = Scripted::new(vec![(0, vec![Logic::Z])]);
    Coordinator::new(CoordinatorOptions::default())
        .run_to(&mut script, &mut engine, 12 * NS)
        .unwrap();
    // The 0.3–0.7 V band is entered just after 3 ns and left at 7 ns.
    // X follows 2 ns of grace, high follows 3 ns of glitch filtering,
    // and both are delivered after another 1 ns of output delay.
    // Allow a tick for rounding the linear crossing.
    assert_eq!(script.inputs.len(), 3, "{:?}", script.inputs);
    for ((tick, levels), (expected, level)) in script.inputs.iter().zip([
        (0, Logic::Zero),
        (6 * NS + 1, Logic::X),
        (11 * NS, Logic::One),
    ]) {
        assert!(tick.abs_diff(expected) <= 1, "{:?}", script.inputs);
        assert_eq!(levels, &[level]);
    }
}

/// A receiver with equal thresholds reads low at equality: a node an ideal
/// source holds at the threshold is low on the manifest path, where the
/// `Drive` path's comparator reads it high, and a node that rises to the
/// threshold and stays there never crosses, where the comparator's does.
#[test]
fn an_equal_threshold_receiver_reads_low_at_equality() {
    if !pinned_ngspice() {
        return;
    }
    let toml = document(
        &format!(
            "{}{}{}",
            receiver_toml("cmp", 0.5, 0.5),
            receiver_toml("band", 0.5, 0.7),
            receiver_toml("ramp", 0.5, 0.5)
        ),
        &format!(
            "{}{}{}",
            binding_toml("dut.a", "e2l", "cmp", "a"),
            binding_toml("dut.b", "e2l", "band", "b"),
            binding_toml("dut.p", "e2l", "ramp", "p")
        ),
    );
    let ports = [
        port("dut.a", PortDirection::Input, 1),
        port("dut.b", PortDirection::Input, 1),
        port("dut.p", PortDirection::Input, 1),
    ];
    let nodes = ["a", "b", "p"];
    let netlist = "At the threshold\nVa a 0 0.5\nVb b 0 0.6\n\
                   Vp p 0 PWL(0 0 1n 0 2n 0.5 5n 0.5)\nVdrive d 0 0\nR1 d 0 1k";
    let mut engine = from_manifest("ngspice", netlist, &toml, &ports, &nodes, options(5 * NS))
        .unwrap_or_else(|error| panic!("the child could not start: {error}"));
    engine.try_initialize(&[]).unwrap();
    let volts = last_sample(&mut engine).volts;
    assert_eq!(
        volts[0], 0.5,
        "the ideal source holds node a at the threshold"
    );
    assert!((volts[1] - 0.6).abs() < 1e-12, "{volts:?}");
    assert_eq!(volts[2], 0.0);
    assert_eq!(
        engine.comparator_levels(),
        [Logic::Zero, Logic::X, Logic::Zero]
    );
    // The ramp reaches 0.5 V at 2 ns and stays: never above the threshold,
    // it is no crossing, and the receiver stays low.
    assert!(advance_through(&mut engine, 5 * NS).is_empty());
    assert_eq!(
        engine.comparator_levels(),
        [Logic::Zero, Logic::X, Logic::Zero]
    );
    assert_eq!(voltage(&mut engine, 2), 0.5);
    engine.shutdown(Duration::from_secs(5)).unwrap();

    // The `Drive` path's comparator gives equality to the high side: node
    // `a` reads high at the operating point, and a comparator that re-arms
    // its fall on the very threshold it stands on is the chatter the module
    // docs name, so the ramp is watched alone for its crossing.
    let spawn = |comparators: Vec<Comparator>| {
        let mut engine = NgspiceEngine::spawn(
            "ngspice",
            netlist,
            drive(0.0),
            comparators,
            &["a".to_owned(), "b".to_owned(), "p".to_owned()],
            options(5 * NS),
        )
        .unwrap_or_else(|error| panic!("{error}"));
        engine.try_initialize(&[Logic::Zero]).unwrap();
        engine
    };
    let engine = spawn(vec![comparator("a", 0.5, 0.5)]);
    assert_eq!(engine.comparator_levels(), [Logic::One]);
    engine.shutdown(Duration::from_secs(5)).unwrap();
    let mut engine = spawn(vec![comparator("p", 0.5, 0.5)]);
    assert_eq!(engine.comparator_levels(), [Logic::Zero]);
    let step = engine.try_advance(0, 5 * NS).unwrap();
    assert_eq!(step.crossings.len(), 1);
    assert!(
        (step.reached_fs as f64 - 2.0 * NS as f64).abs() <= TIME_TOLERANCE_FS,
        "the comparator's crossing lands at {} fs",
        step.reached_fs
    );
    assert_eq!(engine.comparator_levels(), [Logic::One]);
    engine.shutdown(Duration::from_secs(5)).unwrap();
}

#[test]
fn a_strict_rise_lands_after_equality_for_either_horizon() {
    if !pinned_ngspice() {
        return;
    }
    let toml = document(
        &receiver_toml("cmp", 0.5, 0.5),
        &binding_toml("dut.q", "e2l", "cmp", "p"),
    );
    for first_horizon in [1000, 1001, 2000] {
        let mut engine = from_manifest(
            "ngspice",
            "Ascending ramp\nVp p 0 PWL(0 0 2p 1)",
            &toml,
            &[port("dut.q", PortDirection::Input, 1)],
            &["p"],
            Options {
                max_step_fs: 5,
                ..options(2000)
            },
        )
        .unwrap();
        engine.try_initialize(&[]).unwrap();
        let mut step = engine.try_advance(0, first_horizon).unwrap();
        if first_horizon == 1000 {
            assert_eq!(step.reached_fs, 1000);
            assert!(step.crossings.is_empty());
            assert_eq!(voltage(&mut engine, 0), 0.5);
            assert_eq!(engine.comparator_levels(), [Logic::Zero]);
            step = engine.try_advance(1000, 2000).unwrap();
        }
        assert_eq!(step.reached_fs, 1001, "first horizon {first_horizon}");
        assert_eq!(step.crossings.len(), 1);
        assert_eq!(step.crossings[0].comparator, 0);
        assert!(voltage(&mut engine, 0) > 0.5);
        assert_eq!(engine.comparator_levels(), [Logic::One]);
    }
}

#[test]
fn a_strict_rise_is_checked_against_the_replayed_solution() {
    if !pinned_ngspice() {
        return;
    }
    let toml = document(
        &receiver_toml("cmp", 0.5, 0.5),
        &binding_toml("dut.q", "e2l", "cmp", "p"),
    );
    // v(p) = (t / 1 ps)^2. A secant interpolation on this convex ramp
    // underestimates the crossing time. The first tick above 0.5 V is 708 fs.
    let mut engine = from_manifest(
        "ngspice",
        "Quadratic ramp\nBp p 0 V=(time*1e12)^2",
        &toml,
        &[port("dut.q", PortDirection::Input, 1)],
        &["p"],
        Options {
            max_step_fs: 100,
            ..options(2000)
        },
    )
    .unwrap();
    engine.try_initialize(&[]).unwrap();
    let step = engine.try_advance(0, 2000).unwrap();
    assert_eq!(step.reached_fs, 708);
    assert_eq!(step.crossings.len(), 1);
    assert!(voltage(&mut engine, 0) > 0.5);
    assert_eq!(engine.comparator_levels(), [Logic::One]);
    assert!(engine.statistics().replays > 1);
}
