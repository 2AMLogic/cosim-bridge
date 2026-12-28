//! Receivers with timers behind [`NgspiceEngine::from_manifest`], live
//! against `ngspice`.
//!
//! The scripted cases drive a node straight from a piecewise linear source,
//! so the waveform is known exactly: the prediction is an [`E2lReceiver`]
//! sampled at every femtosecond of that ideal waveform, and the bridge must
//! show the digital side the same levels at the same ticks. Every ramp takes
//! 1000 fs between rails chosen so that no threshold is reached on a whole
//! tick, which keeps the expected ticks clear of floating-point rounding.
//!
//! A paused and resumed child places no time point at the corners of a
//! netlist source (`src/ngspice.rs`, limits), so the digital side here has an
//! event at every corner: the child stops there and the ramp it solves is the
//! one written.
//!
//! The last case filters the source through an RC and compares with an
//! independent batch run of the same circuit, whose recorded waveform is
//! given to the same receivers (tolerance [`LIVE_TOLERANCE_FS`]).

#[path = "common/oracle.rs"]
mod oracle;
#[path = "common/rawfile.rs"]
#[allow(dead_code)]
mod rawfile;

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::e2l::{E2lReceiver, Parameters, Sample, Threshold};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{Error, NgspiceEngine, Options, Statistics};
use cosim_bridge::scheduler::{
    AnalogEngine, Coordinator, DigitalEngine, DigitalStatus, Options as CoordinatorOptions,
};
use oracle::{required_ngspice, run_stage, unique_dir};
use std::collections::VecDeque;
use std::num::NonZeroU64;
use std::time::Duration;

const PS: u64 = 1_000;
const MAX_STEP_FS: u64 = 5 * PS;
const RAMP_FS: u64 = 1_000;
const TIMEOUT: Duration = Duration::from_secs(60);

/// The live case's tolerance. The oracle's receivers see the waveform at its
/// time points alone, at most 1 ps apart, so a region change, and every timer
/// it arms, is up to 1 ps late there. The bridge's interpolation error,
/// `h^2 / (8 tau)` at a 5 ps step and a 50 ps time constant, is 63 fs, and
/// the rest of the second picosecond covers the two runs' solver error.
const LIVE_TOLERANCE_FS: u64 = 2 * PS;

fn pinned_ngspice() -> bool {
    required_ngspice(Some("ngspice-47"), TIMEOUT, "the timer cases cannot run").is_some()
}

/// A receiver with fixed thresholds and its timers.
#[derive(Clone, Copy)]
struct Receiver {
    v_il: f64,
    v_ih: f64,
    t_glitch: u64,
    t_x_grace: Option<u64>,
    delay: u64,
}

const BAND: Receiver = Receiver {
    v_il: 1.0,
    v_ih: 2.0,
    t_glitch: 0,
    t_x_grace: None,
    delay: 0,
};

impl Receiver {
    fn module(self) -> E2lReceiver {
        E2lReceiver::new(Parameters {
            v_il: Threshold::Fixed(self.v_il),
            v_ih: Threshold::Fixed(self.v_ih),
            t_glitch: self.t_glitch,
            t_x_grace: self.t_x_grace,
            delay: self.delay,
        })
        .unwrap()
    }
}

/// A manifest with one receiver per bit of `q`, all on node `n`, with times
/// in femtoseconds.
fn manifest(receivers: &[Receiver]) -> Manifest {
    let mut text = "timescale = \"1fs\"\nstop_time = 10000000\n\n[[supply_domains]]\n\
                    name = \"core\"\nnominal_voltage = 3.0\nvdd_net = \"vdd\"\n\
                    vss_net = \"vss\"\n\n"
        .to_owned();
    for (bit, receiver) in receivers.iter().enumerate() {
        let Receiver {
            v_il,
            v_ih,
            t_glitch,
            t_x_grace,
            delay,
        } = receiver;
        let grace = t_x_grace.map_or(String::new(), |grace| format!("t_x_grace = {grace}\n"));
        text.push_str(&format!(
            "[profiles.r{bit}]\nkind = \"e2l\"\nv_il = {v_il:?}\nv_ih = {v_ih:?}\n\
             t_glitch = {t_glitch}\ndelay = {delay}\n{grace}\n\
             [[bindings]]\ndigital_port = \"q\"\nbits = \"{bit}:{bit}\"\ndirection = \"e2l\"\n\
             profile = \"r{bit}\"\nanalog_node = \"n\"\nsupply_domain = \"core\"\n\n"
        ));
    }
    Manifest::from_toml(&text, Limits::default()).expect("the manifest should be accepted")
}

fn engine(netlist: &str, receivers: &[Receiver], max_step_fs: u64, stop_fs: u64) -> NgspiceEngine {
    let manifest = manifest(receivers);
    let ports = [Port {
        name: "q".to_owned(),
        direction: PortDirection::Input,
        width: receivers.len() as u32,
    }];
    let boundary = Boundary::bind(&manifest, &ports, &["n"], Limits::default())
        .unwrap_or_else(|report| panic!("the manifest should bind: {:?}", report.diagnostics));
    let options = Options {
        max_step_fs,
        stop_fs,
        timeout: TIMEOUT,
    };
    NgspiceEngine::from_manifest("ngspice", netlist, &manifest, boundary, &["n"], options)
        .unwrap_or_else(|error| panic!("the child could not start: {error}"))
}

/// A source that starts at `start_v` and ramps to each next voltage from its
/// tick: the corners of a piecewise linear waveform.
fn corners(start_v: f64, ramps: &[(u64, f64)]) -> Vec<(u64, f64)> {
    let mut corners = vec![(0, start_v)];
    let mut volts = start_v;
    for &(at_fs, to_v) in ramps {
        corners.push((at_fs, volts));
        corners.push((at_fs + RAMP_FS, to_v));
        volts = to_v;
    }
    corners
}

fn pwl(corners: &[(u64, f64)]) -> String {
    let points: Vec<String> = corners
        .iter()
        .map(|(at_fs, volts)| format!("{at_fs}f {volts}"))
        .collect();
    format!("PWL({})", points.join(" "))
}

/// The ideal waveform at `at_fs`.
fn waveform(corners: &[(u64, f64)], at_fs: u64) -> f64 {
    let after = corners.partition_point(|&(corner_fs, _)| corner_fs <= at_fs);
    let (t0, v0) = corners[after - 1];
    match corners.get(after) {
        None => v0,
        Some(&(t1, v1)) => v0 + (v1 - v0) * (at_fs - t0) as f64 / (t1 - t0) as f64,
    }
}

/// The level changes after tick zero, one list per tick at which any of the
/// receivers changes, as the digital side is given them.
type Batches = Vec<(u64, Vec<Logic>)>;

/// The connect module's own answer for `samples`, ticks in order with the
/// voltage at each, the first at tick zero; then run to `stop_fs`.
fn predicted(
    receivers: &[Receiver],
    samples: impl Iterator<Item = (u64, f64)>,
    stop_fs: u64,
) -> (Vec<Logic>, Batches) {
    let sample = |v_in| Sample {
        v_in,
        v_dd: 3.0,
        v_ss: 0.0,
    };
    let mut samples = samples.peekable();
    let (_, first) = samples.next().expect("an operating point");
    let mut events: Vec<(u64, usize, Logic)> = Vec::new();
    let mut initial = Vec::new();
    let mut modules: Vec<E2lReceiver> = receivers.iter().map(|r| r.module()).collect();
    for module in &mut modules {
        module.initialize(sample(first)).unwrap();
        initial.push(module.output());
    }
    for (at_fs, volts) in samples.take_while(|&(at_fs, _)| at_fs <= stop_fs) {
        for (bit, module) in modules.iter_mut().enumerate() {
            module
                .sample(at_fs, sample(volts), |tick, level| {
                    events.push((tick, bit, level))
                })
                .unwrap();
        }
    }
    for (bit, module) in modules.iter_mut().enumerate() {
        module
            .advance_to(stop_fs, |tick, level| events.push((tick, bit, level)))
            .unwrap();
    }
    events.sort_by_key(|&(tick, bit, _)| (tick, bit));
    let mut levels = initial.clone();
    let mut batches: Batches = Vec::new();
    for (tick, bit, level) in events {
        levels[bit] = level;
        match batches.last_mut() {
            Some(last) if last.0 == tick => last.1.clone_from(&levels),
            _ => batches.push((tick, levels.clone())),
        }
    }
    (initial, batches)
}

/// A digital side that drives nothing, has an event at each corner of the
/// source and records what it is shown.
struct Watcher {
    corners: VecDeque<u64>,
    shown: Batches,
}

impl DigitalEngine for Watcher {
    fn next_event_fs(&self) -> Option<u64> {
        self.corners.front().copied()
    }

    fn run_until(&mut self, until_fs: u64, _: impl FnMut(u64)) -> DigitalStatus {
        while self.corners.front().is_some_and(|&at_fs| at_fs <= until_fs) {
            self.corners.pop_front();
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.shown.push((at_fs, inputs.to_vec()));
    }

    fn outputs(&self) -> Vec<Logic> {
        Vec::new()
    }
}

/// Run `netlist` through the coordinator and return the initial levels, the
/// later batches and the child's counters.
fn bridged(
    netlist: &str,
    corners: &[(u64, f64)],
    receivers: &[Receiver],
    precision_fs: u64,
    stop_fs: u64,
) -> (Vec<Logic>, Batches, Statistics) {
    let mut analog = engine(netlist, receivers, MAX_STEP_FS, stop_fs);
    let mut digital = Watcher {
        corners: corners
            .iter()
            .map(|&(at_fs, _)| at_fs)
            .filter(|&at_fs| at_fs > 0)
            .collect(),
        shown: Vec::new(),
    };
    let options = CoordinatorOptions {
        precision_fs: NonZeroU64::new(precision_fs).unwrap(),
        ..CoordinatorOptions::default()
    };
    Coordinator::new(options)
        .run_to(&mut digital, &mut analog, stop_fs)
        .unwrap_or_else(|error| panic!("the live run failed: {error}"));
    let statistics = analog.statistics();
    assert_eq!(statistics.replay_mismatches, 0);
    // A receiver at `x` from the start is not news to the digital side.
    let mut batches = digital.shown;
    let initial = match batches.first() {
        Some((0, _)) => batches.remove(0).1,
        _ => vec![Logic::X; receivers.len()],
    };
    (initial, batches, statistics)
}

/// The scripted case: the bridge shows what the connect module predicts for
/// the ideal waveform, and returns those batches.
fn check(start_v: f64, ramps: &[(u64, f64)], receivers: &[Receiver], stop_fs: u64) -> Batches {
    let corners = corners(start_v, ramps);
    let netlist = format!("A scripted node\nV1 n 0 {}\nR1 n 0 1k", pwl(&corners));
    let ideal = (0..=stop_fs).map(|at_fs| (at_fs, waveform(&corners, at_fs)));
    let (initial, batches) = predicted(receivers, ideal, stop_fs);
    let (shown_initial, shown, statistics) = bridged(&netlist, &corners, receivers, 1, stop_fs);
    assert_eq!(shown_initial, initial, "the operating point");
    assert_eq!(shown, batches, "{statistics:?}");
    assert!(statistics.replays > 0, "{statistics:?}");
    let again = bridged(&netlist, &corners, receivers, 1, stop_fs);
    assert_eq!(again, (shown_initial, shown, statistics), "a second run");
    batches
}

fn one_bit(batches: &[(u64, Logic)]) -> Batches {
    batches
        .iter()
        .map(|&(tick, level)| (tick, vec![level]))
        .collect()
}

#[test]
fn a_pulse_is_filtered_by_its_length_against_t_glitch() {
    if !pinned_ngspice() {
        return;
    }
    const G: u64 = 50 * PS;
    // A rise from 100 ps is high from 100_667 fs, a fall from `u` leaves the
    // high region at `u + 334`: the pulse is `u - 100_333` fs long.
    for (excess, expected) in [(-1_i64, false), (0, false), (1, true)] {
        let fall = (100 * PS + 333 + G).checked_add_signed(excess).unwrap();
        let batches = check(
            0.0,
            &[(100 * PS, 3.0), (fall, 0.0)],
            &[Receiver {
                t_glitch: G,
                ..BAND
            }],
            300 * PS,
        );
        let accepted = one_bit(&[(100_667 + G, Logic::One), (fall + 667 + G, Logic::Zero)]);
        let expected = if expected { accepted } else { Vec::new() };
        assert_eq!(batches, expected, "t_glitch{excess:+} fs");
    }
}

#[test]
fn an_excursion_into_the_band_is_measured_against_t_x_grace() {
    if !pinned_ngspice() {
        return;
    }
    const W: u64 = 50 * PS;
    // From 3 V to 1.5 V at 100 ps leaves the high region at 100_667 fs; the
    // way back from `b` reaches it at `b + 334`.
    for (excess, expected) in [(-1_i64, false), (0, false), (1, true)] {
        let back = (100 * PS + 333 + W).checked_add_signed(excess).unwrap();
        let batches = check(
            3.0,
            &[(100 * PS, 1.5), (back, 3.0)],
            &[Receiver {
                t_x_grace: Some(W),
                ..BAND
            }],
            300 * PS,
        );
        let accepted = one_bit(&[(100_667 + W, Logic::X), (back + 334, Logic::One)]);
        let expected = if expected { accepted } else { Vec::new() };
        assert_eq!(batches, expected, "t_x_grace{excess:+} fs");
    }
    // Without a window the excursion shows for as long as it lasts, from
    // either region.
    let zero = Receiver {
        t_x_grace: Some(0),
        ..BAND
    };
    assert_eq!(
        check(3.0, &[(100 * PS, 1.5), (150 * PS, 3.0)], &[zero], 300 * PS),
        one_bit(&[(100_667, Logic::X), (150_334, Logic::One)])
    );
    assert_eq!(
        check(0.0, &[(100 * PS, 1.5), (150 * PS, 0.0)], &[zero], 300 * PS),
        one_bit(&[(100_667, Logic::X), (150_334, Logic::Zero)])
    );
}

#[test]
fn an_edge_that_stays_between_the_thresholds_becomes_unknown() {
    if !pinned_ngspice() {
        return;
    }
    let receiver = Receiver {
        t_glitch: 20 * PS,
        t_x_grace: Some(70 * PS),
        ..BAND
    };
    assert_eq!(
        check(0.0, &[(100 * PS, 1.5)], &[receiver], 300 * PS),
        one_bit(&[(100_667 + 70 * PS, Logic::X)])
    );
}

#[test]
fn delayed_changes_are_in_flight_across_replays() {
    if !pinned_ngspice() {
        return;
    }
    // Two receivers on one node: a band receiver with all three timers and
    // a delayed comparator. Each pulse ends 50 ps after it starts, inside
    // the 200 ps delay, so two changes are in flight while later crossings
    // are located by replay.
    let receivers = [
        Receiver {
            t_glitch: 10 * PS,
            t_x_grace: Some(30 * PS),
            delay: 200 * PS,
            ..BAND
        },
        Receiver {
            v_il: 1.25,
            v_ih: 1.25,
            delay: 180 * PS,
            ..BAND
        },
    ];
    let ramps = [
        (100 * PS, 3.0),
        (150 * PS, 0.0),
        (220 * PS, 3.0),
        (260 * PS, 1.5),
        (330 * PS, 0.0),
    ];
    let batches = check(0.0, &ramps, &receivers, 700 * PS);
    assert_eq!(batches.len(), 9, "{batches:?}");
    // On a coarser grid each change arrives at the first grid tick at or
    // after its own.
    let corners = corners(0.0, &ramps);
    let netlist = format!("A scripted node\nV1 n 0 {}\nR1 n 0 1k", pwl(&corners));
    let (_, coarse, _) = bridged(&netlist, &corners, &receivers, PS, 700 * PS);
    let rounded: Batches = batches
        .iter()
        .map(|(tick, levels)| (tick.div_ceil(PS) * PS, levels.clone()))
        .collect();
    assert_eq!(coarse, rounded);
}

#[test]
fn a_direct_advance_stops_at_the_deadline_and_a_close_one_is_an_error() {
    if !pinned_ngspice() {
        return;
    }
    let netlist = format!(
        "A scripted node\nV1 n 0 {}\nR1 n 0 1k",
        pwl(&corners(0.0, &[(100 * PS, 3.0)]))
    );
    // A later horizon than the deadline ends at the deadline.
    let mut analog = engine(
        &netlist,
        &[Receiver { delay: 7, ..BAND }],
        MAX_STEP_FS,
        300 * PS,
    );
    analog.try_initialize(&[]).unwrap();
    analog.try_advance(0, 100 * PS).unwrap();
    while analog.now_fs() < 100_667 {
        analog.try_advance(analog.now_fs(), 101 * PS).unwrap();
    }
    assert_eq!(analog.next_wakeup_fs(), Some(100_674));
    let step = analog.try_advance(100_667, 300 * PS).unwrap();
    assert_eq!(step.reached_fs, 100_674);
    assert_eq!(analog.comparator_levels(), [Logic::One]);

    // At a 1 ns step the child cannot stop 7 fs on, wherever it dates the
    // crossing that arms the delay.
    let mut analog = engine(
        &netlist,
        &[Receiver {
            v_il: 1.5,
            v_ih: 1.5,
            delay: 7,
            ..BAND
        }],
        1_000 * PS,
        3_000 * PS,
    );
    analog.try_initialize(&[]).unwrap();
    let error = loop {
        if let Err(error) = analog.try_advance(analog.now_fs(), 3_000 * PS) {
            break error;
        }
        assert_eq!(analog.comparator_levels(), [Logic::Zero]);
    };
    let from_fs = analog.now_fs();
    assert_eq!(
        error,
        Error::IntervalTooShort {
            from_fs,
            until_fs: from_fs + 7,
            min_interval_fs: 150,
        }
    );
    assert_eq!(analog.comparator_levels(), [Logic::Zero]);
}

#[test]
fn the_bridge_agrees_with_receivers_run_over_a_recorded_waveform() {
    if !pinned_ngspice() {
        return;
    }
    let receivers = [
        Receiver {
            v_il: 0.9,
            v_ih: 2.1,
            t_glitch: 40 * PS,
            t_x_grace: Some(120 * PS),
            delay: 250 * PS,
        },
        Receiver {
            v_il: 1.5,
            v_ih: 1.5,
            delay: 90 * PS,
            ..BAND
        },
    ];
    // Through a 50 ps RC: a long pulse, a glitch, a level held in the band
    // and a fall out of it.
    let ramps = [
        (100 * PS, 3.0),
        (400 * PS, 0.0),
        (700 * PS, 3.0),
        (780 * PS, 0.0),
        (1_100 * PS, 1.5),
        (1_600 * PS, 0.0),
    ];
    let stop_fs = 2_200 * PS;
    let corners = corners(0.0, &ramps);
    let circuit = format!(
        "A filtered node\nV1 in 0 {}\nR1 in n 1k\nC1 n 0 50f",
        pwl(&corners)
    );

    let dir = unique_dir("ngspice", "timers");
    let deck = format!(
        "{circuit}\n.tran 1p {stop_fs}f 0 1p\n.control\nset filetype=binary\nrun\n\
         write out.raw v(n)\n.endc\n.end\n"
    );
    std::fs::write(dir.join("deck.cir"), deck).unwrap();
    run_stage(&dir, "ngspice", &["-b", "deck.cir"], "run.log", TIMEOUT)
        .unwrap_or_else(|error| panic!("{error}"));
    let raw = rawfile::read_raw(&std::fs::read(dir.join("out.raw")).unwrap(), "n").unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
    let recorded = raw
        .times_s
        .iter()
        .zip(&raw.volts)
        .map(|(time_s, &volts)| ((time_s * 1.0e15).round() as u64, volts));
    let (initial, expected) = predicted(&receivers, recorded, stop_fs);

    let (shown_initial, shown, statistics) = bridged(&circuit, &corners, &receivers, 1, stop_fs);
    assert_eq!(shown_initial, initial);
    let levels = |batches: &Batches| batches.iter().map(|b| b.1.clone()).collect::<Vec<_>>();
    assert_eq!(levels(&shown), levels(&expected), "{shown:?} {expected:?}");
    assert!(
        shown.iter().any(|(_, levels)| levels[0] == Logic::X),
        "the case reaches an unknown level: {shown:?}"
    );
    let mut max_error_fs = 0;
    for ((shown_fs, _), (expected_fs, _)) in shown.iter().zip(&expected) {
        let error_fs = shown_fs.abs_diff(*expected_fs);
        max_error_fs = max_error_fs.max(error_fs);
        assert!(
            error_fs <= LIVE_TOLERANCE_FS,
            "{shown_fs} fs in the bridge, {expected_fs} fs over the recorded waveform"
        );
    }
    assert!(statistics.replays > 0, "{statistics:?}");
    eprintln!(
        "receiver timers: {} batches within {max_error_fs} fs; {statistics:?}",
        shown.len()
    );
}
