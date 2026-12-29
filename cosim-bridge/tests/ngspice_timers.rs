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
//! The digital side here has no events. The engine requests a solved point
//! at each source's first corner and the child keeps the later ones
//! (`src/ngspice.rs`, limits), so the ramps it solves are the ones written.
//!
//! One case filters the source through an RC and compares with an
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
use cosim_bridge::ngspice::{Comparator, Drive, Error, NgspiceEngine, Options, Statistics};
use cosim_bridge::scheduler::{
    AnalogEngine, Coordinator, DigitalEngine, DigitalStatus, Options as CoordinatorOptions,
};
use oracle::{required_ngspice, run_stage, unique_dir};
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

/// A digital side that drives nothing, has no events and records what it is
/// shown.
#[derive(Default)]
struct Watcher {
    shown: Batches,
}

impl DigitalEngine for Watcher {
    fn next_event_fs(&self) -> Option<u64> {
        None
    }

    fn run_until(&mut self, _: u64, _: impl FnMut(u64)) -> DigitalStatus {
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
    receivers: &[Receiver],
    precision_fs: u64,
    stop_fs: u64,
) -> (Vec<Logic>, Batches, Statistics) {
    let mut analog = engine(netlist, receivers, MAX_STEP_FS, stop_fs);
    let mut digital = Watcher::default();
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
    let (shown_initial, shown, statistics) = bridged(&netlist, receivers, 1, stop_fs);
    assert_eq!(shown_initial, initial, "the operating point");
    assert_eq!(shown, batches, "{statistics:?}");
    assert!(statistics.replays > 0, "{statistics:?}");
    let again = bridged(&netlist, receivers, 1, stop_fs);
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
    let (_, coarse, _) = bridged(&netlist, &receivers, PS, 700 * PS);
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

    let (shown_initial, shown, statistics) = bridged(&circuit, &receivers, 1, stop_fs);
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

/// The coarse maximum step of the corner cases, at which the child drops a
/// time stop less than 15 fs ahead.
const COARSE_FS: u64 = 100 * PS;
const COMPARATOR: Receiver = Receiver {
    v_il: 1.5,
    v_ih: 1.5,
    ..BAND
};

/// Run `netlist` at the coarse step and check the level changes against
/// `expected` ticks to within `tolerance_fs`.
fn crossings_at(netlist: &str, expected: &[u64], tolerance_fs: u64) -> Statistics {
    let mut analog = engine(netlist, &[COMPARATOR], COARSE_FS, 2_000 * PS);
    let mut digital = Watcher::default();
    Coordinator::new(CoordinatorOptions::default())
        .run_to(&mut digital, &mut analog, 2_000 * PS)
        .unwrap_or_else(|error| panic!("the live run failed: {error}"));
    let shown: Vec<u64> = digital
        .shown
        .iter()
        .filter_map(|&(tick, _)| (tick > 0).then_some(tick))
        .collect();
    assert!(
        shown.len() == expected.len()
            && shown
                .iter()
                .zip(expected)
                .all(|(shown, expected)| shown.abs_diff(*expected) <= tolerance_fs),
        "{netlist}: {shown:?}, expected {expected:?}"
    );
    let statistics = analog.statistics();
    assert_eq!(statistics.replay_mismatches, 0);
    statistics
}

#[test]
fn a_crossing_just_after_the_first_corner_of_a_source_is_dated_on_its_ramp() {
    if !pinned_ngspice() {
        return;
    }
    // Each ramp takes 1 ps between 0 V and 3 V and crosses 1.5 V half way:
    // strictly above it on the way up, at it on the way down.
    let pwl = "PWL(0 0 230p 0 231p 3 330p 3 331p 0)";
    for netlist in [
        format!("pwl\nV1 n 0 {pwl}\nR1 n 0 1k"),
        // Corners between whole femtoseconds.
        "fractional\nV1 n 0 PWL(0 0 230000.3f 0 231000.3f 3 330000.3f 3 331000.3f 0)\nR1 n 0 1k"
            .to_owned(),
        "pulse\nV1 n 0 PULSE(0 3 230p 1p 1p 99p 5n)\nR1 n 0 1k".to_owned(),
        "current source\nI1 0 n PWL(0 0 230p 0 231p 3m 330p 3m 331p 0)\nR1 n 0 1k".to_owned(),
        // A parameter and a subcircuit, read from the child's expansion.
        "expanded\n.param td=230p\n.subckt s out\nV1 out 0 PULSE(0 3 {td} 1p 1p 99p 5n)\n\
         .ends\nX1 n s\nR1 n 0 1k"
            .to_owned(),
        // A source listed after 2000 other cards.
        format!(
            "long\n{}V1 n 0 {pwl}\nR1 n 0 1k",
            (0..2000)
                .map(|i| format!("Rx{i} z 0 1k\n"))
                .collect::<String>()
        ),
    ] {
        let statistics = crossings_at(&netlist, &[230_501, 330_500], 1);
        // Replay traverses the same source corner on the way to each crossing.
        assert!(statistics.replays >= 2, "{statistics:?}");
    }
}

#[test]
fn each_source_has_its_own_first_corner() {
    if !pinned_ngspice() {
        return;
    }
    // Two sources in series: a pulse of one, then a pulse of the other.
    let netlist = "two sources\nV1 n m PWL(0 0 230p 0 231p 3 330p 3 331p 0)\n\
                   V2 m 0 PULSE(0 3 730p 1p 1p 99p 5n)\nR1 n 0 1k";
    crossings_at(netlist, &[230_501, 330_500, 730_501, 830_500], 1);
}

#[test]
fn later_periods_of_a_pulse_add_no_pauses() {
    if !pinned_ngspice() {
        return;
    }
    let netlist = "periodic\nV1 n 0 PULSE(0 3 230p 1p 1p 99p 500p)\nR1 n 0 1k";
    let expected: Vec<u64> = (0..4)
        .flat_map(|period| [230_501 + period * 500 * PS, 330_500 + period * 500 * PS])
        .collect();
    crossings_at(netlist, &expected, 1);
}

#[test]
fn a_first_corner_close_to_a_stop_neither_fails_nor_loses_the_stop() {
    if !pinned_ngspice() {
        return;
    }
    // The ramp starts at the corner and crosses 1.5 V 500 fs on. A corner
    // within 15 fs of tick zero, of a horizon on either side of it or of
    // another source's corner is closer than the child can stop.
    let cases: &[(u64, &[u64])] = &[
        (5, &[]),
        (230 * PS, &[20]),
        (230 * PS, &[230 * PS - 20]),
        (230 * PS, &[230 * PS - 5]),
        (230 * PS, &[230 * PS]),
        (230 * PS, &[230 * PS + 5]),
        (230 * PS, &[230 * PS + 20]),
        (230 * PS, &[230 * PS - 5, 230 * PS + 10]),
        (230 * PS, &[229_986, 230_017]),
    ];
    for &(corner, horizons) in cases {
        for offset in [0, 7] {
            let netlist = format!(
                "close\nV1 n 0 PWL(0 0 {corner}f 0 {}f 3)\nR1 n 0 1k\n\
                 V2 m 0 PWL(0 0 {}f 0 900p 1)\nR2 m 0 1k",
                corner + PS,
                corner + offset,
            );
            let mut analog = engine(&netlist, &[COMPARATOR], COARSE_FS, 2_000 * PS);
            analog.try_initialize(&[]).unwrap();
            for &horizon in horizons {
                let step = analog.try_advance(analog.now_fs(), horizon).unwrap();
                assert_eq!(step.reached_fs, horizon, "{corner} {horizons:?}");
            }
            let step = analog.try_advance(analog.now_fs(), 2_000 * PS).unwrap();
            let expected = corner + 501;
            // The bridge can share a nearby horizon's point with a corner.
            // Check the resulting crossing within one minimum interval.
            assert!(
                step.reached_fs.abs_diff(expected) <= 15,
                "{corner} {horizons:?} +{offset}: {} fs",
                step.reached_fs
            );
        }
    }
}

/// A code-driven engine with a separate, grounded DC drive. Only the
/// waveform on node `n` contributes to its crossings.
fn code_engine(circuit: &str, comparators: Vec<Comparator>) -> NgspiceEngine {
    let netlist = format!("drive\n{circuit}\nR1 n 0 1k\nVd d 0 0\nRd d 0 1k");
    let drive = Drive {
        source: "Vd".to_owned(),
        volts_per_count: 1.0,
        unknown_voltage: 0.0,
    };
    let options = Options {
        max_step_fs: COARSE_FS,
        stop_fs: 2_000 * PS,
        timeout: TIMEOUT,
    };
    let mut analog =
        NgspiceEngine::spawn("ngspice", &netlist, drive, comparators, &[], options).unwrap();
    analog.try_initialize(&[Logic::Zero]).unwrap();
    analog
}

fn point_comparator(volts: f64) -> Comparator {
    Comparator {
        node: "n".to_owned(),
        low: volts,
        high: volts,
    }
}

#[test]
fn a_corner_between_close_horizons_preserves_both_landings() {
    if !pinned_ngspice() {
        return;
    }
    // In the first pair the 15 fs minimum would shift the corner one tick
    // forward. The second pair leaves the corner exactly where it is. A
    // 16 fs leg from either point to the second horizon can be dropped.
    for horizons in [[229_986, 230_017], [229_985, 230_016]] {
        let mut analog = code_engine("V1 n 0 PWL(0 0 230000f 0 231000f 3)", vec![]);
        for horizon in horizons {
            let step = analog.try_advance(analog.now_fs(), horizon).unwrap();
            assert_eq!(step.reached_fs, horizon);
            assert!(step.crossings.is_empty());
        }
    }
}

#[test]
fn a_horizon_just_after_a_ramp_from_a_restored_corner_is_reached() {
    if !pinned_ngspice() {
        return;
    }
    // The point restored at 230 ps makes the child keep the ramp's end at
    // 231 ps too, and drop a stop shortly after it.
    for horizon in [231_001, 231_005, 231_014] {
        let mut analog = code_engine("V1 n 0 PWL(0 0 230p 0 231p 3)", vec![]);
        for horizon in [225_000, horizon, 400_000] {
            let step = analog.try_advance(analog.now_fs(), horizon).unwrap();
            assert_eq!(step.reached_fs, horizon);
            assert!(step.crossings.is_empty());
        }
        assert_eq!(analog.statistics().replay_mismatches, 0);
    }
    // A later crossing replays through the leg that reached such a horizon.
    let circuit = "V1 m 0 PWL(0 0 230p 0 231p 3)\nRm m 0 1k\n\
                   V2 n 0 PWL(0 0 600p 0 601p 3)";
    let mut analog = code_engine(circuit, vec![point_comparator(1.5)]);
    for horizon in [225_000, 231_005] {
        let step = analog.try_advance(analog.now_fs(), horizon).unwrap();
        assert_eq!(step.reached_fs, horizon);
    }
    let step = analog.try_advance(231_005, 2_000 * PS).unwrap();
    assert!(
        step.reached_fs.abs_diff(600_500) <= 1,
        "{}",
        step.reached_fs
    );
    let statistics = analog.statistics();
    assert!(statistics.replays >= 1, "{statistics:?}");
    assert_eq!(statistics.replay_mismatches, 0);
}

#[test]
fn a_horizon_close_after_a_corner_keeps_the_crossing_on_its_ramp() {
    if !pinned_ngspice() {
        return;
    }
    // 3 V in 1000 fs from 230 ps reaches 0.03 V at 230010 fs.
    for horizon in [230_011, 230_029, 230_030] {
        let comparator = Comparator {
            node: "n".to_owned(),
            low: 0.02,
            high: 0.03,
        };
        let mut analog = code_engine("V1 n 0 PWL(0 0 230p 0 231p 3)", vec![comparator]);
        let step = analog.try_advance(0, horizon).unwrap();
        assert!(
            step.reached_fs.abs_diff(230_010) <= 1,
            "{horizon}: {}",
            step.reached_fs
        );
        assert_eq!(analog.comparator_levels(), [Logic::One]);
    }
}

#[test]
fn negative_delays_a_period_apart_land_on_the_same_first_falling_edge() {
    if !pinned_ngspice() {
        return;
    }
    for delay in ["-30p", "-530p"] {
        let circuit = format!("V1 n 0 PULSE(0 3 {delay} 1p 1p 99p 500p)");
        let comparator = Comparator {
            node: "n".to_owned(),
            low: 1.4,
            high: 1.6,
        };
        let mut analog = code_engine(&circuit, vec![comparator]);
        assert_eq!(analog.comparator_levels(), [Logic::One]);
        let step = analog.try_advance(0, 2_000 * PS).unwrap();
        // The 1 ps fall begins at 70 ps and reaches 1.4 V after 1600/3 fs.
        assert_eq!(step.reached_fs, 70_534, "{delay}");
        assert_eq!(analog.comparator_levels(), [Logic::Zero]);
    }
}

#[test]
fn the_code_drive_path_reads_pwl_delay_independently_of_terminal_names() {
    if !pinned_ngspice() {
        return;
    }
    let [plain, delayed, renamed] = [
        "V1 n 0 PWL(0 0 230p 0 231p 3)",
        "Vss g 0 0\nV1 n g PWL(0 0 1p 3 100p 3 101p 0) td=230p",
        "Vss td 0 0\nV1 n td PWL(0 0 1p 3 100p 3 101p 0) td=230p",
    ]
    .map(|circuit| {
        let comparator = Comparator {
            node: "n".to_owned(),
            low: 1.5,
            high: 1.5,
        };
        let mut analog = code_engine(circuit, vec![comparator]);
        analog.try_advance(0, 2_000 * PS).unwrap().reached_fs
    });
    assert!(plain.abs_diff(230_500) <= 1, "{plain}");
    assert!(delayed.abs_diff(230_500) <= 1, "{delayed}");
    assert_eq!(renamed, delayed, "renaming the grounded terminal to td");
}
