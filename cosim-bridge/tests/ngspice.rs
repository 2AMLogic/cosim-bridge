//! Black-box check of the three switched-RC fixtures against `ngspice`, run
//! as an external process on the drive history each fixture produced. The
//! closed forms in `switched_rc.rs` validate the coordinator's timing and the
//! in-test plant; replaying the same drive in a second simulator checks the
//! plant voltages and crossing times independently of both.
//!
//! # The deck
//!
//! Each deck is the fixture's circuit with the oracle's own elements: the
//! drive as a `PWL` voltage source, a resistance of 1 kOhm and a capacitor of
//! `tau / R`, charged to the fixture's initial voltage by `ic` under `uic`, so
//! that the oracle solves no operating point. The drive's levels, switching
//! ticks and the stop tick are the bridge run's `drives` and `stop_fs`; its
//! first code is a static stamp from tick zero, as in the bridge. The time
//! constant is the bridge plant's, to a femtosecond.
//!
//! The fixtures step their source ideally, and a simulator's time point is
//! ambiguous at a discontinuity: given a `PWL` with two points at the step's
//! tick, `ngspice` takes the new value there, and the point it lands is off
//! by `h (Vs_new - Vs_old) / (2 tau)` for the step `h` it arrives with, up to
//! 3e-4 V in the PWM filter at a 10 ps step, on ngspice-42 and ngspice-47
//! alike. The comparison therefore gives every drive change a linear ramp of
//! [`RISE_FS`], one tick of the bridge's grid, and runs the bridge plant with
//! the same ramp (`Fixture::run`): the ramp is present on both sides, and the
//! bridge commits a sample at each ramp's end that the comparison checks too.
//!
//! # The run
//!
//! `ngspice -b -r oracle.raw oracle.cir` in a directory of its own under the
//! test target directory, with stdout and stderr in `oracle.log`, under a
//! timeout of [`TIMEOUT`], which the `--version` probe shares. The directory
//! is removed once its rawfile is read, and kept when the oracle fails. The
//! deck's control block forces the binary rawfile. A timeout, a nonzero exit
//! or a missing or unusable rawfile fails the comparison whenever the
//! executable is present.
//!
//! # Sampling and numerical error
//!
//! `.tran` caps the oracle's step at [`MAX_STEP_S`], 10 ps, about a
//! thousandth of each fixture's time constant (9.1 ns to 14.4 ns), and keeps
//! every time point. Two further devices place points where the bridge
//! commits: the drive's `PWL` corners break the step at every ramp's start
//! and end, and a second `PWL` source, 0 V throughout, has a corner at every
//! commit tick, so the oracle lands exactly on each; the stop tick is
//! `tstop`. The comparison reads the capacitor voltage at each of those ticks
//! and fails if a tick has no point or more than one. Under `uic` the oracle
//! writes no point at tick zero: its first point lies at its first step, so
//! the tick-zero voltage is taken back along the segment's exponential from
//! that point, which moves it by no more than that point's own error.
//!
//! On a step of `h` the trapezoidal rule lags the exponential by `h^3 /
//! (12 tau^2)`, so after `T` a solution of steps no larger than `tmax` is off
//! by at most `|Vs - v| (T / tau) (tmax / tau)^2 / 12` at a point `T` into
//! the run and `|Vs - v|` from its source. The largest over the compared
//! points is 2.4e-7 V, at the SAR fixture's last crossing. The comparison's
//! voltage tolerance is [`VOLTAGE_TOLERANCE_V`], 1e-5 V, above that bound by
//! a factor of forty.
//!
//! # Crossings
//!
//! The oracle's crossings are found from its voltages alone, against the
//! fixture's thresholds and armed as the bridge's comparator is: every pair of
//! consecutive points is examined, between commits and during ramps alike, and
//! a pair that reaches the armed threshold from short of it is a crossing,
//! whatever the drive is doing. It is placed by linear interpolation, which on
//! an exponential of time constant `tau` sampled every `h` misses by at most
//! about `h^2 / (8 tau)`, 1.4 fs here; the oracle's voltage error over the
//! slope at the threshold, at most 1e-5 V over 0.25 V / 9.1 ns, adds 0.36 ps in
//! the shallowest case.
//!
//! One crossing may leave no such pair: a feedback reversal cuts the
//! trajectory off at the threshold, and an oracle a little behind never
//! reaches it. Only at a drive change the comparator itself causes (the
//! relaxation oscillator's, from its enabling clock on), where the drive heads
//! to the armed threshold and then turns back, is the oracle run again with the
//! incoming drive held [`CONTINUATION_FS`] past the reversal. The crossing is
//! counted only if that measured trajectory reaches the threshold within the
//! time tolerance of the reversal. Nothing is extrapolated, so a circuit that
//! levels off short of its threshold has not crossed it. Clocked reversals (PWM
//! and SAR) and the stop tick count observed crossings alone.
//!
//! The bridge commits a crossing at the first tick at or after its time, so
//! with a perfect oracle the placed time lies up to 1 fs below the bridge's
//! tick; the time tolerance is [`TIME_TOLERANCE_FS`], 1 ps. Count, order,
//! direction and time of the post-initialization crossings must agree, the PWM
//! filter having none, and the initial comparator state is compared on its own.
//!
//! # Versions
//!
//! The oracle is the `ngspice` on the path; its banner is printed with the
//! observed errors. CI installs the Ubuntu 24.04 package, ngspice-42, and
//! runs these comparisons under [`REQUIRE_NGSPICE`]. Observed on 2026-12-27
//! with `cargo test -p cosim-bridge --test ngspice -- --nocapture`, on an
//! 8-vCPU x86-64 host, with that package and with an ngspice-47 KLU build,
//! both to the same three digits: the largest voltage error was 1.3e-8 V
//! (PWM), 2.7e-8 V (relaxation) and 8.5e-8 V (SAR), and the largest
//! crossing-time error 1.73 fs (relaxation) and 1.36 fs (SAR).
//!
//! # Without the oracle
//!
//! An ordinary run without `ngspice` on the path reports a skip. With
//! `COSIM_BRIDGE_REQUIRE_NGSPICE` set, it fails instead, as CI does, so a
//! missing oracle cannot pass silently. An `ngspice` that is there but cannot
//! be launched, fails its probe or does not answer it in time fails either way.

mod common;

use common::{Control, Fixture, Run};
use std::collections::BTreeSet;
use std::fs::{self, File};
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

const FS_PER_SECOND: f64 = 1.0e15;
const RESISTANCE_OHM: f64 = 1.0e3;
/// The ramp a drive change is given, in the deck and in the bridge plant.
const RISE_FS: u64 = 1;
/// The oracle's largest time step, also its `.tran` step.
const MAX_STEP_S: f64 = 1.0e-11;
const VOLTAGE_TOLERANCE_V: f64 = 1.0e-5;
const TIME_TOLERANCE_FS: f64 = 1_000.0;
/// How far past a feedback reversal the oracle's continuation holds the
/// incoming drive: beyond [`TIME_TOLERANCE_FS`].
const CONTINUATION_FS: u64 = 2_000;
/// A rawfile time point this close to a tick in seconds is on the tick: far
/// above the rounding of a tick's time in seconds and far below the oracle's
/// 0.1 fs steps after a breakpoint.
const TICK_MATCH_S: f64 = 1.0e-19;
const TIMEOUT: Duration = Duration::from_secs(60);
const REQUIRE_NGSPICE: &str = "COSIM_BRIDGE_REQUIRE_NGSPICE";

fn seconds(tick_fs: u64) -> f64 {
    tick_fs as f64 / FS_PER_SECOND
}

/// One constant-source stretch of the drive: the voltage entering it is the
/// oracle's at `entry_fs`, the drive's own tick, and from `start_fs`, the end
/// of the drive change, the source holds `source_v` until `end_fs`.
#[derive(Clone, Copy, Debug)]
struct Segment {
    entry_fs: u64,
    start_fs: u64,
    end_fs: u64,
    source_v: f64,
    /// The source the drive change at `end_fs` turns to; none when the run
    /// stops there with the drive unchanged.
    next_v: Option<f64>,
    /// Whether the comparator causes the drive change at `end_fs`.
    feedback: bool,
}

/// The oracle deck: the circuit and the drive history it replays.
#[derive(Clone, Debug)]
struct Deck {
    name: &'static str,
    tau_fs: f64,
    capacitance_f: f64,
    initial_v: f64,
    drives: Vec<(u64, f64)>,
    /// The bridge's commit ticks, where the oracle must place a point.
    ticks: Vec<u64>,
    stop_fs: u64,
    /// From this tick on the comparator causes the drive changes; none when a
    /// clock causes them all.
    feedback_from_fs: Option<u64>,
    /// Further circuit lines, by which a test makes the oracle's circuit differ.
    extra: String,
}

impl Deck {
    /// The deck replaying `run` of `fixture`, with its capacitor scaled by
    /// `capacitance_scale`: 1 for the fixture's own time constant.
    fn new(name: &'static str, fixture: &Fixture, run: &Run, capacitance_scale: f64) -> Self {
        let plant = &run.plant;
        let drives: Vec<(u64, f64)> = plant
            .drives
            .iter()
            .map(|&(tick_fs, code)| (tick_fs, f64::from(code)))
            .collect();
        assert_eq!(drives[0].0, 0, "the first drive is the stamp at tick zero");
        assert!(drives.windows(2).all(|pair| pair[0].0 < pair[1].0));
        let ticks: BTreeSet<u64> = plant.samples.iter().map(|&(tick_fs, _)| tick_fs).collect();
        Self {
            name,
            tau_fs: plant.tau_fs * capacitance_scale,
            capacitance_f: plant.tau_fs / FS_PER_SECOND / RESISTANCE_OHM * capacitance_scale,
            initial_v: plant.initial_voltage(),
            drives,
            ticks: ticks.into_iter().collect(),
            stop_fs: fixture.stop_fs,
            feedback_from_fs: (fixture.control == Control::Relaxation).then_some(fixture.clock_fs),
            extra: String::new(),
        }
    }

    /// This deck with the drive of segment `k` held past the reversal that
    /// ends it, stopping [`CONTINUATION_FS`] after that.
    fn continued(&self, k: usize) -> Self {
        let mut deck = self.clone();
        deck.stop_fs = self.drives[k + 1].0 + CONTINUATION_FS;
        deck.drives.truncate(k + 1);
        deck
    }

    fn text(&self) -> String {
        let pwl = |points: &[(f64, f64)]| {
            points
                .iter()
                .map(|(time_s, volts)| format!("{time_s:e} {volts:e}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        // The drive: the first code from tick zero, then a ramp out of the
        // code in force at every later tick.
        let mut drive = vec![(0.0, self.drives[0].1)];
        for &(tick_fs, volts) in &self.drives[1..] {
            drive.push((seconds(tick_fs), drive.last().unwrap().1));
            drive.push((seconds(tick_fs + RISE_FS), volts));
        }
        let ticks: Vec<(f64, f64)> = self
            .ticks
            .iter()
            .map(|&tick_fs| (seconds(tick_fs), 0.0))
            .collect();
        format!(
            "Switched RC fixture {} replayed for the oracle\n\
             V1 in 0 PWL({})\n\
             V2 ticks 0 PWL({})\n\
             R1 in nc {RESISTANCE_OHM:e}\n\
             C1 nc 0 {:e} ic={}\n\
             {}\
             .tran {MAX_STEP_S:e} {} 0 {MAX_STEP_S:e} uic\n\
             .control\n\
             set filetype=binary\n\
             run\n\
             .endc\n\
             .end\n",
            self.name,
            pwl(&drive),
            pwl(&ticks),
            self.capacitance_f,
            self.initial_v,
            self.extra,
            seconds(self.stop_fs),
        )
    }

    /// The constant-source stretches of the drive, in order. A drive at the
    /// stop tick changes nothing the run observes and has none.
    fn segments(&self) -> Vec<Segment> {
        self.drives
            .iter()
            .enumerate()
            .filter(|(_, (tick_fs, _))| *tick_fs < self.stop_fs)
            .map(|(k, &(tick_fs, source_v))| Segment {
                entry_fs: tick_fs,
                start_fs: if k == 0 { 0 } else { tick_fs + RISE_FS },
                end_fs: self.drives.get(k + 1).map_or(self.stop_fs, |next| next.0),
                source_v,
                next_v: self.drives.get(k + 1).map(|next| next.1),
                feedback: self.drives.get(k + 1).is_some_and(|next| {
                    self.feedback_from_fs
                        .is_some_and(|from_fs| next.0 >= from_fs)
                }),
            })
            .collect()
    }
}

/// What the comparison reads from the oracle's rawfile: its time points in
/// seconds and the capacitor voltage at each.
#[derive(Debug)]
struct Raw {
    times_s: Vec<f64>,
    volts: Vec<f64>,
}

impl Raw {
    fn len(&self) -> usize {
        self.times_s.len()
    }

    /// The capacitor voltage at `tick_fs`, which exactly one point must hold.
    fn at_tick(&self, tick_fs: u64) -> Result<f64, String> {
        let mut at_tick =
            (0..self.len()).filter(|&i| (self.times_s[i] - seconds(tick_fs)).abs() <= TICK_MATCH_S);
        let first = match at_tick.next() {
            Some(i) => self.volts[i],
            None => return Err(format!("the oracle placed no time point at {tick_fs} fs")),
        };
        match at_tick.next() {
            None => Ok(first),
            Some(_) => Err(format!("the oracle placed two time points at {tick_fs} fs")),
        }
    }
}

fn read_raw(bytes: &[u8]) -> Result<Raw, String> {
    let marker = b"\nBinary:\n";
    let malformed = |what: &str| format!("the rawfile is unusable: {what}");
    let header_end = bytes
        .windows(marker.len())
        .position(|window| window == marker)
        .ok_or_else(|| malformed("it has no binary section"))?;
    let header = std::str::from_utf8(&bytes[..header_end])
        .map_err(|error| malformed(&format!("its header is not UTF-8 ({error})")))?;
    let field = |key: &str| {
        header
            .lines()
            .find_map(|line| line.strip_prefix(key))
            .map(str::trim)
    };
    let plot = field("Plotname:").ok_or_else(|| malformed("it names no plot"))?;
    if plot != "Transient Analysis" {
        return Err(malformed(&format!("it holds a {plot} plot")));
    }
    match field("Flags:") {
        Some("real") => {}
        _ => return Err(malformed("its values are not real")),
    }
    let variables: usize = field("No. Variables:")
        .ok_or_else(|| malformed("it names no variable count"))?
        .parse()
        .map_err(|_| malformed("its variable count is not a number"))?;
    let points: usize = field("No. Points:")
        .ok_or_else(|| malformed("it names no point count"))?
        .parse()
        .map_err(|_| malformed("its point count is not a number"))?;
    let names: Vec<&str> = header
        .split_once("Variables:\n")
        .ok_or_else(|| malformed("it lists no variables"))?
        .1
        .lines()
        .map(|line| line.split_whitespace().nth(1))
        .collect::<Option<_>>()
        .ok_or_else(|| malformed("a variable line has no name"))?;
    if names.len() != variables {
        return Err(malformed(&format!(
            "it lists {} variables for a count of {variables}",
            names.len()
        )));
    }
    let time = names
        .iter()
        .position(|name| *name == "time")
        .ok_or_else(|| malformed("it has no time"))?;
    let node = names
        .iter()
        .position(|name| name.eq_ignore_ascii_case("v(nc)"))
        .ok_or_else(|| malformed("it has no v(nc)"))?;
    let data = &bytes[header_end + marker.len()..];
    let expected = 8 * variables * points;
    if data.len() != expected {
        return Err(malformed(&format!(
            "it holds {} bytes of values, not {expected}",
            data.len()
        )));
    }
    let value = |point: usize, column: usize| {
        let at = 8 * (point * variables + column);
        let mut bytes = [0u8; 8];
        bytes.copy_from_slice(&data[at..at + 8]);
        f64::from_le_bytes(bytes)
    };
    let mut raw = Raw {
        times_s: (0..points).map(|point| value(point, time)).collect(),
        volts: (0..points).map(|point| value(point, node)).collect(),
    };
    if raw.times_s.is_empty() || !raw.times_s[0].is_finite() {
        return Err(malformed("it holds no time point"));
    }
    if raw.times_s.iter().any(|t| !t.is_finite()) || raw.volts.iter().any(|v| !v.is_finite()) {
        return Err(malformed("a value is not finite"));
    }
    if raw.times_s.windows(2).any(|pair| pair[0] >= pair[1]) {
        return Err(malformed("its time points do not increase"));
    }
    raw.times_s.shrink_to_fit();
    raw.volts.shrink_to_fit();
    Ok(raw)
}

/// The oracle's trajectory as the comparison reads it: the rawfile's points
/// behind the tick-zero point that the rawfile omits, placed at tick zero.
#[derive(Debug)]
struct Trace {
    times_s: Vec<f64>,
    volts: Vec<f64>,
    /// The comparator state the trajectory starts in.
    above: bool,
}

impl Trace {
    fn len(&self) -> usize {
        self.times_s.len()
    }

    /// The oracle's trajectory under `uic`, which writes no point at tick
    /// zero: the first point lies at the first step, from which the tick-zero
    /// voltage comes back along the first segment's exponential.
    fn from_raw(raw: &Raw, deck: &Deck, high: f64) -> Result<Self, String> {
        let first = *deck
            .segments()
            .first()
            .ok_or("the deck holds no drive to replay")?;
        let (time_s, volts) = (raw.times_s[0], raw.volts[0]);
        if time_s > seconds(first.end_fs) {
            return Err(format!(
                "the oracle's first point lies at {time_s:e} s, past the first drive change"
            ));
        }
        let source_v = first.source_v;
        let tau_s = deck.tau_fs / FS_PER_SECOND;
        let initial_volts = source_v + (volts - source_v) * (time_s / tau_s).exp();
        let mut times_s = Vec::with_capacity(raw.len() + 1);
        let mut volts = Vec::with_capacity(raw.len() + 1);
        times_s.push(0.0);
        volts.push(initial_volts);
        times_s.extend_from_slice(&raw.times_s);
        volts.extend_from_slice(&raw.volts);
        Ok(Self {
            times_s,
            volts,
            above: initial_volts >= high,
        })
    }

    /// The index of the last point at or before `tick_fs`.
    fn last_at_or_before(&self, tick_fs: u64) -> Option<usize> {
        (0..self.len())
            .rev()
            .find(|&i| self.times_s[i] <= seconds(tick_fs) + TICK_MATCH_S)
    }
}

/// A crossing of the oracle's trajectory: its time in femtoseconds and
/// whether it rises.
#[derive(Clone, Copy, Debug)]
struct Crossing {
    time_fs: f64,
    rising: bool,
}

/// The time in seconds at which the line from `before` to `after`, each a time
/// and a voltage, takes `threshold_v`.
fn interpolate(before: (f64, f64), after: (f64, f64), threshold_v: f64) -> f64 {
    let fraction = (threshold_v - before.1) / (after.1 - before.1);
    before.0 + fraction * (after.0 - before.0)
}

/// Whether the step from `before_v` to `after_v` trips a comparator armed to
/// fall to, or else rise to, `threshold_v`.
fn trips(falling: bool, before_v: f64, after_v: f64, threshold_v: f64) -> bool {
    if falling {
        before_v > threshold_v && after_v <= threshold_v
    } else {
        before_v < threshold_v && after_v >= threshold_v
    }
}

/// The crossings of `trace`, found from measured voltages alone against
/// thresholds `low` and `high`, armed as the bridge's comparator is: a trip arms
/// the other threshold. The drive's `segments` only say where a feedback
/// reversal may have clipped a crossing, and `continuation` then gives the
/// oracle's trajectory with segment `k`'s drive held past its end.
fn oracle_crossings(
    trace: &Trace,
    segments: &[Segment],
    low: f64,
    high: f64,
    mut continuation: impl FnMut(usize) -> Result<Raw, String>,
) -> Result<Vec<Crossing>, String> {
    let tolerance_s = TIME_TOLERANCE_FS / FS_PER_SECOND;
    let mut above = trace.above;
    let mut crossings = Vec::new();
    // The later point of the next pair to examine.
    let mut next = 1;
    for (k, segment) in segments.iter().enumerate() {
        let end_s = seconds(segment.end_fs);
        while next < trace.len() && trace.times_s[next] <= end_s + TICK_MATCH_S {
            let threshold_v = if above { low } else { high };
            let before = (trace.times_s[next - 1], trace.volts[next - 1]);
            let after = (trace.times_s[next], trace.volts[next]);
            if trips(above, before.1, after.1, threshold_v) {
                crossings.push(Crossing {
                    time_fs: interpolate(before, after, threshold_v) * FS_PER_SECOND,
                    rising: !above,
                });
                above = !above;
            }
            next += 1;
        }
        let at = |tick_fs: u64| {
            trace
                .last_at_or_before(tick_fs)
                .filter(|&i| (trace.times_s[i] - seconds(tick_fs)).abs() <= TICK_MATCH_S)
        };
        if at(segment.start_fs).is_none() || at(segment.end_fs).is_none() {
            return Err(format!(
                "the oracle placed no time point at both ends of the drive \
                 from {} to {} fs",
                segment.start_fs, segment.end_fs
            ));
        }
        let entering = trace
            .last_at_or_before(segment.entry_fs)
            .ok_or("the oracle placed no point at a drive change")?;
        let Some(next_v) = segment.next_v.filter(|_| segment.feedback) else {
            continue;
        };
        // A clipped crossing: the drive headed to the armed threshold and the
        // comparator's feedback turned it back.
        let threshold_v = if above { low } else { high };
        let headed = if above {
            segment.source_v < low && low < trace.volts[entering] && next_v > low
        } else {
            trace.volts[entering] < high && high < segment.source_v && next_v < high
        };
        if !headed {
            continue;
        }
        let held = continuation(k)?;
        let reached_s = (1..held.len())
            .filter(|&i| held.times_s[i] > seconds(segment.start_fs))
            .find(|&i| trips(above, held.volts[i - 1], held.volts[i], threshold_v))
            .map(|i| {
                interpolate(
                    (held.times_s[i - 1], held.volts[i - 1]),
                    (held.times_s[i], held.volts[i]),
                    threshold_v,
                )
            });
        if let Some(time_s) = reached_s.filter(|time_s| (time_s - end_s).abs() <= tolerance_s) {
            crossings.push(Crossing {
                time_fs: time_s * FS_PER_SECOND,
                rising: !above,
            });
            above = !above;
        }
    }
    Ok(crossings)
}

/// How close the oracle came: the largest voltage error over the commit
/// ticks and the largest crossing-time error, both within tolerance.
#[derive(Debug)]
struct Agreement {
    ticks: usize,
    max_voltage_error_v: f64,
    crossings: usize,
    max_time_error_fs: f64,
}

/// Compare the bridge run with the oracle's rawfile of its deck, listing
/// every disagreement.
fn compare(run: &Run, deck: &Deck, raw: &Raw) -> Result<Agreement, String> {
    let plant = &run.plant;
    let controller = &run.controller;
    let (low, high) = (plant.low, plant.high);
    let trace = Trace::from_raw(raw, deck, high)?;
    let mut problems = Vec::new();
    let mut max_voltage_error_v: f64 = 0.0;
    let mut voltages = vec![(0, trace.volts[0], plant.initial_voltage())];
    for &(tick_fs, volts) in &plant.samples[1..] {
        match raw.at_tick(tick_fs) {
            Ok(measured) => voltages.push((tick_fs, measured, volts)),
            Err(problem) => problems.push(problem),
        }
    }
    for (tick_fs, measured, expected) in voltages {
        let error_v = (measured - expected).abs();
        max_voltage_error_v = max_voltage_error_v.max(error_v);
        if error_v > VOLTAGE_TOLERANCE_V {
            problems.push(format!(
                "at {tick_fs} fs the oracle's capacitor voltage is {measured:e} V, \
                 the bridge's {expected:e} V: {error_v:e} V apart, over {VOLTAGE_TOLERANCE_V:e} V"
            ));
        }
    }
    let initial = controller.inputs[0];
    if initial != (0, trace.above) {
        problems.push(format!(
            "the oracle starts {} its thresholds, the bridge's comparator {}",
            if trace.above { "above" } else { "below" },
            if initial.1 { "above" } else { "below" }
        ));
    }
    let oracle = oracle_crossings(&trace, &deck.segments(), low, high, |k| {
        run_oracle(deck.name, &deck.continued(k))
    })?;
    let bridge = &controller.inputs[1..];
    let mut max_time_error_fs: f64 = 0.0;
    if oracle.len() != bridge.len() {
        problems.push(format!(
            "the oracle's trajectory crosses {} times, the bridge's comparator {}",
            oracle.len(),
            bridge.len()
        ));
    }
    if oracle
        .windows(2)
        .any(|pair| pair[0].time_fs >= pair[1].time_fs)
    {
        problems.push("the oracle's crossings are not in order".to_owned());
    }
    for (crossing, &(tick_fs, above)) in oracle.iter().zip(bridge) {
        if crossing.rising != above {
            problems.push(format!(
                "the oracle's crossing at {:.3} fs {} while the bridge's comparator at \
                 {tick_fs} fs goes {}",
                crossing.time_fs,
                if crossing.rising { "rises" } else { "falls" },
                if above { "up" } else { "down" }
            ));
        }
        let error_fs = (crossing.time_fs - tick_fs as f64).abs();
        max_time_error_fs = max_time_error_fs.max(error_fs);
        if error_fs > TIME_TOLERANCE_FS {
            problems.push(format!(
                "the oracle crosses at {:.3} fs, the bridge's comparator at {tick_fs} fs: \
                 {error_fs:.3} fs apart, over {TIME_TOLERANCE_FS:e} fs",
                crossing.time_fs
            ));
        }
    }
    if problems.is_empty() {
        Ok(Agreement {
            ticks: plant.samples.len(),
            max_voltage_error_v,
            crossings: oracle.len(),
            max_time_error_fs,
        })
    } else {
        Err(problems.join("\n"))
    }
}

/// Why a bounded command gave no exit status.
#[derive(Debug)]
enum LaunchError {
    Spawn(std::io::Error),
    Timeout(Duration),
}

/// Run `command` to its end, killing it after `timeout`. Its output must not go
/// to a pipe, which nothing here drains.
fn run_bounded(command: &mut Command, timeout: Duration) -> Result<ExitStatus, LaunchError> {
    let mut child = command.spawn().map_err(LaunchError::Spawn)?;
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(status) = child.try_wait().unwrap() {
            return Ok(status);
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            return Err(LaunchError::Timeout(timeout));
        }
        thread::sleep(Duration::from_millis(10));
    }
}

/// A new directory under the test target directory that no other invocation,
/// in this process or another, is using.
fn unique_dir(name: &str) -> PathBuf {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let root = Path::new(env!("CARGO_TARGET_TMPDIR")).join("ngspice");
    fs::create_dir_all(&root).unwrap();
    loop {
        let serial = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = root.join(format!("{name}-{}-{serial}", std::process::id()));
        match fs::create_dir(&dir) {
            Ok(()) => return dir,
            // Left behind by an earlier process that had this one's id.
            Err(error) if error.kind() == ErrorKind::AlreadyExists => {}
            Err(error) => panic!("cannot create {}: {error}", dir.display()),
        }
    }
}

/// Run the oracle on `deck` in its own directory and read its rawfile.
fn run_oracle(name: &str, deck: &Deck) -> Result<Raw, String> {
    let dir = unique_dir(name);
    fs::write(dir.join("oracle.cir"), deck.text()).unwrap();
    let log = File::create(dir.join("oracle.log")).unwrap();
    let status = run_bounded(
        Command::new("ngspice")
            .args(["-b", "-r", "oracle.raw", "oracle.cir"])
            .current_dir(&dir)
            .stdout(Stdio::from(log.try_clone().unwrap()))
            .stderr(Stdio::from(log)),
        TIMEOUT,
    )
    .map_err(|error| match error {
        LaunchError::Spawn(error) => format!("ngspice could not start: {error}"),
        LaunchError::Timeout(timeout) => format!("ngspice did not finish within {timeout:?}"),
    })?;
    let log = fs::read_to_string(dir.join("oracle.log")).unwrap_or_default();
    if !status.success() {
        return Err(format!("ngspice exited with {status}:\n{log}"));
    }
    let bytes = fs::read(dir.join("oracle.raw"))
        .map_err(|error| format!("ngspice wrote no rawfile: {error}"))?;
    let raw = read_raw(&bytes).map_err(|problem| format!("{problem}:\n{log}"))?;
    fs::remove_dir_all(&dir).unwrap();
    Ok(raw)
}

/// Replay `run` of `fixture` through the oracle and compare.
fn check(
    name: &'static str,
    fixture: &Fixture,
    capacitance_scale: f64,
) -> Result<Agreement, String> {
    let run = fixture.run(RISE_FS);
    let deck = Deck::new(name, fixture, &run, capacitance_scale);
    let raw = run_oracle(name, &deck)?;
    compare(&run, &deck, &raw)
}

/// What `program --version` printed, or none when no such executable exists.
/// Every other way of failing to run it is an error.
fn probe(program: &str, args: &[&str], timeout: Duration) -> Result<Option<String>, String> {
    let dir = unique_dir("probe");
    let log = File::create(dir.join("probe.log")).unwrap();
    let outcome = run_bounded(
        Command::new(program)
            .args(args)
            .stdin(Stdio::null())
            .stdout(Stdio::from(log))
            .stderr(Stdio::null()),
        timeout,
    );
    let banner = fs::read(dir.join("probe.log")).unwrap();
    fs::remove_dir_all(&dir).unwrap();
    // A script whose interpreter is missing also reports "not found".
    let on_path = || {
        std::env::var_os("PATH").is_some_and(|path| {
            std::env::split_paths(&path).any(|entry| entry.join(program).is_file())
        })
    };
    match outcome {
        Ok(status) if status.success() => Ok(Some(String::from_utf8_lossy(&banner).into_owned())),
        Ok(status) => Err(format!("{program} exited with {status} when probed")),
        Err(LaunchError::Spawn(error)) if error.kind() == ErrorKind::NotFound && !on_path() => {
            Ok(None)
        }
        Err(LaunchError::Spawn(error)) => Err(format!("{program} could not start: {error}")),
        Err(LaunchError::Timeout(timeout)) => Err(format!(
            "{program} did not answer its probe within {timeout:?}"
        )),
    }
}

/// Whether `ngspice` is on the path, printing its banner when it is. Without
/// it an ordinary run skips; under `COSIM_BRIDGE_REQUIRE_NGSPICE` it fails.
fn oracle_on_path() -> bool {
    let probed =
        probe("ngspice", &["--version"], TIMEOUT).unwrap_or_else(|error| panic!("{error}"));
    let Some(banner) = probed else {
        let message = "ngspice is not installed";
        if std::env::var_os(REQUIRE_NGSPICE).is_some_and(|value| !value.is_empty()) {
            panic!("{message}: {REQUIRE_NGSPICE} is set, so the oracle comparison cannot run");
        }
        eprintln!("skipped: {message}");
        return false;
    };
    let version = banner
        .lines()
        .find(|line| line.contains("ngspice-"))
        .unwrap_or("ngspice of an unknown version");
    eprintln!("oracle: {version}");
    true
}

fn report(name: &str, agreement: &Agreement) {
    eprintln!(
        "{name}: {} commit ticks within {:.1e} V, {} crossings within {:.3} fs",
        agreement.ticks,
        agreement.max_voltage_error_v,
        agreement.crossings,
        agreement.max_time_error_fs
    );
}

#[test]
fn pwm_filter_matches_ngspice() {
    if !oracle_on_path() {
        return;
    }
    let agreement = check("pwm", &Fixture::pwm(), 1.0).unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(agreement.crossings, 0, "the PWM filter has no crossings");
    report("PWM filter", &agreement);
}

#[test]
fn relaxation_feedback_matches_ngspice() {
    if !oracle_on_path() {
        return;
    }
    let agreement =
        check("relaxation", &Fixture::relaxation(), 1.0).unwrap_or_else(|error| panic!("{error}"));
    report("relaxation oscillator", &agreement);
}

#[test]
fn sar_trials_match_ngspice() {
    if !oracle_on_path() {
        return;
    }
    let agreement = check("sar", &Fixture::sar(), 1.0).unwrap_or_else(|error| panic!("{error}"));
    report("SAR converter", &agreement);
}

/// The comparison has teeth: the same fixture against a deck whose time
/// constant differs by one percent fails on the voltages.
#[test]
fn a_deck_with_another_time_constant_fails_the_comparison() {
    if !oracle_on_path() {
        return;
    }
    let problem = check("pwm-wrong-time-constant", &Fixture::pwm(), 1.01)
        .expect_err("a deck with another time constant agreed with the fixture");
    eprintln!("a deck with the time constant scaled by 1.01:\n{problem}");
    assert!(
        problem.contains("capacitor voltage"),
        "the disagreement is not on the voltages:\n{problem}"
    );
}

/// A crossing between commits, with the drive never beyond the threshold: a
/// current pulse the bridge does not have takes the PWM filter past 1 V and
/// back down before the next commit, leaving every commit voltage in agreement.
#[test]
fn an_excursion_between_commits_fails_the_comparison() {
    if !oracle_on_path() {
        return;
    }
    let fixture = Fixture::pwm();
    let run = fixture.run(RISE_FS);
    let mut deck = Deck::new("pwm-excursion", &fixture, &run, 1.0);
    // The second source, 0 V throughout, puts a time point on every corner of
    // the pulse: not every ngspice build breaks its step at a current source's.
    deck.extra = "Iextra 0 nc PWL(0 0 4.999n 0 5.000n 1 5.020n 1 5.021n 0 5.029n 0 \
                  5.030n -0.997922719 5.050n -0.997922719 5.051n 0)\n\
                  Vcorners corners 0 PWL(0 0 4.999n 0 5.000n 0 5.020n 0 5.021n 0 5.029n 0 \
                  5.030n 0 5.050n 0 5.051n 0)\n"
        .to_owned();
    let raw = run_oracle("pwm-excursion", &deck).unwrap_or_else(|error| panic!("{error}"));
    let problem = compare(&run, &deck, &raw).expect_err("an excursion past a threshold agreed");
    assert_eq!(
        problem, "the oracle's trajectory crosses 1 times, the bridge's comparator 0",
        "the disagreement is not the crossing count alone"
    );
}

#[test]
fn a_run_stopped_short_of_its_threshold_has_no_crossing() {
    if !oracle_on_path() {
        return;
    }
    let mut fixture = Fixture::relaxation();
    fixture.stop_fs = 9_999_500;
    let agreement =
        check("relaxation-short", &fixture, 1.0).unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(agreement.crossings, 0);
}

/// A circuit that levels off 3 uV short of the upper threshold, within the
/// voltage tolerance everywhere, never trips the comparator, although each
/// feedback reversal finds it close enough for an ideal RC to have crossed.
#[test]
fn a_circuit_that_levels_off_short_of_its_threshold_fails_the_comparison() {
    if !oracle_on_path() {
        return;
    }
    let fixture = Fixture::relaxation();
    let run = fixture.run(RISE_FS);
    let mut deck = Deck::new("relaxation-clamped", &fixture, &run, 1.0);
    // Time points every 5 fs around each reversal, so the clamp is resolved.
    let corners: String = deck.drives[1..]
        .iter()
        .flat_map(|&(tick_fs, _)| (tick_fs - 300..=tick_fs + 300).step_by(5))
        .map(|tick_fs| format!(" {:e} 0", seconds(tick_fs)))
        .collect();
    deck.extra = format!(
        "Bclip nc 0 I=max(0,V(nc)-0.749997)*1000\n\
         Vcorners corners 0 PWL(0 0{corners})\n"
    );
    let raw = run_oracle(deck.name, &deck).unwrap_or_else(|error| panic!("{error}"));
    let problem = compare(&run, &deck, &raw).expect_err("a comparator that never trips agreed");
    assert_eq!(
        problem, "the oracle's trajectory crosses 0 times, the bridge's comparator 4",
        "the disagreement is not the crossing count alone"
    );
}

/// A clocked reversal clips nothing: a threshold just above the PWM filter's
/// peak, which its drive would have reached 322 fs later, is never crossed.
#[test]
fn a_clocked_reversal_short_of_its_threshold_has_no_crossing() {
    if !oracle_on_path() {
        return;
    }
    let mut fixture = Fixture::pwm();
    fixture.plant.high = 0.66407;
    let agreement =
        check("pwm-near-threshold", &fixture, 1.0).unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(agreement.crossings, 0);
}

/// The child of the timeout case below; it does nothing unless asked for.
#[test]
#[ignore = "a child process of only_an_absent_executable_is_skipped"]
fn a_child_that_outlives_its_probe() {
    thread::sleep(Duration::from_secs(10));
}

#[test]
fn only_an_absent_executable_is_skipped() {
    let probe = |program: &str, args: &[&str]| probe(program, args, Duration::from_millis(200));
    assert_eq!(probe("cosim-bridge-no-such-program", &[]), Ok(None));
    let dir = unique_dir("not-executable");
    let file = dir.join("ngspice");
    fs::write(&file, "").unwrap();
    let error = probe(file.to_str().unwrap(), &[]).unwrap_err();
    assert!(error.contains("could not start"), "{error}");
    fs::remove_dir_all(&dir).unwrap();
    // This test binary is a child that is there on every host.
    let this = std::env::current_exe().unwrap();
    let this = this.to_str().unwrap();
    let error = probe(this, &["--no-such-option"]).unwrap_err();
    assert!(error.contains("exited with"), "{error}");
    let child = [
        "--exact",
        "a_child_that_outlives_its_probe",
        "--ignored",
        "--nocapture",
    ];
    let error = probe(this, &child).unwrap_err();
    assert!(error.contains("did not answer"), "{error}");
}

const TAU_FS: f64 = 10_000_000.0;

/// A continuation no case should ask for.
fn not_continued(k: usize) -> Result<Raw, String> {
    panic!("segment {k} was continued")
}
/// Where the discharge crosses 1/4 V: 10 ns ln 3.
fn crossing_fs() -> f64 {
    10_000_000.0 * 3_f64.ln()
}

fn volts_after(tick_fs: u64, source_v: f64, start_v: f64) -> f64 {
    source_v + (start_v - source_v) * (-(tick_fs as f64) / TAU_FS).exp()
}

/// A discharge from 3/4 V toward 0 V sampled every 10 ps and at the drive's
/// end, where feedback turns the drive back to 1 V: it crosses 1/4 V at 10 ns ln 3 = 10_986_122.9 fs.
fn discharge(end_fs: u64) -> (Trace, Segment) {
    let mut ticks: Vec<u64> = (0..=end_fs).step_by(10_000).collect();
    if *ticks.last().unwrap() != end_fs {
        ticks.push(end_fs);
    }
    let trace = Trace {
        times_s: ticks.iter().map(|&tick| seconds(tick)).collect(),
        volts: ticks
            .iter()
            .map(|&tick| volts_after(tick, 0.0, 0.75))
            .collect(),
        above: true,
    };
    (
        trace,
        Segment {
            entry_fs: 0,
            start_fs: 0,
            end_fs,
            source_v: 0.0,
            next_v: Some(1.0),
            feedback: true,
        },
    )
}

/// The discharge held to 2 ps past `end_fs`, levelling off at `floor_v`.
fn held(end_fs: u64, floor_v: f64) -> Raw {
    let (trace, _) = discharge(end_fs + CONTINUATION_FS);
    Raw {
        volts: trace.volts.iter().map(|&v| v.max(floor_v)).collect(),
        times_s: trace.times_s,
    }
}

#[test]
fn a_crossing_the_trajectory_reaches_is_placed_between_its_points() {
    let (trace, segment) = discharge(20_000_000);
    let crossings = oracle_crossings(&trace, &[segment], 0.25, 0.75, not_continued).unwrap();
    assert_eq!(crossings.len(), 1);
    assert!(!crossings[0].rising);
    assert!((crossings[0].time_fs - crossing_fs()).abs() < 2.0);
}

#[test]
fn a_crossing_the_reversal_clips_is_placed_from_the_continuation() {
    // The drive reverses 123 fs before the discharge would cross: no point
    // reaches the threshold until the drive is held.
    let (trace, segment) = discharge(10_986_000);
    assert!(trace.volts.iter().all(|&volts| volts > 0.25));
    let crossings = oracle_crossings(&trace, &[segment], 0.25, 0.75, |_| {
        Ok(held(10_986_000, 0.0))
    })
    .unwrap();
    assert_eq!(crossings.len(), 1);
    assert!((crossings[0].time_fs - crossing_fs()).abs() < 2.0);
}

#[test]
fn a_continuation_that_levels_off_short_of_the_threshold_does_not_cross() {
    let (trace, segment) = discharge(10_986_000);
    let crossings = oracle_crossings(&trace, &[segment], 0.25, 0.75, |_| {
        Ok(held(10_986_000, 0.250_001))
    })
    .unwrap();
    assert!(crossings.is_empty());
}

#[test]
fn a_trajectory_cut_off_long_before_its_threshold_does_not_cross() {
    let (trace, segment) = discharge(5_000_000);
    let crossings =
        oracle_crossings(&trace, &[segment], 0.25, 0.75, |_| Ok(held(5_000_000, 0.0))).unwrap();
    assert!(crossings.is_empty());
}

#[test]
fn a_trajectory_leaving_its_threshold_does_not_cross() {
    let ticks: Vec<u64> = (0..=20_000_000).step_by(1_000_000).collect();
    let trace = Trace {
        times_s: ticks.iter().map(|&tick| seconds(tick)).collect(),
        volts: ticks
            .iter()
            .map(|&tick| volts_after(tick, 1.0, 0.75))
            .collect(),
        above: true,
    };
    let segment = Segment {
        entry_fs: 0,
        start_fs: 0,
        end_fs: 20_000_000,
        source_v: 1.0,
        next_v: Some(0.0),
        feedback: true,
    };
    let crossings = oracle_crossings(&trace, &[segment], 0.25, 0.75, not_continued).unwrap();
    assert!(crossings.is_empty());
}

#[test]
fn a_stop_or_a_clocked_change_is_not_a_clipping_reversal() {
    // As close to the threshold as the clipped case.
    let (trace, segment) = discharge(10_986_000);
    let stop = Segment {
        next_v: None,
        ..segment
    };
    let clocked = Segment {
        feedback: false,
        ..segment
    };
    for segment in [stop, clocked] {
        let crossings = oracle_crossings(&trace, &[segment], 0.25, 0.75, not_continued).unwrap();
        assert!(crossings.is_empty());
    }
}

#[test]
fn an_excursion_the_drive_never_heads_for_is_two_crossings() {
    // The source is at the threshold, not beyond it, and the voltage passes it.
    let trace = Trace {
        times_s: [0, 1_000, 2_000, 3_000].map(seconds).to_vec(),
        volts: vec![0.0, 1.5, 0.0, 0.0],
        above: false,
    };
    let segment = Segment {
        entry_fs: 0,
        start_fs: 0,
        end_fs: 3_000,
        source_v: 1.0,
        next_v: None,
        feedback: false,
    };
    let crossings = oracle_crossings(&trace, &[segment], 0.0, 1.0, not_continued).unwrap();
    let directions: Vec<bool> = crossings.iter().map(|crossing| crossing.rising).collect();
    assert_eq!(directions, [true, false]);
}
