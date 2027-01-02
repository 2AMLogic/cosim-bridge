//! End-to-end trace bundle. A logic-to-electrical driver charges a capacitor
//! that an electrical-to-logic receiver watches, with both engines behind the
//! trace recorders and the real coordinator between them. The tests read the
//! files back with minimal readers and derive their expectations
//! from the circuit: the driver's ramp corners from the source voltage in the
//! rawfile, the receiver's crossings from the node voltage in the rawfile,
//! and the digital events from the VCD file. The wavequery comparison checks
//! the external reader against the recorders directly.

// The required ngspice guard is not used here: the read-back skips without
// the flag.
#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;
#[path = "trace/wavequery.rs"]
mod wavequery;

use cosim_bridge::connect::e2l::{self, E2lReceiver, Sample, Threshold};
use cosim_bridge::connect::l2e::{self, L2eDriver, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine, DigitalStatus,
    Error as SchedulerError, Options, RunSummary, StopReason,
};
use cosim_bridge::trace::{
    write_bundle, AnalogProbe, AnalogTrace, BundleOptions, DigitalProbe, DigitalSignal,
    DigitalTrace, Error as TraceError, Quantity, RawEncoding, RecordingAnalog, RecordingDigital,
    StreamingBundle, Summary, Timescale, RAW_FILE, SUMMARY_FILE, VCD_FILE,
};
use oracle::{probe, run_stage, unique_dir};
use std::collections::BTreeSet;
use std::fs;
use std::num::NonZeroU64;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;

const V_DD: f64 = 1.8;
const V_IL: f64 = 0.6;
const V_IH: f64 = 1.2;
/// 1 kOhm into 1 pF: a time constant of 1 ns.
const R_OUT: f64 = 1.0e3;
const C_LOAD: f64 = 1.0e-12;
const T_RISE_FS: u64 = 300_000;
const T_FALL_FS: u64 = 200_000;
/// Ten time constants, and not a whole number of picoseconds.
const HALF_PERIOD_FS: u64 = 10_000_123;
const STOP_FS: u64 = 45_000_000;
/// Spacing of the solution points the plant reports inside one advance.
const GRID_FS: u64 = 250_000;
const FS_PER_SECOND: f64 = 1.0e15;

const MANIFEST: &[u8] = b"timescale = \"1fs\"\nstop_time = 45000000\n";
/// `sha256sum` of [`MANIFEST`], from coreutils.
const MANIFEST_SHA256: &str = "1362db5aaa05399cc0a65e0c8113c0e57b31fea051aa88650c00f744ac26d11b";

/// The digital side: a free-running clock on the boundary output, and a
/// two-bit counter of the level changes it is shown as its internal state.
#[derive(Debug)]
struct Clock {
    started: bool,
    finish_fs: Option<u64>,
    next_edge_fs: u64,
    level: Logic,
    count: u8,
    events: Vec<(u64, [Logic; 2])>,
    toggles: Vec<u64>,
    seen: Vec<(u64, Logic)>,
}

impl Clock {
    fn new() -> Self {
        Self {
            started: false,
            finish_fs: None,
            next_edge_fs: HALF_PERIOD_FS,
            level: Logic::Zero,
            count: 0,
            events: Vec::new(),
            toggles: Vec::new(),
            seen: Vec::new(),
        }
    }
}

impl DigitalEngine for Clock {
    fn next_event_fs(&self) -> Option<u64> {
        Some(self.next_edge_fs)
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        if !self.started {
            // The first drive takes the released pin to a driven low.
            self.started = true;
            request_breakpoint(0);
            request_breakpoint(T_RISE_FS);
            if self.finish_fs == Some(HALF_PERIOD_FS) {
                // The finish event falls between two registered analog points.
                request_breakpoint(2 * HALF_PERIOD_FS);
            }
        }
        while self.next_edge_fs <= until_fs {
            let edge_fs = self.next_edge_fs;
            self.next_edge_fs += HALF_PERIOD_FS;
            let (level, ramp_fs) = match self.level {
                Logic::One => (Logic::Zero, T_FALL_FS),
                _ => (Logic::One, T_RISE_FS),
            };
            self.level = level;
            self.toggles.push(edge_fs);
            request_breakpoint(edge_fs);
            request_breakpoint(edge_fs + ramp_fs);
        }
        if let Some(tick_fs) = self.finish_fs.filter(|&tick| tick <= until_fs) {
            // Two internal changes in the time step that executes $finish.
            self.events.push((until_fs, [Logic::One, Logic::One]));
            self.events.push((until_fs, [Logic::Zero, Logic::Zero]));
            return DigitalStatus::Finished { tick_fs };
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        let [level] = inputs else {
            panic!("expected one receiver level, got {inputs:?}");
        };
        self.seen.push((at_fs, *level));
        self.count = (self.count + 1) % 4;
        let bit = |mask: u8| match self.count & mask {
            0 => Logic::Zero,
            _ => Logic::One,
        };
        self.events.push((at_fs, [bit(2), bit(1)]));
    }

    fn outputs(&self) -> Vec<Logic> {
        vec![self.level]
    }
}

impl DigitalProbe for Clock {
    fn internal_signals(&self) -> Vec<(String, Vec<Logic>)> {
        vec![("edges".to_owned(), vec![Logic::Zero, Logic::Zero])]
    }

    fn drain_internal_events(&mut self, mut emit: impl FnMut(u64, usize, &[Logic])) {
        for (tick_fs, value) in self.events.drain(..) {
            emit(tick_fs, 0, &value);
        }
    }
}

/// The analog side: the driver's Thevenin source into its load capacitance,
/// `C dv/dt = G (V - v)`, solved in closed form over each linear piece of the
/// driver's waveform and watched by the receiver.
///
/// A conservative plant stops at the first receiver crossing. A speculative
/// one runs to the end of the proposal, reports the crossing it passed and
/// offers a checkpoint; it leaves the receiver alone on such an advance,
/// since the coordinator is about to rewind it.
#[derive(Debug)]
struct Pin {
    driver: L2eDriver,
    fail_advance_at: Option<u64>,
    fail_drive_at: Option<u64>,
    receiver: E2lReceiver,
    speculative: bool,
    time_fs: u64,
    voltage: f64,
    /// Start and end tick of the driver's latest ramp and its slopes in volts
    /// and siemens per femtosecond.
    ramp: (u64, u64),
    slopes: (f64, f64),
    fresh: Vec<(u64, [f64; 3])>,
    ramps: Vec<(u64, u64)>,
    breakpoints: Vec<u64>,
    crossings: Vec<u64>,
    abandoned: Vec<u64>,
    restores: usize,
}

/// One advance: the node voltage from `from_fs` on, while the driver stays
/// on one linear piece of its waveform.
struct Piece {
    from_fs: u64,
    start: f64,
    source: f64,
    conductance: f64,
    slopes: (f64, f64),
}

impl Piece {
    fn voltage(&self, at_fs: u64) -> f64 {
        let dt = (at_fs - self.from_fs) as f64;
        let (dv, dg) = self.slopes;
        if dg == 0.0 {
            // A source ramp through a fixed conductance.
            let tau = C_LOAD / self.conductance * FS_PER_SECOND;
            let lag = dv * tau;
            self.source + dv * dt - lag + (self.start - self.source + lag) * (-dt / tau).exp()
        } else {
            // A conductance ramp at a fixed source voltage.
            assert_eq!(dv, 0.0, "the plant solves one ramp at a time");
            let mean = self.conductance + dg * dt / 2.0;
            let charge = mean * dt / FS_PER_SECOND / C_LOAD;
            self.source + (self.start - self.source) * (-charge).exp()
        }
    }
}

impl Pin {
    fn new(speculative: bool) -> Self {
        let driver = L2eDriver::new(l2e::Parameters {
            levels: l2e::Levels::Volts,
            v_low: 0.0,
            v_high: V_DD,
            r_out_low: R_OUT,
            r_out_high: R_OUT,
            r_off: 1.0e9,
            c_load: C_LOAD,
            t_rise: T_RISE_FS,
            t_fall: T_FALL_FS,
            x_policy: XPolicy::Fault,
        })
        .unwrap();
        let receiver = E2lReceiver::new(e2l::Parameters {
            v_il: Threshold::Fixed(V_IL),
            v_ih: Threshold::Fixed(V_IH),
            t_glitch: 0,
            t_x_grace: None,
            delay: 0,
        })
        .unwrap();
        let mut pin = Self {
            driver,
            fail_advance_at: None,
            fail_drive_at: None,
            receiver,
            speculative,
            time_fs: 0,
            voltage: 0.0,
            ramp: (0, 0),
            slopes: (0.0, 0.0),
            fresh: Vec::new(),
            ramps: Vec::new(),
            breakpoints: Vec::new(),
            crossings: Vec::new(),
            abandoned: Vec::new(),
            restores: 0,
        };
        pin.report(0, 0.0);
        pin.observe(0, 0.0);
        pin
    }

    /// Queue the solution point at `at_fs` for the trace.
    fn report(&mut self, at_fs: u64, voltage: f64) {
        let stamp = self.driver.stamp_at(at_fs).unwrap();
        let current = stamp.conductance * (stamp.voltage - voltage);
        self.fresh.push((at_fs, [voltage, stamp.voltage, current]));
    }

    /// Show the receiver the node voltage at `at_fs`.
    fn observe(&mut self, at_fs: u64, voltage: f64) {
        let sample = Sample {
            v_in: voltage,
            v_dd: V_DD,
            v_ss: 0.0,
        };
        self.receiver.sample(at_fs, sample, |_, _| {}).unwrap();
    }

    /// Whether a node at `voltage` would change the receiver's level.
    fn trips(&self, voltage: f64) -> bool {
        match self.receiver.output() {
            Logic::One => voltage <= V_IL,
            Logic::Zero => voltage >= V_IH,
            _ => voltage <= V_IL || voltage >= V_IH,
        }
    }
}

impl AnalogEngine for Pin {
    type Checkpoint = (u64, f64);

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let (ramp_start, ramp_end) = self.ramp;
        let ramping = ramp_start <= from_fs && from_fs < ramp_end;
        assert!(
            !ramping || until_fs <= ramp_end,
            "advance {from_fs}->{until_fs} runs through the ramp corner at {ramp_end}"
        );
        let stamp = self.driver.stamp_at(from_fs).unwrap();
        let piece = Piece {
            from_fs,
            start: self.voltage,
            source: stamp.voltage,
            conductance: stamp.conductance,
            slopes: if ramping { self.slopes } else { (0.0, 0.0) },
        };
        let mut points: Vec<u64> = (1..)
            .map(|step| from_fs + step * GRID_FS)
            .take_while(|point| *point < until_fs)
            .collect();
        points.push(until_fs);

        // The first tick at which the receiver trips: bracket it between two
        // solution points, then halve the bracket down to one tick.
        let mut crossing = None;
        let mut below = from_fs;
        for &point in &points {
            if self.trips(piece.voltage(point)) {
                let mut at = point;
                while at - below > 1 {
                    let middle = below + (at - below) / 2;
                    if self.trips(piece.voltage(middle)) {
                        at = middle;
                    } else {
                        below = middle;
                    }
                }
                crossing = Some(at);
                break;
            }
            below = point;
        }

        let passed = crossing.filter(|tick_fs| self.speculative && *tick_fs < until_fs);
        let reached_fs = match (crossing, passed) {
            (Some(tick_fs), None) => tick_fs,
            _ => until_fs,
        };
        points.retain(|point| *point < reached_fs);
        points.push(reached_fs);
        for point in points {
            let voltage = piece.voltage(point);
            self.report(point, voltage);
            match passed {
                Some(tick_fs) if point > tick_fs => self.abandoned.push(point),
                Some(_) => {}
                None => self.observe(point, voltage),
            }
        }
        self.voltage = piece.voltage(reached_fs);
        self.time_fs = reached_fs;
        if passed.is_none() && crossing.is_some() {
            self.crossings.push(reached_fs);
        }
        if self.fail_advance_at == Some(reached_fs) {
            // Fail after queuing all the samples of the rejected interval.
            return Err(format!("no convergence at {reached_fs} fs"));
        }
        Ok(AnalogStep {
            reached_fs,
            crossings: crossing
                .map(|tick_fs| Crossing {
                    tick_fs,
                    comparator: 0,
                })
                .into_iter()
                .collect(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        self.breakpoints.push(at_fs);
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        if self.fail_drive_at == Some(at_fs) {
            return Err("final drive refused".to_owned());
        }
        let mut corners = Vec::new();
        self.driver
            .drive(at_fs, outputs[0], |tick_fs| corners.push(tick_fs))
            .map_err(|err| err.to_string())?;
        let [start_fs, end_fs] = corners[..] else {
            panic!("expected a ramp with two corners, got {corners:?}");
        };
        let from = self.driver.stamp_at(start_fs).unwrap();
        let to = self.driver.stamp_at(end_fs).unwrap();
        let span = (end_fs - start_fs) as f64;
        self.ramp = (start_fs, end_fs);
        self.slopes = (
            (to.voltage - from.voltage) / span,
            (to.conductance - from.conductance) / span,
        );
        self.ramps.push((start_fs, end_fs));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn checkpoint(&self) -> Option<(u64, f64)> {
        self.speculative.then_some((self.time_fs, self.voltage))
    }

    fn restore(&mut self, (time_fs, voltage): (u64, f64)) {
        self.time_fs = time_fs;
        self.voltage = voltage;
        self.restores += 1;
    }
}

impl AnalogProbe for Pin {
    fn variables(&self) -> Vec<(String, Quantity)> {
        vec![
            ("v(pin)".to_owned(), Quantity::Voltage),
            ("v(drv)".to_owned(), Quantity::Voltage),
            ("i(l2e)".to_owned(), Quantity::Current),
        ]
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for (tick_fs, values) in self.fresh.drain(..) {
            emit(tick_fs, &values);
        }
    }
}

struct Run {
    summary: RunSummary,
    clock: Clock,
    pin: Pin,
    digital: DigitalTrace,
    analog: AnalogTrace,
}

fn simulate(speculative: bool) -> Run {
    let mut digital = RecordingDigital::new(Clock::new(), &["drive"], &["sense"]).unwrap();
    let mut analog = RecordingAnalog::new(Pin::new(speculative)).unwrap();
    let summary = Coordinator::new(Options::default())
        .run_to(&mut digital, &mut analog, STOP_FS)
        .unwrap();
    assert_eq!(summary.final_fs, STOP_FS);
    let (clock, digital) = digital.finish().unwrap();
    let (pin, analog) = analog.finish().unwrap();
    Run {
        summary,
        clock,
        pin,
        digital,
        analog,
    }
}

/// A fresh bundle directory under the test target directory.
fn bundle_dir(name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("trace-bundles")
        .join(name);
    if dir.exists() {
        fs::remove_dir_all(&dir).unwrap();
    }
    dir
}

struct Bundle {
    dir: PathBuf,
    summary: Summary,
    vcd: Vec<u8>,
    raw: Vec<u8>,
    json: String,
}

impl Drop for Bundle {
    fn drop(&mut self) {
        // Keep the files and oracle logs for diagnosis on failure.
        if !std::thread::panicking() {
            fs::remove_dir_all(&self.dir).unwrap();
        }
    }
}

fn bundle(run: &Run, name: &str, timescale: Timescale, raw_encoding: RawEncoding) -> Bundle {
    // A reader may still be querying a previous bundle with the same name.
    let dir = unique_dir("trace", name);
    let options = BundleOptions {
        timescale,
        raw_encoding,
    };
    let summary = write_bundle(
        &dir,
        &run.digital,
        &run.analog,
        Ok(run.summary),
        MANIFEST,
        options,
    )
    .unwrap();
    let mut names: Vec<_> = fs::read_dir(&dir)
        .unwrap()
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .collect();
    names.sort();
    assert_eq!(names, [SUMMARY_FILE, RAW_FILE, VCD_FILE]);
    Bundle {
        summary,
        vcd: fs::read(dir.join(VCD_FILE)).unwrap(),
        raw: fs::read(dir.join(RAW_FILE)).unwrap(),
        json: fs::read_to_string(dir.join(SUMMARY_FILE)).unwrap(),
        dir,
    }
}

/// What a minimal reader takes from a VCD file.
struct Vcd {
    timescale: String,
    /// Name and width of each signal, in declaration order.
    signals: Vec<(String, usize)>,
    /// The `$dumpvars` values, by signal name.
    initial: Vec<(String, String)>,
    /// Timestamp, signal name and value of each change after `$dumpvars`.
    changes: Vec<(u64, String, String)>,
    /// The last timestamp in the file.
    end: u64,
}

impl Vcd {
    /// Timestamps at which the named signal changes.
    fn times(&self, name: &str) -> Vec<u64> {
        self.changes
            .iter()
            .filter(|(_, signal, _)| signal == name)
            .map(|(timestamp, _, _)| *timestamp)
            .collect()
    }

    fn values(&self, name: &str) -> Vec<&str> {
        self.changes
            .iter()
            .filter(|(_, signal, _)| signal == name)
            .map(|(_, _, value)| value.as_str())
            .collect()
    }
}

fn read_vcd(bytes: &[u8]) -> Vcd {
    let text = std::str::from_utf8(bytes).unwrap();
    let (header, body) = text.split_once("$enddefinitions $end\n").unwrap();
    let mut timescale = String::new();
    let mut codes = Vec::new();
    let mut signals = Vec::new();
    let mut tokens = header.split_whitespace();
    while let Some(token) = tokens.next() {
        match token {
            "$timescale" => timescale = tokens.next().unwrap().to_owned(),
            "$var" => {
                assert_eq!(tokens.next(), Some("wire"));
                let width: usize = tokens.next().unwrap().parse().unwrap();
                codes.push(tokens.next().unwrap().to_owned());
                signals.push((tokens.next().unwrap().to_owned(), width));
            }
            _ => {}
        }
    }
    let name_of = |code: &str| {
        let index = codes.iter().position(|known| known == code).unwrap();
        signals[index].0.clone()
    };
    let mut initial = Vec::new();
    let mut changes = Vec::new();
    let mut timestamp = None;
    let mut dumping = false;
    for line in body.lines() {
        if let Some(digits) = line.strip_prefix('#') {
            let next: u64 = digits.parse().unwrap();
            assert!(
                timestamp.is_none_or(|last| next > last),
                "timestamps must increase"
            );
            timestamp = Some(next);
        } else if line == "$dumpvars" {
            dumping = true;
        } else if line == "$end" {
            dumping = false;
        } else {
            let (value, code) = match line.strip_prefix('b') {
                Some(vector) => vector.split_once(' ').unwrap(),
                None => line.split_at(1),
            };
            assert!(value.chars().all(|bit| "01xz".contains(bit)), "{line}");
            let at = timestamp.expect("a value before the first timestamp");
            if dumping {
                assert_eq!(at, 0);
                initial.push((name_of(code), value.to_owned()));
            } else {
                changes.push((at, name_of(code), value.to_owned()));
            }
        }
    }
    Vcd {
        timescale,
        signals,
        initial,
        changes,
        end: timestamp.unwrap(),
    }
}

/// What a minimal reader takes from a rawfile.
struct Raw {
    plot: String,
    flags: String,
    /// Name and type of each variable, `time` first.
    variables: Vec<(String, String)>,
    /// One row per point, one value per variable.
    points: Vec<Vec<f64>>,
}

impl Raw {
    fn column(&self, name: &str) -> Vec<f64> {
        let index = self
            .variables
            .iter()
            .position(|(known, _)| known == name)
            .unwrap();
        self.points.iter().map(|point| point[index]).collect()
    }

    /// The femtosecond tick of every point.
    fn ticks(&self) -> Vec<u64> {
        self.column("time")
            .iter()
            .map(|time| (time * FS_PER_SECOND).round() as u64)
            .collect()
    }
}

fn read_raw(bytes: &[u8]) -> Raw {
    let section = |marker: &[u8]| {
        bytes
            .windows(marker.len())
            .position(|window| window == marker)
            .map(|at| (at, at + marker.len()))
    };
    let (binary, (header_end, data_start)) = match section(b"\nBinary:\n") {
        Some(found) => (true, found),
        None => (false, section(b"\nValues:\n").unwrap()),
    };
    let header = std::str::from_utf8(&bytes[..header_end]).unwrap();
    let field = |key: &str| {
        header
            .lines()
            .find_map(|line| line.strip_prefix(key))
            .unwrap()
            .trim()
            .to_owned()
    };
    let count: usize = field("No. Variables:").parse().unwrap();
    let length: usize = field("No. Points:").parse().unwrap();
    let variables: Vec<(String, String)> = header
        .split_once("Variables:\n")
        .unwrap()
        .1
        .lines()
        .enumerate()
        .map(|(index, line)| {
            let fields: Vec<&str> = line.split_whitespace().collect();
            assert_eq!(fields[0], index.to_string());
            (fields[1].to_owned(), fields[2].to_owned())
        })
        .collect();
    assert_eq!(variables.len(), count);
    let data = &bytes[data_start..];
    let values: Vec<f64> = if binary {
        assert_eq!(data.len(), 8 * count * length);
        (0..count * length)
            .map(|index| {
                let mut double = [0u8; 8];
                double.copy_from_slice(&data[8 * index..8 * index + 8]);
                f64::from_le_bytes(double)
            })
            .collect()
    } else {
        let mut tokens = std::str::from_utf8(data).unwrap().split_whitespace();
        let mut values = Vec::new();
        for point in 0..length {
            assert_eq!(tokens.next(), Some(point.to_string().as_str()));
            for _ in 0..count {
                values.push(tokens.next().unwrap().parse().unwrap());
            }
        }
        assert_eq!(tokens.next(), None);
        values
    };
    Raw {
        plot: field("Plotname:"),
        flags: field("Flags:"),
        variables,
        points: (0..length)
            .map(|point| values[point * count..(point + 1) * count].to_vec())
            .collect(),
    }
}

/// Read from the rawfile alone: the tick at which each source ramp leaves
/// its rail, the tick at which it arrives at the other, and the tick of each
/// point that first carries the node across a receiver threshold.
struct Analog {
    ramp_starts: Vec<u64>,
    ramp_ends: Vec<u64>,
    crossings: Vec<u64>,
}

fn analog_events(raw: &Raw) -> Analog {
    let ticks = raw.ticks();
    let source = raw.column("v(drv)");
    let node = raw.column("v(pin)");
    let at_rail = |voltage: f64| voltage == 0.0 || voltage == V_DD;
    let mut events = Analog {
        ramp_starts: Vec::new(),
        ramp_ends: Vec::new(),
        crossings: Vec::new(),
    };
    for index in 1..ticks.len() {
        let (before, after) = (source[index - 1], source[index]);
        if at_rail(before) && after != before {
            events.ramp_starts.push(ticks[index - 1]);
        }
        if at_rail(after) && after != before {
            events.ramp_ends.push(ticks[index]);
        }
    }
    let mut high = false;
    for (tick_fs, voltage) in ticks.iter().zip(node) {
        if (!high && voltage >= V_IH) || (high && voltage <= V_IL) {
            high = !high;
            events.crossings.push(*tick_fs);
        }
    }
    events
}

/// The femtosecond time of each VCD timestamp.
fn to_fs(vcd: &Vcd, timestamps: &[u64]) -> Vec<u64> {
    let unit_fs = match vcd.timescale.as_str() {
        "1fs" => 1,
        "1ps" => 1000,
        other => panic!("unexpected timescale {other}"),
    };
    timestamps
        .iter()
        .map(|timestamp| timestamp * unit_fs)
        .collect()
}

fn hex(digest: [u8; 32]) -> String {
    digest.iter().map(|byte| format!("{byte:02x}")).collect()
}

#[test]
fn a_cosimulation_writes_a_bundle_whose_two_waveform_files_align_to_the_femtosecond() {
    let run = simulate(false);
    let bundle = bundle(
        &run,
        "conservative-fs-binary",
        Timescale::Femtosecond,
        RawEncoding::Binary,
    );
    let vcd = read_vcd(&bundle.vcd);
    let raw = read_raw(&bundle.raw);

    // The VCD file: a four-state dump of the boundary and the internal counter.
    assert_eq!(vcd.timescale, "1fs");
    assert_eq!(
        vcd.signals,
        [
            ("drive".to_owned(), 1),
            ("sense".to_owned(), 1),
            ("edges".to_owned(), 2)
        ]
    );
    assert_eq!(
        vcd.initial,
        [
            ("drive".to_owned(), "0".to_owned()),
            ("sense".to_owned(), "x".to_owned()),
            ("edges".to_owned(), "00".to_owned())
        ]
    );
    assert_eq!(vcd.values("drive"), ["1", "0", "1", "0"]);
    assert_eq!(vcd.values("sense"), ["0", "1", "0", "1", "0"]);
    assert_eq!(vcd.values("edges"), ["01", "10", "11", "00", "01"]);
    assert_eq!(vcd.times("edges"), vcd.times("sense"));
    assert_eq!(vcd.end, STOP_FS);

    // The rawfile: one real transient plot from the same origin to the same end.
    assert_eq!(raw.plot, "Transient Analysis");
    assert_eq!(raw.flags, "real");
    let variables: Vec<(&str, &str)> = raw
        .variables
        .iter()
        .map(|(name, kind)| (name.as_str(), kind.as_str()))
        .collect();
    assert_eq!(
        variables,
        [
            ("time", "time"),
            ("v(pin)", "voltage"),
            ("v(drv)", "voltage"),
            ("i(l2e)", "current")
        ]
    );
    let ticks = raw.ticks();
    assert_eq!(raw.column("time")[0], 0.0);
    assert_eq!(ticks.last(), Some(&STOP_FS));
    assert!(ticks.windows(2).all(|pair| pair[0] < pair[1]));
    // The branch current is the driver's own: (V - v) through 1 kOhm. It
    // peaks when a falling ramp ends with the node still lagging by
    // V_DD (tau / t_fall) (1 - exp(-t_fall / tau)), about 1.63 V.
    let mut peak = 0.0_f64;
    for point in &raw.points {
        let expected = (point[2] - point[1]) / R_OUT;
        assert!((point[3] - expected).abs() <= 1e-12 * expected.abs());
        peak = peak.max(point[3].abs());
    }
    let tau_fs = R_OUT * C_LOAD * FS_PER_SECOND;
    let ramp = T_FALL_FS as f64 / tau_fs;
    let lag = V_DD / ramp * (1.0 - (-ramp).exp());
    assert!(
        (peak - lag / R_OUT).abs() <= 1e-3 * lag / R_OUT,
        "peak current {peak} A, expected {} A",
        lag / R_OUT
    );

    // Every driver ramp starts on the tick of the digital edge that caused
    // it, and every threshold crossing is the tick of the level change the
    // receiver showed the digital side.
    let analog = analog_events(&raw);
    let edges = to_fs(&vcd, &vcd.times("drive"));
    let levels = to_fs(&vcd, &vcd.times("sense"));
    assert_eq!(edges.len(), 4);
    assert_eq!(analog.ramp_starts, edges);
    assert_eq!(levels[0], 0, "the receiver resolves the pin at tick 0");
    assert_eq!(analog.crossings.len(), 4);
    assert_eq!(analog.crossings, levels[1..]);

    // The same events as the engines saw them.
    assert_eq!(edges, run.clock.toggles);
    assert_eq!(
        edges,
        (1..=4).map(|n| n * HALF_PERIOD_FS).collect::<Vec<_>>()
    );
    assert_eq!(analog.crossings, run.pin.crossings);
    let seen: Vec<u64> = run.clock.seen.iter().map(|(tick_fs, _)| *tick_fs).collect();
    assert_eq!(levels, seen);
    let (starts, ends): (Vec<u64>, Vec<u64>) = run.pin.ramps[1..].iter().copied().unzip();
    assert_eq!(analog.ramp_starts, starts);
    assert_eq!(analog.ramp_ends, ends);
    for (rising, (start_fs, end_fs)) in [true, false, true, false]
        .into_iter()
        .zip(&run.pin.ramps[1..])
    {
        assert_eq!(
            end_fs - start_fs,
            if rising { T_RISE_FS } else { T_FALL_FS }
        );
    }

    // The sidecar carries the run's counts and the manifest's hash.
    let breakpoints: BTreeSet<u64> = run.pin.breakpoints.iter().copied().collect();
    assert_eq!(breakpoints.len(), 10);
    assert_eq!(run.summary.crossings, 4);
    assert_eq!(
        bundle.summary,
        Summary {
            manifest_sha256: bundle.summary.manifest_sha256,
            final_fs: STOP_FS,
            stop_reason: StopReason::StopTick,
            step_count: run.summary.commits as u64,
            breakpoint_count: 10,
            rollback_count: 0,
            initial_solve_count: 1,
            timescale: Timescale::Femtosecond,
            signal_count: 3,
            change_count: vcd.changes.len() as u64,
            raw_encoding: RawEncoding::Binary,
            variable_count: 4,
            point_count: raw.points.len() as u64,
        }
    );
    assert_eq!(hex(bundle.summary.manifest_sha256), MANIFEST_SHA256);
    assert_eq!(bundle.json, bundle.summary.to_json());
    assert_eq!(run.summary.initial_solves, 1);
    for member in [
        "\"schema\": \"cosim-bridge.trace-summary\"".to_owned(),
        "\"schema_version\": 3".to_owned(),
        format!("\"manifest_sha256\": \"{MANIFEST_SHA256}\""),
        format!("\"step_count\": {}", run.summary.commits),
        "\"breakpoint_count\": 10".to_owned(),
        "\"rollback_count\": 0".to_owned(),
        "\"initial_solve_count\": 1".to_owned(),
    ] {
        assert!(bundle.json.contains(&member), "{member} in {}", bundle.json);
    }
}

#[test]
fn picosecond_timestamps_stay_within_one_picosecond_of_the_rawfile() {
    let run = simulate(false);
    let bundle = bundle(
        &run,
        "conservative-ps-ascii",
        Timescale::Picosecond,
        RawEncoding::Ascii,
    );
    let vcd = read_vcd(&bundle.vcd);
    let raw = read_raw(&bundle.raw);
    assert_eq!(vcd.timescale, "1ps");
    assert!(bundle.json.contains("\"timescale\": \"1ps\""));
    assert!(bundle.json.contains("\"encoding\": \"ascii\""));

    let analog = analog_events(&raw);
    let edges = to_fs(&vcd, &vcd.times("drive"));
    let levels = to_fs(&vcd, &vcd.times("sense"));
    assert_eq!(edges.len(), 4);
    assert_eq!(levels.len(), 5);
    assert_eq!(analog.ramp_starts.len(), 4);
    assert_eq!(analog.crossings.len(), 4);
    let pairs: Vec<(u64, u64)> = edges
        .iter()
        .zip(&analog.ramp_starts)
        .chain(levels[1..].iter().zip(&analog.crossings))
        .map(|(vcd_fs, raw_fs)| (*vcd_fs, *raw_fs))
        .collect();
    for &(vcd_fs, raw_fs) in &pairs {
        // Rounded up to the next picosecond, never down and never further.
        assert!(
            vcd_fs >= raw_fs && vcd_fs - raw_fs < 1000,
            "VCD at {vcd_fs} fs, rawfile at {raw_fs} fs"
        );
    }
    // None of the edges, and not every crossing, sits on a whole picosecond,
    // so the rounding rule is what keeps them aligned.
    assert!(analog.ramp_starts.iter().all(|tick_fs| tick_fs % 1000 != 0));
    assert!(analog.crossings.iter().any(|tick_fs| tick_fs % 1000 != 0));
    assert!(pairs.iter().any(|(vcd_fs, raw_fs)| vcd_fs != raw_fs));
    assert_eq!(vcd.end, STOP_FS / 1000);
}

#[test]
fn ascii_and_binary_rawfiles_read_back_to_the_same_values() {
    let run = simulate(false);
    let ascii = bundle(
        &run,
        "encoding-ascii",
        Timescale::Femtosecond,
        RawEncoding::Ascii,
    );
    let binary = bundle(
        &run,
        "encoding-binary",
        Timescale::Femtosecond,
        RawEncoding::Binary,
    );
    assert_ne!(ascii.raw, binary.raw);
    assert_eq!(ascii.vcd, binary.vcd);
    let (text, bits) = (read_raw(&ascii.raw), read_raw(&binary.raw));
    assert_eq!(text.variables, bits.variables);
    assert_eq!(text.points.len(), bits.points.len());
    assert!(bits.points.len() > 100);
    for (from_text, from_bits) in text.points.iter().zip(&bits.points) {
        let from_text: Vec<u64> = from_text.iter().map(|value| value.to_bits()).collect();
        let from_bits: Vec<u64> = from_bits.iter().map(|value| value.to_bits()).collect();
        assert_eq!(from_text, from_bits);
    }
}

fn logic_text(bits: &[Logic]) -> String {
    bits.iter()
        .map(|bit| match bit {
            Logic::Zero => '0',
            Logic::One => '1',
            Logic::X => 'x',
            Logic::Z => 'z',
        })
        .collect()
}

#[test]
fn the_traces_read_back_to_what_their_files_write() {
    for (timescale, speculative) in [
        (Timescale::Femtosecond, false),
        (Timescale::Picosecond, true),
    ] {
        let run = simulate(speculative);
        let bundle = bundle(
            &run,
            &format!("read-back-{timescale:?}-{speculative}"),
            timescale,
            RawEncoding::Binary,
        );
        let vcd = read_vcd(&bundle.vcd);
        let raw = read_raw(&bundle.raw);
        assert_eq!(to_fs(&vcd, &[vcd.end])[0], vcd.end * timescale.unit_fs());

        // Digital: the declared values, then the changes, each at the tick
        // the VCD file writes it at, in the file's order.
        let index_of = |name: &str| {
            vcd.signals
                .iter()
                .position(|(known, _)| known == name)
                .unwrap()
        };
        let file: Vec<(u64, usize, String)> = vcd
            .initial
            .iter()
            .map(|(name, value)| (0, index_of(name), value.clone()))
            .chain(
                vcd.changes
                    .iter()
                    .map(|(at, name, value)| (*at, index_of(name), value.clone())),
            )
            .collect();
        let trace: Vec<(u64, usize, String)> = run
            .digital
            .values()
            .map(|(tick_fs, index, value)| (timescale.timestamp(tick_fs), index, logic_text(value)))
            .collect();
        assert_eq!(
            trace.len(),
            run.digital.signal_count() + run.digital.change_count()
        );
        assert_eq!(trace, file);

        // Analog: the rawfile's points, one per tick, without `time`.
        let points: Vec<(u64, &[f64])> = run.analog.points().collect();
        assert_eq!(points.len(), run.analog.point_count());
        assert_eq!(points.len(), raw.points.len());
        let width = run.analog.variable_count() - 1;
        for ((_, values), point) in points.iter().copied().zip(&raw.points) {
            assert_eq!(values.len(), width);
            assert_eq!(values, &point[1..]);
        }
        let ticks: Vec<u64> = points.iter().map(|(tick_fs, _)| *tick_fs).collect();
        assert_eq!(ticks, raw.ticks());
        assert!(
            ticks.windows(2).all(|pair| pair[0] < pair[1]),
            "one point per tick, in time order"
        );
        assert_eq!(ticks.last(), Some(&STOP_FS));
    }
}

#[test]
fn a_rolled_back_interval_leaves_no_sample_in_either_file() {
    let conservative = simulate(false);
    let speculative = simulate(true);
    let kept = bundle(
        &conservative,
        "rollback-conservative",
        Timescale::Femtosecond,
        RawEncoding::Binary,
    );
    let rewound = bundle(
        &speculative,
        "rollback-speculative",
        Timescale::Femtosecond,
        RawEncoding::Binary,
    );

    // The speculative plant ran past every crossing and was rewound each time.
    assert_eq!(conservative.pin.restores, 0);
    assert_eq!(speculative.pin.restores, 4);
    assert_eq!(rewound.summary.rollback_count, 4);
    assert!(rewound.json.contains("\"rollback_count\": 4"));
    assert_eq!(kept.summary.rollback_count, 0);

    // It reported solution points beyond those crossings. None of them is in
    // the rawfile, bar the end of each abandoned advance, a tick the run
    // commits later on its own account.
    let ticks: BTreeSet<u64> = read_raw(&rewound.raw).ticks().into_iter().collect();
    let (committed, dropped): (Vec<u64>, Vec<u64>) = speculative
        .pin
        .abandoned
        .iter()
        .partition(|tick_fs| ticks.contains(tick_fs));
    assert!(dropped.len() > 100, "only {} points dropped", dropped.len());
    assert_eq!(committed.len(), speculative.pin.restores);
    for tick_fs in committed {
        assert!(tick_fs % HALF_PERIOD_FS == 0 || tick_fs == STOP_FS);
    }

    // What is left is the conservative run, byte for byte and count for count.
    assert_eq!(rewound.raw, kept.raw);
    assert_eq!(rewound.vcd, kept.vcd);
    assert_eq!(speculative.summary, conservative.summary);
    assert_eq!(
        Summary {
            rollback_count: 0,
            ..rewound.summary
        },
        kept.summary
    );
}

#[test]
fn identical_inputs_give_byte_identical_bundles() {
    for (index, (timescale, raw_encoding, speculative)) in [
        (Timescale::Femtosecond, RawEncoding::Binary, false),
        (Timescale::Picosecond, RawEncoding::Ascii, true),
    ]
    .into_iter()
    .enumerate()
    {
        let first = bundle(
            &simulate(speculative),
            &format!("repeat-{index}-a"),
            timescale,
            raw_encoding,
        );
        let second = bundle(
            &simulate(speculative),
            &format!("repeat-{index}-b"),
            timescale,
            raw_encoding,
        );
        assert_eq!(first.vcd, second.vcd);
        assert_eq!(first.raw, second.raw);
        assert_eq!(first.json, second.json);
        assert_eq!(first.summary, second.summary);
    }
}

#[test]
fn both_bundles_end_after_the_finishing_time_step() {
    for streaming in [false, true] {
        let dir = bundle_dir(if streaming {
            "finish-stream"
        } else {
            "finish-batch"
        });
        let mut coordinator = Coordinator::new(Options::default());
        let mut clock = Clock::new();
        clock.finish_fs = Some(HALF_PERIOD_FS);
        let mut digital = RecordingDigital::new(clock, &["drive"], &["sense"]).unwrap();
        let mut analog = RecordingAnalog::new(Pin::new(false)).unwrap();
        let options = BundleOptions::default();
        let (run, clock, pin, summary) = if streaming {
            let mut stream =
                StreamingBundle::new(&dir, coordinator, digital, analog, MANIFEST, options)
                    .unwrap();
            let run = stream.run_to(STOP_FS).unwrap();
            let (clock, pin, summary) = stream.finish().unwrap();
            (run, clock, pin, summary)
        } else {
            let run = coordinator
                .run_to(&mut digital, &mut analog, STOP_FS)
                .unwrap();
            let (clock, digital) = digital.finish().unwrap();
            let (pin, analog) = analog.finish().unwrap();
            let summary =
                write_bundle(&dir, &digital, &analog, Ok(run), MANIFEST, options).unwrap();
            (run, clock, pin, summary)
        };

        assert_eq!(run.final_fs, HALF_PERIOD_FS);
        assert_eq!(run.stop_reason, StopReason::DesignFinished);
        assert_eq!(run.commits, 2);
        assert!(pin.breakpoints.contains(&(2 * HALF_PERIOD_FS)));
        assert_eq!(clock.toggles, [HALF_PERIOD_FS]);
        assert_eq!(pin.ramps.last().unwrap().0, HALF_PERIOD_FS);
        assert_eq!(summary.final_fs, HALF_PERIOD_FS);
        assert_eq!(summary.stop_reason, run.stop_reason);
        let json: serde_json::Value =
            serde_json::from_slice(&fs::read(dir.join(SUMMARY_FILE)).unwrap()).unwrap();
        assert_eq!(json["schema_version"], 3);
        assert_eq!(json["stop_reason"], "design_finished");
        assert_eq!(json["final_fs"], HALF_PERIOD_FS);
        let vcd = read_vcd(&fs::read(dir.join(VCD_FILE)).unwrap());
        assert_eq!(vcd.end, HALF_PERIOD_FS);
        assert_eq!(vcd.times("drive"), [HALF_PERIOD_FS]);
        assert_eq!(vcd.values("drive"), ["1"]);
        assert_eq!(vcd.times("edges"), [0, HALF_PERIOD_FS, HALF_PERIOD_FS]);
        assert_eq!(vcd.values("edges"), ["01", "11", "00"]);
        let raw = read_raw(&fs::read(dir.join(RAW_FILE)).unwrap());
        assert_eq!(raw.ticks().last(), Some(&HALF_PERIOD_FS));
    }
}

#[test]
fn batch_publication_rejects_a_failed_finish_with_a_direct_analog_trace() {
    let dir = bundle_dir("failed-finish-direct-analog");
    let mut clock = Clock::new();
    clock.finish_fs = Some(HALF_PERIOD_FS);
    let mut digital = RecordingDigital::new(clock, &["drive"], &["sense"]).unwrap();
    let mut pin = Pin::new(false);
    pin.fail_drive_at = Some(HALF_PERIOD_FS);
    // The ramp-end breakpoint lands before the first digital grid tick.
    let mut coordinator = Coordinator::new(Options {
        precision_fs: NonZeroU64::new(HALF_PERIOD_FS).unwrap(),
        ..Options::default()
    });
    let run = coordinator.run_to(&mut digital, &mut pin, STOP_FS);
    let expected = SchedulerError::AnalogFailure {
        last_committed_fs: Some(0),
        diagnosis: "final drive refused".to_owned(),
    };
    assert_eq!(run.as_ref().unwrap_err(), &expected);
    assert_eq!(coordinator.now_fs(), T_RISE_FS);

    let (_, digital) = digital.finish().unwrap();
    let variables = pin.variables();
    let variables: Vec<_> = variables
        .iter()
        .map(|(name, quantity)| (name.as_str(), *quantity))
        .collect();
    let mut analog = AnalogTrace::new(&variables).unwrap();
    pin.drain_samples(|tick, values| analog.sample(tick, values).unwrap());
    assert_eq!(digital.last_fs(), HALF_PERIOD_FS);
    assert_eq!(analog.points().last().unwrap().0, HALF_PERIOD_FS);
    assert!(matches!(
        write_bundle(&dir, &digital, &analog, run, MANIFEST, BundleOptions::default()),
        Err(TraceError::Scheduler(error)) if error == expected
    ));
    assert!(!dir.exists());
}

#[test]
fn batch_publication_reports_a_finish_with_a_direct_digital_trace() {
    let dir = bundle_dir("finish-direct-digital");
    let mut clock = Clock::new();
    clock.finish_fs = Some(HALF_PERIOD_FS);
    let mut analog = RecordingAnalog::new(Pin::new(false)).unwrap();
    let run = Coordinator::new(Options::default())
        .run_to(&mut clock, &mut analog, STOP_FS)
        .unwrap();
    let mut digital = DigitalTrace::new();
    let edges = digital.add_signal("edges", &[Logic::Zero; 2]).unwrap();
    clock.drain_internal_events(|tick, _, value| digital.change(tick, edges, value).unwrap());
    let (_, analog) = analog.finish().unwrap();

    assert_eq!(run.stop_reason, StopReason::DesignFinished);
    assert_eq!(digital.last_fs(), run.final_fs);
    let summary = write_bundle(
        &dir,
        &digital,
        &analog,
        Ok(run),
        MANIFEST,
        BundleOptions::default(),
    )
    .unwrap();
    assert_eq!(summary.stop_reason, StopReason::DesignFinished);
    assert_eq!(summary.final_fs, HALF_PERIOD_FS);
    let json: serde_json::Value =
        serde_json::from_slice(&fs::read(dir.join(SUMMARY_FILE)).unwrap()).unwrap();
    assert_eq!(json["stop_reason"], "design_finished");
    assert_eq!(json["final_fs"], HALF_PERIOD_FS);
}

#[test]
fn a_finish_at_power_on_keeps_the_initial_point() {
    let dir = bundle_dir("finish-zero");
    let mut clock = Clock::new();
    clock.finish_fs = Some(0);
    let mut stream = StreamingBundle::new(
        &dir,
        Coordinator::new(Options::default()),
        RecordingDigital::new(clock, &["drive"], &["sense"]).unwrap(),
        RecordingAnalog::new(Pin::new(false)).unwrap(),
        MANIFEST,
        BundleOptions::default(),
    )
    .unwrap();
    let run = stream.run_to(STOP_FS).unwrap();
    assert_eq!(run.stop_reason, StopReason::DesignFinished);
    assert_eq!((run.final_fs, run.commits, run.initial_solves), (0, 0, 1));
    let later = stream.run_to(STOP_FS).unwrap();
    assert_eq!(
        later,
        RunSummary {
            initial_solves: 0,
            ..run
        }
    );
    let (clock, pin, summary) = stream.finish().unwrap();
    assert!(clock.seen.is_empty());
    assert_eq!(pin.ramps.len(), 1);
    assert_eq!(summary.stop_reason, StopReason::DesignFinished);
    assert_eq!(summary.final_fs, 0);
    assert_eq!(
        read_raw(&fs::read(dir.join(RAW_FILE)).unwrap()).ticks(),
        [0]
    );
    assert_eq!(
        read_vcd(&fs::read(dir.join(VCD_FILE)).unwrap()).values("edges"),
        ["11", "00"]
    );
}

#[test]
fn neither_bundle_publishes_a_failed_solve_or_advance() {
    for initial in [true, false] {
        for streaming in [true, false] {
            let dir = bundle_dir(&format!("failure-{initial}-{streaming}"));
            let mut clock = Clock::new();
            let mut pin = Pin::new(false);
            let expected = if initial {
                // The default initial solve forwards the driver's refusal.
                clock.level = Logic::X;
                SchedulerError::AnalogFailure {
                    last_committed_fs: None,
                    diagnosis: l2e::Error::UnknownLogic.to_string(),
                }
            } else {
                pin.fail_advance_at = Some(HALF_PERIOD_FS);
                SchedulerError::AnalogFailure {
                    last_committed_fs: Some(T_RISE_FS),
                    diagnosis: format!("no convergence at {HALF_PERIOD_FS} fs"),
                }
            };
            let mut coordinator = Coordinator::new(Options::default());
            let mut digital = RecordingDigital::new(clock, &["drive"], &["sense"]).unwrap();
            let mut analog = RecordingAnalog::new(pin).unwrap();
            let options = BundleOptions::default();
            if streaming {
                let mut stream =
                    StreamingBundle::new(&dir, coordinator, digital, analog, MANIFEST, options)
                        .unwrap();
                assert!(
                    matches!(stream.run_to(STOP_FS), Err(TraceError::Scheduler(error)) if error == expected)
                );
                assert!(stream.finish().is_err());
            } else {
                let run = coordinator.run_to(&mut digital, &mut analog, STOP_FS);
                assert_eq!(run.as_ref().unwrap_err(), &expected);
                let (clock, digital) = digital.finish().unwrap();
                let (pin, analog) = analog.finish().unwrap();
                assert!(clock.toggles.is_empty());
                if !initial {
                    assert_eq!(coordinator.now_fs(), T_RISE_FS);
                    assert_eq!(pin.fresh.last().unwrap().0, HALF_PERIOD_FS);
                    assert_eq!(analog.points().last().unwrap().0, T_RISE_FS);
                }
                assert!(matches!(
                    write_bundle(&dir, &digital, &analog, run, MANIFEST, options),
                    Err(TraceError::Scheduler(error)) if error == expected
                ));
            }
            for name in [VCD_FILE, RAW_FILE, SUMMARY_FILE, ".cosim-bridge-staging"] {
                assert!(!dir.join(name).exists(), "{name} survived a failed run");
            }
        }
    }
}

#[test]
fn a_rejected_landing_cannot_publish_its_sample_or_its_digital_changes() {
    let dir = bundle_dir("rejected-landing");
    let mut clock = Clock::new();
    // Violate the next-event contract. Both recorders have captured the
    // clock edge by the time the coordinator detects the missed finish.
    clock.finish_fs = Some(HALF_PERIOD_FS - 1);
    let mut digital = RecordingDigital::new(clock, &["drive"], &["sense"]).unwrap();
    let mut analog = RecordingAnalog::new(Pin::new(false)).unwrap();
    let mut coordinator = Coordinator::new(Options::default());
    let run = coordinator.run_to(&mut digital, &mut analog, STOP_FS);
    assert!(matches!(
        &run,
        Err(SchedulerError::FinishTickMismatch { .. })
    ));
    assert_eq!(coordinator.now_fs(), T_RISE_FS);
    let (_, digital) = digital.finish().unwrap();
    let (_, analog) = analog.finish().unwrap();
    assert_eq!(digital.last_fs(), HALF_PERIOD_FS);
    assert_eq!(analog.now_fs(), HALF_PERIOD_FS);
    assert!(matches!(
        write_bundle(
            &dir,
            &digital,
            &analog,
            run,
            MANIFEST,
            BundleOptions::default()
        ),
        Err(TraceError::Scheduler(
            SchedulerError::FinishTickMismatch { .. }
        ))
    ));
    assert!(!dir.exists());
}

#[test]
fn a_same_tick_output_pulse_survives_a_single_run_until() {
    struct Pulse {
        fired: bool,
        level: Logic,
        events: Vec<Logic>,
    }

    impl DigitalEngine for Pulse {
        fn next_event_fs(&self) -> Option<u64> {
            (!self.fired).then_some(5)
        }

        fn run_until(&mut self, tick: u64, mut breakpoint: impl FnMut(u64)) -> DigitalStatus {
            if !self.fired && tick >= 5 {
                for level in [Logic::One, Logic::Zero] {
                    self.level = level;
                    self.events.push(level);
                    breakpoint(5);
                }
                self.fired = true;
            }
            DigitalStatus::Running
        }

        fn drive_inputs(&mut self, _: u64, _: &[Logic]) {}
        fn outputs(&self) -> Vec<Logic> {
            vec![self.level]
        }
    }

    impl DigitalProbe for Pulse {
        fn drain_events(&mut self, mut emit: impl FnMut(u64, DigitalSignal, &[Logic])) {
            for level in self.events.drain(..) {
                emit(5, DigitalSignal::Output(0), &[level]);
            }
        }
    }
    let pulse = Pulse {
        fired: false,
        level: Logic::Zero,
        events: Vec::new(),
    };
    let mut digital = RecordingDigital::new(pulse, &["pulse"], &["sense"]).unwrap();
    Coordinator::new(Options::default())
        .run_to(&mut digital, &mut Pin::new(false), 10)
        .unwrap();
    let (_, trace) = digital.finish().unwrap();
    let mut bytes = Vec::new();
    trace
        .write_vcd(&mut bytes, Timescale::Femtosecond, 10)
        .unwrap();
    let vcd = read_vcd(&bytes);
    assert_eq!(vcd.times("pulse"), [5, 5]);
    assert_eq!(vcd.values("pulse"), ["1", "0"]);
}

/// Reports the crossing's solution with the step that lands on it, and
/// again when an explicit breakpoint requests a sample at the current tick.
struct SampledComparator {
    now_fs: u64,
    sample: Option<u64>,
}

impl SampledComparator {
    const CROSSING_FS: u64 = 5;

    fn new() -> Self {
        Self {
            now_fs: 0,
            sample: Some(0),
        }
    }
}

impl AnalogEngine for SampledComparator {
    type Checkpoint = ();

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!((from_fs, until_fs), (0, Self::CROSSING_FS));
        self.now_fs = until_fs;
        self.sample = Some(until_fs);
        Ok(AnalogStep {
            reached_fs: until_fs,
            crossings: vec![Crossing {
                tick_fs: until_fs,
                comparator: 0,
            }],
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![if self.now_fs == 0 {
            Logic::Zero
        } else {
            Logic::One
        }]
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        if at_fs == self.now_fs {
            self.sample = Some(at_fs);
        }
    }

    fn apply_outputs(&mut self, _: u64, _: &[Logic]) -> AnalogResult<()> {
        Ok(())
    }
    fn restore(&mut self, _: ()) {
        unreachable!("this engine has no checkpoint")
    }
}

impl AnalogProbe for SampledComparator {
    fn variables(&self) -> Vec<(String, Quantity)> {
        vec![("v(sense)".to_owned(), Quantity::Voltage)]
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        if let Some(tick) = self.sample.take() {
            emit(tick, &[if tick == 0 { 0.0 } else { 1.0 }]);
        }
    }
}

#[test]
fn a_breakpoint_at_the_current_tick_records_its_sample_immediately() {
    let mut analog = RecordingAnalog::new(SampledComparator::new()).unwrap();
    let tick = SampledComparator::CROSSING_FS;
    analog.advance(0, tick).unwrap();
    analog.add_breakpoint(tick);
    let (engine, trace) = analog.finish().unwrap();
    assert_eq!(trace.point_count(), 2);
    assert!(engine.sample.is_none());
}

#[test]
fn both_bundles_keep_the_sample_produced_when_the_stop_tick_crossing_is_delivered() {
    let stop_fs = SampledComparator::CROSSING_FS;
    for streaming in [true, false] {
        let dir = bundle_dir(if streaming {
            "crossing-stream"
        } else {
            "crossing-batch"
        });
        let mut coordinator = Coordinator::new(Options::default());
        let mut digital = RecordingDigital::new(Clock::new(), &["drive"], &["sense"]).unwrap();
        let mut analog = RecordingAnalog::new(SampledComparator::new()).unwrap();
        let options = BundleOptions::default();
        let (engine, summary) = if streaming {
            let mut stream =
                StreamingBundle::new(&dir, coordinator, digital, analog, MANIFEST, options)
                    .unwrap();
            stream.run_to(stop_fs).unwrap();
            let (_, engine, summary) = stream.finish().unwrap();
            (engine, summary)
        } else {
            let run = coordinator.run_to(&mut digital, &mut analog, stop_fs);
            let (_, digital) = digital.finish().unwrap();
            let (engine, analog) = analog.finish().unwrap();
            let summary = write_bundle(&dir, &digital, &analog, run, MANIFEST, options).unwrap();
            (engine, summary)
        };

        let vcd = read_vcd(&fs::read(dir.join(VCD_FILE)).unwrap());
        assert_eq!(vcd.times("sense"), [0, stop_fs]);
        assert_eq!(vcd.values("sense"), ["0", "1"]);
        let raw = read_raw(&fs::read(dir.join(RAW_FILE)).unwrap());
        assert_eq!(raw.ticks(), [0, stop_fs]);
        assert_eq!(raw.column("v(sense)"), [0.0, 1.0]);
        assert_eq!((summary.final_fs, summary.point_count), (stop_fs, 2));
        assert!(engine.sample.is_none());
    }
}

fn synthetic_run(final_fs: u64) -> RunSummary {
    RunSummary {
        final_fs,
        stop_reason: StopReason::StopTick,
        commits: 0,
        crossings: 0,
        initial_solves: 0,
    }
}

#[test]
fn the_end_tick_includes_samples_recorded_without_a_step() {
    let dir = bundle_dir("sample-end");
    let mut analog = AnalogTrace::new(&[]).unwrap();
    analog.sample(0, &[]).unwrap();
    analog.sample(12_345, &[]).unwrap();
    assert!(matches!(
        write_bundle(
            &dir,
            &DigitalTrace::new(),
            &analog,
            Ok(synthetic_run(12_344)),
            MANIFEST,
            BundleOptions::default(),
        ),
        Err(TraceError::TracePastEnd {
            final_fs: 12_344,
            last_fs: 12_345
        })
    ));
    assert!(!dir.exists());
    let summary = write_bundle(
        &dir,
        &DigitalTrace::new(),
        &analog,
        Ok(synthetic_run(12_345)),
        MANIFEST,
        BundleOptions::default(),
    )
    .unwrap();
    assert_eq!(summary.final_fs, 12_345);
    assert_eq!(read_vcd(&fs::read(dir.join(VCD_FILE)).unwrap()).end, 12_345);
    assert_eq!(
        read_raw(&fs::read(dir.join(RAW_FILE)).unwrap()).ticks(),
        [0, 12_345]
    );
    assert_eq!(
        fs::read_to_string(dir.join(SUMMARY_FILE)).unwrap(),
        summary.to_json()
    );
}

#[test]
fn unrepresentable_raw_times_preserve_the_previous_bundle() {
    let dir = bundle_dir("precision-failure");
    let old = simulate(false);
    write_bundle(
        &dir,
        &old.digital,
        &old.analog,
        Ok(old.summary),
        MANIFEST,
        BundleOptions::default(),
    )
    .unwrap();
    let files = || [VCD_FILE, RAW_FILE, SUMMARY_FILE].map(|name| fs::read(dir.join(name)).unwrap());
    let previous = files();

    for encoding in [RawEncoding::Ascii, RawEncoding::Binary] {
        for (scale, ticks) in [
            (
                Timescale::Femtosecond,
                &[16_000_000_000_000_000, 16_000_000_000_000_001][..],
            ),
            (Timescale::Picosecond, &[16_384_000_000_000_001_001][..]),
            // Nearest double is within a picosecond of the *tick*, but more
            // than a picosecond earlier than its rounded VCD timestamp.
            (Timescale::Picosecond, &[8_192_000_000_000_002_001][..]),
        ] {
            let mut analog = AnalogTrace::new(&[]).unwrap();
            for &tick in ticks {
                analog.sample(tick, &[]).unwrap();
            }
            let err = write_bundle(
                &dir,
                &DigitalTrace::new(),
                &analog,
                Ok(synthetic_run(*ticks.last().unwrap())),
                b"new",
                BundleOptions {
                    timescale: scale,
                    raw_encoding: encoding,
                },
            )
            .unwrap_err();
            assert!(err.to_string().contains("rawfile time precision"), "{err}");
            assert_eq!(
                files(),
                previous,
                "a failed write replaced part of the bundle"
            );
        }
    }

    let mut analog = AnalogTrace::new(&[]).unwrap();
    analog.sample(0, &[]).unwrap();
    // This is exactly one picosecond from the VCD timestamp, within the bound.
    analog.sample(16_384_000_000_000_000_001, &[]).unwrap();
    write_bundle(
        &dir,
        &DigitalTrace::new(),
        &analog,
        Ok(synthetic_run(16_384_000_000_000_000_001)),
        b"new",
        BundleOptions {
            timescale: Timescale::Picosecond,
            ..BundleOptions::default()
        },
    )
    .unwrap();
    assert_ne!(files(), previous);
}

#[test]
fn a_failed_replacement_restores_all_three_files() {
    let dir = bundle_dir("publish-failure");
    let old = simulate(false);
    let options = BundleOptions::default();
    write_bundle(
        &dir,
        &old.digital,
        &old.analog,
        Ok(old.summary),
        MANIFEST,
        options,
    )
    .unwrap();
    let files = || [VCD_FILE, RAW_FILE, SUMMARY_FILE].map(|name| fs::read(dir.join(name)).unwrap());
    let previous = files();

    let raw = dir.join(RAW_FILE);
    let original_mode = fs::metadata(&raw).unwrap().permissions();
    let mut readonly = original_mode.clone();
    readonly.set_readonly(true);
    fs::set_permissions(&raw, readonly).unwrap();
    let new_digital = DigitalTrace::new();
    let new_analog = AnalogTrace::new(&[]).unwrap();
    let replace = || {
        write_bundle(
            &dir,
            &new_digital,
            &new_analog,
            Ok(synthetic_run(0)),
            b"replacement",
            options,
        )
    };
    assert!(matches!(replace(), Err(cosim_bridge::trace::Error::Io(e))
        if e.kind() == std::io::ErrorKind::PermissionDenied));
    assert_eq!(files(), previous);
    fs::set_permissions(&raw, original_mode).unwrap();

    let stream = StreamingBundle::new(
        &dir,
        Coordinator::new(Options::default()),
        RecordingDigital::new(Clock::new(), &["drive"], &["sense"]).unwrap(),
        RecordingAnalog::new(Pin::new(false)).unwrap(),
        b"new",
        options,
    )
    .unwrap();
    assert!(matches!(replace(), Err(cosim_bridge::trace::Error::Io(e))
        if e.kind() == std::io::ErrorKind::AlreadyExists));
    // Make the second backup rename fail after the new VCD has been installed.
    fs::create_dir(dir.join(".cosim-bridge-staging/trace.raw.old")).unwrap();
    assert!(stream.finish().is_err());
    assert_eq!(files(), previous);
    replace().unwrap();
    assert_ne!(files(), previous);
}

#[test]
fn streaming_flushes_commits_before_finish_and_excludes_speculative_points() {
    for encoding in [RawEncoding::Ascii, RawEncoding::Binary] {
        let timescale = Timescale::Picosecond;
        let reference = bundle(
            &simulate(true),
            &format!("stream-reference-{encoding:?}"),
            timescale,
            encoding,
        );
        let dir = bundle_dir(&format!("stream-{encoding:?}"));
        let digital = RecordingDigital::new(Clock::new(), &["drive"], &["sense"]).unwrap();
        let analog = RecordingAnalog::new(Pin::new(true)).unwrap();
        let mut stream = StreamingBundle::new(
            &dir,
            Coordinator::new(Options::default()),
            digital,
            analog,
            MANIFEST,
            BundleOptions {
                timescale,
                raw_encoding: encoding,
            },
        )
        .unwrap();
        // Pause on an existing edge so both runs see identical horizons.
        stream.run_to(2 * HALF_PERIOD_FS).unwrap();
        let staging = dir.join(".cosim-bridge-staging");
        let partial = read_vcd(&fs::read(staging.join(VCD_FILE)).unwrap());
        assert_eq!(partial.values("drive"), ["1", "0"]);
        let points = fs::read(staging.join("points")).unwrap();
        assert!(!points.is_empty());
        let marker: &[u8] = match encoding {
            RawEncoding::Ascii => b"\nValues:\n",
            RawEncoding::Binary => b"\nBinary:\n",
        };
        let offset = reference
            .raw
            .windows(marker.len())
            .position(|w| w == marker)
            .unwrap()
            + marker.len();
        assert!(reference.raw[offset..].starts_with(&points));
        assert!(points.len() < reference.raw.len() - offset);
        assert!(!dir.join(SUMMARY_FILE).exists());

        stream.run_to(STOP_FS).unwrap();
        let (_, pin, summary) = stream.finish().unwrap();
        assert_eq!(pin.restores, 4);
        assert_eq!(summary, reference.summary);
        assert_eq!(fs::read(dir.join(RAW_FILE)).unwrap(), reference.raw);
        assert_eq!(fs::read(dir.join(VCD_FILE)).unwrap(), reference.vcd);
        assert_eq!(
            fs::read_to_string(dir.join(SUMMARY_FILE)).unwrap(),
            reference.json
        );
        assert!(!staging.exists());
    }
}

#[test]
fn streaming_finishes_in_the_original_relative_destination() {
    // Only the child changes cwd, so parallel tests keep their working directory.
    const CHILD: &str = "COSIM_BRIDGE_TEST_RELATIVE_DESTINATION_CHILD";
    if std::env::var_os(CHILD).is_some() {
        let mut stream = StreamingBundle::new(
            Path::new("bundle"),
            Coordinator::new(Options::default()),
            RecordingDigital::new(Clock::new(), &["drive"], &["sense"]).unwrap(),
            RecordingAnalog::new(Pin::new(false)).unwrap(),
            MANIFEST,
            BundleOptions::default(),
        )
        .unwrap();
        stream.run_to(STOP_FS).unwrap();
        std::env::set_current_dir("elsewhere").unwrap();
        stream.finish().unwrap();
        return;
    }

    let root = bundle_dir("relative-destination");
    let elsewhere = root.join("elsewhere");
    fs::create_dir_all(&elsewhere).unwrap();
    let output = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "streaming_finishes_in_the_original_relative_destination",
            "--nocapture",
        ])
        .env(CHILD, "1")
        .current_dir(&root)
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let bundle = root.join("bundle");
    for name in [VCD_FILE, RAW_FILE, SUMMARY_FILE] {
        assert!(bundle.join(name).is_file(), "missing {name}");
    }
    assert!(!bundle.join(".cosim-bridge-staging").exists());
    assert!(fs::read_dir(elsewhere).unwrap().next().is_none());
}

/// How long the read-back's `ngspice` may take, its probe included.
const TIMEOUT: Duration = Duration::from_secs(60);

/// Black-box read-back: ngspice loads both rawfiles and writes them out
/// again, and its copies must hold the points that were written. Skipped
/// where ngspice is not installed, which includes CI. An `ngspice` that is
/// there but cannot be launched, fails its probe or does not answer it in
/// time fails the read-back instead. The run is bounded by [`TIMEOUT`].
#[test]
fn ngspice_reads_both_rawfile_encodings_when_it_is_installed() {
    let probed =
        probe("ngspice", &["--version"], TIMEOUT).unwrap_or_else(|error| panic!("{error}"));
    if probed.is_none() {
        eprintln!("skipped: ngspice is not installed");
        return;
    }
    let run = simulate(false);
    let dir = unique_dir("trace", "ngspice-read-back");
    for (name, encoding) in [
        ("ascii.raw", RawEncoding::Ascii),
        ("binary.raw", RawEncoding::Binary),
    ] {
        run.analog
            .write_raw(fs::File::create(dir.join(name)).unwrap(), encoding)
            .unwrap();
    }
    fs::write(
        dir.join("readback.cir"),
        "rawfile read-back\nv1 1 0 1\nr1 1 0 1k\n.op\n.control\nset filetype=binary\n\
         load ascii.raw\nwrite ascii.back.raw all\n\
         load binary.raw\nwrite binary.back.raw all\n.endc\n.end\n",
    )
    .unwrap();
    run_stage(
        &dir,
        "ngspice",
        &["-b", "readback.cir"],
        "ngspice.log",
        TIMEOUT,
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let expected = read_raw(&fs::read(dir.join("binary.raw")).unwrap());
    for name in ["ascii.back.raw", "binary.back.raw"] {
        let back = read_raw(&fs::read(dir.join(name)).unwrap());
        assert_eq!(back.points.len(), expected.points.len(), "{name}");
        let names: Vec<String> = back
            .variables
            .iter()
            .map(|(name, _)| name.to_ascii_lowercase())
            .collect();
        for (variable, _) in &expected.variables {
            let index = names
                .iter()
                .position(|known| known == variable)
                .unwrap_or_else(|| panic!("{name} has no {variable} among {names:?}"));
            let read: Vec<u64> = back
                .points
                .iter()
                .map(|point| point[index].to_bits())
                .collect();
            let wrote: Vec<u64> = expected
                .column(variable)
                .iter()
                .map(|v| v.to_bits())
                .collect();
            assert_eq!(read, wrote, "{variable} in {name}");
        }
    }
    fs::remove_dir_all(&dir).unwrap();
}
