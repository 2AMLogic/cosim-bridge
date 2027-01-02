//! Time-aligned trace bundle: a four-state value change dump of the digital
//! side, a SPICE rawfile of the analog side and a run-metadata sidecar, all on
//! one time axis. All times are integer femtosecond ticks counted from tick 0,
//! the tick both engines start at, so the two waveform files share their
//! `t = 0` origin by construction.
//!
//! - **Digital.** [`DigitalTrace`] holds named four-state signals and their
//!   value changes and writes them as a four-state VCD file after IEEE Std
//!   1364-2005 clause 18, with `$timescale 1fs` or `1ps`. Changes keep the
//!   order they were recorded in, so several changes of one signal on one
//!   tick, such as a pulse a design drives inside one settle, stay in
//!   sequence under one timestamp. A boundary input changes at most once per
//!   tick: the coordinator delivers its final level as one batch.
//!   [`DigitalTrace::values`] yields what the file writes, in its order.
//! - **Analog.** [`AnalogTrace`] holds named node voltages and branch
//!   currents sampled at ticks and writes them as one real transient plot in
//!   the SPICE3 rawfile layout that the Nutmeg post-processor and its
//!   descendants read, with the values in text ([`RawEncoding::Ascii`]) or as
//!   little-endian IEEE 754 doubles ([`RawEncoding::Binary`]). The point at
//!   tick `n` has time `n / 1e15` seconds. [`AnalogTrace::points`] yields
//!   the points the file writes.
//! - **Sidecar.** [`Summary`] is the run metadata: the SHA-256 of the
//!   manifest bytes and the initial-solve, step, breakpoint and rollback
//!   counts, written as JSON under a fixed, versioned schema.
//! - **Recording.** [`RecordingDigital`] and [`RecordingAnalog`] wrap the two
//!   engines of a [`Coordinator`](crate::scheduler::Coordinator) run and fill
//!   the two traces in memory. [`write_bundle`] uses the coordinator's
//!   result with those traces or traces collected directly to write
//!   `trace.vcd`, `trace.raw` and `summary.json` into one directory.
//!   [`StreamingBundle`] writes committed intervals during the run.
//!
//! # Picosecond timestamps
//!
//! Under `1ps` a tick that is not a whole number of picoseconds is written at
//! the smallest picosecond at or after it, the rule
//! [`commit_tick`](crate::scheduler::commit_tick) applies to a fractional
//! crossing. Ticks that round to one picosecond share its VCD timestamp in
//! recording order. The rawfile stores double seconds. Both encodings reject
//! consecutive distinct ticks that serialize to the same time, and samples
//! whose serialized time differs from the tick or its VCD time by over 1 ps.
//!
//! # Initial state
//!
//! A run starts from the state the coordinator's initialisation solves at
//! tick zero ([`AnalogEngine::initialize`]). [`RecordingAnalog`] counts one
//! initial-state solve per call and takes the point the engine reports at
//! tick 0 afterwards in place of the one it took when recording started, so
//! the rawfile opens at the solved initial state rather than at the state
//! the engine was built with.
//!
//! # Rollback
//!
//! A checkpointing analog engine may integrate past a crossing before the
//! coordinator rewinds it. [`RecordingAnalog`] pairs every engine checkpoint
//! with a [`Mark`] of the trace and returns the trace to that mark on
//! `restore`, so points from an abandoned interval reach neither file. The
//! digital engine only ever runs at committed ticks and has nothing to drop.
//!
//! # Jumps
//!
//! A landing can take more than one call to [`AnalogEngine::advance`] at one
//! tick: the completion of a pending right limit, or a jump the digital
//! settle at the tick caused, which the engine reports before taking a step
//! (contract 4.4). Such a phase call returns at the tick it started from and
//! integrates nothing: [`RecordingAnalog`] records the samples it reports,
//! as for any advance, but counts no step for it, so `step_count` stays the
//! number of advances that moved time and equals the coordinator's commit
//! count. The point at a jump tick is the incoming one, contract 4.4 keeps
//! it: an engine reports the right-hand state through the jump report, not
//! as a sample of that tick.
//!
//! # End of a run
//!
//! A design finish includes all changes of its last time step and the
//! analog point at that tick, even at tick zero. A failed run publishes
//! no bundle. [`StreamingBundle`] discards the staged output and
//! [`write_bundle`] returns the scheduler error before staging any files.
//! The traces remain available for inspection after a scheduler error.
//!
//! # Determinism
//!
//! Nothing here reads a clock, the environment or a hash-ordered container.
//! Neither file carries a creation date of its own: the VCD omits the
//! optional `$date` section and the rawfile's `Date:` line holds the Unix
//! epoch. Identical inputs therefore give byte-identical files.
//!
//! # Sidecar schema, version 3
//!
//! `summary.json` is one object with these members, in this order:
//!
//! | Member | Value |
//! |---|---|
//! | `schema` | the string `cosim-bridge.trace-summary` |
//! | `schema_version` | the integer [`SUMMARY_SCHEMA_VERSION`] |
//! | `manifest_sha256` | 64 lower-case hexadecimal digits |
//! | `final_fs` | last tick of the run |
//! | `stop_reason` | `stop_tick` or `design_finished` at `final_fs` |
//! | `step_count` | analog advances that moved time and were kept |
//! | `breakpoint_count` | distinct ticks registered as breakpoints |
//! | `rollback_count` | checkpoint restores |
//! | `initial_solve_count` | initial-state solves at tick zero |
//! | `vcd` | `{ file, timescale, signal_count, change_count }` |
//! | `raw` | `{ file, encoding, variable_count, point_count }` |
//!
//! `timescale` is `1fs` or `1ps` and `encoding` is `ascii` or `binary`.
//! `variable_count` counts `time` as the rawfile header does. Every other
//! number is a nonnegative integer. A change to a member's name, meaning or
//! position raises the version. Version 2 added `initial_solve_count` and
//! version 3 added `stop_reason`.
//!
//! The counts are those of the [`AnalogTrace`], which [`RecordingAnalog`]
//! fills.

use crate::connect::Logic;
use crate::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, DigitalEngine, DigitalFailure, DigitalStatus,
    StopReason,
};
use std::collections::BTreeSet;
use std::fmt;
use std::io::{self, Write};

mod bundle;
pub use bundle::{write_bundle, StreamingBundle};

/// File name of the value change dump in a bundle.
pub const VCD_FILE: &str = "trace.vcd";
/// File name of the rawfile in a bundle.
pub const RAW_FILE: &str = "trace.raw";
/// File name of the sidecar in a bundle.
pub const SUMMARY_FILE: &str = "summary.json";
/// The sidecar's `schema` member.
pub const SUMMARY_SCHEMA: &str = "cosim-bridge.trace-summary";
/// The sidecar's `schema_version` member.
pub const SUMMARY_SCHEMA_VERSION: u32 = 3;

const FS_PER_SECOND: f64 = 1.0e15;

/// The time unit of a VCD file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Timescale {
    /// `$timescale 1fs`: every tick is its own timestamp.
    #[default]
    Femtosecond,
    /// `$timescale 1ps`: a tick is written at the smallest picosecond at or
    /// after it.
    Picosecond,
}

impl Timescale {
    /// The unit as VCD and the sidecar write it.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Femtosecond => "1fs",
            Self::Picosecond => "1ps",
        }
    }

    /// Femtoseconds in one unit.
    pub fn unit_fs(self) -> u64 {
        match self {
            Self::Femtosecond => 1,
            Self::Picosecond => 1_000,
        }
    }

    /// The timestamp tick `tick_fs` is written at, in this unit.
    pub fn timestamp(self, tick_fs: u64) -> u64 {
        match self {
            Self::Femtosecond => tick_fs,
            Self::Picosecond => tick_fs.div_ceil(1000),
        }
    }
}

/// How a rawfile stores its values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RawEncoding {
    /// A `Values:` section of decimal text, 17 significant digits per value,
    /// which reads back to the same double.
    Ascii,
    /// A `Binary:` section of little-endian IEEE 754 doubles.
    #[default]
    Binary,
}

impl RawEncoding {
    /// The encoding as the sidecar writes it.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Ascii => "ascii",
            Self::Binary => "binary",
        }
    }
}

/// What an analog variable measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quantity {
    /// A node voltage in volts.
    Voltage,
    /// A branch current in amperes.
    Current,
}

impl Quantity {
    fn as_str(self) -> &'static str {
        match self {
            Self::Voltage => "voltage",
            Self::Current => "current",
        }
    }
}

/// Recording and bundle failures.
#[derive(Debug)]
pub enum Error {
    /// A signal or variable name is empty or holds a character other than
    /// printable, non-space ASCII.
    InvalidName(String),
    /// Two signals of one trace, or two variables of one trace, share a name.
    /// `time` is taken by the rawfile's own first variable.
    DuplicateName(String),
    /// `what` came with `found` elements where `expected` were declared.
    WidthMismatch {
        /// The signal, variable set or boundary vector concerned.
        what: String,
        /// Declared number of elements.
        expected: usize,
        /// Number of elements supplied.
        found: usize,
    },
    /// A record at `tick_fs` came after one at the later tick `last_fs`.
    OutOfOrder {
        /// Tick of the rejected record.
        tick_fs: u64,
        /// Tick of the latest record kept.
        last_fs: u64,
    },
    /// The sample of variable `name` at `tick_fs` is not a finite number.
    NonFinite {
        /// The variable concerned.
        name: String,
        /// Tick of the rejected sample.
        tick_fs: u64,
    },
    /// A change named a signal the trace does not hold.
    UnknownSignal(usize),
    /// The coordinator stopped with a scheduler error.
    Scheduler(crate::scheduler::Error),
    /// A trace extends beyond the reported end of the run.
    TracePastEnd {
        /// Reported final tick.
        final_fs: u64,
        /// Last tick present in either trace.
        last_fs: u64,
    },
    /// A bundle file could not be written.
    Io(io::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidName(name) => write!(
                f,
                "trace name {name:?} must be nonempty printable ASCII without spaces"
            ),
            Self::DuplicateName(name) => write!(f, "trace name {name:?} is already in use"),
            Self::WidthMismatch {
                what,
                expected,
                found,
            } => write!(f, "{what} has {found} elements, expected {expected}"),
            Self::OutOfOrder { tick_fs, last_fs } => write!(
                f,
                "record at {tick_fs} fs precedes the latest record at {last_fs} fs"
            ),
            Self::NonFinite { name, tick_fs } => {
                write!(f, "sample of {name} at {tick_fs} fs is not finite")
            }
            Self::UnknownSignal(index) => write!(f, "the trace holds no signal {index}"),
            Self::Scheduler(error) => error.fmt(f),
            Self::TracePastEnd { final_fs, last_fs } => write!(
                f,
                "trace extends to {last_fs} fs after the run ended at {final_fs} fs"
            ),
            Self::Io(error) => write!(f, "trace bundle could not be written: {error}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(error) => Some(error),
            Self::Scheduler(error) => Some(error),
            _ => None,
        }
    }
}

impl From<crate::scheduler::Error> for Error {
    fn from(error: crate::scheduler::Error) -> Self {
        Self::Scheduler(error)
    }
}

impl From<io::Error> for Error {
    fn from(error: io::Error) -> Self {
        Self::Io(error)
    }
}

/// Whether the recorder can take `name` as a signal or variable name.
pub(crate) fn check_name(name: &str) -> Result<(), Error> {
    if name.is_empty() || !name.bytes().all(|byte| byte.is_ascii_graphic()) {
        return Err(Error::InvalidName(name.to_owned()));
    }
    Ok(())
}

/// SHA-256 of `bytes`, after FIPS PUB 180-4.
pub fn sha256(bytes: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut state: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    // Padding: one 1 bit, zeros to 56 mod 64 bytes, then the bit length.
    let mut message = bytes.to_vec();
    message.push(0x80);
    while message.len() % 64 != 56 {
        message.push(0);
    }
    message.extend_from_slice(&(bytes.len() as u64).wrapping_mul(8).to_be_bytes());
    for start in (0..message.len()).step_by(64) {
        let block = &message[start..start + 64];
        let mut w = [0u32; 64];
        for (t, word) in w.iter_mut().take(16).enumerate() {
            let at = 4 * t;
            *word = u32::from_be_bytes([block[at], block[at + 1], block[at + 2], block[at + 3]]);
        }
        for t in 16..64 {
            let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ (w[t - 15] >> 3);
            let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ (w[t - 2] >> 10);
            w[t] = w[t - 16]
                .wrapping_add(s0)
                .wrapping_add(w[t - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = state;
        for t in 0..64 {
            let big1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let choose = (e & f) ^ (!e & g);
            let t1 = h
                .wrapping_add(big1)
                .wrapping_add(choose)
                .wrapping_add(K[t])
                .wrapping_add(w[t]);
            let big0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let majority = (a & b) ^ (a & c) ^ (b & c);
            let t2 = big0.wrapping_add(majority);
            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        for (word, add) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *word = word.wrapping_add(add);
        }
    }
    let mut digest = [0u8; 32];
    for (index, word) in state.iter().enumerate() {
        digest[4 * index..4 * index + 4].copy_from_slice(&word.to_be_bytes());
    }
    digest
}

/// A signal of one [`DigitalTrace`], returned by [`DigitalTrace::add_signal`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SignalId(usize);

#[derive(Debug, Clone)]
struct Signal {
    name: String,
    /// Value at tick zero, or at the last flush when streaming.
    initial: Vec<Logic>,
    /// Start of the latest change in `DigitalTrace.values`, if any.
    current_start: Option<usize>,
}

/// Named four-state signals and their value changes in recording order.
#[derive(Debug, Clone, Default)]
pub struct DigitalTrace {
    signals: Vec<Signal>,
    /// Tick and signal of each change; its bits follow in `values`.
    changes: Vec<(u64, usize)>,
    values: Vec<Logic>,
    last_fs: u64,
}

impl DigitalTrace {
    /// An empty trace at tick 0.
    pub fn new() -> Self {
        Self::default()
    }

    /// Declare a signal with the value it holds at tick 0, most significant
    /// bit first. The number of bits is the signal's width from then on.
    pub fn add_signal(&mut self, name: &str, initial: &[Logic]) -> Result<SignalId, Error> {
        check_name(name)?;
        if self.signals.iter().any(|signal| signal.name == name) {
            return Err(Error::DuplicateName(name.to_owned()));
        }
        if initial.is_empty() {
            return Err(Error::WidthMismatch {
                what: format!("signal {name}"),
                expected: 1,
                found: 0,
            });
        }
        self.signals.push(Signal {
            name: name.to_owned(),
            initial: initial.to_vec(),
            current_start: None,
        });
        Ok(SignalId(self.signals.len() - 1))
    }

    /// Record that `signal` takes `value` at `tick_fs`. A value equal to the
    /// one the signal holds is not a change and records nothing. Ticks must
    /// not decrease; changes on one tick keep their order. An error records
    /// nothing.
    pub fn change(&mut self, tick_fs: u64, signal: SignalId, value: &[Logic]) -> Result<(), Error> {
        let Some(record) = self.signals.get_mut(signal.0) else {
            return Err(Error::UnknownSignal(signal.0));
        };
        let width = record.initial.len();
        if value.len() != width {
            return Err(Error::WidthMismatch {
                what: format!("signal {}", record.name),
                expected: width,
                found: value.len(),
            });
        }
        if tick_fs < self.last_fs {
            return Err(Error::OutOfOrder {
                tick_fs,
                last_fs: self.last_fs,
            });
        }
        let current = match record.current_start {
            Some(start) => &self.values[start..start + width],
            None => &record.initial,
        };
        if current != value {
            record.current_start = Some(self.values.len());
            self.changes.push((tick_fs, signal.0));
            self.values.extend_from_slice(value);
            self.last_fs = tick_fs;
        }
        Ok(())
    }

    /// The streaming writer has already emitted the header and these changes.
    /// Carry each changed signal's final value into the next interval once.
    fn discard_written_changes(&mut self) {
        for (_, index) in self.changes.drain(..) {
            let signal = &mut self.signals[index];
            if let Some(start) = signal.current_start.take() {
                let width = signal.initial.len();
                signal
                    .initial
                    .copy_from_slice(&self.values[start..start + width]);
            }
        }
        self.values.clear();
    }

    /// Number of declared signals.
    pub fn signal_count(&self) -> usize {
        self.signals.len()
    }

    /// Number of recorded value changes.
    pub fn change_count(&self) -> usize {
        self.changes.len()
    }

    /// Tick of the latest recorded change, or 0 when there is none.
    pub fn last_fs(&self) -> u64 {
        self.last_fs
    }

    /// The values the VCD file writes, in its order: the declared value of
    /// every signal at tick 0, one signal after another, then each recorded
    /// change at the tick it was recorded at, which the file writes at
    /// [`Timescale::timestamp`]. A value is its signal's bits, most
    /// significant bit first, and the index is the signal's position in
    /// declaration order.
    pub fn values(&self) -> impl Iterator<Item = (u64, usize, &[Logic])> + '_ {
        (0..self.signals.len())
            .map(|index| (0, index, self.signals[index].initial.as_slice()))
            .chain(self.recorded_changes())
    }

    /// The recorded changes, in recording order: the tick, the signal's
    /// index and the value it took.
    fn recorded_changes(&self) -> impl Iterator<Item = (u64, usize, &[Logic])> + '_ {
        self.changes
            .iter()
            .scan(self.values.as_slice(), |rest, &(tick_fs, index)| {
                let width = self.signals[index].initial.len();
                let (value, tail) = rest.split_at(width);
                *rest = tail;
                Some((tick_fs, index, value))
            })
    }

    /// Write the trace as a four-state VCD file. Every signal is a `wire` in
    /// the one scope `cosim`; `$dumpvars` at `#0` lists the declared initial
    /// values, and the changes follow under the timestamps
    /// [`Timescale::timestamp`] gives their ticks. When `end_fs` is later
    /// than the last change, a closing timestamp marks where the run ended.
    pub fn write_vcd(
        &self,
        mut out: impl Write,
        timescale: Timescale,
        end_fs: u64,
    ) -> io::Result<()> {
        self.write_header(&mut out, timescale)?;
        let mut timestamp = 0;
        self.write_changes(&mut out, timescale, &mut timestamp)?;
        write_end(&mut out, timescale, timestamp, end_fs)
    }

    fn write_header(&self, mut out: impl Write, timescale: Timescale) -> io::Result<()> {
        writeln!(out, "$version cosim-bridge trace $end")?;
        writeln!(out, "$timescale {} $end", timescale.as_str())?;
        writeln!(out, "$scope module cosim $end")?;
        for (index, signal) in self.signals.iter().enumerate() {
            let code = identifier_code(index);
            // Verilog escaped identifiers end at the following whitespace.
            let name = &signal.name;
            let simple = (name.as_bytes()[0].is_ascii_alphabetic() || name.starts_with('_'))
                && name
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || c == b'_' || c == b'$');
            let escape = if simple { "" } else { "\\" };
            match signal.initial.len() {
                1 => writeln!(out, "$var wire 1 {code} {escape}{name} $end")?,
                width => writeln!(
                    out,
                    "$var wire {width} {code} {escape}{name} [{}:0] $end",
                    width - 1
                )?,
            }
        }
        writeln!(out, "$upscope $end")?;
        writeln!(out, "$enddefinitions $end")?;
        writeln!(out, "#0")?;
        writeln!(out, "$dumpvars")?;
        for (index, signal) in self.signals.iter().enumerate() {
            write_value(&mut out, &signal.initial, index)?;
        }
        writeln!(out, "$end")
    }

    fn write_changes(
        &self,
        mut out: impl Write,
        timescale: Timescale,
        timestamp: &mut u64,
    ) -> io::Result<()> {
        for (tick_fs, index, value) in self.recorded_changes() {
            let at = timescale.timestamp(tick_fs);
            if at != *timestamp {
                writeln!(out, "#{at}")?;
                *timestamp = at;
            }
            write_value(&mut out, value, index)?;
        }
        Ok(())
    }
}

fn write_end(
    mut out: impl Write,
    timescale: Timescale,
    timestamp: u64,
    end_fs: u64,
) -> io::Result<()> {
    let end = timescale.timestamp(end_fs);
    if end > timestamp {
        writeln!(out, "#{end}")?;
    }
    out.flush()
}

/// The identifier code of the `index`-th signal: one or more of the 94
/// printable characters `!` to `~`, distinct for every index.
fn identifier_code(mut index: usize) -> String {
    let mut code = String::new();
    loop {
        code.push(char::from(b'!' + (index % 94) as u8));
        index /= 94;
        if index == 0 {
            return code;
        }
        index -= 1;
    }
}

fn write_value(out: &mut impl Write, value: &[Logic], index: usize) -> io::Result<()> {
    let bit = |level: &Logic| match level {
        Logic::Zero => '0',
        Logic::One => '1',
        Logic::X => 'x',
        Logic::Z => 'z',
    };
    let code = identifier_code(index);
    match value {
        [level] => writeln!(out, "{}{code}", bit(level)),
        bits => writeln!(out, "b{} {code}", bits.iter().map(bit).collect::<String>()),
    }
}

/// A position in an [`AnalogTrace`] to return to, taken by
/// [`AnalogTrace::mark`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mark {
    rows: usize,
    steps: u64,
    now_fs: u64,
}

/// Named analog variables sampled at ticks, with the initial-solve, step,
/// breakpoint and rollback counts of the run that produced them.
#[derive(Debug, Clone)]
pub struct AnalogTrace {
    variables: Vec<(String, Quantity)>,
    ticks: Vec<u64>,
    /// One value per variable for every entry of `ticks`.
    values: Vec<f64>,
    steps: u64,
    breakpoints: BTreeSet<u64>,
    rollbacks: u64,
    initial_solves: u64,
    now_fs: u64,
}

impl AnalogTrace {
    /// A trace of the given variables, in rawfile order, at tick 0. Names are
    /// written verbatim; by SPICE convention a node voltage is `v(node)` and a
    /// branch current `i(element)`.
    pub fn new(variables: &[(&str, Quantity)]) -> Result<Self, Error> {
        let mut seen = BTreeSet::from(["time".to_owned()]);
        for (name, _) in variables {
            check_name(name)?;
            if !seen.insert(name.to_ascii_lowercase()) {
                return Err(Error::DuplicateName((*name).to_owned()));
            }
        }
        Ok(Self {
            variables: variables
                .iter()
                .map(|(name, quantity)| ((*name).to_owned(), *quantity))
                .collect(),
            ticks: Vec::new(),
            values: Vec::new(),
            steps: 0,
            breakpoints: BTreeSet::new(),
            rollbacks: 0,
            initial_solves: 0,
            now_fs: 0,
        })
    }

    /// Record one solution point: the value of every variable at `tick_fs`,
    /// in declaration order. Ticks must not decrease. Of several points on
    /// one tick the last is the one written, so time is strictly increasing
    /// in the rawfile, and the point the initialisation solves at tick 0
    /// replaces the initial one. An error records nothing.
    pub fn sample(&mut self, tick_fs: u64, values: &[f64]) -> Result<(), Error> {
        if values.len() != self.variables.len() {
            return Err(Error::WidthMismatch {
                what: "analog sample".to_owned(),
                expected: self.variables.len(),
                found: values.len(),
            });
        }
        if let Some(&last_fs) = self.ticks.last().filter(|&&last_fs| tick_fs < last_fs) {
            return Err(Error::OutOfOrder { tick_fs, last_fs });
        }
        if let Some(index) = values.iter().position(|value| !value.is_finite()) {
            return Err(Error::NonFinite {
                name: self.variables[index].0.clone(),
                tick_fs,
            });
        }
        self.ticks.push(tick_fs);
        self.values.extend_from_slice(values);
        Ok(())
    }

    /// Count one analog advance that reached `reached_fs`.
    pub fn step(&mut self, reached_fs: u64) {
        self.steps += 1;
        self.now_fs = reached_fs;
    }

    /// Count a breakpoint at `at_fs`. A tick registered twice counts once.
    pub fn breakpoint(&mut self, at_fs: u64) {
        self.breakpoints.insert(at_fs);
    }

    /// The current position: the points and steps recorded so far.
    pub fn mark(&self) -> Mark {
        Mark {
            rows: self.ticks.len(),
            steps: self.steps,
            now_fs: self.now_fs,
        }
    }

    /// Drop every point and step recorded since `mark` and count one
    /// rollback. Breakpoints stay registered, as they do in the engine.
    pub fn rollback(&mut self, mark: Mark) {
        self.ticks.truncate(mark.rows);
        self.values.truncate(mark.rows * self.variables.len());
        self.steps = self.steps.min(mark.steps);
        self.now_fs = mark.now_fs;
        self.rollbacks += 1;
    }

    /// Analog advances that were kept.
    pub fn step_count(&self) -> u64 {
        self.steps
    }

    /// Distinct ticks registered as breakpoints.
    pub fn breakpoint_count(&self) -> u64 {
        self.breakpoints.len() as u64
    }

    /// Rollbacks so far.
    pub fn rollback_count(&self) -> u64 {
        self.rollbacks
    }

    /// Count one initial-state solve at tick zero. A rollback never takes
    /// one back, since the initialisation precedes every checkpoint.
    pub fn initial_solve(&mut self) {
        self.initial_solves += 1;
    }

    /// Initial-state solves at tick zero so far.
    pub fn initial_solve_count(&self) -> u64 {
        self.initial_solves
    }

    /// The tick the latest kept advance reached, or 0 before the first.
    pub fn now_fs(&self) -> u64 {
        self.now_fs
    }

    /// Number of variables in the rawfile, `time` included.
    pub fn variable_count(&self) -> usize {
        self.variables.len() + 1
    }

    /// Number of points in the rawfile: one per distinct sampled tick.
    pub fn point_count(&self) -> usize {
        self.rows().count()
    }

    /// The points the rawfile writes, in time order: the tick and the value
    /// of every variable, in declaration order, at the last sample taken on
    /// that tick.
    pub fn points(&self) -> impl Iterator<Item = (u64, &[f64])> + '_ {
        self.rows().map(|row| self.point(row))
    }

    /// The rows that are written: the last one of every tick.
    fn rows(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.ticks.len()).filter(|&row| self.ticks.get(row + 1) != Some(&self.ticks[row]))
    }

    /// The tick and the values of row `row`.
    fn point(&self, row: usize) -> (u64, &[f64]) {
        let width = self.variables.len();
        (
            self.ticks[row],
            &self.values[row * width..(row + 1) * width],
        )
    }

    /// Write the trace as one real transient plot in the SPICE3 rawfile
    /// layout: the header lines, the variable table with `time` first, and
    /// the points either as text or as little-endian doubles.
    pub fn write_raw(&self, out: impl Write, encoding: RawEncoding) -> io::Result<()> {
        self.write_raw_at_scale(out, encoding, Timescale::Femtosecond, self.point_count())
    }

    fn write_raw_at_scale(
        &self,
        mut out: impl Write,
        encoding: RawEncoding,
        timescale: Timescale,
        count: usize,
    ) -> io::Result<()> {
        self.write_header(&mut out, encoding, count)?;
        RawPoints::default().write(&mut out, self, self.ticks.len(), encoding, timescale)?;
        out.flush()
    }

    fn write_header(
        &self,
        mut out: impl Write,
        encoding: RawEncoding,
        count: usize,
    ) -> io::Result<()> {
        writeln!(out, "Title: cosim-bridge trace")?;
        writeln!(out, "Date: Thu Jan  1 00:00:00  1970")?;
        writeln!(out, "Plotname: Transient Analysis")?;
        writeln!(out, "Flags: real")?;
        writeln!(out, "No. Variables: {}", self.variable_count())?;
        writeln!(out, "No. Points: {count}")?;
        writeln!(out, "Variables:")?;
        writeln!(out, "\t0\ttime\ttime")?;
        for (index, (name, quantity)) in self.variables.iter().enumerate() {
            writeln!(out, "\t{}\t{name}\t{}", index + 1, quantity.as_str())?;
        }
        match encoding {
            RawEncoding::Ascii => writeln!(out, "Values:"),
            RawEncoding::Binary => writeln!(out, "Binary:"),
        }
    }
}

// Compare the exact binary64 time with an integer timestamp. Converting the
// timestamp back to double would lose the very difference we need to measure.
fn aligned(seconds: f64, target_fs: u128) -> bool {
    if seconds == 0.0 {
        return target_fs <= 1000;
    }
    let bits = seconds.to_bits();
    let significand = (1u128 << 52) | u128::from(bits & ((1 << 52) - 1));
    // Nonzero u64 ticks yield seconds between 1e-15 and 18447, so the
    // denominator is 2^shift with shift in 38..=102. Both numerators fit.
    let shift = 1023 + 52 - (bits >> 52);
    let numerator = significand * 1_000_000_000_000_000;
    numerator.abs_diff(target_fs << shift) <= 1000u128 << shift
}

#[derive(Default)]
struct RawPoints {
    count: usize,
    previous: Option<f64>,
}

impl RawPoints {
    fn write(
        &mut self,
        mut out: impl Write,
        trace: &AnalogTrace,
        end_row: usize,
        encoding: RawEncoding,
        timescale: Timescale,
    ) -> io::Result<()> {
        for row in trace.rows().take_while(|&row| row < end_row) {
            let (tick, values) = trace.point(row);
            let time = tick as f64 / FS_PER_SECOND;
            let vcd_fs = u128::from(timescale.timestamp(tick) * timescale.unit_fs());
            if self.previous.is_some_and(|previous| previous >= time)
                || !aligned(time, u128::from(tick))
                || !aligned(time, vcd_fs)
            {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("rawfile time precision at {tick} fs cannot preserve ordering and 1 ps alignment"),
                ));
            }
            match encoding {
                RawEncoding::Ascii => {
                    // wq expects the next point's index immediately after
                    // this point's last variable, with no blank separator.
                    writeln!(out, "{}\t{time:.16e}", self.count)?;
                    for value in values {
                        writeln!(out, "\t{value:.16e}")?;
                    }
                }
                RawEncoding::Binary => {
                    out.write_all(&time.to_le_bytes())?;
                    for value in values {
                        out.write_all(&value.to_le_bytes())?;
                    }
                }
            }
            self.count += 1;
            self.previous = Some(time);
        }
        Ok(())
    }
}

/// The run metadata written to `summary.json`. The module documentation
/// gives the schema.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Summary {
    /// SHA-256 of the manifest bytes the run was configured from.
    pub manifest_sha256: [u8; 32],
    /// Last tick of the run.
    pub final_fs: u64,
    /// Why the run ended at [`Self::final_fs`].
    pub stop_reason: StopReason,
    /// Analog advances that moved time and were kept.
    pub step_count: u64,
    /// Distinct ticks registered as breakpoints.
    pub breakpoint_count: u64,
    /// Checkpoint restores.
    pub rollback_count: u64,
    /// Initial-state solves at tick zero.
    pub initial_solve_count: u64,
    /// Time unit of the VCD file.
    pub timescale: Timescale,
    /// Signals in the VCD file.
    pub signal_count: u64,
    /// Value changes in the VCD file after `$dumpvars`.
    pub change_count: u64,
    /// Value encoding of the rawfile.
    pub raw_encoding: RawEncoding,
    /// Variables in the rawfile, `time` included.
    pub variable_count: u64,
    /// Points in the rawfile.
    pub point_count: u64,
}

impl Summary {
    /// The sidecar document: schema version 3, members in schema order, two
    /// spaces of indentation and a final newline.
    pub fn to_json(&self) -> String {
        let digest: String = self
            .manifest_sha256
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect();
        format!(
            concat!(
                "{{\n",
                "  \"schema\": \"{schema}\",\n",
                "  \"schema_version\": {version},\n",
                "  \"manifest_sha256\": \"{digest}\",\n",
                "  \"final_fs\": {final_fs},\n",
                "  \"stop_reason\": \"{stop_reason}\",\n",
                "  \"step_count\": {steps},\n",
                "  \"breakpoint_count\": {breakpoints},\n",
                "  \"rollback_count\": {rollbacks},\n",
                "  \"initial_solve_count\": {initial_solves},\n",
                "  \"vcd\": {{\n",
                "    \"file\": \"{vcd}\",\n",
                "    \"timescale\": \"{timescale}\",\n",
                "    \"signal_count\": {signals},\n",
                "    \"change_count\": {changes}\n",
                "  }},\n",
                "  \"raw\": {{\n",
                "    \"file\": \"{raw}\",\n",
                "    \"encoding\": \"{encoding}\",\n",
                "    \"variable_count\": {variables},\n",
                "    \"point_count\": {points}\n",
                "  }}\n",
                "}}\n",
            ),
            schema = SUMMARY_SCHEMA,
            version = SUMMARY_SCHEMA_VERSION,
            digest = digest,
            final_fs = self.final_fs,
            stop_reason = match self.stop_reason {
                StopReason::StopTick => "stop_tick",
                StopReason::DesignFinished => "design_finished",
            },
            steps = self.step_count,
            breakpoints = self.breakpoint_count,
            rollbacks = self.rollback_count,
            initial_solves = self.initial_solve_count,
            vcd = VCD_FILE,
            timescale = self.timescale.as_str(),
            signals = self.signal_count,
            changes = self.change_count,
            raw = RAW_FILE,
            encoding = self.raw_encoding.as_str(),
            variables = self.variable_count,
            points = self.point_count,
        )
    }
}

/// The two format choices of a bundle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BundleOptions {
    /// Time unit of `trace.vcd`.
    pub timescale: Timescale,
    /// Value encoding of `trace.raw`.
    pub raw_encoding: RawEncoding,
}

/// The signal changed by a digital engine event.
#[derive(Debug, Clone, Copy)]
pub enum DigitalSignal {
    /// Index in the boundary output vector.
    Output(usize),
    /// Index in [`DigitalProbe::internal_signals`].
    Internal(usize),
}

/// Events a digital engine exposes in addition to its settled boundary levels.
pub trait DigitalProbe {
    /// Name and tick-0 value, most significant bit first, of every internal
    /// signal to trace. The list is read once, when recording starts.
    fn internal_signals(&self) -> Vec<(String, Vec<Logic>)> {
        Vec::new()
    }

    /// Report every internal value change since the last call as its tick,
    /// its index into [`Self::internal_signals`] and its new value, in the
    /// order the changes happened.
    fn drain_internal_events(&mut self, _emit: impl FnMut(u64, usize, &[Logic])) {}

    /// Emit internal and boundary output transitions in execution order.
    /// Engines that can drive intermediate output values during one call to
    /// `run_until` or `drive_inputs` must report them here. The default
    /// forwards internal events for engines whose final output snapshot
    /// captures all output changes.
    fn drain_events(&mut self, mut emit: impl FnMut(u64, DigitalSignal, &[Logic])) {
        self.drain_internal_events(|tick, index, value| {
            emit(tick, DigitalSignal::Internal(index), value)
        });
    }
}

/// What an analog engine exposes to the trace: the node voltages and
/// connect-module branch currents the scheduler itself never sees.
pub trait AnalogProbe {
    /// Name and quantity of every traced variable, in rawfile order. The list
    /// is read once, when recording starts.
    fn variables(&self) -> Vec<(String, Quantity)>;

    /// Report every solution point since the last call as its tick and one
    /// value per variable, in time order. The first call reports the initial
    /// point at tick 0, and the call after [`AnalogEngine::initialize`] the
    /// point that solve settled on at tick 0, which replaces it in the
    /// trace. An engine that is rewound need not take back what it
    /// reported: the recorder drops the points of the abandoned interval.
    /// The point at the tick of a jump is the incoming one, as contract 4.4
    /// keeps it: the right-hand state reaches the trace at the next point,
    /// not as a second sample of that tick.
    fn drain_samples(&mut self, emit: impl FnMut(u64, &[f64]));
}

/// A [`DigitalEngine`] that records what its inner engine does: every
/// boundary output and input bit as a signal of its own, and the inner
/// engine's internal signals after them.
///
/// Ordered probe events retain their engine timestamps. The final output
/// snapshot is recorded at the tick the engine was run to, and after each
/// input batch, so an output the batch changes appears at the same tick and
/// after the input. [`Self::finish`] returns the first recording fault.
#[derive(Debug)]
pub struct RecordingDigital<D> {
    inner: D,
    trace: DigitalTrace,
    outputs: usize,
    inputs: usize,
    error: Option<Error>,
    failure: Option<DigitalFailure>,
}

impl<D: DigitalEngine + DigitalProbe> RecordingDigital<D> {
    /// Start recording `inner` at tick 0. `outputs` and `inputs` name the
    /// boundary bits in vector order. Outputs start at the level the engine
    /// drives now and inputs at X, until the analog side drives them. The
    /// inner engine's failure reaches the coordinator through it unchanged.
    pub fn new(inner: D, outputs: &[&str], inputs: &[&str]) -> Result<Self, Error> {
        let levels = inner.outputs();
        if levels.len() != outputs.len() {
            return Err(Error::WidthMismatch {
                what: "boundary outputs".to_owned(),
                expected: outputs.len(),
                found: levels.len(),
            });
        }
        let mut trace = DigitalTrace::new();
        for (name, level) in outputs.iter().zip(levels) {
            trace.add_signal(name, &[level])?;
        }
        for name in inputs {
            trace.add_signal(name, &[Logic::X])?;
        }
        for (name, initial) in inner.internal_signals() {
            trace.add_signal(&name, &initial)?;
        }
        Ok(Self {
            inner,
            trace,
            outputs: outputs.len(),
            inputs: inputs.len(),
            error: None,
            failure: None,
        })
    }

    /// The wrapped engine.
    pub fn inner(&self) -> &D {
        &self.inner
    }

    /// Stop recording and return the engine with its trace, or the first
    /// recording fault of the run.
    pub fn finish(self) -> Result<(D, DigitalTrace), Error> {
        match self.error {
            Some(error) => Err(error),
            None => Ok((self.inner, self.trace)),
        }
    }

    /// Record the internal events the engine has to report and then the
    /// boundary outputs it drives at `at_fs`. A change that repeats the
    /// signal's value records nothing, so an output captured twice on one
    /// tick, after the batch and after the settle, appears once.
    fn capture(&mut self, at_fs: u64) {
        let Self {
            inner,
            trace,
            outputs,
            inputs,
            error,
            ..
        } = self;
        let first_internal = *outputs + *inputs;
        inner.drain_events(|tick_fs, signal, value| {
            let index = match signal {
                DigitalSignal::Output(i) if i < *outputs => i,
                DigitalSignal::Internal(i) if i < trace.signal_count() - first_internal => {
                    first_internal + i
                }
                DigitalSignal::Output(i) | DigitalSignal::Internal(i) => {
                    error.get_or_insert(Error::UnknownSignal(i));
                    return;
                }
            };
            if let Err(fault) = trace.change(tick_fs, SignalId(index), value) {
                error.get_or_insert(fault);
            }
        });
        let levels = inner.outputs();
        if levels.len() != *outputs {
            error.get_or_insert(Error::WidthMismatch {
                what: "boundary outputs".to_owned(),
                expected: *outputs,
                found: levels.len(),
            });
            return;
        }
        for (index, level) in levels.into_iter().enumerate() {
            if let Err(fault) = trace.change(at_fs, SignalId(index), &[level]) {
                error.get_or_insert(fault);
            }
        }
    }
}

impl<D: DigitalEngine + DigitalProbe> DigitalEngine for RecordingDigital<D> {
    fn next_event_fs(&self) -> Option<u64> {
        self.inner.next_event_fs()
    }

    fn run_until(&mut self, until_fs: u64, request_breakpoint: impl FnMut(u64)) -> DigitalStatus {
        let status = self.inner.run_until(until_fs, request_breakpoint);
        self.failure = self.inner.failure();
        if self.failure.is_none() {
            self.capture(until_fs);
        }
        status
    }

    fn observe_until(&mut self, until_fs: u64) -> DigitalStatus {
        let status = self.inner.observe_until(until_fs);
        self.failure = self.inner.failure();
        if self.failure.is_none() {
            self.capture(until_fs);
        }
        status
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        if inputs.len() == self.inputs {
            for (index, level) in inputs.iter().enumerate() {
                let signal = SignalId(self.outputs + index);
                if let Err(fault) = self.trace.change(at_fs, signal, &[*level]) {
                    self.error.get_or_insert(fault);
                }
            }
        } else {
            self.error.get_or_insert(Error::WidthMismatch {
                what: "boundary inputs".to_owned(),
                expected: self.inputs,
                found: inputs.len(),
            });
        }
        self.inner.drive_inputs(at_fs, inputs);
        self.capture(at_fs);
    }

    fn outputs(&self) -> Vec<Logic> {
        self.inner.outputs()
    }

    fn failure(&mut self) -> Option<DigitalFailure> {
        self.failure.clone()
    }
}

/// An [`AnalogEngine`] that records what its inner engine does: the solution
/// points it reports through [`AnalogProbe`], one step per advance that
/// moves time, the distinct breakpoint ticks, one initial-state solve per
/// initialisation and one rollback per restore. A phase call, an advance
/// that returns at the tick it started from, counts no step (the module
/// documentation, "Jumps").
///
/// Its checkpoint is the inner engine's paired with a [`Mark`] of the trace,
/// so a restore returns the trace to where the checkpoint was taken. A
/// recording fault cannot interrupt the run: the first one is kept and
/// returned by [`Self::finish`].
#[derive(Debug)]
pub struct RecordingAnalog<A> {
    inner: A,
    trace: AnalogTrace,
    error: Option<Error>,
}

impl<A: AnalogEngine + AnalogProbe> RecordingAnalog<A> {
    /// Start recording `inner` at tick 0, taking its variables and its
    /// initial point. The point the coordinator's initialisation solves at
    /// tick 0 then takes that point's place.
    pub fn new(inner: A) -> Result<Self, Error> {
        let variables = inner.variables();
        let named: Vec<(&str, Quantity)> = variables
            .iter()
            .map(|(name, quantity)| (name.as_str(), *quantity))
            .collect();
        let mut recording = Self {
            trace: AnalogTrace::new(&named)?,
            inner,
            error: None,
        };
        recording.capture();
        match recording.error.take() {
            Some(error) => Err(error),
            None => Ok(recording),
        }
    }

    /// The wrapped engine.
    pub fn inner(&self) -> &A {
        &self.inner
    }

    /// Stop recording and return the engine with its trace, or the first
    /// recording fault of the run.
    pub fn finish(self) -> Result<(A, AnalogTrace), Error> {
        match self.error {
            Some(error) => Err(error),
            None => Ok((self.inner, self.trace)),
        }
    }

    fn capture(&mut self) {
        let Self {
            inner,
            trace,
            error,
        } = self;
        inner.drain_samples(|tick_fs, values| {
            if let Err(fault) = trace.sample(tick_fs, values) {
                error.get_or_insert(fault);
            }
        });
    }
}

impl<A: AnalogEngine + AnalogProbe> AnalogEngine for RecordingAnalog<A> {
    type Checkpoint = (A::Checkpoint, Mark);

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        let step = self.inner.advance(from_fs, until_fs)?;
        self.capture();
        if step.reached_fs != from_fs {
            self.trace.step(step.reached_fs);
        }
        Ok(step)
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        self.trace.breakpoint(at_fs);
        self.inner.add_breakpoint(at_fs);
        self.capture();
    }

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.inner.initialize(outputs)?;
        self.capture();
        self.trace.initial_solve();
        Ok(())
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        self.inner.apply_outputs(at_fs, outputs)?;
        self.capture();
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.inner.comparator_levels()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.inner.next_wakeup_fs()
    }

    fn checkpoint(&self) -> Option<Self::Checkpoint> {
        self.inner
            .checkpoint()
            .map(|checkpoint| (checkpoint, self.trace.mark()))
    }

    fn restore(&mut self, (checkpoint, mark): Self::Checkpoint) {
        self.inner.restore(checkpoint);
        // Anything still unreported belongs to the abandoned interval.
        self.inner.drain_samples(|_, _| {});
        self.trace.rollback(mark);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scheduler::{Coordinator, Crossing, Jump, Options, WatchSide};

    fn hex(digest: [u8; 32]) -> String {
        digest.iter().map(|byte| format!("{byte:02x}")).collect()
    }

    fn vcd(trace: &DigitalTrace, timescale: Timescale, end_fs: u64) -> String {
        let mut out = Vec::new();
        trace.write_vcd(&mut out, timescale, end_fs).unwrap();
        String::from_utf8(out).unwrap()
    }

    fn raw(trace: &AnalogTrace, encoding: RawEncoding) -> Vec<u8> {
        let mut out = Vec::new();
        trace.write_raw(&mut out, encoding).unwrap();
        out
    }

    #[test]
    fn sha256_matches_the_fips_180_4_example_digests() {
        // The one-block, two-block and long-message examples of the standard.
        assert_eq!(
            hex(sha256(b"")),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            hex(sha256(b"abc")),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            hex(sha256(
                b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"
            )),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
        assert_eq!(
            hex(sha256(&vec![b'a'; 1_000_000])),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"
        );
        // Lengths on either side of the padding boundary take one and two blocks.
        assert_eq!(
            hex(sha256(&[b'a'; 55])),
            "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318"
        );
        assert_eq!(
            hex(sha256(&[b'a'; 56])),
            "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a"
        );
    }

    #[test]
    fn a_vcd_file_holds_four_state_scalars_and_vectors_in_recording_order() {
        let mut trace = DigitalTrace::new();
        let clk = trace.add_signal("clk", &[Logic::Zero]).unwrap();
        let pad = trace.add_signal("pad", &[Logic::Z]).unwrap();
        let bus = trace
            .add_signal("bus", &[Logic::X, Logic::X, Logic::Zero])
            .unwrap();
        trace.change(0, pad, &[Logic::X]).unwrap();
        trace.change(1_500, clk, &[Logic::One]).unwrap();
        trace
            .change(1_500, bus, &[Logic::One, Logic::Z, Logic::Zero])
            .unwrap();
        // Two changes of one signal on one tick stay in order.
        trace.change(2_000, pad, &[Logic::One]).unwrap();
        trace.change(2_000, pad, &[Logic::Z]).unwrap();
        // A repeated value is not a change.
        trace.change(2_500, clk, &[Logic::One]).unwrap();
        assert_eq!(trace.signal_count(), 3);
        assert_eq!(trace.change_count(), 5);
        assert_eq!(trace.last_fs(), 2_000);
        assert_eq!(
            vcd(&trace, Timescale::Femtosecond, 3_000),
            "$version cosim-bridge trace $end\n\
             $timescale 1fs $end\n\
             $scope module cosim $end\n\
             $var wire 1 ! clk $end\n\
             $var wire 1 \" pad $end\n\
             $var wire 3 # bus [2:0] $end\n\
             $upscope $end\n\
             $enddefinitions $end\n\
             #0\n\
             $dumpvars\n\
             0!\n\
             z\"\n\
             bxx0 #\n\
             $end\n\
             x\"\n\
             #1500\n\
             1!\n\
             b1z0 #\n\
             #2000\n\
             1\"\n\
             z\"\n\
             #3000\n"
        );
    }

    #[test]
    fn interleaved_changes_compare_each_signal_with_its_last_accepted_value() {
        use Logic::{One, Zero, X, Z};

        let mut trace = DigitalTrace::new();
        let idle = &[X, Z, Zero, One][..];
        let driven = &[One, Zero, Z, X][..];
        let bus = trace.add_signal("bus", idle).unwrap();
        let clk = trace.add_signal("clk", &[Zero]).unwrap();
        trace.change(1, bus, idle).unwrap();
        trace.change(2, bus, driven).unwrap();
        trace.change(2, clk, &[One]).unwrap();
        trace.change(2, bus, driven).unwrap();
        assert!(matches!(
            trace.change(1, bus, idle),
            Err(Error::OutOfOrder {
                tick_fs: 1,
                last_fs: 2
            })
        ));
        trace.change(2, bus, idle).unwrap();
        trace.change(3, clk, &[One]).unwrap();
        trace.change(3, bus, idle).unwrap();
        assert_eq!(trace.last_fs(), 2);
        trace.change(3, bus, driven).unwrap();

        assert_eq!(trace.change_count(), 4);
        assert_eq!(
            trace.values().collect::<Vec<_>>(),
            [
                (0, 0, idle),
                (0, 1, &[Zero]),
                (2, 0, driven),
                (2, 1, &[One]),
                (2, 0, idle),
                (3, 0, driven),
            ]
        );
        assert_eq!(
            vcd(&trace, Timescale::Femtosecond, 3),
            "$version cosim-bridge trace $end\n\
             $timescale 1fs $end\n\
             $scope module cosim $end\n\
             $var wire 4 ! bus [3:0] $end\n\
             $var wire 1 \" clk $end\n\
             $upscope $end\n\
             $enddefinitions $end\n\
             #0\n\
             $dumpvars\n\
             bxz01 !\n\
             0\"\n\
             $end\n\
             #2\n\
             b10zx !\n\
             1\"\n\
             bxz01 !\n\
             #3\n\
             b10zx !\n"
        );
    }

    #[test]
    fn a_streaming_flush_keeps_the_last_of_several_same_tick_changes() {
        use Logic::{One, Zero, X, Z};

        let mut trace = DigitalTrace::new();
        let bus = trace.add_signal("bus", &[X, X]).unwrap();
        trace.change(5, bus, &[One, Zero]).unwrap();
        trace.change(5, bus, &[Zero, Z]).unwrap();
        trace.discard_written_changes();

        trace.change(6, bus, &[Zero, Z]).unwrap();
        assert_eq!(trace.change_count(), 0);
        assert_eq!(trace.last_fs(), 5);
        trace.change(6, bus, &[One, Zero]).unwrap();
        assert_eq!(trace.change_count(), 1);
    }

    #[test]
    fn vcd_directives_are_escaped_in_scalar_and_vector_references() {
        let mut trace = DigitalTrace::new();
        trace.add_signal("$end", &[Logic::One]).unwrap();
        trace
            .add_signal("$dumpvars", &[Logic::X, Logic::Z])
            .unwrap();
        let text = vcd(&trace, Timescale::Femtosecond, 0);
        assert!(text.contains("$var wire 1 ! \\$end $end\n"));
        assert!(text.contains("$var wire 2 \" \\$dumpvars [1:0] $end\n"));
    }

    #[test]
    fn picosecond_timestamps_round_a_tick_up_and_keep_the_order_of_shared_ones() {
        assert_eq!(Timescale::Picosecond.timestamp(0), 0);
        assert_eq!(Timescale::Picosecond.timestamp(1), 1);
        assert_eq!(Timescale::Picosecond.timestamp(999), 1);
        assert_eq!(Timescale::Picosecond.timestamp(1_000), 1);
        assert_eq!(Timescale::Picosecond.timestamp(1_001), 2);
        assert_eq!(
            Timescale::Picosecond.timestamp(u64::MAX),
            u64::MAX / 1000 + 1
        );
        assert_eq!(Timescale::Femtosecond.timestamp(1_001), 1_001);

        let mut trace = DigitalTrace::new();
        let a = trace.add_signal("a", &[Logic::Zero]).unwrap();
        let b = trace.add_signal("b", &[Logic::Zero]).unwrap();
        trace.change(1_000, a, &[Logic::One]).unwrap();
        trace.change(1_001, b, &[Logic::One]).unwrap();
        trace.change(1_999, a, &[Logic::Zero]).unwrap();
        trace.change(2_000, b, &[Logic::Zero]).unwrap();
        let text = vcd(&trace, Timescale::Picosecond, 2_000);
        let body = text.split_once("$dumpvars\n0!\n0\"\n$end\n").unwrap().1;
        assert!(text.contains("$timescale 1ps $end\n"));
        assert_eq!(body, "#1\n1!\n#2\n1\"\n0!\n0\"\n");
    }

    #[test]
    fn identifier_codes_are_printable_and_distinct() {
        assert_eq!(identifier_code(0), "!");
        assert_eq!(identifier_code(93), "~");
        assert_eq!(identifier_code(94), "!!");
        assert_eq!(identifier_code(95), "\"!");
        let codes: BTreeSet<String> = (0..20_000).map(identifier_code).collect();
        assert_eq!(codes.len(), 20_000);
        assert!(codes
            .iter()
            .all(|code| code.bytes().all(|byte| byte.is_ascii_graphic())));
    }

    #[test]
    fn digital_records_are_checked_before_anything_is_kept() {
        let mut trace = DigitalTrace::new();
        let a = trace.add_signal("a", &[Logic::Zero]).unwrap();
        assert!(matches!(
            trace.add_signal("a", &[Logic::Zero]),
            Err(Error::DuplicateName(name)) if name == "a"
        ));
        for name in ["", "two words", "tab\t", "caf\u{e9}"] {
            assert!(matches!(
                trace.add_signal(name, &[Logic::Zero]),
                Err(Error::InvalidName(_))
            ));
        }
        assert!(matches!(
            trace.add_signal("empty", &[]),
            Err(Error::WidthMismatch { found: 0, .. })
        ));
        trace.change(10, a, &[Logic::One]).unwrap();
        assert!(matches!(
            trace.change(9, a, &[Logic::Zero]),
            Err(Error::OutOfOrder {
                tick_fs: 9,
                last_fs: 10
            })
        ));
        assert!(matches!(
            trace.change(10, a, &[Logic::Zero, Logic::One]),
            Err(Error::WidthMismatch {
                expected: 1,
                found: 2,
                ..
            })
        ));
        assert!(matches!(
            trace.change(10, SignalId(7), &[Logic::Zero]),
            Err(Error::UnknownSignal(7))
        ));
        assert_eq!(trace.change_count(), 1);
        assert_eq!(
            Error::OutOfOrder {
                tick_fs: 9,
                last_fs: 10
            }
            .to_string(),
            "record at 9 fs precedes the latest record at 10 fs"
        );
    }

    fn two_variables() -> AnalogTrace {
        AnalogTrace::new(&[("v(pin)", Quantity::Voltage), ("i(drv)", Quantity::Current)]).unwrap()
    }

    #[test]
    fn an_ascii_rawfile_is_a_real_transient_plot_with_time_first() {
        let mut trace = two_variables();
        trace.sample(0, &[0.0, -0.0]).unwrap();
        trace.sample(1_500, &[1.25, 1.0e-3]).unwrap();
        assert_eq!(trace.variable_count(), 3);
        assert_eq!(trace.point_count(), 2);
        assert_eq!(
            String::from_utf8(raw(&trace, RawEncoding::Ascii)).unwrap(),
            "Title: cosim-bridge trace\n\
             Date: Thu Jan  1 00:00:00  1970\n\
             Plotname: Transient Analysis\n\
             Flags: real\n\
             No. Variables: 3\n\
             No. Points: 2\n\
             Variables:\n\
             \t0\ttime\ttime\n\
             \t1\tv(pin)\tvoltage\n\
             \t2\ti(drv)\tcurrent\n\
             Values:\n\
             0\t0.0000000000000000e0\n\
             \t0.0000000000000000e0\n\
             \t-0.0000000000000000e0\n\
             1\t1.5000000000000001e-12\n\
             \t1.2500000000000000e0\n\
             \t1.0000000000000000e-3\n"
        );
    }

    #[test]
    fn a_binary_rawfile_holds_the_same_points_as_little_endian_doubles() {
        let mut trace = two_variables();
        trace.sample(0, &[0.1, -2.5e-6]).unwrap();
        trace.sample(1, &[0.1 + 0.2, f64::MIN_POSITIVE]).unwrap();
        let ascii = String::from_utf8(raw(&trace, RawEncoding::Ascii)).unwrap();
        let binary = raw(&trace, RawEncoding::Binary);
        let (header, text) = ascii.split_once("Values:\n").unwrap();
        let marker = b"Binary:\n";
        let split = binary
            .windows(marker.len())
            .position(|window| window == marker)
            .unwrap();
        assert_eq!(&binary[..split], header.as_bytes());
        let payload = &binary[split + marker.len()..];
        let doubles: Vec<f64> = (0..payload.len() / 8)
            .map(|index| {
                let mut bytes = [0u8; 8];
                bytes.copy_from_slice(&payload[8 * index..8 * index + 8]);
                f64::from_le_bytes(bytes)
            })
            .collect();
        // Each point's first field is "<index>\t<time>"; drop the index.
        let parsed: Vec<f64> = text
            .lines()
            .map(|line| line.rsplit('\t').next().unwrap().parse().unwrap())
            .collect();
        let expected = [0.0, 0.1, -2.5e-6, 1.0e-15, 0.1 + 0.2, f64::MIN_POSITIVE];
        assert_eq!(payload.len(), 8 * expected.len());
        for ((double, text), value) in doubles.iter().zip(&parsed).zip(expected) {
            assert_eq!(double.to_bits(), value.to_bits());
            assert_eq!(text.to_bits(), value.to_bits());
        }
    }

    #[test]
    fn the_last_sample_of_a_tick_is_the_one_written() {
        let mut trace = two_variables();
        trace.sample(0, &[0.0, 0.0]).unwrap();
        trace.sample(5, &[1.0, 0.0]).unwrap();
        trace.sample(5, &[1.0, 2.0]).unwrap();
        trace.sample(9, &[3.0, 0.0]).unwrap();
        assert_eq!(trace.point_count(), 3);
        let text = String::from_utf8(raw(&trace, RawEncoding::Ascii)).unwrap();
        assert!(text.contains("No. Points: 3\n"));
        assert!(text.contains(
            "1\t5.0000000000000000e-15\n\t1.0000000000000000e0\n\t2.0000000000000000e0\n"
        ));
    }

    #[test]
    fn a_rollback_drops_the_points_and_steps_since_its_mark() {
        let mut trace = two_variables();
        trace.sample(0, &[0.0, 0.0]).unwrap();
        trace.step(10);
        trace.sample(10, &[1.0, 0.0]).unwrap();
        trace.breakpoint(40);
        let kept = raw(&trace, RawEncoding::Binary);
        let mark = trace.mark();
        trace.step(40);
        trace.sample(25, &[2.0, 0.0]).unwrap();
        trace.sample(40, &[3.0, 0.0]).unwrap();
        trace.breakpoint(40);
        trace.breakpoint(55);
        assert_eq!((trace.step_count(), trace.now_fs()), (2, 40));
        trace.rollback(mark);
        assert_eq!(raw(&trace, RawEncoding::Binary), kept);
        assert_eq!((trace.step_count(), trace.now_fs()), (1, 10));
        assert_eq!(trace.breakpoint_count(), 2);
        assert_eq!(trace.rollback_count(), 1);
        // The trace continues from the mark, before the dropped ticks.
        trace.sample(17, &[1.5, 0.0]).unwrap();
        trace.step(17);
        assert_eq!((trace.point_count(), trace.step_count()), (3, 2));
    }

    #[test]
    fn analog_records_are_checked_before_anything_is_kept() {
        assert!(matches!(
            AnalogTrace::new(&[("v(a)", Quantity::Voltage), ("V(A)", Quantity::Voltage)]),
            Err(Error::DuplicateName(name)) if name == "V(A)"
        ));
        assert!(matches!(
            AnalogTrace::new(&[("time", Quantity::Voltage)]),
            Err(Error::DuplicateName(_))
        ));
        assert!(matches!(
            AnalogTrace::new(&[("v (a)", Quantity::Voltage)]),
            Err(Error::InvalidName(_))
        ));
        let mut trace = two_variables();
        trace.sample(10, &[0.0, 0.0]).unwrap();
        assert!(matches!(
            trace.sample(9, &[0.0, 0.0]),
            Err(Error::OutOfOrder {
                tick_fs: 9,
                last_fs: 10
            })
        ));
        assert!(matches!(
            trace.sample(11, &[0.0]),
            Err(Error::WidthMismatch {
                expected: 2,
                found: 1,
                ..
            })
        ));
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(matches!(
                trace.sample(11, &[0.0, bad]),
                Err(Error::NonFinite { name, tick_fs: 11 }) if name == "i(drv)"
            ));
        }
        assert_eq!(trace.point_count(), 1);
    }

    #[test]
    fn the_sidecar_is_schema_version_3_in_a_fixed_member_order() {
        let summary = Summary {
            manifest_sha256: sha256(b"abc"),
            final_fs: 45_000_123,
            stop_reason: StopReason::StopTick,
            step_count: 17,
            breakpoint_count: 8,
            rollback_count: 4,
            initial_solve_count: 2,
            timescale: Timescale::Picosecond,
            signal_count: 3,
            change_count: 12,
            raw_encoding: RawEncoding::Ascii,
            variable_count: 4,
            point_count: 181,
        };
        assert_eq!(
            summary.to_json(),
            r#"{
  "schema": "cosim-bridge.trace-summary",
  "schema_version": 3,
  "manifest_sha256": "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
  "final_fs": 45000123,
  "stop_reason": "stop_tick",
  "step_count": 17,
  "breakpoint_count": 8,
  "rollback_count": 4,
  "initial_solve_count": 2,
  "vcd": {
    "file": "trace.vcd",
    "timescale": "1ps",
    "signal_count": 3,
    "change_count": 12
  },
  "raw": {
    "file": "trace.raw",
    "encoding": "binary",
    "variable_count": 4,
    "point_count": 181
  }
}
"#
            .replace("\"binary\"", "\"ascii\"")
        );
        let defaults = BundleOptions::default();
        assert_eq!(defaults.timescale, Timescale::Femtosecond);
        assert_eq!(defaults.raw_encoding, RawEncoding::Binary);
    }

    /// Drives one output from a script and reports an internal counter.
    #[derive(Debug, Default)]
    struct Scripted {
        outputs: Vec<Logic>,
        events: Vec<(u64, usize, Vec<Logic>)>,
        driven: Vec<(u64, Vec<Logic>)>,
    }

    impl DigitalEngine for Scripted {
        fn next_event_fs(&self) -> Option<u64> {
            None
        }

        fn run_until(&mut self, _: u64, _: impl FnMut(u64)) -> DigitalStatus {
            DigitalStatus::Running
        }

        fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
            self.driven.push((at_fs, inputs.to_vec()));
            // A buffer with a two-bit event counter behind it.
            self.outputs = inputs.to_vec();
            let count = self.driven.len();
            let bit = |mask| {
                if count & mask == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                }
            };
            self.events.push((at_fs, 0, vec![bit(2), bit(1)]));
        }

        fn outputs(&self) -> Vec<Logic> {
            self.outputs.clone()
        }
    }

    impl DigitalProbe for Scripted {
        fn internal_signals(&self) -> Vec<(String, Vec<Logic>)> {
            vec![("count".to_owned(), vec![Logic::Zero, Logic::Zero])]
        }

        fn drain_internal_events(&mut self, mut emit: impl FnMut(u64, usize, &[Logic])) {
            for (tick_fs, index, value) in self.events.drain(..) {
                emit(tick_fs, index, &value);
            }
        }
    }

    fn scripted() -> Scripted {
        Scripted {
            outputs: vec![Logic::Z],
            ..Scripted::default()
        }
    }

    #[test]
    fn level_changes_on_one_tick_reach_the_vcd_in_the_order_they_were_driven() {
        let mut digital = RecordingDigital::new(scripted(), &["y"], &["a"]).unwrap();
        digital.run_until(0, |_| {});
        digital.drive_inputs(15, &[Logic::One]);
        digital.drive_inputs(15, &[Logic::X]);
        assert_eq!(digital.outputs(), [Logic::X]);
        assert_eq!(digital.inner().driven.len(), 2);
        let (_, trace) = digital.finish().unwrap();
        let text = vcd(&trace, Timescale::Femtosecond, 20);
        let body = text.split_once("$enddefinitions $end\n").unwrap().1;
        assert_eq!(
            body,
            "#0\n$dumpvars\nz!\nx\"\nb00 #\n$end\n\
             #15\n1\"\nb01 #\n1!\nx\"\nb10 #\nx!\n#20\n"
        );
    }

    /// An engine that fails its first settle after tick zero.
    #[derive(Default)]
    struct Failing {
        failure: Option<DigitalFailure>,
        failed: bool,
    }

    impl DigitalEngine for Failing {
        fn next_event_fs(&self) -> Option<u64> {
            None
        }

        fn run_until(&mut self, until_fs: u64, _: impl FnMut(u64)) -> DigitalStatus {
            if until_fs > 0 {
                self.failed = true;
                self.failure = Some(DigitalFailure {
                    kind: crate::scheduler::DigitalFailureKind::Timeout,
                    tick_fs: until_fs,
                    diagnosis: "no reply".to_owned(),
                });
            }
            DigitalStatus::Running
        }

        fn drive_inputs(&mut self, _: u64, _: &[Logic]) {}

        fn outputs(&self) -> Vec<Logic> {
            assert!(!self.failed, "the recorder read a failed exchange");
            vec![Logic::Z]
        }

        fn failure(&mut self) -> Option<DigitalFailure> {
            self.failure.take()
        }
    }

    impl DigitalProbe for Failing {}

    #[test]
    fn the_inner_engines_failure_passes_through_the_recorder() {
        let mut digital = RecordingDigital::new(Failing::default(), &["y"], &["a"]).unwrap();
        digital.run_until(0, |_| {});
        assert_eq!(digital.failure(), None);
        digital.run_until(3, |_| {});
        assert_eq!(
            digital.failure(),
            Some(DigitalFailure {
                kind: crate::scheduler::DigitalFailureKind::Timeout,
                tick_fs: 3,
                diagnosis: "no reply".to_owned(),
            })
        );
    }

    #[test]
    fn a_recording_fault_is_kept_for_finish_and_the_run_goes_on() {
        assert!(matches!(
            RecordingDigital::new(scripted(), &["y", "extra"], &["a"]),
            Err(Error::WidthMismatch {
                expected: 2,
                found: 1,
                ..
            })
        ));
        assert!(matches!(
            RecordingDigital::new(scripted(), &["y"], &["y"]),
            Err(Error::DuplicateName(_))
        ));
        let mut digital = RecordingDigital::new(scripted(), &["y"], &["a"]).unwrap();
        digital.drive_inputs(5, &[Logic::One, Logic::Zero]);
        digital.drive_inputs(6, &[Logic::Zero]);
        assert_eq!(digital.inner().driven.len(), 2);
        assert!(matches!(
            digital.finish(),
            Err(Error::WidthMismatch {
                expected: 1,
                found: 2,
                ..
            })
        ));
    }

    /// Reports one point per initial-state solve, at tick 0, and refuses
    /// every call the default of `initialize` would make.
    #[derive(Debug, Default)]
    struct Solving {
        solves: usize,
        points: Vec<(u64, f64)>,
    }

    impl AnalogEngine for Solving {
        type Checkpoint = ();

        fn initialize(&mut self, _: &[Logic]) -> AnalogResult<()> {
            self.solves += 1;
            self.points.push((0, self.solves as f64));
            Ok(())
        }

        fn advance(&mut self, _: u64, _: u64) -> AnalogResult<AnalogStep> {
            unreachable!("this engine is only initialised")
        }

        fn add_breakpoint(&mut self, _: u64) {}

        fn apply_outputs(&mut self, _: u64, _: &[Logic]) -> AnalogResult<()> {
            unreachable!("the trait default must not stand in for the initialisation")
        }

        fn comparator_levels(&self) -> Vec<Logic> {
            Vec::new()
        }

        fn restore(&mut self, _: ()) {}
    }

    impl AnalogProbe for Solving {
        fn variables(&self) -> Vec<(String, Quantity)> {
            vec![("v(node)".to_owned(), Quantity::Voltage)]
        }

        fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
            for (at_fs, value) in self.points.drain(..) {
                emit(at_fs, &[value]);
            }
        }
    }

    #[test]
    fn the_recorder_forwards_each_initial_solve_and_keeps_the_last_solved_point() {
        // The point taken when recording starts is the state the engine was
        // built with; the last point solved at tick 0 replaces it in the
        // rawfile, and each solve is counted.
        let mut engine = Solving::default();
        engine.points.push((0, -1.0));
        let mut analog = RecordingAnalog::new(engine).unwrap();
        analog.initialize(&[]).unwrap();
        analog.initialize(&[]).unwrap();
        let (engine, trace) = analog.finish().unwrap();
        assert_eq!(engine.solves, 2);
        assert_eq!(trace.initial_solve_count(), 2);
        assert_eq!(trace.point_count(), 1);
        let mut bytes = Vec::new();
        trace.write_raw(&mut bytes, RawEncoding::Binary).unwrap();
        let marker = b"\nBinary:\n";
        let at = bytes
            .windows(marker.len())
            .position(|window| window == marker)
            .unwrap()
            + marker.len();
        let point: Vec<f64> = bytes[at..]
            .as_chunks::<8>()
            .0
            .iter()
            .map(|double| f64::from_le_bytes(*double))
            .collect();
        assert_eq!(point, [0.0, 2.0]);
    }

    /// A landing that takes a phase call: either a continuous crossing at 10
    /// with the right limit pending and its completion, or a jump after the
    /// settle at tick zero, on entering the first transient segment. The node
    /// is 0 V on the left of the jump and 1 V on its right, and is sampled at
    /// every tick the engine moves to.
    #[derive(Debug)]
    struct Jumping {
        settle: bool,
        jumped: bool,
        level: Logic,
        samples: Vec<(u64, f64)>,
        calls: Vec<(u64, u64)>,
    }

    impl Jumping {
        fn new(settle: bool) -> Self {
            Self {
                settle,
                jumped: false,
                level: Logic::X,
                samples: vec![(0, 0.0)],
                calls: Vec::new(),
            }
        }

        fn jump(at_fs: u64) -> Jump {
            Jump {
                tick_fs: at_fs,
                comparator: 0,
                incoming: WatchSide {
                    q: 0.0,
                    threshold: 0.5,
                },
                outgoing: WatchSide {
                    q: 1.0,
                    threshold: 0.5,
                },
            }
        }
    }

    impl AnalogEngine for Jumping {
        type Checkpoint = ();

        fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
            self.calls.push((from_fs, until_fs));
            if !self.jumped && (self.settle || from_fs == until_fs) {
                // The phase call: the jump, before any step and with no
                // point of its own.
                self.jumped = true;
                self.level = Logic::One;
                return Ok(AnalogStep {
                    reached_fs: from_fs,
                    crossings: Vec::new(),
                    jumps: vec![Self::jump(from_fs)],
                    right_limit_pending: false,
                });
            }
            let (reached_fs, pending) = match (self.settle, self.jumped) {
                (false, false) => (10, true),
                _ => (until_fs, false),
            };
            self.samples
                .push((reached_fs, f64::from(u8::from(self.jumped))));
            Ok(AnalogStep {
                reached_fs,
                crossings: if pending {
                    vec![Crossing {
                        tick_fs: reached_fs,
                        comparator: 0,
                    }]
                } else {
                    Vec::new()
                },
                jumps: Vec::new(),
                right_limit_pending: pending,
            })
        }

        fn add_breakpoint(&mut self, _: u64) {}

        fn apply_outputs(&mut self, _: u64, _: &[Logic]) -> AnalogResult<()> {
            Ok(())
        }

        fn comparator_levels(&self) -> Vec<Logic> {
            vec![self.level]
        }

        fn restore(&mut self, _: ()) {
            unreachable!("no checkpoint is offered");
        }
    }

    impl AnalogProbe for Jumping {
        fn variables(&self) -> Vec<(String, Quantity)> {
            vec![("v(node)".to_owned(), Quantity::Voltage)]
        }

        fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
            for (at_fs, value) in self.samples.drain(..) {
                emit(at_fs, &[value]);
            }
        }
    }

    #[test]
    fn a_phase_call_counts_no_step_and_adds_no_point_of_its_own() {
        // Both kinds of phase call return at the tick they started from.
        // The recorder counts a step for each advance that moved time and
        // none for them, so `step_count` equals the commit count, and keeps
        // the samples each call reports: the jump tick keeps its incoming
        // point, 0 V, and the right-hand value first appears at the next
        // point the engine moves to. A landing counts as a crossing; a jump
        // after the settle, which commits no tick, does not.
        for (settle, calls, driven, points, crossings) in [
            (
                false,
                vec![(0, 20), (10, 10), (10, 20)],
                vec![(0, vec![Logic::X]), (10, vec![Logic::One])],
                vec![(0, 0.0), (10, 0.0), (20, 1.0)],
                1,
            ),
            (
                true,
                vec![(0, 20), (0, 1), (1, 20)],
                vec![(0, vec![Logic::X]), (1, vec![Logic::One])],
                vec![(0, 0.0), (1, 1.0), (20, 1.0)],
                0,
            ),
        ] {
            let mut analog = RecordingAnalog::new(Jumping::new(settle)).unwrap();
            let mut digital = scripted();
            let summary = Coordinator::new(Options::default())
                .run_to(&mut digital, &mut analog, 20)
                .unwrap();
            let (engine, trace) = analog.finish().unwrap();
            assert_eq!(engine.calls, calls, "settle {settle}");
            assert_eq!(digital.driven, driven, "settle {settle}");
            assert_eq!(
                (summary.commits, summary.crossings),
                (2, crossings),
                "settle {settle}"
            );
            assert_eq!(trace.step_count(), 2, "settle {settle}");
            assert_eq!(trace.now_fs(), 20, "settle {settle}");
            let kept: Vec<(u64, Vec<f64>)> = trace
                .points()
                .map(|(tick_fs, values)| (tick_fs, values.to_vec()))
                .collect();
            let expected: Vec<(u64, Vec<f64>)> = points
                .iter()
                .map(|&(tick_fs, value)| (tick_fs, vec![value]))
                .collect();
            assert_eq!(kept, expected, "settle {settle}");
        }
    }
}
