//! A [`DigitalEngine`] that runs a Verilog design in Icarus Verilog, as an
//! external black box. All times are integer femtoseconds.
//!
//! [`IcarusDigital::compile`] writes a testbench around the design and
//! compiles both with `iverilog`. The testbench instantiates the design once,
//! declares one `reg` per bound input port and one `wire` per bound output
//! port, and is the only thing that talks to the design's environment: it
//! reads one command per line from the simulator's standard input and writes
//! one reply per command to its standard error. The simulator's standard
//! output is left to the design. Compilation uses `iverilog` and a system C
//! compiler (`CC`, or `cc`) to build a small IEEE Std 1800 VPI timing module
//! for the separate `vvp` process. The module uses callbacks exported by
//! `vvp`. It uses no simulator headers, libraries, or copied sources.
//!
//! # Ports
//!
//! The adapter takes the two bit tables of the
//! [binder](crate::boundary::Boundary), as
//! [`Boundary::outputs`](crate::boundary::Boundary::outputs) and
//! [`Boundary::inputs`](crate::boundary::Boundary::inputs) give them, with
//! the port list the binder checked them against. The digital output vector
//! and the digital input vector follow the tables bit for bit, so a
//! packed-vector binding gives the adapter its bits in the order the
//! manifest fixed, and the analog side reads them in that order. A scalar
//! port is a binding without `bits`; a packed vector is a slice `msb:lsb` of
//! a Verilog `wire` or `reg`, or of an `inout` net (see below). Any other
//! shape is [`Error::Unsupported`]: a bit beyond its port's width, a scalar
//! binding of a wider port, a port missing from the list, a port bound as both
//! input and output, an `inout` bit not bound exactly once in each table, a
//! design with no bound bit in either table, or more than [`MAX_BOUND_BITS`]
//! bits on one side, which one command line cannot carry. A port name is
//! `instance.port`; every port must name the same instance, which the
//! testbench instantiates, or none at all, in which case
//! [`Options::instance`] names it.
//!
//! # Input-only designs
//!
//! The output table may be empty while the input table is not: a monitor
//! that observes the analog side and drives nothing. The exchange and the
//! polling lattice are the same, each settle reports zero outputs and no
//! output events, and `$finish` and `$fatal` end the run as in any design.
//! [`Error::OffGrid`] cannot arise from such a design, which has no output
//! to change between landings.
//!
//! # `inout` ports
//!
//! A bound `inout` bit sits in both tables, as the binder puts it there for a
//! `direction = "bidir"` pin: `<port>.drv` in the output vector and
//! `<port>.obs` in the input vector.
//!
//! - **`.obs`** is what everything in the design that reads the net sees
//!   (`0`, `1` or `x`), whether the design drives the bit or releases it. The
//!   design's own drive does not reach its own receivers except through the
//!   analog side, which answers no sooner than the next landing.
//! - **`.drv`** is the design's own drive (`0`, `1`, `z` or `x`).
//!
//! To separate the two, the adapter edits the compiled netlist: readers of
//! the net are connected to a harness register, which the timing module
//! writes together with the other inputs, and the design's driver to a net of
//! its own, which the timing module watches. Every change of the drive is
//! seen at its source, including a pulse that ends within one time step, and
//! a change between landings is [`Error::OffGrid`], as for an output. A bit
//! of a bound port that no table binds reads as the design drives it.
//!
//! The driver's net carries levels without strengths, so a pull would read
//! as a strong level. The adapter therefore runs an `inout` port only when
//! every bit of its net has at most one driver, of default (strong) strength,
//! and refuses it with [`Error::Unsupported`] after compiling when Icarus marks
//! the net as needing resolution. That refuses, on any bit of the port, bound
//! or not: a second driver (a second `assign`, or another module's), `pullup`,
//! `pulldown`, a strength specification, `tri0`, `tri1`, `supply0` or
//! `supply1`, a `bufif`, `notif` or switch primitive (`nmos`, `rnmos`, `cmos`
//! and the like, which pass or reduce strength), and `tran`. Drive an
//! `inout` with one continuous assignment such as
//! `assign sda = low ? 1'b0 : 1'bz;`, and leave the pull-up to the analog
//! side. The check reads the compiled netlist and errs towards refusing: an
//! `assign` that concatenates or replicates a pulled internal net into the
//! port may be refused too. A design that itself `force`s or `release`s a bound `inout` net is
//! not supported and is not detected.
//!
//! # The exchange
//!
//! - **Commands.** `A <tick> <bits>` supplies the full input batch in binder
//!   order. The harness stages the batch and the timing callback applies it
//!   at the start of the requested slot, before active design events. This
//!   includes sampling edges scheduled by the design itself. The first
//!   batch for tick zero initializes the harness input registers before
//!   the design's initial blocks run.
//! - **Replies.** `C <tick> <bits>` reports output changes at the simulator's
//!   femtosecond timestamp. Once active and nonblocking events have drained
//!   at the landing, the harness sends `O <tick> <bits>` with the settled
//!   outputs, followed by `R <tick>`. It immediately blocks on its next
//!   standard-input read. A new batch at the same tick, including a repeated
//!   tick-zero settle, starts another delta cycle at that exact time.
//!   The adapter keeps the transitions of the last exchange, in the order the
//!   testbench saw them, for the
//!   [trace](crate::trace::DigitalProbe::drain_events).
//! - **Finishing.** A clean exit with Icarus's `$finish` announcement at the
//!   landing requires a fresh `O` from the current command. The coordinator
//!   can then commit the final outputs and return
//!   [`DigitalStatus::Finished`]. An announced finish at another tick is
//!   reported as [`FinishTickMismatch`](crate::scheduler::Error::FinishTickMismatch).
//!   A finish at the landing before an `O` is a protocol error. A silent or
//!   unsuccessful exit is [`Error::Exited`]. A design in Icarus's interactive
//!   `$stop` handler times out.
//!
//! # The grid
//!
//! The adapter cannot see what the design will do next, so it promises the
//! coordinator the next tick of a lattice, [`Options::poll_fs`] apart, and
//! [`DigitalEngine::next_event_fs`] returns that. The coordinator lands
//! there, as it does at every analog crossing, and asks the adapter to
//! settle. Each settle is one command and one reply over the pipes. The
//! lattice must be a multiple of the coordinator's precision, or the
//! coordinator lands off its grid and never settles there; the adapter
//! cannot see the precision to check.
//!
//! That keeps the coordinator from advancing past an output change only if
//! every change lands on a tick the coordinator lands on. The testbench
//! reports each change at its own tick, and the adapter checks: a change
//! at any tick other than the one being settled, between two landings, is
//! [`Error::OffGrid`]. The run ends there, before the adapter reports an
//! output for the tick, so the analog side is never driven from a pulse it
//! passed over. A design is therefore compatible when every path from an
//! input change to an output change is a multiple of the polling interval,
//! or zero, and when it never finishes or changes an output between two
//! lattice ticks. The two delays the language admits beyond that are not
//! supported: a free-running clock whose edges fall between lattice ticks
//! moves an output off the grid, and a delay shorter than the interval that
//! reaches an output does the same. Internal signals may change anywhere;
//! only outputs, and the design's drive of bound `inout` ports, are checked.
//!
//! An analog landing off the precision grid, or a stop there, exchanges
//! nothing, but the coordinator still has the adapter
//! [observe](DigitalEngine::observe_until) the interval up to it, so a change
//! passed over is reported before the landing is committed. That costs a
//! round trip per such landing.
//!
//! The lattice costs one pipe round trip and one analog advance per
//! polling tick, including ticks with no design activity.
//!
//! # Failures
//!
//! Every failure is one [`Error`], and the adapter keeps the last one for
//! [`IcarusDigital::take_failure`]; through the coordinator it arrives as
//! [`scheduler::Error::DigitalFailure`](crate::scheduler::Error::DigitalFailure)
//! with the [`kind`](Error::kind) kept and the message verbatim. A failing
//! settle stops and reaps the simulator before the error is returned. The
//! simulator's own output, a design's `$display` included, is kept in the
//! error up to [`DIAGNOSTIC_BYTES`]; the rest is dropped and counted.
//! Dropping the engine stops and reaps a live simulator.

use crate::boundary::{Port, PortDirection, Signal};
use crate::connect::Logic;
use crate::scheduler::{DigitalEngine, DigitalFailure, DigitalFailureKind, DigitalStatus};
use crate::trace::{DigitalProbe, DigitalSignal};
use std::collections::{HashMap, HashSet};
use std::ffi::OsString;
use std::fmt;
use std::fs;
use std::io::{self, BufReader, Read, Write};
use std::num::NonZeroU64;
#[cfg(unix)]
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, SyncSender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// The most bits one side of the boundary may bind: what one command line
/// carries.
pub const MAX_BOUND_BITS: usize = 16_000;
/// Characters for the command prefix, decimal tick, separator and newline.
const COMMAND_OVERHEAD_BYTES: usize = 32;
/// The most bytes of output retained from a diagnostic stream.
pub const DIAGNOSTIC_BYTES: usize = 16 * 1024;
/// The testbench's root module, for `-s`.
const HARNESS_TOP: &str = "cosim_top";
const HARNESS_FILE: &str = "harness.v";
const SIM_FILE: &str = "sim";
const TIMING_NAME: &str = "cosim_timing";
const TIMING_FILE: &str = "cosim_timing.vpi";
const TIMING_SOURCE: &str = include_str!("iverilog_timing.c");
const PS_FS: u64 = 1_000;
const REAP_DRAIN_GRACE: Duration = Duration::from_millis(50);
/// The most of one line of the protocol stream that is read before its
/// newline; a longer line is cut there.
const LINE_BYTES: usize = 4 * MAX_BOUND_BITS;
/// The most output bit transitions one settle retains for the trace.
const MAX_SETTLE_EVENTS: usize = 1 << 16;
const FINISH_MARKER: &[u8] = b"$finish called at ";
/// Longer than the marker and a decimal `u64` tick, so an announcement split
/// between two reads is seen whole.
const FINISH_CARRY_BYTES: usize = 64;
const PROTOCOL_MARKERS: [&str; 4] = ["C ", "O ", "R ", "E "];

/// Limits and programs of a compiled design.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Options {
    /// The polling lattice in femtoseconds: the interval at which the
    /// adapter makes the coordinator land. A multiple of the coordinator's
    /// precision, and of every delay from an input change to an output
    /// change in the design. One picosecond by default.
    pub poll_fs: NonZeroU64,
    /// How long one command may take to answer, and the compile.
    pub timeout: Duration,
    /// The compiler, `iverilog` by default.
    pub compiler: OsString,
    /// The simulator, `vvp` by default.
    pub simulator: OsString,
    /// The instance a port name without one belongs to, `dut` by default.
    pub instance: String,
    /// Parent directory for this compile’s private testbench and executable.
    /// By default the system temporary directory is used and the artifacts
    /// are removed with the engine. A supplied directory keeps the artifacts.
    pub work_dir: Option<PathBuf>,
    /// Arguments for the sources, before them: `-I`, `-D`,
    /// and compatible SystemVerilog compiler flags. The harness uses
    /// SystemVerilog-2012.
    pub design_flags: Vec<OsString>,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            poll_fs: NonZeroU64::new(PS_FS).expect("1 ps is nonzero"),
            timeout: Duration::from_secs(30),
            compiler: OsString::from("iverilog"),
            simulator: OsString::from("vvp"),
            instance: "dut".to_owned(),
            work_dir: None,
            design_flags: Vec::new(),
        }
    }
}

/// What the adapter was doing when it failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// Compiling the testbench and the design.
    Compile,
    /// Starting the simulator.
    Start,
    /// Settling a tick.
    Settle,
}

/// A compile, binding or protocol failure of the adapter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// `iverilog` rejected the design or the testbench, did not finish, or
    /// could not start. The files are kept in `work_dir`.
    Compile {
        /// Where the testbench is.
        work_dir: PathBuf,
        /// How the compiler exited, or `None` when it was stopped or could
        /// not start.
        status: Option<ExitStatus>,
        /// Its output, bounded.
        diagnostics: String,
    },
    /// A binding the adapter does not run.
    Unsupported(String),
    /// The simulator ended before it settled `tick_fs`.
    Exited {
        /// What the adapter was doing.
        stage: Stage,
        /// The tick being settled, when one was.
        tick_fs: Option<u64>,
        /// How the simulator exited, or `None` when the adapter killed it.
        status: Option<ExitStatus>,
        /// Its output and the design's, bounded.
        diagnostics: String,
    },
    /// The compiler or the simulator did not finish its operation within `timeout`.
    Timeout {
        /// What the adapter was doing.
        stage: Stage,
        /// The tick being settled, when one was.
        tick_fs: Option<u64>,
        /// The deadline that passed.
        timeout: Duration,
        /// Its output and the design's, bounded.
        diagnostics: String,
    },
    /// The design changed an output at `tick_fs`, which lies strictly
    /// between the tick `settled_fs` the adapter had settled, if any, and
    /// the tick `settling_fs` it was settling, so no landing can show it.
    OffGrid {
        /// The first output that differs from the last settled levels, as
        /// `port` or `port[bit]`, or `output` when none does.
        output: String,
        /// The tick of the change.
        tick_fs: u64,
        /// The last tick the adapter settled.
        settled_fs: Option<u64>,
        /// The tick the adapter was settling.
        settling_fs: u64,
    },
    /// A reply the protocol does not define, one for another tick, or a
    /// call the engine cannot take.
    Protocol {
        /// What the adapter was doing.
        stage: Stage,
        /// The tick being settled, when one was.
        tick_fs: Option<u64>,
        /// The reply, or what was wrong with the call.
        reply: String,
        /// The simulator's output, bounded.
        diagnostics: String,
    },
    /// A pipe to the simulator failed, or it could not be started.
    Io {
        /// What the adapter was doing.
        stage: Stage,
        /// The tick being settled, when one was.
        tick_fs: Option<u64>,
        /// The fault.
        error: io::ErrorKind,
        /// Its message.
        message: String,
    },
}

impl Error {
    /// The kind the coordinator reports for this failure. A compile failure
    /// and an unsupported binding never reach the coordinator.
    pub fn kind(&self) -> DigitalFailureKind {
        match self {
            Self::Exited { .. } => DigitalFailureKind::Exited,
            Self::Timeout { .. } => DigitalFailureKind::Timeout,
            Self::Compile { .. }
            | Self::Unsupported(_)
            | Self::OffGrid { .. }
            | Self::Protocol { .. }
            | Self::Io { .. } => DigitalFailureKind::Protocol,
        }
    }

    fn tick_fs(&self) -> Option<u64> {
        match self {
            Self::Exited { tick_fs, .. }
            | Self::Timeout { tick_fs, .. }
            | Self::Protocol { tick_fs, .. }
            | Self::Io { tick_fs, .. } => *tick_fs,
            Self::OffGrid { settling_fs, .. } => Some(*settling_fs),
            Self::Compile { .. } | Self::Unsupported(_) => None,
        }
    }

    fn digital_failure(&self) -> DigitalFailure {
        DigitalFailure {
            kind: self.kind(),
            tick_fs: self.tick_fs().unwrap_or(0),
            diagnosis: self.to_string(),
        }
    }
}

fn find_from(haystack: &[u8], needle: &[u8], from: usize) -> Option<usize> {
    haystack[from..]
        .windows(needle.len())
        .position(|window| window == needle)
        .map(|at| at + from)
}

fn status_text(status: Option<ExitStatus>) -> String {
    status.map_or("killed before it exited".to_owned(), |status| {
        status.to_string()
    })
}

fn at(tick_fs: Option<u64>) -> String {
    tick_fs.map_or(String::new(), |tick_fs| {
        format!(" while settling {tick_fs} fs")
    })
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Compile {
                work_dir,
                status,
                diagnostics,
            } => write!(
                f,
                "iverilog ended with {} instead of compiling the design; the testbench is in {}:\n{diagnostics}",
                status_text(*status),
                work_dir.display()
            ),
            Self::Unsupported(why) => {
                write!(f, "the Icarus Verilog adapter cannot bind this boundary: {why}")
            }
            Self::Exited {
                stage,
                tick_fs,
                status,
                diagnostics,
            } => write!(
                f,
                "vvp ended with {} at {stage:?}{}; its output:\n{diagnostics}",
                status_text(*status),
                at(*tick_fs)
            ),
            Self::Timeout {
                stage,
                tick_fs,
                timeout,
                diagnostics,
            } => write!(
                f,
                "{} did not answer within {timeout:?} at {stage:?}{}; its output:\n{diagnostics}",
                if *stage == Stage::Compile { "iverilog" } else { "vvp" },
                at(*tick_fs)
            ),
            Self::OffGrid {
                output,
                tick_fs,
                settled_fs,
                settling_fs,
            } => write!(
                f,
                "the design changed output {output} at {tick_fs} fs, between the tick {} fs the \
                 adapter had settled and {settling_fs} fs it was settling: every output change \
                 must fall on a tick the coordinator lands on, so make each delay from an input \
                 change to an output change a multiple of the polling interval",
                settled_fs.map_or("none".to_owned(), |t| t.to_string())
            ),
            Self::Protocol {
                stage,
                tick_fs,
                reply,
                diagnostics,
            } => write!(
                f,
                "vvp answered {reply:?} at {stage:?}{}; its output:\n{diagnostics}",
                at(*tick_fs)
            ),
            Self::Io {
                stage,
                tick_fs,
                error,
                message,
            } => write!(
                f,
                "the pipe to vvp failed at {stage:?}{}: {error} ({message})",
                at(*tick_fs)
            ),
        }
    }
}

impl std::error::Error for Error {}

/// One port of the design as the testbench declares it.
#[derive(Debug, Clone, PartialEq, Eq)]
struct BoundPort {
    /// The Verilog port name.
    name: String,
    width: u32,
}

/// Where one bit of a boundary vector lives in the testbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Slot {
    /// A port of `Layout::inputs` or `Layout::outputs`, by the table's side.
    Port(usize),
    /// An entry of `Layout::inout_bits`.
    Inout(usize),
}

/// One bound bit of an `inout` port: in both tables.
#[derive(Debug, Clone, PartialEq, Eq)]
struct InoutBit {
    /// Index into `Layout::inouts`.
    port: usize,
    bit: Option<u32>,
    /// Which tables have claimed it.
    observed: bool,
    driven: bool,
}

/// The testbench of one design, with its ports and bit tables.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Layout {
    instance: String,
    inputs: Vec<BoundPort>,
    outputs: Vec<BoundPort>,
    inouts: Vec<BoundPort>,
    inout_bits: Vec<InoutBit>,
    /// For each input-vector index: `(slot, bit)`, in table order.
    input_bits: Vec<(Slot, Option<u32>)>,
    output_bits: Vec<(Slot, Option<u32>)>,
    /// For each output-vector index: `port` or `port[bit]`, for errors.
    output_names: Vec<String>,
}

fn label(port: &str, bit: Option<u32>) -> String {
    bit.map_or(port.to_owned(), |bit| format!("{port}[{bit}]"))
}

impl Layout {
    /// Check the two tables against the port list and place the ports.
    fn new(
        ports: &[Port],
        outputs: &[Signal],
        inputs: &[Signal],
        instance: &str,
    ) -> Result<Self, Error> {
        let unsupported = |why: String| Err(Error::Unsupported(why));
        if outputs.is_empty() && inputs.is_empty() {
            return unsupported("no bit is bound".to_owned());
        }
        for (side, bits) in [("input", inputs.len()), ("output", outputs.len())] {
            if bits > MAX_BOUND_BITS {
                return unsupported(format!(
                    "the {side} vector holds {bits} bits, more than the {MAX_BOUND_BITS} one command carries"
                ));
            }
        }
        let mut layout = Self {
            instance: instance.to_owned(),
            inputs: Vec::new(),
            outputs: Vec::new(),
            inouts: Vec::new(),
            inout_bits: Vec::new(),
            input_bits: Vec::new(),
            output_bits: Vec::new(),
            output_names: Vec::new(),
        };
        for (table, is_input) in [(inputs, true), (outputs, false)] {
            for signal in table {
                layout.place(signal, is_input, ports)?;
            }
        }
        let shared: Vec<&String> = layout
            .inputs
            .iter()
            .map(|port| &port.name)
            .filter(|name| layout.outputs.iter().any(|port| &port.name == *name))
            .collect();
        if let Some(name) = shared.first() {
            return unsupported(format!("port `{name}` is bound as both input and output"));
        }
        if let Some(lone) = layout
            .inout_bits
            .iter()
            .find(|bit| !(bit.observed && bit.driven))
        {
            return unsupported(format!(
                "inout bit `{}` is bound in one table only",
                label(&layout.inouts[lone.port].name, lone.bit)
            ));
        }
        Ok(layout)
    }

    /// Check one table entry and place its port.
    fn place(&mut self, signal: &Signal, is_input: bool, ports: &[Port]) -> Result<(), Error> {
        let unsupported = |why: String| Err(Error::Unsupported(why));
        let (instance, name) = split_port(&signal.port, &self.instance);
        if instance != self.instance {
            return unsupported(format!(
                "port `{}` names instance `{instance}`, the others `{}`",
                signal.port, self.instance
            ));
        }
        let Some(port) = ports.iter().find(|port| port.name == signal.port) else {
            return unsupported(format!(
                "port `{}` of the tables is not in the port list",
                signal.port
            ));
        };
        let side = if is_input { "input" } else { "output" };
        let wanted = if is_input {
            PortDirection::Input
        } else {
            PortDirection::Output
        };
        let inout = port.direction == PortDirection::Inout;
        if !inout && port.direction != wanted {
            return unsupported(format!(
                "port `{}` is {} but sits in the {side} table",
                signal.port, port.direction
            ));
        }
        if let Some(bit) = signal.bit {
            if bit >= port.width {
                return unsupported(format!(
                    "bit {bit} of port `{}` is beyond its width {}",
                    signal.port, port.width
                ));
            }
        } else if port.width != 1 {
            return unsupported(format!(
                "port `{}` is {} bits wide but bound as a scalar",
                signal.port, port.width
            ));
        }
        let table = match (inout, is_input) {
            (true, _) => &mut self.inouts,
            (false, true) => &mut self.inputs,
            (false, false) => &mut self.outputs,
        };
        let index = match table.iter().position(|bound| bound.name == name) {
            Some(index) => index,
            None => {
                table.push(BoundPort {
                    name,
                    width: port.width,
                });
                table.len() - 1
            }
        };
        let slot = if inout {
            // A one-bit port has one bit, however the binding spells it.
            let wide = port.width > 1;
            let found = self
                .inout_bits
                .iter()
                .position(|bound| bound.port == index && (!wide || bound.bit == signal.bit));
            let at = found.unwrap_or_else(|| {
                self.inout_bits.push(InoutBit {
                    port: index,
                    bit: signal.bit,
                    observed: false,
                    driven: false,
                });
                self.inout_bits.len() - 1
            });
            let bound = &mut self.inout_bits[at];
            let claimed = if is_input {
                &mut bound.observed
            } else {
                &mut bound.driven
            };
            if std::mem::replace(claimed, true) {
                return unsupported(format!(
                    "inout bit `{}` is bound twice in the {side} table",
                    label(&signal.port, signal.bit)
                ));
            }
            Slot::Inout(at)
        } else {
            Slot::Port(index)
        };
        if is_input {
            self.input_bits.push((slot, signal.bit));
        } else {
            self.output_bits.push((slot, signal.bit));
            self.output_names.push(label(&signal.port, signal.bit));
        }
        Ok(())
    }

    /// Refuse an `inout` port whose drive cannot be told from its net's
    /// levels, going by the compiled simulation.
    fn check_inout_nets(&self, compiled: &str) -> Result<(), Error> {
        let netlist = Netlist::new(compiled);
        for (index, port) in self.inouts.iter().enumerate() {
            if !netlist.plainly_driven(&format!("\"cosim_io{index}\",")) {
                return Err(Error::Unsupported(format!(
                    "inout port `{}.{}` has more than one driver on a bit, or a pull, weak or \
                     other non-default strength (pullup, tri0, tran, bufif and the like), whose \
                     drive cannot be told from a strong one",
                    self.instance, port.name
                )));
            }
        }
        Ok(())
    }

    fn input_width(&self) -> usize {
        self.input_bits.len()
    }

    fn output_width(&self) -> usize {
        self.output_bits.len()
    }

    /// The testbench source around module `top`.
    fn harness(&self, top: &str) -> String {
        use std::fmt::Write as _;

        // The harness follows the caller's sources; `resetall keeps their
        // directives out of it, and its time unit stays out of theirs.
        let mut text = String::from("`resetall\n`timescale 1fs/1fs\nmodule cosim_top;\n");
        let width = self.input_width();
        if width > 0 {
            writeln!(text, "    function [{}:0] power_on();", width - 1).unwrap();
            writeln!(text, "        reg [{}:0] bits;", width - 1).unwrap();
            text.push_str(
                "        if (!$value$plusargs(\"cosim_power_on=%b\", bits)) bits = 'x;\n         \
                         power_on = bits;\n    endfunction\n",
            );
            writeln!(
                text,
                "    reg [{}:0] initial_inputs = power_on();",
                width - 1
            )
            .unwrap();
            writeln!(text, "    reg [{}:0] vec;", width - 1).unwrap();
        }
        // An `inout` port's observed levels are one more input of the timing
        // module, after the input ports. The bits no table binds are `z`
        // there, and show the design's own drive.
        for (index, port) in self.inputs.iter().enumerate() {
            self.input_harness(&mut text, index, port, Slot::Port(index), 'x');
        }
        for (p, port) in self.inouts.iter().enumerate() {
            let index = self.inputs.len() + p;
            self.input_harness(&mut text, index, port, Slot::Inout(0), 'z');
        }
        for (index, port) in self.outputs.iter().enumerate() {
            writeln!(text, "    wire [{}:0] cosim_out{index};", port.width - 1).unwrap();
        }
        for (index, port) in self.inouts.iter().enumerate() {
            let msb = port.width - 1;
            if port.width > 1 {
                writeln!(text, "    wire [{msb}:0] cosim_io{index};").unwrap();
            } else {
                writeln!(text, "    wire cosim_io{index};").unwrap();
            }
            // The design's own drive of the port, kept by the timing module.
            writeln!(text, "    reg [{msb}:0] cosim_raw{index};").unwrap();
        }

        let connections: Vec<String> = self
            .inputs
            .iter()
            .enumerate()
            .map(|(index, port)| format!(".{}(cosim_in{index})", port.name))
            .chain(
                self.outputs
                    .iter()
                    .enumerate()
                    .map(|(index, port)| format!(".{}(cosim_out{index})", port.name)),
            )
            .chain(
                self.inouts
                    .iter()
                    .enumerate()
                    .map(|(index, port)| format!(".{}(cosim_io{index})", port.name)),
            )
            .collect();
        writeln!(
            text,
            "    {top} {} ({});",
            self.instance,
            connections.join(", ")
        )
        .unwrap();

        self.drive_selects(&mut text);

        let output_selects: Vec<String> = self
            .output_bits
            .iter()
            .map(|&(slot, bit)| {
                let index = match slot {
                    Slot::Port(index) => index,
                    Slot::Inout(k) => return format!("cosim_drv{k}"),
                };
                let port = &self.outputs[index];
                match bit {
                    Some(bit) if port.width > 1 => {
                        format!("{}.{}[{bit}]", self.instance, port.name)
                    }
                    _ => format!("cosim_out{index}"),
                }
            })
            .collect();
        // Verilog has no zero-width vector: an input-only design has no
        // `cosim_outs`, and reports its settled outputs as an empty field.
        let has_outputs = self.output_width() > 0;
        if has_outputs {
            writeln!(
                text,
                "    wire [{}:0] cosim_outs = {{{}}};",
                self.output_width() - 1,
                output_selects.join(", ")
            )
            .unwrap();
        }

        writeln!(
            text,
            "    localparam COSIM_INPUT_PORTS = {};",
            self.inputs.len() + self.inouts.len()
        )
        .unwrap();
        writeln!(
            text,
            "    localparam COSIM_INOUT_PORTS = {};",
            self.inouts.len()
        )
        .unwrap();
        writeln!(text, "    localparam FD_IN = 32'h80000000;").unwrap();
        writeln!(text, "    localparam FD_PROTO = 32'h80000002;").unwrap();
        // $fgets cuts off any text beyond this register's byte capacity.
        let command_reg_bits = 8 * (width + COMMAND_OVERHEAD_BYTES);
        writeln!(text, "    reg [{}:0] line;", command_reg_bits - 1).unwrap();
        text.push_str(
            "    reg [63:0] cosim_tick;\n     \
                 reg cosim_request, cosim_ready;\n     \
                 integer rc, n;\n",
        );
        if has_outputs {
            text.push_str(
                "    always @(cosim_outs) begin\n         \
                     $fdisplay(FD_PROTO, \"C %0d %b\", $time, cosim_outs);\n         \
                     $fflush(FD_PROTO);\n     \
                 end\n",
            );
        }
        text.push_str("    initial begin\n");
        let port_bits = |bits: &[(Slot, Option<u32>)]| -> Vec<(usize, Option<u32>)> {
            bits.iter()
                .filter_map(|&(slot, bit)| match slot {
                    Slot::Port(index) => Some((index, bit)),
                    Slot::Inout(_) => None,
                })
                .collect()
        };
        let inout_bits: Vec<(usize, Option<u32>)> = self
            .inout_bits
            .iter()
            .map(|bound| (bound.port, bound.bit))
            .collect();
        for (ports, bits) in [
            (&self.inputs, port_bits(&self.input_bits)),
            (&self.outputs, port_bits(&self.output_bits)),
            (&self.inouts, inout_bits),
        ] {
            for (index, port) in ports.iter().enumerate() {
                let path = format!("{}.{}", self.instance, port.name);
                let bound = bits
                    .iter()
                    .filter_map(|&(i, bit)| if i == index { bit } else { None });
                let mut condition = format!("$bits({path}) != {}", port.width);
                if let (Some(low), Some(high)) = (bound.clone().min(), bound.max()) {
                    let range = format!("{low} < $low({path}) || {high} > $high({path})");
                    if port.width == 1 {
                        write!(condition, " || (!$isunknown($left({path})) && ({range}))").unwrap();
                    } else {
                        write!(condition, " || {range}").unwrap();
                    }
                }
                if port.width > 1 {
                    // A select of a multidimensional port is a whole word.
                    if let Some(bit) = bits
                        .iter()
                        .find_map(|&(i, bit)| if i == index { bit } else { None })
                    {
                        write!(condition, " || $bits({path}[{bit}]) != 1").unwrap();
                    }
                }
                writeln!(text, "        if ({condition}) begin").unwrap();
                writeln!(text, "            $fdisplay(FD_PROTO, \"E incompatible HDL declaration for {path}\");").unwrap();
                text.push_str(
                    "            $fflush(FD_PROTO);\n            $finish(0);\n        end\n",
                );
            }
        }
        text.push_str("        forever begin\n");
        text.push_str("            rc = $fgets(line, FD_IN);\n");
        text.push_str("            if (rc == 0) $finish(0);\n");
        if width > 0 {
            text.push_str("            n = $sscanf(line, \"A %d %b\", cosim_tick, vec);\n");
            text.push_str("            if (n != 2) begin\n");
        } else {
            text.push_str("            n = $sscanf(line, \"A %d\", cosim_tick);\n");
            text.push_str("            if (n != 1) begin\n");
        }
        text.push_str("                $fdisplay(FD_PROTO, \"E %0s\", line);\n");
        text.push_str("                $fflush(FD_PROTO);\n");
        text.push_str("                $finish(0);\n");
        text.push_str("            end\n");
        for index in 0..self.inputs.len() {
            writeln!(text, "            cosim_stage{index} = map{index}(vec);").unwrap();
        }
        for index in self.inputs.len()..self.inputs.len() + self.inouts.len() {
            writeln!(text, "            cosim_stage{index} = map{index}(vec);").unwrap();
        }
        text.push_str(
            "            cosim_request = ~cosim_request;\n             \
                         @(cosim_ready);\n",
        );
        if !self.inouts.is_empty() {
            // Let the drive and output reports run before the settled line.
            text.push_str("            #0;\n");
        }
        text.push_str(if has_outputs {
            "            $fdisplay(FD_PROTO, \"O %0d %b\", cosim_tick, cosim_outs);\n"
        } else {
            "            $fdisplay(FD_PROTO, \"O %0d \", cosim_tick);\n"
        });
        text.push_str(
            "            $fdisplay(FD_PROTO, \"R %0d\", cosim_tick);\n             \
                         $fflush(FD_PROTO);\n         \
                     end\n     \
                 end\nendmodule\n",
        );
        text
    }

    /// The registers of input `index` of the timing module, and the function
    /// that places the input vector's bits of `wanted` in them. `port` is an
    /// input or `inout` port; for the latter every entry of `inout_bits` of
    /// the port is placed. The other bits are `fill`.
    fn input_harness(
        &self,
        text: &mut String,
        index: usize,
        port: &BoundPort,
        wanted: Slot,
        fill: char,
    ) {
        use std::fmt::Write as _;

        let width = self.input_width();
        let msb = port.width - 1;
        // A layout with no input bit has neither input nor `inout` ports.
        writeln!(
            text,
            "    function [{msb}:0] map{index}(input [{}:0] bits);",
            width - 1
        )
        .unwrap();
        let path = format!("{}.{}", self.instance, port.name);
        if port.width > 1 {
            writeln!(text, "        integer left, right;").unwrap();
            writeln!(text, "        left = $left({path});").unwrap();
            writeln!(text, "        right = $right({path});").unwrap();
        }
        writeln!(text, "        map{index} = 'b{fill};").unwrap();
        for (i, &(slot, bit)) in self.input_bits.iter().enumerate() {
            let placed = match (slot, wanted) {
                (Slot::Inout(k), Slot::Inout(_)) => {
                    self.inout_bits[k].port + self.inputs.len() == index
                }
                _ => slot == wanted,
            };
            if !placed {
                continue;
            }
            let select = position(&path, port.width, bit);
            writeln!(
                text,
                "        map{index}[{select}] = bits[{}];",
                width - 1 - i
            )
            .unwrap();
        }
        writeln!(text, "    endfunction").unwrap();
        writeln!(
            text,
            "    reg [{msb}:0] cosim_in{index} = map{index}(initial_inputs);"
        )
        .unwrap();
        writeln!(text, "    reg [{msb}:0] cosim_stage{index};").unwrap();
    }

    /// The design's own drive of each bound `inout` bit, for the output
    /// vector. The select is procedural: Icarus 12.0 reads `x` from a
    /// continuous assignment whose index calls `$left`.
    fn drive_selects(&self, text: &mut String) {
        use std::fmt::Write as _;

        for (k, bound) in self.inout_bits.iter().enumerate() {
            let port = &self.inouts[bound.port];
            let path = format!("{}.{}", self.instance, port.name);
            let select = position(&path, port.width, bound.bit);
            writeln!(
                text,
                "    reg cosim_drv{k};\n    always begin\n        \
                     cosim_drv{k} = cosim_raw{p}[{select}];\n        \
                     @(cosim_raw{p});\n    end",
                p = bound.port
            )
            .unwrap();
        }
    }

    /// Split each `inout` net of the compiled simulation in two: everything
    /// that read the net reads the harness's observation register
    /// `cosim_in<n>` instead, and the design's drivers of it feed only the
    /// added net `cosim_src<p>`. The timing module then sees every change of
    /// the drive at its source, and writes the observation as it writes any
    /// input. Call after [`Self::check_inout_nets`], which leaves one driver
    /// per bit.
    fn split_inout_nets(&self, compiled: &str) -> Result<String, Error> {
        let mut lines: Vec<String> = compiled.lines().map(str::to_owned).collect();
        for (p, port) in self.inouts.iter().enumerate() {
            let n = self.inputs.len() + p;
            let found = top_scope_net(&lines, &format!("\"cosim_io{p}\","))
                .and_then(|at| Some((at, lines[at].split_once(';')?.0.rsplit_once(", ")?.1)))
                .map(|(at, source)| (at, source.to_owned()))
                .zip(
                    top_scope_net(&lines, &format!("\"cosim_in{n}\","))
                        .and_then(|at| lines[at].split_whitespace().next())
                        .map(str::to_owned),
                );
            let Some(((at, source), observed)) =
                found.filter(|((_, source), _)| node_labels(source).next().is_some())
            else {
                return Err(Error::Unsupported(format!(
                    "inout port `{}.{}` is not compiled to a net this adapter can read",
                    self.instance, port.name
                )));
            };
            for line in &mut lines {
                if line.split(' ').next() != Some(source.as_str()) {
                    *line = replace_operand(line, &source, &observed);
                }
            }
            let msb = port.width - 1;
            lines.insert(
                at + 1,
                format!("vcosim_src{p} .net \"cosim_src{p}\", {msb} 0, {source};  1 drivers"),
            );
        }
        let mut text = lines.join("\n");
        text.push('\n');
        Ok(text)
    }
}

/// The position of `bit` of the design's port `path` in a zero-based
/// testbench vector of the same width.
fn position(path: &str, width: u32, bit: Option<u32>) -> String {
    match bit {
        Some(bit) if width > 1 => format!(
            "($left({path}) > $right({path})) ? {bit} - $right({path}) : $right({path}) - {bit}"
        ),
        _ => "0".to_owned(),
    }
}

/// The line declaring the net or variable `name` in the testbench's own
/// scope. The design may use the same names in its scopes.
fn top_scope_net<S: AsRef<str>>(lines: &[S], name: &str) -> Option<usize> {
    let top = format!(".scope module, \"{HARNESS_TOP}\" \"{HARNESS_TOP}\" ");
    let start = lines.iter().position(|line| {
        let line = line.as_ref();
        // A root scope names no parent.
        line.starts_with("S_") && line.contains(&top) && !line.contains(", S_")
    })? + 1;
    lines[start..]
        .iter()
        .map(AsRef::as_ref)
        .take_while(|line| !line.starts_with("S_"))
        .position(|line| {
            line.starts_with('v')
                && line
                    .split_once(' ')
                    .and_then(|(_, rest)| rest.split_once(' '))
                    .is_some_and(|(_, rest)| rest.starts_with(name))
        })
        .map(|at| at + start)
}

/// `line` with every whole operand `from` replaced by `to`.
fn replace_operand(line: &str, from: &str, to: &str) -> String {
    let mut out = String::with_capacity(line.len());
    for piece in line.split_inclusive([' ', ',', ';']) {
        let word = piece.trim_end_matches([' ', ',', ';']);
        if word == from {
            out.push_str(to);
            out.push_str(&piece[word.len()..]);
        } else {
            out.push_str(piece);
        }
    }
    out
}

/// The functors that drive a strong level, or none, whatever the strength of
/// their inputs. Anything else (`nmos`, `rnmos`, `cmos`, `bufif1` and the
/// like) may pass or reduce a strength.
const STRONG_FUNCTORS: [&str; 11] = [
    "AND", "BUF", "BUFT", "BUFZ", "MUXZ", "NAND", "NOR", "NOT", "OR", "XNOR", "XOR",
];

/// The labelled nodes of a compiled simulation, as far as the strengths of
/// the drivers of a net show in them. Icarus declares a net that needs
/// strength resolution as `.net8`, but a pull or weak driver of some bits of a
/// vector reaches the vector's net through part selects that drop the mark, so
/// the net's sources are followed back too.
struct Netlist<'a> {
    lines: Vec<&'a str>,
    /// Each node's definition, by label.
    nodes: HashMap<&'a str, &'a str>,
    /// The sources of the nets declared `.net8`.
    needs_strength: HashSet<&'a str>,
}

/// The node labels among the operands in `text`: functors and the like,
/// resolvers, constants and island ports. Variables and nets are not nodes.
fn node_labels(text: &str) -> impl Iterator<Item = &str> {
    text.split([' ', ',', ';']).filter(|word| {
        ["L_", "LS_", "RS_", "o0x", "p0x"]
            .iter()
            .any(|p| word.starts_with(p))
    })
}

impl<'a> Netlist<'a> {
    fn new(compiled: &'a str) -> Self {
        let mut netlist = Self {
            lines: compiled.lines().collect(),
            nodes: HashMap::new(),
            needs_strength: HashSet::new(),
        };
        for &line in &netlist.lines {
            let Some((label, definition)) = line.split_once(' ') else {
                continue;
            };
            if definition.starts_with(".net8") {
                netlist.needs_strength.extend(node_labels(definition));
            } else if node_labels(label).next().is_some() {
                netlist.nodes.insert(label, definition);
            }
        }
        netlist
    }

    /// Whether the testbench's net `name` is found, and nothing driving it
    /// has a strength or shares a bit with another driver.
    fn plainly_driven(&self, name: &str) -> bool {
        let Some(at) = top_scope_net(&self.lines, name) else {
            return false;
        };
        let line = self.lines[at];
        if line.split_whitespace().nth(1) != Some(".net") {
            return false;
        }
        let operands = line.split_once(name).map_or("", |(_, rest)| rest);
        let mut pending: Vec<_> = node_labels(operands.split(';').next().unwrap_or("")).collect();
        let mut seen = HashSet::new();
        while let Some(label) = pending.pop() {
            if !seen.insert(label) {
                continue;
            }
            // An island port is a `tran`'s.
            if label.starts_with("p0x") || self.needs_strength.contains(label) {
                return false;
            }
            let Some(definition) = self.nodes.get(label) else {
                return false;
            };
            if definition.starts_with(".resolv")
                || definition.contains("C8<")
                || definition.contains("c8<")
            {
                return false;
            }
            if definition.starts_with(".functor") {
                // A driver: `[s0 s1]` before its operands is its strength.
                // What feeds it does not pass its strength through, unless
                // it is a switch or a tri-state primitive, which is not in
                // the list of functors that always drive strong.
                let head = definition.split(',').next().unwrap_or("");
                let kind = head.split_whitespace().nth(1).unwrap_or("");
                if head.contains('[') || !STRONG_FUNCTORS.contains(&kind) {
                    return false;
                }
            } else {
                pending.extend(node_labels(definition));
            }
        }
        true
    }
}

/// `instance.port` of a port name, or [`Options::instance`] and the name.
fn split_port(name: &str, default_instance: &str) -> (String, String) {
    match name.rsplit_once('.') {
        Some((instance, port)) => (instance.to_owned(), port.to_owned()),
        None => (default_instance.to_owned(), name.to_owned()),
    }
}

/// What the reply thread hands the engine.
#[derive(Debug)]
enum Reply {
    Line(String),
    Eof,
    WriteFailed(io::Error),
}

/// A parsed reply line.
enum Parsed {
    Changed(u64, Vec<Logic>),
    Settled(u64, Vec<Logic>),
    /// The testbench is waiting again after settling this tick.
    Ready(u64),
    /// The testbench refused a command.
    Refused,
    /// Anything else.
    Other,
}

fn parse(text: &str, width: usize) -> Parsed {
    let mut parts = text.split(' ');
    let kind = parts.next();
    let tick = parts.next().and_then(|field| field.parse::<u64>().ok());
    match (kind, tick) {
        (Some("R"), Some(tick)) if parts.next().is_none() => Parsed::Ready(tick),
        (Some("E"), _) => Parsed::Refused,
        (_, Some(tick)) => match parts.next().and_then(|bits| parse_bits(bits, width)) {
            Some(bits) if kind == Some("C") => Parsed::Changed(tick, bits),
            Some(bits) if kind == Some("O") => Parsed::Settled(tick, bits),
            _ => Parsed::Other,
        },
        _ => Parsed::Other,
    }
}

fn bits_text(bits: &[Logic]) -> String {
    bits.iter()
        .map(|bit| match bit {
            Logic::Zero => '0',
            Logic::One => '1',
            Logic::X => 'x',
            Logic::Z => 'z',
        })
        .collect()
}

fn parse_bits(text: &str, width: usize) -> Option<Vec<Logic>> {
    if text.len() != width {
        return None;
    }
    text.chars()
        .map(|c| match c {
            '0' => Some(Logic::Zero),
            '1' => Some(Logic::One),
            'x' | 'X' => Some(Logic::X),
            'z' | 'Z' | '?' => Some(Logic::Z),
            _ => None,
        })
        .collect()
}

/// The tail of a stream, bounded, with the tick of the last `$finish` the
/// simulator announced anywhere in it, retained or not.
#[derive(Debug, Default)]
struct Tail {
    bytes: Vec<u8>,
    dropped: usize,
    /// The end of what has been read, for an announcement split in two.
    carry: Vec<u8>,
    finish_fs: Option<u64>,
}

impl Tail {
    fn push(&mut self, chunk: &[u8]) {
        self.scan_finish(chunk);
        self.bytes.extend_from_slice(chunk);
        let over = self.bytes.len().saturating_sub(DIAGNOSTIC_BYTES);
        if over > 0 {
            self.bytes.drain(..over);
            self.dropped += over;
        }
    }

    /// Note the tick of each `$finish called at <tick> (` as it goes by.
    fn scan_finish(&mut self, chunk: &[u8]) {
        let mut window = std::mem::take(&mut self.carry);
        window.extend_from_slice(chunk);
        let mut from = 0;
        while let Some(at) = find_from(&window, FINISH_MARKER, from) {
            from = at + FINISH_MARKER.len();
            let rest = &window[from..];
            let Some(end) = rest.iter().position(|&byte| byte == b'(') else {
                continue;
            };
            let tick = std::str::from_utf8(&rest[..end])
                .ok()
                .and_then(|digits| digits.trim().parse().ok());
            if tick.is_some() {
                self.finish_fs = tick;
            }
        }
        window.drain(..window.len().saturating_sub(FINISH_CARRY_BYTES));
        self.carry = window;
    }

    fn text(&self) -> String {
        let mut text = String::from_utf8_lossy(&self.bytes).into_owned();
        if self.dropped > 0 {
            text.push_str(&format!("\n[{} earlier bytes dropped]\n", self.dropped));
        }
        text
    }
}

type Shared<T> = Arc<Mutex<T>>;

fn lock<T>(shared: &Shared<T>) -> MutexGuard<'_, T> {
    shared
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Reads `reader` line by line until it ends: lines the protocol defines go
/// to `replies`, the rest to `diagnostics`.
fn read_protocol<R: Read + Send + 'static>(
    reader: R,
    replies: SyncSender<Reply>,
    diagnostics: Shared<Tail>,
) -> io::Result<JoinHandle<()>> {
    thread::Builder::new().spawn(move || {
        let mut reader = BufReader::new(reader);
        let mut line = Vec::new();
        let mut byte = [0u8; 1];
        loop {
            line.clear();
            let mut ended = false;
            loop {
                match reader.read(&mut byte) {
                    Ok(0) => {
                        ended = true;
                        break;
                    }
                    Ok(_) if byte[0] == b'\n' => break,
                    Ok(_) => {
                        if line.len() < LINE_BYTES {
                            line.push(byte[0]);
                        }
                    }
                    Err(_) => {
                        ended = true;
                        break;
                    }
                }
            }
            if !line.is_empty() {
                let text = String::from_utf8_lossy(&line).into_owned();
                if PROTOCOL_MARKERS
                    .iter()
                    .any(|marker| text.starts_with(marker))
                {
                    let _ = replies.send(Reply::Line(text));
                } else {
                    lock(&diagnostics).push(format!("{text}\n").as_bytes());
                }
            }
            if ended {
                let _ = replies.send(Reply::Eof);
                return;
            }
        }
    })
}

/// Reads `reader` to its end into `tail`.
fn read_output<R: Read + Send + 'static>(
    reader: R,
    tail: Shared<Tail>,
) -> io::Result<JoinHandle<()>> {
    thread::Builder::new().spawn(move || {
        let mut reader = BufReader::new(reader);
        let mut chunk = [0u8; 4096];
        while let Ok(count) = reader.read(&mut chunk) {
            if count == 0 {
                return;
            }
            let mut tail = lock(&tail);
            tail.push(&chunk[..count]);
        }
    })
}

/// A design compiled for Icarus Verilog, ready to settle ticks.
#[derive(Debug)]
pub struct IcarusDigital {
    work_dir: PathBuf,
    owns_work_dir: bool,
    simulator: OsString,
    poll_fs: NonZeroU64,
    timeout: Duration,
    layout: Layout,
    harness: String,
    compile_output: String,
    child: Option<Child>,
    commands: Option<Sender<String>>,
    workers: Vec<JoinHandle<()>>,
    replies: Option<Receiver<Reply>>,
    /// The simulator's standard output.
    output: Shared<Tail>,
    /// What it wrote to the protocol stream that the protocol does not
    /// define.
    protocol_output: Shared<Tail>,
    /// The input vector the design was last given.
    inputs: Vec<Logic>,
    /// The batch staged for a tick, and that tick.
    pending: Option<(u64, Vec<Logic>)>,
    /// A call the engine could not take; the next settle reports it.
    pending_error: Option<Error>,
    /// The settled outputs of the last tick.
    outputs: Vec<Logic>,
    /// The tick the adapter settled last, once it has settled one.
    settled_fs: Option<u64>,
    /// The output bit transitions of the last settle, in order, until the
    /// trace drains them.
    events: Vec<(u64, usize, Logic)>,
    /// The tick at which the design finished.
    finished: Option<u64>,
    terminal: bool,
    failure: Option<Error>,
    exit: Option<ExitStatus>,
}

impl IcarusDigital {
    /// Compile `sources`, whose module `top` the testbench instantiates,
    /// for the boundary the two tables describe.
    ///
    /// `outputs` and `inputs` are the binder's tables for the digital output
    /// and input vectors, and `ports` the list they were checked against.
    /// Sources and the generated harness are compiled as SystemVerilog-2012.
    /// The simulator starts at the first settle. The generated files are
    /// kept for inspection on a failing compile.
    pub fn compile(
        sources: &[PathBuf],
        top: &str,
        ports: &[Port],
        outputs: &[Signal],
        inputs: &[Signal],
        options: Options,
    ) -> Result<Self, Error> {
        let layout = Layout::new(ports, outputs, inputs, &options.instance)?;
        let (input_width, output_width) = (layout.input_width(), layout.output_width());
        let harness = layout.harness(top);
        let deadline = Instant::now().checked_add(options.timeout).ok_or_else(|| {
            Error::Unsupported("the timeout exceeds the monotonic clock range".into())
        })?;
        let owns_work_dir = options.work_dir.is_none();
        let parent = options.work_dir.unwrap_or_else(std::env::temp_dir);
        let write_error = |error: io::Error| Error::Io {
            stage: Stage::Compile,
            tick_fs: None,
            error: error.kind(),
            message: error.to_string(),
        };
        fs::create_dir_all(&parent).map_err(write_error)?;
        let work_dir = fresh_dir(&parent.canonicalize().map_err(write_error)?)?;
        fs::write(work_dir.join(HARNESS_FILE), &harness).map_err(write_error)?;
        let mut command = Command::new(&options.compiler);
        command
            .arg("-o")
            .arg(work_dir.join(SIM_FILE))
            .arg("-s")
            .arg(HARNESS_TOP)
            .arg("-g2012")
            .args(&options.design_flags)
            .args(sources)
            // Last: a source without a `timescale must not inherit ours.
            .arg(work_dir.join(HARNESS_FILE))
            .stdin(Stdio::null());
        let compile_error = |status, diagnostics: String| Error::Compile {
            work_dir: work_dir.clone(),
            status,
            diagnostics,
        };
        let (status, tail) = match run_bounded(&mut command, deadline) {
            Ok(run) => run,
            Err(error) => {
                return Err(compile_error(
                    None,
                    format!(
                        "{} could not be started: {error}",
                        options.compiler.to_string_lossy()
                    ),
                ))
            }
        };
        let diagnostics = tail.text();
        match status {
            None => {
                return Err(Error::Timeout {
                    stage: Stage::Compile,
                    tick_fs: None,
                    timeout: options.timeout,
                    diagnostics,
                });
            }
            Some(status) if !status.success() => {
                return Err(compile_error(Some(status), diagnostics));
            }
            Some(_) if !work_dir.join(SIM_FILE).is_file() => {
                return Err(compile_error(
                    status,
                    format!("compiler produced no simulation\n{diagnostics}"),
                ));
            }
            Some(_) => {}
        }
        if !layout.inouts.is_empty() {
            let compiled = fs::read(work_dir.join(SIM_FILE)).map_err(write_error)?;
            // The file names it records need not be UTF-8, so only a netlist
            // that is can be rewritten.
            let split = std::str::from_utf8(&compiled)
                .map_err(|_| Error::Unsupported("the compiled netlist is not UTF-8".to_owned()))
                .and_then(|compiled| {
                    layout.check_inout_nets(compiled)?;
                    layout.split_inout_nets(compiled)
                });
            match split {
                Ok(split) => fs::write(work_dir.join(SIM_FILE), split).map_err(write_error)?,
                Err(error) => {
                    if owns_work_dir {
                        let _ = fs::remove_dir_all(&work_dir);
                    }
                    return Err(error);
                }
            }
        }
        build_timing_module(&work_dir, deadline, options.timeout)?;
        Ok(Self {
            work_dir,
            owns_work_dir,
            simulator: options.simulator,
            poll_fs: options.poll_fs,
            timeout: options.timeout,
            layout,
            harness,
            compile_output: diagnostics,
            child: None,
            commands: None,
            workers: Vec::new(),
            replies: None,
            output: Arc::default(),
            protocol_output: Arc::default(),
            inputs: vec![Logic::X; input_width],
            pending: None,
            pending_error: None,
            outputs: vec![Logic::X; output_width],
            settled_fs: None,
            events: Vec::new(),
            finished: None,
            terminal: false,
            failure: None,
            exit: None,
        })
    }

    /// The testbench the adapter generated.
    pub fn harness(&self) -> &str {
        &self.harness
    }

    /// The directory of the testbench and the compiled simulation.
    pub fn work_dir(&self) -> &Path {
        &self.work_dir
    }

    /// What the compiler printed, bounded.
    pub fn compile_output(&self) -> &str {
        &self.compile_output
    }

    /// The simulator's process id while it runs.
    pub fn pid(&self) -> Option<u32> {
        self.child.as_ref().map(Child::id)
    }

    /// How the simulator exited, once it has.
    pub fn exit_status(&self) -> Option<ExitStatus> {
        self.exit
    }

    /// The failure that ended the engine, if it ended in one. The
    /// coordinator has already reported it; this gives the detail.
    pub fn take_failure(&mut self) -> Option<Error> {
        self.failure.take()
    }

    /// Start the simulator, once.
    fn start(&mut self, until_fs: u64, batch: &[Logic]) -> Result<(), Error> {
        if self.child.is_some() {
            return Ok(());
        }
        let mut command = Command::new(&self.simulator);
        command
            .arg("-M")
            .arg(&self.work_dir)
            .arg("-m")
            .arg(TIMING_NAME)
            .arg(self.work_dir.join(SIM_FILE));
        if until_fs == 0 && !batch.is_empty() {
            command.arg(format!("+cosim_power_on={}", bits_text(batch)));
        }
        let start_error = |error: io::Error| Error::Io {
            stage: Stage::Start,
            tick_fs: Some(until_fs),
            error: error.kind(),
            message: error.to_string(),
        };
        let mut child = spawn_process(command.stdin(Stdio::piped())).map_err(start_error)?;
        let stdout = child.stdout.take().expect("stdout is piped");
        let stderr = child.stderr.take().expect("stderr is piped");
        let mut stdin = child.stdin.take().expect("stdin is piped");
        self.child = Some(child);

        let (sender, receiver) = std::sync::mpsc::sync_channel(16);
        let (command_sender, commands) = std::sync::mpsc::channel::<String>();
        self.workers
            .push(read_output(stdout, Arc::clone(&self.output)).map_err(start_error)?);
        self.workers.push(
            read_protocol(stderr, sender.clone(), Arc::clone(&self.protocol_output))
                .map_err(start_error)?,
        );
        self.workers.push(
            thread::Builder::new()
                .spawn(move || {
                    for command in commands {
                        if let Err(error) = stdin.write_all(command.as_bytes()) {
                            if error.kind() != io::ErrorKind::BrokenPipe {
                                let _ = sender.send(Reply::WriteFailed(error));
                            }
                            break;
                        }
                    }
                })
                .map_err(start_error)?,
        );
        self.commands = Some(command_sender);
        self.replies = Some(receiver);
        Ok(())
    }

    fn diagnostics(&self) -> String {
        let mut text = lock(&self.output).text();
        let other = lock(&self.protocol_output).text();
        if !other.is_empty() {
            text.push_str("the simulator wrote to the protocol stream:\n");
            text.push_str(&other);
        }
        text
    }

    /// Stop and reap the simulator, then let the pipe readers finish.
    fn terminate(&mut self) {
        self.commands = None;
        self.replies = None;
        if let Some(mut child) = self.child.take() {
            self.exit = stop_process(&mut child).ok();
        }
        join_workers(&mut self.workers, Instant::now() + REAP_DRAIN_GRACE);
    }

    /// Wait for a natural exit and drain both streams before interpreting it.
    fn wait_exit(&mut self, deadline: Instant) -> bool {
        loop {
            if let Some(status) = self
                .child
                .as_mut()
                .expect("started")
                .try_wait()
                .ok()
                .flatten()
            {
                self.exit = Some(status);
                self.child = None;
                self.commands = None;
                return join_workers(&mut self.workers, deadline);
            }
            if Instant::now() >= deadline {
                return false;
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    fn protocol(tick_fs: u64, reply: String) -> Error {
        Error::Protocol {
            stage: Stage::Settle,
            tick_fs: Some(tick_fs),
            reply,
            diagnostics: String::new(),
        }
    }

    /// The first output whose level in `changed` differs from the last
    /// settled one, for [`Error::OffGrid`].
    fn offending_output(&self, changed: &[Logic]) -> String {
        self.layout
            .output_names
            .iter()
            .zip(self.outputs.iter().zip(changed))
            .find(|(_, (settled, new))| settled != new)
            .map_or("output".to_owned(), |(name, _)| name.clone())
    }

    /// Read the announced finish tick after a successful exit and stdout EOF.
    fn finished_at(&mut self) -> Option<u64> {
        if !self.exit.is_some_and(|status| status.success()) {
            return None;
        }
        lock(&self.output).finish_fs
    }

    fn timeout_error(&self, tick_fs: u64) -> Error {
        Error::Timeout {
            stage: Stage::Settle,
            tick_fs: Some(tick_fs),
            timeout: self.timeout,
            diagnostics: String::new(),
        }
    }

    /// Send the command for `until_fs` and read its reply. When `observing`,
    /// the landing is off the coordinator's grid: the batch is the one
    /// already applied, and any output change is off the grid too.
    fn settle(
        &mut self,
        until_fs: u64,
        observing: bool,
        deadline: Instant,
    ) -> Result<DigitalStatus, Error> {
        let refused = |reply| Self::protocol(until_fs, reply);
        if self.finished.is_some() || self.terminal {
            return Err(refused("the simulator has already stopped".into()));
        }
        if self.settled_fs.is_some_and(|tick_fs| until_fs < tick_fs) {
            return Err(refused(format!(
                "a settle at {until_fs} fs after the engine settled {} fs",
                self.settled_fs.unwrap_or(0)
            )));
        }
        self.events.clear();
        let staged = if observing { None } else { self.pending.take() };
        let batch = match staged {
            Some((at_fs, bits)) if at_fs == until_fs => bits,
            Some((at_fs, _)) => {
                return Err(refused(format!(
                    "a batch for {at_fs} fs cannot settle {until_fs} fs"
                )))
            }
            None => self.inputs.clone(),
        };
        self.start(until_fs, &batch)?;
        let command = format!("A {until_fs} {}\n", bits_text(&batch));
        // A worker owns the pipe, so even a full pipe cannot keep this call
        // from observing the same deadline as the reply.
        let _ = self.commands.as_ref().expect("started").send(command);
        let width = self.layout.output_width();
        let mut final_outputs = None;
        let mut seen = self.outputs.clone();
        let mut truncated = false;
        loop {
            if Instant::now() >= deadline {
                return Err(self.timeout_error(until_fs));
            }
            let line = match self
                .replies
                .as_ref()
                .expect("started")
                .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            {
                Ok(Reply::Line(line)) => line,
                Ok(Reply::Eof) => {
                    if !self.wait_exit(deadline) {
                        return Err(self.timeout_error(until_fs));
                    }
                    let Some(tick_fs) = self.finished_at() else {
                        return Err(Error::Exited {
                            stage: Stage::Settle,
                            tick_fs: Some(until_fs),
                            status: self.exit,
                            diagnostics: String::new(),
                        });
                    };
                    if tick_fs == until_fs {
                        self.outputs = final_outputs.take().ok_or_else(|| {
                            Self::protocol(until_fs, "the design finished before reporting settled outputs for this command".into())
                        })?;
                    }
                    self.finished = Some(tick_fs);
                    return Ok(DigitalStatus::Finished { tick_fs });
                }
                Ok(Reply::WriteFailed(error)) => {
                    return Err(Error::Io {
                        stage: Stage::Settle,
                        tick_fs: Some(until_fs),
                        error: error.kind(),
                        message: error.to_string(),
                    });
                }
                Err(RecvTimeoutError::Timeout) => return Err(self.timeout_error(until_fs)),
                Err(RecvTimeoutError::Disconnected) => {
                    return Err(Self::protocol(until_fs, "the reply thread ended".into()));
                }
            };
            match parse(&line, width) {
                Parsed::Changed(tick_fs, bits) => {
                    if tick_fs != until_fs || observing {
                        return Err(Error::OffGrid {
                            output: self.offending_output(&bits),
                            tick_fs,
                            settled_fs: self.settled_fs,
                            settling_fs: until_fs,
                        });
                    }
                    for (index, (old, &new)) in seen.iter_mut().zip(&bits).enumerate() {
                        if *old != new {
                            *old = new;
                            if self.events.len() < MAX_SETTLE_EVENTS {
                                self.events.push((tick_fs, index, new));
                            } else {
                                // A design that never ends its slot times
                                // out; one that does cannot be traced whole.
                                truncated = true;
                            }
                        }
                    }
                }
                Parsed::Settled(tick_fs, bits)
                    if tick_fs == until_fs && final_outputs.is_none() =>
                {
                    final_outputs = Some(bits);
                }
                Parsed::Ready(tick_fs) if tick_fs == until_fs && final_outputs.is_some() => {
                    if truncated {
                        return Err(Self::protocol(
                            until_fs,
                            format!(
                                "more than {MAX_SETTLE_EVENTS} output transitions in one settle"
                            ),
                        ));
                    }
                    if !observing {
                        self.settled_fs = Some(until_fs);
                        self.inputs = batch;
                    }
                    self.outputs = final_outputs.expect("checked above");
                    return Ok(DigitalStatus::Running);
                }
                _ => return Err(Self::protocol(until_fs, line)),
            }
        }
    }

    /// One command and its reply, ending the engine on any failure.
    fn exchange(&mut self, until_fs: u64, observing: bool) -> DigitalStatus {
        let deadline = Instant::now() + self.timeout;
        let outcome = match self.pending_error.take() {
            Some(error) => Err(error),
            None => self.settle(until_fs, observing, deadline),
        };
        match outcome {
            Ok(status) => status,
            Err(mut error) => {
                self.terminal = true;
                self.events.clear();
                self.terminate();
                match &mut error {
                    Error::Exited { diagnostics, .. }
                    | Error::Timeout { diagnostics, .. }
                    | Error::Protocol { diagnostics, .. } => *diagnostics = self.diagnostics(),
                    _ => {}
                }
                self.failure = Some(error);
                DigitalStatus::Running
            }
        }
    }

    /// The smallest lattice tick after `tick_fs`.
    fn lattice_after(&self, tick_fs: u64) -> Option<u64> {
        let poll_fs = self.poll_fs.get();
        tick_fs.checked_add(poll_fs - tick_fs % poll_fs)
    }
}

impl DigitalProbe for IcarusDigital {
    fn drain_events(&mut self, mut emit: impl FnMut(u64, DigitalSignal, &[Logic])) {
        for (tick_fs, index, level) in self.events.drain(..) {
            emit(tick_fs, DigitalSignal::Output(index), &[level]);
        }
    }
}

impl Drop for IcarusDigital {
    fn drop(&mut self) {
        self.terminate();
        if self.owns_work_dir {
            let _ = fs::remove_dir_all(&self.work_dir);
        }
    }
}

impl DigitalEngine for IcarusDigital {
    fn next_event_fs(&self) -> Option<u64> {
        if self.finished.is_some() || self.terminal {
            return None;
        }
        self.lattice_after(self.settled_fs.unwrap_or(0))
    }

    fn run_until(&mut self, until_fs: u64, _request_breakpoint: impl FnMut(u64)) -> DigitalStatus {
        self.exchange(until_fs, false)
    }

    fn observe_until(&mut self, until_fs: u64) -> DigitalStatus {
        if self.finished.is_some() || self.terminal {
            return DigitalStatus::Running;
        }
        self.exchange(until_fs, true)
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        if inputs.len() != self.layout.input_width() {
            self.pending_error = Some(Error::Protocol {
                stage: Stage::Settle,
                tick_fs: Some(at_fs),
                reply: format!(
                    "an input batch of {} bits where the boundary has {}",
                    inputs.len(),
                    self.layout.input_width()
                ),
                diagnostics: String::new(),
            });
            return;
        }
        self.pending = Some((at_fs, inputs.to_vec()));
    }

    fn outputs(&self) -> Vec<Logic> {
        self.outputs.clone()
    }

    fn failure(&mut self) -> Option<DigitalFailure> {
        self.failure.as_ref().map(Error::digital_failure)
    }
}

/// Build the standalone timing callback for the external simulator process.
fn build_timing_module(work_dir: &Path, deadline: Instant, timeout: Duration) -> Result<(), Error> {
    let source = work_dir.join("cosim_timing.c");
    fs::write(&source, TIMING_SOURCE).map_err(|error| Error::Io {
        stage: Stage::Compile,
        tick_fs: None,
        error: error.kind(),
        message: error.to_string(),
    })?;
    let mut command = Command::new(std::env::var_os("CC").unwrap_or_else(|| "cc".into()));
    command.args(["-std=c99", "-shared", "-fPIC"]);
    if cfg!(target_os = "macos") {
        command.args(["-undefined", "dynamic_lookup"]);
    }
    command
        .arg("-o")
        .arg(work_dir.join(TIMING_FILE))
        .arg(source)
        .stdin(Stdio::null());
    let (status, diagnostics) =
        run_bounded(&mut command, deadline).map_err(|error| Error::Compile {
            work_dir: work_dir.to_owned(),
            status: None,
            diagnostics: format!("could not build the Icarus timing module: {error}"),
        })?;
    match status {
        Some(status) if status.success() && work_dir.join(TIMING_FILE).is_file() => Ok(()),
        Some(status) => Err(Error::Compile {
            work_dir: work_dir.to_owned(),
            status: Some(status),
            diagnostics: diagnostics.text(),
        }),
        None => Err(Error::Timeout {
            stage: Stage::Compile,
            tick_fs: None,
            timeout,
            diagnostics: diagnostics.text(),
        }),
    }
}

/// A new, empty directory under the system temporary directory.
fn fresh_dir(parent: &Path) -> Result<PathBuf, Error> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    loop {
        let serial = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = parent.join(format!(
            "cosim-bridge-iverilog-{}-{serial}",
            std::process::id()
        ));
        match fs::create_dir(&dir) {
            Ok(()) => return Ok(dir),
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => {}
            Err(error) => {
                return Err(Error::Io {
                    stage: Stage::Compile,
                    tick_fs: None,
                    error: error.kind(),
                    message: format!("cannot create {}: {error}", dir.display()),
                })
            }
        }
    }
}

/// Wait for the I/O workers without letting a descendant that kept a pipe
/// open extend the deadline indefinitely.
fn join_workers(workers: &mut Vec<JoinHandle<()>>, deadline: Instant) -> bool {
    while workers.iter().any(|worker| !worker.is_finished()) {
        if Instant::now() >= deadline {
            return false;
        }
        thread::sleep(Duration::from_millis(1));
    }
    for worker in workers.drain(..) {
        let _ = worker.join();
    }
    true
}

fn spawn_process(command: &mut Command) -> io::Result<Child> {
    #[cfg(unix)]
    command.process_group(0);
    command
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
}

fn stop_process(child: &mut Child) -> io::Result<ExitStatus> {
    #[cfg(unix)]
    {
        unsafe extern "C" {
            fn kill(pid: std::ffi::c_int, signal: std::ffi::c_int) -> std::ffi::c_int;
        }

        // Our unreaped child leads a dedicated process group. Killing that
        // group closes pipes inherited by compiler helpers as well.
        const SIGKILL: std::ffi::c_int = 9;
        let group = -(child.id() as std::ffi::c_int);
        // SAFETY: the unreaped group leader's PID remains reserved, and
        // kill receives only integers from that PID and the POSIX signal.
        unsafe { kill(group, SIGKILL) };
    }
    let _ = child.kill();
    child.wait()
}

/// Run a compiler process and drain its output within the compile deadline.
fn run_bounded(command: &mut Command, deadline: Instant) -> io::Result<(Option<ExitStatus>, Tail)> {
    if Instant::now() >= deadline {
        return Ok((None, Tail::default()));
    }
    let mut child = spawn_process(command)?;
    let tail: Shared<Tail> = Arc::default();
    let mut readers = Vec::new();
    let stdout = child.stdout.take().expect("stdout is piped");
    let stderr = child.stderr.take().expect("stderr is piped");
    for reader in [
        read_output(stdout, Arc::clone(&tail)),
        read_output(stderr, Arc::clone(&tail)),
    ] {
        match reader {
            Ok(reader) => readers.push(reader),
            Err(error) => {
                let _ = stop_process(&mut child);
                join_workers(&mut readers, Instant::now() + REAP_DRAIN_GRACE);
                return Err(error);
            }
        }
    }
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Some(status),
            Ok(None) => {}
            Err(error) => {
                let _ = stop_process(&mut child);
                return Err(error);
            }
        }
        if Instant::now() >= deadline {
            let _ = stop_process(&mut child);
            break None;
        }
        thread::sleep(Duration::from_millis(2));
    };
    let drain_deadline = if status.is_some() {
        deadline
    } else {
        Instant::now() + REAP_DRAIN_GRACE
    };
    let drained = join_workers(&mut readers, drain_deadline);
    let tail = lock(&tail);
    Ok((
        status.filter(|_| drained),
        Tail {
            bytes: tail.bytes.clone(),
            dropped: tail.dropped,
            ..Tail::default()
        },
    ))
}
