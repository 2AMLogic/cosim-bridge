//! A [`DigitalEngine`] that runs a Verilog design in Icarus Verilog, as an
//! external black box. All times are integer femtoseconds.
//!
//! [`IcarusDigital::compile`] writes a testbench around the design and
//! compiles both with `iverilog`. The testbench instantiates the design once,
//! declares one `reg` per bound input port and one `wire` per bound output
//! port, and is the only thing that talks to the design's environment: it
//! reads one command per line from the simulator's standard input and writes
//! one reply per command to its standard error. The simulator's standard
//! output is left to the design. The build needs no simulator library, header
//! or copied source: the adapter is a client of two executables on the path.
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
//! a Verilog `wire` or `reg`. Any other shape is [`Error::Unsupported`]: an
//! `inout` port, a bit beyond its port's width, a scalar binding of a wider
//! port, a port missing from the list, a port bound as both input and
//! output, a design with no bound output, or more than [`MAX_BOUND_BITS`]
//! bits on one side, which one command line cannot carry. A port name is
//! `instance.port`; every port must name the same instance, which the
//! testbench instantiates, or none at all, in which case
//! [`Options::instance`] names it.
//!
//! # The exchange
//!
//! - **Commands.** `A <tick> <bits>` settles `tick`: the bits are the batch
//!   for the tick, the whole input vector in table order. The testbench
//!   applies the batch with one nonblocking assignment that lands in the
//!   tick's own time slot, waits for the slot to end, reports the outputs,
//!   and then reads the next command. It reads nothing while the design
//!   could run: in Icarus Verilog a read of standard input stops the whole
//!   simulation, so the design advances only while the testbench waits for a
//!   slot to end. Every event the design ever executes therefore falls in
//!   some [`DigitalEngine::run_until`] call, and nothing runs ahead of the
//!   coordinator.
//! - **Replies.** `C <tick> <bits>` reports every change of an output as it
//!   happens, at its own tick. `O <tick> <bits>` reports the settled outputs
//!   in the postponed region of the slot, after everything the tick
//!   scheduled. `R <tick> <time>` follows once the slot is over and the
//!   testbench is waiting again, with the simulator's own time there, from
//!   which the adapter reads the design's time base.
//! - **What the design sees.** The batch of a tick is applied before every
//!   event it causes and after every event the design had already scheduled
//!   for that tick: a process the batch wakes, a clock edge it drives or a
//!   level it changes, runs in the same slot with the new levels, and a
//!   delay the design scheduled earlier lands first and sees the previous
//!   batch. An edge the design generates itself at a tick therefore samples
//!   the levels of the tick before; a clock the analog side drives does
//!   not. The design's own `initial` blocks run before the batch of tick
//!   zero and find every input `x`.
//! - **Tick zero.** The coordinator may settle tick zero more than once
//!   ([`Coordinator::with_power_on`](crate::scheduler::Coordinator::with_power_on)).
//!   A simulator's time only moves forward, so each further settle of tick
//!   zero takes the next femtosecond, and the adapter moves the design's
//!   time base along: a later batch of tick zero lands there, and from then
//!   on the design runs that many femtoseconds ahead of the coordinator,
//!   which no delay can show. What the design schedules from its own time
//!   zero, its `initial` blocks, or from an earlier settle of tick zero,
//!   is due one femtosecond per further settle before the tick it was due
//!   at, and the adapter shows it at the tick the coordinator lands on
//!   there. Everything tick zero settles is tick zero, to within a
//!   femtosecond per further settle; a design driven only by batches has no
//!   such error at all.
//! - **Finishing.** A design that calls `$finish` ends the slot it is in,
//!   and the simulator, having exited cleanly, announces the tick on its
//!   standard output. At the tick being settled that is
//!   [`DigitalStatus::Finished`], which the coordinator honours: the final
//!   outputs reach the analog engine. At any other tick it is a finish the
//!   coordinator cannot honour, since the analog landing cannot be rolled
//!   back, and it reports
//!   [`FinishTickMismatch`](crate::scheduler::Error::FinishTickMismatch).
//!   A `$finish(0)`, which announces nothing, and any exit with a nonzero
//!   status are [`Error::Exited`], not a finish. After a `$finish` the
//!   simulator may stop a process in the middle of its statements, so the
//!   adapter trusts only the settled report it had already queued for the
//!   slot: a finish the design schedules into an earlier slot, one
//!   femtosecond before that report in its own time base included, has no
//!   final outputs to show and is reported at its own tick, which the
//!   coordinator refuses. `$stop` puts the simulator into its interactive
//!   mode, where it reads the adapter's commands as its own; such a design
//!   times out.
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
//! only outputs are checked.
//!
//! The cost of the lattice is one pipe round trip and one analog advance
//! per lattice tick, however quiet the design, and nothing else scales
//! with it: a 3 us oscillator at a 1 ns lattice is 3 000 settles. Measured
//! on 2026-12-28 on an 8-vCPU x86-64 host, with a debug build and
//! `cargo test -p cosim-bridge --test iverilog_engine -- --nocapture`,
//! which times each settle of the switched RC and the oscillator: 121 us
//! per settle with Icarus Verilog 13.0 and 95 us with the 12.0-2build2
//! package, most of it the coordinator and the plants, which run too. The
//! precision to choose is the coarsest the run tolerates, not 1 fs.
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
use crate::trace::DigitalProbe;
use std::ffi::OsString;
use std::fmt;
use std::fs;
use std::io::{self, BufReader, Read, Write};
use std::num::NonZeroU64;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// The most bits one side of the boundary may bind: what one command line
/// carries.
pub const MAX_BOUND_BITS: usize = 16_000;
/// The bits of the testbench's command register, eight per character: the
/// input vector of [`MAX_BOUND_BITS`] and 32 characters for `A `, the
/// decimal tick, the separator and the newline. `$fgets` cuts a longer line
/// without an error.
const COMMAND_REG_BITS: usize = 8 * (MAX_BOUND_BITS + 32);
/// The most simulator output an [`Error`] keeps.
pub const DIAGNOSTIC_BYTES: usize = 16 * 1024;
/// The testbench's root module, for `-s`.
const HARNESS_TOP: &str = "cosim_top";
const HARNESS_FILE: &str = "harness.v";
const SIM_FILE: &str = "sim";
const PS_FS: u64 = 1_000;
/// The most of one line of the protocol stream that is read before its
/// newline; a longer line is cut there.
const LINE_BYTES: usize = 4 * MAX_BOUND_BITS;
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
    /// Where to write the testbench and the compiled simulation. A new
    /// directory under the system temporary directory by default, removed
    /// with the engine; one given here is kept.
    pub work_dir: Option<PathBuf>,
    /// Arguments for the sources, after the generated testbench: `-I`, `-D`,
    /// or a `-g` generation in place of the `-g2005` the adapter puts
    /// there, which the testbench is compiled under as well.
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
    /// The simulator did not answer within `timeout`.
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
    /// the tick `settling_fs` it was settling, in either time base, so no
    /// landing can show it.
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
                "vvp did not answer within {timeout:?} at {stage:?}{}; its output:\n{diagnostics}",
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

impl BoundPort {
    /// The testbench's declaration of the port: `reg` for `in`, `wire` for
    /// `out`.
    fn declaration(&self, side: &str, index: usize) -> String {
        let kind = if side == "in" { "reg" } else { "wire" };
        let range = if self.width > 1 {
            format!("[{}:0] ", self.width - 1)
        } else {
            String::new()
        };
        format!("    {kind} {range}cosim_{side}{index};\n")
    }
}

/// The testbench of one design, with its ports and bit tables.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Layout {
    instance: String,
    inputs: Vec<BoundPort>,
    outputs: Vec<BoundPort>,
    /// For each input-vector index: `(port, bit)`, in table order.
    input_bits: Vec<(usize, Option<u32>)>,
    output_bits: Vec<(usize, Option<u32>)>,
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
        if outputs.is_empty() {
            return unsupported("no output is bound".to_owned());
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
        if port.direction == PortDirection::Inout {
            return unsupported(format!(
                "port `{}` is an inout, which this adapter does not run",
                signal.port
            ));
        }
        if port.direction != wanted {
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
        let table = if is_input {
            &mut self.inputs
        } else {
            &mut self.outputs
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
        if is_input {
            self.input_bits.push((index, signal.bit));
        } else {
            self.output_bits.push((index, signal.bit));
            self.output_names.push(label(&signal.port, signal.bit));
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
        let mut text = String::from("`timescale 1fs/1fs\nmodule cosim_top;\n");
        for (kind, ports) in [("in", &self.inputs), ("out", &self.outputs)] {
            for (index, port) in ports.iter().enumerate() {
                text.push_str(&port.declaration(kind, index));
            }
        }
        text.push_str(&format!(
            "    wire [{}:0] cosim_outs = {{{}}};\n",
            self.output_width() - 1,
            self.selects(&self.output_bits, "out")
        ));
        let connections: Vec<String> = self
            .inputs
            .iter()
            .enumerate()
            .map(|(index, port)| (port, "in", index))
            .chain(
                self.outputs
                    .iter()
                    .enumerate()
                    .map(|(index, port)| (port, "out", index)),
            )
            .map(|(port, kind, index)| format!(".{}(cosim_{kind}{index})", port.name))
            .collect();
        text.push_str(&format!(
            "    {top} {} ({});\n",
            self.instance,
            connections.join(", ")
        ));
        text.push_str("    localparam FD_IN = 32'h80000000;\n");
        text.push_str("    localparam FD_PROTO = 32'h80000002;\n");
        text.push_str(&format!("    reg [{}:0] line;\n", COMMAND_REG_BITS - 1));
        text.push_str("    reg [63:0] tick, base, target, delay;\n");
        let width = self.input_width();
        if width > 0 {
            text.push_str(&format!("    reg [{}:0] vec;\n", width - 1));
        }
        text.push_str("    integer rc, n;\n");
        text.push_str("    always @(cosim_outs) begin\n");
        text.push_str("        $fdisplay(FD_PROTO, \"C %0d %b\", $time - base, cosim_outs);\n");
        text.push_str("        $fflush(FD_PROTO);\n");
        text.push_str("    end\n");
        text.push_str("    initial begin\n");
        text.push_str("        base = 0;\n");
        text.push_str("        forever begin\n");
        text.push_str("            rc = $fgets(line, FD_IN);\n");
        text.push_str("            if (rc == 0) $finish;\n");
        if width > 0 {
            text.push_str("            n = $sscanf(line, \"A %d %b\", tick, vec);\n");
            text.push_str("            if (n != 2) begin\n");
        } else {
            text.push_str("            n = $sscanf(line, \"A %d\", tick);\n");
            text.push_str("            if (n != 1) begin\n");
        }
        text.push_str("                $fdisplay(FD_PROTO, \"E %0s\", line);\n");
        text.push_str("                $fflush(FD_PROTO);\n");
        text.push_str("                $finish;\n");
        text.push_str("            end\n");
        text.push_str("            target = tick + base;\n");
        text.push_str("            if (target < $time) begin\n");
        text.push_str("                base = $time - tick;\n");
        text.push_str("                target = $time;\n");
        text.push_str("            end\n");
        text.push_str("            delay = target - $time;\n");
        if width > 0 {
            let selects = self.selects(&self.input_bits, "in");
            text.push_str("            if (delay == 0) begin\n");
            text.push_str(&format!("                {{{selects}}} <= vec;\n"));
            text.push_str("            end else begin\n");
            text.push_str(&format!("                {{{selects}}} <= #delay vec;\n"));
            text.push_str("                #delay;\n");
            text.push_str("            end\n");
        } else {
            text.push_str("            if (delay != 0) #delay;\n");
        }
        text.push_str("            $fstrobe(FD_PROTO, \"O %0d %b\", tick, cosim_outs);\n");
        text.push_str("            #1;\n");
        text.push_str("            $fdisplay(FD_PROTO, \"R %0d %0d\", tick, $time);\n");
        text.push_str("            $fflush(FD_PROTO);\n");
        text.push_str("        end\n");
        text.push_str("    end\n");
        text.push_str("endmodule\n");
        text
    }

    /// The bit-selects of `bits` as a concatenation, most significant first.
    fn selects(&self, bits: &[(usize, Option<u32>)], kind: &str) -> String {
        bits.iter()
            .map(|&(index, bit)| {
                format!(
                    "cosim_{kind}{index}{}",
                    bit.map_or(String::new(), |bit| format!("[{bit}]"))
                )
            })
            .collect::<Vec<_>>()
            .join(", ")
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
}

/// A parsed reply line.
enum Parsed {
    Changed(u64, Vec<Logic>),
    Settled(u64, Vec<Logic>),
    /// The testbench is waiting again: the tick it settled and the
    /// simulator's time there.
    Ready(u64, u64),
    /// The testbench refused a command.
    Refused,
    /// Anything else.
    Other,
}

fn parse(text: &str, width: usize) -> Parsed {
    let mut parts = text.split(' ');
    let kind = parts.next();
    let mut number = || parts.next().and_then(|field| field.parse::<u64>().ok());
    let tick = number();
    match (kind, tick) {
        (Some("R"), Some(tick)) => match number() {
            Some(time) => Parsed::Ready(tick, time),
            None => Parsed::Other,
        },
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
/// simulator announced in it.
#[derive(Debug, Default)]
struct Tail {
    bytes: Vec<u8>,
    dropped: usize,
    finish_called_at: Option<u64>,
}

impl Tail {
    fn push(&mut self, chunk: &[u8]) {
        self.bytes.extend_from_slice(chunk);
        let over = self.bytes.len().saturating_sub(DIAGNOSTIC_BYTES);
        if over > 0 {
            self.bytes.drain(..over);
            self.dropped += over;
        }
    }

    /// Take the tick of the last `$finish called at` the stream carried,
    /// looking at the end of what is there, where the newest one is.
    fn finish_called_at(&mut self) {
        const MARKER: &[u8] = b"$finish called at ";
        let mut from = 0;
        while let Some(at) = find_from(&self.bytes, MARKER, from) {
            let digits: String = self.bytes[at + MARKER.len()..]
                .iter()
                .take_while(|byte| byte.is_ascii_digit() || **byte == b' ')
                .map(|byte| *byte as char)
                .collect();
            if let Ok(tick) = digits.trim().parse() {
                self.finish_called_at = Some(tick);
            }
            from = at + MARKER.len();
        }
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
    replies: Sender<Reply>,
    diagnostics: Shared<Tail>,
) -> JoinHandle<()> {
    thread::spawn(move || {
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
                    if replies.send(Reply::Line(text)).is_err() {
                        return;
                    }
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
fn read_output<R: Read + Send + 'static>(reader: R, tail: Shared<Tail>) -> JoinHandle<()> {
    thread::spawn(move || {
        let mut reader = BufReader::new(reader);
        let mut chunk = [0u8; 4096];
        while let Ok(count) = reader.read(&mut chunk) {
            if count == 0 {
                return;
            }
            let mut tail = lock(&tail);
            tail.push(&chunk[..count]);
            tail.finish_called_at();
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
    stdin: Option<ChildStdin>,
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
    /// The tick at which the design finished.
    finished: Option<u64>,
    /// How far the design's time base sits ahead of the coordinator's, in
    /// femtoseconds: one per further settle of tick zero.
    base_fs: u64,
    /// The tick whose settled outputs the testbench last reported.
    strobed: Option<u64>,
    failure: Option<Error>,
    exit: Option<ExitStatus>,
}

impl IcarusDigital {
    /// Compile `sources`, whose module `top` the testbench instantiates,
    /// for the boundary the two tables describe.
    ///
    /// `outputs` and `inputs` are the binder's tables for the digital output
    /// and input vectors, and `ports` the list they were checked against.
    /// Everything is compiled as Verilog-2005, the testbench included;
    /// [`Options::design_flags`] may name another generation, which then
    /// applies to the testbench too, so it must accept Verilog-2005. The
    /// simulator starts at the first settle. A failing compile keeps
    /// `work_dir` for inspection.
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
        let (work_dir, owns_work_dir) = match options.work_dir {
            Some(dir) => (dir, false),
            None => (fresh_dir()?, true),
        };
        let write_error = |error: io::Error| Error::Io {
            stage: Stage::Compile,
            tick_fs: None,
            error: error.kind(),
            message: error.to_string(),
        };
        fs::create_dir_all(&work_dir).map_err(write_error)?;
        fs::write(work_dir.join(HARNESS_FILE), &harness).map_err(write_error)?;
        let mut command = Command::new(&options.compiler);
        command
            .arg("-o")
            .arg(work_dir.join(SIM_FILE))
            .arg("-s")
            .arg(HARNESS_TOP)
            .arg(work_dir.join(HARNESS_FILE))
            .arg("-g2005")
            .args(&options.design_flags)
            .args(sources)
            .stdin(Stdio::null());
        let compile_error = |status, diagnostics: String| Error::Compile {
            work_dir: work_dir.clone(),
            status,
            diagnostics,
        };
        let (status, tail) = match run_bounded(&mut command, options.timeout) {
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
        let mut diagnostics = tail.text();
        if status.is_none() {
            diagnostics.push_str(&format!(
                "\niverilog did not finish within {:?} and was stopped\n",
                options.timeout
            ));
        } else if !status.is_some_and(|status| status.success()) {
            return Err(compile_error(status, diagnostics));
        }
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
            stdin: None,
            replies: None,
            output: Arc::default(),
            protocol_output: Arc::default(),
            inputs: vec![Logic::X; input_width],
            pending: None,
            pending_error: None,
            outputs: vec![Logic::X; output_width],
            settled_fs: None,
            finished: None,
            base_fs: 0,
            strobed: None,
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
    fn start(&mut self) -> Result<(), Error> {
        if self.child.is_some() {
            return Ok(());
        }
        let mut child = Command::new(&self.simulator)
            .arg(self.work_dir.join(SIM_FILE))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|error| Error::Io {
                stage: Stage::Start,
                tick_fs: None,
                error: error.kind(),
                message: error.to_string(),
            })?;
        let (sender, receiver) = std::sync::mpsc::channel();
        self.output = Arc::default();
        self.protocol_output = Arc::default();
        read_output(
            child.stdout.take().expect("stdout is piped"),
            Arc::clone(&self.output),
        );
        read_protocol(
            child.stderr.take().expect("stderr is piped"),
            sender,
            Arc::clone(&self.protocol_output),
        );
        self.stdin = child.stdin.take();
        self.replies = Some(receiver);
        self.child = Some(child);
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

    /// Stop the simulator if it is alive, and reap it.
    fn terminate(&mut self) {
        if self.exit.is_none() {
            if let Some(child) = self.child.as_mut() {
                let _ = child.kill();
                self.exit = child.wait().ok();
            }
        }
    }

    /// Wait for the simulator to end until `deadline`, then stop it.
    fn wait_exit(&mut self, deadline: Instant) -> Option<ExitStatus> {
        let child = self.child.as_mut().expect("the simulator has started");
        loop {
            match child.try_wait() {
                Ok(Some(status)) => {
                    self.exit = Some(status);
                    return Some(status);
                }
                Ok(None) => {}
                Err(_) => {
                    self.terminate();
                    return self.exit;
                }
            }
            if Instant::now() >= deadline {
                self.terminate();
                return None;
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    fn protocol(&mut self, tick_fs: u64, reply: String) -> Error {
        self.terminate();
        Error::Protocol {
            stage: Stage::Settle,
            tick_fs: Some(tick_fs),
            reply,
            diagnostics: self.diagnostics(),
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

    /// The tick the simulator announced a `$finish` at, in the coordinator's
    /// time base, once the simulator has ended cleanly after one.
    fn finished_at(&mut self) -> Option<u64> {
        if !self.exit.is_some_and(|status| status.success()) {
            return None;
        }
        lock(&self.output)
            .finish_called_at
            .map(|tick_fs| tick_fs.saturating_sub(self.base_fs))
    }

    /// Whether a change the design reports at `tick_fs` belongs to the
    /// settle of `until_fs`: it is that tick, or, once tick zero settled more
    /// than once, the same tick in the design's own time base, which sits
    /// [`Self::base_fs`] femtoseconds behind: what the design schedules from
    /// its own time zero, or from an earlier settle of tick zero, is due
    /// there as much as what a later batch of tick zero schedules is due at
    /// `until_fs`.
    fn on_tick(&self, tick_fs: u64, until_fs: u64) -> bool {
        tick_fs == until_fs || tick_fs.saturating_add(self.base_fs) == until_fs
    }

    /// Send the command for `until_fs` and read its reply.
    fn settle(&mut self, until_fs: u64) -> Result<DigitalStatus, Error> {
        let tick_fs = Some(until_fs);
        let refused = |reply: String| Error::Protocol {
            stage: Stage::Settle,
            tick_fs,
            reply,
            diagnostics: String::new(),
        };
        if self.finished.is_some() {
            return Err(refused(
                "the design has finished; there is no tick left to settle".to_owned(),
            ));
        }
        if self
            .settled_fs
            .is_some_and(|settled_fs| until_fs < settled_fs)
        {
            return Err(refused(format!(
                "a settle at {until_fs} fs after the engine settled {} fs",
                self.settled_fs.unwrap_or(0)
            )));
        }
        let batch = match self.pending.take() {
            Some((at_fs, bits)) if at_fs == until_fs => bits,
            Some((at_fs, _)) => {
                return Err(refused(format!(
                    "a batch for {at_fs} fs cannot settle {until_fs} fs"
                )))
            }
            None => self.inputs.clone(),
        };
        self.start()?;
        let command = format!("A {until_fs} {}", bits_text(&batch));
        let sent = self.stdin.as_mut().map(|stdin| {
            stdin
                .write_all(command.as_bytes())
                .and_then(|()| stdin.write_all(b"\n"))
                .and_then(|()| stdin.flush())
        });
        if let Some(Err(error)) = sent {
            if error.kind() != io::ErrorKind::BrokenPipe {
                self.terminate();
                return Err(Error::Io {
                    stage: Stage::Settle,
                    tick_fs,
                    error: error.kind(),
                    message: error.to_string(),
                });
            }
        }
        self.inputs = batch;
        let deadline = Instant::now() + self.timeout;
        let width = self.layout.output_width();
        loop {
            let line = match self
                .replies
                .as_ref()
                .expect("started")
                .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            {
                Ok(Reply::Line(line)) => line,
                Ok(Reply::Eof) => {
                    self.wait_exit(deadline);
                    return match self.finished_at() {
                        // The strobe of this settle ran before the simulator
                        // stopped, so the finish is in the slot being settled
                        // and the final outputs are in hand, whichever time
                        // base the design finished in. Without the strobe the
                        // simulator stopped one slot early, and the finish is
                        // reported at its own tick for the coordinator to
                        // refuse: the last settled outputs are not final.
                        Some(tick_fs) => {
                            let tick_fs = if self.strobed == Some(until_fs) {
                                until_fs
                            } else {
                                tick_fs
                            };
                            self.finished = Some(tick_fs);
                            Ok(DigitalStatus::Finished { tick_fs })
                        }
                        None => Err(Error::Exited {
                            stage: Stage::Settle,
                            tick_fs,
                            status: self.exit,
                            diagnostics: self.diagnostics(),
                        }),
                    };
                }
                Err(RecvTimeoutError::Timeout) => {
                    self.terminate();
                    return Err(Error::Timeout {
                        stage: Stage::Settle,
                        tick_fs,
                        timeout: self.timeout,
                        diagnostics: self.diagnostics(),
                    });
                }
                Err(RecvTimeoutError::Disconnected) => {
                    return Err(self.protocol(until_fs, "the reply thread ended".to_owned()));
                }
            };
            match parse(&line, width) {
                Parsed::Changed(tick_fs, bits) => {
                    if !self.on_tick(tick_fs, until_fs) {
                        self.terminate();
                        return Err(Error::OffGrid {
                            output: self.offending_output(&bits),
                            tick_fs,
                            settled_fs: self.settled_fs,
                            settling_fs: until_fs,
                        });
                    }
                }
                Parsed::Settled(tick_fs, bits) => {
                    if tick_fs != until_fs {
                        return Err(self.protocol(until_fs, line));
                    }
                    self.outputs = bits;
                    self.strobed = Some(until_fs);
                }
                Parsed::Ready(tick_fs, time_fs) => {
                    if tick_fs != until_fs {
                        return Err(self.protocol(until_fs, line));
                    }
                    // The testbench waits one femtosecond past the tick; the
                    // rest is how far the design's time base has moved.
                    self.base_fs = time_fs.saturating_sub(tick_fs + 1);
                    self.settled_fs = Some(until_fs);
                    return Ok(DigitalStatus::Running);
                }
                Parsed::Refused | Parsed::Other => return Err(self.protocol(until_fs, line)),
            }
        }
    }

    /// The smallest lattice tick after `tick_fs`.
    fn lattice_after(&self, tick_fs: u64) -> u64 {
        let poll_fs = self.poll_fs.get();
        tick_fs
            .saturating_add(1)
            .div_ceil(poll_fs)
            .saturating_mul(poll_fs)
    }
}

impl DigitalProbe for IcarusDigital {}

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
        self.finished
            .is_none()
            .then(|| self.lattice_after(self.settled_fs.unwrap_or(0)))
    }

    fn run_until(&mut self, until_fs: u64, _request_breakpoint: impl FnMut(u64)) -> DigitalStatus {
        let outcome = match self.pending_error.take() {
            Some(error) => Err(error),
            None => self.settle(until_fs),
        };
        match outcome {
            Ok(status) => status,
            Err(error) => {
                self.failure = Some(error);
                DigitalStatus::Running
            }
        }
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

/// A new, empty directory under the system temporary directory.
fn fresh_dir() -> Result<PathBuf, Error> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    loop {
        let serial = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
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

/// Run `command` to its end, stopping it after `timeout`, and return how it
/// exited, `None` when it was stopped, with the tail of both its streams.
fn run_bounded(command: &mut Command, timeout: Duration) -> io::Result<(Option<ExitStatus>, Tail)> {
    let mut child = command
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;
    let tail: Shared<Tail> = Arc::default();
    let mut readers = Vec::new();
    if let Some(stream) = child.stdout.take() {
        readers.push(read_output(stream, Arc::clone(&tail)));
    }
    if let Some(stream) = child.stderr.take() {
        readers.push(read_output(stream, Arc::clone(&tail)));
    }
    let deadline = Instant::now() + timeout;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Some(status),
            Ok(None) => {}
            Err(error) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(error);
            }
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            break None;
        }
        thread::sleep(Duration::from_millis(2));
    };
    for reader in readers {
        let _ = reader.join();
    }
    let tail = lock(&tail);
    Ok((
        status,
        Tail {
            bytes: tail.bytes.clone(),
            dropped: tail.dropped,
            finish_called_at: tail.finish_called_at,
        },
    ))
}
