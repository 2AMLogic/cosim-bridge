//! An [`AnalogEngine`] backed by one external `ngspice` child process over
//! pipes: the black-box adapter of plan item 4 of the
//! [README](https://github.com/2AMLogic/cosim-bridge). The child runs the
//! user's netlist; the engine owns its analysis line, its stops and its
//! source changes, and never reads anything but the program's own printed
//! answers. Nothing here links the simulator's library or reads its source
//! ([`CONTRIBUTING.md`](https://github.com/2AMLogic/cosim-bridge/blob/main/CONTRIBUTING.md),
//! the licence boundary).
//!
//! # The protocol
//!
//! The child is started as `ngspice -n -p`, pipe mode, with no deck file:
//! the netlist enters line by line as `circbyline` commands, then the
//! engine's own `.tran` line, then `.end`. Every exchange sends a batch of
//! commands followed by `echo` of a fresh sentinel and reads the child's
//! standard output up to that sentinel, so no answer is read before the
//! child has finished the batch, and a child that never answers is caught
//! by [`Options::timeout`]. Values come back from `print` at `numdgt=17`,
//! which prints a double with enough digits to round-trip. The child's
//! standard error, where it reports its stops and its solver failures, is
//! drained on its own thread and kept as a tail for the diagnosis an error
//! carries.
//!
//! # The landing
//!
//! The contract wants the solution at the first tick at or after a crossing
//! ([`scheduler`](crate::scheduler) module docs). A child cannot rewind:
//! its snapshot commands do not restore the solution, and a `stop when
//! v(node)` breakpoint fires at the child's first time point past the
//! threshold, up to one maximum step late. So an advance that meets a
//! crossing is two passes:
//!
//! 1. **A proposal.** `stop when time = until` and, for each comparator, a
//!    stop on the threshold it is armed for; then `resume`. The child lands
//!    at the horizon, or at its first point past a threshold.
//! 2. **The landing.** When a comparator reached its threshold and the
//!    child is not exactly on the tick its crossing rounds up to (dated on
//!    the child's unrounded times), the engine replays the
//!    run to `from_fs`: the child's plots and stops are cleared, every
//!    source is set back to its first stamp of tick zero, and the committed
//!    landings are re-enacted, each pause at its own tick with every source
//!    change made there, tick zero's included, so the child
//!    returns to the solution it had at `from_fs`. Then `stop when time =
//!    <tick>` and `resume` put the solution exactly at the crossing tick,
//!    where the feedback is applied before the next advance. Every
//!    comparator that reached a threshold on the child's points up to that
//!    tick is reported with it, even one that has left the threshold again.
//!
//! A verified time stop is committed at the tick that was asked for. A
//! crossing is dated at the ceiling of its interpolated time. A strict
//! rise starts at the first tick strictly after the interpolated root. If
//! that tick precedes the proposal's observed rise, replay must confirm
//! the rise before committing it. Where the child's `f64` time in seconds
//! cannot resolve a tick (a crossing past about `5.6e14` fs, a horizon
//! past `2^52` fs) the advance fails with [`Error::TimingPrecision`].
//!
//! A replay sends commands for up to 64 landings in one exchange. The
//! child pauses at each landing, preserving its solver steps around
//! nearby source corners. Each replay costs the whole
//! committed history (`docs/notes/run-length-cost.md`), so the engine
//! is conservative ([`AnalogEngine::checkpoint`] is `None`) and the
//! coordinator never asks it to restore. A crossing is dated by linear
//! interpolation between the two points around it, so its time carries that
//! interpolation's error, about `h^2 / (8 tau)` for a signal of time
//! constant `tau` sampled every `h`, on top of the solver's own error at
//! the step settings the deck and [`Options::max_step_fs`] fix. That is
//! numerical agreement with the circuit, not the exact tick: the tick is
//! exact in the sense that the solution the digital side reacts to is the
//! child's solution at that tick.
//!
//! # Limits observed on the pinned release
//!
//! Measured on ngspice-47, x86-64 ([`tests/ngspice_engine.rs`] and
//! `docs/notes/ngspice-pipe-feasibility.md`):
//!
//! - A `stop when time = T` less than about `1.5e-4` of the maximum step
//!   after the child's current time is dropped without a word, and the run
//!   goes on to its end. The engine refuses such an interval with
//!   [`Error::IntervalTooShort`] before it proposes one; with a maximum
//!   step of 5 ps or less every interval of a femtosecond or more is
//!   honoured ([`min_interval_fs`]).
//! - A comparator is evaluated at the child's time points alone. One on a
//!   node the drive steps directly, through no capacitance, is seen at the
//!   first point after the step and dated up to one step late.
//! - A `circbyline` command of more than about a thousand words is dropped
//!   with only a line on standard error. A library's `.model` card, its
//!   continuations joined, can be far longer, so a long card is sent as `+`
//!   continuation lines.
//! - A source change is a step: the source takes its new value at the
//!   committed tick, after the point the engine has read there. On the
//!   `Drive` path a finite rise belongs in the netlist; the manifest path
//!   generates the ramps its profiles ask for (below).
//! - The circuit starts from its operating point, solved with the stamps
//!   the digital side settled at, as section 4.5 of the co-simulation
//!   contract orders; a netlist prescribes its initial energy with `.ic`
//!   as any operating point does, never with `uic`, which the engine's
//!   analysis line does not carry.
//! - One child serves one engine. A run is deterministic because the
//!   command sequence is. A replay that does not reproduce the committed
//!   values of the watched and compared nodes bit for bit, as with a random
//!   source in the netlist, fails with [`Error::ReplayMismatch`] before any
//!   feedback is delivered: the coordinator has already published the
//!   committed values.
//! - A comparator with `low == high` can re-arm on the threshold it has just
//!   landed on, where the solution is within the solver's error of it. A
//!   stop that then fires at the start point advances nothing, and the
//!   coordinator ends the run with `AnalogStoppedOutside`.
//! - A child paused at its first solved point, as this engine's is at tick
//!   zero, places no time point at the first corner after tick zero of a
//!   netlist `PWL` or `PULSE` source: it steps across it, up to one maximum
//!   step, and loses any corner of that source it passes with it. Corners it
//!   reaches after a later point are kept. The engine therefore reads each
//!   independent `v` and `i` source's first corner from the child's expanded
//!   listing of the deck, which has parameters, subcircuits and includes
//!   already resolved. A compound stop requests a solved point at that
//!   corner without pausing the child. A repeating pulse needs only its
//!   first corner after zero. A corner closer than [`min_interval_fs`] to
//!   the previous point is requested one such interval after it, and one
//!   that would then not come before the horizon or replay landing is left
//!   to that landing.
//! - The child can also drop a time stop shortly after a source corner it
//!   has a point on. When it runs past a horizon or a replay landing, the
//!   engine reads what was crossed from the points of that run and lands
//!   again without arming the source corners; replays repeat each leg as it
//!   was made. That recovers a horizon just after a source's second corner.
//!   One just after a later corner, or just after the end of a ramp the
//!   child has been paused inside, can still be dropped, and the advance
//!   then fails with [`Error::Protocol`].
//!   The engine adds points only for `PWL` and `PULSE`. Other time functions
//!   (`EXP`, `SIN`, `SFFM`, `AM`), behavioural sources that read `time` and
//!   delay lines depend on the child's own time points.
//!
//! # The manifest path
//!
//! [`NgspiceEngine::from_manifest`] binds the other way round: the outputs
//! are not a code into one source but the bits of a [`Boundary`] bound from
//! a [`Manifest`], and every `l2e` or `bidir` bit drives its node as a
//! Thevenin source of its own. Its voltage and resistance follow the
//! [`Stamp`](crate::connect::l2e::Stamp) the connect module gives for `0`,
//! `1`, `x` and `z`: `0` and `1` through the driven resistances, `z` as
//! `v_low` through the finite `r_off`, and `x` by the profile's policy,
//! the midpoint of the driven stamps, the stamp that stands, or a typed
//! fault. Two bits on one node both contribute, as the parallel sources
//! they are. Every `e2l` or `bidir` bit has a comparator on its node. An
//! `e2l` binding can name a reference node to subtract. The comparator
//! uses the thresholds of its profile (module docs, moving inputs and
//! thresholds) and the receiver's region rule
//! ([`e2l`](crate::connect::e2l)): a comparator, whose thresholds are one,
//! reads low at equality and rises only strictly above it, where the
//! [`Comparator`] of the `Drive` path gives equality to the high side.
//! Initialisation and updates go through the boundary, so they follow the
//! binder's bit order. Every node of the list given to the engine is a
//! sample column, its voltage at its index. SPICE ground (`0`) has a
//! constant 0 V column.
//!
//! Before the first solve, every driven node except ground must have a
//! connection on a device in the user's circuit. The check reads ngspice's
//! own terminal numbers, so included devices and qualified subcircuit nodes
//! such as `x1.out` count. A zero-ampere source on each checked node makes
//! its terminal number available before the transient. These sources take
//! unused `icbprobe<number>` names. A missing node fails
//! with [`Error::UnknownNode`], even if a generated driver, its load capacitor
//! or a receiver names it.
//! Give an intentionally unloaded output or a driver-to-receiver loopback
//! a device of its own, for example a large resistor to ground.
//!
//! The generated identifiers of a driver without ramps are `Vcb<i>`,
//! `Rcb<i>` and the internal node `cbn<i>`, `i` the index in the output
//! vector. A driver with ramps has `Bcb<i>` in their place, with the
//! control sources `Vcb<i>s`, `Vcb<i>g` and `Vcb<i>j` on the internal nodes
//! `cbn<i>s`, `cbn<i>g` and `cbn<i>j`.
//! A nonzero `c_load` adds the capacitor `Ccb<i>` from the bound node to
//! ground, or to `vss_net` where the driver's current flows through its rails
//! (supply current, below), which also adds the source `Bcb<i>d`;
//! `c_load = 0` adds no capacitor. The top-level element and node names a
//! deck generates are reserved case-insensitively, and a clash is refused
//! with [`Error::ReservedIdentifier`].
//!
//! # External files
//!
//! A deck with generated drivers may load circuit files with `.include
//! <file>` (or `.inc`) and `.lib <file> <section>`, a section running from
//! `.lib <section>` to `.endl`. The adapter reads the files itself, before
//! the child starts, and sends the child the resulting cards, so the child
//! loads what was checked and opens none of these files. Files and sections
//! nest. Only the selected section of a library is read: what lies outside
//! it is neither loaded nor checked. The loaded cards are one circuit with
//! the netlist's: a file's `.subckt` scope, `.global` and `.model` cards act
//! as if written in place, the owned analyses and control blocks are
//! refused with [`Error::UnsupportedDeckLine`], and generated names with
//! [`Error::ReservedIdentifier`]. A file has no title line.
//!
//! A relative path in the netlist is taken from the directory given to
//! [`NgspiceEngine::from_manifest_in`], or from the process's working
//! directory for [`NgspiceEngine::from_manifest`]. A relative path in a
//! loaded file is taken from that file's directory, and from nowhere else:
//! the child run on its own would also look in its working directory, first.
//! A path may be quoted. Other file names on cards, as a code model's
//! parameter, are the child's to resolve, against the process's working
//! directory.
//!
//! A file that cannot be read is [`Error::IncludeFile`], a section that is
//! not there or has no `.endl` is [`Error::LibrarySection`], and a file or
//! section that loads itself is [`Error::IncludeCycle`]. A load is limited
//! to 64 nested files, 10000 files and 256 MiB, repeats counted. The adapter
//! refuses with [`Error::UnsupportedDeckLine`] a directive that is quoted,
//! escaped or continued or has other than these arguments, a path holding
//! `$` or starting with `~`, a section delimiter outside a selection, and a
//! loaded file or section whose first card is a continuation. Without
//! generated drivers, as for a receiver-only manifest or the `Drive` path,
//! the netlist goes to the child as it is and the child resolves its
//! directives.
//!
//! Manifest drivers support ramps, load capacitance and every `x_policy`.
//! Their `v_low` and `v_high` are fixed or follow the rails (below).
//! Receivers support fixed and supply-relative thresholds, reference nodes
//! and timers.
//! A bidirectional pin's drive follows its digital intent. An open-drain
//! `1` releases the node through `r_off`. Each pin reads the solved node
//! voltage, including the contributions of its peers and the external
//! circuit. Under the fault policy, an `x` at initialisation or a later
//! update returns [`Error::UnknownLogic`] naming the binding before any
//! stamp in that batch is applied.
//!
//! The node list given to [`Boundary::bind`](crate::boundary::Boundary::bind)
//! is given again to the engine and must be the same list in the same
//! order, since a [`Signal`](crate::boundary::Signal) names its node by its
//! index in it; its names follow the same character rule as the `Drive`
//! path. The landing, the replay and the limits above are those of the
//! `Drive` path, with every change to a driver's values re-enacted at its
//! landing of a replay.
//!
//! # Driver ramps
//!
//! A driver with `t_rise` or `t_fall` other than zero is one behavioural
//! current source between its bound node and ground,
//! `g (v(node) - s) - j`, whose `g`, `s` and `j` are piecewise linear
//! sources. They give `g (v(node) - vs)` with the source voltage `vs` and
//! the conductance `g` both linear over the ramp, as
//! [`L2eDriver::drive`](crate::connect::l2e::L2eDriver::drive) defines
//! them, and constant outside it. An update alters the three to run from
//! the stamp of that instant to the target over the ramp's ticks, so an
//! interrupted ramp continues from where it stands and a repeated target
//! changes nothing. A rising or falling edge of zero duration on such a
//! driver is a step, as on any other.
//!
//! `s` is never stepped: it holds `vs - c` and `j = g c` carries the offset
//! `c` that a step of the voltage leaves. The child's first solve after an
//! `alter` linearises a behavioural source where it last stood, and was
//! observed to be in error there (ngspice-47) when both factors of a
//! product stepped together.
//!
//! The ramp's start is the committed tick the change is made at. Its end is
//! reported as [`AnalogEngine::next_wakeup_fs`] and the engine stops there
//! even under a later horizon, so the child places a time point on both
//! corners, whatever falls in between. The child cannot stop within
//! [`min_interval_fs`] of where it stands: a ramp end that close to the
//! committed tick, as of a very short ramp or after a landing just before
//! it, fails the advance with [`Error::IntervalTooShort`] and is never
//! skipped or taken late. A maximum step of 5 ps or less rules that out.
//!
//! # Supply-relative drivers
//!
//! A driver with supply-relative `v_low` and `v_high` is always the
//! behavioural source of a driver with ramps, whatever its ramp times. Its
//! controls `s`, `g` and `j` hold fractions of the supply where a fixed
//! driver holds volts, and its current is
//! `g (v(node) - v(vss) - s (v(vdd) - v(vss))) - j (v(vdd) - v(vss))`, so
//! the child solves it on the rails of its own domain at the operating point
//! and at every time point, through any waveform of theirs.
//!
//! Unless the driver sets `rail_current`, the source is ideal and only
//! senses the rails: its current returns to ground, none is drawn from
//! `vdd_net` or returned to `vss_net`. A run therefore says nothing about how
//! such outputs load the supply.
//!
//! The rail nets are sample columns, as a relative receiver's are. One that
//! no card of the circuit names fails at the initialisation with
//! [`Error::UnknownNode`]. Every point of an advance is read, and one at
//! which `v_dd` is not above `v_ss`, or either is not finite, fails with
//! [`Error::InvalidRails`] naming the driver's binding.
//!
//! # Supply current
//!
//! With `rail_current`, `Bcb<i>` and `Ccb<i>` return to `vss_net` in place of
//! ground, and `Bcb<i>d` carries `uramp(i)` from `vdd_net` to `vss_net`,
//! `i` the current the driver delivers out of the pin. So the voltage at the
//! pin is what it is without the option on rails that do not move, and the
//! current is split by its direction alone:
//!
//! - **out of the pin** (`i > 0`, the driver charges or holds up its load):
//!   all of it is drawn from `vdd_net`;
//! - **into the pin** (`i < 0`, the driver discharges or holds down its
//!   load): all of it returns to `vss_net`.
//!
//! The rule is the same for `0`, `1`, `x` under each policy, `z` and every
//! instant of a ramp, which set only `i`. Nothing flows from `vdd_net` to
//! `vss_net` through a driver, so an unloaded output draws nothing, mid-rail
//! `x` and mid-ramp included. Two drivers that fight on one node do pass
//! current between the rails. A released pin carries no more than the
//! voltage across `r_off` over `r_off`. The load capacitance `c_load` is
//! charged from `vdd_net` and discharges into `vss_net`, so on still rails a
//! full cycle takes `C dV` of charge from the supply for a swing `dV`,
//! whatever the ramp times.
//!
//! Left out: crowbar (short-circuit) current while a real output stage
//! switches, pre-driver and gate-charge current, leakage, and any rail
//! clamp. Current into a pin goes to `vss_net` even while the pin is driven
//! high, where a real pull-up device would pass it back into `vdd_net`: the
//! model shows no backfeed into the upper rail, as from an external source
//! above it or a supply collapsing under a charged load. Supply current and
//! power from such a run are those of this model, not of a real output stage.
//!
//! The rail check is the one above, on every solved point: rails that the
//! driver's own load brings together or inverts fail the run.
//!
//! # Moving inputs and thresholds
//!
//! A receiver with a reference node watches `v(node) - v(reference)`, also
//! when `node` is ground. A supply-relative threshold is `v_ss + alpha *
//! (v_dd - v_ss)` of the solved voltages of its domain's `vdd_net` and
//! `vss_net` at each point, never of the nominal voltage, so a moving rail
//! alone can carry a steady input across it. A fixed threshold mixed with a
//! relative one stays fixed, and the two make a comparator at any point
//! where they coincide. The rail nets of such a receiver are sample columns:
//! one that is not in the node list is appended after it, `gnd` as ground,
//! and one the circuit does not have fails at the initialisation with
//! [`Error::UnknownNode`]. Rails with `v_dd <= v_ss` fail with
//! [`Error::InvalidRails`], and thresholds with `v_il > v_ih` with
//! [`Error::InvalidThresholds`], at the initialisation or at the first such
//! point before any crossing.
//!
//! The child's `stop when` compares one node with a constant, so these
//! receivers set no stop. The child runs to the horizon (or to another
//! receiver's stop), the engine reads every point after the committed tick,
//! takes the first one at which any receiver reached a threshold, dates the
//! crossing by linear interpolation of the watched voltage less the
//! threshold, and replays to it. The netlist is not altered. The cost is
//! that each such advance solves and reads its whole interval, however early
//! the crossing. A solver failure past that crossing does not fail the
//! advance. A netlist source's ramp is solved as the child steps it, so give
//! the digital side an event, or the netlist a small maximum step, where a
//! rail's corner matters (module docs, limits).
//!
//! # Receiver timers
//!
//! A receiver with `t_glitch`, `t_x_grace` (zero included) or `delay` shows
//! the level of the boundary's [`E2lReceiver`](crate::connect::e2l::E2lReceiver),
//! which lags the region its voltage is in. Its comparator therefore follows
//! the region and locates every change of it, exits into the band included:
//! the low region is left strictly above `v_il` and, for a receiver with a
//! band, the high region strictly below `v_ih`. The first tick of a strict
//! change is the first one strictly after the interpolated root. A change is
//! committed before the proposal's observed point only when the replayed
//! solution at that tick shows it, so that a region is never left again on
//! the interpolation's error alone. Each change is a [`Crossing`] of that
//! comparator, whether or not the shown level moves with it.
//!
//! The receiver is sampled once at each committed landing, with its region
//! there, and never on a replayed point. The engine reports the earliest
//! armed deadline or delayed change as [`AnalogEngine::next_wakeup_fs`] and
//! stops there even under a later horizon, so the change takes effect at its
//! own tick; a region change located on that tick is sampled first and can
//! cancel the timer (contract 4.6). The child cannot stop within
//! [`min_interval_fs`] of where it stands, so a deadline that close to the
//! committed tick fails with [`Error::IntervalTooShort`] and is never
//! applied late. A maximum step of 5 ps or less rules that out. A pulse or
//! excursion that starts and ends between two of the child's time points is
//! not seen.

use crate::boundary::{Boundary, Signal, Stamps, Supply};
use crate::connect::e2l::{self, resolve_thresholds, Threshold};
use crate::connect::l2e::{Levels, Stamp, XPolicy};
use crate::connect::Logic;
use crate::manifest::{Binding, E2lProfile, L2eProfile, Manifest, Profile};
use crate::scheduler::{commit_tick, AnalogEngine, AnalogResult, AnalogStep, Crossing};
use crate::trace::{AnalogProbe, Quantity};
use std::collections::{BTreeSet, VecDeque};
use std::fmt;
use std::io::{self, Write};
#[cfg(unix)]
use std::os::fd::OwnedFd;
#[cfg(unix)]
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::process::{Child, ChildStdin, Command, ExitStatus, Stdio};
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender};
#[cfg(unix)]
use std::sync::Weak;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

mod include;

const FS_PER_SECOND: f64 = 1.0e15;
/// Lines of the child's standard error a diagnosis carries.
const DIAGNOSIS_LINES: usize = 12;
/// Lines of the child's standard error kept: a diagnosis and the output
/// before it.
const OUTPUT_TAIL_LINES: usize = 36;
/// Bytes of an unterminated line a timeout carries.
const PARTIAL_BYTES: usize = 512;
/// Longest wait for the standard output reader after killing a timed-out
/// child. A process it started may still hold the pipe open.
const DRAIN_GRACE: Duration = Duration::from_secs(2);
/// Most bytes of standard error one drain takes, so that a process still
/// writing cannot hold it. More than the stream buffers.
#[cfg(unix)]
const DRAIN_BYTES: usize = 1 << 20;
/// Shortest and longest pause of the standard error thread between drains.
#[cfg(unix)]
const STDERR_POLL: (Duration, Duration) = (Duration::from_millis(1), Duration::from_millis(20));
/// What the child's output says when its solver could not go on.
const SOLVER_FAILURES: [&str; 6] = [
    "converg",
    "timestep too small",
    "singular matrix",
    "gmin",
    "source stepping",
    "singular",
];

/// Settings of the child's transient analysis and of the exchanges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Options {
    /// The child's largest time step, in femtoseconds, and its `.tran`
    /// step. At least one. A `stop when time` less than about `1.5e-4` of
    /// it after the child's current time is dropped by the child (module
    /// docs), so an interval that short is refused.
    pub max_step_fs: u64,
    /// The end of the child's analysis, in femtoseconds: no horizon may be
    /// proposed past it. At least one.
    pub stop_fs: u64,
    /// Longest one exchange may take, from the send of its commands to the
    /// end of the child's answer. On expiry the child is killed, with up
    /// to two more seconds to collect output for [`Error::Timeout`].
    pub timeout: Duration,
}

/// How the one independent voltage source takes the digital outputs.
#[derive(Clone, Debug, PartialEq)]
pub struct Drive {
    /// Name of the voltage source, as the netlist names it: a plain DC
    /// source, with no time function that would override the value set.
    pub source: String,
    /// Volts per count of the outputs read as an unsigned code, most
    /// significant bit first: a binary DAC into an ideal source.
    pub volts_per_count: f64,
    /// The source's voltage while any output is `x` or `z`.
    pub unknown_voltage: f64,
}

/// A comparator with hysteresis on one node voltage: it shows `1` once the
/// node has risen to `high` and `0` once it has fallen to `low`, and keeps
/// its level in between. Equality belongs to the high side; a receiver of
/// [`NgspiceEngine::from_manifest`] gives it to the low side instead
/// (module docs, the manifest path).
#[derive(Clone, Debug, PartialEq)]
pub struct Comparator {
    /// Node watched, as `v(node)` names it in the netlist.
    pub node: String,
    /// Falling threshold in volts.
    pub low: f64,
    /// Rising threshold in volts, at or above `low`: a node at `high` has
    /// risen. Equal to `low` for a comparator without hysteresis, which may
    /// stop a run by chattering on its threshold (module docs, limits).
    pub high: f64,
}

/// What the adapter reports when the child cannot do what the coordinator
/// asked. Every variant's [`fmt::Display`] is the diagnosis the coordinator
/// surfaces through [`AnalogResult`](crate::scheduler::AnalogResult), and
/// the solver's own output is carried where there is any.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The child could not be started.
    Spawn {
        /// The program that was to start.
        program: String,
        /// What the operating system said.
        message: String,
    },
    /// The netlist, or a file it loads, holds an analysis, a control block,
    /// or an include or library directive the adapter does not read (module
    /// docs, external files).
    UnsupportedDeckLine {
        /// The line.
        line: String,
    },
    /// A file named by `.include` or `.lib` cannot be loaded.
    IncludeFile {
        /// The file, as resolved.
        path: String,
        /// Why.
        message: String,
    },
    /// A library has no complete section of the name `.lib` selects.
    LibrarySection {
        /// The library, as resolved.
        path: String,
        /// The section.
        section: String,
    },
    /// A file or library section loads itself, directly or through others.
    IncludeCycle {
        /// The file that is loaded again.
        path: String,
        /// The section, for a library.
        section: Option<String>,
    },
    /// A parameter is not finite, empty or out of order.
    InvalidParameter {
        /// Which.
        parameter: &'static str,
    },
    /// The proposed interval is shorter than the child can stop within.
    IntervalTooShort {
        /// Interval start.
        from_fs: u64,
        /// Interval end.
        until_fs: u64,
        /// Shortest interval the child stops within.
        min_interval_fs: u64,
    },
    /// The horizon lies past [`Options::stop_fs`].
    BeyondStop {
        /// Interval end.
        until_fs: u64,
        /// The analysis end.
        stop_fs: u64,
    },
    /// The digital outputs spell a code the drive cannot take: more than
    /// 53 significant bits, which a voltage cannot hold exactly, or a
    /// voltage that is not finite.
    UnsupportedCode {
        /// Bits from the most significant `1` down.
        bits: usize,
    },
    /// A binding asks for something the manifest path does not implement,
    /// found before the child started (module docs, the manifest path).
    UnsupportedBinding {
        /// The binding, by its index in the manifest's document order.
        binding: usize,
        /// The digital port the binding names.
        port: String,
        /// What it asks for.
        setting: &'static str,
    },
    /// The solved rails of a receiver with a supply-relative threshold, or of
    /// a driver with supply-relative levels, do
    /// not satisfy `v_dd > v_ss`.
    InvalidRails {
        /// The binding, by its index in the manifest's document order.
        binding: usize,
        /// The digital port the binding names.
        port: String,
        /// The first tick at or after the point.
        at_fs: u64,
        /// The voltage of `vdd_net`.
        v_dd: String,
        /// The voltage of `vss_net`.
        v_ss: String,
    },
    /// The thresholds resolved from the solved rails do not satisfy
    /// `v_il <= v_ih`.
    InvalidThresholds {
        /// The binding, by its index in the manifest's document order.
        binding: usize,
        /// The digital port the binding names.
        port: String,
        /// The first tick at or after the point.
        at_fs: u64,
        /// The low threshold.
        v_il: String,
        /// The high threshold.
        v_ih: String,
    },
    /// A driver under the fault policy was driven `x`.
    UnknownLogic {
        /// The binding, by its index in the manifest's document order.
        binding: usize,
        /// The digital port the binding names.
        port: String,
    },
    /// The netlist, or a node of the boundary, uses an identifier the
    /// adapter generates for a driver.
    ReservedIdentifier {
        /// The identifier, as the adapter generates it.
        identifier: String,
        /// The netlist line that uses it, or the node of the boundary.
        line: String,
    },
    /// A replay did not reproduce the committed solution, so the child is
    /// not deterministic on this netlist.
    ReplayMismatch {
        /// The committed tick.
        at_fs: u64,
        /// The first node that differs.
        node: String,
        /// The voltage committed, as printed.
        committed: String,
        /// The voltage the replay gave.
        replayed: String,
    },
    /// The child did not take a source change: the netlist has no such
    /// voltage source, or the source does not read the value back.
    DriveRejected {
        /// The source, as [`Drive::source`] names it.
        source: String,
        /// What the child said.
        context: String,
    },
    /// The child did not answer an exchange in [`Options::timeout`].
    Timeout {
        /// The last command of the exchange.
        command: String,
        /// The wait that elapsed.
        timeout: Duration,
        /// What the child emitted during the exchange: the last lines of
        /// each stream and any unterminated line of its standard output.
        context: String,
    },
    /// The child left without answering. The context holds its exit status
    /// when it has one and what it emitted during the exchange it left in,
    /// and says so when that was nothing.
    Exited {
        /// Exit status and the last of its output.
        context: String,
    },
    /// Outputs or an advance before the engine was initialised.
    Uninitialized,
    /// The child's time, an `f64` in seconds, cannot resolve a tick this
    /// late: a crossing past about `5.6e14` fs, or a horizon past `2^52` fs.
    TimingPrecision {
        /// The tick that cannot be promised.
        at_fs: u64,
    },
    /// An answer the protocol does not know.
    Protocol {
        /// The answer.
        message: String,
    },
    /// A driven, watched or compared node, or a required supply rail,
    /// that the supplied circuit does not have.
    UnknownNode {
        /// The node.
        node: String,
        /// What the child said.
        context: String,
    },
    /// The solver stopped before the horizon and no comparator reached its
    /// threshold: it did not converge, took too small a step, or found a
    /// singular matrix. The diagnosis is the child's own output.
    Convergence {
        /// The child's output.
        diagnosis: String,
    },
    /// The child stopped for another reason of its own.
    Simulator {
        /// The child's output.
        diagnosis: String,
    },
    /// The engine was asked to move from a tick it is not at.
    NotAtTick {
        /// The tick the engine is at.
        now_fs: u64,
        /// The tick it was asked for.
        at_fs: u64,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Spawn { program, message } => write!(f, "{program} could not start: {message}"),
            Self::UnsupportedDeckLine { line } => {
                write!(f, "the adapter cannot load this netlist line: {line}")
            }
            Self::IncludeFile { path, message } => {
                write!(f, "the netlist's file {path} cannot be loaded: {message}")
            }
            Self::LibrarySection { path, section } => {
                write!(f, "the library {path} has no complete section {section}")
            }
            Self::IncludeCycle { path, section } => match section {
                Some(section) => write!(f, "section {section} of {path} loads itself"),
                None => write!(f, "the file {path} includes itself"),
            },
            Self::InvalidParameter { parameter } => write!(f, "invalid parameter {parameter}"),
            Self::IntervalTooShort {
                from_fs,
                until_fs,
                min_interval_fs,
            } => write!(
                f,
                "the interval ({from_fs}, {until_fs}] fs is shorter than the {min_interval_fs} fs \
                 the child can stop within"
            ),
            Self::BeyondStop { until_fs, stop_fs } => write!(
                f,
                "the horizon {until_fs} fs lies past the child's analysis end at {stop_fs} fs"
            ),
            Self::UnsupportedCode { bits } => write!(
                f,
                "the drive cannot take an output code of {bits} significant bits"
            ),
            Self::UnsupportedBinding {
                binding,
                port,
                setting,
            } => write!(
                f,
                "bindings[{binding}] (`{port}`) asks for {setting}, which the ngspice adapter \
                 does not implement"
            ),
            Self::InvalidRails {
                binding,
                port,
                at_fs,
                v_dd,
                v_ss,
            } => write!(
                f,
                "bindings[{binding}] (`{port}`) has v_dd = {v_dd} V not above v_ss = {v_ss} V \
                 at {at_fs} fs"
            ),
            Self::InvalidThresholds {
                binding,
                port,
                at_fs,
                v_il,
                v_ih,
            } => write!(
                f,
                "bindings[{binding}] (`{port}`) has v_il = {v_il} V above v_ih = {v_ih} V \
                 at {at_fs} fs"
            ),
            Self::UnknownLogic { binding, port } => write!(
                f,
                "bindings[{binding}] (`{port}`) drives x under the fault policy"
            ),
            Self::ReservedIdentifier { identifier, line } => write!(
                f,
                "the netlist uses `{identifier}`, which the adapter generates for its drivers: \
                 {line}"
            ),
            Self::ReplayMismatch {
                at_fs,
                node,
                committed,
                replayed,
            } => write!(
                f,
                "a replay to {at_fs} fs gave v({node}) = {replayed} V where {committed} V \
                 was committed"
            ),
            Self::DriveRejected {
                source: name,
                context,
            } => {
                write!(f, "the child did not set the source {name}: {context}")
            }
            Self::Timeout {
                command,
                timeout,
                context,
            } => write!(
                f,
                "the child did not answer `{command}` within {timeout:?}; {context}"
            ),
            Self::Exited { context } => write!(f, "the child left: {context}"),
            Self::Uninitialized => write!(f, "the engine has not been initialised"),
            Self::TimingPrecision { at_fs } => {
                write!(f, "the child's time cannot resolve a tick at {at_fs} fs")
            }
            Self::Protocol { message } => {
                write!(f, "the child answered out of protocol: {message}")
            }
            Self::UnknownNode { node, context } => match context.is_empty() {
                true => write!(f, "the circuit has no node {node}"),
                false => write!(f, "the circuit has no node {node}: {context}"),
            },
            Self::Convergence { diagnosis } => write!(f, "the solver stopped: {diagnosis}"),
            Self::Simulator { diagnosis } => write!(f, "the child stopped: {diagnosis}"),
            Self::NotAtTick { now_fs, at_fs } => write!(
                f,
                "the engine is at {now_fs} fs and was asked to move at {at_fs} fs"
            ),
        }
    }
}

impl std::error::Error for Error {}

/// The shortest interval the child stops within for a maximum step of
/// `max_step_fs`: the ceiling of `1.5e-4` of the step, as measured on
/// ngspice-47 (module docs).
pub fn min_interval_fs(max_step_fs: u64) -> u64 {
    (max_step_fs as f64 * 1.5e-4).ceil() as u64
}

/// A point of the child's solution at the time the child gave it, which
/// after a threshold stop lies between ticks.
#[derive(Clone, Debug)]
struct Point {
    /// The child's time in femtoseconds, as printed.
    time_fs: f64,
    /// One voltage per column.
    volts: Vec<f64>,
}

impl Point {
    /// The first tick at or after the point.
    fn tick_fs(&self) -> u64 {
        let nearest = self.time_fs.round();
        if self.is_at(nearest as u64) {
            nearest as u64
        } else {
            ceiling_tick(self.time_fs)
        }
    }

    /// Whether the point is the child's readback of a stop at `tick_fs`.
    fn is_at(&self, tick_fs: u64) -> bool {
        (self.time_fs - tick_fs as f64).abs() <= readback_tolerance_fs(tick_fs as f64)
    }
}

/// How far the readback of a requested time stop may lie from its tick: a
/// few units in the last place, what the conversion to the child's seconds
/// and back can cost, and never more than half a tick.
fn readback_tolerance_fs(time_fs: f64) -> f64 {
    (4.0 * f64::EPSILON * time_fs).min(0.5)
}

/// The scheduler's ceiling of a time, with no allowance below it.
fn ceiling_tick(time_fs: f64) -> u64 {
    commit_tick(time_fs).unwrap_or(0)
}

/// The latest horizon the engine advances to: beyond it an `f64` time no
/// longer tells neighbouring ticks apart.
const MAX_TICK_FS: u64 = 1 << 52;

/// A solution point of the child: its tick and the voltages of the
/// engine's columns, the watched nodes then the compared ones.
#[derive(Clone, Debug, PartialEq)]
pub struct Sample {
    /// Tick of the point.
    pub tick_fs: u64,
    /// One voltage per column.
    pub volts: Vec<f64>,
}

/// The most points read in one exchange while walking the child's plot.
const POINTS_PER_EXCHANGE: usize = 64;
/// The most committed landings in one exchange under one [`Options::timeout`].
const LANDINGS_PER_EXCHANGE: usize = 64;

/// Counters of a run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Statistics {
    /// Exchanges with the child.
    pub exchanges: u64,
    /// Times the committed history was re-enacted from tick zero, counted as
    /// each replay starts, so a failed one is included. This is not one per
    /// crossing. A crossing the child already stands on the tick of costs
    /// none. A landing behind the child costs one, one more if the child
    /// drops the stop while the source corners are armed, and as many again
    /// for each further tick tried while the crossing is bracketed. A horizon
    /// the child ran past costs one or two, with or without a crossing there.
    pub replays: u64,
    /// Replays that did not reproduce the values read at the committed
    /// tick, each of which ended in [`Error::ReplayMismatch`].
    pub replay_mismatches: u64,
}

/// One element value changed while the child stands paused.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Alter {
    /// The driver changed, as an index into the drive's sources.
    driver: usize,
    setting: Setting,
}

/// A value of a driver the engine alters, with the value it takes.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Setting {
    /// The source's direct-current voltage.
    Voltage(f64),
    /// The series resistor's resistance, of a driver without ramps.
    Resistance(f64),
    /// A control source of a driver with ramps, by its index in
    /// [`CONTROLS`], and its piecewise linear waveform: two points, each a
    /// time in seconds and a value.
    Control(usize, [f64; 4]),
}

impl Setting {
    /// The element's parameter and the numbers it takes.
    fn parameter(&self) -> (&'static str, &[f64]) {
        match self {
            Self::Voltage(value) => ("dc", std::slice::from_ref(value)),
            Self::Resistance(value) => ("resistance", std::slice::from_ref(value)),
            Self::Control(_, points) => ("pwl", points),
        }
    }
}

/// The control sources of a driver with ramps, by their suffix: the source
/// voltage less its offset, the conductance, and the conductance times the
/// offset (module docs, driver ramps).
const CONTROLS: [&str; 3] = ["s", "g", "j"];

/// What the control sources of a driver with ramps were last set to.
#[derive(Clone, Copy, Debug)]
struct Ramp {
    /// The stamp the ramp ends on.
    target: Stamp,
    start_fs: u64,
    /// At or before `start_fs` for a static stamp.
    end_fs: u64,
    /// The `s` control at the start and at the end.
    s: (f64, f64),
}

impl Ramp {
    /// The `s` control at `at_fs`, at or after the start.
    fn s_at(&self, at_fs: u64) -> f64 {
        if at_fs >= self.end_fs {
            return self.s.1;
        }
        let done = (at_fs - self.start_fs) as f64 / (self.end_fs - self.start_fs) as f64;
        self.s.0 + done * (self.s.1 - self.s.0)
    }
}

/// How the digital outputs reach the circuit.
enum Coupling {
    /// One ideal source takes the outputs as a code.
    Code(CodeDrive),
    /// One Thevenin source per output bit, through the bound boundary.
    Bits(Box<BitsDrive>),
}

/// The one independent voltage source of the [`Drive`] API.
struct CodeDrive {
    source: String,
    volts_per_count: f64,
    unknown_voltage: f64,
    /// Voltage applied since the last `alter`.
    stamped: Option<f64>,
}

/// The drivers of the manifest path: the bound boundary and, for each
/// index of the output vector, a voltage source behind a series resistor.
struct BitsDrive {
    boundary: Boundary,
    /// The length of the boundary's node list: the leading sample columns.
    node_count: usize,
    /// The rails of each supply domain at its nominal voltage, `v_ss` at
    /// 0 V, in the manifest's order: what a receiver with fixed thresholds
    /// is sampled with, whose levels do not depend on them.
    supplies: Vec<Supply>,
    /// One per output-vector index, in its order.
    pins: Vec<Pin>,
}

/// The generated driver of one output bit.
struct Pin {
    /// The output-vector index, which names the generated identifiers.
    index: usize,
    /// This driver's index among the stamps on its bound node.
    stamp_index: usize,
    /// Manifest binding to report if an X would fault this driver.
    fault_binding: Option<usize>,
    /// The load capacitance in farads, zero for none.
    c_load: f64,
    source: PinSource,
    /// `Some` where the levels are fractions of the supply.
    rails: Option<DriverRails>,
}

/// The sample columns of the rails a supply-relative driver follows.
#[derive(Clone, Copy)]
struct DriverRails {
    vdd: usize,
    vss: usize,
    /// The binding, by its index in the manifest's document order.
    binding: usize,
    /// Whether the output current flows through these rails (module docs,
    /// supply current).
    current: bool,
}

/// The elements of a generated driver, and what was last applied to them.
enum PinSource {
    /// A voltage source behind a series resistor, for a driver without
    /// ramps: `Vcb<i>` from `cbn<i>` to ground, `Rcb<i>` from `cbn<i>` to
    /// the bound node. Holds the voltage and resistance applied.
    Step(Option<(f64, f64)>),
    /// A behavioural current source `Bcb<i>` and its [`CONTROLS`], for a
    /// driver with ramps. Holds the ramp applied.
    Ramp(Option<Ramp>),
}

impl Pin {
    fn new(
        index: usize,
        stamp_index: usize,
        binding: usize,
        profile: &L2eProfile,
        rails: Option<DriverRails>,
    ) -> Self {
        // Only the behavioural source can follow the rails.
        let ramps = rails.is_some() || profile.t_rise_fs > 0 || profile.t_fall_fs > 0;
        Self {
            rails,
            index,
            stamp_index,
            fault_binding: (profile.x_policy == XPolicy::Fault).then_some(binding),
            c_load: profile.c_load,
            source: match ramps {
                true => PinSource::Ramp(None),
                false => PinSource::Step(None),
            },
        }
    }

    /// The name of the element a setting alters.
    fn element(&self, setting: &Setting) -> String {
        let index = self.index;
        match *setting {
            Setting::Voltage(_) => format!("Vcb{index}"),
            Setting::Resistance(_) => format!("Rcb{index}"),
            Setting::Control(control, _) => format!("Vcb{index}{}", CONTROLS[control]),
        }
    }

    /// The names of the generated elements.
    fn elements(&self) -> Vec<String> {
        let index = self.index;
        let mut names = match self.source {
            PinSource::Step(_) => vec![format!("Vcb{index}"), format!("Rcb{index}")],
            PinSource::Ramp(_) => std::iter::once(format!("Bcb{index}"))
                .chain(CONTROLS.map(|control| format!("Vcb{index}{control}")))
                .collect(),
        };
        if self.rails.is_some_and(|rails| rails.current) {
            names.push(format!("Bcb{index}d"));
        }
        if self.c_load != 0.0 {
            names.push(format!("Ccb{index}"));
        }
        names
    }

    /// The names of the generated internal nodes.
    fn internal_nodes(&self) -> Vec<String> {
        let index = self.index;
        match self.source {
            PinSource::Step(_) => vec![format!("cbn{index}")],
            PinSource::Ramp(_) => CONTROLS
                .map(|control| format!("cbn{index}{control}"))
                .to_vec(),
        }
    }

    /// The element lines of the driver on `node`: the Z stamp at 0 V behind
    /// [`OFF_RESISTANCE_OHM`] until the first initialisation sets the stamp,
    /// which it does before the first solve. The first card's positive
    /// terminal is a fresh internal node used by the manifest node check.
    fn deck(&self, node: &str, columns: &[String]) -> String {
        let index = self.index;
        let volts = |column: usize| match columns[column].as_str() {
            "0" => "0".to_owned(),
            name => format!("v({name})"),
        };
        // The rails that carry the output current, by node name.
        let supply = self
            .rails
            .filter(|rails| rails.current)
            .map(|rails| (&columns[rails.vdd], &columns[rails.vss]));
        // Where the driver and its load return.
        let ground = supply.map_or("0", |(_, vss)| vss.as_str());
        let mut deck = match self.source {
            PinSource::Step(_) => format!(
                "Vcb{index} cbn{index} 0 {:.17e}\nRcb{index} cbn{index} {node} {:.17e}\n",
                0.0, OFF_RESISTANCE_OHM
            ),
            PinSource::Ramp(_) => {
                let mut deck = String::new();
                for (control, value) in CONTROLS.iter().zip([0.0, OFF_RESISTANCE_OHM.recip(), 0.0])
                {
                    deck.push_str(&format!(
                        "Vcb{index}{control} cbn{index}{control} 0 \
                         PWL(0 {value:.17e} 1 {value:.17e})\n"
                    ));
                }
                let current = match self.rails {
                    None => format!("v(cbn{index}g)*(v({node})-v(cbn{index}s))-v(cbn{index}j)"),
                    Some(rails) => {
                        let (vdd, vss) = (volts(rails.vdd), volts(rails.vss));
                        format!(
                            "v(cbn{index}g)*(v({node})-{vss}-v(cbn{index}s)*({vdd}-{vss}))\
                             -v(cbn{index}j)*({vdd}-{vss})"
                        )
                    }
                };
                deck.push_str(&format!("Bcb{index} {node} {ground} I={current}\n"));
                // `current` runs from the node into the driver. What runs the
                // other way, out of the pin, is taken from the upper rail.
                if let Some((vdd, _)) = supply {
                    deck.push_str(&format!(
                        "Bcb{index}d {vdd} {ground} I=uramp(-({current}))\n"
                    ));
                }
                deck
            }
        };
        if self.c_load != 0.0 {
            deck.push_str(&format!(
                "Ccb{index} {node} {ground} {:.17e}\n",
                self.c_load
            ));
        }
        deck
    }

    /// The end of the last ramp applied, zero for none.
    fn ramp_end_fs(&self) -> u64 {
        match self.source {
            PinSource::Ramp(Some(ramp)) => ramp.end_fs,
            _ => 0,
        }
    }
}

/// The resistance the generated drivers start at in the deck: the least
/// `r_off` a profile may have.
const OFF_RESISTANCE_OHM: f64 = 1.0e9;

/// The supply-relative side of a receiver: the profile's thresholds and the
/// sample columns of its domain's rails.
#[derive(Clone, Copy)]
struct Relative {
    v_il: Threshold,
    v_ih: Threshold,
    vdd: usize,
    vss: usize,
    /// The binding, by its index in the manifest's document order.
    binding: usize,
}

#[derive(Clone, Copy)]
struct ComparatorState {
    /// First sample column for this comparator's node.
    column: usize,
    /// The column of the reference node, `None` against ground.
    reference: Option<usize>,
    /// `Some` where a threshold follows the rails: `low`, `high` and
    /// `strict_rise` are then those of the point being judged
    /// ([`NgspiceEngine::view`]).
    relative: Option<Relative>,
    low: f64,
    high: f64,
    level: Logic,
    /// Whether a rise is complete only strictly above `high`: a receiver
    /// with equal thresholds, which reads low at equality.
    strict_rise: bool,
    /// The level a receiver with timers shows, `None` for a comparator
    /// without any. With timers, `level` is the region of the voltage, `x`
    /// inside the band, and the shown level follows it through the boundary's
    /// receiver (module docs, receiver timers).
    shown: Option<Logic>,
}

/// How a voltage has to compare with a threshold to reach it.
#[derive(Clone, Copy, PartialEq)]
enum Relation {
    Above,
    AtOrAbove,
    Below,
    AtOrBelow,
}

impl Relation {
    fn holds(self, volts: f64, threshold: f64) -> bool {
        match self {
            Self::Above => volts > threshold,
            Self::AtOrAbove => volts >= threshold,
            Self::Below => volts < threshold,
            Self::AtOrBelow => volts <= threshold,
        }
    }

    /// Whether equality with the threshold does not reach it.
    fn is_strict(self) -> bool {
        matches!(self, Self::Above | Self::Below)
    }

    /// The relation's spelling in the child's `stop when`.
    fn stop_word(self) -> &'static str {
        match self {
            Self::Above => "gt",
            Self::AtOrAbove => "ge",
            Self::Below => "lt",
            Self::AtOrBelow => "le",
        }
    }
}

/// A threshold a comparator is armed for, and the level reaching it gives.
#[derive(Clone, Copy)]
struct Arm {
    threshold: f64,
    relation: Relation,
    level: Logic,
    /// Whether the threshold is `high`, not `low`.
    upper: bool,
}

impl ComparatorState {
    /// Whether the watched voltage or a threshold moves with other nodes, so
    /// that no `stop when` of the child can find its crossing.
    fn is_moving(&self) -> bool {
        self.reference.is_some() || self.relative.is_some()
    }

    /// The thresholds the comparator is armed for. Without timers, `1` waits
    /// to fall to `low`, `0` to rise to `high`, and an unknown level, between
    /// the two, waits for either. With timers each region waits to be left,
    /// the band included.
    fn armed(&self) -> impl Iterator<Item = Arm> {
        let arm = |upper, relation, level| {
            Some(Arm {
                threshold: if upper { self.high } else { self.low },
                relation,
                level,
                upper,
            })
        };
        let rising = match self.strict_rise {
            true => Relation::Above,
            false => Relation::AtOrAbove,
        };
        let rise = arm(true, rising, Logic::One);
        let fall = arm(false, Relation::AtOrBelow, Logic::Zero);
        let armed = match (self.shown.is_some(), self.level) {
            // A receiver without a band has no region but the other one.
            (true, Logic::Zero) if !self.strict_rise => {
                [arm(false, Relation::Above, Logic::X), None]
            }
            (true, Logic::One) if !self.strict_rise => [arm(true, Relation::Below, Logic::X), None],
            (_, Logic::Zero) => [rise, None],
            (_, Logic::One) => [None, fall],
            _ => [rise, fall],
        };
        armed.into_iter().flatten()
    }

    /// The armed threshold `volts` has reached.
    fn reached(&self, volts: f64) -> Option<Arm> {
        self.armed()
            .find(|arm| arm.relation.holds(volts, arm.threshold))
    }

    /// The level the digital side is shown.
    fn output(&self) -> Logic {
        self.shown.unwrap_or(self.level)
    }

    /// A voltage inside the region `level`, as a receiver with fixed
    /// thresholds reads it: what the receiver is sampled with, so that it
    /// agrees with the located region where the solved voltage is within the
    /// solver's error of a threshold.
    fn voltage_of_region(&self) -> f64 {
        match self.level {
            Logic::Zero => self.low,
            Logic::One if !self.strict_rise => self.high,
            _ => self.low.next_up(),
        }
    }

    /// The level at the operating point: the low region at or below `low`
    /// and the high region at or above `high`, each owning its equality
    /// where a comparator gives it to the low side, and `x` in between.
    fn region(&self, volts: f64) -> Logic {
        match self.strict_rise {
            true if volts <= self.low => Logic::Zero,
            true => Logic::One,
            false if volts >= self.high => Logic::One,
            false if volts <= self.low => Logic::Zero,
            false => Logic::X,
        }
    }
}

/// One committed landing: the tick the engine stopped at and the source
/// changes applied there, one batch per exchange while it stood there.
#[derive(Clone, Debug, PartialEq)]
struct Landing {
    tick_fs: u64,
    batches: Vec<Vec<Alter>>,
    /// Whether the leg that ended here armed the source corners. A replay
    /// has to step the child as that leg did.
    corners: bool,
}

/// An [`AnalogEngine`] over one `ngspice` child.
///
/// Create it with [`Self::spawn`], for the outputs as a code into one
/// source, or [`Self::from_manifest`], for the outputs and inputs of a
/// bound manifest. The child holds one netlist and serves one engine;
/// dropping the engine asks the child to quit, waits for it and kills it
/// if it does not. After an error the engine holds the state of the failing
/// exchange and should be discarded.
pub struct NgspiceEngine {
    child: Child,
    /// Batches for the thread that owns the child's standard input, so
    /// that a child which stops reading cannot block the engine.
    input: Sender<Vec<u8>>,
    lines: Receiver<String>,
    /// The bytes of standard output after the last newline.
    partial: Arc<Mutex<Vec<u8>>>,
    stderr: Arc<Mutex<StderrTail>>,
    /// Number of stderr lines captured when the child last answered.
    answered_errors: u64,
    options: Options,
    min_interval_fs: u64,
    drive: Coupling,
    comparators: Vec<ComparatorState>,
    /// The first corner after tick zero of each netlist `PWL` or `PULSE`
    /// source, in femtoseconds, ascending (module docs, limits).
    corners_fs: Vec<f64>,
    /// A pin or rail that only the generated driver cards would connect.
    missing_node: Option<String>,
    /// Whether the run the child stands at the end of armed the corners.
    leg_corners: bool,
    /// Columns of the sample: watched nodes, then compared nodes not watched.
    columns: Vec<String>,
    now_fs: u64,
    /// The values read at `now_fs`, one per column.
    volts: Vec<f64>,
    history: Vec<Landing>,
    fresh: Vec<Sample>,
    sentinel: u64,
    statistics: Statistics,
    failure: Option<Error>,
}

impl fmt::Debug for NgspiceEngine {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("NgspiceEngine")
            .field("pid", &self.child.id())
            .field("now_fs", &self.now_fs)
            .field("statistics", &self.statistics)
            .finish()
    }
}

impl NgspiceEngine {
    /// Start `program`, load `netlist` into it, and bind it to the boundary.
    ///
    /// The netlist is the circuit alone: its first line is the title, as in
    /// any SPICE deck, and is not read as anything else. It holds no analysis and no control block, which
    /// the engine owns ([`Error::UnsupportedDeckLine`]). The drive names
    /// the voltage source that takes the outputs as one code; every
    /// comparator and watched node names a node. Those names are ASCII letters, digits,
    /// `_`, `.` and `#` ([`Error::InvalidParameter`]). The nodes are checked
    /// against the circuit at the first initialisation, when the child has
    /// a point to print.
    pub fn spawn(
        program: &str,
        netlist: &str,
        drive: Drive,
        comparators: Vec<Comparator>,
        watched: &[String],
        options: Options,
    ) -> Result<Self, Error> {
        check_options(&options)?;
        if !drive.volts_per_count.is_finite() || !drive.unknown_voltage.is_finite() {
            return Err(Error::InvalidParameter {
                parameter: "volts_per_count and unknown_voltage",
            });
        }
        if !drive.source.starts_with(['v', 'V']) || !is_name(&drive.source) {
            return Err(Error::InvalidParameter {
                parameter: "source",
            });
        }
        for comparator in &comparators {
            let ordered = comparator.low.is_finite()
                && comparator.high.is_finite()
                && comparator.low <= comparator.high;
            if !ordered || !is_name(&comparator.node) {
                return Err(Error::InvalidParameter {
                    parameter: "comparator thresholds and nodes",
                });
            }
        }
        if !watched.iter().all(|node| is_name(node)) {
            return Err(Error::InvalidParameter {
                parameter: "watched nodes",
            });
        }
        let mut columns = watched
            .iter()
            .map(|node| node.to_ascii_lowercase())
            .collect::<Vec<_>>();
        let comparators = comparators
            .into_iter()
            .map(|comparator| {
                let node = comparator.node.to_ascii_lowercase();
                let column = columns
                    .iter()
                    .position(|name| *name == node)
                    .unwrap_or_else(|| {
                        let index = columns.len();
                        columns.push(node);
                        index
                    });
                ComparatorState {
                    column,
                    reference: None,
                    relative: None,
                    low: comparator.low,
                    high: comparator.high,
                    level: Logic::X,
                    strict_rise: false,
                    shown: None,
                }
            })
            .collect();
        Self::start(
            program,
            netlist,
            "",
            Coupling::Code(CodeDrive {
                source: drive.source,
                volts_per_count: drive.volts_per_count,
                unknown_voltage: drive.unknown_voltage,
                stamped: None,
            }),
            comparators,
            columns,
            options,
        )
    }

    /// Start `program` on `netlist` with the outputs and inputs of a bound
    /// manifest: [`Self::spawn`]'s child and landing, with the boundary's
    /// drivers as one Thevenin source per output bit and its receivers as
    /// the comparators. A `bidir` bit drives and senses the same node
    /// (module docs, the manifest path).
    ///
    /// `boundary` is `manifest` bound with `nodes`, the same list in the
    /// same order, as [`Boundary::bind`](crate::boundary::Boundary::bind)
    /// was given: a [`Signal`](crate::boundary::Signal) names its node by
    /// its index in it, and every node is a sample column, its voltage at
    /// its index. A rail net of a supply-relative receiver that is not among
    /// them is a further column (module docs, moving inputs and thresholds).
    /// When the adapter generates drivers, it reserves their top-level names
    /// and loads the netlist's `.include` and `.lib` files itself, relative
    /// paths from the process's working directory (module docs, external
    /// files).
    /// At initialisation, driven nodes and driver rails are checked against
    /// the user's devices before the first solve. Other sample columns are
    /// checked when the child prints the first point.
    pub fn from_manifest(
        program: &str,
        netlist: &str,
        manifest: &Manifest,
        boundary: Boundary,
        nodes: &[impl AsRef<str>],
        options: Options,
    ) -> Result<Self, Error> {
        Self::bind_manifest(program, netlist, None, manifest, boundary, nodes, options)
    }

    /// [`Self::from_manifest`] for a netlist whose relative `.include` and
    /// `.lib` paths are taken from `base_dir`, usually the netlist file's
    /// directory. It applies where the adapter generates drivers: the netlist
    /// of a receiver-only manifest goes to the child as it is, and the child
    /// resolves its paths without `base_dir`.
    pub fn from_manifest_in(
        program: &str,
        netlist: &str,
        base_dir: &Path,
        manifest: &Manifest,
        boundary: Boundary,
        nodes: &[impl AsRef<str>],
        options: Options,
    ) -> Result<Self, Error> {
        let base_dir = Some(base_dir);
        Self::bind_manifest(
            program, netlist, base_dir, manifest, boundary, nodes, options,
        )
    }

    fn bind_manifest(
        program: &str,
        netlist: &str,
        base_dir: Option<&Path>,
        manifest: &Manifest,
        boundary: Boundary,
        nodes: &[impl AsRef<str>],
        options: Options,
    ) -> Result<Self, Error> {
        check_options(&options)?;
        if !nodes.iter().all(|node| is_name(node.as_ref())) {
            return Err(Error::InvalidParameter { parameter: "nodes" });
        }
        if manifest
            .bindings
            .iter()
            .any(|binding| !manifest.profiles.contains_key(&binding.profile))
        {
            return Err(Error::InvalidParameter {
                parameter: "manifest",
            });
        }
        let outputs = boundary.outputs();
        let inputs = boundary.inputs();
        for signal in outputs.iter().chain(inputs) {
            if signal.node >= nodes.len() {
                return Err(Error::InvalidParameter { parameter: "nodes" });
            }
            if signal.supply_domain >= manifest.supply_domains.len() {
                return Err(Error::InvalidParameter {
                    parameter: "manifest",
                });
            }
        }
        let supplies = manifest
            .supply_domains
            .iter()
            .map(|domain| Supply {
                v_dd: domain.nominal_voltage,
                v_ss: 0.0,
            })
            .collect::<Vec<_>>();
        let mut columns = nodes
            .iter()
            .map(|node| node.as_ref().to_ascii_lowercase())
            .collect::<Vec<_>>();
        // Rail nets the node list does not name, as the manifest spells them.
        let mut rails: Vec<&str> = Vec::new();
        // The boundary groups stamps by analog node in output-vector order.
        let mut drivers_per_node = vec![0; nodes.len()];
        let mut pins = Vec::with_capacity(outputs.len());
        for (index, signal) in outputs.iter().enumerate() {
            let (binding, profile) = binding_profile(manifest, signal)?;
            let driver = match profile {
                Profile::L2e(driver) => driver,
                Profile::Bidir(pin) => &pin.driver,
                Profile::E2l(_) => {
                    return Err(Error::InvalidParameter {
                        parameter: "manifest",
                    })
                }
            };
            let driver_rails = match driver.levels {
                Levels::Volts => None,
                Levels::SupplyFraction => {
                    let domain = &manifest.supply_domains[signal.supply_domain];
                    let mut column = |net| rail_column(net, &mut columns, &mut rails);
                    Some(DriverRails {
                        vdd: column(&domain.vdd_net)?,
                        vss: column(&domain.vss_net)?,
                        binding,
                        current: driver.rail_current,
                    })
                }
            };
            let count = &mut drivers_per_node[signal.node];
            pins.push(Pin::new(index, *count, binding, driver, driver_rails));
            *count += 1;
        }
        let mut comparators = Vec::with_capacity(inputs.len());
        for (input, signal) in inputs.iter().enumerate() {
            let (binding, profile) = binding_profile(manifest, signal)?;
            let profile = match profile {
                Profile::E2l(receiver) => receiver,
                Profile::Bidir(pin) => &pin.receiver,
                Profile::L2e(_) => {
                    return Err(Error::InvalidParameter {
                        parameter: "manifest",
                    })
                }
            };
            let supply_relative = |threshold| matches!(threshold, Threshold::SupplyRelative(_));
            let relative = if supply_relative(profile.v_il) || supply_relative(profile.v_ih) {
                let domain = &manifest.supply_domains[signal.supply_domain];
                let mut column = |net| rail_column(net, &mut columns, &mut rails);
                Some(Relative {
                    v_il: profile.v_il,
                    v_ih: profile.v_ih,
                    vdd: column(&domain.vdd_net)?,
                    vss: column(&domain.vss_net)?,
                    binding,
                })
            } else {
                None
            };
            // Relative thresholds are resolved at each point instead.
            let (low, high) = match relative {
                Some(_) => (0.0, 0.0),
                None => {
                    let fixed = boundary
                        .thresholds(input, supplies[signal.supply_domain])
                        .map_err(|error| Error::Protocol {
                            message: format!("bindings' input {input} has no thresholds: {error}"),
                        })?;
                    (fixed.v_il, fixed.v_ih)
                }
            };
            comparators.push(ComparatorState {
                column: signal.node,
                reference: signal.reference.filter(|&node| columns[node] != "0"),
                relative,
                low,
                high,
                level: Logic::X,
                strict_rise: low == high,
                shown: has_timers(profile).then_some(Logic::X),
            });
        }
        let named = nodes
            .iter()
            .map(AsRef::as_ref)
            .chain(rails)
            .collect::<Vec<_>>();
        let checked_deck = (!pins.is_empty())
            .then(|| manifest_deck(&include::expand(netlist, base_dir)?, &pins, &named))
            .transpose()?;
        let generated = pins
            .iter()
            .zip(outputs)
            .map(|(pin, signal)| pin.deck(&columns[signal.node], &columns))
            .collect::<String>();
        Self::start(
            program,
            checked_deck.as_deref().unwrap_or(netlist),
            &generated,
            Coupling::Bits(Box::new(BitsDrive {
                boundary,
                node_count: nodes.len(),
                supplies,
                pins,
            })),
            comparators,
            columns,
            options,
        )
    }

    /// Start the child on `netlist`, followed by `generated` and the
    /// engine's analysis, and load it.
    #[allow(clippy::too_many_arguments)]
    fn start(
        program: &str,
        netlist: &str,
        generated: &str,
        drive: Coupling,
        comparators: Vec<ComparatorState>,
        columns: Vec<String>,
        options: Options,
    ) -> Result<Self, Error> {
        let mut command = Command::new(program);
        command
            .args(["-n", "-p"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped());
        let spawn_error = |error: io::Error| Error::Spawn {
            program: program.to_owned(),
            message: error.to_string(),
        };
        // Standard error is a socket where there are some: it can be read
        // without blocking, so a snapshot takes what the child wrote itself.
        #[cfg(unix)]
        let stderr_pipe = {
            let (ours, theirs) = UnixStream::pair().map_err(spawn_error)?;
            ours.set_nonblocking(true).map_err(spawn_error)?;
            command.stderr(OwnedFd::from(theirs));
            ours
        };
        #[cfg(not(unix))]
        command.stderr(Stdio::piped());
        let mut child = command.spawn().map_err(spawn_error)?;
        // It holds the child's end of standard error.
        drop(command);
        let input = spawn_writer(child.stdin.take().expect("stdin is piped"));
        let partial = Arc::new(Mutex::new(Vec::new()));
        let (sender, lines) = std::sync::mpsc::channel();
        let stdout = child.stdout.take().expect("stdout is piped");
        let stdout_partial = partial.clone();
        std::thread::spawn(move || {
            read_chunks(stdout, |bytes| {
                let mut pending = stdout_partial.lock().expect("partial line");
                read_lines(bytes, &mut pending, |line| {
                    sender
                        .send(String::from_utf8_lossy(&line).into_owned())
                        .is_ok()
                })
            });
        });
        let stderr = Arc::new(Mutex::new(StderrTail::default()));
        #[cfg(all(test, unix))]
        let (pause, paused) = tests::STDERR_PAUSE.take().unzip();
        #[cfg(unix)]
        {
            stderr.lock().expect("stderr tail").stream = Some(stderr_pipe);
            spawn_drain(
                Arc::downgrade(&stderr),
                #[cfg(test)]
                pause,
            );
        }
        #[cfg(not(unix))]
        {
            let stderr_tail = stderr.clone();
            let stderr_pipe = child.stderr.take().expect("stderr is piped");
            std::thread::spawn(move || {
                read_chunks(stderr_pipe, |bytes| {
                    stderr_tail.lock().expect("stderr tail").capture(bytes);
                    true
                });
            });
        }
        let mut engine = Self {
            child,
            input,
            lines,
            partial,
            stderr,
            answered_errors: 0,
            min_interval_fs: min_interval_fs(options.max_step_fs),
            options,
            drive,
            comparators,
            corners_fs: Vec::new(),
            missing_node: None,
            leg_corners: true,
            columns,
            now_fs: 0,
            volts: Vec::new(),
            history: Vec::new(),
            fresh: Vec::new(),
            sentinel: 0,
            statistics: Statistics::default(),
            failure: None,
        };
        #[cfg(all(test, unix))]
        if let Some(paused) = paused {
            paused
                .recv_timeout(Duration::from_secs(10))
                .expect("stderr reader did not reach its pause");
        }
        engine
            .load(netlist, generated)
            .inspect_err(|_| {
                let _ = engine.close(Duration::from_secs(1));
            })
            .map(|()| engine)
    }

    /// The typed failure of the last failed `AnalogEngine` operation. The
    /// coordinator receives its text through `AnalogResult`.
    pub fn take_failure(&mut self) -> Option<Error> {
        self.failure.take()
    }

    fn record_failure(&mut self, error: Error) -> String {
        let diagnosis = error.to_string();
        self.failure = Some(error);
        diagnosis
    }

    /// The counters of the run so far.
    pub fn statistics(&self) -> Statistics {
        self.statistics
    }

    /// The tick the engine is at.
    pub fn now_fs(&self) -> u64 {
        self.now_fs
    }

    /// The child's process id.
    pub fn pid(&self) -> u32 {
        self.child.id()
    }

    /// Ask the child to quit and wait for it, killing it after `grace` if
    /// it does not. The child is reaped: no zombie is left behind.
    pub fn shutdown(mut self, grace: Duration) -> io::Result<ExitStatus> {
        self.close(grace)
    }

    fn close(&mut self, grace: Duration) -> io::Result<ExitStatus> {
        if self.child.try_wait()?.is_none() {
            let _ = self.input.send(b"quit\n".to_vec());
            let deadline = Instant::now() + grace;
            while self.child.try_wait()?.is_none() {
                if Instant::now() >= deadline {
                    let _ = self.child.kill();
                    return self.child.wait();
                }
                std::thread::sleep(Duration::from_millis(2));
            }
        }
        self.child.wait()
    }

    /// Load the circuit: the netlist's lines, `generated`, the engine's
    /// analysis and `.end`, as `circbyline` commands, with full-precision
    /// printing.
    fn load(&mut self, netlist: &str, generated: &str) -> Result<(), Error> {
        let step = seconds(self.options.max_step_fs);
        let stop = seconds(self.options.stop_fs);
        // The first line is the netlist's title, whatever it looks like.
        // The engine sends its own in that place, so that no line after it
        // is read as the title.
        let mut batch = String::from("set numdgt=17\ncircbyline cosim-bridge netlist\n");
        for raw in netlist.lines().skip(1) {
            let line = raw.trim();
            if line.is_empty() || line.starts_with('*') || line.eq_ignore_ascii_case(".end") {
                continue;
            }
            if is_owned_line(line) {
                return Err(Error::UnsupportedDeckLine {
                    line: line.to_owned(),
                });
            }
            push_card(&mut batch, line);
        }
        for line in generated.lines() {
            push_card(&mut batch, line);
        }
        let checks = match &self.drive {
            Coupling::Bits(bits) => bits.node_checks(netlist, &self.columns),
            Coupling::Code(_) => Vec::new(),
        };
        for (source, node) in &checks {
            push_card(&mut batch, &format!("{source} {node} {node} 0"));
        }
        batch.push_str(&format!(
            "circbyline .tran {step:.17e} {stop:.17e} 0 {step:.17e}\ncircbyline .end\n"
        ));
        batch.push_str("listing expand\n");
        let listing = self.exchange(&batch)?;
        self.corners_fs = first_corners(&listing, self.options.max_step_fs, self.options.stop_fs);
        if !checks.is_empty() {
            // Each pin's first generated card is a voltage source whose
            // positive terminal is a reserved internal node (Pin::deck).
            let marker = generated
                .split_whitespace()
                .next()
                .expect("driver source")
                .to_ascii_lowercase();
            self.missing_node = self.missing_driver_node(&marker, &checks)?;
        }
        Ok(())
    }

    /// ngspice-47 numbers nodes on first connection, in expanded device order.
    /// The first generated source's positive node marks the end of the user's
    /// nodes. Read the terminal numbers from ngspice itself before any solve.
    fn missing_driver_node(
        &mut self,
        marker: &str,
        checks: &[(String, String)],
    ) -> Result<Option<String>, Error> {
        let mut batch = format!("print @{marker}[pos_node]\n");
        for (source, _) in checks {
            batch.push_str(&format!("print @{source}[pos_node]\n"));
        }
        let reply = self.exchange(&batch)?;
        let mut results = reply
            .iter()
            .filter_map(|line| line.strip_prefix('@')?.split_once("[pos_node] = "));
        let mut number = |source: &str| {
            results
                .next()
                .filter(|(name, _)| *name == source)
                .and_then(|(_, value)| value.parse::<f64>().ok())
                .filter(|n| n.is_finite() && *n >= 0.0 && n.fract() == 0.0)
                .ok_or_else(|| Error::Simulator {
                    diagnosis: format!(
                        "cannot read the node number of {source}: {}",
                        self.output_tail(DIAGNOSIS_LINES)
                    ),
                })
        };
        let first_generated = number(marker)?;
        for (source, node) in checks {
            if number(source)? >= first_generated {
                return Ok(Some(node.clone()));
            }
        }
        Ok(None)
    }

    /// Arm the horizon for a proposal or replay, with the source corners
    /// before it if `corners`. A compound stop schedules its time point in
    /// ngspice-47, but only interrupts the child when every condition
    /// holds. Transient time is nonnegative, so the source corners add
    /// solved points without interrupting threshold detection.
    fn time_stops(&self, from_fs: u64, until_fs: u64, corners: bool) -> String {
        let mut batch = format!("delete all\nstop when time = {until_fs}f\n");
        let gap = self.min_interval_fs as f64;
        let mut at = from_fs as f64;
        for &corner in self.corners_fs.iter().filter(|_| corners) {
            if corner <= at + readback_tolerance_fs(at) {
                continue;
            }
            let point = corner.max(at + gap);
            if point >= until_fs as f64 {
                break;
            }
            batch.push_str(&format!("stop when time = {point}f when time lt 0\n"));
            at = point;
        }
        batch
    }

    fn resume_commands(&self, from_fs: u64, until_fs: u64, corners: bool) -> String {
        let mut batch = self.time_stops(from_fs, until_fs, corners);
        batch.push_str("resume\n");
        batch
    }

    fn exchange(&mut self, batch: &str) -> Result<Vec<String>, Error> {
        self.sentinel += 1;
        let sentinel = format!("@@{}", self.sentinel);
        let command = batch
            .trim_end()
            .rsplit('\n')
            .next()
            .unwrap_or("")
            .to_owned();
        // Standard error from the last answer on belongs to this exchange,
        // so the first one includes what the child wrote while starting,
        // however early its thread read it.
        let since = self.answered_errors;
        // One deadline covers the send and the whole answer.
        let started = Instant::now();
        let sent = format!("{batch}echo {sentinel}\n").into_bytes();
        if self.input.send(sent).is_err() {
            return Err(self.exited("its input closed", &[], since));
        }
        self.statistics.exchanges += 1;
        let mut lines = Vec::new();
        loop {
            let remaining = self.options.timeout.saturating_sub(started.elapsed());
            let received = if remaining.is_zero() {
                Err(RecvTimeoutError::Timeout)
            } else {
                self.lines.recv_timeout(remaining)
            };
            match received {
                Ok(line) => match strip_prompts(&line) {
                    answer if answer == sentinel => {
                        self.answered_errors = self.stderr_cursor();
                        return Ok(lines);
                    }
                    answer => lines.push(answer.to_owned()),
                },
                Err(RecvTimeoutError::Timeout) => {
                    self.abandon(&mut lines);
                    return Err(Error::Timeout {
                        command,
                        timeout: self.options.timeout,
                        context: self.unanswered(&lines, since),
                    });
                }
                Err(RecvTimeoutError::Disconnected) => {
                    std::thread::sleep(Duration::from_millis(20));
                    return Err(self.exited("it stopped answering", &lines, since));
                }
            }
        }
    }

    /// Kill and reap a child that did not answer, then give the standard
    /// output reader a grace period. Standard error needs none: what the
    /// child wrote is in the stream, and a snapshot reads it there.
    fn abandon(&mut self, lines: &mut Vec<String>) {
        // A child that cannot be killed cannot be waited for either.
        if self.child.kill().is_ok() {
            let _ = self.child.wait();
        }
        let started = Instant::now();
        let remaining = || DRAIN_GRACE.saturating_sub(started.elapsed());
        while !remaining().is_zero() {
            match self.lines.recv_timeout(remaining()) {
                Ok(line) => lines.push(strip_prompts(&line).to_owned()),
                Err(_) => break,
            }
        }
    }

    /// What the child did emit in an exchange it never finished, bounded
    /// to [`DIAGNOSIS_LINES`] of each stream.
    fn unanswered(&self, lines: &[String], since: u64) -> String {
        let stdout = lines[lines.len().saturating_sub(DIAGNOSIS_LINES)..].join("\n");
        let partial = self.partial.lock().expect("partial line");
        let partial = &partial[partial.len().saturating_sub(PARTIAL_BYTES)..];
        let stderr = self.output_since(since);
        let stderr = stderr.lines().collect::<Vec<_>>();
        let stderr = stderr[stderr.len().saturating_sub(DIAGNOSIS_LINES)..].join("\n");
        format!(
            "stdout:\n{stdout}\nunterminated stdout: {:?}\nstderr:\n{stderr}",
            String::from_utf8_lossy(partial)
        )
    }

    /// The child's exit status when it has one, and the output it emitted
    /// in the exchange it left in, `lines` of standard output and what it
    /// wrote to standard error since `since`: nothing, when it was taken
    /// away without a word.
    fn exited(&mut self, what: &str, lines: &[String], since: u64) -> Error {
        let status = self
            .child
            .try_wait()
            .ok()
            .flatten()
            .map(|status| format!("exit status {status}"))
            .unwrap_or_else(|| "no exit status yet".to_owned());
        // Prompts alone say nothing.
        let partial =
            String::from_utf8_lossy(&self.partial.lock().expect("partial line")).into_owned();
        let silent = lines
            .iter()
            .map(String::as_str)
            .chain([strip_prompts(&partial)])
            .all(|line| line.trim().is_empty())
            && self.output_since(since).trim().is_empty();
        let context = match silent {
            false => format!(
                "{what}: {status}; it emitted:\n{}",
                self.unanswered(lines, since)
            ),
            true => format!("{what}: {status}, and it emitted no diagnostic"),
        };
        Error::Exited { context }
    }

    /// The tail of standard error, holding all the child has written so far
    /// where the stream can be read without blocking.
    fn stderr_tail(&self) -> MutexGuard<'_, StderrTail> {
        #[cfg_attr(not(unix), allow(unused_mut))]
        let mut stderr = self.stderr.lock().expect("stderr tail");
        #[cfg(unix)]
        stderr.drain();
        stderr
    }

    fn stderr_cursor(&self) -> u64 {
        self.stderr_tail().seen
    }

    /// The last `count` lines of the child's standard error.
    fn output_tail(&self, count: usize) -> String {
        self.stderr_tail().last(count)
    }

    /// The lines of standard error the child wrote since `since`.
    fn output_since(&self, since: u64) -> String {
        let stderr = self.stderr_tail();
        let recent = stderr
            .seen
            .saturating_sub(since)
            .min(OUTPUT_TAIL_LINES as u64);
        stderr.last(recent as usize)
    }

    /// The standard error written since `since`, waiting a bounded while for
    /// a line naming `node`: the stream has its own thread, so the sentinel
    /// on standard output can overtake it.
    fn output_naming(&self, since: u64, node: &str) -> String {
        let mut output = self.output_since(since);
        for _ in 0..100 {
            if output.to_ascii_lowercase().contains(node) {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
            output = self.output_since(since);
        }
        output
    }

    /// The number of points in the child's plot, zero when it has none.
    /// Read into the engine, so that no index is ever stored among the
    /// circuit's vectors, where it would overwrite a node of the same name.
    fn point_count(&mut self) -> Result<usize, Error> {
        let lines = self.exchange("print length(time)\n")?;
        let Some(text) = lines
            .iter()
            .find_map(|line| line.strip_prefix("length(time) = "))
        else {
            return Ok(0);
        };
        text.trim()
            .parse::<f64>()
            .ok()
            .filter(|count| count.is_finite() && *count >= 0.0)
            .map(|count| count as usize)
            .ok_or_else(|| Error::Protocol {
                message: format!("the child's point count reads `{text}`"),
            })
    }

    /// Print the points `indices` of every column and parse them. A point is
    /// left out when the child prints no time for it.
    fn read_points(&mut self, indices: std::ops::Range<usize>) -> Result<Vec<Point>, Error> {
        let since = self.stderr_cursor();
        let mut batch = String::new();
        for index in indices.clone() {
            // One `print` per column: a node the circuit does not have
            // spoils its own line alone, and the others still answer.
            batch.push_str(&format!("print time[{index}]\n"));
            for column in &self.columns {
                if column != "0" {
                    batch.push_str(&format!("print v({column})[{index}]\n"));
                }
            }
        }
        let lines = self.exchange(&batch)?;
        let mut points = Vec::with_capacity(indices.len());
        for index in indices {
            let point = parse_point(&lines, &self.columns, index).map_err(|error| match error {
                Error::UnknownNode { node, .. } => Error::UnknownNode {
                    context: self.output_naming(since, &node),
                    node,
                },
                other => other,
            })?;
            points.extend(point);
        }
        Ok(points)
    }

    fn read_point(&mut self, index: usize) -> Result<Option<Point>, Error> {
        Ok(self.read_points(index..index + 1)?.pop())
    }

    /// The last point of the child's plot: the landing.
    fn last_point(&mut self) -> Result<Option<Point>, Error> {
        match self.point_count()? {
            0 => Ok(None),
            count => self.read_point(count - 1),
        }
    }

    /// The child's points, read back from its last one until one satisfies
    /// `far_enough`, in the order solved.
    fn points_back_to(&mut self, far_enough: impl Fn(&Point) -> bool) -> Result<Vec<Point>, Error> {
        let mut end = self.point_count()?;
        let mut points = Vec::new();
        let mut size = 4;
        while end > 0 {
            let start = end.saturating_sub(size);
            size = (2 * size).min(POINTS_PER_EXCHANGE);
            let chunk = self.read_points(start..end)?;
            let done = chunk.first().is_some_and(&far_enough);
            points.splice(0..0, chunk);
            if done {
                break;
            }
            end = start;
        }
        Ok(points)
    }

    /// Every comparator that changes level on the child's points after
    /// `from_fs`, read back as far as `quiet_fs`, before which the proposal
    /// met no threshold, with the level it is left at: hysteresis is followed point
    /// by point, so that a threshold passed and left again before the
    /// landing still counts.
    fn transitions(&mut self, from_fs: u64, quiet_fs: f64) -> Result<Vec<(usize, Logic)>, Error> {
        let points = self.points_back_to(|point| point.time_fs <= quiet_fs.max(from_fs as f64))?;
        let mut changed = Vec::new();
        // A receiver with timers is judged by its voltage at the landing.
        for (index, comparator) in self
            .variable_comparators()
            .filter(|(_, comparator)| comparator.shown.is_none())
        {
            let mut level = comparator.level;
            let mut crossed = false;
            for point in &points {
                if point.time_fs <= from_fs as f64 || point.is_at(from_fs) {
                    continue;
                }
                let (mut state, volts) = self.view(index, point)?;
                state.level = level;
                if let Some(arm) = state.reached(volts) {
                    level = arm.level;
                    crossed = true;
                }
            }
            if crossed {
                changed.push((index, level));
            }
        }
        Ok(changed)
    }

    /// The element an alter changes.
    fn element(&self, alter: &Alter) -> String {
        match &self.drive {
            Coupling::Code(drive) => drive.source.clone(),
            Coupling::Bits(drive) => drive.pins[alter.driver].element(&alter.setting),
        }
    }

    /// The commands of `alters`: one `alter` per value.
    fn alter(&self, alters: &[Alter]) -> String {
        let mut batch = String::new();
        for alter in alters {
            let name = self.element(alter);
            match alter.setting.parameter() {
                (parameter @ "pwl", points) => {
                    batch.push_str(&format!("alter @{name}[{parameter}] = ["));
                    for point in points {
                        batch.push_str(&format!(" {point:.17e}"));
                    }
                    batch.push_str(" ]\n");
                }
                (parameter, values) => {
                    for value in values {
                        batch.push_str(&format!("alter {name} {parameter}={value:.17e}\n"));
                    }
                }
            }
        }
        batch
    }

    /// Read every changed value back, so that a change the child did not
    /// take never enters the history.
    fn verify_drive(&mut self, alters: &[Alter], since: u64) -> Result<(), Error> {
        if alters.is_empty() {
            return Ok(());
        }
        // The child spells a device in lower case in its `@` answers, and
        // finds no other spelling, so each is asked for that way.
        let spelling: Vec<(String, String, &str)> = alters
            .iter()
            .map(|alter| {
                let name = self.element(alter);
                let (parameter, _) = alter.setting.parameter();
                let lower = name.to_ascii_lowercase();
                (name, lower, parameter)
            })
            .collect();
        let batch: String = spelling
            .iter()
            .map(|(_, name, parameter)| format!("print @{name}[{parameter}]\n"))
            .collect();
        let lines = self.exchange(&batch)?;
        for (alter, (name, lower, parameter)) in alters.iter().zip(&spelling) {
            let (_, asked) = alter.setting.parameter();
            let read = read_back(&lines, lower, parameter);
            let taken = read.len() == asked.len()
                && read
                    .iter()
                    .zip(asked)
                    .all(|(read, asked)| (read - asked).abs() <= 1.0e-12 * asked.abs());
            if taken {
                continue;
            }
            let stderr = self.output_naming(since, lower);
            let said = lines[lines.len().saturating_sub(DIAGNOSIS_LINES)..].join("\n");
            return Err(Error::DriveRejected {
                source: name.clone(),
                context: format!("asked for {parameter} = {asked:?}\n{said}\n{stderr}"),
            });
        }
        Ok(())
    }

    /// Bring the child back to the solution it had at `now_fs`, the last
    /// committed landing, by re-enacting the history from tick zero. The
    /// first batch of tick zero goes in before the `run`, so the operating
    /// point is solved with it; every later change is made where it was, at
    /// its landing, every value of every driver.
    fn replay(&mut self) -> Result<(), Error> {
        let history = self.history.clone();
        let Some(first) = history.first() else {
            return Err(Error::Protocol {
                message: "a replay before the initial state".to_owned(),
            });
        };
        self.statistics.replays += 1;
        let (initial, later): (&[Alter], &[Vec<Alter>]) = match first.batches.split_first() {
            Some((initial, later)) => (initial.as_slice(), later),
            None => (&[], &[]),
        };
        let mut batch = format!(
            "{}destroy all\ndelete all\nstop after 1\nrun\n",
            self.alter(initial)
        );
        for alters in later {
            batch.push_str(&self.alter(alters));
        }
        self.exchange(&batch)?;
        let mut from_fs = first.tick_fs;
        for landings in history[1..].chunks(LANDINGS_PER_EXCHANGE) {
            batch.clear();
            for landing in landings {
                batch.push_str(&self.resume_commands(from_fs, landing.tick_fs, landing.corners));
                for alters in &landing.batches {
                    batch.push_str(&self.alter(alters));
                }
                from_fs = landing.tick_fs;
            }
            self.exchange(&batch)?;
        }
        let point = self.last_point()?;
        match point {
            Some(point) if point.is_at(self.now_fs) => {
                let differs = point
                    .volts
                    .iter()
                    .zip(&self.volts)
                    .position(|(replayed, committed)| replayed.to_bits() != committed.to_bits());
                let Some(column) = differs else {
                    return Ok(());
                };
                self.statistics.replay_mismatches += 1;
                Err(Error::ReplayMismatch {
                    at_fs: self.now_fs,
                    node: self.columns[column].clone(),
                    committed: format!("{:e}", self.volts[column]),
                    replayed: format!("{:e}", point.volts[column]),
                })
            }
            Some(point) => Err(Error::Protocol {
                message: format!(
                    "a replay to {} fs landed at {} fs",
                    self.now_fs, point.time_fs
                ),
            }),
            None => Err(self.solver_stopped()),
        }
    }

    /// The child's diagnosis for a run that stopped with nothing to show.
    /// Its standard error may still be on its way, so an empty tail is
    /// read again after a pause.
    fn solver_stopped(&mut self) -> Error {
        let mut diagnosis = nonempty(self.output_tail(DIAGNOSIS_LINES));
        if diagnosis.is_none() {
            std::thread::sleep(Duration::from_millis(50));
            diagnosis = nonempty(self.output_tail(DIAGNOSIS_LINES));
        }
        classify(diagnosis.unwrap_or_else(|| "no output".to_owned()))
    }

    /// Whether some driver follows its rails.
    fn has_driver_rails(&self) -> bool {
        matches!(&self.drive, Coupling::Bits(drive) if drive.pins.iter().any(|p| p.rails.is_some()))
    }

    /// Report the first supply-relative driver whose rails at `point` are
    /// unusable.
    fn check_driver_rails(&self, point: &Point) -> Result<(), Error> {
        let Coupling::Bits(drive) = &self.drive else {
            return Ok(());
        };
        for (pin, signal) in drive.pins.iter().zip(drive.boundary.outputs()) {
            let Some(rails) = pin.rails else {
                continue;
            };
            let (v_dd, v_ss) = (point.volts[rails.vdd], point.volts[rails.vss]);
            if !v_dd.is_finite() || !v_ss.is_finite() || v_dd <= v_ss {
                return Err(Error::InvalidRails {
                    binding: rails.binding,
                    port: signal.port.clone(),
                    at_fs: point.tick_fs(),
                    v_dd: format!("{v_dd:e}"),
                    v_ss: format!("{v_ss:e}"),
                });
            }
        }
        Ok(())
    }

    /// Comparator `index` as `point` has it, and the voltage it watches
    /// there: the node less its reference, against thresholds resolved from
    /// the rails of the point.
    fn view(&self, index: usize, point: &Point) -> Result<(ComparatorState, f64), Error> {
        let mut state = self.comparators[index];
        let volts = point.volts[state.column]
            - state
                .reference
                .map_or(0.0, |reference| point.volts[reference]);
        let Some(relative) = state.relative else {
            return Ok((state, volts));
        };
        let (v_dd, v_ss) = (point.volts[relative.vdd], point.volts[relative.vss]);
        match resolve_thresholds(relative.v_il, relative.v_ih, v_dd, v_ss) {
            Ok((low, high)) => {
                state.low = low;
                state.high = high;
                state.strict_rise = low == high;
                Ok((state, volts))
            }
            Err(error) => {
                let binding = relative.binding;
                let port = match &self.drive {
                    Coupling::Code(_) => String::new(),
                    Coupling::Bits(drive) => drive.boundary.inputs()[index].port.clone(),
                };
                let at_fs = point.tick_fs();
                Err(match error {
                    e2l::Error::InvalidSupply => Error::InvalidRails {
                        binding,
                        port,
                        at_fs,
                        v_dd: format!("{v_dd:e}"),
                        v_ss: format!("{v_ss:e}"),
                    },
                    // Finite rails leave only the order to fail.
                    _ => Error::InvalidThresholds {
                        binding,
                        port,
                        at_fs,
                        v_il: format!("{:e}", relative.v_il.resolve(v_dd, v_ss)),
                        v_ih: format!("{:e}", relative.v_ih.resolve(v_dd, v_ss)),
                    },
                })
            }
        }
    }

    /// Every comparator that has reached an armed threshold at `point`,
    /// with that threshold and the level it gives.
    fn reached(&self, point: &Point) -> Result<Vec<(usize, Arm)>, Error> {
        let mut reached = Vec::new();
        for (index, _) in self.variable_comparators() {
            let (state, volts) = self.view(index, point)?;
            reached.extend(state.reached(volts).map(|arm| (index, arm)));
        }
        Ok(reached)
    }

    /// Ground's receiver is initialized from 0 V and can never cross, unless
    /// a reference node or a rail moves under it.
    fn variable_comparators(&self) -> impl Iterator<Item = (usize, ComparatorState)> + '_ {
        self.comparators
            .iter()
            .copied()
            .enumerate()
            .filter(|(_, comparator)| {
                self.columns[comparator.column] != "0" || comparator.is_moving()
            })
    }

    /// Date each crossing of `reached` between `before` and `now`, on the
    /// child's own times, and return the earliest tick with the
    /// comparators that cross by it, in index order.
    fn landing(
        &self,
        reached: &[(usize, Arm)],
        before: &Point,
        now: &Point,
        from_fs: u64,
    ) -> Result<(u64, Vec<(usize, Logic)>), Error> {
        let mut ticks = Vec::with_capacity(reached.len());
        for &(index, arm) in reached {
            let (then, v0) = self.view(index, before)?;
            let (_, v1) = self.view(index, now)?;
            let (t0, t1) = (before.time_fs, now.time_fs);
            let threshold = if arm.upper { then.high } else { then.low };
            // The change of the voltage relative to its threshold, which
            // may move too.
            let change = (v1 - v0) - (arm.threshold - threshold);
            if change == 0.0 || !change.is_finite() {
                return Err(Error::Protocol {
                    message: format!(
                        "v({}) reads {v0} V at {t0} fs and {v1} V at {t1} fs around its crossing",
                        self.columns[then.column]
                    ),
                });
            }
            let fraction = ((threshold - v0) / change).clamp(0.0, 1.0);
            let time_fs = t0 + fraction * (t1 - t0);
            // The first tick at or after the crossing, never the start
            // itself: a comparator at its threshold at the start is not a
            // new crossing. There is no allowance below the ceiling, and no
            // crossing is dated where the child's time cannot resolve it.
            if 4.0 * f64::EPSILON * time_fs >= 0.5 {
                return Err(Error::TimingPrecision {
                    at_fs: ceiling_tick(time_fs),
                });
            }
            // A strict relation does not hold at equality. Its first candidate
            // tick is the first one strictly after the interpolated root.
            let tick_fs = if arm.relation.is_strict() {
                time_fs.floor() as u64 + 1
            } else {
                ceiling_tick(time_fs)
            };
            ticks.push(tick_fs.max(from_fs.saturating_add(1)).min(now.tick_fs()));
        }
        let tick_fs = ticks.iter().copied().min().expect("a reached comparator");
        let set = reached
            .iter()
            .zip(ticks)
            .filter(|(_, tick)| *tick == tick_fs)
            .map(|(&(index, arm), _)| (index, arm.level))
            .collect();
        Ok((tick_fs, set))
    }

    /// Take the levels of the crossing comparators over, and the point as
    /// the committed one, and sample every receiver with timers there.
    fn commit(
        &mut self,
        point: Point,
        tick_fs: u64,
        crossings: &[(usize, Logic)],
    ) -> Result<AnalogStep, Error> {
        self.check_driver_rails(&point)?;
        for &(index, level) in crossings {
            let (state, volts) = self.view(index, &point)?;
            // The solution can be further on than the threshold located.
            let solved = state.region(volts);
            self.comparators[index].level = match state.shown.is_some() && solved != level {
                true => solved,
                false => level,
            };
        }
        for input in 0..self.comparators.len() {
            if self.comparators[input].shown.is_none() {
                continue;
            }
            let (state, _) = self.view(input, &point)?;
            if let Coupling::Bits(drive) = &mut self.drive {
                let supply = match state.relative {
                    Some(relative) => Supply {
                        v_dd: point.volts[relative.vdd],
                        v_ss: point.volts[relative.vss],
                    },
                    None => drive.supplies[drive.boundary.inputs()[input].supply_domain],
                };
                let shown = drive.sample(input, tick_fs, state.voltage_of_region(), supply)?;
                self.comparators[input].shown = Some(shown);
            }
        }
        if self.history.last().map(|landing| landing.tick_fs) != Some(tick_fs) {
            self.history.push(Landing {
                tick_fs,
                batches: Vec::new(),
                corners: self.leg_corners,
            });
        }
        self.now_fs = tick_fs;
        self.volts.clone_from(&point.volts);
        self.fresh.push(Sample {
            tick_fs,
            volts: point.volts,
        });
        Ok(AnalogStep {
            reached_fs: self.now_fs,
            crossings: crossings
                .iter()
                .map(|&(comparator, _)| Crossing {
                    tick_fs: self.now_fs,
                    comparator,
                })
                .collect(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    /// Advance the proposal to `until_fs` and take the landing it gives:
    /// the horizon, or the first crossing's tick, which the child is
    /// replayed to when the proposal passed it.
    fn propose(&mut self, from_fs: u64, until_fs: u64) -> Result<AnalogStep, Error> {
        self.leg_corners = true;
        let mut batch = self.time_stops(from_fs, until_fs, true);
        for (_, comparator) in self
            .variable_comparators()
            .filter(|(_, comparator)| !comparator.is_moving())
        {
            let node = &self.columns[comparator.column];
            for arm in comparator.armed() {
                batch.push_str(&format!(
                    "stop when v({node}) {} {:.17e}\n",
                    arm.relation.stop_word(),
                    arm.threshold
                ));
            }
        }
        batch.push_str("resume\n");
        let since = self.stderr_cursor();
        self.exchange(&batch)?;
        // A fixed threshold stops the child. A moving threshold can cross
        // and return before the horizon, so inspect the whole interval.
        let moving = self.variable_comparators().any(|(_, c)| c.is_moving());
        let through_start = |point: &Point| point.time_fs <= from_fs as f64 || point.is_at(from_fs);
        let end = self.point_count()?;
        let mut points = self.read_points(end.saturating_sub(2)..end)?;
        // The child can drop a time stop shortly after a source's corner and
        // run past it (module docs, limits). Its points up to the first one
        // past the horizon still show what was crossed on the way.
        let passed = points.last().is_some_and(|last| last.tick_fs() > until_fs);
        // Rails can collapse and recover within an interval, so a driver
        // that follows them has every point inspected too.
        let whole = moving || passed || self.has_driver_rails();
        if whole {
            points = self.points_back_to(through_start)?;
        }
        if let Some(beyond) = points.iter().position(|point| point.tick_fs() > until_fs) {
            points.truncate(beyond + 1);
        }
        let Some(last) = points.last() else {
            return Err(self.solver_stopped());
        };
        for (i, point) in points.iter().enumerate() {
            let standing = !passed && i + 1 == points.len();
            if !standing && (!whole || through_start(point)) {
                continue;
            }
            if point.tick_fs() <= until_fs {
                self.check_driver_rails(point)?;
            }
            let reached = self.reached(point)?;
            if !reached.is_empty() {
                let Some(before) = points[..i].last() else {
                    return Err(Error::Protocol {
                        message: "the child has no point before its landing".to_owned(),
                    });
                };
                return self.land_crossing(
                    from_fs,
                    until_fs,
                    before.clone(),
                    point.clone(),
                    &reached,
                    standing,
                );
            }
        }
        if passed {
            let exact = self.replay_to(until_fs)?;
            let reached: Vec<(usize, Logic)> = self
                .reached(&exact)?
                .into_iter()
                .map(|(index, arm)| (index, arm.level))
                .collect();
            return self.commit(exact, until_fs, &reached);
        }
        if !last.is_at(until_fs) {
            let diagnosis = nonempty(self.output_since(since))
                .or_else(|| nonempty(self.output_tail(DIAGNOSIS_LINES)))
                .unwrap_or_else(|| "no output".to_owned());
            return Err(classify(format!(
                "at {} fs before the horizon at {until_fs} fs: {diagnosis}",
                last.time_fs
            )));
        }
        self.commit(last.clone(), until_fs, &[])
    }

    /// Land at the earliest crossing between two adjacent solved points.
    /// A point already behind the child must be replayed even at an exact tick.
    fn land_crossing(
        &mut self,
        from_fs: u64,
        until_fs: u64,
        mut before: Point,
        now: Point,
        reached: &[(usize, Arm)],
        standing: bool,
    ) -> Result<AnalogStep, Error> {
        // Leave a step of margin because replay may step differently near
        // the stop. Use the original lookback when retrying a landing.
        let quiet_fs = before.time_fs - self.options.max_step_fs as f64;
        let mut lower_tick = from_fs;
        loop {
            let (mut tick_fs, mut set) = self.landing(reached, &before, &now, lower_tick)?;
            // A point past the horizon can date a crossing beyond it.
            if tick_fs > until_fs {
                tick_fs = until_fs;
                set.clear();
            }
            if standing && now.is_at(tick_fs) {
                return self.commit(now, tick_fs, &set);
            }
            let exact = self.replay_to(tick_fs)?;
            // Before the proposal's observed point, a strict rise, and any
            // change of a receiver with timers, needs evidence from the
            // replay: interpolation alone can predict a tick whose solved
            // voltage has not got there.
            let solved = self.reached(&exact)?;
            if tick_fs < now.tick_fs() {
                let mut kept = Vec::with_capacity(set.len());
                for (index, level) in set {
                    let (comparator, _) = self.view(index, &exact)?;
                    if comparator.shown.is_none()
                        && !(level == Logic::One && comparator.strict_rise)
                    {
                        kept.push((index, level));
                    }
                }
                set = kept;
            }
            for (index, arm) in solved {
                let timed = self.comparators[index].shown.is_some();
                if timed && set.iter().all(|&(member, _)| member != index) {
                    set.push((index, arm.level));
                }
            }
            // The replay can show additional crossings and can include a
            // return across a threshold before the landing.
            for (index, level) in self.transitions(from_fs, quiet_fs)? {
                match set.iter_mut().find(|(member, _)| *member == index) {
                    Some(member) => member.1 = level,
                    None => set.push((index, level)),
                }
            }
            if !set.is_empty() || tick_fs == until_fs {
                set.sort_by_key(|&(index, _)| index);
                return self.commit(exact, tick_fs, &set);
            }
            // No crossing by this tick. Refine the bracket against the
            // original proposal point, without publishing a quiet stop.
            before = exact;
            lower_tick = tick_fs;
        }
    }

    /// Replay the committed history and land at `tick_fs`, with the source
    /// corners armed if the child then honours that stop, and without them
    /// if it does not.
    fn replay_to(&mut self, tick_fs: u64) -> Result<Point, Error> {
        let mut landed_fs = 0.0;
        for corners in [true, false] {
            self.replay()?;
            self.exchange(&self.resume_commands(self.now_fs, tick_fs, corners))?;
            let exact = self.last_point()?.ok_or_else(|| self.solver_stopped())?;
            if exact.is_at(tick_fs) {
                self.leg_corners = corners;
                return Ok(exact);
            }
            landed_fs = exact.time_fs;
        }
        Err(Error::Protocol {
            message: format!("asked to land at {tick_fs} fs, the child landed at {landed_fs} fs"),
        })
    }
}

/// The numbers of the child's `@name[parameter] = value` answer: one, or a
/// vector's in parentheses, which it wraps over lines. Empty when there is
/// no such answer or it does not parse.
fn read_back(lines: &[String], name: &str, parameter: &str) -> Vec<f64> {
    let prefix = format!("@{name}[{parameter}] = ");
    let mut lines = lines.iter().map(|line| line.to_ascii_lowercase());
    let Some(mut text) = lines.find_map(|line| line.strip_prefix(&prefix).map(str::to_owned))
    else {
        return Vec::new();
    };
    if text.trim_start().starts_with('(') {
        while !text.contains(')') {
            let Some(line) = lines.next() else {
                return Vec::new();
            };
            text.push(' ');
            text.push_str(&line);
        }
    }
    text.split(|c: char| c.is_whitespace() || "(),".contains(c))
        .filter(|field| !field.is_empty())
        .map(str::parse)
        .collect::<Result<_, _>>()
        .unwrap_or_default()
}

/// Write each batch to the child's standard input on a thread of its own.
/// The thread ends, closing the pipe, when a write fails or the engine is
/// dropped; a write blocked on a full pipe ends with the child.
fn spawn_writer(mut stdin: ChildStdin) -> Sender<Vec<u8>> {
    let (sender, batches) = std::sync::mpsc::channel::<Vec<u8>>();
    std::thread::spawn(move || {
        for batch in batches {
            if stdin
                .write_all(&batch)
                .and_then(|()| stdin.flush())
                .is_err()
            {
                break;
            }
        }
    });
    sender
}

/// Complete stderr lines are captured with their cursor in one update.
/// The pending bytes carry a line split across reads.
#[derive(Default)]
struct StderrTail {
    lines: VecDeque<Vec<u8>>,
    pending: Vec<u8>,
    seen: u64,
    /// The non-blocking stream, until its end. It is only read under the
    /// lock on this tail, so no byte is ever out of both.
    #[cfg(unix)]
    stream: Option<UnixStream>,
}

impl StderrTail {
    fn capture(&mut self, bytes: &[u8]) {
        read_lines(bytes, &mut self.pending, |line| {
            if self.lines.len() == OUTPUT_TAIL_LINES {
                self.lines.pop_front();
            }
            self.lines.push_back(line);
            self.seen += 1;
            true
        });
    }

    /// Capture what the stream holds now, without waiting for more.
    #[cfg(unix)]
    fn drain(&mut self) -> bool {
        let Some(mut stream) = self.stream.take() else {
            return false;
        };
        let mut chunk = [0_u8; 4096];
        let mut taken = 0;
        while taken < DRAIN_BYTES {
            match io::Read::read(&mut stream, &mut chunk) {
                Ok(0) => return taken > 0,
                Ok(read) => {
                    self.capture(&chunk[..read]);
                    taken += read;
                }
                Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => return taken > 0,
            }
        }
        self.stream = Some(stream);
        taken > 0
    }

    fn last(&self, count: usize) -> String {
        self.lines
            .iter()
            .skip(self.lines.len().saturating_sub(count))
            .map(|line| String::from_utf8_lossy(line))
            .collect::<Vec<_>>()
            .join("\n")
    }
}

/// Drain standard error on a thread of its own, so that the child cannot
/// block on a full stream. The thread ends with the stream or the engine.
#[cfg(unix)]
fn spawn_drain(tail: Weak<Mutex<StderrTail>>, #[cfg(test)] mut pause: Option<tests::StderrPause>) {
    std::thread::spawn(move || {
        #[cfg(test)]
        tests::pause_stderr(&mut pause, tests::CapturePoint::Before);
        let (shortest, longest) = STDERR_POLL;
        let mut wait = shortest;
        while let Some(tail) = tail.upgrade() {
            let (read, open, _captured) = {
                let mut tail = tail.lock().expect("stderr tail");
                let read = tail.drain();
                (read, tail.stream.is_some(), tail.seen > 0)
            };
            #[cfg(test)]
            if _captured {
                tests::pause_stderr(&mut pause, tests::CapturePoint::After);
            }
            if !open {
                break;
            }
            wait = if read {
                shortest
            } else {
                (wait * 2).min(longest)
            };
            std::thread::sleep(wait);
        }
    });
}

/// Read the stream to EOF or until the consumer has enough.
fn read_chunks(mut stream: impl io::Read, mut consume: impl FnMut(&[u8]) -> bool) {
    let mut chunk = [0_u8; 4096];
    loop {
        let read = match stream.read(&mut chunk) {
            Ok(0) => break,
            Ok(read) => read,
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            Err(_) => break,
        };
        if !consume(&chunk[..read]) {
            break;
        }
    }
}

/// Supply complete lines to the consumer, retaining a partial line for
/// the next call or for a timeout diagnostic.
fn read_lines(
    bytes: &[u8],
    pending: &mut Vec<u8>,
    mut consume: impl FnMut(Vec<u8>) -> bool,
) -> bool {
    for &byte in bytes {
        if byte != b'\n' {
            pending.push(byte);
        } else if !consume(std::mem::take(pending)) {
            return false;
        }
    }
    true
}

/// The line without the prompts (`ngspice 12 -> `) the child put before it.
fn strip_prompts(mut line: &str) -> &str {
    while let Some((number, rest)) = line
        .strip_prefix("ngspice ")
        .and_then(|rest| rest.split_once(" -> "))
    {
        if number.is_empty() || !number.bytes().all(|byte| byte.is_ascii_digit()) {
            break;
        }
        line = rest;
    }
    line
}

/// Most words of a card sent in one `circbyline` command. ngspice-47 was
/// observed to drop a command of more than about a thousand, with only
/// `circbyline: too many args` on its standard error.
const MAX_CARD_WORDS: usize = 500;

/// An upper bound on the words the child's command reader makes of `chunk`,
/// which holds no unquoted blank: it also divides at `,`, `<`, `>` and `&`.
fn command_words(chunk: &str) -> usize {
    1 + chunk
        .chars()
        .map(|c| match c {
            ',' => 1,
            '<' | '>' | '&' => 2,
            _ => 0,
        })
        .sum::<usize>()
}

/// Append `card` to `batch` as `circbyline` commands: one, or for a card of
/// more than [`MAX_CARD_WORDS`] words the card and `+` continuations of it,
/// divided at blanks outside quotes. A single blank-free or quoted stretch is
/// never divided.
fn push_card(batch: &mut String, card: &str) {
    batch.push_str("circbyline ");
    if card.split_whitespace().map(command_words).sum::<usize>() <= MAX_CARD_WORDS {
        batch.push_str(card);
        batch.push('\n');
        return;
    }
    // A trailing comment would otherwise run onto continuation lines.
    let card = include::strip_comment(card);
    let mut quote = None;
    let chunks = card.split(|c: char| {
        match quote {
            Some(open) if c == open => quote = None,
            None if c == '"' || c == '\'' => quote = Some(c),
            _ => {}
        }
        quote.is_none() && c.is_whitespace()
    });
    let mut words = 0;
    for chunk in chunks.filter(|chunk| !chunk.is_empty()) {
        let more = command_words(chunk);
        if words > 0 {
            if words + more > MAX_CARD_WORDS {
                batch.push_str("\ncircbyline +");
                words = 0;
            }
            batch.push(' ');
        }
        batch.push_str(chunk);
        words += more;
    }
    batch.push('\n');
}

/// Whether the line is one the engine owns: an analysis or a control block.
fn is_owned_line(line: &str) -> bool {
    let first = line
        .split(char::is_whitespace)
        .next()
        .unwrap_or("")
        .to_ascii_lowercase();
    [
        ".tran", ".op", ".dc", ".ac", ".tf", ".pz", ".noise", ".disto", ".sens", ".sp", ".control",
    ]
    .contains(&first.as_str())
}

/// Whether a node or source name stays one argument of the child's commands:
/// ASCII letters, digits, `_`, `.` and `#`, so that nothing in it separates,
/// quotes, substitutes or computes.
fn is_name(name: &str) -> bool {
    !name.is_empty()
        && name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || b"_.#".contains(&byte))
}

fn check_options(options: &Options) -> Result<(), Error> {
    if options.max_step_fs == 0 || options.stop_fs == 0 {
        return Err(Error::InvalidParameter {
            parameter: "max_step_fs and stop_fs",
        });
    }
    Ok(())
}

/// The manifest binding that owns this port bit, and its connect profile.
fn binding_profile<'a>(
    manifest: &'a Manifest,
    signal: &Signal,
) -> Result<(usize, &'a Profile), Error> {
    manifest
        .bindings
        .iter()
        .enumerate()
        .find(|(_, binding)| claims(binding, &signal.port, signal.bit))
        .and_then(|(index, binding)| {
            manifest
                .profiles
                .get(&binding.profile)
                .map(|profile| (index, profile))
        })
        .ok_or(Error::InvalidParameter {
            parameter: "manifest",
        })
}

/// Whether the receiver sets a glitch filter, a grace window, even of zero,
/// or a delay.
fn has_timers(profile: &E2lProfile) -> bool {
    profile.t_glitch_fs > 0 || profile.t_x_grace_fs.is_some() || profile.delay_fs > 0
}

/// The sample column of the rail `net`, appended to `columns`, and its
/// spelling to `appended`, when no column holds it yet.
fn rail_column<'a>(
    net: &'a str,
    columns: &mut Vec<String>,
    appended: &mut Vec<&'a str>,
) -> Result<usize, Error> {
    if !is_name(net) {
        return Err(Error::InvalidParameter { parameter: "rails" });
    }
    let mut name = net.to_ascii_lowercase();
    // The child knows ground by this name too, but prints no vector for it.
    if name == "gnd" {
        name = "0".to_owned();
    }
    let found = columns.iter().position(|column| *column == name);
    Ok(found.unwrap_or_else(|| {
        columns.push(name);
        appended.push(net);
        columns.len() - 1
    }))
}

/// Whether the binding claims the digital bit `bit` of `port`: the port
/// alone for a binding without `bits`, or bit `i` where its slice runs from
/// `msb` to `lsb`, in either direction.
fn claims(binding: &Binding, port: &str, bit: Option<u32>) -> bool {
    if binding.digital_port != port {
        return false;
    }
    match (binding.bits, bit) {
        (None, None) => true,
        (Some(slice), Some(bit)) => {
            bit >= slice.msb.min(slice.lsb) && bit <= slice.msb.max(slice.lsb)
        }
        _ => false,
    }
}

/// Validate the same cards that will be sent to the child: those of
/// [`include::expand`], which has refused the owned lines. ngspice folds case
/// and expands subcircuits before solving the deck.
fn manifest_deck(expanded: &str, pins: &[Pin], nodes: &[impl AsRef<str>]) -> Result<String, Error> {
    let reserved_nodes: Vec<String> = pins.iter().flat_map(Pin::internal_nodes).collect();
    let reserved_elements: Vec<String> = pins.iter().flat_map(Pin::elements).collect();
    let node_name = |token: &str| {
        reserved_nodes
            .iter()
            .map(String::as_str)
            .find(|name| name.eq_ignore_ascii_case(token))
    };
    let element_name = |token: &str| {
        reserved_elements
            .iter()
            .map(String::as_str)
            .find(|name| name.eq_ignore_ascii_case(token))
    };
    for node in nodes {
        if let Some(identifier) = node_name(node.as_ref()) {
            return Err(Error::ReservedIdentifier {
                identifier: identifier.to_owned(),
                line: format!("analog node {}", node.as_ref()),
            });
        }
    }

    // The expansion left one card a line after the title's.
    let cards: Vec<&str> = expanded.lines().skip(1).collect();

    let names: Vec<String> = cards.iter().map(|line| deck_names(line)).collect();
    let models: BTreeSet<String> = names
        .iter()
        .filter_map(|line| {
            let mut fields = line.split_whitespace();
            if !fields.next()?.eq_ignore_ascii_case(".model") {
                return None;
            }
            fields.next().map(str::to_ascii_lowercase)
        })
        .collect();
    let mut depth = 0usize;
    // The loader replaces the title. A blank first line still reserves it.
    let mut deck = String::from("\n");
    for (line, card) in cards.into_iter().zip(names) {
        let keyword = card.split_whitespace().next().unwrap_or("");
        let lower = keyword.to_ascii_lowercase();
        let identifier = match lower.as_str() {
            ".subckt" => {
                depth += 1;
                None
            }
            ".ends" => {
                depth = depth.saturating_sub(1);
                None
            }
            ".global" => card
                .split(|c: char| c.is_whitespace() || c == ',')
                .skip(1)
                .find_map(node_name),
            _ if depth > 0 => None,
            _ => {
                let fields: Vec<&str> = card
                    .split(|c: char| c.is_whitespace() || "(),[]".contains(c))
                    .filter(|field| !field.is_empty())
                    .collect();
                reserved_on_card(&fields, &models, node_name, element_name)
                    .or_else(|| reserved_reference(&card, node_name, element_name))
            }
        };
        if let Some(identifier) = identifier {
            return Err(Error::ReservedIdentifier {
                identifier: identifier.to_owned(),
                line: line.to_owned(),
            });
        }
        deck.push_str(line);
        deck.push('\n');
    }
    Ok(deck)
}

/// Inspect the names seen after shell quoting and escapes are removed.
/// Keep the original card for the child, including any quoted expressions.
fn deck_names(card: &str) -> String {
    let mut names = String::with_capacity(card.len());
    let mut chars = card.chars();
    while let Some(c) = chars.next() {
        match c {
            '\\' => names.extend(chars.next()),
            '\'' | '"' => {}
            _ => names.push(c),
        }
    }
    names
}

/// Check declaration names and positional terminals. Parameter and model
/// names can use the same spelling as an element or node.
fn reserved_on_card<'a>(
    fields: &[&str],
    models: &BTreeSet<String>,
    node_name: impl Fn(&str) -> Option<&'a str>,
    element_name: impl Fn(&str) -> Option<&'a str>,
) -> Option<&'a str> {
    let (element, args) = fields.split_first()?;
    if let Some(name) = element_name(element) {
        return Some(name);
    }
    let kind = element.as_bytes().first()?.to_ascii_lowercase();
    let terminals = match kind {
        b'f' | b'h' | b'w' => {
            let (start, count) = controlled_source_inputs(args);
            if let Some(name) = args
                .iter()
                .skip(start)
                .take(count)
                .find_map(|arg| element_name(arg))
            {
                return Some(name);
            }
            2
        }
        b'e' | b'g' => {
            let control = args.get(2).copied().unwrap_or("");
            if control.contains('=')
                || ["value", "table", "laplace", "vol", "cur"]
                    .iter()
                    .any(|keyword| control.eq_ignore_ascii_case(keyword))
            {
                2
            } else {
                // Each controlling voltage contributes a terminal pair.
                let (start, count) = controlled_source_inputs(args);
                start.saturating_add(count.saturating_mul(2))
            }
        }
        b'r' | b'c' | b'l' | b'v' | b'i' | b'b' => 2,
        b't' | b'o' | b's' => 4,
        b'u' => 3,
        // The model follows the terminals. For devices with optional
        // terminals, locate it after the required terminals.
        b'd' | b'j' | b'z' | b'q' | b'm' | b'p' | b'y' => {
            let required = match kind {
                b'd' => 2,
                b'j' | b'z' | b'q' => 3,
                b'm' => 4,
                _ => 0,
            };
            args.iter()
                .rposition(|arg| models.contains(&arg.to_ascii_lowercase()))
                .filter(|index| *index >= required)
                .unwrap_or(required)
        }
        // A subcircuit instance or code model ends its terminal list with
        // the subcircuit or model name, before any named parameters.
        b'x' | b'a' => args
            .iter()
            .enumerate()
            .position(|(i, arg)| {
                arg.contains('=')
                    || arg.eq_ignore_ascii_case("params:")
                    || args.get(i + 1).is_some_and(|next| next.starts_with('='))
            })
            .unwrap_or(args.len())
            .saturating_sub(1),
        b'.' if element.eq_ignore_ascii_case(".connect") => args.len(),
        _ => 0,
    };
    // POLY's dimension and keyword are part of the control declaration,
    // while code model terminals can have a leading inversion marker.
    args.iter()
        .take(terminals)
        .find_map(|arg| node_name(arg.trim_start_matches('~')))
}

/// Position and number of controlling inputs, including the POLY form.
fn controlled_source_inputs(args: &[&str]) -> (usize, usize) {
    if args
        .get(2)
        .is_some_and(|arg| arg.eq_ignore_ascii_case("poly"))
    {
        (4, args.get(3).and_then(|n| n.parse().ok()).unwrap_or(0))
    } else {
        (2, 1)
    }
}

/// Voltage expressions refer to nodes, while current expressions and
/// device parameter lookups refer to elements.
fn reserved_reference<'a>(
    line: &str,
    node_name: impl Fn(&str) -> Option<&'a str>,
    element_name: impl Fn(&str) -> Option<&'a str>,
) -> Option<&'a str> {
    let separator = |c: char| !c.is_ascii_alphanumeric() && !"_.#".contains(c);
    for (index, marker) in line.match_indices(['@', '(']) {
        let tail = &line[index + 1..];
        let name = if marker == "@" {
            element_name(tail.split(separator).next().unwrap_or(""))
        } else {
            let function = line[..index].trim_end().rsplit(separator).next()?;
            let Some((args, _)) = tail.split_once(')') else {
                continue;
            };
            let mut args = args.split(|c: char| c.is_whitespace() || c == ',');
            if function.eq_ignore_ascii_case("v") {
                args.find_map(&node_name)
            } else if function.eq_ignore_ascii_case("i") {
                args.find_map(&element_name)
            } else {
                None
            }
        };
        if name.is_some() {
            return name;
        }
    }
    None
}

/// The first corner after tick zero of each independent `PWL` or `PULSE`
/// source in the child's `listing expand`, in femtoseconds, ascending and
/// distinct. `tstep_fs` and `tstop_fs` are the analysis line's, which a
/// `PULSE` takes for the ramps and the durations it leaves out or zero.
fn first_corners(listing: &[String], tstep_fs: u64, tstop_fs: u64) -> Vec<f64> {
    let mut corners: Vec<f64> = listing
        .iter()
        .filter_map(|line| {
            // `     5 : v1 a 0 pulse(...)`
            let (number, card) = line.split_once(" : ")?;
            number.trim().parse::<u64>().ok()?;
            first_corner(card, tstep_fs as f64, tstop_fs as f64)
        })
        .collect();
    corners.sort_by(f64::total_cmp);
    corners.dedup();
    corners
}

/// The first corner after tick zero of the source on `card`, if it is a `v`
/// or `i` element with a `PWL` or `PULSE` function.
fn first_corner(card: &str, tstep_fs: f64, tstop_fs: f64) -> Option<f64> {
    let fields: Vec<String> = card
        .split(|c: char| c.is_whitespace() || "(),=".contains(c))
        .filter(|field| !field.is_empty())
        .map(str::to_ascii_lowercase)
        .collect();
    if !fields.first()?.starts_with(['v', 'i']) {
        return None;
    }
    // Past the name and the two nodes, which may be spelled like a function.
    let mut waveform = fields.get(3..)?.iter();
    let function = waveform.find(|field| matches!(field.as_str(), "pwl" | "pulse"))?;
    let arguments = waveform.as_slice();
    let values: Vec<f64> = arguments
        .iter()
        .map_while(|field| femtoseconds(field))
        .collect();
    if function == "pwl" {
        // Time and value pairs, all shifted by `td`.
        let delay = arguments
            .windows(2)
            .find(|pair| pair[0] == "td")
            .and_then(|pair| femtoseconds(&pair[1]))
            .unwrap_or(0.0);
        let (pairs, _) = values.as_chunks::<2>();
        return pairs.iter().map(|[at, _]| at + delay).find(|&at| at > 0.0);
    }
    // `v1 v2 td tr tf pw per np`
    let given = |index: usize, default: f64| {
        values
            .get(index)
            .copied()
            .filter(|&value| value > 0.0)
            .unwrap_or(default)
    };
    let delay = values.get(2).copied().unwrap_or(0.0);
    let (rise, fall) = (given(3, tstep_fs), given(4, tstep_fs));
    let (width, period) = (given(5, tstop_fs), given(6, tstop_fs));
    // If the pulse began before zero, locate the period containing zero.
    // A finite pulse train may already have ended. Its optional eighth
    // argument is a cycle count, so undo the time scaling on that field.
    let cycle_start = if delay < 0.0 {
        let cycles = values.get(7).copied().unwrap_or(0.0) / FS_PER_SECOND;
        if cycles > 0.0 && -delay >= cycles * period {
            return None;
        }
        delay % period
    } else {
        delay
    };
    [0.0, rise, rise + width, rise + width + fall, period]
        .into_iter()
        .map(|offset| cycle_start + offset)
        .find(|&at| at > 0.0)
}

/// A SPICE number of seconds, such as `1.5ns` or `2.3e-10`, in femtoseconds.
/// Scaled from the suffix straight to femtoseconds, so that a whole number
/// of them stays whole.
fn femtoseconds(text: &str) -> Option<f64> {
    let (number, suffix) = (1..=text.len())
        .rev()
        .filter(|&end| text.is_char_boundary(end))
        .find_map(|end| Some((text[..end].parse::<f64>().ok()?, &text[end..])))?;
    let scale = match suffix.as_bytes().first() {
        _ if suffix.starts_with("meg") => 1e21,
        _ if suffix.starts_with("mil") => 25.4e9,
        Some(b't') => 1e27,
        Some(b'g') => 1e24,
        Some(b'k') => 1e18,
        Some(b'm') => 1e12,
        Some(b'u') => 1e9,
        Some(b'n') => 1e6,
        Some(b'p') => 1e3,
        Some(b'f') => 1.0,
        Some(b'a') => 1e-3,
        _ => 1e15,
    };
    Some(number * scale).filter(|value| value.is_finite())
}

fn seconds(tick_fs: u64) -> f64 {
    tick_fs as f64 / FS_PER_SECOND
}

fn nonempty(text: String) -> Option<String> {
    (!text.trim().is_empty()).then_some(text)
}

/// The error for a child that stopped, from its output: the solver's own
/// failures are told apart from anything else.
fn classify(diagnosis: String) -> Error {
    let lower = diagnosis.to_ascii_lowercase();
    if SOLVER_FAILURES.iter().any(|needle| lower.contains(needle)) {
        Error::Convergence { diagnosis }
    } else {
        Error::Simulator { diagnosis }
    }
}

/// Parse the lines of `print time[i] v(a)[i] ...`: a `name[i] = value` line
/// per column. `None` when there is no time line: the child has no point.
fn parse_point(lines: &[String], columns: &[String], index: usize) -> Result<Option<Point>, Error> {
    let subscript = format!("[{index}] = ");
    let value = |name: &str| -> Result<Option<f64>, Error> {
        let found = lines
            .iter()
            .filter_map(|line| line.strip_prefix(name))
            .find_map(|rest| rest.strip_prefix(subscript.as_str()));
        match found {
            None => Ok(None),
            Some(value) => value
                .trim()
                .parse::<f64>()
                .map(Some)
                .map_err(|_| Error::Protocol {
                    message: format!("a printed value reads `{value}`"),
                }),
        }
    };
    let Some(time_s) = value("time")? else {
        return Ok(None);
    };
    let time_fs = time_s * FS_PER_SECOND;
    if !time_fs.is_finite() || time_s < 0.0 || time_fs >= u64::MAX as f64 {
        return Err(Error::Protocol {
            message: format!("the child's time reads `{time_s}` s"),
        });
    }
    let mut volts = Vec::with_capacity(columns.len());
    for column in columns {
        if column == "0" {
            // SPICE ground has no solution vector.
            volts.push(0.0);
            continue;
        }
        match value(&format!("v({column})"))? {
            Some(volts_at_node) if volts_at_node.is_finite() => volts.push(volts_at_node),
            Some(volts_at_node) => {
                return Err(Error::Protocol {
                    message: format!("v({column}) reads `{volts_at_node}` V"),
                })
            }
            None => {
                return Err(Error::UnknownNode {
                    node: column.clone(),
                    context: String::new(),
                })
            }
        }
    }
    Ok(Some(Point { time_fs, volts }))
}

impl Drop for NgspiceEngine {
    fn drop(&mut self) {
        let _ = self.close(Duration::from_secs(2));
    }
}

impl AnalogProbe for NgspiceEngine {
    fn variables(&self) -> Vec<(String, Quantity)> {
        self.columns
            .iter()
            .map(|column| (format!("v({column})"), Quantity::Voltage))
            .collect()
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for sample in self.fresh.drain(..) {
            emit(sample.tick_fs, &sample.volts);
        }
    }
}

impl NgspiceEngine {
    /// [`AnalogEngine::initialize`] with its failure typed.
    pub fn try_initialize(&mut self, outputs: &[Logic]) -> Result<(), Error> {
        if let Some(node) = self.missing_node.clone() {
            return Err(Error::UnknownNode {
                context: "no device in the supplied circuit connects to this node".to_owned(),
                node,
            });
        }
        let alters = self.drive.initialize(outputs)?;
        let since = self.stderr_cursor();
        self.exchange(&format!(
            "{}destroy all\ndelete all\nstop after 1\nrun\n",
            self.alter(&alters)
        ))?;
        let point = match self.read_point(0)? {
            Some(point) => point,
            None => return Err(self.solver_stopped()),
        };
        self.verify_drive(&alters, since)?;
        if !point.is_at(0) {
            return Err(Error::Protocol {
                message: format!(
                    "the initial point lies at {} fs, not at tick zero",
                    point.time_fs
                ),
            });
        }
        // Invalid rails are reported before the boundary sees them.
        self.check_driver_rails(&point)?;
        let views = (0..self.comparators.len())
            .map(|index| self.view(index, &point))
            .collect::<Result<Vec<_>, _>>()?;
        let levels = self.drive.levels(&point.volts, &self.comparators)?;
        for (index, (comparator, (state, volts))) in
            self.comparators.iter_mut().zip(views).enumerate()
        {
            let level = levels.as_ref().map(|levels| levels[index]);
            match level {
                Some(level) if comparator.shown.is_none() => comparator.level = level,
                _ => {
                    comparator.shown = level.filter(|_| comparator.shown.is_some());
                    comparator.level = state.region(volts);
                }
            }
        }
        self.now_fs = 0;
        self.volts.clone_from(&point.volts);
        self.history = vec![Landing {
            tick_fs: 0,
            batches: vec![alters],
            corners: true,
        }];
        self.fresh.push(Sample {
            tick_fs: 0,
            volts: point.volts,
        });
        Ok(())
    }

    /// [`AnalogEngine::advance`] with its failure typed.
    pub fn try_advance(&mut self, from_fs: u64, until_fs: u64) -> Result<AnalogStep, Error> {
        if self.history.is_empty() {
            return Err(Error::Uninitialized);
        }
        if from_fs != self.now_fs {
            return Err(Error::NotAtTick {
                now_fs: self.now_fs,
                at_fs: from_fs,
            });
        }
        if until_fs > self.options.stop_fs {
            return Err(Error::BeyondStop {
                until_fs,
                stop_fs: self.options.stop_fs,
            });
        }
        if until_fs > MAX_TICK_FS {
            return Err(Error::TimingPrecision { at_fs: until_fs });
        }
        // A receiver's timer or a ramp's end ends the interval, however late
        // the horizon.
        let until_fs = self
            .next_wakeup_fs()
            .map_or(until_fs, |wakeup_fs| until_fs.min(wakeup_fs));
        if until_fs.saturating_sub(from_fs) < self.min_interval_fs {
            return Err(Error::IntervalTooShort {
                from_fs,
                until_fs,
                min_interval_fs: self.min_interval_fs,
            });
        }
        self.propose(from_fs, until_fs)
    }

    /// [`AnalogEngine::apply_outputs`] with its failure typed.
    pub fn try_apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> Result<(), Error> {
        if self.history.is_empty() {
            return Err(Error::Uninitialized);
        }
        if at_fs != self.now_fs {
            return Err(Error::NotAtTick {
                now_fs: self.now_fs,
                at_fs,
            });
        }
        let alters = self.drive.apply(at_fs, outputs)?;
        if alters.is_empty() {
            return Ok(());
        }
        let since = self.stderr_cursor();
        self.exchange(&self.alter(&alters))?;
        self.verify_drive(&alters, since)?;
        self.history
            .last_mut()
            .expect("the history holds the initial state")
            .batches
            .push(alters);
        Ok(())
    }
}

impl Coupling {
    /// The changes the first stamps of `outputs` ask for, as
    /// [`L2eDriver::initialize`](crate::connect::l2e::L2eDriver::initialize)
    /// applies them on the manifest path.
    fn initialize(&mut self, outputs: &[Logic]) -> Result<Vec<Alter>, Error> {
        match self {
            Self::Code(drive) => drive.stamp(outputs).map(|volts| {
                drive.stamped = Some(volts);
                vec![Alter {
                    driver: 0,
                    setting: Setting::Voltage(volts),
                }]
            }),
            Self::Bits(drive) => {
                drive.check_faults(outputs)?;
                drive
                    .boundary
                    .initialize_drivers(outputs)
                    .map_err(BitsDrive::refused)?;
                let stamps = drive.boundary.level_stamps(0).map_err(BitsDrive::refused)?;
                drive.changes(&stamps, 0, true)
            }
        }
    }

    /// The changes the drivers take for `outputs` at `at_fs`, those whose
    /// stamp moves: none when every stamp is the one applied.
    fn apply(&mut self, at_fs: u64, outputs: &[Logic]) -> Result<Vec<Alter>, Error> {
        match self {
            Self::Code(drive) => {
                let volts = drive.stamp(outputs)?;
                if drive.stamped == Some(volts) {
                    return Ok(Vec::new());
                }
                drive.stamped = Some(volts);
                Ok(vec![Alter {
                    driver: 0,
                    setting: Setting::Voltage(volts),
                }])
            }
            Self::Bits(drive) => {
                drive.check_faults(outputs)?;
                drive
                    .boundary
                    .drive_outputs(at_fs, outputs)
                    .map_err(BitsDrive::refused)?;
                let stamps = drive
                    .boundary
                    .level_stamps(at_fs)
                    .map_err(BitsDrive::refused)?;
                // The requested breakpoints are not used: ramp ends are
                // taken from the drivers, so an interrupted ramp's is
                // dropped.
                drive.changes(&stamps, at_fs, false)
            }
        }
    }

    /// The levels of the inputs at the solved point of tick zero, in
    /// input-vector order, as
    /// [`Boundary::initialize_inputs`](crate::boundary::Boundary::initialize_inputs)
    /// reads them; `None` on the code path, where the comparators read
    /// their own regions. A domain with supply-relative `comparators` takes
    /// its rails from the point.
    fn levels(
        &mut self,
        volts: &[f64],
        comparators: &[ComparatorState],
    ) -> Result<Option<Vec<Logic>>, Error> {
        match self {
            Self::Code(_) => Ok(None),
            Self::Bits(drive) => {
                let mut supplies = drive.supplies.clone();
                for (signal, comparator) in drive.boundary.inputs().iter().zip(comparators) {
                    if let Some(relative) = comparator.relative {
                        supplies[signal.supply_domain] = Supply {
                            v_dd: volts[relative.vdd],
                            v_ss: volts[relative.vss],
                        };
                    }
                }
                drive
                    .boundary
                    .initialize_inputs(&volts[..drive.node_count], &supplies)
                    .map(Some)
                    .map_err(BitsDrive::refused)
            }
        }
    }
}

impl CodeDrive {
    /// The voltage the drive takes for `outputs`: `volts_per_count` times
    /// the code they spell, most significant bit first, or
    /// `unknown_voltage` while any of them is `x` or `z`. A code the voltage
    /// cannot hold exactly is refused ([`Error::UnsupportedCode`]).
    fn stamp(&self, outputs: &[Logic]) -> Result<f64, Error> {
        if outputs
            .iter()
            .any(|level| matches!(level, Logic::X | Logic::Z))
        {
            return Ok(self.unknown_voltage);
        }
        let bits = outputs
            .iter()
            .position(|&level| level == Logic::One)
            .map_or(0, |first| outputs.len() - first);
        if bits > f64::MANTISSA_DIGITS as usize {
            return Err(Error::UnsupportedCode { bits });
        }
        let code = outputs.iter().fold(0u64, |code, &level| {
            2 * code + u64::from(level == Logic::One)
        });
        let volts = self.volts_per_count * code as f64;
        match volts.is_finite() {
            true => Ok(volts),
            false => Err(Error::UnsupportedCode { bits }),
        }
    }
}

impl BitsDrive {
    /// A zero-ampere source with both terminals on the same node exposes
    /// ngspice's node number without adding a branch equation or a load.
    fn node_checks(&self, netlist: &str, columns: &[String]) -> Vec<(String, String)> {
        let pins = self.boundary.outputs().iter().map(|signal| signal.node);
        let rails = self
            .pins
            .iter()
            .filter_map(|pin| pin.rails)
            .flat_map(|r| [r.vdd, r.vss]);
        let nodes: BTreeSet<_> = pins
            .chain(rails)
            .map(|column| columns[column].as_str())
            .filter(|node| *node != "0")
            .collect();
        if nodes.is_empty() {
            return Vec::new();
        }
        // Pick unused top-level current source names. Both device declarations
        // and references in the expanded user deck keep their meaning.
        let mut occupied = BTreeSet::new();
        for line in netlist.lines() {
            let mut names = deck_names(line);
            names.make_ascii_lowercase();
            occupied.extend(
                names
                    .split(|c: char| !c.is_ascii_alphanumeric())
                    .filter(|name| name.starts_with("icbprobe"))
                    .map(str::to_owned),
            );
        }
        let sources = (0usize..)
            .map(|i| format!("icbprobe{i}"))
            .filter(|name| !occupied.contains(name));
        sources.zip(nodes.into_iter().map(str::to_owned)).collect()
    }

    /// Sample the receiver of input `input` at `at_fs` with `v_in` and
    /// `supply`, and return the level it shows.
    fn sample(
        &mut self,
        input: usize,
        at_fs: u64,
        v_in: f64,
        supply: Supply,
    ) -> Result<Logic, Error> {
        self.boundary
            .sample_input(input, at_fs, v_in, supply)
            .map_err(Self::refused)
    }

    /// Report remaining boundary errors, such as a caller passing an
    /// output vector of the wrong width. `check_faults` reports a driver's
    /// `x` under the fault policy with its binding before this point.
    fn refused(error: crate::boundary::Error) -> Error {
        Error::Protocol {
            message: format!("the boundary refused the operation: {error}"),
        }
    }

    /// The first output driven `x` under the fault policy, as the typed
    /// fault naming its binding.
    fn check_faults(&self, outputs: &[Logic]) -> Result<(), Error> {
        self.pins
            .iter()
            .zip(self.boundary.outputs())
            .zip(outputs)
            .find_map(|((pin, signal), &level)| {
                pin.fault_binding
                    .filter(|_| level == Logic::X)
                    .map(|binding| Error::UnknownLogic {
                        binding,
                        port: signal.port.clone(),
                    })
            })
            .map_or(Ok(()), Err)
    }

    /// The changes the drivers ask for at `at_fs`, whose stamps there are
    /// `stamps`, next to the ones applied: every driver at `all`, as at tick
    /// zero, and otherwise a driver without ramps whose voltage or
    /// resistance moves and a driver with ramps whose target or ramp end
    /// does. A ramp that has just started still has its starting stamp, so
    /// the stamp alone would not show it.
    fn changes(&mut self, stamps: &Stamps, at_fs: u64, all: bool) -> Result<Vec<Alter>, Error> {
        let mut alters = Vec::new();
        let outputs = self.boundary.outputs();
        for (driver, (signal, pin)) in outputs.iter().zip(&mut self.pins).enumerate() {
            let stamp = stamps
                .on(signal.node)
                .get(pin.stamp_index)
                .expect("the boundary gives every driver its stamp");
            let mut alter = |setting| alters.push(Alter { driver, setting });
            match &mut pin.source {
                PinSource::Step(applied) => {
                    let new = (stamp.voltage, stamp.conductance.recip());
                    if all || *applied != Some(new) {
                        *applied = Some(new);
                        alter(Setting::Voltage(new.0));
                        alter(Setting::Resistance(new.1));
                    }
                }
                PinSource::Ramp(applied) => {
                    let (target, end_fs) = self.boundary.ramp(driver).map_err(Self::refused)?;
                    let same =
                        applied.is_some_and(|ramp| ramp.target == target && ramp.end_fs == end_fs);
                    if same && !all {
                        continue;
                    }
                    let ramping = !all && end_fs > at_fs;
                    // The stamp at the start: a step is at its target.
                    let from = if ramping { *stamp } else { target };
                    // `s` carries on from where it stands.
                    let s = match *applied {
                        Some(ramp) if !all => ramp.s_at(at_fs),
                        _ => target.voltage,
                    };
                    let offset = from.voltage - s;
                    let s_end = if ramping { target.voltage - offset } else { s };
                    *applied = Some(Ramp {
                        target,
                        start_fs: at_fs,
                        end_fs,
                        s: (s, s_end),
                    });
                    let (start_s, end_s) = match ramping {
                        true => (seconds(at_fs), seconds(end_fs)),
                        false => (0.0, 1.0),
                    };
                    for (control, (first, last)) in [
                        (s, s_end),
                        (from.conductance, target.conductance),
                        (from.conductance * offset, target.conductance * offset),
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        alter(Setting::Control(control, [start_s, first, end_s, last]));
                    }
                }
            }
        }
        Ok(alters)
    }
}

impl AnalogEngine for NgspiceEngine {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.try_initialize(outputs)
            .map_err(|error| self.record_failure(error))
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        self.try_advance(from_fs, until_fs)
            .map_err(|error| self.record_failure(error))
    }

    fn add_breakpoint(&mut self, _at_fs: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        self.try_apply_outputs(at_fs, outputs)
            .map_err(|error| self.record_failure(error))
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.comparators
            .iter()
            .map(ComparatorState::output)
            .collect()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        match &self.drive {
            Coupling::Code(_) => None,
            // Only receivers with timers are ever sampled past tick zero,
            // and no other arms one. A ramp ahead ends on a time point too.
            Coupling::Bits(drive) => drive
                .pins
                .iter()
                .map(Pin::ramp_end_fs)
                .filter(|&end_fs| end_fs > self.now_fs)
                .chain(drive.boundary.next_wakeup_fs())
                .min(),
        }
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the conservative engine never offers a checkpoint");
    }
}

#[cfg(test)]
mod tests {
    use super::{command_words, first_corners, push_card, strip_prompts, MAX_CARD_WORDS};
    #[cfg(unix)]
    use super::{Drive, Error, NgspiceEngine, Options, StderrTail};
    #[cfg(unix)]
    use std::cell::Cell;
    #[cfg(unix)]
    use std::io::Write;
    #[cfg(unix)]
    use std::os::unix::net::UnixStream;
    #[cfg(unix)]
    use std::sync::mpsc::{channel, Receiver, Sender};
    #[cfg(unix)]
    use std::time::Duration;

    #[cfg(unix)]
    #[derive(Clone, Copy, PartialEq)]
    pub(super) enum CapturePoint {
        /// Before the reader thread has read anything.
        Before,
        /// Once it has captured a line.
        After,
    }

    #[cfg(unix)]
    pub(super) struct StderrPause {
        point: CapturePoint,
        reached: Sender<()>,
        resume: Receiver<()>,
    }

    #[cfg(unix)]
    thread_local! {
        pub(super) static STDERR_PAUSE: Cell<Option<(StderrPause, Receiver<()>)>> = const { Cell::new(None) };
    }

    /// Hold the reader thread at `point` until the test drops its sender,
    /// signalling that load can start.
    #[cfg(unix)]
    pub(super) fn pause_stderr(pause: &mut Option<StderrPause>, point: CapturePoint) {
        if pause.as_ref().is_some_and(|pause| pause.point == point) {
            let pause = pause.take().unwrap();
            pause.reached.send(()).expect("waiting for stderr pause");
            let _ = pause.resume.recv_timeout(Duration::from_secs(30));
        }
    }

    /// The context of a timeout against a mute child, the reader thread
    /// held at `point` for the whole of the spawn.
    #[cfg(unix)]
    fn mute_timeout(point: CapturePoint, timeout: Duration) -> String {
        let (reached, paused) = channel();
        let (resume, wait) = channel();
        STDERR_PAUSE.set(Some((
            StderrPause {
                point,
                reached,
                resume: wait,
            },
            paused,
        )));
        let error = NgspiceEngine::spawn(
            concat!(env!("CARGO_MANIFEST_DIR"), "/tests/ngspice/mute-ngspice.sh"),
            "Title",
            Drive {
                source: "Vdrive".to_owned(),
                volts_per_count: 1.0,
                unknown_voltage: 0.5,
            },
            vec![],
            &[],
            Options {
                max_step_fs: 10,
                stop_fs: 1_000,
                timeout,
            },
        )
        .unwrap_err();
        resume.send(()).expect("the reader is still held");
        match error {
            Error::Timeout { context, .. } => context,
            other => panic!("{other}"),
        }
    }

    #[cfg(unix)]
    #[test]
    fn a_timeout_carries_startup_stderr_read_before_the_exchange() {
        let context = mute_timeout(CapturePoint::After, Duration::ZERO);
        assert!(context.ends_with("stderr:\ntrouble"), "{context}");
    }

    #[cfg(unix)]
    #[test]
    fn a_timeout_carries_stderr_its_reader_never_reached() {
        // The timeout gives the child the time to write; its reader thread
        // stays held past it.
        let context = mute_timeout(CapturePoint::Before, Duration::from_secs(2));
        assert!(context.ends_with("stderr:\ntrouble"), "{context}");
    }

    #[cfg(unix)]
    #[test]
    fn a_drain_does_not_wait_for_a_stream_held_open() {
        let (ours, mut theirs) = UnixStream::pair().unwrap();
        ours.set_nonblocking(true).unwrap();
        let mut tail = StderrTail {
            stream: Some(ours),
            ..StderrTail::default()
        };
        theirs.write_all(b"one\ntw").unwrap();
        assert!(tail.drain());
        assert_eq!(tail.last(2), "one");
        assert!(!tail.drain());
        theirs.write_all(b"o\n").unwrap();
        drop(theirs);
        assert!(tail.drain());
        assert_eq!(tail.last(2), "one\ntwo");
        assert!(tail.stream.is_none());
    }

    fn commands(card: &str) -> Vec<String> {
        let mut batch = String::new();
        push_card(&mut batch, card);
        batch.lines().map(str::to_owned).collect()
    }

    #[test]
    fn a_short_card_is_sent_as_written() {
        let card = "r1  a b 1k ; two  blanks";
        assert_eq!(commands(card), [format!("circbyline {card}")]);
    }

    #[test]
    fn a_long_card_is_divided_at_blanks_outside_quotes() {
        for word in ["a=1", "x='1 + 2'", "{1 + 2}", "a,b", "a<b"] {
            let card = [word; 2 * MAX_CARD_WORDS].join(" ");
            let sent = commands(&format!("{card} $ not sent"));
            assert!(sent.len() > 1, "{word}");
            let mut joined = Vec::new();
            for (index, line) in sent.iter().enumerate() {
                let prefix = if index == 0 {
                    "circbyline "
                } else {
                    "circbyline + "
                };
                let body = line.strip_prefix(prefix).unwrap();
                let words: usize = body.split_whitespace().map(command_words).sum();
                // A quoted stretch is one word to the child, not three.
                if !word.contains('\'') {
                    assert!(words <= MAX_CARD_WORDS, "{word}: {words}");
                }
                assert_eq!(body.matches('\'').count() % 2, 0, "{word}");
                joined.push(body);
            }
            assert_eq!(joined.join(" "), card, "{word}");
        }
    }

    #[test]
    fn each_source_gives_its_first_corner_after_tick_zero() {
        let corners = |card: &str| first_corners(&[format!("     5 : {card}")], 100_000, 2_000_000);
        for (card, expected) in [
            ("v1 a 0 pwl(0 0 230p 0 630p 1)", vec![230_000.0]),
            ("v.x1.v1 a 0 dc 0 pwl ( 1.5ns 0 2ns 1 )", vec![1_500_000.0]),
            ("i1 a 0 pwl(0,0 2.3e-10 0) r=0 td=5p", vec![5_000.0]),
            ("v1 a 0 pwl 0 0 1u 1", vec![1e9]),
            (
                "v1 pulse 0 pulse(0 1 230p 1p 1p 100p 400p)",
                vec![230_000.0],
            ),
            ("v1 a 0 pulse(0 1 0 1p)", vec![1_000.0]),
            ("v1 a 0 pulse(0 1)", vec![100_000.0]),
            ("v1 a 0 pulse(0 1 -30p 1p 1p 100p 400p)", vec![71_000.0]),
            ("v1 a td pwl(0 0 1p 3) td=230p", vec![230_000.0]),
            ("v1 a 0 pulse(0 3 -530p 1p 1p 99p 500p)", vec![70_000.0]),
            ("v1 a 0 pulse(0 3 -1n 1p 1p 99p 500p)", vec![1_000.0]),
            ("v1 a 0 pulse(0 3 -530p 1p 1p 99p 500p 1)", vec![]),
            ("v1 a 0 pulse(0 3 730p 1p 1p 99p 500p)", vec![730_000.0]),
            ("v1 a 0 dc 1", vec![]),
            ("v1 a 0 sin(0 1 1g)", vec![]),
            ("b1 a 0 v=pwl(time, 0, 0, 1n, 1)", vec![]),
            ("r1 pwl 0 1k", vec![]),
        ] {
            assert_eq!(corners(card), expected, "{card}");
        }
    }

    #[test]
    fn prompts_are_stripped_from_an_answer_and_not_from_its_echo() {
        assert_eq!(strip_prompts("@@3"), "@@3");
        assert_eq!(strip_prompts("ngspice 84 -> @@3"), "@@3");
        assert_eq!(strip_prompts("ngspice 1 -> ngspice 2 -> @@3"), "@@3");
        assert_eq!(strip_prompts("ngspice 84 -> echo @@3"), "echo @@3");
        assert_eq!(strip_prompts("ngspice-47 done"), "ngspice-47 done");
    }
}
