//! Deterministic mixed-signal synchronization coordinator. All times are
//! integer femtoseconds.
//!
//! A [`DigitalEngine`] is an event-driven kernel that runs to a tick; an
//! [`AnalogEngine`] is a continuous-time kernel that integrates over an
//! interval and watches comparators. The [`Coordinator`] drives both as
//! [section 4 of the co-simulation
//! contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#4-the-coupling-model)
//! orders: the analog integration is the master clock, the digital engine is
//! advanced only at ticks the analog engine has committed, and an analog
//! event at a comparator crossing becomes a digital event on the precision
//! grid.
//!
//! - **Horizon.** From the committed tick, the coordinator proposes the
//!   interval ending at the earliest of the next digital event, the analog
//!   engine's next wakeup, the earliest registered breakpoint, the delivery
//!   tick of a queued input change and the requested stop tick.
//! - **Interruption.** A landing at which comparators reach their thresholds,
//!   continuously or across a jump, interrupts the proposal: the landing
//!   tick becomes the committed tick, ahead of any later digital event.
//! - **Precision grid.** [`Options::precision_fs`] is the digital precision
//!   P: every digital event lies on its grid, and the coordinator runs the
//!   digital engine at grid ticks only. A comparator level the analog side
//!   shows at a landing is delivered at the first grid tick at or after it,
//!   so under 1 ps precision a crossing solved at 1.4 ps or at 1.6 ps is seen
//!   by a clock at 2 ps, and one solved at 2.1 ps by the clock at 3 ps. A
//!   change that the settle at a grid tick causes in the analog side is due
//!   at the next grid tick, because the digital engine has already settled
//!   that tick (contract 4.4).
//! - **One batch, then one settle.** At a grid tick the analog engine has
//!   committed at, the coordinator delivers every input whose level differs
//!   from what the digital side was last shown, as one batch, before the
//!   design's own events at that tick. A clock edge there samples the new
//!   levels. The design then settles once, and the settled outputs are
//!   applied to the drivers from that tick. After start-up nothing repeats
//!   an exchange at one tick: a zero-delay feedback loop through the bridge
//!   advances one grid tick per change until the stop tick and reports no
//!   convergence error. The only convergence limit is the initialisation's
//!   (contract 4.6).
//! - **Same-tick pulses.** The batch carries the final level of each input
//!   at the tick. A level that appears and is replaced within one tick is
//!   not delivered, and two inputs that change at one tick are delivered
//!   together. The coordinator therefore reads
//!   [`AnalogEngine::comparator_levels`] at each tick it commits, and once
//!   more if the engine then reports a jump after that tick's settle, and
//!   offers no way to take one level change at a time: under this rule no
//!   receiver needs an intermediate level, so there is no such operation to
//!   call.
//! - **Crossings.** [`AnalogEngine::advance`] reports the complete set of
//!   comparators that reached their thresholds on a landing, not one of
//!   them. Two comparators that cross on one landing at a clock edge are
//!   both in the batch that clock sees. The set names what fired; the levels
//!   themselves come from `comparator_levels`.
//! - **Jumps.** A comparator can also change side at one tick without
//!   passing through the values between. An analog breakpoint of the engine
//!   applies coincident source changes there ([section 4.4 of the co-simulation
//!   contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#44-analog-to-digital-crossings-d5),
//!   "Jumps at breakpoints"), or the digital settle at a tick changes the
//!   drivers there ("Jumps after a digital settle"). [`AnalogEngine::advance`]
//!   reports each in [`AnalogStep::jumps`] with the comparator and the
//!   quantity and threshold on both sides. A jump at an analog breakpoint is
//!   a landing like a crossing: it commits at its tick and is delivered with
//!   the batch of that tick, so a clock there samples it. A jump the settle
//!   at a tick causes is reported at that same tick before the engine takes
//!   a step, and is delivered at the next grid tick. The engine reports at
//!   most one such jump per tick; a second is [`Error::PhaseRepeated`].
//! - **Pending right limit.** When a continuous crossing lands on an analog
//!   breakpoint, the engine lands with its incoming values and reports the
//!   crossing with [`AnalogStep::right_limit_pending`] set. The coordinator
//!   calls `advance` again at the same tick before anything is published or
//!   the digital side settles; that call reports the jump at the breakpoint,
//!   or nothing, and clears the flag. Each phase of a landing is consumed
//!   once, in that order, and a clock at the tick sees the final level. A
//!   completion call that stays pending, or a report that sets the flag
//!   where no completion call can follow, is [`Error::RightLimitPending`];
//!   neither is retried.
//! - **Engines without jumps.** An engine that reports neither leaves
//!   [`AnalogStep::jumps`] empty and [`AnalogStep::right_limit_pending`]
//!   clear, and runs as it did before either existed: every level still
//!   reaches the digital side from `comparator_levels`. It loses the report
//!   of a jump, and the order of the phases where a crossing and a jump
//!   share a landing.
//! - **Timer versus crossing at one tick.** Contract 4.6 processes crossing
//!   records before timers due at the same tick, and a crossing invalidates
//!   a timer whose condition no longer holds. The coordinator lands on that
//!   tick and shows the digital side the levels the analog engine reports
//!   afterwards, so the order is the engine's to keep: a receiver sampled at
//!   the landing applies the sample first, and its timer fires at its
//!   deadline only if the sample still supports it. `E2lReceiver` does so,
//!   so a pulse of exactly `t_glitch` ends before the candidate it armed
//!   is accepted.
//! - **Receiver timers.** A receiver's glitch or grace expiry changes a
//!   comparator level at the tick of its deadline. The analog engine reports
//!   the armed deadline as its next wakeup, so the coordinator commits that
//!   tick, and the change is delivered at the first grid tick at or after
//!   it. Contract section 3 measures receiver durations from grid ticks, so
//!   an engine that keeps them there has its wakeups delivered at once. The
//!   digital feedback a delivered timer causes reaches the digital side one
//!   grid tick later, like every change a settle causes.
//! - **Conservative and speculative engines.** An engine without checkpoints
//!   stops at the first landing. An engine with checkpoints may instead run
//!   to the end of the proposal and report the first landing it passed; the
//!   coordinator restores the checkpoint taken at the interval start,
//!   re-advances to the landing and only then publishes boundary updates.
//! - **Rounding.** A fractional crossing time lands at [`commit_tick`], the
//!   smallest integer tick at or after it, and is delivered from there on
//!   the grid.
//! - **Shared endpoints.** A crossing, a digital event and a breakpoint on
//!   one grid tick are committed once: the batch is applied, the design's
//!   events run, and the settled outputs are applied once.
//! - **Termination.** Under contract sections 4.8 and 5.2, a digital
//!   `$finish` ends the run after the current time step. The final outputs
//!   still reach the analog engine. An analog failure ends the run with
//!   the engine's diagnosis and the last synchronized tick, if any.
//! - **Digital failures.** An engine that cannot settle a tick, because the
//!   process behind it ended, stopped answering or broke its own contract,
//!   reports it through [`DigitalEngine::failure`] after the
//!   [`DigitalEngine::run_until`] call that failed. The coordinator
//!   returns [`Error::DigitalFailure`] before it reads an output or shows
//!   the analog side anything the engine settled, and calls neither engine
//!   again. An engine that never fails needs no change: the method defaults
//!   to none.
//! - **Initialisation.** Before the first advance, the coordinator brings
//!   both engines to one consistent state at tick zero, in the order
//!   [section 4.5 of the co-simulation
//!   contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#45-initialisation-d8)
//!   fixes: the digital side settles tick zero with each input at its
//!   power-on value ([`Coordinator::with_power_on`]) or `x`, every driver
//!   takes the
//!   settled value of its port as a static stamp, the analog engine solves
//!   the initial state and the receivers report their regions, and the last
//!   three steps repeat while a driver's value changes, or until
//!   [`Error::InitialisationLimit`]. An engine that solves an operating
//!   point therefore starts every driver from the value its port settled at
//!   rather than from an off state, and an analog circuit from its
//!   operating point.

use crate::connect::Logic;
use std::collections::BTreeSet;
use std::fmt;
use std::num::{NonZeroU32, NonZeroU64};

/// The tick at which a crossing at fractional femtosecond time `time_fs` is
/// committed: the smallest integer tick at or after it.
///
/// Rounding up keeps the digital side from seeing a crossing before the
/// analog signal has reached it, and keeps a crossing just after an interval
/// start from collapsing onto that start, where it would be delivered twice.
/// A crossing exactly on a tick stays on it. `None` for a non-finite,
/// negative or out-of-range time.
pub fn commit_tick(time_fs: f64) -> Option<u64> {
    let tick = time_fs.ceil();
    (time_fs >= 0.0 && tick.is_finite() && tick < u64::MAX as f64).then_some(tick as u64)
}

/// A comparator that reached its threshold on a landing of an analog engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crossing {
    /// Tick of the landing, already rounded by [`commit_tick`].
    pub tick_fs: u64,
    /// Index of the comparator that crossed.
    pub comparator: usize,
}

/// The watched quantity and the threshold it is compared with on one side
/// of a jump.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WatchSide {
    /// The watched quantity in volts or amperes, as the comparator defines
    /// it.
    pub q: f64,
    /// The threshold on that side, in the same unit.
    pub threshold: f64,
}

/// A comparator that changed side across a jump: a change at one tick that
/// passes through none of the values between, at an analog breakpoint or
/// after a digital settle (contract 4.4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Jump {
    /// Tick of the jump.
    pub tick_fs: u64,
    /// Index of the comparator that changed side.
    pub comparator: usize,
    /// Quantity and threshold just before the jump.
    pub incoming: WatchSide,
    /// Quantity and threshold just after it.
    pub outgoing: WatchSide,
}

/// Where an [`AnalogEngine::advance`] stopped and which phase of the landing
/// it reports.
#[derive(Debug, Clone, PartialEq)]
pub struct AnalogStep {
    /// Tick of the analog solution when `advance` returns.
    pub reached_fs: u64,
    /// Every comparator that reached its threshold on the landing, in index
    /// order and all at one tick, or empty when none did.
    pub crossings: Vec<Crossing>,
    /// Every comparator that changed side across the jump this report
    /// carries, in index order and all at one tick, or empty when it carries
    /// none. A report carries a crossing or a jump, never both: each is one
    /// phase of the landing.
    pub jumps: Vec<Jump>,
    /// Whether the right limit of the landing is still to be taken: the
    /// engine has landed on an analog breakpoint with its incoming values
    /// and reports the continuous crossings there first. The coordinator
    /// calls `advance` again at [`Self::reached_fs`] before anything else,
    /// and that call clears the flag.
    pub right_limit_pending: bool,
}

/// State of the design after settling a time step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigitalStatus {
    /// The design can run again.
    Running,
    /// The design completed its final time step.
    Finished {
        /// Tick of the design's `$finish`.
        tick_fs: u64,
    },
}

/// Why a digital engine could not settle a tick, as far as the coordinator
/// needs to tell the outcomes apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigitalFailureKind {
    /// The process behind the engine ended before it answered.
    Exited,
    /// The engine did not answer within its deadline.
    Timeout,
    /// The engine answered in a way its contract cannot hold: a malformed
    /// reply, an I/O fault, or a change it had promised to show at another
    /// tick.
    Protocol,
}

/// A digital engine's failure to settle a tick.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DigitalFailure {
    /// What kind of failure it is.
    pub kind: DigitalFailureKind,
    /// The tick the engine was settling.
    pub tick_fs: u64,
    /// The engine's diagnosis, verbatim.
    pub diagnosis: String,
}

/// An event-driven digital kernel behind a four-state logic boundary.
///
/// A fresh engine sits at tick 0. Every timestamp is in integer femtoseconds
/// on the precision grid of the coordinator's [`Options`], and the coordinator
/// only calls [`Self::run_until`] with non-decreasing grid ticks. The engine
/// owns two boundary vectors: the outputs it drives onto the analog side,
/// read by [`Self::outputs`], and the inputs the analog side drives onto it,
/// written by [`Self::drive_inputs`].
pub trait DigitalEngine {
    /// Timestamp of the earliest scheduled event, or `None` when none is
    /// scheduled.
    fn next_event_fs(&self) -> Option<u64>;

    /// Run every event with a timestamp at or before `until_fs`, including
    /// events that processing schedules at `until_fs` itself, and leave the
    /// engine at `until_fs`. A batch delivered for `until_fs` by
    /// [`Self::drive_inputs`] is applied before any design event at
    /// `until_fs`, and the engine settles `until_fs` once: an event that
    /// processing schedules at `until_fs` runs in that settle, and anything
    /// scheduled later is left for a later call. On return the next event is
    /// strictly later than `until_fs`; the coordinator reports an engine
    /// that leaves one behind with [`Error::StaleDigitalEvent`], as it does
    /// an event off the precision grid, a tick it never runs the engine to.
    ///
    /// Whenever an output starts a transition, request the ticks at which the
    /// analog solution must place a time point, the edge itself and every
    /// later corner of its waveform, by calling `request_breakpoint`.
    ///
    /// On `$finish`, complete the time step and report its tick. The
    /// coordinator bounds the analog advance by [`Self::next_event_fs`],
    /// so only a finish at `until_fs` can be honoured. An earlier finish
    /// would require rolling back the analog landing.
    fn run_until(&mut self, until_fs: u64, request_breakpoint: impl FnMut(u64)) -> DigitalStatus;

    /// Deliver the logic levels the analog side drives onto the inputs, as
    /// one batch for `at_fs`, a tick of the precision grid. The coordinator
    /// calls it before [`Self::run_until`] reaches `at_fs`, and only when
    /// the vector differs from the last one delivered: each input at its
    /// final level for that tick. The engine applies the whole batch before
    /// any design event at `at_fs`, so a clock edge there samples the new
    /// levels. At initialisation the engine may already be at `at_fs`; the
    /// settle that follows then runs only the work the batch triggers. When a
    /// power-on value is declared ([`Coordinator::with_power_on`]), one batch
    /// for tick zero arrives before the first [`Self::run_until`], so that
    /// the design's first settle sees it.
    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]);

    /// Check the interval up to `until_fs`, a landing off the precision
    /// grid, before the coordinator commits it. Nothing is exchanged there:
    /// no batch is delivered and no output is applied. An engine that learns
    /// what its design does only by running it, and so cannot announce every
    /// change through [`Self::next_event_fs`], runs to `until_fs` here and
    /// reports any output change through [`Self::failure`]. A finish is
    /// reported as from [`Self::run_until`]. An engine whose
    /// [`Self::next_event_fs`] is exact leaves the default, which does
    /// nothing. A wrapper must forward the call.
    fn observe_until(&mut self, _until_fs: u64) -> DigitalStatus {
        DigitalStatus::Running
    }

    /// The logic level driven onto each boundary output at the engine's
    /// current tick.
    fn outputs(&self) -> Vec<Logic>;

    /// The failure that kept the engine from settling the tick of the last
    /// [`Self::run_until`], once it has failed. The coordinator reads it
    /// after every settle and, finding one, ends the run with
    /// [`Error::DigitalFailure`] without reading an output. From then on
    /// the engine is asked nothing. An engine that cannot fail leaves the
    /// default.
    fn failure(&mut self) -> Option<DigitalFailure> {
        None
    }
}

/// An analog operation returns its result or the engine's own diagnosis.
pub type AnalogResult<T> = Result<T, String>;

/// A continuous-time analog kernel behind the same boundary.
///
/// A fresh engine sits at tick 0, and every timestamp is in integer
/// femtoseconds. The engine owns the electrical side of the boundary: it
/// turns the digital outputs into sources through [`Self::apply_outputs`] and
/// exposes its comparators as logic levels through [`Self::comparator_levels`].
pub trait AnalogEngine {
    /// Opaque snapshot of the solution at one tick, produced by
    /// [`Self::checkpoint`].
    type Checkpoint;

    /// Advance the solution from `from_fs`, the tick the engine is at, over
    /// the proposed interval `(from_fs, until_fs]`, and report the first
    /// phase the landing there reaches. Each call reports one phase of a
    /// landing, and the coordinator consumes each phase once, as section
    /// 4.4 of the co-simulation contract orders the three kinds.
    ///
    /// - **A continuous crossing** is reported in [`AnalogStep::crossings`].
    ///   An engine without checkpoints stops at the first landing inside the
    ///   interval at which a comparator reaches its threshold and reports
    ///   it, leaving its solution at the landing tick. An engine that offers
    ///   checkpoints may instead run to `until_fs` and report the first
    ///   landing it passed; the coordinator rewinds it with [`Self::restore`]
    ///   before publishing anything and repeats the advance to the landing,
    ///   which must report the same set. Every entry names the same landing
    ///   tick: the complete set of comparators that reached their thresholds
    ///   there, in index order, so that comparators crossing together are
    ///   delivered together. A comparator already past its threshold at
    ///   `from_fs` is not a new crossing, the landing tick is [`commit_tick`]
    ///   of the refined crossing time, and it lies in `(from_fs, until_fs]`,
    ///   the limit included.
    /// - **A jump** is reported in [`AnalogStep::jumps`]: every comparator
    ///   that changes side at one tick without passing through the values
    ///   between, each with the quantity and threshold on both sides. A
    ///   breakpoint with no side change produces no jump. A jump **at an
    ///   analog breakpoint** lies at a tick of `(from_fs, until_fs]`, where
    ///   the engine lands with its incoming values and takes the right limit
    ///   at the same tick; it is delivered with the batch of that tick. A
    ///   jump **after a settle** lies at `from_fs` itself: the digital side
    ///   has just settled that tick and [`Self::apply_outputs`] changed the
    ///   drivers, and the engine reports the jump at the unchanged committed
    ///   time before taking a step, with `reached_fs == from_fs` however late
    ///   `until_fs` is. It is delivered at the next grid tick, and at most
    ///   one is reported per tick.
    /// - **A pending right limit** is reported by [`AnalogStep::right_limit_pending`]
    ///   on a continuous landing that lies on an analog breakpoint. The
    ///   engine has landed with its incoming values and reports the crossing
    ///   first, so that the watches can be re-armed from the incoming region;
    ///   the coordinator then calls `advance` again with the landing tick as
    ///   both `from_fs` and `until_fs`, and that call reports the jump at the
    ///   breakpoint, or nothing, with the flag clear. A jump never sets the
    ///   flag.
    ///
    /// Afterwards [`Self::comparator_levels`] reports the levels the engine
    /// has reached: on a continuous landing with the right limit pending,
    /// those of the incoming values; otherwise the final levels, on the
    /// right of any jump.
    ///
    /// An engine without jumps reports `crossings` alone, with
    /// [`AnalogStep::jumps`] empty and [`AnalogStep::right_limit_pending`]
    /// clear, and runs as it did before either existed. What it loses is the
    /// report of a jump and the order of the phases where a crossing and a
    /// jump share a landing.
    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep>;

    /// Register a tick at which the analog solution must place a time point
    /// exactly, because a driven output changes there. The coordinator never
    /// proposes an interval ending after the earliest registered breakpoint,
    /// so an [`Self::advance`] that completes lands on it. A registration at
    /// or before the current tick is already satisfied.
    fn add_breakpoint(&mut self, at_fs: u64);

    /// Apply new digital output levels at `at_fs`, the grid tick the engine
    /// is at and the digital side has just settled, starting the driven
    /// transitions there. A comparator level this changes is shown to the
    /// digital side at the next grid tick after `at_fs`, never at `at_fs`:
    /// one the engine shows here at once, and one it reports as a jump after
    /// the settle through the next [`Self::advance`], at `at_fs` itself.
    /// The levels the digital side settles at tick zero arrive through
    /// [`Self::initialize`] instead.
    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()>;

    /// The logic level of each comparator at the engine's current tick, in
    /// index order: what the digital side is shown from the landing's
    /// delivery tick on. The vector is read as a whole, once per tick, so a
    /// level that changes twice between two reads reaches the digital side,
    /// if at all, as its final value. After [`Self::initialize`] these are
    /// the regions at the solved initial point.
    fn comparator_levels(&self) -> Vec<Logic>;

    /// Start the run at tick 0 from a consistent state, in the order
    /// [section 4.5 of the co-simulation
    /// contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#45-initialisation-d8)
    /// fixes: take `outputs`, the levels the digital side settled at, as
    /// every driver's static stamp, without a ramp or a breakpoint; solve
    /// the initial state for those stamps; and evaluate each receiver at
    /// the solved point by its region rule, so that [`Self::comparator_levels`]
    /// reports the regions from tick zero.
    ///
    /// The coordinator calls it once per initial-state solve, and again with
    /// newly settled levels while a solve changes a driver's value. Each
    /// call supersedes the last: a restamped driver holds its new stamp from
    /// tick zero, and a receiver is evaluated again from `x` as its previous
    /// value. Breakpoints the digital side requests while settling tick zero
    /// stay registered, so the end of a ramp that a static stamp makes
    /// needless only costs a point.
    ///
    /// The default forwards to [`Self::apply_outputs`] at tick 0, which is
    /// what an engine without an operating point wants: its drivers start
    /// their transitions at tick zero from the state it was built with, as
    /// every run did before tick zero was initialised, and its receivers
    /// keep whatever levels they hold. An engine that solves an operating
    /// point overrides it, and so does one with drivers that prescribes its
    /// initial conditions: the levels then become static stamps without a
    /// solve.
    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.apply_outputs(0, outputs)
    }

    /// The tick at which a timer inside the engine next changes a comparator
    /// level without an advance of its own, such as a receiver's glitch or
    /// grace expiry, or `None` when none is armed.
    ///
    /// The coordinator never proposes an interval ending after it, so the
    /// change lands on a committed tick and is delivered at the first grid
    /// tick at or after it. An engine that samples a receiver reports the
    /// deadline of its current timer, since a sample can cancel it or move
    /// it, and the coordinator reads it again for every horizon. A wakeup at
    /// or before the engine's current tick is reported with
    /// [`Error::StaleAnalogWakeup`].
    fn next_wakeup_fs(&self) -> Option<u64> {
        None
    }

    /// Save the solution at the current tick, or `None` when the engine
    /// cannot rewind.
    fn checkpoint(&self) -> Option<Self::Checkpoint> {
        None
    }

    /// Return the solution to the tick and state of `checkpoint`. Registered
    /// breakpoints stay registered.
    fn restore(&mut self, checkpoint: Self::Checkpoint);
}

/// Coordinator limits and time base.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Options {
    /// The digital precision P in femtoseconds: the grid every digital event
    /// lies on and the coordinator runs the digital engine on. One
    /// femtosecond by default, the finest precision Verilog has.
    pub precision_fs: NonZeroU64,
    /// Largest number of initial-state solves allowed at tick zero before
    /// the coordinator reports [`Error::InitialisationLimit`].
    pub max_initial_solves: NonZeroU32,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            precision_fs: NonZeroU64::new(1).expect("1 is nonzero"),
            max_initial_solves: NonZeroU32::new(32).expect("32 is nonzero"),
        }
    }
}

/// Why a successful [`Coordinator::run_to`] call returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopReason {
    /// The requested stop tick was reached or had already passed.
    StopTick,
    /// The design finished at [`RunSummary::final_fs`], even if that
    /// tick was also the requested stop.
    DesignFinished,
}

/// What one [`Coordinator::run_to`] call did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RunSummary {
    /// Final analog tick. The digital engine settles only on its precision grid.
    pub final_fs: u64,
    /// Why the run stopped at this tick.
    pub stop_reason: StopReason,
    /// Ticks committed in this call: one per analog advance that moved time.
    /// A call that returns at the tick it started from, completing a pending
    /// right limit or reporting a jump after a settle, commits none.
    pub commits: usize,
    /// Commits caused by a landing at which a comparator crossed, continuously
    /// or across a jump.
    pub crossings: usize,
    /// Initial-state solves at tick zero in this call: none in a call after
    /// the one that initialised the run.
    pub initial_solves: u32,
}

/// Coordinator and engine contract failures.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// An analog operation failed before the tick could be committed.
    AnalogFailure {
        /// Last tick at which both engines and their boundary updates were
        /// committed, or `None` during initialisation.
        last_committed_fs: Option<u64>,
        /// The engine's diagnosis, verbatim.
        diagnosis: String,
    },
    /// The design finished at a tick other than the one being settled.
    FinishTickMismatch {
        /// The tick the analog side reached.
        expected_fs: u64,
        /// The tick reported by the digital side.
        tick_fs: u64,
    },
    /// The initial state at tick zero still changed a driver's stamp after
    /// `limit` solves, so the run has no consistent state to start from.
    InitialisationLimit {
        /// The [`Options::max_initial_solves`] in force.
        limit: u32,
    },
    /// [`AnalogEngine::advance`] stopped at `reached_fs`, outside the
    /// proposed interval from `from_fs` (exclusive) to `until_fs`, or
    /// returned at `from_fs` without reporting a jump after the settle.
    AnalogStoppedOutside {
        /// Interval start.
        from_fs: u64,
        /// Interval end.
        until_fs: u64,
        /// Where the engine stopped.
        reached_fs: u64,
    },
    /// [`AnalogEngine::advance`] reported a crossing or a jump at `tick_fs`,
    /// outside the traversed interval from `from_fs` (exclusive) to
    /// `reached_fs`, or a jump after the settle at a tick other than
    /// `from_fs`.
    CrossingOutside {
        /// Interval start.
        from_fs: u64,
        /// Where the engine stopped.
        reached_fs: u64,
        /// Reported tick.
        tick_fs: u64,
    },
    /// The engine ran past the landing at `tick_fs` to `reached_fs` without
    /// offering a checkpoint to rewind with.
    CrossingPassedWithoutCheckpoint {
        /// Landing that was passed.
        tick_fs: u64,
        /// Where the engine stopped.
        reached_fs: u64,
    },
    /// After a restore, the repeated advance did not reproduce the report
    /// of the landing at `tick_fs`.
    RestoreMismatch {
        /// Tick of the landing that was not reproduced.
        tick_fs: u64,
    },
    /// [`AnalogEngine::advance`] left the right limit at `tick_fs` pending
    /// where no completion call can follow: on the completion call itself,
    /// or on a report that is not a continuous landing.
    RightLimitPending {
        /// Tick of the right limit left pending.
        tick_fs: u64,
    },
    /// [`AnalogEngine::advance`] reported a phase of the landing at
    /// `tick_fs` that cannot follow: two phases in one report, a crossing on
    /// the completion of a pending right limit, or a second jump after the
    /// settle at one tick.
    PhaseRepeated {
        /// Tick of the landing.
        tick_fs: u64,
    },
    /// [`DigitalEngine::run_until`] left an event at `tick_fs`, at or before
    /// the tick it ran to.
    StaleDigitalEvent {
        /// Tick of the leftover event.
        tick_fs: u64,
    },
    /// The digital engine failed to settle `failure`'s tick, as it reports
    /// through [`DigitalEngine::failure`].
    DigitalFailure {
        /// Last tick at which both engines and their boundary updates were
        /// committed, or `None` during initialisation.
        last_committed_fs: Option<u64>,
        /// What the engine reported.
        failure: DigitalFailure,
    },
    /// [`AnalogEngine::next_wakeup_fs`] reported a wakeup at `tick_fs`, at or
    /// before the tick the engine is at.
    StaleAnalogWakeup {
        /// Tick of the stale wakeup.
        tick_fs: u64,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AnalogFailure { last_committed_fs, diagnosis } => match last_committed_fs {
                Some(tick) => write!(f, "analog failure after last committed tick {tick} fs: {diagnosis}"),
                None => write!(f, "analog failure before the initial state was committed: {diagnosis}"),
            },
            Self::FinishTickMismatch { expected_fs, tick_fs } => write!(
                f, "digital engine reported a finish at {tick_fs} fs while settling {expected_fs} fs"
            ),
            Self::InitialisationLimit { limit } => write!(
                f,
                "initial state at tick 0 fs did not settle within {limit} initialisation solves"
            ),
            Self::AnalogStoppedOutside {
                from_fs,
                until_fs,
                reached_fs,
            } => write!(
                f,
                "analog engine stopped at {reached_fs} fs, outside the proposed interval ({from_fs}, {until_fs}] fs"
            ),
            Self::CrossingOutside {
                from_fs,
                reached_fs,
                tick_fs,
            } => write!(
                f,
                "analog engine reported a crossing or a jump at {tick_fs} fs, outside the traversed interval ({from_fs}, {reached_fs}] fs"
            ),
            Self::CrossingPassedWithoutCheckpoint {
                tick_fs,
                reached_fs,
            } => write!(
                f,
                "analog engine passed the crossing at {tick_fs} fs up to {reached_fs} fs without offering a checkpoint"
            ),
            Self::RestoreMismatch { tick_fs } => write!(
                f,
                "analog engine did not reproduce the landing at {tick_fs} fs after a restore"
            ),
            Self::RightLimitPending { tick_fs } => write!(
                f,
                "analog engine left the right limit at {tick_fs} fs pending where no completion call can follow"
            ),
            Self::PhaseRepeated { tick_fs } => write!(
                f,
                "analog engine reported a phase of the landing at {tick_fs} fs twice, or two phases in one report"
            ),
            Self::StaleDigitalEvent { tick_fs } => write!(
                f,
                "digital engine still schedules an event at {tick_fs} fs, at or before the tick it has run to"
            ),
            Self::DigitalFailure {
                last_committed_fs,
                failure,
            } => match last_committed_fs {
                Some(tick) => write!(
                    f,
                    "digital engine failed to settle {} fs after last committed tick {tick} fs: {}",
                    failure.tick_fs, failure.diagnosis
                ),
                None => write!(
                    f,
                    "digital engine failed to settle {} fs before the initial state was committed: {}",
                    failure.tick_fs, failure.diagnosis
                ),
            },
            Self::StaleAnalogWakeup { tick_fs } => write!(
                f,
                "analog engine still schedules a wakeup at {tick_fs} fs, at or before the tick it is at"
            ),
        }
    }
}

impl std::error::Error for Error {}

/// Drives a digital and an analog engine from tick 0 in lockstep.
///
/// Call [`Self::run_to`] with any stop ticks; each call resumes at the tick
/// the previous one committed, and a stop at or before that tick does
/// nothing. The first call that advances initialises the run at tick zero
/// once, through [`AnalogEngine::initialize`]. After an error the engines
/// and the coordinator hold the state of the failing tick and should be
/// discarded.
#[derive(Debug)]
pub struct Coordinator {
    options: Options,
    now_fs: u64,
    /// Last completed exchange, which can trail the analog cursor.
    last_synchronized_fs: Option<u64>,
    stop_reason: StopReason,
    pending_breakpoints: BTreeSet<u64>,
    /// Output vector the analog side was last given.
    outputs: Vec<Logic>,
    /// Input vector the digital side was last shown.
    levels: Vec<Logic>,
    /// Declared power-on value of each input; empty when none was given.
    power_on: Vec<Logic>,
    /// Delivery tick of an input change the analog side has shown and the
    /// digital side has not seen yet.
    pending_fs: Option<u64>,
    /// The tick whose jump after the digital settle has been consumed. The
    /// engine reports one at most once per tick.
    settle_jump_fs: Option<u64>,
}

impl Coordinator {
    /// Start at tick 0 under `options`.
    pub fn new(options: Options) -> Self {
        Self {
            options,
            now_fs: 0,
            last_synchronized_fs: None,
            stop_reason: StopReason::StopTick,
            pending_breakpoints: BTreeSet::new(),
            outputs: Vec::new(),
            levels: Vec::new(),
            power_on: Vec::new(),
            pending_fs: None,
            settle_jump_fs: None,
        }
    }

    /// Declare the power-on value of each input, in the order of the input
    /// vector, `x` for an input without one;
    /// [`Boundary::power_on_inputs`](crate::boundary::Boundary::power_on_inputs)
    /// gives that vector for a manifest. Initialisation delivers it before
    /// the design first settles tick zero, and the receivers' regions are
    /// then compared with it. A vector that is all `x` delivers nothing
    /// there, as if none were given. It has no effect once the run has been
    /// initialised.
    pub fn with_power_on(mut self, inputs: &[Logic]) -> Self {
        self.power_on = inputs.to_vec();
        self
    }

    /// The last committed analog landing, or zero before initialisation.
    pub fn now_fs(&self) -> u64 {
        self.now_fs
    }

    pub(crate) fn stop_reason(&self) -> StopReason {
        self.stop_reason
    }

    /// Run both engines to `stop_fs`, never stepping either past the earliest
    /// digital event, analog wakeup, analog crossing, input delivery or
    /// registered breakpoint on the way. Everything due at `stop_fs` is
    /// processed before returning unless the design finishes earlier.
    /// Once the design has finished, every call reports the same finish
    /// tick with zero work and calls neither engine.
    pub fn run_to<D: DigitalEngine, A: AnalogEngine>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
        stop_fs: u64,
    ) -> Result<RunSummary, Error> {
        self.run_to_observed(digital, analog, stop_fs, |_, _| Ok(()))
    }

    // Observers see only settled intervals, after any speculative retry and
    // before the next checkpoint. They may discard committed trace history.
    pub(crate) fn run_to_observed<D: DigitalEngine, A: AnalogEngine, E: From<Error>>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
        stop_fs: u64,
        mut committed: impl FnMut(&mut D, &mut A) -> Result<(), E>,
    ) -> Result<RunSummary, E> {
        let mut summary = RunSummary {
            final_fs: self.now_fs,
            stop_reason: self.stop_reason,
            commits: 0,
            crossings: 0,
            initial_solves: 0,
        };
        if stop_fs <= self.now_fs || self.stop_reason == StopReason::DesignFinished {
            return Ok(summary);
        }
        if self.last_synchronized_fs.is_none() {
            let (solves, status) = self.initialise(digital, analog)?;
            summary.initial_solves = solves;
            self.complete_exchange(0, status);
            committed(digital, analog)?;
        }
        while self.now_fs < stop_fs && self.stop_reason != StopReason::DesignFinished {
            let horizon_fs = self.horizon_fs(digital, analog, stop_fs)?;
            let from_fs = self.now_fs;
            let last_synchronized_fs = self.last_synchronized_fs;
            let checkpoint = analog.checkpoint();
            let passed = analog
                .advance(from_fs, horizon_fs)
                .map_err(analog_failure(last_synchronized_fs))?;
            check_step(&passed, from_fs, horizon_fs, false)?;
            if passed.reached_fs == from_fs {
                // A jump after the settle at from_fs: the engine returned
                // before taking a step. The tick does not settle again; the
                // levels are due at the next grid tick.
                if self.settle_jump_fs == Some(from_fs) {
                    return Err(Error::PhaseRepeated { tick_fs: from_fs }.into());
                }
                self.settle_jump_fs = Some(from_fs);
                if self.pending_fs.is_none() && analog.comparator_levels() != self.levels {
                    self.pending_fs = Some(self.grid_after(from_fs));
                }
                committed(digital, analog)?;
                continue;
            }
            let step = land(analog, checkpoint, from_fs, passed, last_synchronized_fs)?;
            let step = if step.right_limit_pending {
                let tick_fs = step.reached_fs;
                let done = analog
                    .advance(tick_fs, tick_fs)
                    .map_err(analog_failure(last_synchronized_fs))?;
                check_step(&done, tick_fs, tick_fs, true)?;
                AnalogStep {
                    jumps: done.jumps,
                    right_limit_pending: false,
                    ..step
                }
            } else {
                step
            };
            let commit_fs = step.reached_fs;
            summary.commits += 1;
            summary.crossings += usize::from(landing_fs(&step).is_some());
            while self
                .pending_breakpoints
                .first()
                .is_some_and(|&at_fs| at_fs <= commit_fs)
            {
                self.pending_breakpoints.pop_first();
            }
            self.exchange(digital, analog, commit_fs)?;
            self.now_fs = commit_fs;
            committed(digital, analog)?;
        }
        summary.final_fs = self.now_fs;
        summary.stop_reason = self.stop_reason;
        Ok(summary)
    }

    /// Bring both engines to one consistent state at tick zero and return
    /// the solve count and settled digital status. Follow the order
    /// [section 4.5 of the co-simulation
    /// contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#45-initialisation-d8)
    /// fixes: the digital side settles tick zero on its own, its inputs at
    /// their power-on values; every driver
    /// takes the settled value of its port as a static stamp; the analog
    /// engine solves the initial state; the receivers' regions are compared
    /// with the inputs the digital side already sees and any change settles
    /// as one batch; and the last three steps repeat while that changed any
    /// driver's port. This is the one place where a tick settles more than
    /// once.
    fn initialise<D: DigitalEngine, A: AnalogEngine>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
    ) -> Result<(u32, DigitalStatus), Error> {
        let limit = self.options.max_initial_solves.get();
        if self.power_on.iter().any(|&level| level != Logic::X) {
            self.levels.clone_from(&self.power_on);
            digital.drive_inputs(0, &self.levels);
        }
        let mut status = self.run_digital(digital, analog, 0)?;
        let mut solves = 0;
        loop {
            self.outputs = digital.outputs();
            analog
                .initialize(&self.outputs)
                .map_err(analog_failure(None))?;
            solves += 1;
            // Even a finish at power-on needs the solved point for the
            // final output stamps. No new input batch follows a finish.
            if matches!(status, DigitalStatus::Finished { .. }) {
                return Ok((solves, status));
            }
            let levels = analog.comparator_levels();
            if levels != self.levels {
                self.levels = levels;
                digital.drive_inputs(0, &self.levels);
                status = self.run_digital(digital, analog, 0)?;
            }
            if digital.outputs() == self.outputs {
                return Ok((solves, status));
            }
            if solves >= limit {
                return Err(Error::InitialisationLimit { limit });
            }
        }
    }

    /// Run the digital side to `now_fs` and register a breakpoint for every
    /// tick its outputs request there or later. A failure the engine reports
    /// ends the run before anything it settled is read.
    fn run_digital<D: DigitalEngine, A: AnalogEngine>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
        now_fs: u64,
    ) -> Result<DigitalStatus, Error> {
        let status = digital.run_until(now_fs, |at_fs| {
            if at_fs <= now_fs || self.pending_breakpoints.insert(at_fs) {
                analog.add_breakpoint(at_fs);
            }
        });
        self.check_digital(digital, now_fs, status)
    }

    /// Refuse a failed engine and a finish at another tick than `now_fs`.
    fn check_digital<D: DigitalEngine>(
        &self,
        digital: &mut D,
        now_fs: u64,
        status: DigitalStatus,
    ) -> Result<DigitalStatus, Error> {
        if let Some(failure) = digital.failure() {
            return Err(Error::DigitalFailure {
                last_committed_fs: self.last_synchronized_fs,
                failure,
            });
        }
        match status {
            DigitalStatus::Finished { tick_fs } if tick_fs != now_fs => {
                Err(Error::FinishTickMismatch {
                    expected_fs: now_fs,
                    tick_fs,
                })
            }
            _ => Ok(status),
        }
    }

    fn horizon_fs<D: DigitalEngine, A: AnalogEngine>(
        &self,
        digital: &D,
        analog: &A,
        stop_fs: u64,
    ) -> Result<u64, Error> {
        let mut horizon_fs = stop_fs;
        if let Some(event_fs) = digital.next_event_fs() {
            if event_fs <= self.now_fs {
                return Err(Error::StaleDigitalEvent { tick_fs: event_fs });
            }
            horizon_fs = horizon_fs.min(event_fs);
        }
        if let Some(wakeup_fs) = analog.next_wakeup_fs() {
            if wakeup_fs <= self.now_fs {
                return Err(Error::StaleAnalogWakeup { tick_fs: wakeup_fs });
            }
            horizon_fs = horizon_fs.min(wakeup_fs);
        }
        if let Some(&breakpoint_fs) = self.pending_breakpoints.first() {
            horizon_fs = horizon_fs.min(breakpoint_fs);
        }
        if let Some(due_fs) = self.pending_fs {
            horizon_fs = horizon_fs.min(due_fs);
        }
        Ok(horizon_fs)
    }

    /// Exchange boundary values once at `now_fs`, the tick the analog engine
    /// has just committed.
    ///
    /// A level the analog side shows that the digital side has not seen is
    /// queued for the first grid tick at or after the landing. On a grid tick
    /// the batch that is due is delivered before the design settles once,
    /// and the settled outputs are applied to the drivers; a level change
    /// that causes is queued for the next grid tick. Off the grid nothing is
    /// shown to the digital engine, which only
    /// [observes](DigitalEngine::observe_until) the interval.
    fn exchange<D: DigitalEngine, A: AnalogEngine>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
        now_fs: u64,
    ) -> Result<(), Error> {
        if self.pending_fs.is_none() && analog.comparator_levels() != self.levels {
            self.pending_fs = Some(self.grid_at_or_after(now_fs));
        }
        if !self.on_grid(now_fs) {
            let status = digital.observe_until(now_fs);
            let status = self.check_digital(digital, now_fs, status)?;
            if matches!(status, DigitalStatus::Finished { .. }) {
                self.complete_exchange(now_fs, status);
            }
            return Ok(());
        }
        if self.pending_fs.is_some_and(|due_fs| due_fs <= now_fs) {
            self.pending_fs = None;
            let levels = analog.comparator_levels();
            if levels != self.levels {
                self.levels = levels;
                digital.drive_inputs(now_fs, &self.levels);
            }
        }
        let status = self.run_digital(digital, analog, now_fs)?;
        let outputs = digital.outputs();
        if outputs != self.outputs {
            self.outputs = outputs;
            analog
                .apply_outputs(now_fs, &self.outputs)
                .map_err(analog_failure(self.last_synchronized_fs))?;
            if self.pending_fs.is_none() && analog.comparator_levels() != self.levels {
                self.pending_fs = Some(self.grid_after(now_fs));
            }
        }
        self.complete_exchange(now_fs, status);
        Ok(())
    }

    fn complete_exchange(&mut self, tick_fs: u64, status: DigitalStatus) {
        self.last_synchronized_fs = Some(tick_fs);
        if matches!(status, DigitalStatus::Finished { .. }) {
            self.stop_reason = StopReason::DesignFinished;
        }
    }

    /// The first tick of the precision grid at or after `tick_fs`.
    fn grid_at_or_after(&self, tick_fs: u64) -> u64 {
        let precision_fs = self.options.precision_fs.get();
        tick_fs.div_ceil(precision_fs).saturating_mul(precision_fs)
    }

    /// The first tick of the precision grid after `tick_fs`.
    fn grid_after(&self, tick_fs: u64) -> u64 {
        self.grid_at_or_after(tick_fs.saturating_add(1))
    }

    fn on_grid(&self, tick_fs: u64) -> bool {
        tick_fs.is_multiple_of(self.options.precision_fs.get())
    }
}

fn analog_failure(last_committed_fs: Option<u64>) -> impl FnOnce(String) -> Error {
    move |diagnosis| Error::AnalogFailure {
        last_committed_fs,
        diagnosis,
    }
}

/// The tick of the landing a report names: the earliest tick among its
/// crossings and jumps, or `None` when it names none.
fn landing_fs(step: &AnalogStep) -> Option<u64> {
    step.crossings
        .iter()
        .map(|crossing| crossing.tick_fs)
        .chain(step.jumps.iter().map(|jump| jump.tick_fs))
        .min()
}

/// Check that `step` answers the advance from `from_fs` to `until_fs`: a
/// proposal, or the completion of a pending right limit when `completion`,
/// where `until_fs` is the landing tick as well.
fn check_step(
    step: &AnalogStep,
    from_fs: u64,
    until_fs: u64,
    completion: bool,
) -> Result<(), Error> {
    let AnalogStep {
        reached_fs,
        crossings,
        jumps,
        right_limit_pending,
    } = step;
    let stopped = Error::AnalogStoppedOutside {
        from_fs,
        until_fs,
        reached_fs: *reached_fs,
    };
    let outside = |tick_fs| Error::CrossingOutside {
        from_fs,
        reached_fs: *reached_fs,
        tick_fs,
    };
    let at_start = *reached_fs == from_fs;
    if completion {
        if *reached_fs != from_fs {
            return Err(stopped);
        }
        if *right_limit_pending {
            return Err(Error::RightLimitPending { tick_fs: from_fs });
        }
        if !crossings.is_empty() {
            return Err(Error::PhaseRepeated { tick_fs: from_fs });
        }
    } else if at_start {
        // A jump after the settle: at the tick itself, and nothing else.
        if jumps.is_empty() {
            return Err(stopped);
        }
        if *right_limit_pending {
            return Err(Error::RightLimitPending { tick_fs: from_fs });
        }
        if let Some(tick_fs) = crossings.first().map(|crossing| crossing.tick_fs) {
            return Err(outside(tick_fs));
        }
    } else {
        if from_fs > *reached_fs || *reached_fs > until_fs {
            return Err(stopped);
        }
        if let Some(tick_fs) = crossings
            .iter()
            .map(|crossing| crossing.tick_fs)
            .chain(jumps.iter().map(|jump| jump.tick_fs))
            .find(|&tick_fs| tick_fs <= from_fs || tick_fs > *reached_fs)
        {
            return Err(outside(tick_fs));
        }
        if !crossings.is_empty() && !jumps.is_empty() {
            return Err(Error::PhaseRepeated {
                tick_fs: crossings[0].tick_fs,
            });
        }
        if *right_limit_pending && crossings.is_empty() {
            return Err(Error::RightLimitPending {
                tick_fs: *reached_fs,
            });
        }
    }
    // At the start tick the right limit is taken at the tick itself.
    if at_start {
        if let Some(tick_fs) = jumps
            .iter()
            .map(|jump| jump.tick_fs)
            .find(|&tick_fs| tick_fs != from_fs)
        {
            return Err(outside(tick_fs));
        }
    }
    Ok(())
}

/// Bring a speculative engine back to the landing it passed. `passed` is its
/// report from `from_fs`; the result is the engine at the landing tick with
/// the report it gives there, which must be the same landing.
fn land<A: AnalogEngine>(
    analog: &mut A,
    checkpoint: Option<A::Checkpoint>,
    from_fs: u64,
    passed: AnalogStep,
    last_synchronized_fs: Option<u64>,
) -> Result<AnalogStep, Error> {
    let Some(tick_fs) = landing_fs(&passed) else {
        return Ok(passed);
    };
    if tick_fs == passed.reached_fs {
        return Ok(passed);
    }
    let Some(checkpoint) = checkpoint else {
        return Err(Error::CrossingPassedWithoutCheckpoint {
            tick_fs,
            reached_fs: passed.reached_fs,
        });
    };
    analog.restore(checkpoint);
    let again = analog
        .advance(from_fs, tick_fs)
        .map_err(analog_failure(last_synchronized_fs))?;
    check_step(&again, from_fs, tick_fs, false)?;
    if again.reached_fs != tick_fs
        || again.crossings != passed.crossings
        || again.jumps != passed.jumps
        || again.right_limit_pending != passed.right_limit_pending
    {
        return Err(Error::RestoreMismatch { tick_fs });
    }
    Ok(again)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn invert(level: Logic) -> Logic {
        match level {
            Logic::Zero => Logic::One,
            Logic::One => Logic::Zero,
            other => other,
        }
    }

    /// A comparator that crosses resolves to One from x, then alternates.
    fn toggle(level: Logic) -> Logic {
        match level {
            Logic::One => Logic::Zero,
            _ => Logic::One,
        }
    }

    type Combine = fn(&[Logic], bool) -> Vec<Logic>;

    fn toggled_output(_: &[Logic], fired: bool) -> Vec<Logic> {
        vec![if fired { Logic::One } else { Logic::Zero }]
    }

    fn buffer(inputs: &[Logic], fired: bool) -> Vec<Logic> {
        if fired {
            vec![invert(inputs[0])]
        } else {
            inputs.to_vec()
        }
    }

    fn inverter(inputs: &[Logic], fired: bool) -> Vec<Logic> {
        if fired {
            inputs.to_vec()
        } else {
            vec![invert(inputs[0])]
        }
    }

    fn zero() -> Vec<Logic> {
        vec![Logic::Zero]
    }

    fn one() -> Vec<Logic> {
        vec![Logic::One]
    }

    fn x() -> Vec<Logic> {
        vec![Logic::X]
    }

    fn xx() -> Vec<Logic> {
        vec![Logic::X, Logic::X]
    }

    /// Runs the given events in order, flipping `fired` at each one. The
    /// outputs are `combine(inputs, fired)`; whenever they change, the tick
    /// and, with a ramp, its completion are requested as breakpoints.
    #[derive(Debug)]
    struct MockDigital {
        events: Vec<u64>,
        /// Settle number (one-based) and reported finish tick.
        finish: Option<(usize, u64)>,
        sticky_event: Option<u64>,
        fired: bool,
        inputs: Vec<Logic>,
        outputs: Vec<Logic>,
        combine: Combine,
        ramp_fs: u64,
        run: Vec<u64>,
        driven: Vec<(u64, Vec<Logic>)>,
        /// The settle (one-based) at which the engine fails, and its kind.
        fail_at: Option<(usize, DigitalFailureKind)>,
        failure: Option<DigitalFailure>,
    }

    impl MockDigital {
        fn new(events: &[u64], combine: Combine) -> Self {
            let inputs = vec![Logic::X];
            Self {
                events: events.to_vec(),
                finish: None,
                sticky_event: None,
                fail_at: None,
                failure: None,
                fired: false,
                outputs: combine(&inputs, false),
                inputs,
                combine,
                ramp_fs: 0,
                run: Vec::new(),
                driven: Vec::new(),
            }
        }

        fn with_input(mut self, input: Logic) -> Self {
            self.inputs = vec![input];
            self.outputs = (self.combine)(&self.inputs, self.fired);
            self
        }

        fn with_ramp(mut self, ramp_fs: u64) -> Self {
            self.ramp_fs = ramp_fs;
            self
        }

        fn with_sticky_event(mut self, tick_fs: u64) -> Self {
            self.sticky_event = Some(tick_fs);
            self
        }

        fn failing_at(mut self, settle: usize, kind: DigitalFailureKind) -> Self {
            self.fail_at = Some((settle, kind));
            self
        }
    }

    impl DigitalEngine for MockDigital {
        fn next_event_fs(&self) -> Option<u64> {
            match (self.events.first().copied(), self.sticky_event) {
                (Some(event), Some(sticky)) => Some(event.min(sticky)),
                (event, sticky) => event.or(sticky),
            }
        }

        fn run_until(
            &mut self,
            until_fs: u64,
            mut request_breakpoint: impl FnMut(u64),
        ) -> DigitalStatus {
            self.run.push(until_fs);
            while self.events.first().is_some_and(|&event| event <= until_fs) {
                self.events.remove(0);
                self.fired = !self.fired;
            }
            let outputs = (self.combine)(&self.inputs, self.fired);
            if outputs != self.outputs {
                self.outputs = outputs;
                request_breakpoint(until_fs);
                if self.ramp_fs > 0 {
                    request_breakpoint(until_fs + self.ramp_fs);
                }
            }
            if let Some((settle, kind)) =
                self.fail_at.filter(|&(settle, _)| self.run.len() == settle)
            {
                self.failure = Some(DigitalFailure {
                    kind,
                    tick_fs: until_fs,
                    diagnosis: format!("lost at settle {settle}"),
                });
                return DigitalStatus::Running;
            }
            if let Some((settle, tick_fs)) = self.finish {
                if self.run.len() == settle {
                    return DigitalStatus::Finished { tick_fs };
                }
            }
            DigitalStatus::Running
        }

        fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
            self.driven.push((at_fs, inputs.to_vec()));
            self.inputs = inputs.to_vec();
        }

        fn outputs(&self) -> Vec<Logic> {
            self.outputs.clone()
        }

        fn failure(&mut self) -> Option<DigitalFailure> {
            self.failure.clone()
        }
    }

    /// A register that samples every input at each of its clock edges and
    /// drives the sampled vector, as a clocked design does.
    #[derive(Debug)]
    struct Sampler {
        edges: Vec<u64>,
        inputs: Vec<Logic>,
        sampled: Vec<Logic>,
        samples: Vec<(u64, Vec<Logic>)>,
        driven: Vec<(u64, Vec<Logic>)>,
    }

    impl Sampler {
        fn new(edges: &[u64], width: usize) -> Self {
            Self {
                edges: edges.to_vec(),
                inputs: vec![Logic::X; width],
                sampled: vec![Logic::X; width],
                samples: Vec::new(),
                driven: Vec::new(),
            }
        }
    }

    impl DigitalEngine for Sampler {
        fn next_event_fs(&self) -> Option<u64> {
            self.edges.first().copied()
        }

        fn run_until(
            &mut self,
            until_fs: u64,
            mut request_breakpoint: impl FnMut(u64),
        ) -> DigitalStatus {
            while self.edges.first().is_some_and(|&edge| edge <= until_fs) {
                let edge_fs = self.edges.remove(0);
                self.sampled = self.inputs.clone();
                self.samples.push((edge_fs, self.sampled.clone()));
                request_breakpoint(edge_fs);
            }
            DigitalStatus::Running
        }

        fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
            self.driven.push((at_fs, inputs.to_vec()));
            self.inputs = inputs.to_vec();
        }

        fn outputs(&self) -> Vec<Logic> {
            self.sampled.clone()
        }
    }

    #[derive(Debug, Clone, PartialEq, Eq)]
    struct AnalogState {
        time_fs: u64,
        levels: Vec<Logic>,
        outputs: Vec<Logic>,
        wakeup: Option<(u64, Vec<Logic>)>,
    }

    /// Toggles comparator `comparator` at each `(tick, comparator)` crossing,
    /// and flips its side across the jump at each `(tick, comparator)` entry
    /// of `jumps`, an analog breakpoint of the engine. It shows the levels of
    /// a timer at its deadline. A landing is the earliest crossing or jump
    /// tick in the proposal, and its set holds every comparator crossing
    /// there. A landing on a tick of `pending` is reported with the right
    /// limit pending, so that a jump at the same tick waits for the
    /// completion call. A conservative engine stops at the first landing; a
    /// speculative one runs to the proposal's end. `advances` records every
    /// proposal `(from, until)`.
    #[derive(Debug)]
    struct MockAnalog {
        state: AnalogState,
        fail_advance: Option<(u64, u64)>,
        crossings: Vec<(u64, usize)>,
        wired: bool,
        speculative: bool,
        /// The negative control: on a shared landing, report and apply only
        /// the lowest-index comparator.
        lowest_only: bool,
        checkpointable: bool,
        restore_noop: bool,
        step_override: Option<AnalogStep>,
        completion_override: Option<AnalogStep>,
        sticky_wakeup: Option<u64>,
        jumps: Vec<(u64, usize)>,
        pending: Vec<u64>,
        /// Jumps after the settle: comparator `comparator` changes side once
        /// the outputs applied at `tick_fs` differ from the last.
        settle_jumps: Vec<(u64, usize)>,
        /// The negative control: report the jump after the settle again at
        /// the same tick.
        repeat_settle: bool,
        /// The negative control: a completion call reports and applies
        /// nothing.
        drops_second_phase: bool,
        settle_armed: Option<u64>,
        advances: Vec<(u64, u64)>,
        /// Every report `advance` returned, in order.
        reports: Vec<AnalogStep>,
        initialised: Vec<Vec<Logic>>,
        applied: Vec<(u64, Vec<Logic>)>,
        breakpoints: Vec<u64>,
        restores: usize,
    }

    impl MockAnalog {
        fn new(comparators: usize) -> Self {
            Self {
                state: AnalogState {
                    time_fs: 0,
                    levels: vec![Logic::X; comparators],
                    outputs: vec![Logic::Z; comparators],
                    wakeup: None,
                },
                crossings: Vec::new(),
                fail_advance: None,
                wired: false,
                speculative: false,
                lowest_only: false,
                checkpointable: false,
                restore_noop: false,
                step_override: None,
                completion_override: None,
                sticky_wakeup: None,
                jumps: Vec::new(),
                pending: Vec::new(),
                settle_jumps: Vec::new(),
                repeat_settle: false,
                drops_second_phase: false,
                settle_armed: None,
                advances: Vec::new(),
                reports: Vec::new(),
                initialised: Vec::new(),
                applied: Vec::new(),
                breakpoints: Vec::new(),
                restores: 0,
            }
        }

        fn with_crossings(mut self, crossings: &[(u64, usize)]) -> Self {
            self.crossings = crossings.to_vec();
            self
        }

        fn with_jumps(mut self, jumps: &[(u64, usize)]) -> Self {
            self.jumps = jumps.to_vec();
            self
        }

        fn with_pending_at(mut self, ticks: &[u64]) -> Self {
            self.pending = ticks.to_vec();
            self
        }

        fn with_settle_jump(mut self, jumps: &[(u64, usize)]) -> Self {
            self.settle_jumps = jumps.to_vec();
            self
        }

        fn repeating_settle_jump(mut self, jumps: &[(u64, usize)]) -> Self {
            self.settle_jumps = jumps.to_vec();
            self.repeat_settle = true;
            self
        }

        fn dropping_second_phase(mut self) -> Self {
            self.drops_second_phase = true;
            self
        }

        fn with_completion_override(mut self, step: AnalogStep) -> Self {
            self.completion_override = Some(step);
            self
        }

        /// The voltage a comparator reads: one for One, zero otherwise.
        fn quantity(level: Logic) -> f64 {
            f64::from(u8::from(level == Logic::One))
        }

        /// Change the side of every comparator that jumps at `tick_fs`, at an
        /// analog breakpoint or after the settle, and report each with both
        /// sides around a 0.5 V threshold.
        fn jump_at(&mut self, tick_fs: u64, after_settle: bool) -> Vec<Jump> {
            let comparators: Vec<usize> = self
                .jumps
                .iter()
                .filter(|_| !after_settle)
                .chain(self.settle_jumps.iter().filter(|_| after_settle))
                .filter(|(at_fs, _)| *at_fs == tick_fs)
                .map(|(_, comparator)| *comparator)
                .collect();
            let mut jumps = Vec::new();
            for comparator in comparators {
                let level = &mut self.state.levels[comparator];
                let incoming = WatchSide {
                    q: Self::quantity(*level),
                    threshold: 0.5,
                };
                if !self.wired {
                    *level = toggle(*level);
                }
                jumps.push(Jump {
                    tick_fs,
                    comparator,
                    incoming,
                    outgoing: WatchSide {
                        q: Self::quantity(*level),
                        threshold: 0.5,
                    },
                });
            }
            jumps.sort_by_key(|jump| jump.comparator);
            jumps
        }

        fn wired(mut self) -> Self {
            self.wired = true;
            self
        }

        /// Hold `levels` from construction on, as receivers at a fixed
        /// operating point do.
        fn starting_at(mut self, levels: Vec<Logic>) -> Self {
            self.state.levels = levels;
            self
        }

        fn speculative(mut self) -> Self {
            self.speculative = true;
            self
        }

        fn checkpointable(mut self) -> Self {
            self.checkpointable = true;
            self
        }

        fn lowest_only(mut self) -> Self {
            self.lowest_only = true;
            self
        }

        fn with_step_override(mut self, step: AnalogStep) -> Self {
            self.step_override = Some(step);
            self
        }

        fn with_noop_restore(mut self) -> Self {
            self.restore_noop = true;
            self
        }

        /// Arm a timer at `tick_fs` that shows `levels` once the engine
        /// reaches it, as a receiver's expiry does. Its level is the level
        /// left.
        fn with_wakeup(mut self, tick_fs: u64, levels: Vec<Logic>) -> Self {
            self.state.wakeup = Some((tick_fs, levels));
            self
        }

        fn with_sticky_wakeup(mut self, tick_fs: u64) -> Self {
            self.sticky_wakeup = Some(tick_fs);
            self
        }

        fn step(&mut self, from_fs: u64, until_fs: u64) -> AnalogStep {
            if let Some(step) = self.step_override.take() {
                return step;
            }
            if from_fs == until_fs {
                // The completion call for a right limit left pending at
                // `from_fs`.
                if let Some(step) = self.completion_override.take() {
                    return step;
                }
                let jumps = if self.drops_second_phase {
                    Vec::new()
                } else {
                    self.jump_at(from_fs, false)
                };
                return AnalogStep {
                    reached_fs: from_fs,
                    crossings: Vec::new(),
                    jumps,
                    right_limit_pending: false,
                };
            }
            if self.settle_armed == Some(from_fs) {
                // The jump after the settle at `from_fs`, before any step.
                if !self.repeat_settle {
                    self.settle_armed = None;
                }
                return AnalogStep {
                    reached_fs: from_fs,
                    crossings: Vec::new(),
                    jumps: self.jump_at(from_fs, true),
                    right_limit_pending: false,
                };
            }
            let hits: Vec<Crossing> = self
                .crossings
                .iter()
                .filter(|(tick_fs, _)| *tick_fs > self.state.time_fs && *tick_fs <= until_fs)
                .map(|&(tick_fs, comparator)| Crossing {
                    tick_fs,
                    comparator,
                })
                .collect();
            let crossing_fs = hits.first().map(|crossing| crossing.tick_fs);
            let jump_fs = self
                .jumps
                .iter()
                .map(|(tick_fs, _)| *tick_fs)
                .filter(|tick_fs| *tick_fs > self.state.time_fs && *tick_fs <= until_fs)
                .min();
            let landing_fs = crossing_fs.into_iter().chain(jump_fs).min();
            let mut stop_fs = match landing_fs {
                Some(tick_fs) if !self.speculative => tick_fs,
                _ => until_fs,
            };
            if let Some((tick_fs, _)) = self
                .state
                .wakeup
                .as_ref()
                .filter(|(tick_fs, _)| *tick_fs > self.state.time_fs && *tick_fs <= until_fs)
            {
                stop_fs = stop_fs.min(*tick_fs);
            }
            let mut crossings: Vec<Crossing> = hits
                .iter()
                .filter(|crossing| Some(crossing.tick_fs) == landing_fs)
                .copied()
                .collect();
            crossings.sort_by_key(|crossing| crossing.comparator);
            if self.lowest_only {
                crossings.truncate(1);
            }
            if !self.wired {
                for crossing in &crossings {
                    let level = &mut self.state.levels[crossing.comparator];
                    *level = toggle(*level);
                }
            }
            // A landing with a crossing reports that phase alone; a jump at
            // the same tick waits for the completion call when the tick is
            // pending, and is reported with the crossing otherwise.
            let jumps = match jump_fs {
                Some(tick_fs)
                    if Some(tick_fs) == landing_fs
                        && (crossing_fs.is_none() || !self.pending.contains(&tick_fs)) =>
                {
                    self.jump_at(tick_fs, false)
                }
                _ => Vec::new(),
            };
            let right_limit_pending =
                crossing_fs.is_some_and(|tick_fs| self.pending.contains(&tick_fs));
            if self
                .state
                .wakeup
                .as_ref()
                .is_some_and(|(tick_fs, _)| *tick_fs == stop_fs)
            {
                let (_, levels) = self.state.wakeup.take().expect("armed a line above");
                self.state.levels = levels;
            }
            self.state.time_fs = stop_fs;
            AnalogStep {
                reached_fs: stop_fs,
                crossings,
                jumps,
                right_limit_pending,
            }
        }
    }

    impl AnalogEngine for MockAnalog {
        type Checkpoint = AnalogState;

        fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
            self.advances.push((from_fs, until_fs));
            if self.fail_advance == Some((from_fs, until_fs)) {
                return Err(format!("solver stalled on {from_fs}..{until_fs}"));
            }
            let step = self.step(from_fs, until_fs);
            self.reports.push(step.clone());
            Ok(step)
        }

        fn next_wakeup_fs(&self) -> Option<u64> {
            match (
                self.state.wakeup.as_ref().map(|(tick_fs, _)| *tick_fs),
                self.sticky_wakeup,
            ) {
                (Some(tick_fs), Some(sticky)) => Some(tick_fs.min(sticky)),
                (tick_fs, sticky) => tick_fs.or(sticky),
            }
        }

        fn add_breakpoint(&mut self, at_fs: u64) {
            self.breakpoints.push(at_fs);
        }

        fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
            self.initialised.push(outputs.to_vec());
            self.apply_outputs(0, outputs)
        }

        fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
            self.applied.push((at_fs, outputs.to_vec()));
            if self
                .settle_jumps
                .iter()
                .any(|(tick_fs, _)| *tick_fs == at_fs)
                && outputs != self.state.outputs
            {
                self.settle_armed = Some(at_fs);
            }
            self.state.outputs = outputs.to_vec();
            if self.wired {
                self.state.levels = outputs.to_vec();
            }
            Ok(())
        }

        fn comparator_levels(&self) -> Vec<Logic> {
            self.state.levels.clone()
        }

        fn checkpoint(&self) -> Option<AnalogState> {
            self.checkpointable.then(|| self.state.clone())
        }

        fn restore(&mut self, checkpoint: AnalogState) {
            self.restores += 1;
            if !self.restore_noop {
                self.state = checkpoint;
            }
        }
    }

    fn ps(precision_fs: u64) -> Options {
        Options {
            precision_fs: NonZeroU64::new(precision_fs).unwrap(),
            ..Options::default()
        }
    }

    #[test]
    fn commit_tick_rounds_a_crossing_up_to_the_next_tick() {
        assert_eq!(commit_tick(10.0), Some(10));
        assert_eq!(commit_tick(10.2), Some(11));
        assert_eq!(commit_tick(10.9), Some(11));
        assert_eq!(commit_tick(0.25), Some(1));
        assert_eq!(commit_tick((1u64 << 63) as f64), Some(1 << 63));
        assert_eq!(commit_tick(0.0), Some(0));
        assert_eq!(commit_tick(-0.0), Some(0));
        assert_eq!(commit_tick(-1.0), None);
        assert_eq!(commit_tick(-0.5), None);
        assert_eq!(commit_tick(f64::NAN), None);
        assert_eq!(commit_tick(1.0e30), None);
    }

    #[test]
    fn advances_only_to_the_earliest_event_crossing_or_stop() {
        let mut digital = MockDigital::new(&[30, 70], toggled_output);
        let mut analog = MockAnalog::new(1).with_crossings(&[(50, 0)]);
        let mut coordinator = Coordinator::new(Options::default());
        let summary = coordinator.run_to(&mut digital, &mut analog, 100).unwrap();
        assert_eq!(analog.advances, [(0, 30), (30, 70), (50, 70), (70, 100)]);
        assert_eq!(analog.initialised, [zero()]);
        assert_eq!(analog.applied, [(0, zero()), (30, one()), (70, zero())]);
        assert_eq!(digital.driven, [(0, x()), (50, one())]);
        assert_eq!(summary.final_fs, 100);
        assert_eq!(summary.commits, 4);
        assert_eq!(summary.crossings, 1);
        assert_eq!(summary.initial_solves, 1);
        assert_eq!(coordinator.now_fs(), 100);
    }

    #[test]
    fn crossings_commit_in_order_without_any_digital_event() {
        let mut digital = MockDigital::new(&[], toggled_output);
        let mut analog = MockAnalog::new(1).with_crossings(&[(5, 0), (9, 0), (20, 0)]);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 20)
            .unwrap();
        assert_eq!(analog.advances, [(0, 20), (5, 20), (9, 20)]);
        assert_eq!(analog.initialised, [zero()]);
        assert_eq!(
            digital.driven,
            [(0, x()), (5, one()), (9, zero()), (20, one())]
        );
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 20,
                stop_reason: StopReason::StopTick,
                commits: 3,
                crossings: 3,
                initial_solves: 1
            }
        );
    }

    #[test]
    fn a_crossing_between_a_digital_event_and_its_breakpoint_is_not_missed() {
        let mut digital = MockDigital::new(&[10], toggled_output).with_ramp(15);
        let mut analog = MockAnalog::new(1).with_crossings(&[(17, 0)]);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 100)
            .unwrap();
        assert_eq!(analog.advances, [(0, 10), (10, 25), (17, 25), (25, 100)]);
        assert_eq!(digital.driven, [(0, x()), (17, one())]);
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 100,
                stop_reason: StopReason::StopTick,
                commits: 4,
                crossings: 1,
                initial_solves: 1
            }
        );
    }

    #[test]
    fn digital_edges_register_exact_breakpoints_that_bound_the_horizon() {
        let mut digital = MockDigital::new(&[10, 40], toggled_output).with_ramp(15);
        let mut analog = MockAnalog::new(1);
        Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 100)
            .unwrap();
        assert_eq!(analog.breakpoints, [10, 25, 40, 55]);
        assert_eq!(
            analog.advances,
            [(0, 10), (10, 25), (25, 40), (40, 55), (55, 100)]
        );
    }

    #[test]
    fn a_crossing_on_a_breakpoint_tick_is_committed_once() {
        let mut digital = MockDigital::new(&[30], toggled_output).with_ramp(15);
        let mut analog = MockAnalog::new(1).with_crossings(&[(45, 0)]);
        Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 100)
            .unwrap();
        assert_eq!(analog.advances, [(0, 30), (30, 45), (45, 100)]);
        assert_eq!(digital.driven, [(0, x()), (45, one())]);
    }

    #[test]
    fn a_crossing_on_a_digital_event_tick_is_delivered_once_and_reproducibly() {
        let mut conservative = MockAnalog::new(1).with_crossings(&[(30, 0)]);
        let mut digital = MockDigital::new(&[30], toggled_output);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut conservative, 100)
            .unwrap();
        let mut speculative = MockAnalog::new(1)
            .with_crossings(&[(30, 0)])
            .speculative()
            .checkpointable();
        let mut repeat = MockDigital::new(&[30], toggled_output);
        let repeated = Coordinator::new(Options::default())
            .run_to(&mut repeat, &mut speculative, 100)
            .unwrap();
        assert_eq!(conservative.advances, [(0, 30), (30, 100)]);
        assert_eq!(conservative.applied, [(0, zero()), (30, one())]);
        assert_eq!(digital.driven, [(0, x()), (30, one())]);
        assert_eq!(speculative.applied, conservative.applied);
        assert_eq!(repeat.driven, digital.driven);
        assert_eq!(speculative.restores, 0);
        assert_eq!(repeated, summary);
        assert_eq!(summary.crossings, 1);
    }

    #[test]
    fn a_speculative_engine_is_rewound_to_the_crossing_before_anything_is_published() {
        let mut conservative = MockAnalog::new(2).with_crossings(&[(5, 0), (9, 1)]);
        let mut digital = MockDigital::new(&[], toggled_output);
        Coordinator::new(Options::default())
            .run_to(&mut digital, &mut conservative, 20)
            .unwrap();
        let mut speculative = MockAnalog::new(2)
            .with_crossings(&[(5, 0), (9, 1)])
            .speculative()
            .checkpointable();
        let mut repeat = MockDigital::new(&[], toggled_output);
        Coordinator::new(Options::default())
            .run_to(&mut repeat, &mut speculative, 20)
            .unwrap();
        assert_eq!(
            speculative.advances,
            [(0, 20), (0, 5), (5, 20), (5, 9), (9, 20)]
        );
        assert_eq!(speculative.restores, 2);
        assert_eq!(
            repeat.driven,
            [
                (0, xx()),
                (5, vec![Logic::One, Logic::X]),
                (9, vec![Logic::One, Logic::One])
            ]
        );
        assert_eq!(repeat.driven, digital.driven);
        assert_eq!(speculative.applied, conservative.applied);
    }

    #[test]
    fn a_speculative_engine_without_a_checkpoint_cannot_pass_a_crossing() {
        let mut digital = MockDigital::new(&[], toggled_output);
        let mut analog = MockAnalog::new(1).with_crossings(&[(5, 0)]).speculative();
        let error = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 20)
            .unwrap_err();
        assert_eq!(
            error,
            Error::CrossingPassedWithoutCheckpoint {
                tick_fs: 5,
                reached_fs: 20
            }
        );
    }

    #[test]
    fn a_restore_that_does_not_reproduce_the_crossing_is_an_error() {
        let mut digital = MockDigital::new(&[], toggled_output);
        let mut analog = MockAnalog::new(1)
            .with_crossings(&[(5, 0)])
            .speculative()
            .checkpointable()
            .with_noop_restore();
        let error = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 20)
            .unwrap_err();
        assert_eq!(error, Error::RestoreMismatch { tick_fs: 5 });
    }

    #[test]
    fn a_loop_with_no_stable_state_reports_its_initialisation_limit_at_tick_zero() {
        // An inverter around a comparator that echoes its driver: every
        // solve flips the driver, so no consistent state exists. After the
        // configured number of solves the run fails at tick zero, before
        // any advance.
        let mut digital = MockDigital::new(&[], inverter).with_input(Logic::One);
        let mut analog = MockAnalog::new(1).wired();
        let mut coordinator = Coordinator::new(Options {
            max_initial_solves: NonZeroU32::new(4).unwrap(),
            ..Options::default()
        });
        let error = coordinator
            .run_to(&mut digital, &mut analog, 10)
            .unwrap_err();
        assert_eq!(error, Error::InitialisationLimit { limit: 4 });
        assert_eq!(coordinator.now_fs(), 0);
        assert_eq!(analog.initialised, [zero(), one(), zero(), one()]);
        assert_eq!(
            digital.driven,
            [(0, zero()), (0, one()), (0, zero()), (0, one())]
        );
        assert!(analog.advances.is_empty());

        let mut digital = MockDigital::new(&[], inverter).with_input(Logic::One);
        let mut analog = MockAnalog::new(1).wired();
        let error = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 10)
            .unwrap_err();
        assert_eq!(error, Error::InitialisationLimit { limit: 32 });
        assert_eq!(analog.initialised.len(), 32);
    }

    #[test]
    fn a_comparator_that_changes_a_driver_is_solved_again_until_it_settles() {
        // The digital side drives low until the comparator reads One, and
        // the comparator reads its operating point as One whatever the
        // driver does. The first solve shows the digital side a level it
        // had not seen, which changes its driver, so the initial state is
        // solved again under the new stamp; the second solve changes
        // nothing further. Each tick settles once: tick zero once after its
        // batch, and the stop tick once.
        let drives_low_until_high = |inputs: &[Logic], _: bool| {
            vec![match inputs[0] {
                Logic::One => Logic::One,
                _ => Logic::Zero,
            }]
        };
        let mut digital = MockDigital::new(&[], drives_low_until_high);
        let mut analog = MockAnalog::new(1).starting_at(one());
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 20)
            .unwrap();
        assert_eq!(analog.initialised, [zero(), one()]);
        assert_eq!(analog.applied, [(0, zero()), (0, one())]);
        assert_eq!(digital.driven, [(0, one())]);
        assert_eq!(digital.run, [0, 0, 20]);
        assert_eq!(analog.advances, [(0, 20)]);
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 20,
                stop_reason: StopReason::StopTick,
                commits: 1,
                crossings: 0,
                initial_solves: 2
            }
        );
    }

    #[test]
    fn same_tick_feedback_settles_with_one_exchange() {
        // The buffer feeds the crossing straight back to the driver, and
        // the mock's comparator does not move again: one batch and one
        // settle at the crossing tick carry the whole exchange.
        let mut digital = MockDigital::new(&[], buffer);
        let mut analog = MockAnalog::new(1).with_crossings(&[(10, 0)]);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 20)
            .unwrap();
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 20,
                stop_reason: StopReason::StopTick,
                commits: 2,
                crossings: 1,
                initial_solves: 1
            }
        );
        assert_eq!(digital.driven, [(0, x()), (10, one())]);
        assert_eq!(analog.applied, [(0, x()), (10, one())]);
        assert_eq!(digital.run, [0, 0, 10, 20]);
    }

    #[test]
    fn a_batch_is_applied_before_the_design_events_of_its_tick() {
        // Contract 4.6: a clock edge on the landing tick samples the level
        // the crossing produced, not the one it had before, and the ramp it
        // commands starts at that tick.
        let mut digital = Sampler::new(&[20], 1);
        let mut analog = MockAnalog::new(1).with_crossings(&[(20, 0)]);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 20)
            .unwrap();
        assert_eq!(digital.samples, [(20, one())]);
        assert_eq!(digital.driven, [(0, x()), (20, one())]);
        assert_eq!(analog.applied, [(0, x()), (20, one())]);
        assert_eq!((summary.commits, summary.crossings), (1, 1));
    }

    /// What a clock with an edge at tick 20 sees of a landing at tick 20.
    fn clock_sees(analog: MockAnalog) -> Vec<(u64, Vec<Logic>)> {
        let mut analog = analog;
        let mut digital = Sampler::new(&[20], 2);
        Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 30)
            .unwrap();
        assert_eq!(digital.driven[0], (0, xx()), "tick zero is batched too");
        digital.samples
    }

    #[test]
    fn comparators_that_cross_together_are_both_seen_by_a_clock_at_their_landing() {
        // Contract 4.6, coincident inputs: two watches reach their target
        // sides on one landing at a clock edge, and the clock sees both.
        let both = || vec![Logic::One, Logic::One];
        assert_eq!(
            clock_sees(MockAnalog::new(2).with_crossings(&[(20, 0), (20, 1)])),
            [(20, both())]
        );
        // The set does not depend on the order the engine lists it in.
        assert_eq!(
            clock_sees(MockAnalog::new(2).with_crossings(&[(20, 1), (20, 0)])),
            [(20, both())]
        );
    }

    #[test]
    fn an_engine_that_reports_only_the_lowest_comparator_of_a_landing_loses_the_other() {
        // Negative control for the test above. The coordinator shows the
        // levels the engine reports, so it cannot tell; an engine double
        // that, on the shared landing, reports and applies only comparator 0
        // leaves the clock seeing x on its second input, and the assertion
        // of that test fails on it. Dropping the index from the record alone
        // changes nothing, since the levels come from comparator_levels.
        let seen = clock_sees(
            MockAnalog::new(2)
                .with_crossings(&[(20, 0), (20, 1)])
                .lowest_only(),
        );
        assert_eq!(seen, [(20, vec![Logic::One, Logic::X])]);
        assert_ne!(seen, [(20, vec![Logic::One, Logic::One])]);
    }

    /// A watch on a 0.5 V threshold reading `q`.
    fn side(q: f64) -> WatchSide {
        WatchSide { q, threshold: 0.5 }
    }

    /// Comparator `comparator` changing side at `tick_fs`, from `incoming`
    /// to `outgoing` around a 0.5 V threshold.
    fn jump(tick_fs: u64, comparator: usize, incoming: f64, outgoing: f64) -> Jump {
        Jump {
            tick_fs,
            comparator,
            incoming: side(incoming),
            outgoing: side(outgoing),
        }
    }

    /// A report that reaches `reached_fs` with nothing fired.
    fn at(reached_fs: u64) -> AnalogStep {
        AnalogStep {
            reached_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        }
    }

    #[test]
    fn a_jump_at_an_analog_breakpoint_commits_at_its_tick_and_is_delivered_with_that_batch() {
        // Contract 4.4, "Jumps at breakpoints": the engine's own breakpoint
        // at 20 changes comparator 0's side. The landing commits at 20 as a
        // crossing does, and a clock there samples the level on the right of
        // the jump, in the batch of that tick.
        let mut conservative = MockAnalog::new(1).with_jumps(&[(20, 0)]);
        let mut digital = Sampler::new(&[20], 1);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut conservative, 30)
            .unwrap();
        assert_eq!(conservative.advances, [(0, 20), (20, 30)]);
        assert_eq!(conservative.reports[0].jumps, [jump(20, 0, 0.0, 1.0)]);
        assert!(!conservative.reports[0].right_limit_pending);
        assert_eq!(digital.driven, [(0, x()), (20, one())]);
        assert_eq!(digital.samples, [(20, one())]);
        assert_eq!((summary.commits, summary.crossings), (2, 1));

        // A speculative engine passes the landing, is rewound and re-advances
        // to it; the digital side sees the same batch. With no design event
        // at the landing the proposal runs on to the stop tick.
        let mut speculative = MockAnalog::new(1)
            .with_jumps(&[(20, 0)])
            .speculative()
            .checkpointable();
        let mut repeat = MockDigital::new(&[], buffer);
        let repeated = Coordinator::new(Options::default())
            .run_to(&mut repeat, &mut speculative, 30)
            .unwrap();
        assert_eq!(speculative.advances, [(0, 30), (0, 20), (20, 30)]);
        assert_eq!(speculative.restores, 1);
        assert_eq!(repeat.driven, digital.driven);
        assert_eq!(repeated.commits, summary.commits);
        assert_eq!(repeated.crossings, summary.crossings);

        let mut digital = MockDigital::new(&[], buffer);
        let mut unchecked = MockAnalog::new(1).with_jumps(&[(20, 0)]).speculative();
        let error = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut unchecked, 30)
            .unwrap_err();
        assert_eq!(
            error,
            Error::CrossingPassedWithoutCheckpoint {
                tick_fs: 20,
                reached_fs: 30
            }
        );

        let mut digital = MockDigital::new(&[], buffer);
        let mut unrestorable = MockAnalog::new(1)
            .with_jumps(&[(20, 0)])
            .speculative()
            .checkpointable()
            .with_noop_restore();
        let error = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut unrestorable, 30)
            .unwrap_err();
        assert_eq!(error, Error::RestoreMismatch { tick_fs: 20 });
    }

    #[test]
    fn a_crossing_and_a_jump_on_one_landing_are_consumed_once_each_in_order() {
        // Contract 4.4: a continuous watch fires on the landing at 20, so
        // the engine reports it first with the right limit pending. The
        // coordinator completes the right limit with a call at the same tick
        // before anything is published or the digital side settles, and the
        // clock at 20 sees the final level of both comparators.
        let landing = MockAnalog::new(2)
            .with_crossings(&[(20, 0)])
            .with_jumps(&[(20, 1)])
            .with_pending_at(&[20]);
        let mut analog = landing;
        let mut digital = Sampler::new(&[20], 2);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 30)
            .unwrap();
        assert_eq!(analog.advances, [(0, 20), (20, 20), (20, 30)]);
        assert_eq!(
            analog.reports[0],
            AnalogStep {
                reached_fs: 20,
                crossings: vec![Crossing {
                    tick_fs: 20,
                    comparator: 0
                }],
                jumps: Vec::new(),
                right_limit_pending: true,
            }
        );
        assert_eq!(analog.reports[1].jumps, [jump(20, 1, 0.0, 1.0)]);
        assert!(!analog.reports[1].right_limit_pending);
        let both = vec![Logic::One, Logic::One];
        assert_eq!(digital.driven, [(0, xx()), (20, both.clone())]);
        assert_eq!(digital.samples, [(20, both)]);
        assert_eq!((summary.commits, summary.crossings), (2, 1));

        // A pending right limit with no jump at the breakpoint completes
        // with an empty report, and the landing is delivered once.
        let mut analog = MockAnalog::new(1)
            .with_crossings(&[(20, 0)])
            .with_pending_at(&[20]);
        let mut digital = Sampler::new(&[20], 1);
        Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 30)
            .unwrap();
        assert_eq!(analog.advances, [(0, 20), (20, 20), (20, 30)]);
        assert_eq!(analog.reports[1], at(20));
        assert_eq!(digital.driven, [(0, x()), (20, one())]);

        // A speculative engine is rewound to the landing, reports the
        // continuous phase again, and completes it at the landing tick. With
        // no design event at the landing the proposal runs on to the stop
        // tick, and the batch feeds a buffer that echoes it to the driver.
        let mut analog = MockAnalog::new(2)
            .with_crossings(&[(20, 0)])
            .with_jumps(&[(20, 1)])
            .with_pending_at(&[20])
            .speculative()
            .checkpointable();
        let mut repeat = MockDigital::new(&[], buffer);
        let repeated = Coordinator::new(Options::default())
            .run_to(&mut repeat, &mut analog, 30)
            .unwrap();
        assert_eq!(analog.advances, [(0, 30), (0, 20), (20, 20), (20, 30)]);
        assert_eq!(analog.restores, 1);
        assert_eq!(
            repeat.driven,
            [(0, xx()), (20, vec![Logic::One, Logic::One])]
        );
        assert_eq!((repeated.commits, repeated.crossings), (2, 1));
    }

    #[test]
    fn an_engine_that_drops_the_second_phase_leaves_the_clock_on_the_incoming_level() {
        // Negative control for the test above. An engine double that reports
        // the continuous phase with the right limit pending, but reports and
        // applies nothing on the completion call, leaves the coordinator no
        // way to know: the clock at the landing sees comparator 1 on the
        // incoming level, so the assertion of that test fails on it.
        let mut analog = MockAnalog::new(2)
            .with_crossings(&[(20, 0)])
            .with_jumps(&[(20, 1)])
            .with_pending_at(&[20])
            .dropping_second_phase();
        let mut digital = Sampler::new(&[20], 2);
        Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 30)
            .unwrap();
        let seen = vec![Logic::One, Logic::X];
        assert_eq!(digital.samples, [(20, seen.clone())]);
        assert_ne!(digital.samples, [(20, vec![Logic::One, Logic::One])]);
    }

    #[test]
    fn a_jump_after_the_settle_is_reported_at_the_settled_tick_and_delivered_at_the_next_grid_tick()
    {
        // Contract 4.4, "Jumps after a digital settle", at 1 ps precision:
        // the design's event at 10 ps changes the driver, and comparator 0
        // changes side on the right of it. The engine reports the jump at
        // 10 ps itself, before taking a step, although the proposal ran on
        // to the stop tick. The tick does not settle again, and the level is
        // due at 11 ps.
        let mut digital = MockDigital::new(&[10_000], toggled_output);
        let mut analog = MockAnalog::new(1).with_settle_jump(&[(10_000, 0)]);
        let summary = Coordinator::new(ps(1_000))
            .run_to(&mut digital, &mut analog, 12_000)
            .unwrap();
        assert_eq!(
            analog.advances,
            [
                (0, 10_000),
                (10_000, 12_000),
                (10_000, 11_000),
                (11_000, 12_000)
            ]
        );
        assert_eq!(analog.reports[1].jumps, [jump(10_000, 0, 0.0, 1.0)]);
        assert!(!analog.reports[1].right_limit_pending);
        assert_eq!(analog.applied, [(0, zero()), (10_000, one())]);
        assert_eq!(digital.driven, [(0, x()), (11_000, one())]);
        assert_eq!(digital.run, [0, 0, 10_000, 11_000, 12_000]);
        assert_eq!((summary.commits, summary.crossings), (3, 0));

        // The engine reports one such jump per tick. A second at the same
        // tick is an error, not another settle.
        let mut digital = MockDigital::new(&[10_000], toggled_output);
        let mut analog = MockAnalog::new(1).repeating_settle_jump(&[(10_000, 0)]);
        let error = Coordinator::new(ps(1_000))
            .run_to(&mut digital, &mut analog, 12_000)
            .unwrap_err();
        assert_eq!(error, Error::PhaseRepeated { tick_fs: 10_000 });
        assert_eq!(
            analog.advances,
            [(0, 10_000), (10_000, 12_000), (10_000, 11_000)]
        );
        assert_eq!(digital.run, [0, 0, 10_000]);
    }

    #[test]
    fn a_jump_on_entering_the_first_transient_segment_is_due_at_the_first_tick_after_zero() {
        // Contract 4.4: at startup the settled initial state is the incoming
        // state of the first transient segment. The jump it causes is
        // reported by the first advance, at tick zero, and is due at the
        // first tick after zero: neither lost nor delivered with the
        // tick-zero batch.
        let mut digital = Sampler::new(&[1_000], 1);
        let mut analog = MockAnalog::new(1).with_settle_jump(&[(0, 0)]);
        let summary = Coordinator::new(ps(1_000))
            .run_to(&mut digital, &mut analog, 3_000)
            .unwrap();
        assert_eq!(analog.advances, [(0, 1_000), (0, 1_000), (1_000, 3_000)]);
        assert_eq!(analog.reports[0].jumps, [jump(0, 0, 0.0, 1.0)]);
        assert_eq!(digital.driven, [(0, x()), (1_000, one())]);
        assert_eq!(digital.samples, [(1_000, one())]);
        assert_eq!(summary.final_fs, 3_000);
        assert_eq!((summary.commits, summary.crossings), (2, 0));
    }

    #[test]
    fn a_pending_right_limit_that_never_completes_and_a_repeated_phase_are_errors() {
        // Each report breaks the phase order at the landing at 20, or at the
        // tick the engine returns to. The coordinator reports it at once,
        // after at most the two calls a landing takes, and never retries.
        let crossing = Crossing {
            tick_fs: 20,
            comparator: 0,
        };
        let pending = AnalogStep {
            reached_fs: 20,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: true,
        };
        let cases = [
            (
                MockAnalog::new(1)
                    .with_crossings(&[(20, 0)])
                    .with_pending_at(&[20])
                    .with_completion_override(pending.clone()),
                Error::RightLimitPending { tick_fs: 20 },
            ),
            (
                MockAnalog::new(1)
                    .with_crossings(&[(20, 0)])
                    .with_pending_at(&[20])
                    .with_completion_override(AnalogStep {
                        crossings: vec![crossing],
                        ..at(20)
                    }),
                Error::PhaseRepeated { tick_fs: 20 },
            ),
            (
                MockAnalog::new(1)
                    .with_crossings(&[(20, 0)])
                    .with_pending_at(&[20])
                    .with_completion_override(AnalogStep {
                        jumps: vec![jump(21, 0, 0.0, 1.0)],
                        ..at(20)
                    }),
                Error::CrossingOutside {
                    from_fs: 20,
                    reached_fs: 20,
                    tick_fs: 21,
                },
            ),
            (
                MockAnalog::new(1).with_step_override(pending.clone()),
                Error::RightLimitPending { tick_fs: 20 },
            ),
            (
                MockAnalog::new(1).with_step_override(AnalogStep {
                    jumps: vec![jump(20, 0, 0.0, 1.0)],
                    ..pending.clone()
                }),
                Error::RightLimitPending { tick_fs: 20 },
            ),
            (
                MockAnalog::new(1).with_step_override(AnalogStep {
                    crossings: vec![crossing],
                    jumps: vec![jump(20, 0, 0.0, 1.0)],
                    ..at(20)
                }),
                Error::PhaseRepeated { tick_fs: 20 },
            ),
            (
                MockAnalog::new(1).with_step_override(AnalogStep {
                    jumps: vec![jump(21, 0, 0.0, 1.0)],
                    ..at(20)
                }),
                Error::CrossingOutside {
                    from_fs: 0,
                    reached_fs: 20,
                    tick_fs: 21,
                },
            ),
            (
                MockAnalog::new(1).with_step_override(AnalogStep {
                    jumps: vec![jump(5, 0, 0.0, 1.0)],
                    ..at(0)
                }),
                Error::CrossingOutside {
                    from_fs: 0,
                    reached_fs: 0,
                    tick_fs: 5,
                },
            ),
            (
                MockAnalog::new(1).with_step_override(AnalogStep {
                    crossings: vec![Crossing {
                        tick_fs: 0,
                        comparator: 0,
                    }],
                    jumps: vec![jump(0, 0, 0.0, 1.0)],
                    ..at(0)
                }),
                Error::CrossingOutside {
                    from_fs: 0,
                    reached_fs: 0,
                    tick_fs: 0,
                },
            ),
        ];
        for (analog, expected) in cases {
            let mut analog = analog;
            let mut digital = MockDigital::new(&[], toggled_output);
            let error = Coordinator::new(Options::default())
                .run_to(&mut digital, &mut analog, 100)
                .unwrap_err();
            assert_eq!(error, expected);
            assert!(analog.advances.len() <= 2, "{:?}", analog.advances);
        }
    }

    #[test]
    fn a_landing_between_grid_ticks_is_delivered_at_the_next_grid_tick() {
        // Contract 4.6: 1 ps precision, a clock at 2 ps and a receiver with
        // zero delay. A crossing solved at 1.4 ps or at 1.6 ps lands there,
        // the analog then commits at 2 ps, and the input is applied before
        // the clock samples it: the responding ramp starts at 2 ps. One
        // solved at exactly 2 ps is due there too, the limit included, and
        // one at 2.1 ps waits for the clock at 3 ps.
        let clock_at = |edges: &[u64]| Sampler::new(edges, 1);
        let again = one();
        for (crossing_fs, due_fs, advances, samples) in [
            (
                1_400,
                2_000,
                vec![(0, 2_000), (1_400, 2_000), (2_000, 3_000), (3_000, 4_000)],
                vec![(2_000, again.clone()), (3_000, again.clone())],
            ),
            (
                1_600,
                2_000,
                vec![(0, 2_000), (1_600, 2_000), (2_000, 3_000), (3_000, 4_000)],
                vec![(2_000, again.clone()), (3_000, again.clone())],
            ),
            (
                2_000,
                2_000,
                vec![(0, 2_000), (2_000, 3_000), (3_000, 4_000)],
                vec![(2_000, again.clone()), (3_000, again.clone())],
            ),
            (
                2_100,
                3_000,
                vec![(0, 2_000), (2_000, 3_000), (2_100, 3_000), (3_000, 4_000)],
                vec![(2_000, x()), (3_000, again.clone())],
            ),
        ] {
            let mut digital = clock_at(&[2_000, 3_000]);
            let mut analog = MockAnalog::new(1).with_crossings(&[(crossing_fs, 0)]);
            let summary = Coordinator::new(ps(1_000))
                .run_to(&mut digital, &mut analog, 4_000)
                .unwrap();
            assert_eq!(digital.driven, [(0, x()), (due_fs, one())], "{crossing_fs}");
            assert_eq!(digital.samples, samples, "{crossing_fs}");
            assert_eq!(
                analog.applied.last(),
                Some(&(due_fs, one())),
                "{crossing_fs}"
            );
            assert_eq!(analog.advances, advances, "{crossing_fs}");
            assert_eq!(summary.final_fs, 4_000);
        }

        // A speculative engine passes the 1.4 ps landing, is rewound and
        // re-advances to it; the digital side sees the same batch.
        let mut digital = clock_at(&[2_000, 3_000]);
        let mut analog = MockAnalog::new(1)
            .with_crossings(&[(1_400, 0)])
            .speculative()
            .checkpointable();
        Coordinator::new(ps(1_000))
            .run_to(&mut digital, &mut analog, 4_000)
            .unwrap();
        assert_eq!(digital.driven, [(0, x()), (2_000, one())]);
        assert_eq!(analog.restores, 1);
        assert_eq!(
            analog.advances,
            [
                (0, 2_000),
                (0, 1_400),
                (1_400, 2_000),
                (2_000, 3_000),
                (3_000, 4_000)
            ]
        );

        // With no design event at all, the delivery tick still bounds the
        // horizon, so the level is shown at 2 ps and the clock-free run
        // settles there.
        let mut digital = MockDigital::new(&[], buffer);
        let mut analog = MockAnalog::new(1).with_crossings(&[(1_400, 0)]);
        let summary = Coordinator::new(ps(1_000))
            .run_to(&mut digital, &mut analog, 4_000)
            .unwrap();
        assert_eq!(digital.driven, [(0, x()), (2_000, one())]);
        assert_eq!(analog.applied, [(0, x()), (2_000, one())]);
        assert_eq!(
            analog.advances,
            [(0, 4_000), (1_400, 2_000), (2_000, 4_000)]
        );
        assert_eq!((summary.commits, summary.crossings), (3, 1));
    }

    #[test]
    fn a_digital_event_left_at_or_behind_the_current_tick_is_an_error() {
        let mut digital = MockDigital::new(&[], toggled_output).with_sticky_event(0);
        let mut analog = MockAnalog::new(1);
        let error = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 10)
            .unwrap_err();
        assert_eq!(error, Error::StaleDigitalEvent { tick_fs: 0 });
        assert!(analog.advances.is_empty());
    }

    #[test]
    fn a_digital_event_off_the_precision_grid_is_never_run() {
        // The coordinator runs the digital engine on its grid only. An event
        // between grid ticks is committed on the analog side and then stops
        // the run as an event left behind.
        let mut digital = MockDigital::new(&[1_500], toggled_output);
        let mut analog = MockAnalog::new(1);
        let error = Coordinator::new(ps(1_000))
            .run_to(&mut digital, &mut analog, 4_000)
            .unwrap_err();
        assert_eq!(error, Error::StaleDigitalEvent { tick_fs: 1_500 });
        assert_eq!(analog.advances, [(0, 1_500)]);
        assert!(digital.run.iter().all(|&tick_fs| tick_fs == 0));
    }

    #[test]
    fn a_wakeup_is_one_of_the_ticks_the_horizon_stops_at() {
        let mut digital = MockDigital::new(&[30, 70], toggled_output);
        let mut analog = MockAnalog::new(1)
            .with_crossings(&[(50, 0)])
            .with_wakeup(17, one());
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 100)
            .unwrap();
        assert_eq!(
            analog.advances,
            [(0, 17), (17, 30), (30, 70), (50, 70), (70, 100)]
        );
        assert_eq!(digital.driven, [(0, x()), (17, one()), (50, zero())]);
        assert_eq!(summary.commits, 5);
        assert_eq!(summary.crossings, 1);
    }

    #[test]
    fn a_wakeup_settles_the_digital_feedback_at_its_tick() {
        let mut digital = MockDigital::new(&[], buffer);
        let mut analog = MockAnalog::new(1).with_wakeup(15, one());
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 100)
            .unwrap();
        assert_eq!(analog.advances, [(0, 15), (15, 100)]);
        assert_eq!(digital.driven, [(0, x()), (15, one())]);
        assert_eq!(analog.applied, [(0, x()), (15, one())]);
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 100,
                stop_reason: StopReason::StopTick,
                commits: 2,
                crossings: 0,
                initial_solves: 1
            }
        );
    }

    #[test]
    fn a_wakeup_left_at_or_behind_the_current_tick_is_an_error() {
        let mut digital = MockDigital::new(&[], toggled_output);
        let mut analog = MockAnalog::new(1).with_sticky_wakeup(0);
        let error = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 10)
            .unwrap_err();
        assert_eq!(error, Error::StaleAnalogWakeup { tick_fs: 0 });
        assert!(analog.advances.is_empty());
    }

    #[test]
    fn a_zero_delay_feedback_loop_advances_one_grid_tick_per_change() {
        // At tick zero the inverter and the wire agree on x, so the run
        // starts. The level the wakeup shows at `first` starts a loop that
        // never settles at one tick: the inverter's output at that tick is
        // the wire's level at the next. Under the contract each tick settles
        // once and a change the settle causes is due at the next grid tick,
        // so the loop advances one grid tick per change until the stop tick.
        // It neither hangs nor reports a convergence error, at 1 fs and at
        // 1 ps precision.
        for (precision_fs, first_fs) in [(1, 10), (1_000, 10_000)] {
            let stop_fs = 2 * first_fs;
            let mut digital = MockDigital::new(&[], inverter);
            let mut analog = MockAnalog::new(1).wired().with_wakeup(first_fs, one());
            let summary = Coordinator::new(ps(precision_fs))
                .run_to(&mut digital, &mut analog, stop_fs)
                .unwrap();
            let expected: Vec<(u64, Vec<Logic>)> = (first_fs..=stop_fs)
                .step_by(precision_fs as usize)
                .enumerate()
                .map(|(index, tick_fs)| (tick_fs, if index % 2 == 0 { one() } else { zero() }))
                .collect();
            let mut driven = vec![(0, x())];
            driven.extend(expected);
            assert_eq!(digital.driven, driven, "precision {precision_fs}");
            assert_eq!(analog.initialised, [x()]);
            assert_eq!(
                summary,
                RunSummary {
                    final_fs: stop_fs,
                    stop_reason: StopReason::StopTick,
                    commits: 1 + (stop_fs - first_fs) as usize / precision_fs as usize,
                    crossings: 0,
                    initial_solves: 1
                },
                "precision {precision_fs}"
            );
        }
    }

    #[test]
    fn analog_steps_outside_the_proposed_interval_are_errors() {
        let cases = [
            (
                AnalogStep {
                    reached_fs: 0,
                    crossings: Vec::new(),
                    jumps: Vec::new(),
                    right_limit_pending: false,
                },
                Error::AnalogStoppedOutside {
                    from_fs: 0,
                    until_fs: 100,
                    reached_fs: 0,
                },
            ),
            (
                AnalogStep {
                    reached_fs: 101,
                    crossings: Vec::new(),
                    jumps: Vec::new(),
                    right_limit_pending: false,
                },
                Error::AnalogStoppedOutside {
                    from_fs: 0,
                    until_fs: 100,
                    reached_fs: 101,
                },
            ),
            (
                AnalogStep {
                    reached_fs: 50,
                    crossings: vec![Crossing {
                        tick_fs: 60,
                        comparator: 0,
                    }],
                    jumps: Vec::new(),
                    right_limit_pending: false,
                },
                Error::CrossingOutside {
                    from_fs: 0,
                    reached_fs: 50,
                    tick_fs: 60,
                },
            ),
            (
                AnalogStep {
                    reached_fs: 50,
                    crossings: vec![
                        Crossing {
                            tick_fs: 50,
                            comparator: 0,
                        },
                        Crossing {
                            tick_fs: 0,
                            comparator: 1,
                        },
                    ],
                    jumps: Vec::new(),
                    right_limit_pending: false,
                },
                Error::CrossingOutside {
                    from_fs: 0,
                    reached_fs: 50,
                    tick_fs: 0,
                },
            ),
        ];
        for (step, expected) in cases {
            let mut digital = MockDigital::new(&[], toggled_output);
            let mut analog = MockAnalog::new(2).with_step_override(step.clone());
            let error = Coordinator::new(Options::default())
                .run_to(&mut digital, &mut analog, 100)
                .unwrap_err();
            assert_eq!(error, expected, "{step:?}");
        }
    }

    #[test]
    fn run_to_resumes_from_the_committed_tick_and_ignores_a_past_stop() {
        let mut digital = MockDigital::new(&[30], toggled_output);
        let mut analog = MockAnalog::new(1);
        let mut coordinator = Coordinator::new(Options::default());
        assert_eq!(coordinator.now_fs(), 0);
        let first = coordinator.run_to(&mut digital, &mut analog, 10).unwrap();
        let past = coordinator.run_to(&mut digital, &mut analog, 5).unwrap();
        let rest = coordinator.run_to(&mut digital, &mut analog, 40).unwrap();
        assert_eq!(
            first,
            RunSummary {
                final_fs: 10,
                stop_reason: StopReason::StopTick,
                commits: 1,
                crossings: 0,
                initial_solves: 1
            }
        );
        assert_eq!(
            past,
            RunSummary {
                final_fs: 10,
                stop_reason: StopReason::StopTick,
                commits: 0,
                crossings: 0,
                initial_solves: 0
            }
        );
        assert_eq!(
            rest,
            RunSummary {
                final_fs: 40,
                stop_reason: StopReason::StopTick,
                commits: 2,
                crossings: 0,
                initial_solves: 0
            }
        );
        assert_eq!(analog.advances, [(0, 10), (10, 30), (30, 40)]);
        assert_eq!(coordinator.now_fs(), 40);
        // The run is initialised once, and each committed tick is settled
        // once: a later call resumes without settling its resume tick.
        assert_eq!(analog.initialised, [zero()]);
        assert_eq!(digital.run, [0, 0, 10, 30, 40]);
    }

    #[test]
    fn finish_on_the_stop_tick_completes_the_exchange_and_is_permanent() {
        let mut digital = MockDigital::new(&[10, 20], toggled_output);
        // Two settles at zero, then a crossing and a clock edge at 10.
        digital.finish = Some((3, 10));
        let mut analog = MockAnalog::new(1).with_crossings(&[(10, 0)]);
        let mut coordinator = Coordinator::new(Options::default());
        let run = coordinator.run_to(&mut digital, &mut analog, 10).unwrap();
        assert_eq!(run.stop_reason, StopReason::DesignFinished);
        assert_eq!(run.final_fs, 10);
        assert_eq!(run.crossings, 1);
        assert_eq!(digital.driven, [(0, x()), (10, one())]);
        assert_eq!(analog.applied, [(0, zero()), (10, one())]);

        // Even querying the next horizon would now report stale events.
        digital.sticky_event = Some(10);
        analog.sticky_wakeup = Some(10);
        let later = coordinator.run_to(&mut digital, &mut analog, 30).unwrap();
        assert_eq!(
            later,
            RunSummary {
                commits: 0,
                crossings: 0,
                initial_solves: 0,
                ..run
            }
        );
        assert_eq!(digital.run, [0, 0, 10]);
        assert_eq!(analog.advances, [(0, 10)]);
        assert_eq!(digital.events, [20]);
    }

    #[test]
    fn finish_during_initial_feedback_solves_the_final_stamp() {
        let mut digital = MockDigital::new(&[5], buffer).with_input(Logic::One);
        digital.finish = Some((2, 0));
        let mut analog = MockAnalog::new(1);
        let run = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 10)
            .unwrap();
        assert_eq!(run.stop_reason, StopReason::DesignFinished);
        assert_eq!((run.final_fs, run.initial_solves), (0, 2));
        assert_eq!(analog.initialised, [one(), x()]);
        assert_eq!(digital.run, [0, 0]);
        assert!(analog.advances.is_empty());
    }

    #[test]
    fn finish_must_match_the_landing_tick() {
        for tick_fs in [9, 11] {
            let mut digital = MockDigital::new(&[10], toggled_output);
            digital.finish = Some((3, tick_fs));
            let mut analog = MockAnalog::new(1);
            let mut coordinator = Coordinator::new(Options::default());
            assert_eq!(
                coordinator.run_to(&mut digital, &mut analog, 20),
                Err(Error::FinishTickMismatch {
                    expected_fs: 10,
                    tick_fs
                })
            );
            assert_eq!(coordinator.now_fs(), 0);
            assert_eq!(analog.applied, [(0, zero())]);
        }
    }

    /// A digital engine that fails settles its tick and nothing after it:
    /// the coordinator reports the failure with the last committed tick,
    /// shows the analog side none of the outputs the engine would have
    /// driven, and stops there, during the run and at tick zero.
    #[test]
    fn a_digital_failure_ends_the_run_before_anything_it_settled_is_applied() {
        // Tick zero settles twice: the engine starts shown an empty vector.
        let cases = [
            (3, Some(0), 10, "digital engine failed to settle 10 fs after last committed tick 0 fs: lost at settle 3"),
            (2, None, 0, "digital engine failed to settle 0 fs before the initial state was committed: lost at settle 2"),
        ];
        for (settle, committed, tick_fs, message) in cases {
            let mut digital = MockDigital::new(&[10, 20], toggled_output)
                .failing_at(settle, DigitalFailureKind::Exited);
            let mut analog = MockAnalog::new(1);
            let error = Coordinator::new(Options::default())
                .run_to(&mut digital, &mut analog, 20)
                .unwrap_err();
            assert_eq!(
                error,
                Error::DigitalFailure {
                    last_committed_fs: committed,
                    failure: DigitalFailure {
                        kind: DigitalFailureKind::Exited,
                        tick_fs,
                        diagnosis: format!("lost at settle {settle}"),
                    },
                }
            );
            assert_eq!(error.to_string(), message);
            assert_eq!(digital.run.len(), settle);
            // The toggling design would have driven One at 10 fs.
            assert!(analog.applied.iter().all(|&(at_fs, _)| at_fs < 10));
            assert!(analog
                .advances
                .iter()
                .all(|&(_, until_fs)| until_fs <= tick_fs));
        }
    }

    #[test]
    fn failure_on_the_first_advance_reports_a_committed_zero() {
        let mut digital = MockDigital::new(&[], toggled_output);
        let mut analog = MockAnalog::new(1);
        analog.fail_advance = Some((0, 10));
        assert_eq!(
            Coordinator::new(Options::default()).run_to(&mut digital, &mut analog, 10),
            Err(Error::AnalogFailure {
                last_committed_fs: Some(0),
                diagnosis: "solver stalled on 0..10".to_owned(),
            })
        );
    }

    #[test]
    fn failures_after_an_off_grid_landing_report_the_last_exchange() {
        for (from_fs, until_fs) in [(17, 20), (17, 18), (18, 18)] {
            let mut digital = MockDigital::new(&[10, 20], toggled_output);
            let mut analog = MockAnalog::new(1)
                .with_crossings(&[(17, 0), (18, 0)])
                .with_pending_at(&[18])
                .speculative()
                .checkpointable();
            analog.fail_advance = Some((from_fs, until_fs));
            let mut coordinator = Coordinator::new(ps(10));
            assert_eq!(
                coordinator.run_to(&mut digital, &mut analog, 20),
                Err(Error::AnalogFailure {
                    last_committed_fs: Some(10),
                    diagnosis: format!("solver stalled on {from_fs}..{until_fs}"),
                })
            );
            assert_eq!(coordinator.now_fs(), 17);
            assert_eq!(digital.run, [0, 0, 10]);
            assert_eq!(digital.driven, [(0, x())]);
        }
    }

    #[test]
    fn a_failed_retry_or_right_limit_keeps_the_previous_commit() {
        for (from_fs, until_fs) in [(4, 7), (7, 7)] {
            let mut digital = MockDigital::new(&[4], toggled_output);
            let mut analog = MockAnalog::new(1)
                .with_crossings(&[(7, 0)])
                .with_pending_at(&[7])
                .speculative()
                .checkpointable();
            analog.fail_advance = Some((from_fs, until_fs));
            let mut coordinator = Coordinator::new(Options::default());
            assert_eq!(
                coordinator.run_to(&mut digital, &mut analog, 10),
                Err(Error::AnalogFailure {
                    last_committed_fs: Some(4),
                    diagnosis: format!("solver stalled on {from_fs}..{until_fs}"),
                })
            );
            assert_eq!(analog.restores, 1);
            assert_eq!(coordinator.now_fs(), 4);
            assert_eq!(digital.run, [0, 0, 4]);
        }
    }

    #[test]
    fn events_on_the_stop_tick_run_and_later_events_wait() {
        let mut digital = MockDigital::new(&[100, 150], toggled_output);
        let mut analog = MockAnalog::new(1);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 100)
            .unwrap();
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 100,
                stop_reason: StopReason::StopTick,
                commits: 1,
                crossings: 0,
                initial_solves: 1
            }
        );
        assert_eq!(digital.outputs(), one());
        assert_eq!(digital.next_event_fs(), Some(150));
    }

    #[test]
    fn an_undelivered_change_survives_into_the_next_call() {
        // A level shown at an off-grid landing waits for its delivery tick
        // even when the stop comes first.
        let mut digital = MockDigital::new(&[], buffer);
        let mut analog = MockAnalog::new(1).with_crossings(&[(1_400, 0)]);
        let mut coordinator = Coordinator::new(ps(1_000));
        let first = coordinator
            .run_to(&mut digital, &mut analog, 1_500)
            .unwrap();
        assert_eq!(first.final_fs, 1_500);
        assert_eq!(digital.driven, [(0, x())]);
        assert_eq!(analog.applied, [(0, x())]);
        let rest = coordinator
            .run_to(&mut digital, &mut analog, 2_500)
            .unwrap();
        assert_eq!(rest.final_fs, 2_500);
        assert_eq!(digital.driven, [(0, x()), (2_000, one())]);
        assert_eq!(analog.applied, [(0, x()), (2_000, one())]);
        assert_eq!(
            analog.advances,
            [(0, 1_500), (1_400, 1_500), (1_500, 2_000), (2_000, 2_500)]
        );
    }

    #[test]
    fn errors_name_their_ticks() {
        let cases = [
            (
                Error::InitialisationLimit { limit: 4 },
                "initial state at tick 0 fs did not settle within 4 initialisation solves",
            ),
            (
                Error::CrossingPassedWithoutCheckpoint {
                    tick_fs: 5,
                    reached_fs: 20,
                },
                "analog engine passed the crossing at 5 fs up to 20 fs without offering a checkpoint",
            ),
            (
                Error::StaleAnalogWakeup { tick_fs: 7 },
                "analog engine still schedules a wakeup at 7 fs, at or before the tick it is at",
            ),
            (
                Error::RightLimitPending { tick_fs: 20 },
                "analog engine left the right limit at 20 fs pending where no completion call can follow",
            ),
            (
                Error::PhaseRepeated { tick_fs: 20 },
                "analog engine reported a phase of the landing at 20 fs twice, or two phases in one report",
            ),
        ];
        for (error, message) in cases {
            assert_eq!(error.to_string(), message);
        }
    }
}
