//! Deterministic mixed-signal synchronization coordinator. All times are
//! integer femtoseconds.
//!
//! A [`DigitalEngine`] is an event-driven kernel that runs to a tick; an
//! [`AnalogEngine`] is a continuous-time kernel that integrates over an
//! interval and watches comparators. The [`Coordinator`] drives both so that
//! neither passes a tick at which the other must see a change, following the
//! conservative lockstep of Accellera Verilog-AMS cosimulation: the analog
//! solution never integrates past the next digital event, and an analog event
//! at a comparator crossing becomes a digital event at that time.
//!
//! - **Horizon.** From the committed tick, the coordinator proposes the
//!   interval ending at the earliest of the next digital event, the analog
//!   engine's next wakeup, the earliest registered breakpoint and the
//!   requested stop tick.
//! - **Interruption.** A comparator crossing inside the proposal interrupts
//!   it: the crossing tick becomes the committed tick, ahead of any later
//!   digital event.
//! - **Receiver timers.** A receiver's glitch or grace expiry changes a
//!   comparator level at a tick of its own. The analog engine reports the
//!   armed deadline as its next wakeup, so the coordinator commits that tick
//!   and the change, with the digital feedback it causes, settles there
//!   before either engine advances. A sample cancels or moves the timer, and
//!   the next horizon reads the new deadline.
//! - **Conservative and speculative engines.** An engine without checkpoints
//!   stops at the first crossing. An engine with checkpoints may instead run
//!   to the end of the proposal and report the crossing it passed; the
//!   coordinator restores the checkpoint taken at the interval start,
//!   re-advances to the crossing, and only then publishes boundary updates.
//! - **Rounding.** A fractional crossing time is committed at
//!   [`commit_tick`], the smallest integer tick at or after it.
//! - **Shared endpoints.** A crossing, a digital event and a breakpoint on
//!   the same tick are committed once and resolved in one delta loop.
//! - **Delta iteration.** At a committed tick, boundary values are exchanged
//!   until neither side changes, or until [`Error::ConvergenceLimit`]. Level
//!   changes the analog side produces in order on one tick, such as a timer
//!   expiry followed by the sample at that same tick, each reach the digital
//!   side as an event of their own.
//! - **Initialisation.** Before the first advance, the coordinator brings
//!   both engines to one consistent state at tick zero, in the order
//!   [section 4.5 of the co-simulation
//!   contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#45-initialisation-d8)
//!   fixes: the digital side settles tick zero, every driver takes the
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
use std::num::NonZeroU32;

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

/// A comparator threshold crossing found while advancing an analog engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crossing {
    /// Committed tick of the crossing, already rounded by [`commit_tick`].
    pub tick_fs: u64,
    /// Index of the comparator that crossed. When several comparators cross
    /// on one tick, an engine reports the lowest index.
    pub comparator: usize,
}

/// Where an [`AnalogEngine::advance`] stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AnalogStep {
    /// Tick of the analog solution when `advance` returns.
    pub reached_fs: u64,
    /// The first crossing strictly after the interval start, if there was one.
    pub crossing: Option<Crossing>,
}

/// An event-driven digital kernel behind a four-state logic boundary.
///
/// A fresh engine sits at tick 0. Every timestamp is in integer femtoseconds,
/// and the coordinator only calls [`Self::run_until`] with non-decreasing
/// ticks. The engine owns two boundary vectors: the outputs it drives onto
/// the analog side, read by [`Self::outputs`], and the inputs the analog
/// side drives onto it, written by [`Self::drive_inputs`].
pub trait DigitalEngine {
    /// Timestamp of the earliest scheduled event, or `None` when none is
    /// scheduled.
    fn next_event_fs(&self) -> Option<u64>;

    /// Run every event with a timestamp at or before `until_fs`, including
    /// events that processing schedules at `until_fs` itself, and leave the
    /// engine at `until_fs`. On return the next event is strictly later than
    /// `until_fs`; the coordinator reports an engine that leaves one behind
    /// with [`Error::StaleDigitalEvent`].
    ///
    /// Whenever an output starts a transition, request the ticks at which the
    /// analog solution must place a time point, the edge itself and every
    /// later corner of its waveform, by calling `request_breakpoint`.
    fn run_until(&mut self, until_fs: u64, request_breakpoint: impl FnMut(u64));

    /// Deliver the logic levels the analog side drives onto the inputs, as
    /// events at `at_fs`, the tick the engine is at. The coordinator calls
    /// this only when the vector differs from the last one delivered. One
    /// tick can carry several, in the order the analog side produced them,
    /// and the engine runs between them.
    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]);

    /// The logic level driven onto each boundary output at the engine's
    /// current tick.
    fn outputs(&self) -> Vec<Logic>;
}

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
    /// the proposed interval `(from_fs, until_fs]`.
    ///
    /// An engine without checkpoints stops at the first comparator crossing
    /// inside the interval and reports it, leaving its solution at the
    /// crossing tick. An engine that offers checkpoints may instead run to
    /// `until_fs` and report the first crossing it passed; the coordinator
    /// rewinds it with [`Self::restore`] before publishing anything. Either
    /// way, a comparator already past its threshold at `from_fs` is not a new
    /// crossing, the crossing tick is [`commit_tick`] of the refined crossing
    /// time, and every returned tick lies in `(from_fs, until_fs]`.
    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogStep;

    /// Register a tick at which the analog solution must place a time point
    /// exactly, because a driven output changes there. The coordinator never
    /// proposes an interval ending after the earliest registered breakpoint,
    /// so an [`Self::advance`] that completes lands on it. A registration at
    /// or before the current tick is already satisfied.
    fn add_breakpoint(&mut self, at_fs: u64);

    /// Apply new digital output levels at `at_fs`, the tick the engine is at,
    /// starting the driven transitions there. The levels the digital side
    /// settles at tick zero arrive through [`Self::initialize`] instead.
    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]);

    /// The logic level of each comparator at the engine's current tick, in
    /// index order. After [`Self::initialize`] these are the regions at the
    /// solved initial point.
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
    /// tick zero. The coordinator reads [`Self::comparator_levels`] after
    /// each call and never [`Self::take_level_change`], so an engine reports
    /// its receivers' regions there and queues no level change of its own.
    /// Breakpoints the digital side requests while settling tick zero stay
    /// registered, so the end of a ramp that a static stamp makes needless
    /// only costs a point.
    ///
    /// The default forwards to [`Self::apply_outputs`] at tick 0, which is
    /// what an engine without an operating point wants: its drivers start
    /// their transitions at tick zero from the state it was built with, as
    /// every run did before tick zero was initialised, and its receivers
    /// keep whatever levels they hold. An engine that solves an operating
    /// point overrides it, and so does one with drivers that prescribes its
    /// initial conditions: the levels then become static stamps without a
    /// solve.
    fn initialize(&mut self, outputs: &[Logic]) {
        self.apply_outputs(0, outputs);
    }

    /// The tick at which a timer inside the engine next changes a comparator
    /// level without an advance of its own, such as a receiver's glitch or
    /// grace expiry, or `None` when none is armed.
    ///
    /// The coordinator never proposes an interval ending after it, so the
    /// change lands on a committed tick and the digital feedback it causes
    /// settles there. An engine that samples a receiver reports the deadline
    /// of its current timer, since a sample can cancel it or move it, and the
    /// coordinator reads it again for every horizon. A wakeup at or before
    /// the engine's current tick is reported with
    /// [`Error::StaleAnalogWakeup`].
    fn next_wakeup_fs(&self) -> Option<u64> {
        None
    }

    /// Remove and return the next comparator level change at the engine's
    /// current tick that the digital side has not been shown, oldest first,
    /// or `None` when only the level [`Self::comparator_levels`] reports is
    /// left.
    ///
    /// A receiver whose timer expires at the tick of a sample that changes
    /// its output again emits two changes on one tick. An engine that owns
    /// one queues every level it emits; the coordinator shows each to the
    /// digital side as an event of its own, in order, before comparing the
    /// final level, so a pulse back to the previous level is not lost.
    fn take_level_change(&mut self) -> Option<Vec<Logic>> {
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

/// Coordinator limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Options {
    /// Largest number of delta iterations allowed at one tick before the
    /// coordinator reports [`Error::ConvergenceLimit`].
    pub max_deltas: NonZeroU32,
    /// Largest number of initial-state solves allowed at tick zero before
    /// the coordinator reports [`Error::InitialisationLimit`].
    pub max_initial_solves: NonZeroU32,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            max_deltas: NonZeroU32::new(32).expect("32 is nonzero"),
            max_initial_solves: NonZeroU32::new(32).expect("32 is nonzero"),
        }
    }
}

/// What one [`Coordinator::run_to`] call did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RunSummary {
    /// Tick both engines are at on return.
    pub final_fs: u64,
    /// Ticks committed in this call, one per analog advance.
    pub commits: usize,
    /// Commits caused by a comparator crossing.
    pub crossings: usize,
    /// Largest number of delta iterations spent at one tick in this call.
    pub max_deltas: u32,
    /// Initial-state solves at tick zero in this call: none in a call after
    /// the one that initialised the run.
    pub initial_solves: u32,
}

/// Coordinator and engine contract failures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The boundary exchange at `tick_fs` still changed after `limit` delta
    /// iterations.
    ConvergenceLimit {
        /// Tick at which the boundary failed to settle.
        tick_fs: u64,
        /// The [`Options::max_deltas`] in force.
        limit: u32,
    },
    /// The initial state at tick zero still changed a driver's stamp after
    /// `limit` solves, so the run has no consistent state to start from.
    InitialisationLimit {
        /// The [`Options::max_initial_solves`] in force.
        limit: u32,
    },
    /// [`AnalogEngine::advance`] stopped at `reached_fs`, outside the
    /// proposed interval from `from_fs` (exclusive) to `until_fs`.
    AnalogStoppedOutside {
        /// Interval start.
        from_fs: u64,
        /// Interval end.
        until_fs: u64,
        /// Where the engine stopped.
        reached_fs: u64,
    },
    /// [`AnalogEngine::advance`] reported a crossing at `tick_fs`, outside
    /// the traversed interval from `from_fs` (exclusive) to `reached_fs`.
    CrossingOutside {
        /// Interval start.
        from_fs: u64,
        /// Where the engine stopped.
        reached_fs: u64,
        /// Reported crossing tick.
        tick_fs: u64,
    },
    /// The engine ran past the crossing at `tick_fs` to `reached_fs` without
    /// offering a checkpoint to rewind with.
    CrossingPassedWithoutCheckpoint {
        /// Crossing that was passed.
        tick_fs: u64,
        /// Where the engine stopped.
        reached_fs: u64,
    },
    /// After a restore, the repeated advance did not reproduce the crossing
    /// at `tick_fs`.
    RestoreMismatch {
        /// Crossing that was not reproduced.
        tick_fs: u64,
    },
    /// [`DigitalEngine::run_until`] left an event at `tick_fs`, at or before
    /// the tick it ran to.
    StaleDigitalEvent {
        /// Tick of the leftover event.
        tick_fs: u64,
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
            Self::ConvergenceLimit { tick_fs, limit } => write!(
                f,
                "boundary state at tick {tick_fs} fs did not settle within {limit} delta iterations"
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
                "analog engine reported a crossing at {tick_fs} fs, outside the traversed interval ({from_fs}, {reached_fs}] fs"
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
                "analog engine did not reproduce the crossing at {tick_fs} fs after a restore"
            ),
            Self::StaleDigitalEvent { tick_fs } => write!(
                f,
                "digital engine still schedules an event at {tick_fs} fs, at or before the tick it has run to"
            ),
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
    initialised: bool,
    pending_breakpoints: BTreeSet<u64>,
    outputs: Vec<Logic>,
    levels: Vec<Logic>,
}

impl Coordinator {
    /// Start at tick 0 under `options`.
    pub fn new(options: Options) -> Self {
        Self {
            options,
            now_fs: 0,
            initialised: false,
            pending_breakpoints: BTreeSet::new(),
            outputs: Vec::new(),
            levels: Vec::new(),
        }
    }

    /// The tick both engines were last left at.
    pub fn now_fs(&self) -> u64 {
        self.now_fs
    }

    /// Run both engines to `stop_fs`, never stepping either past the earliest
    /// digital event, analog wakeup, analog crossing or registered breakpoint
    /// on the way.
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
            commits: 0,
            crossings: 0,
            max_deltas: 0,
            initial_solves: 0,
        };
        if stop_fs <= self.now_fs {
            return Ok(summary);
        }
        if self.initialised {
            summary.max_deltas = self.settle(digital, analog, self.now_fs)?;
        } else {
            summary.initial_solves = self.initialise(digital, analog)?;
            self.initialised = true;
        }
        committed(digital, analog)?;
        while self.now_fs < stop_fs {
            let horizon_fs = self.horizon_fs(digital, analog, stop_fs)?;
            let from_fs = self.now_fs;
            let checkpoint = analog.checkpoint();
            let step = analog.advance(from_fs, horizon_fs);
            if step.reached_fs <= from_fs || step.reached_fs > horizon_fs {
                return Err(Error::AnalogStoppedOutside {
                    from_fs,
                    until_fs: horizon_fs,
                    reached_fs: step.reached_fs,
                }
                .into());
            }
            let crossing = match step.crossing {
                Some(crossing)
                    if crossing.tick_fs <= from_fs || crossing.tick_fs > step.reached_fs =>
                {
                    return Err(Error::CrossingOutside {
                        from_fs,
                        reached_fs: step.reached_fs,
                        tick_fs: crossing.tick_fs,
                    }
                    .into());
                }
                crossing => crossing,
            };
            let commit_fs = match crossing {
                Some(crossing) if crossing.tick_fs < step.reached_fs => {
                    match checkpoint {
                        Some(checkpoint) => {
                            analog.restore(checkpoint);
                            let again = analog.advance(from_fs, crossing.tick_fs);
                            if again.reached_fs != crossing.tick_fs
                                || again.crossing != Some(crossing)
                            {
                                return Err(Error::RestoreMismatch {
                                    tick_fs: crossing.tick_fs,
                                }
                                .into());
                            }
                        }
                        None => {
                            return Err(Error::CrossingPassedWithoutCheckpoint {
                                tick_fs: crossing.tick_fs,
                                reached_fs: step.reached_fs,
                            }
                            .into());
                        }
                    }
                    crossing.tick_fs
                }
                Some(crossing) => crossing.tick_fs,
                None => step.reached_fs,
            };
            self.now_fs = commit_fs;
            summary.commits += 1;
            summary.crossings += usize::from(crossing.is_some());
            while self
                .pending_breakpoints
                .first()
                .is_some_and(|&at_fs| at_fs <= commit_fs)
            {
                self.pending_breakpoints.pop_first();
            }
            let deltas = self.settle(digital, analog, commit_fs)?;
            summary.max_deltas = summary.max_deltas.max(deltas);
            committed(digital, analog)?;
        }
        summary.final_fs = self.now_fs;
        Ok(summary)
    }

    /// Bring both engines to one consistent state at tick zero and return
    /// the number of initial-state solves it took, in the order
    /// [section 4.5 of the co-simulation
    /// contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#45-initialisation-d8)
    /// fixes: the digital side settles tick zero on its own; every driver
    /// takes the settled value of its port as a static stamp; the analog
    /// engine solves the initial state; the receivers' regions are compared
    /// with the inputs the digital side already sees and any change settles
    /// as one batch; and the last three steps repeat while that changed any
    /// driver's port.
    fn initialise<D: DigitalEngine, A: AnalogEngine>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
    ) -> Result<u32, Error> {
        let limit = self.options.max_initial_solves.get();
        self.run_digital(digital, analog, 0);
        let mut solves = 0;
        loop {
            self.outputs = digital.outputs();
            analog.initialize(&self.outputs);
            solves += 1;
            let levels = analog.comparator_levels();
            if levels != self.levels {
                self.levels = levels;
                digital.drive_inputs(0, &self.levels);
                self.run_digital(digital, analog, 0);
            }
            if digital.outputs() == self.outputs {
                return Ok(solves);
            }
            if solves >= limit {
                return Err(Error::InitialisationLimit { limit });
            }
        }
    }

    /// Run the digital side to `now_fs` and register a breakpoint for every
    /// tick its outputs request there or later.
    fn run_digital<D: DigitalEngine, A: AnalogEngine>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
        now_fs: u64,
    ) {
        digital.run_until(now_fs, |at_fs| {
            if at_fs <= now_fs || self.pending_breakpoints.insert(at_fs) {
                analog.add_breakpoint(at_fs);
            }
        });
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
        Ok(horizon_fs)
    }

    /// Exchange boundary values at `now_fs` until neither side changes. Each
    /// level change the analog side has not shown yet is delivered first and
    /// in order; only then is the level it reports now compared.
    fn settle<D: DigitalEngine, A: AnalogEngine>(
        &mut self,
        digital: &mut D,
        analog: &mut A,
        now_fs: u64,
    ) -> Result<u32, Error> {
        let limit = self.options.max_deltas.get();
        let mut deltas = 0;
        let mut levels_stale = true;
        loop {
            self.run_digital(digital, analog, now_fs);
            let mut changed = false;
            let outputs = digital.outputs();
            if outputs != self.outputs {
                self.outputs = outputs;
                analog.apply_outputs(now_fs, &self.outputs);
                levels_stale = true;
                changed = true;
            }
            if !levels_stale {
                return Ok(deltas);
            }
            if deltas >= limit {
                return Err(Error::ConvergenceLimit {
                    tick_fs: now_fs,
                    limit,
                });
            }
            match analog.take_level_change() {
                Some(levels) => {
                    self.levels = levels;
                    digital.drive_inputs(now_fs, &self.levels);
                    changed = true;
                }
                None => {
                    levels_stale = false;
                    let levels = analog.comparator_levels();
                    if levels != self.levels {
                        self.levels = levels;
                        digital.drive_inputs(now_fs, &self.levels);
                        changed = true;
                    }
                }
            }
            if changed {
                deltas += 1;
            }
        }
    }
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

    fn toggle(level: Logic) -> Logic {
        match level {
            Logic::One => Logic::Zero,
            _ => Logic::One,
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

    /// Runs the given events in order, flipping `fired` at each one. The
    /// outputs are `combine(inputs, fired)`; whenever they change, the tick
    /// and, with a ramp, its completion are requested as breakpoints.
    #[derive(Debug)]
    struct MockDigital {
        events: Vec<u64>,
        sticky_event: Option<u64>,
        fired: bool,
        inputs: Vec<Logic>,
        outputs: Vec<Logic>,
        combine: Combine,
        ramp_fs: u64,
        run: Vec<u64>,
        driven: Vec<(u64, Vec<Logic>)>,
    }

    impl MockDigital {
        fn new(events: &[u64], combine: Combine) -> Self {
            let inputs = vec![Logic::X];
            Self {
                events: events.to_vec(),
                sticky_event: None,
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
    }

    impl DigitalEngine for MockDigital {
        fn next_event_fs(&self) -> Option<u64> {
            match (self.events.first().copied(), self.sticky_event) {
                (Some(event), Some(sticky)) => Some(event.min(sticky)),
                (event, sticky) => event.or(sticky),
            }
        }

        fn run_until(&mut self, until_fs: u64, mut request_breakpoint: impl FnMut(u64)) {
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
        }

        fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
            self.driven.push((at_fs, inputs.to_vec()));
            self.inputs = inputs.to_vec();
        }

        fn outputs(&self) -> Vec<Logic> {
            self.outputs.clone()
        }
    }

    #[derive(Debug, Clone, PartialEq, Eq)]
    struct AnalogState {
        time_fs: u64,
        levels: Vec<Logic>,
        outputs: Vec<Logic>,
        wakeup: Option<(u64, Vec<Vec<Logic>>)>,
        unshown: Vec<Vec<Logic>>,
    }

    /// Toggles comparator `comparator` at each `(tick, comparator)` crossing.
    /// A conservative engine stops at the first crossing inside the proposal;
    /// a speculative one runs to the proposal's end. `advances` records every
    /// proposal `(from, until)`.
    #[derive(Debug)]
    struct MockAnalog {
        state: AnalogState,
        crossings: Vec<(u64, usize)>,
        wired: bool,
        speculative: bool,
        checkpointable: bool,
        restore_noop: bool,
        step_override: Option<AnalogStep>,
        sticky_wakeup: Option<u64>,
        endless_changes: bool,
        advances: Vec<(u64, u64)>,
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
                    unshown: Vec::new(),
                },
                crossings: Vec::new(),
                wired: false,
                speculative: false,
                checkpointable: false,
                restore_noop: false,
                step_override: None,
                sticky_wakeup: None,
                endless_changes: false,
                advances: Vec::new(),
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

        fn with_step_override(mut self, step: AnalogStep) -> Self {
            self.step_override = Some(step);
            self
        }

        fn with_noop_restore(mut self) -> Self {
            self.restore_noop = true;
            self
        }

        /// Arm a timer at `tick_fs` that shows the nonempty `levels` in order
        /// once the engine reaches it, as a receiver's expiry followed by a
        /// sample at the same tick does. Its last level is the level left.
        fn with_wakeup(mut self, tick_fs: u64, levels: Vec<Vec<Logic>>) -> Self {
            self.state.wakeup = Some((tick_fs, levels));
            self
        }

        fn with_sticky_wakeup(mut self, tick_fs: u64) -> Self {
            self.sticky_wakeup = Some(tick_fs);
            self
        }

        fn with_endless_changes(mut self) -> Self {
            self.endless_changes = true;
            self
        }
    }

    impl AnalogEngine for MockAnalog {
        type Checkpoint = AnalogState;

        fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogStep {
            self.advances.push((from_fs, until_fs));
            if let Some(step) = self.step_override.take() {
                return step;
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
            let mut stop_fs = if self.speculative || hits.is_empty() {
                until_fs
            } else {
                hits[0].tick_fs
            };
            if let Some((tick_fs, _)) = self
                .state
                .wakeup
                .as_ref()
                .filter(|(tick_fs, _)| *tick_fs > self.state.time_fs && *tick_fs <= until_fs)
            {
                stop_fs = stop_fs.min(*tick_fs);
            }
            if !self.wired {
                for crossing in hits.iter().filter(|c| c.tick_fs <= stop_fs) {
                    let level = &mut self.state.levels[crossing.comparator];
                    *level = toggle(*level);
                }
            }
            if self
                .state
                .wakeup
                .as_ref()
                .is_some_and(|(tick_fs, _)| *tick_fs == stop_fs)
            {
                let (_, levels) = self.state.wakeup.take().expect("armed a line above");
                self.state.levels = levels.last().cloned().expect("a wakeup shows a level");
                self.state.unshown.extend(levels);
            }
            self.state.time_fs = stop_fs;
            AnalogStep {
                reached_fs: stop_fs,
                crossing: hits.first().copied(),
            }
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

        fn take_level_change(&mut self) -> Option<Vec<Logic>> {
            if self.endless_changes {
                return Some(x());
            }
            (!self.state.unshown.is_empty()).then(|| self.state.unshown.remove(0))
        }

        fn add_breakpoint(&mut self, at_fs: u64) {
            self.breakpoints.push(at_fs);
        }

        fn initialize(&mut self, outputs: &[Logic]) {
            self.initialised.push(outputs.to_vec());
            self.apply_outputs(0, outputs);
        }

        fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) {
            self.applied.push((at_fs, outputs.to_vec()));
            self.state.outputs = outputs.to_vec();
            if self.wired {
                self.state.levels = outputs.to_vec();
            }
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
                commits: 3,
                crossings: 3,
                max_deltas: 1,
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
                commits: 4,
                crossings: 1,
                max_deltas: 1,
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
        // nothing further.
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
        assert_eq!(digital.run, [0, 0, 20, 20]);
        assert_eq!(analog.advances, [(0, 20)]);
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 20,
                commits: 1,
                crossings: 0,
                max_deltas: 0,
                initial_solves: 2
            }
        );
    }

    #[test]
    fn same_tick_feedback_settles_in_a_bounded_number_of_deltas() {
        let mut digital = MockDigital::new(&[], buffer);
        let mut analog = MockAnalog::new(1).with_crossings(&[(10, 0)]);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 20)
            .unwrap();
        assert_eq!(
            summary,
            RunSummary {
                final_fs: 20,
                commits: 2,
                crossings: 1,
                max_deltas: 2,
                initial_solves: 1
            }
        );
        assert_eq!(digital.driven, [(0, x()), (10, one())]);
        assert_eq!(analog.applied, [(0, x()), (10, one())]);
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
    fn a_wakeup_is_one_of_the_ticks_the_horizon_stops_at() {
        let mut digital = MockDigital::new(&[30, 70], toggled_output);
        let mut analog = MockAnalog::new(1)
            .with_crossings(&[(50, 0)])
            .with_wakeup(17, vec![one()]);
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
        let mut analog = MockAnalog::new(1).with_wakeup(15, vec![one()]);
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
                commits: 2,
                crossings: 0,
                max_deltas: 2,
                initial_solves: 1
            }
        );
    }

    #[test]
    fn level_changes_from_one_tick_reach_the_digital_side_in_order() {
        let mut digital = MockDigital::new(&[], buffer);
        let mut analog = MockAnalog::new(1).with_wakeup(15, vec![one(), x()]);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 100)
            .unwrap();
        assert_eq!(analog.advances, [(0, 15), (15, 100)]);
        assert_eq!(digital.driven, [(0, x()), (15, one()), (15, x())]);
        assert_eq!(analog.applied, [(0, x()), (15, one()), (15, x())]);
        assert_eq!(digital.outputs(), x());
        assert_eq!((summary.max_deltas, summary.initial_solves), (3, 1));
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
    fn unending_level_changes_report_their_convergence_limit() {
        // Tick zero is the initialisation, so the delta limit is reported at
        // the first tick settled afterwards.
        let mut digital = MockDigital::new(&[], buffer);
        let mut analog = MockAnalog::new(1).with_endless_changes();
        let options = Options {
            max_deltas: NonZeroU32::new(4).unwrap(),
            ..Options::default()
        };
        let error = Coordinator::new(options)
            .run_to(&mut digital, &mut analog, 10)
            .unwrap_err();
        assert_eq!(
            error,
            Error::ConvergenceLimit {
                tick_fs: 10,
                limit: 4
            }
        );
        assert_eq!(analog.initialised, [x()]);
        assert_eq!(digital.driven.len(), 5);
        assert_eq!(analog.advances, [(0, 10)]);
    }

    #[test]
    fn a_zero_delay_feedback_loop_reports_its_convergence_limit() {
        // At tick zero the inverter and the wire agree on x. The level the
        // wakeup shows at tick 10 starts a loop that never settles there.
        let mut digital = MockDigital::new(&[], inverter);
        let mut analog = MockAnalog::new(1).wired().with_wakeup(10, vec![one()]);
        let options = Options {
            max_deltas: NonZeroU32::new(4).unwrap(),
            ..Options::default()
        };
        let error = Coordinator::new(options)
            .run_to(&mut digital, &mut analog, 20)
            .unwrap_err();
        assert_eq!(
            error,
            Error::ConvergenceLimit {
                tick_fs: 10,
                limit: 4
            }
        );
        assert_eq!(analog.initialised, [x()]);
        assert_eq!(
            digital.driven,
            [
                (0, x()),
                (10, one()),
                (10, zero()),
                (10, one()),
                (10, zero())
            ]
        );
        assert_eq!(analog.advances, [(0, 10)]);
    }

    #[test]
    fn analog_steps_outside_the_proposed_interval_are_errors() {
        let cases = [
            (
                AnalogStep {
                    reached_fs: 0,
                    crossing: None,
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
                    crossing: None,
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
                    crossing: Some(Crossing {
                        tick_fs: 60,
                        comparator: 0,
                    }),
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
                    crossing: Some(Crossing {
                        tick_fs: 0,
                        comparator: 0,
                    }),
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
            let mut analog = MockAnalog::new(1).with_step_override(step);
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
                commits: 1,
                crossings: 0,
                max_deltas: 0,
                initial_solves: 1
            }
        );
        assert_eq!(
            past,
            RunSummary {
                final_fs: 10,
                commits: 0,
                crossings: 0,
                max_deltas: 0,
                initial_solves: 0
            }
        );
        assert_eq!(
            rest,
            RunSummary {
                final_fs: 40,
                commits: 2,
                crossings: 0,
                max_deltas: 1,
                initial_solves: 0
            }
        );
        assert_eq!(analog.advances, [(0, 10), (10, 30), (30, 40)]);
        assert_eq!(coordinator.now_fs(), 40);
        // The run is initialised once: a later call only settles its resume tick.
        assert_eq!(analog.initialised, [zero()]);
        assert_eq!(digital.run, [0, 0, 10, 10, 10, 10, 30, 30, 40, 40]);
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
                commits: 1,
                crossings: 0,
                max_deltas: 1,
                initial_solves: 1
            }
        );
        assert_eq!(digital.outputs(), one());
        assert_eq!(digital.next_event_fs(), Some(150));
    }

    #[test]
    fn errors_name_their_ticks() {
        let cases = [
            (
                Error::ConvergenceLimit { tick_fs: 3, limit: 4 },
                "boundary state at tick 3 fs did not settle within 4 delta iterations",
            ),
            (
                Error::InitialisationLimit { limit: 4 },
                "initial state at tick 0 fs did not settle within 4 initialisation solves",
            ),
            (
                Error::CrossingPassedWithoutCheckpoint { tick_fs: 5, reached_fs: 20 },
                "analog engine passed the crossing at 5 fs up to 20 fs without offering a checkpoint",
            ),
            (
                Error::StaleAnalogWakeup { tick_fs: 7 },
                "analog engine still schedules a wakeup at 7 fs, at or before the tick it is at",
            ),
        ];
        for (error, message) in cases {
            assert_eq!(error.to_string(), message);
        }
    }
}
