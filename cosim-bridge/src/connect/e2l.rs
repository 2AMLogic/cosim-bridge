//! Electrical-to-logic receiver with dual-threshold hysteresis, an inertial
//! glitch filter, an optional unknown-level grace window and an optional
//! output delay. All times are integer femtoseconds and all voltages are
//! volts.
//!
//! Each sample carries the input voltage and both supply rails. A sample at or
//! above `v_ih` is high, at or below `v_il` is low, and one strictly between
//! the two is inside the band, where the output retains its level. A
//! supply-relative threshold resolves to `v_ss + alpha * (v_dd - v_ss)` on
//! every sample, so a moving supply can carry a steady input across a
//! threshold. The inertial filter is that of the gate and switch delays of
//! IEEE Std 1364-2005, where a change that stays supported for `t_glitch` is
//! accepted and a shorter one is swallowed; the conversion discipline is the
//! Accellera Verilog-AMS connect-module one.
//!
//! # Comparator
//!
//! Equal thresholds, `v_il == v_ih == V`, make a comparator, as section 5.1
//! of the co-simulation contract defines it: a sample at or below `V` is low
//! and one strictly above it is high, so equality belongs to the low side.
//! With a band, each threshold belongs to its own region. A comparator has no
//! band, so a grace time has no meaning there and is ignored rather than
//! rejected: a fixed and a supply-relative threshold can coincide at one
//! supply and part at another, where the same window applies again.
//!
//! The receiver watches whatever voltage a sample carries. For a difference
//! of two nodes the caller gives the difference as [`Sample::v_in`], as
//! [`crate::boundary::Boundary`] does for a binding with a reference node.
//!
//! # Output delay
//!
//! [`Parameters::delay`] shifts every emitted change later by a fixed time. It
//! is applied after the grace window and the glitch filter, which keep
//! following the undelayed level, and it cancels nothing: changes closer
//! together than the delay are all in flight at once and arrive in order.
//!
//! The output starts at X. Every change away from X is a candidate that must
//! stay supported for `t_glitch` before it is accepted. The change to X when a
//! grace window closes is immediate, the window being its own filter. At most
//! one filter timer is ever armed: a sample outside the band owns the glitch
//! timer, a sample inside the band owns the grace timer, and each sample either
//! keeps the timer it still supports or re-arms exactly one of them.
//! [`E2lReceiver::next_wakeup_fs`] reports the earlier of that timer and the
//! next delayed change so the scheduler can run the receiver without another
//! sample.
//!
//! A sample at the tick of a timer's deadline is the crossing record of that
//! landing, and section 4.6 of the co-simulation contract orders crossing
//! records before the timers due at the same tick: the timer fires only if
//! the sample still meets its condition, and a sample that has ended it
//! drops the timer. A pulse of exactly `t_glitch`, sampled where it ends, is
//! therefore swallowed as a shorter one already was. A timer whose deadline
//! passed without a sample expires at the next sample as it did, since
//! nothing shows whether its condition held at the deadline, and
//! [`E2lReceiver::advance_to`] fires a due timer on its own at a tick where
//! no sample is taken.
//!
//! The receiver never predicts a crossing from sample values, so a solver may
//! probe coarsely and then submit a refined crossing tick: any tick at or after
//! the last accepted one is in order. Advancing past a tick commits the
//! receiver to it, so refine before advancing.
//!
//! At tick zero a run starts from its initial state, and the receiver takes its
//! operating point through [`E2lReceiver::initialize`]: the region rule applies
//! at once, as section 4.5 of the co-simulation contract orders, where a first
//! [`E2lReceiver::sample`] would hold a known region behind `t_glitch`.

use super::Logic;
use std::collections::VecDeque;
use std::fmt;

/// Where a threshold sits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Threshold {
    /// A fixed voltage in volts.
    Fixed(f64),
    /// A fraction of the supply span above the low rail, in `[0, 1]`.
    /// The endpoints resolve exactly to the sample's low and high rails.
    SupplyRelative(f64),
}

/// Receiver parameters, validated by [`E2lReceiver::new`].
#[derive(Clone, Copy, Debug)]
pub struct Parameters {
    /// Low threshold. Both must be finite and a supply fraction must lie in
    /// `[0, 1]`. Two fixed or two supply-relative thresholds must satisfy
    /// `v_il <= v_ih`; a mixed pair is ordered against each sample's supply.
    /// Equal thresholds make a comparator.
    pub v_il: Threshold,
    /// High threshold.
    pub v_ih: Threshold,
    /// Inertial filter duration in femtoseconds. A candidate is accepted when
    /// it has stayed supported this long. Zero accepts it at the sample.
    pub t_glitch: u64,
    /// Grace window in femtoseconds. The output becomes X once an input has
    /// stayed inside the band this long. `None` never emits X.
    pub t_x_grace: Option<u64>,
    /// Added delay of every emitted change in femtoseconds; zero adds none.
    pub delay: u64,
}

/// One electrical sample in volts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Input voltage, finite.
    pub v_in: f64,
    /// High supply rail, finite and above `v_ss`.
    pub v_dd: f64,
    /// Low supply rail, finite.
    pub v_ss: f64,
}

/// Parameter, time, and sample errors reported by the receiver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The named parameter violates its documented range.
    InvalidParameter(&'static str),
    /// The timestamp precedes the last accepted tick.
    OutOfOrder,
    /// A timer would expire beyond the representable timestamp range.
    TimeOverflow,
    /// The sample's input voltage is not finite.
    InvalidInput,
    /// The sample's supply rails are not finite or do not satisfy `v_dd > v_ss`.
    InvalidSupply,
    /// The thresholds resolved from the sample's supply are not finite or do
    /// not satisfy `v_il <= v_ih`.
    InvalidThresholds,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter(name) => write!(f, "invalid E2L parameter {name}"),
            Self::OutOfOrder => f.write_str("timestamp precedes the last accepted tick"),
            Self::TimeOverflow => f.write_str("timer expiry exceeds the timestamp range"),
            Self::InvalidInput => f.write_str("input voltage must be finite"),
            Self::InvalidSupply => f.write_str("supply rails must be finite with v_dd above v_ss"),
            Self::InvalidThresholds => {
                f.write_str("resolved thresholds must be finite with v_il at or below v_ih")
            }
        }
    }
}

impl std::error::Error for Error {}

/// The level an armed filter timer will accept, and the tick it does.
/// A glitch candidate or a grace window opened by a sample always has a
/// target other than the accepted level; only the grace window that
/// [`E2lReceiver::initialize`] opens at tick zero shares its target.
#[derive(Clone, Copy, Debug)]
struct Pending {
    target: Logic,
    deadline: u64,
}

impl Pending {
    /// Whether a sample in `level` still meets the timer's condition at its
    /// deadline: a glitch candidate needs its own region, a grace window the
    /// band.
    fn held_by(self, level: Option<Logic>) -> bool {
        match self.target {
            Logic::X => level.is_none(),
            target => level == Some(target),
        }
    }
}

/// A single pin receiver whose output starts at X at tick zero.
#[derive(Debug)]
pub struct E2lReceiver {
    params: Parameters,
    /// The level shown, `accepted` as it was `delay` ago.
    output: Logic,
    /// The level the filters have accepted.
    accepted: Logic,
    pending: Option<Pending>,
    /// Accepted changes not yet shown, with the tick each is due, in order.
    in_flight: VecDeque<(u64, Logic)>,
    last_fs: u64,
}

impl Threshold {
    fn validate(self, name: &'static str) -> Result<(), Error> {
        match self {
            Self::Fixed(v) if v.is_finite() => Ok(()),
            Self::SupplyRelative(alpha) if (0.0..=1.0).contains(&alpha) => Ok(()),
            _ => Err(Error::InvalidParameter(name)),
        }
    }

    pub(crate) fn resolve(self, v_dd: f64, v_ss: f64) -> f64 {
        match self {
            Self::Fixed(v) => v,
            Self::SupplyRelative(0.0) => v_ss,
            Self::SupplyRelative(1.0) => v_dd,
            Self::SupplyRelative(alpha) => v_ss + alpha * (v_dd - v_ss),
        }
    }
}

impl E2lReceiver {
    /// Validate the parameters and start at X.
    pub fn new(params: Parameters) -> Result<Self, Error> {
        params.v_il.validate("v_il")?;
        params.v_ih.validate("v_ih")?;
        let unordered = match (params.v_il, params.v_ih) {
            (Threshold::Fixed(a), Threshold::Fixed(b)) => a > b,
            (Threshold::SupplyRelative(a), Threshold::SupplyRelative(b)) => a > b,
            _ => false,
        };
        if unordered {
            return Err(Error::InvalidParameter("v_ih"));
        }
        Ok(Self {
            params,
            output: Logic::X,
            accepted: Logic::X,
            pending: None,
            in_flight: VecDeque::new(),
            last_fs: 0,
        })
    }

    /// The current logic output.
    pub fn output(&self) -> Logic {
        self.output
    }

    /// The earliest tick at which the armed filter timer expires or a delayed
    /// change is shown, or `None` when only another sample can do anything.
    pub fn next_wakeup_fs(&self) -> Option<u64> {
        let timer = self.pending.map(|pending| pending.deadline);
        let arrival = self.in_flight.front().map(|&(at_fs, _)| at_fs);
        timer.into_iter().chain(arrival).min()
    }

    /// Resolve `(v_il, v_ih)` against the sample's supply rails.
    pub fn thresholds(&self, sample: Sample) -> Result<(f64, f64), Error> {
        resolve_thresholds(self.params.v_il, self.params.v_ih, sample.v_dd, sample.v_ss)
    }

    /// Take `sample` as the receiver's operating point at tick zero, for a
    /// run that starts from its initial state. The region rule applies at
    /// once, as section 4.5 of the co-simulation contract orders: a sample in
    /// the high region is One and one in the low region is Zero, whatever
    /// `t_glitch` and `delay` are, with no timer armed and nothing in flight.
    /// Inside the band the output is X,
    /// the previous value, and a configured grace window is timed from tick
    /// zero: its expiry finds the output already X and emits nothing.
    ///
    /// Calling it again replaces the result, as the initialisation of a run
    /// re-evaluates every receiver at a newly solved point; the output then
    /// starts from X again. It is in order only at tick zero, so a receiver
    /// that has accepted a sample at a later tick reports [`Error::OutOfOrder`].
    /// Nothing is emitted. Errors change nothing.
    pub fn initialize(&mut self, sample: Sample) -> Result<(), Error> {
        if self.last_fs > 0 {
            return Err(Error::OutOfOrder);
        }
        if !sample.v_in.is_finite() {
            return Err(Error::InvalidInput);
        }
        let (v_il, v_ih) = self.thresholds(sample)?;
        let level = region(sample.v_in, v_il, v_ih);
        let pending = match (level, self.params.t_x_grace) {
            (None, Some(grace)) if grace > 0 => Some(self.arm(Logic::X, 0, grace)?),
            _ => None,
        };
        self.output = level.unwrap_or(Logic::X);
        self.accepted = self.output;
        self.pending = pending;
        self.in_flight.clear();
        Ok(())
    }

    /// Run the receiver to `at_fs`, emitting each change that takes effect by
    /// then with its exact tick. Ticks at or after the last accepted one are in
    /// order. Errors change nothing and emit nothing.
    pub fn advance_to(
        &mut self,
        at_fs: u64,
        mut emit: impl FnMut(u64, Logic),
    ) -> Result<(), Error> {
        if at_fs < self.last_fs {
            return Err(Error::OutOfOrder);
        }
        self.last_fs = at_fs;
        self.fire_due(at_fs, &mut emit);
        Ok(())
    }

    /// Apply a sample in tick order. A timer due at or before `at_fs` is
    /// emitted before any change the sample causes, unless the sample at its
    /// own deadline has ended its condition: a candidate whose region the
    /// sample confirms, or a grace window the sample extends, takes effect
    /// there, and one the sample has left is dropped, as section 4.6 of the
    /// co-simulation contract orders crossings before timers due at the same
    /// tick. A sample in the high region supports One, one in the low region
    /// Zero; either keeps a candidate for the same level and arms or replaces
    /// one for the other. A sample inside the band drops any candidate and
    /// starts, keeps or ends the grace window. A zero duration takes effect
    /// at the sample's tick. Same-tick samples apply in call order. With a
    /// `delay`, "takes effect" means accepted by the filters, and the change is
    /// shown and emitted `delay` later. Errors change nothing and emit
    /// nothing.
    pub fn sample(
        &mut self,
        at_fs: u64,
        sample: Sample,
        mut emit: impl FnMut(u64, Logic),
    ) -> Result<(), Error> {
        if at_fs < self.last_fs {
            return Err(Error::OutOfOrder);
        }
        if !sample.v_in.is_finite() {
            return Err(Error::InvalidInput);
        }
        let (v_il, v_ih) = self.thresholds(sample)?;
        let level = region(sample.v_in, v_il, v_ih);
        let fired = self
            .due(at_fs)
            .filter(|pending| pending.deadline < at_fs || pending.held_by(level));
        let (accepted, pending) = match fired {
            Some(fired) => (fired.target, None),
            None => (self.accepted, self.pending),
        };
        let pending = self.plan(accepted, pending, at_fs, level)?;
        self.last_fs = at_fs;
        if let Some(fired) = fired {
            self.accept(fired);
        }
        self.pending = pending;
        self.fire_due(at_fs, &mut emit);
        Ok(())
    }

    fn plan(
        &self,
        accepted: Logic,
        pending: Option<Pending>,
        at_fs: u64,
        level: Option<Logic>,
    ) -> Result<Option<Pending>, Error> {
        let (target, duration) = match level {
            Some(level) => (level, Some(self.params.t_glitch)),
            None => (Logic::X, self.params.t_x_grace),
        };
        if accepted == target {
            // The sample contradicts any candidate for the other level. Only
            // the grace window opened at tick zero has the accepted level's
            // own target, and it keeps its deadline.
            return Ok(pending.filter(|pending| pending.target == target));
        }
        Ok(match (pending, duration) {
            (Some(pending), _) if pending.target == target => Some(pending),
            (_, Some(duration)) => Some(self.arm(target, at_fs, duration)?),
            (_, None) => None,
        })
    }

    fn due(&self, at_fs: u64) -> Option<Pending> {
        self.pending.filter(|pending| pending.deadline <= at_fs)
    }

    /// A filter timer of `duration` from `at_fs`. The delayed arrival of the
    /// change must be representable too, so that expiry cannot overflow.
    fn arm(&self, target: Logic, at_fs: u64, duration: u64) -> Result<Pending, Error> {
        let deadline = at_fs.checked_add(duration).ok_or(Error::TimeOverflow)?;
        deadline
            .checked_add(self.params.delay)
            .ok_or(Error::TimeOverflow)?;
        Ok(Pending { target, deadline })
    }

    /// Accept an expired timer's level and send the change on its way, unless
    /// the level is already accepted: the grace window opened at tick zero
    /// closes on an X.
    fn accept(&mut self, expired: Pending) {
        if self.accepted != expired.target {
            self.accepted = expired.target;
            self.in_flight
                .push_back((expired.deadline + self.params.delay, expired.target));
        }
    }

    /// Accept the filter timer if it is due, then show every change that has
    /// arrived by `at_fs`, the contract's order at one tick.
    fn fire_due(&mut self, at_fs: u64, emit: &mut impl FnMut(u64, Logic)) {
        if let Some(pending) = self.due(at_fs) {
            self.pending = None;
            self.accept(pending);
        }
        while let Some(&(arrival, level)) = self.in_flight.front() {
            if arrival > at_fs {
                break;
            }
            self.in_flight.pop_front();
            self.output = level;
            emit(arrival, level);
        }
    }
}

/// Resolve a threshold pair against supply rails, as every receiver does on
/// every sample: `(v_il, v_ih)` in volts, with a supply-relative threshold at
/// `v_ss + alpha * (v_dd - v_ss)`. The errors are those a receiver reports
/// for a sample with these rails.
pub fn resolve_thresholds(
    v_il: Threshold,
    v_ih: Threshold,
    v_dd: f64,
    v_ss: f64,
) -> Result<(f64, f64), Error> {
    if !v_dd.is_finite() || !v_ss.is_finite() || v_dd <= v_ss {
        return Err(Error::InvalidSupply);
    }
    let v_il = v_il.resolve(v_dd, v_ss);
    let v_ih = v_ih.resolve(v_dd, v_ss);
    if !v_il.is_finite() || !v_ih.is_finite() || v_il > v_ih {
        return Err(Error::InvalidThresholds);
    }
    Ok((v_il, v_ih))
}

/// The region of a voltage: Zero at or below `v_il`, otherwise One at or above
/// `v_ih`, and `None` inside the band. The order gives equality to the low side
/// of a comparator, whose two thresholds are one.
fn region(v_in: f64, v_il: f64, v_ih: f64) -> Option<Logic> {
    if v_in <= v_il {
        Some(Logic::Zero)
    } else if v_in >= v_ih {
        Some(Logic::One)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parameters() -> Parameters {
        Parameters {
            v_il: Threshold::SupplyRelative(0.25),
            v_ih: Threshold::SupplyRelative(0.75),
            t_glitch: 0,
            t_x_grace: None,
            delay: 0,
        }
    }

    fn sample(v_in: f64) -> Sample {
        Sample {
            v_in,
            v_dd: 3.0,
            v_ss: -1.0,
        }
    }

    fn supplied(v_in: f64, v_dd: f64) -> Sample {
        Sample {
            v_in,
            v_dd,
            v_ss: -1.0,
        }
    }

    fn sink(events: &mut Vec<(u64, Logic)>) -> impl FnMut(u64, Logic) + '_ {
        |at, value| events.push((at, value))
    }

    fn run(receiver: &mut E2lReceiver, steps: &[(u64, Sample)]) -> Vec<(u64, Logic)> {
        let mut events = Vec::new();
        for (at, sample) in steps {
            receiver.sample(*at, *sample, sink(&mut events)).unwrap();
        }
        events
    }

    #[test]
    fn initialize_applies_the_region_rule_at_once_whatever_the_glitch_filter() {
        // Contract 4.5 step 4: the region rule applies immediately at the
        // operating point. A first sample would leave a known region
        // pending until t_glitch has passed.
        let mut sampled = E2lReceiver::new(Parameters {
            t_glitch: 5,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        sampled.sample(0, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(
            (sampled.output(), sampled.next_wakeup_fs()),
            (Logic::X, Some(5))
        );
        for (v_in, level) in [(3.0, Logic::One), (-2.0, Logic::Zero)] {
            let mut receiver = E2lReceiver::new(Parameters {
                t_glitch: 5,
                ..parameters()
            })
            .unwrap();
            receiver.initialize(sample(v_in)).unwrap();
            assert_eq!(
                (receiver.output(), receiver.next_wakeup_fs()),
                (level, None),
                "at {v_in} V"
            );
            // The first transient sample finds the region already in force.
            receiver.sample(1, sample(v_in), sink(&mut events)).unwrap();
            assert_eq!(receiver.output(), level);
        }
        assert!(events.is_empty());
    }

    #[test]
    fn initialize_inside_the_band_reports_x_and_times_a_grace_window_from_tick_zero() {
        // X is the previous value inside the band. The window is timed from
        // tick zero: a sample inside the band at tick 4 keeps the deadline
        // at 10 rather than moving it to 14, and its expiry finds the output
        // already X, so it emits nothing.
        let receiver = || {
            E2lReceiver::new(Parameters {
                t_glitch: 5,
                t_x_grace: Some(10),
                delay: 0,
                ..parameters()
            })
            .unwrap()
        };
        let mut held = receiver();
        held.initialize(sample(1.0)).unwrap();
        assert_eq!((held.output(), held.next_wakeup_fs()), (Logic::X, Some(10)));
        let mut events = Vec::new();
        held.sample(4, sample(1.5), sink(&mut events)).unwrap();
        assert_eq!(held.next_wakeup_fs(), Some(10));
        held.advance_to(10, sink(&mut events)).unwrap();
        assert_eq!((held.output(), held.next_wakeup_fs()), (Logic::X, None));
        assert!(events.is_empty());

        // Leaving the band owns the glitch timer instead: a high sample at
        // tick 4 is a candidate that stays supported until tick 9.
        let mut left = receiver();
        left.initialize(sample(1.0)).unwrap();
        left.sample(4, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(left.next_wakeup_fs(), Some(9));
        left.advance_to(9, sink(&mut events)).unwrap();
        assert_eq!(events, [(9, Logic::One)]);

        // A zero window has closed at tick zero already.
        let mut at_once = E2lReceiver::new(Parameters {
            t_x_grace: Some(0),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        at_once.initialize(sample(1.0)).unwrap();
        assert_eq!(
            (at_once.output(), at_once.next_wakeup_fs()),
            (Logic::X, None)
        );
    }

    #[test]
    fn initialize_again_starts_from_x_and_a_late_one_is_out_of_order() {
        // Each solve of the initialisation re-evaluates the receiver from
        // X: a point that moves inside the band drops the level it had.
        let mut receiver = E2lReceiver::new(parameters()).unwrap();
        receiver.initialize(sample(3.0)).unwrap();
        assert_eq!(receiver.output(), Logic::One);
        receiver.initialize(sample(1.0)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        receiver.initialize(sample(-2.0)).unwrap();
        assert_eq!(receiver.output(), Logic::Zero);
        let mut events = Vec::new();
        receiver.advance_to(1, sink(&mut events)).unwrap();
        assert_eq!(receiver.initialize(sample(3.0)), Err(Error::OutOfOrder));
        assert_eq!(receiver.output(), Logic::Zero);
        assert!(events.is_empty());
    }

    #[test]
    fn initialize_rejects_invalid_samples_and_changes_nothing() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_glitch: 5,
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        receiver.initialize(sample(1.0)).unwrap();
        let before = (receiver.output(), receiver.next_wakeup_fs());
        for (bad, error) in [
            (
                Sample {
                    v_in: f64::NAN,
                    ..sample(3.0)
                },
                Error::InvalidInput,
            ),
            (
                Sample {
                    v_dd: -1.0,
                    ..sample(3.0)
                },
                Error::InvalidSupply,
            ),
        ] {
            assert_eq!(receiver.initialize(bad), Err(error));
            assert_eq!((receiver.output(), receiver.next_wakeup_fs()), before);
        }
    }

    #[test]
    fn output_starts_unknown_and_a_band_sample_cannot_resolve_it() {
        let mut receiver = E2lReceiver::new(parameters()).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        assert_eq!(receiver.next_wakeup_fs(), None);
        let mut events = Vec::new();
        receiver.sample(0, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        assert_eq!(receiver.next_wakeup_fs(), None);
        receiver.advance_to(1_000, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        assert!(events.is_empty());
    }

    #[test]
    fn dual_thresholds_retain_the_level_inside_the_band_with_inclusive_boundaries() {
        let mut receiver = E2lReceiver::new(parameters()).unwrap();
        assert_eq!(receiver.thresholds(sample(0.0)).unwrap(), (0.0, 2.0));
        let events = run(
            &mut receiver,
            &[
                (0, sample(0.0)),
                (1, sample(1.0)),
                (2, sample(1.999)),
                (3, sample(2.0)),
                (4, sample(1.5)),
                (5, sample(0.001)),
                (6, sample(0.0)),
                (7, sample(-0.5)),
                (8, sample(2.5)),
                (9, sample(3.5)),
            ],
        );
        assert_eq!(
            events,
            [
                (0, Logic::Zero),
                (3, Logic::One),
                (6, Logic::Zero),
                (8, Logic::One)
            ]
        );
        assert_eq!(receiver.output(), Logic::One);
    }

    #[test]
    fn triangle_wave_crosses_on_both_edges_and_retains_between_them() {
        let mut receiver = E2lReceiver::new(parameters()).unwrap();
        let wave = [
            0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 2.5, 2.0, 1.5, 1.0, 0.5, 0.0, -0.5,
        ];
        let steps: Vec<_> = wave
            .iter()
            .enumerate()
            .map(|(at, v_in)| (at as u64, sample(*v_in)))
            .collect();
        assert_eq!(
            run(&mut receiver, &steps),
            [(0, Logic::Zero), (4, Logic::One), (12, Logic::Zero)]
        );
    }

    #[test]
    fn supply_relative_thresholds_follow_a_vdd_ramp_with_a_nonzero_low_rail() {
        let mut receiver = E2lReceiver::new(parameters()).unwrap();
        assert_eq!(receiver.thresholds(supplied(0.0, 5.0)).unwrap(), (0.5, 3.5));
        assert_eq!(
            receiver.thresholds(supplied(0.0, 15.0)).unwrap(),
            (3.0, 11.0)
        );
        let events = run(
            &mut receiver,
            &[
                (0, supplied(0.0, 5.0)),
                (1, supplied(2.5, 5.0)),
                (2, supplied(2.5, 4.0)),
                (3, supplied(2.5, 3.5)),
                (4, supplied(2.5, 3.0)),
                (5, supplied(2.5, 4.0)),
                (6, supplied(2.5, 5.5)),
                (7, supplied(2.5, 7.0)),
                (8, supplied(2.5, 15.0)),
            ],
        );
        assert_eq!(
            events,
            [(0, Logic::Zero), (3, Logic::One), (8, Logic::Zero)]
        );
    }

    #[test]
    fn full_span_receiver_switches_high_exactly_at_vdd() {
        let params = Parameters {
            v_il: Threshold::SupplyRelative(0.0),
            v_ih: Threshold::SupplyRelative(1.0),
            ..parameters()
        };
        for (v_ss, v_dd) in [(0.3, 0.9), (f64::MIN, f64::MAX)] {
            let mut receiver = E2lReceiver::new(params).unwrap();
            let sample = |v_in| Sample { v_in, v_dd, v_ss };
            assert_eq!(receiver.thresholds(sample(v_ss)).unwrap(), (v_ss, v_dd));
            let events = run(
                &mut receiver,
                &[
                    (0, sample(v_ss)),
                    (1, sample(v_dd.next_down())),
                    (2, sample(v_dd)),
                ],
            );
            assert_eq!(events, [(0, Logic::Zero), (2, Logic::One)]);
        }
    }

    #[test]
    fn fixed_thresholds_ignore_the_supply() {
        let params = Parameters {
            v_il: Threshold::Fixed(0.5),
            v_ih: Threshold::Fixed(2.5),
            ..parameters()
        };
        let mut receiver = E2lReceiver::new(params).unwrap();
        assert_eq!(receiver.thresholds(supplied(0.0, 3.0)).unwrap(), (0.5, 2.5));
        assert_eq!(
            receiver.thresholds(supplied(0.0, 100.0)).unwrap(),
            (0.5, 2.5)
        );
        let events = run(
            &mut receiver,
            &[
                (0, supplied(2.5, 3.0)),
                (1, supplied(2.4, 100.0)),
                (2, supplied(0.5, 1.0)),
            ],
        );
        assert_eq!(events, [(0, Logic::One), (2, Logic::Zero)]);
    }

    #[test]
    fn sustained_band_dwell_emits_x_only_when_the_grace_window_closes() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        receiver.sample(0, sample(3.0), sink(&mut events)).unwrap();
        receiver.sample(5, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::One);
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        receiver.sample(8, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        receiver.advance_to(14, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::One);
        receiver.advance_to(15, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        assert_eq!(receiver.next_wakeup_fs(), None);
        receiver.sample(20, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        receiver.sample(21, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(events, [(0, Logic::One), (15, Logic::X), (21, Logic::One)]);
    }

    #[test]
    fn leaving_the_band_aborts_the_grace_window_and_reentry_restarts_it() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        receiver.sample(0, sample(3.0), sink(&mut events)).unwrap();
        receiver.sample(2, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(12));
        receiver.sample(4, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), None);
        receiver.advance_to(50, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::One);
        receiver.sample(50, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(60));
        receiver.sample(55, sample(0.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), None);
        receiver.sample(56, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(66));
        receiver.advance_to(65, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::Zero);
        receiver.advance_to(66, sink(&mut events)).unwrap();
        assert_eq!(events, [(0, Logic::One), (55, Logic::Zero), (66, Logic::X)]);
    }

    #[test]
    fn a_disabled_grace_window_retains_the_level_inside_the_band() {
        let mut receiver = E2lReceiver::new(parameters()).unwrap();
        let events = run(
            &mut receiver,
            &[
                (0, sample(3.0)),
                (1, sample(1.0)),
                (2, sample(0.0)),
                (3, sample(1.0)),
            ],
        );
        assert_eq!(events, [(0, Logic::One), (2, Logic::Zero)]);
        assert_eq!(receiver.next_wakeup_fs(), None);
        let mut late = Vec::new();
        receiver.advance_to(1_000_000, sink(&mut late)).unwrap();
        assert!(late.is_empty());
        assert_eq!(receiver.output(), Logic::Zero);
    }

    #[test]
    fn a_zero_grace_window_emits_x_on_entering_the_band() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_x_grace: Some(0),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        let events = run(
            &mut receiver,
            &[(0, sample(3.0)), (1, sample(1.0)), (2, sample(1.5))],
        );
        assert_eq!(events, [(0, Logic::One), (1, Logic::X)]);
        assert_eq!(receiver.next_wakeup_fs(), None);
    }

    #[test]
    fn short_pulses_are_rejected_and_a_sustained_change_is_accepted_at_expiry() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_glitch: 5,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        receiver.sample(0, sample(0.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        assert_eq!(receiver.next_wakeup_fs(), Some(5));
        receiver.advance_to(4, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        receiver.advance_to(5, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::Zero);
        assert_eq!(receiver.next_wakeup_fs(), None);
        receiver.sample(10, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        receiver.sample(12, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        receiver.sample(13, sample(0.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), None);
        assert_eq!(receiver.output(), Logic::Zero);
        receiver.advance_to(100, sink(&mut events)).unwrap();
        receiver
            .sample(100, sample(3.0), sink(&mut events))
            .unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(105));
        receiver
            .sample(103, sample(3.0), sink(&mut events))
            .unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(105));
        receiver.advance_to(104, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::Zero);
        receiver.advance_to(105, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::Zero), (105, Logic::One)]);
    }

    #[test]
    fn a_pulse_of_exactly_t_glitch_is_swallowed_when_the_sample_wins_at_its_deadline() {
        // Contract 4.6: crossing records before timers due at the same tick,
        // and a crossing invalidates a timer whose condition no longer holds.
        // The low sample at 0 is confirmed by the one at 6, a tick past its
        // deadline. The high sample at 6 arms a candidate for One with
        // deadline 11, and the sample at 11, the deadline itself, no longer
        // supports it, whether the node went on to the low region or only
        // into the band, so the candidate is dropped and the output stays
        // where it was.
        let params = Parameters {
            t_glitch: 5,
            ..parameters()
        };
        let mut low = E2lReceiver::new(params).unwrap();
        let events = run(
            &mut low,
            &[(0, sample(0.0)), (6, sample(3.0)), (11, sample(0.0))],
        );
        assert_eq!(events, [(5, Logic::Zero)]);
        assert_eq!((low.output(), low.next_wakeup_fs()), (Logic::Zero, None));

        let mut band = E2lReceiver::new(params).unwrap();
        let events = run(
            &mut band,
            &[(0, sample(0.0)), (6, sample(3.0)), (11, sample(1.0))],
        );
        assert_eq!(events, [(5, Logic::Zero)]);
        assert_eq!((band.output(), band.next_wakeup_fs()), (Logic::Zero, None));

        // A sample at the deadline that still supports the candidate accepts
        // it there.
        let mut held = E2lReceiver::new(params).unwrap();
        let events = run(
            &mut held,
            &[(0, sample(0.0)), (6, sample(3.0)), (11, sample(3.0))],
        );
        assert_eq!(events, [(5, Logic::Zero), (11, Logic::One)]);
        assert_eq!(held.next_wakeup_fs(), None);

        // Nothing sampled at the deadline: the timer takes effect at the
        // next sample as it always did, since nothing shows whether its
        // condition held there.
        let mut late = E2lReceiver::new(params).unwrap();
        let events = run(
            &mut late,
            &[(0, sample(0.0)), (6, sample(3.0)), (12, sample(0.0))],
        );
        assert_eq!(events, [(5, Logic::Zero), (11, Logic::One)]);

        // Where the scheduler fires the timer on its own at the deadline,
        // with no sample there, it is accepted before the sample that follows.
        let mut advanced = E2lReceiver::new(params).unwrap();
        let mut events = Vec::new();
        advanced.sample(0, sample(0.0), sink(&mut events)).unwrap();
        advanced.advance_to(5, sink(&mut events)).unwrap();
        advanced.sample(5, sample(3.0), sink(&mut events)).unwrap();
        advanced.advance_to(10, sink(&mut events)).unwrap();
        advanced.sample(10, sample(0.0), sink(&mut events)).unwrap();
        advanced.advance_to(15, sink(&mut events)).unwrap();
        assert_eq!(
            events,
            [(5, Logic::Zero), (10, Logic::One), (15, Logic::Zero)]
        );

        // A change shorter than t_glitch is swallowed, whatever follows.
        let mut reverted = E2lReceiver::new(params).unwrap();
        let events = run(
            &mut reverted,
            &[(0, sample(0.0)), (6, sample(3.0)), (9, sample(0.0))],
        );
        assert_eq!(events, [(5, Logic::Zero)]);
        assert_eq!(reverted.next_wakeup_fs(), None);
    }

    #[test]
    fn a_grace_window_ended_by_the_sample_at_its_deadline_does_not_emit_x() {
        // The same order for a grace window: the band sample at 5 opens a
        // window with deadline 15, and the high sample at 15 has ended it.
        let mut receiver = E2lReceiver::new(Parameters {
            t_glitch: 5,
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        receiver.sample(0, sample(3.0), sink(&mut events)).unwrap();
        receiver.advance_to(5, sink(&mut events)).unwrap();
        receiver.sample(5, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        receiver.sample(15, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::One)]);
        assert_eq!(
            (receiver.output(), receiver.next_wakeup_fs()),
            (Logic::One, None)
        );
    }

    #[test]
    fn entering_the_band_drops_a_candidate_and_arms_the_grace_window() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_glitch: 5,
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        receiver.sample(0, sample(0.0), sink(&mut events)).unwrap();
        receiver.advance_to(5, sink(&mut events)).unwrap();
        receiver.sample(10, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        receiver.sample(12, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(22));
        receiver.advance_to(21, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::Zero);
        receiver.sample(21, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(22));
        receiver.advance_to(22, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::X);
        receiver.sample(30, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(35));
        receiver.sample(33, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(35));
        receiver.advance_to(35, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::Zero), (22, Logic::X), (35, Logic::One)]);
    }

    #[test]
    fn the_change_to_x_at_grace_expiry_is_not_glitch_filtered() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_glitch: 5,
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        receiver.sample(0, sample(3.0), sink(&mut events)).unwrap();
        receiver.advance_to(5, sink(&mut events)).unwrap();
        receiver.sample(5, sample(1.0), sink(&mut events)).unwrap();
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        receiver.advance_to(14, sink(&mut events)).unwrap();
        assert_eq!(receiver.output(), Logic::One);
        receiver.advance_to(15, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::One), (15, Logic::X)]);
    }

    #[test]
    fn same_tick_samples_apply_in_call_order() {
        let mut immediate = E2lReceiver::new(parameters()).unwrap();
        let events = run(&mut immediate, &[(5, sample(3.0)), (5, sample(0.0))]);
        assert_eq!(events, [(5, Logic::One), (5, Logic::Zero)]);

        let mut filtered = E2lReceiver::new(Parameters {
            t_glitch: 5,
            ..parameters()
        })
        .unwrap();
        assert!(run(&mut filtered, &[(0, sample(3.0)), (0, sample(0.0))]).is_empty());
        assert_eq!(filtered.next_wakeup_fs(), Some(5));
        let mut events = Vec::new();
        filtered.advance_to(5, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::Zero)]);
    }

    fn comparator(t_x_grace: Option<u64>) -> Parameters {
        Parameters {
            v_il: Threshold::Fixed(0.5),
            v_ih: Threshold::Fixed(0.5),
            t_glitch: 0,
            t_x_grace,
            delay: 0,
        }
    }

    #[test]
    fn a_comparator_gives_equality_to_the_low_side() {
        // Equal thresholds, contract 5.1: 0 for q <= V and 1 for q > V. A
        // grace window, even a zero one, has no band to time.
        for t_x_grace in [None, Some(0), Some(10)] {
            let mut receiver = E2lReceiver::new(comparator(t_x_grace)).unwrap();
            receiver.initialize(sample(0.5)).unwrap();
            assert_eq!(
                (receiver.output(), receiver.next_wakeup_fs()),
                (Logic::Zero, None)
            );
            let events = run(
                &mut receiver,
                &[(1, sample(0.5_f64.next_up())), (2, sample(0.5))],
            );
            assert_eq!(events, [(1, Logic::One), (2, Logic::Zero)]);
            assert_eq!(receiver.next_wakeup_fs(), None);

            let mut sampled = E2lReceiver::new(comparator(t_x_grace)).unwrap();
            assert_eq!(run(&mut sampled, &[(0, sample(0.5))]), [(0, Logic::Zero)]);
        }
    }

    fn delayed(t_glitch: u64, delay: u64) -> E2lReceiver {
        E2lReceiver::new(Parameters {
            t_glitch,
            delay,
            ..parameters()
        })
        .unwrap()
    }

    #[test]
    fn a_delayed_change_is_emitted_at_its_deadline_and_not_before() {
        // The filter accepts at 10 + 3 and the delay shows it at 13 + 100,
        // whether a sample or an advance reaches that tick.
        for by_sample in [false, true] {
            let mut receiver = delayed(3, 100);
            receiver.initialize(sample(-2.0)).unwrap();
            let mut events = Vec::new();
            receiver.sample(10, sample(3.0), sink(&mut events)).unwrap();
            assert_eq!(receiver.next_wakeup_fs(), Some(13));
            receiver.advance_to(13, sink(&mut events)).unwrap();
            assert_eq!(receiver.next_wakeup_fs(), Some(113));
            receiver.advance_to(112, sink(&mut events)).unwrap();
            assert_eq!(receiver.output(), Logic::Zero);
            assert!(events.is_empty());
            if by_sample {
                receiver
                    .sample(113, sample(3.0), sink(&mut events))
                    .unwrap();
            } else {
                receiver.advance_to(113, sink(&mut events)).unwrap();
            }
            assert_eq!(events, [(113, Logic::One)]);
            assert_eq!(
                (receiver.output(), receiver.next_wakeup_fs()),
                (Logic::One, None)
            );
        }
    }

    #[test]
    fn changes_closer_together_than_the_delay_arrive_in_order() {
        let mut receiver = delayed(0, 100);
        receiver.initialize(sample(-2.0)).unwrap();
        let steps = [(10, sample(3.0)), (11, sample(-2.0)), (12, sample(3.0))];
        assert!(run(&mut receiver, &steps).is_empty());
        assert_eq!(receiver.next_wakeup_fs(), Some(110));
        let mut events = Vec::new();
        receiver.advance_to(111, sink(&mut events)).unwrap();
        assert_eq!(events, [(110, Logic::One), (111, Logic::Zero)]);
        assert_eq!(receiver.next_wakeup_fs(), Some(112));
        receiver.advance_to(500, sink(&mut events)).unwrap();
        assert_eq!(events[2..], [(112, Logic::One)]);
    }

    #[test]
    fn the_filters_follow_the_undelayed_level_beside_a_change_in_flight() {
        // A candidate armed while a change is in flight is timed and dropped
        // on its own: the pulse at 20 is shorter than the filter.
        let mut receiver = delayed(5, 100);
        receiver.initialize(sample(-2.0)).unwrap();
        let steps = [(0, sample(3.0)), (20, sample(-2.0)), (22, sample(3.0))];
        assert!(run(&mut receiver, &steps).is_empty());
        assert_eq!(receiver.next_wakeup_fs(), Some(105));
        let mut events = Vec::new();
        receiver.advance_to(200, sink(&mut events)).unwrap();
        assert_eq!(events, [(105, Logic::One)]);
    }

    #[test]
    fn a_delay_past_the_last_tick_is_an_overflow_that_changes_nothing() {
        let mut receiver = delayed(0, 100);
        let mut events = Vec::new();
        assert_eq!(
            receiver.sample(u64::MAX - 99, sample(3.0), sink(&mut events)),
            Err(Error::TimeOverflow)
        );
        assert_eq!(
            (receiver.output(), receiver.next_wakeup_fs()),
            (Logic::X, None)
        );
        receiver
            .sample(u64::MAX - 100, sample(3.0), sink(&mut events))
            .unwrap();
        receiver.advance_to(u64::MAX, sink(&mut events)).unwrap();
        assert_eq!(events, [(u64::MAX, Logic::One)]);
    }

    #[test]
    fn rejects_invalid_parameters_before_sampling() {
        let p = parameters();
        let reject = |name, invalid| {
            assert_eq!(
                E2lReceiver::new(invalid).unwrap_err(),
                Error::InvalidParameter(name)
            );
        };
        for v_il in [
            Threshold::Fixed(f64::NAN),
            Threshold::Fixed(f64::INFINITY),
            Threshold::SupplyRelative(-0.1),
            Threshold::SupplyRelative(1.1),
            Threshold::SupplyRelative(f64::NAN),
        ] {
            reject("v_il", Parameters { v_il, ..p });
        }
        for v_ih in [
            Threshold::Fixed(f64::NEG_INFINITY),
            Threshold::SupplyRelative(f64::INFINITY),
            Threshold::SupplyRelative(1.5),
        ] {
            reject("v_ih", Parameters { v_ih, ..p });
        }
        for (v_il, v_ih) in [
            (Threshold::Fixed(2.0), Threshold::Fixed(1.0)),
            (
                Threshold::SupplyRelative(0.75),
                Threshold::SupplyRelative(0.25),
            ),
            (
                Threshold::SupplyRelative(0.5),
                Threshold::SupplyRelative(0.4),
            ),
        ] {
            reject("v_ih", Parameters { v_il, v_ih, ..p });
        }
        assert!(E2lReceiver::new(Parameters {
            v_il: Threshold::Fixed(1.0),
            v_ih: Threshold::SupplyRelative(0.25),
            ..p
        })
        .is_ok());
        assert!(E2lReceiver::new(Parameters {
            v_il: Threshold::Fixed(0.0),
            v_ih: Threshold::SupplyRelative(1.0),
            ..p
        })
        .is_ok());
    }

    #[test]
    fn invalid_samples_change_nothing_and_are_reported_before_any_timer_fires() {
        let mut receiver = E2lReceiver::new(Parameters {
            t_glitch: 5,
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        })
        .unwrap();
        let mut events = Vec::new();
        receiver.sample(0, sample(3.0), sink(&mut events)).unwrap();
        for (bad, error) in [
            (
                Sample {
                    v_in: f64::NAN,
                    ..sample(3.0)
                },
                Error::InvalidInput,
            ),
            (
                Sample {
                    v_in: f64::INFINITY,
                    ..sample(3.0)
                },
                Error::InvalidInput,
            ),
            (
                Sample {
                    v_dd: f64::NAN,
                    ..sample(3.0)
                },
                Error::InvalidSupply,
            ),
            (
                Sample {
                    v_ss: f64::INFINITY,
                    ..sample(3.0)
                },
                Error::InvalidSupply,
            ),
            (
                Sample {
                    v_dd: -1.0,
                    ..sample(3.0)
                },
                Error::InvalidSupply,
            ),
            (
                Sample {
                    v_dd: -2.0,
                    ..sample(3.0)
                },
                Error::InvalidSupply,
            ),
            (
                Sample {
                    v_ss: -1.0e308,
                    v_dd: 1.0e308,
                    ..sample(3.0)
                },
                Error::InvalidThresholds,
            ),
        ] {
            assert_eq!(receiver.sample(2, bad, sink(&mut events)), Err(error));
            assert_eq!(receiver.output(), Logic::X);
            assert_eq!(receiver.next_wakeup_fs(), Some(5));
        }
        assert!(events.is_empty());
        receiver.advance_to(5, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::One)]);
    }

    #[test]
    fn mixed_thresholds_are_ordered_against_each_sample_supply() {
        let params = Parameters {
            v_il: Threshold::Fixed(1.0),
            v_ih: Threshold::SupplyRelative(0.5),
            ..parameters()
        };
        let at = |v_dd| Sample {
            v_in: 2.0,
            v_dd,
            v_ss: 0.0,
        };
        let mut receiver = E2lReceiver::new(params).unwrap();
        assert_eq!(receiver.thresholds(at(4.0)).unwrap(), (1.0, 2.0));
        let mut events = Vec::new();
        assert_eq!(
            receiver.sample(0, at(1.5), sink(&mut events)),
            Err(Error::InvalidThresholds)
        );
        // At a supply of 2 V the two coincide: a comparator at 1 V.
        assert_eq!(receiver.thresholds(at(2.0)).unwrap(), (1.0, 1.0));
        receiver.sample(0, at(4.0), sink(&mut events)).unwrap();
        assert_eq!(events, [(0, Logic::One)]);
        assert_eq!(
            receiver.sample(1, at(1.0), sink(&mut events)),
            Err(Error::InvalidThresholds)
        );
        assert_eq!(events, [(0, Logic::One)]);
        assert_eq!(receiver.next_wakeup_fs(), None);

        let inverted = Parameters {
            v_il: Threshold::SupplyRelative(0.75),
            v_ih: Threshold::Fixed(1.0),
            ..params
        };
        let receiver = E2lReceiver::new(inverted).unwrap();
        assert_eq!(receiver.thresholds(at(1.0)).unwrap(), (0.75, 1.0));
        assert_eq!(receiver.thresholds(at(2.0)), Err(Error::InvalidThresholds));
    }

    #[test]
    fn out_of_order_and_overflow_preserve_state_and_emit_nothing() {
        let params = Parameters {
            t_glitch: 5,
            t_x_grace: Some(10),
            delay: 0,
            ..parameters()
        };
        let mut receiver = E2lReceiver::new(params).unwrap();
        let mut events = Vec::new();
        receiver.sample(10, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(
            receiver.sample(9, sample(3.0), sink(&mut events)),
            Err(Error::OutOfOrder)
        );
        assert_eq!(
            receiver.advance_to(9, sink(&mut events)),
            Err(Error::OutOfOrder)
        );
        assert_eq!(receiver.next_wakeup_fs(), Some(15));
        assert!(events.is_empty());

        let end = u64::MAX;
        let start = end - 5;
        let mut late = E2lReceiver::new(params).unwrap();
        let mut events = Vec::new();
        late.sample(0, sample(0.0), sink(&mut events)).unwrap();
        late.advance_to(5, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::Zero)]);
        late.sample(start, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(late.next_wakeup_fs(), Some(end));
        late.advance_to(end, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::Zero), (end, Logic::One)]);
        assert_eq!(
            late.sample(end, sample(0.0), sink(&mut events)),
            Err(Error::TimeOverflow)
        );
        assert_eq!(
            late.sample(end, sample(1.0), sink(&mut events)),
            Err(Error::TimeOverflow)
        );
        assert_eq!(events, [(5, Logic::Zero), (end, Logic::One)]);
        assert_eq!(late.output(), Logic::One);
        assert_eq!(late.next_wakeup_fs(), None);

        let mut racing = E2lReceiver::new(params).unwrap();
        let mut events = Vec::new();
        racing.sample(0, sample(0.0), sink(&mut events)).unwrap();
        racing.advance_to(5, sink(&mut events)).unwrap();
        racing
            .sample(start, sample(3.0), sink(&mut events))
            .unwrap();
        assert_eq!(
            racing.sample(end, sample(1.0), sink(&mut events)),
            Err(Error::TimeOverflow)
        );
        assert_eq!(events, [(5, Logic::Zero)]);
        assert_eq!(racing.output(), Logic::Zero);
        assert_eq!(racing.next_wakeup_fs(), Some(end));
        racing.advance_to(end, sink(&mut events)).unwrap();
        assert_eq!(events, [(5, Logic::Zero), (end, Logic::One)]);
    }

    #[test]
    fn diagnostics_are_stable() {
        assert_eq!(
            Error::InvalidParameter("v_ih").to_string(),
            "invalid E2L parameter v_ih"
        );
        assert_eq!(
            Error::OutOfOrder.to_string(),
            "timestamp precedes the last accepted tick"
        );
        assert_eq!(
            Error::TimeOverflow.to_string(),
            "timer expiry exceeds the timestamp range"
        );
        assert_eq!(
            Error::InvalidInput.to_string(),
            "input voltage must be finite"
        );
        assert_eq!(
            Error::InvalidSupply.to_string(),
            "supply rails must be finite with v_dd above v_ss"
        );
        assert_eq!(
            Error::InvalidThresholds.to_string(),
            "resolved thresholds must be finite with v_il at or below v_ih"
        );
    }
}
