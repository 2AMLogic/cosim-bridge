//! Four-state logic-to-electrical driver. All times are integer femtoseconds.
//! A digital event selects a Thevenin source and a linear ramp in source voltage
//! and output conductance. The parallel load capacitance stays constant.
//!
//! At tick zero the driver takes the value its port settled at as a static
//! stamp instead, without a ramp, as section 4.5 of the co-simulation
//! contract orders (see [`L2eDriver::initialize`]).
//!
//! The levels are fixed voltages or fractions of the supply ([`Levels`]).
//! Selection, ramps, interruption and the [`XPolicy`] act on the fractions,
//! and [`L2eDriver::stamp_on`] turns them into volts on the rails it is given.

use super::e2l::Threshold;
use super::Logic;
use std::fmt;

/// How to drive the pin when the digital value is unknown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum XPolicy {
    /// Target the arithmetic midpoints of the two driven voltages and conductances.
    MidRail,
    /// Keep the previous target, allowing any ramp already in progress to finish.
    HoldPrevious,
    /// Reject the input with [`Error::UnknownLogic`].
    Fault,
}

/// What `v_low` and `v_high` of [`Parameters`] are measured in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Levels {
    /// Fixed voltages.
    Volts,
    /// Fractions of the supply span: a level `alpha` is the voltage
    /// `v_ss + alpha * (v_dd - v_ss)` of the rails at the time it is
    /// sampled ([`L2eDriver::stamp_on`]). Both lie in `[0, 1]`.
    SupplyFraction,
}

/// Electrical parameters and full transition durations, validated by [`L2eDriver::new`].
#[derive(Clone, Copy, Debug)]
pub struct Parameters {
    /// Whether `v_low` and `v_high` are volts or fractions of the supply.
    pub levels: Levels,
    /// Low level, in the unit of `levels`. Both levels must be finite, with
    /// `v_low < v_high`.
    pub v_low: f64,
    /// High level, in the unit of `levels`.
    pub v_high: f64,
    /// Low-state output resistance in ohms. Both driven resistances must be
    /// finite and positive with a finite reciprocal.
    pub r_out_low: f64,
    /// High-state output resistance in ohms.
    pub r_out_high: f64,
    /// High-impedance resistance to the low rail in ohms, finite and at least 1e9.
    pub r_off: f64,
    /// Pin-to-reference capacitance in farads, finite and nonnegative.
    pub c_load: f64,
    /// Rising transition duration in femtoseconds. Zero applies the target immediately.
    pub t_rise: u64,
    /// Falling transition duration in femtoseconds. Zero applies the target immediately.
    pub t_fall: u64,
    /// Treatment of an unknown digital input.
    pub x_policy: XPolicy,
}

/// At pin voltage `v`, the source delivers `conductance * (voltage - v)`
/// amperes into the pin, with a separate shunt capacitor to the reference node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stamp {
    /// Open-circuit source voltage in volts.
    pub voltage: f64,
    /// Output conductance in siemens.
    pub conductance: f64,
    /// Parallel load capacitance in farads.
    pub c_load: f64,
}

/// Parameter, time, and digital input errors reported by the driver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The named parameter violates its documented range.
    InvalidParameter(&'static str),
    /// The timestamp precedes the last accepted input.
    OutOfOrder,
    /// The ramp would complete beyond the representable timestamp range.
    TimeOverflow,
    /// An X input was received under [`XPolicy::Fault`].
    UnknownLogic,
    /// A supply-relative driver was sampled without its rails
    /// ([`L2eDriver::stamp_at`]); use [`L2eDriver::stamp_on`].
    RailsRequired,
    /// A supply-relative driver was sampled with rails that are not finite
    /// or do not have `v_dd` above `v_ss`.
    InvalidRails,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter(name) => write!(f, "invalid L2E parameter {name}"),
            Self::OutOfOrder => f.write_str("timestamp precedes the last accepted input"),
            Self::TimeOverflow => f.write_str("ramp completion exceeds the timestamp range"),
            Self::UnknownLogic => f.write_str("unknown logic value under the fault policy"),
            Self::RailsRequired => f.write_str("a supply-relative driver needs its supply rails"),
            Self::InvalidRails => f.write_str("supply rails must be finite, with v_dd above v_ss"),
        }
    }
}

impl std::error::Error for Error {}

/// A single pin driver. Until it is driven or [`L2eDriver::initialize`] runs,
/// it holds the Z stamp, `v_low` through `r_off`.
#[derive(Debug)]
pub struct L2eDriver {
    params: Parameters,
    last_input_fs: u64,
    start_fs: u64,
    end_fs: u64,
    from: Stamp,
    target: Stamp,
}

impl L2eDriver {
    /// Validate the parameters and initialize the high-impedance stamp.
    pub fn new(params: Parameters) -> Result<Self, Error> {
        let in_range = |level: f64| params.levels == Levels::Volts || (0.0..=1.0).contains(&level);
        if !params.v_low.is_finite() || !in_range(params.v_low) {
            return Err(Error::InvalidParameter("v_low"));
        }
        if !params.v_high.is_finite() || !in_range(params.v_high) || params.v_high <= params.v_low {
            return Err(Error::InvalidParameter("v_high"));
        }
        for (name, r) in [
            ("r_out_low", params.r_out_low),
            ("r_out_high", params.r_out_high),
        ] {
            if !r.is_finite() || r <= 0.0 || !r.recip().is_finite() {
                return Err(Error::InvalidParameter(name));
            }
        }
        if !params.r_off.is_finite() || params.r_off < 1e9 {
            return Err(Error::InvalidParameter("r_off"));
        }
        if !params.c_load.is_finite() || params.c_load < 0.0 {
            return Err(Error::InvalidParameter("c_load"));
        }
        let off = Stamp {
            voltage: params.v_low,
            conductance: params.r_off.recip(),
            c_load: params.c_load,
        };
        Ok(Self {
            params,
            last_input_fs: 0,
            start_fs: 0,
            end_fs: 0,
            from: off,
            target: off,
        })
    }

    /// What the levels are measured in.
    pub fn levels(&self) -> Levels {
        self.params.levels
    }

    /// Sample the stamp at or after the last accepted input. Sampling ahead is
    /// read-only, so a later input may still interrupt the predicted trajectory.
    /// A supply-relative driver reports [`Error::RailsRequired`].
    pub fn stamp_at(&self, at_fs: u64) -> Result<Stamp, Error> {
        match self.params.levels {
            Levels::Volts => self.level_stamp_at(at_fs),
            Levels::SupplyFraction => Err(Error::RailsRequired),
        }
    }

    /// The stamp at `at_fs` on the rails of that instant. A supply-relative
    /// driver takes its source voltage between `v_ss` and `v_dd`, which must
    /// be finite with `v_dd` above `v_ss` ([`Error::InvalidRails`]). The
    /// trajectory is one of fractions, so a ramp or a held value follows
    /// whatever the rails do. A driver with fixed levels ignores the rails.
    ///
    /// The rails set the voltage alone: a [`Stamp`] says nothing about where
    /// its current comes from. The native run's `rail_current` option puts it
    /// through the rails ([`ngspice`](crate::ngspice), module docs).
    pub fn stamp_on(&self, at_fs: u64, v_dd: f64, v_ss: f64) -> Result<Stamp, Error> {
        let mut stamp = self.level_stamp_at(at_fs)?;
        if self.params.levels == Levels::SupplyFraction {
            if !v_dd.is_finite() || !v_ss.is_finite() || v_dd <= v_ss {
                return Err(Error::InvalidRails);
            }
            stamp.voltage = Threshold::SupplyRelative(stamp.voltage).resolve(v_dd, v_ss);
        }
        Ok(stamp)
    }

    /// The stamp at `at_fs` with its voltage in the unit of the levels.
    pub(crate) fn level_stamp_at(&self, at_fs: u64) -> Result<Stamp, Error> {
        if at_fs < self.last_input_fs {
            return Err(Error::OutOfOrder);
        }
        if at_fs >= self.end_fs {
            return Ok(self.target);
        }
        if at_fs == self.start_fs {
            return Ok(self.from);
        }
        // Subtract ticks before conversion so short ramps remain resolvable at late times.
        let duration = (self.end_fs - self.start_fs) as f64;
        let elapsed = (at_fs - self.start_fs) as f64 / duration;
        let remaining = (self.end_fs - at_fs) as f64 / duration;
        let interpolate = |a: f64, b: f64| (remaining * a + elapsed * b).clamp(a.min(b), a.max(b));
        Ok(Stamp {
            voltage: interpolate(self.from.voltage, self.target.voltage),
            conductance: interpolate(self.from.conductance, self.target.conductance),
            c_load: self.params.c_load,
        })
    }

    /// The stamp the driver is headed for and the tick its ramp reaches it,
    /// at or before the last accepted input when no ramp ran.
    pub(crate) fn ramp(&self) -> (Stamp, u64) {
        (self.target, self.end_fs)
    }

    /// Take `logic` as the stamp from tick zero, for a run that starts from
    /// its initial state: the value the digital side settled at is applied
    /// as section 4.5 of the co-simulation contract orders, so the stamp
    /// holds at every tick, no ramp runs and no breakpoint is wanted.
    ///
    /// The value selects its stamp as in [`Self::drive`]: `Zero`, `One` and
    /// `Z` give the driven and off stamps, and an `X` follows the
    /// [`XPolicy`], so `HoldPrevious` keeps the target that stands, the off
    /// stamp of a driver that was neither driven nor initialized, and
    /// `Fault` is rejected with [`Error::UnknownLogic`].
    ///
    /// Calling it again replaces the stamp, as the initialisation of a run
    /// restamps every driver from newly settled values. It is in order only
    /// at tick zero, so a driver that has accepted a later input reports
    /// [`Error::OutOfOrder`]. Errors change nothing.
    pub fn initialize(&mut self, logic: Logic) -> Result<(), Error> {
        if self.last_input_fs > 0 {
            return Err(Error::OutOfOrder);
        }
        let target = self.stamp_for(logic)?;
        self.last_input_fs = 0;
        self.start_fs = 0;
        self.end_fs = 0;
        self.from = target;
        self.target = target;
        Ok(())
    }

    /// The stamp `logic` selects under the parameters and the X policy.
    fn stamp_for(&self, logic: Logic) -> Result<Stamp, Error> {
        let p = &self.params;
        let (voltage, conductance) = match logic {
            Logic::Zero => (p.v_low, p.r_out_low.recip()),
            Logic::One => (p.v_high, p.r_out_high.recip()),
            Logic::Z => (p.v_low, p.r_off.recip()),
            Logic::X => match p.x_policy {
                XPolicy::MidRail => (
                    p.v_low.midpoint(p.v_high),
                    p.r_out_low.recip().midpoint(p.r_out_high.recip()),
                ),
                XPolicy::HoldPrevious => (self.target.voltage, self.target.conductance),
                XPolicy::Fault => return Err(Error::UnknownLogic),
            },
        };
        Ok(Stamp {
            voltage,
            conductance,
            c_load: p.c_load,
        })
    }

    /// Apply an input in timestamp order. A new target starts from the instantaneous
    /// stamp and takes the full rise or fall duration, including after an interruption.
    /// Increasing voltage uses the rise time, decreasing voltage the fall time.
    /// At equal voltages, increasing conductance uses the rise time.
    ///
    /// The callback receives the exact start and completion ticks (once if coincident).
    /// Repeating a target preserves its ramp and emits no requests. An interrupted
    /// ramp's earlier request can remain in the simulator queue as a sampling point.
    /// Same-tick inputs apply in call order. Errors preserve the trajectory and emit
    /// no requests.
    pub fn drive(
        &mut self,
        at_fs: u64,
        logic: Logic,
        mut request_breakpoint: impl FnMut(u64),
    ) -> Result<(), Error> {
        let from = self.level_stamp_at(at_fs)?;
        let target = self.stamp_for(logic)?;
        if target == self.target {
            self.last_input_fs = at_fs;
            return Ok(());
        }
        let rising = target.voltage > from.voltage
            || (target.voltage == from.voltage && target.conductance > from.conductance);
        let duration = if target == from {
            0
        } else if rising {
            self.params.t_rise
        } else {
            self.params.t_fall
        };
        let end_fs = at_fs.checked_add(duration).ok_or(Error::TimeOverflow)?;
        self.last_input_fs = at_fs;
        self.start_fs = at_fs;
        self.end_fs = end_fs;
        self.from = from;
        self.target = target;
        request_breakpoint(at_fs);
        if end_fs != at_fs {
            request_breakpoint(end_fs);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parameters() -> Parameters {
        Parameters {
            levels: Levels::Volts,
            v_low: -1.0,
            v_high: 3.0,
            r_out_low: 4.0,
            r_out_high: 2.0,
            r_off: 1.0e9,
            c_load: 2.0e-12,
            t_rise: 8,
            t_fall: 2,
            x_policy: XPolicy::MidRail,
        }
    }

    fn stamp(voltage: f64, conductance: f64) -> Stamp {
        Stamp {
            voltage,
            conductance,
            c_load: 2.0e-12,
        }
    }

    #[test]
    fn zero_duration_drives_have_known_stamps_and_one_breakpoint() {
        let mut driver = L2eDriver::new(Parameters {
            t_rise: 0,
            t_fall: 0,
            ..parameters()
        })
        .unwrap();
        assert_eq!(driver.stamp_at(0).unwrap(), stamp(-1.0, 1.0e-9));
        let mut requests = Vec::new();
        for (at, logic, expected) in [
            (2, Logic::Zero, stamp(-1.0, 0.25)),
            (3, Logic::One, stamp(3.0, 0.5)),
            (4, Logic::X, stamp(1.0, 0.375)),
            (5, Logic::Z, stamp(-1.0, 1.0e-9)),
        ] {
            driver.drive(at, logic, |t| requests.push(t)).unwrap();
            assert_eq!(driver.stamp_at(at).unwrap(), expected);
            assert_eq!(driver.stamp_at(at + 1).unwrap(), expected);
        }
        assert_eq!(requests, [2, 3, 4, 5]);
    }

    #[test]
    fn initialize_takes_each_settled_value_as_a_static_stamp_from_tick_zero() {
        // Contract 4.5 step 2 and the four-state table of 5.1: 0 is v_low
        // through r_out_low, 1 is v_high through r_out_high, z is v_low
        // through r_off, and a mid-rail x is the arithmetic midpoint of the
        // two voltages and of the two conductances. Each holds from tick
        // zero: no ramp, so the stamp is the same at every tick.
        for (logic, expected) in [
            (Logic::Zero, stamp(-1.0, 0.25)),
            (Logic::One, stamp(3.0, 0.5)),
            (Logic::Z, stamp(-1.0, 1.0e-9)),
            (Logic::X, stamp(1.0, 0.375)),
        ] {
            let mut driver = L2eDriver::new(parameters()).unwrap();
            assert_eq!(driver.stamp_at(0).unwrap(), stamp(-1.0, 1.0e-9));
            driver.initialize(logic).unwrap();
            for at in [0, 1, 7, 8, 1_000] {
                assert_eq!(driver.stamp_at(at).unwrap(), expected, "{logic:?} at {at}");
            }
        }
    }

    #[test]
    fn a_later_input_ramps_from_the_static_stamp_and_a_late_initialize_is_out_of_order() {
        let mut driver = L2eDriver::new(parameters()).unwrap();
        driver.initialize(Logic::One).unwrap();
        let mut requests = Vec::new();
        driver.drive(5, Logic::Zero, |t| requests.push(t)).unwrap();
        assert_eq!(driver.stamp_at(5).unwrap(), stamp(3.0, 0.5));
        assert_eq!(driver.stamp_at(6).unwrap(), stamp(1.0, 0.375));
        assert_eq!(driver.stamp_at(7).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(requests, [5, 7]);
        assert_eq!(driver.initialize(Logic::One), Err(Error::OutOfOrder));
        assert_eq!(driver.stamp_at(8).unwrap(), stamp(-1.0, 0.25));
    }

    #[test]
    fn an_x_at_tick_zero_follows_the_policy_under_initialize() {
        let off = stamp(-1.0, 1.0e-9);
        for policy in [XPolicy::MidRail, XPolicy::HoldPrevious, XPolicy::Fault] {
            let mut driver = L2eDriver::new(Parameters {
                x_policy: policy,
                ..parameters()
            })
            .unwrap();
            let expected = match policy {
                XPolicy::MidRail => {
                    driver.initialize(Logic::X).unwrap();
                    stamp(1.0, 0.375)
                }
                // With no earlier value the target that stands is the off stamp.
                XPolicy::HoldPrevious => {
                    driver.initialize(Logic::X).unwrap();
                    off
                }
                // A rejected x leaves the driver as it was.
                XPolicy::Fault => {
                    assert_eq!(driver.initialize(Logic::X), Err(Error::UnknownLogic));
                    off
                }
            };
            assert_eq!(driver.stamp_at(0).unwrap(), expected, "{policy:?}");
        }
        // With an earlier value, HoldPrevious keeps that target.
        let mut driver = L2eDriver::new(Parameters {
            x_policy: XPolicy::HoldPrevious,
            ..parameters()
        })
        .unwrap();
        driver.initialize(Logic::One).unwrap();
        driver.initialize(Logic::X).unwrap();
        assert_eq!(driver.stamp_at(0).unwrap(), stamp(3.0, 0.5));
    }

    #[test]
    fn interrupted_ramp_starts_from_the_instantaneous_stamp() {
        let mut driver = L2eDriver::new(parameters()).unwrap();
        let mut requests = Vec::new();
        driver.drive(0, Logic::Zero, |t| requests.push(t)).unwrap();
        assert_eq!(driver.stamp_at(9).unwrap(), stamp(-1.0, 0.25));
        driver.drive(10, Logic::One, |t| requests.push(t)).unwrap();
        assert_eq!(driver.stamp_at(10).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(driver.stamp_at(12).unwrap(), stamp(0.0, 0.3125));
        let halfway = stamp(1.0, 0.375);
        assert_eq!(driver.stamp_at(14).unwrap(), halfway);
        driver.drive(14, Logic::Zero, |t| requests.push(t)).unwrap();
        assert_eq!(driver.stamp_at(14).unwrap(), halfway);
        assert_eq!(driver.stamp_at(15).unwrap(), stamp(0.0, 0.3125));
        assert_eq!(driver.stamp_at(16).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(driver.stamp_at(18).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(driver.stamp_at(100).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(requests, [0, 8, 10, 18, 14, 16]);
    }

    #[test]
    fn held_x_and_repeated_input_keep_the_previous_target_and_deadline() {
        let mut driver = L2eDriver::new(Parameters {
            x_policy: XPolicy::HoldPrevious,
            ..parameters()
        })
        .unwrap();
        let mut requests = Vec::new();
        driver.drive(0, Logic::X, |t| requests.push(t)).unwrap();
        assert_eq!(driver.stamp_at(0).unwrap(), stamp(-1.0, 1.0e-9));
        driver.drive(1, Logic::Zero, |t| requests.push(t)).unwrap();
        driver.drive(10, Logic::One, |t| requests.push(t)).unwrap();
        driver.drive(12, Logic::X, |t| requests.push(t)).unwrap();
        driver.drive(13, Logic::One, |t| requests.push(t)).unwrap();
        assert_eq!(driver.stamp_at(14).unwrap(), stamp(1.0, 0.375));
        assert_eq!(driver.stamp_at(18).unwrap(), stamp(3.0, 0.5));
        assert_eq!(requests, [1, 9, 10, 18]);
    }

    #[test]
    fn fault_preserves_the_ramp_and_last_accepted_time() {
        let mut driver = L2eDriver::new(Parameters {
            x_policy: XPolicy::Fault,
            ..parameters()
        })
        .unwrap();
        driver.drive(0, Logic::Zero, |_| {}).unwrap();
        driver.drive(10, Logic::One, |_| {}).unwrap();
        let mut requests = Vec::new();
        assert_eq!(
            driver.drive(16, Logic::X, |t| requests.push(t)),
            Err(Error::UnknownLogic)
        );
        assert!(requests.is_empty());
        assert_eq!(driver.stamp_at(14).unwrap(), stamp(1.0, 0.375));
        assert_eq!(driver.stamp_at(18).unwrap(), stamp(3.0, 0.5));
    }

    #[test]
    fn release_at_the_same_tick_cancels_an_unfinished_edge() {
        let mut driver = L2eDriver::new(parameters()).unwrap();
        let mut requests = Vec::new();
        driver.drive(5, Logic::One, |t| requests.push(t)).unwrap();
        driver.drive(5, Logic::Z, |t| requests.push(t)).unwrap();
        assert_eq!(requests, [5, 13, 5]);
        assert_eq!(driver.stamp_at(5).unwrap(), stamp(-1.0, 1.0e-9));
        assert_eq!(driver.stamp_at(13).unwrap(), stamp(-1.0, 1.0e-9));
    }

    #[test]
    fn late_ticks_are_exact_and_invalid_times_leave_the_ramp_intact() {
        let mut driver = L2eDriver::new(parameters()).unwrap();
        driver.drive(0, Logic::Zero, |_| {}).unwrap();
        let start = u64::MAX - 8;
        let mut requests = Vec::new();
        driver
            .drive(start, Logic::One, |t| requests.push(t))
            .unwrap();
        assert_eq!(driver.stamp_at(start - 1), Err(Error::OutOfOrder));
        assert_eq!(
            driver.drive(start - 1, Logic::Zero, |t| requests.push(t)),
            Err(Error::OutOfOrder)
        );
        assert_eq!(
            driver.drive(u64::MAX - 1, Logic::Zero, |t| requests.push(t)),
            Err(Error::TimeOverflow)
        );
        assert_eq!(driver.stamp_at(start + 1).unwrap(), stamp(-0.5, 0.28125));
        assert_eq!(driver.stamp_at(u64::MAX).unwrap(), stamp(3.0, 0.5));
        assert_eq!(requests, [start, u64::MAX]);
    }

    fn relative() -> Parameters {
        Parameters {
            levels: Levels::SupplyFraction,
            v_low: 0.25,
            v_high: 0.75,
            ..parameters()
        }
    }

    #[test]
    fn a_relative_driver_resolves_its_ramp_on_the_rails_of_each_sample() {
        let mut driver = L2eDriver::new(relative()).unwrap();
        driver.initialize(Logic::Zero).unwrap();
        assert_eq!(driver.stamp_at(0), Err(Error::RailsRequired));
        assert_eq!(driver.stamp_on(0, 5.0, 1.0).unwrap(), stamp(2.0, 0.25));
        assert_eq!(driver.stamp_on(0, 9.0, 1.0).unwrap(), stamp(3.0, 0.25));
        driver.drive(10, Logic::One, |_| {}).unwrap();
        // Half way up the ramp: fraction 0.5 of rails that moved since.
        assert_eq!(driver.stamp_on(14, 6.0, -2.0).unwrap(), stamp(2.0, 0.375));
        // Released in the ramp: from 0.5 toward the low fraction through r_off.
        driver.drive(14, Logic::Z, |_| {}).unwrap();
        assert_eq!(driver.stamp_on(14, 6.0, -2.0).unwrap(), stamp(2.0, 0.375));
        assert_eq!(driver.stamp_on(16, 9.0, 1.0).unwrap(), stamp(3.0, 1.0e-9));
    }

    #[test]
    fn a_relative_driver_rejects_unusable_rails_and_a_fixed_one_ignores_them() {
        let driver = L2eDriver::new(relative()).unwrap();
        for (v_dd, v_ss) in [
            (1.0, 1.0),
            (0.0, 1.0),
            (f64::NAN, 0.0),
            (1.0, f64::NAN),
            (f64::INFINITY, 0.0),
            (1.0, f64::NEG_INFINITY),
        ] {
            assert_eq!(driver.stamp_on(0, v_dd, v_ss), Err(Error::InvalidRails));
        }
        let fixed = L2eDriver::new(parameters()).unwrap();
        assert_eq!(fixed.stamp_on(0, f64::NAN, f64::NAN), fixed.stamp_at(0));
    }

    #[test]
    fn relative_levels_lie_in_the_unit_interval_in_order() {
        let p = relative();
        for (name, v_low, v_high) in [
            ("v_low", -0.1, 0.5),
            ("v_low", 1.1, 1.2),
            ("v_high", 0.5, 1.1),
            ("v_high", 0.5, 0.5),
            ("v_high", 0.6, 0.5),
            ("v_high", 0.5, f64::NAN),
        ] {
            assert_eq!(
                L2eDriver::new(Parameters { v_low, v_high, ..p }).unwrap_err(),
                Error::InvalidParameter(name)
            );
        }
        assert!(L2eDriver::new(Parameters {
            v_low: 0.0,
            v_high: 1.0,
            ..p
        })
        .is_ok());
    }

    #[test]
    fn rejects_invalid_parameters_before_driving() {
        let p = parameters();
        let reject = |name, invalid| {
            assert_eq!(
                L2eDriver::new(invalid).unwrap_err(),
                Error::InvalidParameter(name)
            );
        };
        reject(
            "v_low",
            Parameters {
                v_low: f64::NAN,
                ..p
            },
        );
        for v_high in [f64::INFINITY, p.v_low, p.v_low - 1.0] {
            reject("v_high", Parameters { v_high, ..p });
        }
        for resistance in [0.0, -1.0, f64::from_bits(1), f64::INFINITY, f64::NAN] {
            reject(
                "r_out_low",
                Parameters {
                    r_out_low: resistance,
                    ..p
                },
            );
            reject(
                "r_out_high",
                Parameters {
                    r_out_high: resistance,
                    ..p
                },
            );
        }
        for r_off in [1.0e9 - 1.0, f64::NAN, f64::INFINITY] {
            reject("r_off", Parameters { r_off, ..p });
        }
        for c_load in [-1.0, f64::NAN, f64::INFINITY] {
            reject("c_load", Parameters { c_load, ..p });
        }
    }
}
