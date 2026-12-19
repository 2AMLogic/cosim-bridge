//! Four-state logic-to-electrical driver. All times are integer femtoseconds.
//! A digital event selects a Thevenin source and a linear ramp in source voltage
//! and output conductance. The parallel load capacitance stays constant.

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

/// Electrical parameters and full transition durations, validated by [`L2eDriver::new`].
#[derive(Clone, Copy, Debug)]
pub struct Parameters {
    /// Low supply in volts. Both rails must be finite, with `v_low < v_high`.
    pub v_low: f64,
    /// High supply in volts.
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
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter(name) => write!(f, "invalid L2E parameter {name}"),
            Self::OutOfOrder => f.write_str("timestamp precedes the last accepted input"),
            Self::TimeOverflow => f.write_str("ramp completion exceeds the timestamp range"),
            Self::UnknownLogic => f.write_str("unknown logic value under the fault policy"),
        }
    }
}

impl std::error::Error for Error {}

/// A single pin driver, initially at Z (`v_low` through `r_off`) at tick zero.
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
        if !params.v_low.is_finite() {
            return Err(Error::InvalidParameter("v_low"));
        }
        if !params.v_high.is_finite() || params.v_high <= params.v_low {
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

    /// Sample the stamp at or after the last accepted input. Sampling ahead is
    /// read-only, so a later input may still interrupt the predicted trajectory.
    pub fn stamp_at(&self, at_fs: u64) -> Result<Stamp, Error> {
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
        let from = self.stamp_at(at_fs)?;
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
        let target = Stamp {
            voltage,
            conductance,
            c_load: p.c_load,
        };
        if target == self.target {
            self.last_input_fs = at_fs;
            return Ok(());
        }
        let duration = if target == from {
            0
        } else if voltage > from.voltage
            || (voltage == from.voltage && conductance > from.conductance)
        {
            p.t_rise
        } else {
            p.t_fall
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
