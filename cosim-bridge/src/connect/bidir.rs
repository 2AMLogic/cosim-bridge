//! Bidirectional pin: a logic-to-electrical driver and an electrical-to-logic
//! receiver behind the same pin on one shared electrical node. All times are
//! integer femtoseconds.
//!
//! The digital side owns the outgoing drive intent and reads the incoming
//! logic, and the two never meet inside the bridge. [`Bidir::drive`] applies
//! an intent to the driver alone and [`Bidir::sample`] applies the resolved
//! node voltage to the receiver alone: nothing feeds the observed logic back
//! into the driver, and nothing compares the two, so the bridge neither
//! redrives its own observation nor reports its own drive as a conflict.
//! [`Bidir::intent`] and [`Bidir::output`] stay distinct for exactly this
//! reason. Electrical resolution belongs to the analog plant, which stamps
//! [`Bidir::stamp_at`] on the node with every other attach and returns the
//! solved voltage for the next sample. A peripheral pulling a released node
//! low is therefore observed rather than echoed, and two drivers pulling
//! against each other resolve to whatever voltage the plant solves.
//!
//! [`Mode`] decides which drive intents the output stage can realise. A
//! tri-state stage drives `Zero` and `One` and releases on `Z`. An open-drain
//! stage has no pull-up device: `Zero` drives low, and `One` as well as `Z`
//! releases the node to the external pull-up, since a high intent on an
//! open-drain pin means "do not pull down". An `X` intent is unknown rather
//! than illegal and follows the driver's [`XPolicy`](l2e::XPolicy) in both
//! modes: `MidRail` targets the mid-rail stamp, `HoldPrevious` finishes any
//! ramp in progress and `Fault` rejects the intent with [`Error::Driver`] and
//! leaves the pin unchanged. A stage that cannot source current should
//! configure `HoldPrevious` or `Fault`, because `MidRail` invents a source
//! between the rails.
//!
//! Timing is the two primitives' own. [`Bidir::drive`] forwards the driver's
//! ramp start and completion ticks to `request_breakpoint` unchanged, and the
//! receiver's glitch and grace timers run through [`Bidir::next_wakeup_fs`]
//! and [`Bidir::advance_to`] as on a bare receiver. The driver and the
//! receiver each keep their own input order, so samples may arrive between
//! two intents or after the last one. Errors change nothing and emit nothing.
//!
//! At tick zero a run starts from its initial state, as section 4.5 of the
//! co-simulation contract orders: [`Bidir::initialize_driver`] takes the
//! settled intent as the driver's static stamp, without a ramp, and
//! [`Bidir::initialize_receiver`] takes the solved node voltage as the
//! receiver's operating point, so a pulled-up bus reads high from tick zero
//! rather than after its first glitch filter.
//!
//! A multi-bit boundary is one `Bidir` per bit, each on its own electrical
//! node with its own driver and receiver parameters. Bus DAC and ADC helpers
//! are compositions of these electrical and logic primitives, one pin per
//! bit; any numeric transfer function belongs to the manifest and adapter
//! design, not to this module.

use super::e2l::{self, E2lReceiver, Sample};
use super::l2e::{self, L2eDriver, Stamp};
use super::Logic;
use std::fmt;

/// Which output stages the shared node supports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// A pull-down stage only: `Zero` drives low and `One` or `Z` releases
    /// the node to the external pull-up.
    OpenDrain,
    /// A push-pull stage: `Zero` and `One` drive and `Z` releases.
    TriState,
}

/// Parameter, time, and input errors reported by the pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The driver rejected a parameter, time or intent.
    Driver(l2e::Error),
    /// The receiver rejected a parameter, time or sample.
    Receiver(e2l::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Driver(error) => write!(f, "bidirectional driver: {error}"),
            Self::Receiver(error) => write!(f, "bidirectional receiver: {error}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Driver(error) => Some(error),
            Self::Receiver(error) => Some(error),
        }
    }
}

impl From<l2e::Error> for Error {
    fn from(error: l2e::Error) -> Self {
        Self::Driver(error)
    }
}

impl From<e2l::Error> for Error {
    fn from(error: e2l::Error) -> Self {
        Self::Receiver(error)
    }
}

/// A single pin on one shared electrical node. Until it is driven or
/// initialized, it is released at Z with its output at X.
#[derive(Debug)]
pub struct Bidir {
    mode: Mode,
    driver: L2eDriver,
    receiver: E2lReceiver,
    intent: Logic,
}

impl Bidir {
    /// Validate both parameter sets and start released at Z with the output at X.
    pub fn new(
        mode: Mode,
        driver: l2e::Parameters,
        receiver: e2l::Parameters,
    ) -> Result<Self, Error> {
        Ok(Self {
            mode,
            driver: L2eDriver::new(driver)?,
            receiver: E2lReceiver::new(receiver)?,
            intent: Logic::Z,
        })
    }

    /// The mode.
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// The last accepted drive intent: the digital side's outgoing value,
    /// which is never the observed logic.
    pub fn intent(&self) -> Logic {
        self.intent
    }

    /// The logic the digital side reads, resolved by the receiver from the
    /// sampled node voltages.
    pub fn output(&self) -> Logic {
        self.receiver.output()
    }

    /// The tick at which the armed glitch or grace timer changes the output,
    /// or `None` when only another sample can.
    pub fn next_wakeup_fs(&self) -> Option<u64> {
        self.receiver.next_wakeup_fs()
    }

    /// The stamp the analog solver applies to the shared node at or after the
    /// last accepted intent. Sampling ahead is read-only.
    pub fn stamp_at(&self, at_fs: u64) -> Result<Stamp, Error> {
        Ok(self.driver.stamp_at(at_fs)?)
    }

    /// The stamp at `at_fs` on the rails of that instant, as
    /// [`L2eDriver::stamp_on`] gives it: what a supply-relative output stage
    /// is sampled with.
    pub fn stamp_on(&self, at_fs: u64, v_dd: f64, v_ss: f64) -> Result<Stamp, Error> {
        Ok(self.driver.stamp_on(at_fs, v_dd, v_ss)?)
    }

    /// The output stage.
    pub(crate) fn driver(&self) -> &L2eDriver {
        &self.driver
    }

    /// The target stamp and end tick of the output stage's current ramp.
    pub(crate) fn ramp(&self) -> (Stamp, u64) {
        self.driver.ramp()
    }

    /// Apply the digital side's drive intent in timestamp order, mapped
    /// through [`Mode`] and then driven exactly as [`L2eDriver::drive`] would:
    /// the callback receives the ramp start and completion ticks, an `X`
    /// follows the driver's `XPolicy`, and a rejected intent leaves the
    /// trajectory, the breakpoints and the reported intent unchanged.
    pub fn drive(
        &mut self,
        at_fs: u64,
        intent: Logic,
        request_breakpoint: impl FnMut(u64),
    ) -> Result<(), Error> {
        self.driver
            .drive(at_fs, self.staged(intent), request_breakpoint)?;
        self.intent = intent;
        Ok(())
    }

    /// Take `intent` as the driver's stamp from tick zero, for a run that
    /// starts from its initial state: mapped through [`Mode`] and applied
    /// exactly as [`L2eDriver::initialize`] would, so the stamp holds at
    /// every tick without a ramp or a breakpoint, an `X` follows the driver's
    /// [`XPolicy`](l2e::XPolicy), and a rejected intent leaves the
    /// trajectory and the reported intent unchanged.
    pub fn initialize_driver(&mut self, intent: Logic) -> Result<(), Error> {
        self.driver.initialize(self.staged(intent))?;
        self.intent = intent;
        Ok(())
    }

    /// Take `sample` as the receiver's operating point at tick zero, exactly
    /// as [`E2lReceiver::initialize`] would, so the logic the digital side
    /// reads is the node's region from tick zero. Errors change nothing.
    pub fn initialize_receiver(&mut self, sample: Sample) -> Result<(), Error> {
        self.receiver.initialize(sample)?;
        Ok(())
    }

    /// The value the output stage drives for an intent. An open-drain stage
    /// has no pull-up device, so a high intent releases the node like `Z`.
    fn staged(&self, intent: Logic) -> Logic {
        match (self.mode, intent) {
            (Mode::OpenDrain, Logic::One) => Logic::Z,
            _ => intent,
        }
    }

    /// Run the receiver to `at_fs` without a new sample, emitting each timer
    /// expiry with the exact tick it took effect. Errors emit nothing.
    pub fn advance_to(&mut self, at_fs: u64, emit: impl FnMut(u64, Logic)) -> Result<(), Error> {
        self.receiver.advance_to(at_fs, emit)?;
        Ok(())
    }

    /// Apply the resolved node voltage as one receiver sample in tick order,
    /// emitting each timer expiry before any change the sample causes, unless
    /// the sample at the timer's own deadline has ended its condition, as on
    /// a bare receiver. Errors change nothing and emit nothing.
    pub fn sample(
        &mut self,
        at_fs: u64,
        sample: Sample,
        emit: impl FnMut(u64, Logic),
    ) -> Result<(), Error> {
        self.receiver.sample(at_fs, sample, emit)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::e2l::Threshold;
    use super::l2e::XPolicy;
    use super::*;

    fn parameters() -> (l2e::Parameters, e2l::Parameters) {
        (
            l2e::Parameters {
                levels: l2e::Levels::Volts,
                v_low: -1.0,
                v_high: 3.0,
                r_out_low: 4.0,
                r_out_high: 2.0,
                r_off: 1.0e9,
                c_load: 2.0e-12,
                t_rise: 8,
                t_fall: 2,
                x_policy: XPolicy::MidRail,
            },
            e2l::Parameters {
                v_il: Threshold::SupplyRelative(0.25),
                v_ih: Threshold::SupplyRelative(0.75),
                t_glitch: 0,
                t_x_grace: None,
                delay: 0,
            },
        )
    }

    fn instant(driver: l2e::Parameters) -> l2e::Parameters {
        l2e::Parameters {
            t_rise: 0,
            t_fall: 0,
            ..driver
        }
    }

    fn with_policy(policy: XPolicy, driver: l2e::Parameters) -> l2e::Parameters {
        l2e::Parameters {
            x_policy: policy,
            ..driver
        }
    }

    fn stamp(voltage: f64, conductance: f64) -> Stamp {
        Stamp {
            voltage,
            conductance,
            c_load: 2.0e-12,
        }
    }

    fn sample(v_in: f64) -> Sample {
        Sample {
            v_in,
            v_dd: 3.0,
            v_ss: -1.0,
        }
    }

    fn sink(events: &mut Vec<(u64, Logic)>) -> impl FnMut(u64, Logic) + '_ {
        |at, value| events.push((at, value))
    }

    #[test]
    fn a_new_pin_is_released_and_unknown() {
        let (driver, receiver) = parameters();
        for mode in [Mode::OpenDrain, Mode::TriState] {
            let pin = Bidir::new(mode, driver, receiver).unwrap();
            assert_eq!(pin.mode(), mode);
            assert_eq!((pin.intent(), pin.output()), (Logic::Z, Logic::X));
            assert_eq!(pin.next_wakeup_fs(), None);
            assert_eq!(pin.stamp_at(0).unwrap(), stamp(-1.0, 1.0e-9));
            assert_eq!(pin.stamp_at(1_000).unwrap(), stamp(-1.0, 1.0e-9));
        }
    }

    #[test]
    fn open_drain_drives_low_and_releases_on_one_or_z() {
        let (driver, receiver) = parameters();
        let mut pin = Bidir::new(Mode::OpenDrain, instant(driver), receiver).unwrap();
        let off = stamp(-1.0, 1.0e-9);
        let mut requests = Vec::new();
        pin.drive(1, Logic::Zero, |t| requests.push(t)).unwrap();
        assert_eq!(pin.stamp_at(1).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(pin.drive(2, Logic::One, |t| requests.push(t)), Ok(()));
        assert_eq!((pin.intent(), pin.stamp_at(2).unwrap()), (Logic::One, off));
        pin.drive(3, Logic::Z, |t| requests.push(t)).unwrap();
        assert_eq!((pin.intent(), pin.stamp_at(3).unwrap()), (Logic::Z, off));
        assert_eq!(requests, [1, 2]);
    }

    #[test]
    fn tri_state_drives_zero_one_and_z() {
        let (driver, receiver) = parameters();
        let mut pin = Bidir::new(Mode::TriState, instant(driver), receiver).unwrap();
        let mut requests = Vec::new();
        for (at, logic, expected) in [
            (1, Logic::Zero, stamp(-1.0, 0.25)),
            (2, Logic::One, stamp(3.0, 0.5)),
            (3, Logic::Z, stamp(-1.0, 1.0e-9)),
        ] {
            pin.drive(at, logic, |t| requests.push(t)).unwrap();
            assert_eq!((pin.intent(), pin.stamp_at(at).unwrap()), (logic, expected));
        }
        assert_eq!(requests, [1, 2, 3]);
    }

    #[test]
    fn x_follows_the_driver_policy_in_both_modes() {
        let (driver, receiver) = parameters();
        for mode in [Mode::OpenDrain, Mode::TriState] {
            let mut pin = Bidir::new(
                mode,
                instant(with_policy(XPolicy::MidRail, driver)),
                receiver,
            )
            .unwrap();
            pin.drive(0, Logic::X, |_| {}).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(0).unwrap()),
                (Logic::X, stamp(1.0, 0.375))
            );

            let mut pin = Bidir::new(
                mode,
                instant(with_policy(XPolicy::HoldPrevious, driver)),
                receiver,
            )
            .unwrap();
            pin.drive(0, Logic::Zero, |_| {}).unwrap();
            pin.drive(1, Logic::X, |_| {}).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(1).unwrap()),
                (Logic::X, stamp(-1.0, 0.25))
            );

            let mut pin =
                Bidir::new(mode, instant(with_policy(XPolicy::Fault, driver)), receiver).unwrap();
            let mut requests = Vec::new();
            assert_eq!(
                pin.drive(0, Logic::X, |t| requests.push(t)),
                Err(Error::Driver(l2e::Error::UnknownLogic))
            );
            assert!(requests.is_empty());
            assert_eq!(
                (pin.intent(), pin.stamp_at(0).unwrap()),
                (Logic::Z, stamp(-1.0, 1.0e-9))
            );
        }
    }

    #[test]
    fn initialize_driver_stamps_the_settled_intent_statically_in_both_modes() {
        // Contract 4.5 step 2 through the mode: 0 and z are stamped as on a
        // bare driver, and a high intent drives a tri-state node but
        // releases an open-drain one to its pull-up.
        let (driver, receiver) = parameters();
        for mode in [Mode::OpenDrain, Mode::TriState] {
            let mut pin = Bidir::new(mode, driver, receiver).unwrap();
            pin.initialize_driver(Logic::Zero).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(1_000).unwrap()),
                (Logic::Zero, stamp(-1.0, 0.25))
            );
            pin.initialize_driver(Logic::Z).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(0).unwrap()),
                (Logic::Z, stamp(-1.0, 1.0e-9))
            );
            let high = match mode {
                Mode::OpenDrain => stamp(-1.0, 1.0e-9),
                Mode::TriState => stamp(3.0, 0.5),
            };
            pin.initialize_driver(Logic::One).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(u64::MAX).unwrap()),
                (Logic::One, high)
            );
            assert_eq!(pin.output(), Logic::X);
        }
    }

    #[test]
    fn an_x_intent_at_tick_zero_follows_the_driver_policy_in_both_modes() {
        let (driver, receiver) = parameters();
        for mode in [Mode::OpenDrain, Mode::TriState] {
            let mut pin = Bidir::new(
                mode,
                instant(with_policy(XPolicy::MidRail, driver)),
                receiver,
            )
            .unwrap();
            pin.initialize_driver(Logic::X).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(0).unwrap()),
                (Logic::X, stamp(1.0, 0.375))
            );

            let mut pin = Bidir::new(
                mode,
                instant(with_policy(XPolicy::HoldPrevious, driver)),
                receiver,
            )
            .unwrap();
            pin.initialize_driver(Logic::X).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(0).unwrap()),
                (Logic::X, stamp(-1.0, 1.0e-9))
            );
            pin.initialize_driver(Logic::Zero).unwrap();
            pin.initialize_driver(Logic::X).unwrap();
            assert_eq!(
                (pin.intent(), pin.stamp_at(0).unwrap()),
                (Logic::X, stamp(-1.0, 0.25))
            );

            let mut pin =
                Bidir::new(mode, instant(with_policy(XPolicy::Fault, driver)), receiver).unwrap();
            assert_eq!(
                pin.initialize_driver(Logic::X),
                Err(Error::Driver(l2e::Error::UnknownLogic))
            );
            assert_eq!(
                (pin.intent(), pin.stamp_at(0).unwrap()),
                (Logic::Z, stamp(-1.0, 1.0e-9))
            );
        }
    }

    #[test]
    fn initialize_receiver_takes_the_operating_point_and_never_feeds_the_driver() {
        let (driver, receiver) = parameters();
        let mut pin = Bidir::new(
            Mode::TriState,
            instant(with_policy(XPolicy::Fault, driver)),
            e2l::Parameters {
                t_glitch: 5,
                ..receiver
            },
        )
        .unwrap();
        pin.initialize_driver(Logic::Zero).unwrap();
        pin.initialize_receiver(sample(3.0)).unwrap();
        assert_eq!(
            (pin.intent(), pin.output(), pin.next_wakeup_fs()),
            (Logic::Zero, Logic::One, None)
        );
        assert_eq!(pin.stamp_at(0).unwrap(), stamp(-1.0, 0.25));
        // Each re-evaluation starts from X again.
        pin.initialize_receiver(sample(1.0)).unwrap();
        assert_eq!(pin.output(), Logic::X);
        pin.initialize_receiver(sample(-2.0)).unwrap();
        assert_eq!(pin.output(), Logic::Zero);
        let mut events = Vec::new();
        assert_eq!(
            pin.initialize_receiver(sample(f64::NAN)),
            Err(Error::Receiver(e2l::Error::InvalidInput))
        );
        assert_eq!((pin.intent(), pin.output()), (Logic::Zero, Logic::Zero));
        pin.advance_to(1, sink(&mut events)).unwrap();
        assert_eq!(
            pin.initialize_receiver(sample(3.0)),
            Err(Error::Receiver(e2l::Error::OutOfOrder))
        );
        assert_eq!(pin.output(), Logic::Zero);
        assert!(events.is_empty());
    }

    #[test]
    fn ramp_breakpoints_are_forwarded_unchanged_in_both_modes() {
        let (driver, receiver) = parameters();
        let mut requests = Vec::new();
        let mut pin = Bidir::new(Mode::TriState, driver, receiver).unwrap();
        pin.drive(0, Logic::Zero, |t| requests.push(t)).unwrap();
        assert_eq!(requests, [0, 8]);
        pin.drive(10, Logic::One, |t| requests.push(t)).unwrap();
        pin.drive(14, Logic::Z, |t| requests.push(t)).unwrap();
        assert_eq!(pin.stamp_at(14).unwrap(), stamp(1.0, 0.375));
        assert_eq!(pin.stamp_at(16).unwrap(), stamp(-1.0, 1.0e-9));
        assert_eq!(requests, [0, 8, 10, 18, 14, 16]);

        let mut pin = Bidir::new(Mode::OpenDrain, driver, receiver).unwrap();
        pin.drive(0, Logic::Zero, |t| requests.push(t)).unwrap();
        pin.drive(10, Logic::One, |t| requests.push(t)).unwrap();
        assert_eq!(pin.stamp_at(10).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(pin.stamp_at(12).unwrap(), stamp(-1.0, 1.0e-9));
        assert_eq!(requests, [0, 8, 10, 18, 14, 16, 0, 8, 10, 12]);
    }

    #[test]
    fn samples_feed_the_receiver_and_never_the_driver() {
        let (driver, receiver) = parameters();
        let mut pin = Bidir::new(Mode::TriState, instant(driver), receiver).unwrap();
        pin.drive(0, Logic::Zero, |_| {}).unwrap();
        let mut events = Vec::new();
        pin.sample(1, sample(3.0), sink(&mut events)).unwrap();
        assert_eq!(
            (pin.intent(), pin.output(), pin.stamp_at(1).unwrap()),
            (Logic::Zero, Logic::One, stamp(-1.0, 0.25))
        );
        pin.sample(2, sample(-2.0), sink(&mut events)).unwrap();
        assert_eq!((pin.intent(), pin.output()), (Logic::Zero, Logic::Zero));
        assert_eq!(pin.stamp_at(2).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(events, [(1, Logic::One), (2, Logic::Zero)]);
    }

    #[test]
    fn receiver_timers_run_without_a_sample() {
        let (driver, receiver) = parameters();
        let mut pin = Bidir::new(
            Mode::OpenDrain,
            instant(driver),
            e2l::Parameters {
                t_glitch: 5,
                ..receiver
            },
        )
        .unwrap();
        let mut events = Vec::new();
        pin.sample(0, sample(-2.0), sink(&mut events)).unwrap();
        assert_eq!(pin.output(), Logic::X);
        assert_eq!(pin.next_wakeup_fs(), Some(5));
        pin.advance_to(4, sink(&mut events)).unwrap();
        assert_eq!(pin.output(), Logic::X);
        pin.advance_to(5, sink(&mut events)).unwrap();
        assert_eq!(pin.output(), Logic::Zero);
        assert_eq!(pin.next_wakeup_fs(), None);
        assert_eq!(events, [(5, Logic::Zero)]);
    }

    #[test]
    fn each_side_keeps_its_own_order_and_errors_change_nothing() {
        let (driver, receiver) = parameters();
        let mut pin = Bidir::new(
            Mode::TriState,
            instant(with_policy(XPolicy::Fault, driver)),
            receiver,
        )
        .unwrap();
        let mut events = Vec::new();
        pin.drive(5, Logic::Zero, |_| {}).unwrap();
        assert_eq!(pin.stamp_at(4), Err(Error::Driver(l2e::Error::OutOfOrder)));
        assert_eq!(
            pin.drive(4, Logic::One, |_| {}),
            Err(Error::Driver(l2e::Error::OutOfOrder))
        );
        assert_eq!(pin.intent(), Logic::Zero);
        assert_eq!(
            pin.drive(5, Logic::X, |_| {}),
            Err(Error::Driver(l2e::Error::UnknownLogic))
        );
        assert_eq!(pin.intent(), Logic::Zero);
        assert_eq!(pin.sample(1, sample(3.0), sink(&mut events)), Ok(()));
        assert_eq!(pin.output(), Logic::One);
        assert_eq!(
            pin.sample(6, sample(f64::NAN), sink(&mut events)),
            Err(Error::Receiver(e2l::Error::InvalidInput))
        );
        assert_eq!(
            pin.sample(0, sample(-2.0), sink(&mut events)),
            Err(Error::Receiver(e2l::Error::OutOfOrder))
        );
        assert_eq!(
            pin.advance_to(0, sink(&mut events)),
            Err(Error::Receiver(e2l::Error::OutOfOrder))
        );
        assert_eq!((pin.intent(), pin.output()), (Logic::Zero, Logic::One));
        assert_eq!(pin.stamp_at(5).unwrap(), stamp(-1.0, 0.25));
        assert_eq!(events, [(1, Logic::One)]);
    }

    #[test]
    fn rejects_invalid_driver_or_receiver_parameters() {
        let (driver, receiver) = parameters();
        assert_eq!(
            Bidir::new(
                Mode::TriState,
                l2e::Parameters {
                    v_high: f64::NAN,
                    ..driver
                },
                receiver
            )
            .unwrap_err(),
            Error::Driver(l2e::Error::InvalidParameter("v_high"))
        );
        assert_eq!(
            Bidir::new(
                Mode::OpenDrain,
                driver,
                e2l::Parameters {
                    v_ih: Threshold::SupplyRelative(0.2),
                    ..receiver
                }
            )
            .unwrap_err(),
            Error::Receiver(e2l::Error::InvalidParameter("v_ih"))
        );
    }

    #[test]
    fn a_pin_receiver_takes_equal_thresholds_and_a_delay() {
        let (driver, receiver) = parameters();
        let comparator = e2l::Parameters {
            v_il: Threshold::Fixed(1.0),
            v_ih: Threshold::Fixed(1.0),
            delay: 10,
            ..receiver
        };
        let mut pin = Bidir::new(Mode::OpenDrain, driver, comparator).unwrap();
        pin.initialize_receiver(sample(1.0)).unwrap();
        assert_eq!(pin.output(), Logic::Zero);
        let mut events = Vec::new();
        pin.sample(5, sample(1.0_f64.next_up()), sink(&mut events))
            .unwrap();
        assert_eq!(
            (pin.output(), pin.next_wakeup_fs()),
            (Logic::Zero, Some(15))
        );
        pin.advance_to(15, sink(&mut events)).unwrap();
        assert_eq!(events, [(15, Logic::One)]);
    }

    #[test]
    fn display_names_the_failing_side_and_keeps_the_cause() {
        let driver = Error::Driver(l2e::Error::OutOfOrder);
        let receiver = Error::Receiver(e2l::Error::InvalidInput);
        assert_eq!(
            driver.to_string(),
            "bidirectional driver: timestamp precedes the last accepted input"
        );
        assert_eq!(
            receiver.to_string(),
            "bidirectional receiver: input voltage must be finite"
        );
        assert!(std::error::Error::source(&driver).is_some());
        assert!(std::error::Error::source(&receiver).is_some());
        assert_eq!(
            Error::from(l2e::Error::TimeOverflow),
            Error::Driver(l2e::Error::TimeOverflow)
        );
        assert_eq!(
            Error::from(e2l::Error::InvalidSupply),
            Error::Receiver(e2l::Error::InvalidSupply)
        );
    }
}
