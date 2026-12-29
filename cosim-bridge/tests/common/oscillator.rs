//! The relaxation oscillator of section 4.9 of the co-simulation contract:
//! its circuit constants, its exact plant and the closed form of its period.
//! Shared by `relaxation_oscillator.rs`, which runs it with a Rust inverter
//! and against the black-box `ngspice` oracle, and by `iverilog_engine.rs`,
//! which runs it with the inverter as a Verilog design in Icarus Verilog.
//!
//! The coordinator cannot produce the period exactly, and the tests state
//! by how much it may miss it. A crossing is found at the first tick at or
//! after the solved time, less than 1 fs late, and the receiver's change is
//! delivered at the first tick of the precision grid at or after its
//! deadline, less than one precision interval P late. So each ramp starts
//! `e = delta_1 + delta_2` late with `0 <= e < P + 1 fs`. A ramp that starts
//! late finds the node further on: the discharge lengthens by
//! `D(e) = 1000 ln(v_e(e) / 0.4) ns` with the slope `kappa = D'(0) =
//! 0.4 e^(-3/1000) / 0.6006984`, 0.664, and `D'` only decreases, so a
//! half cycle is at most `H + (1 + kappa) e` with `H` its closed form. A
//! period measured between two rising edges of the inverter is
//! `2 H + kappa e_a + (1 + kappa) e_b + e_c` for three such delays: never
//! below the closed form and at most `(2 + 2 kappa) (P + 1 fs)` above it,
//! 6.7 fs under 1 fs precision and 3.3 ps under 1 ps.
//!
//! A receiver watches an RC node and a digital inverter drives it through a
//! driver. The receiver delays by [`DELAY_FS`], the driver ramps between
//! 0 V and [`V_HIGH`] in [`RAMP_FS`], the receiver switches at [`V_IL`]
//! falling and [`V_IH`] rising, and [`R_OUT`] into [`C_LOAD`] gives a time
//! constant of 1 us. The run starts with the capacitor at 0 V.
//!
//! The period has a closed form, [`closed_form`]. Take a rising [`V_IH`]
//! crossing as time zero. During the 2 ns of receiver and inverter delay the
//! node goes on charging towards 1 V and reaches `1 - 0.4 e^(-2/1000)` V when
//! the falling ramp starts. Over the ramp the source moves linearly and the
//! node ends at `1000 + (0.6007992005 - 1001) e^(-1/1000)` V, 0.6006984 V. It
//! then discharges to 0.4 V in `1000 ln(0.6006984 / 0.4)` ns, 406.6284 ns.
//! The half period is 409.6284 ns and, by the symmetry `v -> 1 - v` of the
//! circuit, the period is 819.2568 ns.

#![allow(dead_code)]

use cosim_bridge::connect::e2l::{self, E2lReceiver, Sample, Threshold};
use cosim_bridge::connect::l2e::{self, L2eDriver, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{AnalogEngine, AnalogResult, AnalogStep, Crossing};
use cosim_bridge::trace::{AnalogProbe, Quantity};

pub const FS_PER_SECOND: f64 = 1.0e15;
pub const NS: u64 = 1_000_000;
pub const PS: u64 = 1_000;
/// The driver's output resistance is the circuit's R, and its load
/// capacitance the circuit's C: 1 kOhm into 1 nF is a time constant of 1 us.
pub const R_OUT: f64 = 1.0e3;
pub const C_LOAD: f64 = 1.0e-9;
pub const V_HIGH: f64 = 1.0;
pub const V_IL: f64 = 0.4;
pub const V_IH: f64 = 0.6;
/// The receiver's delay is its glitch filter: the node only ever moves away
/// from a threshold it has crossed, so a filter of 1 ns delays each change
/// by 1 ns and swallows nothing.
pub const DELAY_FS: u64 = NS;
pub const RAMP_FS: u64 = NS;
/// Three microseconds: the start-up and two full periods after it.
pub const STOP_FS: u64 = 3_000 * NS;

/// The analog side: the driver's Thévenin source into its load capacitance,
/// `C dv/dt = g (V(t) - v)` with a constant `g`, solved in closed form over
/// each linear piece of the driver's waveform, and watched by the receiver.
///
/// The plant is conservative and exact. It lands on the first tick at which
/// the node crosses the threshold the receiver is waiting for, found by
/// halving the interval down to one tick, and it samples the receiver at
/// every tick it reaches. Between two such landings the node only moves away
/// from that threshold, so the receiver's glitch filter delays its change by
/// its full duration and swallows nothing. Its initial state is prescribed:
/// the capacitor at 0 V whatever the stamp, as `uic` gives it.
#[derive(Debug)]
pub struct RcOscillator {
    driver: L2eDriver,
    receiver: E2lReceiver,
    time_fs: u64,
    voltage: f64,
    /// The threshold armed: the node is below `v_ih` and waiting to rise
    /// to it, or above `v_il` and waiting to fall to it.
    armed_high: bool,
    /// Start and end ticks of the driver's latest ramp and its slope in V/fs.
    ramp: (u64, u64),
    slope: f64,
    fresh: Vec<(u64, [f64; 3])>,
    /// Start and end tick of every ramp the driver has started.
    pub ramps: Vec<(u64, u64)>,
    /// Every landing with whether it crossed a threshold.
    pub landings: Vec<(u64, bool)>,
}

impl RcOscillator {
    pub fn new() -> Self {
        let driver = L2eDriver::new(l2e::Parameters {
            levels: l2e::Levels::Volts,
            v_low: 0.0,
            v_high: V_HIGH,
            r_out_low: R_OUT,
            r_out_high: R_OUT,
            r_off: 1.0e9,
            c_load: C_LOAD,
            t_rise: RAMP_FS,
            t_fall: RAMP_FS,
            x_policy: XPolicy::MidRail,
        })
        .unwrap();
        let receiver = E2lReceiver::new(e2l::Parameters {
            v_il: Threshold::Fixed(V_IL),
            v_ih: Threshold::Fixed(V_IH),
            t_glitch: DELAY_FS,
            t_x_grace: None,
            delay: 0,
        })
        .unwrap();
        Self {
            driver,
            receiver,
            time_fs: 0,
            voltage: 0.0,
            armed_high: true,
            ramp: (0, 0),
            slope: 0.0,
            fresh: Vec::new(),
            ramps: Vec::new(),
            landings: Vec::new(),
        }
    }

    fn sample(&self) -> Sample {
        Sample {
            v_in: self.voltage,
            v_dd: V_HIGH,
            v_ss: 0.0,
        }
    }

    /// Whether a node at `voltage` has crossed the armed threshold.
    fn trips(&self, voltage: f64) -> bool {
        if self.armed_high {
            voltage >= V_IH
        } else {
            voltage <= V_IL
        }
    }

    /// The exact node voltage `dt_fs` into a piece that starts at `start`
    /// under a source leaving `source` at `slope` volts per femtosecond.
    fn relax(start: f64, source: f64, slope: f64, dt_fs: f64) -> f64 {
        let tau = R_OUT * C_LOAD * FS_PER_SECOND;
        let lag = tau * slope;
        source + slope * dt_fs - lag + (start - source + lag) * (-dt_fs / tau).exp()
    }

    pub fn report(&mut self, at_fs: u64) {
        let stamp = self.driver.stamp_at(at_fs).unwrap();
        let current = stamp.conductance * (stamp.voltage - self.voltage);
        self.fresh
            .push((at_fs, [self.voltage, stamp.voltage, current]));
    }
}

impl AnalogEngine for RcOscillator {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.driver.initialize(outputs[0]).unwrap();
        self.voltage = 0.0;
        self.time_fs = 0;
        self.armed_high = true;
        self.ramp = (0, 0);
        self.receiver
            .initialize(Sample {
                v_in: 0.0,
                v_dd: V_HIGH,
                v_ss: 0.0,
            })
            .unwrap();
        self.report(0);
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let (start_fs, end_fs) = self.ramp;
        let ramping = start_fs <= from_fs && from_fs < end_fs;
        assert!(
            !ramping || until_fs <= end_fs,
            "the advance {from_fs}->{until_fs} runs through the ramp's end at {end_fs}"
        );
        let stamp = self.driver.stamp_at(from_fs).unwrap();
        let slope = if ramping { self.slope } else { 0.0 };
        let piece = |dt_fs: u64| Self::relax(self.voltage, stamp.voltage, slope, dt_fs as f64);
        let span_fs = until_fs - from_fs;
        assert!(
            !self.trips(piece(0)),
            "the node has already crossed the armed threshold at {from_fs} fs"
        );
        let mut crossings = Vec::new();
        let reached_fs = if self.trips(piece(span_fs)) {
            let (mut below, mut at) = (0, span_fs);
            while at - below > 1 {
                let middle = below + (at - below) / 2;
                if self.trips(piece(middle)) {
                    at = middle;
                } else {
                    below = middle;
                }
            }
            crossings.push(Crossing {
                tick_fs: from_fs + at,
                comparator: 0,
            });
            self.armed_high = !self.armed_high;
            from_fs + at
        } else {
            until_fs
        };
        self.voltage = piece(reached_fs - from_fs);
        self.time_fs = reached_fs;
        self.landings.push((reached_fs, !crossings.is_empty()));
        self.report(reached_fs);
        self.receiver
            .sample(reached_fs, self.sample(), |_, _| {})
            .unwrap();
        Ok(AnalogStep {
            reached_fs,
            crossings,
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        let mut corners = Vec::new();
        self.driver
            .drive(at_fs, outputs[0], |tick_fs| corners.push(tick_fs))
            .unwrap();
        let [start_fs, end_fs] = corners[..] else {
            panic!("expected a ramp with two corners, got {corners:?}");
        };
        let from = self.driver.stamp_at(start_fs).unwrap();
        let to = self.driver.stamp_at(end_fs).unwrap();
        self.ramp = (start_fs, end_fs);
        self.slope = (to.voltage - from.voltage) / (end_fs - start_fs) as f64;
        self.ramps.push((start_fs, end_fs));
        self.report(at_fs);
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.receiver.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the exact plant never offers a checkpoint");
    }
}

impl AnalogProbe for RcOscillator {
    fn variables(&self) -> Vec<(String, Quantity)> {
        vec![
            ("v(n1)".to_owned(), Quantity::Voltage),
            ("v(drv)".to_owned(), Quantity::Voltage),
            ("i(l2e)".to_owned(), Quantity::Current),
        ]
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for (tick_fs, values) in self.fresh.drain(..) {
            emit(tick_fs, &values);
        }
    }
}
/// The closed form of the period in nanoseconds, and `kappa`, by which a
/// late ramp start lengthens the discharge that follows it.
pub fn closed_form() -> (f64, f64) {
    let tau: f64 = 1_000.0;
    let at_ramp_start = 1.0 - 0.4 * (-2.0 / tau).exp();
    let at_ramp_end = 1000.0 + (at_ramp_start - 1001.0) * (-1.0 / tau).exp();
    let discharge = tau * (at_ramp_end / 0.4).ln();
    (
        2.0 * (3.0 + discharge),
        0.4 * (-3.0 / tau).exp() / at_ramp_end,
    )
}
