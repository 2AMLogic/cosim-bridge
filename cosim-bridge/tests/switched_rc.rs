//! One capacitor driven through a resistance by an ideal switched voltage source.
//! The plant solves RC dV/dt = Vs - V between events. Each test derives its
//! expected waveform from the circuit parameters and the intended switch sequence.
//!
//! The plant takes the initial conditions the test prescribes, the voltage it
//! is built with, rather than solving an operating point, so it leaves
//! [`AnalogEngine::initialize`] at its default.

use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{
    commit_tick, AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine,
    DigitalStatus, Options,
};
use std::f64::consts::LN_2;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Control {
    Pwm,
    Relaxation,
    Sar { trial_bit: u8 },
}

#[derive(Debug, PartialEq)]
struct Controller {
    control: Control,
    period_fs: u64,
    next_clock: Option<u64>,
    clocks: Vec<u64>,
    inputs: Vec<(u64, bool)>,
    above: bool,
    code: u8,
}

impl Controller {
    fn new(control: Control, period_fs: u64) -> Self {
        Self {
            control,
            period_fs,
            next_clock: Some(period_fs),
            clocks: vec![],
            inputs: vec![],
            above: false,
            code: match control {
                Control::Sar { trial_bit } => trial_bit,
                _ => 1,
            },
        }
    }

    fn drive(&mut self, at_fs: u64, code: u8, request_breakpoint: &mut impl FnMut(u64)) {
        if self.code != code {
            self.code = code;
            request_breakpoint(at_fs);
        }
    }
}

impl DigitalEngine for Controller {
    fn next_event_fs(&self) -> Option<u64> {
        self.next_clock
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        while let Some(tick) = self.next_clock.filter(|&tick| tick <= until_fs) {
            self.clocks.push(tick);
            self.next_clock = Some(tick + self.period_fs);
            let code = match &mut self.control {
                Control::Pwm => self.code ^ 1,
                // This one-shot enables comparator feedback.
                Control::Relaxation => {
                    self.next_clock = None;
                    u8::from(!self.above)
                }
                Control::Sar { trial_bit } => {
                    let retained = if self.above {
                        self.code & !*trial_bit
                    } else {
                        self.code
                    };
                    *trial_bit >>= 1;
                    if *trial_bit == 0 {
                        self.next_clock = None;
                    }
                    retained | *trial_bit
                }
            };
            self.drive(tick, code, &mut request_breakpoint);
        }
        if self.control == Control::Relaxation && self.next_clock.is_none() {
            self.drive(until_fs, u8::from(!self.above), &mut request_breakpoint);
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.above = match inputs {
            [Logic::One] => true,
            [Logic::Zero] => false,
            _ => panic!("expected one binary comparator input, got {inputs:?}"),
        };
        self.inputs.push((at_fs, self.above));
    }

    fn outputs(&self) -> Vec<Logic> {
        let width = if matches!(self.control, Control::Sar { .. }) {
            4
        } else {
            1
        };
        (0..width)
            .rev()
            .map(|bit| {
                if self.code & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                }
            })
            .collect()
    }
}

#[derive(Clone, Debug, PartialEq)]
struct RcPlant {
    tau_fs: f64,
    low: f64,
    high: f64,
    above: bool,
    voltage: f64,
    source: f64,
    drives: Vec<(u64, u8)>,
    samples: Vec<(u64, f64)>,
}

impl RcPlant {
    fn new(tau_fs: f64, voltage: f64, low: f64, high: f64) -> Self {
        Self {
            tau_fs,
            low,
            high,
            above: voltage >= high,
            voltage,
            source: 0.0,
            drives: vec![],
            samples: vec![(0, voltage)],
        }
    }
}

impl AnalogEngine for RcPlant {
    type Checkpoint = ();

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(self.samples.last().unwrap().0, from_fs);
        let threshold = if self.above { self.low } else { self.high };
        let crosses = if self.above {
            self.source < threshold && threshold < self.voltage
        } else {
            self.voltage < threshold && threshold < self.source
        };
        let mut crossings = Vec::new();
        if crosses {
            let ratio = (self.voltage - self.source) / (threshold - self.source);
            let tick_fs = commit_tick(from_fs as f64 + self.tau_fs * ratio.ln()).unwrap();
            if tick_fs <= until_fs {
                crossings.push(Crossing {
                    tick_fs,
                    comparator: 0,
                });
            }
        }
        let reached_fs = crossings.first().map_or(until_fs, |c| c.tick_fs);
        let decay = (-((reached_fs - from_fs) as f64) / self.tau_fs).exp();
        self.voltage = self.source + (self.voltage - self.source) * decay;
        self.samples.push((reached_fs, self.voltage));
        if !crossings.is_empty() {
            self.above = !self.above;
        }
        Ok(AnalogStep {
            reached_fs,
            crossings,
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(self.samples.last().unwrap().0, at_fs);
        // Ideal binary DAC, most significant bit first, one volt per count.
        let code = outputs.iter().fold(0u8, |word, bit| match bit {
            Logic::Zero => 2 * word,
            Logic::One => 2 * word + 1,
            _ => panic!("nonbinary DAC bit {bit:?}"),
        });
        self.source = f64::from(code);
        self.drives.push((at_fs, code));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![if self.above { Logic::One } else { Logic::Zero }]
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        // Ideal switches request only the edge that is currently settling.
        assert_eq!(self.samples.last().unwrap().0, at_fs);
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the conservative plant never offers a checkpoint");
    }
}

fn simulate(
    control: Control,
    clock_fs: u64,
    plant: RcPlant,
    stop_fs: u64,
) -> (Controller, RcPlant) {
    let run = || {
        let mut digital = Controller::new(control, clock_fs);
        let mut analog = plant.clone();
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, stop_fs)
            .unwrap();
        assert_eq!(summary.final_fs, stop_fs);
        assert_eq!(summary.commits + 1, analog.samples.len());
        assert_eq!(summary.crossings + 1, digital.inputs.len());
        (digital, analog)
    };
    let first = run();
    assert_eq!(
        first,
        run(),
        "repeat run changed the event or voltage trace"
    );
    first
}

fn assert_samples(actual: &[(u64, f64)], expected: &[(u64, f64)]) {
    assert_eq!(
        actual.len(),
        expected.len(),
        "committed samples: {actual:?}"
    );
    for (&(tick, voltage), &(expected_tick, expected_voltage)) in actual.iter().zip(expected) {
        // All times, including zero, must agree exactly on the 1 fs grid.
        assert_eq!(tick, expected_tick);
        // At zero allow 0.1 microvolt (a 1 V slew over 10 ns moves this far in 1 fs).
        let tolerance = if expected_voltage == 0.0 {
            1e-7
        } else {
            1e-6 * expected_voltage.abs()
        };
        assert!(
            (voltage - expected_voltage).abs() <= tolerance,
            "at {tick} fs: measured {voltage} V, expected {expected_voltage} ± {tolerance} V"
        );
    }
}

const HALF_LIFE_FS: u64 = 10_000_000;

#[test]
fn pwm_filter_peaks_and_troughs() {
    let half = HALF_LIFE_FS;
    let plant = RcPlant::new(half as f64 / LN_2, 0.0, 0.0, 1.0);
    let (digital, analog) = simulate(Control::Pwm, half, plant, 8 * half);

    // Each high and low phase lasts one half-life. The trough after n periods
    // is the geometric sum (1 - 4^-n)/3. Each peak is halfway to the high rail.
    let mut samples = vec![];
    let mut drives = vec![];
    for n in 0..=4 {
        let tick = 2 * n as u64 * half;
        let trough = (1.0 - 4_f64.powi(-n)) / 3.0;
        samples.push((tick, trough));
        drives.push((tick, 1));
        if n < 4 {
            samples.push((tick + half, (1.0 + trough) / 2.0));
            drives.push((tick + half, 0));
        }
    }
    assert_eq!(analog.drives, drives);
    assert_eq!(digital.inputs, [(0, false)]);
    assert_samples(&analog.samples, &samples);
}

#[test]
fn relaxation_feedback_settles_on_the_shared_clock_and_crossing_tick() {
    // From 1/4 to 3/4 V (or back), the ideal half period is RC ln(3).
    // Choose 10_000_000.25 fs so even rounding-to-nearest would be too early.
    let half = 10_000_000.25;
    let edge = 10_000_001;
    let plant = RcPlant::new(half / 3_f64.ln(), 0.25, 0.25, 0.75);
    let stop = 4 * edge + 5_000_000;
    let (digital, analog) = simulate(Control::Relaxation, edge, plant, stop);

    // Overshoot by <1 fs delays the next trip by at most 1/3 fs (the
    // outgoing slope is three times the incoming slope at either threshold).
    // Thus each subsequent half period also rounds up to exactly 'edge'.
    let mut inputs = vec![(0, false)];
    let mut drives = vec![(0, 1)];
    let mut samples = vec![(0, 0.25)];
    for n in 1..=4 {
        let high = n % 2 == 1;
        inputs.push((n * edge, high));
        drives.push((n * edge, u8::from(!high)));
        samples.push((n * edge, if high { 0.75 } else { 0.25 }));
    }
    // Halfway up the last charge the remaining headroom is 3/4 / sqrt(3).
    samples.push((stop, 1.0 - 0.75 / 3_f64.sqrt()));
    assert_eq!(digital.clocks, [edge]);
    assert_eq!(digital.inputs, inputs);
    assert_eq!(analog.drives, drives);
    assert_samples(&analog.samples, &samples);
}

#[test]
fn sar_trials_follow_the_filtered_dac_comparator() {
    const INPUT_V: f64 = 10.5;
    let period = 4 * HALF_LIFE_FS;
    let plant = RcPlant::new(HALF_LIFE_FS as f64 / LN_2, 0.0, INPUT_V, INPUT_V);
    let (digital, analog) = simulate(Control::Sar { trial_bit: 8 }, period, plant, 5 * period);

    // For 10.5 V the trials are 8, 12, 10, 11 and the final code is 10.
    // Superpose one-clock rectangular pulses. Each leaves 15/16 of its
    // amplitude at its end and decays by 1/16 per clock thereafter.
    let codes = [8, 12, 10, 11, 10];
    let at_clock = |k: usize| -> f64 {
        codes[..k]
            .iter()
            .rev()
            .enumerate()
            .map(|(age, &code)| f64::from(code) * (15.0 / 16.0) * 16_f64.powi(-(age as i32)))
            .sum()
    };
    assert_eq!(digital.clocks, [period, 2 * period, 3 * period, 4 * period]);
    let expected_drives: Vec<_> = codes
        .iter()
        .enumerate()
        .map(|(k, &code)| (k as u64 * period, code))
        .collect();
    assert_eq!(analog.drives, expected_drives);
    assert_eq!(digital.code, 10);
    let mut samples = vec![(0, 0.0), (period, at_clock(1))];
    let mut inputs = vec![(0, false)];
    for (k, code) in codes.into_iter().enumerate().skip(1) {
        let source = f64::from(code);
        let start = period * k as u64;
        let half_lives = ((at_clock(k) - source) / (INPUT_V - source)).log2();
        let crossing = start + (HALF_LIFE_FS as f64 * half_lives).ceil() as u64;
        assert!(start < crossing && crossing < start + period);
        inputs.push((crossing, source > INPUT_V));
        samples.push((crossing, INPUT_V));
        samples.push((start + period, at_clock(k + 1)));
    }
    assert_eq!(digital.inputs, inputs);
    assert_samples(&analog.samples, &samples);
}
