//! The switched-RC fixtures, shared by the tests that check them against
//! their closed forms and against the black-box `ngspice` oracle.
//!
//! One capacitor driven through a resistance by a switched voltage source.
//! The plant solves RC dV/dt = Vs - V between events. Each test derives its
//! expected waveform from the circuit parameters and the intended switch
//! sequence.
//!
//! The plant takes the initial conditions the test prescribes, the voltage it
//! is built with, rather than solving an operating point. At tick zero the
//! source takes the settled drive as a static stamp, without a ramp, as
//! section 4.5 of the co-simulation contract orders.
//!
//! A drive change is an ideal step by default. Run with a rise time, the
//! plant ramps its source linearly over that many ticks instead, the finite
//! edge the oracle comparison needs because a simulator's time point is
//! ambiguous at a discontinuity, and the controller asks for a time point at
//! the end of each ramp as well as at its start.

#![allow(dead_code)]

use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{
    commit_tick, AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine,
    DigitalStatus, Options, RunSummary,
};
use std::f64::consts::LN_2;

pub const HALF_LIFE_FS: u64 = 10_000_000;
/// From 1/4 to 3/4 V (or back) the ideal half period is RC ln(3). Chosen so
/// that even rounding-to-nearest would be too early for [`RELAXATION_EDGE_FS`],
/// the clock that enables the feedback.
pub const RELAXATION_HALF_FS: f64 = 10_000_000.25;
pub const RELAXATION_EDGE_FS: u64 = 10_000_001;
pub const SAR_INPUT_V: f64 = 10.5;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Control {
    Pwm,
    Relaxation,
    Sar { trial_bit: u8 },
}

#[derive(Debug, PartialEq)]
pub struct Controller {
    control: Control,
    period_fs: u64,
    rise_fs: u64,
    next_clock: Option<u64>,
    pub clocks: Vec<u64>,
    pub inputs: Vec<(u64, bool)>,
    above: bool,
    pub code: u8,
}

impl Controller {
    pub fn new(control: Control, period_fs: u64, rise_fs: u64) -> Self {
        Self {
            control,
            period_fs,
            rise_fs,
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
            if self.rise_fs > 0 {
                request_breakpoint(at_fs + self.rise_fs);
            }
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

/// One drive change under way: the tick it starts at and the values the
/// source leaves and arrives at `rise_fs` later.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Ramp {
    start_fs: u64,
    from: f64,
    to: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RcPlant {
    pub tau_fs: f64,
    pub low: f64,
    pub high: f64,
    above: bool,
    voltage: f64,
    source: f64,
    rise_fs: u64,
    ramp: Option<Ramp>,
    pub drives: Vec<(u64, u8)>,
    pub samples: Vec<(u64, f64)>,
}

impl RcPlant {
    pub fn new(tau_fs: f64, voltage: f64, low: f64, high: f64) -> Self {
        Self {
            tau_fs,
            low,
            high,
            above: voltage >= high,
            voltage,
            source: 0.0,
            rise_fs: 0,
            ramp: None,
            drives: vec![],
            samples: vec![(0, voltage)],
        }
    }

    pub fn with_rise_fs(mut self, rise_fs: u64) -> Self {
        self.rise_fs = rise_fs;
        self
    }

    /// The initial capacitor voltage, the one the plant was built with.
    pub fn initial_voltage(&self) -> f64 {
        self.samples[0].1
    }

    /// Whether the comparator, armed as it is, has reached its threshold at
    /// `voltage`.
    fn reached(&self, voltage: f64) -> bool {
        if self.above {
            voltage <= self.low
        } else {
            voltage >= self.high
        }
    }

    fn stamp(&mut self, at_fs: u64, outputs: &[Logic], ramp: bool) -> AnalogResult<()> {
        assert_eq!(self.samples.last().unwrap().0, at_fs);
        // Ideal binary DAC, most significant bit first, one volt per count.
        let code = outputs.iter().fold(0u8, |word, bit| match bit {
            Logic::Zero => 2 * word,
            Logic::One => 2 * word + 1,
            _ => panic!("nonbinary DAC bit {bit:?}"),
        });
        self.drives.push((at_fs, code));
        let to = f64::from(code);
        if ramp && self.rise_fs > 0 && self.source != to {
            self.ramp = Some(Ramp {
                start_fs: at_fs,
                from: self.source,
                to,
            });
        } else {
            self.source = to;
            self.ramp = None;
        }
        Ok(())
    }
}

impl AnalogEngine for RcPlant {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.stamp(0, outputs, false)
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(self.samples.last().unwrap().0, from_fs);
        let tau_fs = self.tau_fs;
        let start_voltage = self.voltage;
        let threshold = if self.above { self.low } else { self.high };
        let mut crossings = Vec::new();
        let reached_fs = match self.ramp {
            Some(ramp) if from_fs < ramp.start_fs + self.rise_fs => {
                let end_fs = ramp.start_fs + self.rise_fs;
                assert!(
                    until_fs <= end_fs,
                    "the advance {from_fs}->{until_fs} fs runs past the ramp's end at {end_fs} fs"
                );
                // The source moves linearly at `slope` volts per femtosecond,
                // and the capacitor follows it a lag of `slope * tau` behind.
                let slope = (ramp.to - ramp.from) / self.rise_fs as f64;
                let source_at = |tick_fs: u64| ramp.from + slope * (tick_fs - ramp.start_fs) as f64;
                let voltage_at = |tick_fs: u64| {
                    let decay = (-((tick_fs - from_fs) as f64) / tau_fs).exp_m1();
                    source_at(tick_fs)
                        + (start_voltage - source_at(from_fs)) * (1.0 + decay)
                        + slope * tau_fs * decay
                };
                let mut landing = None;
                for tick_fs in from_fs + 1..=until_fs {
                    if self.reached(voltage_at(tick_fs)) {
                        landing = Some(tick_fs);
                        break;
                    }
                }
                let reached_fs = landing.unwrap_or(until_fs);
                self.voltage = voltage_at(reached_fs);
                self.source = source_at(reached_fs);
                if reached_fs == end_fs {
                    self.source = ramp.to;
                    self.ramp = None;
                }
                if let Some(tick_fs) = landing {
                    crossings.push(Crossing {
                        tick_fs,
                        comparator: 0,
                    });
                }
                reached_fs
            }
            _ => {
                let crosses = if self.above {
                    self.source < threshold && threshold < self.voltage
                } else {
                    self.voltage < threshold && threshold < self.source
                };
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
                let decay = (-((reached_fs - from_fs) as f64) / tau_fs).exp();
                self.voltage = self.source + (self.voltage - self.source) * decay;
                reached_fs
            }
        };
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
        self.stamp(at_fs, outputs, true)
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![if self.above { Logic::One } else { Logic::Zero }]
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        let settling_fs = self.samples.last().unwrap().0;
        assert!(
            at_fs == settling_fs || (self.rise_fs > 0 && at_fs == settling_fs + self.rise_fs),
            "breakpoint at {at_fs} fs is neither the settling tick {settling_fs} fs \
             nor the end of a ramp starting there"
        );
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the conservative plant never offers a checkpoint");
    }
}

/// One of the three circuits: what drives it, the plant it drives and when
/// the run stops.
#[derive(Clone, Debug)]
pub struct Fixture {
    pub control: Control,
    pub clock_fs: u64,
    pub plant: RcPlant,
    pub stop_fs: u64,
}

impl Fixture {
    /// The PWM filter: a half-life of [`HALF_LIFE_FS`] from 0 V, toggled
    /// every half-life for four periods between thresholds at the rails.
    pub fn pwm() -> Self {
        Self {
            control: Control::Pwm,
            clock_fs: HALF_LIFE_FS,
            plant: RcPlant::new(HALF_LIFE_FS as f64 / LN_2, 0.0, 0.0, 1.0),
            stop_fs: 8 * HALF_LIFE_FS,
        }
    }

    /// The hysteretic relaxation oscillator: from 1/4 V between 1/4 and 3/4 V,
    /// its one-shot clock at [`RELAXATION_EDGE_FS`] enabling the feedback,
    /// stopped 5 ns after the fourth reversal.
    pub fn relaxation() -> Self {
        Self {
            control: Control::Relaxation,
            clock_fs: RELAXATION_EDGE_FS,
            plant: RcPlant::new(RELAXATION_HALF_FS / 3_f64.ln(), 0.25, 0.25, 0.75),
            stop_fs: 4 * RELAXATION_EDGE_FS + 5_000_000,
        }
    }

    /// The SAR converter: [`SAR_INPUT_V`] into a plant of half-life
    /// [`HALF_LIFE_FS`] from 0 V, four trials of a 4-bit DAC on a clock of
    /// four half-lives, stopped one clock after the last.
    pub fn sar() -> Self {
        Self::sar_at(SAR_INPUT_V)
    }

    /// The SAR converter at input `vin`, the comparator's threshold: the
    /// same clock and plant as [`Self::sar`].
    pub fn sar_at(vin: f64) -> Self {
        let period_fs = 4 * HALF_LIFE_FS;
        Self {
            control: Control::Sar { trial_bit: 8 },
            clock_fs: period_fs,
            plant: RcPlant::new(HALF_LIFE_FS as f64 / LN_2, 0.0, vin, vin),
            stop_fs: 5 * period_fs,
        }
    }

    /// Run the fixture through the coordinator, with a drive change taking
    /// `rise_fs` ticks, and assert that a second run repeats it exactly.
    pub fn run(&self, rise_fs: u64) -> Run {
        let run = || {
            let mut digital = Controller::new(self.control, self.clock_fs, rise_fs);
            let mut analog = self.plant.clone().with_rise_fs(rise_fs);
            let summary = Coordinator::new(Options::default())
                .run_to(&mut digital, &mut analog, self.stop_fs)
                .unwrap();
            assert_eq!(summary.final_fs, self.stop_fs);
            assert_eq!(summary.commits + 1, analog.samples.len());
            assert_eq!(summary.crossings + 1, digital.inputs.len());
            Run {
                summary,
                controller: digital,
                plant: analog,
            }
        };
        let first = run();
        assert_eq!(
            first,
            run(),
            "repeat run changed the event or voltage trace"
        );
        first
    }
}

/// What one run of a fixture recorded.
#[derive(Debug, PartialEq)]
pub struct Run {
    pub summary: RunSummary,
    pub controller: Controller,
    pub plant: RcPlant,
}
