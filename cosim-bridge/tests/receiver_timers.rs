//! A real electrical-to-logic receiver behind the coordinator. The analog
//! plant is a scripted node voltage, constant between its corners, and it
//! samples the receiver at every tick it reaches. The digital side has no
//! events of its own and feeds each level it is shown back as its drive, so a
//! transition the coordinator delivered late, or not at all, shows in the
//! shared trace of what each side did and when.
//!
//! The receiver is sampled once at each landing and the coordinator shows the
//! digital side the level it reads afterwards, as one batch and before the
//! design settles. What the receiver does within one tick is therefore its
//! own order, which section 4.6 of the co-simulation contract fixes: the
//! sample of a landing is its crossing record, and a timer due at the same
//! tick fires only if that sample still supports it.
//!
//! The run starts from the node's first corner as its operating point: the
//! receiver takes it through `E2lReceiver::initialize`, so a node outside
//! the band is reported at tick zero whatever `t_glitch` is.

use cosim_bridge::connect::e2l::{E2lReceiver, Parameters, Sample, Threshold};
use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, DigitalEngine, DigitalStatus, Options,
    RunSummary, StopReason,
};
use std::cell::RefCell;
use std::fmt;
use std::rc::Rc;

const V_SS: f64 = 0.0;
const V_DD: f64 = 3.0;
const LOW: f64 = V_SS;
const BAND: f64 = 1.5;
const HIGH: f64 = V_DD;

fn receiver(t_glitch: u64, t_x_grace: Option<u64>) -> Parameters {
    Parameters {
        v_il: Threshold::Fixed(1.0),
        v_ih: Threshold::Fixed(2.0),
        t_glitch,
        t_x_grace,
        delay: 0,
    }
}

fn levels(level: Logic) -> Vec<Logic> {
    vec![level]
}

/// One shared, ordered record of what both sides did.
#[derive(Clone, Default, Debug)]
struct Trace(Rc<RefCell<Vec<String>>>);

impl Trace {
    fn log(&self, entry: impl fmt::Display) {
        self.0.borrow_mut().push(entry.to_string());
    }

    fn take(&self) -> Vec<String> {
        self.0.take()
    }
}

/// The analog side: a node whose voltage is that of the latest waveform
/// corner at or before the tick, watched by the real receiver.
#[derive(Debug)]
struct Pin {
    receiver: E2lReceiver,
    waveform: Vec<(u64, f64)>,
    time_fs: u64,
    trace: Trace,
    advances: Vec<(u64, u64)>,
    applied: Vec<(u64, Vec<Logic>)>,
    events: Vec<(u64, Logic)>,
}

impl Pin {
    fn new(params: Parameters, waveform: &[(u64, f64)], trace: &Trace) -> Self {
        assert_eq!(waveform[0].0, 0, "the waveform must start at tick zero");
        Self {
            receiver: E2lReceiver::new(params).unwrap(),
            waveform: waveform.to_vec(),
            time_fs: 0,
            trace: trace.clone(),
            advances: Vec::new(),
            applied: Vec::new(),
            events: Vec::new(),
        }
    }

    fn voltage_at(&self, at_fs: u64) -> f64 {
        self.waveform
            .iter()
            .rev()
            .find(|(tick_fs, _)| *tick_fs <= at_fs)
            .map(|(_, v_in)| *v_in)
            .unwrap()
    }

    /// Sample the node at `at_fs`. A timer due there is resolved inside the
    /// receiver against this sample, in the receiver's own order.
    fn observe(&mut self, at_fs: u64) {
        let v_in = self.voltage_at(at_fs);
        self.receiver
            .sample(
                at_fs,
                Sample {
                    v_in,
                    v_dd: V_DD,
                    v_ss: V_SS,
                },
                |at_fs, level| self.events.push((at_fs, level)),
            )
            .unwrap();
    }
}

impl AnalogEngine for Pin {
    type Checkpoint = ();

    /// The node is a scripted voltage, so its operating point is the first
    /// corner whatever the drivers stamp: the receiver takes it as its
    /// region from tick zero.
    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.trace.log(format!("drive 0 {outputs:?}"));
        self.applied.push((0, outputs.to_vec()));
        self.receiver
            .initialize(Sample {
                v_in: self.voltage_at(0),
                v_dd: V_DD,
                v_ss: V_SS,
            })
            .unwrap();
        Ok(())
    }

    /// Stop at the next waveform corner, where the node changes, or at the
    /// end of the proposal, and sample the node there.
    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        self.advances.push((from_fs, until_fs));
        let reached_fs = self
            .waveform
            .iter()
            .map(|(tick_fs, _)| *tick_fs)
            .find(|tick_fs| *tick_fs > from_fs && *tick_fs <= until_fs)
            .unwrap_or(until_fs);
        self.time_fs = reached_fs;
        self.trace.log(format!("advance {from_fs}->{reached_fs}"));
        self.observe(reached_fs);
        Ok(AnalogStep {
            reached_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.receiver.next_wakeup_fs()
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        self.trace.log(format!("drive {at_fs} {outputs:?}"));
        self.applied.push((at_fs, outputs.to_vec()));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn restore(&mut self, _: ()) {
        unreachable!("the ideal node never offers a checkpoint");
    }
}

/// The digital side: no events of its own, driving back the level it was
/// last shown, as a buffer would.
#[derive(Debug)]
struct Feedback {
    inputs: Vec<Logic>,
    trace: Trace,
    driven: Vec<(u64, Vec<Logic>)>,
}

impl DigitalEngine for Feedback {
    fn next_event_fs(&self) -> Option<u64> {
        None
    }

    fn run_until(&mut self, _: u64, _: impl FnMut(u64)) -> DigitalStatus {
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.trace.log(format!("level {at_fs} {inputs:?}"));
        self.driven.push((at_fs, inputs.to_vec()));
        self.inputs = inputs.to_vec();
    }

    fn outputs(&self) -> Vec<Logic> {
        self.inputs.clone()
    }
}

#[derive(Debug, PartialEq)]
struct Run {
    summary: RunSummary,
    trace: Vec<String>,
    advances: Vec<(u64, u64)>,
    applied: Vec<(u64, Vec<Logic>)>,
    events: Vec<(u64, Logic)>,
    driven: Vec<(u64, Vec<Logic>)>,
}

/// Drive the pin and the feedback engine to `stop_fs` and return what each
/// recorded, having checked that a repeat run recorded the same.
fn simulate(params: Parameters, waveform: &[(u64, f64)], stop_fs: u64) -> Run {
    let run = || {
        let trace = Trace::default();
        let mut pin = Pin::new(params, waveform, &trace);
        let mut feedback = Feedback {
            inputs: vec![Logic::X],
            trace: trace.clone(),
            driven: Vec::new(),
        };
        let summary = Coordinator::new(Options::default())
            .run_to(&mut feedback, &mut pin, stop_fs)
            .unwrap();
        Run {
            summary,
            trace: trace.take(),
            advances: pin.advances,
            applied: pin.applied,
            events: pin.events,
            driven: feedback.driven,
        }
    };
    let first = run();
    assert_eq!(first, run(), "repeat run changed the trace");
    first
}

#[test]
fn a_glitch_expiry_drives_the_analog_side_before_the_next_advance() {
    let run = simulate(receiver(5, None), &[(0, BAND), (10, HIGH)], 100);
    assert_eq!(run.events, [(15, Logic::One)]);
    assert_eq!(run.summary.initial_solves, 1);
    assert_eq!(run.advances, [(0, 100), (10, 15), (15, 100)]);
    assert_eq!(
        run.trace,
        [
            "drive 0 [X]",
            "level 0 [X]",
            "advance 0->10",
            "advance 10->15",
            "level 15 [One]",
            "drive 15 [One]",
            "advance 15->100",
        ]
    );
    assert_eq!(
        run.summary,
        RunSummary {
            final_fs: 100,
            stop_reason: StopReason::StopTick,
            commits: 3,
            crossings: 0,
            initial_solves: 1
        }
    );
}

#[test]
fn a_grace_expiry_drives_the_analog_side_before_the_next_advance() {
    let run = simulate(receiver(0, Some(5)), &[(0, HIGH), (10, BAND)], 100);
    // The operating point is high, so One is reported at tick zero rather
    // than emitted, and only the grace expiry at tick 15 is an event.
    assert_eq!(run.events, [(15, Logic::X)]);
    assert_eq!(run.summary.initial_solves, 2);
    assert_eq!(run.advances, [(0, 100), (10, 15), (15, 100)]);
    assert_eq!(
        run.trace,
        [
            "drive 0 [X]",
            "level 0 [One]",
            "drive 0 [One]",
            "advance 0->10",
            "advance 10->15",
            "level 15 [X]",
            "drive 15 [X]",
            "advance 15->100",
        ]
    );
}

#[test]
fn a_sample_that_cancels_the_candidate_retires_its_deadline() {
    let run = simulate(receiver(5, None), &[(0, BAND), (10, HIGH), (12, BAND)], 100);
    assert!(run.events.is_empty());
    assert_eq!(run.summary.initial_solves, 1);
    assert_eq!(run.advances, [(0, 100), (10, 15), (12, 100)]);
    assert_eq!(run.driven, [(0, levels(Logic::X))]);
    assert_eq!(run.applied, [(0, levels(Logic::X))]);
}

#[test]
fn a_sample_that_replaces_the_candidate_moves_the_deadline() {
    let run = simulate(receiver(5, None), &[(0, BAND), (10, HIGH), (12, LOW)], 100);
    assert_eq!(run.events, [(17, Logic::Zero)]);
    assert_eq!(run.summary.initial_solves, 1);
    assert_eq!(run.advances, [(0, 100), (10, 15), (12, 17), (17, 100)]);
    assert_eq!(
        run.driven,
        [(0, levels(Logic::X)), (17, levels(Logic::Zero))]
    );
    assert_eq!(
        run.applied,
        [(0, levels(Logic::X)), (17, levels(Logic::Zero))]
    );
}

#[test]
fn only_the_final_level_of_a_tick_reaches_the_digital_side() {
    // Contract 4.6 queues the final changed value of each input as one
    // batch. The high sample at 10 arms a candidate for One with deadline
    // 15, and the node is back inside the band at 15. With no grace window
    // the candidate is dropped at its deadline and nothing changes; with a
    // zero grace window the output asks for x, which the digital side
    // already has. In both cases the One the receiver was about to emit
    // never reaches the digital side: it is shown no level at tick 15.
    for grace in [None, Some(0)] {
        let run = simulate(
            receiver(5, grace),
            &[(0, BAND), (10, HIGH), (15, BAND)],
            100,
        );
        assert_eq!(run.events, Vec::new(), "grace {grace:?}");
        assert_eq!(run.advances, [(0, 100), (10, 15), (15, 100)]);
        assert_eq!(run.driven, [(0, levels(Logic::X))], "grace {grace:?}");
        assert_eq!(run.applied, [(0, levels(Logic::X))]);
        assert_eq!(
            run.trace,
            [
                "drive 0 [X]",
                "level 0 [X]",
                "advance 0->10",
                "advance 10->15",
                "advance 15->100",
            ]
        );
        assert_eq!(
            run.summary,
            RunSummary {
                final_fs: 100,
                stop_reason: StopReason::StopTick,
                commits: 3,
                crossings: 0,
                initial_solves: 1
            }
        );
    }

    // A candidate the node still supports at its deadline is delivered
    // there, once, as the batch of that tick.
    let run = simulate(receiver(5, None), &[(0, BAND), (10, HIGH)], 100);
    assert_eq!(run.events, [(15, Logic::One)]);
    assert_eq!(
        run.driven,
        [(0, levels(Logic::X)), (15, levels(Logic::One))]
    );
}

#[test]
fn a_pulse_of_exactly_t_glitch_is_swallowed_at_the_receiver_s_deadline() {
    // Contract 4.6: crossing records before timers due at the same tick,
    // and a crossing invalidates a timer whose condition no longer holds.
    // The coordinator lands on the deadline and the receiver is sampled
    // there. The node left the high region after exactly t_glitch, so the
    // sample at the deadline no longer supports the candidate for One: it
    // is dropped, and the digital side, which drives Zero from tick zero,
    // is shown nothing.
    let run = simulate(receiver(5, None), &[(0, LOW), (10, HIGH), (15, LOW)], 100);
    assert_eq!(run.events, Vec::new());
    assert_eq!(run.driven, [(0, levels(Logic::Zero))]);
    assert_eq!(
        run.applied,
        [(0, levels(Logic::X)), (0, levels(Logic::Zero))]
    );
    assert_eq!(run.advances, [(0, 100), (10, 15), (15, 100)]);
    assert_eq!(run.summary.initial_solves, 2);

    // One tick longer and the sample at the deadline still supports the
    // candidate: One is delivered at 15, and Zero again five ticks after
    // the node went low.
    let run = simulate(receiver(5, None), &[(0, LOW), (10, HIGH), (16, LOW)], 100);
    assert_eq!(run.events, [(15, Logic::One), (21, Logic::Zero)]);
    assert_eq!(
        run.driven,
        [
            (0, levels(Logic::Zero)),
            (15, levels(Logic::One)),
            (21, levels(Logic::Zero))
        ]
    );
    // The node's corner at 16 is reached on the way to the stop tick; the
    // low sample there arms the candidate for Zero that fires at 21.
    assert_eq!(
        run.advances,
        [(0, 100), (10, 15), (15, 100), (16, 21), (21, 100)]
    );
}

#[test]
fn a_node_outside_the_band_at_the_operating_point_is_reported_at_tick_zero() {
    // With t_glitch = 5 a first sample would hold One back until tick 5.
    // The initialisation applies the region rule at once: the digital
    // side is shown One at tick zero, which changes its drive, so the
    // initial state is solved a second time under the new stamp. Nothing
    // changes at tick 5.
    let run = simulate(receiver(5, None), &[(0, HIGH)], 100);
    assert_eq!(run.events, Vec::new());
    assert_eq!(run.driven, [(0, levels(Logic::One))]);
    assert_eq!(
        run.applied,
        [(0, levels(Logic::X)), (0, levels(Logic::One))]
    );
    assert_eq!(run.summary.initial_solves, 2);
    assert_eq!(run.advances, [(0, 100)]);
    assert_eq!(
        run.trace,
        [
            "drive 0 [X]",
            "level 0 [One]",
            "drive 0 [One]",
            "advance 0->100",
        ]
    );
    assert_eq!(
        run.summary,
        RunSummary {
            final_fs: 100,
            stop_reason: StopReason::StopTick,
            commits: 1,
            crossings: 0,
            initial_solves: 2
        }
    );

    let run = simulate(receiver(5, None), &[(0, LOW)], 100);
    assert_eq!(run.events, Vec::new());
    assert_eq!(run.driven, [(0, levels(Logic::Zero))]);
    assert_eq!(run.summary.initial_solves, 2);
}

#[test]
fn a_node_inside_the_band_at_the_operating_point_is_x_with_its_grace_window_from_tick_zero() {
    // Inside the band the receiver reports x. Its grace window is timed
    // from tick zero, so the coordinator lands on tick 10, where the
    // window closes on an output that is already x: nothing changes and
    // nothing is emitted.
    let run = simulate(receiver(5, Some(10)), &[(0, BAND)], 100);
    assert_eq!(run.events, Vec::new());
    assert_eq!(run.driven, [(0, levels(Logic::X))]);
    assert_eq!(run.applied, [(0, levels(Logic::X))]);
    assert_eq!(run.summary.initial_solves, 1);
    assert_eq!(run.advances, [(0, 10), (10, 100)]);
    assert_eq!(
        run.trace,
        [
            "drive 0 [X]",
            "level 0 [X]",
            "advance 0->10",
            "advance 10->100",
        ]
    );
}
