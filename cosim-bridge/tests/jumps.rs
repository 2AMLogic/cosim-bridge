//! Threshold jumps at analog breakpoints and after a digital settle, the two
//! kinds of section 4.4 of the co-simulation contract, through the
//! coordinator with a real comparator behind them: the contract's inductor
//! and resistive-node examples, a landing where a continuous crossing and a
//! jump share the tick, and the delivery tick of each kind. Both sides write
//! one shared, ordered record of what they did, so a phase that is reported
//! late, twice or not at all shows in the order of the calls.
//!
//! A sampled level alone does not show the protocol: an engine that shows
//! the right-hand level in `comparator_levels` at the landing, or after
//! `apply_outputs`, already has it delivered on time. The tests therefore
//! also assert the jump reports themselves, with the comparator and both
//! sides, and the calls the coordinator made to get them.

use cosim_bridge::connect::e2l::{E2lReceiver, Parameters, Sample, Threshold};
use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine, DigitalStatus,
    Jump, Options, WatchSide,
};
use cosim_bridge::trace::{AnalogProbe, Quantity, RecordingAnalog};
use std::cell::RefCell;
use std::fmt;
use std::num::NonZeroU64;
use std::rc::Rc;

const PS: u64 = 1_000;
const NS: u64 = 1_000_000;

/// A 0.5 V comparator with zero receiver delay.
const THRESHOLD: f64 = 0.5;

fn comparator() -> E2lReceiver {
    E2lReceiver::new(Parameters {
        v_il: Threshold::Fixed(THRESHOLD),
        v_ih: Threshold::Fixed(THRESHOLD),
        t_glitch: 0,
        t_x_grace: None,
        delay: 0,
    })
    .unwrap()
}

fn sample(v_in: f64) -> Sample {
    Sample {
        v_in,
        v_dd: 1.0,
        v_ss: 0.0,
    }
}

fn side(q: f64) -> WatchSide {
    WatchSide {
        q,
        threshold: THRESHOLD,
    }
}

fn jump(tick_fs: u64, comparator: usize, incoming: f64, outgoing: f64) -> Jump {
    Jump {
        tick_fs,
        comparator,
        incoming: side(incoming),
        outgoing: side(outgoing),
    }
}

fn zero() -> Vec<Logic> {
    vec![Logic::Zero]
}

fn one() -> Vec<Logic> {
    vec![Logic::One]
}

fn picoseconds() -> Options {
    Options {
        precision_fs: NonZeroU64::new(PS).unwrap(),
        ..Options::default()
    }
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

/// The logic level a driver at `v_low = 0` and `v_high = 1` stamps for
/// `level`.
fn voltage(level: Logic) -> f64 {
    f64::from(u8::from(level == Logic::One))
}

/// A design whose register samples every input at each clock edge, and
/// whose driver output `drv` toggles at each tick of `toggles`. It logs the
/// batch and the settle of each tick the coordinator runs it to.
#[derive(Debug)]
struct Design {
    edges: Vec<u64>,
    toggles: Vec<u64>,
    drv: Logic,
    inputs: Vec<Logic>,
    samples: Vec<(u64, Vec<Logic>)>,
    driven: Vec<(u64, Vec<Logic>)>,
    run: Vec<u64>,
    trace: Trace,
}

impl Design {
    fn new(edges: &[u64], toggles: &[u64], trace: &Trace) -> Self {
        Self {
            edges: edges.to_vec(),
            toggles: toggles.to_vec(),
            drv: Logic::Zero,
            inputs: vec![Logic::X],
            samples: Vec::new(),
            driven: Vec::new(),
            run: Vec::new(),
            trace: trace.clone(),
        }
    }
}

impl DigitalEngine for Design {
    fn next_event_fs(&self) -> Option<u64> {
        self.edges
            .first()
            .into_iter()
            .chain(self.toggles.first())
            .copied()
            .min()
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        self.run.push(until_fs);
        while self.toggles.first().is_some_and(|&at_fs| at_fs <= until_fs) {
            self.toggles.remove(0);
            self.drv = match self.drv {
                Logic::Zero => Logic::One,
                _ => Logic::Zero,
            };
            request_breakpoint(until_fs);
        }
        while self
            .edges
            .first()
            .is_some_and(|&edge_fs| edge_fs <= until_fs)
        {
            let edge_fs = self.edges.remove(0);
            self.samples.push((edge_fs, self.inputs.clone()));
        }
        self.trace.log(format!("settle {until_fs}"));
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.driven.push((at_fs, inputs.to_vec()));
        self.trace.log(format!("batch {at_fs} {inputs:?}"));
        self.inputs = inputs.to_vec();
    }

    fn outputs(&self) -> Vec<Logic> {
        vec![self.drv]
    }
}

/// Take `receiver` through the value `q` at `tick_fs`, returning whether its
/// output changed.
fn observe(receiver: &mut E2lReceiver, tick_fs: u64, q: f64) -> bool {
    let before = receiver.output();
    receiver.sample(tick_fs, sample(q), |_, _| {}).unwrap();
    receiver.output() != before
}

// The contract's inductor: a jump at an analog breakpoint.

/// A 1 uH inductor from `out` to ground and a current source from ground to
/// `out` whose slope changes at each corner `(tick, slope)`, so that
/// `v(out) = L di/dt` jumps there. A 0.5 V comparator watches `out`.
///
/// A conservative engine lands on the first corner of the proposal with the
/// incoming value and takes the right limit there; a speculative one runs to
/// the proposal's end and reports the first corner it passed. A corner at
/// tick zero is the jump into the first transient segment: the operating
/// point of an inductor is a short, so the incoming value there is 0 V, and
/// the jump is reported at tick zero itself before any step.
struct Inductor {
    corners: Vec<(u64, f64)>,
    time_fs: u64,
    /// Corners whose right limit the engine has taken.
    taken: usize,
    speculative: bool,
    /// The negative control: report each landing as a continuous crossing
    /// and never as a jump.
    reports_crossings: bool,
    receiver: E2lReceiver,
    samples: Vec<(u64, f64)>,
    advances: Vec<(u64, u64)>,
    reports: Vec<AnalogStep>,
    restores: usize,
    trace: Trace,
}

const HENRY: f64 = 1.0e-6;
/// One milliampere per nanosecond, in amperes per second.
const SLOPE: f64 = 1.0e6;

impl Inductor {
    fn new(corners: &[(u64, f64)], trace: &Trace) -> Self {
        Self {
            corners: corners.to_vec(),
            time_fs: 0,
            taken: 0,
            speculative: false,
            reports_crossings: false,
            receiver: comparator(),
            samples: vec![(0, 0.0)],
            advances: Vec::new(),
            reports: Vec::new(),
            restores: 0,
            trace: trace.clone(),
        }
    }

    fn speculative(mut self) -> Self {
        self.speculative = true;
        self
    }

    fn reporting_crossings(mut self) -> Self {
        self.reports_crossings = true;
        self
    }

    /// The slope of the segment after `taken` corners.
    fn slope(&self, taken: usize) -> f64 {
        self.corners
            .get(taken.wrapping_sub(1))
            .map_or(0.0, |&(_, slope)| slope)
    }

    fn voltage(&self, taken: usize) -> f64 {
        HENRY * self.slope(taken)
    }

    /// Take the right limit of corner `index` at its tick: the incoming
    /// value is the point published there, and the report is the jump, with
    /// both sides, when the comparator changes side.
    fn take_corner(&mut self, index: usize) -> AnalogStep {
        let tick_fs = self.corners[index].0;
        let incoming = self.voltage(index);
        observe(&mut self.receiver, tick_fs, incoming);
        self.taken = index + 1;
        let outgoing = self.voltage(index + 1);
        let changed = observe(&mut self.receiver, tick_fs, outgoing);
        let sides = format!("{incoming} V then {outgoing} V");
        if !changed {
            // A breakpoint with no side change produces no jump record.
            self.trace
                .log(format!("no side change at {tick_fs}: {sides}"));
            return AnalogStep {
                reached_fs: tick_fs,
                crossings: Vec::new(),
                jumps: Vec::new(),
                right_limit_pending: false,
            };
        }
        let mut report = AnalogStep {
            reached_fs: tick_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        };
        if self.reports_crossings {
            self.trace
                .log(format!("report crossing at {tick_fs}: {sides}"));
            report.crossings.push(Crossing {
                tick_fs,
                comparator: 0,
            });
        } else {
            self.trace.log(format!("report jump at {tick_fs}: {sides}"));
            report.jumps.push(jump(tick_fs, 0, incoming, outgoing));
        }
        report
    }
}

impl AnalogEngine for Inductor {
    type Checkpoint = (u64, usize);

    fn initialize(&mut self, _: &[Logic]) -> AnalogResult<()> {
        self.receiver = comparator();
        // The operating point of an inductor is a short: 0 V at tick zero.
        self.receiver.initialize(sample(0.0)).unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        self.advances.push((from_fs, until_fs));
        let index = self.taken;
        let next = self.corners.get(index).copied();
        // A corner at the tick the engine is at is the jump into the first
        // transient segment: reported at that tick, before any step.
        if next.is_some_and(|(tick_fs, _)| tick_fs == from_fs) {
            self.time_fs = from_fs;
            let step = self.take_corner(index);
            self.reports.push(step.clone());
            return Ok(step);
        }
        let landing = next.filter(|&(tick_fs, _)| tick_fs > from_fs && tick_fs <= until_fs);
        // A speculative engine runs through a breakpoint inside the
        // proposal; one at the proposal's end is a landing like any other.
        let passed = self.speculative && landing.is_some_and(|(tick_fs, _)| tick_fs < until_fs);
        let reached_fs = match landing {
            Some((tick_fs, _)) if !passed => tick_fs,
            _ => until_fs,
        };
        let step = match landing {
            // The engine ran past the breakpoint and reports it; the
            // coordinator rewinds it before anything is published.
            Some((tick_fs, _)) if passed => AnalogStep {
                reached_fs,
                crossings: Vec::new(),
                jumps: vec![jump(
                    tick_fs,
                    0,
                    self.voltage(index),
                    self.voltage(index + 1),
                )],
                right_limit_pending: false,
            },
            Some(_) => {
                // The point published at the breakpoint is the incoming value.
                self.samples.push((reached_fs, self.voltage(index)));
                self.take_corner(index)
            }
            None => {
                self.samples.push((reached_fs, self.voltage(index)));
                AnalogStep {
                    reached_fs,
                    crossings: Vec::new(),
                    jumps: Vec::new(),
                    right_limit_pending: false,
                }
            }
        };
        self.time_fs = reached_fs;
        self.reports.push(step.clone());
        Ok(step)
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, _: u64, _: &[Logic]) -> AnalogResult<()> {
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn checkpoint(&self) -> Option<Self::Checkpoint> {
        self.speculative.then_some((self.time_fs, self.taken))
    }

    fn restore(&mut self, (time_fs, taken): Self::Checkpoint) {
        self.restores += 1;
        self.time_fs = time_fs;
        self.taken = 0;
        self.receiver = comparator();
        self.receiver.initialize(sample(0.0)).unwrap();
        for index in 0..taken {
            let tick_fs = self.corners[index].0;
            let (incoming, outgoing) = (self.voltage(index), self.voltage(index + 1));
            observe(&mut self.receiver, tick_fs, incoming);
            self.taken = index + 1;
            observe(&mut self.receiver, tick_fs, outgoing);
        }
    }
}

impl AnalogProbe for Inductor {
    fn variables(&self) -> Vec<(String, Quantity)> {
        vec![("v(out)".to_owned(), Quantity::Voltage)]
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for (tick_fs, value) in self.samples.drain(..) {
            emit(tick_fs, &[value]);
        }
    }
}

/// The jumps the engine reported, in order.
fn jumps(reports: &[AnalogStep]) -> Vec<Jump> {
    reports
        .iter()
        .flat_map(|step| step.jumps.iter().copied())
        .collect()
}

#[test]
fn the_inductor_jumps_are_reported_with_both_sides_and_sampled_at_their_ticks() {
    // Contract 4.4: `PWL(0 0 10n 0 11n 1m 12n 1m)` into a 1 uH inductor.
    // The slope goes from zero to 1 mA/ns at 10 ns and back at 11 ns, so
    // v(out) jumps from 0 V to 1 V and back, and a 0.5 V comparator with
    // zero delay changes side at each jump. With 1 ps precision the 10 ns
    // clock samples 1 and the 11 ns clock samples 0. The rawfile keeps the
    // incoming value at each breakpoint, as the contract's oracle did
    // (observation O12): 0 V at 10 ns, 1 V at 11 ns.
    let at = [(10 * NS, SLOPE), (11 * NS, 0.0)];
    let trace = Trace::default();
    let mut digital = Design::new(&[10 * NS, 11 * NS], &[], &trace);
    let engine = Inductor::new(&at, &trace);
    let mut analog = RecordingAnalog::new(engine).unwrap();
    let summary = Coordinator::new(picoseconds())
        .run_to(&mut digital, &mut analog, 12 * NS)
        .unwrap();
    let (engine, recording) = analog.finish().unwrap();
    let both = vec![jump(10 * NS, 0, 0.0, 1.0), jump(11 * NS, 0, 1.0, 0.0)];
    assert_eq!(jumps(&engine.reports), both);
    assert_eq!(
        engine.advances,
        [(0, 10 * NS), (10 * NS, 11 * NS), (11 * NS, 12 * NS)]
    );
    assert_eq!(engine.restores, 0);
    assert_eq!(
        digital.driven,
        [(0, zero()), (10 * NS, one()), (11 * NS, zero())]
    );
    assert_eq!(
        digital.samples,
        [(10 * NS, one()), (11 * NS, zero())],
        "the 10 ns clock samples 1 and the 11 ns clock samples 0"
    );
    assert_eq!(
        trace.take(),
        [
            "settle 0",
            "batch 0 [Zero]",
            "settle 0",
            "report jump at 10000000: 0 V then 1 V",
            "batch 10000000 [One]",
            "settle 10000000",
            "report jump at 11000000: 1 V then 0 V",
            "batch 11000000 [Zero]",
            "settle 11000000",
            "settle 12000000",
        ]
    );
    let points: Vec<(u64, Vec<f64>)> = recording
        .points()
        .map(|(tick_fs, values)| (tick_fs, values.to_vec()))
        .collect();
    assert_eq!(
        points,
        [
            (0, vec![0.0]),
            (10 * NS, vec![0.0]),
            (11 * NS, vec![1.0]),
            (12 * NS, vec![0.0])
        ]
    );
    assert_eq!((recording.step_count(), summary.commits), (3, 3));
    assert_eq!((summary.crossings, recording.rollback_count()), (2, 0));

    // A speculative engine run with the same clocks never passes a
    // breakpoint, since each proposal ends on one, and gives the same run.
    let trace = Trace::default();
    let mut digital = Design::new(&[10 * NS, 11 * NS], &[], &trace);
    let engine = Inductor::new(&at, &trace).speculative();
    let mut analog = RecordingAnalog::new(engine).unwrap();
    let repeated = Coordinator::new(picoseconds())
        .run_to(&mut digital, &mut analog, 12 * NS)
        .unwrap();
    let (engine, spec) = analog.finish().unwrap();
    assert_eq!(
        engine.advances,
        [(0, 10 * NS), (10 * NS, 11 * NS), (11 * NS, 12 * NS)]
    );
    assert_eq!(engine.restores, 0, "the clocks bound every proposal");
    assert_eq!(jumps(&engine.reports), both);
    assert_eq!(repeated, summary);
    let spec_points: Vec<(u64, Vec<f64>)> = spec
        .points()
        .map(|(tick_fs, values)| (tick_fs, values.to_vec()))
        .collect();
    assert_eq!(spec_points, points);
    assert_eq!(spec.rollback_count(), 0);
}

#[test]
fn a_jump_between_grid_ticks_is_delivered_at_the_first_grid_tick_after_it() {
    // Section 3 of the contract: a breakpoint jump is due at the first grid
    // tick at or after it. With the breakpoints half a picosecond after the
    // clocks, each proposal runs through one, so a speculative engine reports
    // the breakpoint it passed, is rewound to the interval start and lands on
    // it, and the batches and samples are those of the conservative run: the
    // jump lands at 10 ns and a half, is delivered at 11 ps after that, and
    // the clock at 11 ns samples it.
    let first = 10 * NS + PS / 2;
    let second = 11 * NS + PS / 2;
    let late = [(first, SLOPE), (second, 0.0)];
    let due = |tick_fs: u64| tick_fs.div_ceil(PS) * PS;
    assert_eq!((due(first), due(second)), (10 * NS + PS, 11 * NS + PS));
    let run = |engine: Inductor| {
        let trace = Trace::default();
        let mut digital = Design::new(&[11 * NS, 12 * NS], &[], &trace);
        let mut analog = RecordingAnalog::new(engine).unwrap();
        let summary = Coordinator::new(picoseconds())
            .run_to(&mut digital, &mut analog, 12 * NS)
            .unwrap();
        (analog.finish().unwrap(), digital, summary)
    };
    let ((conservative, conserved), digital, summary) =
        run(Inductor::new(&late, &Trace::default()));
    let ((speculative, rolled_back), repeat, repeated) =
        run(Inductor::new(&late, &Trace::default()).speculative());
    let batches = [(0, zero()), (10 * NS + PS, one()), (11 * NS + PS, zero())];
    let samples = [(11 * NS, one()), (12 * NS, zero())];
    assert_eq!(digital.driven, batches);
    assert_eq!(digital.samples, samples);
    assert_eq!(
        conservative.advances,
        [
            (0, 11 * NS),
            (first, due(first)),
            (due(first), 11 * NS),
            (11 * NS, 12 * NS),
            (second, due(second)),
            (due(second), 12 * NS),
        ]
    );
    assert_eq!(
        jumps(&conservative.reports),
        [jump(first, 0, 0.0, 1.0), jump(second, 0, 1.0, 0.0)]
    );
    assert_eq!(conserved.rollback_count(), 0);

    assert_eq!(repeat.driven, batches);
    assert_eq!(repeat.samples, samples);
    assert_eq!(
        speculative.advances,
        [
            (0, 11 * NS),
            (0, first),
            (first, due(first)),
            (due(first), 11 * NS),
            (11 * NS, 12 * NS),
            (11 * NS, second),
            (second, due(second)),
            (due(second), 12 * NS),
        ]
    );
    assert_eq!(speculative.restores, 2);
    assert_eq!(
        jumps(&speculative.reports),
        [
            jump(first, 0, 0.0, 1.0),
            jump(first, 0, 0.0, 1.0),
            jump(second, 0, 1.0, 0.0),
            jump(second, 0, 1.0, 0.0)
        ],
        "each breakpoint is reported once as passed and once at its landing"
    );
    assert_eq!(repeated.commits, summary.commits);
    assert_eq!(repeated.crossings, summary.crossings);
    assert_eq!(rolled_back.rollback_count(), 2);
    assert_eq!(rolled_back.step_count(), conserved.step_count());
    let points = |trace: &cosim_bridge::trace::AnalogTrace| -> Vec<(u64, Vec<f64>)> {
        trace
            .points()
            .map(|(tick_fs, values)| (tick_fs, values.to_vec()))
            .collect()
    };
    assert_eq!(points(&rolled_back), points(&conserved));
}

#[test]
fn a_speculative_inductor_is_rewound_to_the_breakpoint_it_passed() {
    // Without a design event at the breakpoints, a speculative engine runs
    // the first proposal through both of them, reports the first, and is
    // rewound to the interval start before anything is published; the next
    // proposal runs through the second. Each breakpoint is reported once as
    // passed and once at its landing. The batches are those of the
    // conservative run with the clocks of the contract's example, and the
    // trace is that of the conservative run without them.
    let at = [(10 * NS, SLOPE), (11 * NS, 0.0)];
    let run = |edges: &[u64], engine: Inductor| {
        let trace = Trace::default();
        let mut digital = Design::new(edges, &[], &trace);
        let mut analog = RecordingAnalog::new(engine).unwrap();
        let summary = Coordinator::new(picoseconds())
            .run_to(&mut digital, &mut analog, 12 * NS)
            .unwrap();
        (analog.finish().unwrap(), digital, summary)
    };
    let ((conservative, conservative_trace), clocked, _) =
        run(&[10 * NS, 11 * NS], Inductor::new(&at, &Trace::default()));
    let ((_, unclocked_trace), _, unclocked_summary) =
        run(&[], Inductor::new(&at, &Trace::default()));
    let trace = Trace::default();
    let mut digital = Design::new(&[], &[], &trace);
    let engine = Inductor::new(&at, &trace).speculative();
    let mut analog = RecordingAnalog::new(engine).unwrap();
    let summary = Coordinator::new(picoseconds())
        .run_to(&mut digital, &mut analog, 12 * NS)
        .unwrap();
    let (engine, recording) = analog.finish().unwrap();
    assert_eq!(
        engine.advances,
        [
            (0, 12 * NS),
            (0, 10 * NS),
            (10 * NS, 12 * NS),
            (10 * NS, 11 * NS),
            (11 * NS, 12 * NS)
        ]
    );
    assert_eq!(engine.restores, 2);
    let both = [jump(10 * NS, 0, 0.0, 1.0), jump(11 * NS, 0, 1.0, 0.0)];
    assert_eq!(
        jumps(&engine.reports),
        [both[0], both[0], both[1], both[1]],
        "each breakpoint is reported once as passed and once at its landing"
    );
    assert_eq!(jumps(&conservative.reports), both);
    assert_eq!(digital.driven, clocked.driven);
    assert_eq!(clocked.samples, [(10 * NS, one()), (11 * NS, zero())]);
    assert_eq!(summary.commits, unclocked_summary.commits);
    assert_eq!(summary.crossings, unclocked_summary.crossings);
    assert_eq!(recording.step_count(), unclocked_trace.step_count());
    assert_eq!(recording.rollback_count(), 2);
    let points = |trace: &cosim_bridge::trace::AnalogTrace| -> Vec<(u64, Vec<f64>)> {
        trace
            .points()
            .map(|(tick_fs, values)| (tick_fs, values.to_vec()))
            .collect()
    };
    assert_eq!(points(&recording), points(&unclocked_trace));
    assert_eq!(points(&recording), points(&conservative_trace));
}

#[test]
fn an_engine_that_reports_the_landing_as_a_crossing_passes_the_samples_but_not_the_report() {
    // Negative control for the inductor test. An engine double that shows
    // the right-hand level at each breakpoint, but reports the landing as a
    // continuous crossing and never as a jump, samples exactly as the
    // contract's example does. The assertion that distinguishes it is the
    // one on the jump reports, which fails on this double.
    let at = [(10 * NS, SLOPE), (11 * NS, 0.0)];
    let trace = Trace::default();
    let mut digital = Design::new(&[10 * NS, 11 * NS], &[], &trace);
    let mut engine = Inductor::new(&at, &trace).reporting_crossings();
    Coordinator::new(picoseconds())
        .run_to(&mut digital, &mut engine, 12 * NS)
        .unwrap();
    assert_eq!(digital.samples, [(10 * NS, one()), (11 * NS, zero())]);
    assert_eq!(
        digital.driven,
        [(0, zero()), (10 * NS, one()), (11 * NS, zero())]
    );
    assert!(jumps(&engine.reports).is_empty());
    assert_ne!(
        jumps(&engine.reports),
        [jump(10 * NS, 0, 0.0, 1.0), jump(11 * NS, 0, 1.0, 0.0)]
    );
}

#[test]
fn a_jump_into_the_first_transient_segment_is_due_at_the_first_tick_after_zero() {
    // Contract 4.4, "Jumps after a digital settle": at startup the settled
    // initial state is the incoming state of the first transient segment. A
    // current whose slope is 1 mA/ns from tick zero has v(out) = 0 V at the
    // operating point, an inductor being a short there, and 1 V on entering
    // the transient. The jump is reported by the first advance at tick zero
    // itself and is due at the first tick after zero: the tick-zero batch
    // still carries 0, and a clock at 1 ps samples 1.
    let trace = Trace::default();
    let mut digital = Design::new(&[PS], &[], &trace);
    let mut engine = Inductor::new(&[(0, SLOPE)], &trace);
    let mut coordinator = Coordinator::new(picoseconds());
    let first = coordinator.run_to(&mut digital, &mut engine, PS).unwrap();
    assert_eq!(engine.advances, [(0, PS), (0, PS)]);
    assert_eq!(jumps(&engine.reports), [jump(0, 0, 0.0, 1.0)]);
    assert_eq!(engine.reports[0].reached_fs, 0);
    assert_eq!(first.final_fs, PS);
    assert_eq!(digital.driven, [(0, zero()), (PS, one())]);
    assert_eq!(digital.samples, [(PS, one())]);
    assert_eq!(
        trace.take(),
        [
            "settle 0",
            "batch 0 [Zero]",
            "settle 0",
            "report jump at 0: 0 V then 1 V",
            "batch 1000 [One]",
            "settle 1000",
        ]
    );
    let rest = coordinator
        .run_to(&mut digital, &mut engine, 2 * PS)
        .unwrap();
    assert_eq!(engine.advances, [(0, PS), (0, PS), (PS, 2 * PS)]);
    assert_eq!(rest.final_fs, 2 * PS);
}

// The contract's resistive node: a jump after a digital settle.

/// A driver on a node without capacitance, watched by a 0.5 V comparator.
/// The node follows the driver's stamp with zero rise time. The engine
/// shows the node at the settle and reports the jump a new stamp causes
/// through its next advance, at the settled tick itself.
#[derive(Debug)]
struct ResistiveNode {
    node: f64,
    stamp: f64,
    /// The tick of a stamp that is not in `node` yet.
    unsettled: Option<u64>,
    receiver: E2lReceiver,
    advances: Vec<(u64, u64)>,
    reports: Vec<AnalogStep>,
    trace: Trace,
}

impl ResistiveNode {
    fn new(trace: &Trace) -> Self {
        let mut receiver = comparator();
        receiver.initialize(sample(0.0)).unwrap();
        Self {
            node: 0.0,
            stamp: 0.0,
            unsettled: None,
            receiver,
            advances: Vec::new(),
            reports: Vec::new(),
            trace: trace.clone(),
        }
    }
}

impl AnalogEngine for ResistiveNode {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.apply_outputs(0, outputs)?;
        self.node = self.stamp;
        self.unsettled = None;
        self.receiver.initialize(sample(self.node)).unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        self.advances.push((from_fs, until_fs));
        let step = if self.unsettled == Some(from_fs) {
            // The right-limit solve, before any step and at the settled tick.
            self.unsettled = None;
            let incoming = self.node;
            self.node = self.stamp;
            let changed = observe(&mut self.receiver, from_fs, self.node);
            self.trace.log(format!(
                "report jump at {from_fs}: {incoming} V then {} V, limit {until_fs}",
                self.node
            ));
            AnalogStep {
                reached_fs: from_fs,
                crossings: Vec::new(),
                jumps: if changed {
                    vec![jump(from_fs, 0, incoming, self.node)]
                } else {
                    Vec::new()
                },
                right_limit_pending: false,
            }
        } else {
            AnalogStep {
                reached_fs: until_fs,
                crossings: Vec::new(),
                jumps: Vec::new(),
                right_limit_pending: false,
            }
        };
        self.reports.push(step.clone());
        Ok(step)
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        let stamp = voltage(outputs[0]);
        if stamp != self.stamp {
            self.stamp = stamp;
            self.unsettled = Some(at_fs);
        }
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn restore(&mut self, _: ()) {
        unreachable!("no checkpoint is offered");
    }
}

#[test]
fn a_jump_after_a_settle_is_reported_at_the_settled_tick_and_delivered_at_the_next_one() {
    // Contract 4.4: with 1 ps precision a digital event at 10 ps changes a
    // driver from 0 V to 1 V with zero rise time. A 0.5 V comparator with
    // zero delay watches the resistive node. At 10 ps the published node
    // value is 0 V and the digital settle sees the receiver at 0. The
    // right-hand solve gives 1 V and reports the upward jump at 10 ps, with
    // the advance limit later than that. The analog engine commits 11 ps
    // before the receiver delivers 1 in the 11 ps input batch, and the
    // design event at 11 ps samples 1.
    let trace = Trace::default();
    let mut digital = Design::new(&[10 * PS, 11 * PS], &[10 * PS], &trace);
    let mut node = ResistiveNode::new(&trace);
    let mut coordinator = Coordinator::new(picoseconds());
    // Stop at the tick of the event: the settle applies the new stamp and
    // the call returns before the engine takes the right limit.
    let at_stop = coordinator
        .run_to(&mut digital, &mut node, 10 * PS)
        .unwrap();
    assert_eq!(at_stop.final_fs, 10 * PS);
    assert_eq!(digital.driven, [(0, zero())]);
    assert_eq!(digital.samples, [(10 * PS, zero())]);
    assert_eq!(node.advances, [(0, 10 * PS)]);
    assert!(jumps(&node.reports).is_empty());

    let rest = coordinator
        .run_to(&mut digital, &mut node, 12 * PS)
        .unwrap();
    assert_eq!(rest.final_fs, 12 * PS);
    assert_eq!(
        node.advances,
        [
            (0, 10 * PS),
            (10 * PS, 11 * PS),
            (10 * PS, 11 * PS),
            (11 * PS, 12 * PS)
        ]
    );
    assert_eq!(node.reports[1].reached_fs, 10 * PS);
    assert_eq!(jumps(&node.reports), [jump(10 * PS, 0, 0.0, 1.0)]);
    assert_eq!(digital.driven, [(0, zero()), (11 * PS, one())]);
    assert_eq!(
        digital.samples,
        [(10 * PS, zero()), (11 * PS, one())],
        "the settle at 10 ps still sees 0 and the event at 11 ps samples 1"
    );
    assert_eq!(digital.run, [0, 0, 10 * PS, 11 * PS, 12 * PS]);
    assert_eq!(
        trace.take(),
        [
            "settle 0",
            "batch 0 [Zero]",
            "settle 0",
            "settle 10000",
            "report jump at 10000: 0 V then 1 V, limit 11000",
            "batch 11000 [One]",
            "settle 11000",
            "settle 12000",
        ]
    );

    // The stamp does not change again, so the later advances report nothing.
    assert!(node.reports[2..]
        .iter()
        .all(|step| step.crossings.is_empty() && step.jumps.is_empty()));
}

// A landing where a continuous crossing and a jump share the tick.

/// A landing at 20 at an analog breakpoint where comparator 0 crosses its
/// threshold continuously and comparator 1 changes side across the
/// breakpoint. The engine lands with its incoming values, reports the
/// continuous crossing first with the right limit pending, and takes the
/// right limit on the completion call at the same tick.
#[derive(Debug, Default)]
enum Phase {
    #[default]
    Crossing,
    Jump,
    Done,
}

#[derive(Debug)]
struct Shared {
    phase: Phase,
    levels: Vec<Logic>,
    advances: Vec<(u64, u64)>,
    trace: Trace,
}

impl Shared {
    fn new(trace: &Trace) -> Self {
        Self {
            phase: Phase::default(),
            levels: vec![Logic::X, Logic::X],
            advances: Vec::new(),
            trace: trace.clone(),
        }
    }
}

impl AnalogEngine for Shared {
    type Checkpoint = ();

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        self.advances.push((from_fs, until_fs));
        let reached = |right_limit_pending| AnalogStep {
            reached_fs: until_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending,
        };
        Ok(match self.phase {
            Phase::Crossing if until_fs >= 20 => {
                self.phase = Phase::Jump;
                self.levels[0] = Logic::One;
                self.trace.log(format!(
                    "advance {from_fs}->{until_fs}: crossing 0, right limit pending"
                ));
                AnalogStep {
                    reached_fs: 20,
                    crossings: vec![Crossing {
                        tick_fs: 20,
                        comparator: 0,
                    }],
                    jumps: Vec::new(),
                    right_limit_pending: true,
                }
            }
            Phase::Crossing => reached(false),
            Phase::Jump => {
                self.phase = Phase::Done;
                self.levels[1] = Logic::One;
                self.trace
                    .log(format!("advance {from_fs}->{until_fs}: jump 1"));
                AnalogStep {
                    reached_fs: from_fs,
                    crossings: Vec::new(),
                    jumps: vec![jump(from_fs, 1, 0.0, 1.0)],
                    right_limit_pending: false,
                }
            }
            Phase::Done => {
                self.trace
                    .log(format!("advance {from_fs}->{until_fs}: reached"));
                reached(false)
            }
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, _: u64, _: &[Logic]) -> AnalogResult<()> {
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.levels.clone()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("no checkpoint is offered");
    }
}

#[test]
fn a_crossing_and_a_jump_on_one_landing_take_their_phases_in_the_contract_order() {
    // Contract 4.2 and 4.4: the continuous watch fires on the landing, so
    // it is returned first with the right limit marked pending; the
    // coordinator calls again at the landing tick before the digital settle,
    // and that call completes the right limit with the jump. Each phase is
    // consumed once, and the clock at the tick sees the final level.
    let trace = Trace::default();
    let mut digital = Design::new(&[20], &[], &trace);
    let mut analog = Shared::new(&trace);
    let summary = Coordinator::new(Options::default())
        .run_to(&mut digital, &mut analog, 30)
        .unwrap();
    assert_eq!(analog.advances, [(0, 20), (20, 20), (20, 30)]);
    let both = vec![Logic::One, Logic::One];
    assert_eq!(digital.driven, [(0, vec![Logic::X, Logic::X]), (20, both)]);
    assert_eq!(digital.samples, [(20, vec![Logic::One, Logic::One])]);
    assert_eq!((summary.commits, summary.crossings), (2, 1));
    assert_eq!(
        trace.take(),
        [
            "settle 0",
            "batch 0 [X, X]",
            "settle 0",
            "advance 0->20: crossing 0, right limit pending",
            "advance 20->20: jump 1",
            "batch 20 [One, One]",
            "settle 20",
            "advance 20->30: reached",
            "settle 30",
        ]
    );
}
