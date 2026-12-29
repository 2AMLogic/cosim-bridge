//! A run starts from a consistent initial state, as section 4.5 of the
//! co-simulation contract orders. On the analog side a logic-to-electrical
//! driver, or a bidirectional pin, charges a capacitor that resistive loads
//! shunt and an electrical-to-logic receiver watches. The capacitor is open
//! at the operating point, so the node rests at the Thévenin divider of the
//! driver's static stamp and the loads; between events it relaxes to that
//! divider exponentially, with the time constant `C / g`. Each test derives
//! what it expects from the circuit.

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::bidir::{Bidir, Mode};
use cosim_bridge::connect::e2l::{self, E2lReceiver, Sample, Threshold};
use cosim_bridge::connect::l2e::{self, L2eDriver, Stamp, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, DigitalEngine, DigitalStatus, Error,
    Options, RunSummary,
};
use cosim_bridge::trace::{
    write_bundle, AnalogProbe, AnalogTrace, BundleOptions, DigitalProbe, Quantity, RawEncoding,
    RecordingAnalog, RecordingDigital, StreamingBundle, RAW_FILE, SUMMARY_FILE,
};
use std::fs;
use std::num::NonZeroU32;
use std::path::{Path, PathBuf};

const FS_PER_SECOND: f64 = 1.0e15;
const NS: u64 = 1_000_000;
const V_DD: f64 = 1.8;
const C_LOAD: f64 = 1.0e-12;

type Combine = fn(&[Logic], Logic) -> Vec<Logic>;

/// The digital side: a gate whose output is a function of the level it was
/// last shown and of the level its own events hold, which stands in for the
/// state of the design.
#[derive(Debug)]
struct Gate {
    combine: Combine,
    inputs: Vec<Logic>,
    level: Logic,
    events: Vec<(u64, Logic)>,
    driven: Vec<(u64, Vec<Logic>)>,
}

impl Gate {
    fn new(combine: Combine) -> Self {
        Self {
            combine,
            inputs: vec![Logic::X],
            level: Logic::X,
            events: Vec::new(),
            driven: Vec::new(),
        }
    }

    fn holding(mut self, level: Logic) -> Self {
        self.level = level;
        self
    }

    fn reading(mut self, input: Logic) -> Self {
        self.inputs = vec![input];
        self
    }

    fn driving_at(mut self, at_fs: u64, level: Logic) -> Self {
        self.events.push((at_fs, level));
        self
    }
}

impl DigitalEngine for Gate {
    fn next_event_fs(&self) -> Option<u64> {
        self.events.first().map(|event| event.0)
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        while self.events.first().is_some_and(|event| event.0 <= until_fs) {
            let (at_fs, level) = self.events.remove(0);
            self.level = level;
            request_breakpoint(at_fs);
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.driven.push((at_fs, inputs.to_vec()));
        self.inputs = inputs.to_vec();
    }

    fn outputs(&self) -> Vec<Logic> {
        (self.combine)(&self.inputs, self.level)
    }
}

impl DigitalProbe for Gate {}

/// The output is the level the design holds, whatever the comparator says.
fn scheduled(_: &[Logic], level: Logic) -> Vec<Logic> {
    vec![level]
}

/// The output is the comparator's level once it is known, and the power-on
/// level until then.
fn tracks_once_known(inputs: &[Logic], power_on: Logic) -> Vec<Logic> {
    vec![match inputs[0] {
        Logic::X => power_on,
        level => level,
    }]
}

fn inverter(inputs: &[Logic], _: Logic) -> Vec<Logic> {
    vec![match inputs[0] {
        Logic::Zero => Logic::One,
        Logic::One => Logic::Zero,
        other => other,
    }]
}

/// The voltage of a capacitor `c` after `dt_fs`, from `start`, in parallel
/// with a conductance `g` that carries the Norton current `i`: it relaxes to
/// `i / g` with the time constant `c / g`.
fn relaxed(start: f64, g: f64, i: f64, c: f64, dt_fs: u64) -> f64 {
    let rest = i / g;
    rest + (start - rest) * (-(dt_fs as f64 / FS_PER_SECOND) * g / c).exp()
}

/// A load resistance to ground, as `(conductance, voltage)`.
fn to_ground(resistance: f64) -> (f64, f64) {
    (resistance.recip(), 0.0)
}

fn driver(r_out_low: f64, r_out_high: f64, x_policy: XPolicy) -> l2e::Parameters {
    l2e::Parameters {
        levels: l2e::Levels::Volts,
        v_low: 0.0,
        v_high: V_DD,
        r_out_low,
        r_out_high,
        r_off: 1.0e9,
        c_load: C_LOAD,
        t_rise: 0,
        t_fall: 0,
        x_policy,
    }
}

fn comparator(v_il: f64, v_ih: f64) -> e2l::Parameters {
    e2l::Parameters {
        v_il: Threshold::Fixed(v_il),
        v_ih: Threshold::Fixed(v_ih),
        t_glitch: 0,
        t_x_grace: None,
        delay: 0,
    }
}

fn options(max_initial_solves: u32) -> Options {
    Options {
        max_initial_solves: NonZeroU32::new(max_initial_solves).unwrap(),
        ..Options::default()
    }
}

fn within(actual: f64, expected: f64, what: &str) {
    assert!(
        (actual - expected).abs() <= 1e-9 * expected.abs(),
        "{what}: measured {actual}, expected {expected}"
    );
}

/// The analog side: a driver's Thevenin source into its load capacitance,
/// shunted by resistive loads and watched by a receiver. With
/// `operating_point` set it solves the initial state; without it, it starts
/// as every run did before tick zero was initialised, from the off stamp and
/// the voltage it was built with.
#[derive(Debug)]
struct RcDriver {
    driver: L2eDriver,
    receiver: E2lReceiver,
    loads: Vec<(f64, f64)>,
    operating_point: bool,
    time_fs: u64,
    voltage: f64,
    fault: Option<l2e::Error>,
    /// The node voltage each initial-state solve left, in order.
    solved: Vec<f64>,
    advances: Vec<(u64, u64)>,
    fresh: Vec<(u64, [f64; 3])>,
}

impl RcDriver {
    fn new(
        params: l2e::Parameters,
        loads: Vec<(f64, f64)>,
        receiver: e2l::Parameters,
        operating_point: bool,
    ) -> Self {
        let mut node = Self {
            driver: L2eDriver::new(params).unwrap(),
            receiver: E2lReceiver::new(receiver).unwrap(),
            loads,
            operating_point,
            time_fs: 0,
            voltage: 0.0,
            fault: None,
            solved: Vec::new(),
            advances: Vec::new(),
            fresh: Vec::new(),
        };
        node.report(0);
        node
    }

    /// The total conductance and Norton current of the stamp and the loads.
    fn norton(&self, stamp: Stamp) -> (f64, f64) {
        self.loads.iter().fold(
            (stamp.conductance, stamp.conductance * stamp.voltage),
            |(g, i), &(conductance, voltage)| (g + conductance, i + conductance * voltage),
        )
    }

    fn sample(&self) -> Sample {
        Sample {
            v_in: self.voltage,
            v_dd: V_DD,
            v_ss: 0.0,
        }
    }

    fn report(&mut self, at_fs: u64) {
        let stamp = self.driver.stamp_at(at_fs).unwrap();
        let current = stamp.conductance * (stamp.voltage - self.voltage);
        self.fresh
            .push((at_fs, [self.voltage, stamp.voltage, current]));
    }

    fn drive(&mut self, result: Result<(), l2e::Error>) {
        if let Err(error) = result {
            self.fault.get_or_insert(error);
        }
    }
}

impl AnalogEngine for RcDriver {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        if !self.operating_point {
            // What the trait default does: the driver takes the level as a
            // transition at tick zero and the node keeps the voltage it was
            // built with.
            return self.apply_outputs(0, outputs);
        }
        let initialized = self.driver.initialize(outputs[0]);
        self.drive(initialized);
        let (g, i) = self.norton(self.driver.stamp_at(0).unwrap());
        self.voltage = i / g;
        self.solved.push(self.voltage);
        self.receiver.initialize(self.sample()).unwrap();
        self.report(0);
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        self.advances.push((from_fs, until_fs));
        let stamp = self.driver.stamp_at(from_fs).unwrap();
        let (g, i) = self.norton(stamp);
        self.voltage = relaxed(self.voltage, g, i, stamp.c_load, until_fs - from_fs);
        self.time_fs = until_fs;
        self.report(until_fs);
        self.receiver
            .sample(until_fs, self.sample(), |_, _| {})
            .unwrap();
        Ok(AnalogStep {
            reached_fs: until_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        let driven = self.driver.drive(at_fs, outputs[0], |_| {});
        self.drive(driven);
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.receiver.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the node never offers a checkpoint");
    }
}

impl AnalogProbe for RcDriver {
    fn variables(&self) -> Vec<(String, Quantity)> {
        vec![
            ("v(pin)".to_owned(), Quantity::Voltage),
            ("v(drv)".to_owned(), Quantity::Voltage),
            ("i(l2e)".to_owned(), Quantity::Current),
        ]
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for (at_fs, values) in self.fresh.drain(..) {
            emit(at_fs, &values);
        }
    }
}

/// The analog side of a bus: a bidirectional pin on a capacitor that a
/// pull-up to `v_high` shunts.
#[derive(Debug)]
struct RcBus {
    pin: Bidir,
    g_pull: f64,
    time_fs: u64,
    voltage: f64,
    /// The node voltage each initial-state solve left, in order.
    solved: Vec<f64>,
    fresh: Vec<(u64, [f64; 2])>,
}

impl RcBus {
    fn new(pin: Bidir, r_pull: f64) -> Self {
        let mut bus = Self {
            pin,
            g_pull: r_pull.recip(),
            time_fs: 0,
            voltage: 0.0,
            solved: Vec::new(),
            fresh: Vec::new(),
        };
        bus.report(0);
        bus
    }

    fn norton(&self, stamp: Stamp) -> (f64, f64) {
        (
            stamp.conductance + self.g_pull,
            stamp.conductance * stamp.voltage + self.g_pull * V_DD,
        )
    }

    fn report(&mut self, at_fs: u64) {
        let stamp = self.pin.stamp_at(at_fs).unwrap();
        let current = stamp.conductance * (stamp.voltage - self.voltage);
        self.fresh.push((at_fs, [self.voltage, current]));
    }
}

impl AnalogEngine for RcBus {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.pin.initialize_driver(outputs[0]).unwrap();
        let (g, i) = self.norton(self.pin.stamp_at(0).unwrap());
        self.voltage = i / g;
        self.solved.push(self.voltage);
        self.pin
            .initialize_receiver(Sample {
                v_in: self.voltage,
                v_dd: V_DD,
                v_ss: 0.0,
            })
            .unwrap();
        self.report(0);
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let stamp = self.pin.stamp_at(from_fs).unwrap();
        let (g, i) = self.norton(stamp);
        self.voltage = relaxed(self.voltage, g, i, stamp.c_load, until_fs - from_fs);
        self.time_fs = until_fs;
        self.report(until_fs);
        self.pin
            .sample(
                until_fs,
                Sample {
                    v_in: self.voltage,
                    v_dd: V_DD,
                    v_ss: 0.0,
                },
                |_, _| {},
            )
            .unwrap();
        Ok(AnalogStep {
            reached_fs: until_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        self.pin.drive(at_fs, outputs[0], |_| {}).unwrap();
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.pin.output()]
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.pin.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the bus never offers a checkpoint");
    }
}

impl AnalogProbe for RcBus {
    fn variables(&self) -> Vec<(String, Quantity)> {
        vec![
            ("v(bus)".to_owned(), Quantity::Voltage),
            ("i(pin)".to_owned(), Quantity::Current),
        ]
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for (at_fs, values) in self.fresh.drain(..) {
            emit(at_fs, &values);
        }
    }
}

/// One run through the recorders and the real coordinator, with the points
/// of the rawfile the analog trace writes: one row per point, time first,
/// of which the last on a tick is the one kept.
struct Run<A> {
    result: Result<RunSummary, Error>,
    now_fs: u64,
    gate: Gate,
    node: A,
    points: Vec<Vec<f64>>,
}

fn simulate<A: AnalogEngine + AnalogProbe>(
    options: Options,
    gate: Gate,
    node: A,
    stop_fs: u64,
) -> Run<A> {
    let mut gate = RecordingDigital::new(gate, &["drv"], &["sense"]).unwrap();
    let mut node = RecordingAnalog::new(node).unwrap();
    let mut coordinator = Coordinator::new(options);
    let result = coordinator.run_to(&mut gate, &mut node, stop_fs);
    let (gate, _) = gate.finish().unwrap();
    let (node, trace) = node.finish().unwrap();
    Run {
        result,
        now_fs: coordinator.now_fs(),
        gate,
        node,
        points: kept_points(&trace),
    }
}

/// The rows of a binary rawfile, one per point: `width` doubles each,
/// time first.
fn raw_points(bytes: &[u8], width: usize) -> Vec<Vec<f64>> {
    let marker = b"\nBinary:\n";
    let at = bytes
        .windows(marker.len())
        .position(|window| window == marker)
        .unwrap()
        + marker.len();
    let doubles: Vec<f64> = bytes[at..]
        .as_chunks::<8>()
        .0
        .iter()
        .map(|double| f64::from_le_bytes(*double))
        .collect();
    doubles.chunks_exact(width).map(<[f64]>::to_vec).collect()
}

/// The rows the rawfile holds: of several points on one tick, the last.
fn kept_points(trace: &AnalogTrace) -> Vec<Vec<f64>> {
    let mut bytes = Vec::new();
    trace.write_raw(&mut bytes, RawEncoding::Binary).unwrap();
    raw_points(&bytes, trace.variable_count())
}

fn ticks(run: &Run<impl Sized>) -> Vec<u64> {
    run.points
        .iter()
        .map(|row| (row[0] * FS_PER_SECOND).round() as u64)
        .collect()
}

fn levels(level: Logic) -> Vec<Logic> {
    vec![level]
}

const R_OUT: f64 = 1.0e3;
const R_LOAD: f64 = 3.0e3;
const STOP_FS: u64 = 3 * NS;

#[test]
fn a_driver_at_logic_one_holds_its_divider_from_tick_zero() {
    // The capacitor is open at the operating point, so the node rests at the
    // divider of r_out_high and the load, v_high * 3 / (1 + 3) = 1.35 V, and
    // the driver supplies the load current, 1.35 V / 3 kOhm = 0.45 mA. The
    // comparator reads high from tick zero, so the digital side is never
    // shown x, and with the driver held at one nothing moves afterwards.
    let expected = V_DD * R_LOAD / (R_OUT + R_LOAD);
    let run = simulate(
        Options::default(),
        Gate::new(scheduled)
            .holding(Logic::One)
            .driving_at(NS, Logic::One),
        RcDriver::new(
            driver(R_OUT, R_OUT, XPolicy::MidRail),
            vec![to_ground(R_LOAD)],
            comparator(0.6, 1.2),
            true,
        ),
        STOP_FS,
    );
    let summary = run.result.as_ref().unwrap();
    assert_eq!((summary.initial_solves, summary.commits), (1, 2));
    assert_eq!(run.node.solved, [expected]);
    assert_eq!(run.gate.driven, [(0, levels(Logic::One))]);
    assert_eq!(ticks(&run), [0, NS, STOP_FS]);
    for row in &run.points {
        within(row[1], expected, "v(pin)");
        assert_eq!(row[2], V_DD, "the source holds v_high from tick zero");
        within(row[3], expected / R_LOAD, "i(l2e)");
    }

    // A load that draws no direct current leaves the node at v_high itself.
    let run = simulate(
        Options::default(),
        Gate::new(scheduled).holding(Logic::One),
        RcDriver::new(
            driver(R_OUT, R_OUT, XPolicy::MidRail),
            vec![],
            comparator(0.6, 1.2),
            true,
        ),
        STOP_FS,
    );
    within(run.node.solved[0], V_DD, "v(pin) without a load");
    within(run.points[0][1], V_DD, "v(pin) without a load");
    assert!(run.points[0][3].abs() <= 1e-12, "i(l2e) without a load");
}

#[test]
fn the_same_node_started_from_the_off_state_gets_a_false_edge_at_the_start() {
    // Negative control. Without the operating-point solve the driver starts
    // at its off stamp and the node at the 0 V it was built with, so the
    // assertion of the previous test fails at tick zero. The node then
    // charges towards the divider with the time constant of the capacitor
    // across the driver and the load in parallel, 1 pF / (1 / 1 kOhm +
    // 1 / 3 kOhm) = 0.75 ns, and so reaches 1.35 (1 - e^(-4/3)) = 0.994 V
    // at 1 ns. The comparator is shown x until a landing finds the node
    // above v_ih, and reports one only at the stop tick.
    let expected = V_DD * R_LOAD / (R_OUT + R_LOAD);
    let run = simulate(
        Options::default(),
        Gate::new(scheduled)
            .holding(Logic::One)
            .driving_at(NS, Logic::One),
        RcDriver::new(
            driver(R_OUT, R_OUT, XPolicy::MidRail),
            vec![to_ground(R_LOAD)],
            comparator(0.6, 1.2),
            false,
        ),
        STOP_FS,
    );
    assert_eq!(run.result.as_ref().unwrap().initial_solves, 1);
    assert!(run.node.solved.is_empty());
    assert_eq!(ticks(&run), [0, NS, STOP_FS]);
    assert!(
        (run.points[0][1] - expected).abs() > 0.5 * expected,
        "the node starts at {} V, not at its divider",
        run.points[0][1]
    );
    let tau = C_LOAD / (1.0 / R_OUT + 1.0 / R_LOAD);
    let charging = expected * (1.0 - (-(NS as f64 / FS_PER_SECOND) / tau).exp());
    within(run.points[1][1], charging, "v(pin) at 1 ns");
    assert_eq!(
        run.gate.driven,
        [(0, levels(Logic::X)), (STOP_FS, levels(Logic::One))]
    );
}

#[test]
fn a_comparator_that_changes_a_driver_converges_in_two_solves() {
    // The node is a divider of 10 kOhm to v_high and 10 kOhm to ground that
    // the driver shunts. The digital side drives high at power-on and then
    // tracks the comparator.
    let divider = vec![(1.0 / 10.0e3, V_DD), to_ground(10.0e3)];
    let (weak, strong) = (100.0e3, 1.0e3);
    // First solve: the driver's weak high, 100 kOhm to v_high, cannot lift
    // the node to v_il,
    // (v_high / 100 kOhm + v_high / 10 kOhm) / (1 / 100 kOhm + 2 / 10 kOhm)
    // = 0.943 V against v_il = 1 V. The comparator reads zero, so the
    // digital side drives low.
    let weak_high = (V_DD / weak + V_DD / 10.0e3) / (1.0 / weak + 2.0 / 10.0e3);
    // Second solve: (v_high / 10 kOhm) / (1 / 1 kOhm + 2 / 10 kOhm) =
    // 0.15 V. The comparator still reads zero, so the driver stays low and
    // the run starts from here.
    let low = (V_DD / 10.0e3) / (1.0 / strong + 2.0 / 10.0e3);
    assert!(weak_high < 1.0 && low < 1.0);
    let run = simulate(
        Options::default(),
        Gate::new(tracks_once_known).holding(Logic::One),
        RcDriver::new(
            driver(strong, weak, XPolicy::MidRail),
            divider,
            comparator(1.0, 1.5),
            true,
        ),
        STOP_FS,
    );
    let summary = run.result.as_ref().unwrap();
    assert_eq!(summary.initial_solves, 2);
    assert_eq!(run.node.solved, [weak_high, low]);
    assert_eq!(run.gate.driven, [(0, levels(Logic::Zero))]);
    assert_eq!(ticks(&run), [0, STOP_FS]);
    for row in &run.points {
        within(row[1], low, "v(pin)");
        assert_eq!(row[2], 0.0, "the stamp is the low one from tick zero");
        within(row[3], -low / strong, "i(l2e)");
    }
}

#[test]
fn a_loop_with_no_stable_state_fails_at_tick_zero_after_the_configured_solves() {
    // An inverter around a near-ideal comparator: a low driver gives 0 V
    // and a high driver v_high / 2 = 0.9 V, on either side of the 0.85 V to
    // 0.895 V band. Every solve flips the driver, so no consistent state
    // exists and the run fails at tick zero, before any advance, once the
    // configured number of solves is spent.
    let half = V_DD / 2.0;
    let node = || {
        RcDriver::new(
            driver(1.0e3, 1.0e3, XPolicy::MidRail),
            vec![to_ground(1.0e3)],
            comparator(0.85, 0.895),
            true,
        )
    };
    let run = simulate(
        options(4),
        Gate::new(inverter).reading(Logic::One),
        node(),
        STOP_FS,
    );
    assert_eq!(run.result, Err(Error::InitialisationLimit { limit: 4 }));
    assert_eq!(run.now_fs, 0);
    assert_eq!(run.node.solved, [0.0, half, 0.0, half]);
    assert_eq!(
        run.gate.driven,
        [
            (0, levels(Logic::Zero)),
            (0, levels(Logic::One)),
            (0, levels(Logic::Zero)),
            (0, levels(Logic::One))
        ]
    );
    assert!(run.node.advances.is_empty());

    let run = simulate(
        Options::default(),
        Gate::new(inverter).reading(Logic::One),
        node(),
        STOP_FS,
    );
    assert_eq!(run.result, Err(Error::InitialisationLimit { limit: 32 }));
    assert_eq!(run.node.solved.len(), 32);
    assert_eq!(run.now_fs, 0);
}

#[test]
fn an_x_and_a_z_at_tick_zero_take_the_stamps_the_contract_lists() {
    // Contract 5.1: z is v_low through r_off, so the node rests at 0 V and
    // the driver sources nothing.
    let run = simulate(
        Options::default(),
        Gate::new(scheduled).holding(Logic::Z),
        RcDriver::new(
            driver(2.0e3, 1.0e3, XPolicy::MidRail),
            vec![to_ground(R_LOAD)],
            comparator(0.6, 1.2),
            true,
        ),
        NS,
    );
    assert_eq!(run.points[0][2..], [0.0, 0.0]);
    assert_eq!(run.gate.driven, [(0, levels(Logic::Zero))]);

    // An x under mid_rail is the arithmetic midpoint of the two voltages and
    // of the two conductances: 0.9 V through (1 / 2 kOhm + 1 / 1 kOhm) / 2
    // = 750 uS. Into the 3 kOhm load that rests at 0.675 mA / 1.083 mS =
    // 0.623 V, inside the band, so the comparator reports x.
    let (g_low, g_high): (f64, f64) = (1.0 / 2.0e3, 1.0 / 1.0e3);
    let conductance = g_low.midpoint(g_high);
    let voltage = 0.0f64.midpoint(V_DD);
    let resting = conductance * voltage / (conductance + 1.0 / R_LOAD);
    let run = simulate(
        Options::default(),
        Gate::new(scheduled).holding(Logic::X),
        RcDriver::new(
            driver(2.0e3, 1.0e3, XPolicy::MidRail),
            vec![to_ground(R_LOAD)],
            comparator(0.6, 1.2),
            true,
        ),
        NS,
    );
    assert_eq!(run.node.solved, [resting]);
    within(run.points[0][2], voltage, "v(drv) for a mid-rail x");
    within(
        run.points[0][3],
        conductance * (voltage - resting),
        "i(l2e)",
    );
    assert_eq!(run.gate.driven, [(0, levels(Logic::X))]);

    // Under hold_previous the target stands, and with no earlier value that
    // is the off stamp.
    let run = simulate(
        Options::default(),
        Gate::new(scheduled).holding(Logic::X),
        RcDriver::new(
            driver(2.0e3, 1.0e3, XPolicy::HoldPrevious),
            vec![to_ground(R_LOAD)],
            comparator(0.6, 1.2),
            true,
        ),
        NS,
    );
    assert_eq!(run.points[0][2..], [0.0, 0.0]);
    assert_eq!(run.node.fault, None);

    // Under fault the run rejects it and the driver keeps its off stamp.
    let run = simulate(
        Options::default(),
        Gate::new(scheduled).holding(Logic::X),
        RcDriver::new(
            driver(2.0e3, 1.0e3, XPolicy::Fault),
            vec![to_ground(R_LOAD)],
            comparator(0.6, 1.2),
            true,
        ),
        NS,
    );
    assert_eq!(run.node.fault, Some(l2e::Error::UnknownLogic));
    assert_eq!(run.points[0][2..], [0.0, 0.0]);
}

const R_DRIVE: f64 = 100.0;
const R_OFF: f64 = 1.0e9;
const R_PULL: f64 = 1.0e3;
const T_GLITCH_FS: u64 = 30_000;

fn bus_pin(mode: Mode) -> Bidir {
    Bidir::new(
        mode,
        l2e::Parameters {
            c_load: 100.0e-15,
            ..driver(R_DRIVE, R_DRIVE, XPolicy::HoldPrevious)
        },
        e2l::Parameters {
            v_il: Threshold::SupplyRelative(0.25),
            v_ih: Threshold::SupplyRelative(0.75),
            t_glitch: T_GLITCH_FS,
            t_x_grace: None,
            delay: 0,
        },
    )
    .unwrap()
}

fn bus(mode: Mode) -> RcBus {
    RcBus::new(bus_pin(mode), R_PULL)
}

fn sensed(run: &Run<RcBus>) -> Vec<(u64, Logic)> {
    run.gate
        .driven
        .iter()
        .map(|(at_fs, levels)| (*at_fs, levels[0]))
        .collect()
}

#[test]
fn a_released_open_drain_bus_reads_high_from_tick_zero() {
    // Released at tick zero, the bus rests at the divider of the off
    // resistance and the pull-up, v_high * 1 GOhm / (1 GOhm + 1 kOhm) =
    // 1.7999982 V: the receiver reads one from tick zero, not x until its
    // first glitch filter has passed.
    let released = V_DD * R_OFF / (R_OFF + R_PULL);
    let run = simulate(
        Options::default(),
        Gate::new(scheduled)
            .holding(Logic::Z)
            .driving_at(2 * NS, Logic::Zero)
            .driving_at(5 * NS, Logic::One),
        bus(Mode::OpenDrain),
        11 * NS,
    );
    assert_eq!(run.result.as_ref().unwrap().initial_solves, 1);
    within(run.node.solved[0], released, "v(bus) at tick zero (solved)");
    within(run.points[0][1], released, "v(bus) at tick zero");
    // A high intent on an open-drain pin releases the node, so the bus
    // returns to the pull-up.
    assert_eq!(run.node.pin.intent(), Logic::One);
    within(
        run.points.last().unwrap()[1],
        released,
        "v(bus) when released",
    );
    assert_eq!(
        ticks(&run),
        [0, 2 * NS, 5 * NS, 5 * NS + T_GLITCH_FS, 11 * NS]
    );
    assert_eq!(sensed(&run), [(0, Logic::One)]);
    assert_eq!(pulled_low_is_dropped_at_its_deadline(&run), (0.164, 0.588));
}

#[test]
fn a_tri_state_bus_driving_high_reads_high_from_tick_zero() {
    // Driving high, the pin rests at v_high: neither it nor the pull-up
    // carries current. A later z releases the node to the pull-up, at the
    // same voltage.
    let run = simulate(
        Options::default(),
        Gate::new(scheduled)
            .holding(Logic::One)
            .driving_at(2 * NS, Logic::Zero)
            .driving_at(5 * NS, Logic::Z),
        bus(Mode::TriState),
        11 * NS,
    );
    assert_eq!(run.result.as_ref().unwrap().initial_solves, 1);
    within(run.node.solved[0], V_DD, "v(bus) driving high");
    within(run.points[0][1], V_DD, "v(bus) at tick zero");
    assert!(run.points[0][2].abs() <= 1e-12, "i(pin) at tick zero");
    assert_eq!(run.node.pin.intent(), Logic::Z);
    within(
        run.points.last().unwrap()[1],
        V_DD * R_OFF / (R_OFF + R_PULL),
        "v(bus) when released",
    );
    assert_eq!(sensed(&run), [(0, Logic::One)]);
    assert_eq!(pulled_low_is_dropped_at_its_deadline(&run), (0.164, 0.588));
}

/// The node voltage the bus has settled to while pulled low, and the one it
/// has recovered to `t_glitch` after the release, both rounded to 1 mV.
fn pulled_low_is_dropped_at_its_deadline(run: &Run<RcBus>) -> (f64, f64) {
    // This plant has no watches, so the receiver sees the node only where
    // the coordinator lands: 2 ns, 5 ns, the timer's deadline and the stop.
    // At 5 ns the node has been low for nearly 3 ns, resting at the divider
    // of the pull-up and the 100 Ohm pull-down, 1.8 V x 100 / 1100 =
    // 0.164 V, and the same settle releases the pin. The low sample arms a
    // candidate for Zero. The node then recovers towards 1.8 V with the
    // time constant of 1 kOhm into 100 fF, 100 ps, so 30 ps later, at that
    // candidate's deadline, it is at 1.8 V - (1.8 V - 0.164 V) e^(-0.3) =
    // 0.588 V, back inside the 0.45 V to 1.35 V band. The sample there
    // drops the candidate, as section 4.6 of the contract orders a crossing
    // to invalidate a timer whose condition no longer holds, and the digital
    // side is shown nothing more. An engine with watches would land on the
    // downward crossing itself and arm the candidate there, well before the
    // release.
    let points: Vec<(u64, Vec<f64>)> = run
        .points
        .iter()
        .map(|row| ((row[0] * FS_PER_SECOND).round() as u64, row.clone()))
        .collect();
    let at = |tick_fs: u64| {
        &points
            .iter()
            .find(|(at_fs, _)| *at_fs == tick_fs)
            .unwrap_or_else(|| panic!("no point at {tick_fs} fs"))
            .1[1]
    };
    (
        (at(5 * NS) * 1_000.0).round() / 1_000.0,
        (at(5 * NS + T_GLITCH_FS) * 1_000.0).round() / 1_000.0,
    )
}

/// A fresh bundle directory under the test target directory.
fn bundle_dir(name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("initial-state-bundles")
        .join(name);
    if dir.exists() {
        fs::remove_dir_all(&dir).unwrap();
    }
    dir
}

/// Time, `v(pin)`, `v(drv)` and `i(l2e)`: the width of the node's rawfile.
const RAW_WIDTH: usize = 4;

#[test]
fn both_bundles_open_at_the_solved_point_and_count_the_solves() {
    // The recorder takes one point at tick 0 when it starts, the state the
    // node was built with. The solved point takes its place in the rawfile,
    // whether the bundle is written after the run or streamed, and the
    // sidecar counts the solves.
    let expected = V_DD * R_LOAD / (R_OUT + R_LOAD);
    let manifest = b"timescale = \"1fs\"\nstop_time = 3000000\n";
    let format = BundleOptions::default();
    let engines = || {
        (
            RecordingDigital::new(
                Gate::new(scheduled).holding(Logic::One),
                &["drv"],
                &["sense"],
            )
            .unwrap(),
            RecordingAnalog::new(RcDriver::new(
                driver(R_OUT, R_OUT, XPolicy::MidRail),
                vec![to_ground(R_LOAD)],
                comparator(0.6, 1.2),
                true,
            ))
            .unwrap(),
        )
    };

    let (mut digital, mut analog) = engines();
    let run = Coordinator::new(Options::default()).run_to(&mut digital, &mut analog, STOP_FS);
    let (_, digital) = digital.finish().unwrap();
    let (node, analog) = analog.finish().unwrap();
    assert_eq!(node.solved, [expected]);
    assert_eq!(kept_points(&analog).len(), 2);
    let batch_dir = bundle_dir("batch");
    let written = write_bundle(&batch_dir, &digital, &analog, run, manifest, format).unwrap();

    let stream_dir = bundle_dir("stream");
    let (digital, analog) = engines();
    let mut stream = StreamingBundle::new(
        &stream_dir,
        Coordinator::new(Options::default()),
        digital,
        analog,
        manifest,
        format,
    )
    .unwrap();
    stream.run_to(STOP_FS).unwrap();
    let (_, _, streamed) = stream.finish().unwrap();

    assert_eq!(streamed, written);
    assert_eq!((streamed.initial_solve_count, streamed.point_count), (1, 2));
    for dir in [&batch_dir, &stream_dir] {
        let points = raw_points(&fs::read(dir.join(RAW_FILE)).unwrap(), RAW_WIDTH);
        assert_eq!(points.len(), 2);
        assert_eq!(
            (points[0][0], points[1][0]),
            (0.0, STOP_FS as f64 / FS_PER_SECOND)
        );
        for row in &points {
            within(row[1], expected, "v(pin)");
        }
        let json = fs::read_to_string(dir.join(SUMMARY_FILE)).unwrap();
        assert!(json.contains("\"schema_version\": 3"), "{json}");
        assert!(json.contains("\"initial_solve_count\": 1"), "{json}");
    }
}

/// A design whose tick-zero logic depends on its input: an `initial` block
/// that keeps the level its first settle reads. A seeded `0` or `1` drives
/// that level; an unseeded design drives low until its input is known and
/// high from then on.
#[derive(Debug)]
struct Seeded {
    input: Logic,
    seed: Option<Logic>,
    driven: Vec<(u64, Vec<Logic>)>,
}

impl DigitalEngine for Seeded {
    fn next_event_fs(&self) -> Option<u64> {
        None
    }

    fn run_until(&mut self, _: u64, _: impl FnMut(u64)) -> DigitalStatus {
        self.seed.get_or_insert(self.input);
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.driven.push((at_fs, inputs.to_vec()));
        self.input = inputs[0];
    }

    fn outputs(&self) -> Vec<Logic> {
        vec![match self.seed {
            Some(seed @ (Logic::Zero | Logic::One)) => seed,
            _ if self.input == Logic::X => Logic::Zero,
            _ => Logic::One,
        }]
    }
}

/// A driver on `pin` read back by a receiver, so the bridge is a loop.
fn looped_manifest(power_on: Option<&str>, limits: &str) -> Manifest {
    let power_on = power_on.map_or(String::new(), |level| format!("power_on = \"{level}\""));
    let text = format!(
        r#"
timescale = "1ps"
stop_time = 10
{limits}

[[supply_domains]]
name = "core"
nominal_voltage = 1.8
vdd_net = "VDD"
vss_net = "VSS"

[profiles.tx]
kind = "l2e"
v_low = 0.0
v_high = 1.8
r_out_low = 1000.0
r_out_high = 1000.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[profiles.rx]
kind = "e2l"
v_il = 0.6
v_ih = 1.2
t_glitch = 0

[[bindings]]
digital_port = "drive"
direction = "l2e"
profile = "tx"
analog_node = "pin"
supply_domain = "core"

[[bindings]]
digital_port = "sense"
direction = "e2l"
profile = "rx"
analog_node = "pin"
supply_domain = "core"
{power_on}
"#
    );
    Manifest::from_toml(&text, Limits::default()).expect("the manifest should be accepted")
}

fn power_on_of(manifest: &Manifest) -> Vec<Logic> {
    let port = |name: &str, direction| Port {
        name: name.to_owned(),
        direction,
        width: 1,
    };
    let ports = [
        port("drive", PortDirection::Output),
        port("sense", PortDirection::Input),
    ];
    Boundary::bind(manifest, &ports, &["pin"], Limits::default())
        .expect("the manifest should bind")
        .power_on_inputs()
        .to_vec()
}

#[test]
fn the_power_on_value_reaches_the_first_settle_of_tick_zero() {
    use Logic::{One, Zero, X};
    // The declared value, then what the first settle keeps, the batches the
    // design is shown, the number of solves and the settled output.
    let cases = [
        (Some("0"), Zero, vec![Zero], 1, Zero),
        (Some("1"), One, vec![One], 1, One),
        // Unseeded, the first solve rests low, the design answers by driving
        // high, and the pin is solved again.
        (None, X, vec![Zero, One], 2, One),
        (Some("x"), X, vec![Zero, One], 2, One),
    ];
    for (declared, seed, batches, solves, output) in cases {
        let manifest = looped_manifest(declared, "");
        let mut digital = Seeded {
            input: X,
            seed: None,
            driven: Vec::new(),
        };
        let mut pin = RcDriver::new(
            driver(1000.0, 1000.0, XPolicy::MidRail),
            vec![],
            comparator(0.6, 1.2),
            true,
        );
        let summary = Coordinator::new(manifest.options())
            .with_power_on(&power_on_of(&manifest))
            .run_to(&mut digital, &mut pin, manifest.stop_time_fs)
            .unwrap();
        let batches: Vec<_> = batches.into_iter().map(|level| (0, vec![level])).collect();
        assert_eq!(digital.seed, Some(seed), "{declared:?}");
        assert_eq!(digital.driven, batches, "{declared:?}");
        assert_eq!(summary.initial_solves, solves, "{declared:?}");
        assert_eq!(digital.outputs(), [output], "{declared:?}");
    }
}

#[test]
fn the_tick_zero_limit_error_reports_the_manifest_number() {
    // An inverter around the loop has no consistent state.
    let manifest = looped_manifest(Some("0"), "max_initial_solves = 3");
    let mut digital = Gate::new(inverter);
    let mut pin = RcDriver::new(
        driver(1000.0, 1000.0, XPolicy::MidRail),
        vec![],
        comparator(0.6, 1.2),
        true,
    );
    let error = Coordinator::new(manifest.options())
        .with_power_on(&power_on_of(&manifest))
        .run_to(&mut digital, &mut pin, manifest.stop_time_fs)
        .unwrap_err();
    assert_eq!(error, Error::InitialisationLimit { limit: 3 });
    assert_eq!(pin.solved.len(), 3);
}

/// An analog side whose one comparator reads low until its timer expires at
/// `at_fs` and high from then on.
struct Timer {
    at_fs: u64,
    now_fs: u64,
}

impl AnalogEngine for Timer {
    type Checkpoint = ();

    fn advance(&mut self, _: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        self.now_fs = until_fs;
        Ok(AnalogStep {
            reached_fs: until_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, _: u64, _: &[Logic]) -> AnalogResult<()> {
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![if self.now_fs < self.at_fs {
            Logic::Zero
        } else {
            Logic::One
        }]
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        (self.now_fs < self.at_fs).then_some(self.at_fs)
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the timer never offers a checkpoint");
    }
}

#[test]
fn a_run_delivers_on_the_precision_grid_of_its_manifest() {
    for (precision, delivered_fs) in [("", 1_400), ("precision = 1", 2_000)] {
        let manifest = looped_manifest(None, precision);
        let mut digital = Gate::new(scheduled).holding(Logic::Zero);
        let mut timer = Timer {
            at_fs: 1_400,
            now_fs: 0,
        };
        Coordinator::new(manifest.options())
            .run_to(&mut digital, &mut timer, manifest.stop_time_fs)
            .unwrap();
        assert_eq!(
            digital.driven,
            [(0, vec![Logic::Zero]), (delivered_fs, vec![Logic::One])],
            "{precision}"
        );
    }
}
