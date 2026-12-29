//! Driver ramps and load capacitance behind
//! [`NgspiceEngine::from_manifest`], live against `ngspice`.
//!
//! The constant-conductance case is compared with the closed form of an RC
//! driven by a ramp. Where the conductance ramps, or two drivers share a
//! node, the reference is a direct calculation: fourth-order Runge-Kutta at
//! 1 ps over the stamps of the connect module itself ([`L2eDriver`]), whose
//! own error is far below the tolerance.
//!
//! Voltages are held to [`VOLTAGE_TOLERANCE_V`]. The child's trapezoidal
//! rule at a 5 ps step and time constants of 0.5 ns or more is off by about
//! `(h / tau)^2 / 12`, under 1e-5 of the swing.

#[path = "common/oracle.rs"]
#[allow(dead_code)]
mod oracle;

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::l2e::{L2eDriver, Parameters, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{Error, NgspiceEngine, Options, Sample};
use cosim_bridge::scheduler::{
    AnalogEngine, Coordinator, DigitalEngine, DigitalStatus, Options as CoordinatorOptions,
};
use cosim_bridge::trace::AnalogProbe;
use oracle::required_ngspice;
use std::collections::VecDeque;
use std::time::Duration;

const NS: u64 = 1_000_000;
const PS: u64 = 1_000;
const MAX_STEP_FS: u64 = 5 * PS;
const STOP_FS: u64 = 40 * NS;
const TIMEOUT: Duration = Duration::from_secs(60);
const VOLTAGE_TOLERANCE_V: f64 = 2.0e-5;
const C_F: f64 = 1.0e-12;

fn pinned_ngspice() -> bool {
    required_ngspice(Some("ngspice-47"), TIMEOUT, "the ramp cases cannot run").is_some()
}

/// A driver from 0 V to 1 V with the least `r_off`.
#[derive(Clone, Copy)]
struct Driver {
    r_low: f64,
    r_high: f64,
    c_load: f64,
    t_rise: u64,
    t_fall: u64,
}

const RAMPED: Driver = Driver {
    r_low: 1000.0,
    r_high: 1000.0,
    c_load: C_F,
    t_rise: 2 * NS,
    t_fall: NS,
};

impl Driver {
    fn module(self) -> L2eDriver {
        L2eDriver::new(Parameters {
            levels: cosim_bridge::connect::l2e::Levels::Volts,
            v_low: 0.0,
            v_high: 1.0,
            r_out_low: self.r_low,
            r_out_high: self.r_high,
            r_off: 1.0e9,
            c_load: self.c_load,
            t_rise: self.t_rise,
            t_fall: self.t_fall,
            x_policy: XPolicy::MidRail,
        })
        .unwrap()
    }
}

/// A manifest with driver `i` on bit `i` of `d`, all bound to node `n`
/// (each on its own binding), and, when `thresholds` is given, one receiver
/// on `q` there.
fn manifest(drivers: &[Driver], receiver: Option<(f64, u64)>) -> Manifest {
    let mut text = "timescale = \"1fs\"\nstop_time = 40000000\n\n[[supply_domains]]\n\
                    name = \"core\"\nnominal_voltage = 1.0\nvdd_net = \"vdd\"\n\
                    vss_net = \"vss\"\n\n"
        .to_owned();
    for (bit, driver) in drivers.iter().enumerate() {
        let Driver {
            r_low,
            r_high,
            c_load,
            t_rise,
            t_fall,
        } = driver;
        // The parser refuses two drivers on one node, so each binds its own
        // and the node is made one afterwards.
        text.push_str(&format!(
            "[profiles.d{bit}]\nkind = \"l2e\"\nv_low = 0.0\nv_high = 1.0\n\
             r_out_low = {r_low:?}\nr_out_high = {r_high:?}\nr_off = 1.0e9\n\
             c_load = {c_load:e}\nt_rise = {t_rise}\nt_fall = {t_fall}\n\
             x_policy = \"mid_rail\"\n\n\
             [[bindings]]\ndigital_port = \"d\"\nbits = \"{bit}:{bit}\"\ndirection = \"l2e\"\n\
             profile = \"d{bit}\"\nanalog_node = \"n{bit}\"\nsupply_domain = \"core\"\n\n"
        ));
    }
    if let Some((threshold, t_glitch)) = receiver {
        text.push_str(&format!(
            "[profiles.r]\nkind = \"e2l\"\nv_il = {threshold:?}\nv_ih = {threshold:?}\n\
             t_glitch = {t_glitch}\n\n[[bindings]]\ndigital_port = \"q\"\ndirection = \"e2l\"\n\
             profile = \"r\"\nanalog_node = \"n0\"\nsupply_domain = \"core\"\n\n"
        ));
    }
    let mut manifest =
        Manifest::from_toml(&text, Limits::default()).expect("the manifest should be accepted");
    for binding in &mut manifest.bindings {
        binding.analog_nodes = vec!["n0".to_owned()];
    }
    manifest
}

fn ports(drivers: usize, receiver: bool) -> Vec<Port> {
    let mut ports = vec![Port {
        name: "d".to_owned(),
        direction: PortDirection::Output,
        width: drivers as u32,
    }];
    if receiver {
        ports.push(Port {
            name: "q".to_owned(),
            direction: PortDirection::Input,
            width: 1,
        });
    }
    ports
}

fn start(
    program: &str,
    netlist: &str,
    drivers: &[Driver],
    receiver: Option<(f64, u64)>,
    nodes: &[&str],
    max_step_fs: u64,
) -> Result<NgspiceEngine, Error> {
    let manifest = manifest(drivers, receiver);
    let boundary = Boundary::bind(
        &manifest,
        &ports(drivers.len(), receiver.is_some()),
        nodes,
        Limits::default(),
    )
    .unwrap_or_else(|report| panic!("the manifest should bind: {:?}", report.diagnostics));
    let options = Options {
        max_step_fs,
        stop_fs: STOP_FS,
        timeout: TIMEOUT,
    };
    NgspiceEngine::from_manifest(program, netlist, &manifest, boundary, nodes, options)
}

// A zero-ampere load connects the pin without changing the reference RC.
const UNLOADED: &str = "Unloaded pin\nIload n0 0 0";

fn engine(netlist: &str, drivers: &[Driver], max_step_fs: u64) -> NgspiceEngine {
    start("ngspice", netlist, drivers, None, &["n0"], max_step_fs)
        .unwrap_or_else(|error| panic!("the child could not start: {error}"))
}

fn samples(engine: &mut NgspiceEngine) -> Vec<Sample> {
    let mut samples = Vec::new();
    engine.drain_samples(|tick_fs, volts| {
        samples.push(Sample {
            tick_fs,
            volts: volts.to_vec(),
        });
    });
    samples
}

/// Advance to `until_fs` and return every tick landed on.
fn advance(engine: &mut NgspiceEngine, until_fs: u64) -> Vec<u64> {
    let mut landings = Vec::new();
    while engine.now_fs() < until_fs {
        let step = engine
            .try_advance(engine.now_fs(), until_fs)
            .unwrap_or_else(|error| panic!("the advance to {until_fs} fs failed: {error}"));
        landings.push(step.reached_fs);
    }
    landings
}

fn assert_volts(tick_fs: u64, measured: f64, expected: f64) {
    assert!(
        (measured - expected).abs() <= VOLTAGE_TOLERANCE_V,
        "at {tick_fs} fs: {measured} V where {expected} V is expected"
    );
}

/// The direct calculation: one capacitance on a node with the drivers'
/// stamps and a load resistance to a fixed voltage.
struct Reference {
    drivers: Vec<L2eDriver>,
    capacitance: f64,
    load: Option<(f64, f64)>,
    now_fs: u64,
    volts: f64,
}

impl Reference {
    /// The operating point with every driver at `initial`.
    fn new(drivers: &[Driver], load: Option<(f64, f64)>, initial: &[Logic]) -> Self {
        let mut reference = Self {
            capacitance: drivers.iter().map(|driver| driver.c_load).sum(),
            drivers: drivers.iter().map(|driver| driver.module()).collect(),
            load,
            now_fs: 0,
            volts: 0.0,
        };
        for (driver, &logic) in reference.drivers.iter_mut().zip(initial) {
            driver.initialize(logic).unwrap();
        }
        let (current, conductance) = reference.norton(0);
        reference.volts = current / conductance;
        reference
    }

    /// The short-circuit current and conductance on the node at `at_fs`.
    fn norton(&self, at_fs: u64) -> (f64, f64) {
        let mut current = 0.0;
        let mut conductance = 0.0;
        for driver in &self.drivers {
            let stamp = driver.stamp_at(at_fs).unwrap();
            current += stamp.conductance * stamp.voltage;
            conductance += stamp.conductance;
        }
        if let Some((volts, ohms)) = self.load {
            current += volts / ohms;
            conductance += 1.0 / ohms;
        }
        (current, conductance)
    }

    fn advance(&mut self, until_fs: u64) -> f64 {
        while self.now_fs < until_fs {
            let step = (until_fs - self.now_fs).min(PS);
            let h = step as f64 * 1.0e-15;
            let slope = |at_fs: u64, volts: f64| {
                let (current, conductance) = self.norton(at_fs);
                (current - conductance * volts) / self.capacitance
            };
            let (mid, end) = (self.now_fs + step / 2, self.now_fs + step);
            let k1 = slope(self.now_fs, self.volts);
            let k2 = slope(mid, self.volts + 0.5 * h * k1);
            let k3 = slope(mid, self.volts + 0.5 * h * k2);
            let k4 = slope(end, self.volts + h * k3);
            self.volts += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            self.now_fs = end;
        }
        self.volts
    }

    fn drive(&mut self, at_fs: u64, outputs: &[Logic]) {
        self.advance(at_fs);
        for (driver, &logic) in self.drivers.iter_mut().zip(outputs) {
            driver.drive(at_fs, logic, |_| {}).unwrap();
        }
    }
}

/// An RC of 1 ns on a source ramping over 2 ns up and 1 ns down:
/// `v = (t - tau (1 - e^(-t / tau))) / T` along the ramp up, mirrored on the
/// way down, and an exponential approach to the target after it.
#[test]
fn an_rc_follows_a_ramp_as_the_closed_form_does() {
    if !pinned_ngspice() {
        return;
    }
    let along = |t_ns: f64, length_ns: f64| (t_ns - (1.0 - (-t_ns).exp())) / length_ns;
    let response = |t_ns: f64, length_ns: f64| {
        if t_ns <= length_ns {
            along(t_ns, length_ns)
        } else {
            1.0 + (along(length_ns, length_ns) - 1.0) * (length_ns - t_ns).exp()
        }
    };
    let mut engine = engine(UNLOADED, &[RAMPED], MAX_STEP_FS);
    engine.try_initialize(&[Logic::Zero]).unwrap();
    assert_eq!(engine.next_wakeup_fs(), None);
    assert_eq!(advance(&mut engine, NS), [NS]);
    engine.try_apply_outputs(NS, &[Logic::One]).unwrap();
    assert_eq!(engine.next_wakeup_fs(), Some(3 * NS));
    samples(&mut engine);
    for until_fs in [NS + NS / 2, 2 * NS, 3 * NS, 4 * NS, 20 * NS] {
        advance(&mut engine, until_fs);
        let sample = samples(&mut engine).pop().unwrap();
        let t_ns = (until_fs - NS) as f64 / NS as f64;
        assert_volts(until_fs, sample.volts[0], response(t_ns, 2.0));
    }
    let high = response(19.0, 2.0);
    engine.try_apply_outputs(20 * NS, &[Logic::Zero]).unwrap();
    // A horizon past the ramp's end lands on it first.
    assert_eq!(advance(&mut engine, 23 * NS), [21 * NS, 23 * NS]);
    for sample in samples(&mut engine) {
        let t_ns = (sample.tick_fs - 20 * NS) as f64 / NS as f64;
        assert_volts(sample.tick_fs, sample.volts[0], high - response(t_ns, 1.0));
    }
    assert_eq!(engine.next_wakeup_fs(), None);
}

/// Unequal driven resistances and `z`, so the conductance ramps, against a
/// load to 0.2 V: each edge but the last two arrives before the ramp before
/// it has finished, and one update repeats the target and keeps the ramp.
#[test]
fn a_conductance_ramp_and_interrupted_ramps_match_the_direct_calculation() {
    if !pinned_ngspice() {
        return;
    }
    let driver = Driver {
        r_high: 3000.0,
        ..RAMPED
    };
    let netlist = "Load to a bias\nVbias m 0 0.2\nRload n0 m 2k";
    let mut engine = engine(netlist, &[driver], MAX_STEP_FS);
    let mut reference = Reference::new(&[driver], Some((0.2, 2000.0)), &[Logic::Z]);
    engine.try_initialize(&[Logic::Z]).unwrap();
    assert_volts(0, samples(&mut engine)[0].volts[0], reference.volts);
    let edges = [
        (NS, Logic::One, Some(3 * NS)),
        // Repeated: the ramp keeps its end.
        (NS + 400 * PS, Logic::One, Some(3 * NS)),
        // Interrupted, towards a lower voltage: the fall time.
        (2 * NS, Logic::Z, Some(3 * NS)),
        (2 * NS + 500 * PS, Logic::Zero, Some(3 * NS + 500 * PS)),
        (3 * NS, Logic::One, Some(5 * NS)),
        (6 * NS, Logic::Z, Some(7 * NS)),
        (8 * NS, Logic::X, Some(10 * NS)),
    ];
    for (at_fs, logic, end_fs) in edges {
        while engine.now_fs() < at_fs {
            let until_fs = at_fs.min(engine.now_fs() + 250 * PS);
            advance(&mut engine, until_fs);
        }
        for sample in samples(&mut engine) {
            let expected = reference.advance(sample.tick_fs);
            assert_volts(sample.tick_fs, sample.volts[0], expected);
        }
        reference.drive(at_fs, &[logic]);
        engine.try_apply_outputs(at_fs, &[logic]).unwrap();
        assert_eq!(engine.next_wakeup_fs(), end_fs, "after {at_fs} fs");
    }
    assert_eq!(advance(&mut engine, 12 * NS), [10 * NS, 12 * NS]);
    for sample in samples(&mut engine) {
        let expected = reference.advance(sample.tick_fs);
        assert_volts(sample.tick_fs, sample.volts[0], expected);
    }
}

/// Outputs taken from a schedule; every input batch is kept with its tick.
struct Scripted {
    schedule: VecDeque<(u64, Vec<Logic>)>,
    outputs: Vec<Logic>,
    inputs: Vec<(u64, Vec<Logic>)>,
}

impl DigitalEngine for Scripted {
    fn next_event_fs(&self) -> Option<u64> {
        self.schedule.front().map(|&(tick_fs, _)| tick_fs)
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        while self
            .schedule
            .front()
            .is_some_and(|&(tick_fs, _)| tick_fs <= until_fs)
        {
            let (tick_fs, outputs) = self.schedule.pop_front().unwrap();
            self.outputs = outputs;
            request_breakpoint(tick_fs);
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.inputs.push((at_fs, inputs.to_vec()));
    }

    fn outputs(&self) -> Vec<Logic> {
        self.outputs.clone()
    }
}

/// Two ramped drivers on one node, a receiver with a glitch timer, and
/// edges of each driver inside the other's ramps, through the coordinator:
/// crossings during ramps replay the run into, and past, earlier ramps, and
/// the timer expires inside one. Every ramp end is a committed tick and
/// every sample follows the direct calculation.
#[test]
fn crossings_timers_and_other_edges_inside_ramps_keep_every_corner() {
    if !pinned_ngspice() {
        return;
    }
    const THRESHOLD: f64 = 0.2;
    const GLITCH_FS: u64 = 200 * PS;
    let drivers = [RAMPED, RAMPED];
    let mut engine = start(
        "ngspice",
        UNLOADED,
        &drivers,
        Some((THRESHOLD, GLITCH_FS)),
        &["n0"],
        MAX_STEP_FS,
    )
    .unwrap();
    use Logic::{One, Zero};
    let edges = [
        (NS, vec![One, Zero]),
        (NS + 500 * PS, vec![One, One]),
        (8 * NS, vec![Zero, One]),
        (8 * NS + 300 * PS, vec![Zero, Zero]),
        (12 * NS, vec![One, One]),
    ];
    let mut digital = Scripted {
        schedule: edges.iter().cloned().collect(),
        outputs: vec![Zero, Zero],
        inputs: Vec::new(),
    };
    Coordinator::new(CoordinatorOptions::default())
        .run_to(&mut digital, &mut engine, 18 * NS)
        .unwrap_or_else(|error| panic!("the run failed: {error}"));
    let statistics = engine.statistics();
    assert!(statistics.replays >= 3, "{statistics:?}");
    assert_eq!(statistics.replay_mismatches, 0);

    let samples = samples(&mut engine);
    // The interrupted ramps of the 8 ns edges have their own ends; no edge
    // here cancels another driver's.
    for end_fs in [
        3 * NS,
        3 * NS + 500 * PS,
        9 * NS,
        9 * NS + 300 * PS,
        14 * NS,
    ] {
        assert!(
            samples.iter().any(|sample| sample.tick_fs == end_fs),
            "no point at the ramp end {end_fs} fs"
        );
    }

    let mut reference = Reference::new(&drivers, None, &[Zero, Zero]);
    let mut pending = edges.iter().peekable();
    // The ticks at which the direct calculation crosses the threshold.
    let mut crossings = Vec::new();
    let mut scan = Reference::new(&drivers, None, &[Zero, Zero]);
    let mut high = false;
    let mut scan_pending = edges.iter().peekable();
    for tick_fs in (0..=18 * NS).step_by(PS as usize) {
        while let Some((at_fs, outputs)) = scan_pending.next_if(|(at_fs, _)| *at_fs <= tick_fs) {
            scan.drive(*at_fs, outputs);
        }
        if (scan.advance(tick_fs) > THRESHOLD) != high {
            high = !high;
            crossings.push((tick_fs, high));
        }
    }
    for sample in &samples {
        while let Some((at_fs, outputs)) = pending.next_if(|(at_fs, _)| *at_fs < sample.tick_fs) {
            reference.drive(*at_fs, outputs);
        }
        let expected = reference.advance(sample.tick_fs);
        assert_volts(sample.tick_fs, sample.volts[0], expected);
    }
    // Each crossing shows one glitch time later, and one of the timers
    // expires inside a ramp.
    let shown: Vec<_> = digital
        .inputs
        .iter()
        .filter(|(at_fs, _)| *at_fs > 0)
        .collect();
    assert_eq!(shown.len(), crossings.len(), "{shown:?} {crossings:?}");
    for ((at_fs, levels), &(crossing_fs, high)) in shown.iter().zip(&crossings) {
        assert_eq!(levels, &[if high { One } else { Zero }]);
        assert!(
            at_fs.abs_diff(crossing_fs + GLITCH_FS) <= 2 * PS,
            "shown at {at_fs} fs, crossed at {crossing_fs} fs"
        );
    }
    assert!(shown.iter().any(|(at_fs, _)| (NS..3 * NS).contains(at_fs)));
}

/// At a 100 ps step the child stops no closer than 15 fs: a ramp end nearer
/// than that to the committed tick is a typed error.
#[test]
fn a_ramp_end_the_child_cannot_stop_on_is_an_error() {
    if !pinned_ngspice() {
        return;
    }
    let refused = |from_fs, until_fs| Error::IntervalTooShort {
        from_fs,
        until_fs,
        min_interval_fs: 15,
    };
    // A ramp shorter than the child can stop within.
    let short = Driver {
        t_rise: 10,
        ..RAMPED
    };
    let mut first = engine(UNLOADED, &[short], 100 * PS);
    first.try_initialize(&[Logic::Zero]).unwrap();
    advance(&mut first, NS);
    first.try_apply_outputs(NS, &[Logic::One]).unwrap();
    assert_eq!(first.try_advance(NS, 2 * NS), Err(refused(NS, NS + 10)));

    // A landing just before the end, as a digital event gives it.
    let mut second = engine(UNLOADED, &[RAMPED], 100 * PS);
    second.try_initialize(&[Logic::Zero]).unwrap();
    advance(&mut second, NS);
    second.try_apply_outputs(NS, &[Logic::One]).unwrap();
    advance(&mut second, 3 * NS - 10);
    assert_eq!(
        second.try_advance(3 * NS - 10, 4 * NS),
        Err(refused(3 * NS - 10, 3 * NS))
    );
}

/// A load capacitance without ramps charges with its own time constant, two
/// on one node adding, and the generated names are reserved exactly when
/// they are generated.
#[test]
fn load_capacitance_and_generated_names() {
    let step = Driver {
        t_rise: 0,
        t_fall: 0,
        ..RAMPED
    };
    let bare = Driver {
        c_load: 0.0,
        ..step
    };
    let refused = |netlist: &str, driver: Driver| {
        start(
            "cosim-bridge-no-such-program",
            netlist,
            &[driver],
            None,
            &["n0"],
            MAX_STEP_FS,
        )
        .err()
        .unwrap()
    };
    for (card, identifier, driver) in [
        ("CCB0 n0 0 1p", "Ccb0", step),
        ("bcb0 n0 0 I=0", "Bcb0", RAMPED),
        ("Vcb0J x 0 1", "Vcb0j", RAMPED),
        ("R1 CBN0G 0 1k", "cbn0g", RAMPED),
        ("R1 n0 0 @vcb0s[dc]", "Vcb0s", RAMPED),
    ] {
        assert_eq!(
            refused(&format!("Clash\n{card}"), driver),
            Error::ReservedIdentifier {
                identifier: identifier.to_owned(),
                line: card.to_owned(),
            }
        );
    }
    // Not generated, so free: the spawn is reached.
    for (card, driver) in [
        ("Ccb0 n0 0 1p", bare),
        ("Bcb0 n0 0 I=0", step),
        ("Rcb0 n0 0 1k", RAMPED),
    ] {
        let error = refused(&format!("Free\n{card}"), driver);
        assert!(matches!(error, Error::Spawn { .. }), "{card}: {error}");
    }
    if !pinned_ngspice() {
        return;
    }
    let mut engine = engine(UNLOADED, &[step, step], MAX_STEP_FS);
    engine.try_initialize(&[Logic::Zero, Logic::Zero]).unwrap();
    advance(&mut engine, NS);
    engine
        .try_apply_outputs(NS, &[Logic::One, Logic::One])
        .unwrap();
    assert_eq!(engine.next_wakeup_fs(), None);
    samples(&mut engine);
    advance(&mut engine, 2 * NS);
    // Two drivers of 1 kOhm and 1 pF: 500 Ohm into 2 pF.
    let sample = samples(&mut engine).pop().unwrap();
    assert_volts(2 * NS, sample.volts[0], 1.0 - (-1.0_f64).exp());
}

/// A driver with only one ramp time steps on its other edges, `z` and back
/// included, after a ramp and inside one. A step of voltage and conductance
/// together must be solved as accurately as a ramp.
#[test]
fn steps_of_a_ramped_driver_match_the_direct_calculation() {
    if !pinned_ngspice() {
        return;
    }
    let driver = Driver {
        r_high: 3000.0,
        t_fall: 0,
        ..RAMPED
    };
    let netlist = "Load to a bias\nVbias m 0 0.2\nRload n0 m 2k";
    let mut engine = engine(netlist, &[driver], MAX_STEP_FS);
    let mut reference = Reference::new(&[driver], Some((0.2, 2000.0)), &[Logic::Zero]);
    engine.try_initialize(&[Logic::Zero]).unwrap();
    samples(&mut engine);
    use Logic::{One, Zero, Z};
    for (at_fs, outputs) in [
        (NS, vec![One]),
        // After the ramp.
        (6 * NS, vec![Z]),
        (8 * NS, vec![One]),
        // Inside the ramp, and twice at one tick.
        (9 * NS, vec![Zero]),
        (11 * NS, vec![One]),
        (14 * NS, vec![Zero]),
        (14 * NS, vec![One]),
        (14 * NS, vec![Z]),
        (16 * NS, vec![One]),
    ] {
        while engine.now_fs() < at_fs {
            let until_fs = at_fs.min(engine.now_fs() + 250 * PS);
            advance(&mut engine, until_fs);
        }
        for sample in samples(&mut engine) {
            let expected = reference.advance(sample.tick_fs);
            assert_volts(sample.tick_fs, sample.volts[0], expected);
        }
        reference.drive(at_fs, &outputs);
        engine.try_apply_outputs(at_fs, &outputs).unwrap();
    }
    while engine.now_fs() < 20 * NS {
        let until_fs = (20 * NS).min(engine.now_fs() + 250 * PS);
        advance(&mut engine, until_fs);
    }
    for sample in samples(&mut engine) {
        let expected = reference.advance(sample.tick_fs);
        assert_volts(sample.tick_fs, sample.volts[0], expected);
    }
}
