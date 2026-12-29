//! Supply-relative driver levels behind [`NgspiceEngine::from_manifest`],
//! live against `ngspice`.
//!
//! Two references are independent of the adapter's deck: closed forms with a
//! standalone switch-level circuit run by `ngspice -b`, and a direct
//! integration, in this file, of the connect module's stamps on the written
//! rail waveforms.

#[path = "common/oracle.rs"]
#[allow(dead_code)]
mod oracle;

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::l2e::{L2eDriver, Levels, Parameters, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{Error, NgspiceEngine, Options, Sample};
use cosim_bridge::scheduler::{AnalogEngine, Coordinator, DigitalEngine, DigitalStatus};
use cosim_bridge::trace::AnalogProbe;
use oracle::required_ngspice;
use std::process::Command;
use std::time::Duration;

const NS: u64 = 1_000_000;
const STOP_FS: u64 = 8 * NS;
const MAX_STEP_FS: u64 = 5_000;
const TIMEOUT: Duration = Duration::from_secs(60);
/// Against both references, at a 5 ps step and time constants of 1 ns or
/// more.
const VOLTAGE_TOLERANCE_V: f64 = 5.0e-4;
/// The crossing tick against the direct integration.
const TICK_TOLERANCE_FS: u64 = 2_000;

const C_LOAD: f64 = 1.0e-12;
const R_LOW: f64 = 1000.0;
const ALPHA_LOW: f64 = 0.1;
const ALPHA_HIGH: f64 = 0.9;

/// The rails of domain `a`, with a moving ground, and of domain `b`, moving
/// the other way over ground: piecewise linear, as `(ns, volts)`.
const AVDD: &[(f64, f64)] = &[(0.0, 1.0), (1.0, 1.0), (3.0, 2.0)];
const AVSS: &[(f64, f64)] = &[(0.0, 0.1), (1.0, 0.1), (3.0, 0.3)];
const BVDD: &[(f64, f64)] = &[(0.0, 3.0), (1.0, 3.0), (3.0, 2.0)];

fn pinned_ngspice() -> bool {
    required_ngspice(
        Some("ngspice-47"),
        TIMEOUT,
        "the supply-relative driver cases cannot run",
    )
    .is_some()
}

fn pwl(points: &[(f64, f64)]) -> String {
    let pairs: Vec<String> = points.iter().map(|(t, v)| format!("{t}n {v}")).collect();
    format!("PWL({})", pairs.join(" "))
}

fn at(points: &[(f64, f64)], t_fs: u64) -> f64 {
    let t = t_fs as f64 / NS as f64;
    let mut held = points[0];
    for &(time, volts) in points {
        if t <= time {
            if time == held.0 {
                return volts;
            }
            return held.1 + (volts - held.1) * (t - held.0) / (time - held.0);
        }
        held = (time, volts);
    }
    held.1
}

fn netlist() -> String {
    format!(
        "Rails\nVavdd avdd 0 {}\nVavss avss 0 {}\nVbvdd bvdd 0 {}",
        pwl(AVDD),
        pwl(AVSS),
        pwl(BVDD)
    )
}

fn manifest(bindings: &str, domain_a: (&str, &str)) -> Manifest {
    let text = format!(
        "timescale = \"1fs\"\nstop_time = {STOP_FS}\n\n\
         [[supply_domains]]\nname = \"a\"\nnominal_voltage = 5.0\nvdd_net = \"{}\"\nvss_net = \"{}\"\n\n\
         [[supply_domains]]\nname = \"b\"\nnominal_voltage = 5.0\nvdd_net = \"bvdd\"\nvss_net = \"0\"\n\n\
         {bindings}",
        domain_a.0, domain_a.1
    );
    Manifest::from_toml(&text, Limits::default()).expect("the manifest")
}

/// The driver table shared by the profiles here.
#[derive(Clone, Copy)]
struct Timing {
    r_high: f64,
    t_rise: u64,
    t_fall: u64,
    policy: XPolicy,
}

const STEP: Timing = Timing {
    r_high: R_LOW,
    t_rise: 0,
    t_fall: 0,
    policy: XPolicy::MidRail,
};

const RAMPED: Timing = Timing {
    r_high: 3.0 * R_LOW,
    t_rise: NS,
    t_fall: NS / 2,
    policy: XPolicy::MidRail,
};

impl Timing {
    fn toml(&self) -> String {
        let policy = match self.policy {
            XPolicy::MidRail => "mid_rail",
            XPolicy::HoldPrevious => "hold_previous",
            XPolicy::Fault => "fault",
        };
        format!(
            "v_low = {{ supply_relative = {ALPHA_LOW} }}\n\
             v_high = {{ supply_relative = {ALPHA_HIGH} }}\n\
             r_out_low = {R_LOW}\nr_out_high = {}\nr_off = 1e9\nc_load = {C_LOAD:e}\n\
             t_rise = {}\nt_fall = {}\nx_policy = \"{policy}\"\n",
            self.r_high, self.t_rise, self.t_fall
        )
    }

    fn module(&self) -> L2eDriver {
        L2eDriver::new(Parameters {
            levels: Levels::SupplyFraction,
            v_low: ALPHA_LOW,
            v_high: ALPHA_HIGH,
            r_out_low: R_LOW,
            r_out_high: self.r_high,
            r_off: 1.0e9,
            c_load: C_LOAD,
            t_rise: self.t_rise,
            t_fall: self.t_fall,
            x_policy: self.policy,
        })
        .unwrap()
    }
}

fn l2e_binding(port: &str, node: &str, domain: &str, timing: Timing) -> String {
    format!(
        "[profiles.{port}]\nkind = \"l2e\"\n{}\n\
         [[bindings]]\ndigital_port = \"{port}\"\ndirection = \"l2e\"\nprofile = \"{port}\"\n\
         analog_node = \"{node}\"\nsupply_domain = \"{domain}\"\n\n",
        timing.toml()
    )
}

fn engine(
    netlist: &str,
    manifest: &Manifest,
    ports: &[(&str, PortDirection)],
    nodes: &[&str],
) -> Result<NgspiceEngine, Error> {
    let ports: Vec<Port> = ports
        .iter()
        .map(|&(name, direction)| Port {
            name: name.to_owned(),
            direction,
            width: 1,
        })
        .collect();
    let boundary = Boundary::bind(manifest, &ports, nodes, Limits::default())
        .unwrap_or_else(|report| panic!("the manifest should bind: {:?}", report.diagnostics));
    NgspiceEngine::from_manifest(
        "ngspice",
        netlist,
        manifest,
        boundary,
        nodes,
        Options {
            max_step_fs: MAX_STEP_FS,
            stop_fs: STOP_FS,
            timeout: TIMEOUT,
        },
    )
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

fn assert_volts(tick_fs: u64, found: f64, expected: f64) {
    assert!(
        (found - expected).abs() <= VOLTAGE_TOLERANCE_V,
        "at {tick_fs} fs: {found} V where {expected} V is expected"
    );
}

/// Outputs held, with an event every quarter nanosecond so that the analog
/// side commits a sample there.
struct Held {
    outputs: Vec<Logic>,
    next_fs: u64,
}

impl DigitalEngine for Held {
    fn next_event_fs(&self) -> Option<u64> {
        (self.next_fs <= STOP_FS).then_some(self.next_fs)
    }

    fn run_until(&mut self, until_fs: u64, _: impl FnMut(u64)) -> DigitalStatus {
        while self.next_fs <= until_fs {
            self.next_fs += NS / 4;
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, _: u64, _: &[Logic]) {}

    fn outputs(&self) -> Vec<Logic> {
        self.outputs.clone()
    }
}

/// `v` of an RC of 1 ns, at rest on `start`, whose source moves at `slope`
/// volts per nanosecond from 1 ns to 3 ns.
fn closed_form(t_ns: f64, start: f64, slope: f64) -> f64 {
    let along = |t: f64| slope * (t - (1.0 - (-t).exp()));
    match t_ns {
        t if t <= 1.0 => start,
        t if t <= 3.0 => start + along(t - 1.0),
        t => {
            let target = start + slope * 2.0;
            target + (start + along(2.0) - target) * (3.0 - t).exp()
        }
    }
}

/// `v(pa)` and `v(pb)` of the switch-level equivalent: a controlled source
/// for each high level behind a closed switch of `R_LOW`, into the load.
fn switch_level() -> Vec<(f64, f64, f64)> {
    let dir = oracle::unique_dir("supply-drivers", "switch");
    let deck = format!(
        "Switch-level equivalent\n{}\n\
         Ea ha avss avdd avss {ALPHA_HIGH}\nEb hb 0 bvdd 0 {ALPHA_HIGH}\n\
         Vctl ctl 0 1\nSa ha pa ctl 0 sw\nSb hb pb ctl 0 sw\n\
         .model sw sw(ron={R_LOW} roff=1e12 vt=0.5)\nCa pa 0 {C_LOAD:e}\nCb pb 0 {C_LOAD:e}\n\
         .tran 5p 8n 0 5p\n.control\nrun\nwrdata out.txt v(pa) v(pb)\n.endc\n.end\n",
        netlist().split_once('\n').unwrap().1
    );
    std::fs::write(dir.join("switch.cir"), deck).unwrap();
    let run = Command::new("ngspice")
        .args(["-n", "-b", "switch.cir"])
        .current_dir(&dir)
        .output()
        .unwrap();
    let text = std::fs::read_to_string(dir.join("out.txt"))
        .unwrap_or_else(|_| panic!("{}", String::from_utf8_lossy(&run.stderr)));
    std::fs::remove_dir_all(&dir).unwrap();
    text.lines()
        .map(|line| {
            let f: Vec<f64> = line
                .split_whitespace()
                .map(|field| field.parse().unwrap())
                .collect();
            (f[0] * 1.0e9, f[1], f[3])
        })
        .collect()
}

fn interpolate(rows: &[(f64, f64, f64)], t_ns: f64) -> (f64, f64) {
    let after = rows
        .partition_point(|row| row.0 < t_ns)
        .clamp(1, rows.len() - 1);
    let (a, b) = (rows[after - 1], rows[after]);
    let part = (t_ns - a.0) / (b.0 - a.0);
    (a.1 + part * (b.1 - a.1), a.2 + part * (b.2 - a.2))
}

/// A held high into a capacitance on each of two domains, run by the
/// coordinator while the rails ramp.
#[test]
fn a_held_high_follows_its_own_rails_as_closed_form_and_switches_do() {
    if !pinned_ngspice() {
        return;
    }
    let manifest = manifest(
        &[
            l2e_binding("a", "pa", "a", STEP),
            l2e_binding("b", "pb", "b", STEP),
        ]
        .concat(),
        ("avdd", "avss"),
    );
    let ports = [("a", PortDirection::Output), ("b", PortDirection::Output)];
    let mut engine = engine(&netlist(), &manifest, &ports, &["pa", "pb"]).unwrap();
    let mut digital = Held {
        outputs: vec![Logic::One; 2],
        next_fs: NS / 4,
    };
    Coordinator::new(manifest.options())
        .run_to(&mut digital, &mut engine, STOP_FS)
        .expect("the run");
    let samples = samples(&mut engine);
    let switches = switch_level();
    let high = |vdd: f64, vss: f64| vss + ALPHA_HIGH * (vdd - vss);
    let a = (high(1.0, 0.1), (high(2.0, 0.3) - high(1.0, 0.1)) / 2.0);
    let b = (high(3.0, 0.0), (high(2.0, 0.0) - high(3.0, 0.0)) / 2.0);
    let mut in_ramp = 0;
    for sample in &samples {
        let t_ns = sample.tick_fs as f64 / NS as f64;
        in_ramp += u32::from(t_ns > 1.0 && t_ns < 3.0);
        let (switch_a, switch_b) = interpolate(&switches, t_ns);
        for (found, (start, slope), switch) in [
            (sample.volts[0], a, switch_a),
            (sample.volts[1], b, switch_b),
        ] {
            assert_volts(sample.tick_fs, found, closed_form(t_ns, start, slope));
            assert_volts(sample.tick_fs, found, switch);
        }
    }
    assert!(in_ramp >= 7, "{in_ramp} samples inside the ramp");
}

/// The direct integration of one driver's stamps on the rails of domain `a`
/// into its own capacitance.
struct Reference {
    driver: L2eDriver,
    now_fs: u64,
    volts: f64,
}

impl Reference {
    fn new(timing: Timing, initial: Logic) -> Self {
        let mut driver = timing.module();
        driver.initialize(initial).unwrap();
        let volts = driver
            .stamp_on(0, at(AVDD, 0), at(AVSS, 0))
            .unwrap()
            .voltage;
        Self {
            driver,
            now_fs: 0,
            volts,
        }
    }

    fn advance(&mut self, until_fs: u64) -> f64 {
        while self.now_fs < until_fs {
            let step = (until_fs - self.now_fs).min(1_000);
            let h = step as f64 * 1.0e-15;
            let slope = |t: u64, v: f64| {
                let stamp = self.driver.stamp_on(t, at(AVDD, t), at(AVSS, t)).unwrap();
                stamp.conductance * (stamp.voltage - v) / C_LOAD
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
}

/// Apply each event to the engine and to the reference, and compare every
/// committed sample to the end.
fn follow(engine: &mut NgspiceEngine, reference: &mut Reference, events: &[(u64, Logic)]) {
    let mut events = events.iter().peekable();
    let mut checked = 0;
    while engine.now_fs() < STOP_FS {
        let next_event = events.peek().map_or(STOP_FS, |event| event.0);
        let grid = (engine.now_fs() / (NS / 4) + 1) * (NS / 4);
        engine
            .try_advance(engine.now_fs(), next_event.min(grid))
            .expect("advance");
        for sample in samples(engine) {
            assert_volts(
                sample.tick_fs,
                sample.volts[0],
                reference.advance(sample.tick_fs),
            );
            checked += 1;
        }
        if let Some(&(at_fs, logic)) = events.next_if(|event| event.0 == engine.now_fs()) {
            engine.try_apply_outputs(at_fs, &[logic]).expect("drive");
            reference.advance(at_fs);
            reference.driver.drive(at_fs, logic, |_| {}).unwrap();
        }
    }
    assert!(checked > 30 && events.next().is_none());
    assert_eq!(engine.statistics().replay_mismatches, 0);
}

fn single(timing: Timing, initial: Logic) -> (NgspiceEngine, Reference) {
    let manifest = manifest(&l2e_binding("a", "pa", "a", timing), ("avdd", "avss"));
    let mut engine = engine(
        &netlist(),
        &manifest,
        &[("a", PortDirection::Output)],
        &["pa"],
    )
    .unwrap();
    engine.try_initialize(&[initial]).expect("initialisation");
    let reference = Reference::new(timing, initial);
    let first = samples(&mut engine);
    assert_volts(0, first[0].volts[0], reference.volts);
    (engine, reference)
}

/// A rise and a fall during the rail motion, each interrupting the ramp
/// before it, with unequal driven resistances.
#[test]
fn logic_ramps_and_interruptions_follow_the_moving_endpoints() {
    if !pinned_ngspice() {
        return;
    }
    let (mut engine, mut reference) = single(RAMPED, Logic::Zero);
    let events = [
        (3 * NS / 2, Logic::One),
        (2 * NS, Logic::Zero),
        (9 * NS / 4, Logic::One),
    ];
    follow(&mut engine, &mut reference, &events);
}

/// Midpoint and hold-previous `x` under moving rails: the midpoint ramps to
/// the middle of the rails, and a held ramp finishes and then follows them.
#[test]
fn an_unknown_follows_the_rails_under_either_policy() {
    if !pinned_ngspice() {
        return;
    }
    for (policy, events, alpha) in [
        (
            XPolicy::MidRail,
            [(3 * NS / 2, Logic::One), (2 * NS, Logic::X)],
            0.5,
        ),
        (
            XPolicy::HoldPrevious,
            [(3 * NS / 2, Logic::One), (2 * NS, Logic::X)],
            ALPHA_HIGH,
        ),
    ] {
        let timing = Timing {
            policy,
            r_high: R_LOW,
            ..RAMPED
        };
        let (mut engine, mut reference) = single(timing, Logic::Zero);
        follow(&mut engine, &mut reference, &events);
        // Long after the rails settle at 0.3 V and 2 V, the node is on the
        // selected fraction of them, to the RC tail.
        let settled = 0.3 + alpha * 1.7;
        assert!((reference.volts - settled).abs() < 0.02, "{policy:?}");
    }
}

#[test]
fn an_unknown_under_the_fault_policy_is_typed() {
    if !pinned_ngspice() {
        return;
    }
    let timing = Timing {
        policy: XPolicy::Fault,
        ..STEP
    };
    let (mut engine, _) = single(timing, Logic::One);
    engine.try_advance(0, 2 * NS).expect("advance");
    assert!(matches!(
        engine.try_apply_outputs(2 * NS, &[Logic::X]),
        Err(Error::UnknownLogic { binding: 0, .. })
    ));
}

/// A receiver on the driven node, watching it against the moving rails,
/// crosses inside the logic ramp: the engine replays to the tick, and the
/// landing and what follows are on the reference.
#[test]
fn a_crossing_inside_a_ramp_replays_onto_the_reference() {
    if !pinned_ngspice() {
        return;
    }
    let bindings = format!(
        "{}[profiles.rx]\nkind = \"e2l\"\nv_il = {{ supply_relative = 0.15 }}\n\
         v_ih = {{ supply_relative = 0.15 }}\nt_glitch = 0\n\n\
         [[bindings]]\ndigital_port = \"q\"\ndirection = \"e2l\"\nprofile = \"rx\"\n\
         analog_node = \"pa\"\nsupply_domain = \"a\"\n",
        l2e_binding("a", "pa", "a", RAMPED)
    );
    let manifest = manifest(&bindings, ("avdd", "avss"));
    let ports = [("a", PortDirection::Output), ("q", PortDirection::Input)];
    let mut engine = engine(&netlist(), &manifest, &ports, &["pa"]).unwrap();
    engine.try_initialize(&[Logic::Zero]).unwrap();
    engine.try_advance(0, 3 * NS / 2).unwrap();
    engine.try_apply_outputs(3 * NS / 2, &[Logic::One]).unwrap();
    samples(&mut engine);

    let mut reference = Reference::new(RAMPED, Logic::Zero);
    reference.advance(3 * NS / 2);
    reference
        .driver
        .drive(3 * NS / 2, Logic::One, |_| {})
        .unwrap();
    // The first picosecond at which the reference is above the threshold.
    let mut crossing = 3 * NS / 2;
    loop {
        crossing += 1_000;
        let volts = reference.advance(crossing);
        let (vdd, vss) = (at(AVDD, crossing), at(AVSS, crossing));
        if volts > vss + 0.15 * (vdd - vss) {
            break;
        }
    }
    assert!(crossing < 5 * NS / 2, "the crossing lies inside the ramp");

    let step = engine.try_advance(3 * NS / 2, 4 * NS).unwrap();
    assert_eq!(step.crossings.len(), 1);
    assert!(
        step.reached_fs.abs_diff(crossing) <= TICK_TOLERANCE_FS,
        "{} fs where {crossing} fs is expected",
        step.reached_fs
    );
    assert_eq!(engine.comparator_levels(), [Logic::One]);
    assert!(engine.statistics().replays > 0);
    let mut reference = Reference::new(RAMPED, Logic::Zero);
    reference.advance(3 * NS / 2);
    reference
        .driver
        .drive(3 * NS / 2, Logic::One, |_| {})
        .unwrap();
    while engine.now_fs() < 4 * NS {
        let until = (engine.now_fs() + NS / 8).min(4 * NS);
        engine.try_advance(engine.now_fs(), until).unwrap();
    }
    for sample in samples(&mut engine) {
        assert_volts(
            sample.tick_fs,
            sample.volts[0],
            reference.advance(sample.tick_fs),
        );
    }
    assert_eq!(engine.statistics().replay_mismatches, 0);
}

/// Bidirectional pins against a pull-up as strong as `r_off`, so a released
/// open-drain pin sits half way between the pull-up and its moving low
/// level. The receiver reads the solved node.
#[test]
fn a_bidirectional_pin_drives_and_releases_toward_the_moving_low_level() {
    if !pinned_ngspice() {
        return;
    }
    let driver = STEP.toml().replace(&format!("{C_LOAD:e}"), "0");
    for mode in ["open_drain", "tri_state"] {
        let bindings = format!(
            "[profiles.io]\nkind = \"bidir\"\nmode = \"{mode}\"\n[profiles.io.driver]\n{driver}\
             [profiles.io.receiver]\nv_il = {{ supply_relative = 0.3 }}\n\
             v_ih = {{ supply_relative = 0.45 }}\nt_glitch = 0\n\n\
             [[bindings]]\ndigital_port = \"io\"\ndirection = \"bidir\"\nprofile = \"io\"\n\
             analog_node = \"pa\"\nsupply_domain = \"a\"\n"
        );
        let manifest = manifest(&bindings, ("avdd", "avss"));
        let netlist = format!("{}\nRpu pa avdd 1e9", netlist());
        let ports = [("io", PortDirection::Inout)];
        let mut engine = engine(&netlist, &manifest, &ports, &["pa"]).unwrap();
        engine.try_initialize(&[Logic::One]).unwrap();
        let expected = |t: u64, intent: Logic| {
            let (vdd, vss) = (at(AVDD, t), at(AVSS, t));
            let level = |alpha: f64| vss + alpha * (vdd - vss);
            let (volts, ohms) = match intent {
                Logic::Zero => (level(ALPHA_LOW), R_LOW),
                Logic::One if mode == "tri_state" => (level(ALPHA_HIGH), R_LOW),
                _ => (level(ALPHA_LOW), 1.0e9),
            };
            (volts / ohms + vdd / 1.0e9) / (1.0 / ohms + 1.0e-9)
        };
        let mut intent = Logic::One;
        for (until, next, seen) in [
            (2 * NS, Logic::Zero, Logic::One),
            (5 * NS / 2, Logic::Z, Logic::Zero),
            (4 * NS, Logic::Z, Logic::One),
        ] {
            while engine.now_fs() < until {
                let grid = (engine.now_fs() / (NS / 4) + 1) * (NS / 4);
                engine
                    .try_advance(engine.now_fs(), grid.min(until))
                    .unwrap();
            }
            for sample in samples(&mut engine) {
                // A sample at the tick of a drive is read before it.
                if sample.tick_fs > 0 && sample.tick_fs % (NS / 4) == 0 {
                    assert_volts(
                        sample.tick_fs,
                        sample.volts[0],
                        expected(sample.tick_fs, intent),
                    );
                }
            }
            assert_eq!(engine.comparator_levels(), [seen], "{mode} at {until}");
            engine.try_apply_outputs(until, &[next]).unwrap();
            intent = next;
        }
    }
}

fn start(netlist: &str, rails: (&str, &str)) -> Result<NgspiceEngine, Error> {
    let manifest = manifest(&l2e_binding("a", "pa", "a", STEP), rails);
    let mut engine = engine(netlist, &manifest, &[("a", PortDirection::Output)], &["pa"])?;
    engine.try_initialize(&[Logic::One])?;
    Ok(engine)
}

#[test]
fn absent_and_unusable_rails_are_typed_failures() {
    if !pinned_ngspice() {
        return;
    }
    for (rails, missing) in [
        (("nowhere", "avss"), "nowhere"),
        (("avdd", "nowhere"), "nowhere"),
    ] {
        let error = start(&netlist(), rails).expect_err("a missing rail");
        assert!(
            matches!(&error, Error::UnknownNode { node, .. } if node == missing),
            "{error}"
        );
    }
    for vdd in ["0.1", "0.0"] {
        let netlist = format!("Rails\nVavdd avdd 0 {vdd}\nVavss avss 0 0.1\nVbvdd bvdd 0 1");
        let error = start(&netlist, ("avdd", "avss")).expect_err("inverted rails");
        assert!(
            matches!(
                &error,
                Error::InvalidRails {
                    binding: 0,
                    at_fs: 0,
                    ..
                }
            ),
            "{error}"
        );
    }
    // The supply collapses and recovers inside one interval.
    let netlist = "Rails\nVavdd avdd 0 PWL(0 1 1n 1 2n 0 3n 0 4n 1)\nVavss avss 0 0.1\n\
                   Vbvdd bvdd 0 1\nR0 avdd 0 1k";
    let mut engine = start(netlist, ("avdd", "avss")).expect("a valid start");
    engine.try_advance(0, NS / 2).expect("still valid");
    let error = engine
        .try_advance(NS / 2, 6 * NS)
        .expect_err("a collapsed supply");
    let Error::InvalidRails { at_fs, .. } = error else {
        panic!("{error}")
    };
    // v_dd reaches 0.1 V at 1.9 ns.
    assert!((19 * NS / 10..=19 * NS / 10 + 2 * MAX_STEP_FS).contains(&at_fs));
}
