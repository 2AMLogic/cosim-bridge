//! A comparator on the difference of two nodes: equal thresholds, reference
//! nodes and the receiver's output delay, from a manifest through the binder
//! and the coordinator.
//!
//! The benchmark is the successive-approximation loop of section 7 of the
//! co-simulation contract, with a plant written here: the capacitive divider
//! of 7.1 integrated by the trapezoidal rule, at most 1 ps per step.

use cosim_bridge::boundary::{Boundary, Port, PortDirection, Supply, Thresholds};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Code, Limits, Manifest, Report};
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine, DigitalStatus,
    Options,
};
use std::collections::BTreeSet;

const PS: u64 = 1_000;
const NS: u64 = 1_000_000;

fn port(name: &str, direction: PortDirection, width: u32) -> Port {
    Port {
        name: name.to_owned(),
        direction,
        width,
    }
}

fn parsed(text: &str) -> Manifest {
    Manifest::from_toml(text, Limits::default()).expect("the manifest should be accepted")
}

/// Two comparator bits on two node pairs that share a reference.
const PAIR_TOML: &str = r#"
timescale = "1ps"
stop_time = 1000

[[supply_domains]]
name = "core"
nominal_voltage = 1.8
vdd_net = "VDD"
vss_net = "VSS"

[profiles.cmp]
kind = "e2l"
v_il = 0.0
v_ih = 0.0
t_glitch = 0
delay = 3

[[bindings]]
digital_port = "dut.comp"
bits = "1:0"
direction = "e2l"
profile = "cmp"
analog_nodes = ["p1", "p0"]
reference_nodes = ["n", "n"]
supply_domain = "core"
"#;

const PAIR_JSON: &str = r#"{
  "timescale": "1ps",
  "stop_time": 1000,
  "supply_domains": [
    { "name": "core", "nominal_voltage": 1.8, "vdd_net": "VDD", "vss_net": "VSS" }
  ],
  "profiles": {
    "cmp": { "kind": "e2l", "v_il": 0.0, "v_ih": 0.0, "t_glitch": 0, "delay": 3 }
  },
  "bindings": [
    {
      "digital_port": "dut.comp",
      "bits": "1:0",
      "direction": "e2l",
      "profile": "cmp",
      "analog_nodes": ["p1", "p0"],
      "reference_nodes": ["n", "n"],
      "supply_domain": "core"
    }
  ]
}"#;

const PAIR_NODES: [&str; 3] = ["p1", "p0", "n"];
const CORE: Supply = Supply {
    v_dd: 1.8,
    v_ss: 0.0,
};

fn bind_pair(manifest: &Manifest) -> Result<Boundary, Report> {
    Boundary::bind(
        manifest,
        &[port("dut.comp", PortDirection::Input, 2)],
        &PAIR_NODES,
        Limits::default(),
    )
}

#[test]
fn a_node_pair_parses_the_same_in_both_forms_and_binds() {
    let toml = parsed(PAIR_TOML);
    let json = Manifest::from_json(PAIR_JSON, Limits::default()).unwrap();
    assert_eq!(toml, json);
    assert_eq!(toml.bindings[0].reference_nodes, ["n", "n"]);
    let boundary = bind_pair(&toml).unwrap();
    let nodes: Vec<_> = boundary
        .inputs()
        .iter()
        .map(|signal| (signal.node, signal.reference))
        .collect();
    assert_eq!(nodes, [(0, Some(2)), (1, Some(2))]);

    // One bit may name its one reference without a list.
    let single = PAIR_TOML
        .replace("bits = \"1:0\"", "bits = \"0\"")
        .replace("analog_nodes = [\"p1\", \"p0\"]", "analog_node = \"p0\"")
        .replace("reference_nodes = [\"n\", \"n\"]", "reference_node = \"n\"");
    assert_eq!(parsed(&single).bindings[0].reference_nodes, ["n"]);
}

#[test]
fn moving_both_nodes_together_changes_nothing_and_one_alone_crosses() {
    let mut boundary = bind_pair(&parsed(PAIR_TOML)).unwrap();
    assert_eq!(
        boundary.initialize_inputs(&[0.5, 0.5, 0.5], &[CORE]),
        Ok(vec![Logic::Zero, Logic::Zero])
    );
    for (at, v) in [(1, 0.0), (2, 1.0), (3, 1.7), (4, -0.25)] {
        boundary.sample(at, &[v, v, v], &[CORE]).unwrap();
        assert_eq!(boundary.next_wakeup_fs(), None, "both nodes at {v} V");
    }
    // Only p1 moves: bit 1 crosses, three picoseconds later.
    boundary.sample(10, &[0.6, 0.5, 0.5], &[CORE]).unwrap();
    assert_eq!(boundary.next_wakeup_fs(), Some(10 + 3 * PS));
    assert_eq!(boundary.levels(), [Logic::Zero, Logic::Zero]);
    boundary.advance_to(10 + 3 * PS).unwrap();
    assert_eq!(boundary.levels(), [Logic::One, Logic::Zero]);
}

#[test]
fn the_threshold_query_says_who_owns_equality() {
    let comparator = bind_pair(&parsed(PAIR_TOML)).unwrap();
    let thresholds = comparator.thresholds(0, CORE).unwrap();
    assert_eq!(
        thresholds,
        Thresholds {
            v_il: 0.0,
            v_ih: 0.0
        }
    );
    assert!(thresholds.is_comparator());
    assert_eq!(thresholds.at_v_ih(), Logic::Zero);

    let band = bind_pair(&parsed(&PAIR_TOML.replace("v_ih = 0.0", "v_ih = 0.2"))).unwrap();
    let thresholds = band.thresholds(0, CORE).unwrap();
    assert!(!thresholds.is_comparator());
    assert_eq!(thresholds.at_v_ih(), Logic::One);
}

fn refused(edit: (&str, &str)) -> Vec<(Code, String)> {
    assert!(PAIR_TOML.contains(edit.0));
    Manifest::from_toml(&PAIR_TOML.replace(edit.0, edit.1), Limits::default())
        .expect_err("the manifest should be rejected")
        .diagnostics
        .into_iter()
        .map(|d| (d.code, d.path))
        .collect()
}

#[test]
fn bad_reference_nodes_have_stable_codes() {
    let references = "reference_nodes = [\"n\", \"n\"]";
    assert_eq!(
        refused((references, "reference_nodes = [\"n\", \"p0\"]")),
        [(
            Code::InvalidValue,
            "bindings[0].reference_nodes[1]".to_owned()
        )]
    );
    assert_eq!(
        refused((references, "reference_nodes = [\"n\"]")),
        [(
            Code::WidthMismatch,
            "bindings[0].reference_nodes".to_owned()
        )]
    );
    assert_eq!(
        refused((
            references,
            "reference_nodes = [\"n\", \"n\"]\nreference_node = \"n\""
        )),
        [(Code::InvalidValue, "bindings[0]".to_owned())]
    );

    // A node the plant does not solve is the binder's to find.
    let unknown = parsed(&PAIR_TOML.replace(references, "reference_nodes = [\"n\", \"gone\"]"));
    let report = bind_pair(&unknown).unwrap_err();
    let found: Vec<_> = report
        .diagnostics
        .iter()
        .filter(|d| d.code != Code::UnboundInput)
        .map(|d| (d.code, d.path.as_str()))
        .collect();
    assert_eq!(
        found,
        [(Code::UnknownNode, "bindings[0].reference_nodes[1]")]
    );

    // A manifest built by hand is held to the same rules.
    for (names, code) in [
        (vec!["n"], Code::WidthMismatch),
        (vec!["n", "p0"], Code::InvalidValue),
    ] {
        let mut manifest = parsed(PAIR_TOML);
        manifest.bindings[0].reference_nodes = names.into_iter().map(str::to_owned).collect();
        let report = bind_pair(&manifest).unwrap_err();
        assert!(
            report.diagnostics.iter().any(|d| d.code == code),
            "{report:?}"
        );
    }
}

#[test]
fn only_an_e2l_binding_takes_a_reference_node() {
    const DRIVER: &str = "v_low = 0.0\nv_high = 1.8\nr_out_low = 100.0\nr_out_high = 100.0\n\
                          r_off = 1.0e9\nc_load = 0.0\nt_rise = 1\nt_fall = 1\n";
    let header = PAIR_TOML.split("[profiles.cmp]").next().unwrap();
    for (direction, profile) in [
        ("l2e", format!("[profiles.p]\nkind = \"l2e\"\n{DRIVER}")),
        (
            "bidir",
            format!(
                "[profiles.p]\nkind = \"bidir\"\nmode = \"tri_state\"\n[profiles.p.driver]\n\
                 {DRIVER}[profiles.p.receiver]\nv_il = 0.9\nv_ih = 0.9\nt_glitch = 0\ndelay = 1\n"
            ),
        ),
    ] {
        let binding = format!(
            "[[bindings]]\ndigital_port = \"dut.pin\"\ndirection = \"{direction}\"\n\
             profile = \"p\"\nanalog_node = \"p0\"\nsupply_domain = \"core\"\n"
        );
        let plain = format!("{header}{profile}{binding}");
        parsed(&plain);
        let report = Manifest::from_toml(
            &format!("{plain}reference_node = \"n\"\n"),
            Limits::default(),
        )
        .unwrap_err();
        let found: Vec<_> = report
            .diagnostics
            .iter()
            .map(|d| (d.code, d.path.as_str()))
            .collect();
        assert_eq!(
            found,
            [(Code::InvalidValue, "bindings[0].reference_node")],
            "{direction}"
        );
    }
}

/// A comparator input that rises through 0 V exactly on a tick.
struct Ramp {
    boundary: Boundary,
    time_fs: u64,
    crossings: Vec<u64>,
}

const ON_TICK: u64 = 5 * PS;

impl Ramp {
    fn nodes(at_fs: u64) -> [f64; 2] {
        [(at_fs as f64 - ON_TICK as f64) * 1.0e-6, 0.0]
    }
}

impl AnalogEngine for Ramp {
    type Checkpoint = ();

    fn initialize(&mut self, _: &[Logic]) -> AnalogResult<()> {
        self.boundary
            .initialize_inputs(&Self::nodes(0), &[CORE])
            .unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        let thresholds = self.boundary.thresholds(0, CORE).unwrap();
        let reached = |at_fs| {
            let q = Self::nodes(at_fs)[0];
            match thresholds.at_v_ih() {
                Logic::One => q >= thresholds.v_ih,
                _ => q > thresholds.v_ih,
            }
        };
        let landing = (from_fs + 1..=until_fs).find(|&at| reached(at) && !reached(at - 1));
        self.time_fs = landing.unwrap_or(until_fs);
        self.boundary
            .sample(self.time_fs, &Self::nodes(self.time_fs), &[CORE])
            .unwrap();
        self.crossings.extend(landing);
        Ok(AnalogStep {
            reached_fs: self.time_fs,
            crossings: landing
                .map(|tick_fs| Crossing {
                    tick_fs,
                    comparator: 0,
                })
                .into_iter()
                .collect(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, _: u64, _: &[Logic]) -> AnalogResult<()> {
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.boundary.levels()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("no checkpoint is offered");
    }
}

/// A digital side that only records what it is shown.
#[derive(Default)]
struct Watcher {
    shown: Vec<(u64, Logic)>,
}

impl DigitalEngine for Watcher {
    fn next_event_fs(&self) -> Option<u64> {
        None
    }

    fn run_until(&mut self, _: u64, _: impl FnMut(u64)) -> DigitalStatus {
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.shown.push((at_fs, inputs[0]));
    }

    fn outputs(&self) -> Vec<Logic> {
        Vec::new()
    }
}

#[test]
fn a_crossing_exactly_on_a_tick_is_delivered_as_one() {
    let text = PAIR_TOML
        .replace("bits = \"1:0\"\n", "")
        .replace("analog_nodes = [\"p1\", \"p0\"]", "analog_node = \"p0\"")
        .replace("reference_nodes = [\"n\", \"n\"]", "reference_node = \"n\"")
        .replace("delay = 3", "delay = 0");
    let boundary = Boundary::bind(
        &parsed(&text),
        &[port("dut.comp", PortDirection::Input, 1)],
        &["p0", "n"],
        Limits::default(),
    )
    .unwrap();
    let mut plant = Ramp {
        boundary,
        time_fs: 0,
        crossings: Vec::new(),
    };
    let mut watcher = Watcher::default();
    Coordinator::new(Options::default())
        .run_to(&mut watcher, &mut plant, 2 * ON_TICK)
        .unwrap();
    // At the tick itself the input is at the threshold, which is still low.
    assert_eq!(plant.crossings, [ON_TICK + 1]);
    assert_eq!(watcher.shown, [(0, Logic::Zero), (ON_TICK + 1, Logic::One)]);
}

// The successive-approximation loop of contract section 7.

const STOP: u64 = 100 * NS;
const RAMP: u64 = 100 * PS;
const EDGES: [u64; 5] = [10 * NS, 30 * NS, 50 * NS, 70 * NS, 90 * NS];
const V_REF: f64 = 1.8;
const V_IN: f64 = 0.5;
/// The plates of bits 3 to 0, in farads, the dummy and the leak.
const C_BITS: [f64; 4] = [8.0e-12, 4.0e-12, 2.0e-12, 1.0e-12];
const C_DUMMY: f64 = 1.0e-12;
const R_LEAK: f64 = 1.0e12;

/// The boundary of the benchmark, with every comparator change delayed by
/// `delay_ps`.
fn sar_manifest(delay_ps: u64) -> String {
    format!(
        r#"
timescale = "1ps"
stop_time = 100000

[[supply_domains]]
name = "vref"
nominal_voltage = 1.8
vdd_net = "vdd"
vss_net = "0"

[profiles.plate]
kind = "l2e"
v_low = 0.0
v_high = 1.8
r_out_low = 100.0
r_out_high = 100.0
r_off = 1.0e9
c_load = 0.0
t_rise = 100
t_fall = 100

[profiles.cmp]
kind = "e2l"
v_il = 0.0
v_ih = 0.0
t_glitch = 0
delay = {delay_ps}

[[bindings]]
digital_port = "dut.dac"
bits = "3:0"
direction = "l2e"
profile = "plate"
analog_nodes = ["b3", "b2", "b1", "b0"]
supply_domain = "vref"

[[bindings]]
digital_port = "dut.comp"
direction = "e2l"
profile = "cmp"
analog_node = "in"
reference_node = "x"
supply_domain = "vref"
"#
    )
}

/// Nodes in the order the binder is given them.
const SAR_NODES: [&str; 6] = ["in", "x", "b3", "b2", "b1", "b0"];
const VREF: Supply = Supply {
    v_dd: V_REF,
    v_ss: 0.0,
};

/// `[v(x), v(b3), v(b2), v(b1), v(b0)]`.
type State = [f64; 5];

fn solve(mut a: [[f64; 5]; 5], mut b: State) -> State {
    // The matrix is diagonally dominant, so no pivoting is needed.
    for k in 0..5 {
        let pivot = a[k];
        for i in k + 1..5 {
            let factor = a[i][k] / pivot[k];
            for (value, &coefficient) in a[i][k..].iter_mut().zip(&pivot[k..]) {
                *value -= factor * coefficient;
            }
            b[i] -= factor * b[k];
        }
    }
    for k in (0..5).rev() {
        for j in k + 1..5 {
            b[k] -= a[k][j] * b[j];
        }
        b[k] /= a[k][k];
    }
    b
}

struct Divider {
    boundary: Boundary,
    time_fs: u64,
    state: State,
    /// Whether the comparator's watched difference is above its threshold.
    above: bool,
    breakpoints: BTreeSet<u64>,
}

impl Divider {
    fn nodes(state: State) -> [f64; 6] {
        let [x, b3, b2, b1, b0] = state;
        [V_IN, x, b3, b2, b1, b0]
    }

    /// Conductance and source current of each plate's driver.
    fn sources(&self, at_fs: u64) -> [(f64, f64); 4] {
        let stamps = self.boundary.stamps_at(at_fs).unwrap();
        std::array::from_fn(|k| {
            let [stamp] = stamps.on(2 + k) else {
                panic!("each plate has one driver");
            };
            (stamp.conductance, stamp.conductance * stamp.voltage)
        })
    }

    /// One trapezoidal step of `C dv/dt + G v = i` from the present point.
    fn step(&self, to_fs: u64) -> State {
        let half = (to_fs - self.time_fs) as f64 * 1.0e-15 / 2.0;
        let (before, after) = (self.sources(self.time_fs), self.sources(to_fs));
        let mut c = [[0.0; 5]; 5];
        c[0][0] = C_DUMMY;
        for (k, &plate) in C_BITS.iter().enumerate() {
            c[0][0] += plate;
            c[0][k + 1] = -plate;
            c[k + 1][0] = -plate;
            c[k + 1][k + 1] = plate;
        }
        let mut a = c;
        let mut b: State = std::array::from_fn(|i| (0..5).map(|j| c[i][j] * self.state[j]).sum());
        a[0][0] += half / R_LEAK;
        b[0] -= half / R_LEAK * self.state[0];
        for k in 0..4 {
            a[k + 1][k + 1] += half * after[k].0;
            b[k + 1] -= half * before[k].0 * self.state[k + 1];
            b[k + 1] += half * (before[k].1 + after[k].1);
        }
        solve(a, b)
    }

    /// Whether `state` is on the other side of the comparator's threshold.
    fn trips(&self, state: State) -> bool {
        let thresholds = self.boundary.thresholds(0, VREF).unwrap();
        let q = V_IN - state[0];
        if self.above {
            q <= thresholds.v_il
        } else {
            q > thresholds.v_ih
        }
    }
}

impl AnalogEngine for Divider {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.boundary.initialize_outputs(outputs).unwrap();
        // The operating point: no current in any capacitor, so the leak
        // holds x at 0 V and each plate is at its driver's voltage.
        let sources = self.sources(0);
        self.state = [0.0; 5];
        for (voltage, (conductance, current)) in self.state[1..].iter_mut().zip(sources) {
            *voltage = current / conductance;
        }
        self.above = true;
        self.boundary
            .initialize_inputs(&Self::nodes(self.state), &[VREF])
            .unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let mut crossings = Vec::new();
        while self.time_fs < until_fs && crossings.is_empty() {
            let corner = self.breakpoints.range(self.time_fs + 1..).next();
            let mut next = (self.time_fs + PS)
                .min(until_fs)
                .min(corner.copied().unwrap_or(u64::MAX));
            if self.trips(self.step(next)) {
                let mut below = self.time_fs;
                while next - below > 1 {
                    let middle = below + (next - below) / 2;
                    if self.trips(self.step(middle)) {
                        next = middle;
                    } else {
                        below = middle;
                    }
                }
                crossings.push(Crossing {
                    tick_fs: next,
                    comparator: 0,
                });
            }
            self.state = self.step(next);
            self.time_fs = next;
        }
        self.above ^= !crossings.is_empty();
        self.boundary
            .sample(self.time_fs, &Self::nodes(self.state), &[VREF])
            .unwrap();
        Ok(AnalogStep {
            reached_fs: self.time_fs,
            crossings,
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        let driven = self.boundary.apply_outputs(at_fs, outputs).unwrap();
        self.breakpoints.extend(driven.breakpoints);
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.boundary.levels()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.boundary.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("no checkpoint is offered");
    }
}

/// The register of 7.2, one trial per rising clock edge.
struct Register {
    dac: u8,
    /// Edges taken so far.
    edges: usize,
    done: bool,
    comp: Logic,
    /// The code after each edge and, from the second, the value it sampled.
    codes: Vec<u8>,
    sampled: Vec<Logic>,
    /// Every level delivered, with its tick.
    delivered: Vec<(u64, Logic)>,
}

impl DigitalEngine for Register {
    fn next_event_fs(&self) -> Option<u64> {
        EDGES.get(self.edges).copied()
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        let Some(edge) = self.next_event_fs().filter(|&edge| edge <= until_fs) else {
            return DigitalStatus::Running;
        };
        if self.edges == 0 {
            self.dac = 0b1000;
        } else {
            // The trial of bit `4 - edges` is applied.
            let bit = 4 - self.edges;
            self.sampled.push(self.comp);
            if self.comp != Logic::One {
                self.dac &= !(1 << bit);
            }
            if bit > 0 {
                self.dac |= 1 << (bit - 1);
            } else {
                self.done = true;
            }
        }
        self.edges += 1;
        self.codes.push(self.dac);
        request_breakpoint(edge);
        request_breakpoint(edge + RAMP);
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.comp = inputs[0];
        self.delivered.push((at_fs, self.comp));
    }

    fn outputs(&self) -> Vec<Logic> {
        (0..4)
            .rev()
            .map(|bit| {
                if self.dac & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                }
            })
            .collect()
    }
}

fn run_sar(delay_ps: u64) -> Register {
    let boundary = Boundary::bind(
        &parsed(&sar_manifest(delay_ps)),
        &[
            port("dut.dac", PortDirection::Output, 4),
            port("dut.comp", PortDirection::Input, 1),
        ],
        &SAR_NODES,
        Limits::default(),
    )
    .unwrap();
    let mut plant = Divider {
        boundary,
        time_fs: 0,
        state: [0.0; 5],
        above: true,
        breakpoints: BTreeSet::new(),
    };
    let mut register = Register {
        dac: 0,
        edges: 0,
        done: false,
        comp: Logic::X,
        codes: Vec::new(),
        sampled: Vec::new(),
        delivered: Vec::new(),
    };
    Coordinator::new(Options::default())
        .run_to(&mut register, &mut plant, STOP)
        .unwrap();
    register
}

/// How far a crossing may be from the table of 7.4. The table's column comes
/// from an ngspice replay with `.tran 10p`, so a crossing is located on a
/// solution whose steps are up to 10 ps long and it is printed to 1 ps; its
/// `eprint` stamps of the same run differ from the column by up to 8 ps. The
/// bound is that 10 ps maximum step. The plant here steps 1 ps and bisects to
/// 1 fs.
const TABLE_BOUND: u64 = 10 * PS;

/// The table of 7.4: the first difference from it, if any.
fn check_table(run: &Register) -> Result<(), String> {
    fn same<T: PartialEq + std::fmt::Debug>(what: &str, got: T, table: T) -> Result<(), String> {
        (got == table)
            .then_some(())
            .ok_or_else(|| format!("{what}: {got:?}, the table has {table:?}"))
    }
    use Logic::{One, Zero};
    same(
        "codes after each edge",
        &run.codes[..],
        &[0b1000, 0b0100, 0b0110, 0b0101, 0b0100],
    )?;
    same("sampled values", &run.sampled[..], &[Zero, One, Zero, Zero])?;
    same("done", run.done, true)?;
    let levels: Vec<Logic> = run.delivered.iter().map(|&(_, level)| level).collect();
    same(
        "comparator levels",
        &levels[..],
        &[One, Zero, One, Zero, One],
    )?;
    for (&(at, _), table_ps) in run.delivered[1..]
        .iter()
        .zip([10_159, 31_436, 50_029, 90_034])
    {
        if at.abs_diff(table_ps * PS) > TABLE_BOUND {
            return Err(format!("crossing at {at} fs, the table has {table_ps} ps"));
        }
    }
    Ok(())
}

#[test]
fn the_successive_approximation_loop_matches_the_contract_table() {
    let run = run_sar(0);
    assert_eq!(check_table(&run), Ok(()), "{:?}", run.delivered);
}

#[test]
fn comparator_changes_a_clock_period_late_change_the_final_code() {
    let run = run_sar(20_000);
    assert_eq!(run.codes.last(), Some(&0b1000));
    let failure = check_table(&run).unwrap_err();
    assert!(failure.starts_with("codes after each edge"), "{failure}");
}
