//! Binding a validated manifest to its connect modules: one test per
//! acceptance criterion of the binder.

use cosim_bridge::boundary::{
    Boundary, Error, Input, Port, PortDirection, Signal, Supply, Thresholds,
};
use cosim_bridge::connect::e2l::{self, Threshold};
use cosim_bridge::connect::l2e;
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Code, Direction, E2lProfile, Limits, Manifest, Profile, Report};
use cosim_bridge::scheduler::{
    AnalogEngine, AnalogResult, AnalogStep, Coordinator, DigitalEngine, DigitalStatus, Options,
    RunSummary,
};
use cosim_bridge::trace::{DigitalProbe, RecordingDigital, Timescale};
use std::f64::consts::LN_2;

const NS: u64 = 1_000_000;

fn thresholds(v_il: f64, v_ih: f64) -> Thresholds {
    Thresholds { v_il, v_ih }
}
const FS_PER_SECOND: f64 = 1.0e15;

/// A bus, a comparator and an open-drain line across two supply domains.
const MIXED_TOML: &str = r#"
timescale = "1ns"
stop_time = 40

[[supply_domains]]
name = "core"
nominal_voltage = 1.2
vdd_net = "VDDCORE"
vss_net = "VSSCORE"

[[supply_domains]]
name = "io"
nominal_voltage = 3.3
vdd_net = "VDDIO"
vss_net = "VSSIO"

[profiles.dac]
kind = "l2e"
v_low = 0.0
v_high = 1.2
r_out_low = 1000.0
r_out_high = 1000.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[profiles.cmp]
kind = "e2l"
v_il = 0.3
v_ih = { supply_relative = 0.5 }
t_glitch = 1

[profiles.sda]
kind = "bidir"
mode = "open_drain"

[profiles.sda.driver]
v_low = 0.0
v_high = 3.3
r_out_low = 1000.0
r_out_high = 1000.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[profiles.sda.receiver]
v_il = { supply_relative = 0.3 }
v_ih = { supply_relative = 0.7 }
t_glitch = 0

[[bindings]]
digital_port = "dut.dac"
bits = "7:0"
direction = "l2e"
profile = "dac"
analog_nodes = ["dac[7]", "dac[6]", "dac[5]", "dac[4]", "dac[3]", "dac[2]", "dac[1]", "dac[0]"]
supply_domain = "core"

[[bindings]]
digital_port = "dut.comp"
direction = "e2l"
profile = "cmp"
analog_node = "comp"
supply_domain = "core"

[[bindings]]
digital_port = "dut.sda"
direction = "bidir"
profile = "sda"
analog_node = "sda"
supply_domain = "io"
"#;

const MIXED_NODES: [&str; 10] = [
    "dac[7]", "dac[6]", "dac[5]", "dac[4]", "dac[3]", "dac[2]", "dac[1]", "dac[0]", "comp", "sda",
];
const COMP: usize = 8;
const SDA: usize = 9;

const PERIOD: u64 = 5 * NS;
const STOP: u64 = 40 * NS;
const V_CORE: f64 = 1.2;
/// The io domain is solved at 3.0 V, below its nominal 3.3 V.
const V_IO: f64 = 3.0;
const R_PULL: f64 = 10.0e3;
const G_OUT: f64 = 1.0 / 1000.0;
const G_OFF: f64 = 1.0e-9;
const C_LOAD: f64 = 1.0e-12;

fn port(name: &str, direction: PortDirection, width: u32) -> Port {
    Port {
        name: name.to_owned(),
        direction,
        width,
    }
}

fn mixed_ports() -> [Port; 3] {
    [
        port("dut.dac", PortDirection::Output, 8),
        port("dut.comp", PortDirection::Input, 1),
        port("dut.sda", PortDirection::Inout, 1),
    ]
}

fn accepted(text: &str) -> Manifest {
    Manifest::from_toml(text, Limits::default()).expect("the manifest should be accepted")
}

fn bound(manifest: &Manifest, ports: &[Port], nodes: &[&str]) -> Result<Boundary, Report> {
    Boundary::bind(manifest, ports, nodes, Limits::default())
}

fn codes(report: &Report) -> Vec<Code> {
    report.diagnostics.iter().map(|d| d.code).collect()
}

fn paths(report: &Report) -> Vec<&str> {
    report.diagnostics.iter().map(|d| d.path.as_str()).collect()
}

fn level(bit: u8) -> Logic {
    if bit == 0 {
        Logic::Zero
    } else {
        Logic::One
    }
}

fn within(actual: f64, expected: f64, what: &str) {
    assert!(
        (actual - expected).abs() <= 1e-9 * expected.abs().max(1.0),
        "{what}: measured {actual}, expected {expected}"
    );
}

/// The count the design holds at `tick_fs`: one more at every clock.
fn count_at(tick_fs: u64) -> u8 {
    (tick_fs / PERIOD) as u8
}

/// The output vector of a count: the bus, most significant bit first, then
/// the open-drain intent, pulled low for the first two clocks and released
/// for the next four.
fn driven(count: u8) -> Vec<Logic> {
    (0..8)
        .rev()
        .map(|bit| level(count >> bit & 1))
        .chain([match count {
            0 | 1 | 6 | 7 | 8 => Logic::Zero,
            _ => Logic::Z,
        }])
        .collect()
}

/// The comparator node rises linearly to `V_CORE` at 41 ns.
fn comp_voltage(tick_fs: u64) -> f64 {
    V_CORE * tick_fs as f64 / (41.0 * NS as f64)
}

/// The bus node of `bit`: a step of `V_CORE` at every clock that changed
/// the bit, each relaxing with the time constant `r_out * c_load` = 1 ns.
/// The steps superpose.
fn dac_voltage(bit: u8, tick_fs: u64) -> f64 {
    let tau = 1.0e-9;
    (1..=count_at(tick_fs)).fold(0.0, |v, k| {
        let change = (k >> bit & 1) as i8 - ((k - 1) >> bit & 1) as i8;
        let age = (tick_fs - u64::from(k) * PERIOD) as f64 / FS_PER_SECOND;
        v + f64::from(change) * V_CORE * (1.0 - (-age / tau).exp())
    })
}

/// The open-drain node, at rest at the divider of the pin and the pull-up
/// and relaxing with the time constant of its capacitance over their
/// conductances, from 0 V at tick zero: driven low until 10 ns, released
/// until 30 ns, then driven again.
fn sda_voltage(tick_fs: u64) -> f64 {
    let g_pull = R_PULL.recip();
    let (g_low, g_released) = (G_OUT + g_pull, G_OFF + g_pull);
    let (rest_low, rest_released) = (V_IO * g_pull / g_low, V_IO * g_pull / g_released);
    let (tau_low, tau_released) = (C_LOAD / g_low, C_LOAD / g_released);
    let relaxed = |start: f64, rest: f64, tau: f64, dt_fs: u64| {
        rest + (start - rest) * (-(dt_fs as f64 / FS_PER_SECOND) / tau).exp()
    };
    match tick_fs {
        tick if tick <= 10 * NS => relaxed(0.0, rest_low, tau_low, tick),
        tick if tick <= 30 * NS => {
            let at_ten = relaxed(0.0, rest_low, tau_low, 10 * NS);
            relaxed(at_ten, rest_released, tau_released, tick - 10 * NS)
        }
        tick => {
            let at_ten = relaxed(0.0, rest_low, tau_low, 10 * NS);
            let at_thirty = relaxed(at_ten, rest_released, tau_released, 20 * NS);
            relaxed(at_thirty, rest_low, tau_low, tick - 30 * NS)
        }
    }
}

/// The digital side: a counter on the bus at every clock and the open-drain
/// intent of [`driven`], with a record of what it was shown.
#[derive(Debug)]
struct Design {
    next_clock: Option<u64>,
    count: u8,
    shown: Vec<(u64, Vec<Logic>)>,
}

impl Design {
    fn new() -> Self {
        Self {
            next_clock: Some(PERIOD),
            count: 0,
            shown: Vec::new(),
        }
    }
}

impl DigitalEngine for Design {
    fn next_event_fs(&self) -> Option<u64> {
        self.next_clock
    }

    fn run_until(&mut self, until_fs: u64, _request_breakpoint: impl FnMut(u64)) -> DigitalStatus {
        while let Some(tick) = self.next_clock.filter(|&tick| tick <= until_fs) {
            self.next_clock = Some(tick + PERIOD);
            self.count += 1;
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.shown.push((at_fs, inputs.to_vec()));
    }

    fn outputs(&self) -> Vec<Logic> {
        driven(self.count)
    }
}

impl DigitalProbe for Design {}

/// The analog side: every node a capacitor at the Thévenin rest voltage of
/// the stamps on it, the open-drain line with its pull-up, and the
/// comparator on a ramp of its own. The node voltages are prescribed at
/// tick zero rather than solved.
#[derive(Debug)]
struct Plant {
    boundary: Boundary,
    time_fs: u64,
    voltages: Vec<f64>,
    supplies: Vec<Supply>,
    samples: Vec<(u64, Vec<f64>)>,
    drives: Vec<(u64, Vec<Logic>)>,
}

impl AnalogEngine for Plant {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.boundary.initialize_outputs(outputs).unwrap();
        self.voltages = vec![0.0; MIXED_NODES.len()];
        self.voltages[COMP] = comp_voltage(0);
        self.samples.push((0, self.voltages.clone()));
        self.boundary
            .initialize_inputs(&self.voltages, &self.supplies)
            .unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let stamps = self.boundary.stamps_at(from_fs).unwrap();
        for node in (0..MIXED_NODES.len()).filter(|&node| node != COMP) {
            let (mut g, mut i, mut c) = (0.0, 0.0, 0.0);
            for stamp in stamps.on(node) {
                g += stamp.conductance;
                i += stamp.conductance * stamp.voltage;
                c += stamp.c_load;
            }
            if node == SDA {
                g += R_PULL.recip();
                i += V_IO / R_PULL;
            }
            let rest = i / g;
            let decay = (-((until_fs - from_fs) as f64 / FS_PER_SECOND) * g / c).exp();
            self.voltages[node] = rest + (self.voltages[node] - rest) * decay;
        }
        self.voltages[COMP] = comp_voltage(until_fs);
        self.time_fs = until_fs;
        self.samples.push((until_fs, self.voltages.clone()));
        self.boundary
            .sample(until_fs, &self.voltages, &self.supplies)
            .unwrap();
        Ok(AnalogStep {
            reached_fs: until_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        assert_eq!(at_fs, self.time_fs);
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        let driven = self.boundary.apply_outputs(at_fs, outputs).unwrap();
        assert!(
            driven.breakpoints.iter().all(|&tick_fs| tick_fs == at_fs),
            "only the edge itself, no ramp"
        );
        self.drives.push((at_fs, outputs.to_vec()));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.boundary.levels()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.boundary.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the plant never offers a checkpoint");
    }
}

#[test]
fn a_bus_a_comparator_and_an_open_drain_pin_run_through_the_coordinator() {
    let boundary = bound(&accepted(MIXED_TOML), &mixed_ports(), &MIXED_NODES).unwrap();

    // The output vector is the bus from bit 7 to bit 0, then the pin's
    // intent; the input vector is the comparator, then what the pin observes.
    let table = |port: &str, bit: Option<u32>, node: usize, name: &str| Signal {
        port: port.to_owned(),
        bit,
        node,
        reference: None,
        supply_domain: if port == "dut.sda" { 1 } else { 0 },
        name: name.to_owned(),
    };
    let expected_outputs: Vec<_> = (0..8usize)
        .map(|index| {
            table(
                "dut.dac",
                Some(7 - index as u32),
                index,
                &format!("dut.dac[{}]", 7 - index),
            )
        })
        .chain([table("dut.sda", None, SDA, "dut.sda.drv")])
        .collect();
    let expected_inputs = vec![
        table("dut.comp", None, COMP, "dut.comp"),
        table("dut.sda", None, SDA, "dut.sda.obs"),
    ];
    assert_eq!(boundary.outputs(), expected_outputs);
    assert_eq!(boundary.inputs(), expected_inputs);
    assert_eq!(
        boundary.output_names(),
        expected_outputs
            .iter()
            .map(|s| s.name.as_str())
            .collect::<Vec<_>>()
    );
    assert_eq!(
        boundary.input_names(),
        expected_inputs
            .iter()
            .map(|s| s.name.as_str())
            .collect::<Vec<_>>()
    );

    let mut digital = RecordingDigital::new(
        Design::new(),
        &boundary.output_names(),
        &boundary.input_names(),
    )
    .unwrap();
    let mut plant = Plant {
        boundary,
        time_fs: 0,
        voltages: vec![0.0; MIXED_NODES.len()],
        supplies: vec![
            Supply {
                v_dd: V_CORE,
                v_ss: 0.0,
            },
            Supply {
                v_dd: V_IO,
                v_ss: 0.0,
            },
        ],
        samples: Vec::new(),
        drives: Vec::new(),
    };
    let summary = Coordinator::new(Options::default())
        .run_to(&mut digital, &mut plant, STOP)
        .unwrap();
    assert_eq!(
        (summary.final_fs, summary.initial_solves, summary.crossings),
        (STOP, 1, 0)
    );
    let (design, trace) = digital.finish().unwrap();

    // The bus is driven at every clock with the new count, and the pin
    // follows the intent.
    let expected_drives: Vec<_> = (1..=8u8)
        .map(|k| (u64::from(k) * PERIOD, driven(k)))
        .collect();
    assert_eq!(plant.drives, expected_drives);

    // Every node agrees with its closed form at every landing, the landings
    // being the clocks, the comparator's glitch deadline a clock's sample
    // armed, and the stop.
    let ticks: Vec<u64> = plant.samples.iter().map(|&(tick, _)| tick).collect();
    assert_eq!(
        ticks,
        [0, 5, 10, 15, 20, 25, 26, 30, 35, 40].map(|ns| ns * NS)
    );
    for &(tick, ref voltages) in &plant.samples {
        for bit in 0..8u8 {
            within(
                voltages[7 - usize::from(bit)],
                dac_voltage(bit, tick),
                &format!("dac[{bit}] at {tick}"),
            );
        }
        within(
            voltages[COMP],
            comp_voltage(tick),
            &format!("comp at {tick}"),
        );
        within(voltages[SDA], sda_voltage(tick), &format!("sda at {tick}"));
    }

    // The comparator passes v_ih, 0.6 V, between the 20 ns and 25 ns
    // landings, and its glitch filter accepts the level one nanosecond
    // later. The line crosses v_ih, 0.7 of the 3.0 V it is pulled to,
    // between 20 ns and 25 ns, and is back under v_il, 0.9 V, by 35 ns.
    assert!(comp_voltage(20 * NS) < 0.6 && comp_voltage(25 * NS) > 0.6);
    assert!(sda_voltage(20 * NS) < 2.1 && sda_voltage(25 * NS) > 2.1);
    assert!(sda_voltage(30 * NS) > 0.9 && sda_voltage(35 * NS) < 0.9);
    assert_eq!(
        design.shown,
        [
            (0, vec![Logic::Zero, Logic::Zero]),
            (25 * NS, vec![Logic::Zero, Logic::One]),
            (26 * NS, vec![Logic::One, Logic::One]),
            (35 * NS, vec![Logic::One, Logic::Zero]),
        ]
    );

    // The trace carries every bit under the name the manifest's ports give
    // it, a bidirectional bit under two.
    let mut vcd = Vec::new();
    trace
        .write_vcd(&mut vcd, Timescale::Femtosecond, STOP)
        .unwrap();
    let vcd = String::from_utf8(vcd).unwrap();
    let declared: Vec<&str> = vcd
        .lines()
        .filter(|line| line.starts_with("$var"))
        .collect();
    let names: Vec<&str> = expected_outputs
        .iter()
        .chain(&expected_inputs)
        .map(|signal| signal.name.as_str())
        .collect();
    // A name that is not a simple identifier is written as an escaped one.
    let declared_names: Vec<&str> = declared
        .iter()
        .map(|line| line.rsplit(' ').nth(1).unwrap_or(""))
        .map(|name| name.trim_start_matches('\\'))
        .collect();
    assert_eq!(declared_names, names);
}

#[test]
fn a_slice_binds_from_its_first_index_to_its_last() {
    let document = |bits: &str| {
        format!(
            r#"
timescale = "1ps"
stop_time = 10

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "VDD"
vss_net = "VSS"

[profiles.drv]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 10.0
r_out_high = 10.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[[bindings]]
digital_port = "dut.bus"
bits = "{bits}"
direction = "l2e"
profile = "drv"
analog_nodes = ["a", "b", "c", "d"]
supply_domain = "core"
"#
        )
    };
    let nodes = ["a", "b", "c", "d"];
    let ports = [port("dut.bus", PortDirection::Output, 4)];

    // The node each bit reaches under a one-hot pattern, by bit index.
    let reached = |bits: &str| -> Vec<usize> {
        let mut boundary = bound(&accepted(&document(bits)), &ports, &nodes).unwrap();
        (0..4u8)
            .map(|bit| {
                let index = boundary
                    .outputs()
                    .iter()
                    .position(|signal| signal.bit == Some(u32::from(bit)))
                    .unwrap();
                let outputs = (0..4)
                    .map(|position| level(u8::from(position == index)))
                    .collect::<Vec<_>>();
                let driven = boundary.apply_outputs(u64::from(bit), &outputs).unwrap();
                let reached: Vec<(usize, &[l2e::Stamp])> = driven
                    .stamps
                    .iter()
                    .filter(|&(_, stamps)| stamps[0].voltage == 1.0)
                    .collect();
                assert_eq!(reached.len(), 1, "bit {bit} drives one node high");
                reached[0].0
            })
            .collect()
    };
    // `3:0` lists bit 3 first, so bit 3 reaches a and bit 0 reaches d;
    // `0:3` lists bit 0 first, so the bits reach the nodes the other way.
    assert_eq!(reached("3:0"), [3, 2, 1, 0]);
    assert_eq!(reached("0:3"), [0, 1, 2, 3]);

    // Negative control: a checker written for `3:0` and handed the nodes
    // the reversed slice reaches fails, so the assertions above do not pass
    // for a binder that reverses the order.
    let follows_msb_first = |reached: &[usize]| -> Result<(), String> {
        (0..4).try_for_each(|bit| {
            if reached[bit] == 3 - bit {
                Ok(())
            } else {
                Err(format!("bit {bit} reached node {}", reached[bit]))
            }
        })
    };
    follows_msb_first(&reached("3:0")).unwrap();
    assert!(follows_msb_first(&reached("0:3")).is_err());

    // The table agrees with the stamps.
    let boundary = bound(&accepted(&document("0:3")), &ports, &nodes).unwrap();
    let bits: Vec<Option<u32>> = boundary.outputs().iter().map(|signal| signal.bit).collect();
    assert_eq!(bits, [Some(0), Some(1), Some(2), Some(3)]);
    assert_eq!(
        boundary.output_names(),
        ["dut.bus[0]", "dut.bus[1]", "dut.bus[2]", "dut.bus[3]"]
    );
}

const HALF_LIFE_FS: u64 = 10_000_000;

/// The PWM controller of `switched_rc.rs`: a one-bit output that toggles at
/// every half-life and asks for a time point at each edge.
#[derive(Debug)]
struct Pwm {
    next_clock: Option<u64>,
    code: u8,
    shown: Vec<(u64, Vec<Logic>)>,
}

impl DigitalEngine for Pwm {
    fn next_event_fs(&self) -> Option<u64> {
        self.next_clock
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        while let Some(tick) = self.next_clock.filter(|&tick| tick <= until_fs) {
            self.next_clock = Some(tick + HALF_LIFE_FS);
            self.code ^= 1;
            request_breakpoint(tick);
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.shown.push((at_fs, inputs.to_vec()));
    }

    fn outputs(&self) -> Vec<Logic> {
        vec![level(self.code)]
    }
}

/// The RC filter of `switched_rc.rs`, driven through the boundary: the
/// driver's stamp is the ideal source and the comparator is the receiver.
#[derive(Debug)]
struct RcFilter {
    boundary: Boundary,
    tau_fs: f64,
    time_fs: u64,
    voltage: f64,
    supplies: Vec<Supply>,
    samples: Vec<(u64, f64)>,
    drives: Vec<(u64, u8)>,
}

impl AnalogEngine for RcFilter {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.boundary.initialize_outputs(outputs).unwrap();
        // The capacitor is built at 0 V: prescribed, not solved.
        self.boundary
            .initialize_inputs(&[0.0], &self.supplies)
            .unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let source = self.boundary.stamps_at(from_fs).unwrap().on(0)[0].voltage;
        let decay = (-((until_fs - from_fs) as f64) / self.tau_fs).exp();
        self.voltage = source + (self.voltage - source) * decay;
        self.time_fs = until_fs;
        self.samples.push((until_fs, self.voltage));
        self.boundary
            .sample(until_fs, &[self.voltage], &self.supplies)
            .unwrap();
        Ok(AnalogStep {
            reached_fs: until_fs,
            crossings: Vec::new(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        assert_eq!(at_fs, self.time_fs);
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        let driven = self.boundary.apply_outputs(at_fs, outputs).unwrap();
        assert_eq!(driven.breakpoints, [at_fs]);
        let code = match outputs {
            [Logic::Zero] => 0,
            [Logic::One] => 1,
            _ => panic!("nonbinary DAC bit {outputs:?}"),
        };
        self.drives.push((at_fs, code));
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.boundary.levels()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.boundary.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the filter never offers a checkpoint");
    }
}

#[test]
fn the_pwm_filter_from_a_manifest_gives_the_switched_rc_ticks_and_voltages() {
    const PWM_TOML: &str = r#"
timescale = "1ns"
stop_time = 80

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "VDD"
vss_net = "VSS"

[profiles.pwm]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 1.0
r_out_high = 1.0
r_off = 1.0e9
c_load = 0.0
t_rise = 0
t_fall = 0

[profiles.cmp]
kind = "e2l"
v_il = 0.0
v_ih = 1.0
t_glitch = 0

[[bindings]]
digital_port = "pwm"
direction = "l2e"
profile = "pwm"
analog_node = "rc"
supply_domain = "core"

[[bindings]]
digital_port = "comp"
direction = "e2l"
profile = "cmp"
analog_node = "rc"
supply_domain = "core"
"#;
    let ports = [
        port("pwm", PortDirection::Output, 1),
        port("comp", PortDirection::Input, 1),
    ];
    let run = || {
        let mut digital = Pwm {
            next_clock: Some(HALF_LIFE_FS),
            code: 1,
            shown: Vec::new(),
        };
        let mut analog = RcFilter {
            boundary: bound(&accepted(PWM_TOML), &ports, &["rc"]).unwrap(),
            tau_fs: HALF_LIFE_FS as f64 / LN_2,
            time_fs: 0,
            voltage: 0.0,
            supplies: vec![Supply {
                v_dd: 1.0,
                v_ss: 0.0,
            }],
            samples: vec![(0, 0.0)],
            drives: Vec::new(),
        };
        let summary: RunSummary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, 8 * HALF_LIFE_FS)
            .unwrap();
        assert_eq!(summary.final_fs, 8 * HALF_LIFE_FS);
        assert_eq!(
            (summary.commits + 1, summary.crossings + 1),
            (analog.samples.len(), digital.shown.len())
        );
        (digital.shown, analog.drives, analog.samples)
    };
    let (shown, drives, samples) = run();
    let repeat = run();
    assert_eq!(
        (shown.clone(), drives.clone(), samples.clone()),
        repeat,
        "repeat run changed the trace"
    );

    // Each high and low phase lasts one half-life. The trough after n
    // periods is the geometric sum (1 - 4^-n)/3. Each peak is halfway to
    // the high rail.
    let half = HALF_LIFE_FS;
    let mut expected = vec![];
    for n in 0..=4u64 {
        let tick = 2 * n * half;
        let trough = (1.0 - 4_f64.powi(-(n as i32))) / 3.0;
        expected.push((tick, trough));
        if n < 4 {
            expected.push((tick + half, (1.0 + trough) / 2.0));
        }
    }
    assert_eq!(shown, [(0, vec![Logic::Zero])]);
    assert_eq!(
        drives,
        [
            (half, 0),
            (2 * half, 1),
            (3 * half, 0),
            (4 * half, 1),
            (5 * half, 0),
            (6 * half, 1),
            (7 * half, 0),
            (8 * half, 1)
        ]
    );
    assert_eq!(samples.len(), 9, "{samples:?}");
    for (&(tick, voltage), &(expected_tick, expected_voltage)) in samples.iter().zip(&expected) {
        assert_eq!(tick, expected_tick);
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

const PROBLEMS_TOML: &str = r#"
timescale = "1ps"
stop_time = 10

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "VDD"
vss_net = "VSS"

[profiles.drv]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 10.0
r_out_high = 10.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[profiles.rcv]
kind = "e2l"
v_il = 0.3
v_ih = 0.7
t_glitch = 0

[[bindings]]
digital_port = "dut.nowhere"
direction = "l2e"
profile = "drv"
analog_node = "n0"
supply_domain = "core"

[[bindings]]
digital_port = "dut.dac"
bits = "0"
direction = "e2l"
profile = "rcv"
analog_node = "n0"
supply_domain = "core"

[[bindings]]
digital_port = "dut.dac"
bits = "7:0"
direction = "l2e"
profile = "drv"
analog_nodes = ["n1", "n2", "n3", "n4", "n5", "n6", "n7", "n8"]
supply_domain = "core"

[[bindings]]
digital_port = "dut.dac"
bits = "3:0"
direction = "l2e"
profile = "drv"
analog_nodes = ["n9", "n10", "nowhere", "n11"]
supply_domain = "core"

[[bindings]]
digital_port = "dut.comp"
direction = "e2l"
profile = "rcv"
analog_node = "n14"
supply_domain = "core"

[[bindings]]
digital_port = "dut.comp"
direction = "e2l"
profile = "rcv"
analog_node = "n15"
supply_domain = "core"

[[bindings]]
digital_port = "dut.dac"
direction = "l2e"
profile = "drv"
analog_node = "n12"
supply_domain = "core"

[[bindings]]
digital_port = "dut pad"
direction = "l2e"
profile = "drv"
analog_node = "n13"
supply_domain = "core"
"#;

/// The nodes the document above names, and the one it leaves out.
const PROBLEM_NODES: [&str; 16] = [
    "n0", "n1", "n2", "n3", "n4", "n5", "n6", "n7", "n8", "n9", "n10", "n11", "n12", "n13", "n14",
    "n15",
];

fn problem_ports() -> [Port; 4] {
    [
        port("dut.dac", PortDirection::Output, 4),
        port("dut.comp", PortDirection::Input, 1),
        port("dut pad", PortDirection::Output, 1),
        port("dut.spare", PortDirection::Input, 1),
    ]
}

#[test]
fn every_binding_problem_has_a_stable_code_and_one_pass_reports_them_all() {
    let manifest = accepted(PROBLEMS_TOML);
    let nodes = PROBLEM_NODES;
    let report = bound(&manifest, &problem_ports(), &nodes).unwrap_err();
    assert_eq!(report.total, 8);
    assert!(!report.truncated);
    assert_eq!(
        codes(&report),
        [
            Code::BitOutOfRange,
            Code::BitsRequired,
            Code::DuplicateBit,
            Code::PortDirection,
            Code::UnboundInput,
            Code::UnknownNode,
            Code::UnknownPort,
            Code::UnrecordableName,
        ]
    );
    assert_eq!(
        paths(&report),
        [
            "bindings[2].bits",
            "bindings[6].bits",
            "bindings[5].digital_port",
            "bindings[1].direction",
            "ports[3]",
            "bindings[3].analog_nodes[2]",
            "bindings[0].digital_port",
            "bindings[7].digital_port",
        ]
    );

    // Each problem on its own, in a document with one binding.
    let alone = |binding: &str, ports: &[Port], code: Code, path: &str| {
        let head = PROBLEMS_TOML.split("[[bindings]]").next().unwrap();
        let manifest = accepted(&format!("{head}{binding}"));
        let report = bound(&manifest, ports, &nodes).unwrap_err();
        assert_eq!(codes(&report), [code], "{binding}");
        assert_eq!(paths(&report), [path], "{binding}");
    };
    let one_port =
        |name: &str, direction: PortDirection, width: u32| [port(name, direction, width)];
    alone(
        r#"[[bindings]]
digital_port = "dut.nowhere"
direction = "l2e"
profile = "drv"
analog_node = "n0"
supply_domain = "core"
"#,
        &one_port("dut.dac", PortDirection::Output, 1),
        Code::UnknownPort,
        "bindings[0].digital_port",
    );
    alone(
        r#"[[bindings]]
digital_port = "dut.dac"
direction = "e2l"
profile = "rcv"
analog_node = "n0"
supply_domain = "core"
"#,
        &one_port("dut.dac", PortDirection::Output, 1),
        Code::PortDirection,
        "bindings[0].direction",
    );
    alone(
        r#"[[bindings]]
digital_port = "dut.dac"
bits = "7:0"
direction = "l2e"
profile = "drv"
analog_nodes = ["n1", "n2", "n3", "n4", "n5", "n6", "n7", "n8"]
supply_domain = "core"
"#,
        &one_port("dut.dac", PortDirection::Output, 4),
        Code::BitOutOfRange,
        "bindings[0].bits",
    );
    alone(
        r#"[[bindings]]
digital_port = "dut.dac"
direction = "l2e"
profile = "drv"
analog_node = "nowhere"
supply_domain = "core"
"#,
        &one_port("dut.dac", PortDirection::Output, 1),
        Code::UnknownNode,
        "bindings[0].analog_node",
    );
    alone(
        r#"[[bindings]]
digital_port = "dut.dac"
direction = "l2e"
profile = "drv"
analog_node = "n0"
supply_domain = "core"
"#,
        &[
            port("dut.dac", PortDirection::Output, 1),
            port("dut.comp", PortDirection::Input, 1),
        ],
        Code::UnboundInput,
        "ports[1]",
    );

    // A name the trace cannot record is an error, not a panic, and so is a
    // name another signal already has: the bit `a[1]` of port `a` and the
    // one-bit port `a[1]` spell the same signal.
    let head = PROBLEMS_TOML.split("[[bindings]]").next().unwrap();
    let collision = format!(
        "{head}\
[[bindings]]
digital_port = \"a\"
bits = \"1\"
direction = \"e2l\"
profile = \"rcv\"
analog_node = \"n0\"
supply_domain = \"core\"

[[bindings]]
digital_port = \"a[1]\"
direction = \"e2l\"
profile = \"rcv\"
analog_node = \"n1\"
supply_domain = \"core\"
"
    );
    let report = bound(
        &accepted(&collision),
        &[
            port("a", PortDirection::Input, 2),
            port("a[1]", PortDirection::Input, 1),
        ],
        &nodes,
    )
    .unwrap_err();
    assert_eq!(codes(&report), [Code::UnrecordableName]);
    assert_eq!(paths(&report), ["bindings[1].digital_port"]);
}

#[test]
fn a_port_listed_twice_is_checked_by_its_first_declaration() {
    let head = PROBLEMS_TOML.split("[[bindings]]").next().unwrap();
    let ports = [
        port("dut.dac", PortDirection::Output, 1),
        port("dut.dac", PortDirection::Input, 4),
    ];
    let nodes = PROBLEM_NODES;
    let report =
        |binding: &str| bound(&accepted(&format!("{head}{binding}")), &ports, &nodes).unwrap_err();

    let driver = report(
        r#"[[bindings]]
digital_port = "dut.dac"
bits = "3:0"
direction = "l2e"
profile = "drv"
analog_nodes = ["n1", "n2", "n3", "n4"]
supply_domain = "core"
"#,
    );
    assert_eq!(codes(&driver), [Code::BitOutOfRange, Code::DuplicateName]);
    assert_eq!(paths(&driver), ["bindings[0].bits", "ports[1].name"]);

    let receiver = report(
        r#"[[bindings]]
digital_port = "dut.dac"
direction = "e2l"
profile = "rcv"
analog_node = "n1"
supply_domain = "core"
"#,
    );
    assert_eq!(codes(&receiver), [Code::DuplicateName, Code::PortDirection]);
    assert_eq!(paths(&receiver), ["ports[1].name", "bindings[0].direction"]);
}

#[test]
fn diagnostics_are_sorted_and_cut_at_the_limit() {
    let head = PROBLEMS_TOML.split("[[bindings]]").next().unwrap();
    let mut text = head.to_owned();
    for k in 0..150 {
        // Receivers may share a node, so each binding has exactly one
        // problem: the port it names.
        text.push_str(&format!(
            "[[bindings]]\ndigital_port = \"dut.gone{k}\"\ndirection = \"e2l\"\nprofile = \"rcv\"\nanalog_node = \"n0\"\nsupply_domain = \"core\"\n"
        ));
    }
    let manifest = accepted(&text);
    let report = Boundary::bind(
        &manifest,
        &[port("dut.dac", PortDirection::Output, 1)],
        &["n0"],
        Limits {
            max_diagnostics: 100,
        },
    )
    .unwrap_err();
    assert_eq!(
        (report.total, report.truncated, report.max_diagnostics),
        (150, true, 100)
    );
    assert_eq!(report.diagnostics.len(), 100);
    assert!(report.diagnostics.windows(2).all(|pair| pair[0] <= pair[1]));
    assert_eq!(report.diagnostics[0].path, "bindings[0].digital_port");
    assert!(report
        .diagnostics
        .iter()
        .all(|d| d.code == Code::UnknownPort));
    assert!(report.to_json().contains(r#""truncated":true"#));
}

const COMPARATOR_TOML: &str = r#"
timescale = "1ps"
stop_time = 10

[[supply_domains]]
name = "core"
nominal_voltage = 1.2
vdd_net = "VDD"
vss_net = "VSS"

[profiles.rcv]
kind = "e2l"
v_il = 0.3
v_ih = { supply_relative = 0.5 }
t_glitch = 0

[[bindings]]
digital_port = "dut.comp"
direction = "e2l"
profile = "rcv"
analog_node = "comp"
supply_domain = "core"
"#;

#[test]
fn a_supply_relative_threshold_follows_the_supply_the_plant_solved() {
    let mut boundary = bound(
        &accepted(COMPARATOR_TOML),
        &[port("dut.comp", PortDirection::Input, 1)],
        &["comp"],
    )
    .unwrap();
    let at = |v_dd: f64| Supply { v_dd, v_ss: 0.0 };
    // At the nominal 1.2 V the thresholds are 0.3 V and 0.6 V; at 1.5 V the
    // fixed one stays and the supply-relative one moves to 0.75 V.
    assert_eq!(
        boundary.thresholds(0, at(1.2)).unwrap(),
        thresholds(0.3, 1.2 * 0.5)
    );
    assert_eq!(
        boundary.thresholds(0, at(1.5)).unwrap(),
        thresholds(0.3, 0.75)
    );
    assert_eq!(
        boundary
            .thresholds(
                0,
                Supply {
                    v_dd: 1.5,
                    v_ss: 0.5
                }
            )
            .unwrap(),
        thresholds(0.3, 1.0)
    );
    assert_eq!(boundary.thresholds(1, at(1.2)), Err(Error::UnknownInput(1)));

    // A steady 0.65 V is high at 1.2 V and inside the band at 1.5 V, where
    // a receiver that starts at X stays there.
    boundary.sample(0, &[0.65], &[at(1.2)]).unwrap();
    assert_eq!(boundary.levels(), [Logic::One]);
    let mut boundary = bound(
        &accepted(COMPARATOR_TOML),
        &[port("dut.comp", PortDirection::Input, 1)],
        &["comp"],
    )
    .unwrap();
    assert_eq!(boundary.levels(), [Logic::X]);
    boundary.sample(0, &[0.65], &[at(1.5)]).unwrap();
    assert_eq!(boundary.levels(), [Logic::X]);
    boundary.sample(1, &[0.8], &[at(1.5)]).unwrap();
    assert_eq!(boundary.levels(), [Logic::One]);
    boundary.sample(2, &[0.7], &[at(1.2)]).unwrap();
    assert_eq!(boundary.levels(), [Logic::One]);

    // The supplies are one per domain of the manifest, by index.
    assert_eq!(
        boundary.sample(3, &[0.7], &[]),
        Err(Error::Width {
            what: "supplies",
            expected: 1,
            found: 0,
        })
    );
    assert_eq!(
        boundary.sample(3, &[], &[at(1.2)]),
        Err(Error::Width {
            what: "node voltages",
            expected: 1,
            found: 0,
        })
    );
}

#[test]
fn a_mixed_threshold_pair_is_ordered_against_the_actual_supply() {
    // The pair is ordered at the nominal 1.2 V, which the validator checks,
    // and not at 1.5 V, where 0.5 of the span is above the fixed 0.7 V.
    let manifest = accepted(&COMPARATOR_TOML.replace(
        "v_il = 0.3\nv_ih = { supply_relative = 0.5 }",
        "v_il = { supply_relative = 0.5 }\nv_ih = 0.7",
    ));
    let mut boundary = bound(
        &manifest,
        &[port("dut.comp", PortDirection::Input, 1)],
        &["comp"],
    )
    .unwrap();
    assert_eq!(
        boundary.thresholds(
            0,
            Supply {
                v_dd: 1.2,
                v_ss: 0.0
            }
        ),
        Ok(thresholds(0.6, 0.7))
    );
    assert_eq!(
        boundary.thresholds(
            0,
            Supply {
                v_dd: 1.5,
                v_ss: 0.0
            }
        ),
        Err(Error::Receiver(e2l::Error::InvalidThresholds))
    );
    assert_eq!(
        boundary.sample(
            0,
            &[0.65],
            &[Supply {
                v_dd: 1.5,
                v_ss: 0.0
            }]
        ),
        Err(Error::Receiver(e2l::Error::InvalidThresholds))
    );
    assert_eq!(boundary.levels(), [Logic::X]);
}

#[test]
fn a_node_shared_by_drivers_reports_the_contribution_of_each() {
    let manifest = accepted(
        r#"
timescale = "1ps"
stop_time = 10

[[supply_domains]]
name = "io"
nominal_voltage = 3.3
vdd_net = "VDD"
vss_net = "VSS"

[profiles.drv]
kind = "l2e"
v_low = 0.0
v_high = 3.3
r_out_low = 1000.0
r_out_high = 2000.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[profiles.pin]
kind = "bidir"
mode = "open_drain"

[profiles.pin.driver]
v_low = 0.0
v_high = 3.3
r_out_low = 4000.0
r_out_high = 4000.0
r_off = 1.0e10
c_load = 2.0e-12
t_rise = 0
t_fall = 0

[profiles.pin.receiver]
v_il = 0.3
v_ih = 0.7
t_glitch = 0

[[bindings]]
digital_port = "dut.drv"
direction = "l2e"
profile = "drv"
analog_node = "bus"
supply_domain = "io"

[[bindings]]
digital_port = "dut.sda"
direction = "bidir"
profile = "pin"
analog_node = "bus"
supply_domain = "io"

[[bindings]]
digital_port = "dut.scl"
direction = "bidir"
profile = "pin"
analog_node = "bus"
supply_domain = "io"
"#,
    );
    let ports = [
        port("dut.drv", PortDirection::Output, 1),
        port("dut.sda", PortDirection::Inout, 1),
        port("dut.scl", PortDirection::Inout, 1),
    ];
    let mut boundary = bound(&manifest, &ports, &["bus", "other"]).unwrap();
    assert_eq!(
        boundary.output_names(),
        ["dut.drv", "dut.sda.drv", "dut.scl.drv"]
    );
    assert_eq!(boundary.input_names(), ["dut.sda.obs", "dut.scl.obs"]);

    // The driver pulls high through 2 kOhm, one pin pulls low through
    // 4 kOhm and the other releases through 10 GOhm: three stamps on one
    // node, in output-vector order, and none on the other node.
    let driven = boundary
        .apply_outputs(0, &[Logic::One, Logic::Zero, Logic::Z])
        .unwrap();
    let stamps = driven.stamps.on(0);
    assert_eq!(stamps.len(), 3);
    assert_eq!(stamps[0].voltage, 3.3);
    assert_eq!(stamps[0].conductance, 1.0 / 2000.0);
    assert_eq!(
        stamps[1],
        l2e::Stamp {
            voltage: 0.0,
            conductance: 1.0 / 4000.0,
            c_load: 2.0e-12,
        }
    );
    assert_eq!(stamps[2].voltage, 0.0);
    assert_eq!(stamps[2].conductance, 1.0e-10);
    assert!(driven.stamps.on(1).is_empty());
    assert_eq!(
        driven
            .stamps
            .iter()
            .map(|(node, stamps)| (node, stamps.len()))
            .collect::<Vec<_>>(),
        [(0, 3)]
    );
    assert_eq!(boundary.stamps_at(1_000).unwrap(), driven.stamps);
}

#[test]
fn a_ramp_gives_its_end_tick_and_an_intermediate_stamp() {
    let manifest = accepted(
        r#"
timescale = "1ps"
stop_time = 1000

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "VDD"
vss_net = "VSS"

[profiles.drv]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 8.0
r_out_high = 4.0
r_off = 1.0e9
c_load = 3.0e-12
t_rise = 100
t_fall = 20

[[bindings]]
digital_port = "dut.out"
direction = "l2e"
profile = "drv"
analog_node = "n"
supply_domain = "core"
"#,
    );
    let mut boundary = bound(
        &manifest,
        &[port("dut.out", PortDirection::Output, 1)],
        &["n"],
    )
    .unwrap();
    let off = l2e::Stamp {
        voltage: 0.0,
        conductance: 1.0e-9,
        c_load: 3.0e-12,
    };
    let low = l2e::Stamp {
        voltage: 0.0,
        conductance: 0.125,
        c_load: 3.0e-12,
    };
    let high = l2e::Stamp {
        voltage: 1.0,
        conductance: 0.25,
        c_load: 3.0e-12,
    };
    let stamps =
        |boundary: &Boundary, at_fs: u64| boundary.stamps_at(at_fs).unwrap().on(0).to_vec();
    // Before any input the driver holds its off stamp, at every tick.
    assert_eq!(stamps(&boundary, 0), [off]);
    // A low from the off state is a rise in conductance alone, so it takes
    // the rise time: the breakpoints are the edge and the end of the ramp,
    // the stamp is the off one at the edge and the low one at the end.
    let driven = boundary.apply_outputs(1_000, &[Logic::Zero]).unwrap();
    assert_eq!(driven.breakpoints, [1_000, 101_000]);
    assert_eq!(driven.stamps.on(0), [off]);
    assert_eq!(
        stamps(&boundary, 51_000),
        [l2e::Stamp {
            voltage: 0.0,
            conductance: (1.0e-9 + 0.125) / 2.0,
            c_load: 3.0e-12,
        }]
    );
    assert_eq!(stamps(&boundary, 101_000), [low]);

    // A high at 200 ps takes 100 ps. The stamps in between are the
    // interpolation, the completion tick is a breakpoint, and the target
    // holds from there on.
    let driven = boundary.apply_outputs(200_000, &[Logic::One]).unwrap();
    assert_eq!(driven.breakpoints, [200_000, 300_000]);
    assert_eq!(driven.stamps.on(0), [low]);
    let halfway = l2e::Stamp {
        voltage: 0.5,
        conductance: 0.1875,
        c_load: 3.0e-12,
    };
    assert_eq!(stamps(&boundary, 250_000), [halfway]);
    assert_eq!(stamps(&boundary, 299_999)[0].voltage, 0.99999);
    assert_eq!(stamps(&boundary, 300_000), [high]);
    assert_eq!(stamps(&boundary, 1_000_000), [high]);

    // A falling edge takes the fall time, 20 ps.
    let driven = boundary.apply_outputs(400_000, &[Logic::Zero]).unwrap();
    assert_eq!(driven.breakpoints, [400_000, 420_000]);
    assert_eq!(driven.stamps.on(0), [high]);
    assert_eq!(stamps(&boundary, 410_000), [halfway]);
    assert_eq!(stamps(&boundary, 420_000), [low]);
    // Sampling before the last input is out of order, as on a bare driver.
    assert_eq!(
        boundary.stamps_at(399_999),
        Err(Error::Driver(l2e::Error::OutOfOrder))
    );
}

#[test]
fn a_static_stamp_and_a_solved_point_start_the_run_at_tick_zero() {
    let mut boundary = bound(
        &accepted(COMPARATOR_TOML),
        &[port("dut.comp", PortDirection::Input, 1)],
        &["comp"],
    )
    .unwrap();
    // Receivers start at X; the solved point gives the region at once.
    assert_eq!(boundary.levels(), [Logic::X]);
    assert_eq!(
        boundary
            .initialize_inputs(
                &[0.0],
                &[Supply {
                    v_dd: 1.2,
                    v_ss: 0.0
                }]
            )
            .unwrap(),
        [Logic::Zero]
    );
    assert_eq!(
        boundary
            .initialize_inputs(
                &[0.65],
                &[Supply {
                    v_dd: 1.2,
                    v_ss: 0.0
                }]
            )
            .unwrap(),
        [Logic::One]
    );
    assert_eq!(
        boundary
            .initialize_inputs(
                &[0.5],
                &[Supply {
                    v_dd: 1.2,
                    v_ss: 0.0
                }]
            )
            .unwrap(),
        [Logic::X]
    );
    assert_eq!(boundary.next_wakeup_fs(), None);
    // The region is found against the supply of the point: at a 1.0 V
    // supply the band is 0.3 V to 0.5 V, and 0.4 V is inside it.
    assert_eq!(
        boundary
            .initialize_inputs(
                &[0.4],
                &[Supply {
                    v_dd: 1.0,
                    v_ss: 0.0
                }]
            )
            .unwrap(),
        [Logic::X]
    );
}

#[test]
fn a_rejected_bit_leaves_the_others_applied() {
    let manifest = accepted(
        r#"
timescale = "1ps"
stop_time = 10

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "VDD"
vss_net = "VSS"

[profiles.drv]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 10.0
r_out_high = 20.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0
x_policy = "fault"

[profiles.rcv]
kind = "e2l"
v_il = 0.3
v_ih = 0.7
t_glitch = 0

[[bindings]]
digital_port = "dut.a"
direction = "l2e"
profile = "drv"
analog_node = "a"
supply_domain = "core"

[[bindings]]
digital_port = "dut.b"
direction = "l2e"
profile = "drv"
analog_node = "b"
supply_domain = "core"

[[bindings]]
digital_port = "dut.in"
direction = "e2l"
profile = "rcv"
analog_node = "a"
supply_domain = "core"
"#,
    );
    let ports = [
        port("dut.a", PortDirection::Output, 1),
        port("dut.b", PortDirection::Output, 1),
        port("dut.in", PortDirection::Input, 1),
    ];
    let mut boundary = bound(&manifest, &ports, &["a", "b"]).unwrap();

    // A vector of the wrong width changes nothing.
    let before = boundary.stamps_at(0).unwrap();
    assert_eq!(
        boundary.apply_outputs(0, &[Logic::One]),
        Err(Error::Width {
            what: "outputs",
            expected: 2,
            found: 1,
        })
    );
    assert_eq!(
        boundary.initialize_outputs(&[Logic::One, Logic::Zero, Logic::One]),
        Err(Error::Width {
            what: "outputs",
            expected: 2,
            found: 3,
        })
    );
    assert_eq!(boundary.stamps_at(0).unwrap(), before);

    // An X under the fault policy is rejected and leaves its driver at the
    // off stamp; the other bit of the same vector is driven.
    let supplies = [Supply {
        v_dd: 1.0,
        v_ss: 0.0,
    }];
    assert_eq!(
        boundary.apply_outputs(5, &[Logic::X, Logic::One]),
        Err(Error::Driver(l2e::Error::UnknownLogic))
    );
    let stamps = boundary.stamps_at(5).unwrap();
    assert_eq!(stamps.on(0)[0].conductance, 1.0e-9);
    assert_eq!(
        stamps.on(1)[0],
        l2e::Stamp {
            voltage: 1.0,
            conductance: 0.05,
            c_load: 1.0e-12,
        }
    );
    // The receiver on the rejected driver's node is still sampled: it
    // starts at X and a band sample cannot resolve it.
    assert_eq!(
        boundary.sample(5, &[0.5, 1.0], &supplies).unwrap(),
        [Logic::X]
    );
    assert_eq!(
        boundary.sample(6, &[1.0, 1.0], &supplies).unwrap(),
        [Logic::One]
    );

    // The static stamp at tick zero rejects the same way, after a later
    // input it is out of order, and nothing changes on either error.
    assert_eq!(
        boundary.initialize_outputs(&[Logic::One, Logic::One]),
        Err(Error::Driver(l2e::Error::OutOfOrder))
    );
    assert_eq!(boundary.stamps_at(6).unwrap().on(1)[0].voltage, 1.0);
    assert_eq!(
        boundary.sample(7, &[1.0], &supplies),
        Err(Error::Width {
            what: "node voltages",
            expected: 2,
            found: 1,
        })
    );
    assert_eq!(boundary.levels(), [Logic::One]);
}

#[test]
fn a_receiver_timer_runs_through_the_boundary() {
    let manifest = accepted(
        &COMPARATOR_TOML
            .replace("1ps", "1fs")
            .replace("t_glitch = 0", "t_glitch = 100"),
    );
    let mut boundary = bound(
        &manifest,
        &[port("dut.comp", PortDirection::Input, 1)],
        &["comp"],
    )
    .unwrap();
    let supplies = [Supply {
        v_dd: 1.2,
        v_ss: 0.0,
    }];
    // A high sample arms a candidate for 100 fs later; the level is still X.
    let state = |boundary: &Boundary| (boundary.levels(), boundary.next_wakeup_fs());
    boundary.sample(0, &[1.0], &supplies).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::X], Some(100)));
    // A low sample before the deadline replaces it with a low candidate,
    // which takes effect at its own deadline when the receiver is run there.
    boundary.sample(50, &[0.0], &supplies).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::X], Some(150)));
    boundary.advance_to(150).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::Zero], None));
    // A sample at the deadline of the candidate it supports fires it.
    boundary.sample(200, &[1.0], &supplies).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::Zero], Some(300)));
    boundary.advance_to(299).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::Zero], Some(300)));
    boundary.sample(300, &[1.0], &supplies).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::One], None));
    boundary.sample(310, &[0.0], &supplies).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::One], Some(410)));
    boundary.advance_to(410).unwrap();
    assert_eq!(state(&boundary), (vec![Logic::Zero], None));
    // Running backwards is out of order and changes nothing.
    let out_of_order = Err(Error::Receiver(e2l::Error::OutOfOrder));
    assert_eq!(boundary.advance_to(409), out_of_order);
    assert_eq!(
        boundary.sample(409, &[1.0], &supplies),
        Err(Error::Receiver(e2l::Error::OutOfOrder))
    );
    assert_eq!(boundary.levels(), [Logic::Zero]);
}

#[test]
fn power_on_values_follow_the_input_vector() {
    let text = MIXED_TOML.replace(
        "digital_port = \"dut.sda\"",
        "power_on = \"1\"\ndigital_port = \"dut.sda\"",
    );
    let boundary = bound(&accepted(&text), &mixed_ports(), &MIXED_NODES).unwrap();
    assert_eq!(boundary.power_on_inputs(), [Logic::X, Logic::One]);

    // One value covers every bit of a slice.
    let mut manifest = accepted(MIXED_TOML);
    manifest.bindings.retain(|b| b.digital_port == "dut.dac");
    manifest.bindings[0].direction = Direction::E2l;
    manifest.bindings[0].profile = "cmp".to_owned();
    manifest.bindings[0].power_on = Logic::Zero;
    manifest.profiles.insert(
        "cmp".to_owned(),
        Profile::E2l(E2lProfile {
            v_il: Threshold::Fixed(0.4),
            v_ih: Threshold::Fixed(0.8),
            t_glitch_fs: 0,
            t_x_grace_fs: None,
            delay_fs: 0,
        }),
    );
    let ports = [port("dut.dac", PortDirection::Input, 8)];
    let boundary = bound(&manifest, &ports, &MIXED_NODES).unwrap();
    assert_eq!(boundary.power_on_inputs(), [Logic::Zero; 8]);
}

#[test]
fn an_input_reports_its_level_its_timer_and_its_grace_window() {
    let text = MIXED_TOML.replace("t_glitch = 0", "t_glitch = 0\nt_x_grace = 3");
    let mut boundary = bound(&accepted(&text), &mixed_ports(), &MIXED_NODES).unwrap();
    let supplies = [
        Supply {
            v_dd: V_CORE,
            v_ss: 0.0,
        },
        Supply {
            v_dd: V_IO,
            v_ss: 0.0,
        },
    ];
    let state = |boundary: &Boundary| {
        (
            boundary.input(0).unwrap(),
            boundary.input(1).unwrap(),
            boundary.next_wakeup_fs(),
        )
    };
    // The comparator has no grace window and the pin's receiver one of 3 ns;
    // both start at x with nothing armed.
    let comparator = Input {
        level: Logic::X,
        next_wakeup_fs: None,
        t_x_grace_fs: None,
    };
    let pin = Input {
        level: Logic::X,
        next_wakeup_fs: None,
        t_x_grace_fs: Some(3 * NS),
    };
    assert_eq!(state(&boundary), (comparator, pin, None));
    assert_eq!(boundary.input(2), Err(Error::UnknownInput(2)));

    // A high sample on the comparator arms its glitch timer for 1 ns; the
    // pin's receiver has no glitch filter and is One at once.
    let mut nodes = [0.0; MIXED_NODES.len()];
    nodes[COMP] = 1.0;
    nodes[SDA] = 3.3;
    boundary.sample(0, &nodes, &supplies).unwrap();
    let one = Input {
        level: Logic::One,
        next_wakeup_fs: None,
        t_x_grace_fs: None,
    };
    assert_eq!(
        state(&boundary),
        (
            Input {
                next_wakeup_fs: Some(NS),
                ..comparator
            },
            Input {
                level: Logic::One,
                ..pin
            },
            Some(NS)
        )
    );
    // The glitch timer makes the comparator One, and a sample inside the band
    // then starts the pin's grace window, timed from the sample.
    boundary.advance_to(NS).unwrap();
    assert_eq!(boundary.input(0).unwrap(), one);
    nodes[SDA] = 1.65;
    boundary.sample(NS, &nodes, &supplies).unwrap();
    assert_eq!(
        state(&boundary),
        (
            one,
            Input {
                level: Logic::One,
                next_wakeup_fs: Some(4 * NS),
                t_x_grace_fs: Some(3 * NS),
            },
            Some(4 * NS)
        )
    );
    // Its expiry makes the pin x, and nothing is left to wait for.
    boundary.advance_to(4 * NS).unwrap();
    assert_eq!(state(&boundary), (one, pin, None));
}

#[test]
fn the_stamps_of_one_node_are_read_without_collecting_the_others() {
    let manifest = accepted(
        r#"
timescale = "1ps"
stop_time = 100

[[supply_domains]]
name = "core"
nominal_voltage = 1.0
vdd_net = "VDD"
vss_net = "VSS"

[profiles.drv]
kind = "l2e"
v_low = 0.0
v_high = 1.0
r_out_low = 100.0
r_out_high = 200.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 10
t_fall = 10

[profiles.rx]
kind = "e2l"
v_il = 0.3
v_ih = 0.7
t_glitch = 5

[[bindings]]
digital_port = "dut.a"
direction = "l2e"
profile = "drv"
analog_node = "a"
supply_domain = "core"

[[bindings]]
digital_port = "dut.b"
direction = "l2e"
profile = "drv"
analog_node = "b"
supply_domain = "core"

[[bindings]]
digital_port = "dut.c"
direction = "e2l"
profile = "rx"
analog_node = "b"
supply_domain = "core"
"#,
    );
    let ports = [
        port("dut.a", PortDirection::Output, 1),
        port("dut.b", PortDirection::Output, 1),
        port("dut.c", PortDirection::Input, 1),
    ];
    let mut boundary = bound(&manifest, &ports, &["a", "b"]).unwrap();
    let driven = boundary
        .apply_outputs(1_000, &[Logic::One, Logic::Zero])
        .unwrap();
    assert_eq!(driven.breakpoints, [1_000, 11_000]);
    let on = |node: usize, at_fs: u64| {
        let mut stamps = Vec::new();
        boundary
            .stamps_on(node, at_fs, |stamp| stamps.push(stamp))
            .unwrap();
        stamps
    };
    // Through the ramp and after it, a node gives the stamps `stamps_at`
    // lists under it and nothing of the other node: its own driver's, in
    // output-vector order.
    for at_fs in [1_000, 6_000, 11_000, 1_000_000] {
        let all = boundary.stamps_at(at_fs).unwrap();
        assert_eq!(on(0, at_fs), all.on(0));
        assert_eq!(on(1, at_fs), all.on(1));
    }
    assert_eq!(
        on(0, 1_000_000)[0],
        l2e::Stamp {
            voltage: 1.0,
            conductance: 0.005,
            c_load: 1.0e-12
        }
    );
    assert_eq!(
        on(1, 1_000_000)[0],
        l2e::Stamp {
            voltage: 0.0,
            conductance: 0.01,
            c_load: 1.0e-12
        }
    );
    // A node beyond the list has none.
    assert!(on(2, 1_000_000).is_empty());
    // A tick before the last input is out of order, as `stamps_at` reports
    // it, and the callback is not run.
    let mut seen = 0;
    assert_eq!(
        boundary.stamps_on(0, 999, |_| seen += 1),
        Err(Error::Driver(l2e::Error::OutOfOrder))
    );
    assert_eq!(seen, 0);
}

#[test]
fn a_wide_mixed_binding_stamps_each_node_by_its_signals_in_vector_order() {
    let manifest = accepted(
        r#"
timescale = "1ps"
stop_time = 100

[[supply_domains]]
name = "core"
nominal_voltage = 1.2
vdd_net = "VDD"
vss_net = "VSS"

[[supply_domains]]
name = "io"
nominal_voltage = 3.3
vdd_net = "VDDIO"
vss_net = "VSSIO"

[profiles.dac]
kind = "l2e"
v_low = 0.0
v_high = 1.2
r_out_low = 100.0
r_out_high = 100.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 10
t_fall = 10

[profiles.pull]
kind = "l2e"
v_low = 0.0
v_high = 3.3
r_out_low = 1000.0
r_out_high = 2000.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 0
t_fall = 0

[profiles.sda]
kind = "bidir"
mode = "open_drain"

[profiles.sda.driver]
v_low = 0.0
v_high = 3.3
r_out_low = 4000.0
r_out_high = 4000.0
r_off = 1.0e10
c_load = 2.0e-12
t_rise = 0
t_fall = 0

[profiles.sda.receiver]
v_il = 0.3
v_ih = 0.7
t_glitch = 0

[profiles.scl]
kind = "bidir"
mode = "open_drain"

[profiles.scl.driver]
v_low = 0.0
v_high = 3.3
r_out_low = 8000.0
r_out_high = 8000.0
r_off = 1.0e11
c_load = 3.0e-12
t_rise = 0
t_fall = 0

[profiles.scl.receiver]
v_il = 0.3
v_ih = 0.7
t_glitch = 0

[profiles.cmp]
kind = "e2l"
v_il = 0.3
v_ih = { supply_relative = 0.5 }
t_glitch = 0

[[bindings]]
digital_port = "dut.dac"
bits = "15:0"
direction = "l2e"
profile = "dac"
analog_nodes = ["dac[15]", "dac[14]", "dac[13]", "dac[12]", "dac[11]", "dac[10]", "dac[9]", "dac[8]", "dac[7]", "dac[6]", "dac[5]", "dac[4]", "dac[3]", "dac[2]", "dac[1]", "dac[0]"]
supply_domain = "core"

[[bindings]]
digital_port = "dut.sda"
direction = "bidir"
profile = "sda"
analog_node = "bus"
supply_domain = "io"

[[bindings]]
digital_port = "dut.comp"
direction = "e2l"
profile = "cmp"
analog_node = "comp"
reference_node = "vref"
supply_domain = "io"

[[bindings]]
digital_port = "dut.pull"
direction = "l2e"
profile = "pull"
analog_node = "bus"
supply_domain = "io"

[[bindings]]
digital_port = "dut.scl"
direction = "bidir"
profile = "scl"
analog_node = "bus"
supply_domain = "io"
"#,
    );
    const BUS: usize = 16;
    const COMP: usize = 17;
    const VREF: usize = 18;
    const SPARE: usize = 19;
    const IO: usize = 1;
    let bus: Vec<String> = (0..16).rev().map(|bit| format!("dac[{bit}]")).collect();
    let nodes: Vec<&str> = bus
        .iter()
        .map(String::as_str)
        .chain(["bus", "comp", "vref", "spare"])
        .collect();
    let ports = [
        port("dut.dac", PortDirection::Output, 16),
        port("dut.sda", PortDirection::Inout, 1),
        port("dut.comp", PortDirection::Input, 1),
        port("dut.pull", PortDirection::Output, 1),
        port("dut.scl", PortDirection::Inout, 1),
    ];
    let mut boundary = bound(&manifest, &ports, &nodes).unwrap();
    // The table lists the bus first, bit 15 at its own node, then the three
    // drivers of the shared line in document order; the input vector holds
    // the two pins of that line and the comparator, at its reference.
    let names: Vec<String> = (0..16)
        .rev()
        .map(|bit| format!("dut.dac[{bit}]"))
        .chain(["dut.sda.drv", "dut.pull", "dut.scl.drv"].map(String::from))
        .collect();
    assert_eq!(
        boundary.output_names(),
        names.iter().map(String::as_str).collect::<Vec<_>>()
    );
    assert_eq!(
        boundary
            .outputs()
            .iter()
            .map(|signal| signal.node)
            .collect::<Vec<_>>(),
        (0..16).chain([BUS; 3]).collect::<Vec<_>>()
    );
    let inputs: Vec<(usize, Option<usize>, usize)> = boundary
        .inputs()
        .iter()
        .map(|signal| (signal.node, signal.reference, signal.supply_domain))
        .collect();
    assert_eq!(
        inputs,
        [(BUS, None, IO), (COMP, Some(VREF), IO), (BUS, None, IO)]
    );

    // Bits 15, 13, ... of the bus are high, so every other node of the bus
    // rises to 1.2 V; one pin pulls the shared line low, the driver pulls it
    // high and the other pin releases it.
    let outputs: Vec<Logic> = (0..16)
        .map(|k| level(u8::from(k % 2 == 0)))
        .chain([Logic::Zero, Logic::One, Logic::Z])
        .collect();
    let driven = boundary.apply_outputs(1_000, &outputs).unwrap();
    assert_eq!(driven.breakpoints, [1_000, 11_000]);
    let on = |node: usize, at_fs: u64| {
        let mut stamps = Vec::new();
        boundary
            .stamps_on(node, at_fs, |stamp| stamps.push(stamp))
            .unwrap();
        stamps
    };
    // Through the ramps and after them, every node gives what `stamps_at`
    // lists under it, and nothing of the others.
    for at_fs in [1_000, 6_000, 11_000, 1_000_000] {
        let all = boundary.stamps_at(at_fs).unwrap();
        for node in 0..nodes.len() + 1 {
            assert_eq!(on(node, at_fs), all.on(node), "node {node} at {at_fs}");
        }
    }
    // Each node of the bus carries its own bit alone, by its table entry.
    for k in 0..16 {
        assert_eq!(
            on(k, 1_000_000),
            [l2e::Stamp {
                voltage: if k % 2 == 0 { 1.2 } else { 0.0 },
                conductance: 1.0 / 100.0,
                c_load: 1.0e-12,
            }],
            "dac[{}]",
            15 - k
        );
    }
    // The shared line carries its three drivers in output-vector order: the
    // pin through 4 kOhm, the driver high through 2 kOhm and the released
    // pin through its off resistance. The nodes no driver reaches carry
    // none, the spare and the two the comparator watches.
    assert_eq!(
        on(BUS, 1_000_000),
        [
            l2e::Stamp {
                voltage: 0.0,
                conductance: 1.0 / 4000.0,
                c_load: 2.0e-12,
            },
            l2e::Stamp {
                voltage: 3.3,
                conductance: 1.0 / 2000.0,
                c_load: 1.0e-12,
            },
            l2e::Stamp {
                voltage: 0.0,
                conductance: 1.0 / 1.0e11,
                c_load: 3.0e-12,
            },
        ]
    );
    for node in [COMP, VREF, SPARE, nodes.len()] {
        assert!(on(node, 1_000_000).is_empty(), "node {node}");
    }

    // The receivers sample from the same table: the pins on the line they
    // share, and the comparator on `comp` less `vref`, so moving both by
    // the same amount changes nothing. Its high threshold is half the io
    // domain's solved 3.0 V, 1.5 V, and a 1.0 V difference stays inside the
    // band; at the core domain's 1.2 V it would read high.
    let supplies = [
        Supply {
            v_dd: 1.2,
            v_ss: 0.0,
        },
        Supply {
            v_dd: 3.0,
            v_ss: 0.0,
        },
    ];
    let mut voltages = vec![0.0; nodes.len()];
    voltages[BUS] = 2.0;
    voltages[COMP] = 1.6;
    voltages[VREF] = 0.6;
    assert_eq!(
        boundary.sample(1_000_000, &voltages, &supplies).unwrap(),
        [Logic::One, Logic::X, Logic::One]
    );
    voltages[COMP] = 2.0;
    voltages[VREF] = 1.0;
    assert_eq!(
        boundary.sample(2_000_000, &voltages, &supplies).unwrap(),
        [Logic::One, Logic::X, Logic::One]
    );
    voltages[COMP] = 2.15;
    voltages[VREF] = 0.6;
    assert_eq!(
        boundary.sample(3_000_000, &voltages, &supplies).unwrap(),
        [Logic::One, Logic::One, Logic::One]
    );
}
