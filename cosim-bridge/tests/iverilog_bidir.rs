//! `inout` ports of a Verilog design, run by [`IcarusDigital`] against the
//! live `ngspice` engine of [`NgspiceEngine::from_manifest`] through the real
//! coordinator, both as external black boxes.
//!
//! # The circuits and their closed forms
//!
//! - **Open drain** ([`OpenDrain`]). A 1 kOhm pull-up into 1 pF, the design's
//!   100 Ohm low-side driver and an analog partner, a 100 Ohm switch closed
//!   from 3 ns to 8 ns as a behavioural conductance following a control
//!   that ramps in 1 ps. The design pulls low at 2 ns, releases at 4 ns while the partner
//!   still holds, and then waits to read `1`. With `v0 = 100 / 1100` V on the
//!   bus, the partner's release reaches `v_ih = 0.7` V after
//!   `tau ln((1 - v0) / 0.3)`, `tau = 1 ns`: at 9109.2 ps, so on the 10 ps
//!   grid the design reads `1` at 9110 ps.
//! - **Tri-state** ([`TriState`]). Two four-bit buses, declared `[3:0]` and
//!   `[0:3]`, each bit on 1 pF behind a 100 Ohm analog partner holding
//!   `0101`, and 100 Ohm design drivers holding `0011` from 4 ns to 8 ns. Two
//!   bits agree; two contend, rest at 0.5 V inside the band and become `x`
//!   after `t_x_grace`: entering the band takes `50 ps ln(0.5 / 0.2)`, so `x`
//!   is at 4545.8 ps. Released, they leave it after `100 ps ln(0.5 / 0.3)`
//!   and are accepted `t_glitch = 200 ps` later, at 8251.1 ps. A scalar pin
//!   behind a 100 Ohm partner on 100 fF has a 1 kOhm driver, which the
//!   partner overrides (0.09 V), and takes a 100 ps pulse, which `t_glitch`
//!   swallows, before a step at 12 ns, read 200 ps after its crossing.
//!
//! A level is delivered on the first grid tick at or after its time, so each
//! comparison allows [`TOLERANCE`]: one grid step for that and one for the
//! solver's and the control ramps' offsets.
//!
//! # Without the tools
//!
//! An ordinary run without the pinned `ngspice` or without Icarus Verilog
//! skips; under `COSIM_BRIDGE_REQUIRE_NGSPICE` or
//! `COSIM_BRIDGE_REQUIRE_IVERILOG` it fails instead.

#[path = "common/oracle.rs"]
#[allow(dead_code, reason = "only discovery and scratch directories are used")]
mod oracle;

use cosim_bridge::boundary::{Boundary, Port, PortDirection, Signal};
use cosim_bridge::connect::Logic;
use cosim_bridge::iverilog::{Error, IcarusDigital, Options as AdapterOptions};
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{NgspiceEngine, Options as AnalogOptions};
use cosim_bridge::scheduler::{Coordinator, DigitalEngine, DigitalFailure, DigitalStatus, Options};
use cosim_bridge::trace::{
    write_bundle, BundleOptions, DigitalProbe, DigitalSignal, RecordingAnalog, RecordingDigital,
    RAW_FILE, SUMMARY_FILE, VCD_FILE,
};
use oracle::{probe, required_ngspice, unique_dir};
use std::fs;
use std::num::NonZeroU64;
use std::path::PathBuf;
use std::time::Duration;

const PS: u64 = 1_000;
const NS: u64 = 1_000_000;
const TIMEOUT: Duration = Duration::from_secs(60);
const PRECISION: u64 = 10 * PS;
const POLL: u64 = NS;
const TOLERANCE: u64 = 2 * PRECISION;
const PINNED_ORACLE: &str = "47";

use Logic::{One, Zero, X, Z};

fn tools() -> bool {
    let ngspice = required_ngspice(Some(PINNED_ORACLE), TIMEOUT, "no live engine").is_some();
    let found = |program| {
        probe(program, &["-V"], TIMEOUT)
            .unwrap_or_else(|error| panic!("{error}"))
            .is_some()
    };
    let icarus = found("iverilog") && found("vvp");
    if !icarus {
        assert!(
            std::env::var_os("COSIM_BRIDGE_REQUIRE_IVERILOG").is_none_or(|v| v.is_empty()),
            "iverilog and vvp are required"
        );
        eprintln!("skipped: iverilog and vvp are not both installed");
    }
    ngspice && icarus
}

fn source(name: &str, text: &str) -> PathBuf {
    let path = unique_dir("iverilog-bidir", name).join(format!("{name}.v"));
    fs::write(&path, text).unwrap();
    path
}

fn port(name: &str, direction: PortDirection, width: u32) -> Port {
    Port {
        name: name.to_owned(),
        direction,
        width,
    }
}

fn adapter() -> AdapterOptions {
    AdapterOptions {
        poll_fs: NonZeroU64::new(POLL).unwrap(),
        timeout: TIMEOUT,
        ..AdapterOptions::default()
    }
}

/// The adapter, recording every level of both vectors with its tick.
struct Logged {
    inner: IcarusDigital,
    outputs: Vec<(u64, Vec<Logic>)>,
    inputs: Vec<(u64, Vec<Logic>)>,
}

impl DigitalEngine for Logged {
    fn next_event_fs(&self) -> Option<u64> {
        self.inner.next_event_fs()
    }
    fn run_until(&mut self, until_fs: u64, breakpoint: impl FnMut(u64)) -> DigitalStatus {
        let status = self.inner.run_until(until_fs, breakpoint);
        self.outputs.push((until_fs, self.inner.outputs()));
        status
    }
    fn observe_until(&mut self, until_fs: u64) -> DigitalStatus {
        self.inner.observe_until(until_fs)
    }
    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        self.inputs.push((at_fs, inputs.to_vec()));
        self.inner.drive_inputs(at_fs, inputs);
    }
    fn outputs(&self) -> Vec<Logic> {
        self.inner.outputs()
    }
    fn failure(&mut self) -> Option<DigitalFailure> {
        self.inner.failure()
    }
}

impl DigitalProbe for Logged {
    fn drain_events(&mut self, emit: impl FnMut(u64, DigitalSignal, &[Logic])) {
        self.inner.drain_events(emit);
    }
}

/// One coupled run and the files of its trace bundle.
struct Run {
    output_names: Vec<String>,
    input_names: Vec<String>,
    outputs: Vec<(u64, Vec<Logic>)>,
    inputs: Vec<(u64, Vec<Logic>)>,
    bundle: Vec<Vec<u8>>,
}

impl Run {
    /// The changes of the bit traced as `name`: each tick at which it took a
    /// new level, the first level included.
    fn changes(&self, name: &str) -> Vec<(u64, Logic)> {
        let (index, log) = match self.output_names.iter().position(|n| n == name) {
            Some(index) => (index, &self.outputs),
            None => (
                self.input_names
                    .iter()
                    .position(|n| n == name)
                    .unwrap_or_else(|| {
                        panic!(
                            "no bit `{name}` in {:?} {:?}",
                            self.output_names, self.input_names
                        )
                    }),
                &self.inputs,
            ),
        };
        let mut changes: Vec<(u64, Logic)> = Vec::new();
        for (tick, levels) in log {
            // The last level of a tick is the one that stands.
            if changes.last().is_some_and(|&(at, _)| at == *tick) {
                changes.pop();
            }
            if changes.last().map(|&(_, level)| level) != Some(levels[index]) {
                changes.push((*tick, levels[index]));
            }
        }
        changes
    }

    /// Compare the changes of `name` with `expected`, levels exactly and
    /// ticks within [`TOLERANCE`].
    fn compare(&self, name: &str, expected: &[(u64, Logic)]) -> Result<(), String> {
        let found = self.changes(name);
        let matches = found.len() == expected.len()
            && found
                .iter()
                .zip(expected)
                .all(|(f, e)| f.1 == e.1 && f.0.abs_diff(e.0) <= TOLERANCE);
        if matches {
            Ok(())
        } else {
            Err(format!("{name}: found {found:?}, expected {expected:?}"))
        }
    }

    fn check(&self, name: &str, expected: &[(u64, Logic)]) {
        self.compare(name, expected)
            .unwrap_or_else(|why| panic!("{why}"));
    }
}

struct Circuit<'a> {
    name: &'a str,
    design: &'a str,
    ports: Vec<Port>,
    manifest: String,
    netlist: String,
    nodes: Vec<&'a str>,
    stop_fs: u64,
}

fn simulate(circuit: &Circuit) -> Run {
    let manifest = Manifest::from_toml(&circuit.manifest, Limits::default())
        .unwrap_or_else(|report| panic!("{:?}", report.diagnostics));
    let boundary = Boundary::bind(&manifest, &circuit.ports, &circuit.nodes, Limits::default())
        .unwrap_or_else(|report| panic!("{:?}", report.diagnostics));
    let digital = IcarusDigital::compile(
        &[source(circuit.name, circuit.design)],
        circuit.name,
        &circuit.ports,
        boundary.outputs(),
        boundary.inputs(),
        adapter(),
    )
    .unwrap_or_else(|error| panic!("{error}"));
    let owned = |names: Vec<&str>| names.into_iter().map(str::to_owned).collect::<Vec<_>>();
    let output_names = owned(boundary.output_names());
    let input_names = owned(boundary.input_names());
    let analog = NgspiceEngine::from_manifest(
        "ngspice",
        &circuit.netlist,
        &manifest,
        boundary,
        &circuit.nodes,
        AnalogOptions {
            max_step_fs: 5 * PS,
            stop_fs: circuit.stop_fs,
            timeout: TIMEOUT,
        },
    )
    .unwrap_or_else(|error| panic!("{error}"));

    fn names(names: &[String]) -> Vec<&str> {
        names.iter().map(String::as_str).collect()
    }
    let logged = Logged {
        inner: digital,
        outputs: Vec::new(),
        inputs: Vec::new(),
    };
    let mut digital =
        RecordingDigital::new(logged, &names(&output_names), &names(&input_names)).unwrap();
    let mut analog = RecordingAnalog::new(analog).unwrap();
    let mut coordinator = Coordinator::new(Options {
        precision_fs: NonZeroU64::new(PRECISION).unwrap(),
        ..Options::default()
    });
    let summary = coordinator.run_to(&mut digital, &mut analog, circuit.stop_fs);
    if let Err(error) = &summary {
        panic!("{error}");
    }
    let (logged, digital_trace) = digital.finish().unwrap();
    let (_, analog_trace) = analog.finish().unwrap();
    let dir = unique_dir("iverilog-bidir", "bundle");
    write_bundle(
        &dir,
        &digital_trace,
        &analog_trace,
        summary,
        circuit.manifest.as_bytes(),
        BundleOptions::default(),
    )
    .unwrap();
    Run {
        output_names,
        input_names,
        outputs: logged.outputs,
        inputs: logged.inputs,
        bundle: [VCD_FILE, RAW_FILE, SUMMARY_FILE]
            .iter()
            .map(|file| fs::read(dir.join(file)).unwrap())
            .collect(),
    }
}

fn header(stop_ns: u64) -> String {
    format!(
        "timescale = \"1ns\"\nstop_time = {stop_ns}\n\n[[supply_domains]]\nname = \"core\"\n\
         nominal_voltage = 1.0\nvdd_net = \"vdd\"\nvss_net = \"vss\"\n\n"
    )
}

fn driver(table: &str, r_out: f64) -> String {
    format!(
        "[{table}]\nv_low = 0.0\nv_high = 1.0\nr_out_low = {r_out}\nr_out_high = {r_out}\n\
         r_off = 1.0e9\nc_load = 0.0\nt_rise = 0\nt_fall = 0\n"
    )
}

fn receiver(table: &str, v_il: f64, v_ih: f64, t_glitch_ps: u64, grace_ps: Option<u64>) -> String {
    // Receiver times are in units of the manifest's 1 ns timescale.
    let ns = |ps: u64| ps as f64 / 1000.0;
    let grace = grace_ps.map_or(String::new(), |g| format!("t_x_grace = {}\n", ns(g)));
    format!(
        "[{table}]\nv_il = {v_il}\nv_ih = {v_ih}\nt_glitch = {}\n{grace}",
        ns(t_glitch_ps)
    )
}

fn bidir(name: &str, mode: &str, r_out: f64, receive: (f64, f64, u64, Option<u64>)) -> String {
    let (v_il, v_ih, t_glitch, grace) = receive;
    format!(
        "[profiles.{name}]\nkind = \"bidir\"\nmode = \"{mode}\"\n\n{}\n{}\n",
        driver(&format!("profiles.{name}.driver"), r_out),
        receiver(
            &format!("profiles.{name}.receiver"),
            v_il,
            v_ih,
            t_glitch,
            grace
        ),
    )
}

/// The `l2e` profile `out` and the `e2l` profile `in`.
fn plain_profiles() -> String {
    format!(
        "{}kind = \"l2e\"\n\n{}kind = \"e2l\"\n\n",
        driver("profiles.out", 100.0),
        receiver("profiles.in", 0.5, 0.5, 0, None),
    )
}

fn binding(port: &str, direction: &str, profile: &str, node: &str) -> String {
    format!(
        "[[bindings]]\ndigital_port = \"dut.{port}\"\ndirection = \"{direction}\"\n\
         profile = \"{profile}\"\nanalog_node = \"{node}\"\nsupply_domain = \"core\"\n\n"
    )
}

fn vector_binding(
    port: &str,
    bits: &str,
    direction: &str,
    profile: &str,
    nodes: [&str; 4],
) -> String {
    format!(
        "[[bindings]]\ndigital_port = \"dut.{port}\"\nbits = \"{bits}\"\n\
         direction = \"{direction}\"\nprofile = \"{profile}\"\nanalog_nodes = {nodes:?}\n\
         supply_domain = \"core\"\n\n"
    )
}

const OPEN_DRAIN: &str = "`timescale 1ns/1ps
module od(inout sda, input busy, output reg done);
    reg low = 1'b0;
    assign sda = low ? 1'b0 : 1'bz;
    initial begin
        done = 1'b0;
        #2 low = 1'b1;
        #2 low = 1'b0;
        wait (sda === 1'b1);
        done = 1'b1;
    end
endmodule
";

/// The open-drain bus with its pull-up resistance.
fn open_drain(r_pull: f64) -> Circuit<'static> {
    let profiles = bidir("pin", "open_drain", 100.0, (0.3, 0.7, 0, None)) + &plain_profiles();
    let bindings = binding("sda", "bidir", "pin", "sda")
        + &binding("busy", "e2l", "in", "ctl")
        + &binding("done", "l2e", "out", "done");
    Circuit {
        name: "od",
        design: OPEN_DRAIN,
        ports: vec![
            port("dut.sda", PortDirection::Inout, 1),
            port("dut.busy", PortDirection::Input, 1),
            port("dut.done", PortDirection::Output, 1),
        ],
        manifest: header(12) + &profiles + &bindings,
        netlist: format!(
            "Open-drain bus and analog partner\n\
             Vdd vdd 0 1\n\
             Rp vdd sda {r_pull}\n\
             C1 sda 0 1p\n\
             Vc ctl 0 PWL(0 0 3n 0 3.001n 1 8n 1 8.001n 0)\n\
             Bp sda 0 I=v(sda)*v(ctl)*0.01\n\
             Rd done 0 1meg"
        ),
        nodes: vec!["sda", "ctl", "done"],
        stop_fs: 12 * NS,
    }
}

/// The closed-form time the released bus reaches `v_ih`, in femtoseconds.
fn open_drain_rise_fs() -> u64 {
    let v0 = 100.0 / 1100.0;
    8 * NS + PS / 2 + (1.0e6 * ((1.0_f64 - v0) / 0.3).ln()).round() as u64
}

#[test]
fn an_open_drain_bus_is_stretched_by_the_analog_partner_until_the_rc_rise() {
    if !tools() {
        return;
    }
    let run = simulate(&open_drain(1000.0));
    // The design's own drive, whatever the bus shows.
    run.check("dut.sda.drv", &[(0, Z), (2 * NS, Zero), (4 * NS, Z)]);
    // Low from the design's pull, held by the partner past the release, and
    // high only after the RC rise.
    let fall = (90.909e-3 * ((1.0 - 100.0 / 1100.0) / (0.3 - 100.0 / 1100.0_f64)).ln() * 1.0e6)
        .round() as u64;
    let rise = open_drain_rise_fs();
    run.check(
        "dut.sda.obs",
        &[(0, One), (2 * NS + fall, Zero), (rise, One)],
    );
    // The design's own receiver sees the rise at the same tick.
    run.check("dut.done", &[(0, Zero), (rise, One)]);

    let again = simulate(&open_drain(1000.0));
    assert!(run.bundle == again.bundle, "the trace bundle is not stable");
    let vcd = String::from_utf8_lossy(&run.bundle[0]).into_owned();
    for name in ["dut.sda.drv", "dut.sda.obs"] {
        let leaf = name.rsplit('.').next().unwrap();
        assert!(vcd.contains(leaf), "{name} is not traced:\n{vcd}");
    }

    // Negative control: a pull-up half as strong again rises too slowly.
    let slow = simulate(&open_drain(1500.0));
    let why = slow
        .compare("dut.done", &[(0, Zero), (rise, One)])
        .expect_err("a mutated pull-up RC must fail the comparison");
    assert!(why.starts_with("dut.done"), "{why}");
}

const TRI_STATE: &str = "`timescale 1ns/1ps
module ts(inout [3:0] a, inout [0:3] b, inout c, input mon,
          output [3:0] ra, output [0:3] rb, output rc, output rm);
    reg oe = 1'b0;
    assign a = oe ? 4'b0011 : 4'bzzzz;
    assign b = oe ? 4'b0011 : 4'bzzzz;
    assign c = oe ? 1'b1 : 1'bz;
    assign ra = a;
    assign rb = b;
    assign rc = c;
    assign rm = mon;
    initial begin
        #4 oe = 1'b1;
        #4 oe = 1'b0;
    end
endmodule
";

const A_NODES: [&str; 4] = ["a3", "a2", "a1", "a0"];
const B_NODES: [&str; 4] = ["b0", "b1", "b2", "b3"];
const RA_NODES: [&str; 4] = ["ra3", "ra2", "ra1", "ra0"];
const RB_NODES: [&str; 4] = ["rb0", "rb1", "rb2", "rb3"];

/// The two tri-state buses and the scalar pin, with the low threshold of the
/// buses' receivers.
fn tri_state(v_il: f64) -> Circuit<'static> {
    let profiles = bidir("bus", "tri_state", 100.0, (v_il, 0.7, 200, Some(500)))
        + &bidir("pin", "tri_state", 1000.0, (0.3, 0.7, 200, Some(500)))
        + &plain_profiles();
    let bindings = vector_binding("a", "3:0", "bidir", "bus", A_NODES)
        + &vector_binding("b", "0:3", "bidir", "bus", B_NODES)
        + &binding("c", "bidir", "pin", "c")
        + &binding("mon", "e2l", "in", "pc")
        + &vector_binding("ra", "3:0", "l2e", "out", RA_NODES)
        + &vector_binding("rb", "0:3", "l2e", "out", RB_NODES)
        + &binding("rc", "l2e", "out", "rc")
        + &binding("rm", "l2e", "out", "rm");
    let mut netlist = String::from(
        "Tri-state buses and analog partners\n\
         Vhi hi 0 1\n\
         Vpc pc 0 PWL(0 0 10n 0 10.001n 1 10.1n 1 10.101n 0 12n 0 12.001n 1)\n\
         Rc c pc 100\n\
         Cc c 0 100f\n\
         Rrc rc 0 1meg\n\
         Rrm rm 0 1meg\n",
    );
    // By position from the most significant bit, the partners hold 0101.
    for nodes in [A_NODES, B_NODES] {
        for (node, held) in nodes.iter().zip(["0", "hi", "0", "hi"]) {
            netlist.push_str(&format!("R{node} {node} {held} 100\nC{node} {node} 0 1p\n"));
        }
    }
    for node in RA_NODES.iter().chain(&RB_NODES) {
        netlist.push_str(&format!("R{node} {node} 0 1meg\n"));
    }
    let mut nodes = vec!["c", "pc", "rc", "rm"];
    for group in [A_NODES, B_NODES, RA_NODES, RB_NODES] {
        nodes.extend(group);
    }
    let mut ports = vec![
        port("dut.c", PortDirection::Inout, 1),
        port("dut.mon", PortDirection::Input, 1),
        port("dut.rc", PortDirection::Output, 1),
        port("dut.rm", PortDirection::Output, 1),
    ];
    for (name, direction) in [
        ("dut.a", PortDirection::Inout),
        ("dut.b", PortDirection::Inout),
        ("dut.ra", PortDirection::Output),
        ("dut.rb", PortDirection::Output),
    ] {
        ports.push(port(name, direction, 4));
    }
    Circuit {
        name: "ts",
        design: TRI_STATE,
        ports,
        manifest: header(14) + &profiles + &bindings,
        netlist,
        nodes,
        stop_fs: 14 * NS,
    }
}

#[test]
fn tri_state_buses_turn_around_contend_and_recover() {
    if !tools() {
        return;
    }
    let run = simulate(&tri_state(0.3));
    let ln = |ratio: f64, tau_ps: f64| (tau_ps * ratio.ln() * PS as f64).round() as u64;
    let contended = 4 * NS + ln(0.5 / 0.2, 50.0) + 500 * PS;
    let recovered = 8 * NS + ln(0.5 / 0.3, 100.0) + 200 * PS;

    // Position from the most significant bit: what the partner holds and
    // what the design drives.
    let bits = [(Zero, Zero), (One, Zero), (Zero, One), (One, One)];
    for (position, (held, driven)) in bits.into_iter().enumerate() {
        for (name, index) in [("a", 3 - position), ("b", position)] {
            let level = format!("dut.{name}[{index}]");
            run.check(
                &format!("{level}.drv"),
                &[(0, Z), (4 * NS, driven), (8 * NS, Z)],
            );
            let seen = if held == driven {
                vec![(0, held)]
            } else {
                vec![(0, held), (contended, X), (recovered, held)]
            };
            run.check(&format!("{level}.obs"), &seen);
            // The design's own receivers read the observed level.
            run.check(&format!("dut.r{name}[{index}]"), &seen);
        }
    }

    // The scalar pin: the design drives One against an observed Zero and
    // stays One; released, `t_glitch` swallows the pulse and delays the step.
    run.check("dut.c.drv", &[(0, Z), (4 * NS, One), (8 * NS, Z)]);
    let step = 12 * NS + PS / 2 + ln(1.0 / 0.3, 10.0) + 200 * PS;
    run.check("dut.c.obs", &[(0, Zero), (step, One)]);
    run.check("dut.rc", &[(0, Zero), (step, One)]);
    // The pulse did reach the pin's source.
    let pulses = run.changes("dut.mon");
    assert_eq!(pulses.len(), 4, "{pulses:?}");

    let again = simulate(&tri_state(0.3));
    assert!(run.bundle == again.bundle, "the trace bundle is not stable");

    // Negative control: a low threshold above the contention voltage reads
    // the contended bits as Zero instead of `x`.
    let mutated = simulate(&tri_state(0.55));
    let why = mutated
        .compare(
            "dut.a[2].obs",
            &[(0, One), (contended, X), (recovered, One)],
        )
        .expect_err("a mutated contention threshold must fail the comparison");
    assert!(why.starts_with("dut.a[2].obs"), "{why}");
}

/// The binder's two tables for every bit of one `inout` port.
fn both(name: &str, bits: &[Option<u32>]) -> Vec<Signal> {
    bits.iter()
        .map(|&bit| Signal {
            port: name.to_owned(),
            bit,
            node: 0,
            reference: None,
            supply_domain: 0,
            name: String::new(),
        })
        .collect()
}

fn inout_engine(name: &str, body: &str, width: u32) -> Result<IcarusDigital, Error> {
    let range = if width > 1 {
        format!("[{}:0] ", width - 1)
    } else {
        String::new()
    };
    let bits: Vec<Option<u32>> = if width > 1 {
        (0..width).rev().map(Some).collect()
    } else {
        vec![None]
    };
    let text = format!(
        "`timescale 1ps/1ps\nmodule low_cell(inout p);\n    pullup(p);\nendmodule\n\
         module {name}(inout {range}io);\n{body}\nendmodule\n"
    );
    IcarusDigital::compile(
        &[source(name, &text)],
        name,
        &[port("io", PortDirection::Inout, width)],
        &both("io", &bits),
        &both("io", &bits),
        adapter(),
    )
}

/// The drive is `x` when the design drives `x`, and a change of it between
/// lattice ticks ends the run, though the observed level does not change.
#[test]
fn the_drive_of_an_observed_bit_is_read_and_held_to_the_grid() {
    if !tools() {
        return;
    }
    let mut engine = inout_engine(
        "drive",
        "    reg v = 1'bx;\n    reg oe = 1'b1;\n    assign io = oe ? v : 1'bz;\n    \
         initial begin\n        #1000 v = 1'b1;\n        #1500 oe = 1'b0;\n    end",
        1,
    )
    .unwrap();
    for (at, observed, drive) in [(0, Zero, X), (NS, Zero, One), (2 * NS, X, One)] {
        engine.drive_inputs(at, &[observed]);
        assert_eq!(engine.run_until(at, |_| {}), DigitalStatus::Running);
        assert!(engine.failure().is_none(), "{:?}", engine.failure());
        assert_eq!(engine.outputs(), [drive], "at {at} fs");
    }
    engine.run_until(3 * NS, |_| {});
    match engine.take_failure() {
        Some(Error::OffGrid {
            output,
            tick_fs,
            settled_fs,
            settling_fs,
        }) => {
            assert_eq!(output, "io");
            assert_eq!(tick_fs, 2500 * PS);
            assert_eq!(settled_fs, Some(2 * NS));
            assert_eq!(settling_fs, 3 * NS);
        }
        other => panic!("expected OffGrid, got {other:?}"),
    }
}

/// Drivers whose strengths the drive cannot carry are refused.
#[test]
fn drivers_that_cannot_be_told_apart_are_refused() {
    if !tools() {
        return;
    }
    let cases = [
        "    assign io = 1'bz;\n    pullup(io);",
        "    pulldown(io);",
        "    assign (weak1, weak0) io = 1'b1;",
        "    assign (strong1, highz0) io = 1'b1;",
        "    bufif1 (io, 1'b1, 1'b0);",
        "    tri1 t;\n    tran(io, t);",
        "    low_cell cell0(io);",
        "    reg p = 1'b0, q = 1'b1;\n    assign io = p;\n    assign io = q;",
    ];
    for body in cases {
        match inout_engine("refused", body, 1) {
            Err(Error::Unsupported(why)) => {
                assert!(why.contains("inout port `dut.io`"), "{why}")
            }
            other => panic!("{body}: {other:?}"),
        }
    }
    // One such driver on one bit of a vector is enough, though Icarus then
    // drops the strength from the vector's net.
    let vectors = [
        "    pullup(io[1]);",
        "    pulldown(io[0]);",
        "    assign (weak1, weak0) io[1] = 1'b1;",
        "    reg d = 1'b0;\n    assign (pull1, pull0) io[1] = ~d;",
        "    reg d = 1'b0;\n    assign (weak1, weak0) #5 io[0] = d;",
        "    bufif1 (weak1, weak0) (io[0], 1'b1, 1'b1);",
        "    assign io[0] = 1'b0;\n    pullup(io[1]);",
        "    assign (weak1, weak0) io = 2'b11;",
        "    low_cell cell1(io[1]);",
        "    wire w;\n    assign (weak1, weak0) w = 1'b1;\n    rnmos (io[0], w, 1'b1);",
        "    reg d = 1'b1;\n    rpmos (io[0], d, 1'b0);",
        "    reg d = 1'b1;\n    nmos (io[0], d, 1'b1);",
        "    reg d = 1'b1;\n    rcmos (io[1], d, 1'b1, 1'b0);",
    ];
    for body in vectors {
        let vector = inout_engine("vector", body, 2);
        assert!(
            matches!(vector, Err(Error::Unsupported(_))),
            "{body}: {vector:?}"
        );
    }
    // A vector wide enough that Icarus concatenates its bits in two levels.
    let bits: String = (1..8)
        .map(|bit| format!("\n    assign io[{bit}] = d;"))
        .collect();
    let switch = format!("    reg d = 1'b0;\n    rnmos (io[0], d, 1'b1);{bits}");
    let wide = inout_engine("wide", &switch, 8);
    assert!(matches!(wide, Err(Error::Unsupported(_))), "{wide:?}");
    let plain = format!("    reg d = 1'b0;\n    assign io[0] = d;{bits}");
    inout_engine("wide", &plain, 8).unwrap_or_else(|error| panic!("{error}"));
    // Separate continuous assignments to separate bits are one driver each.
    // So are a delayed one, and one that copies a pulled net: an `assign`
    // drives at strong strength whatever its source's.
    let accepted = [
        "    assign io[0] = 1'bz;\n    assign io[1] = 1'b0;",
        "    reg d = 1'b0;\n    assign io[0] = d;\n    assign #5 io[1] = d ? 1'b0 : 1'bz;",
        "    tri1 t;\n    assign io[0] = t;",
        "    reg d = 1'b0;\n    and (io[0], d, d);\n    not (io[1], d);",
        // The harness's own names, used by the design.
        "    reg cosim_io0, cosim_in0;\n    assign io = cosim_io0 ? 2'b00 : 2'bzz;",
    ];
    for body in accepted {
        inout_engine("plain", body, 2).unwrap_or_else(|error| panic!("{body}: {error}"));
    }
}

/// The whole of a batch is in place before any design process it wakes runs:
/// a register clocked in the same batch samples the new level, and an initial
/// block sees the power-on level.
#[test]
fn a_batch_reaches_inout_ports_before_the_design_reads_them() {
    if !tools() {
        return;
    }
    let path = source(
        "batch",
        "`timescale 1ps/1ps\nmodule batch(input clk, inout io, output reg sampled, \
         output reg startup);\n    always @(posedge clk) sampled <= io;\n    \
         initial startup = io;\nendmodule\n",
    );
    let signal = |name: &str| both(name, &[None]).remove(0);
    let mut engine = IcarusDigital::compile(
        &[path],
        "batch",
        &[
            port("clk", PortDirection::Input, 1),
            port("io", PortDirection::Inout, 1),
            port("sampled", PortDirection::Output, 1),
            port("startup", PortDirection::Output, 1),
        ],
        &[signal("io"), signal("sampled"), signal("startup")],
        &[signal("clk"), signal("io")],
        adapter(),
    )
    .unwrap();
    engine.drive_inputs(0, &[Zero, Zero]);
    engine.run_until(0, |_| {});
    assert_eq!(engine.outputs(), [Z, X, Zero]);
    engine.drive_inputs(NS, &[One, One]);
    engine.run_until(NS, |_| {});
    assert!(engine.failure().is_none(), "{:?}", engine.failure());
    assert_eq!(engine.outputs(), [Z, One, Zero]);
}

/// A drive that changes and changes back within one time step between
/// landings ends the run.
#[test]
fn a_drive_pulse_within_one_time_step_is_off_the_grid() {
    if !tools() {
        return;
    }
    let mut engine = inout_engine(
        "pulse",
        "    reg oe = 1'b0;\n    assign io = oe ? 1'b0 : 1'bz;\n    \
         initial begin\n        #500 oe = 1'b1;\n        #0 oe = 1'b0;\n    end",
        1,
    )
    .unwrap();
    engine.drive_inputs(0, &[One]);
    engine.run_until(0, |_| {});
    engine.run_until(NS, |_| {});
    match engine.take_failure() {
        Some(Error::OffGrid {
            output, tick_fs, ..
        }) => {
            assert_eq!((output.as_str(), tick_fs), ("io", 500 * PS));
        }
        other => panic!("expected OffGrid, got {other:?}"),
    }
}

/// Vectors driven bit by bit, partly or not at all, run with each drive read
/// from its own source, and a bit no table binds reads as the design drives
/// it.
#[test]
fn partly_driven_and_partly_bound_vectors_keep_drive_and_level_apart() {
    if !tools() {
        return;
    }
    for width in [2u32, 9] {
        let top = width - 1;
        let path = source(
            "part",
            &format!(
                "`timescale 1ps/1ps\nmodule part(inout [{width}:1] one, inout [1:{width}] two, \
                 output [{top}:0] seen, output other);\n    reg d = 1'b0;\n    \
                 assign one[1] = d;\n    assign two[1] = d;\n    assign two[2] = ~d;\n    \
                 assign seen = {{one[1], two[1]}};\n    assign other = two[2];\nendmodule\n"
            ),
        );
        // Only `one[1]` and `two[1]` are bound, of the `inout` ports.
        let bit = |name: &str, bit: u32| both(name, &[Some(bit)]).remove(0);
        let inouts = [bit("one", 1), bit("two", 1)];
        let mut outputs = inouts.to_vec();
        outputs.extend([bit("seen", 1), bit("seen", 0)]);
        outputs.push(both("other", &[None]).remove(0));
        let mut engine = IcarusDigital::compile(
            &[path],
            "part",
            &[
                port("one", PortDirection::Inout, width),
                port("two", PortDirection::Inout, width),
                port("seen", PortDirection::Output, width),
                port("other", PortDirection::Output, 1),
            ],
            &outputs,
            &inouts,
            adapter(),
        )
        .unwrap();
        for (at, levels) in [(0, [One, X]), (NS, [Zero, One])] {
            engine.drive_inputs(at, &levels);
            engine.run_until(at, |_| {});
            assert!(engine.failure().is_none(), "{:?}", engine.failure());
            let found = engine.outputs();
            assert_eq!(found[..2], [Zero, Zero], "drive, width {width}");
            // `two[2]` is unbound, so the design reads its own drive.
            assert_eq!(found.last(), Some(&One), "width {width}");
            assert_eq!(found[2..4], levels, "level, width {width}");
        }
    }
}
