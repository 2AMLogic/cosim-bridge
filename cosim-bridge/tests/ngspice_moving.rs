//! Reference nodes and supply-relative thresholds behind
//! [`NgspiceEngine::from_manifest`], live against `ngspice`.
//!
//! The expected ticks are computed directly from the written waveforms.
//! Linear interpolation dates a crossing on a ramp to within the child's
//! time rounding ([`RAMP_TOLERANCE_FS`]). The RC supply is compared with
//! its closed form within [`RC_TOLERANCE_FS`].

#[path = "common/oracle.rs"]
#[allow(dead_code)]
mod oracle;

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{Error, NgspiceEngine, Options};
use cosim_bridge::scheduler::AnalogEngine;
use oracle::required_ngspice;
use std::time::Duration;

const NS: u64 = 1_000_000;
const STOP_FS: u64 = 10 * NS;
const MAX_STEP_FS: u64 = 5_000;
const TIMEOUT: Duration = Duration::from_secs(60);
const RAMP_TOLERANCE_FS: u64 = 1;
/// The interpolation error, `h^2 / (8 tau)` at a 5 ps step and a 5 ns time
/// constant, is under 1 fs; the rest is the solver's own error.
const RC_TOLERANCE_FS: u64 = 500;

fn pinned_ngspice() -> bool {
    required_ngspice(
        Some("ngspice-47"),
        TIMEOUT,
        "the moving-threshold cases cannot run",
    )
    .is_some()
}

/// One receiver: its thresholds as TOML values, its timer lines, its node
/// and its reference node.
struct Receiver {
    v_il: &'static str,
    v_ih: &'static str,
    timers: &'static str,
    node: &'static str,
    reference: Option<&'static str>,
}

const HALF: Receiver = Receiver {
    v_il: "{ supply_relative = 0.5 }",
    v_ih: "{ supply_relative = 0.5 }",
    timers: "t_glitch = 0",
    node: "in",
    reference: None,
};

const DIFFERENCE: Receiver = Receiver {
    v_il: "0.5",
    v_ih: "0.5",
    timers: "t_glitch = 0",
    node: "in",
    reference: Some("ref"),
};

/// The engine over `netlist` with one input port per receiver.
fn engine(
    netlist: &str,
    receivers: &[Receiver],
    nodes: &[&str],
    rails: (&str, &str),
) -> Result<NgspiceEngine, Error> {
    let mut text = format!(
        "timescale = \"1fs\"\nstop_time = {STOP_FS}\n\n[[supply_domains]]\nname = \"core\"\n\
         nominal_voltage = 1.0\nvdd_net = \"{}\"\nvss_net = \"{}\"\n\n",
        rails.0, rails.1
    );
    let mut ports = Vec::new();
    for (index, receiver) in receivers.iter().enumerate() {
        let reference = receiver
            .reference
            .map_or_else(String::new, |node| format!("reference_node = \"{node}\"\n"));
        text.push_str(&format!(
            "[profiles.p{index}]\nkind = \"e2l\"\nv_il = {}\nv_ih = {}\n{}\n\n\
             [[bindings]]\ndigital_port = \"q{index}\"\ndirection = \"e2l\"\n\
             profile = \"p{index}\"\nanalog_node = \"{}\"\n{reference}supply_domain = \"core\"\n\n",
            receiver.v_il, receiver.v_ih, receiver.timers, receiver.node
        ));
        ports.push(Port {
            name: format!("q{index}"),
            direction: PortDirection::Input,
            width: 1,
        });
    }
    let manifest = Manifest::from_toml(&text, Limits::default()).expect("the manifest");
    let boundary = Boundary::bind(&manifest, &ports, nodes, Limits::default())
        .unwrap_or_else(|report| panic!("the manifest should bind: {:?}", report.diagnostics));
    NgspiceEngine::from_manifest(
        "ngspice",
        netlist,
        &manifest,
        boundary,
        nodes,
        Options {
            max_step_fs: MAX_STEP_FS,
            stop_fs: STOP_FS,
            timeout: TIMEOUT,
        },
    )
}

/// Each change of the levels shown, with its tick, from the initial levels
/// to the end of the run.
fn changes(engine: &mut NgspiceEngine) -> (Vec<Logic>, Vec<(u64, Vec<Logic>)>) {
    engine.try_initialize(&[]).expect("initialisation");
    let initial = engine.comparator_levels();
    let mut shown = initial.clone();
    let mut changes = Vec::new();
    while engine.now_fs() < STOP_FS {
        let step = engine
            .try_advance(engine.now_fs(), STOP_FS)
            .expect("advance");
        let levels = engine.comparator_levels();
        if levels != shown {
            changes.push((step.reached_fs, levels.clone()));
            shown = levels;
        }
    }
    assert_eq!(engine.statistics().replay_mismatches, 0);
    (initial, changes)
}

fn assert_ticks(found: &[(u64, Vec<Logic>)], expected: &[(u64, &[Logic])], tolerance_fs: u64) {
    assert_eq!(found.len(), expected.len(), "{found:?}");
    for ((tick, levels), (at, wanted)) in found.iter().zip(expected) {
        assert!(tick.abs_diff(*at) <= tolerance_fs, "{found:?}");
        assert_eq!(levels, wanted, "{found:?}");
    }
}

/// The run of `receivers` on `netlist`: its initial levels, its changes, and
/// that each change was reached by a replay.
fn check(
    netlist: &str,
    receivers: &[Receiver],
    nodes: &[&str],
    initial: &[Logic],
    expected: &[(u64, &[Logic])],
    tolerance_fs: u64,
) {
    let mut engine = engine(netlist, receivers, nodes, ("vdd", "vss")).expect("engine");
    let (first, found) = changes(&mut engine);
    assert_eq!(first, initial);
    assert_ticks(&found, expected, tolerance_fs);
    assert!(engine.statistics().replays > 0);
}

use Logic::{One as H, Zero as L, X};

#[test]
fn a_ramping_supply_carries_a_steady_input_across_its_threshold() {
    if !pinned_ngspice() {
        return;
    }
    // v_dd = 1 + 2 t / 10 ns, so half of it reaches 0.81234567 V at
    // 3123456.7 fs. Neither rail is in the node list.
    check(
        "Supply ramp\nVd vdd 0 PWL(0 1 10n 3)\nVs vss 0 0\nVi in 0 0.81234567",
        &[HALF],
        &["in"],
        &[H],
        &[(3_123_457, &[L])],
        RAMP_TOLERANCE_FS,
    );
}

#[test]
fn a_moving_threshold_crosses_twice_between_source_corners() {
    if !pinned_ngspice() {
        return;
    }
    // Half the supply passes the steady 1 V input in both directions before
    // the fixed receiver's ramp begins. Each crossing is halfway up or down
    // a 1000 fs ramp, a quarter of a femtosecond past a whole tick.
    let netlist =
        "Two ramps\nVd vdd 0 PWL(0 1 230000.25f 1 231000.25f 3 260000.25f 3 261000.25f 1)\n\
                   Vs vss 0 0\nVi in 0 1\nVf fixed 0 PWL(0 0 310000.25f 0 311000.25f 1)";
    let fixed = Receiver {
        node: "fixed",
        reference: None,
        ..DIFFERENCE
    };
    let mut engine =
        engine(netlist, &[HALF, fixed], &["in", "fixed"], ("vdd", "vss")).expect("engine");
    engine.try_initialize(&[]).unwrap();
    assert_eq!(engine.comparator_levels(), [H, L]);
    // Each advance proposes the whole remaining interval. Only crossings
    // and the final horizon may appear as landings.
    for (tick, levels) in [
        (230_501, [L, L]),
        (260_501, [H, L]),
        (310_501, [H, H]),
        (NS, [H, H]),
    ] {
        let step = engine.try_advance(engine.now_fs(), NS).expect("advance");
        assert!(
            step.reached_fs.abs_diff(tick) <= RAMP_TOLERANCE_FS,
            "{step:?}"
        );
        assert_eq!(engine.comparator_levels(), levels);
    }
    assert_eq!(engine.now_fs(), NS);
    assert!(engine.statistics().replays > 0);
    assert_eq!(engine.statistics().replay_mismatches, 0);
}

#[test]
fn a_moving_low_rail_and_a_mixed_pair_follow_the_solution() {
    if !pinned_ngspice() {
        return;
    }
    // v_ss = t / 10 ns under a fixed v_dd of 2 V: v_ss + 0.5 (2 - v_ss)
    // reaches 1.31234567 V at 6246913.4 fs. The mixed receiver keeps v_il at
    // 0.2 V while v_ih = v_ss + 0.75 (2 - v_ss) = 1.5 + t / 40 ns falls
    // behind 1.6 - t / 10 ns at 0.1 V / 0.125 V per ns = 800000 fs, leaving
    // the high region, and v_il is reached at 1.4 V / 0.1 V per ns, past the
    // end.
    check(
        "Low rail ramp\nVd vdd 0 2\nVs vss 0 PWL(0 0 10n 1)\nVa a 0 1.31234567\n\
         Vb b 0 PWL(0 1.60000001 10n 0.60000001)",
        &[
            Receiver { node: "a", ..HALF },
            Receiver {
                v_il: "0.2",
                v_ih: "{ supply_relative = 0.75 }",
                node: "b",
                ..HALF
            },
        ],
        &["a", "b"],
        &[H, H],
        &[(6_246_914, &[L, H])],
        RAMP_TOLERANCE_FS,
    );
}

#[test]
fn a_moving_ground_crosses_a_difference_even_at_node_zero() {
    if !pinned_ngspice() {
        return;
    }
    // v(ref) = -t / 10 ns: in - ref = 0.18765433 V + t / 10 ns reaches 0.5 V
    // at 3123456.7 fs, and 0 - ref reaches it at 5 ns, which rounds to the
    // first tick strictly after.
    check(
        "Moving ground\nVr ref 0 PWL(0 0 10n -1.00000001)\nVi in 0 0.18765433",
        &[
            DIFFERENCE,
            Receiver {
                node: "0",
                ..DIFFERENCE
            },
        ],
        &["in", "ref", "0"],
        &[L, L],
        &[(3_123_457, &[H, L]), (5_000_000, &[H, H])],
        RAMP_TOLERANCE_FS,
    );
}

#[test]
fn a_reference_node_and_moving_rails_combine_with_ground_as_gnd() {
    if !pinned_ngspice() {
        return;
    }
    // in - ref = 1 - t / 10 ns against 0.5 (1 + t / 10 ns) over a low rail
    // at ground: equal at t = 10 ns / 3.
    let mut engine = engine(
        "Both\nVd vdd 0 PWL(0 1 10n 2)\nVr ref 0 PWL(0 0 10n 1)\nVi in 0 1",
        &[Receiver {
            reference: Some("ref"),
            ..HALF
        }],
        &["in", "ref"],
        ("vdd", "gnd"),
    )
    .expect("engine");
    let (initial, found) = changes(&mut engine);
    assert_eq!(initial, [H]);
    assert_ticks(&found, &[(3_333_334, &[L])], RAMP_TOLERANCE_FS);
}

#[test]
fn an_rc_supply_crosses_where_its_closed_form_does() {
    if !pinned_ngspice() {
        return;
    }
    // v_dd = 3 - 2 exp(-t / 5 ns); half of it is 0.8 V at 5 ns ln(10 / 7).
    let at_fs = (5.0 * NS as f64 * (10.0_f64 / 7.0).ln()).ceil() as u64;
    check(
        "RC supply\nVt top 0 3\nR1 top vdd 5k\nC1 vdd 0 1p\n.ic v(vdd)=1\n\
         Vs vss 0 0\nVi in 0 0.8",
        &[HALF],
        &["in"],
        &[H],
        &[(at_fs, &[L])],
        RC_TOLERANCE_FS,
    );
}

#[test]
fn receiver_timers_run_on_moving_thresholds_and_differences() {
    if !pinned_ngspice() {
        return;
    }
    // The supply case's crossing, filtered by 100 ps and delayed by 250 ps;
    // the difference of the ground case, leaving its band from 0.4 V to
    // 0.6 V: entered at 2123456.7 fs, unknown 500 ps later, and high from
    // 4123456.7 fs.
    let grace = Receiver {
        v_il: "0.4",
        v_ih: "0.6",
        timers: "t_glitch = 0\nt_x_grace = 500000",
        node: "sig",
        reference: Some("ref"),
    };
    let filtered = Receiver {
        timers: "t_glitch = 100000\ndelay = 250000",
        ..HALF
    };
    check(
        "Timers\nVd vdd 0 PWL(0 1 10n 3)\nVs vss 0 0\nVi in 0 0.81234567\n\
         Vr ref 0 PWL(0 0 10n -1.00000001)\nVg sig 0 0.18765433",
        &[filtered, grace],
        &["in", "sig", "ref"],
        &[H, L],
        &[
            (2_623_457, &[H, X]),
            (3_123_457 + 350_000, &[L, X]),
            (4_123_457, &[L, H]),
        ],
        RAMP_TOLERANCE_FS,
    );
}

#[test]
fn rails_the_circuit_does_not_have_are_an_unknown_node() {
    if !pinned_ngspice() {
        return;
    }
    let mut engine = engine(
        "No rail\nVs vss 0 0\nVi in 0 0.5\nR1 in 0 1k",
        &[HALF],
        &["in"],
        ("vdd", "vss"),
    )
    .expect("engine");
    let error = engine.try_initialize(&[]).unwrap_err();
    assert!(
        matches!(&error, Error::UnknownNode { node, .. } if node == "vdd"),
        "{error}"
    );
}

/// The error of `netlist` at its initialisation or on the way to the end,
/// with the tick the engine had committed by then.
fn failure(netlist: &str, receiver: Receiver) -> (u64, Error) {
    let mut engine = engine(netlist, &[receiver], &["in"], ("vdd", "vss")).expect("engine");
    if let Err(error) = engine.try_initialize(&[]) {
        return (0, error);
    }
    loop {
        assert!(engine.now_fs() < STOP_FS, "no error");
        if let Err(error) = engine.try_advance(engine.now_fs(), STOP_FS) {
            return (engine.now_fs(), error);
        }
    }
}

#[test]
fn rails_and_thresholds_that_become_invalid_are_errors() {
    if !pinned_ngspice() {
        return;
    }
    // The rails meet at 5 ns, after the input has crossed half the supply.
    let (committed_fs, error) = failure(
        "Collapse\nVd vdd 0 PWL(0 1 10n -1.00000001)\nVs vss 0 0\nVi in 0 0.31234567",
        HALF,
    );
    assert!(committed_fs > 0);
    assert!(
        matches!(&error, Error::InvalidRails { binding: 0, port, at_fs, .. }
            if port == "q0" && (5 * NS..=5 * NS + MAX_STEP_FS).contains(at_fs)),
        "{error}"
    );
    // v_ih = 0.75 v_dd falls below the fixed v_il = 0.6 V at v_dd = 0.8 V,
    // 2 ns, with the input above both until then.
    let mixed = Receiver {
        v_il: "0.6",
        v_ih: "{ supply_relative = 0.75 }",
        ..HALF
    };
    let (_, error) = failure(
        "Inversion\nVd vdd 0 PWL(0 1.00000001 10n 0.00000001)\nVs vss 0 0\nVi in 0 0.9",
        mixed,
    );
    assert!(
        matches!(&error, Error::InvalidThresholds { at_fs, .. }
            if (2 * NS..=2 * NS + MAX_STEP_FS).contains(at_fs)),
        "{error}"
    );
    // Both at the operating point.
    let (_, error) = failure("Dead\nVd vdd 0 0\nVs vss 0 0\nVi in 0 0.3", HALF);
    assert!(
        matches!(error, Error::InvalidRails { at_fs: 0, .. }),
        "{error}"
    );
}

/// A 0 to 1 V driver behind 1 kOhm drives the reference through a 1 kOhm
/// load to ground. The input rises linearly from 0 to 1 V over 10 ns.
fn driven_reference(rise_fs: u64) -> NgspiceEngine {
    let text = format!(
        "timescale = \"1fs\"\nstop_time = 10000000\n\n\
        [[supply_domains]]\nname = \"core\"\nnominal_voltage = 1.0\nvdd_net = \"vdd\"\n\
        vss_net = \"0\"\n\n\
        [profiles.push]\nkind = \"l2e\"\nv_low = 0.0\nv_high = 1.0\nr_out_low = 1000.0\n\
        r_out_high = 1000.0\nr_off = 1.0e9\nc_load = 0.0\nt_rise = {rise_fs}\nt_fall = 0\n\
        x_policy = \"mid_rail\"\n\n\
        [profiles.cmp]\nkind = \"e2l\"\nv_il = 0.21234567\nv_ih = 0.21234567\nt_glitch = 0\n\n\
        [[bindings]]\ndigital_port = \"d\"\ndirection = \"l2e\"\nprofile = \"push\"\n\
        analog_node = \"ref\"\nsupply_domain = \"core\"\n\n\
        [[bindings]]\ndigital_port = \"q\"\ndirection = \"e2l\"\nprofile = \"cmp\"\n\
        analog_node = \"in\"\nreference_node = \"ref\"\nsupply_domain = \"core\"\n"
    );
    let manifest = Manifest::from_toml(&text, Limits::default()).expect("the manifest");
    let port = |name: &str, direction| Port {
        name: name.to_owned(),
        direction,
        width: 1,
    };
    let ports = [
        port("d", PortDirection::Output),
        port("q", PortDirection::Input),
    ];
    let nodes = ["in", "ref"];
    let boundary =
        Boundary::bind(&manifest, &ports, &nodes, Limits::default()).expect("the binding");
    NgspiceEngine::from_manifest(
        "ngspice",
        "Driven reference\nVi in 0 PWL(0 0 10n 1)\nRload ref 0 1k",
        &manifest,
        boundary,
        &nodes,
        Options {
            max_step_fs: MAX_STEP_FS,
            stop_fs: STOP_FS,
            timeout: TIMEOUT,
        },
    )
    .expect("engine")
}

#[test]
fn a_replay_re_enacts_a_driver_that_moves_the_reference() {
    if !pinned_ngspice() {
        return;
    }
    // At 1 ns the reference either steps to 0.5 V or starts an 8 ns ramp
    // there. With t in ns, the crossing during the ramp solves
    // t / 10 - (t - 1) / 16 = 0.21234567. After a step it solves
    // t / 10 - 0.5 = 0.21234567.
    for (rise_fs, crossing_fs) in [(0, 7_123_457), (8 * NS, 3_995_885)] {
        let mut engine = driven_reference(rise_fs);
        engine.try_initialize(&[L]).unwrap();
        assert_eq!(engine.comparator_levels(), [L]);
        assert_eq!(engine.try_advance(0, NS).unwrap().reached_fs, NS);
        engine.try_apply_outputs(NS, &[H]).unwrap();
        let step = engine.try_advance(NS, STOP_FS).unwrap();
        assert!(
            step.reached_fs.abs_diff(crossing_fs) <= RAMP_TOLERANCE_FS,
            "{step:?} at rise time {rise_fs} fs"
        );
        assert_eq!(engine.comparator_levels(), [H]);
        assert!(engine.statistics().replays > 0);
        assert_eq!(engine.statistics().replay_mismatches, 0);
        if rise_fs > 0 {
            assert_eq!(engine.next_wakeup_fs(), Some(NS + rise_fs));
            let end = engine.try_advance(step.reached_fs, STOP_FS).unwrap();
            assert_eq!(end.reached_fs, NS + rise_fs);
        }
    }
}
