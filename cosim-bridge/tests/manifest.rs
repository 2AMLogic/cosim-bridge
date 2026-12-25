//! Partition-boundary manifest fixtures, one per acceptance criterion of the
//! parser and electrical-rule validator.

use cosim_bridge::connect::bidir::{Bidir, Mode};
use cosim_bridge::connect::e2l::{E2lReceiver, Threshold};
use cosim_bridge::connect::l2e::{L2eDriver, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{self, Code, Direction, Limits, Manifest, Profile, Report};
use cosim_bridge::scheduler::Options;
use serde_json::{json, Value};

const SINGLE_DOMAIN_TOML: &str = r#"
timescale = "1ps"
stop_time = 1000

[[supply_domains]]
name = "core"
nominal_voltage = 1.2
vdd_net = "VDD"
vss_net = "VSS"

[profiles.clk]
kind = "l2e"
v_low = 0.0
v_high = 1.2
r_out_low = 50.0
r_out_high = 40.0
r_off = 1.0e9
c_load = 1.0e-12
t_rise = 20
t_fall = 15
x_policy = "hold_previous"

[profiles.rx]
kind = "e2l"
v_il = 0.4
v_ih = { supply_relative = 0.7 }
t_glitch = 5
t_x_grace = 200

[profiles.pin]
kind = "bidir"
mode = "open_drain"

[profiles.pin.driver]
v_low = 0.0
v_high = 1.2
r_out_low = 60.0
r_out_high = 60.0
r_off = 1.0e9
c_load = 2.0e-12
t_rise = 30
t_fall = 25

[profiles.pin.receiver]
v_il = { supply_relative = 0.3 }
v_ih = { supply_relative = 0.7 }
t_glitch = 0

[[bindings]]
digital_port = "dut.u_pll.clk_out"
direction = "l2e"
profile = "clk"
analog_node = "clk_core"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_adc.sample"
direction = "e2l"
profile = "rx"
analog_node = "vin"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_io.pad0"
direction = "bidir"
profile = "pin"
analog_node = "pad0"
supply_domain = "core"
"#;

const SINGLE_DOMAIN_JSON: &str = r#"{
  "timescale": "1ps",
  "stop_time": 1000,
  "supply_domains": [
    {
      "name": "core",
      "nominal_voltage": 1.2,
      "vdd_net": "VDD",
      "vss_net": "VSS"
    }
  ],
  "profiles": {
    "clk": {
      "kind": "l2e",
      "v_low": 0.0,
      "v_high": 1.2,
      "r_out_low": 50.0,
      "r_out_high": 40.0,
      "r_off": 1.0e9,
      "c_load": 1.0e-12,
      "t_rise": 20,
      "t_fall": 15,
      "x_policy": "hold_previous"
    },
    "rx": {
      "kind": "e2l",
      "v_il": 0.4,
      "v_ih": { "supply_relative": 0.7 },
      "t_glitch": 5,
      "t_x_grace": 200
    },
    "pin": {
      "kind": "bidir",
      "mode": "open_drain",
      "driver": {
        "v_low": 0.0,
        "v_high": 1.2,
        "r_out_low": 60.0,
        "r_out_high": 60.0,
        "r_off": 1.0e9,
        "c_load": 2.0e-12,
        "t_rise": 30,
        "t_fall": 25
      },
      "receiver": {
        "v_il": { "supply_relative": 0.3 },
        "v_ih": { "supply_relative": 0.7 },
        "t_glitch": 0
      }
    }
  },
  "bindings": [
    {
      "digital_port": "dut.u_pll.clk_out",
      "direction": "l2e",
      "profile": "clk",
      "analog_node": "clk_core",
      "supply_domain": "core"
    },
    {
      "digital_port": "dut.u_adc.sample",
      "direction": "e2l",
      "profile": "rx",
      "analog_node": "vin",
      "supply_domain": "core"
    },
    {
      "digital_port": "dut.u_io.pad0",
      "direction": "bidir",
      "profile": "pin",
      "analog_node": "pad0",
      "supply_domain": "core"
    }
  ]
}"#;

const DUAL_SUPPLY_TOML: &str = r#"
timescale = "10ps"
stop_time = 2500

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

[profiles.lvcmos_core]
kind = "l2e"
v_low = 0.0
v_high = 1.2
r_out_low = 80.0
r_out_high = 80.0
r_off = 1.0e9
c_load = 5.0e-14
t_rise = 8
t_fall = 8

[profiles.lvcmos_io]
kind = "l2e"
v_low = 0.0
v_high = 3.3
r_out_low = 25.0
r_out_high = 25.0
r_off = 1.0e9
c_load = 3.0e-12
t_rise = 120
t_fall = 120

[profiles.cmpp_core]
kind = "e2l"
v_il = { supply_relative = 0.4 }
v_ih = { supply_relative = 0.6 }
t_glitch = 2

[profiles.pcm_io]
kind = "e2l"
v_il = { fixed = 1.0 }
v_ih = { fixed = 2.0 }
t_glitch = 10
t_x_grace = 500

[profiles.sda]
kind = "bidir"
mode = "open_drain"
[profiles.sda.driver]
v_low = 0.0
v_high = 3.3
r_out_low = 40.0
r_out_high = 40.0
r_off = 1.0e10
c_load = 1.0e-11
t_rise = 100
t_fall = 20
[profiles.sda.receiver]
v_il = { fixed = 0.8 }
v_ih = { supply_relative = 0.5 }
t_glitch = 15

[[bindings]]
digital_port = "dut.u_ser.clk"
direction = "l2e"
profile = "lvcmos_core"
analog_node = "clk_core"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_ser.data"
bits = "7:0"
direction = "l2e"
profile = "lvcmos_io"
analog_nodes = ["data[7]", "data[6]", "data[5]", "data[4]", "data[3]", "data[2]", "data[1]", "data[0]"]
supply_domain = "io"

[[bindings]]
digital_port = "dut.u_adc.comp"
direction = "e2l"
profile = "cmpp_core"
analog_node = "cmp"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_codec.pcm"
direction = "e2l"
profile = "pcm_io"
analog_node = "pcm_out"
supply_domain = "io"

[[bindings]]
digital_port = "dut.u_i2c.sda"
direction = "bidir"
profile = "sda"
analog_node = "sda"
supply_domain = "io"
"#;

fn parse_toml(text: &str) -> Result<Manifest, Report> {
    Manifest::from_toml(text, Limits::default())
}

fn parse_json(text: &str) -> Result<Manifest, Report> {
    Manifest::from_json(text, Limits::default())
}

fn accepted(text: &str) -> Manifest {
    parse_toml(text).expect("the manifest should be accepted")
}

fn rejected(text: &str) -> Report {
    parse_toml(text).expect_err("the manifest should be rejected")
}

fn rejected_after(edit: impl FnOnce(&mut Value)) -> Report {
    let mut value: Value = serde_json::from_str(SINGLE_DOMAIN_JSON).unwrap();
    edit(&mut value);
    parse_json(&value.to_string()).expect_err("the manifest should be rejected")
}

fn accepted_after(edit: impl FnOnce(&mut Value)) -> Manifest {
    let mut value: Value = serde_json::from_str(SINGLE_DOMAIN_JSON).unwrap();
    edit(&mut value);
    parse_json(&value.to_string()).expect("the manifest should be accepted")
}

fn codes(report: &Report) -> Vec<Code> {
    report.diagnostics.iter().map(|d| d.code).collect()
}

fn is_reported(report: &Report, code: Code, path: &str) -> bool {
    report
        .diagnostics
        .iter()
        .any(|d| d.code == code && d.path == path)
}

fn assert_profiles_construct(manifest: &Manifest) {
    for (name, profile) in &manifest.profiles {
        match profile {
            Profile::L2e(p) => {
                L2eDriver::new(p.parameters()).unwrap_or_else(|e| panic!("{name}: {e}"));
            }
            Profile::E2l(p) => {
                E2lReceiver::new(p.parameters()).unwrap_or_else(|e| panic!("{name}: {e}"));
            }
            Profile::Bidir(p) => {
                Bidir::new(p.mode, p.driver.parameters(), p.receiver.parameters())
                    .unwrap_or_else(|e| panic!("{name}: {e}"));
            }
        }
    }
}

#[test]
fn toml_and_json_forms_parse_to_equal_values() {
    let toml = parse_toml(SINGLE_DOMAIN_TOML).expect("TOML accepted");
    let json = parse_json(SINGLE_DOMAIN_JSON).expect("JSON accepted");
    assert_eq!(toml, json);
}

#[test]
fn a_valid_single_domain_manifest_is_accepted() {
    let manifest = accepted(SINGLE_DOMAIN_TOML);
    assert_eq!(
        (manifest.timescale_fs, manifest.stop_time_fs),
        (1_000, 1_000_000)
    );
    assert_eq!(manifest.supply_domains.len(), 1);
    assert_eq!(manifest.supply_domains[0].name, "core");
    assert_eq!(manifest.supply_domains[0].nominal_voltage, 1.2);
    assert_eq!(
        (
            manifest.supply_domains[0].vdd_net.clone(),
            manifest.supply_domains[0].vss_net.clone()
        ),
        ("VDD".to_string(), "VSS".to_string())
    );

    let Some(Profile::L2e(clk)) = manifest.profiles.get("clk") else {
        panic!("`clk` should be an `l2e` profile");
    };
    assert_eq!(clk.x_policy, XPolicy::HoldPrevious);
    assert_eq!((clk.t_rise_fs, clk.t_fall_fs), (20_000, 15_000));
    assert_eq!(clk.r_off, 1.0e9);

    let Some(Profile::E2l(rx)) = manifest.profiles.get("rx") else {
        panic!("`rx` should be an `e2l` profile");
    };
    assert_eq!(rx.v_il, Threshold::Fixed(0.4));
    assert_eq!(rx.v_ih, Threshold::SupplyRelative(0.7));
    assert_eq!((rx.t_glitch_fs, rx.t_x_grace_fs), (5_000, Some(200_000)));

    let Some(Profile::Bidir(pin)) = manifest.profiles.get("pin") else {
        panic!("`pin` should be a `bidir` profile");
    };
    assert_eq!(pin.mode, Mode::OpenDrain);
    assert_eq!(pin.receiver.t_x_grace_fs, None);
    assert_eq!(pin.driver.c_load, 2.0e-12);

    assert_eq!(manifest.bindings.len(), 3);
    assert_eq!(manifest.bindings[0].digital_port, "dut.u_pll.clk_out");
    assert_eq!(manifest.bindings[0].direction, Direction::L2e);
    assert_eq!(manifest.bindings[0].bits, None);
    assert_eq!(
        (
            manifest.bindings[0].profile.clone(),
            manifest.bindings[0].analog_nodes.clone(),
            manifest.bindings[0].supply_domain.clone()
        ),
        (
            "clk".to_string(),
            vec!["clk_core".to_string()],
            "core".to_string()
        )
    );
    assert_eq!(manifest.bindings[2].direction, Direction::Bidir);
    assert_profiles_construct(&manifest);
}

#[test]
fn a_valid_dual_supply_manifest_is_accepted() {
    let manifest = accepted(DUAL_SUPPLY_TOML);
    assert_eq!(
        (manifest.timescale_fs, manifest.stop_time_fs),
        (10_000, 25_000_000)
    );
    let voltages: Vec<_> = manifest
        .supply_domains
        .iter()
        .map(|d| d.nominal_voltage)
        .collect();
    assert_eq!(voltages, [1.2, 3.3]);
    let Some(Profile::L2e(lvcmos_io)) = manifest.profiles.get("lvcmos_io") else {
        panic!("`lvcmos_io` should be an `l2e` profile");
    };
    assert_eq!(
        (lvcmos_io.t_rise_fs, lvcmos_io.t_fall_fs),
        (1_200_000, 1_200_000)
    );
    assert_eq!(lvcmos_io.x_policy, XPolicy::MidRail);
    let Some(Profile::Bidir(sda)) = manifest.profiles.get("sda") else {
        panic!("`sda` should be a `bidir` profile");
    };
    assert_eq!(sda.receiver.v_il, Threshold::Fixed(0.8));
    assert_eq!(sda.receiver.v_ih, Threshold::SupplyRelative(0.5));
    let data = &manifest.bindings[1];
    let bits = data.bits.as_ref().expect("`data` has a bit-slice");
    assert_eq!(
        ((bits.msb, bits.lsb), bits.width(), data.analog_nodes.len()),
        ((7, 0), 8, 8)
    );
    assert_eq!(data.analog_nodes[7], "data[0]");
    assert_profiles_construct(&manifest);
}

#[test]
fn a_binding_with_an_undefined_supply_domain_is_rejected() {
    let report = rejected_after(|v| v["bindings"][0]["supply_domain"] = json!("vcx"));
    assert_eq!(codes(&report), [Code::UnknownSupplyDomain]);
    assert!(is_reported(
        &report,
        Code::UnknownSupplyDomain,
        "bindings[0].supply_domain"
    ));
}

#[test]
fn two_l2e_drivers_on_one_node_are_rejected() {
    let report = rejected_after(|v| {
        v["bindings"][1] = json!({
            "digital_port": "dut.u_dbg.clk2",
            "direction": "l2e",
            "profile": "clk",
            "analog_node": "clk_core",
            "supply_domain": "core"
        });
    });
    assert_eq!(codes(&report), [Code::DuplicateL2eDriver]);
    assert!(is_reported(
        &report,
        Code::DuplicateL2eDriver,
        "bindings[1].analog_node"
    ));

    let report = rejected_after(|v| {
        v["bindings"][1]["analog_node"] = json!("vin");
        v["bindings"][2] = json!({
            "digital_port": "dut.u_dbg.pair",
            "bits": "1:0",
            "direction": "l2e",
            "profile": "clk",
            "analog_nodes": ["vin", "vin"],
            "supply_domain": "core"
        });
    });
    assert_eq!(codes(&report), [Code::DuplicateL2eDriver]);
    assert!(is_reported(
        &report,
        Code::DuplicateL2eDriver,
        "bindings[2].analog_nodes[1]"
    ));
}

#[test]
fn receivers_and_bidirectional_pins_may_share_a_node() {
    accepted_after(|v| {
        v["bindings"][2]["analog_node"] = json!("clk_core");
    });
    accepted_after(|v| {
        v["bindings"][2] = json!({
            "digital_port": "dut.u_dbg.sample2",
            "direction": "e2l",
            "profile": "rx",
            "analog_node": "vin",
            "supply_domain": "core"
        });
    });
}

#[test]
fn unordered_fixed_thresholds_are_rejected() {
    let report = rejected_after(|v| {
        v["profiles"]["rx"]["v_il"] = json!(0.9);
        v["profiles"]["rx"]["v_ih"] = json!(0.8);
    });
    assert_eq!(codes(&report), [Code::ThresholdsUnordered]);
    assert!(is_reported(
        &report,
        Code::ThresholdsUnordered,
        "profiles.rx.v_ih"
    ));

    accepted_after(|v| {
        v["profiles"]["rx"]["v_il"] = json!(0.8);
        v["profiles"]["rx"]["v_ih"] = json!(0.8);
    });
}

#[test]
fn unordered_supply_relative_thresholds_are_rejected() {
    let report = rejected_after(|v| {
        v["profiles"]["rx"]["v_il"] = json!({ "supply_relative": 0.7 });
        v["profiles"]["rx"]["v_ih"] = json!({ "supply_relative": 0.6 });
    });
    assert_eq!(codes(&report), [Code::ThresholdsUnordered]);
    assert!(is_reported(
        &report,
        Code::ThresholdsUnordered,
        "profiles.rx.v_ih"
    ));
}

#[test]
fn a_mixed_threshold_pair_is_ordered_against_each_binding_supply() {
    let mixed = |v: &mut Value| {
        v["profiles"]["rx"]["v_il"] = json!(0.5);
        v["profiles"]["rx"]["v_ih"] = json!({ "supply_relative": 0.25 });
    };
    let with_aux = |v: &mut Value, voltage: f64| {
        mixed(v);
        v["supply_domains"] = json!([
            { "name": "core", "nominal_voltage": 1.2, "vdd_net": "VDD", "vss_net": "VSS" },
            { "name": "aux", "nominal_voltage": voltage, "vdd_net": "VDDX", "vss_net": "VSSX" }
        ]);
        v["bindings"][1]["supply_domain"] = json!("aux");
    };

    let manifest = accepted_after(|v| with_aux(v, 4.0));
    assert_eq!(manifest.bindings[1].supply_domain, "aux");

    // At 2 V the two coincide, which makes a comparator.
    accepted_after(|v| with_aux(v, 2.0));

    let report = rejected_after(|v| with_aux(v, 1.0));
    assert_eq!(codes(&report), [Code::ThresholdsUnordered]);
    assert!(is_reported(
        &report,
        Code::ThresholdsUnordered,
        "bindings[1].profile"
    ));

    let report = rejected_after(|v| {
        with_aux(v, 4.0);
        v["bindings"][2] = json!({
            "digital_port": "dut.u_dbg.sample3",
            "direction": "e2l",
            "profile": "rx",
            "analog_node": "vin2",
            "supply_domain": "core"
        });
    });
    assert_eq!(codes(&report), [Code::ThresholdsUnordered]);
    assert!(is_reported(
        &report,
        Code::ThresholdsUnordered,
        "bindings[2].profile"
    ));

    let report = rejected_after(|v| {
        v["profiles"]["pin"]["receiver"]["v_il"] = json!(0.5);
        v["profiles"]["pin"]["receiver"]["v_ih"] = json!({ "supply_relative": 0.25 });
    });
    assert_eq!(codes(&report), [Code::ThresholdsUnordered]);
    assert!(is_reported(
        &report,
        Code::ThresholdsUnordered,
        "bindings[2].profile"
    ));
}

#[test]
fn a_negative_rise_or_fall_time_is_rejected() {
    let report = rejected_after(|v| v["profiles"]["clk"]["t_rise"] = json!(-1));
    assert_eq!(codes(&report), [Code::NegativeTime]);
    assert!(is_reported(
        &report,
        Code::NegativeTime,
        "profiles.clk.t_rise"
    ));

    let report = rejected_after(|v| v["profiles"]["clk"]["t_fall"] = json!(-1));
    assert_eq!(codes(&report), [Code::NegativeTime]);
    assert!(is_reported(
        &report,
        Code::NegativeTime,
        "profiles.clk.t_fall"
    ));

    let report = rejected_after(|v| v["profiles"]["rx"]["t_glitch"] = json!(-5));
    assert_eq!(codes(&report), [Code::NegativeTime]);

    let report = rejected_after(|v| v["profiles"]["rx"]["t_x_grace"] = json!(-5));
    assert_eq!(codes(&report), [Code::NegativeTime]);

    let report = rejected_after(|v| v["profiles"]["pin"]["driver"]["t_rise"] = json!(-1));
    assert_eq!(codes(&report), [Code::NegativeTime]);
    assert!(is_reported(
        &report,
        Code::NegativeTime,
        "profiles.pin.driver.t_rise"
    ));

    let report = rejected_after(|v| v["stop_time"] = json!(-1));
    assert_eq!(codes(&report), [Code::NegativeTime]);
    assert!(is_reported(&report, Code::NegativeTime, "stop_time"));
}

#[test]
fn a_negative_resistance_is_rejected() {
    let report = rejected_after(|v| v["profiles"]["clk"]["r_out_low"] = json!(-50.0));
    assert_eq!(codes(&report), [Code::NegativeResistance]);
    assert!(is_reported(
        &report,
        Code::NegativeResistance,
        "profiles.clk.r_out_low"
    ));

    let report = rejected_after(|v| v["profiles"]["clk"]["r_out_high"] = json!(-1.0));
    assert_eq!(codes(&report), [Code::NegativeResistance]);
    assert!(is_reported(
        &report,
        Code::NegativeResistance,
        "profiles.clk.r_out_high"
    ));

    let report = rejected_after(|v| v["profiles"]["clk"]["r_off"] = json!(-1.0e9));
    assert_eq!(codes(&report), [Code::NegativeResistance]);
    assert!(is_reported(
        &report,
        Code::NegativeResistance,
        "profiles.clk.r_off"
    ));

    let report = rejected_after(|v| v["profiles"]["pin"]["driver"]["r_out_low"] = json!(-1.0));
    assert_eq!(codes(&report), [Code::NegativeResistance]);
    assert!(is_reported(
        &report,
        Code::NegativeResistance,
        "profiles.pin.driver.r_out_low"
    ));
}

#[test]
fn an_underflowing_negative_resistance_keeps_its_error_code() {
    for (literal, code) in [
        ("-1e-400", Code::NegativeResistance),
        ("-0.0", Code::InvalidParameter),
    ] {
        for (form, text, parse) in FORMS {
            let report = parse(&text.replacen("1.0e9", literal, 1)).expect_err("invalid r_off");
            assert_eq!(codes(&report), [code], "{form} {literal}");
            assert!(is_reported(&report, code, "profiles.clk.r_off"));
        }
    }
}

#[test]
fn a_width_mismatch_is_rejected() {
    let report = rejected_after(|v| {
        v["bindings"][0]["bits"] = json!("7:0");
        v["bindings"][0]["analog_nodes"] = json!(["a[0]", "a[1]", "a[2]"]);
        v["bindings"][0]
            .as_object_mut()
            .unwrap()
            .remove("analog_node");
    });
    assert_eq!(codes(&report), [Code::WidthMismatch]);
    assert!(is_reported(
        &report,
        Code::WidthMismatch,
        "bindings[0].analog_nodes"
    ));

    let report = rejected_after(|v| {
        v["bindings"][0]["bits"] = json!("3");
        v["bindings"][0]["analog_nodes"] = json!(["a", "b"]);
        v["bindings"][0]
            .as_object_mut()
            .unwrap()
            .remove("analog_node");
    });
    assert_eq!(codes(&report), [Code::WidthMismatch]);

    let report = rejected_after(|v| {
        v["bindings"][0]["analog_nodes"] = json!(["a", "b"]);
        v["bindings"][0]
            .as_object_mut()
            .unwrap()
            .remove("analog_node");
    });
    assert_eq!(codes(&report), [Code::WidthMismatch]);

    let manifest = accepted_after(|v| {
        v["bindings"][0]["bits"] = json!("0:7");
        v["bindings"][0]["analog_nodes"] = json!(["a", "b", "c", "d", "e", "f", "g", "h"]);
        v["bindings"][0]
            .as_object_mut()
            .unwrap()
            .remove("analog_node");
    });
    let bits = manifest.bindings[0].bits.as_ref().unwrap();
    assert_eq!(((bits.msb, bits.lsb), bits.width()), ((0, 7), 8));
}

#[test]
fn constructor_rejected_values_yield_a_stable_code() {
    let report = rejected_after(|v| v["profiles"]["clk"]["r_out_low"] = json!(0.0));
    assert_eq!(codes(&report), [Code::InvalidParameter]);
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "profiles.clk.r_out_low"
    ));

    let report = rejected_after(|v| v["profiles"]["clk"]["r_off"] = json!(1.0e8));
    assert_eq!(codes(&report), [Code::InvalidParameter]);
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "profiles.clk.r_off"
    ));

    let report = rejected_after(|v| v["profiles"]["clk"]["c_load"] = json!(-1.0e-12));
    assert_eq!(codes(&report), [Code::InvalidParameter]);
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "profiles.clk.c_load"
    ));

    let report = rejected_after(|v| v["profiles"]["clk"]["v_high"] = json!(0.0));
    assert_eq!(codes(&report), [Code::InvalidParameter]);
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "profiles.clk.v_high"
    ));

    let report = rejected_after(|v| v["profiles"]["rx"]["v_ih"]["supply_relative"] = json!(1.5));
    assert_eq!(codes(&report), [Code::InvalidParameter]);
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "profiles.rx.v_ih"
    ));

    let report = rejected_after(|v| v["profiles"]["pin"]["driver"]["r_out_high"] = json!(0.0));
    assert_eq!(codes(&report), [Code::InvalidParameter]);
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "profiles.pin.driver.r_out_high"
    ));

    let report = rejected_after(|v| v["supply_domains"][0]["nominal_voltage"] = json!(0.0));
    assert_eq!(codes(&report), [Code::InvalidParameter]);
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "supply_domains[0].nominal_voltage"
    ));
}

#[test]
fn every_bad_field_is_reported_in_one_pass() {
    let report = rejected_after(|v| {
        let clk = v["profiles"]["clk"].as_object_mut().unwrap();
        clk.insert("r_out_low".into(), json!(-1.0));
        clk.insert("r_out_high".into(), json!(0.0));
        clk.insert("r_off".into(), json!(1.0e8));
        clk.insert("c_load".into(), json!(-1.0e-12));
        clk.insert("t_rise".into(), json!(-1));
        clk.insert("t_fall".into(), json!(-2));
        clk.insert("v_high".into(), json!(-1.0));
    });
    assert_eq!(report.total, 7);
    for path in [
        "profiles.clk.r_out_low",
        "profiles.clk.r_out_high",
        "profiles.clk.r_off",
        "profiles.clk.c_load",
        "profiles.clk.t_rise",
        "profiles.clk.t_fall",
        "profiles.clk.v_high",
    ] {
        assert!(
            report.diagnostics.iter().any(|d| d.path == path),
            "no diagnostic at {path}"
        );
    }
    assert_eq!(
        codes(&report)
            .iter()
            .filter(|c| **c == Code::NegativeTime)
            .count(),
        2
    );
    assert_eq!(
        codes(&report)
            .iter()
            .filter(|c| **c == Code::NegativeResistance)
            .count(),
        1
    );
    assert_eq!(
        codes(&report)
            .iter()
            .filter(|c| **c == Code::InvalidParameter)
            .count(),
        4
    );
}

#[test]
fn diagnostics_are_json_sorted_capped_and_flagged() {
    let text = {
        let mut v: Value = serde_json::from_str(SINGLE_DOMAIN_JSON).unwrap();
        for i in 0..3 {
            v["bindings"][i]["supply_domain"] = json!(format!("domain{i}"));
        }
        v.to_string()
    };
    let report = Manifest::from_json(&text, Limits { max_diagnostics: 2 }).expect_err("rejected");
    assert_eq!(
        (report.total, report.truncated, report.max_diagnostics),
        (3, true, 2)
    );
    assert_eq!(report.diagnostics.len(), 2);
    let paths: Vec<&str> = report.diagnostics.iter().map(|d| d.path.as_str()).collect();
    assert_eq!(
        paths,
        ["bindings[0].supply_domain", "bindings[1].supply_domain"]
    );

    let report = Manifest::from_json(
        &text,
        Limits {
            max_diagnostics: 10,
        },
    )
    .expect_err("rejected");
    assert_eq!((report.total, report.truncated), (3, false));
    assert_eq!(report.diagnostics.len(), 3);

    let document: Value = serde_json::from_str(&report.to_json()).unwrap();
    assert_eq!(
        document,
        json!({
            "schema": "cosim-bridge/manifest-diagnostics/1",
            "max_diagnostics": 10,
            "total": 3,
            "truncated": false,
            "diagnostics": [
                { "code": "unknown_supply_domain", "path": "bindings[0].supply_domain", "message": document["diagnostics"][0]["message"] },
                { "code": "unknown_supply_domain", "path": "bindings[1].supply_domain", "message": document["diagnostics"][1]["message"] },
                { "code": "unknown_supply_domain", "path": "bindings[2].supply_domain", "message": document["diagnostics"][2]["message"] }
            ]
        })
    );
    assert_eq!(report.to_json(), report.clone().to_json());
    let mut unsorted = report.diagnostics.clone();
    unsorted.reverse();
    assert_ne!(unsorted, report.diagnostics);
}

#[test]
fn literal_profile_names_and_nested_fields_have_distinct_paths() {
    let mut value: Value = serde_json::from_str(SINGLE_DOMAIN_JSON).unwrap();
    let driver = value["profiles"]["pin"]["driver"].as_object_mut().unwrap();
    driver.remove("r_off");
    let mut standalone = driver.clone();
    standalone.insert("kind".into(), json!("l2e"));
    value["profiles"]["pin.driver"] = Value::Object(standalone);

    let text = value.to_string();
    let report = parse_json(&text).expect_err("both drivers are missing r_off");
    assert_eq!((report.total, report.truncated), (2, false));
    assert_eq!(codes(&report), [Code::MissingField; 2]);
    assert_eq!(report.diagnostics[0].path, "profiles.pin.driver.r_off");
    assert_eq!(
        report.diagnostics[1].path,
        r#"profiles["pin.driver"].r_off"#
    );

    let capped = Manifest::from_json(&text, Limits { max_diagnostics: 1 }).unwrap_err();
    assert_eq!((capped.total, capped.truncated), (2, true));
    assert_eq!(capped.diagnostics, report.diagnostics[..1]);
}

#[test]
fn syntax_errors_share_the_diagnostic_json() {
    let report = Manifest::from_toml("timescale = ", Limits::default()).expect_err("rejected");
    assert_eq!(codes(&report), [Code::SyntaxError]);
    assert_eq!(report.diagnostics[0].path, "");

    let report = Manifest::from_json("{\"timescale\": ", Limits::default()).expect_err("rejected");
    assert_eq!(codes(&report), [Code::SyntaxError]);

    let report = Manifest::from_json("[]", Limits::default()).expect_err("rejected");
    assert_eq!(codes(&report), [Code::InvalidType]);
    assert_eq!(report.diagnostics[0].path, "");
}

#[test]
fn type_and_schema_errors_share_the_diagnostic_json() {
    let report = rejected_after(|v| v["stop_time"] = json!("10"));
    assert_eq!(codes(&report), [Code::InvalidType]);
    assert!(is_reported(&report, Code::InvalidType, "stop_time"));

    let report = rejected_after(|v| v["profiles"]["clk"]["x_policy"] = json!("hold"));
    assert_eq!(codes(&report), [Code::InvalidValue]);
    assert!(is_reported(
        &report,
        Code::InvalidValue,
        "profiles.clk.x_policy"
    ));

    let report = rejected_after(|v| v["supply_domains"][0]["nominal_volatage"] = json!(1.2));
    assert_eq!(codes(&report), [Code::UnknownField]);
    assert!(is_reported(
        &report,
        Code::UnknownField,
        "supply_domains[0].nominal_volatage"
    ));

    let report = rejected_after(|v| {
        v["bindings"][0]
            .as_object_mut()
            .unwrap()
            .remove("digital_port");
    });
    assert_eq!(codes(&report), [Code::MissingField]);
    assert!(is_reported(
        &report,
        Code::MissingField,
        "bindings[0].digital_port"
    ));

    let report = rejected_after(|v| {
        v["bindings"][0]
            .as_object_mut()
            .unwrap()
            .remove("analog_node");
    });
    assert_eq!(codes(&report), [Code::MissingField]);

    let report = rejected_after(|v| {
        v["bindings"][0]["analog_nodes"] = json!(["clk_core"]);
    });
    assert_eq!(codes(&report), [Code::InvalidValue]);

    let report = rejected_after(|v| v["profiles"]["pin"]["mode"] = json!("push_pull"));
    assert_eq!(codes(&report), [Code::InvalidValue]);
    assert!(is_reported(
        &report,
        Code::InvalidValue,
        "profiles.pin.mode"
    ));

    let report = rejected_after(|v| v["profiles"]["pin"]["kind"] = json!("analog"));
    assert_eq!(codes(&report), [Code::InvalidValue]);
}

#[test]
fn time_values_map_exactly_to_femtoseconds() {
    let manifest =
        accepted(&SINGLE_DOMAIN_TOML.replace("timescale = \"1ps\"", "timescale = \"10ps\""));
    assert_eq!(manifest.timescale_fs, 10_000);

    let manifest = accepted(&SINGLE_DOMAIN_TOML.replace("t_rise = 20", "t_rise = 12.5"));
    let Some(Profile::L2e(clk)) = manifest.profiles.get("clk") else {
        panic!("`clk` should be an `l2e` profile");
    };
    assert_eq!(clk.t_rise_fs, 12_500);

    let manifest = accepted(&SINGLE_DOMAIN_TOML.replace("stop_time = 1000", "stop_time = 0.29"));
    assert_eq!(manifest.stop_time_fs, 290);

    let report = rejected(&SINGLE_DOMAIN_TOML.replace("t_rise = 20", "t_rise = 0.0005"));
    assert_eq!(codes(&report), [Code::TimeNotRepresentable]);
    assert!(is_reported(
        &report,
        Code::TimeNotRepresentable,
        "profiles.clk.t_rise"
    ));

    for timescale in [
        "1fs", "ps", "10ps", "100ps", "1ns", "1us", "10us", "100us", "1ms", "1s",
    ] {
        let text = SINGLE_DOMAIN_TOML.replace(
            "timescale = \"1ps\"",
            &format!("timescale = \"{timescale}\""),
        );
        assert!(
            parse_toml(&text).is_ok(),
            "`{timescale}` should be accepted"
        );
    }

    for timescale in ["1.5ps", "1000ps", "1ks", "1PS", "ps ps"] {
        let text = SINGLE_DOMAIN_TOML.replace(
            "timescale = \"1ps\"",
            &format!("timescale = \"{timescale}\""),
        );
        let report = parse_toml(&text).expect_err("rejected");
        assert_eq!(codes(&report), [Code::InvalidValue], "`{timescale}`");
        assert!(is_reported(&report, Code::InvalidValue, "timescale"));
    }
}

#[test]
fn duplicate_supply_domain_names_are_rejected() {
    let report = rejected_after(|v| {
        v["supply_domains"] = json!([
            { "name": "core", "nominal_voltage": 1.2, "vdd_net": "VDD", "vss_net": "VSS" },
            { "name": "core", "nominal_voltage": 3.3, "vdd_net": "VDDIO", "vss_net": "VSSIO" }
        ]);
    });
    assert_eq!(codes(&report), [Code::DuplicateName]);
    assert!(is_reported(
        &report,
        Code::DuplicateName,
        "supply_domains[1].name"
    ));
}

#[test]
fn a_binding_needs_a_profile_of_its_own_direction() {
    let report = rejected_after(|v| v["bindings"][0]["profile"] = json!("lvcmos"));
    assert_eq!(codes(&report), [Code::UnknownProfile]);
    assert!(is_reported(
        &report,
        Code::UnknownProfile,
        "bindings[0].profile"
    ));

    let report = rejected_after(|v| v["bindings"][0]["profile"] = json!("rx"));
    assert_eq!(codes(&report), [Code::InvalidValue]);
    assert!(is_reported(
        &report,
        Code::InvalidValue,
        "bindings[0].direction"
    ));

    let report = rejected_after(|v| v["bindings"][0]["direction"] = json!("both"));
    assert_eq!(codes(&report), [Code::InvalidValue]);

    let report = rejected_after(|v| v["bindings"][0]["bits"] = json!("0:7:8"));
    assert_eq!(codes(&report), [Code::InvalidValue]);
    assert!(is_reported(&report, Code::InvalidValue, "bindings[0].bits"));
}

#[test]
fn an_empty_manifest_with_no_bindings_is_accepted() {
    let manifest = accepted(
        r#"
timescale = "1ns"
stop_time = 0

supply_domains = []
profiles = {}
bindings = []
"#,
    );
    assert_eq!(manifest.timescale_fs, 1_000_000);
    assert!(manifest.supply_domains.is_empty());
    assert!(manifest.profiles.is_empty());
    assert!(manifest.bindings.is_empty());
}

#[test]
fn a_default_diagnostic_cap_bounds_a_manifest_with_many_errors() {
    let mut text =
        SINGLE_DOMAIN_TOML.replace("supply_domain = \"core\"", "supply_domain = \"missing\"");
    text = text.replace(
        "digital_port = \"dut.u_adc.sample\"",
        "digital_port = \"dut.u_adc.sample\"\nextra = 1",
    );
    let report = rejected(&text);
    assert!(report.total >= 4);
    assert!(!report.truncated);
    assert_eq!(report.max_diagnostics, manifest::DEFAULT_MAX_DIAGNOSTICS);
    let report = Manifest::from_toml(&text, Limits { max_diagnostics: 0 }).expect_err("rejected");
    assert_eq!(
        (report.total, report.truncated, report.diagnostics.len()),
        (4, true, 0)
    );
}

/// `text` with the stop time and the timescale of a fixture replaced, kept as
/// raw text so that no number passes through a float on the way in.
fn with_stop_time(text: &str, timescale: &str, stop_time: &str) -> String {
    let toml = text.contains("stop_time = 1000");
    let (old_scale, new_scale, old_stop, new_stop) = if toml {
        (
            "timescale = \"1ps\"".to_string(),
            format!("timescale = \"{timescale}\""),
            "stop_time = 1000".to_string(),
            format!("stop_time = {stop_time}"),
        )
    } else {
        (
            "\"timescale\": \"1ps\"".to_string(),
            format!("\"timescale\": \"{timescale}\""),
            "\"stop_time\": 1000".to_string(),
            format!("\"stop_time\": {stop_time}"),
        )
    };
    assert!(text.contains(&old_scale) && text.contains(&old_stop));
    text.replace(&old_scale, &new_scale)
        .replace(&old_stop, &new_stop)
}

type Parse = fn(&str) -> Result<Manifest, Report>;

const FORMS: [(&str, &str, Parse); 2] = [
    ("TOML", SINGLE_DOMAIN_TOML, parse_toml),
    ("JSON", SINGLE_DOMAIN_JSON, parse_json),
];

#[test]
fn a_time_keeps_every_digit_the_document_spelled() {
    for (form, text, parse) in FORMS {
        let manifest = parse(&with_stop_time(text, "1fs", "9007199254740993.0"))
            .unwrap_or_else(|report| panic!("{form}: {}", report.to_json()));
        assert_eq!(manifest.stop_time_fs, 9_007_199_254_740_993, "{form}");

        let report = parse(&with_stop_time(text, "1fs", "1.00000000000000001"))
            .expect_err("not a whole number of femtoseconds");
        assert_eq!(codes(&report), [Code::TimeNotRepresentable], "{form}");
        assert!(is_reported(
            &report,
            Code::TimeNotRepresentable,
            "stop_time"
        ));
    }
}

#[test]
fn a_missing_timescale_is_reported() {
    let json = r#"{"stop_time":0,"profiles":{},"supply_domains":[],"bindings":[]}"#;
    let toml = "stop_time = 0\nsupply_domains = []\nbindings = []\n[profiles]\n";
    for (form, text, parse) in [
        ("JSON", json, parse_json as Parse),
        ("TOML", toml, parse_toml),
    ] {
        let report = parse(text).expect_err("rejected");
        assert_eq!(codes(&report), [Code::MissingField], "{form}");
        assert!(is_reported(&report, Code::MissingField, "timescale"));
        assert_eq!((report.total, report.truncated), (1, false), "{form}");
    }
    let report = Manifest::from_json(json, Limits { max_diagnostics: 0 }).expect_err("rejected");
    assert_eq!(
        (report.total, report.truncated, report.diagnostics.len()),
        (1, true, 0)
    );
}

#[test]
fn a_type_error_does_not_hide_the_other_errors_of_a_driver() {
    let report = rejected_after(|v| {
        v["profiles"]["clk"]["v_low"] = json!("bad");
        v["profiles"]["clk"]["r_out_low"] = json!(-1);
        v["profiles"]["clk"]["t_rise"] = json!(-1);
    });
    assert_eq!(report.total, 3, "{}", report.to_json());
    assert!(is_reported(
        &report,
        Code::InvalidType,
        "profiles.clk.v_low"
    ));
    assert!(is_reported(
        &report,
        Code::NegativeResistance,
        "profiles.clk.r_out_low"
    ));
    assert!(is_reported(
        &report,
        Code::NegativeTime,
        "profiles.clk.t_rise"
    ));
}

#[test]
fn a_time_is_converted_from_its_decimal_in_both_forms() {
    let fs = |form: &str, text: &str, parse: Parse, timescale: &str, stop_time: &str| {
        parse(&with_stop_time(text, timescale, stop_time))
            .unwrap_or_else(|report| panic!("{form} {stop_time}: {}", report.to_json()))
            .stop_time_fs
    };
    for (form, text, parse) in FORMS {
        assert_eq!(fs(form, text, parse, "1ps", "1e3"), 1_000_000);
        assert_eq!(fs(form, text, parse, "1ps", "2.5E-1"), 250);
        assert_eq!(fs(form, text, parse, "100ps", "1.5e+2"), 15_000_000);
        assert_eq!(fs(form, text, parse, "1fs", "-0.0"), 0);
        assert_eq!(
            fs(form, text, parse, "1fs", "18446744073709551615"),
            u64::MAX
        );
        assert_eq!(
            fs(form, text, parse, "1s", "18446.744073709551615"),
            u64::MAX
        );

        // A float would turn each of these into a time that is accepted.
        for (timescale, stop_time, code) in [
            ("1fs", "18446744073709551616", Code::TimeNotRepresentable),
            ("1s", "18446.744073709551616", Code::TimeNotRepresentable),
            ("1s", "1e-400", Code::TimeNotRepresentable),
            (
                "1ps",
                "0.00049999999999999999999",
                Code::TimeNotRepresentable,
            ),
            ("1fs", "-1e-400", Code::NegativeTime),
            ("1s", "-0.000000000000000000001", Code::NegativeTime),
        ] {
            let report = parse(&with_stop_time(text, timescale, stop_time))
                .expect_err("the stop time should be rejected");
            assert_eq!(codes(&report), [code], "{form} {stop_time}");
            assert!(is_reported(&report, code, "stop_time"));
        }
    }

    // The same conversion serves the times of a profile.
    let toml = with_stop_time(SINGLE_DOMAIN_TOML, "1fs", "0")
        .replace("t_rise = 20", "t_rise = 9007199254740993.0");
    let json = with_stop_time(SINGLE_DOMAIN_JSON, "1fs", "0")
        .replace("\"t_rise\": 20", "\"t_rise\": 9007199254740993.0");
    for manifest in [accepted(&toml), parse_json(&json).expect("JSON accepted")] {
        let Some(Profile::L2e(clk)) = manifest.profiles.get("clk") else {
            panic!("`clk` should be an `l2e` profile");
        };
        assert_eq!(clk.t_rise_fs, 9_007_199_254_740_993);
    }

    // Spellings only TOML has.
    for (stop_time, femtoseconds) in [("1_000", 1_000_000), ("+5", 5_000), ("0x10", 16_000)] {
        let manifest = accepted(&with_stop_time(SINGLE_DOMAIN_TOML, "1ps", stop_time));
        assert_eq!(manifest.stop_time_fs, femtoseconds, "{stop_time}");
    }
    for stop_time in ["inf", "nan", "1979-05-27"] {
        let report = rejected(&with_stop_time(SINGLE_DOMAIN_TOML, "1ps", stop_time));
        assert_eq!(codes(&report), [Code::InvalidType], "{stop_time}");
    }
}

#[test]
fn a_number_that_is_not_a_time_rounds_once_in_both_forms() {
    for (literal, expected) in [
        ("9007199254740993.0", 9_007_199_254_740_992.0),
        ("1.797693134862315708e308", f64::MAX),
    ] {
        let toml = accepted(&SINGLE_DOMAIN_TOML.replacen("1.0e9", literal, 1));
        let json =
            parse_json(&SINGLE_DOMAIN_JSON.replacen("1.0e9", literal, 1)).expect("JSON accepted");
        assert_eq!(toml, json);
        let Some(Profile::L2e(clk)) = toml.profiles.get("clk") else {
            panic!("`clk` should be an `l2e` profile");
        };
        assert_eq!(clk.r_off, expected);
    }

    for (form, text, parse) in FORMS {
        let report = parse(&text.replace("1.0e9", "1.0e999")).expect_err("out of range");
        assert_eq!(codes(&report), [Code::SyntaxError], "{form}");
    }
}

/// The pointer of every field of `value`, as its table and its key.
fn fields(value: &Value, pointer: &str, found: &mut Vec<(String, String)>) {
    match value {
        Value::Object(table) => {
            for (key, item) in table {
                found.push((pointer.to_string(), key.clone()));
                fields(item, &format!("{pointer}/{key}"), found);
            }
        }
        Value::Array(items) => {
            for (index, item) in items.iter().enumerate() {
                fields(item, &format!("{pointer}/{index}"), found);
            }
        }
        _ => {}
    }
}

/// The diagnostic path of a JSON pointer: `/bindings/0/profile` is
/// `bindings[0].profile`.
fn diagnostic_path(pointer: &str) -> String {
    let mut path = String::new();
    for segment in pointer.split('/').skip(1) {
        if segment.parse::<usize>().is_ok() {
            path.push_str(&format!("[{segment}]"));
        } else {
            if !path.is_empty() {
                path.push('.');
            }
            path.push_str(segment);
        }
    }
    path
}

#[test]
fn a_rejected_manifest_always_says_why() {
    let document: Value = serde_json::from_str(SINGLE_DOMAIN_JSON).unwrap();
    let mut found = Vec::new();
    fields(&document, "", &mut found);
    assert!(found.len() > 40);

    // Without a field, the manifest is either still valid or says what is wrong.
    let mut optional = Vec::new();
    for (table, key) in &found {
        let mut edited = document.clone();
        let fields = edited.pointer_mut(table).unwrap().as_object_mut().unwrap();
        fields.remove(key);
        for limits in [Limits::default(), Limits { max_diagnostics: 0 }] {
            match Manifest::from_json(&edited.to_string(), limits) {
                Ok(_) => optional.push(format!("{table}/{key}")),
                Err(report) => {
                    assert!(report.total > 0, "{table}/{key}");
                    assert_eq!(
                        report.diagnostics.is_empty(),
                        limits.max_diagnostics == 0,
                        "{table}/{key}"
                    );
                }
            }
        }
    }
    optional.dedup();
    assert_eq!(
        optional,
        [
            "/bindings",
            "/profiles/clk/x_policy",
            "/profiles/rx/t_x_grace"
        ]
    );

    // A field of the wrong type is reported at its own path.
    for (table, key) in &found {
        let pointer = format!("{table}/{key}");
        let mut edited = document.clone();
        *edited.pointer_mut(&pointer).unwrap() = json!(true);
        let report = parse_json(&edited.to_string()).expect_err("rejected");
        assert!(
            is_reported(&report, Code::InvalidType, &diagnostic_path(&pointer)),
            "{pointer}: {}",
            report.to_json()
        );
    }
}

#[test]
fn every_malformed_field_of_a_manifest_is_reported_in_one_pass() {
    let mut document: Value = serde_json::from_str(SINGLE_DOMAIN_JSON).unwrap();
    let mut found = Vec::new();
    fields(&document, "", &mut found);
    // A profile's `kind` says which fields it has, so it stays.
    let leaves: Vec<String> = found
        .iter()
        .map(|(table, key)| format!("{table}/{key}"))
        .filter(|pointer| {
            let value = document.pointer(pointer).unwrap();
            !value.is_object() && !value.is_array() && !pointer.ends_with("/kind")
        })
        .collect();
    for pointer in &leaves {
        *document.pointer_mut(pointer).unwrap() = json!(true);
    }
    let report = parse_json(&document.to_string()).expect_err("rejected");
    assert_eq!(leaves.len(), 46);
    assert_eq!(report.total, leaves.len(), "{}", report.to_json());
    for pointer in &leaves {
        assert!(
            is_reported(&report, Code::InvalidType, &diagnostic_path(pointer)),
            "{pointer}"
        );
    }
}

#[test]
fn a_malformed_field_does_not_hide_the_other_errors_of_a_receiver() {
    let report = rejected_after(|v| {
        v["profiles"]["rx"] = json!({
            "kind": "e2l",
            "v_il": "bad",
            "v_ih": { "supply_relative": 1.5 },
            "t_glitch": -5,
            "t_x_grace": -1,
            "hysteresis": 0.1
        });
    });
    assert_eq!(report.total, 5, "{}", report.to_json());
    assert!(is_reported(&report, Code::InvalidType, "profiles.rx.v_il"));
    assert!(is_reported(
        &report,
        Code::InvalidParameter,
        "profiles.rx.v_ih"
    ));
    assert!(is_reported(
        &report,
        Code::NegativeTime,
        "profiles.rx.t_glitch"
    ));
    assert!(is_reported(
        &report,
        Code::NegativeTime,
        "profiles.rx.t_x_grace"
    ));
    assert!(is_reported(
        &report,
        Code::UnknownField,
        "profiles.rx.hysteresis"
    ));
}

#[test]
fn a_malformed_field_does_not_hide_the_other_errors_of_a_bidirectional_pin() {
    let report = rejected_after(|v| {
        let pin = &mut v["profiles"]["pin"];
        pin["mode"] = json!(5);
        pin["pull"] = json!("up");
        pin["driver"]["v_low"] = json!("bad");
        pin["driver"]["r_off"] = json!(-1.0);
        pin["driver"]["t_fall"] = json!(-1);
        pin["driver"]["slew"] = json!(1);
        pin["receiver"]["v_il"] = json!([]);
        pin["receiver"]["t_glitch"] = json!(-1);
        pin["receiver"]["hysteresis"] = json!(0.1);
    });
    assert_eq!(report.total, 9, "{}", report.to_json());
    for (code, path) in [
        (Code::InvalidType, "profiles.pin.mode"),
        (Code::UnknownField, "profiles.pin.pull"),
        (Code::InvalidType, "profiles.pin.driver.v_low"),
        (Code::NegativeResistance, "profiles.pin.driver.r_off"),
        (Code::NegativeTime, "profiles.pin.driver.t_fall"),
        (Code::UnknownField, "profiles.pin.driver.slew"),
        (Code::InvalidType, "profiles.pin.receiver.v_il"),
        (Code::NegativeTime, "profiles.pin.receiver.t_glitch"),
        (Code::UnknownField, "profiles.pin.receiver.hysteresis"),
    ] {
        assert!(is_reported(&report, code, path), "{code} at {path}");
    }

    // Without a driver table the receiver is still checked, and the other
    // way round.
    let report = rejected_after(|v| {
        let pin = v["profiles"]["pin"].as_object_mut().unwrap();
        pin.remove("driver");
        pin["receiver"]["t_glitch"] = json!(-1);
    });
    assert_eq!(codes(&report), [Code::MissingField, Code::NegativeTime]);
    let report = rejected_after(|v| {
        let pin = v["profiles"]["pin"].as_object_mut().unwrap();
        pin.insert("receiver".into(), json!("rx"));
        pin["driver"]["r_out_low"] = json!(-1.0);
    });
    assert_eq!(
        codes(&report),
        [Code::InvalidType, Code::NegativeResistance]
    );
}

#[test]
fn a_malformed_field_does_not_hide_the_other_errors_of_a_supply_domain() {
    let report = rejected_after(|v| {
        v["supply_domains"][0] = json!({
            "name": "core",
            "nominal_voltage": 0.0,
            "vss_net": 7,
            "vref_net": "VREF"
        });
    });
    assert_eq!(report.total, 4, "{}", report.to_json());
    for (code, path) in [
        (Code::InvalidParameter, "supply_domains[0].nominal_voltage"),
        (Code::MissingField, "supply_domains[0].vdd_net"),
        (Code::InvalidType, "supply_domains[0].vss_net"),
        (Code::UnknownField, "supply_domains[0].vref_net"),
    ] {
        assert!(is_reported(&report, code, path), "{code} at {path}");
    }

    // A domain that is declared but malformed is not an undeclared one, and
    // its name still collides with a second declaration.
    let report = rejected_after(|v| {
        v["supply_domains"] = json!([
            { "name": "core", "nominal_voltage": 1.2, "vdd_net": "VDD" },
            { "name": "core", "nominal_voltage": 3.3, "vdd_net": "VDDIO", "vss_net": "VSSIO" }
        ]);
    });
    assert_eq!(codes(&report), [Code::DuplicateName, Code::MissingField]);
    assert!(is_reported(
        &report,
        Code::DuplicateName,
        "supply_domains[1].name"
    ));
    assert!(is_reported(
        &report,
        Code::MissingField,
        "supply_domains[0].vss_net"
    ));
}

#[test]
fn a_malformed_field_does_not_hide_the_other_errors_of_a_binding() {
    let report = rejected_after(|v| {
        v["bindings"][0] = json!({
            "bits": "1:0",
            "direction": "l2e",
            "profile": "lvcmos",
            "analog_node": "clk_core",
            "supply_domain": "vcx",
            "drive": "strong"
        });
    });
    assert_eq!(report.total, 5, "{}", report.to_json());
    for (code, path) in [
        (Code::MissingField, "bindings[0].digital_port"),
        (Code::UnknownField, "bindings[0].drive"),
        (Code::UnknownProfile, "bindings[0].profile"),
        (Code::UnknownSupplyDomain, "bindings[0].supply_domain"),
        (Code::WidthMismatch, "bindings[0].analog_node"),
    ] {
        assert!(is_reported(&report, code, path), "{code} at {path}");
    }

    // Each node of a list is checked, and a malformed node is still a node:
    // it is no width mismatch.
    let report = rejected_after(|v| {
        let binding = v["bindings"][0].as_object_mut().unwrap();
        binding.remove("analog_node");
        binding.insert("bits".into(), json!("2:0"));
        binding.insert("analog_nodes".into(), json!([1, "clk_core", ""]));
    });
    assert_eq!(codes(&report), [Code::InvalidType, Code::InvalidValue]);
    assert!(is_reported(
        &report,
        Code::InvalidType,
        "bindings[0].analog_nodes[0]"
    ));
    assert!(is_reported(
        &report,
        Code::InvalidValue,
        "bindings[0].analog_nodes[2]"
    ));
    let report = rejected_after(|v| v["bindings"][0]["analog_node"] = json!(5));
    assert_eq!(codes(&report), [Code::InvalidType]);

    // The direction is checked without a supply domain, and the supply
    // domain without a direction.
    let report = rejected_after(|v| {
        let binding = v["bindings"][0].as_object_mut().unwrap();
        binding.remove("supply_domain");
        binding.insert("profile".into(), json!("rx"));
    });
    assert_eq!(codes(&report), [Code::InvalidValue, Code::MissingField]);
    let report = rejected_after(|v| {
        let binding = v["bindings"][0].as_object_mut().unwrap();
        binding.remove("direction");
        binding.insert("supply_domain".into(), json!("vcx"));
    });
    assert_eq!(
        codes(&report),
        [Code::MissingField, Code::UnknownSupplyDomain]
    );
}

#[test]
fn a_malformed_binding_still_counts_as_a_driver() {
    let report = rejected_after(|v| {
        v["bindings"][1] = json!({
            "direction": "l2e",
            "profile": "clk",
            "analog_nodes": ["clk_core", 3, "clk_core"],
            "bits": "2:0",
            "supply_domain": "core"
        });
    });
    assert_eq!(report.total, 4, "{}", report.to_json());
    for (code, path) in [
        (Code::MissingField, "bindings[1].digital_port"),
        (Code::InvalidType, "bindings[1].analog_nodes[1]"),
        (Code::DuplicateL2eDriver, "bindings[1].analog_nodes[0]"),
        (Code::DuplicateL2eDriver, "bindings[1].analog_nodes[2]"),
    ] {
        assert!(is_reported(&report, code, path), "{code} at {path}");
    }
}

#[test]
fn a_binding_is_checked_against_the_intact_parts_of_a_malformed_profile() {
    // The kind of `clk` is known, so the direction is still checked.
    let report = rejected_after(|v| {
        v["profiles"]["clk"]["v_low"] = json!("bad");
        v["bindings"][0]["direction"] = json!("e2l");
    });
    assert_eq!(codes(&report), [Code::InvalidType, Code::InvalidValue]);
    assert!(is_reported(
        &report,
        Code::InvalidValue,
        "bindings[0].direction"
    ));

    // The thresholds of `rx` are intact, so the mixed pair is still ordered
    // against the supply of its binding.
    let report = rejected_after(|v| {
        v["profiles"]["rx"]["v_il"] = json!(0.9);
        v["profiles"]["rx"]["t_glitch"] = json!(-5);
    });
    assert_eq!(
        codes(&report),
        [Code::NegativeTime, Code::ThresholdsUnordered]
    );
    assert!(is_reported(
        &report,
        Code::ThresholdsUnordered,
        "bindings[1].profile"
    ));

    // So are those of the receiver of a pin whose driver is malformed.
    let report = rejected_after(|v| {
        let pin = &mut v["profiles"]["pin"];
        pin["driver"]["c_load"] = json!("1p");
        pin["receiver"]["v_il"] = json!(0.9);
    });
    assert_eq!(
        codes(&report),
        [Code::InvalidType, Code::ThresholdsUnordered]
    );
    assert!(is_reported(
        &report,
        Code::ThresholdsUnordered,
        "bindings[2].profile"
    ));

    // A profile with no kind is still a declared profile.
    let report = rejected_after(|v| {
        v["profiles"]["clk"].as_object_mut().unwrap().remove("kind");
    });
    assert_eq!(codes(&report), [Code::MissingField]);
}

#[test]
fn a_missing_timescale_does_not_hide_the_other_errors() {
    let report = rejected_after(|v| {
        let root = v.as_object_mut().unwrap();
        root.remove("timescale");
        root.insert("stop_time".into(), json!(-1));
        v["profiles"]["clk"]["t_rise"] = json!(-1);
        v["profiles"]["clk"]["r_out_low"] = json!(-1.0);
        v["bindings"][0]["supply_domain"] = json!("vcx");
    });
    assert_eq!(report.total, 5, "{}", report.to_json());
    for (code, path) in [
        (Code::MissingField, "timescale"),
        (Code::NegativeTime, "stop_time"),
        (Code::NegativeTime, "profiles.clk.t_rise"),
        (Code::NegativeResistance, "profiles.clk.r_out_low"),
        (Code::UnknownSupplyDomain, "bindings[0].supply_domain"),
    ] {
        assert!(is_reported(&report, code, path), "{code} at {path}");
    }
}

/// The single-domain fixture, in raw text, with every run setting declared:
/// the precision, the two limits and a power-on value on each binding that
/// has a digital input.
fn with_run_settings(form: &str, text: &str) -> String {
    let (root, stop, input) = match form {
        "TOML" => (
            "precision = 0.5\nmax_initial_solves = 7\ncrossing_time_bound = 0.25\n",
            "stop_time = 1000",
            "power_on = \"1\"\n",
        ),
        _ => (
            "\"precision\": 0.5, \"max_initial_solves\": 7, \"crossing_time_bound\": 0.25, ",
            "\"stop_time\": 1000",
            "\"power_on\": \"1\", ",
        ),
    };
    let mut text = text.replacen(stop, &format!("{root}{stop}"), 1);
    for port in ["dut.u_adc.sample", "dut.u_io.pad0"] {
        let port = match form {
            "TOML" => format!("digital_port = \"{port}\""),
            _ => format!("\"digital_port\": \"{port}\""),
        };
        assert!(text.contains(&port));
        text = text.replace(&port, &format!("{input}{port}"));
    }
    text
}

#[test]
fn the_run_settings_parse_alike_in_both_forms() {
    let manifests = FORMS.map(|(form, text, parse)| {
        parse(&with_run_settings(form, text))
            .unwrap_or_else(|report| panic!("{form}: {}", report.to_json()))
    });
    assert_eq!(manifests[0], manifests[1]);
    let manifest = &manifests[0];
    assert_eq!(manifest.precision_fs.get(), 500);
    assert_eq!(manifest.max_initial_solves.get(), 7);
    assert_eq!(manifest.crossing_time_bound_fs.get(), 250);
    assert_eq!(manifest.options().precision_fs.get(), 500);
    assert_eq!(manifest.options().max_initial_solves.get(), 7);
    let power_on: Vec<_> = manifest.bindings.iter().map(|b| b.power_on).collect();
    assert_eq!(power_on, [Logic::X, Logic::One, Logic::One]);
}

#[test]
fn a_manifest_without_run_settings_keeps_the_defaults() {
    let manifest = accepted(SINGLE_DOMAIN_TOML);
    assert_eq!(manifest.options(), Options::default());
    assert_eq!(manifest.crossing_time_bound_fs.get(), 1_000);
    assert!(manifest.bindings.iter().all(|b| b.power_on == Logic::X));
}

#[test]
fn each_bad_run_setting_has_its_own_code() {
    // The fixture's unit is 1 ps, its stop time 1000, its filter 5 and its
    // grace time 200.
    let cases: [(&str, Value, Code, &str); 14] = [
        (
            "/stop_time",
            json!(1000.5),
            Code::StopTimeOffGrid,
            "stop_time",
        ),
        (
            "/profiles/rx/t_glitch",
            json!(5.5),
            Code::DurationOffGrid,
            "profiles.rx.t_glitch",
        ),
        (
            "/profiles/rx/t_x_grace",
            json!(200.5),
            Code::DurationOffGrid,
            "profiles.rx.t_x_grace",
        ),
        (
            "/profiles/pin/receiver/t_glitch",
            json!(0.5),
            Code::DurationOffGrid,
            "profiles.pin.receiver.t_glitch",
        ),
        (
            "/profiles/rx/delay",
            json!(0.5),
            Code::DurationOffGrid,
            "profiles.rx.delay",
        ),
        (
            "/profiles/pin/receiver/delay",
            json!(0.5),
            Code::DurationOffGrid,
            "profiles.pin.receiver.delay",
        ),
        ("/precision", json!(0), Code::ZeroPrecision, "precision"),
        ("/precision", json!(-1), Code::NegativeTime, "precision"),
        (
            "/max_initial_solves",
            json!(0),
            Code::ZeroSolveLimit,
            "max_initial_solves",
        ),
        (
            "/max_initial_solves",
            json!(1.5),
            Code::InvalidValue,
            "max_initial_solves",
        ),
        (
            "/max_initial_solves",
            json!(4_294_967_296_u64),
            Code::InvalidValue,
            "max_initial_solves",
        ),
        (
            "/crossing_time_bound",
            json!(0),
            Code::ZeroCrossingBound,
            "crossing_time_bound",
        ),
        (
            "/crossing_time_bound",
            json!(-1),
            Code::NegativeTime,
            "crossing_time_bound",
        ),
        (
            "/bindings/0/power_on",
            json!("0"),
            Code::PowerOnWithoutInput,
            "bindings[0].power_on",
        ),
    ];
    for (pointer, value, code, path) in cases {
        let report = rejected_after(|document| {
            // The fixture is on a 1 ps grid; an off-grid duration needs one.
            document["precision"] = json!(1);
            let (table, key) = pointer.rsplit_once('/').unwrap();
            document.pointer_mut(table).unwrap()[key] = value.clone();
        });
        assert_eq!(codes(&report), [code], "{pointer} = {value}");
        assert!(is_reported(&report, code, path), "{}", report.to_json());
    }

    let report = rejected_after(|document| document["bindings"][1]["power_on"] = json!("z"));
    assert_eq!(codes(&report), [Code::InvalidValue]);
    let report = rejected_after(|document| document["bindings"][1]["power_on"] = json!(1));
    assert_eq!(codes(&report), [Code::InvalidType]);
}

#[test]
fn grid_problems_are_reported_with_the_others() {
    let report = rejected_after(|document| {
        document["precision"] = json!(3);
        document["max_initial_solves"] = json!(0);
        document["bindings"][0]["supply_domain"] = json!("missing");
    });
    assert_eq!(
        codes(&report),
        [
            Code::DurationOffGrid,
            Code::DurationOffGrid,
            Code::StopTimeOffGrid,
            Code::UnknownSupplyDomain,
            Code::ZeroSolveLimit,
        ]
    );
}

#[test]
fn a_ramp_time_off_the_grid_is_accepted() {
    let manifest = accepted_after(|document| {
        document["precision"] = json!(5);
        document["profiles"]["clk"]["t_rise"] = json!(7);
        document["profiles"]["pin"]["driver"]["t_fall"] = json!(0.001);
    });
    assert_eq!(manifest.precision_fs.get(), 5_000);
}
