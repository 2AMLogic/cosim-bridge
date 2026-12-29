//! Supply-relative driver levels in the manifest and the boundary. The live
//! circuit behaviour is in `ngspice_supply_drivers.rs`.

use cosim_bridge::boundary::{Boundary, Port, PortDirection, Supply};
use cosim_bridge::connect::l2e::{self, Levels};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest, Profile};

const DRIVER: &str = "r_out_low = 1000\nr_out_high = 1000\nr_off = 1e9\nc_load = 0\n\
                      t_rise = 0\nt_fall = 0\n";

/// An `l2e` profile `p` and the driver of a `bidir` profile `q` with the
/// given levels, one binding each in domains `a` and `b`.
fn toml(v_low: &str, v_high: &str) -> String {
    format!(
        "timescale = \"1ns\"\nstop_time = 10\n\
         [[supply_domains]]\nname = \"a\"\nnominal_voltage = 1.0\nvdd_net = \"avdd\"\nvss_net = \"avss\"\n\
         [[supply_domains]]\nname = \"b\"\nnominal_voltage = 1.0\nvdd_net = \"bvdd\"\nvss_net = \"0\"\n\
         [profiles.p]\nkind = \"l2e\"\nv_low = {v_low}\nv_high = {v_high}\n{DRIVER}\
         [profiles.q]\nkind = \"bidir\"\nmode = \"tri_state\"\n\
         [profiles.q.driver]\nv_low = {v_low}\nv_high = {v_high}\n{DRIVER}\
         [profiles.q.receiver]\nv_il = 0.3\nv_ih = 0.7\nt_glitch = 0\n\
         [[bindings]]\ndigital_port = \"p\"\ndirection = \"l2e\"\nprofile = \"p\"\n\
         analog_node = \"x\"\nsupply_domain = \"a\"\n\
         [[bindings]]\ndigital_port = \"q\"\ndirection = \"bidir\"\nprofile = \"q\"\n\
         analog_node = \"y\"\nsupply_domain = \"b\"\n"
    )
}

/// The same document as JSON, with the levels spelled as JSON values.
fn json(v_low: &str, v_high: &str) -> String {
    let driver = format!(
        r#""v_low": {v_low}, "v_high": {v_high}, "r_out_low": 1000, "r_out_high": 1000,
           "r_off": 1e9, "c_load": 0, "t_rise": 0, "t_fall": 0"#
    );
    format!(
        r#"{{"timescale": "1ns", "stop_time": 10,
        "supply_domains": [
          {{"name": "a", "nominal_voltage": 1.0, "vdd_net": "avdd", "vss_net": "avss"}},
          {{"name": "b", "nominal_voltage": 1.0, "vdd_net": "bvdd", "vss_net": "0"}}],
        "profiles": {{
          "p": {{"kind": "l2e", {driver}}},
          "q": {{"kind": "bidir", "mode": "tri_state", "driver": {{{driver}}},
                "receiver": {{"v_il": 0.3, "v_ih": 0.7, "t_glitch": 0}}}}}},
        "bindings": [
          {{"digital_port": "p", "direction": "l2e", "profile": "p",
            "analog_node": "x", "supply_domain": "a"}},
          {{"digital_port": "q", "direction": "bidir", "profile": "q",
            "analog_node": "y", "supply_domain": "b"}}]}}"#
    )
}

fn diagnostics(text: &str) -> Vec<(String, String)> {
    Manifest::from_toml(text, Limits::default())
        .expect_err("the manifest should be rejected")
        .diagnostics
        .into_iter()
        .map(|d| (d.code.as_str().to_owned(), d.path))
        .collect()
}

#[test]
fn toml_and_json_accept_fixed_and_supply_relative_levels() {
    for (low, high, json_low, json_high, levels) in [
        ("0.25", "0.75", "0.25", "0.75", Levels::Volts),
        (
            "{ fixed = 0.25 }",
            "0.75",
            r#"{"fixed": 0.25}"#,
            "0.75",
            Levels::Volts,
        ),
        (
            "{ supply_relative = 0.25 }",
            "{ supply_relative = 0.75 }",
            r#"{"supply_relative": 0.25}"#,
            r#"{"supply_relative": 0.75}"#,
            Levels::SupplyFraction,
        ),
    ] {
        let manifest = Manifest::from_toml(&toml(low, high), Limits::default()).unwrap();
        let from_json = Manifest::from_json(&json(json_low, json_high), Limits::default()).unwrap();
        assert_eq!(manifest, from_json);
        let Profile::L2e(p) = &manifest.profiles["p"] else {
            panic!("p is l2e")
        };
        let Profile::Bidir(q) = &manifest.profiles["q"] else {
            panic!("q is bidir")
        };
        for driver in [p, &q.driver] {
            assert_eq!(
                (driver.levels, driver.v_low, driver.v_high),
                (levels, 0.25, 0.75)
            );
        }
    }
}

#[test]
fn bad_levels_have_stable_codes_and_paths() {
    let both = |code: &str, key: &str| {
        vec![
            (code.to_owned(), format!("profiles.p.{key}")),
            (code.to_owned(), format!("profiles.q.driver.{key}")),
        ]
    };
    let relative = |alpha: &str| format!("{{ supply_relative = {alpha} }}");
    for (low, high, expected) in [
        (
            "\"0\"".to_owned(),
            "1".to_owned(),
            both("invalid_type", "v_low"),
        ),
        (
            "0".to_owned(),
            relative("\"1\""),
            both("invalid_type", "v_high.supply_relative"),
        ),
        (
            "{}".to_owned(),
            "1".to_owned(),
            both("missing_field", "v_low"),
        ),
        (
            "{ fixed = 0, supply_relative = 0 }".to_owned(),
            "1".to_owned(),
            both("invalid_value", "v_low"),
        ),
        (
            relative("-0.1"),
            relative("1"),
            both("invalid_parameter", "v_low"),
        ),
        (
            relative("0"),
            relative("1.1"),
            both("invalid_parameter", "v_high"),
        ),
        (
            relative("0.5"),
            relative("0.5"),
            both("invalid_parameter", "v_high"),
        ),
        (
            relative("0.8"),
            relative("0.2"),
            both("invalid_parameter", "v_high"),
        ),
        // Mixed pairs are refused whatever they are at the nominal supply.
        (
            "0".to_owned(),
            relative("1"),
            both("invalid_parameter", "v_high"),
        ),
        (
            relative("0"),
            "1".to_owned(),
            both("invalid_parameter", "v_high"),
        ),
    ] {
        assert_eq!(diagnostics(&toml(&low, &high)), expected, "{low} {high}");
    }
}

fn boundary(v_low: &str, v_high: &str) -> Boundary {
    let manifest = Manifest::from_toml(&toml(v_low, v_high), Limits::default()).unwrap();
    let port = |name: &str, direction| Port {
        name: name.to_owned(),
        direction,
        width: 1,
    };
    Boundary::bind(
        &manifest,
        &[
            port("p", PortDirection::Output),
            port("q", PortDirection::Inout),
        ],
        &["x", "y"],
        Limits::default(),
    )
    .unwrap()
}

#[test]
fn the_boundary_resolves_each_driver_on_its_own_domain_at_the_sample() {
    let mut boundary = boundary("{ supply_relative = 0.25 }", "{ supply_relative = 0.75 }");
    assert!(boundary.needs_rails());
    let outputs = [Logic::One, Logic::Zero];
    let rails_required = |error| {
        assert_eq!(
            error,
            cosim_bridge::boundary::Error::Driver(l2e::Error::RailsRequired)
        );
    };
    // The calls that return stamps without rails apply nothing.
    rails_required(boundary.initialize_outputs(&outputs).unwrap_err());
    rails_required(boundary.apply_outputs(5, &outputs).unwrap_err());
    rails_required(boundary.stamps_at(0).unwrap_err());
    rails_required(boundary.stamps_on(0, 0, |_| {}).unwrap_err());
    boundary.initialize_drivers(&outputs).unwrap();

    let supply = |v_dd, v_ss| Supply { v_dd, v_ss };
    for (at, supplies, x, y) in [
        (0, [supply(5.0, 1.0), supply(2.0, 0.0)], 4.0, 0.5),
        (7, [supply(9.0, -3.0), supply(4.0, 0.0)], 6.0, 1.0),
    ] {
        let stamps = boundary.stamps_at_rails(at, &supplies).unwrap();
        assert_eq!((stamps.on(0)[0].voltage, stamps.on(1)[0].voltage), (x, y));
        let mut seen = Vec::new();
        boundary
            .stamps_on_rails(1, at, &supplies, |stamp| seen.push(stamp.voltage))
            .unwrap();
        assert_eq!(seen, [y]);
    }
    assert_eq!(boundary.drive_outputs(10, &[Logic::Zero; 2]), Ok(vec![10]));

    for bad in [
        supply(1.0, 1.0),
        supply(f64::NAN, 0.0),
        supply(1.0, f64::INFINITY),
    ] {
        assert_eq!(
            boundary.stamps_at_rails(10, &[bad, supply(1.0, 0.0)]),
            Err(cosim_bridge::boundary::Error::Driver(
                l2e::Error::InvalidRails
            ))
        );
    }
    assert!(boundary.stamps_at_rails(10, &[]).is_err());
}

#[test]
fn a_fixed_boundary_needs_no_rails_and_ignores_them() {
    let mut boundary = boundary("0.25", "0.75");
    assert!(!boundary.needs_rails());
    let stamps = boundary.initialize_outputs(&[Logic::One; 2]).unwrap();
    let unusable = Supply {
        v_dd: f64::NAN,
        v_ss: f64::NAN,
    };
    assert_eq!(boundary.stamps_at_rails(0, &[unusable; 2]), Ok(stamps));
}

#[test]
fn rail_current_is_a_boolean_of_supply_relative_drivers_alone() {
    let relative = |alpha: &str| format!("{{ supply_relative = {alpha} }}");
    let with = |text: String, value: &str| {
        text.replace(DRIVER, &format!("{DRIVER}rail_current = {value}\n"))
    };
    let draws = |manifest: &Manifest| {
        let Profile::L2e(p) = &manifest.profiles["p"] else {
            panic!("p is l2e")
        };
        let Profile::Bidir(q) = &manifest.profiles["q"] else {
            panic!("q is bidir")
        };
        [p.rail_current, q.driver.rail_current]
    };
    let text = toml(&relative("0"), &relative("1"));
    let absent = Manifest::from_toml(&text, Limits::default()).unwrap();
    assert_eq!(draws(&absent), [false; 2]);
    for (value, expected) in [("true", true), ("false", false)] {
        let manifest = Manifest::from_toml(&with(text.clone(), value), Limits::default()).unwrap();
        let document = json(r#"{"supply_relative": 0}"#, r#"{"supply_relative": 1}"#).replace(
            r#""t_fall": 0"#,
            &format!(r#""t_fall": 0, "rail_current": {value}"#),
        );
        let from_json = Manifest::from_json(&document, Limits::default()).unwrap();
        assert_eq!(manifest, from_json);
        assert_eq!(draws(&manifest), [expected; 2]);
    }
    let both = |code: &str| {
        vec![
            (code.to_owned(), "profiles.p.rail_current".to_owned()),
            (code.to_owned(), "profiles.q.driver.rail_current".to_owned()),
        ]
    };
    assert_eq!(diagnostics(&with(text, "1")), both("invalid_type"));
    for value in ["true", "false"] {
        assert_eq!(
            diagnostics(&with(toml("0", "1"), value)),
            both("invalid_parameter"),
            "{value}"
        );
    }
}
