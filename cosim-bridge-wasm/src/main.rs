//! WASI WebAssembly runner (`wasm32-wasip1`) for the `cosim-bridge` browser
//! workbench (`https://cosim.2amlogic.com/`).
//!
//! Reads a JSON [`SimRequest`] from standard input, validates the partition
//! manifest with [`cosim_bridge::manifest::Manifest`], binds accepted ones
//! with [`cosim_bridge::boundary::Boundary`] to the in-crate mixed-signal
//! test plant, advances [`cosim_bridge::scheduler::Coordinator`] in
//! conservative lockstep or speculative checkpoint-rollback mode behind
//! [`cosim_bridge::trace::{RecordingDigital, RecordingAnalog}`], and emits a
//! deterministic JSON [`SimResponse`] containing time-aligned 4-state VCD
//! lanes, analog waveforms, ERC diagnostics, and downloadable `trace.vcd` and
//! `trace.raw` artifacts.

#![forbid(unsafe_code)]

mod plant;

use std::io::{self, Read};
use std::process::ExitCode;

use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest, Report};
use cosim_bridge::scheduler::{Coordinator, Options};
use cosim_bridge::trace::{
    DigitalTrace, RawEncoding, RecordingAnalog, RecordingDigital, Timescale,
};
use plant::{
    build_plant, BuildError, LaneMeta, NodeWaveform, PlantOverrides, Scenario, PRECISION_FS,
};
use serde::{Deserialize, Serialize};

fn main() -> ExitCode {
    let mut input = String::new();
    if let Err(err) = io::stdin().read_to_string(&mut input) {
        eprintln!("[stdin] failed to read JSON request: {err}");
        return ExitCode::FAILURE;
    }
    match run_request_json(&input) {
        Ok(json) => {
            println!("{json}");
            ExitCode::SUCCESS
        }
        Err(err) => {
            eprintln!("{err}");
            ExitCode::FAILURE
        }
    }
}

fn default_format() -> String {
    "toml".to_owned()
}

fn default_scenario() -> String {
    "cmos_rc".to_owned()
}

fn default_true() -> bool {
    true
}

fn default_vcd_timescale() -> String {
    "1fs".to_owned()
}

#[derive(Debug, Deserialize)]
pub struct SimRequest {
    #[serde(default = "default_format")]
    pub manifest_format: String,
    pub manifest_text: String,
    #[serde(default = "default_scenario")]
    pub scenario: String,
    #[serde(default = "default_true")]
    pub speculative: bool,
    #[serde(default = "default_vcd_timescale")]
    pub vcd_timescale: String,
    #[serde(default)]
    pub plant: PlantOverrides,
}

#[derive(Debug, Serialize)]
pub struct SimResponse {
    pub status: &'static str,
    pub manifest_format: String,
    pub erc_report: Report,
    /// At most 1024 UTF-8 bytes before JSON escaping, including a trailing
    /// ellipsis if the diagnosis was truncated.
    pub runtime_error: Option<String>,
    pub simulation: Option<SimulationPayload>,
}

fn runtime_error(mut message: String) -> String {
    const LIMIT: usize = 1024;
    if message.len() > LIMIT {
        message.truncate(message.floor_char_boundary(LIMIT - '…'.len_utf8()));
        message.push('…');
    }
    message
}

#[derive(Debug, Serialize)]
pub struct SimulationPayload {
    pub stop_time_fs: u64,
    pub speculative: bool,
    pub supply_domains: Vec<DomainSummary>,
    pub coordinator: CoordinatorStats,
    pub trace_summary: TraceSummaryStats,
    pub digital_lanes: Vec<DigitalLane>,
    pub analog_nodes: Vec<NodeWaveform>,
    pub artifacts: BundleArtifacts,
}

#[derive(Debug, Serialize)]
pub struct DomainSummary {
    pub name: String,
    pub nominal_voltage: f64,
    pub vdd_net: String,
    pub vss_net: String,
}

#[derive(Debug, Serialize)]
pub struct CoordinatorStats {
    pub final_fs: u64,
    pub commits: usize,
    pub crossings: usize,
    /// Digital precision the coordinator ran on, in femtoseconds.
    pub precision_fs: u64,
    pub initial_solves: u32,
}

#[derive(Debug, Serialize)]
pub struct TraceSummaryStats {
    pub final_fs: u64,
    pub step_count: u64,
    pub breakpoint_count: u64,
    pub rollback_count: u64,
    pub vcd_timescale: &'static str,
    pub signal_count: u64,
    pub point_count: u64,
}

#[derive(Debug, Clone, Serialize)]
pub struct VcdTransition {
    pub tick_fs: u64,
    pub state: String,
}

#[derive(Debug, Serialize)]
pub struct DigitalLane {
    pub name: String,
    pub role: &'static str,
    pub width: usize,
    pub transitions: Vec<VcdTransition>,
}

#[derive(Debug, Serialize)]
pub struct BundleArtifacts {
    pub vcd: String,
    pub raw_ascii: String,
}

fn build_digital_lanes(
    trace: &DigitalTrace,
    metas: &[LaneMeta],
    timescale: Timescale,
) -> Result<Vec<DigitalLane>, String> {
    let signal_count = trace.signal_count();
    if signal_count != metas.len() {
        return Err(format!(
            "VCD signal count ({signal_count}) did not match lane metadata ({})",
            metas.len()
        ));
    }
    let mut lanes: Vec<DigitalLane> = metas
        .iter()
        .map(|m| DigitalLane {
            name: m.name.clone(),
            role: m.role,
            width: m.width,
            transitions: Vec::new(),
        })
        .collect();
    for (tick_fs, index, value) in trace.values() {
        let state = value
            .iter()
            .map(|bit| match bit {
                Logic::Zero => '0',
                Logic::One => '1',
                Logic::X => 'X',
                Logic::Z => 'Z',
            })
            .collect();
        lanes[index].transitions.push(VcdTransition {
            tick_fs: timescale.timestamp(tick_fs) * timescale.unit_fs(),
            state,
        });
    }
    Ok(lanes)
}

pub fn run_request(req: &SimRequest) -> Result<SimResponse, String> {
    let fmt_norm = req.manifest_format.trim().to_ascii_lowercase();
    let is_json = match fmt_norm.as_str() {
        "toml" => false,
        "json" => true,
        other => {
            return Err(format!(
                "unsupported `manifest_format` {other:?}; expected \"toml\" or \"json\""
            ));
        }
    };

    let limits = Limits::default();
    let parsed = if is_json {
        Manifest::from_json(&req.manifest_text, limits)
    } else {
        Manifest::from_toml(&req.manifest_text, limits)
    };

    let manifest = match parsed {
        Ok(m) => m,
        Err(report) => {
            return Ok(SimResponse {
                status: "erc_failed",
                manifest_format: fmt_norm,
                erc_report: report,
                runtime_error: None,
                simulation: None,
            });
        }
    };

    let clean_erc = Report {
        max_diagnostics: limits.max_diagnostics,
        total: 0,
        truncated: false,
        diagnostics: Vec::new(),
    };

    let vcd_timescale = match req.vcd_timescale.trim() {
        "1ps" => Timescale::Picosecond,
        _ => Timescale::Femtosecond,
    };

    let scenario = Scenario::parse(&req.scenario);
    let built = match build_plant(&manifest, scenario, req.speculative, req.plant, limits) {
        Ok(b) => b,
        Err(BuildError::Unsupported(message)) => {
            return Ok(SimResponse {
                status: "runtime_fault",
                manifest_format: fmt_norm,
                erc_report: clean_erc,
                runtime_error: Some(runtime_error(message)),
                simulation: None,
            });
        }
        Err(BuildError::Unbound(report)) => {
            return Ok(SimResponse {
                status: "erc_failed",
                manifest_format: fmt_norm,
                erc_report: report,
                runtime_error: None,
                simulation: None,
            });
        }
    };

    let out_refs: Vec<&str> = built.out_names.iter().map(String::as_str).collect();
    let in_refs: Vec<&str> = built.in_names.iter().map(String::as_str).collect();
    let power_on = built.analog.power_on_inputs().to_vec();

    let mut rec_digital =
        RecordingDigital::new(built.digital, &out_refs, &in_refs).map_err(|e| e.to_string())?;
    let mut rec_analog = RecordingAnalog::new(built.analog).map_err(|e| e.to_string())?;

    // The plant's stimulus is laid out in femtoseconds, so the coordinator
    // runs the digital side on that grid; the limit on initial-state solves
    // and the power-on values are the manifest's own.
    let mut coordinator = Coordinator::new(Options {
        precision_fs: PRECISION_FS,
        max_initial_solves: manifest.max_initial_solves,
    })
    .with_power_on(&power_on);
    let run_summary =
        match coordinator.run_to(&mut rec_digital, &mut rec_analog, manifest.stop_time_fs) {
            Ok(s) => s,
            Err(err) => {
                return Ok(SimResponse {
                    status: "runtime_fault",
                    manifest_format: fmt_norm,
                    erc_report: clean_erc,
                    runtime_error: Some(runtime_error(err.to_string())),
                    simulation: None,
                });
            }
        };

    let (_, digital_trace) = rec_digital.finish().map_err(|e| e.to_string())?;
    let (analog_plant, analog_trace) = rec_analog.finish().map_err(|e| e.to_string())?;

    let final_fs = run_summary
        .final_fs
        .max(analog_trace.now_fs())
        .max(digital_trace.last_fs());

    let mut vcd_bytes = Vec::new();
    digital_trace
        .write_vcd(&mut vcd_bytes, vcd_timescale, final_fs)
        .map_err(|e| e.to_string())?;
    let vcd_text = String::from_utf8(vcd_bytes).map_err(|e| e.to_string())?;

    let mut raw_ascii_bytes = Vec::new();
    analog_trace
        .write_raw(&mut raw_ascii_bytes, RawEncoding::Ascii)
        .map_err(|e| e.to_string())?;
    let raw_ascii = String::from_utf8(raw_ascii_bytes).map_err(|e| e.to_string())?;

    let digital_lanes = build_digital_lanes(&digital_trace, &built.lane_metas, vcd_timescale)?;
    let analog_nodes = analog_plant.build_node_waveforms(&analog_trace);

    let supply_domains = manifest
        .supply_domains
        .iter()
        .map(|d| DomainSummary {
            name: d.name.clone(),
            nominal_voltage: d.nominal_voltage,
            vdd_net: d.vdd_net.clone(),
            vss_net: d.vss_net.clone(),
        })
        .collect();

    Ok(SimResponse {
        status: "ok",
        manifest_format: fmt_norm,
        erc_report: clean_erc,
        runtime_error: None,
        simulation: Some(SimulationPayload {
            stop_time_fs: manifest.stop_time_fs,
            speculative: req.speculative,
            supply_domains,
            coordinator: CoordinatorStats {
                final_fs: run_summary.final_fs,
                commits: run_summary.commits,
                crossings: run_summary.crossings,
                precision_fs: PRECISION_FS.get(),
                initial_solves: run_summary.initial_solves,
            },
            trace_summary: TraceSummaryStats {
                final_fs,
                step_count: analog_trace.step_count(),
                breakpoint_count: analog_trace.breakpoint_count(),
                rollback_count: analog_trace.rollback_count(),
                vcd_timescale: vcd_timescale.as_str(),
                signal_count: digital_trace.signal_count() as u64,
                point_count: analog_trace.point_count() as u64,
            },
            digital_lanes,
            analog_nodes,
            artifacts: BundleArtifacts {
                vcd: vcd_text,
                raw_ascii,
            },
        }),
    })
}

pub fn run_request_json(stdin_text: &str) -> Result<String, String> {
    let req: SimRequest =
        serde_json::from_str(stdin_text).map_err(|e| format!("[request] invalid JSON: {e}"))?;
    let resp = run_request(&req)?;
    serde_json::to_string(&resp).map_err(|e| format!("[response] serialization error: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use cosim_bridge::manifest::{Code, REPORT_SCHEMA};

    const PRESET_CMOS_RC_TOML: &str = r#"
timescale = "1ps"
stop_time = 6000

[[supply_domains]]
name = "core"
nominal_voltage = 1.8
vdd_net = "VDD"
vss_net = "VSS"

[profiles.cmos_drv]
kind = "l2e"
v_low = 0.0
v_high = 1.8
r_out_low = 350.0
r_out_high = 400.0
r_off = 1.0e9
c_load = 1.2e-12
t_rise = 180
t_fall = 140
x_policy = "mid_rail"

[profiles.schmitt_rx]
kind = "e2l"
v_il = { supply_relative = 0.33 }
v_ih = { supply_relative = 0.67 }
t_glitch = 20
t_x_grace = 600

[[bindings]]
digital_port = "dut.u_clk.drv"
direction = "l2e"
profile = "cmos_drv"
analog_node = "rc_node"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_rx.sense"
direction = "e2l"
profile = "schmitt_rx"
analog_node = "rc_node"
supply_domain = "core"
"#;

    const PRESET_RAIL_RINGING_TOML: &str = r#"
timescale = "1ps"
stop_time = 6000

[[supply_domains]]
name = "core"
nominal_voltage = 1.8
vdd_net = "VDD"
vss_net = "VSS"

[profiles.ring_tx]
kind = "l2e"
v_low = 0.0
v_high = 1.8
r_out_low = 180.0
r_out_high = 180.0
r_off = 1.0e9
c_load = 8.0e-13
t_rise = 120
t_fall = 100
x_policy = "mid_rail"

[profiles.hyst_rx]
kind = "e2l"
v_il = { supply_relative = 0.30 }
v_ih = { supply_relative = 0.70 }
t_glitch = 40
t_x_grace = 320

[[bindings]]
digital_port = "dut.u_tx.drv"
direction = "l2e"
profile = "ring_tx"
analog_node = "ring_bus"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_rx.clean"
direction = "e2l"
profile = "hyst_rx"
analog_node = "ring_bus"
supply_domain = "core"
"#;

    const PRESET_BIDIR_I2C_TOML: &str = r#"
timescale = "1ps"
stop_time = 8000

[[supply_domains]]
name = "io"
nominal_voltage = 3.3
vdd_net = "VDDIO"
vss_net = "VSSIO"

[profiles.i2c_sda]
kind = "bidir"
mode = "open_drain"

[profiles.i2c_sda.driver]
v_low = 0.0
v_high = 3.3
r_out_low = 65.0
r_out_high = 65.0
r_off = 1.0e9
c_load = 6.0e-13
t_rise = 60
t_fall = 40
x_policy = "hold_previous"

[profiles.i2c_sda.receiver]
v_il = { supply_relative = 0.30 }
v_ih = { supply_relative = 0.70 }
t_glitch = 30
t_x_grace = 450

[[bindings]]
digital_port = "dut.u_i2c.sda"
direction = "bidir"
profile = "i2c_sda"
analog_node = "sda"
supply_domain = "io"
"#;

    const PRESET_ERC_MISMATCH_TOML: &str = r#"
timescale = "1ps"
stop_time = 6000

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

[profiles.pll_lock_drv]
kind = "l2e"
v_low = 1.2
v_high = 0.0
r_out_low = 120.0
r_out_high = 120.0
r_off = 1.0e9
c_load = 5.0e-13
t_rise = 90
t_fall = 80
x_policy = "hold_previous"

[profiles.io_ref_rx]
kind = "e2l"
v_il = { fixed = 0.9 }
v_ih = { supply_relative = 0.50 }
t_glitch = 25
t_x_grace = 400

[profiles.cal_trim_drv]
kind = "l2e"
v_low = 0.0
v_high = 3.3
r_out_low = 150.0
r_out_high = 150.0
r_off = 1.0e9
c_load = 6.0e-13
t_rise = 120
t_fall = 120

[[bindings]]
digital_port = "dut.u_pll.lock"
direction = "l2e"
profile = "pll_lock_drv"
analog_node = "pll_lock_net"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_io.sense_err"
direction = "e2l"
profile = "io_ref_rx"
analog_node = "vctrl_cal"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_cal.trim_a"
direction = "l2e"
profile = "cal_trim_drv"
analog_node = "vctrl_cal"
supply_domain = "io"

[[bindings]]
digital_port = "dut.u_cal.trim_b"
direction = "l2e"
profile = "cal_trim_drv"
analog_node = "vctrl_cal"
supply_domain = "io"
"#;

    const PRESET_E2L_ONLY_TOML: &str = r#"
timescale = "1ps"
stop_time = 6000

[[supply_domains]]
name = "io"
nominal_voltage = 3.3
vdd_net = "VDDIO"
vss_net = "VSSIO"

[profiles.e2l_only_rx]
kind = "e2l"
v_il = { supply_relative = 0.30 }
v_ih = { supply_relative = 0.70 }
t_glitch = 25
t_x_grace = 400

[[bindings]]
digital_port = "dut.u_rx.sense"
direction = "e2l"
profile = "e2l_only_rx"
analog_node = "undriven_net"
supply_domain = "io"
"#;

    fn req(scenario: &str, toml: &str, speculative: bool) -> SimRequest {
        SimRequest {
            manifest_format: "toml".to_owned(),
            manifest_text: toml.to_owned(),
            scenario: scenario.to_owned(),
            speculative,
            vcd_timescale: "1fs".to_owned(),
            plant: PlantOverrides::default(),
        }
    }

    #[test]
    fn comparators_delays_and_reference_nodes_are_rejected_not_ignored() {
        let band = "v_ih = { supply_relative = 0.67 }";
        for (old, new, what) in [
            (band, "v_ih = { supply_relative = 0.33 }", "comparator"),
            ("t_glitch = 20", "t_glitch = 20\ndelay = 1", "`delay`"),
            (
                "profile = \"schmitt_rx\"",
                "profile = \"schmitt_rx\"\nreference_node = \"gnd_sense\"",
                "reference node",
            ),
        ] {
            assert!(PRESET_CMOS_RC_TOML.contains(old));
            let toml = PRESET_CMOS_RC_TOML.replace(old, new);
            let response = run_request(&req("cmos_rc", &toml, false)).unwrap();
            assert_eq!(response.status, "runtime_fault", "{what}");
            let error = response.runtime_error.unwrap();
            assert!(
                error.contains(what) && error.contains("not supported"),
                "{error}"
            );
            assert!(response.simulation.is_none());
        }
    }

    #[test]
    fn supply_relative_driver_levels_are_rejected_not_ignored() {
        let fixed = "v_low = 0.0\nv_high = 1.8";
        assert!(PRESET_CMOS_RC_TOML.contains(fixed));
        let toml = PRESET_CMOS_RC_TOML.replace(
            fixed,
            "v_low = { supply_relative = 0 }\nv_high = { supply_relative = 1 }",
        );
        let response = run_request(&req("cmos_rc", &toml, false)).unwrap();
        assert_eq!(response.status, "runtime_fault");
        let error = response.runtime_error.unwrap();
        assert!(
            error.contains("supply-relative driver") && error.contains("not supported"),
            "{error}"
        );
        assert!(response.simulation.is_none());
    }

    #[test]
    fn preset_cmos_rc_speculative_and_conservative_produce_identical_bundles() {
        let spec = run_request(&req("cmos_rc", PRESET_CMOS_RC_TOML, true)).unwrap();
        let cons = run_request(&req("cmos_rc", PRESET_CMOS_RC_TOML, false)).unwrap();
        assert_eq!(spec.status, "ok");
        assert_eq!(cons.status, "ok");

        let s_sim = spec.simulation.unwrap();
        let c_sim = cons.simulation.unwrap();

        assert!(s_sim.trace_summary.rollback_count > 0);
        assert_eq!(c_sim.trace_summary.rollback_count, 0);
        assert!(s_sim.trace_summary.breakpoint_count >= 8);
        assert_eq!(s_sim.artifacts.vcd, c_sim.artifacts.vcd);
        assert_eq!(s_sim.artifacts.raw_ascii, c_sim.artifacts.raw_ascii);

        let rx_lane = s_sim
            .digital_lanes
            .iter()
            .find(|l| l.name == "dut.u_rx.sense")
            .unwrap();
        let states: Vec<&str> = rx_lane
            .transitions
            .iter()
            .map(|t| t.state.as_str())
            .collect();
        assert_eq!(states, ["X", "0", "1", "0", "1", "0"]);
    }

    #[test]
    fn preset_rail_ringing_filters_crosstalk_spike_and_emits_x_grace_window() {
        let spec = run_request(&req("rail_ringing", PRESET_RAIL_RINGING_TOML, true)).unwrap();
        let cons = run_request(&req("rail_ringing", PRESET_RAIL_RINGING_TOML, false)).unwrap();
        assert_eq!(spec.status, "ok");
        let s_sim = spec.simulation.unwrap();
        let c_sim = cons.simulation.unwrap();
        assert_eq!(s_sim.artifacts.vcd, c_sim.artifacts.vcd);
        assert_eq!(s_sim.artifacts.raw_ascii, c_sim.artifacts.raw_ascii);
        assert!(s_sim.trace_summary.rollback_count > 0);

        let rx_lane = s_sim
            .digital_lanes
            .iter()
            .find(|l| l.name == "dut.u_rx.clean")
            .unwrap();
        let states: Vec<&str> = rx_lane
            .transitions
            .iter()
            .map(|t| t.state.as_str())
            .collect();
        // Startup X -> 0 -> 1 (ringing rejected!) -> 0 (spike at 3150 ps rejected!) -> X (mid-rail grace expiry!) -> 1
        assert_eq!(states, ["X", "0", "1", "0", "X", "1"]);

        // Lowering `t_glitch` from 40 ps to 10 ps lets the 3150 ps crosstalk spike break through!
        let low_glitch_toml = PRESET_RAIL_RINGING_TOML.replace("t_glitch = 40", "t_glitch = 10");
        let spike_leaked = run_request(&req("rail_ringing", &low_glitch_toml, true))
            .unwrap()
            .simulation
            .unwrap();
        let leaked_lane = spike_leaked
            .digital_lanes
            .iter()
            .find(|l| l.name == "dut.u_rx.clean")
            .unwrap();
        let leaked_states: Vec<&str> = leaked_lane
            .transitions
            .iter()
            .map(|t| t.state.as_str())
            .collect();
        assert_eq!(leaked_states, ["X", "0", "1", "0", "1", "0", "X", "1"]);
    }

    #[test]
    fn preset_bidir_i2c_exercises_all_four_logic_states_and_open_drain_contention() {
        let spec = run_request(&req("bidir_i2c", PRESET_BIDIR_I2C_TOML, true)).unwrap();
        let cons = run_request(&req("bidir_i2c", PRESET_BIDIR_I2C_TOML, false)).unwrap();
        assert_eq!(spec.status, "ok");
        let s_sim = spec.simulation.unwrap();
        let c_sim = cons.simulation.unwrap();
        assert_eq!(s_sim.artifacts.vcd, c_sim.artifacts.vcd);
        assert_eq!(s_sim.artifacts.raw_ascii, c_sim.artifacts.raw_ascii);

        let drv_lane = s_sim
            .digital_lanes
            .iter()
            .find(|l| l.name == "dut.u_i2c.sda.drv")
            .unwrap();
        let drv_states: Vec<&str> = drv_lane
            .transitions
            .iter()
            .map(|t| t.state.as_str())
            .collect();
        assert_eq!(drv_states, ["Z", "0", "1", "Z"]);

        let obs_lane = s_sim
            .digital_lanes
            .iter()
            .find(|l| l.name == "dut.u_i2c.sda.obs")
            .unwrap();
        let obs_states: Vec<&str> = obs_lane
            .transitions
            .iter()
            .map(|t| t.state.as_str())
            .collect();
        // Startup X -> 1 (pulled high) -> 0 (controller START) -> 1 (passive release)
        // -> 0 (peripheral ACK while controller intent=1!) -> X (contention grace expiry!) -> 1 (bus freed)
        assert_eq!(obs_states, ["X", "1", "0", "1", "0", "X", "1"]);
    }

    #[test]
    fn preset_erc_mismatch_reports_three_structured_diagnostics_and_simulates_when_repaired() {
        let failed = run_request(&req("erc_mismatch", PRESET_ERC_MISMATCH_TOML, true)).unwrap();
        assert_eq!(failed.status, "erc_failed");
        assert!(failed.simulation.is_none());

        let report = failed.erc_report;
        assert_eq!(report.total, 3);
        let codes: Vec<Code> = report.diagnostics.iter().map(|d| d.code).collect();
        assert_eq!(
            codes,
            vec![
                Code::DuplicateL2eDriver,
                Code::InvalidParameter,
                Code::ThresholdsUnordered,
            ]
        );

        let repaired = PRESET_ERC_MISMATCH_TOML
            .replace("v_low = 1.2\nv_high = 0.0", "v_low = 0.0\nv_high = 1.2")
            .replace(
                "analog_node = \"vctrl_cal\"\nsupply_domain = \"core\"",
                "analog_node = \"vctrl_cal\"\nsupply_domain = \"io\"",
            )
            .replace(
                "digital_port = \"dut.u_cal.trim_b\"\ndirection = \"l2e\"\nprofile = \"cal_trim_drv\"\nanalog_node = \"vctrl_cal\"",
                "digital_port = \"dut.u_cal.trim_b\"\ndirection = \"l2e\"\nprofile = \"cal_trim_drv\"\nanalog_node = \"vctrl_cal_b\"",
            );
        let ok_resp = run_request(&req("erc_mismatch", &repaired, true)).unwrap();
        assert_eq!(ok_resp.status, "ok");
        let clean = ok_resp.erc_report;
        assert_eq!(clean.max_diagnostics, report.max_diagnostics);
        assert_eq!(clean.total, 0);
        assert!(!clean.truncated);
        assert!(clean.diagnostics.is_empty());
        let sim = ok_resp.simulation.unwrap();
        assert_eq!(sim.analog_nodes.len(), 3);
    }

    #[test]
    fn a_driverless_node_reports_its_sweep_as_driver_current() {
        let spec = run_request(&req("custom", PRESET_E2L_ONLY_TOML, true)).unwrap();
        let cons = run_request(&req("custom", PRESET_E2L_ONLY_TOML, false)).unwrap();
        assert_eq!(spec.status, "ok");
        let s_sim = spec.simulation.unwrap();
        let c_sim = cons.simulation.unwrap();
        assert_eq!(s_sim.artifacts.vcd, c_sim.artifacts.vcd);
        assert_eq!(s_sim.artifacts.raw_ascii, c_sim.artifacts.raw_ascii);

        assert_eq!(s_sim.analog_nodes.len(), 1);
        let node = &s_sim.analog_nodes[0];
        assert_eq!(node.name, "undriven_net");
        assert!(node.r_pull_ohm.is_none());
        assert_eq!(node.v_node.len(), node.v_drv.len());
        assert_eq!(node.i_drv_ma.len(), node.v_drv.len());

        let v_drv_min = node.v_drv.iter().copied().fold(f64::MAX, f64::min);
        let v_drv_max = node.v_drv.iter().copied().fold(0.0_f64, f64::max);
        assert!(v_drv_min < 0.05 * node.v_dd, "v_drv_min={v_drv_min}");
        assert!(v_drv_max > 0.95 * node.v_dd, "v_drv_max={v_drv_max}");

        let g_syn = 1.0 / 200.0;
        for ((i_ma, v_drv), v_pin) in node.i_drv_ma.iter().zip(&node.v_drv).zip(&node.v_node) {
            let expected_ma = g_syn * (v_drv - v_pin) * 1.0e3;
            assert!(
                (i_ma - expected_ma).abs() < 1.0e-9,
                "i_drv_ma={i_ma} expected={expected_ma}"
            );
        }
        assert!(node.i_drv_ma.iter().any(|i| i.abs() > 1.0e-3));
    }

    #[test]
    fn json_manifest_and_fault_x_policy_are_handled_deterministically() {
        let json_manifest = r#"{
          "timescale": "1ps",
          "stop_time": 6000,
          "supply_domains": [
            { "name": "core", "nominal_voltage": 1.8, "vdd_net": "VDD", "vss_net": "VSS" }
          ],
          "profiles": {
            "cmos_drv": {
              "kind": "l2e",
              "v_low": 0.0,
              "v_high": 1.8,
              "r_out_low": 350.0,
              "r_out_high": 400.0,
              "r_off": 1.0e9,
              "c_load": 1.2e-12,
              "t_rise": 180,
              "t_fall": 140,
              "x_policy": "mid_rail"
            },
            "schmitt_rx": {
              "kind": "e2l",
              "v_il": { "supply_relative": 0.33 },
              "v_ih": { "supply_relative": 0.67 },
              "t_glitch": 20,
              "t_x_grace": 600
            }
          },
          "bindings": [
            {
              "digital_port": "dut.u_clk.drv",
              "direction": "l2e",
              "profile": "cmos_drv",
              "analog_node": "rc_node",
              "supply_domain": "core"
            },
            {
              "digital_port": "dut.u_rx.sense",
              "direction": "e2l",
              "profile": "schmitt_rx",
              "analog_node": "rc_node",
              "supply_domain": "core"
            }
          ]
        }"#;
        let json_req = SimRequest {
            manifest_format: "json".to_owned(),
            manifest_text: json_manifest.to_owned(),
            scenario: "cmos_rc".to_owned(),
            speculative: true,
            vcd_timescale: "1fs".to_owned(),
            plant: PlantOverrides::default(),
        };
        let toml_sim = run_request(&req("cmos_rc", PRESET_CMOS_RC_TOML, true))
            .unwrap()
            .simulation
            .unwrap();
        let json_sim = run_request(&json_req).unwrap().simulation.unwrap();
        assert_eq!(toml_sim.artifacts.vcd, json_sim.artifacts.vcd);
        assert_eq!(toml_sim.artifacts.raw_ascii, json_sim.artifacts.raw_ascii);

        let fault_toml =
            PRESET_RAIL_RINGING_TOML.replace("x_policy = \"mid_rail\"", "x_policy = \"fault\"");
        let fault_resp = run_request(&req("rail_ringing", &fault_toml, true)).unwrap();
        assert_eq!(fault_resp.status, "runtime_fault");
        assert!(fault_resp
            .runtime_error
            .unwrap()
            .contains("unknown logic value under the fault policy"));
    }

    #[test]
    fn runtime_diagnoses_are_bounded_in_json() {
        let long = "x".repeat(2048);
        let manifest = PRESET_RAIL_RINGING_TOML
            .replace("x_policy = \"mid_rail\"", "x_policy = \"fault\"")
            .replace("dut.u_tx.drv", &long);
        let request = serde_json::json!({"manifest_text": manifest, "scenario": "rail_ringing"});
        let json = run_request_json(&request.to_string()).unwrap();
        let response: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(response["status"], "runtime_fault");
        assert!(response["simulation"].is_null());
        let message = response["runtime_error"].as_str().unwrap();
        assert!(message.contains("last committed tick"), "{message}");
        assert!(message.contains("unknown logic value"), "{message}");
        assert_eq!(message.len(), 1024);
        assert!(message.ends_with('…'));

        // A cut inside a multibyte character shortens to its start.
        let prefix = "a".repeat(1020);
        assert_eq!(runtime_error(format!("{prefix}λabc")), format!("{prefix}…"));
        assert_eq!(runtime_error(format!("{prefix}λλ")), format!("{prefix}λλ"));
    }

    #[test]
    fn picosecond_lanes_place_each_change_at_its_vcd_timestamp() {
        let fs_sim = run_request(&req("cmos_rc", PRESET_CMOS_RC_TOML, true))
            .unwrap()
            .simulation
            .unwrap();
        let mut ps_req = req("cmos_rc", PRESET_CMOS_RC_TOML, true);
        ps_req.vcd_timescale = "1ps".to_owned();
        let ps_sim = run_request(&ps_req).unwrap().simulation.unwrap();
        assert_eq!(fs_sim.trace_summary.vcd_timescale, "1fs");
        assert_eq!(ps_sim.trace_summary.vcd_timescale, "1ps");
        assert_ne!(fs_sim.artifacts.vcd, ps_sim.artifacts.vcd);
        assert_eq!(fs_sim.artifacts.raw_ascii, ps_sim.artifacts.raw_ascii);

        let ps = Timescale::Picosecond;
        let mut off_grid = 0;
        assert_eq!(fs_sim.digital_lanes.len(), ps_sim.digital_lanes.len());
        for (fs_lane, ps_lane) in fs_sim.digital_lanes.iter().zip(&ps_sim.digital_lanes) {
            assert_eq!(fs_lane.name, ps_lane.name);
            assert_eq!(fs_lane.role, ps_lane.role);
            assert_eq!(fs_lane.width, ps_lane.width);
            assert_eq!(fs_lane.transitions.len(), ps_lane.transitions.len());
            for (fs_change, ps_change) in fs_lane.transitions.iter().zip(&ps_lane.transitions) {
                assert_eq!(fs_change.state, ps_change.state);
                assert_eq!(
                    ps_change.tick_fs,
                    ps.timestamp(fs_change.tick_fs) * ps.unit_fs()
                );
                off_grid += usize::from(fs_change.tick_fs % ps.unit_fs() != 0);
            }
        }
        assert!(off_grid > 0, "no change tested the rounding");
        assert_eq!(fs_sim.analog_nodes.len(), ps_sim.analog_nodes.len());
        for (fs_node, ps_node) in fs_sim.analog_nodes.iter().zip(&ps_sim.analog_nodes) {
            assert_eq!(fs_node.ticks_fs, ps_node.ticks_fs);
            assert_eq!(fs_node.v_node, ps_node.v_node);
        }
    }

    fn lane<'a>(sim: &'a SimulationPayload, name: &str) -> &'a DigitalLane {
        sim.digital_lanes.iter().find(|l| l.name == name).unwrap()
    }

    #[test]
    fn binder_rejections_reach_the_workbench_as_diagnostics() {
        let receiver = "digital_port = \"dut.u_rx.sense\"\ndirection = \"e2l\"\nprofile = \"schmitt_rx\"\nanalog_node = \"rc_node\"";
        for (replacement, code, path) in [
            (
                "digital_port = \"dut.u_clk.drv\"\ndirection = \"l2e\"\nprofile = \"cmos_drv\"\nanalog_node = \"rc_node2\"",
                Code::DuplicateBit,
                "bindings[1].digital_port",
            ),
            (
                "digital_port = \"dut.u_clk.drv\"\ndirection = \"e2l\"\nprofile = \"schmitt_rx\"\nanalog_node = \"rc_node\"",
                Code::PortDirection,
                "bindings[1].direction",
            ),
            (
                "digital_port = \"dut u_rx sense\"\ndirection = \"e2l\"\nprofile = \"schmitt_rx\"\nanalog_node = \"rc_node\"",
                Code::UnrecordableName,
                "bindings[1].digital_port",
            ),
        ] {
            assert!(PRESET_CMOS_RC_TOML.contains(receiver));
            let toml = PRESET_CMOS_RC_TOML.replace(receiver, replacement);
            let response = run_request(&req("cmos_rc", &toml, true)).unwrap();
            assert_eq!(response.status, "erc_failed", "{code}");
            assert!(response.runtime_error.is_none(), "{code}");
            assert!(response.simulation.is_none(), "{code}");
            let json = serde_json::to_value(&response).unwrap();
            assert_eq!(json["erc_report"]["schema"], REPORT_SCHEMA);
            assert_eq!(json["erc_report"]["total"], 1, "{code}");
            assert_eq!(json["erc_report"]["diagnostics"][0]["code"], code.as_str());
            assert_eq!(json["erc_report"]["diagnostics"][0]["path"], path);
        }
    }

    #[test]
    fn the_plants_own_signal_names_yield_to_the_boundarys() {
        let sense = r#"
[profiles.sense]
kind = "e2l"
v_il = { supply_relative = 0.30 }
v_ih = { supply_relative = 0.70 }
t_glitch = 30
t_x_grace = 450

[[bindings]]
digital_port = "periph_bus"
direction = "e2l"
profile = "sense"
analog_node = "sda"
supply_domain = "io"
"#;
        let cmos: [(&str, &str); 3] = [
            ("dut.u_clk.drv", "l2e_out"),
            ("rx_edges", "e2l_in"),
            ("rx_edges_2", "internal"),
        ];
        let ringing: [(&str, &str); 4] = [
            ("dut.u_tx.drv", "l2e_out"),
            ("xtalk_spike", "e2l_in"),
            ("rx_edges", "internal"),
            ("xtalk_spike_2", "internal"),
        ];
        let i2c: [(&str, &str); 5] = [
            ("dut.u_i2c.sda.drv", "bidir_intent"),
            ("dut.u_i2c.sda.obs", "bidir_obs"),
            ("periph_bus", "e2l_in"),
            ("rx_edges", "internal"),
            ("periph_bus_2", "internal"),
        ];
        for (scenario, toml, expected) in [
            (
                "cmos_rc",
                PRESET_CMOS_RC_TOML.replace("dut.u_rx.sense", "rx_edges"),
                &cmos[..],
            ),
            (
                "rail_ringing",
                PRESET_RAIL_RINGING_TOML.replace("dut.u_rx.clean", "xtalk_spike"),
                &ringing[..],
            ),
            (
                "bidir_i2c",
                format!("{PRESET_BIDIR_I2C_TOML}{sense}"),
                &i2c[..],
            ),
        ] {
            let response = run_request(&req(scenario, &toml, true)).unwrap();
            assert_eq!(response.status, "ok", "{expected:?}");
            let sim = response.simulation.unwrap();
            let lanes: Vec<(&str, &str)> = sim
                .digital_lanes
                .iter()
                .map(|lane| (lane.name.as_str(), lane.role))
                .collect();
            assert_eq!(lanes, expected);
            assert!(sim
                .digital_lanes
                .iter()
                .all(|lane| !lane.transitions.is_empty()));
        }
    }

    #[test]
    fn run_settings_are_honoured_or_rejected_and_never_ignored() {
        let plain = run_request(&req("cmos_rc", PRESET_CMOS_RC_TOML, true))
            .unwrap()
            .simulation
            .unwrap();
        let with = |line: &str| {
            PRESET_CMOS_RC_TOML.replacen(
                "stop_time = 6000",
                &format!("{line}\nstop_time = 6000"),
                1,
            )
        };

        // The stimulus is laid out in femtoseconds, so a coarser grid is
        // refused rather than dropped.
        let coarse = run_request(&req("cmos_rc", &with("precision = 0.01"), true)).unwrap();
        assert_eq!(coarse.status, "runtime_fault");
        assert!(coarse.simulation.is_none());
        let error = coarse.runtime_error.unwrap();
        assert!(
            error.contains("`precision`") && error.contains("not supported"),
            "{error}"
        );

        // A declared 1 fs grid, a solve limit and a crossing-time bound are
        // kept, and none moves a waveform: the search refines every crossing
        // to 1 fs, which meets every bound a manifest can declare.
        for line in [
            "precision = 0.001",
            "max_initial_solves = 1",
            "crossing_time_bound = 0.5",
        ] {
            let sim = run_request(&req("cmos_rc", &with(line), true))
                .unwrap()
                .simulation
                .expect(line);
            assert_eq!(sim.artifacts.vcd, plain.artifacts.vcd, "{line}");
            assert_eq!(sim.artifacts.raw_ascii, plain.artifacts.raw_ascii, "{line}");
            assert_eq!(sim.coordinator.precision_fs, 1, "{line}");
            assert_eq!(sim.coordinator.initial_solves, 1, "{line}");
        }
    }

    #[test]
    fn a_power_on_value_is_what_the_design_first_settles_on() {
        for (scenario, toml, port, lane_name) in [
            (
                "cmos_rc",
                PRESET_CMOS_RC_TOML,
                "dut.u_rx.sense",
                "dut.u_rx.sense",
            ),
            (
                "bidir_i2c",
                PRESET_BIDIR_I2C_TOML,
                "dut.u_i2c.sda",
                "dut.u_i2c.sda.obs",
            ),
        ] {
            let undeclared = run_request(&req(scenario, toml, true))
                .unwrap()
                .simulation
                .unwrap();
            let shown = |sim: &SimulationPayload| {
                lane(sim, lane_name)
                    .transitions
                    .iter()
                    .map(|t| (t.tick_fs, t.state.clone()))
                    .collect::<Vec<_>>()
            };
            assert_eq!(shown(&undeclared)[0], (0, "X".to_owned()), "{scenario}");
            assert!(shown(&undeclared)[1].0 > 0, "{scenario}");

            for (declared, state) in [("\"1\"", "1"), ("\"0\"", "0")] {
                let what = format!("{scenario} with power_on = {declared}");
                let binding = format!("digital_port = \"{port}\"");
                assert!(toml.contains(&binding));
                let toml = toml.replace(&binding, &format!("power_on = {declared}\n{binding}"));
                let spec = run_request(&req(scenario, &toml, true)).unwrap();
                let cons = run_request(&req(scenario, &toml, false)).unwrap();
                assert_eq!(spec.status, "ok", "{what}");
                let sim = spec.simulation.unwrap();
                assert_eq!(
                    sim.artifacts.vcd,
                    cons.simulation.unwrap().artifacts.vcd,
                    "{what}"
                );

                // The design settles tick zero on the declared value, then
                // sees the receivers' own levels, x behind their glitch
                // filters; from the receivers' first change on, the lane is
                // the undeclared run's.
                let mut expected = vec![
                    (0, "X".to_owned()),
                    (0, state.to_owned()),
                    (0, "X".to_owned()),
                ];
                expected.extend(shown(&undeclared).into_iter().skip(1));
                assert_eq!(shown(&sim), expected, "{what}");

                // A power-on value changes what the digital side is shown,
                // not the electrical solution.
                assert_eq!(
                    sim.artifacts.raw_ascii, undeclared.artifacts.raw_ascii,
                    "{what}"
                );
            }
        }
    }
}
