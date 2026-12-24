//! WASI WebAssembly runner (`wasm32-wasip1`) for the `cosim-bridge` browser
//! workbench (`https://cosim.2amlogic.com/`).
//!
//! Reads a JSON [`SimRequest`] from standard input, validates the partition
//! manifest with [`cosim_bridge::manifest::Manifest`], binds valid manifests
//! to the in-crate mixed-signal test plant (`L2E`, `E2L`, `Bidir`), advances
//! [`cosim_bridge::scheduler::Coordinator`] in conservative lockstep or
//! speculative checkpoint-rollback mode behind
//! [`cosim_bridge::trace::{RecordingDigital, RecordingAnalog}`], and emits a
//! deterministic JSON [`SimResponse`] containing time-aligned 4-state VCD
//! lanes, analog waveforms, ERC diagnostics, and downloadable `trace.vcd`,
//! `trace.raw`, and `summary.json` bundle artifacts.

#![forbid(unsafe_code)]

mod plant;

use std::collections::BTreeMap;
use std::io::{self, Read};
use std::process::ExitCode;

use cosim_bridge::connect::bidir::Mode;
use cosim_bridge::connect::e2l::{E2lReceiver, Sample, Threshold};
use cosim_bridge::connect::l2e::XPolicy;
use cosim_bridge::manifest::{Limits, Manifest, Profile, Report, REPORT_SCHEMA};
use cosim_bridge::scheduler::{Coordinator, Options};
use cosim_bridge::trace::{
    sha256, RawEncoding, RecordingAnalog, RecordingDigital, Summary, Timescale,
};
use plant::{build_plant, LaneMeta, NodeWaveform, PlantOverrides, Scenario};
use serde::{Deserialize, Serialize};

const FS_PER_SECOND: f64 = 1.0e15;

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
pub struct EmptyErcReport {
    pub schema: &'static str,
    pub max_diagnostics: usize,
    pub total: usize,
    pub truncated: bool,
    pub diagnostics: Vec<()>,
}

#[derive(Debug, Serialize)]
#[serde(untagged)]
pub enum ErcOutcome {
    Clean(EmptyErcReport),
    Failed(Report),
}

#[derive(Debug, Serialize)]
pub struct SimResponse {
    pub status: &'static str,
    pub manifest_format: String,
    pub manifest_sha256: String,
    pub erc_report: ErcOutcome,
    pub runtime_error: Option<String>,
    pub simulation: Option<SimulationPayload>,
}

#[derive(Debug, Serialize)]
pub struct SimulationPayload {
    pub timescale_fs: u64,
    pub stop_time_fs: u64,
    pub speculative: bool,
    pub supply_domains: Vec<DomainSummary>,
    pub bindings: Vec<BindingSummary>,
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
pub struct BindingSummary {
    pub digital_port: String,
    pub bits: Option<String>,
    pub direction: &'static str,
    pub profile: String,
    pub analog_nodes: Vec<String>,
    pub supply_domain: String,
    pub v_dd: f64,
    pub mode: Option<&'static str>,
    pub x_policy: Option<&'static str>,
    pub v_il_resolved: Option<f64>,
    pub v_ih_resolved: Option<f64>,
    pub t_rise_fs: Option<u64>,
    pub t_fall_fs: Option<u64>,
    pub t_glitch_fs: Option<u64>,
    pub t_x_grace_fs: Option<u64>,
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
    pub initial_solve_count: u64,
    pub vcd_timescale: &'static str,
    pub signal_count: u64,
    pub change_count: u64,
    pub raw_encoding: &'static str,
    pub variable_count: u64,
    pub point_count: u64,
    pub raw_binary_bytes: usize,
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
    pub summary_json: String,
}

fn hex_sha256(bytes: &[u8]) -> String {
    sha256(bytes).iter().map(|b| format!("{b:02x}")).collect()
}

fn x_policy_str(p: XPolicy) -> &'static str {
    match p {
        XPolicy::MidRail => "mid_rail",
        XPolicy::HoldPrevious => "hold_previous",
        XPolicy::Fault => "fault",
    }
}

fn mode_str(m: Mode) -> &'static str {
    match m {
        Mode::OpenDrain => "open_drain",
        Mode::TriState => "tri_state",
    }
}

fn resolve_thresholds(v_il: Threshold, v_ih: Threshold, v_dd: f64) -> Option<(f64, f64)> {
    let rx = E2lReceiver::new(cosim_bridge::connect::e2l::Parameters {
        v_il,
        v_ih,
        t_glitch: 0,
        t_x_grace: None,
    })
    .ok()?;
    rx.thresholds(Sample {
        v_in: 0.0,
        v_dd,
        v_ss: 0.0,
    })
    .ok()
}

fn summarize_bindings(manifest: &Manifest) -> Vec<BindingSummary> {
    let domain_v: BTreeMap<&str, f64> = manifest
        .supply_domains
        .iter()
        .map(|d| (d.name.as_str(), d.nominal_voltage))
        .collect();

    manifest
        .bindings
        .iter()
        .map(|b| {
            let v_dd = domain_v
                .get(b.supply_domain.as_str())
                .copied()
                .unwrap_or(0.0);
            let bits = b.bits.map(|s| format!("{}:{}", s.msb, s.lsb));
            let prof = manifest.profiles.get(&b.profile);
            let (
                mode,
                x_policy,
                v_il_resolved,
                v_ih_resolved,
                t_rise_fs,
                t_fall_fs,
                t_glitch_fs,
                t_x_grace_fs,
            ) = match prof {
                Some(Profile::L2e(p)) => (
                    None,
                    Some(x_policy_str(p.x_policy)),
                    None,
                    None,
                    Some(p.t_rise_fs),
                    Some(p.t_fall_fs),
                    None,
                    None,
                ),
                Some(Profile::E2l(p)) => {
                    let (vil, vih) = resolve_thresholds(p.v_il, p.v_ih, v_dd)
                        .map_or((None, None), |(l, h)| (Some(l), Some(h)));
                    (
                        None,
                        None,
                        vil,
                        vih,
                        None,
                        None,
                        Some(p.t_glitch_fs),
                        p.t_x_grace_fs,
                    )
                }
                Some(Profile::Bidir(p)) => {
                    let (vil, vih) = resolve_thresholds(p.receiver.v_il, p.receiver.v_ih, v_dd)
                        .map_or((None, None), |(l, h)| (Some(l), Some(h)));
                    (
                        Some(mode_str(p.mode)),
                        Some(x_policy_str(p.driver.x_policy)),
                        vil,
                        vih,
                        Some(p.driver.t_rise_fs),
                        Some(p.driver.t_fall_fs),
                        Some(p.receiver.t_glitch_fs),
                        p.receiver.t_x_grace_fs,
                    )
                }
                None => (None, None, None, None, None, None, None, None),
            };

            BindingSummary {
                digital_port: b.digital_port.clone(),
                bits,
                direction: b.direction.as_str(),
                profile: b.profile.clone(),
                analog_nodes: b.analog_nodes.clone(),
                supply_domain: b.supply_domain.clone(),
                v_dd,
                mode,
                x_policy,
                v_il_resolved,
                v_ih_resolved,
                t_rise_fs,
                t_fall_fs,
                t_glitch_fs,
                t_x_grace_fs,
            }
        })
        .collect()
}

fn parse_vcd_lanes(
    vcd_text: &str,
    metas: &[LaneMeta],
    unit_fs: u64,
) -> Result<Vec<DigitalLane>, String> {
    let (_, body) = vcd_text
        .split_once("$enddefinitions $end\n")
        .ok_or_else(|| "malformed VCD header".to_owned())?;
    let header = vcd_text
        .split_once("$enddefinitions $end\n")
        .map(|(h, _)| h)
        .unwrap_or("");

    let mut codes: Vec<String> = Vec::new();
    let mut tokens = header.split_whitespace();
    while let Some(tok) = tokens.next() {
        if tok == "$var" {
            let _wire = tokens.next();
            let _width = tokens.next();
            if let Some(code) = tokens.next() {
                codes.push(code.to_owned());
            }
        }
    }
    if codes.len() != metas.len() {
        return Err(format!(
            "VCD signal count ({}) did not match lane metadata ({})",
            codes.len(),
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

    let mut current_tick_fs = 0u64;
    for line in body.lines() {
        if line.is_empty() || line == "$dumpvars" || line == "$end" {
            continue;
        }
        if let Some(digits) = line.strip_prefix('#') {
            let ts: u64 = digits
                .parse()
                .map_err(|_| format!("invalid VCD timestamp `{line}`"))?;
            current_tick_fs = ts.saturating_mul(unit_fs);
            continue;
        }
        let (raw_state, code) = match line.strip_prefix('b') {
            Some(rest) => rest
                .split_once(' ')
                .ok_or_else(|| format!("malformed vector VCD change `{line}`"))?,
            None => line.split_at(1),
        };
        if let Some(sig_idx) = codes.iter().position(|c| c == code) {
            let state = raw_state.to_ascii_uppercase();
            let list = &mut lanes[sig_idx].transitions;
            // Replace same-tick initial value or append distinct same-tick transition.
            if list.len() == 1
                && list[0].tick_fs == 0
                && current_tick_fs == 0
                && list[0].state == state
            {
                continue;
            }
            list.push(VcdTransition {
                tick_fs: current_tick_fs,
                state,
            });
        }
    }
    Ok(lanes)
}

fn parse_binary_raw(bytes: &[u8]) -> Result<(Vec<u64>, Vec<Vec<f64>>), String> {
    let marker = b"\nBinary:\n";
    let pos = bytes
        .windows(marker.len())
        .position(|w| w == marker)
        .ok_or_else(|| "missing Binary: section in rawfile".to_owned())?;
    let header = std::str::from_utf8(&bytes[..pos]).map_err(|e| e.to_string())?;
    let field = |prefix: &str| -> Result<usize, String> {
        header
            .lines()
            .find_map(|l| l.strip_prefix(prefix))
            .ok_or_else(|| format!("missing `{prefix}` in rawfile"))?
            .trim()
            .parse::<usize>()
            .map_err(|e| e.to_string())
    };
    let var_count = field("No. Variables:")?;
    let pt_count = field("No. Points:")?;
    let payload = &bytes[pos + marker.len()..];
    let expected_len = 8 * var_count * pt_count;
    if payload.len() != expected_len {
        return Err(format!(
            "rawfile binary payload length {} != expected {expected_len}",
            payload.len()
        ));
    }
    let mut ticks = Vec::with_capacity(pt_count);
    let mut rows = Vec::with_capacity(pt_count);
    for p in 0..pt_count {
        let base = p * var_count * 8;
        let mut t_bytes = [0u8; 8];
        t_bytes.copy_from_slice(&payload[base..base + 8]);
        let time_sec = f64::from_le_bytes(t_bytes);
        let tick_fs = (time_sec * FS_PER_SECOND).round() as u64;
        ticks.push(tick_fs);

        let mut row = Vec::with_capacity(var_count.saturating_sub(1));
        for v in 1..var_count {
            let off = base + v * 8;
            let mut v_bytes = [0u8; 8];
            v_bytes.copy_from_slice(&payload[off..off + 8]);
            row.push(f64::from_le_bytes(v_bytes));
        }
        rows.push(row);
    }
    Ok((ticks, rows))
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

    let manifest_sha256 = hex_sha256(req.manifest_text.as_bytes());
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
                manifest_sha256,
                erc_report: ErcOutcome::Failed(report),
                runtime_error: None,
                simulation: None,
            });
        }
    };

    let clean_erc = ErcOutcome::Clean(EmptyErcReport {
        schema: REPORT_SCHEMA,
        max_diagnostics: limits.max_diagnostics,
        total: 0,
        truncated: false,
        diagnostics: Vec::new(),
    });

    let vcd_timescale = match req.vcd_timescale.trim() {
        "1ps" => Timescale::Picosecond,
        _ => Timescale::Femtosecond,
    };
    let vcd_unit_fs = match vcd_timescale {
        Timescale::Femtosecond => 1,
        Timescale::Picosecond => 1_000,
    };

    let scenario = Scenario::parse(&req.scenario);
    let built = match build_plant(&manifest, scenario, req.speculative, req.plant) {
        Ok(b) => b,
        Err(msg) => {
            return Ok(SimResponse {
                status: "runtime_fault",
                manifest_format: fmt_norm,
                manifest_sha256,
                erc_report: clean_erc,
                runtime_error: Some(msg),
                simulation: None,
            });
        }
    };

    let out_refs: Vec<&str> = built.out_names.iter().map(String::as_str).collect();
    let in_refs: Vec<&str> = built.in_names.iter().map(String::as_str).collect();

    let mut rec_digital =
        RecordingDigital::new(built.digital, &out_refs, &in_refs).map_err(|e| e.to_string())?;
    let mut rec_analog = RecordingAnalog::new(built.analog).map_err(|e| e.to_string())?;

    // The plant's stimulus is laid out in femtoseconds, so the coordinator
    // runs the digital side on the finest grid.
    let precision_fs = Options::default().precision_fs;
    let mut coordinator = Coordinator::new(Options {
        precision_fs,
        ..Options::default()
    });
    let run_summary =
        match coordinator.run_to(&mut rec_digital, &mut rec_analog, manifest.stop_time_fs) {
            Ok(s) => s,
            Err(err) => {
                return Ok(SimResponse {
                    status: "runtime_fault",
                    manifest_format: fmt_norm,
                    manifest_sha256,
                    erc_report: clean_erc,
                    runtime_error: Some(err.to_string()),
                    simulation: None,
                });
            }
        };

    let (_, digital_trace) = rec_digital.finish().map_err(|e| e.to_string())?;
    let (analog_plant, analog_trace) = rec_analog.finish().map_err(|e| e.to_string())?;

    if let Some(fault) = analog_plant.runtime_fault() {
        return Ok(SimResponse {
            status: "runtime_fault",
            manifest_format: fmt_norm,
            manifest_sha256,
            erc_report: clean_erc,
            runtime_error: Some(fault.to_owned()),
            simulation: None,
        });
    }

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

    let mut raw_binary_bytes = Vec::new();
    analog_trace
        .write_raw(&mut raw_binary_bytes, RawEncoding::Binary)
        .map_err(|e| e.to_string())?;

    let summary = Summary {
        manifest_sha256: sha256(req.manifest_text.as_bytes()),
        final_fs,
        step_count: analog_trace.step_count(),
        breakpoint_count: analog_trace.breakpoint_count(),
        rollback_count: analog_trace.rollback_count(),
        initial_solve_count: analog_trace.initial_solve_count(),
        timescale: vcd_timescale,
        signal_count: digital_trace.signal_count() as u64,
        change_count: digital_trace.change_count() as u64,
        raw_encoding: RawEncoding::Ascii,
        variable_count: analog_trace.variable_count() as u64,
        point_count: analog_trace.point_count() as u64,
    };
    let summary_json = summary.to_json();

    let digital_lanes = parse_vcd_lanes(&vcd_text, &built.lane_metas, vcd_unit_fs)?;
    let (ticks_fs, rows) = parse_binary_raw(&raw_binary_bytes)?;
    let analog_nodes = analog_plant.build_node_waveforms(&ticks_fs, &rows);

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
    let bindings = summarize_bindings(&manifest);

    Ok(SimResponse {
        status: "ok",
        manifest_format: fmt_norm,
        manifest_sha256,
        erc_report: clean_erc,
        runtime_error: None,
        simulation: Some(SimulationPayload {
            timescale_fs: manifest.timescale_fs,
            stop_time_fs: manifest.stop_time_fs,
            speculative: req.speculative,
            supply_domains,
            bindings,
            coordinator: CoordinatorStats {
                final_fs: run_summary.final_fs,
                commits: run_summary.commits,
                crossings: run_summary.crossings,
                precision_fs: precision_fs.get(),
                initial_solves: run_summary.initial_solves,
            },
            trace_summary: TraceSummaryStats {
                final_fs: summary.final_fs,
                step_count: summary.step_count,
                breakpoint_count: summary.breakpoint_count,
                rollback_count: summary.rollback_count,
                initial_solve_count: summary.initial_solve_count,
                vcd_timescale: vcd_timescale.as_str(),
                signal_count: summary.signal_count,
                change_count: summary.change_count,
                raw_encoding: summary.raw_encoding.as_str(),
                variable_count: summary.variable_count,
                point_count: summary.point_count,
                raw_binary_bytes: raw_binary_bytes.len(),
            },
            digital_lanes,
            analog_nodes,
            artifacts: BundleArtifacts {
                vcd: vcd_text,
                raw_ascii,
                summary_json,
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
    use cosim_bridge::manifest::Code;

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

        let ErcOutcome::Failed(report) = failed.erc_report else {
            panic!("expected ERC failure report");
        };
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
        let sim = ok_resp.simulation.unwrap();
        assert_eq!(sim.analog_nodes.len(), 3);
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
}
