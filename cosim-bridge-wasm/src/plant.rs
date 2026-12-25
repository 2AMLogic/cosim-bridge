//! In-crate mixed-signal test plant implementing [`DigitalEngine`],
//! [`DigitalProbe`], [`AnalogEngine`] and [`AnalogProbe`] over validated
//! [`cosim_bridge::manifest::Manifest`] boundary bindings.
//!
//! Every electrical/logic pin is driven and observed by the real
//! [`cosim_bridge::connect`] primitives (`L2eDriver`, `E2lReceiver`, `Bidir`),
//! advanced in lockstep or speculative-rollback mode by
//! [`cosim_bridge::scheduler::Coordinator`], and recorded by
//! [`cosim_bridge::trace::{RecordingDigital, RecordingAnalog}`].

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::f64::consts::PI;

use cosim_bridge::connect::bidir::{Bidir, Mode};
use cosim_bridge::connect::e2l::{E2lReceiver, Sample};
use cosim_bridge::connect::l2e::{L2eDriver, Stamp, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Direction, E2lProfile, Manifest, Profile};
use cosim_bridge::scheduler::{AnalogEngine, AnalogStep, Crossing, DigitalEngine};
use cosim_bridge::trace::{AnalogProbe, AnalogTrace, DigitalProbe, Quantity};
use serde::{Deserialize, Serialize};

const FS_PER_SECOND: f64 = 1.0e15;
/// Maximum stop_time_fs accepted by the interactive WASM plant (100 us) so
/// pathological manual edits stay bounded in memory and wall time.
const MAX_STOP_TIME_FS: u64 = 100_000_000_000;
/// Minimum total capacitance on a simulated analog node (25 fF) when a
/// profile sets `c_load = 0.0`, keeping RC time constants physically smooth.
const MIN_NODE_CAP_F: f64 = 25.0e-15;

/// Optional environment overrides for the synthetic analog plant.
#[derive(Clone, Copy, Debug, Default, Deserialize)]
pub struct PlantOverrides {
    /// External pull-up resistance to `VDD` on open-drain nodes (ohms).
    pub r_pull_ohm: Option<f64>,
    /// Extra interconnect capacitance added to each node (farads).
    pub c_bus_f: Option<f64>,
    /// Damped ringing amplitude as a fraction of node `VDD` (Preset 2).
    pub ring_amp_frac: Option<f64>,
    /// Ringing oscillation frequency in GHz (Preset 2).
    pub ring_freq_ghz: Option<f64>,
    /// Ringing exponential decay time constant in picoseconds (Preset 2).
    pub ring_tau_ps: Option<f64>,
    /// Crosstalk spike peak amplitude as a fraction of node `VDD` (Preset 2).
    pub spike_amp_frac: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scenario {
    CmosRc,
    RailRinging,
    BidirI2c,
    Custom,
}

impl Scenario {
    pub fn parse(raw: &str) -> Self {
        match raw.trim() {
            "cmos_rc" => Self::CmosRc,
            "rail_ringing" => Self::RailRinging,
            "bidir_i2c" => Self::BidirI2c,
            _ => Self::Custom,
        }
    }
}

/// Metadata for a digital VCD lane returned to the oscilloscope UI.
#[derive(Clone, Debug, Serialize)]
pub struct LaneMeta {
    pub name: String,
    pub role: &'static str,
    pub width: usize,
}

/// Metadata and sampled waveforms for one electrical node.
#[derive(Clone, Debug, Serialize)]
pub struct NodeWaveform {
    pub name: String,
    pub supply_domain: String,
    pub v_dd: f64,
    pub v_ss: f64,
    pub v_il: Option<f64>,
    pub v_ih: Option<f64>,
    pub r_pull_ohm: Option<f64>,
    pub c_total_f: f64,
    pub breakpoints_fs: Vec<u64>,
    pub crossings: Vec<CrossingPoint>,
    pub ticks_fs: Vec<u64>,
    pub v_node: Vec<f64>,
    pub v_drv: Vec<f64>,
    pub i_drv_ma: Vec<f64>,
}

#[derive(Clone, Debug, Serialize)]
pub struct CrossingPoint {
    pub tick_fs: u64,
    pub voltage: f64,
    pub comparator: usize,
}

#[derive(Clone, Debug)]
struct ScheduledOut {
    tick_fs: u64,
    pin_idx: usize,
    level: Logic,
}

#[derive(Clone, Debug)]
struct ScheduledInternal {
    tick_fs: u64,
    sig_idx: usize,
    value: Vec<Logic>,
}

#[derive(Clone, Copy, Debug)]
struct OutPinTiming {
    initial: Logic,
    t_rise_fs: u64,
    t_fall_fs: u64,
}

/// Event-driven digital stimulus and boundary observer implementing
/// [`DigitalEngine`] and [`DigitalProbe`].
#[derive(Debug)]
pub struct PlantDigital {
    started: bool,
    pin_timings: Vec<OutPinTiming>,
    outputs: Vec<Logic>,
    out_schedule: VecDeque<ScheduledOut>,
    internal_defs: Vec<(String, Vec<Logic>)>,
    internal_schedule: VecDeque<ScheduledInternal>,
    pending_internal: Vec<(u64, usize, Vec<Logic>)>,
    last_inputs: Vec<Logic>,
    edge_counter: u8,
}

impl PlantDigital {
    fn next_scheduled_tick(&self) -> Option<u64> {
        match (
            self.out_schedule.front().map(|e| e.tick_fs),
            self.internal_schedule.front().map(|e| e.tick_fs),
        ) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn request_pin_corners(
        timing: OutPinTiming,
        at_fs: u64,
        request_breakpoint: &mut impl FnMut(u64),
    ) {
        request_breakpoint(at_fs);
        if timing.t_rise_fs > 0 {
            request_breakpoint(at_fs.saturating_add(timing.t_rise_fs));
        }
        if timing.t_fall_fs > 0 && timing.t_fall_fs != timing.t_rise_fs {
            request_breakpoint(at_fs.saturating_add(timing.t_fall_fs));
        }
    }
}

impl DigitalEngine for PlantDigital {
    fn next_event_fs(&self) -> Option<u64> {
        self.next_scheduled_tick()
    }

    fn run_until(&mut self, until_fs: u64, mut request_breakpoint: impl FnMut(u64)) {
        if !self.started {
            self.started = true;
            for &timing in &self.pin_timings {
                if timing.initial != Logic::Z {
                    Self::request_pin_corners(timing, 0, &mut request_breakpoint);
                }
            }
        }
        while self
            .out_schedule
            .front()
            .is_some_and(|ev| ev.tick_fs <= until_fs)
        {
            let ev = self.out_schedule.pop_front().expect("checked front");
            if self.outputs[ev.pin_idx] != ev.level {
                self.outputs[ev.pin_idx] = ev.level;
                Self::request_pin_corners(
                    self.pin_timings[ev.pin_idx],
                    ev.tick_fs,
                    &mut request_breakpoint,
                );
            }
        }
        while self
            .internal_schedule
            .front()
            .is_some_and(|ev| ev.tick_fs <= until_fs)
        {
            let ev = self.internal_schedule.pop_front().expect("checked front");
            request_breakpoint(ev.tick_fs);
            self.pending_internal
                .push((ev.tick_fs, ev.sig_idx, ev.value));
        }
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        let had_binary_change = if self.last_inputs.is_empty() {
            inputs
                .iter()
                .any(|lvl| matches!(lvl, Logic::Zero | Logic::One))
        } else {
            inputs
                .iter()
                .zip(&self.last_inputs)
                .any(|(now, prev)| now != prev && matches!(now, Logic::Zero | Logic::One))
        };
        self.last_inputs = inputs.to_vec();
        if had_binary_change {
            self.edge_counter = (self.edge_counter + 1) % 4;
            let bit = |mask: u8| {
                if self.edge_counter & mask == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                }
            };
            // Signal 0 in `internal_defs` is always `rx_edges` (2-bit counter).
            self.pending_internal.push((at_fs, 0, vec![bit(2), bit(1)]));
        }
    }

    fn outputs(&self) -> Vec<Logic> {
        self.outputs.clone()
    }
}

impl DigitalProbe for PlantDigital {
    fn internal_signals(&self) -> Vec<(String, Vec<Logic>)> {
        self.internal_defs.clone()
    }

    fn drain_internal_events(&mut self, mut emit: impl FnMut(u64, usize, &[Logic])) {
        for (tick_fs, idx, val) in self.pending_internal.drain(..) {
            emit(tick_fs, idx, &val);
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum OutRef {
    L2e(usize),
    Bidir(usize),
}

#[derive(Clone, Copy, Debug)]
enum CompRef {
    E2l(usize),
    Bidir(usize),
}

#[derive(Debug)]
struct L2eSlot {
    port_name: String,
    node_idx: usize,
    driver: L2eDriver,
}

#[derive(Debug)]
struct E2lSlot {
    node_idx: usize,
    v_dd: f64,
    v_il: f64,
    v_ih: f64,
    has_x_grace: bool,
    receiver: E2lReceiver,
}

#[derive(Debug)]
struct BidirSlot {
    port_name: String,
    node_idx: usize,
    v_dd: f64,
    v_il: f64,
    v_ih: f64,
    has_x_grace: bool,
    pin: Bidir,
}

#[derive(Clone, Copy, Debug)]
struct RingingBurst {
    start_fs: u64,
    amp_v: f64,
    omega_rad_per_fs: f64,
    tau_fs: f64,
}

#[derive(Clone, Copy, Debug)]
struct SpikePulse {
    center_fs: u64,
    half_width_fs: u64,
    amp_v: f64,
}

#[derive(Clone, Copy, Debug)]
struct PeriphSegment {
    start_fs: u64,
    end_fs: u64,
    voltage: f64,
    conductance: f64,
}

#[derive(Clone, Debug)]
struct ElectricalNode {
    name: String,
    safe_raw_name: String,
    supply_domain: String,
    v_dd: f64,
    v_il: Option<f64>,
    v_ih: Option<f64>,
    r_pull_ohm: Option<f64>,
    c_ext_f: f64,
    has_driver: bool,
    /// Base capacitor voltage (excluding zero-mean additive ringing/spike).
    v_cap: f64,
    ringing: Vec<RingingBurst>,
    spikes: Vec<SpikePulse>,
    periph: Vec<PeriphSegment>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Region {
    Low,
    Band,
    High,
}

fn region_of(v: f64, v_il: f64, v_ih: f64) -> Region {
    if v >= v_ih {
        Region::High
    } else if v <= v_il {
        Region::Low
    } else {
        Region::Band
    }
}

#[derive(Clone, Debug)]
pub struct PlantCheckpoint {
    time_fs: u64,
    v_caps: Vec<f64>,
}

/// Continuous-time switched-RC / ringing / open-drain test plant implementing
/// [`AnalogEngine`] and [`AnalogProbe`].
#[derive(Debug)]
pub struct PlantAnalog {
    speculative: bool,
    stop_time_fs: u64,
    /// Spacing of emitted SPICE `.raw` points (~280 points across the run).
    sample_grid_fs: u64,
    /// Fine probe step for monotonic bracket isolation before 1-fs bisection.
    probe_step_fs: u64,
    /// Fixed sub-step for deterministic exponential midpoint integration.
    integ_step_fs: u64,
    time_fs: u64,
    nodes: Vec<ElectricalNode>,
    l2es: Vec<L2eSlot>,
    e2ls: Vec<E2lSlot>,
    bidirs: Vec<BidirSlot>,
    out_refs: Vec<OutRef>,
    comp_refs: Vec<CompRef>,
    fresh_samples: Vec<(u64, Vec<f64>)>,
    breakpoints: BTreeSet<u64>,
    crossings_by_node: Vec<Vec<CrossingPoint>>,
    runtime_fault: Option<String>,
}

impl PlantAnalog {
    pub fn runtime_fault(&self) -> Option<&str> {
        self.runtime_fault.as_deref()
    }

    pub fn breakpoints_fs(&self) -> Vec<u64> {
        self.breakpoints.iter().copied().collect()
    }

    pub fn build_node_waveforms(&self, trace: &AnalogTrace) -> Vec<NodeWaveform> {
        let bps = self.breakpoints_fs();
        self.nodes
            .iter()
            .enumerate()
            .map(|(idx, node)| {
                let c_total_f = self.node_total_cap(idx);
                let points = trace.point_count();
                let mut ticks_fs = Vec::with_capacity(points);
                let mut v_node = Vec::with_capacity(points);
                let mut v_drv = Vec::with_capacity(points);
                let mut i_drv_ma = Vec::with_capacity(points);
                for (tick_fs, row) in trace.points() {
                    ticks_fs.push(tick_fs);
                    v_node.push(row[3 * idx]);
                    v_drv.push(row[3 * idx + 1]);
                    i_drv_ma.push(row[3 * idx + 2] * 1.0e3);
                }
                NodeWaveform {
                    name: node.name.clone(),
                    supply_domain: node.supply_domain.clone(),
                    v_dd: node.v_dd,
                    v_ss: 0.0,
                    v_il: node.v_il,
                    v_ih: node.v_ih,
                    r_pull_ohm: node.r_pull_ohm,
                    c_total_f,
                    breakpoints_fs: bps.clone(),
                    crossings: self.crossings_by_node[idx].clone(),
                    ticks_fs,
                    v_node,
                    v_drv,
                    i_drv_ma,
                }
            })
            .collect()
    }

    fn node_total_cap(&self, node_idx: usize) -> f64 {
        let mut cap = self.nodes[node_idx].c_ext_f;
        for slot in &self.l2es {
            if slot.node_idx == node_idx {
                if let Ok(st) = slot.driver.stamp_at(self.time_fs) {
                    cap += st.c_load;
                }
            }
        }
        for slot in &self.bidirs {
            if slot.node_idx == node_idx {
                if let Ok(st) = slot.pin.stamp_at(self.time_fs) {
                    cap += st.c_load;
                }
            }
        }
        cap.max(MIN_NODE_CAP_F)
    }

    /// Evaluate total conductance `G(t)`, Norton short-circuit current `I_sc(t)`,
    /// connect-module driver stamp `(G_cm, I_cm)` and total capacitance `C` on
    /// `node_idx` at `at_fs` (`at_fs >= self.time_fs`).
    fn node_thevenin_at(&self, node_idx: usize, at_fs: u64) -> (f64, f64, f64, f64, f64) {
        let node = &self.nodes[node_idx];
        let mut g_total = 0.0_f64;
        let mut i_total = 0.0_f64;
        let mut g_cm = 0.0_f64;
        let mut i_cm = 0.0_f64;
        let mut c_total = node.c_ext_f;

        let mut add_stamp = |st: Stamp| {
            g_total += st.conductance;
            i_total += st.conductance * st.voltage;
            g_cm += st.conductance;
            i_cm += st.conductance * st.voltage;
            c_total += st.c_load;
        };

        for slot in &self.l2es {
            if slot.node_idx == node_idx {
                if let Ok(st) = slot.driver.stamp_at(at_fs) {
                    add_stamp(st);
                }
            }
        }
        for slot in &self.bidirs {
            if slot.node_idx == node_idx {
                if let Ok(st) = slot.pin.stamp_at(at_fs) {
                    add_stamp(st);
                }
            }
        }

        if let Some(r_pull) = node.r_pull_ohm {
            let g_pull = r_pull.recip();
            g_total += g_pull;
            i_total += g_pull * node.v_dd;
        }

        for seg in &node.periph {
            if at_fs >= seg.start_fs && at_fs < seg.end_fs {
                g_total += seg.conductance;
                i_total += seg.conductance * seg.voltage;
            }
        }

        // Pure E2L-only node with no drivers: provide a smooth triangle sweep
        // across `[0, VDD]` so receiver thresholds are still exercised.
        if !node.has_driver && node.r_pull_ohm.is_none() {
            let period = (self.stop_time_fs / 2).max(1) as f64;
            let phase = (at_fs as f64 % period) / period;
            let tri = if phase <= 0.5 {
                2.0 * phase
            } else {
                2.0 * (1.0 - phase)
            };
            let g_syn = 1.0 / 200.0;
            g_total += g_syn;
            i_total += g_syn * (tri * node.v_dd);
            g_cm += g_syn;
            i_cm += g_syn * (tri * node.v_dd);
        }

        (g_total, i_total, g_cm, i_cm, c_total.max(MIN_NODE_CAP_F))
    }

    fn node_disturbance_at(&self, node_idx: usize, at_fs: u64) -> f64 {
        let node = &self.nodes[node_idx];
        let mut dv = 0.0_f64;
        for burst in &node.ringing {
            if at_fs > burst.start_fs {
                let dt = (at_fs - burst.start_fs) as f64;
                if dt < 12.0 * burst.tau_fs {
                    dv += burst.amp_v
                        * (-dt / burst.tau_fs).exp()
                        * (burst.omega_rad_per_fs * dt).sin();
                }
            }
        }
        for spike in &node.spikes {
            let dist = at_fs.abs_diff(spike.center_fs);
            if dist < spike.half_width_fs {
                let u = dist as f64 / spike.half_width_fs as f64;
                dv += spike.amp_v * 0.5 * (1.0 + (PI * u).cos());
            }
        }
        dv
    }

    /// Pure deterministic integration of `v_cap` on `node_idx` from
    /// `(from_fs, v_cap_from)` to `target_fs` along global multiples of
    /// `self.integ_step_fs`, guaranteeing bit-identical results between
    /// speculative overshoot advances and post-restore replays.
    fn eval_v_cap(&self, node_idx: usize, from_fs: u64, v_cap_from: f64, target_fs: u64) -> f64 {
        if target_fs <= from_fs {
            return v_cap_from;
        }
        let step = self.integ_step_fs;
        let mut t0 = from_fs;
        let mut v = v_cap_from;
        let mut next_knot = ((from_fs / step) + 1).saturating_mul(step);
        loop {
            let t1 = next_knot.min(target_fs);
            if t1 > t0 {
                let t_mid = t0 + (t1 - t0) / 2;
                let (g_tot, i_tot, _, _, c_tot) = self.node_thevenin_at(node_idx, t_mid);
                if g_tot > 0.0 {
                    let v_th = i_tot / g_tot;
                    let dt_sec = (t1 - t0) as f64 / FS_PER_SECOND;
                    let tau_sec = c_tot / g_tot;
                    let decay = (-dt_sec / tau_sec).exp();
                    v = v_th + (v - v_th) * decay;
                }
                t0 = t1;
            }
            if t0 >= target_fs {
                break;
            }
            next_knot = next_knot.saturating_add(step);
        }
        v
    }

    fn eval_pin_voltage(
        &self,
        node_idx: usize,
        from_fs: u64,
        v_cap_from: f64,
        target_fs: u64,
    ) -> (f64, f64) {
        let v_cap = self.eval_v_cap(node_idx, from_fs, v_cap_from, target_fs);
        let v_pin = v_cap + self.node_disturbance_at(node_idx, target_fs);
        (v_cap, v_pin)
    }

    fn build_sample_row(&self, at_fs: u64, v_caps: &[f64]) -> Vec<f64> {
        let mut row = Vec::with_capacity(self.nodes.len() * 3);
        for (idx, &v_cap) in v_caps.iter().enumerate() {
            let v_pin = v_cap + self.node_disturbance_at(idx, at_fs);
            let (g_tot, i_tot, g_cm, i_cm, _) = self.node_thevenin_at(idx, at_fs);
            let v_th = if g_cm > 1.0e-8 {
                i_cm / g_cm
            } else if g_tot > 0.0 {
                i_tot / g_tot
            } else {
                0.0
            };
            let i_branch = i_cm - g_cm * v_pin;
            row.push(v_pin);
            row.push(v_th);
            row.push(i_branch);
        }
        row
    }

    fn comp_meta(&self, comp_idx: usize) -> (usize, f64, f64, Logic, bool, bool) {
        match self.comp_refs[comp_idx] {
            CompRef::E2l(i) => {
                let s = &self.e2ls[i];
                (
                    s.node_idx,
                    s.v_il,
                    s.v_ih,
                    s.receiver.output(),
                    s.receiver.next_wakeup_fs().is_some(),
                    s.has_x_grace,
                )
            }
            CompRef::Bidir(i) => {
                let s = &self.bidirs[i];
                (
                    s.node_idx,
                    s.v_il,
                    s.v_ih,
                    s.pin.output(),
                    s.pin.next_wakeup_fs().is_some(),
                    s.has_x_grace,
                )
            }
        }
    }

    /// Whether a transition from `start_region` at `from_fs` to `region` at
    /// `t` affects comparator `comp_idx` (changes output or arms/cancels a
    /// glitch or grace timer).
    fn comp_trips(&self, comp_idx: usize, start_region: Region, v_pin: f64) -> bool {
        let (_, v_il, v_ih, output, timer_armed, has_x_grace) = self.comp_meta(comp_idx);
        let region = region_of(v_pin, v_il, v_ih);
        if region == start_region {
            return false;
        }
        match region {
            Region::High => output != Logic::One || timer_armed,
            Region::Low => output != Logic::Zero || timer_armed,
            Region::Band => (has_x_grace && output != Logic::X) || timer_armed,
        }
    }

    fn observe_receivers_at(&mut self, at_fs: u64, v_caps: &[f64]) {
        // Each receiver is sampled once at this landing. The coordinator
        // reads the resulting levels as one batch, so no intermediate level
        // is queued here (contract 4.6).
        for &cref in self.comp_refs.iter() {
            match cref {
                CompRef::E2l(i) => {
                    let node_idx = self.e2ls[i].node_idx;
                    let v_dd = self.e2ls[i].v_dd;
                    let v_in = v_caps[node_idx] + self.node_disturbance_at(node_idx, at_fs);
                    let sample = Sample {
                        v_in,
                        v_dd,
                        v_ss: 0.0,
                    };
                    if let Err(err) = self.e2ls[i].receiver.sample(at_fs, sample, |_, _| {}) {
                        self.runtime_fault.get_or_insert_with(|| {
                            format!("E2L receiver fault at {at_fs} fs: {err}")
                        });
                    }
                }
                CompRef::Bidir(i) => {
                    let node_idx = self.bidirs[i].node_idx;
                    let v_dd = self.bidirs[i].v_dd;
                    let v_in = v_caps[node_idx] + self.node_disturbance_at(node_idx, at_fs);
                    let sample = Sample {
                        v_in,
                        v_dd,
                        v_ss: 0.0,
                    };
                    if let Err(err) = self.bidirs[i].pin.sample(at_fs, sample, |_, _| {}) {
                        self.runtime_fault.get_or_insert_with(|| {
                            format!("Bidir receiver fault at {at_fs} fs: {err}")
                        });
                    }
                }
            }
        }
    }
}

impl AnalogEngine for PlantAnalog {
    type Checkpoint = PlantCheckpoint;

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogStep {
        let base_caps: Vec<f64> = self.nodes.iter().map(|n| n.v_cap).collect();
        let start_regions: Vec<Region> = (0..self.comp_refs.len())
            .map(|c| {
                let (node_idx, v_il, v_ih, _, _, _) = self.comp_meta(c);
                let v0 = base_caps[node_idx] + self.node_disturbance_at(node_idx, from_fs);
                region_of(v0, v_il, v_ih)
            })
            .collect();

        // Scan global multiples of `probe_step_fs` in `(from_fs, until_fs]` so
        // probe knots before any crossing are independent of `until_fs`. The
        // first landing is the earliest refined tick in a bracket, and its
        // set holds every comparator that lands there (contract 4.4).
        let mut crossings: Vec<Crossing> = Vec::new();
        if !self.comp_refs.is_empty() {
            let step = self.probe_step_fs;
            let mut prev_t = from_fs;
            let mut next_probe = ((from_fs / step) + 1).saturating_mul(step);
            loop {
                let probe_t = next_probe.min(until_fs);
                if probe_t > prev_t {
                    let mut on_bracket: Vec<Crossing> = Vec::new();
                    for (comp_idx, &start_reg) in start_regions.iter().enumerate() {
                        let (node_idx, _, _, _, _, _) = self.comp_meta(comp_idx);
                        let (_, v_probe) =
                            self.eval_pin_voltage(node_idx, from_fs, base_caps[node_idx], probe_t);
                        if self.comp_trips(comp_idx, start_reg, v_probe) {
                            let mut lo = prev_t;
                            let mut hi = probe_t;
                            while hi - lo > 1 {
                                let mid = lo + (hi - lo) / 2;
                                let (_, v_mid) = self.eval_pin_voltage(
                                    node_idx,
                                    from_fs,
                                    base_caps[node_idx],
                                    mid,
                                );
                                if self.comp_trips(comp_idx, start_reg, v_mid) {
                                    hi = mid;
                                } else {
                                    lo = mid;
                                }
                            }
                            on_bracket.push(Crossing {
                                tick_fs: hi,
                                comparator: comp_idx,
                            });
                        }
                    }
                    if let Some(landing_fs) = on_bracket.iter().map(|c| c.tick_fs).min() {
                        on_bracket.retain(|c| c.tick_fs == landing_fs);
                        on_bracket.sort_by_key(|c| c.comparator);
                        crossings = on_bracket;
                        break;
                    }
                    prev_t = probe_t;
                }
                if prev_t >= until_fs {
                    break;
                }
                next_probe = next_probe.saturating_add(step);
            }
        }

        let landing_fs = crossings.first().map(|c| c.tick_fs);
        let passed = self.speculative && landing_fs.is_some_and(|t| t < until_fs);
        let reached_fs = if passed {
            until_fs
        } else {
            landing_fs.unwrap_or(until_fs)
        };

        // Emit waveform points on global multiples of `sample_grid_fs` in
        // `(from_fs, reached_fs)` plus `reached_fs` itself.
        let grid = self.sample_grid_fs;
        let mut out_ticks: Vec<u64> = Vec::new();
        let mut g_tick = ((from_fs / grid) + 1).saturating_mul(grid);
        while g_tick < reached_fs {
            out_ticks.push(g_tick);
            g_tick = g_tick.saturating_add(grid);
        }
        out_ticks.push(reached_fs);

        let mut final_caps = base_caps.clone();
        for &pt in &out_ticks {
            let caps_at_pt: Vec<f64> = (0..self.nodes.len())
                .map(|idx| self.eval_v_cap(idx, from_fs, base_caps[idx], pt))
                .collect();
            let row = self.build_sample_row(pt, &caps_at_pt);
            self.fresh_samples.push((pt, row));
            if !passed {
                self.observe_receivers_at(pt, &caps_at_pt);
            }
            if pt == reached_fs {
                final_caps = caps_at_pt;
            }
        }

        for (node, new_v) in self.nodes.iter_mut().zip(&final_caps) {
            node.v_cap = *new_v;
        }
        self.time_fs = reached_fs;

        if !passed {
            for c in &crossings {
                let (node_idx, _, _, _, _, _) = self.comp_meta(c.comparator);
                let v_cross = final_caps[node_idx] + self.node_disturbance_at(node_idx, reached_fs);
                self.crossings_by_node[node_idx].push(CrossingPoint {
                    tick_fs: reached_fs,
                    voltage: v_cross,
                    comparator: c.comparator,
                });
            }
        }

        // The plant reports no jumps and never leaves a right limit pending:
        // every node has a capacitor, so a driver step moves it continuously,
        // and its sources have no breakpoints of their own.
        AnalogStep {
            reached_fs,
            crossings,
            jumps: Vec::new(),
            right_limit_pending: false,
        }
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        self.breakpoints.insert(at_fs);
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) {
        for (out_idx, &level) in outputs.iter().enumerate() {
            match self.out_refs[out_idx] {
                OutRef::L2e(i) => {
                    let mut corners = Vec::new();
                    if let Err(err) = self.l2es[i]
                        .driver
                        .drive(at_fs, level, |bp| corners.push(bp))
                    {
                        let port = &self.l2es[i].port_name;
                        self.runtime_fault.get_or_insert_with(|| {
                            format!("L2E driver `{port}` at {at_fs} fs: {err}")
                        });
                    }
                    for bp in corners {
                        self.breakpoints.insert(bp);
                    }
                }
                OutRef::Bidir(i) => {
                    let mut corners = Vec::new();
                    if let Err(err) = self.bidirs[i]
                        .pin
                        .drive(at_fs, level, |bp| corners.push(bp))
                    {
                        let port = &self.bidirs[i].port_name;
                        self.runtime_fault.get_or_insert_with(|| {
                            format!("Bidir driver `{port}` at {at_fs} fs: {err}")
                        });
                    }
                    for bp in corners {
                        self.breakpoints.insert(bp);
                    }
                }
            }
        }
        let caps: Vec<f64> = self.nodes.iter().map(|n| n.v_cap).collect();
        let row = self.build_sample_row(at_fs, &caps);
        self.fresh_samples.push((at_fs, row));
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.comp_refs
            .iter()
            .map(|&cref| match cref {
                CompRef::E2l(i) => self.e2ls[i].receiver.output(),
                CompRef::Bidir(i) => self.bidirs[i].pin.output(),
            })
            .collect()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        let mut earliest: Option<u64> = None;
        for &cref in &self.comp_refs {
            let wake = match cref {
                CompRef::E2l(i) => self.e2ls[i].receiver.next_wakeup_fs(),
                CompRef::Bidir(i) => self.bidirs[i].pin.next_wakeup_fs(),
            };
            if let Some(t) = wake.filter(|&t| t > self.time_fs) {
                earliest = Some(earliest.map_or(t, |prev| prev.min(t)));
            }
        }
        earliest
    }

    fn checkpoint(&self) -> Option<Self::Checkpoint> {
        self.speculative.then(|| PlantCheckpoint {
            time_fs: self.time_fs,
            v_caps: self.nodes.iter().map(|n| n.v_cap).collect(),
        })
    }

    fn restore(&mut self, checkpoint: Self::Checkpoint) {
        self.time_fs = checkpoint.time_fs;
        for (node, v) in self.nodes.iter_mut().zip(checkpoint.v_caps) {
            node.v_cap = v;
        }
    }
}

impl AnalogProbe for PlantAnalog {
    fn variables(&self) -> Vec<(String, Quantity)> {
        let mut vars = Vec::with_capacity(self.nodes.len() * 3);
        for node in &self.nodes {
            vars.push((format!("v({})", node.safe_raw_name), Quantity::Voltage));
            vars.push((format!("v_th({})", node.safe_raw_name), Quantity::Voltage));
            vars.push((format!("i_drv({})", node.safe_raw_name), Quantity::Current));
        }
        vars
    }

    fn drain_samples(&mut self, mut emit: impl FnMut(u64, &[f64])) {
        for (tick_fs, row) in self.fresh_samples.drain(..) {
            emit(tick_fs, &row);
        }
    }
}

pub struct BuiltPlant {
    pub digital: PlantDigital,
    pub analog: PlantAnalog,
    pub out_names: Vec<String>,
    pub in_names: Vec<String>,
    pub lane_metas: Vec<LaneMeta>,
}

/// Reject what the library's manifest takes and this plant does not model:
/// its watches are single nodes with a band between the thresholds, and they
/// follow each receiver's output without a delay.
fn check_supported(manifest: &Manifest, domains: &BTreeMap<&str, f64>) -> Result<(), String> {
    const HINT: &str = "is not supported by the browser workbench; use the cosim-bridge library";
    for (index, binding) in manifest.bindings.iter().enumerate() {
        if !binding.reference_nodes.is_empty() {
            return Err(format!("bindings[{index}]: a reference node {HINT}"));
        }
        let receiver: Option<&E2lProfile> = match manifest.profiles.get(&binding.profile) {
            Some(Profile::E2l(profile)) => Some(profile),
            Some(Profile::Bidir(profile)) => Some(&profile.receiver),
            _ => None,
        };
        let Some(receiver) = receiver else {
            continue;
        };
        if receiver.delay_fs != 0 {
            return Err(format!("bindings[{index}]: a receiver `delay` {HINT}"));
        }
        let Some(&v_dd) = domains.get(binding.supply_domain.as_str()) else {
            continue;
        };
        let (v_il, v_ih) = E2lReceiver::new(receiver.parameters())
            .and_then(|receiver| {
                receiver.thresholds(Sample {
                    v_in: 0.0,
                    v_dd,
                    v_ss: 0.0,
                })
            })
            .map_err(|error| error.to_string())?;
        if v_il == v_ih {
            return Err(format!(
                "bindings[{index}]: a comparator (equal thresholds) {HINT}"
            ));
        }
    }
    Ok(())
}

fn sanitize_graphic_name(raw: &str, used: &mut BTreeSet<String>) -> String {
    let mut cleaned: String = raw
        .chars()
        .map(|c| if c.is_ascii_graphic() { c } else { '_' })
        .collect();
    if cleaned.is_empty() {
        cleaned.push_str("sig");
    }
    if used.insert(cleaned.clone()) {
        return cleaned;
    }
    let mut n = 2usize;
    loop {
        let candidate = format!("{cleaned}_{n}");
        if used.insert(candidate.clone()) {
            return candidate;
        }
        n += 1;
    }
}

fn sanitize_raw_node(raw: &str, used_lower: &mut BTreeSet<String>) -> String {
    let mut cleaned: String = raw
        .chars()
        .map(|c| if c.is_ascii_graphic() { c } else { '_' })
        .collect();
    if cleaned.is_empty() {
        cleaned.push_str("node");
    }
    if used_lower.insert(cleaned.to_ascii_lowercase()) {
        return cleaned;
    }
    let mut n = 2usize;
    loop {
        let candidate = format!("{cleaned}_{n}");
        if used_lower.insert(candidate.to_ascii_lowercase()) {
            return candidate;
        }
        n += 1;
    }
}

/// Bind a validated [`Manifest`] to a [`PlantDigital`] and [`PlantAnalog`]
/// pair configured for `scenario`.
pub fn build_plant(
    manifest: &Manifest,
    scenario: Scenario,
    speculative: bool,
    overrides: PlantOverrides,
) -> Result<BuiltPlant, String> {
    if manifest.bindings.is_empty() {
        return Err("manifest declares zero bindings; add at least one [[bindings]] entry".into());
    }
    if manifest.stop_time_fs == 0 {
        return Err("manifest `stop_time` must be greater than 0".into());
    }
    if manifest.stop_time_fs > MAX_STOP_TIME_FS {
        return Err(format!(
            "manifest `stop_time` ({} fs) exceeds interactive browser cap ({MAX_STOP_TIME_FS} fs / 100 us)",
            manifest.stop_time_fs
        ));
    }

    let domains: BTreeMap<&str, f64> = manifest
        .supply_domains
        .iter()
        .map(|d| (d.name.as_str(), d.nominal_voltage))
        .collect();

    check_supported(manifest, &domains)?;

    // Detect port names used by multiple bindings or directions so VCD signal
    // names receive `.drv` / `.obs` suffixes cleanly when needed.
    let mut port_counts: BTreeMap<&str, usize> = BTreeMap::new();
    for b in &manifest.bindings {
        *port_counts.entry(b.digital_port.as_str()).or_insert(0) += 1;
    }

    let mut nodes: Vec<ElectricalNode> = Vec::new();
    let mut node_index_by_name: BTreeMap<String, usize> = BTreeMap::new();
    let mut used_raw_names: BTreeSet<String> = BTreeSet::new();
    let mut used_vcd_names: BTreeSet<String> = BTreeSet::new();

    let mut l2es: Vec<L2eSlot> = Vec::new();
    let mut e2ls: Vec<E2lSlot> = Vec::new();
    let mut bidirs: Vec<BidirSlot> = Vec::new();
    let mut out_refs: Vec<OutRef> = Vec::new();
    let mut comp_refs: Vec<CompRef> = Vec::new();

    let mut out_names: Vec<String> = Vec::new();
    let mut out_roles: Vec<&'static str> = Vec::new();
    let mut in_names: Vec<String> = Vec::new();
    let mut in_roles: Vec<&'static str> = Vec::new();

    let mut pin_timings: Vec<OutPinTiming> = Vec::new();
    let mut pin_is_bidir: Vec<bool> = Vec::new();
    let mut pin_x_policy: Vec<XPolicy> = Vec::new();
    let mut pin_node_indices: Vec<usize> = Vec::new();

    for binding in &manifest.bindings {
        let v_dd = *domains
            .get(binding.supply_domain.as_str())
            .ok_or_else(|| format!("unknown supply domain `{}`", binding.supply_domain))?;
        let profile = manifest
            .profiles
            .get(&binding.profile)
            .ok_or_else(|| format!("unknown profile `{}`", binding.profile))?;
        let shared_port = port_counts
            .get(binding.digital_port.as_str())
            .copied()
            .unwrap_or(1)
            > 1;

        for (k, node_name) in binding.analog_nodes.iter().enumerate() {
            let bit_label = match binding.bits {
                Some(slice) => {
                    let bit = if slice.msb >= slice.lsb {
                        slice.msb - k as u32
                    } else {
                        slice.msb + k as u32
                    };
                    format!("{}[{bit}]", binding.digital_port)
                }
                None => binding.digital_port.clone(),
            };

            let node_idx = match node_index_by_name.get(node_name) {
                Some(&idx) => idx,
                None => {
                    let idx = nodes.len();
                    let safe_raw = sanitize_raw_node(node_name, &mut used_raw_names);
                    nodes.push(ElectricalNode {
                        name: node_name.clone(),
                        safe_raw_name: safe_raw,
                        supply_domain: binding.supply_domain.clone(),
                        v_dd,
                        v_il: None,
                        v_ih: None,
                        r_pull_ohm: None,
                        c_ext_f: overrides.c_bus_f.unwrap_or(0.0),
                        has_driver: false,
                        v_cap: 0.0,
                        ringing: Vec::new(),
                        spikes: Vec::new(),
                        periph: Vec::new(),
                    });
                    node_index_by_name.insert(node_name.clone(), idx);
                    idx
                }
            };

            match (binding.direction, profile) {
                (Direction::L2e, Profile::L2e(p)) => {
                    let raw_sig = if shared_port {
                        format!("{bit_label}.drv")
                    } else {
                        bit_label
                    };
                    let sig_name = sanitize_graphic_name(&raw_sig, &mut used_vcd_names);
                    let driver = L2eDriver::new(p.parameters()).map_err(|e| e.to_string())?;
                    let slot_idx = l2es.len();
                    l2es.push(L2eSlot {
                        port_name: sig_name.clone(),
                        node_idx,
                        driver,
                    });
                    out_refs.push(OutRef::L2e(slot_idx));
                    out_names.push(sig_name);
                    out_roles.push("l2e_out");
                    pin_timings.push(OutPinTiming {
                        initial: Logic::Zero,
                        t_rise_fs: p.t_rise_fs,
                        t_fall_fs: p.t_fall_fs,
                    });
                    pin_is_bidir.push(false);
                    pin_x_policy.push(p.x_policy);
                    pin_node_indices.push(node_idx);
                    nodes[node_idx].has_driver = true;
                }
                (Direction::E2l, Profile::E2l(p)) => {
                    let raw_sig = if shared_port {
                        format!("{bit_label}.obs")
                    } else {
                        bit_label
                    };
                    let sig_name = sanitize_graphic_name(&raw_sig, &mut used_vcd_names);
                    let receiver = E2lReceiver::new(p.parameters()).map_err(|e| e.to_string())?;
                    let (v_il, v_ih) = receiver
                        .thresholds(Sample {
                            v_in: 0.0,
                            v_dd,
                            v_ss: 0.0,
                        })
                        .map_err(|e| e.to_string())?;
                    if nodes[node_idx].v_il.is_none() {
                        nodes[node_idx].v_il = Some(v_il);
                        nodes[node_idx].v_ih = Some(v_ih);
                    }
                    let slot_idx = e2ls.len();
                    e2ls.push(E2lSlot {
                        node_idx,
                        v_dd,
                        v_il,
                        v_ih,
                        has_x_grace: p.t_x_grace_fs.is_some(),
                        receiver,
                    });
                    comp_refs.push(CompRef::E2l(slot_idx));
                    in_names.push(sig_name);
                    in_roles.push("e2l_in");
                }
                (Direction::Bidir, Profile::Bidir(p)) => {
                    let drv_name =
                        sanitize_graphic_name(&format!("{bit_label}.drv"), &mut used_vcd_names);
                    let obs_name =
                        sanitize_graphic_name(&format!("{bit_label}.obs"), &mut used_vcd_names);
                    let probe_rx =
                        E2lReceiver::new(p.receiver.parameters()).map_err(|e| e.to_string())?;
                    let (v_il, v_ih) = probe_rx
                        .thresholds(Sample {
                            v_in: 0.0,
                            v_dd,
                            v_ss: 0.0,
                        })
                        .map_err(|e| e.to_string())?;
                    if nodes[node_idx].v_il.is_none() {
                        nodes[node_idx].v_il = Some(v_il);
                        nodes[node_idx].v_ih = Some(v_ih);
                    }
                    if p.mode == Mode::OpenDrain && nodes[node_idx].r_pull_ohm.is_none() {
                        nodes[node_idx].r_pull_ohm = Some(overrides.r_pull_ohm.unwrap_or(520.0));
                        nodes[node_idx].v_cap = v_dd;
                        if nodes[node_idx].c_ext_f == 0.0 {
                            nodes[node_idx].c_ext_f = 100.0e-15;
                        }
                    }
                    let pin = Bidir::new(p.mode, p.driver.parameters(), p.receiver.parameters())
                        .map_err(|e| e.to_string())?;
                    let slot_idx = bidirs.len();
                    bidirs.push(BidirSlot {
                        port_name: drv_name.clone(),
                        node_idx,
                        v_dd,
                        v_il,
                        v_ih,
                        has_x_grace: p.receiver.t_x_grace_fs.is_some(),
                        pin,
                    });
                    out_refs.push(OutRef::Bidir(slot_idx));
                    comp_refs.push(CompRef::Bidir(slot_idx));
                    out_names.push(drv_name);
                    out_roles.push("bidir_intent");
                    in_names.push(obs_name);
                    in_roles.push("bidir_obs");
                    pin_timings.push(OutPinTiming {
                        initial: Logic::Z,
                        t_rise_fs: p.driver.t_rise_fs,
                        t_fall_fs: p.driver.t_fall_fs,
                    });
                    pin_is_bidir.push(true);
                    pin_x_policy.push(p.driver.x_policy);
                    pin_node_indices.push(node_idx);
                    nodes[node_idx].has_driver = true;
                }
                _ => {
                    return Err("binding direction did not match profile kind".into());
                }
            }
        }
    }

    let stop = manifest.stop_time_fs;
    let mut out_events: Vec<ScheduledOut> = Vec::new();
    let mut internal_defs: Vec<(String, Vec<Logic>)> = vec![(
        sanitize_graphic_name("rx_edges", &mut used_vcd_names),
        vec![Logic::Zero, Logic::Zero],
    )];
    let mut internal_events: Vec<ScheduledInternal> = Vec::new();

    // Build deterministic scenario stimulus scaled to `stop_time_fs`.
    let scale = |num: u64, den: u64| -> u64 {
        ((u128::from(stop) * u128::from(num)) / u128::from(den)) as u64
    };

    match scenario {
        Scenario::RailRinging => {
            // Primary driver pin (if present): rising step -> ringing, falling
            // step -> quiet window with crosstalk spike, then mid-rail X dwell.
            if !pin_timings.is_empty() {
                let t_rise_edge = scale(500, 6000).max(1);
                let t_fall_edge = scale(2300, 6000).max(t_rise_edge + 1);
                let t_x_edge = scale(4000, 6000).max(t_fall_edge + 1);
                let t_recover_edge = scale(5100, 6000).max(t_x_edge + 1);

                out_events.push(ScheduledOut {
                    tick_fs: t_rise_edge,
                    pin_idx: 0,
                    level: Logic::One,
                });
                out_events.push(ScheduledOut {
                    tick_fs: t_fall_edge,
                    pin_idx: 0,
                    level: Logic::Zero,
                });
                if pin_x_policy[0] != XPolicy::Fault {
                    out_events.push(ScheduledOut {
                        tick_fs: t_x_edge,
                        pin_idx: 0,
                        level: Logic::X,
                    });
                } else {
                    // Also trigger Fault if user explicitly switched x_policy to
                    // `fault` to test runtime X-fault detection!
                    out_events.push(ScheduledOut {
                        tick_fs: t_x_edge,
                        pin_idx: 0,
                        level: Logic::X,
                    });
                }
                out_events.push(ScheduledOut {
                    tick_fs: t_recover_edge,
                    pin_idx: 0,
                    level: Logic::One,
                });

                let primary_node = pin_node_indices[0];
                let v_dd = nodes[primary_node].v_dd;
                let ring_amp = overrides.ring_amp_frac.unwrap_or(0.52) * v_dd;
                let ring_freq_ghz = overrides.ring_freq_ghz.unwrap_or(2.0);
                let omega = 2.0 * PI * ring_freq_ghz * 1.0e-6; // rad/fs (1 GHz = 1e-6 cycles/fs)
                let ring_tau_fs = overrides.ring_tau_ps.unwrap_or(450.0) * 1000.0;
                let ring_start = t_rise_edge.saturating_add(pin_timings[0].t_rise_fs / 2);
                nodes[primary_node].ringing.push(RingingBurst {
                    start_fs: ring_start,
                    amp_v: ring_amp,
                    omega_rad_per_fs: omega,
                    tau_fs: ring_tau_fs.max(1000.0),
                });

                let spike_center = scale(3150, 6000);
                let spike_half_w = scale(40, 6000).max(2_000);
                let spike_amp = overrides.spike_amp_frac.unwrap_or(0.85) * v_dd;
                nodes[primary_node].spikes.push(SpikePulse {
                    center_fs: spike_center,
                    half_width_fs: spike_half_w,
                    amp_v: spike_amp,
                });

                let spike_sig_name = sanitize_graphic_name("xtalk_spike", &mut used_vcd_names);
                let spike_sig_idx = internal_defs.len();
                internal_defs.push((spike_sig_name, vec![Logic::Zero]));
                internal_events.push(ScheduledInternal {
                    tick_fs: spike_center.saturating_sub(spike_half_w),
                    sig_idx: spike_sig_idx,
                    value: vec![Logic::One],
                });
                internal_events.push(ScheduledInternal {
                    tick_fs: (spike_center + spike_half_w).min(stop),
                    sig_idx: spike_sig_idx,
                    value: vec![Logic::Zero],
                });
            }
            schedule_secondary_pins(&mut out_events, &pin_is_bidir, stop, 1);
        }
        Scenario::BidirI2c => {
            let bidir_pin = pin_is_bidir
                .iter()
                .position(|&b| b)
                .or_else(|| (!pin_timings.is_empty()).then_some(0));
            if let Some(p_idx) = bidir_pin {
                let t_start = scale(900, 8000).max(1);
                let t_rel_one = scale(2200, 8000).max(t_start + 1);
                let t_ack = scale(3900, 8000).max(t_rel_one + 1);
                let t_contend = scale(5100, 8000).max(t_ack + 1);
                let t_free = scale(6500, 8000).max(t_contend + 1);

                out_events.push(ScheduledOut {
                    tick_fs: t_start,
                    pin_idx: p_idx,
                    level: Logic::Zero,
                });
                out_events.push(ScheduledOut {
                    tick_fs: t_rel_one,
                    pin_idx: p_idx,
                    level: Logic::One,
                });
                out_events.push(ScheduledOut {
                    tick_fs: t_contend,
                    pin_idx: p_idx,
                    level: Logic::Z,
                });

                let b_node = pin_node_indices[p_idx];
                let r_pull = nodes[b_node].r_pull_ohm.unwrap_or(520.0);
                // Peripheral ACK low pull (65 ohm to 0 V), followed by resistive
                // contention matched to `r_pull` so the bus sits near 0.5 * VDD
                // inside `(Vil, Vih)` to exercise `t_x_grace -> X`.
                nodes[b_node].periph.push(PeriphSegment {
                    start_fs: t_ack,
                    end_fs: t_contend,
                    voltage: 0.0,
                    conductance: 1.0 / 65.0,
                });
                nodes[b_node].periph.push(PeriphSegment {
                    start_fs: t_contend,
                    end_fs: t_free,
                    voltage: 0.0,
                    conductance: 1.0 / r_pull,
                });

                let periph_name = sanitize_graphic_name("periph_bus", &mut used_vcd_names);
                let periph_sig_idx = internal_defs.len();
                internal_defs.push((periph_name, vec![Logic::Z]));
                internal_events.push(ScheduledInternal {
                    tick_fs: t_ack,
                    sig_idx: periph_sig_idx,
                    value: vec![Logic::Zero],
                });
                internal_events.push(ScheduledInternal {
                    tick_fs: t_contend,
                    sig_idx: periph_sig_idx,
                    value: vec![Logic::X],
                });
                internal_events.push(ScheduledInternal {
                    tick_fs: t_free,
                    sig_idx: periph_sig_idx,
                    value: vec![Logic::Z],
                });
            }
            for (idx, &is_bidir) in pin_is_bidir.iter().enumerate() {
                if Some(idx) != bidir_pin {
                    schedule_single_pin(&mut out_events, idx, is_bidir, stop);
                }
            }
        }
        Scenario::CmosRc | Scenario::Custom => {
            if !pin_timings.is_empty() && !pin_is_bidir[0] {
                let edges = [
                    (scale(600, 6000).max(1), Logic::One),
                    (scale(2200, 6000).max(2), Logic::Zero),
                    (scale(3600, 6000).max(3), Logic::One),
                    (scale(5100, 6000).max(4), Logic::Zero),
                ];
                for (t, lvl) in edges {
                    if t < stop {
                        out_events.push(ScheduledOut {
                            tick_fs: t,
                            pin_idx: 0,
                            level: lvl,
                        });
                    }
                }
                schedule_secondary_pins(&mut out_events, &pin_is_bidir, stop, 1);
            } else {
                schedule_secondary_pins(&mut out_events, &pin_is_bidir, stop, 0);
            }
        }
    }

    out_events.sort_by_key(|e| (e.tick_fs, e.pin_idx));
    internal_events.sort_by_key(|e| (e.tick_fs, e.sig_idx));

    let initial_outputs: Vec<Logic> = pin_timings.iter().map(|p| p.initial).collect();

    let mut lane_metas: Vec<LaneMeta> = Vec::new();
    for (name, role) in out_names.iter().zip(&out_roles) {
        lane_metas.push(LaneMeta {
            name: name.clone(),
            role,
            width: 1,
        });
    }
    for (name, role) in in_names.iter().zip(&in_roles) {
        lane_metas.push(LaneMeta {
            name: name.clone(),
            role,
            width: 1,
        });
    }
    for (name, init) in &internal_defs {
        lane_metas.push(LaneMeta {
            name: name.clone(),
            role: "internal",
            width: init.len(),
        });
    }

    let sample_grid_fs = (stop / 280).max(1);
    let probe_step_fs = (stop / 3000).clamp(1, 2_000);
    let integ_step_fs = (stop / 4000).clamp(1, 1_000);

    let initial_caps: Vec<f64> = nodes.iter().map(|n| n.v_cap).collect();
    let crossings_by_node = vec![Vec::new(); nodes.len()];
    let mut analog = PlantAnalog {
        speculative,
        stop_time_fs: stop,
        sample_grid_fs,
        probe_step_fs,
        integ_step_fs,
        time_fs: 0,
        nodes,
        l2es,
        e2ls,
        bidirs,
        out_refs,
        comp_refs,
        fresh_samples: Vec::new(),
        breakpoints: BTreeSet::new(),
        crossings_by_node,
        runtime_fault: None,
    };

    let row0 = analog.build_sample_row(0, &initial_caps);
    analog.fresh_samples.push((0, row0));
    analog.observe_receivers_at(0, &initial_caps);

    let digital = PlantDigital {
        started: false,
        pin_timings,
        outputs: initial_outputs,
        out_schedule: out_events.into(),
        internal_defs,
        internal_schedule: internal_events.into(),
        pending_internal: Vec::new(),
        last_inputs: Vec::new(),
        edge_counter: 0,
    };

    Ok(BuiltPlant {
        digital,
        analog,
        out_names,
        in_names,
        lane_metas,
    })
}

fn schedule_secondary_pins(
    out_events: &mut Vec<ScheduledOut>,
    pin_is_bidir: &[bool],
    stop: u64,
    start_idx: usize,
) {
    for (idx, &is_bidir) in pin_is_bidir.iter().enumerate().skip(start_idx) {
        schedule_single_pin(out_events, idx, is_bidir, stop);
    }
}

fn schedule_single_pin(
    out_events: &mut Vec<ScheduledOut>,
    pin_idx: usize,
    is_bidir: bool,
    stop: u64,
) {
    let phase_shift = ((pin_idx as u64) % 4) * (stop / 16);
    let t1 = (stop / 6 + phase_shift).clamp(1, stop.saturating_sub(1));
    let t2 = (stop / 2 + phase_shift).clamp(t1.saturating_add(1), stop.saturating_sub(1));
    let t3 = (4 * stop / 5).clamp(t2.saturating_add(1), stop.saturating_sub(1));
    if is_bidir {
        if t1 < stop {
            out_events.push(ScheduledOut {
                tick_fs: t1,
                pin_idx,
                level: Logic::Zero,
            });
        }
        if t2 < stop {
            out_events.push(ScheduledOut {
                tick_fs: t2,
                pin_idx,
                level: Logic::One,
            });
        }
        if t3 < stop {
            out_events.push(ScheduledOut {
                tick_fs: t3,
                pin_idx,
                level: Logic::Z,
            });
        }
    } else {
        if t1 < stop {
            out_events.push(ScheduledOut {
                tick_fs: t1,
                pin_idx,
                level: Logic::One,
            });
        }
        if t2 < stop {
            out_events.push(ScheduledOut {
                tick_fs: t2,
                pin_idx,
                level: Logic::Zero,
            });
        }
        if t3 < stop {
            out_events.push(ScheduledOut {
                tick_fs: t3,
                pin_idx,
                level: Logic::One,
            });
        }
    }
}
