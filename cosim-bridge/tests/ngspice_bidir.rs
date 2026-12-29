//! Black-box check of the bidirectional connect module against `ngspice`:
//! two [`Bidir`] pins on one shared node, run through the coordinator over a
//! plant written here, with each run's drive history replayed as a deck.
//! `connect_bidir.rs` checks the module against a plant of its own making
//! and `ngspice.rs` the switched-RC fixtures; no outside simulator had
//! looked at contention, release into a pull-up or a drive change in the
//! middle of a ramp, which is where a wrong stamp shows.
//! A second run of the open-drain fixture binds both masters through
//! [`NgspiceEngine::from_manifest`] and checks the live adapter against
//! the same reference plant, including the levels delivered to each master.
//!
//! # The circuit
//!
//! Two pins on one node: a capacitor of [`C_NODE`] to the low rail, a pull-up
//! of [`R_PULL`] to [`V_DD`] and each pin's own `c_load`. A pin is a Thevenin
//! source, [`V_SS`] or [`V_DD`] through its output resistance when driven and
//! [`V_SS`] through [`R_OFF`] when released, and a drive ramps the source
//! voltage *and* the conductance linearly over `t_rise` or `t_fall`. Both
//! receivers switch at [`V_IL`] and [`V_IH`] with a glitch filter of
//! [`T_GLITCH`] and no grace window. The digital side is a script of intents
//! that never reads the bus.
//!
//! - **Open drain** (`an_open_drain_bus_matches_ngspice`): both pins are
//!   [`Mode::OpenDrain`], so a `One` intent releases the node like `Z`. One
//!   pin pulls low, then both, then one releases, then both.
//! - **Tri-state contention** (`tri_state_contention_matches_ngspice`): two
//!   [`Mode::TriState`] pins of different output resistances, one driving
//!   high against the other driving low; twice a drive changes while the
//!   other pin's ramp is under way.
//!
//! # The plant
//!
//! [`Bus`] is the analog engine: it holds the pins, solves the node and lands
//! on the first tick at which a receiver's armed threshold is reached, on
//! every receiver timer and on the end of every ramp. The node equation is
//! `C v' = J(t) - G(t) v`, with `G` the sum of the conductances and `J` the
//! sum of the Norton currents, pull-up included, and `C` the node capacitance
//! plus every pin's `c_load`.
//!
//! - **Between ramps** `G` and `J` are constant and the solution is the
//!   exponential `v_r + (v - v_r) e^(-t / tau)` with `v_r = J / G` and
//!   `tau = C / G`. A threshold between `v` and `v_r` is crossed at
//!   `tau ln((v_r - v) / (v_r - V_th))`, and the landing is the first tick at
//!   or after that time, as the coordinator rounds.
//! - **Through a ramp** `G` is linear and `J` quadratic in time, and the
//!   solution is not elementary: it needs the error function. The plant
//!   integrates it by a Taylor method of order four in steps of
//!   [`RAMP_STEP_FS`]. The derivatives follow from the equation,
//!   `C v^(k+1) = J^(k) - sum over i of (k choose i) G^(i) v^(k-i)`, of which
//!   only `G` and `G'` and `J`, `J'` and `J''` are nonzero, and the remainder
//!   of one step of `h` is `h^5 v^(5)(xi) / 120`. The homogeneous part
//!   contracts, so an error is never amplified: after the whole run the
//!   voltage is off by at most `T h^4 M5 / 120`, where `M5` bounds the fifth
//!   derivative by the chain [`ramp_error_bound_v`] evaluates from the
//!   fixtures' own bounds. For these fixtures that is below 1e-18 V (the
//!   tests print it), against a voltage tolerance of [`VOLTAGE_TOLERANCE_V`].
//!   `the_taylor_step_is_of_order_four_against_the_closed_form` checks the
//!   step's order on a constant stamp, where the closed form is the
//!   exponential.
//!
//! # The deck
//!
//! Each run's drive history becomes a deck with the oracle's own elements.
//! A pin is its Thevenin source: a `PWL` voltage source `Vp` for the source
//! voltage, behind a behavioural current source `Bp src nc I = V(src, nc) *
//! V(g)` whose control node `g` is a second `PWL`, `Vg`, of the conductance.
//! That is a resistance that follows the drive, which the deck needs because
//! the off resistance switches with the drive: a released pin is a
//! gigohm and a driven one a hundred. Every corner of a pin's stamp is a
//! point of both lists, the start of each drive with the stamp in force and
//! the end of its ramp unless a later drive interrupts it; between corners
//! the bridge's ramp is linear and so is the `PWL`. The pull-up, the supply,
//! the node capacitance and each pin's `c_load` are plain elements. A third
//! `PWL`, 0 V throughout, has a corner at every tick the bridge committed, so
//! the oracle lands exactly on each; the stop tick is `tstop`.
//!
//! Every drive change here is a ramp of its own, 100 ps or 500 ps, so no step
//! is ambiguous at an oracle time point and none needs the 1 fs edge of
//! `ngspice.rs`. The deck solves the operating point of the tick-zero stamps,
//! as the bridge does, and writes a point at tick zero.
//!
//! # The run
//!
//! `ngspice -b -r oracle.raw oracle.cir` in a directory of its own under the
//! test target directory, with stdout and stderr in `oracle.log`, under a
//! timeout of [`TIMEOUT`], which the `--version` probe shares. The directory
//! is removed once its rawfile is read, and kept when the oracle fails. The
//! deck's control block forces the binary rawfile. A timeout, a nonzero exit
//! or a missing or unusable rawfile fails the comparison whenever the
//! executable is present.
//!
//! # Sampling and numerical error
//!
//! `.tran` caps the oracle's step at [`MAX_STEP_FS`], 0.1 ps, and keeps every
//! point. The trapezoidal rule errs in two ways here
//! ([`oracle_error_bound_v`]). Over a settling segment it decays an
//! exponential of time constant `tau` by a factor `e^(-h / tau)` times
//! `1 - h^3 / (12 tau^3)`, to leading order, so steps no larger than `tmax`
//! are off, `T` into it, by at most `|Vs - v| (T / tau) e^(-T / tau) (tmax /
//! tau)^2 / 12`, and `(T / tau) e^(-T / tau)` is at most `1 / e`: 4.5e-8 V
//! with the smallest time constant of either fixture, 136 ps (both
//! open-drain pins pulling low), and a 3 V swing. Through a ramp the local
//! error `h^3 v''' / 12` of a step accumulates over the ramp's `T`, since the
//! time constant is the longer: at most `T h^2 M3 / 12`, with `M3` bounded by
//! the same chain of derivative bounds as the plant's error. That is the
//! larger term, 1.3e-6 V for the 100 ps release and 1.0e-6 V for the 750 ps
//! of the tri-state fall and the drive that joins it. The voltage tolerance
//! is [`VOLTAGE_TOLERANCE_V`], 1e-5 V, above the bound by a factor of seven
//! and above the plant's own error by many orders.
//!
//! # Crossings
//!
//! The oracle's crossings are found from its voltages alone: every pair of
//! consecutive points against the armed threshold, placed by linear
//! interpolation. On an exponential of time constant `tau` sampled every `h`
//! that misses by at most `h^2 / (8 tau)`, 0.01 fs here; the oracle's voltage
//! error bound over the slope at the threshold, 1.4e-6 V over 2.5e-7 V/fs at
//! the shallowest (the open-drain release approaching [`V_IH`]), adds 5.5 fs;
//! and the bridge commits at the first tick at or after the solved time, up
//! to 1 fs later. The time tolerance is [`TIME_TOLERANCE_FS`], 1 ps. Count,
//! direction and time must agree, and the comparator's initial state is
//! compared on its own.
//!
//! # Logic
//!
//! The levels the oracle's voltage alone implies come from a receiver rule
//! written here ([`oracle_levels`]) with the pins' own thresholds, glitch
//! filter and grace window, applied to the oracle's points and never to the
//! bridge's voltages: a sample at or above [`V_IH`] is high and at or below
//! [`V_IL`] low, between them the level holds; a change is a candidate that
//! takes effect at a point at or after `t_glitch` while the samples still
//! support it, and a sample in the band drops it. The bridge's receiver is
//! sampled at the crossing tick and at the wakeup `t_glitch` after it, both
//! commit ticks with an oracle point, so the two agree to the femtosecond
//! unless the oracle's voltage error leaves its point at the crossing tick
//! short of the threshold: its receiver then sees the crossing at a later
//! point, at most one maximum step later, and takes effect at a point at most
//! one maximum step after its deadline; a point just before the crossing tick
//! can equally read past it. The logic time tolerance is
//! [`LOGIC_TIME_TOLERANCE_FS`], two maximum steps. The initial level and
//! every change must agree in level, order and time.
//!
//! # Negative controls
//!
//! Two decks differ from the bridge run in one way each and must fail on a
//! voltage or a crossing, not on launching or parsing: the tri-state case
//! with the two pins' conductance schedules exchanged, so each drives through
//! the other's resistances, and the open-drain case with every `One` intent
//! driven [`V_DD`] through `r_out_high` instead of released.
//!
//! # Versions
//!
//! The oracle is the `ngspice` on the path; its banner is printed with the
//! observed errors. CI builds ngspice-47 from its release tarball
//! (`scripts/install-ngspice.sh`) and runs these comparisons under
//! [`oracle::REQUIRE_NGSPICE`]. Observed on 2026-12-28 with
//! `cargo test -p cosim-bridge --test ngspice_bidir -- --nocapture`, on an
//! Intel Xeon Platinum 8488C host, with an ngspice-47 KLU build and with the
//! Ubuntu 24.04 package, ngspice-42, both to the same two digits: the
//! largest voltage error was 1.1e-7 V (open drain) and 4.0e-8 V (tri-state),
//! the largest crossing-time error 0.85 fs, and every level changed at the
//! bridge's own tick on both sides.
//!
//! # Without the oracle
//!
//! An ordinary run without `ngspice` on the path reports a skip. With
//! `COSIM_BRIDGE_REQUIRE_NGSPICE` set, it fails instead, as CI does, so a
//! missing oracle cannot pass silently. An `ngspice` that is there but cannot
//! be launched, fails its probe or does not answer it in time fails either way.

#[path = "common/oracle.rs"]
mod oracle;
#[path = "common/rawfile.rs"]
mod rawfile;

use cosim_bridge::boundary::{Boundary, Port, PortDirection};
use cosim_bridge::connect::bidir::{Bidir, Mode};
use cosim_bridge::connect::e2l::{self, Sample, Threshold};
use cosim_bridge::connect::l2e::{self, XPolicy};
use cosim_bridge::connect::Logic;
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{NgspiceEngine, Options as NgspiceOptions};
use cosim_bridge::scheduler::{
    commit_tick, AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine,
    DigitalStatus, Options, RunSummary,
};
use cosim_bridge::trace::AnalogProbe;
use oracle::{required_ngspice, run_stage, unique_dir};
use rawfile::{interpolate, read_raw, trips, Crossing as Placed, Raw, TICK_MATCH_S};
use std::f64::consts::E;
use std::fs;
use std::time::Duration;

const PINS: usize = 2;
const FS_PER_SECOND: f64 = 1.0e15;
const PS: u64 = 1_000;
const NS: u64 = 1_000 * PS;
const V_SS: f64 = 0.0;
const V_DD: f64 = 3.0;
/// The receivers' thresholds, as `SupplyRelative(0.25)` and `(0.75)` resolve
/// them on the supply: the same values for the pins and for the receiver rule
/// of "# Logic".
const V_IL: f64 = 0.25 * (V_DD - V_SS);
const V_IH: f64 = 0.75 * (V_DD - V_SS);
const T_GLITCH: u64 = 30 * PS;
const R_OFF: f64 = 1.0e9;
const R_PULL: f64 = 1.0e3;
const C_NODE: f64 = 1.0e-12;
/// The oracle's largest time step, also its `.tran` step: 0.1 ps.
const MAX_STEP_FS: f64 = 100.0;
const MAX_STEP_S: f64 = MAX_STEP_FS / FS_PER_SECOND;
/// The plant's integration step through a ramp.
const RAMP_STEP_FS: f64 = 1.0;
const VOLTAGE_TOLERANCE_V: f64 = 1.0e-5;
const TIME_TOLERANCE_FS: f64 = 1_000.0;
const LOGIC_TIME_TOLERANCE_FS: f64 = 2.0 * MAX_STEP_FS;
/// A rawfile point this close to a tick, in femtoseconds, is on the tick.
const TICK_MATCH_FS: f64 = TICK_MATCH_S * FS_PER_SECOND;
const TIMEOUT: Duration = Duration::from_secs(60);
const NODE: &str = "nc";

fn seconds(tick_fs: u64) -> f64 {
    tick_fs as f64 / FS_PER_SECOND
}

/// A pin's electrical parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Pin {
    mode: Mode,
    r_out_low: f64,
    r_out_high: f64,
    c_load: f64,
    t_rise: u64,
    t_fall: u64,
}

impl Pin {
    /// An open-drain pin of 100 Ohm pulling low, releasing over 100 ps.
    fn open_drain() -> Self {
        Self {
            mode: Mode::OpenDrain,
            r_out_low: 100.0,
            r_out_high: 100.0,
            c_load: 1.0e-12,
            t_rise: 100 * PS,
            t_fall: 100 * PS,
        }
    }

    /// The tri-state pin that drives high in the contention, 1 kOhm up and
    /// 300 Ohm down, over 500 ps.
    fn tri_state_high() -> Self {
        Self {
            mode: Mode::TriState,
            r_out_low: 300.0,
            r_out_high: 1.0e3,
            c_load: 1.0e-12,
            t_rise: 500 * PS,
            t_fall: 500 * PS,
        }
    }

    /// The tri-state pin that drives low in the contention, 100 Ohm down and
    /// 300 Ohm up, over 500 ps.
    fn tri_state_low() -> Self {
        Self {
            mode: Mode::TriState,
            r_out_low: 100.0,
            r_out_high: 300.0,
            c_load: 1.0e-12,
            t_rise: 500 * PS,
            t_fall: 500 * PS,
        }
    }

    fn build(self) -> Bidir {
        Bidir::new(
            self.mode,
            l2e::Parameters {
                levels: l2e::Levels::Volts,
                v_low: V_SS,
                v_high: V_DD,
                r_out_low: self.r_out_low,
                r_out_high: self.r_out_high,
                r_off: R_OFF,
                c_load: self.c_load,
                t_rise: self.t_rise,
                t_fall: self.t_fall,
                x_policy: XPolicy::HoldPrevious,
            },
            e2l::Parameters {
                v_il: Threshold::SupplyRelative(0.25),
                v_ih: Threshold::SupplyRelative(0.75),
                t_glitch: T_GLITCH,
                t_x_grace: None,
                delay: 0,
            },
        )
        .unwrap()
    }

    /// The largest conductance the pin shows, in siemens.
    fn g_max(self) -> f64 {
        self.r_out_low.recip().max(self.r_out_high.recip())
    }

    /// Its shortest ramp in ticks, one at least, so that a bound never
    /// divides by the zero of a pin without ramps.
    fn shortest_ramp_fs(self) -> u64 {
        self.t_rise.min(self.t_fall).max(1)
    }
}

/// The node capacitance: the capacitor of the node and every pin's load.
fn c_total(pins: &[Pin; PINS]) -> f64 {
    C_NODE + pins.iter().map(|pin| pin.c_load).sum::<f64>()
}

/// The smallest time constant the pins allow, in femtoseconds.
fn tau_min_fs(pins: &[Pin; PINS]) -> f64 {
    let g_max: f64 = pins.iter().map(|pin| pin.g_max()).sum::<f64>() + R_PULL.recip();
    c_total(pins) / g_max * FS_PER_SECOND
}

/// Bounds on the equation's coefficients over a run, from which the
/// derivatives of the solution are bounded.
struct Bounds {
    /// `|v|`, the largest source voltage.
    v_max: f64,
    g_max: f64,
    g_slope: f64,
    j_max: f64,
    j_slope: f64,
    j_curve: f64,
    c_total: f64,
    step_fs: f64,
}

impl Bounds {
    /// The bounds of a run of `pins`: each pin's conductance at most
    /// `g_max`, swinging from `R_OFF` to that over its shortest ramp, and its
    /// voltage at most [`V_DD`], swinging over the supply over the same ramp.
    fn of(pins: &[Pin; PINS]) -> Self {
        let g_pull = R_PULL.recip();
        let v_max = V_DD.max(V_SS.abs());
        let (mut g_max, mut g_slope, mut j_max, mut j_slope, mut j_curve) =
            (g_pull, 0.0, g_pull * V_DD, 0.0, 0.0);
        for &pin in pins {
            let swing = pin.g_max() - R_OFF.recip();
            let ramp = pin.shortest_ramp_fs() as f64;
            g_max += pin.g_max();
            g_slope += swing / ramp;
            j_max += pin.g_max() * v_max;
            j_slope += swing * v_max / ramp + pin.g_max() * (V_DD - V_SS) / ramp;
            j_curve += 2.0 * swing * (V_DD - V_SS) / ramp.powi(2);
        }
        Self {
            v_max,
            g_max,
            g_slope,
            j_max,
            j_slope,
            j_curve,
            c_total: c_total(pins),
            step_fs: RAMP_STEP_FS,
        }
    }

    /// `|v^(k+1)| <= (|J^(k)| + sum over i of (k choose i) |G^(i)| |v^(k-i)|) / C`
    /// per femtosecond, with `G` linear and `J` quadratic, from the bounds
    /// `lower` on `|v|` up to `|v^(k)|`.
    fn derivative(&self, lower: &[f64]) -> f64 {
        let kappa = 1.0e-15 / self.c_total;
        let k = lower.len() - 1;
        let mut sum = match k {
            0 => self.j_max,
            1 => self.j_slope,
            2 => self.j_curve,
            _ => 0.0,
        };
        for i in 0..=k {
            let choose = (factorial(k) / (factorial(i) * factorial(k - i))) as f64;
            let g = match i {
                0 => self.g_max,
                1 => self.g_slope,
                _ => 0.0,
            };
            sum += choose * g * lower[k - i];
        }
        kappa * sum
    }

    /// Bounds on `|v|`, `|v'|` up to the fifth derivative.
    fn derivatives(&self) -> Vec<f64> {
        let mut lower = vec![self.v_max];
        for _ in 0..5 {
            lower.push(self.derivative(&lower));
        }
        lower
    }

    /// The bound on the fifth derivative, `M5`.
    fn fifth_derivative(&self) -> f64 {
        self.derivatives()[5]
    }

    /// The bound on the third derivative, `M3`.
    fn third_derivative(&self) -> f64 {
        self.derivatives()[3]
    }

    /// The plant's error bound over a span of `t_fs`: `T h^4 M5 / 120`, the
    /// sum over the span of the Taylor step's remainders, which the
    /// contracting equation never amplifies.
    fn error_over_fs(&self, t_fs: f64) -> f64 {
        t_fs * self.step_fs.powi(4) * self.fifth_derivative() / 120.0
    }
}

fn factorial(n: usize) -> usize {
    (1..=n).product()
}

/// The plant's voltage error bound over a run of `pins`.
fn ramp_error_bound_v(pins: &[Pin; PINS], stop_fs: u64) -> f64 {
    Bounds::of(pins).error_over_fs(stop_fs as f64)
}

/// The oracle's largest voltage error over `ramped_fs`, the longest stretch
/// of a run with a ramp under way: through it the trapezoidal rule's local
/// error `h^3 v''' / 12` a step accumulates to `T h^2 M3 / 12`, and outside
/// it a settling segment is off by `|Vs - v| (tmax / tau)^2 / (12 e)` with
/// the smallest time constant, from "# Sampling and numerical error".
fn oracle_error_bound_v(pins: &[Pin; PINS], ramped_fs: u64) -> f64 {
    let settling = (V_DD - V_SS) * (MAX_STEP_FS / tau_min_fs(pins)).powi(2) / (12.0 * E);
    let through_ramps =
        ramped_fs as f64 * MAX_STEP_FS.powi(2) * Bounds::of(pins).third_derivative() / 12.0;
    settling + through_ramps
}

/// One of the two circuits: its pins, the script of drive intents and when
/// the run stops.
struct Fixture {
    name: &'static str,
    pins: [Pin; PINS],
    changes: Vec<(u64, [Logic; PINS])>,
    stop_fs: u64,
    /// The crossings the comparators report: each change of the node's
    /// region, one per level change.
    crossings: usize,
    /// The level changes each receiver makes, in order.
    levels: Vec<Logic>,
    /// The longest stretch with a ramp under way.
    ramped_fs: u64,
}

impl Fixture {
    fn open_drain() -> Self {
        Self {
            name: "open-drain",
            pins: [Pin::open_drain(), Pin::open_drain()],
            changes: vec![
                (0, [Logic::Z, Logic::Z]),
                (NS, [Logic::Zero, Logic::Z]),
                (3 * NS, [Logic::Zero, Logic::Zero]),
                (5 * NS, [Logic::One, Logic::Zero]),
                (7 * NS, [Logic::One, Logic::One]),
            ],
            stop_fs: 14 * NS,
            crossings: 2,
            levels: vec![Logic::Zero, Logic::One],
            ramped_fs: 100 * PS,
        }
    }

    fn tri_state() -> Self {
        Self {
            name: "tri-state",
            pins: [Pin::tri_state_high(), Pin::tri_state_low()],
            changes: vec![
                (0, [Logic::Zero, Logic::Zero]),
                (NS, [Logic::One, Logic::Zero]),
                (3 * NS, [Logic::One, Logic::Z]),
                (5 * NS, [Logic::Zero, Logic::Z]),
                (5 * NS + 250 * PS, [Logic::Zero, Logic::Zero]),
                (7 * NS, [Logic::Zero, Logic::One]),
                (7 * NS + 200 * PS, [Logic::One, Logic::One]),
                (9 * NS, [Logic::Z, Logic::One]),
                (10 * NS, [Logic::Z, Logic::Zero]),
            ],
            stop_fs: 13 * NS,
            crossings: 4,
            levels: vec![Logic::One, Logic::Zero, Logic::One, Logic::Zero],
            // 5 ns to 5.75 ns: the fall and the drive that joins it.
            ramped_fs: 750 * PS,
        }
    }
}

/// The digital side: a script of intents in tick order, recording the levels
/// the coordinator shows it and never acting on them.
#[derive(Debug)]
struct Script {
    changes: Vec<(u64, [Logic; PINS])>,
    next: usize,
    outputs: [Logic; PINS],
    /// Every level vector the coordinator showed, with its tick.
    shown: Vec<(u64, [Logic; PINS])>,
}

impl Script {
    fn new(changes: Vec<(u64, [Logic; PINS])>) -> Self {
        Self {
            changes,
            next: 0,
            outputs: [Logic::X; PINS],
            shown: Vec::new(),
        }
    }
}

impl DigitalEngine for Script {
    fn next_event_fs(&self) -> Option<u64> {
        self.changes.get(self.next).map(|change| change.0)
    }

    fn run_until(&mut self, until_fs: u64, _request_breakpoint: impl FnMut(u64)) -> DigitalStatus {
        while let Some((_, outputs)) = self
            .changes
            .get(self.next)
            .filter(|(tick_fs, _)| *tick_fs <= until_fs)
        {
            self.outputs = *outputs;
            self.next += 1;
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        let [a, b] = inputs else {
            panic!("expected one level per pin, got {inputs:?}");
        };
        self.shown.push((at_fs, [*a, *b]));
    }

    fn outputs(&self) -> Vec<Logic> {
        self.outputs.to_vec()
    }
}

/// A Thevenin source: its open-circuit voltage and its conductance.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Source {
    volts: f64,
    siemens: f64,
}

/// One ramp under way: the tick it starts at and the sources it leaves and
/// arrives at.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Ramp {
    start_fs: u64,
    end_fs: u64,
    from: Source,
    to: Source,
}

#[derive(Debug)]
struct PinState {
    pin: Bidir,
    spec: Pin,
    ramp: Option<Ramp>,
    /// The source held once no ramp is under way.
    settled: Source,
    /// The corners of the stamp: every drive's start with the source in force
    /// and its ramp's end, unless a later drive interrupts it.
    corners: Vec<(u64, Source)>,
    /// Every intent applied, with its tick.
    intents: Vec<(u64, Logic)>,
}

/// The analog side: two bidirectional pins on one node with a pull-up and a
/// capacitance, conservative and without checkpoints.
#[derive(Debug)]
struct Bus {
    pins: Vec<PinState>,
    c_total: f64,
    time_fs: u64,
    voltage: f64,
    /// Per pin, whether its comparator waits for the node to rise to [`V_IH`]
    /// or to fall to [`V_IL`].
    armed_high: [bool; PINS],
    initial_armed_high: [bool; PINS],
    /// The node voltage at every commit tick.
    samples: Vec<(u64, f64)>,
    /// Every landing at which the comparators crossed, with the direction.
    crossings: Vec<(u64, bool)>,
    /// Per pin, the logic the digital side was shown changing to, with the tick.
    levels: Vec<Vec<(u64, Logic)>>,
    initial_levels: Vec<Logic>,
}

impl Bus {
    fn new(pins: [Pin; PINS]) -> Self {
        Self {
            pins: pins
                .iter()
                .map(|&spec| PinState {
                    pin: spec.build(),
                    spec,
                    ramp: None,
                    settled: Source {
                        volts: V_SS,
                        siemens: R_OFF.recip(),
                    },
                    corners: Vec::new(),
                    intents: Vec::new(),
                })
                .collect(),
            c_total: c_total(&pins),
            time_fs: 0,
            voltage: 0.0,
            armed_high: [false; PINS],
            initial_armed_high: [false; PINS],
            samples: Vec::new(),
            crossings: Vec::new(),
            levels: vec![Vec::new(); PINS],
            initial_levels: Vec::new(),
        }
    }

    /// The node equation's total conductance and Norton current of `sources`.
    fn total(&self, sources: &[Source]) -> (f64, f64) {
        let g_pull = R_PULL.recip();
        let g = sources.iter().map(|s| s.siemens).sum::<f64>() + g_pull;
        let j = sources.iter().map(|s| s.siemens * s.volts).sum::<f64>() + g_pull * V_DD;
        (g, j)
    }

    /// The source each pin holds at `at_fs`, the stamp the driver reports.
    fn sources_at(&self, at_fs: u64) -> Vec<Source> {
        self.pins
            .iter()
            .map(|state| {
                let stamp = state.pin.stamp_at(at_fs).unwrap();
                Source {
                    volts: stamp.voltage,
                    siemens: stamp.conductance,
                }
            })
            .collect()
    }

    fn levels_now(&self) -> Vec<Logic> {
        self.pins.iter().map(|state| state.pin.output()).collect()
    }

    /// The equation's coefficients at `t_fs`, a time within a ramp: `G` and
    /// its slope, `J` and its first two derivatives.
    fn coefficients(&self, t_fs: f64) -> Coefficients {
        let g_pull = R_PULL.recip();
        let mut c = Coefficients {
            g: g_pull,
            dg: 0.0,
            j: g_pull * V_DD,
            dj: 0.0,
            ddj: 0.0,
        };
        for state in &self.pins {
            let (source, d_volts, d_siemens) = match state.ramp {
                Some(ramp) => {
                    let span = (ramp.end_fs - ramp.start_fs) as f64;
                    let d_volts = (ramp.to.volts - ramp.from.volts) / span;
                    let d_siemens = (ramp.to.siemens - ramp.from.siemens) / span;
                    let elapsed = t_fs - ramp.start_fs as f64;
                    (
                        Source {
                            volts: ramp.from.volts + d_volts * elapsed,
                            siemens: ramp.from.siemens + d_siemens * elapsed,
                        },
                        d_volts,
                        d_siemens,
                    )
                }
                None => (state.settled, 0.0, 0.0),
            };
            c.g += source.siemens;
            c.dg += d_siemens;
            c.j += source.siemens * source.volts;
            c.dj += d_siemens * source.volts + source.siemens * d_volts;
            c.ddj += 2.0 * d_siemens * d_volts;
        }
        c
    }

    /// Sample every receiver at `at_fs` on the node voltage now.
    fn observe(&mut self, at_fs: u64) {
        let sample = Sample {
            v_in: self.voltage,
            v_dd: V_DD,
            v_ss: V_SS,
        };
        for (i, state) in self.pins.iter_mut().enumerate() {
            let levels = &mut self.levels[i];
            state
                .pin
                .sample(at_fs, sample, |tick_fs, level| {
                    levels.push((tick_fs, level))
                })
                .unwrap();
        }
    }

    /// Whether the pin `i`'s comparator has reached its armed threshold at
    /// `volts`.
    fn reached(&self, i: usize, volts: f64) -> bool {
        if self.armed_high[i] {
            volts >= V_IH
        } else {
            volts <= V_IL
        }
    }

    /// The exact solution between ramps over `(from_fs, limit_fs]`, with no
    /// ramp under way: the exponential to the resting voltage, stopping at
    /// the first armed threshold crossed on the way.
    fn relax(&mut self, from_fs: u64, limit_fs: u64) -> (u64, Vec<bool>) {
        let sources: Vec<Source> = self.pins.iter().map(|state| state.settled).collect();
        let (g, j) = self.total(&sources);
        let rest = j / g;
        let tau_fs = self.c_total / g * FS_PER_SECOND;
        let mut landing: Option<u64> = None;
        let mut due = Vec::with_capacity(PINS);
        for (i, &armed_high) in self.armed_high.iter().enumerate() {
            let threshold = if armed_high { V_IH } else { V_IL };
            assert!(
                !self.reached(i, self.voltage),
                "the node has already reached the armed threshold at {from_fs} fs"
            );
            let crossed = ((self.voltage - threshold) * (rest - threshold) < 0.0).then(|| {
                let time_fs =
                    from_fs as f64 + tau_fs * ((rest - self.voltage) / (rest - threshold)).ln();
                commit_tick(time_fs).unwrap()
            });
            let due_tick = crossed.filter(|&tick_fs| tick_fs <= limit_fs);
            landing = match (landing, due_tick) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (None, found) => found,
                (found, None) => found,
            };
            due.push(due_tick);
        }
        let reached_fs = landing.unwrap_or(limit_fs);
        let decay = (-((reached_fs - from_fs) as f64) / tau_fs).exp();
        self.voltage = rest + (self.voltage - rest) * decay;
        (
            reached_fs,
            due.iter().map(|tick| *tick == Some(reached_fs)).collect(),
        )
    }

    /// The integrated solution through a ramp over `(from_fs, limit_fs]`, one
    /// Taylor step per tick, stopping at the first tick at which a comparator
    /// reaches its armed threshold.
    fn integrate(&mut self, from_fs: u64, limit_fs: u64) -> (u64, Vec<bool>) {
        let steps = (limit_fs - from_fs) as f64 / RAMP_STEP_FS;
        assert_eq!(
            steps.fract(),
            0.0,
            "the advance {from_fs}->{limit_fs} fs is not a whole number of steps"
        );
        let mut volts = self.voltage;
        for tick_fs in from_fs + 1..=limit_fs {
            let coefficients = self.coefficients(tick_fs as f64 - RAMP_STEP_FS);
            volts = taylor_step(&coefficients, self.c_total, RAMP_STEP_FS, volts);
            let crossed: Vec<bool> = (0..PINS).map(|i| self.reached(i, volts)).collect();
            if crossed.iter().any(|&c| c) {
                self.voltage = volts;
                return (tick_fs, crossed);
            }
        }
        self.voltage = volts;
        (limit_fs, vec![false; PINS])
    }
}

/// One Taylor step of order four of the node equation with `coefficients`
/// and capacitance `c_total`, from `volts` over `step_fs`.
fn taylor_step(coefficients: &Coefficients, c_total: f64, step_fs: f64, volts: f64) -> f64 {
    let Coefficients { g, dg, j, dj, ddj } = *coefficients;
    let kappa = 1.0e-15 / c_total;
    let d1 = kappa * (j - g * volts);
    let d2 = kappa * (dj - dg * volts - g * d1);
    let d3 = kappa * (ddj - 2.0 * dg * d1 - g * d2);
    let d4 = kappa * (-3.0 * dg * d2 - g * d3);
    volts + step_fs * (d1 + step_fs / 2.0 * (d2 + step_fs / 3.0 * (d3 + step_fs / 4.0 * d4)))
}

/// The node equation's coefficients at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Coefficients {
    g: f64,
    dg: f64,
    j: f64,
    dj: f64,
    ddj: f64,
}

impl AnalogEngine for Bus {
    type Checkpoint = ();

    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.time_fs = 0;
        self.samples.clear();
        self.crossings.clear();
        self.levels = vec![Vec::new(); PINS];
        for (state, &logic) in self.pins.iter_mut().zip(outputs) {
            state.ramp = None;
            state.corners.clear();
            state.intents.clear();
            state.pin.initialize_driver(logic).unwrap();
            let stamp = state.pin.stamp_at(0).unwrap();
            state.settled = Source {
                volts: stamp.voltage,
                siemens: stamp.conductance,
            };
            state.corners.push((0, state.settled));
            state.intents.push((0, logic));
        }
        let (g, j) = self.total(&self.sources_at(0));
        self.voltage = j / g;
        for state in &mut self.pins {
            state
                .pin
                .initialize_receiver(Sample {
                    v_in: self.voltage,
                    v_dd: V_DD,
                    v_ss: V_SS,
                })
                .unwrap();
        }
        self.armed_high = [self.voltage < V_IH; PINS];
        self.initial_armed_high = self.armed_high;
        self.initial_levels = self.levels_now();
        self.samples.push((0, self.voltage));
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        assert!(until_fs > from_fs, "an empty advance at {from_fs} fs");
        // The end of a ramp is a landing of its own: the coordinator is not
        // told of it, so the plant stops there itself.
        let ramp_end = self
            .pins
            .iter()
            .filter_map(|state| state.ramp)
            .filter(|ramp| ramp.start_fs <= from_fs && from_fs < ramp.end_fs)
            .map(|ramp| ramp.end_fs)
            .min();
        let limit_fs = ramp_end.map_or(until_fs, |end_fs| end_fs.min(until_fs));
        let (reached_fs, crossed) = if ramp_end.is_some() {
            self.integrate(from_fs, limit_fs)
        } else {
            self.relax(from_fs, limit_fs)
        };
        self.time_fs = reached_fs;
        self.samples.push((reached_fs, self.voltage));
        let mut crossings = Vec::new();
        for (i, &crossed_i) in crossed.iter().enumerate() {
            if crossed_i {
                self.armed_high[i] = !self.armed_high[i];
                crossings.push(Crossing {
                    tick_fs: reached_fs,
                    comparator: i,
                });
            }
        }
        if !crossings.is_empty() {
            self.crossings
                .push((reached_fs, !self.armed_high[crossings[0].comparator]));
        }
        // A ramp that ends on the landing is over; one that ends later goes on.
        for state in &mut self.pins {
            if state.ramp.is_some_and(|ramp| ramp.end_fs == reached_fs) {
                state.settled = state.ramp.unwrap().to;
                state.ramp = None;
            }
        }
        self.observe(reached_fs);
        Ok(AnalogStep {
            reached_fs,
            crossings,
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, _at_fs: u64) {}

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        for (state, &logic) in self.pins.iter_mut().zip(outputs) {
            let mut requested = Vec::new();
            state
                .pin
                .drive(at_fs, logic, |tick_fs| requested.push(tick_fs))
                .unwrap();
            state.intents.push((at_fs, logic));
            let Some(&end_fs) = requested.last() else {
                // The target stands: neither the stamp nor a ramp under way
                // changes.
                continue;
            };
            assert_eq!(requested[0], at_fs);
            let from = source_of(state.pin.stamp_at(at_fs).unwrap());
            let to = source_of(state.pin.stamp_at(end_fs).unwrap());
            // The end of a ramp this drive interrupts was never reached.
            while state
                .corners
                .last()
                .is_some_and(|(tick_fs, _)| *tick_fs > at_fs)
            {
                state.corners.pop();
            }
            state.corners.push((at_fs, from));
            if end_fs > at_fs {
                state.ramp = Some(Ramp {
                    start_fs: at_fs,
                    end_fs,
                    from,
                    to,
                });
                state.corners.push((end_fs, to));
            } else {
                state.ramp = None;
                state.settled = to;
            }
        }
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        self.levels_now()
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.pins
            .iter()
            .filter_map(|state| state.pin.next_wakeup_fs())
            .min()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the bus never offers a checkpoint");
    }
}

fn source_of(stamp: l2e::Stamp) -> Source {
    Source {
        volts: stamp.voltage,
        siemens: stamp.conductance,
    }
}

/// A bridge run: the bus, the script and the coordinator's summary.
struct Run {
    bus: Bus,
    script: Script,
    summary: RunSummary,
}

/// Run `fixture` through the real coordinator.
fn simulate(fixture: &Fixture) -> Run {
    let mut bus = Bus::new(fixture.pins);
    let mut script = Script::new(fixture.changes.clone());
    let summary = Coordinator::new(Options::default())
        .run_to(&mut script, &mut bus, fixture.stop_fs)
        .unwrap();
    assert_eq!(summary.final_fs, fixture.stop_fs);
    assert_eq!(summary.initial_solves, 1, "the script never reads the bus");
    let run = Run {
        bus,
        script,
        summary,
    };
    assert_shape(fixture, &run);
    run
}

/// How a deck differs from the bridge run, for the negative controls.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Control {
    /// Not at all.
    Faithful,
    /// The two pins' conductance schedules are exchanged: each drives through
    /// the other's resistances.
    ResistancesSwapped,
    /// An open-drain `One` is driven [`V_DD`] through `r_out_high` instead of
    /// releasing the node.
    OneDrivesHigh,
}

/// One pin of the deck: the `PWL` of its source voltage and of its
/// conductance, and its load capacitance.
#[derive(Clone, Debug)]
struct PinDeck {
    volts: Vec<(u64, f64)>,
    siemens: Vec<(u64, f64)>,
    c_load: f64,
}

/// The oracle deck: the circuit and the drive history it replays.
#[derive(Debug)]
struct Deck {
    name: &'static str,
    pins: Vec<PinDeck>,
    /// The bridge's commit ticks, where the oracle must place a point.
    ticks: Vec<u64>,
    stop_fs: u64,
}

impl Deck {
    /// The deck replaying `run`, under `control`.
    fn new(name: &'static str, run: &Run, control: Control) -> Self {
        let mut pins: Vec<PinDeck> = run
            .bus
            .pins
            .iter()
            .map(|state| PinDeck {
                volts: state.corners.iter().map(|&(t, s)| (t, s.volts)).collect(),
                siemens: state.corners.iter().map(|&(t, s)| (t, s.siemens)).collect(),
                c_load: state.spec.c_load,
            })
            .collect();
        match control {
            Control::Faithful => {}
            Control::ResistancesSwapped => {
                let [a, b] = pins.as_mut_slice() else {
                    unreachable!("the deck has two pins");
                };
                std::mem::swap(&mut a.siemens, &mut b.siemens);
            }
            Control::OneDrivesHigh => {
                for (pin, state) in pins.iter_mut().zip(&run.bus.pins) {
                    if state.spec.mode != Mode::OpenDrain {
                        continue;
                    }
                    let high = Source {
                        volts: V_DD,
                        siemens: state.spec.r_out_high.recip(),
                    };
                    for (k, &(tick_fs, logic)) in state.intents.iter().enumerate() {
                        if logic != Logic::One {
                            continue;
                        }
                        let until_fs = state.intents.get(k + 1).map_or(u64::MAX, |next| next.0);
                        // The corner at the intent's own tick is the source a
                        // ramp leaves; every later one of that intent drives high.
                        for ((at_volts, volts), (_, siemens)) in
                            pin.volts.iter_mut().zip(&mut pin.siemens)
                        {
                            if *at_volts > tick_fs && *at_volts <= until_fs {
                                *volts = high.volts;
                                *siemens = high.siemens;
                            }
                        }
                    }
                }
            }
        }
        Self {
            name,
            pins,
            ticks: run
                .bus
                .samples
                .iter()
                .map(|&(tick_fs, _)| tick_fs)
                .collect(),
            stop_fs: run.bus.samples.last().unwrap().0,
        }
    }

    fn text(&self) -> String {
        // Each schedule holds its last corner to the stop tick.
        let schedule = |corners: &[(u64, f64)]| {
            let mut points: Vec<(f64, f64)> = corners
                .iter()
                .map(|&(tick_fs, value)| (seconds(tick_fs), value))
                .collect();
            if points.last().unwrap().0 < seconds(self.stop_fs) {
                points.push(*points.last().unwrap());
            }
            points
                .iter()
                .map(|(time_s, value)| format!("{time_s:e} {value:e}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let mut deck = format!(
            "Bidirectional bus {} replayed for the oracle\n\
             Rpull {NODE} vdd {R_PULL:e}\n\
             Vvdd vdd 0 {V_DD:e}\n\
             Cnode {NODE} 0 {C_NODE:e}\n",
            self.name
        );
        for (i, pin) in self.pins.iter().enumerate() {
            deck.push_str(&format!(
                "Vp{i} src{i} 0 PWL({})\n\
                 Vg{i} g{i} 0 PWL({})\n\
                 Bp{i} src{i} {NODE} I=V(src{i},{NODE})*V(g{i})\n\
                 Cp{i} {NODE} 0 {:e}\n",
                schedule(&pin.volts),
                schedule(&pin.siemens),
                pin.c_load,
            ));
        }
        let ticks: Vec<(u64, f64)> = self.ticks.iter().map(|&tick_fs| (tick_fs, 0.0)).collect();
        deck.push_str(&format!(
            "Vticks ticks 0 PWL({})\n\
             .tran {MAX_STEP_S:e} {} 0 {MAX_STEP_S:e}\n\
             .control\n\
             set filetype=binary\n\
             run\n\
             .endc\n\
             .end\n",
            schedule(&ticks),
            seconds(self.stop_fs),
        ));
        deck
    }
}

/// Run the oracle on `deck` in its own directory and read its rawfile.
fn run_oracle(name: &str, deck: &Deck) -> Result<Raw, String> {
    let dir = unique_dir("ngspice-bidir", name);
    fs::write(dir.join("oracle.cir"), deck.text()).unwrap();
    let log = run_stage(
        &dir,
        "ngspice",
        &["-b", "-r", "oracle.raw", "oracle.cir"],
        "oracle.log",
        TIMEOUT,
    )?;
    let bytes = fs::read(dir.join("oracle.raw")).map_err(|error| {
        format!(
            "ngspice wrote no rawfile: {error}; its files are in {}",
            dir.display()
        )
    })?;
    let raw = read_raw(&bytes, NODE).map_err(|problem| format!("{problem}:\n{log}"))?;
    fs::remove_dir_all(&dir).unwrap();
    Ok(raw)
}

/// The oracle's crossings from its voltages alone, against the pins'
/// thresholds and armed as the comparators are: a trip arms the other
/// threshold. The comparator starts armed to fall from a point at or above
/// [`V_IH`] and to rise otherwise.
fn oracle_crossings(raw: &Raw) -> Vec<Placed> {
    let mut above = raw.volts[0] >= V_IH;
    let mut crossings = Vec::new();
    for pair in 1..raw.len() {
        let before = (raw.times_s[pair - 1], raw.volts[pair - 1]);
        let after = (raw.times_s[pair], raw.volts[pair]);
        let threshold_v = if above { V_IL } else { V_IH };
        if trips(above, before.1, after.1, threshold_v) {
            crossings.push(Placed {
                time_fs: interpolate(before, after, threshold_v) * FS_PER_SECOND,
                rising: !above,
            });
            above = !above;
        }
    }
    crossings
}

/// The logic a receiver derives from a trajectory: its initial level and
/// every change, at the tick it took effect.
#[derive(Debug, PartialEq)]
struct Levels {
    initial: Logic,
    changes: Vec<(f64, Logic)>,
}

/// The levels the oracle's voltage alone implies, by the receiver rule of
/// "# Logic" with the pins' glitch filter `t_glitch_fs` and no grace window.
fn oracle_levels(raw: &Raw, t_glitch_fs: f64) -> Levels {
    let region = |volts: f64| {
        if volts <= V_IL {
            Some(Logic::Zero)
        } else if volts >= V_IH {
            Some(Logic::One)
        } else {
            None
        }
    };
    let mut accepted = region(raw.volts[0]).unwrap_or(Logic::X);
    let initial = accepted;
    let mut pending: Option<(Logic, f64)> = None;
    let mut changes = Vec::new();
    for (&time_s, &volts) in raw.times_s.iter().zip(&raw.volts) {
        let at_fs = time_s * FS_PER_SECOND;
        let level = region(volts);
        // A timer due before this sample, or at it while the sample still
        // supports it, takes effect at its deadline.
        if let Some((target, deadline_fs)) = pending {
            let due = deadline_fs < at_fs - TICK_MATCH_FS
                || (deadline_fs <= at_fs + TICK_MATCH_FS && level == Some(target));
            if due {
                pending = None;
                if accepted != target {
                    accepted = target;
                    changes.push((deadline_fs, target));
                }
            }
        }
        match level {
            // The sample contradicts any candidate for the other level.
            Some(level) if level == accepted => {
                pending = pending.filter(|(target, _)| *target == level)
            }
            Some(level) => {
                if !pending.is_some_and(|(target, _)| target == level) {
                    pending = Some((level, at_fs + t_glitch_fs));
                }
            }
            // No grace window: a sample in the band drops any candidate.
            None => pending = None,
        }
    }
    Levels { initial, changes }
}

/// How close the oracle came: the largest errors, each within tolerance.
#[derive(Debug)]
struct Agreement {
    ticks: usize,
    max_voltage_error_v: f64,
    crossings: usize,
    max_time_error_fs: f64,
    changes: usize,
    max_logic_error_fs: f64,
}

/// Compare the bridge run with the oracle's rawfile, listing every
/// disagreement.
fn compare(run: &Run, raw: &Raw) -> Result<Agreement, String> {
    let bus = &run.bus;
    let mut problems = Vec::new();
    let mut max_voltage_error_v: f64 = 0.0;
    for &(tick_fs, expected) in &bus.samples {
        match raw.at_tick(tick_fs) {
            Ok(measured) => {
                let error_v = (measured - expected).abs();
                max_voltage_error_v = max_voltage_error_v.max(error_v);
                if error_v > VOLTAGE_TOLERANCE_V {
                    problems.push(format!(
                        "at {tick_fs} fs the oracle's node voltage is {measured:e} V, \
                         the bridge's {expected:e} V: {error_v:e} V apart, \
                         over {VOLTAGE_TOLERANCE_V:e} V"
                    ));
                }
            }
            Err(problem) => problems.push(problem),
        }
    }
    let oracle = oracle_crossings(raw);
    if (raw.volts[0] >= V_IH) == bus.initial_armed_high[0] {
        problems.push(format!(
            "the oracle starts {} its thresholds, the bridge's comparators {}",
            if raw.volts[0] >= V_IH {
                "above"
            } else {
                "below"
            },
            if !bus.initial_armed_high[0] {
                "above"
            } else {
                "below"
            }
        ));
    }
    let mut max_time_error_fs: f64 = 0.0;
    if oracle.len() != bus.crossings.len() {
        problems.push(format!(
            "the oracle's trajectory crosses {} times, the bridge's comparators {}",
            oracle.len(),
            bus.crossings.len()
        ));
    }
    for (crossing, &(tick_fs, rising)) in oracle.iter().zip(&bus.crossings) {
        if crossing.rising != rising {
            problems.push(format!(
                "the oracle's crossing at {:.3} fs {} while the bridge's comparator at \
                 {tick_fs} fs goes {}",
                crossing.time_fs,
                if crossing.rising { "rises" } else { "falls" },
                if rising { "up" } else { "down" }
            ));
        }
        let error_fs = (crossing.time_fs - tick_fs as f64).abs();
        max_time_error_fs = max_time_error_fs.max(error_fs);
        if error_fs > TIME_TOLERANCE_FS {
            problems.push(format!(
                "the oracle crosses at {:.3} fs, the bridge's comparator at {tick_fs} fs: \
                 {error_fs:.3} fs apart, over {TIME_TOLERANCE_FS:e} fs",
                crossing.time_fs
            ));
        }
    }
    let mut changes = 0;
    let mut max_logic_error_fs: f64 = 0.0;
    for i in 0..PINS {
        let oracle = oracle_levels(raw, T_GLITCH as f64);
        if oracle.initial != bus.initial_levels[i] {
            problems.push(format!(
                "pin {i}: the oracle's voltage alone starts {oracle_initial:?}, the bridge's receiver {bridge_initial:?}",
                oracle_initial = oracle.initial,
                bridge_initial = bus.initial_levels[i]
            ));
        }
        if oracle.changes.len() != bus.levels[i].len() {
            problems.push(format!(
                "pin {i}: the oracle's voltage alone changes the level {} times, \
                 the bridge's receiver {}",
                oracle.changes.len(),
                bus.levels[i].len()
            ));
        }
        for ((at_fs, level), &(tick_fs, expected)) in oracle.changes.iter().zip(&bus.levels[i]) {
            changes += 1;
            if *level != expected {
                problems.push(format!(
                    "pin {i}: the oracle's voltage alone changes the level to {level:?} at \
                     {at_fs:.3} fs, the bridge's receiver to {expected:?} at {tick_fs} fs"
                ));
            }
            let error_fs = (at_fs - tick_fs as f64).abs();
            max_logic_error_fs = max_logic_error_fs.max(error_fs);
            if error_fs > LOGIC_TIME_TOLERANCE_FS {
                problems.push(format!(
                    "pin {i}: the oracle's level changes at {at_fs:.3} fs, the bridge's at \
                     {tick_fs} fs: {error_fs:.3} fs apart, over {LOGIC_TIME_TOLERANCE_FS:e} fs"
                ));
            }
        }
    }
    if problems.is_empty() {
        Ok(Agreement {
            ticks: bus.samples.len(),
            max_voltage_error_v,
            crossings: oracle.len(),
            max_time_error_fs,
            changes,
            max_logic_error_fs,
        })
    } else {
        Err(problems.join("\n"))
    }
}

/// Whether `ngspice` is on the path, printing its banner when it is. Without
/// it an ordinary run skips; under `COSIM_BRIDGE_REQUIRE_NGSPICE` it fails.
fn oracle_on_path() -> bool {
    required_ngspice(None, TIMEOUT, "the bidirectional comparison cannot run").is_some()
}

/// Replay `fixture` through the oracle under `control` and compare. An
/// oracle that cannot be launched, read or parsed is a failure of the test,
/// not a disagreement.
fn check(fixture: &Fixture, control: Control, name: &'static str) -> Result<Agreement, String> {
    let run = simulate(fixture);
    let deck = Deck::new(name, &run, control);
    let raw = run_oracle(name, &deck).unwrap_or_else(|error| panic!("{error}"));
    compare(&run, &raw)
}

fn report(name: &str, fixture: &Fixture, agreement: &Agreement) {
    eprintln!(
        "{name}: {} commit ticks within {:.1e} V (oracle bound {:.1e} V, plant bound {:.1e} V), \
         {} crossings within {:.3} fs, {} level changes within {:.3} fs",
        agreement.ticks,
        agreement.max_voltage_error_v,
        oracle_error_bound_v(&fixture.pins, fixture.ramped_fs),
        ramp_error_bound_v(&fixture.pins, fixture.stop_fs),
        agreement.crossings,
        agreement.max_time_error_fs,
        agreement.changes,
        agreement.max_logic_error_fs,
    );
}

/// One bridge run held to its own shape: the crossings, the levels and the
/// levels the digital side was shown, which the oracle comparisons then take
/// as given.
fn assert_shape(fixture: &Fixture, run: &Run) {
    assert_eq!(
        run.summary.crossings, fixture.crossings,
        "{:?}",
        run.bus.crossings
    );
    assert_eq!(run.bus.crossings.len(), fixture.crossings);
    for (i, levels) in run.bus.levels.iter().enumerate() {
        let actual: Vec<Logic> = levels.iter().map(|(_, level)| *level).collect();
        assert_eq!(actual, fixture.levels, "pin {i}");
    }
    // Every level vector but the first is a change, and all of them were shown.
    let shown: Vec<[Logic; PINS]> = run.script.shown.iter().map(|(_, levels)| *levels).collect();
    assert_eq!(shown.len(), fixture.levels.len() + 1, "{shown:?}");
    assert!(shown.windows(2).all(|pair| pair[0] != pair[1]), "{shown:?}");
}

#[test]
fn an_open_drain_bus_matches_ngspice() {
    if !oracle_on_path() {
        return;
    }
    let fixture = Fixture::open_drain();
    let agreement =
        check(&fixture, Control::Faithful, "open-drain").unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(agreement.crossings, fixture.crossings);
    report("open drain", &fixture, &agreement);
}

/// The live adapter for the open-drain reference fixture. Both masters bind
/// to the same bus. The nominal supply differs from the rail in the deck
/// so a comparator using nominal thresholds will cross at the wrong times.
fn open_drain_engine(fixture: &Fixture) -> NgspiceEngine {
    let pin = fixture.pins[0];
    let mut toml = format!(
        r#"timescale = "1fs"
stop_time = {stop_fs}
[[supply_domains]]
name = "bus"
nominal_voltage = 2.8
vdd_net = "vdd"
vss_net = "0"
[profiles.master]
kind = "bidir"
mode = "open_drain"
[profiles.master.driver]
v_low = {V_SS}
v_high = {V_DD}
r_out_low = {low}
r_out_high = {high}
r_off = {R_OFF}
t_rise = {rise}
t_fall = {fall}
c_load = {load:e}
x_policy = "hold_previous"
[profiles.master.receiver]
v_il = {{ supply_relative = 0.25 }}
v_ih = {{ supply_relative = 0.75 }}
t_glitch = {T_GLITCH}
"#,
        stop_fs = fixture.stop_fs,
        low = pin.r_out_low,
        high = pin.r_out_high,
        rise = pin.t_rise,
        fall = pin.t_fall,
        load = pin.c_load
    );
    let ports = ["a", "b"].map(|name| {
        toml.push_str(&format!(
            "[[bindings]]\ndigital_port = \"{name}\"\nprofile = \"master\"\ndirection = \"bidir\"\n\
             analog_node = \"{NODE}\"\nsupply_domain = \"bus\"\n"
        ));
        Port {
            name: name.into(),
            direction: PortDirection::Inout,
            width: 1,
        }
    });
    let manifest = Manifest::from_toml(&toml, Limits::default()).unwrap();
    let boundary = Boundary::bind(&manifest, &ports, &[NODE], Limits::default()).unwrap();
    // Use adaptive steps through the 100 ps conductance ramps. The 5 ps
    // ceiling also lets the child resolve timer deadlines one tick apart.
    let netlist = format!(
        "Bus\nVdd vdd 0 {V_DD}\nRpull vdd {NODE} {R_PULL}\nCbus {NODE} 0 {C_NODE:e}\n\
         .options reltol=1e-9 chgtol=1e-21 trtol=1"
    );
    NgspiceEngine::from_manifest(
        "ngspice",
        &netlist,
        &manifest,
        boundary,
        &[NODE],
        NgspiceOptions {
            stop_fs: fixture.stop_fs,
            max_step_fs: 5 * PS,
            timeout: TIMEOUT,
        },
    )
    .unwrap()
}

/// The same two masters, scripted intents, bus and tolerances as the
/// reference run. Compare the levels delivered to the digital side and
/// the electrical response of the live adapter.
#[test]
fn a_manifest_open_drain_bus_matches_the_reference_plant() {
    if required_ngspice(Some("ngspice-47"), TIMEOUT, "the live bus needs ngspice-47").is_none() {
        return;
    }
    let fixture = Fixture::open_drain();
    let reference = simulate(&fixture);
    let mut engine = open_drain_engine(&fixture);
    let mut script = Script::new(fixture.changes.clone());
    let summary = Coordinator::new(Options::default())
        .run_to(&mut script, &mut engine, fixture.stop_fs)
        .unwrap();
    assert_eq!(summary.final_fs, fixture.stop_fs);
    assert_eq!(
        script.shown.len(),
        reference.script.shown.len(),
        "{:?}",
        script.shown
    );
    for ((tick, levels), (expected_tick, expected)) in
        script.shown.iter().zip(&reference.script.shown)
    {
        assert_eq!(levels, expected, "inputs at {tick} fs");
        assert!(
            tick.abs_diff(*expected_tick) as f64 <= LOGIC_TIME_TOLERANCE_FS,
            "inputs at {tick} fs, expected {expected_tick}"
        );
    }

    let mut raw = Raw {
        times_s: Vec::new(),
        volts: Vec::new(),
    };
    engine.drain_samples(|tick, volts| {
        raw.times_s.push(seconds(tick));
        raw.volts.push(volts[0]);
    });
    // Each hysteresis crossing also has a preceding entry into the band,
    // which the live adapter reports so a timer can be cancelled there.
    assert_eq!(summary.crossings, 2 * reference.summary.crossings);
    let crossings = oracle_crossings(&raw);
    assert_eq!(crossings.len(), reference.bus.crossings.len());
    for (crossing, &(tick, rising)) in crossings.iter().zip(&reference.bus.crossings) {
        assert_eq!(crossing.rising, rising);
        assert!(
            (crossing.time_fs - tick as f64).abs() <= TIME_TOLERANCE_FS,
            "{crossing:?} expected at {tick} fs"
        );
    }

    // Both starts and ends are commits. The voltage at each end checks the
    // ramp trajectory and the combined pin loads, even while the bus stays low.
    for pin in &reference.bus.pins {
        for &(sample_tick, _) in &pin.corners {
            let expected = reference
                .bus
                .samples
                .iter()
                .find(|(at, _)| *at == sample_tick)
                .unwrap()
                .1;
            let measured = raw.at_tick(sample_tick).unwrap();
            assert!(
                (measured - expected).abs() <= VOLTAGE_TOLERANCE_V,
                "at {sample_tick} fs: {measured} V, expected {expected} V"
            );
        }
    }
}

#[test]
fn tri_state_contention_matches_ngspice() {
    if !oracle_on_path() {
        return;
    }
    let fixture = Fixture::tri_state();
    let agreement =
        check(&fixture, Control::Faithful, "tri-state").unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(agreement.crossings, fixture.crossings);
    report("tri-state contention", &fixture, &agreement);
}

/// The comparison has teeth: with the two contending drivers' resistances
/// exchanged, each drives through the other's, and the contention resolves
/// to another voltage.
#[test]
fn swapping_the_drive_resistances_fails_the_comparison() {
    if !oracle_on_path() {
        return;
    }
    let problem = check(
        &Fixture::tri_state(),
        Control::ResistancesSwapped,
        "tri-state-swapped",
    )
    .expect_err("a deck with the drive resistances exchanged agreed with the bridge");
    eprintln!("a deck with the drive resistances exchanged:\n{problem}");
    assert!(
        problem.contains("node voltage") || problem.contains("cross"),
        "the disagreement is not on the voltages or the crossings:\n{problem}"
    );
}

/// With an open-drain `One` driven high, a released pin fights the one still
/// pulling low instead of leaving the node to the pull-up.
#[test]
fn an_open_drain_one_driven_high_fails_the_comparison() {
    if !oracle_on_path() {
        return;
    }
    let problem = check(
        &Fixture::open_drain(),
        Control::OneDrivesHigh,
        "open-drain-driven-high",
    )
    .expect_err("a deck that drives an open-drain one high agreed with the bridge");
    eprintln!("a deck that drives an open-drain one high:\n{problem}");
    assert!(
        problem.contains("node voltage") || problem.contains("cross"),
        "the disagreement is not on the voltages or the crossings:\n{problem}"
    );
}

#[test]
fn the_open_drain_script_runs_through_the_coordinator_as_scripted() {
    let fixture = Fixture::open_drain();
    let run = simulate(&fixture);
    let bus = &run.bus;
    // Released at tick zero, pulled low by one pin, by both, released by
    // one, by both: the drive ticks and every ramp's end are commits.
    for tick_fs in [NS, NS + 100 * PS, 3 * NS, 5 * NS, 7 * NS, 7 * NS + 100 * PS] {
        assert!(
            bus.samples.iter().any(|&(at_fs, _)| at_fs == tick_fs),
            "no commit at {tick_fs} fs: {:?}",
            bus.samples
        );
    }
    // Each release is a `One`, which the open-drain stage maps to the off
    // stamp: a ramp of the conductance alone, from the drive to a gigohm,
    // with the source voltage at the low rail throughout.
    assert_eq!(bus.pins[0].intents[3], (5 * NS, Logic::One));
    assert_eq!(bus.pins[1].intents[4], (7 * NS, Logic::One));
    for (state, release_fs) in [&bus.pins[0], &bus.pins[1]].iter().zip([5 * NS, 7 * NS]) {
        let corners: Vec<(u64, Source)> = state.corners.clone();
        assert_eq!(corners.len(), 5, "{corners:?}");
        assert_eq!(
            corners[3],
            (
                release_fs,
                Source {
                    volts: V_SS,
                    siemens: 100.0f64.recip()
                }
            )
        );
        assert_eq!(
            corners[4],
            (
                release_fs + 100 * PS,
                Source {
                    volts: V_SS,
                    siemens: R_OFF.recip()
                }
            )
        );
        assert!(corners.iter().all(|(_, source)| source.volts == V_SS));
    }
    // Both released, the node heads for the pull-up's divider, which the
    // two gigohm off resistances lower by a few microvolts; the release
    // started 6.9 ns ago with a time constant of 3 ns, so it is not there yet.
    let settled: Vec<Source> = bus.pins.iter().map(|state| state.settled).collect();
    let (g, j) = bus.total(&settled);
    let divider = V_DD * R_PULL.recip() / (R_PULL.recip() + 2.0 * R_OFF.recip());
    assert!((j / g - divider).abs() < 1.0e-12, "{}", j / g);
    assert!(
        bus.voltage > V_IH && bus.voltage < divider,
        "{}",
        bus.voltage
    );
}

#[test]
fn the_tristate_script_changes_a_drive_in_the_middle_of_a_ramp() {
    let fixture = Fixture::tri_state();
    let run = simulate(&fixture);
    let bus = &run.bus;
    // Pin 0's fall from 5 ns runs 500 ps; pin 1 is driven at 5.25 ns, in
    // the middle of it, and both ramp ends are commits.
    let corners: Vec<u64> = bus.pins[1]
        .corners
        .iter()
        .map(|&(tick_fs, _)| tick_fs)
        .collect();
    assert!(corners.contains(&(5 * NS + 250 * PS)), "{corners:?}");
    let ramp_ends = [5 * NS + 500 * PS, 5 * NS + 250 * PS + 500 * PS];
    for tick_fs in ramp_ends {
        assert!(
            bus.samples.iter().any(|&(at_fs, _)| at_fs == tick_fs),
            "no commit at {tick_fs} fs: {:?}",
            bus.samples
        );
    }
    // And pin 1's rise from 7 ns is interrupted the same way at 7.2 ns.
    let corners: Vec<u64> = bus.pins[0]
        .corners
        .iter()
        .map(|&(tick_fs, _)| tick_fs)
        .collect();
    assert!(corners.contains(&(7 * NS + 200 * PS)), "{corners:?}");
    // The contention of 1 kOhm up against 100 Ohm and the pull-up divides
    // at 0.5 V, which the ramp integrator reaches through the ramp and six
    // time constants of settling, to within a millivolt.
    let contention = V_DD * (R_PULL.recip() + 1.0e-3) / (R_PULL.recip() + 1.0e-3 + 0.01);
    assert!((contention - 0.5).abs() < 1.0e-12);
    assert!(
        bus.samples
            .iter()
            .any(|&(tick_fs, volts)| tick_fs == 3 * NS && (volts - contention).abs() < 1.0e-3),
        "{:?}",
        bus.samples
    );
}

/// The plant's Taylor step is of order four: on a constant stamp, where the
/// closed form is the exponential, halving the step shrinks the error
/// sixteenfold. The step here is deliberately coarse, a twentieth of the time
/// constant, so the error stands clear of the rounding; at the plant's own
/// step it is far below the bound of "# The plant".
#[test]
fn the_taylor_step_is_of_order_four_against_the_closed_form() {
    let c_total = 1.0e-12;
    let coefficients = Coefficients {
        g: 0.01,
        dg: 0.0,
        j: 0.02,
        dj: 0.0,
        ddj: 0.0,
    };
    let rest = coefficients.j / coefficients.g;
    let tau_fs = c_total / coefficients.g * FS_PER_SECOND;
    let start = 3.0;
    let span_fs = 10.0 * tau_fs;
    let closed_form = rest + (start - rest) * (-span_fs / tau_fs).exp();
    let error_at = |step_fs: f64| {
        let mut volts = start;
        let mut at_fs = 0.0;
        while at_fs < span_fs - step_fs / 2.0 {
            volts = taylor_step(&coefficients, c_total, step_fs, volts);
            at_fs += step_fs;
        }
        (volts - closed_form).abs()
    };
    let coarse = error_at(tau_fs / 20.0);
    let fine = error_at(tau_fs / 40.0);
    eprintln!("Taylor step against the exponential: {coarse:e} V at tau/20, {fine:e} V at tau/40");
    assert!(coarse < 1.0e-6 && coarse > 1.0e-11, "error {coarse:e} V");
    let ratio = coarse / fine;
    assert!((12.0..=20.0).contains(&ratio), "error ratio {ratio}");
}

/// The estimates behind the tolerances: the oracle's trapezoidal error and
/// the plant's integration error are both far below the voltage tolerance.
#[test]
fn the_error_bounds_stay_far_below_the_tolerance() {
    for fixture in [Fixture::open_drain(), Fixture::tri_state()] {
        let oracle = oracle_error_bound_v(&fixture.pins, fixture.ramped_fs);
        let plant = ramp_error_bound_v(&fixture.pins, fixture.stop_fs);
        eprintln!(
            "{}: oracle bound {oracle:e} V, plant bound {plant:e} V",
            fixture.name
        );
        assert!(oracle < VOLTAGE_TOLERANCE_V / 5.0, "{oracle:e} V");
        assert!(plant < 1.0e-18, "{plant:e} V");
        let tau_min = tau_min_fs(&fixture.pins);
        // The crossing placement: the interpolation, the oracle's voltage
        // error over the shallowest slope at a threshold, and the bridge's
        // rounding up, all within the time tolerance.
        let interpolation_fs = MAX_STEP_FS.powi(2) / (8.0 * tau_min);
        let shallowest_slope = (V_DD - V_IH)
            / (c_total(&fixture.pins) / (R_PULL.recip() + 2.0 * R_OFF.recip()) * FS_PER_SECOND);
        let over_slope_fs = oracle / shallowest_slope;
        eprintln!(
            "{}: interpolation {interpolation_fs:.3} fs, voltage error over slope {over_slope_fs:.3} fs",
            fixture.name
        );
        assert!(interpolation_fs + over_slope_fs + 1.0 < TIME_TOLERANCE_FS / 100.0);
    }
}

/// The levels a trajectory alone implies follow the receiver rules: a change
/// takes effect a glitch filter after a sample that supports it, a sample
/// that contradicts it or sits in the band drops it, and a timer past its
/// deadline fires at the deadline.
#[test]
fn the_levels_a_trajectory_implies_follow_the_receiver_rules() {
    let ns = |ticks: &[u64], volts: &[f64]| Raw {
        times_s: ticks.iter().map(|&tick_fs| seconds(tick_fs)).collect(),
        volts: volts.to_vec(),
    };
    // High at tick zero; low at 1 ns, supported ever after: Zero at 1.03 ns.
    // High again at 3 ns but contradicted 10 ps later: swallowed. High at
    // 4 ns, held through the deadline: One at 4.03 ns. In the band at 5 ns:
    // nothing. Low at 6 ns, in the band at its deadline: dropped. Low at
    // 7 ns with the next sample at 8 ns: Zero at 7.03 ns.
    let raw = ns(
        &[
            0,
            NS,
            3 * NS,
            3 * NS + 10 * PS,
            4 * NS,
            4 * NS + 20 * PS,
            4 * NS + 30 * PS,
            5 * NS,
            6 * NS,
            6 * NS + 30 * PS,
            7 * NS,
            8 * NS,
        ],
        &[3.0, 0.2, 3.0, 0.2, 3.0, 3.0, 3.0, 1.5, 0.2, 1.5, 0.2, 0.2],
    );
    let levels = oracle_levels(&raw, T_GLITCH as f64);
    assert_eq!(levels.initial, Logic::One);
    let levels_at = levels.changes.clone();
    for ((at_fs, level), (tick_fs, expected)) in levels_at.iter().zip([
        (NS, Logic::Zero),
        (4 * NS, Logic::One),
        (7 * NS, Logic::Zero),
    ]) {
        assert_eq!(*level, expected);
        assert!(
            (at_fs - (tick_fs + T_GLITCH) as f64).abs() < 1.0e-6,
            "{at_fs}"
        );
    }
    assert_eq!(levels.changes.len(), 3);
}
