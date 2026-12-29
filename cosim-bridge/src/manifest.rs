//! Declarative partition-boundary manifest: what crosses between the digital
//! and the analog side of a cosimulation, and with which connect-module
//! parameters. This module parses and validates the document;
//! [`crate::boundary`] binds an accepted one to the connect modules it names.
//!
//! A manifest is one document written in TOML or JSON. Both forms describe the
//! same value tree, so [`Manifest::from_toml`] and [`Manifest::from_json`]
//! accept equivalent documents and return equal manifests. The document has
//! eight fields:
//!
//! - `timescale`: the unit of every time in the document, written as a
//!   Verilog-style magnitude and unit, such as `1ps` or `10ns`. The magnitude
//!   is 1, 10 or 100 (1 when omitted) and the unit one of `fs`, `ps`, `ns`,
//!   `us`, `ms`, `s`.
//! - `precision`: optional digital precision, a positive time in timescale
//!   units; 1 fs when omitted. It is finer than the unit when written as a
//!   fraction, so `precision = 0.001` under `1ns` is 1 ps.
//! - `stop_time`: the simulation stop time, in timescale units.
//! - `max_initial_solves`: optional limit on the initial-state solves at
//!   tick zero, a whole number from 1 to 4 294 967 295; 32 when omitted.
//! - `crossing_time_bound`: optional bound on the time of a solved crossing,
//!   a positive time in timescale units; 1 ps when omitted. It is for an
//!   analog engine to read ([`Manifest::crossing_time_bound_fs`]); the
//!   coordinator does not use it.
//! - `supply_domains`: an array of `{ name, nominal_voltage, vdd_net,
//!   vss_net }` tables.
//! - `profiles`: a table of connect-module profiles, each with a `kind` of
//!   `l2e`, `e2l` or `bidir`. An `l2e` profile holds the fields of
//!   [`l2e::Parameters`] (`v_low`, `v_high`, `r_out_low`, `r_out_high`,
//!   `r_off`, `c_load`, `t_rise`, `t_fall`, and `x_policy`, which defaults to
//!   `mid_rail`). `v_low` and `v_high` each take the forms of a threshold
//!   below (see "Driver levels"). An `e2l` profile holds the fields of [`e2l::Parameters`]:
//!   `v_il` and `v_ih`, each a number (a fixed voltage) or a `{ fixed = .. }`
//!   or `{ supply_relative = .. }` table, plus `t_glitch`, the optional
//!   `t_x_grace` and the optional `delay`, zero when absent. A `bidir` profile adds a `mode` of `open_drain` or
//!   `tri_state` and nests a `driver` and a `receiver` table.
//! - `bindings`: an array of `{ digital_port, bits, direction, profile,
//!   analog_node` or `analog_nodes, supply_domain, power_on }` tables.
//!   `direction` is `l2e`, `e2l` or `bidir` and must agree with the profile's
//!   kind. An `e2l` binding may add `reference_node` or `reference_nodes`.
//!   `power_on` is optional, allowed only where the design reads the port
//!   (`e2l` and `bidir`), and is one of the strings `"0"`, `"1"` or `"x"`,
//!   which every bit of the binding takes; bits that differ need a binding
//!   each. An absent `power_on` means `x`.
//!
//! # Driver levels
//!
//! `v_low` and `v_high` of a driver (an `l2e` profile, or the `driver` of a
//! `bidir` one) are each a number or `{ fixed = .. }` (volts), or
//! `{ supply_relative = alpha }`, the voltage `VSS + alpha * (VDD - VSS)` of
//! the rails of the binding's domain at the time it is driven. The two must
//! be of one kind: a mixed fixed and supply-relative pair is
//! [`Code::InvalidParameter`] at `v_high`, since its order would depend on
//! the solved supply (`supply_relative = 0` is `VSS` itself). Each `alpha`
//! lies in `[0, 1]`, and `v_low` is below `v_high` in either kind, so a
//! relative pair stays ordered on any rails with `VDD` above `VSS`.
//!
//! A supply-relative driver may add `rail_current = true`, so that the output
//! current flows through the domain's `vdd_net` and `vss_net` in the native
//! analog run; absent or `false`, the driver only senses the rails
//! ([`ngspice`](crate::ngspice), module docs, supply current). The key on a
//! fixed-level driver, with either value, is [`Code::InvalidParameter`] at it.
//!
//! # Differences of two nodes
//!
//! An `e2l` receiver watches the voltage of its analog node. With a reference
//! node it watches the difference, `V(analog_node) - V(reference_node)`, as
//! section 5.1 of the co-simulation contract allows, and its thresholds apply
//! to that difference; a supply-relative one resolves as it does for a single
//! node. `reference_nodes` lists one reference per analog node, in the same
//! order, and bits may share a reference. A reference must differ from the
//! node it is paired with. Only `e2l` bindings take one: an `l2e` binding
//! watches nothing, and the receiver of a `bidir` pin watches the pin's own
//! node, so both are [`Code::InvalidValue`].
//!
//! # The contract's fields
//!
//! [Section 5.3 of the co-simulation
//! contract](https://github.com/2AMLogic/capsaicin/blob/7cce265/docs/specs/mixed-signal-cosim.md#53-the-manifest)
//! lists what a manifest holds. Each item lives here:
//!
//! | Contract field | In the document |
//! |---|---|
//! | timescale: the digital precision | `precision` |
//! | timescale: the unit of times | `timescale` |
//! | stop time | `stop_time` |
//! | supplies: name | `supply_domains[].name` |
//! | supplies: positive and negative node | `supply_domains[].vdd_net`, `vss_net` |
//! | supplies: nominal span | `supply_domains[].nominal_voltage` |
//! | ports: digital port and bit slice | `bindings[].digital_port`, `bits` |
//! | ports: direction | `bindings[].direction` |
//! | ports: analog node | `bindings[].analog_node` or `analog_nodes` |
//! | ports: analog node pair | `bindings[].analog_node` and `reference_node`, or their plurals; `e2l` only |
//! | ports: driver or receiver parameters | `bindings[].profile`, naming one of `profiles` |
//! | ports: declared power-on value | `bindings[].power_on` |
//! | limits: initialisation solve limit | `max_initial_solves` |
//! | limits: crossing-time bound | `crossing_time_bound` |
//!
//! [`Manifest::options`] gives the coordinator its precision and solve limit,
//! and [`Boundary::power_on_inputs`](crate::boundary::Boundary::power_on_inputs)
//! the power-on values in the order of its input vector.
//!
//! # Times
//!
//! The connect modules take integer femtoseconds, so every time is the number
//! written in the document times one timescale unit. A time must be a whole
//! number of femtoseconds; nothing is rounded. `12.5` under `1ps` is 12 500 fs,
//! while `0.0005` under `1ps` is rejected with
//! [`Code::TimeNotRepresentable`]. The conversion is exact decimal arithmetic
//! on the number as the document spelled it, exponent included, and never
//! passes through a float: `9007199254740993.0` under `1fs` is
//! 9 007 199 254 740 993 fs, and `1.00000000000000001` is rejected.
//!
//! Every other number is rounded once, to the nearest `f64`, by one
//! conversion for both text forms. A number whose magnitude is beyond `f64`
//! is a syntax error.
//!
//! # The precision grid
//!
//! `stop_time` and every receiver duration (`t_glitch`, `t_x_grace` and
//! `delay`, of an `e2l` profile or the receiver of a `bidir` one) are whole
//! multiples of the precision: [`Code::StopTimeOffGrid`] and
//! [`Code::DurationOffGrid`]. Driver ramp times need not be (contract section 3). A precision that is itself
//! rejected skips the grid rules.
//!
//! # Electrical rules
//!
//! - Every profile's parameters must lie in the ranges the connect-module
//!   constructors enforce: the same limits, checked per field so that one pass
//!   reports every bad field, with the constructors run again as a final gate.
//!   An accepted manifest's profiles therefore all construct. A negative
//!   resistance or time has its own code; any other out-of-range value is
//!   [`Code::InvalidParameter`].
//! - `v_il` must not be above `v_ih`; equal thresholds make a comparator (see
//!   [`crate::connect::e2l`]), with or without a `t_x_grace`, which it
//!   ignores. Two fixed or two supply-relative thresholds
//!   are compared as written. A mixed pair depends on the supply, so it is
//!   resolved for each binding against its supply domain at the nominal
//!   voltage with `v_ss` taken as 0 V, using the receiver's own resolution.
//! - A binding's bit-slice width must equal the number of analog nodes bound
//!   to it. A binding without `bits` is one bit wide; `bits = "7:0"` is eight.
//!   A list of reference nodes has the length of the list of analog nodes.
//!   Analog nodes are listed from the slice's first index to its last.
//! - Two `l2e` bindings must not drive one analog node. Bidirectional pins are
//!   built for shared nodes and receivers only observe, so they never
//!   conflict.
//! - Every `profile` and `supply_domain` reference must name a declared one,
//!   and supply-domain names must be unique.
//!
//! # Diagnostics
//!
//! Every problem, including a syntax or type error, is a [`Diagnostic`] with a
//! stable [`Code`], the path of the offending value and a message that is not
//! part of the stable surface. A failed parse returns a [`Report`]: the
//! diagnostics sorted by code, then path, then message, deduplicated, and cut
//! to [`Limits::max_diagnostics`]. The report gives the total count and a
//! `truncated` flag, and serializes to a fixed JSON document. The codes from
//! [`Code::UnknownPort`] on are not a parse's to report: they belong to
//! [`crate::boundary::Boundary::bind`], which checks a manifest against the
//! ports and nodes of a run and reports in the same form.
//!
//! One pass reports every problem it can. A field that is missing or
//! malformed is reported, and the other fields of its table are still checked;
//! only a rule that needs that field is skipped. A profile or supply domain
//! that is declared but malformed is still a declared one to the bindings
//! that name it.

use crate::connect::bidir::{self, Bidir, Mode};
use crate::connect::e2l::{self, E2lReceiver, Sample, Threshold};
use crate::connect::l2e::{self, L2eDriver, Levels, XPolicy};
use crate::connect::Logic;
use crate::scheduler::Options;
use serde::ser::{SerializeStruct, Serializer};
use serde::Serialize;
use serde_json::value::RawValue;
use serde_json::Value;
use std::collections::btree_map::Entry;
use std::collections::BTreeMap;
use std::fmt;
use std::num::{NonZeroU32, NonZeroU64};
use toml::de::{DeTable, DeValue};
use toml::Spanned;

/// The default cap on the diagnostics a [`Report`] carries.
pub const DEFAULT_MAX_DIAGNOSTICS: usize = 100;

/// The schema identifier every diagnostic report carries.
pub const REPORT_SCHEMA: &str = "cosim-bridge/manifest-diagnostics/1";

/// The crossing-time bound of a manifest that declares none, 1 ps (contract
/// section 4.4).
pub const DEFAULT_CROSSING_TIME_BOUND_FS: NonZeroU64 = match NonZeroU64::new(1_000) {
    Some(bound) => bound,
    None => unreachable!(),
};

/// The least `r_off` the driver accepts; mirrors `L2eDriver::new`.
const R_OFF_MIN: f64 = 1.0e9;

const DOMAIN_FIELDS: &[&str] = &["name", "nominal_voltage", "vdd_net", "vss_net"];
const DRIVER_FIELDS: &[&str] = &[
    "v_low",
    "v_high",
    "r_out_low",
    "r_out_high",
    "r_off",
    "c_load",
    "t_rise",
    "t_fall",
    "x_policy",
    "rail_current",
];
const RECEIVER_FIELDS: &[&str] = &["v_il", "v_ih", "t_glitch", "t_x_grace", "delay"];
const BIDIR_FIELDS: &[&str] = &["kind", "mode", "driver", "receiver"];
const BINDING_FIELDS: &[&str] = &[
    "digital_port",
    "bits",
    "direction",
    "profile",
    "analog_node",
    "analog_nodes",
    "reference_node",
    "reference_nodes",
    "supply_domain",
    "power_on",
];
const POWER_ON: [(&str, Logic); 3] = [("0", Logic::Zero), ("1", Logic::One), ("x", Logic::X)];
const DIRECTIONS: [(&str, Direction); 3] = [
    ("l2e", Direction::L2e),
    ("e2l", Direction::E2l),
    ("bidir", Direction::Bidir),
];
const MODES: [(&str, Mode); 2] = [
    ("open_drain", Mode::OpenDrain),
    ("tri_state", Mode::TriState),
];
const POLICIES: [(&str, XPolicy); 3] = [
    ("mid_rail", XPolicy::MidRail),
    ("hold_previous", XPolicy::HoldPrevious),
    ("fault", XPolicy::Fault),
];

/// Bounds on a diagnostic report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// The most diagnostics a [`Report`] lists; the rest are only counted.
    pub max_diagnostics: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_diagnostics: DEFAULT_MAX_DIAGNOSTICS,
        }
    }
}

/// The stable code of a [`Diagnostic`]. The string of each code is part of the
/// public surface; new codes may be added, existing ones are not renamed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Code {
    /// The text is not valid TOML or JSON.
    SyntaxError,
    /// A value is not of the type its field requires, or is not finite.
    InvalidType,
    /// A required field is absent.
    MissingField,
    /// A field is not part of the manifest.
    UnknownField,
    /// A value is outside the vocabulary of its field.
    InvalidValue,
    /// A time is negative.
    NegativeTime,
    /// A resistance is negative.
    NegativeResistance,
    /// A time is not a whole number of femtoseconds.
    TimeNotRepresentable,
    /// A connect-module parameter is outside its documented range.
    InvalidParameter,
    /// `v_il` is above `v_ih`.
    ThresholdsUnordered,
    /// A binding names a supply domain that is not declared.
    UnknownSupplyDomain,
    /// A binding names a profile that is not declared.
    UnknownProfile,
    /// A supply domain name, or a port of the list given to the binder, is
    /// declared more than once.
    DuplicateName,
    /// Two `l2e` bindings drive one analog node.
    DuplicateL2eDriver,
    /// A binding's bit-slice width differs from its analog node count.
    WidthMismatch,
    /// The precision is zero.
    ZeroPrecision,
    /// The initialisation solve limit is zero.
    ZeroSolveLimit,
    /// The crossing-time bound is zero; a negative one is
    /// [`Self::NegativeTime`].
    ZeroCrossingBound,
    /// The stop time is not a whole multiple of the precision.
    StopTimeOffGrid,
    /// A receiver duration is not a whole multiple of the precision.
    DurationOffGrid,
    /// A binding with no digital input declares a power-on value.
    PowerOnWithoutInput,
    /// A binding names a digital port the engine does not expose.
    UnknownPort,
    /// A binding's direction does not fit the port it names.
    PortDirection,
    /// An index of a binding's bit-slice is not below the port's width.
    BitOutOfRange,
    /// A binding without `bits` names a port wider than one bit.
    BitsRequired,
    /// A binding names an analog node the plant does not solve.
    UnknownNode,
    /// A digital bit is claimed by two bindings.
    DuplicateBit,
    /// No binding claims a port the design reads.
    UnboundInput,
    /// A boundary signal's name is empty, holds a character the trace cannot
    /// record, or is already taken.
    UnrecordableName,
}

impl Code {
    /// The stable string of this code.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::SyntaxError => "syntax_error",
            Self::InvalidType => "invalid_type",
            Self::MissingField => "missing_field",
            Self::UnknownField => "unknown_field",
            Self::InvalidValue => "invalid_value",
            Self::NegativeTime => "negative_time",
            Self::NegativeResistance => "negative_resistance",
            Self::TimeNotRepresentable => "time_not_representable",
            Self::InvalidParameter => "invalid_parameter",
            Self::ThresholdsUnordered => "thresholds_unordered",
            Self::UnknownSupplyDomain => "unknown_supply_domain",
            Self::UnknownProfile => "unknown_profile",
            Self::DuplicateName => "duplicate_name",
            Self::DuplicateL2eDriver => "duplicate_l2e_driver",
            Self::WidthMismatch => "width_mismatch",
            Self::ZeroPrecision => "zero_precision",
            Self::ZeroSolveLimit => "zero_solve_limit",
            Self::ZeroCrossingBound => "zero_crossing_bound",
            Self::StopTimeOffGrid => "stop_time_off_grid",
            Self::DurationOffGrid => "duration_off_grid",
            Self::PowerOnWithoutInput => "power_on_without_input",
            Self::UnknownPort => "unknown_port",
            Self::PortDirection => "port_direction",
            Self::BitOutOfRange => "bit_out_of_range",
            Self::BitsRequired => "bits_required",
            Self::UnknownNode => "unknown_node",
            Self::DuplicateBit => "duplicate_bit",
            Self::UnboundInput => "unbound_input",
            Self::UnrecordableName => "unrecordable_name",
        }
    }
}

impl fmt::Display for Code {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// One problem found in a manifest.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Diagnostic {
    /// The stable code of the rule that failed.
    pub code: Code,
    /// The location of the offending value, such as `bindings[2].profile`.
    /// Nonempty keys containing only ASCII letters, digits, `_` or `-` use
    /// dotted notation. Other keys use a bracketed JSON string, as in
    /// `profiles["pin.driver"].r_off`. The document itself has an empty path.
    pub path: String,
    /// A human-readable explanation. Not a stable surface.
    pub message: String,
}

impl PartialOrd for Diagnostic {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Diagnostic {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.code
            .as_str()
            .cmp(other.code.as_str())
            .then_with(|| self.path.cmp(&other.path))
            .then_with(|| self.message.cmp(&other.message))
    }
}

/// The diagnostics of a failed parse, sorted, deduplicated and capped.
///
/// The JSON document is, in this field order:
///
/// ```text
/// {
///   "schema": "cosim-bridge/manifest-diagnostics/1",
///   "max_diagnostics": 100,
///   "total": 2,
///   "truncated": false,
///   "diagnostics": [
///     { "code": "unknown_supply_domain", "path": "bindings[0].supply_domain", "message": "..." }
///   ]
/// }
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Report {
    /// The cap that was applied.
    pub max_diagnostics: usize,
    /// The number of distinct diagnostics found, including those cut off.
    pub total: usize,
    /// Whether [`Self::diagnostics`] is shorter than [`Self::total`].
    pub truncated: bool,
    /// The diagnostics kept, sorted by code, then path, then message.
    pub diagnostics: Vec<Diagnostic>,
}

impl Report {
    /// The report of `diagnostics` under `limits`: sorted by code, then
    /// path, then message, deduplicated and cut to `max_diagnostics`.
    pub(crate) fn from_diagnostics(mut diagnostics: Vec<Diagnostic>, limits: Limits) -> Self {
        diagnostics.sort();
        diagnostics.dedup();
        let total = diagnostics.len();
        let truncated = total > limits.max_diagnostics;
        diagnostics.truncate(limits.max_diagnostics);
        Self {
            max_diagnostics: limits.max_diagnostics,
            total,
            truncated,
            diagnostics,
        }
    }

    /// The report as compact JSON with the schema [`REPORT_SCHEMA`].
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).expect("a diagnostic report always serializes")
    }
}

impl Serialize for Report {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut state = serializer.serialize_struct("Report", 5)?;
        state.serialize_field("schema", REPORT_SCHEMA)?;
        state.serialize_field("max_diagnostics", &self.max_diagnostics)?;
        state.serialize_field("total", &self.total)?;
        state.serialize_field("truncated", &self.truncated)?;
        state.serialize_field("diagnostics", &self.diagnostics)?;
        state.end()
    }
}

/// A validated partition-boundary manifest.
#[derive(Clone, Debug, PartialEq)]
pub struct Manifest {
    /// Femtoseconds in one timescale unit of the source document.
    pub timescale_fs: u64,
    /// The digital precision in femtoseconds.
    pub precision_fs: NonZeroU64,
    /// The simulation stop time in femtoseconds.
    pub stop_time_fs: u64,
    /// The limit on initial-state solves at tick zero.
    pub max_initial_solves: NonZeroU32,
    /// The bound on the time of a solved crossing in femtoseconds, for an
    /// analog engine; the coordinator does not use it.
    pub crossing_time_bound_fs: NonZeroU64,
    /// The declared supply domains, in document order.
    pub supply_domains: Vec<SupplyDomain>,
    /// The connect-module profiles, by name.
    pub profiles: BTreeMap<String, Profile>,
    /// The port bindings, in document order.
    pub bindings: Vec<Binding>,
}

/// One supply domain.
#[derive(Clone, Debug, PartialEq)]
pub struct SupplyDomain {
    /// The name bindings refer to.
    pub name: String,
    /// The nominal `v_dd` of the domain in volts, with `v_ss` taken as 0 V.
    pub nominal_voltage: f64,
    /// The analog net of the high rail.
    pub vdd_net: String,
    /// The analog net of the low rail.
    pub vss_net: String,
}

/// A connect-module profile.
#[derive(Clone, Debug, PartialEq)]
pub enum Profile {
    /// A logic-to-electrical driver.
    L2e(L2eProfile),
    /// An electrical-to-logic receiver.
    E2l(E2lProfile),
    /// A driver and a receiver on one shared node.
    Bidir(BidirProfile),
}

/// The profile of a logic-to-electrical driver.
#[derive(Clone, Debug, PartialEq)]
pub struct L2eProfile {
    /// Whether `v_low` and `v_high` are volts or fractions of the supply.
    pub levels: Levels,
    /// Low level, in the unit of `levels`.
    pub v_low: f64,
    /// High level, in the unit of `levels`.
    pub v_high: f64,
    /// Low-state output resistance in ohms.
    pub r_out_low: f64,
    /// High-state output resistance in ohms.
    pub r_out_high: f64,
    /// High-impedance resistance to the low rail in ohms.
    pub r_off: f64,
    /// Pin-to-reference capacitance in farads.
    pub c_load: f64,
    /// Rising transition duration in femtoseconds.
    pub t_rise_fs: u64,
    /// Falling transition duration in femtoseconds.
    pub t_fall_fs: u64,
    /// Treatment of an unknown digital input.
    pub x_policy: XPolicy,
    /// Whether the output current is drawn from and returned to the solved
    /// rails (module docs, driver levels). Only a supply-relative driver may
    /// set it. It is a property of the circuit around the driver, so
    /// [`L2eProfile::parameters`] does not carry it.
    pub rail_current: bool,
}

impl L2eProfile {
    /// The driver parameters this profile describes.
    pub fn parameters(&self) -> l2e::Parameters {
        l2e::Parameters {
            levels: self.levels,
            v_low: self.v_low,
            v_high: self.v_high,
            r_out_low: self.r_out_low,
            r_out_high: self.r_out_high,
            r_off: self.r_off,
            c_load: self.c_load,
            t_rise: self.t_rise_fs,
            t_fall: self.t_fall_fs,
            x_policy: self.x_policy,
        }
    }
}

/// The profile of an electrical-to-logic receiver.
#[derive(Clone, Debug, PartialEq)]
pub struct E2lProfile {
    /// The low threshold.
    pub v_il: Threshold,
    /// The high threshold.
    pub v_ih: Threshold,
    /// The inertial filter duration in femtoseconds.
    pub t_glitch_fs: u64,
    /// The unknown-level grace window in femtoseconds; `None` never emits X.
    pub t_x_grace_fs: Option<u64>,
    /// The added delay of every emitted change in femtoseconds.
    pub delay_fs: u64,
}

impl E2lProfile {
    /// The receiver parameters this profile describes.
    pub fn parameters(&self) -> e2l::Parameters {
        e2l::Parameters {
            v_il: self.v_il,
            v_ih: self.v_ih,
            t_glitch: self.t_glitch_fs,
            t_x_grace: self.t_x_grace_fs,
            delay: self.delay_fs,
        }
    }
}

/// The profile of a bidirectional pin.
#[derive(Clone, Debug, PartialEq)]
pub struct BidirProfile {
    /// Which drive intents the output stage realises.
    pub mode: Mode,
    /// The outgoing side.
    pub driver: L2eProfile,
    /// The incoming side.
    pub receiver: E2lProfile,
}

/// The way a binding crosses the boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Digital to analog.
    L2e,
    /// Analog to digital.
    E2l,
    /// Both ways on one shared node.
    Bidir,
}

impl Direction {
    /// The string the manifest uses for this direction.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::L2e => "l2e",
            Self::E2l => "e2l",
            Self::Bidir => "bidir",
        }
    }
}

impl fmt::Display for Direction {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl Profile {
    /// The direction of bindings that may use this profile.
    pub fn direction(&self) -> Direction {
        match self {
            Self::L2e(_) => Direction::L2e,
            Self::E2l(_) => Direction::E2l,
            Self::Bidir(_) => Direction::Bidir,
        }
    }
}

/// A `msb:lsb` part-select of a digital port; both bounds are inclusive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BitSlice {
    /// The first index of the slice as written.
    pub msb: u32,
    /// The last index of the slice as written.
    pub lsb: u32,
}

impl BitSlice {
    /// The number of bits in the slice.
    pub fn width(self) -> u64 {
        (i64::from(self.msb) - i64::from(self.lsb)).unsigned_abs() + 1
    }
}

/// One digital port, or part of one, bound to analog nodes.
#[derive(Clone, Debug, PartialEq)]
pub struct Binding {
    /// The digital port, in the engine's hierarchical-name syntax.
    pub digital_port: String,
    /// The part of the port that is bound; `None` binds one bit.
    pub bits: Option<BitSlice>,
    /// The way the binding crosses the boundary.
    pub direction: Direction,
    /// The name of the connect-module profile.
    pub profile: String,
    /// The analog nodes, one per bit from the slice's first index to its last.
    pub analog_nodes: Vec<String>,
    /// The reference node of each analog node, in the same order, of an `e2l`
    /// binding that watches differences; empty when it watches single nodes.
    pub reference_nodes: Vec<String>,
    /// The name of the supply domain.
    pub supply_domain: String,
    /// The level every digital input bit of the binding holds while the
    /// design first settles tick zero; [`Logic::X`] when none is declared,
    /// and always for an `l2e` binding.
    pub power_on: Logic,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Format {
    Toml,
    Json,
}

/// One timescale unit is `magnitude * 10^exponent` femtoseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Unit {
    magnitude: u64,
    exponent: u32,
}

impl Unit {
    fn femtoseconds(self) -> u64 {
        self.magnitude * 10u64.pow(self.exponent)
    }
}

fn child(path: &str, key: &str) -> String {
    if key.is_empty()
        || !key
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
    {
        let quoted = serde_json::to_string(key).expect("a string always serializes");
        return format!("{path}[{quoted}]");
    }
    if path.is_empty() {
        key.to_string()
    } else {
        format!("{path}.{key}")
    }
}

fn index_path(path: &str, index: usize) -> String {
    format!("{path}[{index}]")
}

fn fields_with(key: &'static str, fields: &[&'static str]) -> Vec<&'static str> {
    let mut known = vec![key];
    known.extend_from_slice(fields);
    known
}

fn parse_timescale(text: &str) -> Option<Unit> {
    let (magnitude, unit) = match text.as_bytes().first()? {
        b'1' if text.starts_with("100") => (100, &text[3..]),
        b'1' if text.starts_with("10") => (10, &text[2..]),
        b'1' => (1, &text[1..]),
        _ => (1, text),
    };
    let exponent = match unit {
        "fs" => 0,
        "ps" => 3,
        "ns" => 6,
        "us" => 9,
        "ms" => 12,
        "s" => 15,
        _ => return None,
    };
    Some(Unit {
        magnitude,
        exponent,
    })
}

fn parse_bits(text: &str) -> Option<BitSlice> {
    fn index(digits: &str) -> Option<u32> {
        if !digits.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        digits.parse().ok()
    }
    match text.split_once(':') {
        None => Some(BitSlice {
            msb: index(text)?,
            lsb: index(text)?,
        }),
        Some((msb, lsb)) => Some(BitSlice {
            msb: index(msb)?,
            lsb: index(lsb)?,
        }),
    }
}

/// A number as the document spelled it, with the `f64` nearest to it.
#[derive(Clone, Debug, PartialEq)]
struct Literal {
    /// The decimal: `[-]digits[.digits][(e|E)[+|-]digits]`.
    text: String,
    /// `text` rounded once, to the nearest `f64`. Always finite.
    value: f64,
}

impl Literal {
    /// The literal of a decimal, or `None` when its magnitude is beyond `f64`.
    fn new(text: &str) -> Option<Self> {
        // TOML decimals have already been normalized to JSON number syntax.
        // Use the same correctly rounded conversion as the JSON syntax pass.
        let value = serde_json::from_str::<f64>(text).ok()?;
        Some(Self {
            text: text.to_string(),
            value,
        })
    }
}

/// A document value. Both text forms are read into this one tree, so one
/// validator serves both and equivalent documents give equal manifests. A
/// number stays the decimal the document spelled until a field decides what it
/// means, so a time is never rounded on the way in.
#[derive(Clone, Debug, PartialEq)]
enum Node {
    /// JSON `null`.
    Null,
    /// TOML `nan` or `inf`.
    NotFinite,
    /// A TOML date or time.
    Datetime,
    Bool(bool),
    Number(Literal),
    String(String),
    Array(Vec<Node>),
    Table(Table),
}

type Table = BTreeMap<String, Node>;

/// Whether a decimal literal is below zero; `-0` and `-0.0e5` are not.
fn is_negative(text: &str) -> bool {
    text.strip_prefix('-').is_some_and(|magnitude| {
        magnitude
            .bytes()
            .take_while(|byte| !matches!(byte, b'e' | b'E'))
            .any(|byte| matches!(byte, b'1'..=b'9'))
    })
}

/// The exponent of a decimal literal. One beyond `i64` saturates: a literal
/// would need more digits than a document can hold for that to change whether
/// its value fits.
fn decimal_exponent(text: &str) -> Option<i64> {
    let (negative, digits) = match text.strip_prefix('-') {
        Some(digits) => (true, digits),
        None => (false, text.strip_prefix('+').unwrap_or(text)),
    };
    if digits.is_empty() || !digits.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    let magnitude = digits.parse().unwrap_or(i64::MAX);
    Some(if negative { -magnitude } else { magnitude })
}

/// `text` timescale units as a whole number of femtoseconds, or `None` when
/// the product is not a whole number or does not fit. `text` is a decimal
/// literal, `[-]digits[.digits][(e|E)[+|-]digits]`, and its sign is ignored.
/// The arithmetic is exact: no digit of the literal is rounded away.
fn scale_decimal(text: &str, unit: Unit) -> Option<u64> {
    let text = text.strip_prefix('-').unwrap_or(text);
    let (mantissa, exponent) = match text.split_once(['e', 'E']) {
        Some((mantissa, exponent)) => (mantissa, decimal_exponent(exponent)?),
        None => (text, 0),
    };
    let (whole, fraction) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    if whole.is_empty()
        || !whole
            .bytes()
            .chain(fraction.bytes())
            .all(|b| b.is_ascii_digit())
    {
        return None;
    }
    // The value is `digits * 10^shift` units, with the zeros at either end of
    // the digits folded away. What is left has no factor of ten, so more than
    // 38 digits of it (the most `u128` always holds) can only be a value that
    // is not whole or does not fit, and failing to parse them is the answer.
    let digits = format!("{whole}{fraction}");
    let digits = digits.trim_start_matches('0');
    let significant = digits.trim_end_matches('0');
    if significant.is_empty() {
        return Some(0);
    }
    let shift = exponent
        .saturating_sub(i64::try_from(fraction.len()).ok()?)
        .saturating_add(i64::try_from(digits.len() - significant.len()).ok()?)
        .saturating_add(i64::from(unit.exponent));
    let digits: u128 = significant.parse().ok()?;
    let digits = digits.checked_mul(u128::from(unit.magnitude))?;
    let value = if shift >= 0 {
        let power = 10u128.checked_pow(u32::try_from(shift).ok()?)?;
        digits.checked_mul(power)?
    } else {
        let divisor = 10u128.checked_pow(u32::try_from(shift.unsigned_abs()).ok()?)?;
        if digits % divisor != 0 {
            return None;
        }
        digits / divisor
    };
    u64::try_from(value).ok()
}

fn syntax_error(message: String) -> Diagnostic {
    Diagnostic {
        code: Code::SyntaxError,
        path: String::new(),
        message,
    }
}

/// The one-based line and character column of a byte offset in a document.
fn position(text: &str, offset: usize) -> (usize, usize) {
    let before = text.get(..offset).unwrap_or(text);
    let line = before.matches('\n').count() + 1;
    let start = before.rfind('\n').map_or(0, |index| index + 1);
    (line, before[start..].chars().count() + 1)
}

/// What is wrong with a document that cannot be read, and the byte offset of
/// it when the reader knows one.
type Unreadable = (Option<usize>, String);

fn read(text: &str, format: Format) -> Result<Node, Diagnostic> {
    let (form, node) = match format {
        Format::Toml => ("TOML", read_toml(text)),
        Format::Json => ("JSON", read_json(text)),
    };
    node.map_err(|(offset, message)| {
        let at = offset
            .map(|offset| {
                let (line, column) = position(text, offset);
                format!(" at line {line}, column {column}")
            })
            .unwrap_or_default();
        syntax_error(format!("invalid {form}{at}: {message}"))
    })
}

fn read_toml(text: &str) -> Result<Node, Unreadable> {
    let document = DeTable::parse(text).map_err(|error| {
        (
            error.span().map(|span| span.start),
            error.message().to_string(),
        )
    })?;
    toml_table(document.get_ref())
}

fn toml_table(table: &DeTable<'_>) -> Result<Node, Unreadable> {
    table
        .iter()
        .map(|(key, value)| Ok((key.get_ref().to_string(), toml_node(value)?)))
        .collect::<Result<Table, Unreadable>>()
        .map(Node::Table)
}

fn toml_node(value: &Spanned<DeValue<'_>>) -> Result<Node, Unreadable> {
    let out_of_range = || (Some(value.span().start), "number out of range".to_string());
    // The parser hands a number over without its `_` separators; a leading
    // `+` is the only other spelling a decimal literal does not have.
    let number = |text: &str| {
        Literal::new(text.strip_prefix('+').unwrap_or(text))
            .map(Node::Number)
            .ok_or_else(out_of_range)
    };
    match value.get_ref() {
        DeValue::String(text) => Ok(Node::String(text.to_string())),
        DeValue::Integer(integer) if integer.radix() == 10 => number(integer.as_str()),
        DeValue::Integer(integer) => u128::from_str_radix(integer.as_str(), integer.radix())
            .map_err(|_| out_of_range())
            .and_then(|integer| number(&integer.to_string())),
        DeValue::Float(float) => match float.as_str() {
            text if text.ends_with("inf") || text.ends_with("nan") => Ok(Node::NotFinite),
            text => number(text),
        },
        DeValue::Boolean(value) => Ok(Node::Bool(*value)),
        DeValue::Datetime(_) => Ok(Node::Datetime),
        DeValue::Array(items) => items
            .iter()
            .map(toml_node)
            .collect::<Result<_, _>>()
            .map(Node::Array),
        DeValue::Table(table) => toml_table(table),
    }
}

fn read_json(text: &str) -> Result<Node, Unreadable> {
    let unreadable = |error: serde_json::Error| (None, error.to_string());
    // The first read is the syntax check, with the positions, nesting limit
    // and number range of `serde_json`. Its tree holds each number as a float,
    // so the second read keeps the text of every value instead.
    serde_json::from_str::<Value>(text).map_err(unreadable)?;
    json_node(serde_json::from_str(text).map_err(unreadable)?)
}

fn json_node(raw: &RawValue) -> Result<Node, Unreadable> {
    let unreadable = |error: serde_json::Error| (None, error.to_string());
    let text = raw.get();
    match text.as_bytes().first() {
        Some(b'{') => serde_json::from_str::<BTreeMap<String, &RawValue>>(text)
            .map_err(unreadable)?
            .into_iter()
            .map(|(key, value)| Ok((key, json_node(value)?)))
            .collect::<Result<Table, Unreadable>>()
            .map(Node::Table),
        Some(b'[') => serde_json::from_str::<Vec<&RawValue>>(text)
            .map_err(unreadable)?
            .into_iter()
            .map(json_node)
            .collect::<Result<_, _>>()
            .map(Node::Array),
        Some(b'"') => serde_json::from_str(text)
            .map(Node::String)
            .map_err(unreadable),
        Some(b't') => Ok(Node::Bool(true)),
        Some(b'f') => Ok(Node::Bool(false)),
        Some(b'n') => Ok(Node::Null),
        _ => Literal::new(text)
            .map(Node::Number)
            .ok_or_else(|| (None, format!("number `{text}` out of range"))),
    }
}

struct Builder {
    unit: Option<Unit>,
    /// The precision the grid rules check against; `None` when the document's
    /// is rejected.
    precision_fs: Option<NonZeroU64>,
    diags: Vec<Diagnostic>,
}

/// The numbers of a driver profile as read. A field is `None` when the
/// document gives no valid value for it, which a diagnostic at that field
/// already says; only the rules that need it are skipped.
#[derive(Clone, Copy)]
struct DriverNumbers {
    v_low: Option<Threshold>,
    v_high: Option<Threshold>,
    r_out_low: Option<f64>,
    r_out_high: Option<f64>,
    r_off: Option<f64>,
    c_load: Option<f64>,
}

/// A declared profile as its bindings see it. Each part is `None` when the
/// document does not give it validly, so a binding is still checked against
/// the parts that are intact.
#[derive(Clone, Copy, Default)]
struct Declared {
    kind: Option<Direction>,
    /// `(v_il, v_ih)` of an `e2l` profile, or of the receiver of a `bidir` one.
    thresholds: Option<(Threshold, Threshold)>,
}

/// The supply domains by name, each with its nominal voltage where the
/// document gives a valid one. A domain declared with another field malformed
/// is still a declared domain.
type DeclaredDomains = BTreeMap<String, Option<f64>>;

/// A binding as read, with the paths its diagnostics refer to.
struct Placed {
    path: String,
    port: Option<String>,
    direction: Option<Direction>,
    /// One entry per bound node, `None` for a malformed one.
    nodes: Vec<Option<String>>,
    nodes_path: String,
    listed: bool,
    /// The binding, when every field of it is valid.
    binding: Option<Binding>,
}

impl Placed {
    /// The binding as a diagnostic names it.
    fn label(&self) -> String {
        match &self.port {
            Some(port) => format!("`{}` (`{port}`)", self.path),
            None => format!("`{}`", self.path),
        }
    }
}

impl Builder {
    fn new() -> Self {
        Self {
            unit: None,
            precision_fs: None,
            diags: Vec::new(),
        }
    }

    fn push(&mut self, code: Code, path: &str, message: impl Into<String>) {
        self.diags.push(Diagnostic {
            code,
            path: path.to_string(),
            message: message.into(),
        });
    }

    fn diagnosed(&self, path: &str) -> bool {
        self.diags.iter().any(|diagnostic| diagnostic.path == path)
    }

    fn finish(self, manifest: Option<Manifest>, limits: Limits) -> Result<Manifest, Report> {
        let report = Report::from_diagnostics(self.diags, limits);
        match (manifest, report.total) {
            (Some(manifest), 0) => Ok(manifest),
            _ => Err(report),
        }
    }

    fn unexpected(&mut self, value: &Node, path: &str, expected: &str) {
        let found = match value {
            Node::Null => "`null`",
            Node::NotFinite => "`nan` or `inf`, which are not finite numbers",
            Node::Datetime => "a date or time",
            Node::Bool(_) => "a boolean",
            Node::Number(_) => "a number",
            Node::String(_) => "a string",
            Node::Array(_) => "an array",
            Node::Table(_) => "a table",
        };
        self.push(
            Code::InvalidType,
            path,
            format!("expected {expected}, found {found}"),
        );
    }

    fn table<'a>(&mut self, value: &'a Node, path: &str) -> Option<&'a Table> {
        match value {
            Node::Table(table) => Some(table),
            _ => {
                self.unexpected(value, path, "a table");
                None
            }
        }
    }

    fn array<'a>(&mut self, value: &'a Node, path: &str) -> Option<&'a [Node]> {
        match value {
            Node::Array(items) => Some(items),
            _ => {
                self.unexpected(value, path, "an array");
                None
            }
        }
    }

    fn required<'a>(&mut self, table: &'a Table, path: &str, key: &str) -> Option<&'a Node> {
        match table.get(key) {
            Some(value) => Some(value),
            None => {
                self.push(
                    Code::MissingField,
                    &child(path, key),
                    format!("`{key}` is required"),
                );
                None
            }
        }
    }

    fn unknown_fields(&mut self, table: &Table, path: &str, known: &[&str]) {
        for key in table.keys().filter(|key| !known.contains(&key.as_str())) {
            self.push(
                Code::UnknownField,
                &child(path, key),
                format!("unknown field `{key}`"),
            );
        }
    }

    fn number(&mut self, value: &Node, path: &str) -> Option<f64> {
        match value {
            Node::Number(number) => Some(number.value),
            _ => {
                self.unexpected(value, path, "a finite number");
                None
            }
        }
    }

    fn req_number(&mut self, table: &Table, path: &str, key: &str) -> Option<f64> {
        self.required(table, path, key)
            .and_then(|value| self.number(value, &child(path, key)))
    }

    fn req_resistance(&mut self, table: &Table, path: &str, key: &str) -> Option<f64> {
        let value = self.required(table, path, key)?;
        let field = child(path, key);
        if matches!(value, Node::Number(number) if is_negative(&number.text)) {
            self.push(
                Code::NegativeResistance,
                &field,
                format!("`{key}` must not be negative"),
            );
            return None;
        }
        self.number(value, &field)
    }

    fn string(&mut self, value: &Node, path: &str) -> Option<String> {
        let Node::String(text) = value else {
            self.unexpected(value, path, "a string");
            return None;
        };
        if text.is_empty() {
            self.push(Code::InvalidValue, path, "must not be empty");
            return None;
        }
        Some(text.clone())
    }

    fn req_string(&mut self, table: &Table, path: &str, key: &str) -> Option<String> {
        self.required(table, path, key)
            .and_then(|value| self.string(value, &child(path, key)))
    }

    /// The items of an array of strings, `None` for each malformed one, so
    /// that every item is checked and the array keeps its length.
    fn strings(&mut self, value: &Node, path: &str) -> Option<Vec<Option<String>>> {
        let items = self.array(value, path)?;
        Some(
            items
                .iter()
                .enumerate()
                .map(|(index, item)| self.string(item, &index_path(path, index)))
                .collect(),
        )
    }

    fn enumerated<T: Copy>(
        &mut self,
        value: &Node,
        path: &str,
        label: &str,
        options: &[(&str, T)],
    ) -> Option<T> {
        let text = self.string(value, path)?;
        match options.iter().find(|(name, _)| *name == text) {
            Some((_, option)) => Some(*option),
            None => {
                let names: Vec<String> = options
                    .iter()
                    .map(|(name, _)| format!("`{name}`"))
                    .collect();
                self.push(
                    Code::InvalidValue,
                    path,
                    format!(
                        "unknown {label} `{text}`; expected one of {}",
                        names.join(", ")
                    ),
                );
                None
            }
        }
    }

    fn time(&mut self, value: &Node, path: &str) -> Option<u64> {
        let Node::Number(Literal { text, .. }) = value else {
            self.unexpected(value, path, "a time");
            return None;
        };
        if is_negative(text) {
            self.push(
                Code::NegativeTime,
                path,
                format!("`{text}` is negative; a time must not be"),
            );
            return None;
        }
        let unit = self.unit?;
        match scale_decimal(text, unit) {
            Some(femtoseconds) => Some(femtoseconds),
            None => {
                self.push(
                    Code::TimeNotRepresentable,
                    path,
                    format!(
                        "`{text}` timescale units is not a whole number of femtoseconds; one unit is {} fs",
                        unit.femtoseconds()
                    ),
                );
                None
            }
        }
    }

    fn req_time(&mut self, table: &Table, path: &str, key: &str) -> Option<u64> {
        self.required(table, path, key)
            .and_then(|value| self.time(value, &child(path, key)))
    }

    /// A time that must be above zero; zero is reported as `zero`.
    fn positive_time(&mut self, value: &Node, path: &str, zero: Code) -> Option<NonZeroU64> {
        let time_fs = NonZeroU64::new(self.time(value, path)?);
        if time_fs.is_none() {
            self.push(zero, path, "must be above zero");
        }
        time_fs
    }

    /// Report a time that is not a whole multiple of the precision.
    fn on_grid(&mut self, time_fs: Option<u64>, path: &str, code: Code) {
        if let (Some(time_fs), Some(precision_fs)) = (time_fs, self.precision_fs) {
            if !time_fs.is_multiple_of(precision_fs.get()) {
                self.push(
                    code,
                    path,
                    format!(
                        "{time_fs} fs is not a whole multiple of the precision, {precision_fs} fs"
                    ),
                );
            }
        }
    }

    fn solve_limit(&mut self, value: &Node, path: &str) -> Option<NonZeroU32> {
        let Node::Number(Literal { text, .. }) = value else {
            self.unexpected(value, path, "a whole number");
            return None;
        };
        let one = Unit {
            magnitude: 1,
            exponent: 0,
        };
        let limit = scale_decimal(text, one)
            .filter(|_| !is_negative(text))
            .and_then(|limit| u32::try_from(limit).ok());
        let Some(limit) = limit else {
            self.push(
                Code::InvalidValue,
                path,
                format!("`{text}` is not a whole number from 1 to {}", u32::MAX),
            );
            return None;
        };
        let limit = NonZeroU32::new(limit);
        if limit.is_none() {
            self.push(Code::ZeroSolveLimit, path, "must be above zero");
        }
        limit
    }

    fn timescale(&mut self, value: &Node, path: &str) -> Option<Unit> {
        let text = self.string(value, path)?;
        match parse_timescale(&text) {
            Some(unit) => Some(unit),
            None => {
                self.push(
                    Code::InvalidValue,
                    path,
                    format!(
                        "`{text}` is not a timescale; expected a magnitude of 1, 10 or 100 and a unit of fs, ps, ns, us, ms or s, such as `1ps`"
                    ),
                );
                None
            }
        }
    }

    fn threshold(&mut self, value: &Node, path: &str) -> Option<Threshold> {
        match value {
            Node::Number(_) => Some(Threshold::Fixed(self.number(value, path)?)),
            _ => {
                let table = self.table(value, path)?;
                self.unknown_fields(table, path, &["fixed", "supply_relative"]);
                match (table.get("fixed"), table.get("supply_relative")) {
                    (Some(fixed), None) => {
                        Some(Threshold::Fixed(self.number(fixed, &child(path, "fixed"))?))
                    }
                    (None, Some(relative)) => Some(Threshold::SupplyRelative(
                        self.number(relative, &child(path, "supply_relative"))?,
                    )),
                    (Some(_), Some(_)) => {
                        self.push(
                            Code::InvalidValue,
                            path,
                            "`fixed` and `supply_relative` are mutually exclusive",
                        );
                        None
                    }
                    (None, None) => {
                        self.push(
                            Code::MissingField,
                            path,
                            "`fixed` or `supply_relative` is required",
                        );
                        None
                    }
                }
            }
        }
    }

    fn gate(&mut self, path: &str, name: &'static str, error: impl fmt::Display) {
        let path = child(path, name);
        if !self.diagnosed(&path) {
            self.push(
                Code::InvalidParameter,
                &path,
                format!("rejected by the connect-module constructor: {error}"),
            );
        }
    }

    fn check_driver(&mut self, numbers: &DriverNumbers, path: &str) {
        for (key, level) in [("v_low", numbers.v_low), ("v_high", numbers.v_high)] {
            if let Some(Threshold::SupplyRelative(alpha)) = level {
                if !(0.0..=1.0).contains(&alpha) {
                    self.push(
                        Code::InvalidParameter,
                        &child(path, key),
                        format!("`{key}` supply fraction {alpha} must lie in [0, 1]"),
                    );
                }
            }
        }
        let unordered = match (numbers.v_low, numbers.v_high) {
            (Some(Threshold::Fixed(low)), Some(Threshold::Fixed(high))) if high <= low => Some(
                format!("`v_high` ({high} V) must be above `v_low` ({low} V)"),
            ),
            (Some(Threshold::SupplyRelative(low)), Some(Threshold::SupplyRelative(high)))
                if high <= low =>
            {
                Some(format!(
                    "`v_high` ({high} of the supply span) must be above `v_low` ({low} of the supply span)"
                ))
            }
            (Some(Threshold::Fixed(_)), Some(Threshold::SupplyRelative(_)))
            | (Some(Threshold::SupplyRelative(_)), Some(Threshold::Fixed(_))) => Some(
                "`v_low` and `v_high` must both be fixed or both be supply-relative".to_string(),
            ),
            _ => None,
        };
        if let Some(message) = unordered {
            self.push(Code::InvalidParameter, &child(path, "v_high"), message);
        }
        for (key, resistance) in [
            ("r_out_low", numbers.r_out_low),
            ("r_out_high", numbers.r_out_high),
        ] {
            let Some(resistance) = resistance else {
                continue;
            };
            if resistance <= 0.0 || !resistance.recip().is_finite() {
                self.push(
                    Code::InvalidParameter,
                    &child(path, key),
                    format!("`{key}` must be positive with a finite reciprocal"),
                );
            }
        }
        if let Some(r_off) = numbers.r_off {
            if r_off < R_OFF_MIN {
                self.push(
                    Code::InvalidParameter,
                    &child(path, "r_off"),
                    format!("`r_off` must be at least {R_OFF_MIN} ohm"),
                );
            }
        }
        if numbers.c_load.is_some_and(|c_load| c_load < 0.0) {
            self.push(
                Code::InvalidParameter,
                &child(path, "c_load"),
                "`c_load` must not be negative",
            );
        }
    }

    /// A driver profile. Every field is read and every rule whose inputs are
    /// valid is checked, whatever is wrong with the other fields.
    fn driver(&mut self, table: &Table, path: &str) -> Option<L2eProfile> {
        let numbers = DriverNumbers {
            v_low: self
                .required(table, path, "v_low")
                .and_then(|value| self.threshold(value, &child(path, "v_low"))),
            v_high: self
                .required(table, path, "v_high")
                .and_then(|value| self.threshold(value, &child(path, "v_high"))),
            r_out_low: self.req_resistance(table, path, "r_out_low"),
            r_out_high: self.req_resistance(table, path, "r_out_high"),
            r_off: self.req_resistance(table, path, "r_off"),
            c_load: self.req_number(table, path, "c_load"),
        };
        let t_rise_fs = self.req_time(table, path, "t_rise");
        let t_fall_fs = self.req_time(table, path, "t_fall");
        let x_policy = match table.get("x_policy") {
            None => Some(XPolicy::MidRail),
            Some(value) => self.enumerated(value, &child(path, "x_policy"), "x_policy", &POLICIES),
        };
        let rail_current = match table.get("rail_current") {
            None => Some(false),
            Some(Node::Bool(draws)) => Some(*draws),
            Some(value) => {
                self.unexpected(value, &child(path, "rail_current"), "a boolean");
                None
            }
        };
        if table.get("rail_current").is_some()
            && matches!(
                (numbers.v_low, numbers.v_high),
                (Some(Threshold::Fixed(_)), Some(Threshold::Fixed(_)))
            )
        {
            self.push(
                Code::InvalidParameter,
                &child(path, "rail_current"),
                "`rail_current` needs supply-relative `v_low` and `v_high`",
            );
        }
        self.check_driver(&numbers, path);
        let (levels, v_low, v_high) = match (numbers.v_low?, numbers.v_high?) {
            (Threshold::Fixed(low), Threshold::Fixed(high)) => (Levels::Volts, low, high),
            (Threshold::SupplyRelative(low), Threshold::SupplyRelative(high)) => {
                (Levels::SupplyFraction, low, high)
            }
            _ => return None,
        };
        let profile = L2eProfile {
            levels,
            v_low,
            v_high,
            r_out_low: numbers.r_out_low?,
            r_out_high: numbers.r_out_high?,
            r_off: numbers.r_off?,
            c_load: numbers.c_load?,
            t_rise_fs: t_rise_fs?,
            t_fall_fs: t_fall_fs?,
            x_policy: x_policy?,
            rail_current: rail_current?,
        };
        if let Err(error @ l2e::Error::InvalidParameter(name)) =
            L2eDriver::new(profile.parameters())
        {
            self.gate(path, name, error);
        }
        Some(profile)
    }

    fn check_receiver(&mut self, v_il: Option<Threshold>, v_ih: Option<Threshold>, path: &str) {
        for (key, threshold) in [("v_il", v_il), ("v_ih", v_ih)] {
            if let Some(Threshold::SupplyRelative(alpha)) = threshold {
                if !(0.0..=1.0).contains(&alpha) {
                    self.push(
                        Code::InvalidParameter,
                        &child(path, key),
                        format!("`{key}` supply fraction {alpha} must lie in [0, 1]"),
                    );
                }
            }
        }
        let unordered = match (v_il, v_ih) {
            (Some(Threshold::Fixed(low)), Some(Threshold::Fixed(high))) if low > high => {
                Some(format!("`v_il` ({low} V) must not be above `v_ih` ({high} V)"))
            }
            (Some(Threshold::SupplyRelative(low)), Some(Threshold::SupplyRelative(high)))
                if low > high =>
            {
                Some(format!(
                    "`v_il` ({low} of the supply span) must not be above `v_ih` ({high} of the supply span)"
                ))
            }
            _ => None,
        };
        if let Some(message) = unordered {
            self.push(Code::ThresholdsUnordered, &child(path, "v_ih"), message);
        }
    }

    /// A receiver profile, with its threshold pair apart: the bindings order
    /// a mixed pair against their supply even when a time of the profile is
    /// malformed.
    fn receiver(
        &mut self,
        table: &Table,
        path: &str,
    ) -> (Option<(Threshold, Threshold)>, Option<E2lProfile>) {
        let v_il = self
            .required(table, path, "v_il")
            .and_then(|value| self.threshold(value, &child(path, "v_il")));
        let v_ih = self
            .required(table, path, "v_ih")
            .and_then(|value| self.threshold(value, &child(path, "v_ih")));
        let t_glitch_fs = self.req_time(table, path, "t_glitch");
        let t_x_grace_fs = match table.get("t_x_grace") {
            None => Some(None),
            Some(value) => self.time(value, &child(path, "t_x_grace")).map(Some),
        };
        let delay_fs = match table.get("delay") {
            None => Some(0),
            Some(value) => self.time(value, &child(path, "delay")),
        };
        self.check_receiver(v_il, v_ih, path);
        for (key, time_fs) in [
            ("t_glitch", t_glitch_fs),
            ("t_x_grace", t_x_grace_fs.flatten()),
            ("delay", delay_fs),
        ] {
            self.on_grid(time_fs, &child(path, key), Code::DurationOffGrid);
        }
        let thresholds = v_il.zip(v_ih);
        let profile = match (thresholds, t_glitch_fs, t_x_grace_fs, delay_fs) {
            (Some((v_il, v_ih)), Some(t_glitch_fs), Some(t_x_grace_fs), Some(delay_fs)) => {
                Some(E2lProfile {
                    v_il,
                    v_ih,
                    t_glitch_fs,
                    t_x_grace_fs,
                    delay_fs,
                })
            }
            _ => None,
        };
        if let Some(Err(error @ e2l::Error::InvalidParameter(name))) = profile
            .as_ref()
            .map(|profile| E2lReceiver::new(profile.parameters()))
        {
            self.gate(path, name, error);
        }
        (thresholds, profile)
    }

    fn bidir(
        &mut self,
        table: &Table,
        path: &str,
    ) -> (Option<(Threshold, Threshold)>, Option<BidirProfile>) {
        let mode = self
            .required(table, path, "mode")
            .and_then(|value| self.enumerated(value, &child(path, "mode"), "mode", &MODES));
        let driver_path = child(path, "driver");
        let driver = self
            .required(table, path, "driver")
            .and_then(|value| self.table(value, &driver_path))
            .and_then(|driver| {
                self.unknown_fields(driver, &driver_path, DRIVER_FIELDS);
                self.driver(driver, &driver_path)
            });
        let receiver_path = child(path, "receiver");
        let (thresholds, receiver) = self
            .required(table, path, "receiver")
            .and_then(|value| self.table(value, &receiver_path))
            .map(|receiver| {
                self.unknown_fields(receiver, &receiver_path, RECEIVER_FIELDS);
                self.receiver(receiver, &receiver_path)
            })
            .unwrap_or_default();
        let profile = match (mode, driver, receiver) {
            (Some(mode), Some(driver), Some(receiver)) => Some(BidirProfile {
                mode,
                driver,
                receiver,
            }),
            _ => None,
        };
        let constructed = profile.as_ref().map(|profile| {
            Bidir::new(
                profile.mode,
                profile.driver.parameters(),
                profile.receiver.parameters(),
            )
        });
        if let Some(Err(error)) = constructed {
            match error {
                bidir::Error::Driver(l2e::Error::InvalidParameter(name)) => {
                    self.gate(&driver_path, name, error);
                }
                bidir::Error::Receiver(e2l::Error::InvalidParameter(name)) => {
                    self.gate(&receiver_path, name, error);
                }
                _ => {}
            }
        }
        (thresholds, profile)
    }

    /// A profile as its bindings see it, and the profile itself when every
    /// field of it is valid.
    fn profile(&mut self, value: &Node, path: &str) -> (Declared, Option<Profile>) {
        let Some(table) = self.table(value, path) else {
            return Default::default();
        };
        let kind = self
            .required(table, path, "kind")
            .and_then(|value| self.enumerated(value, &child(path, "kind"), "kind", &DIRECTIONS));
        // Which fields a profile has depends on its kind, so nothing else of
        // it can be checked without one.
        let Some(kind) = kind else {
            return Default::default();
        };
        let (thresholds, profile, known) = match kind {
            Direction::L2e => (
                None,
                self.driver(table, path).map(Profile::L2e),
                fields_with("kind", DRIVER_FIELDS),
            ),
            Direction::E2l => {
                let (thresholds, receiver) = self.receiver(table, path);
                (
                    thresholds,
                    receiver.map(Profile::E2l),
                    fields_with("kind", RECEIVER_FIELDS),
                )
            }
            Direction::Bidir => {
                let (thresholds, pin) = self.bidir(table, path);
                (thresholds, pin.map(Profile::Bidir), BIDIR_FIELDS.to_vec())
            }
        };
        self.unknown_fields(table, path, &known);
        let declared = Declared {
            kind: Some(kind),
            thresholds,
        };
        (declared, profile)
    }

    /// Every declared profile as its bindings see it, and the valid profiles.
    fn profiles(
        &mut self,
        value: &Node,
        path: &str,
    ) -> (BTreeMap<String, Declared>, BTreeMap<String, Profile>) {
        let mut declared = BTreeMap::new();
        let mut profiles = BTreeMap::new();
        for (name, value) in self.table(value, path).into_iter().flatten() {
            let (seen, profile) = self.profile(value, &child(path, name));
            declared.insert(name.clone(), seen);
            profiles.extend(profile.map(|profile| (name.clone(), profile)));
        }
        (declared, profiles)
    }

    /// Every declared supply domain, and the valid ones in document order.
    fn supply_domains(&mut self, value: &Node, path: &str) -> (DeclaredDomains, Vec<SupplyDomain>) {
        let mut declared = DeclaredDomains::new();
        let mut domains = Vec::new();
        for (index, item) in self.array(value, path).into_iter().flatten().enumerate() {
            domains.extend(self.domain(item, &index_path(path, index), &mut declared));
        }
        (declared, domains)
    }

    fn domain(
        &mut self,
        value: &Node,
        path: &str,
        declared: &mut DeclaredDomains,
    ) -> Option<SupplyDomain> {
        let table = self.table(value, path)?;
        let name = self.req_string(table, path, "name");
        let nominal_voltage = self.req_number(table, path, "nominal_voltage");
        let vdd_net = self.req_string(table, path, "vdd_net");
        let vss_net = self.req_string(table, path, "vss_net");
        self.unknown_fields(table, path, DOMAIN_FIELDS);
        if let Some(nominal_voltage) = nominal_voltage.filter(|voltage| *voltage <= 0.0) {
            self.push(
                Code::InvalidParameter,
                &child(path, "nominal_voltage"),
                format!(
                    "`nominal_voltage` ({nominal_voltage} V) must be above 0 V: it is the domain's nominal `v_dd` with `v_ss` taken as 0 V"
                ),
            );
        }
        if let Some(name) = &name {
            match declared.entry(name.clone()) {
                Entry::Vacant(entry) => {
                    entry.insert(nominal_voltage);
                }
                Entry::Occupied(_) => self.push(
                    Code::DuplicateName,
                    &child(path, "name"),
                    format!("supply domain `{name}` is declared more than once"),
                ),
            }
        }
        Some(SupplyDomain {
            name: name?,
            nominal_voltage: nominal_voltage?,
            vdd_net: vdd_net?,
            vss_net: vss_net?,
        })
    }

    fn bindings(
        &mut self,
        value: &Node,
        path: &str,
        domains: &DeclaredDomains,
        profiles: &BTreeMap<String, Declared>,
    ) -> Vec<Binding> {
        let mut placed = Vec::new();
        for (index, item) in self.array(value, path).into_iter().flatten().enumerate() {
            placed.extend(self.binding(item, &index_path(path, index), domains, profiles));
        }
        self.check_drivers(&placed);
        placed
            .into_iter()
            .filter_map(|placed| placed.binding)
            .collect()
    }

    /// A binding. Every field is read, and each rule runs on the fields it
    /// needs whatever is wrong with the others.
    fn binding(
        &mut self,
        value: &Node,
        path: &str,
        domains: &DeclaredDomains,
        profiles: &BTreeMap<String, Declared>,
    ) -> Option<Placed> {
        let table = self.table(value, path)?;
        let digital_port = self.req_string(table, path, "digital_port");
        let bits_field = table.get("bits");
        let bits = bits_field.and_then(|value| self.bits(value, &child(path, "bits")));
        let direction = self.required(table, path, "direction").and_then(|value| {
            self.enumerated(value, &child(path, "direction"), "direction", &DIRECTIONS)
        });
        let profile = self.req_string(table, path, "profile");
        let supply_domain = self.req_string(table, path, "supply_domain");
        let (nodes, listed, nodes_path) =
            match (table.get("analog_node"), table.get("analog_nodes")) {
                (Some(single), None) => {
                    let nodes_path = child(path, "analog_node");
                    let node = self.string(single, &nodes_path);
                    (Some(vec![node]), false, nodes_path)
                }
                (None, Some(list)) => {
                    let nodes_path = child(path, "analog_nodes");
                    (self.strings(list, &nodes_path), true, nodes_path)
                }
                (Some(_), Some(_)) => {
                    self.push(
                        Code::InvalidValue,
                        path,
                        "`analog_node` and `analog_nodes` are mutually exclusive",
                    );
                    (None, false, path.to_string())
                }
                (None, None) => {
                    self.push(
                        Code::MissingField,
                        path,
                        "`analog_node` or `analog_nodes` is required",
                    );
                    (None, false, path.to_string())
                }
            };
        let power_on_path = child(path, "power_on");
        let power_on = match table.get("power_on") {
            None => Some(Logic::X),
            Some(value) => {
                if direction == Some(Direction::L2e) {
                    self.push(
                        Code::PowerOnWithoutInput,
                        &power_on_path,
                        "an `l2e` binding has no digital input to hold a power-on value",
                    );
                }
                self.enumerated(value, &power_on_path, "power-on value", &POWER_ON)
            }
        };
        self.unknown_fields(table, path, BINDING_FIELDS);
        let references = self.references(table, path, direction, nodes.as_deref());

        // The width rule needs how many nodes are bound, malformed ones
        // included, and a `bits` that is absent or valid.
        let count = nodes
            .as_ref()
            .filter(|_| bits_field.is_none() || bits.is_some())
            .map(Vec::len);
        let width = bits.map_or(1, BitSlice::width);
        if let Some(count) = count.filter(|count| u64::try_from(*count) != Ok(width)) {
            let message = match bits {
                Some(bits) => format!(
                    "bit-slice `{}:{}` is {width} bits wide but {count} analog nodes are bound",
                    bits.msb, bits.lsb
                ),
                None => format!(
                    "a binding without `bits` is one bit wide but {count} analog nodes are bound"
                ),
            };
            self.push(Code::WidthMismatch, &nodes_path, message);
        }

        let declared = profile.as_ref().and_then(|name| {
            let declared = profiles.get(name).copied();
            if declared.is_none() {
                self.push(
                    Code::UnknownProfile,
                    &child(path, "profile"),
                    format!("no profile is named `{name}`"),
                );
            }
            declared
        });
        let kind = declared.and_then(|declared| declared.kind);
        if let (Some(direction), Some(kind), Some(name)) = (direction, kind, &profile) {
            if kind != direction {
                self.push(
                    Code::InvalidValue,
                    &child(path, "direction"),
                    format!(
                        "direction `{direction}` needs an `{direction}` profile, but `{name}` is `{kind}`"
                    ),
                );
            }
        }

        let nominal = supply_domain.as_ref().and_then(|name| {
            let nominal = domains.get(name).copied();
            if nominal.is_none() {
                self.push(
                    Code::UnknownSupplyDomain,
                    &child(path, "supply_domain"),
                    format!("no supply domain is named `{name}`"),
                );
            }
            nominal.flatten()
        });

        // A mixed threshold pair is ordered against the supply of each binding
        // that uses the profile as its own kind.
        let thresholds = declared
            .filter(|_| direction.is_some() && kind == direction)
            .and_then(|declared| declared.thresholds);
        if let (Some((v_il, v_ih)), Some(v_dd), Some(domain)) = (
            thresholds,
            nominal.filter(|voltage| *voltage > 0.0),
            &supply_domain,
        ) {
            let sample = Sample {
                v_in: 0.0,
                v_dd,
                v_ss: 0.0,
            };
            let resolved = E2lReceiver::new(e2l::Parameters {
                v_il,
                v_ih,
                t_glitch: 0,
                t_x_grace: None,
                delay: 0,
            })
            .and_then(|receiver| receiver.thresholds(sample));
            if resolved == Err(e2l::Error::InvalidThresholds) {
                self.push(
                    Code::ThresholdsUnordered,
                    &child(path, "profile"),
                    format!(
                        "`v_il` is above `v_ih` when resolved against supply domain `{domain}` at its nominal voltage {v_dd} V with `v_ss` taken as 0 V"
                    ),
                );
            }
        }

        let analog_nodes = nodes
            .as_ref()
            .and_then(|nodes| nodes.iter().cloned().collect::<Option<Vec<String>>>());
        let binding = match (
            &digital_port,
            direction,
            profile,
            supply_domain,
            analog_nodes,
            power_on,
            references,
        ) {
            (
                Some(digital_port),
                Some(direction),
                Some(profile),
                Some(supply_domain),
                Some(analog_nodes),
                Some(power_on),
                Some(reference_nodes),
            ) => Some(Binding {
                digital_port: digital_port.clone(),
                bits,
                direction,
                profile,
                analog_nodes,
                reference_nodes,
                supply_domain,
                power_on,
            }),
            _ => None,
        };
        Some(Placed {
            path: path.to_string(),
            port: digital_port,
            direction,
            nodes: nodes.unwrap_or_default(),
            nodes_path,
            listed,
            binding,
        })
    }

    /// The reference nodes of a binding, empty when it names none, or `None`
    /// when what it names is not usable. `nodes` are its analog nodes.
    fn references(
        &mut self,
        table: &Table,
        path: &str,
        direction: Option<Direction>,
        nodes: Option<&[Option<String>]>,
    ) -> Option<Vec<String>> {
        let (names, listed, names_path) =
            match (table.get("reference_node"), table.get("reference_nodes")) {
                (None, None) => return Some(Vec::new()),
                (Some(single), None) => {
                    let names_path = child(path, "reference_node");
                    let name = self.string(single, &names_path);
                    (vec![name], false, names_path)
                }
                (None, Some(list)) => {
                    let names_path = child(path, "reference_nodes");
                    (self.strings(list, &names_path)?, true, names_path)
                }
                (Some(_), Some(_)) => {
                    self.push(
                        Code::InvalidValue,
                        path,
                        "`reference_node` and `reference_nodes` are mutually exclusive",
                    );
                    return None;
                }
            };
        let mut usable = true;
        if let Some(direction) = direction.filter(|direction| *direction != Direction::E2l) {
            self.push(
                Code::InvalidValue,
                &names_path,
                format!(
                    "only an `e2l` binding takes a reference node, but this one is `{direction}`"
                ),
            );
            usable = false;
        }
        if let Some(nodes) = nodes {
            if nodes.len() != names.len() {
                self.push(
                    Code::WidthMismatch,
                    &names_path,
                    format!(
                        "{} reference nodes are named for {} analog nodes",
                        names.len(),
                        nodes.len()
                    ),
                );
                usable = false;
            }
            for (index, (node, name)) in nodes.iter().zip(&names).enumerate() {
                if node.is_some() && node == name {
                    let name_path = if listed {
                        index_path(&names_path, index)
                    } else {
                        names_path.clone()
                    };
                    self.push(
                        Code::InvalidValue,
                        &name_path,
                        "a reference node must differ from the node it is the reference of",
                    );
                    usable = false;
                }
            }
        }
        let names = names.into_iter().collect::<Option<Vec<String>>>();
        names.filter(|_| usable)
    }

    fn bits(&mut self, value: &Node, path: &str) -> Option<BitSlice> {
        let text = self.string(value, path)?;
        match parse_bits(&text) {
            Some(bits) => Some(bits),
            None => {
                self.push(
                    Code::InvalidValue,
                    path,
                    format!(
                        "`{text}` is not a bit-slice; expected `msb:lsb` such as `7:0`, or a single index such as `3`"
                    ),
                );
                None
            }
        }
    }

    /// Two `l2e` bindings on one node conflict. The rule needs only the
    /// direction and the nodes of a binding, so one that is malformed
    /// elsewhere still counts.
    fn check_drivers(&mut self, bindings: &[Placed]) {
        let mut first: BTreeMap<&str, &Placed> = BTreeMap::new();
        for placed in bindings {
            if placed.direction != Some(Direction::L2e) {
                continue;
            }
            for (index, node) in placed.nodes.iter().enumerate() {
                let Some(node) = node else {
                    continue;
                };
                let node_path = if placed.listed {
                    index_path(&placed.nodes_path, index)
                } else {
                    placed.nodes_path.clone()
                };
                match first.get(node.as_str()) {
                    None => {
                        first.insert(node.as_str(), placed);
                    }
                    Some(earlier) => self.push(
                        Code::DuplicateL2eDriver,
                        &node_path,
                        format!(
                            "analog node `{node}` is driven by the `l2e` binding {} and again by {}",
                            earlier.label(),
                            placed.label()
                        ),
                    ),
                }
            }
        }
    }

    fn manifest(&mut self, value: &Node) -> Option<Manifest> {
        let root = self.table(value, "")?;
        let unit = self
            .required(root, "", "timescale")
            .and_then(|value| self.timescale(value, "timescale"));
        self.unit = unit;
        // The grid rules of the stop time and the profiles need the precision.
        self.precision_fs = match root.get("precision") {
            None => Some(Options::default().precision_fs),
            Some(value) => self.positive_time(value, "precision", Code::ZeroPrecision),
        };
        let stop_time_fs = self.req_time(root, "", "stop_time");
        self.on_grid(stop_time_fs, "stop_time", Code::StopTimeOffGrid);
        let max_initial_solves = match root.get("max_initial_solves") {
            None => Some(Options::default().max_initial_solves),
            Some(value) => self.solve_limit(value, "max_initial_solves"),
        };
        let crossing_time_bound_fs = match root.get("crossing_time_bound") {
            None => Some(DEFAULT_CROSSING_TIME_BOUND_FS),
            Some(value) => {
                self.positive_time(value, "crossing_time_bound", Code::ZeroCrossingBound)
            }
        };
        let (declared_domains, supply_domains) = root
            .get("supply_domains")
            .map(|value| self.supply_domains(value, "supply_domains"))
            .unwrap_or_default();
        let (declared_profiles, profiles) = root
            .get("profiles")
            .map(|value| self.profiles(value, "profiles"))
            .unwrap_or_default();
        let bindings = root
            .get("bindings")
            .map(|value| self.bindings(value, "bindings", &declared_domains, &declared_profiles))
            .unwrap_or_default();
        self.unknown_fields(
            root,
            "",
            &[
                "timescale",
                "precision",
                "stop_time",
                "max_initial_solves",
                "crossing_time_bound",
                "supply_domains",
                "profiles",
                "bindings",
            ],
        );
        Some(Manifest {
            timescale_fs: unit?.femtoseconds(),
            precision_fs: self.precision_fs?,
            stop_time_fs: stop_time_fs?,
            max_initial_solves: max_initial_solves?,
            crossing_time_bound_fs: crossing_time_bound_fs?,
            supply_domains,
            profiles,
            bindings,
        })
    }
}

impl Manifest {
    /// Parse and validate a TOML manifest.
    pub fn from_toml(text: &str, limits: Limits) -> Result<Self, Report> {
        parse(text, Format::Toml, limits)
    }

    /// Parse and validate a JSON manifest.
    pub fn from_json(text: &str, limits: Limits) -> Result<Self, Report> {
        parse(text, Format::Json, limits)
    }

    /// The coordinator options the manifest declares. The power-on values are
    /// not among them: their order is the binder's, so
    /// [`Boundary::power_on_inputs`](crate::boundary::Boundary::power_on_inputs)
    /// gives them.
    pub fn options(&self) -> Options {
        Options {
            precision_fs: self.precision_fs,
            max_initial_solves: self.max_initial_solves,
        }
    }
}

fn parse(text: &str, format: Format, limits: Limits) -> Result<Manifest, Report> {
    let mut builder = Builder::new();
    let manifest = match read(text, format) {
        Ok(value) => builder.manifest(&value),
        Err(diagnostic) => {
            builder.push(diagnostic.code, &diagnostic.path, diagnostic.message);
            None
        }
    };
    builder.finish(manifest, limits)
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL_CODES: [Code; 29] = [
        Code::SyntaxError,
        Code::InvalidType,
        Code::MissingField,
        Code::UnknownField,
        Code::InvalidValue,
        Code::NegativeTime,
        Code::NegativeResistance,
        Code::TimeNotRepresentable,
        Code::InvalidParameter,
        Code::ThresholdsUnordered,
        Code::UnknownSupplyDomain,
        Code::UnknownProfile,
        Code::DuplicateName,
        Code::DuplicateL2eDriver,
        Code::WidthMismatch,
        Code::ZeroPrecision,
        Code::ZeroSolveLimit,
        Code::ZeroCrossingBound,
        Code::StopTimeOffGrid,
        Code::DurationOffGrid,
        Code::PowerOnWithoutInput,
        Code::UnknownPort,
        Code::PortDirection,
        Code::BitOutOfRange,
        Code::BitsRequired,
        Code::UnknownNode,
        Code::DuplicateBit,
        Code::UnboundInput,
        Code::UnrecordableName,
    ];

    fn unit(text: &str) -> Unit {
        parse_timescale(text).unwrap()
    }

    #[test]
    fn codes_serialize_to_their_stable_strings() {
        for code in ALL_CODES {
            assert_eq!(serde_json::to_value(code).unwrap(), code.as_str());
            assert_eq!(code.to_string(), code.as_str());
        }
    }

    #[test]
    fn timescales_map_to_femtoseconds() {
        for (text, femtoseconds) in [
            ("1fs", 1),
            ("fs", 1),
            ("10fs", 10),
            ("100fs", 100),
            ("1ps", 1_000),
            ("ps", 1_000),
            ("10ps", 10_000),
            ("100ps", 100_000),
            ("1ns", 1_000_000),
            ("10ns", 10_000_000),
            ("100ns", 100_000_000),
            ("1us", 1_000_000_000),
            ("10us", 10_000_000_000),
            ("100us", 100_000_000_000),
            ("1ms", 1_000_000_000_000),
            ("1s", 1_000_000_000_000_000),
        ] {
            assert_eq!(unit(text).femtoseconds(), femtoseconds, "{text}");
        }
        for text in [
            "", "1", "100", "1.5ps", "1000ps", "1ks", "1PS", "ps ps", "1s s",
        ] {
            assert!(parse_timescale(text).is_none(), "{text}");
        }
    }

    #[test]
    fn decimal_times_scale_exactly() {
        assert_eq!(scale_decimal("12.5", unit("1ps")), Some(12_500));
        assert_eq!(scale_decimal("0.29", unit("100fs")), Some(29));
        assert_eq!(scale_decimal("0.0005", unit("1ps")), None);
        assert_eq!(scale_decimal("12.5", unit("1fs")), None);
        assert_eq!(scale_decimal("1000", unit("1ps")), Some(1_000_000));
        assert_eq!(scale_decimal("-0", unit("1ps")), Some(0));
        assert_eq!(scale_decimal("1e300", unit("1fs")), None);
        assert_eq!(scale_decimal("1.5e-7", unit("1s")), Some(150_000_000));
        assert_eq!(
            scale_decimal("18446744073709551615", unit("1fs")),
            Some(u64::MAX)
        );
        assert_eq!(scale_decimal("18446744073709551616", unit("1fs")), None);
    }

    #[test]
    fn decimal_times_keep_every_digit() {
        // Neither literal survives a round trip through `f64`.
        assert_eq!(
            scale_decimal("9007199254740993.0", unit("1fs")),
            Some(9_007_199_254_740_993)
        );
        assert_eq!(scale_decimal("1.00000000000000001", unit("1fs")), None);
        assert_eq!(
            scale_decimal("1.00000000000000001", unit("100s")),
            Some(100_000_000_000_000_001)
        );
        assert_eq!(
            scale_decimal("18446.744073709551615", unit("1s")),
            Some(u64::MAX)
        );
        assert_eq!(scale_decimal("18446.744073709551616", unit("1s")), None);
        assert_eq!(
            scale_decimal("184.46744073709551615", unit("100s")),
            Some(u64::MAX)
        );
    }

    #[test]
    fn decimal_times_take_an_exponent() {
        assert_eq!(scale_decimal("1e3", unit("1ps")), Some(1_000_000));
        assert_eq!(scale_decimal("1E3", unit("1ps")), Some(1_000_000));
        assert_eq!(scale_decimal("1e+3", unit("1ps")), Some(1_000_000));
        assert_eq!(scale_decimal("2.5e-1", unit("1ps")), Some(250));
        assert_eq!(scale_decimal("2.5e-4", unit("1ps")), None);
        assert_eq!(scale_decimal("0.5", unit("10fs")), Some(5));
        assert_eq!(scale_decimal("0.05", unit("10fs")), None);
        assert_eq!(scale_decimal("0.05", unit("100fs")), Some(5));
        assert_eq!(scale_decimal("1e-400", unit("1s")), None);
        assert_eq!(scale_decimal("0e-400", unit("1fs")), Some(0));
        assert_eq!(
            scale_decimal("0.000e999999999999999999999", unit("1s")),
            Some(0)
        );
        assert_eq!(scale_decimal("1e999999999999999999999", unit("1fs")), None);
        assert_eq!(scale_decimal("1e-999999999999999999999", unit("1s")), None);
        // Zeros at either end of the digits carry no precision.
        let padded = format!("{}1{}", "0".repeat(60), "0".repeat(60));
        assert_eq!(
            scale_decimal(&format!("{padded}e-60"), unit("1fs")),
            Some(1)
        );
        assert_eq!(
            scale_decimal(&format!("1.{}", "0".repeat(60)), unit("1fs")),
            Some(1)
        );
        assert_eq!(
            scale_decimal(&format!("0.{}1e61", "0".repeat(60)), unit("1fs")),
            Some(1)
        );
        // Forty significant digits can neither be whole nor fit.
        assert_eq!(scale_decimal(&"1".repeat(40), unit("1fs")), None);
        assert_eq!(
            scale_decimal(&format!("{}e-40", "1".repeat(40)), unit("100s")),
            None
        );
        for text in ["", "e3", "1e", "1e+", "1e3.5", ".5", "1.5.2", "1x", "+1"] {
            assert_eq!(scale_decimal(text, unit("1ps")), None, "{text:?}");
        }
    }

    #[test]
    fn only_a_nonzero_literal_is_negative() {
        for text in ["-1", "-0.001", "-1e-400", "-10", "-0.10E5"] {
            assert!(is_negative(text), "{text}");
        }
        for text in [
            "0",
            "-0",
            "-0.0",
            "-0e9",
            "-0.000E-9",
            "-0e1",
            "1",
            "1e-5",
            "5e-1",
        ] {
            assert!(!is_negative(text), "{text}");
        }
    }

    #[test]
    fn a_literal_keeps_its_text_and_rounds_once() {
        let literal = Literal::new("9007199254740993.0").unwrap();
        assert_eq!(literal.text, "9007199254740993.0");
        assert_eq!(literal.value, 9_007_199_254_740_992.0);
        assert_eq!(Literal::new("-0").unwrap().value, 0.0);
        assert_eq!(Literal::new("1e-400").unwrap().value, 0.0);
        assert!(Literal::new("1e400").is_none());
        assert!(Literal::new("-1e400").is_none());
        assert!(Literal::new(&"9".repeat(400)).is_none());
    }

    fn number(text: &str) -> Node {
        Node::Number(Literal::new(text).unwrap())
    }

    fn table<const N: usize>(fields: [(&str, Node); N]) -> Node {
        Node::Table(
            fields
                .into_iter()
                .map(|(key, value)| (key.to_string(), value))
                .collect(),
        )
    }

    #[test]
    fn both_forms_read_into_one_tree() {
        let toml = r#"
            a = 1_000
            b = +2.5e-3
            c = 0x1F
            d = [-0, 0o17, 0b101]
            e = { f = "g", h = true }
        "#;
        let json = r#"{"a":1000,"b":2.5e-3,"c":31,"d":[-0,15,5],"e":{"f":"g","h":true}}"#;
        let tree = table([
            ("a", number("1000")),
            ("b", number("2.5e-3")),
            ("c", number("31")),
            (
                "d",
                Node::Array(vec![number("-0"), number("15"), number("5")]),
            ),
            (
                "e",
                table([
                    ("f", Node::String("g".to_string())),
                    ("h", Node::Bool(true)),
                ]),
            ),
        ]);
        assert_eq!(read_toml(toml), Ok(tree.clone()));
        assert_eq!(read_json(json), Ok(tree));
    }

    #[test]
    fn strings_and_keys_are_decoded_alike_in_both_forms() {
        let toml = r#""k\u00E9y" = "a\"b\\c\n\U0001F600""#;
        let json = r#" { "k\u00e9y" : "a\"b\\c\n\ud83d\ude00" } "#;
        let tree = table([("k\u{e9}y", Node::String("a\"b\\c\n\u{1F600}".to_string()))]);
        assert_eq!(read_toml(toml), Ok(tree.clone()));
        assert_eq!(read_json(json), Ok(tree));
        assert!(read_json(r#"["\ud800"]"#).is_err());
    }

    #[test]
    fn values_only_one_form_has_are_told_apart() {
        assert_eq!(
            read_toml("a = nan\nb = -inf\nc = +inf\nd = 1979-05-27\ne = 07:32:00"),
            Ok(table([
                ("a", Node::NotFinite),
                ("b", Node::NotFinite),
                ("c", Node::NotFinite),
                ("d", Node::Datetime),
                ("e", Node::Datetime),
            ]))
        );
        assert_eq!(read_json(r#"{"a":null}"#), Ok(table([("a", Node::Null)])));
    }

    #[test]
    fn a_number_beyond_a_float_is_unreadable_in_both_forms() {
        let (offset, message) = read_toml("a = 1\nb = 1e400\n").unwrap_err();
        assert_eq!(offset, Some(10));
        assert_eq!(message, "number out of range");
        let (offset, _) = read_toml(&format!("a = {}", "9".repeat(400))).unwrap_err();
        assert_eq!(offset, Some(4));
        let (offset, _) = read_toml(&format!("a = 0x{}", "f".repeat(33))).unwrap_err();
        assert_eq!(offset, Some(4));
        assert_eq!(
            read_toml(&format!("a = 0x{}", "f".repeat(32))),
            Ok(table([("a", number(&u128::MAX.to_string()))]))
        );
        assert!(read_json(r#"{"b":1e400}"#).is_err());
        assert!(read_json(&format!("[{}]", "9".repeat(400))).is_err());
    }

    #[test]
    fn json_nesting_is_bounded_before_the_tree_is_built() {
        let deep = format!("{}{}", "[".repeat(100_000), "]".repeat(100_000));
        let (_, message) = read_json(&deep).unwrap_err();
        assert!(message.contains("recursion limit"), "{message}");
        let shallow = format!("{}{}", "[".repeat(100), "]".repeat(100));
        assert!(read_json(&shallow).is_ok());
    }

    #[test]
    fn bit_slices_parse() {
        let slice = parse_bits("7:0").unwrap();
        assert_eq!(((slice.msb, slice.lsb), slice.width()), ((7, 0), 8));
        let slice = parse_bits("3").unwrap();
        assert_eq!(((slice.msb, slice.lsb), slice.width()), ((3, 3), 1));
        let slice = parse_bits("0:7").unwrap();
        assert_eq!(((slice.msb, slice.lsb), slice.width()), ((0, 7), 8));
        let slice = parse_bits("4294967295:0").unwrap();
        assert_eq!(slice.width(), 1 << 32);
        let slice = parse_bits("5:5").unwrap();
        assert_eq!(slice.width(), 1);
        for text in ["", "0:7:8", "-1:0", "a:b", "+3", "1:", " 3", "4294967296"] {
            assert!(parse_bits(text).is_none(), "{text:?}");
        }
    }

    fn driver() -> L2eProfile {
        L2eProfile {
            levels: Levels::Volts,
            v_low: 0.0,
            v_high: 1.2,
            r_out_low: 50.0,
            r_out_high: 40.0,
            r_off: 1.0e9,
            c_load: 1.0e-12,
            t_rise_fs: 0,
            t_fall_fs: 0,
            x_policy: XPolicy::MidRail,
            rail_current: false,
        }
    }

    /// Whether the manifest rules accept the profile: the per-field checks and
    /// the constructor gate together report nothing.
    fn driver_accepted(profile: &L2eProfile) -> bool {
        let mut builder = Builder::new();
        let numbers = DriverNumbers {
            v_low: Some(Threshold::Fixed(profile.v_low)),
            v_high: Some(Threshold::Fixed(profile.v_high)),
            r_out_low: Some(profile.r_out_low),
            r_out_high: Some(profile.r_out_high),
            r_off: Some(profile.r_off),
            c_load: Some(profile.c_load),
        };
        builder.check_driver(&numbers, "p");
        if let Err(error @ l2e::Error::InvalidParameter(name)) =
            L2eDriver::new(profile.parameters())
        {
            builder.gate("p", name, error);
        }
        builder.diags.is_empty()
    }

    type Setter = Box<dyn Fn(&mut L2eProfile)>;

    #[test]
    fn driver_rules_agree_with_the_constructor() {
        let values = [
            -1.0,
            -0.0,
            0.0,
            5e-324,
            1e-12,
            1.0,
            1e8,
            1e9_f64.next_down(),
            1e9,
            1e9_f64.next_up(),
            1e300,
            f64::MAX,
        ];
        for value in values {
            let sets: Vec<Setter> = vec![
                Box::new(move |p| p.r_out_low = value),
                Box::new(move |p| p.r_out_high = value),
                Box::new(move |p| p.r_off = value),
                Box::new(move |p| p.c_load = value),
                Box::new(move |p| p.v_high = value),
            ];
            for set in sets {
                let mut profile = driver();
                set(&mut profile);
                assert_eq!(
                    driver_accepted(&profile),
                    L2eDriver::new(profile.parameters()).is_ok(),
                    "{value}"
                );
            }
        }
    }

    fn receiver() -> E2lProfile {
        E2lProfile {
            v_il: Threshold::Fixed(0.3),
            v_ih: Threshold::Fixed(0.7),
            t_glitch_fs: 0,
            t_x_grace_fs: None,
            delay_fs: 0,
        }
    }

    fn receiver_accepted(profile: &E2lProfile) -> bool {
        let mut builder = Builder::new();
        builder.check_receiver(Some(profile.v_il), Some(profile.v_ih), "p");
        if let Err(error @ e2l::Error::InvalidParameter(name)) =
            E2lReceiver::new(profile.parameters())
        {
            builder.gate("p", name, error);
        }
        builder.diags.is_empty()
    }

    #[test]
    fn receiver_rules_agree_with_the_constructor() {
        let thresholds = [
            Threshold::Fixed(f64::MIN),
            Threshold::Fixed(0.3),
            Threshold::Fixed(0.7),
            Threshold::SupplyRelative(-0.1),
            Threshold::SupplyRelative(0.0),
            Threshold::SupplyRelative(0.3),
            Threshold::SupplyRelative(0.7),
            Threshold::SupplyRelative(1.0),
            Threshold::SupplyRelative(1.0000000000000002),
        ];
        for v_il in thresholds {
            for v_ih in thresholds {
                let profile = E2lProfile {
                    v_il,
                    v_ih,
                    ..receiver()
                };
                assert_eq!(
                    receiver_accepted(&profile),
                    E2lReceiver::new(profile.parameters()).is_ok(),
                    "{v_il:?} {v_ih:?}"
                );
            }
        }
    }

    #[test]
    fn diagnostic_path_keys_escape_delimiters_and_empty_strings() {
        assert_eq!(child("", ""), r#"[""]"#);
        assert_eq!(child("", "bindings[0]"), r#"["bindings[0]"]"#);
        assert_eq!(child("profiles", "a\"\\\n"), r#"profiles["a\"\\\n"]"#);
    }

    #[test]
    fn diagnostics_sort_by_code_then_path_then_message() {
        let mut diagnostics = [
            Diagnostic {
                code: Code::InvalidParameter,
                path: "b".to_string(),
                message: "m".to_string(),
            },
            Diagnostic {
                code: Code::InvalidParameter,
                path: "a".to_string(),
                message: "m".to_string(),
            },
            Diagnostic {
                code: Code::DuplicateName,
                path: "z".to_string(),
                message: "m".to_string(),
            },
        ];
        diagnostics.sort();
        let paths: Vec<&str> = diagnostics.iter().map(|d| d.path.as_str()).collect();
        assert_eq!(paths, ["z", "a", "b"]);
    }
}
