//! Declarative partition-boundary manifest: what crosses between the digital
//! and the analog side of a cosimulation, and with which connect-module
//! parameters. This module parses and validates the document; binding it to
//! engines is a separate concern.
//!
//! A manifest is one document written in TOML or JSON. Both forms describe the
//! same value tree, so [`Manifest::from_toml`] and [`Manifest::from_json`]
//! accept equivalent documents and return equal manifests. The document has
//! five fields:
//!
//! - `timescale`: the unit of every time in the document, written as a
//!   Verilog-style magnitude and unit, such as `1ps` or `10ns`. The magnitude
//!   is 1, 10 or 100 (1 when omitted) and the unit one of `fs`, `ps`, `ns`,
//!   `us`, `ms`, `s`.
//! - `stop_time`: the simulation stop time, in timescale units.
//! - `supply_domains`: an array of `{ name, nominal_voltage, vdd_net,
//!   vss_net }` tables.
//! - `profiles`: a table of connect-module profiles, each with a `kind` of
//!   `l2e`, `e2l` or `bidir`. An `l2e` profile holds the fields of
//!   [`l2e::Parameters`] (`v_low`, `v_high`, `r_out_low`, `r_out_high`,
//!   `r_off`, `c_load`, `t_rise`, `t_fall`, and `x_policy`, which defaults to
//!   `mid_rail`). An `e2l` profile holds the fields of [`e2l::Parameters`]:
//!   `v_il` and `v_ih`, each a number (a fixed voltage) or a `{ fixed = .. }`
//!   or `{ supply_relative = .. }` table, plus `t_glitch` and the optional
//!   `t_x_grace`. A `bidir` profile adds a `mode` of `open_drain` or
//!   `tri_state` and nests a `driver` and a `receiver` table.
//! - `bindings`: an array of `{ digital_port, bits, direction, profile,
//!   analog_node` or `analog_nodes, supply_domain }` tables. `direction` is
//!   `l2e`, `e2l` or `bidir` and must agree with the profile's kind.
//!
//! # Times
//!
//! The connect modules take integer femtoseconds, so every time is the number
//! written in the document times one timescale unit. A time must be a whole
//! number of femtoseconds; nothing is rounded. `12.5` under `1ps` is 12 500 fs,
//! while `0.0005` under `1ps` is rejected with
//! [`Code::TimeNotRepresentable`]. The conversion is exact decimal
//! arithmetic, not floating-point multiplication.
//!
//! # Electrical rules
//!
//! - Every profile's parameters must lie in the ranges the connect-module
//!   constructors enforce: the same limits, checked per field so that one pass
//!   reports every bad field, with the constructors run again as a final gate.
//!   An accepted manifest's profiles therefore all construct. A negative
//!   resistance or time has its own code; any other out-of-range value is
//!   [`Code::InvalidParameter`].
//! - `v_il` must be below `v_ih`. Two fixed or two supply-relative thresholds
//!   are compared as written. A mixed pair depends on the supply, so it is
//!   resolved for each binding against its supply domain at the nominal
//!   voltage with `v_ss` taken as 0 V, using the receiver's own resolution.
//!   Equality is rejected.
//! - A binding's bit-slice width must equal the number of analog nodes bound
//!   to it. A binding without `bits` is one bit wide; `bits = "7:0"` is eight.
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
//! `truncated` flag, and serializes to a fixed JSON document.

use crate::connect::bidir::{self, Bidir, Mode};
use crate::connect::e2l::{self, E2lReceiver, Sample, Threshold};
use crate::connect::l2e::{self, L2eDriver, XPolicy};
use serde::ser::{SerializeStruct, Serializer};
use serde::Serialize;
use serde_json::{Map, Number, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// The default cap on the diagnostics a [`Report`] carries.
pub const DEFAULT_MAX_DIAGNOSTICS: usize = 100;

/// The schema identifier every diagnostic report carries.
pub const REPORT_SCHEMA: &str = "cosim-bridge/manifest-diagnostics/1";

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
];
const RECEIVER_FIELDS: &[&str] = &["v_il", "v_ih", "t_glitch", "t_x_grace"];
const BIDIR_FIELDS: &[&str] = &["kind", "mode", "driver", "receiver"];
const BINDING_FIELDS: &[&str] = &[
    "digital_port",
    "bits",
    "direction",
    "profile",
    "analog_node",
    "analog_nodes",
    "supply_domain",
];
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
    /// `v_il` is not below `v_ih`.
    ThresholdsUnordered,
    /// A binding names a supply domain that is not declared.
    UnknownSupplyDomain,
    /// A binding names a profile that is not declared.
    UnknownProfile,
    /// A supply domain name is declared more than once.
    DuplicateName,
    /// Two `l2e` bindings drive one analog node.
    DuplicateL2eDriver,
    /// A binding's bit-slice width differs from its analog node count.
    WidthMismatch,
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
    /// The location of the offending value, such as `bindings[2].profile`;
    /// empty for the document itself.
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
    /// The simulation stop time in femtoseconds.
    pub stop_time_fs: u64,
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
    /// Low supply in volts.
    pub v_low: f64,
    /// High supply in volts.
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
}

impl L2eProfile {
    /// The driver parameters this profile describes.
    pub fn parameters(&self) -> l2e::Parameters {
        l2e::Parameters {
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
}

impl E2lProfile {
    /// The receiver parameters this profile describes.
    pub fn parameters(&self) -> e2l::Parameters {
        e2l::Parameters {
            v_il: self.v_il,
            v_ih: self.v_ih,
            t_glitch: self.t_glitch_fs,
            t_x_grace: self.t_x_grace_fs,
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
    /// The name of the supply domain.
    pub supply_domain: String,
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

/// The exact decimal text of a number: integers exactly, and a float by its
/// shortest round-tripping decimal, which is what the document spelled.
fn decimal_text(number: &Number) -> String {
    if let Some(integer) = number.as_i64() {
        return integer.to_string();
    }
    if let Some(integer) = number.as_u64() {
        return integer.to_string();
    }
    number
        .as_f64()
        .map(|float| float.to_string())
        .unwrap_or_default()
}

/// `text` timescale units as a whole number of femtoseconds, or `None` when
/// the product is not a whole number or does not fit.
fn scale_decimal(text: &str, unit: Unit) -> Option<u64> {
    let text = text.strip_prefix('-').unwrap_or(text);
    let (whole, fraction) = text.split_once('.').unwrap_or((text, ""));
    if whole.is_empty()
        || !whole
            .bytes()
            .chain(fraction.bytes())
            .all(|b| b.is_ascii_digit())
    {
        return None;
    }
    let digits: u128 = format!("{whole}{fraction}").parse().ok()?;
    if digits == 0 {
        return Some(0);
    }
    let digits = digits.checked_mul(u128::from(unit.magnitude))?;
    let exponent = i64::from(unit.exponent) - fraction.len() as i64;
    let value = if exponent >= 0 {
        let power = 10u128.checked_pow(u32::try_from(exponent).ok()?)?;
        digits.checked_mul(power)?
    } else {
        let divisor = 10u128.checked_pow(u32::try_from(-exponent).ok()?)?;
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

fn read(text: &str, format: Format) -> Result<Value, Diagnostic> {
    match format {
        Format::Toml => toml::from_str(text).map_err(|error: toml::de::Error| {
            let at = error
                .span()
                .map(|span| {
                    let (line, column) = position(text, span.start);
                    format!(" at line {line}, column {column}")
                })
                .unwrap_or_default();
            syntax_error(format!("invalid TOML{at}: {}", error.message()))
        }),
        Format::Json => serde_json::from_str(text)
            .map_err(|error| syntax_error(format!("invalid JSON: {error}"))),
    }
}

struct Builder {
    format: Format,
    unit: Option<Unit>,
    diags: Vec<Diagnostic>,
}

/// A parsed binding with the paths its diagnostics refer to.
struct Placed {
    binding: Binding,
    path: String,
    nodes_path: String,
    listed: bool,
}

impl Builder {
    fn new(format: Format) -> Self {
        Self {
            format,
            unit: None,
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

    fn finish(mut self, manifest: Option<Manifest>, limits: Limits) -> Result<Manifest, Report> {
        self.diags.sort();
        self.diags.dedup();
        let total = self.diags.len();
        let truncated = total > limits.max_diagnostics;
        self.diags.truncate(limits.max_diagnostics);
        match (manifest, total) {
            (Some(manifest), 0) => Ok(manifest),
            _ => Err(Report {
                max_diagnostics: limits.max_diagnostics,
                total,
                truncated,
                diagnostics: self.diags,
            }),
        }
    }

    fn unexpected(&mut self, value: &Value, path: &str, expected: &str) {
        let found = match value {
            Value::Null if self.format == Format::Toml => {
                "`nan` or `inf`, which are not finite numbers".to_string()
            }
            Value::Null => "`null`".to_string(),
            Value::Bool(_) => "a boolean".to_string(),
            Value::Number(_) => "a number".to_string(),
            Value::String(_) => "a string".to_string(),
            Value::Array(_) => "an array".to_string(),
            Value::Object(_) => "a table".to_string(),
        };
        self.push(
            Code::InvalidType,
            path,
            format!("expected {expected}, found {found}"),
        );
    }

    fn table<'a>(&mut self, value: &'a Value, path: &str) -> Option<&'a Map<String, Value>> {
        match value {
            Value::Object(table) => Some(table),
            _ => {
                self.unexpected(value, path, "a table");
                None
            }
        }
    }

    fn array<'a>(&mut self, value: &'a Value, path: &str) -> Option<&'a Vec<Value>> {
        match value {
            Value::Array(items) => Some(items),
            _ => {
                self.unexpected(value, path, "an array");
                None
            }
        }
    }

    fn required<'a>(
        &mut self,
        table: &'a Map<String, Value>,
        path: &str,
        key: &str,
    ) -> Option<&'a Value> {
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

    fn unknown_fields(&mut self, table: &Map<String, Value>, path: &str, known: &[&str]) {
        for key in table.keys().filter(|key| !known.contains(&key.as_str())) {
            self.push(
                Code::UnknownField,
                &child(path, key),
                format!("unknown field `{key}`"),
            );
        }
    }

    fn number(&mut self, value: &Value, path: &str) -> Option<f64> {
        match value {
            Value::Number(number) => number.as_f64(),
            _ => {
                self.unexpected(value, path, "a finite number");
                None
            }
        }
    }

    fn req_number(&mut self, table: &Map<String, Value>, path: &str, key: &str) -> Option<f64> {
        self.required(table, path, key)
            .and_then(|value| self.number(value, &child(path, key)))
    }

    fn string(&mut self, value: &Value, path: &str) -> Option<String> {
        let Value::String(text) = value else {
            self.unexpected(value, path, "a string");
            return None;
        };
        if text.is_empty() {
            self.push(Code::InvalidValue, path, "must not be empty");
            return None;
        }
        Some(text.clone())
    }

    fn req_string(&mut self, table: &Map<String, Value>, path: &str, key: &str) -> Option<String> {
        self.required(table, path, key)
            .and_then(|value| self.string(value, &child(path, key)))
    }

    fn strings(&mut self, value: &Value, path: &str) -> Option<Vec<String>> {
        let items = self.array(value, path)?;
        items
            .iter()
            .enumerate()
            .map(|(index, item)| self.string(item, &index_path(path, index)))
            .collect()
    }

    fn enumerated<T: Copy>(
        &mut self,
        value: &Value,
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

    fn time(&mut self, value: &Value, path: &str) -> Option<u64> {
        let Value::Number(number) = value else {
            self.unexpected(value, path, "a time");
            return None;
        };
        let text = decimal_text(number);
        if number.as_f64().is_some_and(|float| float < 0.0) {
            self.push(
                Code::NegativeTime,
                path,
                format!("`{text}` is negative; a time must not be"),
            );
            return None;
        }
        let unit = self.unit?;
        match scale_decimal(&text, unit) {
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

    fn req_time(&mut self, table: &Map<String, Value>, path: &str, key: &str) -> Option<u64> {
        self.required(table, path, key)
            .and_then(|value| self.time(value, &child(path, key)))
    }

    fn timescale(&mut self, value: &Value, path: &str) -> Option<Unit> {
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

    fn threshold(&mut self, value: &Value, path: &str) -> Option<Threshold> {
        match value {
            Value::Number(_) => Some(Threshold::Fixed(self.number(value, path)?)),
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

    fn check_driver(&mut self, profile: &L2eProfile, path: &str) {
        if profile.v_high <= profile.v_low {
            self.push(
                Code::InvalidParameter,
                &child(path, "v_high"),
                format!(
                    "`v_high` ({} V) must be above `v_low` ({} V)",
                    profile.v_high, profile.v_low
                ),
            );
        }
        for (key, resistance) in [
            ("r_out_low", profile.r_out_low),
            ("r_out_high", profile.r_out_high),
        ] {
            if resistance < 0.0 {
                self.push(
                    Code::NegativeResistance,
                    &child(path, key),
                    format!("`{key}` must not be negative"),
                );
            } else if resistance <= 0.0 || !resistance.recip().is_finite() {
                self.push(
                    Code::InvalidParameter,
                    &child(path, key),
                    format!("`{key}` must be positive with a finite reciprocal"),
                );
            }
        }
        if profile.r_off < 0.0 {
            self.push(
                Code::NegativeResistance,
                &child(path, "r_off"),
                "`r_off` must not be negative",
            );
        } else if profile.r_off < R_OFF_MIN {
            self.push(
                Code::InvalidParameter,
                &child(path, "r_off"),
                format!("`r_off` must be at least {R_OFF_MIN} ohm"),
            );
        }
        if profile.c_load < 0.0 {
            self.push(
                Code::InvalidParameter,
                &child(path, "c_load"),
                "`c_load` must not be negative",
            );
        }
    }

    fn driver(&mut self, table: &Map<String, Value>, path: &str) -> Option<L2eProfile> {
        let v_low = self.req_number(table, path, "v_low")?;
        let v_high = self.req_number(table, path, "v_high")?;
        let r_out_low = self.req_number(table, path, "r_out_low")?;
        let r_out_high = self.req_number(table, path, "r_out_high")?;
        let r_off = self.req_number(table, path, "r_off")?;
        let c_load = self.req_number(table, path, "c_load")?;
        let t_rise_fs = self.req_time(table, path, "t_rise").unwrap_or(0);
        let t_fall_fs = self.req_time(table, path, "t_fall").unwrap_or(0);
        let x_policy = match table.get("x_policy") {
            None => XPolicy::MidRail,
            Some(value) => {
                self.enumerated(value, &child(path, "x_policy"), "x_policy", &POLICIES)?
            }
        };
        let profile = L2eProfile {
            v_low,
            v_high,
            r_out_low,
            r_out_high,
            r_off,
            c_load,
            t_rise_fs,
            t_fall_fs,
            x_policy,
        };
        self.check_driver(&profile, path);
        if let Err(error @ l2e::Error::InvalidParameter(name)) =
            L2eDriver::new(profile.parameters())
        {
            self.gate(path, name, error);
        }
        Some(profile)
    }

    fn check_receiver(&mut self, profile: &E2lProfile, path: &str) {
        for (key, threshold) in [("v_il", profile.v_il), ("v_ih", profile.v_ih)] {
            if let Threshold::SupplyRelative(alpha) = threshold {
                if !(0.0..=1.0).contains(&alpha) {
                    self.push(
                        Code::InvalidParameter,
                        &child(path, key),
                        format!("`{key}` supply fraction {alpha} must lie in [0, 1]"),
                    );
                }
            }
        }
        let unordered = match (profile.v_il, profile.v_ih) {
            (Threshold::Fixed(low), Threshold::Fixed(high)) if low >= high => {
                Some(format!("`v_il` ({low} V) must be below `v_ih` ({high} V)"))
            }
            (Threshold::SupplyRelative(low), Threshold::SupplyRelative(high)) if low >= high => {
                Some(format!(
                    "`v_il` ({low} of the supply span) must be below `v_ih` ({high} of the supply span)"
                ))
            }
            _ => None,
        };
        if let Some(message) = unordered {
            self.push(Code::ThresholdsUnordered, &child(path, "v_ih"), message);
        }
    }

    fn receiver(&mut self, table: &Map<String, Value>, path: &str) -> Option<E2lProfile> {
        let v_il = self
            .required(table, path, "v_il")
            .and_then(|value| self.threshold(value, &child(path, "v_il")))?;
        let v_ih = self
            .required(table, path, "v_ih")
            .and_then(|value| self.threshold(value, &child(path, "v_ih")))?;
        let t_glitch_fs = self.req_time(table, path, "t_glitch").unwrap_or(0);
        let t_x_grace_fs = table
            .get("t_x_grace")
            .map(|value| self.time(value, &child(path, "t_x_grace")).unwrap_or(0));
        let profile = E2lProfile {
            v_il,
            v_ih,
            t_glitch_fs,
            t_x_grace_fs,
        };
        self.check_receiver(&profile, path);
        if let Err(error @ e2l::Error::InvalidParameter(name)) =
            E2lReceiver::new(profile.parameters())
        {
            self.gate(path, name, error);
        }
        Some(profile)
    }

    fn bidir(&mut self, table: &Map<String, Value>, path: &str) -> Option<BidirProfile> {
        let mode = self
            .required(table, path, "mode")
            .and_then(|value| self.enumerated(value, &child(path, "mode"), "mode", &MODES))?;
        let driver_path = child(path, "driver");
        let driver_table = self
            .required(table, path, "driver")
            .and_then(|value| self.table(value, &driver_path))?;
        let driver = self.driver(driver_table, &driver_path)?;
        self.unknown_fields(driver_table, &driver_path, DRIVER_FIELDS);
        let receiver_path = child(path, "receiver");
        let receiver_table = self
            .required(table, path, "receiver")
            .and_then(|value| self.table(value, &receiver_path))?;
        let receiver = self.receiver(receiver_table, &receiver_path)?;
        self.unknown_fields(receiver_table, &receiver_path, RECEIVER_FIELDS);
        let profile = BidirProfile {
            mode,
            driver,
            receiver,
        };
        if let Err(error) = Bidir::new(
            mode,
            profile.driver.parameters(),
            profile.receiver.parameters(),
        ) {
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
        Some(profile)
    }

    fn profile(&mut self, value: &Value, path: &str) -> Option<Profile> {
        let table = self.table(value, path)?;
        let kind = self
            .required(table, path, "kind")
            .and_then(|value| self.enumerated(value, &child(path, "kind"), "kind", &DIRECTIONS))?;
        let (profile, known): (Profile, Vec<&str>) = match kind {
            Direction::L2e => (
                Profile::L2e(self.driver(table, path)?),
                fields_with("kind", DRIVER_FIELDS),
            ),
            Direction::E2l => (
                Profile::E2l(self.receiver(table, path)?),
                fields_with("kind", RECEIVER_FIELDS),
            ),
            Direction::Bidir => (
                Profile::Bidir(self.bidir(table, path)?),
                BIDIR_FIELDS.to_vec(),
            ),
        };
        self.unknown_fields(table, path, &known);
        Some(profile)
    }

    fn profiles(&mut self, value: &Value, path: &str) -> BTreeMap<String, Profile> {
        let Some(table) = self.table(value, path) else {
            return BTreeMap::new();
        };
        table
            .iter()
            .filter_map(|(name, value)| {
                Some((name.clone(), self.profile(value, &child(path, name))?))
            })
            .collect()
    }

    fn supply_domains(&mut self, value: &Value, path: &str) -> Vec<SupplyDomain> {
        let Some(items) = self.array(value, path) else {
            return Vec::new();
        };
        let mut seen = BTreeSet::new();
        items
            .iter()
            .enumerate()
            .filter_map(|(index, item)| {
                let item_path = index_path(path, index);
                let domain = self.domain(item, &item_path)?;
                if !seen.insert(domain.name.clone()) {
                    self.push(
                        Code::DuplicateName,
                        &child(&item_path, "name"),
                        format!("supply domain `{}` is declared more than once", domain.name),
                    );
                }
                Some(domain)
            })
            .collect()
    }

    fn domain(&mut self, value: &Value, path: &str) -> Option<SupplyDomain> {
        let table = self.table(value, path)?;
        let name = self.req_string(table, path, "name")?;
        let nominal_voltage = self.req_number(table, path, "nominal_voltage")?;
        let vdd_net = self.req_string(table, path, "vdd_net")?;
        let vss_net = self.req_string(table, path, "vss_net")?;
        self.unknown_fields(table, path, DOMAIN_FIELDS);
        if nominal_voltage <= 0.0 {
            self.push(
                Code::InvalidParameter,
                &child(path, "nominal_voltage"),
                format!(
                    "`nominal_voltage` ({nominal_voltage} V) must be above 0 V: it is the domain's nominal `v_dd` with `v_ss` taken as 0 V"
                ),
            );
        }
        Some(SupplyDomain {
            name,
            nominal_voltage,
            vdd_net,
            vss_net,
        })
    }

    fn bindings(
        &mut self,
        value: &Value,
        path: &str,
        domains: &[SupplyDomain],
        raw_profiles: Option<&Map<String, Value>>,
        profiles: &BTreeMap<String, Profile>,
    ) -> Vec<Binding> {
        let Some(items) = self.array(value, path) else {
            return Vec::new();
        };
        let mut bindings = Vec::new();
        for (index, item) in items.iter().enumerate() {
            let item_path = index_path(path, index);
            if let Some(placed) = self.binding(item, &item_path, domains, raw_profiles, profiles) {
                bindings.push(placed);
            }
        }
        self.check_drivers(&bindings);
        bindings
            .into_iter()
            .map(|Placed { binding, .. }| binding)
            .collect()
    }

    fn binding(
        &mut self,
        value: &Value,
        path: &str,
        domains: &[SupplyDomain],
        raw_profiles: Option<&Map<String, Value>>,
        profiles: &BTreeMap<String, Profile>,
    ) -> Option<Placed> {
        let table = self.table(value, path)?;
        let digital_port = self.req_string(table, path, "digital_port")?;
        let bits_field = table.get("bits");
        let bits = bits_field.and_then(|value| self.bits(value, &child(path, "bits")));
        let direction = self.required(table, path, "direction").and_then(|value| {
            self.enumerated(value, &child(path, "direction"), "direction", &DIRECTIONS)
        })?;
        let profile = self.req_string(table, path, "profile")?;
        let supply_domain = self.req_string(table, path, "supply_domain")?;
        let (analog_nodes, listed, nodes_path) =
            match (table.get("analog_node"), table.get("analog_nodes")) {
                (Some(single), None) => (
                    self.string(single, &child(path, "analog_node"))
                        .into_iter()
                        .collect(),
                    false,
                    child(path, "analog_node"),
                ),
                (None, Some(list)) => (
                    self.strings(list, &child(path, "analog_nodes"))?,
                    true,
                    child(path, "analog_nodes"),
                ),
                (Some(_), Some(_)) => {
                    self.push(
                        Code::InvalidValue,
                        path,
                        "`analog_node` and `analog_nodes` are mutually exclusive",
                    );
                    return None;
                }
                (None, None) => {
                    self.push(
                        Code::MissingField,
                        path,
                        "`analog_node` or `analog_nodes` is required",
                    );
                    return None;
                }
            };
        self.unknown_fields(table, path, BINDING_FIELDS);

        let width = bits.map_or(1, BitSlice::width);
        if (bits_field.is_none() || bits.is_some())
            && u64::try_from(analog_nodes.len()) != Ok(width)
        {
            let count = analog_nodes.len();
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

        let resolved = match profiles.get(&profile) {
            Some(resolved) => Some(resolved),
            None => {
                if !raw_profiles.is_some_and(|table| table.contains_key(&profile)) {
                    self.push(
                        Code::UnknownProfile,
                        &child(path, "profile"),
                        format!("no profile is named `{profile}`"),
                    );
                }
                None
            }
        };
        if let Some(resolved) = resolved {
            let kind = resolved.direction();
            if kind != direction {
                self.push(
                    Code::InvalidValue,
                    &child(path, "direction"),
                    format!(
                        "direction `{direction}` needs an `{direction}` profile, but `{profile}` is `{kind}`"
                    ),
                );
            }
        }

        let domain = domains.iter().find(|domain| domain.name == supply_domain);
        if domain.is_none() {
            self.push(
                Code::UnknownSupplyDomain,
                &child(path, "supply_domain"),
                format!("no supply domain is named `{supply_domain}`"),
            );
        }

        let receiver = match (direction, resolved) {
            (Direction::E2l, Some(Profile::E2l(profile))) => Some(profile),
            (Direction::Bidir, Some(Profile::Bidir(profile))) => Some(&profile.receiver),
            _ => None,
        };
        if let (Some(receiver), Some(domain)) = (receiver, domain) {
            if domain.nominal_voltage > 0.0 {
                let nominal = Sample {
                    v_in: 0.0,
                    v_dd: domain.nominal_voltage,
                    v_ss: 0.0,
                };
                let resolved =
                    E2lReceiver::new(receiver.parameters()).and_then(|r| r.thresholds(nominal));
                if resolved == Err(e2l::Error::InvalidThresholds) {
                    self.push(
                        Code::ThresholdsUnordered,
                        &child(path, "profile"),
                        format!(
                            "`v_il` is not below `v_ih` when resolved against supply domain `{}` at its nominal voltage {} V with `v_ss` taken as 0 V",
                            domain.name, domain.nominal_voltage
                        ),
                    );
                }
            }
        }

        Some(Placed {
            binding: Binding {
                digital_port,
                bits,
                direction,
                profile,
                analog_nodes,
                supply_domain,
            },
            path: path.to_string(),
            nodes_path,
            listed,
        })
    }

    fn bits(&mut self, value: &Value, path: &str) -> Option<BitSlice> {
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

    fn check_drivers(&mut self, bindings: &[Placed]) {
        let mut first: BTreeMap<&str, (&str, &str)> = BTreeMap::new();
        for placed in bindings {
            let Placed {
                binding,
                path,
                nodes_path,
                listed,
            } = placed;
            if binding.direction != Direction::L2e {
                continue;
            }
            for (index, node) in binding.analog_nodes.iter().enumerate() {
                let node_path = if *listed {
                    index_path(nodes_path, index)
                } else {
                    nodes_path.clone()
                };
                let port = binding.digital_port.as_str();
                match first.get(node.as_str()) {
                    None => {
                        first.insert(node.as_str(), (path.as_str(), port));
                    }
                    Some((first_path, first_port)) => self.push(
                        Code::DuplicateL2eDriver,
                        &node_path,
                        format!(
                            "analog node `{node}` is driven by the `l2e` binding `{first_path}` (`{first_port}`) and again by `{path}` (`{port}`)"
                        ),
                    ),
                }
            }
        }
    }

    fn manifest(&mut self, value: &Value) -> Option<Manifest> {
        let root = self.table(value, "")?;
        let unit = root
            .get("timescale")
            .and_then(|value| self.timescale(value, "timescale"));
        self.unit = unit;
        let stop_time_fs = self.req_time(root, "", "stop_time").unwrap_or(0);
        let supply_domains = root
            .get("supply_domains")
            .map(|value| self.supply_domains(value, "supply_domains"))
            .unwrap_or_default();
        let raw_profiles = root.get("profiles").and_then(Value::as_object);
        let profiles = root
            .get("profiles")
            .map(|value| self.profiles(value, "profiles"))
            .unwrap_or_default();
        let bindings = root
            .get("bindings")
            .map(|value| self.bindings(value, "bindings", &supply_domains, raw_profiles, &profiles))
            .unwrap_or_default();
        self.unknown_fields(
            root,
            "",
            &[
                "timescale",
                "stop_time",
                "supply_domains",
                "profiles",
                "bindings",
            ],
        );
        Some(Manifest {
            timescale_fs: unit?.femtoseconds(),
            stop_time_fs,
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
}

fn parse(text: &str, format: Format, limits: Limits) -> Result<Manifest, Report> {
    let mut builder = Builder::new(format);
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

    const ALL_CODES: [Code; 15] = [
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
        let text = 1e300_f64.to_string();
        assert_eq!(scale_decimal(&text, unit("1fs")), None);
        let text = 1.5e-7_f64.to_string();
        assert_eq!(scale_decimal(&text, unit("1s")), Some(150_000_000));
        assert_eq!(
            scale_decimal("18446744073709551615", unit("1fs")),
            Some(u64::MAX)
        );
        assert_eq!(scale_decimal("18446744073709551616", unit("1fs")), None);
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
            v_low: 0.0,
            v_high: 1.2,
            r_out_low: 50.0,
            r_out_high: 40.0,
            r_off: 1.0e9,
            c_load: 1.0e-12,
            t_rise_fs: 0,
            t_fall_fs: 0,
            x_policy: XPolicy::MidRail,
        }
    }

    /// Whether the manifest rules accept the profile: the per-field checks and
    /// the constructor gate together report nothing.
    fn driver_accepted(profile: &L2eProfile) -> bool {
        let mut builder = Builder::new(Format::Toml);
        builder.check_driver(profile, "p");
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
        }
    }

    fn receiver_accepted(profile: &E2lProfile) -> bool {
        let mut builder = Builder::new(Format::Toml);
        builder.check_receiver(profile, "p");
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
