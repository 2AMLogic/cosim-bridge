//! Reading the binary rawfile a batch `ngspice` run writes, and placing a
//! threshold crossing on the trajectory it holds. `ngspice.rs` and
//! `ngspice_bidir.rs` include it by path; the run itself goes through
//! `common/oracle.rs`.
//!
//! The deck's control block forces the binary format (`set filetype=binary`):
//! a text header of `key: value` lines ending in a `Variables:` list, a
//! `Binary:` marker, and the points as little-endian `f64`, one row per time
//! point with the time in the first column. The reader takes the time column
//! and one node voltage by name, and refuses a rawfile that is not a
//! transient plot of real values with exactly as many bytes as its header
//! counts.

/// A rawfile time point this close to a tick in seconds is on the tick: far
/// above the rounding of a tick's time in seconds and far below the oracle's
/// smallest steps after a breakpoint.
pub const TICK_MATCH_S: f64 = 1.0e-19;

/// What a comparison reads from the oracle's rawfile: its time points in
/// seconds and one node voltage at each.
#[derive(Debug)]
pub struct Raw {
    pub times_s: Vec<f64>,
    pub volts: Vec<f64>,
}

impl Raw {
    pub fn len(&self) -> usize {
        self.times_s.len()
    }

    /// The node voltage at `tick_fs`, which exactly one point must hold.
    pub fn at_tick(&self, tick_fs: u64) -> Result<f64, String> {
        let at = tick_fs as f64 / 1.0e15;
        let mut at_tick = (0..self.len()).filter(|&i| (self.times_s[i] - at).abs() <= TICK_MATCH_S);
        let first = match at_tick.next() {
            Some(i) => self.volts[i],
            None => return Err(format!("the oracle placed no time point at {tick_fs} fs")),
        };
        match at_tick.next() {
            None => Ok(first),
            Some(_) => Err(format!("the oracle placed two time points at {tick_fs} fs")),
        }
    }
}

/// Parse the binary rawfile `bytes`, taking the time column and the voltage
/// of `node`, as `nc` for `v(nc)`.
pub fn read_raw(bytes: &[u8], node: &str) -> Result<Raw, String> {
    let marker = b"\nBinary:\n";
    let malformed = |what: &str| format!("the rawfile is unusable: {what}");
    let header_end = bytes
        .windows(marker.len())
        .position(|window| window == marker)
        .ok_or_else(|| malformed("it has no binary section"))?;
    let header = std::str::from_utf8(&bytes[..header_end])
        .map_err(|error| malformed(&format!("its header is not UTF-8 ({error})")))?;
    let field = |key: &str| {
        header
            .lines()
            .find_map(|line| line.strip_prefix(key))
            .map(str::trim)
    };
    let plot = field("Plotname:").ok_or_else(|| malformed("it names no plot"))?;
    if plot != "Transient Analysis" {
        return Err(malformed(&format!("it holds a {plot} plot")));
    }
    match field("Flags:") {
        Some("real") => {}
        _ => return Err(malformed("its values are not real")),
    }
    let variables: usize = field("No. Variables:")
        .ok_or_else(|| malformed("it names no variable count"))?
        .parse()
        .map_err(|_| malformed("its variable count is not a number"))?;
    let points: usize = field("No. Points:")
        .ok_or_else(|| malformed("it names no point count"))?
        .parse()
        .map_err(|_| malformed("its point count is not a number"))?;
    let names: Vec<&str> = header
        .split_once("Variables:\n")
        .ok_or_else(|| malformed("it lists no variables"))?
        .1
        .lines()
        .map(|line| line.split_whitespace().nth(1))
        .collect::<Option<_>>()
        .ok_or_else(|| malformed("a variable line has no name"))?;
    if names.len() != variables {
        return Err(malformed(&format!(
            "it lists {} variables for a count of {variables}",
            names.len()
        )));
    }
    let time = names
        .iter()
        .position(|name| *name == "time")
        .ok_or_else(|| malformed("it has no time"))?;
    let wanted = format!("v({node})");
    let column = names
        .iter()
        .position(|name| name.eq_ignore_ascii_case(&wanted))
        .ok_or_else(|| malformed(&format!("it has no {wanted}")))?;
    let data = &bytes[header_end + marker.len()..];
    let expected = 8 * variables * points;
    if data.len() != expected {
        return Err(malformed(&format!(
            "it holds {} bytes of values, not {expected}",
            data.len()
        )));
    }
    let value = |point: usize, column: usize| {
        let at = 8 * (point * variables + column);
        let mut bytes = [0u8; 8];
        bytes.copy_from_slice(&data[at..at + 8]);
        f64::from_le_bytes(bytes)
    };
    let mut raw = Raw {
        times_s: (0..points).map(|point| value(point, time)).collect(),
        volts: (0..points).map(|point| value(point, column)).collect(),
    };
    if raw.times_s.is_empty() || !raw.times_s[0].is_finite() {
        return Err(malformed("it holds no time point"));
    }
    if raw.times_s.iter().any(|t| !t.is_finite()) || raw.volts.iter().any(|v| !v.is_finite()) {
        return Err(malformed("a value is not finite"));
    }
    if raw.times_s.windows(2).any(|pair| pair[0] >= pair[1]) {
        return Err(malformed("its time points do not increase"));
    }
    raw.times_s.shrink_to_fit();
    raw.volts.shrink_to_fit();
    Ok(raw)
}

/// A crossing of an oracle trajectory: its time in femtoseconds and whether
/// it rises.
#[derive(Clone, Copy, Debug)]
pub struct Crossing {
    pub time_fs: f64,
    pub rising: bool,
}

/// The time in seconds at which the line from `before` to `after`, each a time
/// and a voltage, takes `threshold_v`.
pub fn interpolate(before: (f64, f64), after: (f64, f64), threshold_v: f64) -> f64 {
    let fraction = (threshold_v - before.1) / (after.1 - before.1);
    before.0 + fraction * (after.0 - before.0)
}

/// Whether the step from `before_v` to `after_v` trips a comparator armed to
/// fall to, or else rise to, `threshold_v`.
pub fn trips(falling: bool, before_v: f64, after_v: f64, threshold_v: f64) -> bool {
    if falling {
        before_v > threshold_v && after_v <= threshold_v
    } else {
        before_v < threshold_v && after_v >= threshold_v
    }
}
