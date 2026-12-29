//! Stable machine reports. Child transcripts can contain process IDs,
//! temporary paths or solver timings, so they belong on stderr.
use cosim_bridge::{iverilog, manifest, ngspice, scheduler, trace};
use serde_json::{json, Value};
use std::fmt::Display;
use std::io;

pub const SCHEMA: &str = "cosim-bridge/cli/1";
const MAX_TEXT_BYTES: usize = 1024;

/// Limit UTF-8 bytes before JSON escaping, including the truncation marker.
pub fn bounded(mut text: String) -> String {
    if text.len() > MAX_TEXT_BYTES {
        text.truncate(text.floor_char_boundary(MAX_TEXT_BYTES - '…'.len_utf8()));
        text.push('…');
    }
    text
}

pub enum Error {
    Input(String),
    Rejected {
        document: Value,
        detail: Option<String>,
    },
}

fn rejected(total: usize, diagnostics: Vec<Value>) -> Value {
    json!({
        "schema": SCHEMA, "status": "error",
        "max_diagnostics": manifest::DEFAULT_MAX_DIAGNOSTICS, "total": total,
        "truncated": total > diagnostics.len(), "diagnostics": diagnostics,
    })
}

impl Error {
    pub fn usage(message: impl Display) -> Self {
        Self::Input(format!("{message}\n{}", super::USAGE))
    }

    pub fn diagnostic(code: &str, message: impl Display) -> Self {
        Self::one(code, message, None)
    }

    fn one(code: &str, message: impl Display, detail: Option<String>) -> Self {
        let diagnostic = json!({"code": code, "path": "", "message": bounded(message.to_string())});
        Self::Rejected {
            document: rejected(1, vec![diagnostic]),
            detail,
        }
    }

    fn simulator(code: &str, message: impl Display, detail: impl Display) -> Self {
        // The end of a compiler log or a chatty design's output normally
        // carries the actual error. Keep it even when the transcript is cut.
        let mut tail = detail.to_string();
        if tail.len() > MAX_TEXT_BYTES {
            let start = tail.ceil_char_boundary(tail.len() - MAX_TEXT_BYTES + '…'.len_utf8());
            tail.replace_range(..start, "…");
        }
        Self::one(code, message, Some(tail))
    }
}

impl From<manifest::Report> for Error {
    fn from(report: manifest::Report) -> Self {
        let diagnostics = report
            .diagnostics
            .into_iter()
            .map(|mut d| {
                d.path = bounded(d.path);
                d.message = bounded(d.message);
                json!(d)
            })
            .collect();
        Self::Rejected {
            document: rejected(report.total, diagnostics),
            detail: None,
        }
    }
}

impl From<iverilog::Error> for Error {
    fn from(error: iverilog::Error) -> Self {
        use iverilog::{Error::*, Stage};
        match error {
            Compile { status: None, .. } => Self::simulator(
                "iverilog_compile_start",
                "could not start iverilog or the C compiler for its timing module",
                error,
            ),
            Compile { .. } => Self::simulator(
                "iverilog_compile",
                "could not compile the Verilog design or timing module",
                error,
            ),
            Unsupported(_) => Self::diagnostic("iverilog_unsupported", error),
            OffGrid { .. } => Self::diagnostic("iverilog_off_grid", error),
            Exited { .. } => {
                Self::simulator("vvp_exited", "vvp exited before the design settled", error)
            }
            Protocol { .. } => {
                Self::simulator("iverilog_protocol", "unexpected reply from vvp", error)
            }
            Timeout { .. } => {
                Self::simulator("iverilog_timeout", "Icarus Verilog timed out", error)
            }
            // Work-directory files. The message names a path with the process
            // ID in it, so it stays off stdout.
            Io {
                stage: Stage::Compile,
                ..
            } => Self::Input(bounded(format!("Icarus work directory: {error}"))),
            Io {
                stage: Stage::Start,
                error: io::ErrorKind::NotFound,
                ..
            } => Self::diagnostic("vvp_not_found", "could not start vvp: executable not found"),
            Io { .. } => Self::diagnostic("iverilog_io", error),
        }
    }
}

impl From<ngspice::Error> for Error {
    fn from(error: ngspice::Error) -> Self {
        use ngspice::Error::*;
        let code = match error {
            Spawn { .. } => "ngspice_spawn",
            InvalidParameter { .. } => "ngspice_invalid_parameter",
            UnsupportedDeckLine { .. } => "ngspice_unsupported_deck_line",
            IncludeFile { .. } => return Self::Input(error.to_string()),
            LibrarySection { .. } => "ngspice_library_section",
            IncludeCycle { .. } => "ngspice_include_cycle",
            UnsupportedBinding { .. } => "ngspice_unsupported_binding",
            ReservedIdentifier { .. } => "ngspice_reserved_identifier",
            IntervalTooShort { .. } => "ngspice_interval_too_short",
            BeyondStop { .. } => "ngspice_beyond_stop",
            TimingPrecision { .. } => "ngspice_timing_precision",
            InvalidRails { .. } => "ngspice_invalid_rails",
            InvalidThresholds { .. } => "ngspice_invalid_thresholds",
            UnsupportedCode { .. } => "ngspice_unsupported_code",
            UnknownLogic { .. } => "ngspice_unknown_logic",
            ReplayMismatch { .. } => "ngspice_replay_mismatch",
            Uninitialized | NotAtTick { .. } => "ngspice_state",
            UnknownNode { ref node, .. } => {
                return Self::simulator(
                    "ngspice_unknown_node",
                    format!("ngspice could not read node {node}"),
                    error,
                )
            }
            DriveRejected { .. } => {
                return Self::simulator(
                    "ngspice_drive_rejected",
                    "ngspice rejected a source change",
                    error,
                )
            }
            Protocol { .. } => {
                return Self::simulator("ngspice_protocol", "unexpected reply from ngspice", error)
            }
            Timeout { .. } => {
                return Self::simulator("ngspice_timeout", "ngspice timed out", error)
            }
            Exited { .. } => {
                return Self::simulator(
                    "ngspice_exited",
                    "ngspice exited during an exchange",
                    error,
                )
            }
            Convergence { .. } => {
                return Self::simulator("ngspice_convergence", "ngspice could not converge", error)
            }
            Simulator { .. } => {
                return Self::simulator(
                    "ngspice_simulator",
                    "ngspice could not complete the analysis",
                    error,
                )
            }
        };
        Self::diagnostic(code, error)
    }
}

impl From<scheduler::Error> for Error {
    fn from(error: scheduler::Error) -> Self {
        let code = match error {
            scheduler::Error::FinishTickMismatch { .. } => "finish_tick_mismatch",
            scheduler::Error::InitialisationLimit { .. } => "initialisation_limit",
            _ => "scheduler_failure",
        };
        Self::diagnostic(code, error)
    }
}

impl From<trace::Error> for Error {
    fn from(error: trace::Error) -> Self {
        match error {
            trace::Error::Io(_) => Self::Input(error.to_string()),
            trace::Error::Scheduler(scheduler) => scheduler.into(),
            _ => Self::diagnostic("trace_failure", error),
        }
    }
}
