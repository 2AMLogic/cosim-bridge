//! Native command-line entry point for manifest validation and co-simulation.
mod report;

use cosim_bridge::boundary::{Boundary, Port};
use cosim_bridge::iverilog::{IcarusDigital, Options as IcarusOptions};
use cosim_bridge::manifest::{Limits, Manifest};
use cosim_bridge::ngspice::{NgspiceEngine, Options as NgspiceOptions};
use cosim_bridge::scheduler::{Coordinator, StopReason};
use cosim_bridge::trace::{write_bundle, BundleOptions, RecordingAnalog, RecordingDigital};
use report::{Error, SCHEMA};
use serde::Deserialize;
use serde_json::{json, Value};
use std::ffi::{OsStr, OsString};
use std::fs;
use std::io::{self, Write};
use std::num::NonZeroU64;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

const USAGE: &str = "\
Usage: cosim-bridge check MANIFEST.{toml,json}
       cosim-bridge run MANIFEST.{toml,json} --inventory FILE.json --top MODULE
           --verilog SOURCE [--verilog SOURCE ...] --spice DECK --out DIR [--max-step-fs N]";

struct Run {
    inventory: PathBuf,
    top: String,
    sources: Vec<PathBuf>,
    spice: PathBuf,
    out: PathBuf,
    max_step_fs: Option<NonZeroU64>,
}

impl Run {
    fn parse(mut args: impl Iterator<Item = OsString>) -> Result<Self, Error> {
        let mut inventory = None;
        let mut top = None;
        let mut spice = None;
        let mut out = None;
        let mut max_step_fs = None;
        let mut sources = Vec::new();
        while let Some(flag) = args.next() {
            let flag = flag
                .to_str()
                .ok_or_else(|| Error::usage("invalid option"))?;
            let value = args
                .next()
                .filter(|arg| !arg.is_empty() && !arg.as_encoded_bytes().starts_with(b"--"))
                .ok_or_else(|| Error::usage(format!("expected a value for {flag}")))?;
            match flag {
                "--inventory" if inventory.is_none() => inventory = Some(PathBuf::from(value)),
                "--top" if top.is_none() => {
                    top = Some(
                        value
                            .into_string()
                            .map_err(|_| Error::usage("--top needs a module name in UTF-8"))?,
                    );
                }
                "--verilog" => sources.push(PathBuf::from(value)),
                "--spice" if spice.is_none() => spice = Some(PathBuf::from(value)),
                "--out" if out.is_none() => out = Some(PathBuf::from(value)),
                "--max-step-fs" if max_step_fs.is_none() => {
                    max_step_fs =
                        Some(value.to_str().and_then(|s| s.parse().ok()).ok_or_else(|| {
                            Error::usage("--max-step-fs needs a positive integer in femtoseconds")
                        })?);
                }
                _ => return Err(Error::usage(format!("unknown or repeated option {flag}"))),
            }
        }
        if sources.is_empty() {
            return Err(Error::usage("missing --verilog"));
        }
        Ok(Self {
            inventory: inventory.ok_or_else(|| Error::usage("missing --inventory"))?,
            top: top.ok_or_else(|| Error::usage("missing --top"))?,
            spice: spice.ok_or_else(|| Error::usage("missing --spice"))?,
            out: out.ok_or_else(|| Error::usage("missing --out"))?,
            sources,
            max_step_fs,
        })
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Inventory {
    ports: Vec<Port>,
    nodes: Vec<String>,
}

fn file_error(path: &Path, error: io::Error) -> Error {
    Error::Input(format!("{}: {error}", path.display()))
}

fn manifest(path: &Path) -> Result<(Manifest, String), Error> {
    let parse = match path.extension().and_then(OsStr::to_str) {
        Some("toml") => Manifest::from_toml,
        Some("json") => Manifest::from_json,
        _ => {
            return Err(Error::usage(
                "the manifest needs a .toml or .json extension",
            ))
        }
    };
    let bytes = fs::read(path).map_err(|e| file_error(path, e))?;
    let text = String::from_utf8(bytes)
        .map_err(|_| Error::diagnostic("syntax_error", "the manifest must be UTF-8"))?;
    Ok((parse(&text, Limits::default())?, text))
}

fn run(args: Run, manifest: Manifest, text: &str) -> Result<Value, Error> {
    let inventory = fs::read(&args.inventory).map_err(|e| file_error(&args.inventory, e))?;
    let Inventory { ports, nodes } = serde_json::from_slice(&inventory)
        .map_err(|e| Error::diagnostic("invalid_inventory", e))?;
    let deck = fs::read_to_string(&args.spice).map_err(|e| file_error(&args.spice, e))?;
    // Icarus opens the sources itself. Check readability here so an absent
    // source has the same I/O status as an absent deck or manifest.
    let mut sources = args.sources;
    for path in &mut sources {
        if !fs::metadata(&*path)
            .map_err(|e| file_error(path, e))?
            .is_file()
        {
            return Err(Error::Input(format!(
                "{} is not a regular Verilog source file",
                path.display()
            )));
        }
        fs::File::open(&*path).map_err(|e| file_error(path, e))?;
        // An absolute filename cannot be interpreted as a compiler option.
        *path = std::path::absolute(&*path).map_err(|e| file_error(path, e))?;
    }
    let boundary = Boundary::bind(&manifest, &ports, &nodes, Limits::default())?;
    let inputs = boundary.power_on_inputs().to_vec();
    let digital = IcarusDigital::compile(
        &sources,
        &args.top,
        &ports,
        boundary.outputs(),
        boundary.inputs(),
        IcarusOptions {
            poll_fs: manifest.precision_fs,
            ..IcarusOptions::default()
        },
    )?;
    let mut digital =
        RecordingDigital::new(digital, &boundary.output_names(), &boundary.input_names())?;
    // With a bound output the adapter generates drivers and expands the deck's
    // includes itself, from the deck's directory. A receiver-only manifest
    // generates none: ngspice gets the deck as it is and resolves its includes
    // without that directory.
    let analog = NgspiceEngine::from_manifest_in(
        "ngspice",
        &deck,
        args.spice.parent().unwrap_or(Path::new("")),
        &manifest,
        boundary,
        &nodes,
        NgspiceOptions {
            max_step_fs: args.max_step_fs.unwrap_or(manifest.precision_fs).get(),
            stop_fs: manifest.stop_time_fs,
            timeout: Duration::from_secs(60),
        },
    )?;
    let mut analog = RecordingAnalog::new(analog)?;
    let run = Coordinator::new(manifest.options())
        .with_power_on(&inputs)
        .run_to(&mut digital, &mut analog, manifest.stop_time_fs);

    // Recover the adapters' typed causes before handling the coordinator's
    // string diagnosis. Both children are reaped before publishing.
    let (mut digital, digital_trace) = digital.finish()?;
    let (mut analog, analog_trace) = analog.finish()?;
    if let Some(error) = digital.take_failure() {
        return Err(error.into());
    }
    if let Some(error) = analog.take_failure() {
        return Err(error.into());
    }
    let run = run?;
    drop(digital);
    let replays = analog.statistics().replays;
    let status = analog
        .shutdown(Duration::from_secs(5))
        .map_err(|e| Error::diagnostic("ngspice_shutdown", e))?;
    if !status.success() {
        return Err(Error::diagnostic("ngspice_shutdown", status));
    }
    let bundle = write_bundle(
        &args.out,
        &digital_trace,
        &analog_trace,
        Ok(run),
        text.as_bytes(),
        BundleOptions::default(),
    )?;
    Ok(json!({
        "schema": SCHEMA, "status": "ok", "command": "run",
        "commits": run.commits, "crossings": run.crossings, "initial_solves": run.initial_solves,
        "replays": replays,
        "step_count": bundle.step_count, "breakpoint_count": bundle.breakpoint_count,
        "change_count": bundle.change_count, "final_fs": run.final_fs,
        "stop_reason": match run.stop_reason {
            StopReason::StopTick => "stop_tick", StopReason::DesignFinished => "design_finished",
        }
    }))
}

fn execute(mut args: impl Iterator<Item = OsString>) -> Result<Value, Error> {
    let command = args.next().ok_or_else(|| Error::usage("missing command"))?;
    let path = PathBuf::from(
        args.next()
            .ok_or_else(|| Error::usage("missing manifest"))?,
    );
    match command.to_str() {
        Some("check") if args.next().is_none() => {
            manifest(&path)?;
            Ok(json!({"schema": SCHEMA, "status": "ok", "command": "check"}))
        }
        Some("run") => {
            let args = Run::parse(args)?;
            let (manifest, text) = manifest(&path)?;
            run(args, manifest, &text)
        }
        _ => Err(Error::usage(
            "expected check MANIFEST or run MANIFEST with its options",
        )),
    }
}

fn main() -> ExitCode {
    let mut args = std::env::args_os().skip(1).peekable();
    if args.len() == 1
        && args
            .peek()
            .is_some_and(|arg| arg == "--help" || arg == "-h")
    {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let (exit, document) = match execute(args) {
        Ok(document) => (ExitCode::SUCCESS, document),
        Err(Error::Input(message)) => {
            eprintln!("{}", report::bounded(message));
            return ExitCode::from(2);
        }
        Err(Error::Rejected { document, detail }) => {
            if let Some(detail) = detail {
                eprintln!("{detail}");
            }
            (ExitCode::FAILURE, document)
        }
    };
    if let Err(error) = writeln!(io::stdout().lock(), "{document}") {
        eprintln!("cannot write report: {error}");
        return ExitCode::from(2);
    }
    exit
}
