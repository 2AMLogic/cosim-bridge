//! Running an external oracle: the black-box program a differential
//! comparison replays a fixture through. `ngspice.rs`, `iverilog.rs`,
//! `relaxation_oscillator.rs`, `trace.rs` and `ngspice_engine.rs` include it
//! by path.
//!
//! Every run is bounded by a timeout and writes its output to files in a
//! directory of its own under the test target directory, never to a pipe
//! that nothing drains. Each batch stage goes through [`run_stage`]. The
//! directory is removed once its output is read and kept when the oracle
//! fails. A missing executable is told apart from one that is there and
//! cannot be launched: the first is a skip of an ordinary run, the second
//! fails it.
//!
//! The guards that require `ngspice` share one policy, [`required_ngspice`],
//! on top of the probe: whether a missing or wrong release skips or fails
//! is decided there, once. The guards that require Icarus Verilog share
//! [`required_iverilog`] in the same way.

use std::fs::{self, File};
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

/// Why a bounded command gave no exit status.
#[derive(Debug)]
pub enum LaunchError {
    Spawn(std::io::Error),
    Timeout(Duration),
}

/// Run `command` to its end, killing it after `timeout`. Its output must not
/// go to a pipe, which nothing here drains.
pub fn run_bounded(command: &mut Command, timeout: Duration) -> Result<ExitStatus, LaunchError> {
    let mut child = command.spawn().map_err(LaunchError::Spawn)?;
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(status) = child.try_wait().unwrap() {
            return Ok(status);
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            return Err(LaunchError::Timeout(timeout));
        }
        thread::sleep(Duration::from_millis(10));
    }
}

/// A new directory under the test target directory, beneath `oracle`, that
/// no other invocation, in this process or another, is using.
pub fn unique_dir(oracle: &str, name: &str) -> PathBuf {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let root = Path::new(env!("CARGO_TARGET_TMPDIR")).join(oracle);
    fs::create_dir_all(&root).unwrap();
    loop {
        let serial = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = root.join(format!("{name}-{}-{serial}", std::process::id()));
        match fs::create_dir(&dir) {
            Ok(()) => return dir,
            // Left behind by an earlier process that had this one's id.
            Err(error) if error.kind() == ErrorKind::AlreadyExists => {}
            Err(error) => panic!("cannot create {}: {error}", dir.display()),
        }
    }
}

/// Run one stage of an oracle's batch, `program` with `args`, in `dir`, a
/// directory of its own: the stage reads nothing and writes its output to
/// `log` in that directory. Returns the log once the stage has exited with
/// status zero. Every other outcome is an error that names the stage and
/// the directory, whose files are kept.
pub fn run_stage(
    dir: &Path,
    program: &str,
    args: &[&str],
    log: &str,
    timeout: Duration,
) -> Result<String, String> {
    let stage = std::iter::once(program)
        .chain(args.iter().copied())
        .collect::<Vec<_>>()
        .join(" ");
    let path = dir.join(log);
    let output = File::create(&path).unwrap();
    let status = run_bounded(
        Command::new(program)
            .args(args)
            .current_dir(dir)
            .stdin(Stdio::null())
            .stdout(Stdio::from(output.try_clone().unwrap()))
            .stderr(Stdio::from(output)),
        timeout,
    )
    .map_err(|error| match error {
        LaunchError::Spawn(error) => format!(
            "{stage} could not start: {error}; its files are in {}",
            dir.display()
        ),
        LaunchError::Timeout(timeout) => format!(
            "{stage} did not finish within {timeout:?}; its files are in {}",
            dir.display()
        ),
    })?;
    let log = fs::read_to_string(&path).unwrap_or_default();
    if !status.success() {
        return Err(format!(
            "{stage} exited with {status}; its files are in {}:\n{log}",
            dir.display()
        ));
    }
    Ok(log)
}

/// What `program` printed for `args`, or none when no such executable
/// exists. Every other way of failing to run it is an error.
pub fn probe(program: &str, args: &[&str], timeout: Duration) -> Result<Option<String>, String> {
    let dir = unique_dir("probe", program);
    let log = File::create(dir.join("probe.log")).unwrap();
    let outcome = run_bounded(
        Command::new(program)
            .args(args)
            .stdin(Stdio::null())
            .stdout(Stdio::from(log))
            .stderr(Stdio::null()),
        timeout,
    );
    let banner = fs::read(dir.join("probe.log")).unwrap();
    fs::remove_dir_all(&dir).unwrap();
    // A script whose interpreter is missing also reports "not found".
    let on_path = || {
        std::env::var_os("PATH").is_some_and(|path| {
            std::env::split_paths(&path).any(|entry| entry.join(program).is_file())
        })
    };
    match outcome {
        Ok(status) if status.success() => Ok(Some(String::from_utf8_lossy(&banner).into_owned())),
        Ok(status) => Err(format!("{program} exited with {status} when probed")),
        Err(LaunchError::Spawn(error)) if error.kind() == ErrorKind::NotFound && !on_path() => {
            Ok(None)
        }
        Err(LaunchError::Spawn(error)) => Err(format!("{program} could not start: {error}")),
        Err(LaunchError::Timeout(timeout)) => Err(format!(
            "{program} did not answer its probe within {timeout:?}"
        )),
    }
}

/// The environment variable under which a comparison that requires `ngspice`
/// fails rather than skips without a usable one, as CI sets it.
pub const REQUIRE_NGSPICE: &str = "COSIM_BRIDGE_REQUIRE_NGSPICE";

/// The line of a version banner that names the release.
fn release_line(banner: &str) -> &str {
    banner
        .lines()
        .find(|line| line.contains("ngspice-"))
        .unwrap_or("ngspice of an unknown version")
}

/// Probe `ngspice --version`, bounded by `timeout`, and decide whether a
/// comparison guarded by it may run: its banner when it may, `None` when it
/// skips. `pinned` is the release the banner must name, as `ngspice-47`, or
/// `None` for whatever release is on the path. A guard of any release prints
/// the line that names the version; a pinned one prints the whole banner,
/// since the release matters there. Without a usable `ngspice` an ordinary
/// run skips with a message; under [`REQUIRE_NGSPICE`] set to a non-empty
/// value it fails instead, naming `cannot_run`, so a missing oracle cannot
/// pass silently. An `ngspice` that is there but cannot be launched, fails
/// its probe or does not answer it in time fails either way.
pub fn required_ngspice(
    pinned: Option<&str>,
    timeout: Duration,
    cannot_run: &str,
) -> Option<String> {
    let probed =
        probe("ngspice", &["--version"], timeout).unwrap_or_else(|error| panic!("{error}"));
    let skip = match (probed.as_deref(), pinned) {
        (None, _) => "ngspice is not installed".to_owned(),
        (Some(banner), None) => {
            eprintln!("oracle: {}", release_line(banner));
            return probed;
        }
        (Some(banner), Some(pin)) if banner.contains(pin) => {
            eprintln!("ngspice version: {}", banner.trim());
            return probed;
        }
        (Some(banner), Some(pin)) => format!(
            "the ngspice on the path is not {pin}, the pinned oracle, but {}",
            release_line(banner).trim_start_matches(['*', ' '])
        ),
    };
    if std::env::var_os(REQUIRE_NGSPICE).is_some_and(|value| !value.is_empty()) {
        panic!("{skip}: {REQUIRE_NGSPICE} is set, so {cannot_run}");
    }
    eprintln!("skipped: {skip}");
    None
}

/// The environment variable under which a test that requires Icarus Verilog
/// fails rather than skips without it, as CI sets it.
pub const REQUIRE_IVERILOG: &str = "COSIM_BRIDGE_REQUIRE_IVERILOG";

/// Probe `iverilog -V` and then `vvp -V`, each bounded by `timeout`, and
/// decide whether a test guarded by them may run: the compiler's banner when
/// it may, `None` when it skips. Without both an ordinary run skips with a
/// message; under [`REQUIRE_IVERILOG`] set to a non-empty value it fails
/// instead, adding `cannot_run`, when given, to the diagnosis. Either one
/// that is there but cannot be launched, fails its probe or does not answer
/// it in time fails either way.
#[allow(dead_code, reason = "the ngspice-only targets include this module too")]
pub fn required_iverilog(timeout: Duration, cannot_run: Option<&str>) -> Option<String> {
    let probed =
        |program: &str| probe(program, &["-V"], timeout).unwrap_or_else(|error| panic!("{error}"));
    let (compiler, runtime) = (probed("iverilog"), probed("vvp"));
    if compiler.is_some() && runtime.is_some() {
        return compiler;
    }
    let message = "iverilog and vvp are not both installed";
    if std::env::var_os(REQUIRE_IVERILOG).is_some_and(|value| !value.is_empty()) {
        let consequence = cannot_run.map_or_else(String::new, |what| format!(", so {what}"));
        panic!("{message}: {REQUIRE_IVERILOG} is set{consequence}");
    }
    eprintln!("skipped: {message}");
    None
}
