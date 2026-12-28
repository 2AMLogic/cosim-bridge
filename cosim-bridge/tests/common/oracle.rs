//! Running an external oracle: the black-box program a differential
//! comparison replays a fixture through. `ngspice.rs`, `iverilog.rs`,
//! `relaxation_oscillator.rs` and `trace.rs` include it by path.
//!
//! Every run is bounded by a timeout and writes its output to files in a
//! directory of its own under the test target directory, never to a pipe
//! that nothing drains. Each batch stage goes through [`run_stage`]. The
//! directory is removed once its output is read and kept when the oracle
//! fails. A missing executable is told apart from one that is there and
//! cannot be launched: the first is a skip of an ordinary run, the second
//! fails it.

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
