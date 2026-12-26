use super::*;
use crate::scheduler::{Coordinator, Error as SchedulerError, RunSummary};
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};

/// Private directory shared by the staged files and their publication journal.
/// Exclusive creation serializes writers targeting the same bundle.
struct Stage {
    path: PathBuf,
    cleanup: bool,
}

impl Stage {
    fn new(dir: &Path) -> io::Result<Self> {
        // Publication and cleanup can run after the caller changes directory.
        let path = std::path::absolute(dir.join(".cosim-bridge-staging"))?;
        fs::create_dir_all(path.parent().expect("staging directory has a parent"))?;
        let builder = &mut fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        builder.create(&path)?;
        Ok(Self {
            path,
            cleanup: true,
        })
    }

    fn writer(&self, name: &str) -> io::Result<BufWriter<File>> {
        Ok(BufWriter::new(File::create(self.path.join(name))?))
    }

    fn publish(mut self, summary: &Summary) -> io::Result<()> {
        fs::write(self.path.join(SUMMARY_FILE), summary.to_json())?;
        let dir = self.path.parent().expect("staging directory has a parent");
        let mut renames = Vec::new();
        for name in [VCD_FILE, RAW_FILE, SUMMARY_FILE] {
            let staged = self.path.join(name);
            let target = dir.join(name);
            match fs::symlink_metadata(&target) {
                Ok(metadata) => {
                    if !metadata.is_file() || metadata.permissions().readonly() {
                        return Err(io::Error::new(
                            io::ErrorKind::PermissionDenied,
                            format!("cannot replace {}", target.display()),
                        ));
                    }
                    File::options().write(true).open(&target)?;
                    fs::set_permissions(&staged, metadata.permissions())?;
                    renames.push((target.clone(), self.path.join(format!("{name}.old"))));
                }
                Err(e) if e.kind() == io::ErrorKind::NotFound => {}
                Err(e) => return Err(e),
            }
            renames.push((staged, target));
        }
        for (index, (from, to)) in renames.iter().enumerate() {
            if let Err(error) = fs::rename(from, to) {
                for (old, new) in renames[..index].iter().rev() {
                    if let Err(restore) = fs::rename(new, old) {
                        self.cleanup = false;
                        return Err(io::Error::other(format!(
                            "publishing failed ({error}), recovery failed ({restore}), backups in {}",
                            self.path.display()
                        )));
                    }
                }
                return Err(error);
            }
        }
        Ok(())
    }
}

impl Drop for Stage {
    fn drop(&mut self) {
        if self.cleanup {
            let _ = fs::remove_dir_all(&self.path);
        }
    }
}

fn summary(
    digital: &DigitalTrace,
    analog: &AnalogTrace,
    final_fs: u64,
    stop_reason: StopReason,
    manifest_sha256: [u8; 32],
    options: BundleOptions,
) -> Result<Summary, Error> {
    let last_sample = analog.ticks.last().copied().unwrap_or(0);
    let last_fs = analog.now_fs().max(digital.last_fs()).max(last_sample);
    if last_fs > final_fs {
        return Err(Error::TracePastEnd { final_fs, last_fs });
    }
    Ok(Summary {
        manifest_sha256,
        final_fs,
        stop_reason,
        step_count: analog.step_count(),
        breakpoint_count: analog.breakpoint_count(),
        rollback_count: analog.rollback_count(),
        initial_solve_count: analog.initial_solve_count(),
        timescale: options.timescale,
        signal_count: digital.signal_count() as u64,
        change_count: digital.change_count() as u64,
        raw_encoding: options.raw_encoding,
        variable_count: analog.variable_count() as u64,
        point_count: analog.point_count() as u64,
    })
}

/// Write `trace.vcd`, `trace.raw` and `summary.json` into `dir`.
///
/// Pass the result of the last [`Coordinator::run_to`] call for these traces.
/// Its summary supplies the end tick and stop reason. A failed run or a
/// trace that extends past the end tick is rejected before touching `dir`.
/// Files are staged before replacing an existing bundle. A concurrent writer
/// to the same directory receives `AlreadyExists`. An interrupted process
/// may leave its private `.cosim-bridge-staging` directory for recovery.
pub fn write_bundle(
    dir: &Path,
    digital: &DigitalTrace,
    analog: &AnalogTrace,
    run: Result<RunSummary, SchedulerError>,
    manifest: &[u8],
    options: BundleOptions,
) -> Result<Summary, Error> {
    let run = run?;
    let summary = summary(
        digital,
        analog,
        run.final_fs,
        run.stop_reason,
        sha256(manifest),
        options,
    )?;
    let stage = Stage::new(dir)?;
    digital.write_vcd(stage.writer(VCD_FILE)?, options.timescale, summary.final_fs)?;
    analog.write_raw_at_scale(
        stage.writer(RAW_FILE)?,
        options.raw_encoding,
        options.timescale,
        summary.point_count as usize,
    )?;
    stage.publish(&summary)?;
    Ok(summary)
}

/// A recording session that writes settled intervals to disk as the
/// coordinator advances. Waveform memory covers one interval plus the last
/// analog sample, which a later same-tick solution can still replace. The
/// rawfile body is spooled until its point count is known. Each successful
/// [`Self::run_to`] flushes both staged streams. [`Self::finish`] publishes
/// the three files and returns the engines and sidecar metadata.
pub struct StreamingBundle<D, A> {
    coordinator: Coordinator,
    digital: RecordingDigital<D>,
    analog: RecordingAnalog<A>,
    stream: Stream,
    stage: Stage,
    digest: [u8; 32],
    failed: bool,
}

struct Stream {
    vcd: BufWriter<File>,
    raw_body: BufWriter<File>,
    options: BundleOptions,
    timestamp: u64,
    changes: u64,
    points: RawPoints,
}

impl Stream {
    fn committed(
        &mut self,
        digital: &mut DigitalTrace,
        analog: &mut AnalogTrace,
    ) -> io::Result<()> {
        digital.write_changes(&mut self.vcd, self.options.timescale, &mut self.timestamp)?;
        self.changes += digital.change_count() as u64;
        digital.changes.clear();
        digital.values.clear();

        // Keep only the last revision of the newest sample. A later
        // initialisation settle at this tick may report it again. A fresh
        // scheduler checkpoint will mark these shortened buffers before any
        // speculative advance.
        let end = analog.ticks.len().saturating_sub(1);
        self.points.write(
            &mut self.raw_body,
            analog,
            end,
            self.options.raw_encoding,
            self.options.timescale,
        )?;
        analog.ticks.drain(..end);
        analog.values.drain(..end * analog.variables.len());
        Ok(())
    }
}

impl<D: DigitalEngine + DigitalProbe, A: AnalogEngine + AnalogProbe> StreamingBundle<D, A> {
    /// Start streaming from a coordinator and its two recording engines.
    pub fn new(
        dir: &Path,
        coordinator: Coordinator,
        digital: RecordingDigital<D>,
        analog: RecordingAnalog<A>,
        manifest: &[u8],
        options: BundleOptions,
    ) -> Result<Self, Error> {
        let stage = Stage::new(dir)?;
        let mut vcd = stage.writer(VCD_FILE)?;
        digital.trace.write_header(&mut vcd, options.timescale)?;
        let raw_body = stage.writer("points")?;
        Ok(Self {
            coordinator,
            digital,
            analog,
            stream: Stream {
                vcd,
                raw_body,
                options,
                timestamp: 0,
                changes: 0,
                points: RawPoints::default(),
            },
            stage,
            digest: sha256(manifest),
            failed: false,
        })
    }

    fn check_active(&self) -> Result<(), Error> {
        if self.failed {
            return Err(io::Error::other("streaming bundle aborted by a previous error").into());
        }
        Ok(())
    }

    /// Advance the simulation and flush committed output. After an error,
    /// drop the session to discard the staged files.
    pub fn run_to(&mut self, stop_fs: u64) -> Result<RunSummary, Error> {
        self.check_active()?;
        self.failed = true;
        let stream = &mut self.stream;
        let result = self.coordinator.run_to_observed(
            &mut self.digital,
            &mut self.analog,
            stop_fs,
            |digital, analog| -> Result<(), Error> {
                if let Some(error) = digital.error.take().or_else(|| analog.error.take()) {
                    return Err(error);
                }
                stream
                    .committed(&mut digital.trace, &mut analog.trace)
                    .map_err(Error::from)
            },
        )?;
        stream.vcd.flush()?;
        stream.raw_body.flush()?;
        self.failed = false;
        Ok(result)
    }

    /// Publish the bundle, including the last sample and the final timestamp.
    pub fn finish(self) -> Result<(D, A, Summary), Error> {
        self.check_active()?;
        let (digital_engine, digital) = self.digital.finish()?;
        let (analog_engine, analog) = self.analog.finish()?;
        let mut stream = self.stream;
        let options = stream.options;
        let mut summary = summary(
            &digital,
            &analog,
            self.coordinator.now_fs(),
            self.coordinator.stop_reason(),
            self.digest,
            options,
        )?;
        summary.change_count += stream.changes;
        summary.point_count += stream.points.count as u64;

        digital.write_changes(&mut stream.vcd, options.timescale, &mut stream.timestamp)?;
        write_end(
            stream.vcd,
            options.timescale,
            stream.timestamp,
            summary.final_fs,
        )?;
        stream.points.write(
            &mut stream.raw_body,
            &analog,
            analog.ticks.len(),
            options.raw_encoding,
            options.timescale,
        )?;
        stream.raw_body.flush()?;
        drop(stream.raw_body);
        {
            let mut raw = self.stage.writer(RAW_FILE)?;
            analog.write_header(&mut raw, options.raw_encoding, stream.points.count)?;
            io::copy(&mut File::open(self.stage.path.join("points"))?, &mut raw)?;
            raw.flush()?;
        }
        self.stage.publish(&summary)?;
        Ok((digital_engine, analog_engine, summary))
    }
}
