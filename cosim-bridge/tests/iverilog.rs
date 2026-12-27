//! Differential check of the digital half of a coupled run against Icarus
//! Verilog, run as an external program. The coordinator runs a switched RC
//! into a receiver with hysteresis, a glitch filter and an X grace window
//! (`E2lReceiver`); a Verilog testbench holds the same receiver, built from
//! the simulator's own gate delays, and is given the capacitor's region
//! changes at the ticks the closed form puts them. The digital events, the
//! changes the coordinator shows the digital side, must then agree with the
//! testbench's output tick for tick, `x` included: same count, same order,
//! same ticks and levels. Icarus Verilog is not wired into the coordinator;
//! this is a comparison of two independent runs, as `ngspice.rs` is.
//!
//! # The circuits
//!
//! One capacitor of time constant [`TAU_FS`], 10 ns, driven through a
//! resistance by a source that steps between 0 V and 1 V, into the receiver
//! with thresholds [`V_IL`] and [`V_IH`], a glitch filter of [`T_GLITCH`],
//! 1 ns, and, where a case has one, an X grace window of [`T_X_GRACE`],
//! 2 ns. The digital side is a one-bit output that takes the level of each
//! step of the drive at its tick; the analog side takes the stamp as its
//! source. Every case starts from a prescribed capacitor voltage, so no
//! operating point is solved, and the receiver takes that point through
//! `E2lReceiver::initialize`: a known region is shown at tick zero, the band
//! as `x`, with the window timed from tick zero.
//!
//! The analog engine solves the RC in closed form between its landings and
//! lands at the first threshold the trajectory reaches, rounded up as
//! [`commit_tick`] does, as well as at every drive change and, because it
//! reports the receiver's `next_wakeup_fs`, at every timer deadline. It
//! samples the receiver at each, as section 4.6 of the co-simulation contract
//! orders: the sample of a landing is its crossing record, and a timer due
//! there fires only if the sample still supports it.
//!
//! # The model
//!
//! [`RECEIVER`], `tests/iverilog/receiver.v`, is the receiver as an
//! event-driven simulator sees it: a delayed continuous assignment holds each
//! region the comparators have shown for `T_GLITCH`, and a third the band
//! they have shown for `T_X_GRACE`. These are the gate delays of IEEE Std
//! 1364-2005, which the receiver's filter follows: a change the input no
//! longer supports when it would take effect is cancelled. A rising edge of
//! the first sets the output to 1, of the second to 0 and of the third to
//! `x`; the level holds otherwise, which is the hysteresis. The testbench
//! generated around it assigns `vin` the capacitor voltage at each tick the
//! closed form gives the input a new region ([`stimulus`]), and logs the
//! output at tick zero and at every change.
//!
//! # What is not compared
//!
//! The boundaries. A dwell of exactly `t_glitch` is swallowed here, by the
//! contract's same-tick rule (`connect/e2l.rs`), and a gate delay passes a
//! change that is not shorter than the delay, Icarus Verilog 12.0 and 13.0
//! alike. So no case has an input stay in a region for exactly [`T_GLITCH`]
//! or in the band for exactly its window: every dwell a case accepts lasts
//! over 1.9 ns against the 1 ns filter, every band that goes to `x` over
//! 11 ns against the 2 ns window, and the longest dwell that is swallowed is
//! 200_517 fs, a fifth of the filter. A drive change never shares a tick
//! with a crossing, and every exact crossing time lies more than
//! [`TICK_MARGIN_FS`] from a whole tick, far above the rounding of the closed
//! form, so its rounding up is in no doubt. The filter and the window are at
//! least one tick in every case, so nothing the model does shares the event
//! regions of the tick-zero operating point, whose order Verilog does not
//! fix. The receiver's output delay is zero: it cancels nothing, which no
//! gate delay does. The testbench runs one tick past the stop tick, so that
//! a change due there is logged, and what the model does after it, which the
//! coordinator's run never reaches, is not compared.
//!
//! # The run
//!
//! `iverilog -o sim receiver.v top.v`, then `vvp sim`, in a directory of
//! their own under the test target directory, with the output of each in a
//! log file, under a timeout of [`TIMEOUT`], which the `--version` probes
//! share. The directory is removed once `events.txt` is read, and kept when
//! the oracle fails. A timeout, a nonzero exit, a missing or an unusable
//! events file fails the comparison whenever the executables are present.
//!
//! # Versions
//!
//! The oracle is the `iverilog` and `vvp` on the path; the compiler's banner
//! is printed with each case. CI installs the Ubuntu 24.04 package, Icarus
//! Verilog 12.0, and runs these comparisons under [`REQUIRE_IVERILOG`].
//! Observed on 2026-12-27 with `cargo test -p cosim-bridge --test iverilog --
//! --nocapture`, on an 8-vCPU x86-64 host, with Icarus Verilog 13.0 (stable)
//! and with that 12.0-2build2 package, unpacked from its Debian archive
//! rather than installed: on both, every case's model output equals the
//! hand-derived events the tests name, to the tick.
//!
//! # Without the oracle
//!
//! An ordinary run without Icarus Verilog on the path still checks every
//! case against its closed form and skips the comparison. With
//! `COSIM_BRIDGE_REQUIRE_IVERILOG` set, it fails instead, as CI does, so a
//! missing oracle cannot pass silently. An executable that is there but
//! cannot be launched, fails its probe or does not answer it in time fails
//! either way.

#[path = "common/oracle.rs"]
mod oracle;

use cosim_bridge::connect::e2l::{E2lReceiver, Parameters, Sample, Threshold};
use cosim_bridge::connect::Logic;
use cosim_bridge::scheduler::{
    commit_tick, AnalogEngine, AnalogResult, AnalogStep, Coordinator, Crossing, DigitalEngine,
    DigitalStatus, Options, RunSummary,
};
use oracle::{probe, run_bounded, unique_dir, LaunchError};
use std::fmt::Write as _;
use std::fs::{self, File};
use std::process::{Command, Stdio};
use std::time::Duration;

/// The time constant of every circuit, 10 ns, in femtoseconds.
const TAU_FS: f64 = 10_000_000.0;
const V_IL: f64 = 0.25;
const V_IH: f64 = 0.75;
/// The glitch filter, 1 ns.
const T_GLITCH: u64 = 1_000_000;
/// The X grace window of the cases that have one, 2 ns.
const T_X_GRACE: u64 = 2_000_000;
const V_SS: f64 = 0.0;
const V_DD: f64 = 1.0;
/// How far an exact crossing time must lie from a whole tick, in
/// femtoseconds, for its rounding up to be in no doubt.
const TICK_MARGIN_FS: f64 = 1.0e-3;
const TIMEOUT: Duration = Duration::from_secs(60);
const REQUIRE_IVERILOG: &str = "COSIM_BRIDGE_REQUIRE_IVERILOG";
/// The receiver model, compiled with the testbench of each case.
const RECEIVER: &str = include_str!("iverilog/receiver.v");

/// One circuit: a capacitor at `initial_v` at tick zero, driven through a
/// resistance by a source that steps between 0 V and 1 V, into the receiver.
#[derive(Debug)]
struct Fixture {
    name: &'static str,
    initial_v: f64,
    /// The source's steps: the tick, and whether the source is at 1 V from
    /// it on. The first is at tick zero.
    drive: Vec<(u64, bool)>,
    t_x_grace: Option<u64>,
    stop_fs: u64,
}

impl Fixture {
    /// The source rises 5 ns in, from a capacitor at 0 V: the input enters
    /// the band, then the high region, where it stays.
    fn rising() -> Self {
        Self {
            name: "rising",
            initial_v: 0.0,
            drive: vec![(0, false), (5_000_000, true)],
            t_x_grace: None,
            stop_fs: 25_000_000,
        }
    }

    /// The source falls 5 ns in, from a capacitor at 1 V: the input enters
    /// the band, then the low region, where it stays.
    fn falling() -> Self {
        Self {
            name: "falling",
            initial_v: 1.0,
            drive: vec![(0, true), (5_000_000, false)],
            t_x_grace: None,
            stop_fs: 25_000_000,
        }
    }

    /// [`Fixture::rising`] with a grace window: the input is inside the
    /// band for 11 ns, so the output goes to `x` and leaves it again when
    /// the high region is accepted.
    fn grace_x() -> Self {
        Self {
            name: "grace-x",
            t_x_grace: Some(T_X_GRACE),
            ..Self::rising()
        }
    }

    /// The source rises 5 ns in and falls again at 19_013_707 fs, where the
    /// capacitor is at 0.75373 V: the input stays above `v_ih` for 200_517
    /// fs, a fifth of the filter, and the pulse it would make is swallowed.
    fn short_pulse() -> Self {
        Self {
            name: "short-pulse",
            initial_v: 0.0,
            drive: vec![(0, false), (5_000_000, true), (19_013_707, false)],
            t_x_grace: None,
            stop_fs: 32_000_000,
        }
    }

    /// A capacitor at 0 V, the source rising 5 ns in and falling 25 ns
    /// later, with a grace window: `x` in the band, 1 in the high region,
    /// `x` again on the way down and 0 in the low region.
    fn combined() -> Self {
        Self {
            name: "combined",
            initial_v: 0.0,
            drive: vec![(0, false), (5_000_000, true), (30_000_000, false)],
            t_x_grace: Some(T_X_GRACE),
            stop_fs: 50_000_000,
        }
    }

    fn parameters(&self) -> Parameters {
        Parameters {
            v_il: Threshold::Fixed(V_IL),
            v_ih: Threshold::Fixed(V_IH),
            t_glitch: T_GLITCH,
            t_x_grace: self.t_x_grace,
            delay: 0,
        }
    }
}

fn volts(high: bool) -> f64 {
    if high {
        V_DD
    } else {
        V_SS
    }
}

/// The time in femtoseconds at which the capacitor, at `voltage` at
/// `from_fs` and relaxing toward `source_v`, reaches `threshold`: the closed
/// form of RC dV/dt = Vs - V, which approaches its source without turning
/// back. `None` when the trajectory does not get there, being already at or
/// past the threshold or heading away from it.
fn crossing_time(from_fs: u64, voltage: f64, source_v: f64, threshold: f64) -> Option<f64> {
    // What is left to close, and what remains of it at the threshold: the
    // ratio of the two decays to 1 in tau ln(ratio).
    let head = voltage - source_v;
    let short = threshold - source_v;
    (head * short > 0.0 && short.abs() < head.abs())
        .then(|| from_fs as f64 + TAU_FS * (head / short).ln())
}

/// The first tick in `(from_fs, until_fs]` at which the capacitor reaches a
/// threshold: the exact time rounded up, as the coordinator commits it.
fn crossing_tick(from_fs: u64, until_fs: u64, voltage: f64, source_v: f64) -> Option<u64> {
    [V_IL, V_IH]
        .into_iter()
        .filter_map(|threshold| crossing_time(from_fs, voltage, source_v, threshold))
        .filter_map(commit_tick)
        .filter(|&tick_fs| tick_fs <= until_fs)
        .min()
}

/// The digital side: a one-bit output that takes the level of each step of
/// the drive at its tick, and a record of every level it was shown.
#[derive(Debug)]
struct Driver {
    steps: Vec<(u64, bool)>,
    next: usize,
    high: bool,
    shown: Vec<(u64, Logic)>,
}

impl Driver {
    fn new(fixture: &Fixture) -> Self {
        Self {
            steps: fixture.drive.clone(),
            next: 1,
            high: fixture.drive[0].1,
            shown: Vec::new(),
        }
    }
}

impl DigitalEngine for Driver {
    fn next_event_fs(&self) -> Option<u64> {
        self.steps.get(self.next).map(|step| step.0)
    }

    fn run_until(
        &mut self,
        until_fs: u64,
        mut request_breakpoint: impl FnMut(u64),
    ) -> DigitalStatus {
        while let Some(&(tick_fs, high)) =
            self.steps.get(self.next).filter(|step| step.0 <= until_fs)
        {
            self.next += 1;
            if high != self.high {
                self.high = high;
                request_breakpoint(tick_fs);
            }
        }
        DigitalStatus::Running
    }

    fn drive_inputs(&mut self, at_fs: u64, inputs: &[Logic]) {
        let [level] = inputs else {
            panic!("expected one receiver input, got {inputs:?}")
        };
        self.shown.push((at_fs, *level));
    }

    fn outputs(&self) -> Vec<Logic> {
        vec![if self.high { Logic::One } else { Logic::Zero }]
    }
}

/// The analog side: the capacitor in closed form between the source's
/// steps, landing at the first threshold it reaches and at the receiver's
/// timers, and sampling the receiver at each landing.
#[derive(Debug)]
struct Pin {
    initial_v: f64,
    receiver: E2lReceiver,
    source_v: f64,
    voltage: f64,
    time_fs: u64,
    samples: Vec<(u64, f64)>,
    /// The changes the receiver itself emitted, after tick zero.
    emitted: Vec<(u64, Logic)>,
}

impl Pin {
    fn new(fixture: &Fixture) -> Self {
        Self {
            initial_v: fixture.initial_v,
            receiver: E2lReceiver::new(fixture.parameters()).unwrap(),
            source_v: 0.0,
            voltage: fixture.initial_v,
            time_fs: 0,
            samples: vec![(0, fixture.initial_v)],
            emitted: Vec::new(),
        }
    }

    fn sample(&self) -> Sample {
        Sample {
            v_in: self.voltage,
            v_dd: V_DD,
            v_ss: V_SS,
        }
    }

    fn take_outputs(&mut self, outputs: &[Logic]) {
        let [level] = outputs else {
            panic!("expected a one-bit drive, got {outputs:?}")
        };
        self.source_v = match level {
            Logic::Zero => V_SS,
            Logic::One => V_DD,
            _ => panic!("nonbinary drive {outputs:?}"),
        };
    }
}

impl AnalogEngine for Pin {
    type Checkpoint = ();

    /// The capacitor is built at its voltage: prescribed, not solved. The
    /// first drive is a static stamp, and the receiver takes the point as
    /// its region from tick zero.
    fn initialize(&mut self, outputs: &[Logic]) -> AnalogResult<()> {
        self.take_outputs(outputs);
        self.voltage = self.initial_v;
        self.time_fs = 0;
        self.samples = vec![(0, self.voltage)];
        self.receiver.initialize(self.sample()).unwrap();
        Ok(())
    }

    fn advance(&mut self, from_fs: u64, until_fs: u64) -> AnalogResult<AnalogStep> {
        assert_eq!(from_fs, self.time_fs);
        let crossing = crossing_tick(from_fs, until_fs, self.voltage, self.source_v);
        let reached_fs = crossing.unwrap_or(until_fs);
        let decay = (-((reached_fs - from_fs) as f64) / TAU_FS).exp();
        self.voltage = self.source_v + (self.voltage - self.source_v) * decay;
        self.time_fs = reached_fs;
        self.samples.push((reached_fs, self.voltage));
        let sample = self.sample();
        self.receiver
            .sample(reached_fs, sample, |at_fs, level| {
                self.emitted.push((at_fs, level))
            })
            .unwrap();
        Ok(AnalogStep {
            reached_fs,
            crossings: crossing
                .map(|tick_fs| {
                    vec![Crossing {
                        tick_fs,
                        comparator: 0,
                    }]
                })
                .unwrap_or_default(),
            jumps: Vec::new(),
            right_limit_pending: false,
        })
    }

    fn add_breakpoint(&mut self, at_fs: u64) {
        assert_eq!(at_fs, self.time_fs, "the drive changes where the plant is");
    }

    fn apply_outputs(&mut self, at_fs: u64, outputs: &[Logic]) -> AnalogResult<()> {
        assert_eq!(at_fs, self.time_fs);
        self.take_outputs(outputs);
        Ok(())
    }

    fn comparator_levels(&self) -> Vec<Logic> {
        vec![self.receiver.output()]
    }

    fn next_wakeup_fs(&self) -> Option<u64> {
        self.receiver.next_wakeup_fs()
    }

    fn restore(&mut self, _: ()) {
        unreachable!("the closed-form plant never offers a checkpoint");
    }
}

#[derive(Debug, PartialEq)]
struct Run {
    summary: RunSummary,
    /// What the coordinator showed the digital side, tick zero included.
    shown: Vec<(u64, Logic)>,
    emitted: Vec<(u64, Logic)>,
    samples: Vec<(u64, f64)>,
}

/// Run `fixture` through the coordinator, having checked that a second run
/// repeats the first exactly.
fn run_coordinator(fixture: &Fixture) -> Run {
    let run = || {
        let mut digital = Driver::new(fixture);
        let mut analog = Pin::new(fixture);
        let summary = Coordinator::new(Options::default())
            .run_to(&mut digital, &mut analog, fixture.stop_fs)
            .unwrap();
        Run {
            summary,
            shown: digital.shown,
            emitted: analog.emitted,
            samples: analog.samples,
        }
    };
    let first = run();
    assert_eq!(first, run(), "repeat run changed the trace");
    assert_eq!(first.summary.final_fs, fixture.stop_fs);
    first
}

/// The input's region changes from the closed form alone: the tick of each
/// and the capacitor voltage there, which is what the testbench is given.
/// Nothing here reads the coordinator or the receiver.
fn stimulus(fixture: &Fixture) -> Vec<(u64, f64)> {
    let mut voltage = fixture.initial_v;
    let mut changes = Vec::new();
    for (k, &(start_fs, high)) in fixture.drive.iter().enumerate() {
        let source_v = volts(high);
        let end_fs = fixture
            .drive
            .get(k + 1)
            .map_or(fixture.stop_fs, |step| step.0);
        let mut reached: Vec<(f64, f64)> = [V_IL, V_IH]
            .into_iter()
            .filter_map(|threshold| {
                Some((
                    crossing_time(start_fs, voltage, source_v, threshold)?,
                    threshold,
                ))
            })
            .collect();
        reached.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (time_fs, threshold) in reached {
            assert!(
                time_fs < end_fs as f64 - TICK_MARGIN_FS,
                "{}: the crossing of {threshold} V at {time_fs} fs is not ahead of \
                 the drive change at {end_fs} fs",
                fixture.name
            );
            let fraction = time_fs.fract();
            assert!(
                TICK_MARGIN_FS < fraction && fraction < 1.0 - TICK_MARGIN_FS,
                "{}: the crossing of {threshold} V at {time_fs} fs lies too close to a \
                 tick for its rounding to be in no doubt",
                fixture.name
            );
            let tick_fs = commit_tick(time_fs).unwrap();
            let at =
                source_v + (voltage - source_v) * (-((tick_fs - start_fs) as f64) / TAU_FS).exp();
            changes.push((tick_fs, at));
        }
        voltage = source_v + (voltage - source_v) * (-((end_fs - start_fs) as f64) / TAU_FS).exp();
    }
    changes
}

/// The testbench of `fixture`: the receiver at the case's parameters, given
/// `stimulus` as its input, logging its output at tick zero and at every
/// change, and finishing one tick past the stop tick.
fn testbench(fixture: &Fixture, stimulus: &[(u64, f64)]) -> String {
    let grace = fixture.t_x_grace.map_or(-1, |grace| grace as i64);
    let mut text = String::new();
    writeln!(text, "`timescale 1fs/1fs").unwrap();
    writeln!(text, "module top;").unwrap();
    writeln!(text, "    real vin;").unwrap();
    writeln!(text, "    wire q;").unwrap();
    writeln!(
        text,
        "    hysteresis_receiver #(.VIL({V_IL}), .VIH({V_IH}), .V0({:?}), .T_GLITCH({T_GLITCH}), \
         .T_X_GRACE({grace})) receiver (.vin(vin), .q(q));",
        fixture.initial_v
    )
    .unwrap();
    writeln!(text, "    integer fd;").unwrap();
    writeln!(text, "    // The output at tick zero and at every change.").unwrap();
    writeln!(text, "    initial begin").unwrap();
    writeln!(text, "        fd = $fopen(\"events.txt\");").unwrap();
    writeln!(text, "        vin = {:?};", fixture.initial_v).unwrap();
    writeln!(
        text,
        "        // Every initial block has run by the inactive region of tick zero, \
         where the receiver holds the region of the operating point."
    )
    .unwrap();
    writeln!(text, "        #0;").unwrap();
    writeln!(text, "        $fdisplay(fd, \"%0d %b\", $time, q);").unwrap();
    writeln!(text, "        forever begin").unwrap();
    writeln!(text, "            @(q);").unwrap();
    writeln!(text, "            $fdisplay(fd, \"%0d %b\", $time, q);").unwrap();
    writeln!(text, "        end").unwrap();
    writeln!(text, "    end").unwrap();
    writeln!(
        text,
        "    // The analog input: the capacitor voltage at each tick its region \
         changes, and the end of the run one tick past the stop tick."
    )
    .unwrap();
    writeln!(text, "    initial begin").unwrap();
    let mut last_fs = 0;
    for &(tick_fs, volts) in stimulus {
        writeln!(text, "        #({}) vin = {:?};", tick_fs - last_fs, volts).unwrap();
        last_fs = tick_fs;
    }
    writeln!(
        text,
        "        #({}) $finish;",
        fixture.stop_fs + 1 - last_fs
    )
    .unwrap();
    writeln!(text, "    end").unwrap();
    writeln!(text, "endmodule").unwrap();
    text
}

/// The output changes the testbench logged: the tick and the level of each
/// line of `events.txt`.
fn read_events(text: &str) -> Result<Vec<(u64, Logic)>, String> {
    text.lines()
        .enumerate()
        .map(|(k, line)| {
            let malformed = || {
                format!(
                    "events.txt line {} is not a tick and a level: {line:?}",
                    k + 1
                )
            };
            let Some((tick, level)) = line.split_once(' ') else {
                return Err(malformed());
            };
            let tick = tick.parse::<u64>().map_err(|_| malformed())?;
            let level = match level {
                "0" => Logic::Zero,
                "1" => Logic::One,
                "x" => Logic::X,
                "z" => Logic::Z,
                _ => return Err(malformed()),
            };
            Ok((tick, level))
        })
        .collect()
}

/// Compile and run the testbench in a directory of its own, and read the
/// changes it logged up to the stop tick.
fn run_oracle(name: &str, top: &str, stop_fs: u64) -> Result<Vec<(u64, Logic)>, String> {
    let dir = unique_dir("iverilog", name);
    fs::write(dir.join("receiver.v"), RECEIVER).unwrap();
    fs::write(dir.join("top.v"), top).unwrap();
    let stage = |program: &str, args: &[&str]| -> Result<String, String> {
        let log = File::create(dir.join(format!("{program}.log"))).unwrap();
        let status = run_bounded(
            Command::new(program)
                .args(args)
                .current_dir(&dir)
                .stdin(Stdio::null())
                .stdout(Stdio::from(log.try_clone().unwrap()))
                .stderr(Stdio::from(log)),
            TIMEOUT,
        )
        .map_err(|error| match error {
            LaunchError::Spawn(error) => format!("{program} could not start: {error}"),
            LaunchError::Timeout(timeout) => format!("{program} did not finish within {timeout:?}"),
        })?;
        let log = fs::read_to_string(dir.join(format!("{program}.log"))).unwrap_or_default();
        if !status.success() {
            return Err(format!(
                "{program} exited with {status}; its files are in {}:\n{log}",
                dir.display()
            ));
        }
        Ok(log)
    };
    stage("iverilog", &["-o", "sim", "receiver.v", "top.v"])?;
    stage("vvp", &["sim"])?;
    let text = fs::read_to_string(dir.join("events.txt")).map_err(|error| {
        format!(
            "vvp wrote no events file: {error}; its files are in {}",
            dir.display()
        )
    })?;
    let events = read_events(&text)?;
    fs::remove_dir_all(&dir).unwrap();
    Ok(events
        .into_iter()
        .filter(|&(tick_fs, _)| tick_fs <= stop_fs)
        .collect())
}

/// Whether Icarus Verilog is on the path, printing its version when it is:
/// `iverilog` compiles the testbench and `vvp` runs it. Without them an
/// ordinary run skips; under `COSIM_BRIDGE_REQUIRE_IVERILOG` it fails.
fn oracle_on_path() -> bool {
    let probed =
        |program: &str| probe(program, &["-V"], TIMEOUT).unwrap_or_else(|error| panic!("{error}"));
    let (compiler, runtime) = (probed("iverilog"), probed("vvp"));
    let (Some(banner), Some(_)) = (compiler, runtime) else {
        let message = "iverilog and vvp are not both installed";
        if std::env::var_os(REQUIRE_IVERILOG).is_some_and(|value| !value.is_empty()) {
            panic!("{message}: {REQUIRE_IVERILOG} is set, so the comparison cannot run");
        }
        eprintln!("skipped: {message}");
        return false;
    };
    let version = banner
        .lines()
        .next()
        .unwrap_or("Icarus Verilog of an unknown version");
    eprintln!("oracle: {version}");
    true
}

/// Every way the digital events the coordinator delivered differ from the
/// changes the model showed: count, order, tick and level.
fn disagreements(bridge: &[(u64, Logic)], model: &[(u64, Logic)]) -> Vec<String> {
    let mut problems = Vec::new();
    if bridge.len() != model.len() {
        problems.push(format!(
            "the model shows {} changes, the coordinator delivers {}",
            model.len(),
            bridge.len()
        ));
    }
    for (k, (&(bridge_fs, bridge_level), &(model_fs, model_level))) in
        bridge.iter().zip(model).enumerate()
    {
        if bridge_fs != model_fs {
            problems.push(format!(
                "change {k}: the model shows {model_level:?} at {model_fs} fs, the \
                 coordinator delivers {bridge_level:?} at {bridge_fs} fs"
            ));
        } else if bridge_level != model_level {
            problems.push(format!(
                "change {k} at {model_fs} fs: the model shows {model_level:?}, the \
                 coordinator delivers {bridge_level:?}"
            ));
        }
    }
    problems
}

/// Run `fixture` through the coordinator and check its digital events
/// against `expected`, the events the closed form gives by hand; then,
/// with the oracle, against the testbench, given the region changes at
/// `crossings`, the ticks the closed form gives them.
fn check(fixture: &Fixture, crossings: &[u64], expected: &[(u64, Logic)]) {
    let run = run_coordinator(fixture);
    assert_eq!(
        run.shown.as_slice(),
        expected,
        "the coordinator's digital events"
    );
    assert_eq!(
        run.emitted.as_slice(),
        &expected[1..],
        "the receiver's own changes"
    );
    let stimulus = stimulus(fixture);
    let ticks: Vec<u64> = stimulus.iter().map(|&(tick_fs, _)| tick_fs).collect();
    assert_eq!(ticks, crossings, "the region changes the closed form gives");
    if !oracle_on_path() {
        return;
    }
    let model = run_oracle(
        fixture.name,
        &testbench(fixture, &stimulus),
        fixture.stop_fs,
    )
    .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(model.as_slice(), expected, "the testbench's output changes");
    let problems = disagreements(&run.shown, &model);
    assert!(
        problems.is_empty(),
        "the coordinator and the model disagree:\n{}",
        problems.join("\n")
    );
    eprintln!(
        "{}: {} digital events agree tick for tick with the testbench",
        fixture.name,
        model.len()
    );
}

#[test]
fn a_rising_transition_is_shown_once_the_input_has_held_v_ih_for_t_glitch() {
    // From 0 V toward 1 V the capacitor reaches 0.25 V at 10 ns ln(4/3) =
    // 2_876_820.72 fs after the step and 0.75 V at 10 ns ln 4 = 13_862_943.61 fs:
    // ticks 7_876_821 and 18_862_944. The low region is shown at tick zero,
    // and One a filter time after the input reaches the high region.
    check(
        &Fixture::rising(),
        &[7_876_821, 18_862_944],
        &[(0, Logic::Zero), (19_862_944, Logic::One)],
    );
}

#[test]
fn a_falling_transition_is_shown_once_the_input_has_held_v_il_for_t_glitch() {
    // From 1 V toward 0 V the same thresholds are crossed at the same times.
    check(
        &Fixture::falling(),
        &[7_876_821, 18_862_944],
        &[(0, Logic::One), (19_862_944, Logic::Zero)],
    );
}

#[test]
fn the_output_goes_x_once_the_input_has_stayed_in_the_band_for_the_grace_time() {
    // The input enters the band at tick 7_876_821 and stays there for 11 ns,
    // so the window closes at 9_876_821; One follows the high region as in
    // the rising case, a filter time after the input reaches it.
    check(
        &Fixture::grace_x(),
        &[7_876_821, 18_862_944],
        &[
            (0, Logic::Zero),
            (9_876_821, Logic::X),
            (19_862_944, Logic::One),
        ],
    );
}

#[test]
fn a_pulse_shorter_than_the_filter_produces_no_event() {
    // Above 0.75 V from tick 18_862_944 to tick 19_063_461, 200_517 fs: the
    // candidate for One is dropped at the second of them, 799_483 fs before
    // its deadline, and the low region that follows finds the output already
    // Zero. Only the tick-zero level is ever shown.
    check(
        &Fixture::short_pulse(),
        &[7_876_821, 18_862_944, 19_063_461, 30_049_584],
        &[(0, Logic::Zero)],
    );
}

#[test]
fn a_run_through_x_in_both_directions_matches_icarus_verilog() {
    // Rising as in the grace case. The source falls at 30 ns with the
    // capacitor at 1 - e^-2.5 = 0.91792 V, which relaxes to 0.75 V in
    // 10 ns ln(0.91792 / 0.75) = 2_020_315.89 fs and to 0.25 V in
    // 10 ns ln(0.91792 / 0.25) = 13_006_438.77 fs: ticks 32_020_316 and
    // 43_006_439. The band lasts 11 ns, so x is shown 2 ns after entering
    // it, and Zero a filter time after the low region.
    check(
        &Fixture::combined(),
        &[7_876_821, 18_862_944, 32_020_316, 43_006_439],
        &[
            (0, Logic::Zero),
            (9_876_821, Logic::X),
            (19_862_944, Logic::One),
            (34_020_316, Logic::X),
            (44_006_439, Logic::Zero),
        ],
    );
}

/// The comparison has teeth: one coordinator event moved by a tick, either
/// way, is reported against the testbench's output.
#[test]
fn an_event_moved_by_one_tick_fails_the_comparison() {
    if !oracle_on_path() {
        return;
    }
    let fixture = Fixture::combined();
    let run = run_coordinator(&fixture);
    let model = run_oracle(
        fixture.name,
        &testbench(&fixture, &stimulus(&fixture)),
        fixture.stop_fs,
    )
    .unwrap_or_else(|error| panic!("{error}"));
    assert!(disagreements(&run.shown, &model).is_empty());
    for (k, way) in [(1, 1_i64), (1, -1), (4, 1), (4, -1)] {
        let mut moved = run.shown.clone();
        moved[k].0 = (moved[k].0 as i64 + way) as u64;
        let problems = disagreements(&moved, &model);
        assert_eq!(
            problems,
            [format!(
                "change {k}: the model shows {:?} at {} fs, the coordinator delivers {:?} at {} fs",
                model[k].1, model[k].0, moved[k].1, moved[k].0
            )],
            "event {k} moved by {way}"
        );
    }
}

/// The comparison also reports an event that is missing, one that is extra
/// and one at the right tick with the wrong level, without the oracle.
#[test]
fn the_comparison_reports_a_count_a_level_and_a_tick_that_differ() {
    let model = [(0, Logic::Zero), (10, Logic::X), (20, Logic::One)];
    assert!(disagreements(&model, &model).is_empty());
    assert_eq!(
        disagreements(&model[..2], &model),
        ["the model shows 3 changes, the coordinator delivers 2"]
    );
    assert_eq!(
        disagreements(&model, &model[..2]),
        ["the model shows 2 changes, the coordinator delivers 3"]
    );
    assert_eq!(
        disagreements(
            &[(0, Logic::Zero), (11, Logic::X), (20, Logic::Zero)],
            &model
        ),
        [
            "change 1: the model shows X at 10 fs, the coordinator delivers X at 11 fs",
            "change 2 at 20 fs: the model shows One, the coordinator delivers Zero",
        ]
    );
    assert_eq!(
        read_events("0 0\n13039729 1\nx\n"),
        Err("events.txt line 3 is not a tick and a level: \"x\"".to_owned())
    );
    assert_eq!(
        read_events("0 x\n7 1\n"),
        Ok(vec![(0, Logic::X), (7, Logic::One)])
    );
}
