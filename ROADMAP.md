# Roadmap

`cosim-bridge` is a from-scratch, MIT-licensed Rust library that sits on the
boundary between an event-driven RTL simulator
([iapyx](https://github.com/2AMLogic/iapyx)) and a continuous-time analog SPICE
simulator ([capsaicin](https://github.com/2AMLogic/capsaicin)). It is driving
toward one deliverable: a deterministic time-synchronization scheduler plus
parameterized electrical/logic connect modules (`L2E`, `E2L`, `Bidir`), bound
by a declarative partition manifest, that can run a digital design against an
analog plant and emit a time-aligned VCD + SPICE `.raw` bundle
([`README.md` §The plan](README.md#the-plan)). The correctness goal is for
every piece to be tested against analytical cases with known exact answers and
checked differentially against external black-box `ngspice` and Icarus Verilog
runs ([`README.md` §Correctness](README.md#correctness)). That is the target,
not the present state: [Where it stands](#where-it-stands) records how much of
it runs today.

Status as of 2026-12-21, `main` @ `7232074`. This file orders the work. It is
not the evidence: the plan of record is [`README.md`](README.md), the licence
rules are in [`CONTRIBUTING.md`](CONTRIBUTING.md), and the proof that something
works is the test suite under [`cosim-bridge/`](cosim-bridge/).
[`WORK_PLAN.md`](WORK_PLAN.md) is a generated snapshot of the tracker, not
direction.

## Where it stands

The README plan has five items. Against them, on `main`:

- **Item 1, licence gate: done.** `scripts/licence-gate.sh`, its self-test,
  `deny.toml` and the CI `licence gate` job enforce permissive-only
  dependencies, a copyleft-notice scan and spec-route isolation (#5, closed;
  [`CONTRIBUTING.md` §The licence gate](CONTRIBUTING.md#the-licence-gate)).
- **Item 1, synchronization scheduler: not started on `main`.** There is no
  `cosim_bridge::scheduler` module; [`cosim-bridge/src/lib.rs`](cosim-bridge/src/lib.rs)
  exports `connect` only. The work is specified in #7.
- **Item 2, connect modules: done.** All three are in
  [`cosim-bridge/src/connect/`](cosim-bridge/src/connect/): the four-state
  `L2E` driver with continuous Thevenin ramps and breakpoint requests (#4), the
  supply-referenced `E2L` receiver with hysteresis, `X` grace and inertial
  filtering (#6), and the `Bidir` open-drain and tri-state module (#8). The
  parent issue #2 is closed. They are covered by in-tree unit tests and
  [`cosim-bridge/tests/connect_bidir.rs`](cosim-bridge/tests/connect_bidir.rs).
- **Item 3, partition manifest: not started.** Specified in #3.
- **Item 4, simulator adapters: not started, and no issue exists.**
- **Item 5, trace multiplexer: not started.** Specified in #3 alongside item 3.

Three things on `main` lag this state and should be read with care:

- The README status line still says the remaining connect modules are planned.
- [`cosim-bridge/Cargo.toml`](cosim-bridge/Cargo.toml) still describes the
  crate as a placeholder with no functionality, at version `0.0.0`.
- No test on `main` runs `ngspice` or Icarus Verilog, and CI does not install
  them. The differential half of the README's correctness claim is not yet
  exercised; the analytical half is, for the connect modules only.
  [`docs/specs/`](docs/specs/README.md) holds no specification yet, and the
  `docs/sources.md` that `CONTRIBUTING.md` names does not exist.

## Now

- **#7, scheduler engine traits and coordinator.** `DigitalEngine` and
  `AnalogEngine` traits and a deterministic coordinator in
  `cosim_bridge::scheduler`, with committed time in integer femtosecond ticks,
  conservative advance to the earliest digital event, analog crossing or stop
  time, deterministic same-tick delta iteration, and a structured
  `ConvergenceLimit` diagnostic for zero-delay feedback. It carries
  `loom:very-important` and is the only dispatchable issue. Several builder
  passes on it have ended without a pull request (see the comments on #7), so
  it is also the item most in need of attention.

## Next

- **#9, switched-RC analytical oracle tests.** A PWM-driven RC filter, a
  threshold-comparator feedback oscillator and a SAR binary-search
  DAC/comparator loop, run through the real scheduler and compared with
  closed-form switching times and voltages to `1e-6` relative error. Waits on
  #7.
- **#1, the parent of plan item 1.** Closes on its recorded acceptance
  criteria, which #7 and #9 deliver; its licence gate half (#5) is already
  done. #1 and #7 both record checkpoint rollback as optional, so speculative
  rollback is not a condition for closing #1.

## Later

- **#3, partition manifest validator and synchronized trace recorder** (plan
  items 3 and 5). `cosim_bridge::manifest` parses and validates the boundary
  manifest with deterministic, bounded JSON diagnostics; `cosim_bridge::trace`
  writes a `(trace.vcd, trace.raw, summary.json)` bundle whose timestamps align
  to `<= 1 ps` at every `L2E` ramp and `E2L` crossing, for inspection through
  [wavequery](https://github.com/2AMLogic/wavequery). The validator half needs
  only the connect modules; the end-to-end alignment criterion needs the
  scheduler.
- **Plan item 4, in-process and IPC adapters for `iapyx` and `capsaicin`, plus
  black-box external simulator adapters.** Listed in the README plan; not yet
  broken into issues. Interchange formats are to be coordinated with the
  sibling projects rather than invented here
  ([`CLAUDE.md` §Rules for this repo](CLAUDE.md#rules-for-this-repo),
  "Siblings first").

## Blocked and waiting

- **#9** waits on #7 (scheduler traits and coordinator).
- **#1** waits on #7 and #9. Its third blocker, #5, has closed.
- **#3** is recorded as waiting on #1 and #2. #2 has closed, so the remaining
  blocker is #1, and through it #7 and #9.
- **Plan item 4** waits on a decision about scope and order; see the open
  questions below.

## Not planned

Only what the repository already rules out:

- **Copying or translating from another EDA tool.** No code, comments,
  grammars, lookup tables, error messages or test fixtures. Copyleft sources
  are run as external black-box programs, and read only through the spec route
  ([`CONTRIBUTING.md`](CONTRIBUTING.md)).
- **Non-permissive dependencies.** `deny.toml` admits permissive licences only.
- **Unmeasured performance claims.** Every speed or accuracy claim must cite
  the benchmark, hardware, reference version and reproducing command
  ([`CLAUDE.md`](CLAUDE.md)). No benchmark exists on `main`, so none is made.
- **Unbounded or non-deterministic report output.** Query and report surfaces
  must emit deterministic JSON with explicit pagination or truncation bounds
  ([`CLAUDE.md`](CLAUDE.md)). No such surface exists on `main` yet.
- **Duplicate ad-hoc interchange schemas** where a sibling project already
  defines one ([`CLAUDE.md`](CLAUDE.md), "Siblings first").

## Open direction questions

1. The README plan names a "lockstep and speculative-rollback" coordinator, while #1 and #7 record checkpoint/restore and rollback as optional, so #1 closes on its recorded criteria with a conservative lockstep scheduler. If #7 lands without speculative rollback, when is the README's broader rollback goal delivered, and under which issue? No open issue requires it today.
2. Plan item 4 (adapters for `iapyx`, `capsaicin` and black-box external simulators) has no issue. Which adapter comes first, in-process or IPC, and should it be scoped before or after the manifest and trace work in #3?
3. The README promises differential checks against black-box `ngspice` and Icarus Verilog, yet no test on `main` runs either and CI installs neither. At which plan item do those external oracles become a required gate, and should they run in CI?
4. `CLAUDE.md` refers to "CLI and library query/report surfaces", but the README plan describes a library only. Is a command-line front end planned, and if so where does it fall in the order?
5. The crate is at version `0.0.0` and its manifest still calls it a placeholder release. What state of the plan constitutes a first published release?
