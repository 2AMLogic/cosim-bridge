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

Status as of 2027-01-02, reviewed against `origin/main` at
`8ac7eae90ce81417042a7fc173a3f263c9ff34ba`.
This file orders the work. It is not the evidence: the plan of record is
[`README.md`](README.md), the licence rules are in
[`CONTRIBUTING.md`](CONTRIBUTING.md), and the proof that something works is the
test suite under [`cosim-bridge/`](cosim-bridge/). [`WORK_PLAN.md`](WORK_PLAN.md)
is a generated snapshot of the tracker, not direction.

## Where it stands

The README plan has five items. Against them:

- **Item 1, licence gate: done.** `scripts/licence-gate.sh`, its self-test,
  `deny.toml` and the CI `licence gate` job enforce permissive-only
  dependencies, a copyleft-notice scan and spec-route isolation (#5, closed;
  [`CONTRIBUTING.md` §The licence gate](CONTRIBUTING.md#the-licence-gate)).
- **Item 1, synchronization scheduler: done.** `cosim_bridge::scheduler` holds
  the `DigitalEngine` and `AnalogEngine` traits and a deterministic coordinator
  in integer femtosecond ticks (#7, closed), verified against three switched-RC
  circuits with closed-form ticks and voltages (#9, closed) and, since #82,
  against black-box `ngspice` in CI
  ([`cosim-bridge/tests/ngspice.rs`](cosim-bridge/tests/ngspice.rs)): each
  fixture's drive history is replayed through a deck and the capacitor voltage
  at every commit tick and every crossing time must agree. CI builds the
  pinned ngspice-47 from its release tarball
  ([`scripts/install-ngspice.sh`](scripts/install-ngspice.sh)), cached by the
  archive's hash per runner architecture, and fails without it; since #88 the
  relaxation oscillator's own `ngspice` comparison
  ([`cosim-bridge/tests/relaxation_oscillator.rs`](cosim-bridge/tests/relaxation_oscillator.rs))
  is required there too, its period at two maximum steps against the closed
  form. Since #85, the digital half of a coupled run is checked the same way
  against black-box Icarus Verilog
  ([`cosim-bridge/tests/iverilog.rs`](cosim-bridge/tests/iverilog.rs)): a
  switched RC into a hysteretic receiver with a glitch filter and an X
  window runs through the coordinator, and a Verilog testbench holding the
  same receiver, built from the simulator's own gate delays and given the
  closed-form crossing times, must show the same changes at the same ticks,
  `x` included, across a rising and a falling transition, an X window and a
  swallowed pulse. CI installs `iverilog` and fails without it. Since then:
  fractional crossing times round up (#29, closed), receiver timers wake the
  coordinator (#23, closed), a run starts from a consistent state at tick zero
  (#40, closed) and a tick settles once, with crossings delivered as one batch
  (#41, closed). The coordinator is conservative; checkpoint rollback is
  there for an engine that offers it.
- **Item 2, connect modules: done.** All three are in
  [`cosim-bridge/src/connect/`](cosim-bridge/src/connect/): the four-state
  `L2E` driver with continuous Thevenin ramps and breakpoint requests (#4), the
  supply-referenced `E2L` receiver with hysteresis, `X` grace and inertial
  filtering (#6), and the `Bidir` open-drain and tri-state module (#8). The
  parent issue #2 is closed. They are covered by in-tree unit tests and
  [`cosim-bridge/tests/connect_bidir.rs`](cosim-bridge/tests/connect_bidir.rs),
  and since #110 the `Bidir` module is checked against black-box `ngspice`
  too ([`cosim-bridge/tests/ngspice_bidir.rs`](cosim-bridge/tests/ngspice_bidir.rs),
  required in CI): two pins on one node with a pull-up and a capacitance,
  open-drain and in tri-state contention, run through the coordinator over a
  plant with every ramp under way, and replayed as a deck whose drive is a
  time-controlled resistance; the node voltage at every commit tick, every
  crossing time and the logic each pin observes, derived from the oracle's
  voltage alone, must agree within stated tolerances, and two decks that
  differ in one way each must fail.
- **Item 3, partition manifest and binder: done.** `cosim_bridge::manifest`
  parses and validates the TOML/JSON boundary manifest with deterministic,
  capped JSON diagnostics (#34, closed), and `cosim_bridge::boundary` binds an
  accepted manifest to one connect module per bound bit, checks it against the
  digital ports and analog nodes of a run in the same diagnostic form, and
  fixes the order and trace names of the two boundary vectors (#42). The
  parent issue #3 is closed.
- **Item 4, simulator adapters: two black-box adapters.** `cosim_bridge::iverilog`
  ([`cosim-bridge/src/iverilog.rs`](cosim-bridge/src/iverilog.rs)) runs a
  Verilog design in Icarus Verilog as the digital engine: it compiles a
  generated testbench around the design with `iverilog`, starts a separate
  `vvp`, and settles each tick with one command and one reply over pipes,
  taking its bit tables from the binder. A native callback in the external
  process applies the input batch before the design runs events at that tick. A caller-chosen polling lattice is
  what it promises the coordinator as its next event; a design output change
  that falls between lattice ticks, a `$finish` the coordinator cannot
  honour, a silent exit and a timeout are typed failures that end the run
  before anything stale is published. Since #90,
  [`cosim-bridge/tests/iverilog_engine.rs`](cosim-bridge/tests/iverilog_engine.rs)
  runs the switched RC with its drive from Verilog, the relaxation
  oscillator with its inverter in Verilog (period against the same closed
  form and bound as the Rust inverter), a register's sampling edge, a pulse
  between poll points, four states and bit order through the manifest
  binder, byte-identical bundles, and every failure.
  Polling stays: a probe of Icarus 12.0 and 13.0 found that the VPI
  next-time callback fires only as `vvp` enters the next time slot, too late
  for the coordinator to choose its horizon, so the adapter still offers
  lattice ticks (#136,
  [`docs/notes/iverilog-next-time.md`](docs/notes/iverilog-next-time.md)).
  An `inout` port can be bound as `bidir` when each bit of its net has at
  most one driver, of default strength; other `inout` nets are refused
  (#128, [`cosim-bridge/tests/iverilog_bidir.rs`](cosim-bridge/tests/iverilog_bidir.rs)).
  A design with inputs only, such as a monitor behind `e2l` receivers, runs
  too (#154, `an_input_only_design_settles_with_no_outputs` in
  `iverilog_engine.rs`).

  Since #91, `cosim_bridge::ngspice` is an `AnalogEngine` over one external
  `ngspice` child driven over pipes: a user's netlist takes the boundary
  outputs as an ideal source, watched nodes become comparators with
  hysteresis and trace variables, and every crossing lands at its tick, by
  replaying the child to the interval's start and stopping it there
  ([`docs/notes/ngspice-pipe-feasibility.md`](docs/notes/ngspice-pipe-feasibility.md)
  records what the pinned release can and cannot do). CI requires
  `cosim-bridge/tests/ngspice_engine.rs`: the three switched-RC fixtures
  live against their closed forms, the section 4.9 relaxation oscillator
  against its closed-form period, a transistor-level inverter in a ring
  with a Rust buffer with a trace bundle, and the typed failures.
  Since #109, the engine also binds from a manifest
  (`NgspiceEngine::from_manifest`): every `l2e` bit of a
  [`Boundary`](cosim-bridge/src/boundary.rs) drives its node as a Thevenin
  source of its own, whose voltage and resistance follow the driver's stamp
  for `0`, `1`, `x` and `z`. A driver with `t_rise` or `t_fall` uses a
  behavioural source that follows the connect module's ramps, with a time
  point on every ramp end. A nonzero `c_load` adds a capacitor (#118).
  Every `e2l` bit is a comparator with its profile's thresholds, reading
  low at equality where they coincide. A receiver with a reference node
  watches the difference, and a supply-relative threshold follows the
  solved rail nets (#117, `cosim-bridge/tests/ngspice_moving.rs`).
  A `bidir` pin uses both paths on the same node (#121). Each pin reads the
  resolved voltage while its own intent drives or releases the node.
  `cosim-bridge/tests/ngspice_bidir.rs` runs the two-master open-drain
  fixture through the manifest adapter and compares it with the reference plant.
  Receiver timers (`t_glitch`, `t_x_grace`, `delay`) run through the
  boundary's receivers, with their deadlines given to the coordinator as
  wakeups (#115). When it generates drivers the adapter reserves their
  top-level names and expands the deck's `.include` and `.lib` files itself,
  checking the cards it sends the child (#129,
  `cosim-bridge/tests/ngspice_include.rs`). Receiver-only manifests get the
  same expansion and checks before `ngspice` starts (#157,
  `receiver_only_files_are_resolved_and_checked_before_spawn` in
  [`cosim-bridge/tests/cli.rs`](cosim-bridge/tests/cli.rs)). A generated
  driver on a node the user's circuit lacks fails with
  `ngspice_unknown_node`, even if the inventory repeats the misspelling
  (#149, `a_drive_misspelled_in_both_manifest_and_inventory_publishes_no_bundle`
  in the same file).
  Driver levels can also be supply-relative and follow the solved rails
  (#135, `a_held_high_follows_its_own_rails_as_closed_form_and_switches_do` in
  [`cosim-bridge/tests/ngspice_supply_drivers.rs`](cosim-bridge/tests/ngspice_supply_drivers.rs)).
  By default such a driver only senses the rails; opt-in `rail_current`
  makes it draw its output current from them (#144,
  `the_output_current_is_split_between_the_rails_by_its_direction` and
  `a_cycle_takes_the_load_charge_from_the_supply` in the same file).
  The required manifest cases in `ngspice_engine.rs` cover
  two switched RC nodes through the coordinator with a descending and an ascending bit
  slice, two drivers of unequal resistance on one node with a
  crossing-triggered replay after both changed, a node released through its
  finite off resistance, the three X policies, the reserved identifiers,
  tri-state contention, bidirectional receiver timers and the low-at-equality
  rule. `cosim-bridge/tests/ngspice_ramps.rs` checks the ramps and load
  capacitance.

  Since #108, the two external engines run together under the
  coordinator ([`cosim-bridge/tests/both_engines.rs`](cosim-bridge/tests/both_engines.rs),
  required in CI like the adapters' own files): a SAR converter's loop
  closes with its controller in Verilog and its plant in a SPICE netlist,
  and the drive history, every comparator change and the capacitor voltage
  at every committed tick agree with the closed form at five inputs, 1 mV
  either side of a decision threshold included; two runs give
  byte-identical bundles; and a netlist that cannot converge, a `$fatal`
  in the Verilog and a `$finish` between settled ticks end the run with
  their typed outcomes, neither child process left.

  The native runner puts both adapters behind two commands: `check`
  validates a manifest with bounded JSON diagnostics, and `run` couples
  Icarus Verilog and `ngspice` and publishes a trace bundle on success
  (#126, `check_is_standalone_and_its_diagnostics_are_bounded` and
  `run_publishes_repeatable_closed_loop_traces_and_counts` in
  [`cosim-bridge/tests/cli.rs`](cosim-bridge/tests/cli.rs)). Its report
  counts history replays, each of which costs the whole run so far;
  [`docs/notes/run-length-cost.md`](docs/notes/run-length-cost.md) records
  the variants measured, their conditions, and why replay batching still
  pauses at every landing (#142). An opt-in example closes a
  transistor-level SKY130 relaxation oscillator through a Verilog controller
  and compares it with a standalone `ngspice` run; it needs a local PDK and
  CI does not run it (#141,
  [`cosim-bridge/examples/sky130_relaxation/`](cosim-bridge/examples/sky130_relaxation/README.md)).

  No adapter exists for `iapyx` or `capsaicin`, and no issue for them.
  `cosim-bridge-wasm` binds manifests to an in-crate test plant for the browser
  workbench in [`site/`](site/); it is not one either.
- **Item 5, trace multiplexer: done.** `cosim_bridge::trace` records a
  coordinator run and writes a `(trace.vcd, trace.raw, summary.json)` bundle
  under a versioned sidecar schema (#35, closed), taking its signal names from
  the binder's table (#42).
  CI requires [the switched-RC trace comparison](cosim-bridge/tests/trace/wavequery.rs)
  with the external `wq` CLI from [wavequery at `b6fb5578fb1e06ee64b49f0f629a73aa075d37df`](https://github.com/2AMLogic/wavequery/commit/b6fb5578fb1e06ee64b49f0f629a73aa075d37df)
  (#160). It checks the signal declarations and sidecar counts, then compares
  the digital values and both node voltages with the recorders at every
  solution point, including every coordinator landing, for ASCII and binary
  rawfiles.

Limits to keep in mind when reading this state:

- The workspace is at version `0.0.0`
  ([`Cargo.toml`](Cargo.toml)); what makes a first release is open
  question 5 below.
- The differential checks CI exercises are the three switched-RC fixtures
  and the relaxation oscillator against `ngspice` (#82, #88), two
  bidirectional pins on a shared open-drain and tri-state node against
  `ngspice` (#110), the digital events of a hysteretic receiver behind the
  coordinator against Icarus Verilog (#85), and, since #108, a closed-loop
  SAR converter with its controller in Icarus Verilog and its plant in
  `ngspice`, against the closed form; the adapters' own files (#90, #91)
  check each against the closed form with a Rust stand-in on the other side.
  The other
  `cosim-bridge/tests/` files named under item 4 add their own comparisons. The rawfile
  read-back in `tests/trace.rs` runs on CI's `ngspice` but is not required
  there. [`docs/specs/`](docs/specs/README.md) holds no specification yet.
  A future spec-route pull request would add one there, with its source
  register in `docs/sources.md`
  ([`CONTRIBUTING.md` §The spec route](CONTRIBUTING.md#the-spec-route-for-copyleft-sources)).

## Now

- **Plan item 5, an external check of the trace bundle:** #160, in
  progress at this review, adds a required CI test that reads the published
  bundles through the `wavequery` command line and compares them with the
  recorder.

## Next

- **Plan item 4, the remaining adapters:** in-process and IPC adapters for
  `iapyx` and `capsaicin`. The black-box adapters are #90 (Icarus Verilog)
  and #91 (`ngspice`). The others have no issue yet, and their scope and
  order are open question 2 below.
  Interchange formats are to be coordinated with the sibling projects rather
  than invented here
  ([`CLAUDE.md` §Rules for this repo](CLAUDE.md#rules-for-this-repo),
  "Siblings first").

## Later

Nothing is scheduled after plan item 4. Open question 3 below decides whether
the `ngspice` rawfile read-back joins the required differential gates.

## Blocked and waiting

Nothing. #1, #3, #7 and #9 have closed with their blockers.

## Not planned

Only what the repository already rules out:

- **Copying or translating from another EDA tool.** No code, comments,
  grammars, lookup tables, error messages or test fixtures. Copyleft sources
  are run as external black-box programs, and read only through the spec route
  ([`CONTRIBUTING.md`](CONTRIBUTING.md)).
- **Non-permissive dependencies.** `deny.toml` admits permissive licences only.
- **Unmeasured performance claims.** Every speed or accuracy claim must cite
  the benchmark, hardware, reference version and reproducing command
  ([`CLAUDE.md`](CLAUDE.md)). The one benchmark is of run time against run
  length ([`docs/notes/run-length-cost.md`](docs/notes/run-length-cost.md)).
- **Unbounded or non-deterministic report output.** Query and report surfaces
  must emit deterministic JSON with explicit pagination or truncation bounds
  ([`CLAUDE.md`](CLAUDE.md)). The native runner applies these bounds to its
  manifest, binding and simulator reports.
- **Duplicate ad-hoc interchange schemas** where a sibling project already
  defines one ([`CLAUDE.md`](CLAUDE.md), "Siblings first").

## Open direction questions

1. Settled for now: #1 closed on a conservative lockstep coordinator (#7), and checkpoint rollback stays optional for an engine that offers it. If the README's broader rollback goal is still wanted, it needs its own issue.
2. Plan item 4: the black-box adapters are Icarus Verilog (#90) and `ngspice` (#91). Which of `iapyx` and `capsaicin` comes first, in-process or IPC?
3. Settled by #82, #85 and #88: CI builds the pinned ngspice-47 from its release tarball, installs `iverilog`, and requires the three switched-RC comparisons and the relaxation oscillator's against the former and the receiver comparison against the latter, so both oracles the README names run as required gates. #88 moved CI to the oscillator's pin, ngspice-47, rather than the pin to the distribution's ngspice-42, which chatters on that deck. Still open: whether the rawfile read-back in `tests/trace.rs` becomes required too.
4. Settled for the [native runner](README.md#command-line-runner) in #126. With both black-box adapters in place, `cosim-bridge check` validates a partition manifest and `cosim-bridge run` runs it through Icarus Verilog and ngspice and publishes the trace bundle. The decision covers these two commands.
5. The workspace is at version `0.0.0`. What state of the plan constitutes a first published release?
