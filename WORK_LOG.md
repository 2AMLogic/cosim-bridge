# Work Log

Chronological record of completed work in this repository, maintained by the Guide role.

Entries are grouped by date, newest first. Each entry references the merged PR or closed issue.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

## Archives

## Entries

### 2026-12-28

- **PR #89**: test(relaxation-oscillator): require the pinned ngspice-47 comparison in CI
- **Issue #88** (closed): Run the relaxation-oscillator check against its pinned ngspice in CI

### 2026-12-27

- **PR #86**: test(iverilog): compare a coupled run's digital events with Icarus Verilog
- **PR #83**: test(switched-rc): check the three fixtures against ngspice in CI
- **Issue #85** (closed): Compare a coupled run with Icarus Verilog as the digital side
- **Issue #82** (closed): Check the switched-RC co-simulation against ngspice in CI

### 2026-12-26

- **PR #81**: refactor(boundary): route sampling and stamping by the signal tables
- **Issue #80** (closed): Use Boundary signal tables for node and supply routing
- **PR #78**: refactor(boundary): read port direction and width from the binder's own port list
- **PR #76**: refactor(site): define each workbench preset manifest once
- **PR #75**: refactor(wasm): enqueue the rail-ringing X stimulus once
- **PR #72**: feat: end co-simulation on digital finish or analog failure
- **Issue #77** (closed): Read port metadata directly from the boundary binder input
- **Issue #74** (closed): Generate the workbench preset manifests from one definition instead of hand-writing TOML and JSON twice
- **Issue #73** (closed): Remove redundant X-policy branch from the rail-ringing stimulus
- **Issue #53** (closed): Let an engine finish or fail a co-simulation run with a typed outcome

### 2026-12-25

- **PR #71**: refactor(wasm): use manifest::Report for all ERC responses
- **PR #70**: refactor(wasm): bind manifests with cosim_bridge::boundary, not a second binder
- **PR #69**: Report threshold jumps at breakpoints and after a digital settle
- **Issue #60** (closed): Simplify cosim-bridge-wasm: use manifest::Report for erc_report and drop EmptyErcReport and ErcOutcome
- **Issue #59** (closed): Simplify cosim-bridge-wasm: bind manifests with cosim_bridge::boundary instead of a second hand-written binder
- **Issue #52** (closed): Report threshold jumps at breakpoints and after a digital settle, as the co-simulation contract specifies
- **PR #66**: feat: read precision, power-on values and run limits from the manifest (#56)
- **Issue #56** (closed): Read precision, power-on values and run limits from the manifest, and check times against the grid
- **PR #63**: Express a comparator: equal thresholds, reference nodes and receiver delay
- **PR #65**: Remove cosim-bridge-wasm response members the workbench no longer reads
- **Issue #55** (closed): Support the contract's comparator receiver: equal thresholds, a node-pair quantity and an output delay
- **Issue #62** (closed): Remove cosim-bridge-wasm response members the workbench no longer reads (summary_json, manifest_sha256, trace counts)
- **PR #58**: Drop the unread bindings summary from the cosim-bridge-wasm response
- **Issue #57** (closed): Remove the unread bindings summary from the cosim-bridge-wasm response

### 2026-12-24

- **PR #50**: Bind a validated manifest to connect modules and engine ports
- **PR #49**: Build workbench waveforms from the traces instead of re-parsing their files
- **Issue #42** (closed): Bind a validated manifest to connect modules and engine ports
- **Issue #47** (closed): Build workbench waveforms from the traces instead of re-parsing VCD and rawfile output in cosim-bridge-wasm
- **PR #46**: Settle once per tick on the precision grid and deliver crossings as one batch
- **PR #44**: Start a run from a consistent initial state
- **Issue #41** (closed): Align settling and crossing batches with the co-simulation contract
- **Issue #40** (closed): Start a run from a consistent initial state

### 2026-12-23

- **PR #36**: feat: add partition-boundary manifest parser and validator
- **Issue #34** (closed): Add declarative partition-boundary manifest parser and electrical-rule validator
- **Issue #3** (closed): Add declarative partition-boundary manifest validator and synchronized VCD + SPICE .raw trace recorder

### 2026-12-22

- **PR #37**: feat: add synchronized VCD and SPICE rawfile trace recorder
- **PR #32**: feat: commit analog timer wakeups in the coordinator horizon
- **PR #31**: test: verify scheduler timing with three switched-RC circuits
- **PR #30**: fix: reject negative times before rounding in commit_tick
- **PR #17**: Bump Repo Skills 0.29.27 -> 0.29.29
- **PR #28**: feat: add deterministic mixed-signal synchronization coordinator
- **Issue #35** (closed): Add synchronized VCD + SPICE .raw trace recorder with run-metadata sidecar
- **Issue #23** (closed): Deliver receiver timer expiries to digital feedback before the scheduler advances past them
- **Issue #1** (closed): Add licence gate and deterministic mixed-signal event/continuous-time synchronization scheduler with switched-RC oracle tests
- **Issue #9** (closed): Verify mixed-signal scheduler with switched-RC analytical oracle circuits
- **Issue #29** (closed): Reject negative fractional times in scheduler commit_tick
- **Issue #7** (closed): Implement deterministic mixed-signal synchronization engine traits and coordinator

### 2026-12-21

- **PR #26**: refactor: track the E2L receiver's pending transition with one timer
- **PR #24**: fix: resolve E2L threshold endpoints exactly at the supply rails
- **PR #21**: docs: write the roadmap
- **PR #19**: feat: add bidirectional open-drain and tri-state connect module
- **PR #18**: feat: add supply-referenced electrical-to-logic receiver
- **Issue #25** (closed): Represent the E2L receiver’s pending transition with one timer
- **Issue #22** (closed): Resolve a 100% E2L threshold exactly at the high supply rail
- **Issue #8** (closed): Implement Bidir open-drain and tri-state electrical boundary resolution
- **Issue #6** (closed): Implement supply-referenced E2L hysteresis, X grace and inertial filtering
- **Issue #2** (closed): Implement parameterized L2E, E2L, and bidirectional Thevenin connect modules for 4-state digital / electrical boundaries

### 2026-12-19

- **PR #11**: chore: add licence gate with permissive-only dependency allowlist
- **Issue #5** (closed): Enforce permissive dependency licences and clean-room spec-route isolation in CI

- **PR #10**: feat: add four-state logic-to-electrical driver
- **Issue #4** (closed): Implement four-state L2E driver with continuous Thevenin ramps and breakpoints
