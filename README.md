# cosim-bridge

A from-scratch, MIT-licensed Rust mixed-signal cosimulation boundary scheduler and electrical/logic connect-module engine bridging event-driven RTL simulation ([iapyx](https://github.com/2AMLogic/iapyx)) and continuous-time analog SPICE simulation ([capsaicin](https://github.com/2AMLogic/capsaicin)).

**Status: early implementation.** The Cargo workspace includes a four-state
logic-to-electrical driver with continuous Thevenin ramps and breakpoint requests,
a supply-referenced electrical-to-logic receiver, a bidirectional module for
open-drain and tri-state connections, a deterministic synchronization
coordinator over digital and analog engine traits, a trace recorder that
writes a time-aligned VCD, SPICE rawfile and run-metadata sidecar, and a
TOML/JSON partition manifest parser with an electrical-rule validator. A binder
(`cosim_bridge::boundary`) turns an accepted manifest into the connect modules
of a working boundary, checked against the digital ports and analog nodes of a
run. Two simulator adapters are in. `cosim_bridge::iverilog` runs a Verilog
design in Icarus Verilog as the digital engine, compiling a testbench around it
and exchanging commands and replies with a separate `vvp` process over pipes,
on a polling lattice that keeps the coordinator from stepping past an output
change; it uses a system C compiler to build the timing callback loaded by
`vvp`. `cosim_bridge::ngspice` runs an external `ngspice` child over pipes as
the live analog engine
([feasibility note](docs/notes/ngspice-pipe-feasibility.md)). The two run
together under the coordinator:
[`cosim-bridge/tests/both_engines.rs`](cosim-bridge/tests/both_engines.rs)
closes a SAR converter's loop with its controller in Verilog and its plant
in a SPICE netlist, holds it to the closed form at every committed tick,
and runs both engines' failures to their typed outcomes. The `iapyx` and
`capsaicin` adapters are planned.

The workspace also holds `cosim-bridge-wasm`, an unpublished WASI runner that
drives an in-crate test plant for the browser workbench in [`site/`](site/).

See [WORK_PLAN.md](WORK_PLAN.md) for the backlog snapshot and
[WORK_LOG.md](WORK_LOG.md) for completed work.

## Why build this

Mixed-signal blocks — PLLs, SAR and sigma-delta ADCs, USB/Ethernet/SerDes PHYs, switched-mode power converters, and digitally calibrated analog loops — fail most often at the digital/analog boundary (polarity inversions, register-map scaling, startup deadlocks, clock-domain handshakes). `cosim-bridge` provides a deterministic Rust time-synchronization kernel and parameterized connect modules (`L2E`, `E2L`, bidirectional Thevenin) without hand-stitched ad-hoc testbenches.

## The plan

1. **Licence gate and trait-abstracted mixed-signal synchronization kernel.** Lockstep and speculative-rollback event/continuous-time horizon coordinator verified against analytical switched-RC circuits.
2. **Parameterized connect modules (`L2E`, `E2L`, `Bidir`).** Four-state (`0`/`1`/`X`/`Z`) logic-to-electrical trapezoidal driver with finite `Rout`/`Cout`, dual-threshold hysteresis electrical-to-logic slicer with glitch/`X`-window filtering, and analog breakpoint requests.
3. **Partition manifest and net-boundary binder.** Declarative JSON/TOML boundary mapping connecting digital module ports, supply domains (`VDD`/`VSS`), and analog subcircuit terminals with electrical rule checks.
4. **In-process and IPC adapters for `iapyx` and `capsaicin` (plus black-box external simulator adapters).** Run digital calibration loops against transistor-level or real-number analog plants.
5. **Time-aligned trace multiplexer.** Emit synchronized VCD + SPICE `.raw` bundles inspectable in one query via [wavequery](https://github.com/2AMLogic/wavequery).

## Correctness

Every module is tested against analytical / synthetic cases with known exact
answers and differentially checked against Analytical switched-RC/mixed-signal closed forms plus external black-box `ngspice` and Icarus Verilog runs — sharing zero
oracle source code.

## Licence

MIT. See [`LICENSE`](LICENSE) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
