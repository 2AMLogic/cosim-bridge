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

## Quick start

The example is a relaxation oscillator closed through both simulators: a
Verilog inverter charges and discharges a capacitor in a SPICE netlist, and a
receiver with hysteresis on that capacitor switches the inverter.

You need, on your `PATH`:

- a Rust toolchain (`cargo`);
- `ngspice` (CI uses ngspice 47; [`scripts/install-ngspice.sh`](scripts/install-ngspice.sh)
  builds it from its release tarball);
- Icarus Verilog (`iverilog` and `vvp`);
- a C compiler, `cc` or the one `CC` names, which the Icarus adapter uses to
  build the timing callback that `vvp` loads.

From the repository root:

```sh
cargo run --example relaxation_oscillator
```

It writes `trace.vcd`, `trace.raw` and the run metadata `summary.json` to
`target/relaxation_oscillator/` (or to a directory given after `--`), then
compares the oscillator's period with its closed form,
`2 R C ln 2` for thresholds at one and two thirds of the supply. It exits
nonzero if the two differ by more than 0.5 %, or if a program is missing.

To adapt it, copy the files in
[`cosim-bridge/examples/relaxation_oscillator/`](cosim-bridge/examples/relaxation_oscillator):

| File | Contents |
| --- | --- |
| `oscillator.v` | the digital design |
| `plant.cir` | the analog netlist |
| `manifest.toml` | which port meets which node, the drivers and receivers, the grid and stop time |
| `main.rs` | binding, both engines, the coordinator, the trace bundle and the check |

## Command-line runner

From the workspace root, validate a partition manifest or run the oscillator
through both simulators with the native binary.

```sh
cargo build --bin cosim-bridge
example=cosim-bridge/examples/relaxation_oscillator
target/debug/cosim-bridge check "$example/manifest.toml"
target/debug/cosim-bridge run "$example/manifest.toml" \
    --inventory "$example/inventory.json" --top oscillator \
    --verilog "$example/oscillator.v" --spice "$example/plant.cir" \
    --out target/oscillator --max-step-fs 5000
```

Both commands select the parser by the UTF-8 manifest's `.toml` or `.json`
extension. `check` validates syntax and electrical rules using only the
manifest. For `run`, supply one `--verilog` per source in compilation order.
The runner resolves relative paths from the working directory.

### Binding and timing

Supply the top module's ports and the plant's nodes independently of the
manifest. The [example inventory](cosim-bridge/examples/relaxation_oscillator/inventory.json)
shows how to supply the two ordered arrays in JSON.

- `ports` contains objects with `name`, `direction` (`input`, `output` or
  `inout`, from the design's point of view) and positive integer `width`.
  Give every input and every port the manifest may bind. Use bare port names
  or names qualified with the generated instance `dut`.
- `nodes` contains SPICE node names as strings. They supply the binder's
  indices and the nodes the analog adapter observes.

The binder checks names, directions, slices and widths against this inventory,
and reports unbound inputs. Icarus elaborates the named top and bound port
connections, and ngspice reads the resulting circuit's node voltages.
Each `l2e` or `bidir` output must connect to a device in the supplied SPICE
deck or to ground (`0`). Names match case-insensitively after subcircuit
expansion, so an internal node can be bound as `x1.out`. A misspelled
output fails before the first solve with `ngspice_unknown_node`, even if
the inventory repeats the spelling. For an intentionally unloaded output
or a pure driver-to-receiver loopback, add a device on the node, such as
a large resistor to ground. Unused supply rails may be omitted from the deck.

Manifest times are multiples of `timescale`, converted to integer femtoseconds.
The coordinator and ngspice use the same `stop_time`. A clean Verilog finish
at a settled tick can end a run earlier. Icarus polls at the manifest's
`precision`. Its next-time callback fires when the simulator enters a new
time slot. See the [Icarus timing probe](docs/notes/iverilog-next-time.md).
The maximum ngspice transient step defaults to the same interval. Override
it with `--max-step-fs N` in positive integer femtoseconds. The
Icarus adapter allows 30 seconds for compilation and 30 seconds per exchange.
The ngspice exchange timeout is 60 seconds, with 5 seconds for shutdown after
a successful run. Programs are resolved on `PATH` as `iverilog`, `vvp`,
`ngspice` and `cc` (or the executable named by `CC`).

The Icarus adapter requires at least one bound bit. A design may have no bound
output: a Verilog monitor that observes the netlist through `e2l` receivers
and drives nothing, whose trace holds only its inputs. (`check` also accepts a
manifest with no bindings, which `run` rejects.) The adapter rejects an output
change between polling ticks. It runs an `inout` port bound with `direction =
"bidir"` when each bit of its net has at most one driver, of default strength,
and refuses other `inout` nets. The ngspice adapter owns the transient
analysis, so a deck may not hold its own analysis or control block, or use
names reserved for generated sources.

A deck may use `.include FILE` and `.lib FILE SECTION`. When the manifest
binds an output, a relative path in the
`--spice` deck is resolved from that deck's directory, and one in an included
file from that file's directory, whatever the working directory. With only
`e2l` bindings the deck goes to ngspice as it is, and ngspice resolves these
directives itself: a relative path in the deck is not taken from the deck's
directory, so run from that directory or use absolute paths. The
[Icarus](cosim-bridge/src/iverilog.rs) and
[ngspice](cosim-bridge/src/ngspice.rs) module docs detail the limits.

For a foundry model library, see the opt-in
[SKY130 example](cosim-bridge/examples/sky130_relaxation/README.md), which also
shows how to set the ngspice compatibility mode such a library needs.

### Supply-relative driver levels

A driver's `v_low` and `v_high` (an `l2e` profile, or the `driver` of a
`bidir` one) can follow the supply of the binding's domain, as receiver
thresholds can:

```toml
[profiles.driver]
kind = "l2e"
v_low = { supply_relative = 0.0 }   # VSS + 0.0 * (VDD - VSS)
v_high = { supply_relative = 1.0 }  # VSS + 1.0 * (VDD - VSS)
```

JSON writes `{"supply_relative": 1.0}`. A number, or `{ fixed = .. }`, stays a
fixed voltage. Each coefficient lies in `[0, 1]` and `v_low` is below
`v_high`. Both levels must be of one kind; a mixed fixed and relative pair is
refused. These errors are `invalid_parameter` at the offending field (both
kinds of ordering and mixing errors at `v_high`).

The native run takes the rails from the solved `vdd_net` and `vss_net`, at
the operating point and throughout the transient, so a held output moves with
its supply. Logic ramps, `x` policies and the open-drain release through
`r_off` act on the coefficients, so they follow the moving levels too.

**By default the driver is an ideal rail-sensing source. It draws no current
from the solved rails**: its output current returns to ground (`0`). Set
`rail_current` to have the outputs load the supply:

```toml
rail_current = true   # in the same table; JSON: "rail_current": true
```

The output current is then split by its direction. Current out of the pin is
drawn from `vdd_net`; current into the pin returns to `vss_net`; and `c_load`
sits between the pin and `vss_net`. This holds for `0`, `1`, every `x` policy,
`z` and every instant of a ramp. No current passes from `vdd_net` to `vss_net`
through a driver, so an unloaded output draws nothing, and on still rails one
full cycle takes `C*dV` of charge from the supply. A fixed-level driver that
has the key is refused with `invalid_parameter` at `rail_current`.

The model still leaves out crowbar (short-circuit) current, pre-driver and
gate-charge current, leakage and rail clamps. Current into a pin goes to
`vss_net` even while the pin is driven high, so there is **no backfeed into
the upper rail**, whether from an external source above it or from a charged
load on a collapsing supply. Do not read supply current from such a run as a
real output stage's power. The
[ngspice module docs](cosim-bridge/src/ngspice.rs) give the generated sources.

A run fails, and publishes no trace bundle, with `ngspice_unknown_node` when
the circuit has no `vdd_net` or `vss_net` of a domain with such a driver, and
with `ngspice_invalid_rails` when `VDD` is not above `VSS` (or either is not
finite) at the operating point or at any later solved point. Fixed-level
drivers do not read the rails, which need not exist. The browser workbench
does not support supply-relative drivers and says so.

In the library, such a driver's stamps need the rails:
`L2eDriver::stamp_on`, or `Boundary::stamps_at_rails` with
`initialize_drivers` and `drive_outputs`.

### Reports and exit status

On **exit 0**, stdout contains one JSON line with `schema` equal to
`cosim-bridge/cli/1`, `status` equal to `ok`, and `command` equal to
`check` or `run`. A successful `run` publishes `trace.vcd`, `trace.raw` and
`summary.json` in `--out` and includes these fields on stdout.

| Field | Meaning |
| --- | --- |
| `commits`, `crossings`, `initial_solves` | Number of committed advances, commits at comparator crossings, and solves at tick zero |
| `replays` | Times the ngspice adapter re-enacted the committed history from tick zero to move back to a crossing or past a dropped stop. Not one per crossing: a crossing the child already stands on costs none, and one landing can cost several. Each replay costs the whole history so far ([run length](docs/notes/run-length-cost.md)) |
| `step_count`, `breakpoint_count` | Analog advances that moved time and were kept, and distinct breakpoint ticks requested |
| `change_count` | Digital VCD changes after the initial values |
| `final_fs`, `stop_reason` | Final tick in femtoseconds and either `stop_tick` or `design_finished` |

On **exit 1**, stdout contains the same `schema`, `status` equal to `error`,
and a `diagnostics` array. Each entry has a stable `code`, a `path` (empty
for a whole-document or simulator failure), and a human-readable `message`.
Manifest and binding errors are sorted and deduplicated before applying
`max_diagnostics` (100). `total` includes all distinct findings, and
`truncated` is true when the list omits entries. A setup, simulation or trace
failure has one diagnostic. Examples include `unknown_port`, `unknown_node`,
`ngspice_unsupported_deck_line`, `ngspice_convergence` and `vvp_exited`.
A failed simulation publishes no files.

Each diagnostic path and message is capped at 1,024 UTF-8 bytes before JSON
escaping, including a trailing `…` when shortened. Raw compiler or simulator
transcripts, which can contain temporary paths or solver timings, appear only
on stderr. The CLI keeps the last 1,024 UTF-8 bytes of the diagnostic,
including a leading `…` when shortened, then writes a newline.
This keeps stdout repeatable even for a noisy child.

On **exit 2**, invocation and file I/O errors (including reading a source or
an included SPICE file, using the temporary directory for Icarus, or writing
the bundle) give a diagnostic on stderr. Run `cosim-bridge --help`
for the command syntax.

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
