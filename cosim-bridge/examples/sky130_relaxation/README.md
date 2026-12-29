# SKY130 relaxation oscillator

A Verilog controller closed around a transistor-level SKY130 circuit through
`cosim-bridge run`, checked against `ngspice` on its own. It is opt-in: it
needs a local PDK and is not run by CI. No PDK file is part of this
repository.

`controller.v` drives the gate of a CMOS stage (one `pfet_01v8`, one
`nfet_01v8`) that charges and discharges a capacitor through a resistor. A
receiver with thresholds at 0.6 V and 1.2 V reads the capacitor back to the
controller, which switches the gate on each change of that reading.

## Run

You need `ngspice`, `iverilog`, `vvp`, a C compiler, Python 3.11 or later,
`cargo`, and a SKY130 PDK as installed by open_pdks. From the repository root:

```sh
python3 cosim-bridge/examples/sky130_relaxation/run.py --pdk /path/to/sky130A
```

`--pdk` (default `$SKY130_PDK`) is the directory holding
`libs.tech/ngspice/sky130.lib.spice`. Without that file the script prints
`SKIP:` and exits 0, having verified nothing. With it, any failed run or check
exits 1. `--corner` selects the library section (default `tt`), `--out` the
output directory (default `target/sky130_relaxation`), and `--cosim-bridge` a
binary to use in place of `cargo build`.

The script writes `circuit.cir` from `circuit.cir.in`, whose
`.lib <file> <section>` line selects the corner, and then:

1. runs `cosim-bridge run` twice and requires byte-identical `trace.vcd`,
   `trace.raw` and `summary.json`;
2. runs the same deck in batch `ngspice`, which reads the library with its own
   `.lib`, driven by the controller outputs recorded in `trace.vcd`;
3. compares `v(out)` at every committed tick;
4. runs the case a third time to count replays, and requires the same bundle.

`report.json` in the output directory holds the measurements, elapsed times
included, outside the bundles.

## What the comparison holds equal

- **Drive.** The driver of `manifest.toml` has equal 100 Ω output resistances
  and no load capacitance, so it is a voltage source behind a resistor. A
  controller output recorded at tick `t` leaves that source at its old voltage
  at `t` and ramps it linearly to the new one over 200 ps (`t_rise`,
  `t_fall`). Both runs start at tick zero from the operating point, with
  `.ic v(out)=0` and no `uic`.
- **Parameters.** Both runs read one deck text: the supplies, devices, passive
  values and `.options reltol=1e-5`.
- **Time.** Tick `n` is `n` fs in both runs. The co-simulation steps at most
  50 ps and the standalone run at most 10 ps, and the latter is interpolated
  linearly at each committed tick. The trace holds the incoming value at a
  jump, and the replayed source also still has its old value there.
- **Tolerance.** 1 mV on `v(out)`, which moves at up to about 0.4 V/ns, so an
  alignment error of a few picoseconds fails. The check also fails on a
  missing committed tick, a standalone run that does not cover them all, or a
  value that is not finite.

The comparison is between two uses of one simulator. It checks the bridge's
library expansion, drive, replay and trace, not the SKY130 models.

## ngspice settings the library needs

The library is read only in ngspice's compatibility mode `hsa`, which must be
set before the circuit is loaded. `cosim-bridge run` starts `ngspice -n`, which
skips `.spiceinit`, so the script points `SPICE_SCRIPTS` at this directory,
whose `spinit` takes the place of the installed one. XSPICE code models and
OSDI devices that the installed `spinit` loads are therefore not available.

## Recorded run

| | |
| --- | --- |
| Command | `python3 cosim-bridge/examples/sky130_relaxation/run.py --pdk ~/.ciel/sky130A` |
| PDK | open_pdks `f6eeac7dad085ffcc829ccfd721f7b4ce39edcf7` (`sky130_fd_pr` `403964dc7f9cca5ec1a8cc7b4f2a6f532b781676`), corner `tt` |
| Tools | ngspice-47, Icarus Verilog 13.0, debug build of `cosim-bridge` |
| Hardware | Intel Xeon Platinum 8488C, 16 logical CPUs, 30 GiB, Linux 7.0, shared with other work |
| Elapsed, per `cosim-bridge run` | 25.0 s and 30.1 s; the whole script, 1 min 44 s |
| Commits, crossings | 614, 14 |
| Engine replays | 15 |
| Committed ticks checked | 615 |
| Maximum absolute error of `v(out)` | 105 µV |

The CLI does not report replays. The count is the number of `destroy all`
commands the engine sent in the third run, taken by a wrapper ahead of
`ngspice` on `PATH`. The engine sends that command once per replay, where
`NgspiceEngine::statistics().replays` is counted, and nowhere else.
