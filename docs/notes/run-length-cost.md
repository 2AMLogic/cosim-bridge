# Cost of run length

The ngspice adapter moves back to a crossing by replaying the whole committed
history (`cosim-bridge/src/ngspice.rs`). This note records what that costs on
one clocked loop, the [delta-sigma example](../../cosim-bridge/examples/delta_sigma/README.md).
It is a manual record, not a CI timing gate.

## Practical guide

On the heavily loaded host below, the `batched` prototype of the current
replay strategy ran the example in the following median times.

| Clocks | Wall time |
| --- | --- |
| 32 | about 1 s |
| 64 | about 4.6 s |
| 128 | about 25 s |
| 256 | about 5.2 min |

- **Keep a crossing-heavy run to a hundred or two clocks.** The last doubling
  took the median from 25 s to 309 s, a factor of 12. The longest measured
  run length was 256 clocks.
- **The cost comes from replays.** This loop makes 0.75 replays per clock. A
  circuit that crosses less often, per committed landing, replays less often.
- **Watch `replays`** in the `cosim-bridge run` report. Run a short stop time
  first, then double it and see how the wall time moves before asking for more.
- A quieter or faster host moves the absolute times. It does not remove the
  growth.

## Method

[`run-length-cost/measure.sh`](run-length-cost/measure.sh) runs the example
through `cosim-bridge run` with `stop_time` set for 32, 64, 128 and 256 clocks,
one run at a time, and compares `trace.vcd`, `trace.raw` and `summary.json` of
every binary byte for byte with those of the first. The script writes `NA`
in the replays column for binaries that predate that report field. Run lengths
up to 128 were timed three times and 256 twice. Every row, with the one-minute
load average at its start, is in [`run-length-cost/results.tsv`](run-length-cost/results.tsv).

Three engines were timed. They differ only in `cosim-bridge/src/ngspice.rs`:

| Name | Replay | `ngspice.rs` from |
| --- | --- | --- |
| `per-landing` | One exchange and one pause per committed landing (the engine before this note) | commit `2f0081d` |
| `batched` | Up to 64 landings per exchange, one pause per landing | commit `77de9d3` |
| `quiet-stops` | Experimental variant that skips pauses between source changes for up to 64 landings | commit `8f8915a` |

The rows were measured on commit `8f8915a`, so build from it. From the
repository root of a clean checkout:

```sh
git checkout 8f8915a
b=target/bins; mkdir -p $b
build() { cargo build --release --bin cosim-bridge && cp target/release/cosim-bridge $b/$1; }
build quiet-stops
git checkout 77de9d3 -- cosim-bridge/src/ngspice.rs && build batched
git checkout 2f0081d -- cosim-bridge/src/ngspice.rs && build per-landing
git checkout HEAD -- cosim-bridge/src/ngspice.rs
docs/notes/run-length-cost/measure.sh target/run-length \
    $b/per-landing $b/batched $b/quiet-stops
```

The recorded rows came from two invocations of the script, with
`REPEATS=3 CLOCKS="32 64 128"` and then `REPEATS=2 CLOCKS=256`.

**Host.** Intel Xeon Platinum 8488C, 16 logical CPUs, 30 GiB, a shared AWS
machine, Linux 7.0.0-1021-aws. ngspice-47 (KLU), Icarus Verilog 13.0, release
build. Measured on 2026-12-29.

**Load.** Other jobs kept the one-minute load average between 28 and 54, well
above the 16 CPUs, for the whole measurement. The runs waited for CPU time, so
the absolute times are pessimistic and the spread is wide. No idle-host
measurement was made.

## Results

The counts were the same for all three engines and every repeat.

| Clocks | Commits | Crossings | Replays |
| --- | --- | --- | --- |
| 32 | 89 | 24 | 24 |
| 64 | 177 | 48 | 48 |
| 128 | 353 | 96 | 96 |
| 256 | 705 | 192 | 192 |

Wall time in seconds, median (lowest to highest):

| Clocks | `per-landing` | `batched` | `quiet-stops` |
| --- | --- | --- | --- |
| 32 | 1.31 (1.06 to 1.32) | 0.91 (0.76 to 1.01) | 0.93 (0.79 to 1.05) |
| 64 | 5.75 (4.72 to 6.38) | 4.61 (3.57 to 4.67) | 3.24 (2.92 to 3.84) |
| 128 | 37.2 (33.4 to 52.0) | 25.3 (22.0 to 31.5) | 18.1 (15.6 to 20.4) |
| 256 | 623 (508 to 737) | 309 (272 to 347) | 202 (183 to 221) |

## Growth

The fit is ordinary least squares of `ln(seconds)` on `ln(clocks)` over every
row of an engine, giving `seconds = a * clocks^p`.

| Engine | `p` | `a` | Exponent of each doubling, from medians |
| --- | --- | --- | --- |
| `per-landing` | 2.91 | 3.9e-5 | 2.13, 2.69, 4.06 |
| `batched` | 2.75 | 5.5e-5 | 2.34, 2.46, 3.61 |
| `quiet-stops` | 2.52 | 1.2e-4 | 1.80, 2.49, 3.48 |

The local exponent rises with the run length. For `batched`, the fitted
line predicts 223 s at 256 clocks, where the measured median was 309 s.

Replays grow in proportion to the clocks and each one re-solves a history that
grows in proportion to them, so at least quadratic growth is expected. The
excess is larger than that accounts for. Its cause was not profiled.

## What was tried

**Fewer exchanges per replay** (`batched`). The adapter sends up to 64
landings in one exchange and the child pauses at every committed tick. This
strategy was faster than `per-landing` at every measured length, by a factor
of 2 at 256 clocks. The current implementation applies the configured timeout
to the whole exchange. The timings above come from the prototype at `77de9d3`.

**Fewer pauses per replay** (`quiet-stops`). This experiment replaced quiet
pauses with non-interrupting time stops. It was about as fast as `batched` at
32 clocks and about 1.4 to 1.5 times as fast from 64 on. We discarded it
because it changed the analog trace near a source corner.

### Accuracy

The bundles of all three engines were byte-identical in every run above. In
addition, a temporary instrumented build replayed twice at each replay of the
test suite, once per landing and once with `quiet-stops`, and compared the
binary data of the two ngspice plots, which holds every solved point and not
only the last. Of 439 replays, 438 were identical. The other belongs to
`a_replay_that_changes_the_committed_solution_is_an_error`, whose netlist is
written not to repeat itself, and it differed in the same way between two
per-landing replays.

The [source-corner regression](../../cosim-bridge/tests/ngspice_engine.rs)
places a PWL corner 1 fs after a quiet landing. An internal capacitor first
affects the observed voltage after 40 ps. With `quiet-stops`, the endpoint
check passed at 30 ps and the trace diverged at 45 ps. The regression compares
the voltage bits at every commit with a second child advanced one landing at a
time, including the crossing tick.

Not tried: shorter proposals near an expected crossing, and keeping ngspice
state so that no replay is needed.
