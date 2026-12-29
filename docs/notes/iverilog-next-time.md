# Can the parked Icarus adapter learn its next event time?

In Icarus 12.0 and 13.0, `cbNextSimTime` fires when `vvp` **enters** the next
time slot. The coordinator needs that tick while the child is still at the
previous slot so it can advance the analog engine first. For example, if
the digital delay expires at tick 11, an analog crossing could require an
input batch at tick 3. Letting the child reach 11 to discover that delay
would put it past the point where it must accept the batch. The adapter
therefore continues to offer the next polling tick.

## Probe

Run from the repository root with Python 3, GNU `timeout`, a C compiler
and one Icarus installation's `iverilog`, `iverilog-vpi` and `vvp` on `PATH`.

```sh
python3 docs/notes/iverilog-next-time/probe.py
```

The testbench uses the adapter's timing module to apply a staged input batch
and wake the testbench at read-write synchronization. At that wakeup the
testbench arms one next-time callback, writes the settled output (`O`) and
ready tick (`R`), and parks in `$fgets`. The driver waits for `R` before
sending the next batch or releasing the child to run to completion. The
callback prints both its time argument and the current time read independently
with `vpi_get_time`. All ticks are femtoseconds.
[Probe files](iverilog-next-time/) · [IEEE Std 1800-2017, Verilog procedural interface](https://doi.org/10.1109/IEEESTD.2018.8299595)

## Observations

Measured on x86-64 Ubuntu 24.04 with Icarus 12.0 (Ubuntu package
`12.0-2build2`) and 13.0 (stable, `v13_0`). The 12.0 package is the one
installed on both x86-64 and arm64 in the [CI run for `31787b3`](https://github.com/2AMLogic/cosim-bridge/actions/runs/52491745642).

Each pair below is **callback time / current simulator time**. The output
`q` starts at 0. “None” means the released simulation ran to completion
without invoking the callback.

| Stimulus | Settled reply | Icarus 12.0 | Icarus 13.0 |
|---|---|---|---|
| Blocking assignment after `#11` | `q=0` at 0 | 0 / 11 | 11 / 11 |
| `#0 q = 1` | `q=1` at 0 | None | None |
| Immediate nonblocking assignment `q <= 1` | `q=1` at 0 | None | None |
| Delayed nonblocking assignment `q <= #7 1` | `q=0` at 0 | 0 / 7 | 7 / 7 |
| Input batch raises the pin at 3, scheduling `q <= #5 1` | `q=0` at 0 and 3 | 0 / 3, then 0 / 8 | 3 / 3, then 8 / 8 |
| Empty future queue | `q=0` at 0 | None | None |

For the `#11` delay both transcripts show `R 0`, then `RELEASE 0`, then
`NEXT` with `now=11`. The tick-3 input case also shows that a time slot
scheduled by the host itself triggers the callback. In the empty case the
parked reply is identical to the one with a pending delay. Neither release
provides a next-event tick at the point where the coordinator selects its
horizon.
