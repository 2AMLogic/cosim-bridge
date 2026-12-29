# Feasibility: an `ngspice` child as the live analog engine

Measured on 2026-12-28 with the pinned ngspice-47 (the release CI builds
with `scripts/install-ngspice.sh`, KLU and XSPICE on), on x86-64 Ubuntu
24.04, against `main` at `db93e01`. Issue #91 asked whether a user's SPICE
netlist can serve as the live analog side of the coordinator through one
external process, and set a gate: the child must be able to leave its
solution at the first crossing's committed tick and take feedback there,
or the adapter is not built. It can, by replay, and the adapter is
`cosim_bridge::ngspice`.

Everything below is black-box: the child was driven over pipes and its
printed answers were read. Its source was not opened
([`CONTRIBUTING.md`](../../CONTRIBUTING.md)). The decks and the transcript
are in [`ngspice-pipe/`](ngspice-pipe/): `docs/notes/ngspice-pipe/probe.sh`
reproduces the numbers with the `ngspice` on the path, and
`cargo test -p cosim-bridge --test ngspice_engine -- --nocapture` runs the
same measurements through the engine.

## The probe circuit

One capacitor driven through a resistance, the circuit of the issue's
curator probe: `Vdrive in 0 0`, `R1 in out 1k`, `C1 out 0 1p ic=0`, so
`tau = RC = 1 ns`. With the source stepping to 1 V at 1.003 ns the closed
form is `v = 1 - exp(-(t - 1.003 ns) / 1 ns)`: `v(2.007 ns) = 0.633589137478 V`
and `v` reaches 0.5 V at `1.003 ns + 1 ns ln 2 = 1.696147181 ns`. Two decks
differ in their maximum step, [`rc-10p.cir`](ngspice-pipe/rc-10p.cir) at
10 ps and [`rc-1p.cir`](ngspice-pipe/rc-1p.cir) at 1 ps.

The child is started as `ngspice -n -p`: no start-up file, pipe mode, in
which it flushes its output after every command and takes commands from
its input until `quit`. The engine loads the netlist with `circbyline`
commands instead of a deck file and reads values from `print` at
`numdgt=17`, which prints a double with enough digits to round-trip.

## Platforms

The measurements in this note are from x86-64. CI also runs the adapter's
tests on aarch64 (`ubuntu-24.04-arm`, the same release and configure
line). There the engine's first version timed out on its first exchange,
waiting for a line that was the sentinel and nothing else. The engine now
removes leading `ngspice N -> ` prompts from each line before reading it,
and the tests pass on that runner. That a prompt preceded the sentinel
there is inferred from this change fixing the hang; the raw bytes of the
aarch64 child were not captured. A timeout now carries what the child did
emit, an unterminated line included.

## What the child does

| Command | Observed |
|---|---|
| `stop when time = T`, `run` or `resume` | Lands on `T` exactly, to the precision of a double: `1.003n` is printed back as `1.00299999999999995e-09`, the double nearest to it. |
| `alter Vdrive dc=V` while paused | The source takes `V` at the next step; the paused point keeps the old value. An `alter` survives `run`. |
| `stop when v(out) ge X` | Fires at the child's first time point at or past `X`, up to one step late, with the solution there. |
| `step [n]` | Advances `n` of the child's own timesteps, of its choosing. |
| `stop after 1` | Stops at the first point of the transient, the operating point at tick zero. |
| `run` after a pause | Restarts the analysis from tick zero; the stops stay registered; `alter`ed values stay. |
| `destroy all` | Frees the plots; without it every `run` adds one. |
| `snsave` / `snload` | Do not restore the solution: after `snload` the vectors were empty and the altered source was back at its deck value. |
| `restart` | Not in this release. |

There is no way back inside one process. The snapshot commands are the
only candidates and do not do it.

## The measurements

### A time pause, a source update and a resume

`stop when time = 1.003n`, `run`, `alter Vdrive dc=1`, `stop when time =
2.007n`, `resume`:

| Maximum step | Pause | Resume | `v(out)` at 2.007 ns | Closed form | Error |
|---|---|---|---|---|---|
| 10 ps | 1.003 ns, exact | 2.007 ns, exact | 0.633591986876 V | 0.633589137478 V | +2.85 µV |
| 1 ps | 1.003 ns, exact | 2.007 ns, exact | 0.633589166254 V | 0.633589137478 V | +0.029 µV |

The error is the trapezoidal rule's, a hundredth at a tenth of the step,
as `h^2` predicts. The pause and the resume are exact to the tick.

### A threshold crossing that interrupts a proposed advance

`stop when v(out) ge 0.5` armed with a horizon of 5 ns, after the source
stepped at 1.003 ns:

| Maximum step | Point before | Landing | `v(out)` there | Closed form | Late by |
|---|---|---|---|---|---|
| 10 ps | 1.688 ns, 0.495912 V | 1.698 ns | 0.500928 V | 1.696147 ns | 1.853 ps |
| 1 ps | 1.6955 ns, 0.499676 V | 1.6965 ns | 0.501764 V | 1.696147 ns | 0.353 ps |

The child stops at its first point past the threshold, with the solution
there, not at the threshold. An interpolated timestamp paired with this
solution would report the crossing at 1.696147 ns while the analog side
stood up to one step past it, which the issue rules out.

### The landing at the crossing's tick, and the feedback there

The child cannot rewind, but a `run` restarts from tick zero with the
stops and the altered sources intact. So the engine replays: every source
back to its stamp of tick zero, `run` to the first committed tick, then
each committed tick in turn, with the source changes made at each. That
returns the child to the solution it had at the interval's start, bit for
bit: in the live runs below, every replay reproduced the values read at the
committed tick (`Statistics::replay_mismatches` is 0 in each). Then
`stop when time = 1696148f`, the tick the closed form rounds up to, and
`resume`:

| Maximum step | Landing | `v(out)` there | Closed form at the tick | Error |
|---|---|---|---|---|
| 10 ps | 1.696148 ns, exact | 0.500002996514 V | 0.500000409720 V | +2.59 µV |
| 1 ps | 1.696148 ns, exact | 0.500000436041 V | 0.500000409720 V | +0.026 µV |

The solution stands at the tick, to the solver's own error, and the
feedback is applied there: with the source returned to 0 V at the landing
and the run resumed one nanosecond, `v(out)` is 0.183939406 V at 10 ps and
0.183939867 V at 1 ps, against `v(landing) exp(-1)` of 0.183939871 V from
the closed form's landing voltage.

The engine does not land on the closed form's tick, though; it lands on the
tick its own solution crosses at, dated by linear interpolation between the
two points around it. Through the engine at a 10 ps step the proposal
landed late at 1.698 ns, the crossing dated to 1.696144 ns, 3.2 fs before
the closed form's time because the child's solution runs 2.6 µV ahead
there, and the engine landed at 1696144 fs with `v = 0.500001045 V`. At
1 ps it dated the crossing to 1696148 fs, the closed form's tick, with
`v = 0.500000436 V`. One nanosecond on, with the feedback applied at the
landing, the voltage was within 1.4e-6 V and 1.4e-8 V of the decay from the
landed voltage. **This passes the gate**: the tick is exact in the sense
the scheduler needs, the digital side reacts to the child's solution at a
tick the child is at, and the agreement with the closed form is a separate,
numerical matter bounded by the step settings.

## Limits

- **Short intervals.** A `stop when time = T` less than about `1.5e-4` of
  the maximum step after the child's current time is dropped without a
  word and the run goes on to its end. Measured: at a 10 ps step, 1 fs and
  1.2 fs are dropped and 1.5 fs is honoured; at 5 ps, 1 fs is honoured; at
  100 ps, 10 fs is dropped and 100 fs honoured; at 1 ns, 100 fs is dropped
  and 1 ps honoured. The threshold follows the maximum step, not `.tran`'s
  printing step, and `option tmax` after the run has started does not
  change it. The engine refuses such an interval with `IntervalTooShort`
  before proposing anything; [`min_interval_fs`](../../cosim-bridge/src/ngspice.rs)
  is the ceiling of `1.5e-4` of the step. A maximum step of 5 ps or less
  honours every interval of a femtosecond or more, and the tests use 5 ps
  for that reason.
- **Comparator resolution.** A comparator is evaluated at the child's time
  points, and a crossing is dated by interpolation between its two
  neighbouring points, in error by about `h^2 / (8 tau)`, under 1 fs in the
  probe. A comparator on a node the drive steps directly, through no
  capacitance, is seen at the first point after the step and dated up to
  one step late. A pulse shorter than a step can be missed altogether.
- **A source change is a step.** The source changes at the committed tick,
  after the point read there. On the `Drive` path a finite rise belongs in
  the netlist; the manifest path generates its drivers' ramps (below).
- **Operating point, not `uic`.** The engine writes the analysis line, with
  no `uic`, so the circuit starts from the operating point the stamps of
  tick zero give, the order section 4.5 of the co-simulation contract
  fixes. A netlist prescribes its initial energy with `.ic`.
- **On the `Drive` path a driver ramp belongs in the netlist.** The section 4.9 relaxation
  oscillator of
  [`relaxation_oscillator.rs`](../../cosim-bridge/tests/relaxation_oscillator.rs)
  has a driver that ramps over 1 ns. Live, the netlist follows the engine's
  ideal step at 1 V/ns (a behavioural current source limited to 1 mA into
  1 pF, with a 1 ps tail over the last 1 mV). At a 5 ps maximum step each
  measured period was 2.8 fs over the closed form's 819.2568 ns
  (`the_relaxation_oscillator_runs_live_in_ngspice`, held to 17.6 ps).
- **The drive is a plain DC source.** The engine reads the source back
  after each change and fails with `DriveRejected` when the circuit has no
  such source. A time function on that source (`PWL`, `PULSE`) would
  override the value set, which the read-back does not show.
- **Comparator chatter.** A comparator with no hysteresis (`low == high`)
  can re-arm on the threshold it has just landed on. A stop that then fires
  at the start point ends the run with `AnalogStoppedOutside`.
- **A replay mismatch is fatal.** A replay that does not reproduce the
  committed node voltages bit for bit (a random source in the netlist does
  this) fails with `ReplayMismatch` before any feedback is delivered.
- **Cost of a crossing.** A crossing costs a replay of the whole committed
  history unless the child already stands on its tick, so a run with many crossings costs
  quadratically or worse in its length ([measured](run-length-cost.md)). The live tests take under a second each on
  this host; nothing here is a performance claim.
- **One child, one engine.** Nothing is shared between engines, and a
  child's answers are read only up to a sentinel it echoes after each
  batch, so a child that hangs is caught by the timeout, never waited on
  for ever.
- **Generated drivers require a self-contained netlist.** See the manifest path below.

## The manifest path

`NgspiceEngine::from_manifest` binds the child to a
[`Boundary`](../../cosim-bridge/src/boundary.rs) instead of to one source
(issue #109). Every `l2e` or `bidir` bit of the output vector drives its node as a
Thevenin source. Two bits on one node act as parallel sources. For a
driver without ramps, the adapter generates a voltage source `Vcb<i>`
from an internal node `cbn<i>` to ground and a series resistor `Rcb<i>`
from `cbn<i>` to the bound node. The first initialisation sets every
source and resistance to its driver's stamp before the first solve, and
each update `alter`s the ones whose stamp moved and reads them back: `0` and `1` through the driven
resistances, `z` as `v_low` through the finite `r_off`, and `x` by the
profile's policy. Every receiver on a single node with fixed thresholds is
a `stop when` on its node at those thresholds, with a comparator's rise `gt` where the
`Drive` path's is `ge`, since a receiver with one threshold reads low at
equality. A strict rise lands strictly after the interpolated equality
time, with replay checking the rise when the candidate tick precedes the
proposal's observed rise. A replay re-enacts every landing's voltage and
resistance changes. Ground (`0`) has a constant 0 V sample column and can
serve as a receiver input.

That a resistance takes a new value while the child stands paused was the
issue's probe, on this release: `alter Rdrive resistance=2k` between a
pause at 1.003 ns and the resume to 2.007 ns gave `v(out) = 0.39468119491778381 V`
against the closed form's `0.39468118935377583 V`, where keeping 1 kOhm
gives `0.6335891662542239 V`. Through the engine, at a 5 ps maximum step
(`cargo test -p cosim-bridge --test ngspice_engine -- --nocapture`, the
same host and release as above):

| Case | Voltages | Crossings | Replays |
|---|---|---|---|
| Two switched RC nodes, time constants 2 ns and 3 ns with the driver's 1 kOhm, on at 1 ns and off at 4 ns and 6 ns, a comparator on one and a band receiver on the other, through the coordinator | 9 trace points, capacitors and pins, within 1.6e-7 V | 4 input batches within 2.6 fs | 4, none mismatching |
| Two drivers of 1 kOhm and 3 kOhm on one node with 1 pF, through `0`, `1`, `z` and a mid-rail `x` on each | every sample within 9.6e-7 V | the rise at 2604352 fs against 2604350.9 fs, after both drivers had changed; the fall at 5096630 fs against 5096627.0 fs, after four changes | 2, none mismatching |
| A node released through 1 GOhm into 0.1 fF, a time constant of 100 ns, from a driver of 100 MOhm | 0.818730753 V at 21 ns against 0.818730753 V, `exp(-0.2)`; 0.005517 V at 71 ns after a drive to 0 V, against 0.005517 V | 11536052 fs against 11536051.6 fs | 1, none mismatching |

The X policies read as the driver's own numbers through a 1 kOhm load: a
mid-rail `x` on a driver of 1 kOhm and 3 kOhm is the midpoint of the
conductances, 1.5 kOhm, and gives 0.2 V where `1` gives 0.25 V; a held `x`
keeps the voltage it had; an `x` under the fault policy is a typed fault
naming the binding, at the initialisation and at a later update, and
nothing else in the vector is applied.

A nonzero `c_load` (#118) is a generated capacitor `Ccb<i>` from the bound
node to ground; zero adds none. A driver with `t_rise` or `t_fall` (#118)
is not the source and resistor above but one behavioural current source
`Bcb<i>`, `g (v(node) - s) - j`, over three piecewise linear sources
`Vcb<i>s`, `Vcb<i>g` and `Vcb<i>j` that each update `alter`s at the paused
tick (`alter @Vcb0g[pwl] = [ t0 g0 t1 g1 ]`), so that the source voltage and
the conductance are linear over the ramp as the connect module has them.
Each ramp's end is a wakeup of the engine, so the child is stopped there;
an end within `min_interval_fs` of the committed tick is
`IntervalTooShort`.

Two observations fixed that form. With the ramp written as a function of
`time` and `alter`ed DC constants, the child's first solve after the
`alter` was in error: a conductance from 1/3000 S to 1 GOhm over 1 ns into
1 pF and 2 kOhm was 4.1e-4 V off 250 ps after the change at a 5 ps
maximum step and 8.1e-5 V at 1 ps, where continuous `PWL` controls gave
1.4e-6 V and 5.6e-8 V. A step of the conductance together with the source
voltage showed the same (7.8e-4 V at 5 ps), so `s` is never stepped and `j`
carries the offset a voltage step leaves. A source `alter`ed at tick zero,
before the child's first step, was also seen to charge a capacitor at once;
the coordinator makes no such change, and a direct caller of
`try_apply_outputs` at tick zero can.

Bidirectional bindings can share a node. Each pin contributes its own
driver stamp and load capacitance. Each receiver observes the solved
voltage using its own thresholds and timers. An open-drain high intent
releases the pin, so it can read low while a peer is pulling down. In
tri-state contention both driven resistances contribute to the solution.

Generated names are reserved. A case-insensitive clash with a generated
top-level element or internal node returns `ReservedIdentifier`. This covers
`Vcb<i>`, `Rcb<i>` and `cbn<i>` for a driver without ramps, `Bcb<i>` and its three control
sources and nodes for a ramped driver, and `Ccb<i>` for a load capacitor.
Identifiers in other namespaces, subcircuit-local names and comments
can use those spellings. When the adapter generates
drivers, it reads `.include` and `.lib` files itself and sends the child
the checked cards (`ngspice.rs`, external files). The node list given to
`Boundary::bind` is given again to the engine and must
be the same list in the same order, since the boundary names a node by its
index in it, and the manifest's parser refuses two `l2e` bindings on one
node (`DuplicateL2eDriver`). The case above with two `l2e` drivers uses a
manifest built by hand.

### Reference nodes and supply-relative thresholds

A `stop when` compares with a constant. On this release `stop when v(a) gt
v(b)` fired where expected, but `stop when v(a)-0.2 gt 0.3` was listed by
`status`, printed `no such node` on `run` and ran to the end. A generated
behavioural source per threshold was rejected: a source naming a node the
circuit lacks fails the operating point with a solver error instead of naming
the node, and it would alter the user's circuit. So a receiver with a
reference node or a supply-relative threshold (issue #117) sets no stop. The
child solves to the horizon, the engine reads every point after the committed
tick, finds the first at which a receiver reached a threshold, interpolates
the watched voltage less the threshold, and replays to that tick. Each such
advance therefore costs its whole interval, however early the crossing. The
cases of [`ngspice_moving.rs`](../../cosim-bridge/tests/ngspice_moving.rs)
hold ramping rails and grounds to 1 fs of the written waveform and an RC
supply to 500 fs of its closed form.

## Verdict

The gate passes. The adapter is `cosim_bridge::ngspice`, checked by
`cosim-bridge/tests/ngspice_engine.rs`: the three switched-RC fixtures live
against their closed forms (9, 6 and 10 commit ticks within 3.5e-9 V,
6.9e-9 V and 2.0e-8 V; every comparator change within 1 fs), the section 4.9
relaxation oscillator, a transistor-level CMOS inverter in a ring with a Rust buffer, run twice with
the same event ticks and byte-identical traces, and the typed failures:
a convergence failure carries the child's `Timestep too small`, an unknown
watched or compared node carries the child's message about it, a killed
child is reported with its exit status and no diagnostic, and the child is
reaped after each. Since #109 the same file checks the manifest path
against the closed forms, as the table above records; the ramps and load
capacitance of #118 are checked in `cosim-bridge/tests/ngspice_ramps.rs`.
