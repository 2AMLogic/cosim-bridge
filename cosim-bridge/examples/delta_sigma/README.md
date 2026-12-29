# First-order delta-sigma modulator

The clocked half is Verilog ([`modulator.v`](modulator.v), a 100 MHz flip-flop)
and the integrator is SPICE ([`plant.cir`](plant.cir)). The flip-flop's output
`q` drives node `dac` as a 1-bit DAC, and a comparator on the integrator node
`int` drives the flip-flop's input. From the repository root:

```sh
e=cosim-bridge/examples/delta_sigma
cargo run --release --bin cosim-bridge -- run $e/manifest.toml \
    --inventory $e/inventory.json --top modulator \
    --verilog $e/modulator.v --spice $e/plant.cir --out target/delta_sigma
```

The average of `q` over the first `N` clocks approaches `vin / VDD`
= 1.237 / 3.3. [`tests/delta_sigma.rs`](../../tests/delta_sigma.rs) checks
every `N` from 1 to 64 against the bound below. It reads one bit per clock, so it
also fails if `q` changes anywhere but at a rising edge.

## The bound

Let `T` = 10 ns, `t_n` = 5 ns + `n T` the rising edges, `q_n` the bit held from
`t_n` to `t_{n+1}`, `x = vin / VDD`, and `k = gm T / C` = 0.1, so one clock
moves the integrator by `k (vin - q_n VDD)`. With `v` the exact integral:

```text
v(t_N) - v(t_0) = k VDD (N x - sum q_n)
mean - x        = -(v(t_N) - v(t_0)) / (k VDD N)
```

So the error falls as `1/N` as long as `v` stays in a fixed interval.

**The comparator is at most one clock late.** A crossing is committed at its
own tick and Verilog sees it no later than the next tick of the 5 ns grid, so
the bit taken at `t_n` is the comparator's answer at some `t_n - d`, with
`0 <= d <= T`. Between `t_n - d` and `t_n` the bit is `q_{n-1}`.

**The interval.** Let the threshold be `vth` and

```text
I = [vth - 2 k (VDD - vin),  vth + 2 k vin]
```

- At `t_0`, `v = vth + k vin / 2` (`q` is 0 for the first half period), which
  is in `I`.
- If `q_n = 1`, then `v(t_n - d) > vth`, so
  `v(t_n) >= vth - k (VDD - vin)`. The integrator now falls by
  `k (VDD - vin)`, so `v(t_{n+1})` is at least the lower end of `I`, and it is
  below `v(t_n)`.
- If `q_n = 0`, then `v(t_n - d) <= vth`, so `v(t_n) <= vth + k vin`. It now
  rises by `k vin`, so `v(t_{n+1})` is at most the upper end of `I`, and it is
  above `v(t_n)`.

By induction every `v(t_n)` is in `I`, whose width is `2 k VDD`.

**Analog error.** Let the solved `v(int)` be within `E` of the exact integral
of `q`. The comparator acts on the solved value, which widens `I` by `E` at
each end. Therefore

```text
|mean - x| <= (2 + 2 E / (k VDD)) / N
```

The check takes `E` = 1 mV, giving about `2.006 / N`. `E` is not assumed: the
check compares every `v(int)` point in `trace.raw` with the exact integral of the
`q` in `trace.vcd` and fails if one differs by more. On ngspice-47 the largest
difference seen for this circuit was below 1e-9 V. That is a property of a
piecewise constant current into an ideal capacitor, not a general accuracy
claim.

The bound is a worst case. It does not say that the output is the right bit
sequence, only that its average is right. A constant output is off by at least
`x` = 0.37 and fails from `N` = 6 on.
