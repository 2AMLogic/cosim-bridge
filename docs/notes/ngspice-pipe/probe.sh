#!/usr/bin/env bash
# Reproduce the measurements of ../ngspice-pipe-feasibility.md with the
# ngspice on the path, started as the engine starts it: `ngspice -n -p` on
# a deck, driven over pipes. Each transcript is one batch of commands; the
# child prints every value with `numdgt=17`, enough digits to round-trip a
# double. The closed forms are printed beside them.
#
# Usage: docs/notes/ngspice-pipe/probe.sh [deck]
#   deck            rc-10p.cir (default) or rc-1p.cir, a 10 ps or a 1 ps
#                   maximum step.
#
# Exit status: 0 every transcript ran, 2 ngspice is not on the path.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
deck="${1:-rc-10p.cir}"
command -v ngspice >/dev/null || { echo "ngspice is not on the path" >&2; exit 2; }
ngspice --version | sed -n '2p'
echo "deck: $deck"

run() {
  ngspice -n -p "$here/$deck" 2>/dev/null <<COMMANDS | grep -E '^(time|v\()'
set numdgt=17
$1
quit
COMMANDS
}

echo
echo "== 1. A time pause, a source update and a resume =="
echo "ngspice> stop when time = 1.003n; run; alter Vdrive dc=1; stop when time = 2.007n; resume"
run 'stop when time = 1.003n
run
let L = length(time)-1
print time[$&L] v(out)[$&L]
alter Vdrive dc=1
stop when time = 2.007n
resume
let L = length(time)-1
print time[$&L] v(out)[$&L]'
awk 'BEGIN {
  tau = 1e-9
  printf "closed form: v(2.007 ns) = %.12f V; v(out) reaches 0.5 V at %.9f ns\n", \
         1 - exp(-(2.007e-9 - 1.003e-9) / tau), (1.003e-9 + tau * log(2)) * 1e9
}'

echo
echo "== 2. A threshold crossing that interrupts a proposed advance to 5 ns =="
echo "ngspice> stop when time = 1.003n; run; alter Vdrive dc=1; stop when v(out) ge 0.5; resume"
run 'stop when time = 1.003n
run
alter Vdrive dc=1
stop when v(out) ge 0.5
resume
let L = length(time)-1
let M = L-1
print time[$&M] v(out)[$&M]
print time[$&L] v(out)[$&L]'
awk 'BEGIN {
  tau = 1e-9
  printf "closed form: v(out) reaches 0.5 V at %.9f ns\n", (1.003e-9 + tau * log(2)) * 1e9
}'

echo
echo "== 3. The landing at the crossing's tick, by replay, and the feedback there =="
echo "ngspice> alter Vdrive dc=0; run; alter Vdrive dc=1; stop when time = 1696148f; resume;"
echo "         alter Vdrive dc=0; stop when time = 2696148f; resume"
run 'stop when time = 1.003n
run
alter Vdrive dc=1
stop when v(out) ge 0.5
resume
alter Vdrive dc=0
run
alter Vdrive dc=1
stop when time = 1696148f
resume
let L = length(time)-1
print time[$&L] v(out)[$&L]
alter Vdrive dc=0
stop when time = 2696148f
resume
let L = length(time)-1
print time[$&L] v(out)[$&L]'
awk 'BEGIN {
  tau = 1e-9; t = 1696148e-15; v = 1 - exp(-(t - 1.003e-9) / tau)
  printf "closed form: v(1.696148 ns) = %.12f V; 1 ns later, from 0.5 V: %.12f V\n", \
         v, v * exp(-1)
}'

echo
echo "== 4. A time stop one and two femtoseconds after the child's time =="
echo "ngspice> stop when time = 1.003n; run; stop when time = 1.003001n; resume;"
echo "         stop when time = 1.004001n; resume"
run 'stop when time = 1.003n
run
stop when time = 1.003001n
resume
let L = length(time)-1
print time[$&L] v(out)[$&L]
stop when time = 1.004001n
resume
let L = length(time)-1
print time[$&L] v(out)[$&L]'
echo "at a 10 ps step the first resume runs to the end of the analysis: the stop 1 fs on is"
echo "dropped; at a 1 ps step it is honoured"
