.subckt load in out
Rs in out {rser}
C1 out 0 {cload}
Dclamp out 0 clamp
.ends load
* Relative to this file's directory, not the netlist's.
.include ../shared/supply.inc
