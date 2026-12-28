# cosim-bridge

A from-scratch, MIT-licensed Rust mixed-signal cosimulation boundary scheduler and electrical/logic connect-module engine bridging event-driven RTL simulation ([iapyx](https://github.com/2AMLogic/iapyx)) and continuous-time analog SPICE simulation ([capsaicin](https://github.com/2AMLogic/capsaicin)).

It runs a Verilog design in Icarus Verilog against a SPICE netlist in
ngspice, joined by a partition manifest. To try it, follow the
[quick start](https://github.com/2AMLogic/cosim-bridge#quick-start), which runs
[`examples/relaxation_oscillator`](examples/relaxation_oscillator/main.rs).

See the [workspace README](https://github.com/2AMLogic/cosim-bridge#readme) for
the architecture and plan.
