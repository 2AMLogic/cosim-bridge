# Working in cosim-bridge

A from-scratch, MIT-licensed Rust mixed-signal cosimulation boundary scheduler and electrical/logic connect-module engine bridging event-driven RTL simulation ([iapyx](https://github.com/2AMLogic/iapyx)) and continuous-time analog SPICE simulation ([capsaicin](https://github.com/2AMLogic/capsaicin)). Read [`README.md`](README.md) for the plan and
[`CONTRIBUTING.md`](CONTRIBUTING.md) before writing code.

## Rules for this repo

- **Licence boundary.** Never copy or translate code, comments, grammars, or
  test files from another EDA tool. Copyleft tool sources (ngspice codemodel/XSPICE GPL sources, gnucap, or any copyleft VPI/VHPI cosimulation bridge)
  may be opened **only** on a `Spec:` issue by a reading session that writes
  prose/math behavioural notes under `docs/specs/` and zero engine code
  (`CONTRIBUTING.md` §The spec route for copyleft sources).
- **Published specs and external oracles.** Implement from published format
  specifications, peer-reviewed literature, and first-principles math, and test
  differentially against external black-box binaries (Analytical switched-RC/mixed-signal closed forms plus external black-box `ngspice` and Icarus Verilog runs).
- **Bounded, deterministic agent output.** CLI and library query/report surfaces
  emit deterministic JSON schemas and enforce explicit pagination/truncation bounds
  on potentially large diagnostic lists.
- **No unmeasured performance claims.** Every speed or accuracy claim in docs
  must cite the benchmark, hardware, reference version, and reproducing command.
- **Public repo.** Nothing from any private 2AM Logic repository (unpublished
  designs, internal fleet topology, unreleased plans) enters code, docs, issues,
  or commit messages here.
- **Siblings first.** Coordinate shared interchange formats with `iapyx`, `capsaicin`, `wavequery`, and `klayout-tools`
  rather than inventing duplicate ad-hoc schemas.
