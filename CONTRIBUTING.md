# Contributing

## The one hard rule: written from scratch, and MIT-clean

`cosim-bridge` is released under MIT. Everything in this repository is written from
scratch from published specifications, peer-reviewed papers, textbooks, and our
own measurements. No code, comments, lookup tables, error messages, or test
fixtures are copied or transliterated from another tool.

| Source | Licence | Rule |
|---|---|---|
| Published Accellera Verilog-AMS connect-module and mixed-signal synchronization semantics, IEEE Std 1364 / 1800 event-queue specifications, and peer-reviewed mixed-signal cosimulation synchronization literature | n/a / permissive | Read freely; cite the paper, standard, or clause in the implementing module |
| ngspice codemodel/XSPICE GPL sources, gnucap, or any copyleft VPI/VHPI cosimulation bridge | GPL / LGPL / AGPL | Run as external black-box programs only. Source strictly through the spec route below |

## The spec route for copyleft sources

1. **A spec issue names the source.** Title starts with `Spec:` and records the
   project, revision, and licence.
2. **The reading session writes only the spec.** Its PR touches `docs/specs/`
   and `docs/sources.md` only — zero Rust code, tests, or fixtures.
3. **The spec holds behaviour, not expression.** Mathematical definitions,
   observable semantics, file grammar, edge cases, and defaults — zero code
   excerpts or mirrored identifiers.
4. **A separate session reviews the spec** before merge.
5. **Implementing sessions read the spec, never the copyleft repository.**

## The licence gate

CI runs `scripts/licence-gate.sh`, which enforces the boundary three ways:

- `deny.toml` admits permissive licences only; `cargo deny check licenses`
  fails on any other licence in the dependency graph.
- Project code is scanned for copyleft licence notices.
- A change that touches `docs/specs/` or `docs/sources.md` must touch nothing
  else, so a spec-route PR cannot carry code.

Run it from the repository root before pushing. Without `cargo-deny` the
dependency check is skipped locally; `cargo install cargo-deny --locked`
installs it.

```sh
scripts/licence-gate.sh                    # against origin/main
scripts/licence-gate.sh --base <branch>
scripts/licence-gate-selftest.sh           # allowed and rejected cases
```
