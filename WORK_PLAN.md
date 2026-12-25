# Work Plan

Backlog snapshot from current GitHub label state, maintained by the Guide role.

The body below is a snapshot of GitHub label state as of the last merged docs-maintenance PR — it may lag live labels until the next one merges. The _Generated:_ stamp at the top of the generated region dates the snapshot.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

<!-- guide:plan-body:start -->
_Generated: 2026-12-25T08:45:15Z (snapshot; compare against live labels)_
## Operator Attention: Merge-Risk-Hold Pileup

Judge-approved PRs under a hold (`loom:blocked` or `loom:operator`) — a human merge decision, or the prerequisite shown, is missing.

_None._

## Very Important

`loom:very-important` (one counts per workspace); every stage takes these first.

_None._

## Important

`loom:important`; taken before unlabelled work.

- **#52**: Report threshold jumps at breakpoints and after a digital settle, as the co-simulation contract specifies

## Ready

Human-approved issues (`loom:issue`) ready for implementation — excluding held (`loom:blocked`/`loom:operator`/`loom:frozen`), `loom:building`, and issues with an open linked PR (native admission `OPEN_PR`; listed under Issues with Open PRs).

- **#52**: Report threshold jumps at breakpoints and after a digital settle, as the co-simulation contract specifies
- **#53**: Let an engine finish or fail a co-simulation run with a typed outcome
- **#56**: Read precision, power-on values and run limits from the manifest, and check times against the grid
- **#60**: Simplify cosim-bridge-wasm: use manifest::Report for erc_report and drop EmptyErcReport and ErcOutcome
- **#62**: Remove cosim-bridge-wasm response members the workbench no longer reads (summary_json, manifest_sha256, trace counts)

## Issues with Open PRs (Not Dispatchable)

`loom:issue` issues an open linked PR already holds — native admission would refuse them (`OPEN_PR`); listed with the PR and its stage, not counted above.

_None._

## In Progress

Issues currently being built (`loom:building`).

- **#55**: Support the contract's comparator receiver: equal thresholds, a node-pair quantity and an output delay

## PRs Awaiting Review

PRs waiting on Judge (`loom:review-requested`).

- **#63**: Express a comparator: equal thresholds, reference nodes and receiver delay

## Approved (Awaiting Merge)

PRs that passed review (`loom:pr`); unmarked PRs are queued for Champion auto-merge, PRs marked `*(held …)*` are not (the hold decides).

_None._

## Proposed

Issues carrying `loom:curated`.

- **#52**: Report threshold jumps at breakpoints and after a digital settle, as the co-simulation contract specifies *(curated)*
- **#53**: Let an engine finish or fail a co-simulation run with a typed outcome *(curated)*
- **#55**: Support the contract's comparator receiver: equal thresholds, a node-pair quantity and an output delay *(curated)*
- **#56**: Read precision, power-on values and run limits from the manifest, and check times against the grid *(curated)*

## Proposed (Architect / Hermit)

- **#45**: Remove unused plant-override and vcd_timescale request knobs from cosim-bridge-wasm *(hermit)* *(held)*
- **#59**: Simplify cosim-bridge-wasm: bind manifests with cosim_bridge::boundary instead of a second hand-written binder *(hermit)* *(held)*
- **#62**: Remove cosim-bridge-wasm response members the workbench no longer reads (summary_json, manifest_sha256, trace counts) *(hermit)*

## Epics

_None._

## Backlog Balance

| Bucket | Count |
|------|-------|
| Operator merge-risk holds | 0 |
| Very important | 0 |
| Important | 1 |
| Ready (`loom:issue`, net of holds/building/open-linked-PRs) | 5 |
| In Progress (`loom:building`) | 1 |
| Held, no other bucket | 1 |
| PRs awaiting review | 1 |
| Approved PRs awaiting merge | 0 |
| Curated | 4 |
| Architect / Hermit proposals | 3 |
| Active epics | 0 |
<!-- guide:plan-body:end -->
