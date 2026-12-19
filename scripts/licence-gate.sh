#!/usr/bin/env bash
# Licence gate: the local form of the CI licence check.
#
# Checks, all of which run before the verdict:
#   dependency-licence  every crate in the Cargo graph against the
#                       permissive-only allowlist in deny.toml (cargo-deny)
#   copyleft-notice     project code for copyleft licence notices
#   spec-route          a change to docs/specs/ or docs/sources.md must touch
#                       nothing else (CONTRIBUTING.md, the spec route)
#
# Project code is every tracked or untracked file except policy and spec prose
# (CONTRIBUTING.md, README.md, CLAUDE.md, AGENTS.md, LICENSE, docs/), the
# licence policy deny.toml, this gate with its self-test, and the installed
# tooling under .loom/, .claude/ and .agents/.
#
# Usage: scripts/licence-gate.sh [--base <ref>] [--require-cargo-deny]
#   --base <ref>          branch the change merges into. The change is the
#                         diff from its merge base with HEAD.
#                         Default: origin/main.
#   --require-cargo-deny  exit 2 unless the dependency check can run (CI).
#   CARGO_DENY            cargo-deny binary. Default: cargo-deny on PATH.
#   LICENCE_GATE_MAX_FINDINGS  notice findings listed. Default: 50.
#
# Exit status: 0 pass, 1 a check failed, 2 usage or environment error.
set -euo pipefail

PROG=licence-gate
BASE=origin/main
REQUIRE_CARGO_DENY=0
MAX_FINDINGS="${LICENCE_GATE_MAX_FINDINGS:-50}"

SPEC_DIR=docs/specs
SPEC_FILE=docs/sources.md

SCAN_EXEMPT=(
  CONTRIBUTING.md README.md CLAUDE.md AGENTS.md LICENSE docs
  deny.toml
  scripts/licence-gate.sh scripts/licence-gate-selftest.sh
  .loom .claude .agents
)

NOTICE_PATTERN='(^|[^A-Za-z0-9_])(A?GPL|LGPL)|SPDX-License-Identifier:.*[^A-Za-z0-9_+-](AGPL|GPL|LGPL|GFDL|FDL|MPL|EPL|CDDL|CPL|EUPL)|General Public License|GNU Free Documentation License|Mozilla Public License|Eclipse Public License|European Union Public License|Common Development and Distribution License|Common Public License|this (program|file|software|library|code) is free software|at your option\) any later version|free software foundation, inc|creative commons.*(sharealike|noncommercial)|cc[- ]by[-/ ]?(sa|nc)'

usage() {
  sed -n '/^# Usage:/,/^# Exit status:/p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

die() {
  printf '%s: %s\n' "$PROG" "$*" >&2
  exit 2
}

say() {
  printf '%s: %s\n' "$PROG" "$*" >&2
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --base)
      [[ $# -ge 2 ]] || die "--base needs a ref"
      BASE=$2
      shift 2
      ;;
    --require-cargo-deny)
      REQUIRE_CARGO_DENY=1
      shift
      ;;
    -h | --help)
      usage
      exit 0
      ;;
    *)
      usage >&2
      die "unknown argument: $1"
      ;;
  esac
done

[[ "$MAX_FINDINGS" =~ ^[1-9][0-9]*$ ]] || die "LICENCE_GATE_MAX_FINDINGS must be a positive integer"

ROOT="$(git rev-parse --show-toplevel 2>&1)" || die "cannot locate the repository: $ROOT"
cd "$ROOT"

check_dependency_licences() {
  if [[ ! -f Cargo.toml || ! -f deny.toml ]]; then
    [[ "$REQUIRE_CARGO_DENY" -eq 0 ]] || die "Cargo.toml or deny.toml is missing from the repository root"
    say "dependency-licence: n/a (no Cargo.toml or deny.toml at the repository root)"
    return 0
  fi
  local cargo_deny="${CARGO_DENY:-cargo-deny}"
  if ! command -v -- "$cargo_deny" >/dev/null 2>&1; then
    [[ "$REQUIRE_CARGO_DENY" -eq 0 ]] || die "cargo-deny is not installed"
    say "dependency-licence: SKIP (cargo-deny is not installed; CI runs it)"
    return 0
  fi
  local output rc=0
  output="$("$cargo_deny" --manifest-path "$ROOT/Cargo.toml" --config "$ROOT/deny.toml" \
    --locked check licenses -D parse-error 2>&1)" || rc=$?
  if [[ "$rc" -ne 0 ]]; then
    printf '%s\n' "$output" >&2
    say "dependency-licence: FAIL (cargo-deny exited $rc)"
    return 1
  fi
  say "dependency-licence: ok ($("$cargo_deny" --version))"
}

check_copyleft_notices() {
  local path excludes=() matches count rc=0
  for path in "${SCAN_EXEMPT[@]}"; do
    excludes+=(":(exclude)$path")
  done
  matches="$(git grep -n -I -i -E --untracked -e "$NOTICE_PATTERN" -- . \
    ${excludes[@]+"${excludes[@]}"} 2>&1)" || rc=$?
  [[ "$rc" -le 1 ]] || die "git grep exited $rc: $matches"
  if [[ -z "$matches" ]]; then
    say "copyleft-notice: ok"
    return 0
  fi
  count="$(printf '%s\n' "$matches" | grep -c '')"
  printf '%s\n' "$matches" | LC_ALL=C sort | head -n "$MAX_FINDINGS" | sed 's/^/copyleft-notice: /'
  if [[ "$count" -gt "$MAX_FINDINGS" ]]; then
    say "copyleft-notice: FAIL ($count findings; the first $MAX_FINDINGS are listed)"
  else
    say "copyleft-notice: FAIL ($count findings)"
  fi
  return 1
}

check_spec_route() {
  local merge_base changed path spec="" other=""
  merge_base="$(git merge-base HEAD "$BASE" 2>&1)" ||
    die "cannot find the merge base with '$BASE': $merge_base"
  changed="$(git -c core.quotePath=false diff --name-only --no-renames "$merge_base" HEAD)" ||
    die "cannot diff against '$BASE'"
  while IFS= read -r path; do
    [[ -n "$path" ]] || continue
    if [[ "$path" == "$SPEC_DIR"/* || "$path" == "$SPEC_FILE" ]]; then
      spec+="$path"$'\n'
    else
      other+="$path"$'\n'
    fi
  done <<<"$changed"
  if [[ -z "$spec" ]]; then
    say "spec-route: ok (no spec-route change)"
  elif [[ -z "$other" ]]; then
    say "spec-route: ok (spec-route change only)"
  else
    printf '%s' "$spec$other" | sed 's/^/spec-route: /'
    say "spec-route: FAIL (a change to $SPEC_DIR/ or $SPEC_FILE must touch nothing else)"
    return 1
  fi
}

failed=0
check_dependency_licences || failed=1
check_copyleft_notices || failed=1
check_spec_route || failed=1

if [[ "$failed" -eq 0 ]]; then
  say "PASS"
else
  say "FAIL"
  exit 1
fi
