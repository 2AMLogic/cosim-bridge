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
# (CONTRIBUTING.md, README.md, CLAUDE.md, AGENTS.md, LICENSE and the Markdown
# files under docs/), the licence policy deny.toml, this gate with its
# self-test, and the installed tooling under .loom/, .claude/ and .agents/.
# Source examples and fixtures under docs/ are project code and are scanned.
#
# Usage: scripts/licence-gate.sh [--base <ref>] [--queue] [--require-cargo-deny]
#   --base <ref>          branch the change merges into. The change is the
#                         diff from its merge base with HEAD.
#                         Default: origin/main.
#   --queue               HEAD is a merge-queue group of independent changes.
#                         The spec-route check applies to each first-parent
#                         commit's own diff instead of the whole group. The
#                         dependency and notice checks still cover the tree.
#   --require-cargo-deny  exit 2 unless the dependency check can run (CI).
#   CARGO_DENY            cargo-deny binary. Default: cargo-deny on PATH.
#   LICENCE_GATE_MAX_FINDINGS  notice findings listed. Default: 50.
#
# Exit status: 0 pass, 1 a check failed, 2 usage or environment error.
set -euo pipefail

PROG=licence-gate
BASE=origin/main
REQUIRE_CARGO_DENY=0
QUEUE=0
MAX_FINDINGS="${LICENCE_GATE_MAX_FINDINGS:-50}"

SPEC_DIR=docs/specs
SPEC_FILE=docs/sources.md

SCAN_EXEMPT=(
  CONTRIBUTING.md README.md CLAUDE.md AGENTS.md LICENSE
  deny.toml
  scripts/licence-gate.sh scripts/licence-gate-selftest.sh
  .loom .claude .agents
)
# Prose only: a source example or fixture under docs/ is still scanned.
SCAN_EXEMPT_GLOB=(
  'docs/**/*.md'
)

NOTICE_PATTERN='(^|[^A-Za-z0-9_])(A?GPL|LGPL)(v?[0-9]|[^A-Za-z0-9_]|$)|SPDX-License-Identifier:.*[^A-Za-z0-9_+-](AGPL|GPL|LGPL|GFDL|FDL|MPL|EPL|CDDL|CPL|EUPL)([^A-Za-z0-9_]|$)|General Public License|GNU Free Documentation License|Mozilla Public License|Eclipse Public License|European Union Public License|Common Development and Distribution License|Common Public License|this (program|file|software|library|code) is free software|at your option\) any later version|free software foundation, inc|creative commons.*(sharealike|noncommercial)|cc[- ]by[-/ ]?(sa|nc)'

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
    --queue)
      QUEUE=1
      shift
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
  for path in "${SCAN_EXEMPT_GLOB[@]}"; do
    excludes+=(":(exclude,glob)$path")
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

# spec_route_classify <file of NUL-terminated paths>: append each path to
# $spec or $other. Names are read as NUL-delimited records because Git quotes
# names containing double quotes or newlines in its line-oriented output.
spec_route_classify() {
  local path
  while IFS= read -r -d '' path; do
    if [[ "$path" == "$SPEC_DIR"/* || "$path" == "$SPEC_FILE" ]]; then
      spec+="$path"$'\n'
    else
      other+="$path"$'\n'
    fi
  done <"$1"
}

# spec_route_diff <from> <to>: write the NUL-terminated paths changed between
# two commits to $CHANGED_FILE, failing the gate if the diff cannot be read.
spec_route_diff() {
  git diff --name-only -z --no-renames "$1" "$2" >"$CHANGED_FILE" ||
    die "cannot diff $1 and $2"
}

check_spec_route() {
  local merge_base spec="" other="" commit parent commits
  CHANGED_FILE="$(mktemp)" || die "cannot create a temporary file"
  trap 'rm -f "$CHANGED_FILE"' EXIT
  merge_base="$(git merge-base HEAD "$BASE" 2>&1)" ||
    die "cannot find the merge base with '$BASE': $merge_base"
  if [[ "$QUEUE" -eq 1 ]]; then
    # Each first-parent commit of a merge-queue group is one change, so the
    # isolation rule applies to its own diff and not to the group's union.
    commits="$(git rev-list --first-parent --reverse "$merge_base..HEAD" 2>&1)" ||
      die "cannot list the commits after '$BASE': $commits"
    while IFS= read -r commit; do
      [[ -n "$commit" ]] || continue
      parent="$(git rev-parse --verify "$commit^" 2>&1)" ||
        die "cannot find the parent of $commit: $parent"
      spec_route_diff "$parent" "$commit"
      spec=""
      other=""
      spec_route_classify "$CHANGED_FILE"
      if [[ -n "$spec" && -n "$other" ]]; then
        printf '%s' "$spec$other" | sed "s/^/spec-route: ${commit:0:12}: /"
        say "spec-route: FAIL (change ${commit:0:12} touches $SPEC_DIR/ or $SPEC_FILE and other paths)"
        return 1
      fi
    done <<<"$commits"
    say "spec-route: ok (each change checked on its own)"
    return 0
  fi
  spec_route_diff "$merge_base" HEAD
  spec_route_classify "$CHANGED_FILE"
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
