#!/usr/bin/env bash
# Self-test for scripts/licence-gate.sh.
#
# Builds throwaway git repositories and asserts the gate's verdict on each.
# Allowed cases (permissive code, policy prose, a spec-only change) must pass;
# rejected cases (a copyleft notice in project code, a change that mixes the
# spec route with implementation, tests or fixtures, an unapproved dependency
# licence) must fail, and every case names the checks it expects to report.
#
# Usage: scripts/licence-gate-selftest.sh
# Exit status: 0 every assertion held, 1 at least one failed, 2 the self-test
# could not run. The dependency-licence cases need cargo and cargo-deny (or
# CARGO_DENY naming the binary) and are reported as skipped without them.
set -Eeuo pipefail

SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GATE="$SCRIPTS/licence-gate.sh"
CONTRIBUTING="$SCRIPTS/../CONTRIBUTING.md"
DENY_TOML="$SCRIPTS/../deny.toml"

if [[ ! -x "$GATE" ]]; then
  echo "licence-gate-selftest: cannot execute $GATE" >&2
  exit 2
fi

export GIT_CONFIG_GLOBAL=/dev/null GIT_CONFIG_NOSYSTEM=1

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
trap 'echo "licence-gate-selftest: aborted at line $LINENO" >&2; exit 2' ERR

passed=0
failed=0
skipped=0
REPO=""
RC=0
OUT=""
GATE_ENV=()

pass() {
  printf 'ok   %s\n' "$1"
  passed=$((passed + 1))
}

fail() {
  printf 'FAIL %s\n' "$1"
  printf '%s\n' "$OUT" | sed 's/^/     | /' | head -n 12 >&2
  failed=$((failed + 1))
}

skip() {
  printf 'skip %s (%s)\n' "$1" "$2"
  skipped=$((skipped + 1))
}

gitc() {
  git -C "$REPO" -c user.name=selftest -c user.email=selftest@example.invalid "$@"
}

put() {
  mkdir -p "$REPO/$(dirname "$1")"
  printf '%s\n' "$2" >"$REPO/$1"
}

commit() {
  gitc add -A
  gitc commit -q -m "$1"
}

# new_repo <name>: a repository at one base commit, on branch `feature`. The
# base carries policy prose and a spec header that name copyleft licences.
new_repo() {
  REPO="$WORK/$1"
  mkdir -p "$REPO"
  git -c init.defaultBranch=main init -q "$REPO"
  put CONTRIBUTING.md "Copyleft tool sources are read only through the spec route (GNU General Public License v3.0)."
  put README.md "MIT-licensed."
  put docs/specs/README.md "Licence:   <licence of the source>"
  put cosim-bridge/src/lib.rs "// SPDX-License-Identifier: MIT"
  commit base
  gitc checkout -q -b feature
}

SPEC='Source:    Example reference tool <https://example.invalid/>
Revision:  v1.0
Licence:   GNU General Public License version 3.0
Read on:   2026-01-01
Scope:     Prose behaviour notes, no code excerpts

The reference tool reports X as Y.'

add_spec_change() {
  put docs/specs/example-reference-tool.md "$SPEC"
  put docs/sources.md "| Example reference tool | v1.0 | GPL-3.0 | specs/example-reference-tool.md |"
}

add_code_change() {
  put cosim-bridge/src/lib.rs "// SPDX-License-Identifier: MIT
pub fn boundary() {}"
}

add_manifest() {
  put Cargo.toml "[package]
name = \"fixture\"
version = \"0.0.0\"
edition = \"2021\"
$1"
  put src/lib.rs ""
  cargo generate-lockfile --offline --manifest-path "$REPO/Cargo.toml" -q
}

# new_cargo_repo <name> <dependency licence expression, or - for none>
new_cargo_repo() {
  new_repo "$1"
  cp "$DENY_TOML" "$REPO/deny.toml"
  local dep_license=""
  [[ "$2" == - ]] || dep_license="license = \"$2\""
  put dep/Cargo.toml "[package]
name = \"dep\"
version = \"0.0.0\"
edition = \"2021\"
$dep_license"
  put dep/src/lib.rs ""
  add_manifest 'license = "MIT"

[dependencies]
dep = { path = "dep" }'
  commit "add dependency"
}

gate() {
  RC=0
  OUT="$(cd "$REPO" && env ${GATE_ENV[@]+"${GATE_ENV[@]}"} "$GATE" "$@" 2>&1)" || RC=$?
}

# expect <name> <exit status> <check: STATUS[+check: STATUS...]> [<gate arguments>...]
#   The checks expected to report FAIL or SKIP, or `-` when every check must
#   pass.
expect() {
  local name=$1 want_rc=$2 want=$3 observed verdict
  shift 3
  gate "$@"
  observed="$(sed -n 's/^licence-gate: \([a-z-]*: \(FAIL\|SKIP\)\).*$/\1/p' <<<"$OUT")"
  [[ "$want" == - ]] && want=""
  want="${want//+/$'\n'}"
  case "$want_rc" in
    0) verdict="licence-gate: PASS" ;;
    1) verdict="licence-gate: FAIL" ;;
    *) verdict="" ;;
  esac
  if [[ "$RC" == "$want_rc" && "$observed" == "$want" &&
    ( -z "$verdict" || "$(grep -cxF -- "$verdict" <<<"$OUT")" -eq 1 ) ]]; then
    pass "$name"
  else
    fail "$name: exit $RC (wanted $want_rc), reported '${observed:-none}' (wanted '${want:-none}')"
  fi
}

# output_names <name> <text>: the last gate run reported <text>.
output_names() {
  if grep -qF -- "$2" <<<"$OUT"; then
    pass "$1"
  else
    fail "$1: output does not name '$2'"
  fi
}

# --- allowed changes -------------------------------------------------------

new_repo code-only
add_code_change
commit "add code"
expect "implementation change passes" 0 - --base main

new_repo docs-outside-spec-route
add_code_change
put docs/notes.md "Design notes."
commit "add notes"
expect "docs/ outside the spec route may change with code" 0 - --base main

new_repo policy-prose-with-code
add_code_change
put CONTRIBUTING.md "GPL and LGPL sources are read only through the spec route."
commit "edit policy prose"
expect "policy prose may change with code" 0 - --base main

new_repo docs-prose-notice
add_code_change
put docs/notes.md "Reference tools are GPL-3.0 and AGPL licensed; see the GNU General Public License."
commit "name copyleft licences in docs prose"
expect "copyleft licence names in docs/ Markdown pass" 0 - --base main

new_repo spec-only
add_spec_change
commit "add spec"
expect "spec-only change passes" 0 - --base main
output_names "spec-only change reports ok" "spec-route: ok"

new_repo base-advanced
add_spec_change
commit "spec lands on main"
gitc checkout -q main
gitc merge -q --no-ff -m "merge spec" feature
gitc checkout -q -b later main~1
put cosim-bridge/src/lib.rs "// SPDX-License-Identifier: MIT
pub fn later() {}"
commit "code after the fork point"
expect "diff is taken from the merge base, not the base tip" 0 - --base main

new_repo quoted-spec-only
put "docs/specs/the \"fast\" mode.md" "$SPEC"
commit "add a spec whose name has double quotes"
expect "a spec-only change with a quoted name passes" 0 - --base main

permissive_notices=(
  "// SPDX-License-Identifier: MIT"
  "// SPDX-License-Identifier: Apache-2.0"
  "# SPDX-License-Identifier: BSD-3-Clause"
  "SPDX-License-Identifier: (MIT OR Apache-2.0)"
  "Permission is hereby granted, free of charge, to any person obtaining a copy"
  "Clean-room module: no copyleft source was read."
  "The reference simulator runs as a black box; its sources are not read."
  "pub struct GPlane;"
  "pub struct LGPLike;"
  "pub fn agplot() {}"
  "// SPDX-License-Identifier: MIT OR GPLane"
  "// SPDX-License-Identifier: MPLx"
)
for index in "${!permissive_notices[@]}"; do
  new_repo "permissive-$index"
  put cosim-bridge/src/permissive.rs "${permissive_notices[$index]}"
  commit "add permissive notice"
  expect "permissive notice passes: ${permissive_notices[$index]}" 0 - --base main
done

# --- rejected changes ------------------------------------------------------

mixed_changes=(
  "implementation|cosim-bridge/src/lib.rs|pub fn boundary() {}"
  "test|cosim-bridge/tests/boundary.rs|#[test]
fn boundary() {}"
  "fixture|cosim-bridge/tests/fixtures/oracle.sp|* reference netlist"
)
for mixed in "${mixed_changes[@]}"; do
  kind="${mixed%%|*}"
  rest="${mixed#*|}"
  path="${rest%%|*}"
  new_repo "mixed-$kind"
  add_spec_change
  put "$path" "${rest#*|}"
  commit "add spec and $kind"
  expect "spec plus $kind is rejected" 1 "spec-route: FAIL" --base main
  output_names "spec plus $kind names the spec file" "spec-route: docs/specs/example-reference-tool.md"
  output_names "spec plus $kind names the $kind file" "spec-route: $path"
done

new_repo sources-with-code
add_code_change
put docs/sources.md "| Example reference tool | v1.0 | GPL-3.0 | specs/example-reference-tool.md |"
commit "cite a source alongside code"
expect "docs/sources.md plus implementation is rejected" 1 "spec-route: FAIL" --base main

new_repo mixed-quoted-name
put "docs/specs/the \"fast\" mode.md" "$SPEC"
put cosim-bridge/src/phase.rs "pub fn phase() {}"
commit "add a quoted-name spec and code"
expect "a quoted spec name plus implementation is rejected" 1 "spec-route: FAIL" --base main
output_names "the quoted spec name is reported verbatim" "spec-route: docs/specs/the \"fast\" mode.md"
output_names "the implementation beside a quoted spec name is reported" "spec-route: cosim-bridge/src/phase.rs"

# --- merge-queue groups ----------------------------------------------------

# queue_group <name>: a spec-only change and an independent implementation-only
# change, as two commits on one linear group branch.
queue_group() {
  new_repo "$1"
  add_spec_change
  commit "PR one: spec"
  add_code_change
  commit "PR two: implementation"
}

queue_group queue-linear
expect "a group of independent changes is rejected as one change" 1 "spec-route: FAIL" --base main
expect "each change in a group is checked on its own" 0 - --base main --queue

new_repo queue-merge-commits
gitc checkout -q main
gitc checkout -q -b pr-one
add_spec_change
commit "PR one: spec"
gitc checkout -q main
gitc checkout -q -b pr-two
add_code_change
commit "PR two: implementation"
gitc checkout -q -b group main
gitc merge -q --no-ff -m "merge PR one" pr-one
gitc merge -q --no-ff -m "merge PR two" pr-two
expect "a group of merge commits passes per change" 0 - --base main --queue

queue_group queue-mixed
put docs/specs/second-reference-tool.md "$SPEC"
put cosim-bridge/src/queued.rs "pub fn queued() {}"
commit "PR three: spec and implementation"
expect "a mixed change inside a group is rejected" 1 "spec-route: FAIL" --base main --queue
output_names "the mixed change is named by its commit" "spec-route: $(gitc rev-parse --short=12 HEAD): "

queue_group queue-notice
put cosim-bridge/src/imported.rs "// SPDX-License-Identifier: GPL-3.0"
commit "PR three: copyleft notice"
expect "a group still has its whole tree scanned for notices" 1 "copyleft-notice: FAIL" --base main --queue

copyleft_notices=(
  "// SPDX-License-Identifier: GPL-3.0-or-later"
  "# SPDX-License-Identifier: LGPL-2.1-only"
  "/* SPDX-License-Identifier: AGPL-3.0 */"
  "! SPDX-License-Identifier: MPL-2.0"
  "This program is free software: you can redistribute it and/or modify"
  "under the terms of the GNU General Public License as published by"
  "* either version 2 of the License, or (at your option) any later version."
  "Copyright (C) 1998-2026 Free Software Foundation, Inc."
  "* The contents of this file are subject to the Common Development and Distribution License"
  "# Eclipse Public License 2.0"
  "! SPDX-License-Identifier: EUPL-1.2"
  "Licensed under LGPL-3.0."
  "Dual licensed under GPLv2 or commercial terms."
)
for index in "${!copyleft_notices[@]}"; do
  new_repo "notice-$index"
  put cosim-bridge/src/imported.rs "${copyleft_notices[$index]}"
  commit "import"
  expect "copyleft notice is rejected: ${copyleft_notices[$index]}" 1 "copyleft-notice: FAIL" --base main
  output_names "notice names its location: ${copyleft_notices[$index]}" \
    "copyleft-notice: cosim-bridge/src/imported.rs:1:"
done

new_repo notice-in-fixture
put cosim-bridge/tests/fixtures/oracle.sp "* SPDX-License-Identifier: CDDL-1.0"
commit "add fixture"
expect "copyleft notice in a fixture is rejected" 1 "copyleft-notice: FAIL" --base main

new_repo notice-in-docs-example
put docs/examples/driver.rs "// SPDX-License-Identifier: GPL-3.0-only"
commit "add a docs example"
expect "copyleft notice in a docs/ source example is rejected" 1 "copyleft-notice: FAIL" --base main

new_repo notice-in-docs-fixture
put docs/fixtures/oracle.sp "* SPDX-License-Identifier: CDDL-1.0"
commit "add a docs fixture"
expect "copyleft notice in a docs/ fixture is rejected" 1 "copyleft-notice: FAIL" --base main

new_repo notice-in-manifest
put Cargo.toml '[package]
name = "fixture"
version = "0.0.0"
edition = "2021"
license = "GPL-3.0"'
commit "declare licence"
expect "copyleft licence in a manifest is rejected" 1 "copyleft-notice: FAIL" --base main

new_repo notice-on-base
put cosim-bridge/src/legacy.rs "// SPDX-License-Identifier: GPL-2.0"
gitc checkout -q main
commit "base carries a notice"
gitc checkout -q feature
gitc merge -q --no-ff -m "merge base" main
add_code_change
commit "unrelated code"
expect "the whole tree is scanned, not only the change" 1 "copyleft-notice: FAIL" --base main

new_repo notice-uncommitted
put cosim-bridge/src/draft.rs "// SPDX-License-Identifier: AGPL-3.0"
expect "an uncommitted file is scanned" 1 "copyleft-notice: FAIL" --base main

new_repo many-notices
for index in 1 2 3 4; do
  put "cosim-bridge/src/imported$index.rs" "// SPDX-License-Identifier: GPL-3.0"
done
commit "import"
expect "every finding is reported" 1 "copyleft-notice: FAIL" --base main
if [[ "$(grep -c '^copyleft-notice: ' <<<"$OUT")" -eq 4 ]]; then
  pass "every finding is listed"
else
  fail "every finding is listed"
fi
GATE_ENV=(LICENCE_GATE_MAX_FINDINGS=2)
expect "a low findings bound still fails" 1 "copyleft-notice: FAIL" --base main
if [[ "$(grep -c '^copyleft-notice: ' <<<"$OUT")" -eq 2 ]] &&
  grep -q '4 findings' <<<"$OUT"; then
  pass "a low findings bound truncates the listing"
else
  fail "a low findings bound truncates the listing"
fi
GATE_ENV=()

# --- environment -----------------------------------------------------------

new_repo usage
expect "an unknown argument is a usage error" 2 - --bogus
new_repo missing-base
expect "an unresolvable base is an error" 2 - --base no-such-ref
expect "the default base must resolve" 2 -

# --- dependency licences ---------------------------------------------------

if command -v cargo >/dev/null 2>&1 && command -v "${CARGO_DENY:-cargo-deny}" >/dev/null 2>&1; then
  new_cargo_repo approved "Apache-2.0 OR MIT"
  expect "an approved dependency licence passes" 0 - --base main --require-cargo-deny

  # An in-tree manifest that declares a GPL, LGPL or AGPL licence is also a
  # copyleft notice, so those cases fail both checks.
  unapproved=(
    "GPL-2.0|dependency-licence: FAIL+copyleft-notice: FAIL"
    "GPL-3.0-only|dependency-licence: FAIL+copyleft-notice: FAIL"
    "LGPL-2.1|dependency-licence: FAIL+copyleft-notice: FAIL"
    "LGPL-3.0|dependency-licence: FAIL+copyleft-notice: FAIL"
    "AGPL-3.0|dependency-licence: FAIL+copyleft-notice: FAIL"
    "MPL-2.0|dependency-licence: FAIL"
    "EPL-2.0|dependency-licence: FAIL"
    "CDDL-1.0|dependency-licence: FAIL"
    "GPL-3.0|dependency-licence: FAIL+copyleft-notice: FAIL"
    "-|dependency-licence: FAIL"
  )
  for index in "${!unapproved[@]}"; do
    new_cargo_repo "dep-$index" "${unapproved[$index]%%|*}"
    expect "an unapproved dependency licence is rejected: ${unapproved[$index]%%|*}" \
      1 "${unapproved[$index]#*|}" --base main --require-cargo-deny
  done

  new_cargo_repo dual-licensed "MIT OR GPL-3.0-only"
  expect "a dual-licensed dependency satisfies the allowlist through its permissive branch" \
    1 "copyleft-notice: FAIL" --base main --require-cargo-deny
  output_names "dual licence: the dependency check passes" "licence-gate: dependency-licence: ok"

  new_repo member-licence
  cp "$DENY_TOML" "$REPO/deny.toml"
  add_manifest 'license = "GPL-3.0-only"'
  commit "declare licence"
  expect "a workspace member's licence is checked" 1 \
    "dependency-licence: FAIL+copyleft-notice: FAIL" --base main --require-cargo-deny

  new_cargo_repo missing-cargo-deny MIT
  GATE_ENV=("CARGO_DENY=$WORK/no-such-dir/cargo-deny")
  expect "a missing cargo-deny is skipped by default" 0 "dependency-licence: SKIP" --base main
  expect "--require-cargo-deny refuses a missing cargo-deny" 2 - --base main --require-cargo-deny
  GATE_ENV=()

  new_repo missing-deny-toml
  add_manifest 'license = "MIT"'
  commit "add manifest"
  expect "--require-cargo-deny refuses a missing deny.toml" 2 - --base main --require-cargo-deny
  new_repo without-cargo
  expect "no Cargo manifest leaves the dependency check not applicable" 0 - --base main
  output_names "not applicable is reported" "dependency-licence: n/a"
else
  skip "dependency-licence cases" "cargo and cargo-deny are needed"
fi

# --- documented spec-route paths -------------------------------------------

for path in docs/specs/ docs/sources.md; do
  OUT=""
  if grep -qF -- "$path" "$CONTRIBUTING"; then
    pass "CONTRIBUTING.md names the spec-route path $path"
  else
    fail "CONTRIBUTING.md names the spec-route path $path"
  fi
done

printf 'licence-gate-selftest: %d passed, %d failed, %d skipped\n' "$passed" "$failed" "$skipped"
if [[ "$failed" -eq 0 ]]; then
  exit 0
fi
exit 1
