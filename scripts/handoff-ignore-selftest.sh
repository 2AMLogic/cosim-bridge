#!/usr/bin/env bash
# Verify that a fresh checkout satisfies the Repo Skills handoff ignore check.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

note=.claude/handoff.md
if ! git check-ignore --quiet -- "$note" ||
    [[ "$(git check-ignore --verbose -- "$note")" != .gitignore:* ]]; then
    printf '%s must be ignored by the repository .gitignore\n' "$note" >&2
    exit 1
fi
