#!/usr/bin/env bash
# Run the installed update-tools blocks against local Git worktrees.
set -euo pipefail

root=$(cd "$(dirname "$0")/.." && pwd)
fixture=$(mktemp -d)
trap 'rm -rf -- "$fixture"' EXIT
unset GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE GIT_COMMON_DIR
export GIT_CONFIG_GLOBAL=/dev/null GIT_CONFIG_NOSYSTEM=1

guide="$root/.claude/skills/repo/references/update-tools"
for step in update landing; do
  cmp "$guide-$step.md" "$root/.agents/skills/repo/references/update-tools-$step.md"
done

block() {
  awk -v marker="$2" '
    /^[[:space:]]*```bash$/ { body = ""; active = 1; next }
    active && /^[[:space:]]*```$/ {
      if (index(body, marker)) { printf "%s", body; found = 1; exit }
      active = 0
    }
    active { body = body $0 "\n" }
    END { if (!found) exit 1 }
  ' "$1"
}

setup=$(block "$guide-update.md" 'RESYNC=(')
landing=$(block "$guide-landing.md" "Landed on '\$BRANCH'")

run_case() (
  scenario=$1
  case_dir="$fixture/$scenario"
  repo="$case_dir/primary"
  mkdir -p "$repo"
  git -C "$repo" init -qb main
  git -C "$repo" config user.name Fixture
  git -C "$repo" config user.email fixture@example.invalid
  echo initial > "$repo/payload"
  echo unrelated > "$repo/notes"
  echo ignored-file > "$repo/.gitignore"
  git -C "$repo" add .
  git -C "$repo" commit -qm initial
  git -C "$repo" commit --allow-empty -qm reviewed
  base=$(git -C "$repo" rev-parse HEAD)
  git -C "$repo" switch -qc feature/topic

  export LAND_SHAPE=tooling BRANCH=tooling/update-loom LAND="$case_dir/landing"
  export CUR=feature/topic MSG="stage a Loom update" PROTECTION_SOURCE=fixture
  git -C "$repo" worktree add -qb "$BRANCH" "$LAND" "$base"
  # Run the published staging setup; keep all its scratch files in the fixture.
  setup=${setup//<tool-root>/.loom}
  setup=${setup//\/tmp\/update-tools-loom-/$case_dir\/stage-}
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$setup"
  export APPLY LAND_BASE
  [[ "$LAND_BASE" == "$base" ]]
  [[ "${RESYNC[*]:1}" == "--output $APPLY --base $base" ]]
  git -C "$repo" worktree add --detach -q "$APPLY" "$LAND_BASE"
  echo updated > "$APPLY/payload"
  echo installed > "$APPLY/ignored-file"
  git -C "$APPLY" add -f payload ignored-file
  printf '%s\n' payload ignored-file > "$case_dir/changed"

  case "$scenario" in
    switch) git -C "$LAND" switch -q main ;;  # identical OID, different branch
    detach) git -C "$LAND" switch --detach -q "$base" ;;
    rewind) git -C "$LAND" reset -q --keep HEAD^ ;;  # still fast-forwardable
    overlap)
      git -C "$LAND" config merge.autoStash true
      echo local > "$LAND/payload" ;;
    ignored) echo local > "$LAND/ignored-file" ;;
    locked)
      # Try changing HEAD after merge has updated the files, before the ref
      # transaction commits. A check performed only before merge misses this.
      export LOCK_RESULT="$case_dir/switch-result"
      git -C "$repo" config core.hooksPath "$case_dir/hooks"
      mkdir "$case_dir/hooks"
      cat > "$case_dir/hooks/post-merge" <<'HOOK'
#!/bin/sh
if git symbolic-ref HEAD refs/heads/main; then
  echo switched > "$LOCK_RESULT"
else
  echo refused > "$LOCK_RESULT"
fi
HOOK
      chmod +x "$case_dir/hooks/post-merge"
      ;;
    success) echo local > "$LAND/notes" ;;
  esac
  expected=$(git -C "$repo" rev-parse "$BRANCH")
  recipe=${landing//\/tmp\/update-tools-changed.txt/$case_dir\/changed}
  status=0
  bash -c "$recipe" > "$case_dir/transcript" 2>&1 || status=$?
  [[ "$(git -C "$repo" rev-parse main)" == "$base" ]]
  [[ "$(git -C "$repo" rev-parse feature/topic)" == "$base" ]]
  if [[ "$scenario" == success || "$scenario" == locked ]]; then
    [[ $status == 0 && ! -e "$APPLY" ]]
    [[ "$(git -C "$repo" rev-parse "$BRANCH^")" == "$base" ]]
    [[ "$(cat "$LAND/payload")" == updated ]]
    [[ "$(git -C "$LAND" symbolic-ref --short HEAD)" == "$BRANCH" ]]
    if [[ "$scenario" == locked ]]; then
      [[ "$(cat "$LOCK_RESULT")" == refused ]]
      [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    else
      [[ "$(cat "$LAND/notes")" == local ]]
      [[ "$(git -C "$LAND" status --porcelain)" == ' M notes' ]]
    fi
  else
    [[ $status != 0 && -d "$APPLY" ]]
    ! grep -q "Landed on" "$case_dir/transcript" || exit 1
    [[ "$(git -C "$repo" rev-parse "$BRANCH")" == "$expected" ]]
    [[ "$(git -C "$APPLY" rev-parse HEAD^)" == "$base" ]]
    [[ "$(git -C "$APPLY" show HEAD:payload)" == updated ]]
    [[ "$(git -C "$APPLY" show HEAD:ignored-file)" == installed ]]
    case "$scenario" in
      ignored) [[ "$(cat "$LAND/ignored-file")" == local ]] ;;
      overlap) [[ "$(cat "$LAND/payload")" == local ]] ;;
      *) [[ "$(cat "$LAND/payload")" == initial ]] ;;
    esac
  fi
  echo "PASS $scenario"
)

for scenario in switch detach rewind overlap ignored locked success; do
  run_case "$scenario"
done
