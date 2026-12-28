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
  if [[ $scenario == locked ]]; then
    git -C "$repo" switch -q main
    echo different > "$repo/different-file"
    git -C "$repo" add different-file
    git -C "$repo" commit -qm different
    git -C "$repo" switch -q feature/topic
  fi
  main_tip=$(git -C "$repo" rev-parse main)
  # Run the published preview setup with scratch files inside the fixture.
  if [[ $scenario == direct-* ]]; then
    setup=${setup//<tool-root>/.claude\/skills\/repo}
    BRANCH=tooling/update-repo-skills
    MSG="update Repo Skills"
  else
    setup=${setup//<tool-root>/.loom}
  fi
  setup=${setup//\/tmp\/update-tools-loom-/$case_dir\/stage-}
  git -C "$repo" worktree add -qb "$BRANCH" "$LAND" "$base"
  APPLY="$LAND"
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$setup"
  export APPLY LAND_BASE
  [[ "$LAND_BASE" == "$base" ]]
  if [[ $scenario == direct-* ]]; then
    [[ "$APPLY" == "$LAND" ]]
  else
    [[ "${RESYNC[*]:1}" == "--output $APPLY --base $base" ]]
    git -C "$repo" worktree add --detach -q "$APPLY" "$LAND_BASE"
  fi
  echo updated > "$APPLY/payload"
  echo installed > "$APPLY/ignored-file"
  git -C "$APPLY" add -f payload ignored-file
  printf '%s\n' payload ignored-file > "$case_dir/changed"

  case "$scenario" in
    switch|direct-switch) git -C "$LAND" switch -q main ;;  # identical OID, different branch
    detach) git -C "$LAND" switch --detach -q "$base" ;;
    direct-index)
      mkdir "$case_dir/hooks"
      git -C "$repo" config core.hooksPath "$case_dir/hooks"
      cat > "$case_dir/hooks/post-commit" <<'HOOK'
#!/bin/sh
unset GIT_INDEX_FILE GIT_DIR GIT_WORK_TREE
echo local > "$LAND/notes"
git -C "$LAND" add notes
HOOK
      chmod +x "$case_dir/hooks/post-commit" ;;
    direct-rewind) git -C "$LAND" update-ref HEAD HEAD^ "$base" ;;
    rewind) git -C "$LAND" reset -q --keep HEAD^ ;;  # still fast-forwardable
    overlap)
      git -C "$LAND" config merge.autoStash true
      echo local > "$LAND/payload" ;;
    busy)
      index_lock=$(git -C "$LAND" rev-parse --path-format=absolute --git-path index).lock
      echo occupied > "$index_lock" ;;
    ignored) echo local > "$LAND/ignored-file" ;;
    locked)
      # Inject an ordinary checkout between the file update and ref commit.
      # Run it as an independent process using the real worktree index.
      export LOCK_RESULT="$case_dir/switch-result" REAL_GIT
      REAL_GIT=$(command -v git)
      mkdir "$case_dir/bin"
      cat > "$case_dir/bin/git" <<'WRAPPER'
#!/bin/sh
if [ "$3" = read-tree ]; then
  "$REAL_GIT" "$@" || exit 1
  unset GIT_INDEX_FILE
  if "$REAL_GIT" -C "$LAND" switch main; then
    echo switched > "$LOCK_RESULT"
  else
    echo refused > "$LOCK_RESULT"
  fi
  exit 0
fi
exec "$REAL_GIT" "$@"
WRAPPER
      chmod +x "$case_dir/bin/git"
      export PATH="$case_dir/bin:$PATH"
      ;;
    success) echo local > "$LAND/notes" ;;
    staged)
      echo local > "$LAND/notes"
      git -C "$LAND" add notes
      echo extra >> "$LAND/notes" ;;
  esac
  before_notes=$(cat "$LAND/notes")
  before=$(git -C "$LAND" status --porcelain)
  expected=$(git -C "$repo" rev-parse "$BRANCH")
  recipe=${landing//\/tmp\/update-tools-changed.txt/$case_dir\/changed}
  recipe=${recipe//\/tmp\/update-tools-direct-/$case_dir\/direct-}
  status=0
  bash -c "$recipe" > "$case_dir/transcript" 2>&1 || status=$?
  [[ "$(git -C "$repo" rev-parse main)" == "$main_tip" ]]
  [[ "$(git -C "$repo" rev-parse feature/topic)" == "$base" ]]
  if [[ $scenario == success || $scenario == staged || $scenario == direct-success || $scenario == locked ]]; then
    [[ $status == 0 ]] || { cat "$case_dir/transcript"; exit 1; }
    [[ -d "$LAND" ]]
    if git -C "$repo" worktree list --porcelain | grep -q '^detached$'; then exit 1; fi
    [[ "$(git -C "$repo" rev-parse "$BRANCH^")" == "$base" ]]
    [[ "$(cat "$LAND/payload")" == updated ]]
    [[ "$(git -C "$LAND" symbolic-ref --short HEAD)" == "$BRANCH" ]]
    if [[ "$scenario" == locked ]]; then
      [[ "$(cat "$LOCK_RESULT")" == refused ]]
      [[ ! -e "$LAND/different-file" ]]
      [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    elif [[ $scenario == staged ]]; then
      [[ "$(git -C "$LAND" show :notes)" == local ]]
      [[ "$(cat "$LAND/notes")" == "$before_notes" ]]
      [[ "$(git -C "$LAND" status --porcelain)" == "$before" ]]
    elif [[ $scenario == direct-success ]]; then
      [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    else
      [[ "$(cat "$LAND/notes")" == local ]]
      [[ "$(git -C "$LAND" status --porcelain)" == ' M notes' ]]
    fi
  else
    [[ $status != 0 && -d "$APPLY" ]]
    ! grep -q "Landed on" "$case_dir/transcript" || exit 1
    [[ "$(git -C "$repo" rev-parse "$BRANCH")" == "$expected" ]]
    if [[ $scenario == direct-* ]]; then
      [[ "$(git -C "$LAND" show :payload)" == updated ]]
      APPLY=$(sed -n 's/^Retained checkout: //p' "$case_dir/transcript")
      DIRECT_TREE=$(sed -n 's/^Direct tree: //p' "$case_dir/transcript")
      [[ -n "$DIRECT_TREE" ]]
    fi
    LANDED_COMMIT=$(sed -n 's/^Retained commit: //p' "$case_dir/transcript")
    [[ "$(git -C "$APPLY" rev-parse HEAD)" == "$LANDED_COMMIT" ]]
    [[ "$(git -C "$APPLY" rev-parse HEAD^)" == "$base" ]]
    [[ "$(git -C "$APPLY" show HEAD:payload)" == updated ]]
    [[ "$(git -C "$APPLY" show HEAD:ignored-file)" == installed ]]
    case "$scenario" in
      busy) [[ "$(cat "$index_lock")" == occupied ]] ;;
      ignored) [[ "$(cat "$LAND/ignored-file")" == local ]] ;;
      overlap|direct-switch)
        export LANDED_COMMIT DIRECT_TREE
        # A retry must repeat the original guard while the refusal persists.
        if bash -c "$recipe" >> "$case_dir/transcript" 2>&1; then exit 1; fi
        [[ "$(git -C "$APPLY" rev-parse HEAD)" == "$LANDED_COMMIT" ]]
        [[ "$(git -C "$repo" rev-parse "$BRANCH")" == "$expected" ]]
        if [[ $scenario == overlap ]]; then
          [[ "$(cat "$LAND/payload")" == local ]]
          git -C "$LAND" restore payload
        else
          git -C "$LAND" switch -q "$BRANCH"
        fi
        bash -c "$recipe"
        [[ "$(git -C "$repo" rev-parse "$BRANCH")" == "$LANDED_COMMIT" ]]
        [[ ! -d "$APPLY" && "$(cat "$LAND/payload")" == updated ]]
        [[ -z "$(git -C "$LAND" status --porcelain)" ]] ;;
      direct-index) [[ "$(git -C "$LAND" show :notes)" == local ]] ;;
      direct-*) [[ "$(cat "$LAND/payload")" == updated ]] ;;
      *) [[ "$(cat "$LAND/payload")" == initial ]] ;;
    esac
  fi
  echo "PASS $scenario"
)

for scenario in direct-switch direct-rewind direct-index direct-success \
                switch detach rewind overlap ignored busy locked staged success; do
  run_case "$scenario"
done
