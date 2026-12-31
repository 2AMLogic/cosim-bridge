#!/usr/bin/env bash
# Run the installed update-tools blocks against local Git worktrees.
# Pass a Repo Skills checkout at v0.31.14 (with v0.31.11 in its history)
# to also run the installed resync's cross-version preview and install offline.
set -euo pipefail

root=$(cd "$(dirname "$0")/.." && pwd)
fixture=$(mktemp -d "$root/.landing-test-XXXXXXXX")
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

apply_update=$(block "$guide-update.md" "Loom's staged apply")
setup=$(block "$guide-update.md" 'RESYNC=(')
before_apply=$(block "$guide-landing.md" 'update-tools-footprint-')
stage=$(block "$guide-landing.md" 'Stage ONLY those paths')
review=$(block "$guide-landing.md" 'diff --stat')
landing=$(block "$guide-landing.md" "Landed on '\$BRANCH'")
selection=$(block "$guide-update.md" '# Destination for the finished update.')
skip=$(block "$guide-update.md" '# Skip/abort cleanup.')

preview=$(block "$guide-update.md" '/tmp/update-tools-dryrun.txt')
run_preview() {
  # Run the guide in its own shell so it can interpret the dry-run's exit 2.
  bash -c 'RESYNC_CWD=$1; shift; RESYNC=("$@"); source /dev/stdin' bash "$@" \
    <<< "${preview//\/tmp\/update-tools-/$fixture\/}"
}

check_preview_records() (
  cat > "$fixture/records.sh" <<'RECORDS'
cat <<'EOF'
  would update roles/guide.md (managed block)
  would sync .claude/commands/repo/audit.md
  would sync hook.sh (execute bit missing)
  would sync CLAUDE.md
  would sync AGENTS.md
  would add new.md
  would drop retired.md
  would create new.sh
  would remove old.sh
EOF
exit 2
RECORDS
  run_preview "$fixture" bash "$fixture/records.sh"
  [[ "$(cat "$fixture/would-update.txt")" == $'roles/guide.md\n.claude/commands/repo/audit.md\nhook.sh' ]]
  echo "PASS preview-records"
)

check_released_preview() (
  src=$(cd "$1" && pwd -P)
  consumer="$fixture/consumer"
  git init -q "$consumer"
  # Exercise the installed v0.31.11 runner and its consumer metadata and pins.
  git -C "$root" archive HEAD .claude/commands/repo .claude/skills/repo .agents/skills/repo .agents/skills/repo-update-tools \
    .repo/resync-ignore AGENTS.md CLAUDE.md | tar -x -C "$consumer"
  audit=.claude/commands/repo/audit.md
  echo 'consumer audit rule' >> "$consumer/$audit"
  git -C "$consumer" add .
  git -C "$consumer" -c user.name=Fixture -c user.email=fixture@example.invalid commit -qm 'local audit rule'
  installed=$(jq -er .commit "$consumer/.claude/skills/repo/install-metadata.json")
  [[ "$(cat "$src/VERSION")" == 0.31.14 ]]
  run_preview "$consumer" "$consumer/.claude/skills/repo/scripts/resync-installed.sh" --source "$src"
  grep -Eq 'would sync[[:space:]]+\.claude/commands/repo/audit\.md$' "$fixture/dryrun.txt"
  # Apply the guide's source mapping and installed-to-release comparison to
  # the actual command candidates. Only the locally modified command qualifies.
  while IFS= read -r installed_path; do
    case "$installed_path" in
      .claude/commands/repo/*.md)
        upstream=$(git -C "$src" diff --name-only "$installed"..HEAD -- "${installed_path#.claude/}")
        if [[ -z $upstream ]]; then echo "$installed_path"; fi ;;
    esac
  done < "$fixture/would-update.txt" > "$fixture/flagged-commands"
  [[ "$(cat "$fixture/flagged-commands")" == "$audit" ]]
  [[ "$(tail -1 "$consumer/$audit")" == 'consumer audit rule' ]]
  echo "PASS released-preview ($audit reaches confirmation)"
)

check_released_install() {
  local LAND_SHAPE BRANCH LAND CUR MSG PROTECTION_SOURCE RESYNC APPLY LAND_BASE
  local src repo FOOTPRINT LANDED_COMMIT RESYNC_CWD runtime pin
  local setup="$setup" apply_update="$apply_update"
  src=$(cd "$1" && pwd -P)
  repo="$fixture/consumer"
  export LAND_SHAPE=tooling BRANCH=tooling/released LAND="$fixture/released"
  export CUR=main MSG="update Repo Skills" PROTECTION_SOURCE=fixture
  git -C "$repo" config user.name Fixture
  git -C "$repo" config user.email fixture@example.invalid
  git -C "$repo" worktree add -qb "$BRANCH" "$LAND" HEAD
  setup=${setup//<tool-root>/.claude\/skills\/repo}
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$setup"
  export APPLY LAND_BASE
  RESYNC+=(--source "$src")
  apply_update=${apply_update//<tool-root>/.claude\/skills\/repo}
  run_preview "$RESYNC_CWD" "${RESYNC[@]}"
  # An overlapping draft exists before the footprint, and an unrelated
  # edit arrives just after the actual updater returns.
  echo 'local draft' >> "$LAND/AGENTS.md"
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$before_apply"
  export FOOTPRINT
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$apply_update" > "$fixture/resync.log"
  echo 'late edit' > "$LAND/README.md"
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$stage"
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$review" > "$fixture/release-stat"
  if bash -c "$landing" > "$fixture/refusal" 2>&1; then exit 1; fi
  grep -q 'Local changes overlap the update: .*AGENTS.md' "$fixture/refusal"
  [[ "$(git -C "$LAND" rev-parse HEAD)" == "$LAND_BASE" ]]
  [[ "$(tail -1 "$LAND/AGENTS.md")" == 'local draft' ]]
  LANDED_COMMIT=$(git -C "$APPLY" rev-parse HEAD)
  export LANDED_COMMIT
  mv "$LAND/AGENTS.md" "$fixture/draft"
  git -C "$LAND" restore AGENTS.md
  bash -c "$landing"
  [[ "$(git -C "$LAND" rev-parse HEAD)" == "$LANDED_COMMIT" ]]
  [[ "$(git -C "$LAND" show HEAD:AGENTS.md)" == *v0.31.14* ]]
  [[ "$(git -C "$LAND" show HEAD:AGENTS.md)" != *'local draft'* ]]
  for runtime in .claude .agents; do
    git -C "$LAND" show "HEAD:$runtime/skills/repo/install-metadata.json" |
      jq -e '.version == "0.31.14"' >/dev/null
  done
  for pin in .claude/commands/repo/update-tools.md .agents/skills/repo-update-tools/SKILL.md; do
    git -C "$LAND" diff --exit-code "$LAND_BASE" HEAD -- "$pin"
  done
  [[ "$(cat "$LAND/README.md")" == 'late edit' ]]
  [[ "$(git -C "$LAND" status --porcelain)" == '?? README.md' ]]
  echo "PASS released-install"
}

# A publication that fails partway through must leave the checkout at its base,
# and the retained commit must publish on retry. "stuck" also fails the
# rollback, as a killed process would, so that the retry has to finish it.
check_partial_write() {
  local LAND APPLY BRANCH LAND_SHAPE CUR MSG PROTECTION_SOURCE LAND_BASE FOOTPRINT LANDED_COMMIT REAL_GIT
  local mode case_dir repo stuck
  mode=$1
  case_dir="$fixture/partial-$mode"
  repo="$case_dir/landing"
  mkdir -p "$repo/locked"
  git -C "$repo" init -qb tooling/partial
  git -C "$repo" config user.name Fixture
  git -C "$repo" config user.email fixture@example.invalid
  echo old > "$repo/a-first"
  echo old > "$repo/a-removed"
  echo old > "$repo/locked/file"
  git -C "$repo" add .
  git -C "$repo" commit -qm initial
  export LAND="$repo" APPLY="$case_dir/staging/worktree" BRANCH=tooling/partial
  export LAND_SHAPE=tooling CUR=main MSG=update PROTECTION_SOURCE=fixture
  LAND_BASE=$(git -C "$repo" rev-parse HEAD)
  export LAND_BASE FOOTPRINT="$case_dir"
  git -C "$repo" worktree add -q --detach "$APPLY" "$LAND_BASE"
  echo new > "$APPLY/a-first"
  echo new > "$APPLY/a-added"
  echo new > "$APPLY/locked/file"
  rm "$APPLY/a-removed"
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$stage"
  mkdir "$case_dir/bin"
  REAL_GIT=$(command -v git)
  export REAL_GIT
  # Write every file but one, then fail, as a permission error would.
  cat > "$case_dir/bin/git" <<'WRAPPER'
#!/bin/sh
if [ "$3 $4" = "read-tree -m" ]; then
  "$REAL_GIT" "$@" || exit 1
  "$REAL_GIT" -C "$LAND" show "$LAND_BASE:locked/file" > "$LAND/locked/file"
  exit 128
fi
if [ "$STUCK" = 1 ] && [ "$3" = checkout-index ]; then exit 1; fi
exec "$REAL_GIT" "$@"
WRAPPER
  chmod +x "$case_dir/bin/git"
  stuck=0
  [[ $mode == stuck ]] && stuck=1
  if PATH="$case_dir/bin:$PATH" STUCK=$stuck bash -c "$landing" > "$case_dir/transcript" 2>&1; then exit 1; fi
  [[ "$(git -C "$repo" rev-parse HEAD)" == "$LAND_BASE" ]]
  if [[ $mode == clean ]]; then
    [[ -z "$(git -C "$repo" status --porcelain)" ]]
  else
    grep -q 'Rollback is incomplete' "$case_dir/transcript"
    [[ -n "$(git -C "$repo" status --porcelain)" ]]
  fi
  LANDED_COMMIT=$(sed -n 's/^Retained commit: //p' "$case_dir/transcript")
  export LANDED_COMMIT
  bash -c "$landing" > "$case_dir/retry" 2>&1 || { cat "$case_dir/retry"; exit 1; }
  [[ "$(git -C "$repo" rev-parse HEAD)" == "$LANDED_COMMIT" ]]
  [[ -z "$(git -C "$repo" status --porcelain)" ]]
  [[ ! -e "$(git -C "$repo" rev-parse --git-path update-tools-writing)" ]]
  echo "PASS partial-write-$mode"
}

# Skipping a tool must not stop the next run from creating the same branch.
check_skip_then_retry() {
  local LAND APPLY BRANCH LAND_SHAPE CUR DEFAULT FORCE_BRANCH PROTECTION_SOURCE LAND_BASE
  local STAGING_ROOT RESYNC RESYNC_CWD
  local case_dir repo choose detector setup="$setup"
  case_dir="$fixture/skip"
  repo="$case_dir/primary"
  mkdir -p "$repo"
  git -C "$repo" init -qb main
  git -C "$repo" -c user.name=Fixture -c user.email=fixture@example.invalid commit -q --allow-empty -m initial
  git -C "$repo" remote add origin "$repo"
  git -C "$repo" fetch -q origin
  git -C "$repo" remote set-head origin main
  choose=${selection//<this-repo>/$repo}
  setup=${setup//<tool-root>/.claude\/skills\/repo}
  export CUR=main DEFAULT=main FORCE_BRANCH=1
  # The guide's own detector; --branch short-circuits it before any forge call.
  detector=$(block "$guide-update.md" 'default_branch_requires_pr() {')
  # shellcheck source=/dev/null
  source /dev/stdin <<< "${detector//<this-repo>/$repo}"
  for _ in first second; do
    # shellcheck source=/dev/null
    source /dev/stdin <<< "$choose"
    # shellcheck source=/dev/null
    source /dev/stdin <<< "$setup"
    # shellcheck source=/dev/null
    source /dev/stdin <<< "$skip"
    [[ ! -e "$LAND" && ! -e "$APPLY" ]]
    if git -C "$repo" show-ref -q "refs/heads/tooling/update-<tool>-<new>"; then exit 1; fi
  done
  echo "PASS skip-then-retry"
}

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
  printf '%s\n' ignored-file ignored-parent > "$repo/.gitignore"
  if [[ $scenario == dir-* ]]; then
    mkdir "$repo/tracked-dir"
    echo original > "$repo/tracked-dir/one"
  fi
  if [[ $scenario == direct-hook ]]; then
    mkdir "$repo/.githooks"
    cat > "$repo/.githooks/post-commit" <<'HOOK'
#!/bin/sh
git rev-parse HEAD >> "$HOOK_LOG"
HOOK
    chmod +x "$repo/.githooks/post-commit"
    export HOOK_LOG="$case_dir/commits"
    git -C "$repo" config core.hooksPath .githooks
  fi
  git -C "$repo" add .
  git -C "$repo" commit -qm initial
  git -C "$repo" commit --allow-empty -qm reviewed
  base=$(git -C "$repo" rev-parse HEAD)
  git -C "$repo" switch -qc feature/topic

  export LAND_SHAPE=tooling BRANCH=tooling/update-loom LAND="$case_dir/landing"
  export CUR=feature/topic MSG="stage a Loom update" PROTECTION_SOURCE=fixture
  if [[ $scenario == feature-* ]]; then
    export LAND_SHAPE=feature BRANCH=feature/topic
  fi
  if [[ $scenario == locked ]]; then
    git -C "$repo" switch -q main
    echo different > "$repo/different-file"
    git -C "$repo" add different-file
    git -C "$repo" commit -qm different
    git -C "$repo" switch -q feature/topic
  fi
  if [[ $scenario == merge ]]; then
    git -C "$repo" switch -qc integrate
    git -C "$repo" commit --allow-empty -qm integrate
    git -C "$repo" switch -q feature/topic
  fi
  main_tip=$(git -C "$repo" rev-parse main)
  # Use the published checkout paths so relative hooks run as in production.
  if [[ $scenario == direct-* || $scenario == feature-* ]]; then
    setup=${setup//<tool-root>/.claude\/skills\/repo}
    [[ $scenario == feature-* ]] || BRANCH=tooling/update-repo-skills
    MSG="update Repo Skills"
  else
    setup=${setup//<tool-root>/.loom}
  fi
  if [[ $scenario == feature-* ]]; then
    export LAND="$repo"   # the primary checkout, where the operator is working
  else
    git -C "$repo" worktree add -qb "$BRANCH" "$LAND" "$base"
  fi
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$setup"
  export APPLY LAND_BASE
  [[ "$LAND_BASE" == "$base" ]]
  if [[ $scenario == direct-* || $scenario == feature-* ]]; then
    [[ "$APPLY" != "$LAND" && "$RESYNC_CWD" == "$APPLY" ]]
    [[ "${RESYNC[0]}" == "$APPLY/.claude/skills/repo/scripts/resync-installed.sh" ]]
    [[ "$(git -C "$APPLY" rev-parse HEAD)" == "$base" ]]
    [[ "$(dirname "$STAGING_ROOT")" == "$(dirname "$LAND")" ]]
  else
    [[ "${RESYNC[*]:1}" == "--output $APPLY --base $base" ]]
    git -C "$repo" worktree add --detach -q "$APPLY" "$LAND_BASE"
  fi
  if [[ $scenario == direct-early-stage ]]; then
    echo draft > "$LAND/notes"
  fi
  # Run the actual footprint and staging blocks around the installer writes.
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$before_apply"
  export FOOTPRINT
  if [[ $scenario == direct-overlap ]]; then
    echo draft > "$LAND/payload"
  fi
  echo updated > "$APPLY/payload"
  if [[ $scenario == direct-late-edit ]]; then
    echo draft > "$LAND/notes"
  fi
  echo installed > "$APPLY/ignored-file"
  git -C "$APPLY" add -f ignored-file
  if [[ $scenario == direct-success ]]; then
    odd_name=$'release [1]\tline\nbreak'
    echo literal > "$APPLY/$odd_name"
  fi
  if [[ $scenario == parent-ignored ]]; then
    mkdir "$APPLY/ignored-parent"
    echo child > "$APPLY/ignored-parent/child"
    git -C "$APPLY" add -f ignored-parent/child
  fi
  if [[ $scenario == dir-* ]]; then
    git -C "$APPLY" rm -q tracked-dir/one
    echo replacement > "$APPLY/tracked-dir"
  fi
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$stage"

  if [[ $scenario == direct-early-stage ]]; then
    # Staging a local draft after the footprint must preserve its index entry.
    git -C "$LAND" add notes
  fi
  if [[ $scenario == direct-repatch ]]; then
    # Reapplying the consumer edit restores this path to its base contents.
    git -C "$APPLY" restore --source=HEAD --staged --worktree -- payload
  fi
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$review" > "$case_dir/diffstat"

  case "$scenario" in
    feature-switch) git -C "$LAND" switch -q main ;;  # identical OID
    switch|direct-switch) git -C "$LAND" switch -q main ;;  # identical OID, different branch
    detach) git -C "$LAND" switch --detach -q "$base" ;;
    direct-restaged)
      echo later > "$LAND/payload"
      git -C "$LAND" add payload ;;
    deleted) rm -- "$LAND/payload" ;;
    parent-ignored) echo local > "$LAND/ignored-parent" ;;
    dir-untracked) echo local > "$LAND/tracked-dir/extra" ;;
    dir-ignored) echo local > "$LAND/tracked-dir/ignored-file" ;;
    dir-staged)
      echo local > "$LAND/tracked-dir/one"
      git -C "$LAND" add tracked-dir/one ;;
    merge) git -C "$LAND" merge -q --no-commit --no-ff integrate ;;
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
  status=0
  bash -c "$landing" > "$case_dir/transcript" 2>&1 || status=$?
  [[ "$(git -C "$repo" rev-parse main)" == "$main_tip" ]]
  if [[ $scenario == feature-success ]]; then
    [[ $status == 0 ]] || { cat "$case_dir/transcript"; exit 1; }
    [[ "$(git -C "$repo" rev-parse feature/topic^)" == "$base" ]]
    [[ "$(git -C "$repo" show main:payload)" == initial ]]
    [[ "$(git -C "$repo" show feature/topic:payload)" == updated && ! -d "$APPLY" ]]
    [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    echo "PASS $scenario"
    return
  fi
  [[ "$(git -C "$repo" rev-parse feature/topic)" == "$base" ]]
  if [[ $scenario == feature-switch ]]; then
    [[ $status != 0 && -d "$APPLY" ]]
    [[ "$(git -C "$LAND" symbolic-ref --short HEAD)" == main ]]
    [[ "$(git -C "$repo" show main:payload)" == initial && "$(cat "$LAND/payload")" == initial ]]
    [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    echo "PASS $scenario"
    return
  fi
  case "$scenario" in
  success|staged|direct-success|direct-hook|direct-index|direct-late-edit|direct-early-stage|direct-repatch|locked|dir-clean)
    [[ $status == 0 ]] || { cat "$case_dir/transcript"; exit 1; }
    [[ -d "$LAND" ]]
    if git -C "$repo" worktree list --porcelain | grep -q '^detached$'; then exit 1; fi
    [[ "$(git -C "$repo" rev-parse "$BRANCH^")" == "$base" ]]
    if [[ $scenario == direct-repatch ]]; then
      [[ "$(cat "$LAND/payload")" == initial && "$(git -C "$LAND" diff --name-only HEAD^ HEAD)" == ignored-file ]]
    else
      [[ "$(cat "$LAND/payload")" == updated ]]
    fi
    [[ "$(git -C "$LAND" symbolic-ref --short HEAD)" == "$BRANCH" ]]
    if [[ "$scenario" == locked ]]; then
      [[ "$(cat "$LOCK_RESULT")" == refused ]]
      [[ ! -e "$LAND/different-file" ]]
      [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    elif [[ $scenario == staged ]]; then
      [[ "$(git -C "$LAND" show :notes)" == local ]]
      [[ "$(cat "$LAND/notes")" == "$before_notes" ]]
      [[ "$(git -C "$LAND" status --porcelain)" == "$before" ]]
    elif [[ $scenario == dir-clean ]]; then
      [[ "$(cat "$LAND/tracked-dir")" == replacement ]]
      [[ "$(git -C "$LAND" show HEAD:tracked-dir)" == replacement ]]
      [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    elif [[ $scenario == direct-hook ]]; then
      [[ "$(tail -1 "$HOOK_LOG")" == "$(git -C "$LAND" rev-parse HEAD)" ]]
      [[ "$(wc -l < "$HOOK_LOG")" == 3 ]]
    elif [[ $scenario == direct-index ]]; then
      [[ "$(git -C "$LAND" show :notes)" == local && "$(git -C "$LAND" show HEAD:notes)" == unrelated ]]
    elif [[ $scenario == direct-early-stage || $scenario == direct-late-edit ]]; then
      [[ "$(git -C "$LAND" status --porcelain)" == "$before" ]]
      [[ "$(git -C "$LAND" show HEAD:notes)" == unrelated && "$(cat "$LAND/notes")" == draft ]]
      [[ "$(git -C "$LAND" diff --name-only HEAD^ HEAD)" == $'ignored-file\npayload' ]]
    elif [[ $scenario == direct-success || $scenario == direct-repatch ]]; then
      if [[ $scenario == direct-success ]]; then [[ "$(git -C "$LAND" show "HEAD:$odd_name")" == literal ]]; fi
      [[ -z "$(git -C "$LAND" status --porcelain)" ]]
    else
      [[ "$(cat "$LAND/notes")" == local ]]
      [[ "$(git -C "$LAND" status --porcelain)" == ' M notes' ]]
    fi ;;
  *)
    [[ $status != 0 && -d "$APPLY" ]]
    ! grep -q "Landed on" "$case_dir/transcript" || exit 1
    [[ "$(git -C "$repo" rev-parse "$BRANCH")" == "$expected" ]]
    LANDED_COMMIT=$(sed -n 's/^Retained commit: //p' "$case_dir/transcript")
    [[ "$(git -C "$APPLY" rev-parse HEAD)" == "$LANDED_COMMIT" ]]
    [[ "$(git -C "$APPLY" rev-parse HEAD^)" == "$base" ]]
    [[ "$(git -C "$APPLY" show HEAD:payload)" == updated ]]
    [[ "$(git -C "$APPLY" show HEAD:ignored-file)" == installed ]]
    [[ "$(git -C "$LAND" status --porcelain)" == "$before" ]]
    case "$scenario" in
      dir-*)
        [[ "$(git -C "$APPLY" show HEAD:tracked-dir)" == replacement ]]
        case "$scenario" in
          dir-untracked) [[ "$(cat "$LAND/tracked-dir/extra")" == local ]] ;;
          dir-ignored) [[ "$(cat "$LAND/tracked-dir/ignored-file")" == local ]] ;;
          dir-staged) [[ "$(git -C "$LAND" show :tracked-dir/one)" == local ]] ;;
        esac ;;
      parent-ignored)
        [[ "$(cat "$LAND/ignored-parent")" == local ]]
        [[ "$(git -C "$APPLY" show HEAD:ignored-parent/child)" == child ]] ;;
      deleted) [[ ! -e "$LAND/payload" && "$(git -C "$LAND" show :payload)" == initial ]] ;;
      merge)
        [[ "$(git -C "$LAND" rev-parse MERGE_HEAD)" == "$(git -C "$repo" rev-parse integrate)" ]]
        git -C "$LAND" merge --abort
        export LANDED_COMMIT
        bash -c "$landing"
        [[ "$(git -C "$LAND" rev-parse HEAD)" == "$LANDED_COMMIT" ]] ;;
      busy) [[ "$(cat "$index_lock")" == occupied ]] ;;
      ignored) [[ "$(cat "$LAND/ignored-file")" == local ]] ;;
      overlap|direct-switch)
        export LANDED_COMMIT
        # A retry must repeat the original guard while the refusal persists.
        if bash -c "$landing" >> "$case_dir/transcript" 2>&1; then exit 1; fi
        [[ "$(git -C "$APPLY" rev-parse HEAD)" == "$LANDED_COMMIT" ]]
        [[ "$(git -C "$repo" rev-parse "$BRANCH")" == "$expected" ]]
        if [[ $scenario == overlap ]]; then
          [[ "$(cat "$LAND/payload")" == local ]]
          git -C "$LAND" restore payload
        else
          git -C "$LAND" switch -q "$BRANCH"
        fi
        bash -c "$landing"
        [[ "$(git -C "$repo" rev-parse "$BRANCH")" == "$LANDED_COMMIT" ]]
        [[ ! -d "$APPLY" && "$(cat "$LAND/payload")" == updated ]]
        [[ -z "$(git -C "$LAND" status --porcelain)" ]] ;;
      direct-restaged) [[ "$(cat "$LAND/payload")" == later ]] ;;
      direct-overlap) [[ "$(cat "$LAND/payload")" == draft && "$(git -C "$LAND" show :payload)" == initial ]] ;;
      *) [[ "$(cat "$LAND/payload")" == initial ]] ;;
    esac ;;
  esac
  echo "PASS $scenario"
)

for scenario in direct-hook direct-late-edit direct-overlap direct-switch direct-rewind direct-index direct-success \
                switch detach rewind overlap ignored busy locked staged success \
                feature-switch feature-success \
                direct-early-stage direct-restaged direct-repatch deleted parent-ignored dir-clean dir-untracked dir-ignored dir-staged merge; do
  run_case "$scenario"
done

check_partial_write clean
check_partial_write stuck
check_skip_then_retry
check_preview_records
if (( $# > 0 )); then
  check_released_preview "$1"
  check_released_install "$1"
fi
