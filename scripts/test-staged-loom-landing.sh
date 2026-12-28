#!/usr/bin/env bash
# Run the installed update-tools blocks against local Git worktrees.
# Pass a Repo Skills checkout at v0.31.14 (with v0.31.11 in its history)
# to also run the installed resync's cross-version preview without network access.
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
before_apply=$(block "$guide-landing.md" 'update-tools-footprint-')
stage=$(block "$guide-landing.md" 'Stage ONLY those paths')
review=$(block "$guide-landing.md" 'diff --stat')
landing=$(block "$guide-landing.md" "Landed on '\$BRANCH'")

preview=$(block "$guide-update.md" '/tmp/update-tools-dryrun.txt')
run_preview() {
  # Run the guide in its own shell so it can interpret the dry-run's exit 2.
  bash -c 'LAND=$1; shift; RESYNC=("$@"); source /dev/stdin' bash "$@" \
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
  git -C "$root" archive HEAD .claude/commands/repo .claude/skills/repo .agents/skills/repo \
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

check_preview_records
if (( $# > 0 )); then check_released_preview "$1"; fi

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
  if [[ $scenario == merge ]]; then
    git -C "$repo" switch -qc integrate
    git -C "$repo" commit --allow-empty -qm integrate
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
  if [[ $scenario == direct-early-stage ]]; then
    echo draft > "$LAND/notes"
  fi
  # Run the actual footprint and staging blocks around the installer writes.
  before_apply=${before_apply//\/tmp\/update-tools-/$case_dir\/}
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$before_apply"
  export FOOTPRINT
  echo updated > "$APPLY/payload"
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
    # Stage a pre-existing draft between the real footprint and the first tree snapshot.
    git -C "$LAND" add notes
    before_review=$(git -C "$LAND" status --porcelain)
    if bash -c "$review" > "$case_dir/review-log" 2>&1; then exit 1; fi
    grep -Fq "'notes' is outside the installer footprint" "$case_dir/review-log"
    [[ "$(git -C "$LAND" status --porcelain)" == "$before_review" ]]
    [[ "$(git -C "$LAND" show :notes)" == draft && "$(git -C "$LAND" rev-parse HEAD)" == "$base" ]]
    git -C "$LAND" restore --staged notes
  fi
  if [[ $scenario == direct-repatch ]]; then
    # Reapplying the consumer edit restores this path to its base contents.
    git -C "$LAND" restore --source=HEAD --staged --worktree -- payload
  fi
  # shellcheck source=/dev/null
  source /dev/stdin <<< "$review" > "$case_dir/diffstat"
  export DIRECT_TREE

  case "$scenario" in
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
  recipe=${landing//\/tmp\/update-tools-/$case_dir\/}
  status=0
  bash -c "$recipe" > "$case_dir/transcript" 2>&1 || status=$?
  [[ "$(git -C "$repo" rev-parse main)" == "$main_tip" ]]
  [[ "$(git -C "$repo" rev-parse feature/topic)" == "$base" ]]
  case "$scenario" in
  success|staged|direct-success|direct-early-stage|direct-repatch|locked|dir-clean)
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
    elif [[ $scenario == direct-early-stage ]]; then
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
    if [[ $scenario == direct-* ]]; then
      if [[ $scenario == direct-restaged ]]; then
        [[ "$(git -C "$LAND" show :payload)" == later ]]
      else
        [[ "$(git -C "$LAND" show :payload)" == updated ]]
      fi
      APPLY=$(sed -n 's/^Retained checkout: //p' "$case_dir/transcript")
      DIRECT_TREE=$(sed -n 's/^Direct tree: //p' "$case_dir/transcript")
      [[ -n "$DIRECT_TREE" ]]
    fi
    LANDED_COMMIT=$(sed -n 's/^Retained commit: //p' "$case_dir/transcript")
    [[ "$(git -C "$APPLY" rev-parse HEAD)" == "$LANDED_COMMIT" ]]
    [[ "$(git -C "$APPLY" rev-parse HEAD^)" == "$base" ]]
    [[ "$(git -C "$APPLY" show HEAD:payload)" == updated ]]
    [[ "$(git -C "$APPLY" show HEAD:ignored-file)" == installed ]]
    if [[ $scenario != direct-index ]]; then
      [[ "$(git -C "$LAND" status --porcelain)" == "$before" ]]
    fi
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
        bash -c "$recipe"
        [[ "$(git -C "$LAND" rev-parse HEAD)" == "$LANDED_COMMIT" ]] ;;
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
      direct-restaged) [[ "$(cat "$LAND/payload")" == later ]] ;;
      direct-index) [[ "$(git -C "$LAND" show :notes)" == local ]] ;;
      direct-*) [[ "$(cat "$LAND/payload")" == updated ]] ;;
      *) [[ "$(cat "$LAND/payload")" == initial ]] ;;
    esac ;;
  esac
  echo "PASS $scenario"
)

for scenario in direct-switch direct-rewind direct-index direct-success \
                switch detach rewind overlap ignored busy locked staged success \
                direct-early-stage direct-restaged direct-repatch deleted parent-ignored dir-clean dir-untracked dir-ignored dir-staged merge; do
  run_case "$scenario"
done
