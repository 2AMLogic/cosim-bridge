# `/repo:update-tools` Reference — Landing (step 5)

Companion to `commands/repo/update-tools.md` (steps 4–5). Read item 1 in step 4, before applying the update, then finish the remaining landing procedure in step 5. The default landing behavior and explicit confirmation for pushing the `tooling/…` branch stay inline in the command.

1. **Isolate the installer's footprint.** Reserve a private directory for this
   update's path lists. For a direct install, record pre-existing edits after
   confirmation and before applying. Use the same `$FOOTPRINT` for the rest
   of this tool's run.

   ```bash
   FOOTPRINT=$(mktemp -d /tmp/update-tools-footprint-XXXXXXXX) || exit 1
   if [ "$APPLY" = "$LAND" ]; then
     landing_root=$(git -C "$LAND" rev-parse --show-toplevel) || exit 1
     ( cd "$FOOTPRINT" && git -C "$landing_root" status --porcelain=v1 --no-renames -z --untracked-files=all > before ) || exit 1
   fi
   ```

   After applying, collect the paths in `$APPLY`. A direct install uses the
   paths that became dirty during the install. A fresh detached Loom checkout
   uses its entire status. NUL-delimited records preserve literal filenames,
   including both sides of a rename. Include individual untracked files even
   when the user's status settings hide them.

```bash
# Stage ONLY those paths with working-tree changes. An installer can
# already have staged a removal, in which case git add has no file to add.
python3 - "$APPLY" "$LAND" "$FOOTPRINT" <<'PY' || exit 1
import subprocess
import sys
from pathlib import Path

apply, land, footprint = sys.argv[1:]
scratch = Path(footprint)
git = ["git", "-C", apply, "--literal-pathspecs"]

def entries(status):
    return {record[3:]: record[:2] for record in status.split(b"\0") if record}

post = entries(subprocess.check_output(git + [
    "status", "--porcelain=v1", "--no-renames", "-z", "--untracked-files=all"
]))
before = entries((scratch / "before").read_bytes()) if apply == land else {}
changed = sorted(post.keys() - before.keys())
(scratch / "paths").write_bytes(b"".join(path + b"\0" for path in changed))
to_stage = b"".join(path + b"\0" for path in changed if post[path][1:] != b" ")
if to_stage:
    subprocess.run(git + ["add", "--pathspec-from-file=-", "--pathspec-file-nul"],
                   input=to_stage, check=True)
PY
```

   An empty `$FOOTPRINT/paths` means the installer changed nothing. Report
   "already current" and skip the commit. The tooling block below also removes
   an idle Loom staging checkout after Git verifies that it is clean.

2. **Cross-check the flagged set before committing.** Staging is the last point
   at which a dropped repo-local patch is still cheap to recover, so show the
   per-file diffstat and the net line delta of everything the installer
   touched:

```bash
comparison=(--cached)
if [ -s "$FOOTPRINT/paths" ] && [ "$LAND_SHAPE" = tooling ] && [ "$APPLY" = "$LAND" ]; then
  # Review and commit the same immutable tree. Compare its complete diff
  # to the installer footprint before accepting it from a shared index.
  DIRECT_TREE=$(git -C "$LAND" write-tree) || exit 1
  python3 - "$LAND" "$LAND_BASE" "$DIRECT_TREE" "$FOOTPRINT/paths" <<'PY' || exit 1
import os
import subprocess
import sys
from pathlib import Path

land, base, tree, footprint = sys.argv[1:]
git = ["git", "-C", land, "--literal-pathspecs"]
staged = subprocess.check_output(git + [
    "diff", "--ignore-submodules=none", "--no-renames", "--name-only", "-z", base, tree, "--"
])
expected = set(Path(footprint).read_bytes().split(b"\0"))
actual = set(staged.split(b"\0"))
outside = actual - expected
if outside:
    sys.exit(f"Path {os.fsdecode(min(outside))!r} is outside the installer footprint. "
             "Inspect the preserved index before retrying.")
# Reapplying a consumer patch can restore the exact base bytes. An omitted
# path must be clean, including a newly added file that someone unstaged.
missing = expected - actual
if missing:
    dirty = subprocess.check_output(git + [
        "status", "--porcelain=v1", "--untracked-files=all", "--ignored", "--", *sorted(missing)
    ])
    if dirty:
        sys.exit("Installer changes missing from the staged tree: " + os.fsdecode(dirty).rstrip())
    Path(footprint).write_bytes(staged)
PY
  comparison=("$LAND_BASE" "$DIRECT_TREE")
fi
paths=()
while IFS= read -r -d '' path; do paths+=("$path"); done < "$FOOTPRINT/paths"
if (( ${#paths[@]} )); then
  git -C "$APPLY" --literal-pathspecs diff --stat "${comparison[@]}" -- "${paths[@]}" || exit 1
  git -C "$APPLY" --literal-pathspecs diff --no-renames --numstat "${comparison[@]}" -- "${paths[@]}" \
    | awk -F '\t' '{printf "%+d\t%s\n", $1 - $2, $3}' | sort -n
fi
```

   **Any file from step 4's `LOCAL MODIFICATIONS` set whose net delta is
   negative must be called out by name in the landing summary** — e.g.
   `roles/guide.md: -81 lines — flagged local modification was overwritten;
   re-apply before committing`. Never let it land silently. If the operator
   chose *apply and re-patch*, re-apply the patch **now**, before the commit,
   stage the correction and rerun the cross-check above until that file is no longer
   net-negative; if the patch will not re-apply cleanly, stop and report
   rather than committing the loss.

   A net-negative file that was **not** in the flagged set is normally a
   genuine upstream trim — mention it in the summary, but it needs no action.
   If step 4 flagged nothing, say so explicitly ("no repo-local modifications
   flagged") so the absence is a reported result rather than an unasked
   question.

   On Loom's staged path the staged set is the staging checkout's whole
   status, so this is also where a path that is *not* the update's would show
   — one a checkout hook left behind when the staging worktree was created
   (the resync warns when it sees such paths, and its own printed `git add`
   leaves them out). Unstage it before the commit (`git -C "$APPLY"
   restore --staged -- <path>`); never let it ride along in the update commit,
   and never widen the staging to `git add -A`.

3. **Commit + land on the checkout step 4 selected — without ever committing
   straight to the default branch.**

   A confirmed bump is safe to fast-forward-merge into *local* `$DEFAULT` on an
   unprotected repo (the `default` shape, unchanged below). But when
   `<this-repo>`'s default branch carries a PR-required ruleset or legacy
   branch protection, that local merge is a dead end: the resulting commit
   cannot be pushed straight to `$DEFAULT`, and the only way out by hand is to
   cherry-pick it onto a fresh branch off `origin/$DEFAULT`, open a PR, and
   reset local `$DEFAULT` afterwards (repo#530). That is why step 4 selected
   the checkout *before* the update ran: on the `tooling` shape every commit
   is made in a detached checkout based on the preview. Loom supplies that
   checkout through `--output`. For direct installers the block copies the
   staged tree into a disposable worktree before committing. Git locks the
   landing index, HEAD and branch before publishing the update.
   Choose the block for `$LAND_SHAPE`.

   ```bash
   MSG="chore(tooling): update <tool> <old>→<new>"
   # Commit-drift update (version identical on both sides): <old>→<new> would
   # read "0.9.0→0.9.0" and say nothing. Use the installed commits instead:
   #   chore(tooling): update <tool> 0.9.0 (abc1234→def5678)
   #
   # Loom is the exception — use its own recognized subject (see below):
   #   MSG="chore(loom): resync installed Loom to v<new>"
   ```

   **Loom's commit subject is not negotiable.** Loom's
   `resync-installed.sh` local-divergence guard trusts an installed file only
   when its last commit subject matches `RESYNC_COMMIT_SUBJECT_RE`, and the
   generic `chore(tooling): update …` subject does not match. Commit a Loom
   update with a subject that does, and every other tool keeps the generic one:

   | Tool | `$MSG` |
   |------|--------|
   | Loom | `chore(loom): resync installed Loom to v<new>` |
   | Repo Skills, Anvil, kicad-tools | `chore(tooling): update <tool> <old>→<new>` |

   `<new>` must be a plain `X.Y.Z` — the regex is end-anchored, so nothing but
   an optional ` (#N)` may follow it. This also covers the commit-drift case:
   if Loom's version is identical on both sides, still emit the `v<new>` form,
   because the regex has no sha form. (Companion issue proposing a
   content-based guard: rjwalters/loom#12618.)

   **Shape `default` — unprotected, and on the default branch — the original
   flow, unchanged:**

   ```bash
   if [ "$LAND_SHAPE" = "default" ]; then
     # On the default branch, and it takes a plain push: commit on a
     # short-lived branch, then fast-forward merge it in — lands on the
     # default branch without a straight-to-main commit.
     tmp="tooling/update-<tool>-<new>"
     git -C "$LAND" checkout -b "$tmp"
     git -C "$LAND" commit -m "$MSG"
     git -C "$LAND" checkout "$DEFAULT"
     git -C "$LAND" merge --ff-only "$tmp"
     git -C "$LAND" branch -d "$tmp"
   fi
   ```

   **Shape `feature` — on a feature branch, and no `--branch` was passed:**

   ```bash
   if [ "$LAND_SHAPE" = "feature" ]; then
     # Commit here and report where it landed — do NOT switch branches
     # mid-session and disturb the user's working state.
     git -C "$LAND" commit -m "$MSG"
     echo "Landed the update on '$CUR' (not '$DEFAULT') — you are on a feature branch."
   fi
   ```

   An explicit `--branch` never reaches this block: step 4 routed it to the
   `tooling` shape whatever the current branch is (repo#1404).

**Shape `tooling` — the default branch is protected, or `--branch` forced
it from either branch:**

```bash
if [ "$LAND_SHAPE" = "tooling" ]; then
  # An empty changed list = the updater was a no-op (repo#1614): land nothing,
  # and on Loom's staged path drop the idle staging worktree — a PLAIN remove,
  # which refuses one that still holds changes instead of discarding them.
  # `-c status.showUntrackedFiles=normal` keeps that refusal honest: the
  # remove's own clean check honours the operator's `no` setting, and would
  # delete an untracked file it no longer lists (repo#1616).
  if [ -z "${LANDED_COMMIT:-}" ] && [ ! -f "${FOOTPRINT:?}/paths" ]; then
    echo "The installer footprint is missing. Inspect the update before landing." >&2
    exit 1
  fi
  if [ -z "${LANDED_COMMIT:-}" ] && [ ! -s "$FOOTPRINT/paths" ]; then
    if [ "$APPLY" != "$LAND" ]; then
      git -C "$LAND" -c status.showUntrackedFiles=normal worktree remove "$APPLY" \
        || { echo "ERROR: nothing to commit, but the staging worktree at $APPLY is not clean and was kept — inspect it (git -C $APPLY status --untracked-files=all) before removing it." >&2; exit 1; }
      rmdir "$(dirname "$APPLY")" 2>/dev/null || true
    fi
    echo "already current — the updater changed nothing in $APPLY; nothing to commit."
  else
    if [ -z "${LANDED_COMMIT:-}" ]; then
      # Copy a direct install into a detached checkout so commit hooks can
      # run without writing through the landing checkout's HEAD.
      if [ "$APPLY" = "$LAND" ]; then
        [ -n "${DIRECT_TREE:-}" ] || { echo "Review the staged tree in step 2 before landing." >&2; exit 1; }
        STAGING_ROOT=$(mktemp -d /tmp/update-tools-direct-XXXXXXXX) || exit 1
        APPLY="$STAGING_ROOT/worktree"
        git -C "$LAND" worktree add --detach --no-checkout "$APPLY" "$LAND_BASE" || exit 1
        git -C "$APPLY" restore --source="$DIRECT_TREE" --staged --worktree -- :/ || exit 1
      fi
      [ "$(git -C "$APPLY" rev-parse --verify HEAD)" = "$LAND_BASE" ] &&
        [ "$(git -C "$APPLY" rev-parse --abbrev-ref HEAD)" = HEAD ] ||
        { echo "ERROR: inspect the staging checkout at $APPLY. Expected detached HEAD at $LAND_BASE." >&2; exit 1; }
      git -C "$APPLY" commit -m "$MSG" \
        || { echo "ERROR: commit refused in $APPLY. Inspect the staged update there before retrying." >&2; exit 1; }
      LANDED_COMMIT=$(git -C "$APPLY" rev-parse --verify 'HEAD^{commit}') || exit 1
    fi

    # Retry enters here with the retained commit. Verify the same checkout
    # before publishing its commit or removing the worktree.
    [ "$APPLY" != "$LAND" ] &&
      [ "$(git -C "$APPLY" rev-parse --abbrev-ref HEAD)" = HEAD ] &&
      [ "$(git -C "$APPLY" rev-parse --verify HEAD)" = "$LANDED_COMMIT" ] ||
      { echo "ERROR: check the retained checkout and commit before retrying." >&2; exit 1; }
    if ! python3 - "$LAND" "$BRANCH" "$LAND_BASE" "$LANDED_COMMIT" "$MSG" "${DIRECT_TREE:-}" <<'PY'
import os
import shutil
import subprocess
import sys
from pathlib import Path

land, branch, base, update, message, direct_tree = sys.argv[1:]
git = ["git", "-C", land]

def output(*args):
    return subprocess.check_output(git + list(args), text=True).rstrip("\n")

if not base or output("show", "-s", "--format=%P", update) != base:
    sys.exit("The staged commit must have the reviewed base as its only parent.")

# A checkout writes its index and files before attempting to lock HEAD.
# Reserve the real index first and let Git work on a private copy under
# that lock. Only the owner of the lock can publish or discard the copy.
index = Path(output("rev-parse", "--path-format=absolute", "--git-path", "index"))
lock = index.with_name(index.name + ".lock")
pending = lock.open("xb")
try:
    with pending, index.open("rb") as original:
        shutil.copyfileobj(original, pending)
    env = dict(os.environ, GIT_INDEX_FILE=str(lock))

    # Closing stdin before commit aborts the prepared HEAD update.
    with subprocess.Popen(git + ["update-ref", "-m", message, "--stdin"],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as refs:
        def command(request, expected):
            refs.stdin.write(request + "\n")
            refs.stdin.flush()
            if refs.stdout.readline().strip() != expected:
                sys.exit("Git refused the ref transaction.")

        command("start", "start: ok")
        command(f"update HEAD {update} {base}\nprepare", "prepare: ok")
        if output("symbolic-ref", "-q", "HEAD") != f"refs/heads/{branch}":
            sys.exit(f"The landing checkout is no longer on {branch}.")
        git_dir = Path(output("rev-parse", "--absolute-git-dir"))
        for state in ("MERGE_HEAD", "CHERRY_PICK_HEAD", "REVERT_HEAD", "rebase-merge", "rebase-apply", "sequencer"):
            if (git_dir / state).exists():
                sys.exit(f"Finish the Git operation in {land} ({state}) before landing.")

        if direct_tree:
            # A direct install already put its files in this checkout.
            staged = subprocess.check_output(git + ["write-tree"], env=env, text=True).strip()
            if staged != direct_tree or output("rev-parse", update + "^{tree}") != direct_tree:
                sys.exit("The direct update index changed. Inspect both checkouts.")
        else:
            # Check local status on both sides of every file transition.
            # Git status sees deleted files and the contents of directories,
            # including ignored files that read-tree could silently replace.
            changed = subprocess.check_output(git + [
                "diff", "--ignore-submodules=none", "--no-renames", "--name-only", "-z", base, update, "--"
            ])
            paths = set()
            for name in changed.split(b"\0")[:-1]:
                path = Path(os.fsdecode(name))
                # A local file or symlink can also obstruct a new descendant.
                for parent in reversed(path.parents):
                    entry = Path(land) / parent
                    if entry.is_symlink() or (entry.exists() and not entry.is_dir()):
                        path = parent
                        break
                paths.add(str(path))
            if paths:
                dirty = subprocess.check_output(git + [
                    "--literal-pathspecs", "status", "--porcelain=v1", "--no-renames",
                    "--untracked-files=all", "--ignore-submodules=none", "--ignored", "--", *sorted(paths)
                ], env=env)
                if dirty:
                    sys.exit("Local changes overlap the update: " + os.fsdecode(dirty).rstrip())
            subprocess.run(git + ["read-tree", "-m", "-u", base, update],
                           env=env, check=True, stdin=subprocess.DEVNULL)
        command("commit", "commit: ok")
        os.replace(lock, index)
except BaseException:
    lock.unlink(missing_ok=True)
    raise
PY
    then
      echo "ERROR: inspect $LAND and the retained update at $APPLY. Restore '$BRANCH' at $LAND_BASE and resolve any overlap before retrying." >&2
      echo "Retained checkout: $APPLY" >&2
      echo "Retained commit: $LANDED_COMMIT" >&2
      echo "Direct tree: ${DIRECT_TREE:-}" >&2
      exit 1
    fi
    # A PLAIN remove: the worktree is clean once its commit is on the branch.
    # Never --force here — that is what discarded a refused commit.
    # -c status.showUntrackedFiles=normal: the remove's clean check must
    # see a hook's untracked leftover that an operator's `no` setting hides.
    git -C "$LAND" -c status.showUntrackedFiles=normal worktree remove "$APPLY" \
      || { echo "ERROR: the update landed on '$BRANCH', but the staging worktree at $APPLY could not be removed — it holds uncommitted changes. Look at what it holds (git -C $APPLY status --untracked-files=all) before removing it by hand: a plain worktree remove succeeds once it is clean, and --force would discard whatever is there." >&2; exit 1; }
    rmdir "$(dirname "$APPLY")" 2>/dev/null || true
    echo "Landed on '$BRANCH' in $LAND instead of '$CUR' ($PROTECTION_SOURCE)."
  fi
fi
```

   If a direct update stopped before commit creation because of a staged path
   outside its footprint, inspect the landing index and move that change out
   of staging. Restore any missing update path and repeat step 2 with the
   original footprint before landing.

   **Retry a retained commit.** Inspect the update with
   `git -C "$APPLY" show --stat HEAD`. Check each checkout with
   `git -C "$APPLY" status --untracked-files=all` and
   `git -C "$LAND" status --untracked-files=all`. Move overlapping edits aside
   and return to the original branch at the reviewed base. A different branch
   or base requires a fresh preview. Keep the original `$LAND`, `$BRANCH`,
   `$LAND_BASE`, `$MSG` and tooling settings. Copy the values printed on refusal
   below, then rerun **only** the tooling block above. It skips commit creation
   and repeats the parent, branch, index and file checks.

   ```bash
   APPLY="<retained checkout>"
   LANDED_COMMIT="<full retained commit ID>"
   DIRECT_TREE="<direct tree ID or empty string for Loom>"
   ```

   Fast-forward-merging into local `$DEFAULT` here would be worse than useless
   — the commit would exist only where the operator cannot push it, and
   recovering means exactly the manual cherry-pick-and-reset repo#530
   describes. Skipping straight to a branch avoids ever creating that
   unpushable commit.

   **Pushing the `tooling/…` branch and opening the PR happens only on
   explicit operator confirmation — never automatically:**

   ```bash
   # $BRANCH here is the name re-derived from $WT in step 4 — the actual local
   # branch — so this pushes the right refspec on both worktree paths. Using
   # the requested `tooling/update-…` name on the worktree.sh path would fail
   # with `src refspec … does not match any`, since the branch there is
   # `feature/tooling/update-…`.
   git -C "$WT" push -u origin "$BRANCH"
   gh pr create --head "$BRANCH" --base "$DEFAULT" --title "$MSG" \
     --body "Automated tool bump via /repo:update-tools (Safety Rule 5 carve-out)."
   ```

   This is a **narrow carve-out of Safety Rule 5** ("never push"), scoped to
   the `tooling/…` branch alone, confirmed by the operator each time — not a
   repeal of the rule. Rule 5's prohibition on pushing `$DEFAULT` itself is
   unchanged: nothing in this path ever pushes `$DEFAULT`, protected or not.

4. Once the run finishes, remove its scratch files with
   `rm -f -- "$FOOTPRINT/before" "$FOOTPRINT/paths" && rmdir -- "$FOOTPRINT"`.
   Keep them for a pending retry.

   **Report** the resulting commit (for a tooling landing, use the saved
   `$LANDED_COMMIT`; otherwise use `git -C "$LAND" log --oneline -1`), the
   flagged-set outcome from item 2, which `$LAND_SHAPE` was taken and why
   (`default` / `feature` / `tooling` — on `tooling`, quote
   `$PROTECTION_SOURCE` as the detector set it, e.g. "ruleset rule(s):
   pull_request", and name `$BRANCH`, the branch actually landed on, which
   the `worktree.sh` path `feature/`-prefixes; for Loom, that it was staged
   through `--output` and the primary checkout was not written), and — for
   the two shapes that
   stop at a local commit (`default`, `feature`) — a reminder that it has
   **not** been pushed (run `git push` explicitly to share it). The `tooling`
   shape's PR, once opened, is already shared; report its URL instead of a
   push reminder.
