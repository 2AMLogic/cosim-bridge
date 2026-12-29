# `/repo:update-tools` Reference — Landing (step 5)

Companion to `commands/repo/update-tools.md` (steps 4–5). Read item 1 in step 4, before applying the update, then finish the remaining landing procedure in step 5. The default landing behavior and explicit confirmation for pushing the `tooling/…` branch stay inline in the command.

1. **Isolate the installer's footprint.** Reserve a private directory for this
   update's path lists before applying. Use the same `$FOOTPRINT` for the rest
   of this tool's run.

   ```bash
   FOOTPRINT=$(mktemp -d /tmp/update-tools-footprint-XXXXXXXX) || exit 1
   ```

   After applying, collect the paths in `$APPLY`. It is a private checkout, so
   the footprint is its entire status; edits in `$LAND` are never collected.
   NUL-delimited records preserve literal filenames, including both sides of a
   rename. Include individual untracked files even when the user's status
   settings hide them.

```bash
# Stage ONLY those paths with working-tree changes. An installer can
# already have staged a removal, in which case git add has no file to add.
python3 - "$APPLY" "$FOOTPRINT" <<'PY' || exit 1
import subprocess
import sys
from pathlib import Path

apply, footprint = sys.argv[1:]
git = ["git", "-C", apply, "--literal-pathspecs"]

status = subprocess.check_output(git + [
    "status", "--porcelain=v1", "--no-renames", "-z", "--untracked-files=all"
])
post = {record[3:]: record[:2] for record in status.split(b"\0") if record}
changed = sorted(post)
(Path(footprint) / "paths").write_bytes(b"".join(path + b"\0" for path in changed))
to_stage = b"".join(path + b"\0" for path in changed if post[path][1:] != b" ")
if to_stage:
    subprocess.run(git + ["add", "--pathspec-from-file=-", "--pathspec-file-nul"],
                   input=to_stage, check=True)
PY
```

   An empty `$FOOTPRINT/paths` means the installer changed nothing. Report
   "already current" and skip the commit. The landing block below also removes
   an idle staging checkout after Git verifies that it is clean.

2. **Cross-check the flagged set before committing.** Staging is the last point
   at which a dropped repo-local patch is still cheap to recover, so show the
   per-file diffstat and the net line delta of everything the installer
   touched:

```bash
comparison=(--cached)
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

   The staged set is the staging checkout's whole
   status, so this is also where a path that is *not* the update's would show
   — one a checkout hook left behind when the staging worktree was created
   (the resync warns when it sees such paths, and its own printed `git add`
   leaves them out). Unstage it before the commit (`git -C "$APPLY"
   restore --staged -- <path>`); never let it ride along in the update commit,
   and never widen the staging to `git add -A`.

3. **Commit + land on the checkout step 4 selected.**

   Every shape commits in a private detached checkout based on the previewed
   commit, so no commit is ever made on whichever branch happens to be checked
   out later. Loom supplies that checkout through `--output`; for direct
   installers step 4 creates it before preview. Publication moves `$BRANCH`
   only if `$LAND` is still on it at `$LAND_BASE`, with the landing index and
   HEAD locked. A protected `$DEFAULT` takes the `tooling` shape, because a
   local commit there cannot be pushed (repo#530).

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

**All committing shapes (`default`, `feature`, `tooling`):**

```bash
if [ "$LAND_SHAPE" != "uncommitted" ]; then
  # An empty changed list = the updater was a no-op (repo#1614): land nothing,
  # and drop the idle staging worktree — a PLAIN remove,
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
    # Drop a tooling branch this run created, so a later update can use the name.
    if [ -n "${CREATED_BRANCH:-}" ] && [ "$(git -C "$LAND" symbolic-ref -q HEAD)" = "refs/heads/$CREATED_BRANCH" ] &&
      [ "$(git -C "$LAND" rev-parse --verify HEAD)" = "$LAND_BASE" ]; then
      common=$(git -C "$LAND" rev-parse --path-format=absolute --git-common-dir) || exit 1
      git --git-dir="$common" -c status.showUntrackedFiles=normal worktree remove "$LAND" || exit 1
      git --git-dir="$common" branch -q -D "$CREATED_BRANCH" || exit 1
    fi
    echo "already current — the updater changed nothing in $APPLY; nothing to commit."
  else
    if [ -z "${LANDED_COMMIT:-}" ]; then
      [ "$APPLY" != "$LAND" ] || exit 1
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
    if ! python3 - "$LAND" "$BRANCH" "$LAND_BASE" "$LANDED_COMMIT" "$MSG" <<'PY'
import os
import shutil
import subprocess
import sys
from pathlib import Path

land, branch, base, update, message = sys.argv[1:]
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

# Present only while this update's files may be partly written. It survives a
# killed process or a failed rollback, so the retry can finish the rollback.
marker = Path(output("rev-parse", "--path-format=absolute", "--git-path", "update-tools-writing"))
published = False

def tree(commit):
    records = subprocess.check_output(git + ["ls-tree", "-r", "-z", "--full-tree", commit])
    entries = {}
    for record in records.split(b"\0")[:-1]:
        meta, name = record.split(b"\t", 1)
        mode, _, oid = meta.decode().split()
        entries[os.fsdecode(name)] = (mode, oid)
    return entries

def current(name):
    path = Path(land) / name
    if path.is_symlink():
        data = os.fsencode(os.readlink(path))
        oid = subprocess.check_output(git + ["hash-object", "--stdin"], input=data)
        return ("120000", oid.decode().strip())
    if path.is_file():
        mode = "100755" if path.stat().st_mode & 0o100 else "100644"
        return (mode, output("hash-object", "--", name))
    return "directory" if path.is_dir() else None

def roll_back():
    # Undo only what this update wrote: a path that now holds the update's
    # version, or is missing. Anything else is left for the overlap check.
    old, new = tree(base), tree(update)
    for name in new.keys() - old.keys():
        if current(name) == new[name]:
            path = Path(land) / name
            path.unlink()
            for parent in path.relative_to(land).parents:
                entry = Path(land) / parent
                if parent == Path(".") or any(entry.iterdir()):
                    break
                entry.rmdir()
    restore = [name for name in old
               if old[name] != new.get(name) and current(name) in (new.get(name), None)]
    if restore:
        scratch = str(lock) + ".rollback"
        private = dict(os.environ, GIT_INDEX_FILE=scratch)
        try:
            subprocess.run(git + ["read-tree", base], env=private, check=True)
            subprocess.run(git + ["checkout-index", "-f", "-z", "--stdin"], env=private,
                           input=b"".join(os.fsencode(n) + b"\0" for n in restore), check=True)
        finally:
            Path(scratch).unlink(missing_ok=True)
    marker.unlink(missing_ok=True)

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
        if marker.exists():
            if marker.read_text() != f"{base} {update}":
                sys.exit(f"An earlier update was interrupted. Inspect {land} and {marker}.")
            roll_back()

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
        marker.write_text(f"{base} {update}")
        subprocess.run(git + ["read-tree", "-m", "-u", base, update],
                       env=env, check=True, stdin=subprocess.DEVNULL)
        command("commit", "commit: ok")
        published = True
        marker.unlink()
        os.replace(lock, index)
except BaseException:
    try:
        if not published and marker.exists() and marker.read_text() == f"{base} {update}":
            roll_back()
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"Rollback is incomplete ({error}). Fix the cause and retry.", file=sys.stderr)
    finally:
        lock.unlink(missing_ok=True)
    raise
PY
    then
      echo "ERROR: inspect $LAND and the retained update at $APPLY. Restore '$BRANCH' at $LAND_BASE and resolve any overlap before retrying." >&2
      echo "Retained checkout: $APPLY" >&2
      echo "Retained commit: $LANDED_COMMIT" >&2
      exit 1
    fi
    # A PLAIN remove: the worktree is clean once its commit is on the branch.
    # Never --force here — that is what discarded a refused commit.
    # -c status.showUntrackedFiles=normal: the remove's clean check must
    # see a hook's untracked leftover that an operator's `no` setting hides.
    git -C "$LAND" -c status.showUntrackedFiles=normal worktree remove "$APPLY" \
      || { echo "ERROR: the update landed on '$BRANCH', but the staging worktree at $APPLY could not be removed — it holds uncommitted changes. Look at what it holds (git -C $APPLY status --untracked-files=all) before removing it by hand: a plain worktree remove succeeds once it is clean, and --force would discard whatever is there." >&2; exit 1; }
    rmdir "$(dirname "$APPLY")" 2>/dev/null || true
    if [ "$LAND_SHAPE" = tooling ]; then
      echo "Landed on '$BRANCH' in $LAND instead of '$CUR' ($PROTECTION_SOURCE)."
    else
      echo "Landed on '$BRANCH' in $LAND."
    fi
  fi
fi
```

   **Retry a retained commit.** Inspect the update with
   `git -C "$APPLY" show --stat HEAD`. Check each checkout with
   `git -C "$APPLY" status --untracked-files=all` and
   `git -C "$LAND" status --untracked-files=all`. Move overlapping edits aside
   and return to the original branch at the reviewed base. A different branch
   or base requires a fresh preview. Keep the original `$LAND`, `$BRANCH`,
   `$LAND_BASE`, `$MSG` and landing settings. Copy the values printed on refusal
   below, then rerun **only** the landing block above. It skips commit creation
   and repeats the parent, branch, index and file checks. A publication that fails
while writing files restores the files it wrote, so fix the cause (permissions,
disk space) and retry; do not sort those writes by hand.

   ```bash
   APPLY="<retained checkout>"
   LANDED_COMMIT="<full retained commit ID>"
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
   `rm -f -- "$FOOTPRINT/paths" && rmdir -- "$FOOTPRINT"`.
   Keep them for a pending retry.

   **Report** the resulting commit (the saved
   `$LANDED_COMMIT`), the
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
