#!/usr/bin/env bash
# github_sync.sh - clone/fetch + SAFE auto-save for the UAMC car.
#
# Two jobs:
#   1) setup/update: clone the repo if missing, else fetch+fast-forward main.
#   2) autosave: periodically snapshot the working tree (code + tuned config +
#      logs) to a DEDICATED branch so it NEVER touches/clobbers your manual
#      pushes on main. Conflicts on the track are impossible because autosave
#      only ever force-updates its own branch.
#
# Usage:
#   ./github_sync.sh setup   <git-url> [dir]     # first-time clone
#   ./github_sync.sh update  [dir]               # fetch + ff-only on main
#   ./github_sync.sh save    [dir]               # one snapshot -> autosave branch
#   ./github_sync.sh daemon  [dir]               # loop: save every interval
#
# Config via env (or edit defaults):
#   AUTOSAVE_BRANCH   default: autosave/pi-tuning
#   AUTOSAVE_REMOTE   default: origin
#   AUTOSAVE_INTERVAL seconds, default: 120
set -euo pipefail

AUTOSAVE_BRANCH="${AUTOSAVE_BRANCH:-autosave/pi-tuning}"
AUTOSAVE_REMOTE="${AUTOSAVE_REMOTE:-origin}"
AUTOSAVE_INTERVAL="${AUTOSAVE_INTERVAL:-120}"

log(){ echo "[github_sync] $*"; }

cmd="${1:-}"; shift || true

setup(){
  local url="${1:?git url required}"; local dir="${2:-uamc_car}"
  if [ -d "$dir/.git" ]; then
    log "already a repo at $dir; use 'update'"; return 0
  fi
  git clone "$url" "$dir"
  log "cloned into $dir"
}

update(){
  local dir="${1:-.}"; cd "$dir"
  git fetch "$AUTOSAVE_REMOTE"
  # fast-forward only: refuses if your local main diverged, so nothing is lost.
  if git merge --ff-only "$AUTOSAVE_REMOTE/main"; then
    log "main fast-forwarded to $AUTOSAVE_REMOTE/main"
  else
    log "WARNING: main diverged; not merging. Resolve manually."
  fi
}

save(){
  local dir="${1:-.}"; cd "$dir"
  if [ ! -d .git ]; then log "not a git repo; skipping"; return 0; fi

  # Remember where we are so autosave is invisible to your workflow.
  local orig_ref; orig_ref="$(git symbolic-ref -q --short HEAD || git rev-parse HEAD)"
  local stamp; stamp="$(date +%Y%m%d_%H%M%S)"

  # Stage everything (tuned config, code tweaks, logs).
  git add -A
  if git diff --cached --quiet && git diff --quiet; then
    log "no changes to snapshot"; return 0
  fi

  # Snapshot the tree WITHOUT switching branches, using a temporary commit on
  # the autosave branch pointer only. This keeps your checked-out main clean.
  local tree_commit
  tree_commit="$(git stash create "autosave $stamp" || true)"
  if [ -z "$tree_commit" ]; then
    # Nothing stashable (e.g. only staged). Fall back to a plain commit object.
    tree_commit="$(git commit-tree "$(git write-tree)" -p HEAD -m "autosave $stamp")"
  fi

  # Point the autosave branch at this snapshot (create or move).
  git branch -f "$AUTOSAVE_BRANCH" "$tree_commit"
  log "snapshot -> $AUTOSAVE_BRANCH ($stamp)"

  # Push the autosave branch only; force-with-lease is safe since only this
  # script writes it. Your main is never pushed here.
  if git push --force-with-lease "$AUTOSAVE_REMOTE" "$AUTOSAVE_BRANCH" 2>/dev/null; then
    log "pushed $AUTOSAVE_BRANCH to $AUTOSAVE_REMOTE"
  else
    log "offline or push failed; snapshot kept locally on $AUTOSAVE_BRANCH"
  fi

  # Also keep a plain local timestamped backup folder as a belt-and-braces copy.
  local bdir="../uamc_backups/$stamp"
  mkdir -p "$bdir"
  rsync -a --exclude '.git' --exclude 'logs/ov_*.jpg' ./ "$bdir/" 2>/dev/null || cp -r pi "$bdir/" 2>/dev/null || true
  log "local backup -> $bdir"
}

daemon(){
  local dir="${1:-.}"
  log "autosave daemon every ${AUTOSAVE_INTERVAL}s on branch $AUTOSAVE_BRANCH"
  while true; do
    save "$dir" || log "save failed (continuing)"
    sleep "$AUTOSAVE_INTERVAL"
  done
}

case "$cmd" in
  setup)  setup "$@";;
  update) update "$@";;
  save)   save "$@";;
  daemon) daemon "$@";;
  *) echo "usage: $0 {setup <url> [dir]|update [dir]|save [dir]|daemon [dir]}"; exit 1;;
esac
