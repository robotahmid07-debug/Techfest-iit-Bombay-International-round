#!/usr/bin/env bash
# push_to_github.sh - put this whole codebase into your repo, into the folder:
#   Autonomou car/Fina round code
# Run this ONCE on any machine that has git + your GitHub login.
#
#   bash scripts/push_to_github.sh
#
set -euo pipefail

REPO="https://github.com/robotahmid07-debug/Techfest-iit-Bombay-International-round.git"
SUBDIR="Autonomou car/Fina round code"
WORK="$(mktemp -d)"
SRC="$(cd "$(dirname "$0")/.." && pwd)"

echo "[push] cloning $REPO"
git clone "$REPO" "$WORK/repo"
cd "$WORK/repo"

mkdir -p "$SUBDIR"
echo "[push] copying files into: $SUBDIR"
# copy the codebase (skip logs, caches, git metadata)
rsync -a --exclude '.git' --exclude '__pycache__' --exclude 'logs' \
      --exclude 'uamc_backups' "$SRC"/ "$SUBDIR"/

git add -A
git commit -m "Add UAMC final-round autonomous car codebase + Pi 5 instructions" || {
  echo "[push] nothing to commit (already up to date)"; exit 0; }
git push origin main
echo "[push] done. Clean up temp dir: rm -rf $WORK"
