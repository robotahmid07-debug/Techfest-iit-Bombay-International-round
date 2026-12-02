#!/usr/bin/env bash
# launch_ui.sh - Mode 1 launcher used by the Pi Connect desktop icon.
# Starts the autonomy stack in a visible terminal with live logs, and kicks off
# the autosave daemon in the background. Double-clicking the icon runs this.
set -u

# Resolve repo root (this script lives in scripts/).
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
PI="$ROOT/pi"
PYTHON="${PYTHON:-python3}"

cd "$ROOT"

echo "========================================================"
echo " UAMC Autonomy - desktop launch"
echo " root: $ROOT"
echo "========================================================"

# Start autosave in the background (safe branch only).
if [ -d "$ROOT/.git" ]; then
  ( AUTOSAVE_INTERVAL="${AUTOSAVE_INTERVAL:-120}" \
    "$HERE/github_sync.sh" daemon "$ROOT" >>"$PI/logs/autosave.log" 2>&1 & )
  echo "[launch] autosave daemon started (logs/autosave.log)"
fi

mkdir -p "$PI/logs"

# Run the autonomy node in the foreground so the terminal shows live status.
# It waits for a START command (type START + Enter here, or use serial/FIFO).
echo "[launch] starting autonomy. Type START then Enter to drive, STOP to pause,"
echo "         PARK to park, ESTOP for emergency stop, QUIT to exit."
exec "$PYTHON" "$PI/main.py" --config "$PI/config.yaml"
