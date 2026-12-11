#!/usr/bin/env bash
# The console hub on the vehicle Jetson, as forklift-console.service runs it (deploy/jetson/README.md, "Console hub").
# Runs tools/console_hub.py from the repository checkout in the foreground. Each mode's backend is started by its own
# start script with its own settings file, as before: ~/.config/forklift-teleop/teleop_console_run.sh (env
# ~/.config/forklift-teleop/env), ~/.config/forklift-bench/bench_console_run.sh (env ~/.config/forklift-bench/env) and
# the operating run's ~/.config/forklift-operating/operating_console_run.sh (env ~/.config/forklift-operating/env;
# switched to on the page only, never a start mode).
#
# Settings (environment, or ~/.config/forklift-console/env, KEY=value lines read by bash):
#   CONSOLE_MODE    the mode at start: teleop | bench | off                  (default teleop; console_mode.sh sets it)
#   CONSOLE_REPO    the repository checkout                                  (default ~/forklift)
#   CONSOLE_PY      the Python with the console's packages                   (default ~/forklift/.venv/bin/python)
#   CONSOLE_DEVICE  the board whose executor lock a switch waits on          (default /dev/forklift-mcu)
#   CONSOLE_PORT    the page's port, bound to 127.0.0.1                      (default 8765)
#   CONSOLE_CHILD_PORT  the loopback port the backend serves the hub on      (default 8770)
#   CONSOLE_STATE_DIR   the hub's flash job and board record; empty turns flashing off
#                                                                   (default ~/.local/state/forklift-hub; plan 7)
#   CONSOLE_FIRMWARE_ROOT  the images tools/hwday/firmware_push.sh puts here  (default ~/hwday/firmware)
set -u

ENV_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/forklift-console/env"
if [ -r "$ENV_FILE" ]; then
  set -a
  # shellcheck disable=SC1090
  if ! . "$ENV_FILE"; then
    printf 'console_run: %s did not load\n' "$ENV_FILE"
    exit 2
  fi
  set +a
fi
CONSOLE_MODE="${CONSOLE_MODE:-teleop}"
CONSOLE_REPO="${CONSOLE_REPO:-$HOME/forklift}"
CONSOLE_PY="${CONSOLE_PY:-$HOME/forklift/.venv/bin/python}"
CONSOLE_DEVICE="${CONSOLE_DEVICE:-/dev/forklift-mcu}"
CONSOLE_PORT="${CONSOLE_PORT:-8765}"
CONSOLE_CHILD_PORT="${CONSOLE_CHILD_PORT:-8770}"
CONSOLE_STATE_DIR="${CONSOLE_STATE_DIR-$HOME/.local/state/forklift-hub}"
CONSOLE_FIRMWARE_ROOT="${CONSOLE_FIRMWARE_ROOT:-$HOME/hwday/firmware}"
scripts="$HOME/.config"

log() { printf '%s console_run: %s\n' "$(date '+%F %T')" "$*"; }

if [ ! -f "$CONSOLE_REPO/tools/console_hub.py" ]; then
  log "no tools/console_hub.py in $CONSOLE_REPO"
  exit 2
fi
if [ ! -x "$CONSOLE_PY" ]; then
  log "no Python at $CONSOLE_PY"
  exit 2
fi
case "$CONSOLE_MODE" in
  teleop|bench|off) ;;
  *) log "CONSOLE_MODE must be teleop, bench or off ($CONSOLE_MODE)"; exit 2 ;;
esac
args=(tools/console_hub.py --mode "$CONSOLE_MODE" --device "$CONSOLE_DEVICE" --port "$CONSOLE_PORT"
      --child-port "$CONSOLE_CHILD_PORT" --web-root console/web)  # under the cd below; the hub resolves it
if [ -n "$CONSOLE_STATE_DIR" ]; then
  args+=(--state-dir "$CONSOLE_STATE_DIR" --firmware-root "$CONSOLE_FIRMWARE_ROOT")
fi
if [ -x "$scripts/forklift-teleop/teleop_console_run.sh" ]; then
  args+=(--child "teleop=$scripts/forklift-teleop/teleop_console_run.sh")
fi
if [ -x "$scripts/forklift-bench/bench_console_run.sh" ]; then
  args+=(--child "bench=$scripts/forklift-bench/bench_console_run.sh")
fi
if [ -x "$scripts/forklift-operating/operating_console_run.sh" ]; then
  args+=(--child "operating=$scripts/forklift-operating/operating_console_run.sh")
fi
log "repo $(git -C "$CONSOLE_REPO" rev-parse --short HEAD 2>/dev/null || echo '?'), mode $CONSOLE_MODE, port $CONSOLE_PORT"
cd "$CONSOLE_REPO" || exit 2
PYTHONPATH="$CONSOLE_REPO/src" exec "$CONSOLE_PY" "${args[@]}"
