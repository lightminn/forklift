#!/usr/bin/env bash
# The teleop console on the vehicle Jetson, as the systemd --user unit runs it (deploy/jetson/README.md, "Teleop
# console"). Waits for the board's port, then runs tools/teleop_bridge.py from the repository checkout in the
# foreground; systemd starts it again when it exits. Every start records into its own folder
# (teleop_YYYYMMDD_HHMMSS_<pid>/teleop.jsonl). No start statement is passed: the bridge needs none (2026-12-07).
#
# Settings (environment, or ~/.config/forklift-teleop/env, KEY=value lines read by bash):
#   TELEOP_REPO         the repository checkout                         (default ~/forklift)
#   TELEOP_PY           the Python with the console's packages          (default ~/forklift/.venv/bin/python)
#   TELEOP_DEVICE       the board's port                                (default /dev/forklift-mcu)
#   TELEOP_RUNS         where the record folders go                     (default ~/teleop_runs)
#   TELEOP_PORT         the console's HTTP port, bound to 127.0.0.1     (default 8765)
#   TELEOP_SCAN_SOCKET  the scan service's raw socket for the floor permission, or none
#                                                                       (default $XDG_RUNTIME_DIR/forklift/scan.sock)
#   TELEOP_EXTRA        more teleop_bridge.py arguments, split on spaces (e.g. '--no-degrade')
#   TELEOP_ROTATE_S     a recording session's length: after it the session closes at the first moment the truck is
#                       not armed (never mid-drive; DISARM, footer) and systemd starts the next one with a new record
#                                                                       (default 28800 = 8 h)
#   TELEOP_MIN_FREE_GB  below this much free space under TELEOP_RUNS a session starts without a record, and a
#                       running one pauses its record (the session goes on)              (default 20)
# Started by the console hub (forklift-console.service, plan 2026-12-10-console-hub), two more come from the hub and win
# over the file: CONSOLE_HUB_PORT (the loopback port it serves the hub on, in place of TELEOP_PORT) and CONSOLE_HUB_ARGS
# (--handover-gate --hub-fd N). A teleop variant (survey / drive to a spot, docs/plans/2026-12-22-drive-to-spot.md D7)
# comes as CONSOLE_HUB_TELEOP_ARGS, one JSON list of arguments (paths may hold spaces), appended last.
# A record grows even idle (about 70 KB/s, 2026-12-07): the rotation bounds one file, the free-space floor stops new
# records before the disk fills. Nothing is ever deleted here.
set -u

ENV_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/forklift-teleop/env"
if [ -r "$ENV_FILE" ]; then
  set -a
  # shellcheck disable=SC1090
  if ! . "$ENV_FILE"; then
    printf 'teleop_console_run: %s did not load\n' "$ENV_FILE"
    exit 2
  fi
  set +a
fi
TELEOP_REPO="${TELEOP_REPO:-$HOME/forklift}"
TELEOP_PY="${TELEOP_PY:-$HOME/forklift/.venv/bin/python}"
TELEOP_DEVICE="${TELEOP_DEVICE:-/dev/forklift-mcu}"
TELEOP_RUNS="${TELEOP_RUNS:-$HOME/teleop_runs}"
TELEOP_PORT="${CONSOLE_HUB_PORT:-${TELEOP_PORT:-8765}}"
TELEOP_SCAN_SOCKET="${TELEOP_SCAN_SOCKET:-${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/forklift/scan.sock}"
TELEOP_EXTRA="${TELEOP_EXTRA:-}"
TELEOP_ROTATE_S="${TELEOP_ROTATE_S:-28800}"
TELEOP_MIN_FREE_GB="${TELEOP_MIN_FREE_GB:-20}"

log() { printf '%s teleop_console_run: %s\n' "$(date '+%F %T')" "$*"; }

if [ ! -f "$TELEOP_REPO/tools/teleop_bridge.py" ]; then
  log "no tools/teleop_bridge.py in $TELEOP_REPO"
  exit 2  # systemd retries after RestartSec; a checkout put in place later is picked up
fi
if [ ! -x "$TELEOP_PY" ]; then
  log "no Python at $TELEOP_PY"
  exit 2
fi
case "$TELEOP_RUNS" in
  /*) ;;
  *) log "TELEOP_RUNS must be an absolute path ($TELEOP_RUNS)"; exit 2 ;;
esac

# the board may come up after the Jetson, or be in DFU while it is flashed: wait for its port
waited=0
while [ ! -e "$TELEOP_DEVICE" ]; do
  if [ $((waited % 30)) -eq 0 ]; then
    log "waiting for $TELEOP_DEVICE"
  fi
  sleep 1
  waited=$((waited + 1))
done

case "$TELEOP_ROTATE_S:$TELEOP_MIN_FREE_GB" in
  *[!0-9:]*|:*|*:|0*:*) log "TELEOP_ROTATE_S (above 0) and TELEOP_MIN_FREE_GB must be whole numbers"; exit 2 ;;
esac
if ! mkdir -p "$TELEOP_RUNS"; then
  log "cannot make $TELEOP_RUNS"
  exit 2
fi
args=(tools/teleop_bridge.py --device "$TELEOP_DEVICE" --port "$TELEOP_PORT")
free_kb=$(df -Pk "$TELEOP_RUNS" | awk 'NR == 2 {print $4}')
if [ -n "$free_kb" ] && [ "$free_kb" -lt $((TELEOP_MIN_FREE_GB * 1024 * 1024)) ]; then
  log "WARNING only $((free_kb / 1024 / 1024)) GB free under $TELEOP_RUNS (floor $TELEOP_MIN_FREE_GB GB): this session runs without a record"
  runs="(none)"
else
  runs="$TELEOP_RUNS/teleop_$(date '+%Y%m%d_%H%M%S')_$$"
  if ! mkdir -p "$runs"; then
    log "cannot make $runs"
    exit 2
  fi
  args+=(--record "$runs/teleop.jsonl" --rotate-s "$TELEOP_ROTATE_S" --record-min-free-gb "$TELEOP_MIN_FREE_GB")
fi
if [ "$TELEOP_SCAN_SOCKET" != "none" ]; then
  args+=(--scan-socket "$TELEOP_SCAN_SOCKET")
fi
read -r -a extra <<< "$TELEOP_EXTRA"
args+=("${extra[@]}")
read -r -a hub_args <<< "${CONSOLE_HUB_ARGS:-}"
args+=("${hub_args[@]}")
if [ -n "${CONSOLE_HUB_TELEOP_ARGS:-}" ]; then
  variant=()
  while IFS= read -r -d '' a; do variant+=("$a"); done < <("$TELEOP_PY" -c \
    'import json, os, sys; [sys.stdout.write(str(a) + "\0") for a in json.loads(os.environ["CONSOLE_HUB_TELEOP_ARGS"])]')
  if [ "${#variant[@]}" -eq 0 ]; then
    log "CONSOLE_HUB_TELEOP_ARGS did not read"
    exit 2
  fi
  args+=("${variant[@]}")
fi
# the hub's own page (absolute, one argument): it serves what this backend serves while it listens
if [ -n "${CONSOLE_HUB_WEB_ROOT:-}" ]; then
  args+=(--web-root "$CONSOLE_HUB_WEB_ROOT")
fi
log "repo $(git -C "$TELEOP_REPO" rev-parse --short HEAD 2>/dev/null || echo '?'), device $TELEOP_DEVICE, record $runs, port $TELEOP_PORT"
cd "$TELEOP_REPO" || exit 2
PYTHONPATH="$TELEOP_REPO/src" exec "$TELEOP_PY" "${args[@]}"
