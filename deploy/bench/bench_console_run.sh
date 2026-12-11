#!/usr/bin/env bash
# The bench console on the real board, as the systemd --user service runs it (deploy/bench/README.md).
# Waits for the board's port, then runs tools/bench_console.py from the tools folder in the foreground; systemd
# restarts it when it exits. Every start writes to its own runs folder (gui_auto_YYYYMMDD_HHMMSS).
#
# Settings (environment, or ~/.config/forklift-bench/env, KEY=value lines):
#   BENCH_TOOLS   the tools folder, a `git archive` of the commit flashed  (default ~/forklift-bench-console)
#   BENCH_PY      the Python with the console's packages                  (default ~/forklift/.venv/bin/python)
#   BENCH_DEVICE  the board's port                                        (default /dev/forklift-mcu)
#   BENCH_RUNS    where the runs folders go                               (default ~/bench_runs)
#   BENCH_PORT    the console's HTTP port, bound to 127.0.0.1             (default 8765)
# Started by the console hub (forklift-console.service, plan 2026-12-10-console-hub), two more come from the hub and win
# over the file: CONSOLE_HUB_PORT (the loopback port, in place of BENCH_PORT) and CONSOLE_HUB_ARGS (--handover-gate
# --hub-fd N; the tools folder must be synced from a commit that has them).
set -u

ENV_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/forklift-bench/env"
if [ -r "$ENV_FILE" ]; then
  set -a
  # shellcheck disable=SC1090
  if ! . "$ENV_FILE"; then
    printf 'bench_console_run: %s did not load\n' "$ENV_FILE"
    exit 2
  fi
  set +a
fi
BENCH_TOOLS="${BENCH_TOOLS:-$HOME/forklift-bench-console}"
BENCH_PY="${BENCH_PY:-$HOME/forklift/.venv/bin/python}"
BENCH_DEVICE="${BENCH_DEVICE:-/dev/forklift-mcu}"
BENCH_RUNS="${BENCH_RUNS:-$HOME/bench_runs}"
BENCH_PORT="${CONSOLE_HUB_PORT:-${BENCH_PORT:-8765}}"

log() { printf '%s bench_console_run: %s\n' "$(date '+%F %T')" "$*"; }

if [ ! -f "$BENCH_TOOLS/tools/bench_console.py" ]; then
  log "no tools folder at $BENCH_TOOLS (tools/bench_console.py missing)"
  exit 2  # systemd retries after RestartSec; a folder put in place later is picked up
fi
if [ ! -x "$BENCH_PY" ]; then
  log "no Python at $BENCH_PY"
  exit 2
fi

# the board may come up after the Jetson, or be in DFU while it is flashed: wait for its port
waited=0
while [ ! -e "$BENCH_DEVICE" ]; do
  if [ $((waited % 30)) -eq 0 ]; then
    log "waiting for $BENCH_DEVICE"
  fi
  sleep 1
  waited=$((waited + 1))
done

case "$BENCH_RUNS" in
  /*) ;;
  *) log "BENCH_RUNS must be an absolute path ($BENCH_RUNS)"; exit 2 ;;
esac
runs="$BENCH_RUNS/gui_auto_$(date '+%Y%m%d_%H%M%S')"
if ! mkdir -p "$runs"; then
  log "cannot make $runs"
  exit 2
fi
log "tools $(cat "$BENCH_TOOLS/SYNCED_FROM" 2>/dev/null || echo '?'), device $BENCH_DEVICE, runs $runs, port $BENCH_PORT"
cd "$BENCH_TOOLS" || exit 2
read -r -a hub_args <<< "${CONSOLE_HUB_ARGS:-}"
# the hub's own page (absolute, one argument): a tools copy from an older commit would serve a page without its bar
if [ -n "${CONSOLE_HUB_WEB_ROOT:-}" ]; then
  hub_args+=(--web-root "$CONSOLE_HUB_WEB_ROOT")
fi
PYTHONPATH="$BENCH_TOOLS/src" exec "$BENCH_PY" tools/bench_console.py --device "$BENCH_DEVICE" \
  --runs-root "$runs" --port "$BENCH_PORT" "${hub_args[@]}"
