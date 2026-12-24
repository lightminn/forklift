#!/usr/bin/env bash
# The operating autonomy console (tools/real_autonomy.py --run --client real) as the console hub starts it for its
# "운용" mode (plan docs/plans/2026-12-10-console-hub.md, PR-3). One run per start: the hub never starts it again by
# itself (an operating run's end is its result); the page's "다시 켜기" starts the next run. It is not a start mode
# (console_mode.sh refuses it): a power-up never begins an operating run.
#
# The run's site comes from the current-site pointer the survey registration writes ($SLAM_BUNDLE_ROOT/current_site.json:
# S10-A, site record, registry, bundle root), so it is the registered copy the run's own current-site check compares
# (docs/plans/2026-12-08-real-hwday-operating-lines.md 2). The run starts its own SLAM bridge. Each run records into a
# new folder (run_YYYYMMDD_HHMMSS_<pid>).
#
# Settings (environment, or ~/.config/forklift-operating/env, KEY=value lines read by bash):
#   OPERATING_REPO       the repository checkout                          (default ~/forklift)
#   OPERATING_PY         the Python with the console's packages           (default ~/forklift/.venv/bin/python)
#   OPERATING_DEVICE     the board's port (the hub's CONSOLE_HUB_DEVICE wins) (default /dev/forklift-mcu)
#   OPERATING_RUNS       where the run folders go (absolute)              (default ~/hwday/operating)
#   SLAM_BUNDLE_ROOT     the survey bundles' root, holding current_site.json (else the teleop console's, from
#                        ~/.config/forklift-teleop/env: one site for both)
#   OPERATING_SCAN_SOCKET  the scan service's SDK socket        (default <scan_service.py --print-scan-dir>/scan_sdk.sock)
#   OPERATING_IMU        d435i | none                                     (default d435i)
#   OPERATING_RECORD_RECOGNITION  auto | on | off: --record-recognition; auto = on with at least 10 GiB free under
#                        OPERATING_RUNS (the field sheet's floor)        (default auto)
#   OPERATING_MODE       full (--full-transport: load, drive, unload) | s10 (--stop-at-lift)  (default full)
#   OPERATING_EXTRA      more real_autonomy.py arguments, split on spaces (put first: they never replace the board,
#                        the site paths, the run folder or the hub's flags)
#   OPENBLAS_NUM_THREADS, OMP_NUM_THREADS  1 unless set (a control loop's process runs BLAS on one thread)
# From the hub, and winning over the file: CONSOLE_HUB_PORT (the loopback port, else OPERATING_PORT, default 8765),
# CONSOLE_HUB_ARGS (--handover-gate --hub-fd N) and CONSOLE_HUB_WEB_ROOT. A refusal here goes to the hub's fd as the
# run's own do (a hub_end line), so the page's top row says it.
set -u

ENV_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/forklift-operating/env"
if [ -r "$ENV_FILE" ]; then
  set -a
  # shellcheck disable=SC1090
  if ! . "$ENV_FILE"; then
    printf 'operating_console_run: %s did not load\n' "$ENV_FILE"
    exit 2
  fi
  set +a
fi
OPERATING_REPO="${OPERATING_REPO:-$HOME/forklift}"
OPERATING_PY="${OPERATING_PY:-$HOME/forklift/.venv/bin/python}"
# the board the hub waited on is the one this run opens (Codex PR-3 r1 P2-2)
OPERATING_DEVICE="${CONSOLE_HUB_DEVICE:-${OPERATING_DEVICE:-/dev/forklift-mcu}}"
OPERATING_RUNS="${OPERATING_RUNS:-$HOME/hwday/operating}"
OPERATING_PORT="${CONSOLE_HUB_PORT:-${OPERATING_PORT:-8765}}"
OPERATING_IMU="${OPERATING_IMU:-d435i}"
OPERATING_RECORD_RECOGNITION="${OPERATING_RECORD_RECOGNITION:-auto}"
OPERATING_MODE="${OPERATING_MODE:-full}"
OPERATING_EXTRA="${OPERATING_EXTRA:-}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}" OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
read -r -a hub_args <<< "${CONSOLE_HUB_ARGS:-}"
hub_fd=""
for ((i = 0; i + 1 < ${#hub_args[@]}; i++)); do
  if [ "${hub_args[$i]}" = "--hub-fd" ]; then
    hub_fd="${hub_args[$((i + 1))]}"
  fi
done

log() { printf '%s operating_console_run: %s\n' "$(date '+%F %T')" "$*"; }

refuse() {
  # the reason on the screen and, under the hub, on its fd as the run's own refusals go (quotes and backslashes dropped)
  log "$1"
  local why="${1//[\"\\]/}"
  if [[ "$hub_fd" =~ ^[0-9]+$ ]]; then
    printf '{"t":"hub_end","mode":"operating","why":["%s"]}\n' "$why" >&"$hub_fd" 2>/dev/null || true
  fi
  exit 2
}

[ -f "$OPERATING_REPO/tools/real_autonomy.py" ] || refuse "no tools/real_autonomy.py in $OPERATING_REPO"
[ -x "$OPERATING_PY" ] || refuse "no Python at $OPERATING_PY"
case "$OPERATING_RUNS" in
  /*) ;;
  *) refuse "OPERATING_RUNS must be an absolute path ($OPERATING_RUNS)" ;;
esac
case "$OPERATING_IMU" in
  d435i|none) ;;
  *) refuse "OPERATING_IMU must be d435i or none ($OPERATING_IMU)" ;;
esac
case "$OPERATING_MODE" in
  full) mode_flag="" ;;  # the launch line's default below: --full-transport
  s10) mode_flag=--stop-at-lift ;;
  *) refuse "OPERATING_MODE must be full or s10 ($OPERATING_MODE)" ;;
esac
case "$OPERATING_RECORD_RECOGNITION" in
  auto|on|off) ;;
  *) refuse "OPERATING_RECORD_RECOGNITION must be auto, on or off ($OPERATING_RECORD_RECOGNITION)" ;;
esac
TELEOP_ENV="${XDG_CONFIG_HOME:-$HOME/.config}/forklift-teleop/env"
if [ -z "${SLAM_BUNDLE_ROOT:-}" ] && [ -r "$TELEOP_ENV" ]; then
  SLAM_BUNDLE_ROOT="$(set -a; . "$TELEOP_ENV" >/dev/null 2>&1; printf '%s' "${SLAM_BUNDLE_ROOT:-}")"
fi
[ -n "${SLAM_BUNDLE_ROOT:-}" ] || refuse "SLAM_BUNDLE_ROOT unset: set it in $ENV_FILE or $TELEOP_ENV"
cd "$OPERATING_REPO" || refuse "cannot enter $OPERATING_REPO"
export PYTHONPATH="$OPERATING_REPO/src"

# the registered site, as the pointer names it (its own check refuses a stale one at the run's step 3c)
site="$("$OPERATING_PY" -c '
import os, shlex, sys
from forklift_core.live import site_pointer as sp
root = os.path.realpath(sys.argv[1])
try:
    p = sp.read_pointer(root)
except ValueError as err:
    print(f"no_current_site: {err}")
    sys.exit(2)
# a pointer copied from another root names that root and its registry: refused, as the teleop site map does
# (Codex PR-3 r1 P2-1)
if os.path.realpath(p["bundle_root"]) != root or os.path.realpath(p["registry"]) != os.path.join(root, sp.REGISTRY):
    print("pointer_paths: the pointer names " + str(p["bundle_root"]) + " / " + str(p["registry"]) + ", not " + root)
    sys.exit(2)
for k in sp.PATH_FIELDS:
    print(f"{k.upper()}={shlex.quote(str(p[k]))}")
' "$SLAM_BUNDLE_ROOT")" || refuse "${site:-current site unread (the lines above)}"
eval "$site"

if [ -z "${OPERATING_SCAN_SOCKET:-}" ]; then
  scan_dir="$("$OPERATING_PY" tools/scan_service.py --print-scan-dir 2>&1)" || refuse "scan socket folder unread: $scan_dir"
  OPERATING_SCAN_SOCKET="$scan_dir/scan_sdk.sock"
fi

mkdir -p "$OPERATING_RUNS" || refuse "cannot make $OPERATING_RUNS"
out="$OPERATING_RUNS/run_$(date '+%Y%m%d_%H%M%S')_$$"
# OPERATING_EXTRA first: a later flag wins, so the board the hub waited on and the pointer's paths are final
# (Codex PR-3 r2 P2-1/P2-2)
read -r -a extra <<< "$OPERATING_EXTRA"
# the hub owns the page's address and the lease: a LAN console of the run's own would take the lease past the hub's
# switch rule (Codex PR-3 r3 P2-1)
for a in "${extra[@]}"; do
  case "$a" in
    --console-lan|--console-origin-host*|--host*|--port*|--hub-fd*|--handover-gate|--web-root*|--full-transport|--stop-at-lift)
      refuse "OPERATING_EXTRA may not set $a (the hub serves the page)" ;;
  esac
done
args=(tools/real_autonomy.py --c-relook on "${extra[@]}" --run --client real "${mode_flag:---full-transport}" --device "$OPERATING_DEVICE"
      --scan-socket "$OPERATING_SCAN_SOCKET" --s10a "$S10A" --site-record "$SITE_RECORD" --registry "$REGISTRY"
      --bundle-root "$BUNDLE_ROOT" --imu-device "$OPERATING_IMU" --out-dir "$out" --port "$OPERATING_PORT")
record="$OPERATING_RECORD_RECOGNITION"
if [ "$record" = auto ]; then
  free_kb=$(df -Pk "$OPERATING_RUNS" | awk 'NR == 2 {print $4}')
  if [ -n "$free_kb" ] && [ "$free_kb" -ge $((10 * 1024 * 1024)) ]; then
    record=on
  else
    log "WARNING only $((${free_kb:-0} / 1024 / 1024)) GiB free under $OPERATING_RUNS: this run keeps no recognition record"
    record=off
  fi
fi
if [ "$record" = on ]; then
  args+=(--record-recognition)
fi
args+=("${hub_args[@]}")
if [ -n "${CONSOLE_HUB_WEB_ROOT:-}" ]; then
  args+=(--web-root "$CONSOLE_HUB_WEB_ROOT")
fi
log "repo $(git -C "$OPERATING_REPO" rev-parse --short HEAD 2>/dev/null || echo '?'), device $OPERATING_DEVICE, run $out, s10a $S10A, port $OPERATING_PORT"
exec "$OPERATING_PY" "${args[@]}"
