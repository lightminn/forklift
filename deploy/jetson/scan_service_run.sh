#!/usr/bin/env bash
# The A2M12 scan service, as the systemd --user unit runs it (deploy/jetson/README.md, ④a Task 3): runs
# tools/scan_service.py from the repository in the foreground; systemd starts it again whenever it exits.
#
# Settings (environment, or ~/.config/forklift-station/env, KEY=value lines):
#   SCAN_REPO   the repository checkout (one commit for every deployed file)   (default ~/forklift)
#   SCAN_PY     the Python with PyYAML                                         (default ~/forklift/.venv/bin/python)
# The machine's own facts (the LiDAR's by-id or by-path link, the socket folder) are in
# ~/.config/forklift-station/station.yaml, read by the wrapper.
set -u

ENV_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/forklift-station/env"
if [ -r "$ENV_FILE" ]; then
  set -a
  # shellcheck disable=SC1090
  if ! . "$ENV_FILE"; then
    printf 'scan_service_run: %s did not load\n' "$ENV_FILE"
    exit 2
  fi
  set +a
fi
SCAN_REPO="${SCAN_REPO:-$HOME/forklift}"
SCAN_PY="${SCAN_PY:-$HOME/forklift/.venv/bin/python}"

if [ ! -f "$SCAN_REPO/tools/scan_service.py" ]; then
  printf 'scan_service_run: no %s/tools/scan_service.py\n' "$SCAN_REPO"
  exit 2  # systemd retries after RestartSec; a checkout put in place later is picked up
fi
if [ ! -x "$SCAN_PY" ]; then
  printf 'scan_service_run: no Python at %s\n' "$SCAN_PY"
  exit 2
fi
cd "$SCAN_REPO" || exit 2
exec "$SCAN_PY" "$SCAN_REPO/tools/scan_service.py"
