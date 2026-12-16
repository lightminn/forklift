#!/usr/bin/env bash
# TEST ONLY: the Python the launch scripts are given (TELEOP_PY, OPERATING_PY) on the mock day. Everything runs on the
# real interpreter as it is; the operating run alone goes through operating_pty.py (its command line refuses a pty).
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ "${1:-}" = tools/real_autonomy.py ]; then
  shift
  exec "$MOCK_DAY_PY" "$here/operating_pty.py" "$@"
fi
exec "$MOCK_DAY_PY" "$@"
