#!/usr/bin/env bash
# Which console the Jetson starts at boot -- one line (deploy/jetson/README.md, "Teleop console"):
#   deploy/jetson/console_mode.sh teleop   the teleop console (forklift-teleop-console.service)
#   deploy/jetson/console_mode.sh bench    the bench console (forklift-bench-console.service)
#   deploy/jetson/console_mode.sh status   which one is enabled and running
# Both hold the same board and port, so the other one is stopped and disabled first; if it is installed and cannot be
# stopped, nothing is started (exit 1). The chosen unit and its start script are installed from this checkout each
# time (a pulled change is picked up by running the line again). Lingering (`sudo loginctl enable-linger "$USER"`,
# once) is what starts it at boot without a login.
set -eu

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# the units name their start scripts as %h/.config/...: install them there whatever XDG_CONFIG_HOME says; the units go
# where systemd --user reads them
scripts="$HOME/.config"
units="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
TELEOP=forklift-teleop-console
BENCH=forklift-bench-console

install_teleop() {
  mkdir -p "$scripts/forklift-teleop" "$units"
  install -m 755 "$here/teleop_console_run.sh" "$scripts/forklift-teleop/"
  install -m 644 "$here/$TELEOP.service" "$units/"
}

install_bench() {
  mkdir -p "$scripts/forklift-bench" "$units"
  install -m 755 "$here/../bench/bench_console_run.sh" "$scripts/forklift-bench/"
  install -m 644 "$here/../bench/$BENCH.service" "$units/"
}

stop_other() {
  # a unit systemd does not know is nothing to stop; one it knows must stop, or the board stays held
  if ! systemctl --user cat "$1" >/dev/null 2>&1; then
    return 0
  fi
  if ! systemctl --user disable --now "$1"; then
    echo "console_mode: $1 could not be stopped: nothing started" >&2
    exit 1
  fi
}

show() {
  for u in "$TELEOP" "$BENCH"; do
    printf '%-26s enabled=%s active=%s\n' "$u" \
      "$(systemctl --user is-enabled "$u" 2>/dev/null || true)" "$(systemctl --user is-active "$u" 2>/dev/null || true)"
  done
}

case "${1:-}" in
  teleop)
    install_teleop
    systemctl --user daemon-reload
    stop_other "$BENCH"
    systemctl --user reset-failed "$TELEOP" 2>/dev/null || true  # an earlier start limit does not block this one
    systemctl --user enable --now "$TELEOP"
    show
    ;;
  bench)
    install_bench
    systemctl --user daemon-reload
    stop_other "$TELEOP"
    systemctl --user reset-failed "$BENCH" 2>/dev/null || true
    systemctl --user enable --now "$BENCH"
    show
    ;;
  status)
    show
    ;;
  *)
    echo "usage: $0 teleop|bench|status" >&2
    exit 2
    ;;
esac
