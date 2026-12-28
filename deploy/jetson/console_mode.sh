#!/usr/bin/env bash
# Which mode the console hub starts with -- one line (deploy/jetson/README.md, "Console hub"):
#   deploy/jetson/console_mode.sh teleop   start in the teleop console
#   deploy/jetson/console_mode.sh bench    start in the bench console
#   deploy/jetson/console_mode.sh off      start with no backend (the board left free)
#   deploy/jetson/console_mode.sh status   the hub unit, the start mode and what the hub runs now
#   deploy/jetson/console_mode.sh install  the start scripts of this checkout put in place, nothing stopped or started
#                                          (jetson_sync.sh runs it after each copy; the hub takes them at its next start)
# The mode is switched on the console page while it runs (plan docs/plans/2026-12-10-console-hub.md); this sets the
# one a power-up starts in (CONSOLE_MODE in ~/.config/forklift-console/env) and restarts the hub so it takes effect:
# the running backend closes the way a switch closes it (DISARM first).
# The hub, its start script and the three backends' start scripts are installed from this checkout each time (a pulled change
# is picked up by running the line again). The two old units (forklift-teleop-console, forklift-bench-console) hold the
# same board and port: they are stopped and disabled first, and if one cannot be stopped nothing is started (exit 1).
# Lingering (`sudo loginctl enable-linger "$USER"`, once) is what starts the hub at boot without a login.
set -eu

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# the units name their start scripts as %h/.config/...: install them there whatever XDG_CONFIG_HOME says; the units go
# where systemd --user reads them
scripts="$HOME/.config"
units="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
env_file="${XDG_CONFIG_HOME:-$HOME/.config}/forklift-console/env"
HUB=forklift-console
OLD=(forklift-teleop-console forklift-bench-console)

install_all() {
  mkdir -p "$scripts/forklift-console" "$scripts/forklift-teleop" "$scripts/forklift-bench" "$scripts/forklift-operating" \
    "$units"
  install -m 755 "$here/console_run.sh" "$scripts/forklift-console/"
  install -m 755 "$here/teleop_console_run.sh" "$scripts/forklift-teleop/"
  install -m 755 "$here/../bench/bench_console_run.sh" "$scripts/forklift-bench/"
  install -m 755 "$here/operating_console_run.sh" "$scripts/forklift-operating/"  # switched to on the page only
  install -m 644 "$here/$HUB.service" "$units/"
}

install_said() {
  # install_all, naming the start scripts that were another version's
  local f changed=()
  for f in "$here/console_run.sh:forklift-console" "$here/teleop_console_run.sh:forklift-teleop" \
    "$here/../bench/bench_console_run.sh:forklift-bench" "$here/operating_console_run.sh:forklift-operating"; do
    cmp -s "${f%:*}" "$scripts/${f##*:}/$(basename "${f%:*}")" || changed+=("$(basename "${f%:*}")")
  done
  install_all
  if (( ${#changed[@]} )); then echo "changed: ${changed[*]}"; else echo "start scripts as they were"; fi
}

stop_old() {
  # a unit systemd does not know is nothing to stop; one it knows must stop, or the board stays held
  local u
  for u in "${OLD[@]}"; do
    if ! systemctl --user cat "$u" >/dev/null 2>&1; then
      continue
    fi
    if ! systemctl --user disable --now "$u"; then
      echo "console_mode: $u could not be stopped: nothing started" >&2
      exit 1
    fi
  done
}

set_mode() {
  # CONSOLE_MODE=<mode> in the hub's settings file; its other lines stay as they are
  mkdir -p "$(dirname "$env_file")"
  touch "$env_file"
  local tmp
  tmp="$(mktemp "$env_file.XXXXXX")"
  grep -v '^CONSOLE_MODE=' "$env_file" > "$tmp" || true
  printf 'CONSOLE_MODE=%s\n' "$1" >> "$tmp"
  mv "$tmp" "$env_file"
}

show() {
  local u
  for u in "$HUB" "${OLD[@]}"; do
    printf '%-26s enabled=%s active=%s\n' "$u" \
      "$(systemctl --user is-enabled "$u" 2>/dev/null || true)" "$(systemctl --user is-active "$u" 2>/dev/null || true)"
  done
  printf 'start mode: %s\n' "$(grep '^CONSOLE_MODE=' "$env_file" 2>/dev/null | tail -n 1 | cut -d= -f2 || true)"
}

case "${1:-}" in
  teleop|bench|off)
    install_all
    systemctl --user daemon-reload
    stop_old
    set_mode "$1"
    systemctl --user reset-failed "$HUB" 2>/dev/null || true  # an earlier start limit does not block this one
    systemctl --user enable "$HUB"
    systemctl --user restart "$HUB"
    show
    ;;
  install)
    install_said
    systemctl --user daemon-reload
    ;;
  status)
    show
    ;;
  *)
    echo "usage: $0 teleop|bench|off|install|status" >&2
    exit 2
    ;;
esac
