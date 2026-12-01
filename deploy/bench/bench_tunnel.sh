#!/usr/bin/env bash
# The laptop's tunnel to the bench console on the Jetson (127.0.0.1:8765 -> the Jetson's 127.0.0.1:8765), kept up:
# when the Jetson reboots or the Wi-Fi drops, ssh exits and this loop opens it again. One loop at a time (a lock).
#
#   BENCH_HOST=<ssh host> deploy/bench/bench_tunnel.sh            # in the foreground
#   BENCH_HOST=<ssh host> setsid deploy/bench/bench_tunnel.sh &   # detached, survives the terminal
#   deploy/bench/bench_tunnel.sh --stop                           # stop the loop and its ssh
#
# A password login reads SSHPASS from the environment (sshpass -e); it is never put on a command line. Without
# SSHPASS, plain ssh (keys or an agent). Settings: BENCH_HOST (required), BENCH_LOCAL_PORT and BENCH_REMOTE_PORT
# (default 8765), BENCH_TUNNEL_LOG (default ~/.cache/forklift-bench/tunnel.log), BENCH_RETRY_S (default 3).
set -u

STATE_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/forklift-bench"
LOCK="$STATE_DIR/tunnel.lock"
PIDFILE="$STATE_DIR/tunnel.pid"
LOG="${BENCH_TUNNEL_LOG:-$STATE_DIR/tunnel.log}"
mkdir -p "$STATE_DIR"

if [ "${1:-}" = "--stop" ]; then
  pid=$(cat "$PIDFILE" 2>/dev/null || true)
  # only this script's own loop: a number, alive, and its command line naming this script (a pid left by a crash
  # may belong to another process now -- Codex tunnel r1 P1)
  case "$pid" in
    ''|*[!0-9]*) echo "no tunnel loop running"; exit 0 ;;
  esac
  if tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -q "bench_tunnel.sh"; then
    kill -TERM "$pid" && echo "stopped the tunnel loop ($pid)"
  else
    echo "no tunnel loop running"
    rm -f "$PIDFILE"
  fi
  exit 0
fi

: "${BENCH_HOST:?set BENCH_HOST to the ssh host of the Jetson}"
LPORT="${BENCH_LOCAL_PORT:-8765}"
RPORT="${BENCH_REMOTE_PORT:-8765}"
RETRY="${BENCH_RETRY_S:-3}"

exec 9>"$LOCK"
if ! flock -n 9; then
  echo "a tunnel loop already runs (lock $LOCK)" >&2
  exit 1
fi
echo $$ > "$PIDFILE"

log() { printf '%s bench_tunnel: %s\n' "$(date '+%F %T')" "$*" >> "$LOG"; }

child=""
stopping=0
stop() {
  stopping=1
  log "stopping"
  if [ -n "$child" ]; then
    kill -TERM "$child" 2>/dev/null
    wait "$child" 2>/dev/null
  fi
  rm -f "$PIDFILE"
  exit 0
}
trap stop TERM INT HUP

# no connection sharing and no backgrounding from the user's ssh config: the loop watches the ssh that owns the
# forward (Codex tunnel r1 P2)
ssh_cmd=(ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3
         -o ConnectTimeout=8 -o ControlMaster=no -o ControlPath=none -o ForkAfterAuthentication=no
         -L "127.0.0.1:$LPORT:127.0.0.1:$RPORT" "$BENCH_HOST")
if [ -n "${SSHPASS:-}" ]; then
  ssh_cmd=(sshpass -e "${ssh_cmd[@]}")
fi

log "start: 127.0.0.1:$LPORT -> $BENCH_HOST:127.0.0.1:$RPORT"
while [ "$stopping" -eq 0 ]; do
  start=$(date +%s)
  log "ssh start"
  "${ssh_cmd[@]}" </dev/null >>"$LOG" 2>&1 9>&- &  # the lock stays with the loop, never with ssh
  child=$!
  wait "$child"
  rc=$?
  child=""
  log "ssh ended (exit $rc after $(( $(date +%s) - start )) s); again in $RETRY s"
  sleep "$RETRY" &
  wait $!  # a TERM now is taken at once, not after the sleep
done
