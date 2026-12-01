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
  if [ -s "$PIDFILE" ]; then
    pid=$(cat "$PIDFILE")
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid" && echo "stopped the tunnel loop ($pid)"
      exit 0
    fi
  fi
  echo "no tunnel loop running"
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
stop() {
  log "stopping"
  [ -n "$child" ] && kill -TERM "$child" 2>/dev/null
  rm -f "$PIDFILE"
  exit 0
}
trap stop TERM INT HUP

ssh_cmd=(ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3
         -o ConnectTimeout=8 -L "127.0.0.1:$LPORT:127.0.0.1:$RPORT" "$BENCH_HOST")
if [ -n "${SSHPASS:-}" ]; then
  ssh_cmd=(sshpass -e "${ssh_cmd[@]}")
fi

log "start: 127.0.0.1:$LPORT -> $BENCH_HOST:127.0.0.1:$RPORT"
while :; do
  start=$(date +%s)
  "${ssh_cmd[@]}" </dev/null >>"$LOG" 2>&1 &
  child=$!
  wait "$child"
  rc=$?
  child=""
  log "ssh ended (exit $rc after $(( $(date +%s) - start )) s); again in $RETRY s"
  sleep "$RETRY"
done
