# 11-17 (plan B): sourced by the jetson_*.sh scripts (run those with bash; this file reads BASH_SOURCE, so sourcing it
# from zsh does not work). The Jetson's address comes from data/jetson_check/2026-11-17/host.txt (written by
# jetson_find.sh), else $JETSON_HOST, else <account>@forklift-jetson.local. The account is $JETSON_USER (default
# zetin: the truck's Jetson since its 2026-11-22 reinstall, hostname forklift-jetson -- docs/validation/
# 2026-11-24-arrival-day.md; the 11-17 Orin Nano Super, scienceowl@jetson.local, is no longer the truck's). $HW_DAY
# (default 2026-11-17) names the record folder data/jetson_check/<day>/.
# Passwords only from the environment: ssh through `sshpass -e` ($JETSON_SSH_PASS in SSHPASS), sudo with
# $JETSON_SUDO_PASS on ssh's stdin -- never on a command line, never in a file (global rules, wiki remote-hosts).
# Both Jetsons take the same passwords (user 2026-11-18); for another one set JETSON_USER and JETSON_HOST.
set -euo pipefail
HW_REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
HW_OUT="$HW_REPO/data/jetson_check/${HW_DAY:-2026-11-17}"
mkdir -p "$HW_OUT"
JUSER="${JETSON_USER:-zetin}"
if [[ -s "$HW_OUT/host.txt" ]]; then JHOST="$JUSER@$(head -1 "$HW_OUT/host.txt")"
elif [[ -n "${JETSON_HOST:-}" ]]; then JHOST="$JETSON_HOST"
else JHOST="$JUSER@forklift-jetson.local"; fi
: "${JETSON_SSH_PASS:?JETSON_SSH_PASS is not in this session environment (restart the session after adding it)}"
command -v sshpass >/dev/null || { echo "sshpass is not installed (sudo pacman -S sshpass)" >&2; exit 2; }
JOPTS=(-o ConnectTimeout=10 -o ServerAliveInterval=15 -o StrictHostKeyChecking=accept-new -o ClearAllForwardings=yes)
jssh() { SSHPASS="$JETSON_SSH_PASS" sshpass -e ssh "${JOPTS[@]}" "$JHOST" "$@"; }
# jsudo '<command>' : sudo takes the password line from ssh's stdin; the command itself runs with stdin from
# /dev/null (exec </dev/null inside the sudo'd shell), so a prompt such as nvpmodel's reboot question never sees the
# password, also when sudo had it cached and did not read it (Codex P1). No single quotes inside <command>.
jsudo() {
  : "${JETSON_SUDO_PASS:?JETSON_SUDO_PASS is not in this session environment}"
  case "$1" in *"'"*) echo "jsudo: no single quotes in the command" >&2; return 2;; esac
  printf '%s\n' "$JETSON_SUDO_PASS" | SSHPASS="$JETSON_SSH_PASS" sshpass -e ssh "${JOPTS[@]}" "$JHOST" \
    "sudo -S -p '' sh -c 'exec </dev/null; $1'"
}
# jspeed: whether the Jetson's Python runs the searches the truck waits for on their fast form (runtime_env_check.py).
# Slow ones (its exit 3) are a warning -- the truck still drives; anything else is a failed part. Uses the caller's
# say, log and fails.
jspeed() {
  local what="the fast searches work without the packages it has not (and are compiled)" rc=0
  jssh 'cd ~/forklift && PYTHONPATH=src .venv/bin/python tools/hwday/runtime_env_check.py' >> "$log" 2>&1 || rc=$?
  case $rc in
    0) say "OK    $what";;
    3) say "WARN  slow searches, a look or a check may take half a minute (see $log)";;
    *) say "FAIL  $what (see $log)"; fails+=("$what");;
  esac
}
# the arm64 scan image's readiness and load (jload_scan_image), shared by jetson_prep.sh and jetson_a2m12.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_image.sh"
# jsync: the repo's tracked files to ~/forklift on the Jetson, refusing to overwrite a config/real measurement the
# Jetson has and this checkout does not (jsync_lib.sh)
source "$(dirname -- "${BASH_SOURCE[0]}")/jsync_lib.sh"
