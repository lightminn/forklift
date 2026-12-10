#!/usr/bin/env bash
# 2026-12-08 (lead request after #858): the lead's own morning on the truck's Jetson, in one run from the laptop. It does
# not stand in for any user step of the survey field sheet (docs/plans/2026-12-03-real-survey-field-sheet.md).
#   HW_DAY=<day> bash tools/hwday/jetson_lead_morning.sh
# Run it from the main checkout (it holds data/hwday/ for jetson_sync.sh), after tools/hwday/sync_main.sh: the steps
# that copy this checkout to the Jetson (2 and 4) run only when HEAD is origin/main with no tracked edits.
# Steps, in this order; a step that fails is marked FAIL and the next one runs:
#   1 morning    jetson_morning.sh, then df on the Jetson (home free space at least LEAD_MIN_FREE_GIB, default 10: the
#                field sheet's floor below which the lead is told and --record-recognition is left out)
#   2 sync       jetson_sync.sh (jsync and its guard against overwriting a Jetson measurement, dumper, lidar.yaml)
#   3 teleop     deploy/jetson/console_mode.sh teleop on the Jetson: the console hub (forklift-console) reinstalled from
#                the synced tree, its start mode teleop (the two old console units disabled)
#   4 gpu        jetson_gpu.sh check, install, smoke; the smoke's JSON lines saved apart
#   5 equal      teleop console stopped, then docs/validation/2026-12-08-read-frame-exact/equal_table.py operate
#                (variants off/on, BLAS 1 and default) and its two compares; PASS only with both compares at
#                "different": 0 and EQUAL_EXIT 0. The four JSONs are copied back. The capture is the folder matching
#                EQUAL_CAP (default */rehearsal_20261207_1940/cap) under ~/recog_runs, ~/forklift or ~/data.
#   6 rf_bench   ~/rf_bench/run3.sh (s1fix) on the Jetson, with the teleop console still stopped
#   7 console    the console hub started again; PASS when, within LEAD_CONSOLE_WAIT_S (default 120 s; numba's first
#                compile takes about 20 s), the hub's own process listens on its HTTP port (CONSOLE_PORT from
#                ~/.config/forklift-console/env on the Jetson, else 8765) and its backend on the loopback port
#                (CONSOLE_CHILD_PORT, else 8770). A port still held after the unit stopped
#                (a console started by hand) is FAIL before the start. Before the restart it waits until the Jetson
#                clock's first NTP sync (timedatectl NTPSynchronized=yes; the journal's "Initial clock synchronization",
#                CLOCK_MONOTONIC; unread after 10 s of retries, the whole wait) is LEAD_NTP_SETTLE_S old (default 300): systemd-timesyncd slews CLOCK_MONOTONIC up to
#                about 1 % for minutes after that sync, which the console's clock rate check reads as RATE_OUT for the
#                session (2026-12-08). The console unit starts at boot, before the sync, so this restart is the one
#                that counts. An unsynchronized clock (no network) is not waited for; the row says so.
# LEAD_STEPS="5 6 7" runs only those steps (the others show SKIP). Every step's output is in its own file under
# $HW_OUT/lead_morning_<time>/ and the table at the end (also summary.txt there) names it. Every step goes to the one
# Jetson jetson_lib.sh picked (host.txt, else JETSON_HOST): jetson_gpu.sh is handed that address, and a host.txt that
# changes during the run (jetson_find.sh in another terminal) stops the steps whose scripts would read it again.
# The copy guard is checked before and after every copy; a checkout that changed during a copy is a FAIL (run again),
# and the console is then neither reinstalled (3) nor started (7) from that tree. Exit 0 when every step that
# ran passed, else 1. No sudo is used; ssh takes $JETSON_SSH_PASS through jetson_lib.sh (sshpass -e), nothing secret
# is put on a command line or in a file.
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
set +e  # from here a failing step is recorded, not the end of the run
hw="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
RUN="$HW_OUT/lead_morning_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN" || exit 1
STEPS=" ${LEAD_STEPS:-1 2 3 4 5 6 7} "
UNIT=forklift-console  # the console hub (plan 2026-12-10-console-hub); it runs the teleop console as its child
WAIT_S="${LEAD_CONSOLE_WAIT_S:-120}"
SETTLE_S="${LEAD_NTP_SETTLE_S:-300}"
MIN_FREE_GIB="${LEAD_MIN_FREE_GIB:-10}"
CAP="${EQUAL_CAP:-*rehearsal_20261207_1940/cap}"
rows=()

row() { rows+=("$1|$2|$3|$4|$5"); }               # number, name, PASS/FAIL/SKIP, detail, result path
say() { echo "$*" | tee -a "$log"; }
logged() { "$@" 2>&1 | tee -a "$log"; return "${PIPESTATUS[0]}"; }  # the command's own exit status

# the copy to the Jetson only from origin/main without tracked edits (jsync writes this tree over ~/forklift), checked
# again before every copy: a branch switch or an edit while the run waits is caught at the next copy
git -C "$HW_REPO" fetch -q origin 2>/dev/null || echo "git fetch failed: comparing with the local origin/main"
start_head="$(git -C "$HW_REPO" rev-parse HEAD 2>/dev/null)"
head_rev="$(git -C "$HW_REPO" rev-parse --short HEAD 2>/dev/null)"
guard=""
check_guard() {
  local now
  now="$(git -C "$HW_REPO" rev-parse HEAD 2>/dev/null)"
  if [[ "$now" != "$start_head" ]]; then guard="the checkout moved from $head_rev during the run"
  elif [[ "$now" != "$(git -C "$HW_REPO" rev-parse origin/main 2>/dev/null)" ]]; then
    guard="checkout $head_rev is not origin/main (tools/hwday/sync_main.sh first)"
  elif ! git -C "$HW_REPO" diff --quiet HEAD --; then guard="tracked edits in $HW_REPO"
  else guard=""; fi
  [[ -z "$guard" ]]
}
check_guard
# the address a script sourcing jetson_lib.sh now would pick, by the library's own rule; it must still be JHOST
host_now() {
  if [[ -s "$HW_OUT/host.txt" ]]; then echo "$JUSER@$(head -1 "$HW_OUT/host.txt")"
  elif [[ -n "${JETSON_HOST:-}" ]]; then echo "$JETSON_HOST"
  else echo "$JUSER@forklift-jetson.local"; fi
}
host_same() { [[ "$(host_now)" == "$JHOST" ]]; }
host_moved="host.txt changed during the run: run again"
synced=0
tainted=0  # the checkout changed during a copy: the Jetson's tree is not a clean commit  # this run copied HEAD to the Jetson: the equal table's tree is then HEAD

# the unit's state, or "manual" when a teleop bridge runs that is not the hub's own child (a console started by hand,
# field sheet 0-S8): the hub stays active in mode off or after a failed start, so its state alone does not say
teleop_state() {
  jssh "hub=\$(systemctl --user show -p MainPID --value $UNIT 2>/dev/null); for p in \$(pgrep -u \"\$(id -u)\" -f 'tools/[t]eleop_bridge.py'); do [ \"\$(ps -o ppid= -p \$p | tr -d ' ')\" = \"\$hub\" ] || { echo manual; exit 0; }; done; systemctl --user is-active $UNIT" \
    2>/dev/null | tail -1
}

step1() {
  log="$RUN/1_morning.txt"
  local rc free kib
  if ! host_same; then say "not run: $host_moved"; row 1 morning FAIL "not run: host.txt changed" "$log"; return; fi
  logged bash "$hw/jetson_morning.sh"; rc=$?
  say "== df"
  logged jssh 'df -h / ~ && echo "home_free_kib $(df -Pk ~ | tail -1 | tr -s " " | cut -d" " -f4)"'
  kib="$(sed -n 's/^home_free_kib \([0-9][0-9]*\)$/\1/p' "$log" | tail -1)"
  if [[ -z "$kib" ]]; then free="df unread"; else free="home free $((kib / 1048576)) GiB"; fi
  if (( rc == 0 )) && [[ -n "$kib" ]] && (( kib >= MIN_FREE_GIB * 1048576 )); then
    row 1 morning PASS "morning ok; $free" "$log"
  else
    row 1 morning FAIL "morning exit $rc; $free (floor $MIN_FREE_GIB GiB)" "$log"
  fi
}

step2() {
  log="$RUN/2_sync.txt"
  if ! check_guard; then say "not run: $guard"; row 2 sync FAIL "not run: $guard" "$log"; return; fi
  local rc
  if ! host_same; then say "not run: $host_moved"; row 2 sync FAIL "not run: host.txt changed" "$log"; return; fi
  logged bash "$hw/jetson_sync.sh"; rc=$?
  if ! check_guard; then
    tainted=1; say "$guard"; row 2 sync FAIL "the checkout changed during the copy ($guard): run again" "$log"; return
  fi
  grep -q '^lidar.yaml jetson ' "$log" && synced=1  # jsync went through even when a later check failed
  if (( rc == 0 )); then row 2 sync PASS "synced $head_rev" "$log"
  else row 2 sync FAIL "exit $rc ($(grep -E '^NOT SYNCED|refus' "$log" | tail -1))" "$log"; fi
}

step3() {
  log="$RUN/3_teleop_unit.txt"
  local rc
  if (( tainted )); then say "not run: the Jetson's tree changed during a copy"; row 3 teleop FAIL "not run: tree changed during a copy" "$log"; return; fi
  logged jssh 'cd ~/forklift && bash deploy/jetson/console_mode.sh teleop'; rc=$?
  if (( rc == 0 )) && grep -qE "^$UNIT +enabled=enabled active=active$" "$log"; then
    row 3 teleop PASS "unit reinstalled, enabled, active" "$log"
  else
    row 3 teleop FAIL "exit $rc; $(grep -E "^$UNIT " "$log" | tail -1)" "$log"
  fi
}

step4() {
  log="$RUN/4_gpu.txt"
  local json="$RUN/4_gpu_smoke.jsonl" s rc out=()
  : > "$json"
  for s in check install smoke; do
    say "== jetson_gpu.sh $s"
    if ! check_guard; then say "not run: $guard"; out+=("$s not_run"); continue; fi
    if [[ "$s" == smoke ]]; then
      JETSON_HOST="$JHOST" bash "$hw/jetson_gpu.sh" smoke 2>&1 | tee -a "$log" | tee "$RUN/4_gpu_smoke.txt"
      rc=${PIPESTATUS[0]}
      grep '^{' "$RUN/4_gpu_smoke.txt" > "$json"
    else
      logged env JETSON_HOST="$JHOST" bash "$hw/jetson_gpu.sh" "$s"; rc=$?
    fi
    if ! check_guard; then
      tainted=1; say "the checkout changed during the copy: $guard"; out+=("$s changed_during_copy"); break
    fi
    (( rc == 0 )) && synced=1  # jetson_gpu.sh copies HEAD before its step
    out+=("$s $rc")
  done
  if [[ "${out[*]}" == *changed_during_copy* ]]; then
    row 4 gpu FAIL "the checkout changed during the copy ($guard): run again (${out[*]})" "$log"; return
  fi
  if [[ "${out[*]}" == *not_run* ]]; then
    row 4 gpu FAIL "not run: $guard (${out[*]})" "$log"; return
  fi
  if [[ "${out[*]}" == "check 0 install 0 smoke 0" ]] && (( $(wc -l < "$json") == 2 )); then
    synced=1; row 4 gpu PASS "check, install, smoke exit 0; smoke JSON $json" "$log"
  else
    row 4 gpu FAIL "exit: ${out[*]}; smoke JSON lines $(wc -l < "$json")" "$log"
  fi
}

step5() {
  log="$RUN/5_equal_table.txt"
  local state rc out tree
  logged jssh "systemctl --user stop $UNIT"
  state="$(teleop_state)"
  say "teleop console: $state"
  if [[ "$state" != inactive && "$state" != failed ]]; then
    row 5 equal FAIL "not run: the teleop console is ${state:-unread}" "$log"; return
  fi
  if (( synced )); then tree="$head_rev"; else tree="unsynced_$head_rev"; fi  # an unsynced Jetson tree is not HEAD
  logged jssh "TREE_REV=$tree CAP_PATTERN='$CAP' bash -s" <<'REMOTE'
set -u
cd ~/forklift || exit 1
CAP=$(find ~/recog_runs ~/forklift ~/data -maxdepth 7 -type d -path "$CAP_PATTERN" 2>/dev/null | head -1)
[ -n "$CAP" ] || { echo "NO_CAP $CAP_PATTERN"; exit 2; }
echo "CAP $CAP"
export TREE_REV
S=docs/validation/2026-12-08-read-frame-exact/equal_table.py
O=~/equal_$(date +%Y%m%d_%H%M%S); mkdir -p "$O"
echo "OUT $O"
PY=.venv/bin/python
rc=0
for v in off on; do
  OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src:. $PY $S operate "$CAP" --variant $v --json "$O/blas1_$v.json" --jobs 1 || rc=1
done
for v in off on; do
  env -u OMP_NUM_THREADS -u OPENBLAS_NUM_THREADS PYTHONPATH=src:. $PY $S operate "$CAP" --variant $v --json "$O/default_$v.json" --jobs 1 || rc=1
done
for b in blas1 default; do
  echo "== $b off vs on"
  PYTHONPATH=src:. $PY $S compare "$O/${b}_off.json" "$O/${b}_on.json" --groups B640,B848,C640,C848 || rc=1
done
echo "EQUAL_EXIT $rc"
REMOTE
  out="$(sed -n 's/^OUT \(\/[A-Za-z0-9_./-]*\)$/\1/p' "$log" | tail -1)"
  if [[ -n "$out" ]]; then
    mkdir -p "$RUN/5_equal_table"
    jssh "tar -C $out -cf - ." | tar -xf - -C "$RUN/5_equal_table" || { say "copy back of $out failed"; out="$out (not copied back)"; }
  fi
  rc="$(sed -n 's/^EQUAL_EXIT \([0-9]*\)$/\1/p' "$log" | tail -1)"
  local zero; zero="$(grep -cE '"different": 0[,}]' "$log")"
  if [[ "$rc" == 0 ]] && (( zero == 2 )); then
    local where="$RUN/5_equal_table"; [[ "$out" == *"not copied back"* ]] && where="$log"
    row 5 equal PASS "different 0 in both compares, EQUAL_EXIT 0 (tree $tree; Jetson $out)" "$where"
  else
    row 5 equal FAIL "EQUAL_EXIT ${rc:-none}; compares at different 0: $zero of 2 (Jetson ${out:-no OUT})" "$log"
  fi
}

step6() {
  log="$RUN/6_rf_bench.txt"
  local state rc
  state="$(teleop_state)"
  say "teleop console: $state"
  if [[ "$state" != inactive && "$state" != failed ]]; then
    row 6 rf_bench FAIL "not run: the teleop console is ${state:-unread}" "$log"; return
  fi
  logged jssh 'test -f ~/rf_bench/run3.sh || { echo "no ~/rf_bench/run3.sh"; exit 2; }; cd ~/rf_bench && bash ./run3.sh'
  rc=$?
  if (( rc == 0 )); then row 6 rf_bench PASS "run3.sh exit 0" "$log"; else row 6 rf_bench FAIL "run3.sh exit $rc" "$log"; fi
}

step7() {
  log="$RUN/7_console.txt"
  local rc
  if (( tainted )); then say "not run: the Jetson's tree changed during a copy"; row 7 console FAIL "not run: tree changed during a copy" "$log"; return; fi
  logged jssh "UNIT=$UNIT WAIT_S=$WAIT_S SETTLE_S=$SETTLE_S bash -s" <<'REMOTE'
# the clock first: CLOCK_MONOTONIC is slewed by systemd-timesyncd for minutes after its first sync (2026-12-08 RATE_OUT),
# so the console starts SETTLE_S after that sync; the console keeps running while this waits
SETTLE_S=${SETTLE_S:-300}
if [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ]; then
  # timesyncd marks the kernel synchronized before it logs the first sync: read the journal again briefly
  n=0
  while :; do
    first=$(journalctl -b -u systemd-timesyncd -o short-monotonic --no-pager 2>/dev/null |
      sed -n 's/^\[ *\([0-9][0-9]*\)\.[0-9]*\].*Initial clock synchronization.*/\1/p' | tail -1)
    [ -n "$first" ] || [ "$n" -ge 5 ] && break
    n=$((n + 1)); sleep 2
  done
  up=$(cut -d. -f1 "${PROC_UPTIME:-/proc/uptime}")
  if [ -z "$first" ]; then
    echo "NTP_SYNC_UNREAD waiting the whole $SETTLE_S s"
    sleep "$SETTLE_S"
  elif [ $((first + SETTLE_S - up)) -gt 0 ]; then
    echo "NTP_WAIT $((first + SETTLE_S - up)) s (first sync $((up - first)) s ago)"
    sleep $((first + SETTLE_S - up))
  else
    echo "NTP_SETTLED first sync $((up - first)) s ago"
  fi
else
  echo "NTP_UNSYNCED"
fi
# the ports the hub's start script will use: its env file, else its defaults
PORT=$(set -a; . "${XDG_CONFIG_HOME:-$HOME/.config}/forklift-console/env" >/dev/null 2>&1; echo "${CONSOLE_PORT:-8765}")
CPORT=$(set -a; . "${XDG_CONFIG_HOME:-$HOME/.config}/forklift-console/env" >/dev/null 2>&1; echo "${CONSOLE_CHILD_PORT:-8770}")
# a listener the console's 127.0.0.1 bind would collide with: that address or a wildcard (not [::1] or a LAN address)
listener() {
  ss -Hltnp "sport = :$PORT" 2>/dev/null | awk '$4 ~ /^(127\.0\.0\.1|0\.0\.0\.0|\*|\[::\]|\[::ffff:127\.0\.0\.1\]):/'
}
systemctl --user stop "$UNIT"
if [ -n "$(listener)" ]; then echo "port $PORT is held with the unit stopped:"; listener; exit 3; fi
systemctl --user reset-failed "$UNIT" 2>/dev/null || true  # an earlier start limit does not block this start
systemctl --user start "$UNIT" || exit 1
i=0
while [ "$i" -lt "$WAIT_S" ]; do
  pid=$(systemctl --user show -p MainPID --value "$UNIT")
  # the backend port's listener is the hub's own child (its start script execs the console), not another process
  cpid=$(ss -Hltnp "sport = :$CPORT" 2>/dev/null | awk '$4 ~ /^(127\.0\.0\.1|0\.0\.0\.0|\*|\[::\]|\[::ffff:127\.0\.0\.1\]):/' | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2)
  if [ "${pid:-0}" != 0 ] && listener | grep -q "pid=$pid," && [ -n "$cpid" ] \
      && [ "$(ps -o ppid= -p "$cpid" | tr -d ' ')" = "$pid" ]; then
    echo "CONSOLE_UP port $PORT pid $pid, backend on $CPORT after ${i} s"; exit 0
  fi
  sleep 1; i=$((i + 1))
done
echo "port $PORT not up from the unit after $WAIT_S s"
systemctl --user status --no-pager "$UNIT" | tail -5
journalctl --user -u "$UNIT" -n 30 --no-pager
exit 1
REMOTE
  rc=$?
  local ntp clock
  ntp="$(grep -E '^NTP_' "$log" | tail -1)"
  case "$ntp" in
    NTP_WAIT*) clock="; waited for the Jetson clock: ${ntp#NTP_WAIT }" ;;
    NTP_UNSYNCED) clock="; NTP not synchronized: once it syncs, restart the console after 5 min (field sheet)" ;;
    NTP_SYNC_UNREAD*) clock="; first NTP sync time unread: waited the whole settle time" ;;
    *) clock="" ;;
  esac
  if (( rc == 0 )); then row 7 console PASS "$(grep '^CONSOLE_UP' "$log" | tail -1)$clock" "$log"
  elif (( rc == 3 )); then row 7 console FAIL "$(grep '^port .* is held' "$log" | tail -1) (a console started by hand?)$clock" "$log"
  else row 7 console FAIL "exit $rc; the unit's port not up in $WAIT_S s$clock" "$log"; fi
}

echo "lead morning on $JHOST; results in $RUN"
[[ -n "$guard" ]] && echo "copy guard: $guard -- steps 2 and 4 will not copy"
names=(x morning sync teleop gpu equal rf_bench console)
for n in 1 2 3 4 5 6 7; do
  if [[ "$STEPS" == *" $n "* ]]; then
    echo; echo "=== step $n ${names[$n]}"
    "step$n"
  else
    row "$n" "${names[$n]}" SKIP "not in LEAD_STEPS" "-"
  fi
done

{
  echo
  printf '%-2s %-9s %-5s %s\n' "#" step result "detail -> file"
  for r in "${rows[@]}"; do
    IFS='|' read -r n name verdict detail path <<< "$r"
    printf '%-2s %-9s %-5s %s\n' "$n" "$name" "$verdict" "$detail"
    printf '%-18s -> %s\n' "" "$path"
  done
  echo "results: $RUN"
} | tee "$RUN/summary.txt"
# the exit code from the rows themselves, not from summary.txt (a full disk must not turn a FAIL into exit 0)
for r in "${rows[@]}"; do [[ "$r" == *"|FAIL|"* ]] && exit 1; done
exit 0
