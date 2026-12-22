#!/usr/bin/env bash
# How late the operating SLAM's answers come on the truck's Jetson, on a survey's own map and record
# (tools/hwday/slam_delay_bench.py). Laptop, main checkout, truck at rest:
#   HW_DAY=<day> bash tools/hwday/jetson_slam_delay.sh alone [survey] [seconds]   (console off: SLAM alone)
#   HW_DAY=<day> bash tools/hwday/jetson_slam_delay.sh load  [survey] [seconds]   (beside the obstacle map and permission)
# survey: a name under ~/map_bundles (default hand1_s1, its build b1); seconds of the record (default 150). One run
# stops by itself in 4.5 minutes at most. Nothing is started, stopped or changed on the Jetson but this run's own
# container and its folder ~/slam_delay/<stamp>: no jsync (the truck's tree is measured as it is), no board, camera,
# LiDAR or console. The console and what else ran are written down. Results to $HW_OUT/slam_delay_<mode>_<stamp>/.
# CUT=<file>: the survey's first part, made on the laptop (slam_delay_bench.py --cut), is played in place of the
# Jetson's own whole record (99 MB to read). Every 10 s the figures so far come as a SOFAR line into log.txt here.
set +x -u  # no trace: it would print the ssh password into log.txt
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
set +e
mode="${1:-}"; survey="${2:-hand1_s1}"; seconds="${3:-150}"
case "$mode" in alone) extra= ;; load) extra=--load ;; *) echo "usage: HW_DAY=<day> bash $0 alone|load [survey] [seconds]"; exit 2 ;; esac
[[ "$survey" =~ ^[A-Za-z0-9_-]+$ && "$seconds" =~ ^[0-9]+$ ]] || { echo "the survey is a name, seconds a number"; exit 2; }
stamp="$(date +%Y%m%d_%H%M%S)"; run="$HW_OUT/slam_delay_${mode}_$stamp"; mkdir -p "$run"
there="slam_delay/$stamp"
jssh "mkdir -p ~/$there && cat > ~/$there/slam_delay_bench.py" < "$(dirname -- "${BASH_SOURCE[0]}")/slam_delay_bench.py" \
  || { echo "not run: the Jetson does not take the script"; exit 2; }
record=
if [[ -n "${CUT:-}" ]]; then
  [[ -s "$CUT" ]] || { echo "no such file: $CUT"; exit 2; }
  jssh "gzip -dc > ~/$there/record.jsonl" < "$CUT" || { echo "not run: the Jetson does not take the record"; exit 2; }
  record=1
fi
[[ "$mode" != alone || "$(jssh 'systemctl --user is-active forklift-console' < /dev/null)" != active ]] \
  || echo "WARN the console is on: this is not SLAM alone"
jssh "cd ~/$there && FORKLIFT_TREE=\$HOME/forklift PYTHONDONTWRITEBYTECODE=1 timeout -s INT -k 20 270 ~/forklift/.venv/bin/python slam_delay_bench.py ~/map_bundles/$survey --out ~/$there/out --seconds $seconds $extra ${record:+--record ~/$there/record.jsonl}" \
  < /dev/null 2>&1 | tee "$run/log.txt"
rc="${PIPESTATUS[0]}"
jssh "tar -C ~/$there -cf - out" < /dev/null | tar -xf - -C "$run" && [[ -s "$run/out/slam_delay.json" ]] \
  || { echo "FAIL no result (exit $rc): $run/log.txt"; exit 1; }
[[ "$rc" == 0 ]] || { echo "FAIL the run ended early (exit $rc): $run/out/slam_delay.json"; exit 1; }
echo "DONE $run/out/slam_delay.json"
