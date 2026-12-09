#!/usr/bin/env bash
# Steering plan 2026-12-09 section 3: the D435i IMU recorded on the Jetson beside the teleop console, for
# tools/steer_yaw_fit.py (q0, rolling backlash, curvature table). The console records itself (~/teleop_runs).
#   bash tools/hwday/jetson_steer_yaw.sh check            a 5 s IMU record beside the running console (the camera
#                                                         lock and the console's record folder: before the first drive)
#   bash tools/hwday/jetson_steer_yaw.sh start [SECONDS]  start the IMU record (default 3600 s), detached; notes the
#                                                         console's newest record folder
#   bash tools/hwday/jetson_steer_yaw.sh status           running or not, rows so far
#   bash tools/hwday/jetson_steer_yaw.sh stop             end it early (SIGINT: the recorder writes its footer)
#   bash tools/hwday/jetson_steer_yaw.sh fetch [FIT ARGS] copy imu.jsonl and that console record to
#                                                         data/jetson_check/<day>/steer_yaw/, then run the fit (e.g.
#                                                         --distance-scale K after the tape check)
# HW_DAY (YYYY-MM-DD, default today) names the folders: ~/forklift/data/steer_yaw/<day>/ on the Jetson. HW_PART
# (lower-case letters, optional) makes a separate record of its own, <day>-<part>/ (e.g. HW_PART=spin for the field
# sheet's wheel-spin runs, which must not enter the fit); its fetch copies without fitting. The video console stays
# off (the camera is the IMU's). Passwords only from the environment (jetson_lib.sh).
export HW_DAY="${HW_DAY:-$(date +%F)}"
[[ "$HW_DAY" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}$ ]] || { echo "HW_DAY must be YYYY-MM-DD, got '$HW_DAY'"; exit 2; }
HW_PART="${HW_PART:-}"
[[ -z "$HW_PART" || "$HW_PART" =~ ^[a-z]+$ ]] || { echo "HW_PART must be lower-case letters, got '$HW_PART'"; exit 2; }
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
REMOTE="data/steer_yaw/$HW_DAY${HW_PART:+-$HW_PART}"
LOCAL="data/jetson_check/$HW_DAY/steer_yaw${HW_PART:+-$HW_PART}"
case "${1:-}" in
  check)
    # no sync: the Jetson already has tools/imu_record.py and the console runs from that checkout. The console must run
    # with --camera off (TELEOP_EXTRA), else it holds the D435i and the record below is refused.
    jssh "cd ~/forklift && mkdir -p $REMOTE && rm -f $REMOTE/check.jsonl && PYTHONPATH=src .venv/bin/python tools/imu_record.py --out $REMOTE/check.jsonl --seconds 5" \
      || { echo "the 5 s IMU record failed (camera held by the console? start it with TELEOP_EXTRA='--camera off'): see above"; exit 1; }
    # the console's newest record must be growing now (an old folder, or no record, would be fetched wrongly)
    jssh "cd ~/forklift && echo imu rows: \$(grep -c '\"t\": \"imu\"' $REMOTE/check.jsonl)
          d=\$(ls -1dt ~/teleop_runs/teleop_* 2>/dev/null | head -1); f=\$d/teleop.jsonl
          test -s \$f || { echo \"no console record (\$d)\"; exit 1; }
          a=\$(stat -c %s \$f); sleep 3; b=\$(stat -c %s \$f)
          if [ \$b -gt \$a ]; then echo console record \$d growing; else echo \"console record \$d is not growing: is the console running with a record?\"; exit 1; fi" \
      || exit 1
    ;;
  start)
    secs="${2:-3600}"
    [[ "$secs" =~ ^[0-9]+$ ]] && (( 10#$secs >= 60 )) || { echo "SECONDS must be a whole number >= 60"; exit 2; }
    jssh "cd ~/forklift && test ! -e $REMOTE/imu.jsonl" || { echo "$REMOTE/imu.jsonl exists on the Jetson: not overwritten"; exit 2; }
    # setsid + nohup: the record keeps going if the Wi-Fi ssh drops; the console's newest record folder is noted
    jssh "cd ~/forklift || exit 1; mkdir -p $REMOTE || exit 1
          ls -1dt ~/teleop_runs/teleop_* 2>/dev/null | head -1 > $REMOTE/teleop_dir
          test -s $REMOTE/teleop_dir || { echo 'no console record under ~/teleop_runs: is the console running?'; exit 1; }
          # setsid -f forks by itself (a shell's '&' would start the recorder with SIGINT ignored, and stop needs it);
          # the small sh writes its own pid and execs the recorder in place, so the pid file is the recorder's
          PYTHONPATH=src setsid -f sh -c 'echo \$\$ > $REMOTE/imu.pid; exec nohup .venv/bin/python tools/imu_record.py --out $REMOTE/imu.jsonl --seconds $((10#$secs))' > $REMOTE/imu.log 2>&1 < /dev/null
          sleep 3; a=\$(grep -c '\"t\": \"imu\"' $REMOTE/imu.jsonl 2>/dev/null); sleep 2; b=\$(grep -c '\"t\": \"imu\"' $REMOTE/imu.jsonl 2>/dev/null)
          pid=\$(cat $REMOTE/imu.pid 2>/dev/null)
          if [ -n \"\$pid\" ] && kill -0 \$pid 2>/dev/null && [ \"\${b:-0}\" -gt \"\${a:-0}\" ]; then echo started pid \$pid, imu rows growing, console record \$(cat $REMOTE/teleop_dir); else echo 'FAILED to start (recorder gone or no imu rows growing):'; cat $REMOTE/imu.log; exit 1; fi" \
      || exit 1
    echo "IMU record until $(date -d "+$((10#$secs)) sec" +%T). Stand 20 s before and after every run."
    ;;
  status)
    jssh "cd ~/forklift/$REMOTE || exit 1
          pid=\$(cat imu.pid 2>/dev/null)
          if [ -n \"\$pid\" ] && kill -0 \$pid 2>/dev/null; then echo RUNNING pid \$pid; else echo 'not running'; fi
          echo rows: \$(wc -l < imu.jsonl 2>/dev/null)
          tail -n 1 imu.jsonl 2>/dev/null | grep -q '\"t\": \"footer\"' && echo 'footer written (finished)'
          tail -n 3 imu.log 2>/dev/null"
    ;;
  stop)
    jssh "cd ~/forklift/$REMOTE || exit 1; pid=\$(cat imu.pid 2>/dev/null)
          [ -n \"\$pid\" ] && kill -INT \$pid 2>/dev/null
          for i in 1 2 3 4 5 6 7 8 9 10; do tail -n 1 imu.jsonl | grep -q '\"t\": \"footer\"' && { echo stopped, footer written; exit 0; }; sleep 1; done
          echo 'no footer after 10 s: run status'; exit 1"
    ;;
  fetch)
    jssh "cd ~/forklift/$REMOTE && tail -n 1 imu.jsonl | grep -q '\"t\": \"footer\"'" \
      || { echo "imu.jsonl has no footer yet (still running?): stop or wait first"; exit 1; }
    tdir=$(jssh "cat ~/forklift/$REMOTE/teleop_dir") || exit 1
    mkdir -p "$LOCAL"
    jssh "cat ~/forklift/$REMOTE/imu.jsonl" > "$LOCAL/imu.jsonl" || exit 1
    jssh "cat $tdir/teleop.jsonl" > "$LOCAL/teleop.jsonl" || exit 1
    for f in imu.jsonl; do
      r=$(jssh "sha256sum ~/forklift/$REMOTE/$f" | cut -d' ' -f1); l=$(sha256sum "$LOCAL/$f" | cut -d' ' -f1)
      [ "$r" = "$l" ] || { echo "$f: sha256 differs after the copy"; exit 1; }
    done
    echo "fetched to $LOCAL (console record $tdir; copied while it grows: the fit drops a cut last line)"
    [ -n "$HW_PART" ] && { echo "a part record ($HW_PART): not fitted"; exit 0; }
    shift
    PYTHONPATH=src /home/light/anaconda3/bin/python tools/steer_yaw_fit.py --teleop "$LOCAL/teleop.jsonl" \
      --imu "$LOCAL/imu.jsonl" --out "$LOCAL/fit.json" "$@"
    ;;
  *)
    sed -n '2,16p' "$0"; exit 2 ;;
esac
