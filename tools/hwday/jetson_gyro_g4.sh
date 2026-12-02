#!/usr/bin/env bash
# Gyro plan v5 G4 (docs/plans/2026-12-02-gyro-g4-measurement.md): the D435i's standing record on the truck, run on the
# Jetson; the table turns and the fits run on the laptop (commands in that page).
#   bash tools/hwday/jetson_gyro_g4.sh check            device info (IMU part, firmware) and a 5 s IMU-only record
#   bash tools/hwday/jetson_gyro_g4.sh static [SECONDS]  start the standing record (default 3630 s; at least 1830),
#                                                        detached on the Jetson, depth streaming beside it
#   bash tools/hwday/jetson_gyro_g4.sh status           the record's progress (rows so far, the log's tail)
#   bash tools/hwday/jetson_gyro_g4.sh fetch            copy the records to data/jetson_check/<day>/gyro_g4/
# HW_DAY (default today) names the folders: ~/forklift/data/gyro_g4/<day>/ on the Jetson and data/jetson_check/<day>/
# here. Passwords only from the environment (jetson_lib.sh).
export HW_DAY="${HW_DAY:-$(date +%F)}"
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
REMOTE="data/gyro_g4/$HW_DAY"
case "${1:-}" in
  check)
    jsync
    jssh 'cd ~/forklift && .venv/bin/python -c "import pyrealsense2"' \
      || { echo "pyrealsense2 missing in the Jetson venv: stop here (installing it is the user's call)"; exit 3; }
    jssh "cd ~/forklift && mkdir -p $REMOTE && rm -f $REMOTE/check.jsonl && PYTHONPATH=src .venv/bin/python tools/imu_record.py --out $REMOTE/check.jsonl --seconds 5" 2>&1 | tail -3
    # the header line: device, serial, firmware, USB, SDK and (where reported) the IMU part
    jssh "head -1 ~/forklift/$REMOTE/check.jsonl" | tee "$HW_OUT/gyro_g4_check_header.json"
    ;;
  static)
    secs="${2:-3630}"
    [[ "$secs" =~ ^[0-9]+$ ]] && (( secs >= 1830 )) || { echo "SECONDS must be a whole number >= 1830"; exit 2; }
    jsync
    jssh "cd ~/forklift && test ! -e $REMOTE/static.jsonl" || { echo "$REMOTE/static.jsonl exists on the Jetson: not overwritten"; exit 2; }
    # nohup + setsid: the record keeps going if the Wi-Fi ssh drops; stdin from /dev/null
    jssh "cd ~/forklift && mkdir -p $REMOTE && PYTHONPATH=src setsid nohup .venv/bin/python tools/imu_record.py --out $REMOTE/static.jsonl --seconds $secs --depth config/real/depth.yaml > $REMOTE/static.log 2>&1 < /dev/null & echo started pid \$!"
    echo "standing record: $secs s from $(date +%T). Do not touch the truck or the camera until it ends ($(date -d "+$secs sec" +%T))."
    ;;
  status)
    jssh "cd ~/forklift/$REMOTE && ls -l static.jsonl 2>/dev/null; echo rows: \$(wc -l < static.jsonl 2>/dev/null); grep -c '\"t\": \"temp\"' static.jsonl 2>/dev/null | sed 's/^/temperature rows: /'; tail -3 static.log 2>/dev/null; pgrep -f 'imu_record.py --out $REMOTE/static.jsonl' >/dev/null && echo RUNNING || echo 'not running'"
    ;;
  fetch)
    mkdir -p "$HW_OUT/gyro_g4"
    for f in check.jsonl static.jsonl static.log; do
      jssh "test -e ~/forklift/$REMOTE/$f" || continue
      [[ -e "$HW_OUT/gyro_g4/$f" ]] && { echo "$HW_OUT/gyro_g4/$f exists: not overwritten"; continue; }
      jssh "cat ~/forklift/$REMOTE/$f" > "$HW_OUT/gyro_g4/$f"
      echo "$f: $(wc -c < "$HW_OUT/gyro_g4/$f") bytes"
    done
    ;;
  *) sed -n '2,10p' "${BASH_SOURCE[0]}"; exit 2;;
esac
