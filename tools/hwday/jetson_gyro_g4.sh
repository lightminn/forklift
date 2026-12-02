#!/usr/bin/env bash
# Gyro plan v5 G4 (docs/plans/2026-12-02-gyro-g4-measurement.md): the D435i's standing record on the truck, run on the
# Jetson; the table turns and the fits run on the laptop (commands in that page).
#   bash tools/hwday/jetson_gyro_g4.sh prep             sync the code, check pyrealsense2 (camera unplugged, cooling)
#   bash tools/hwday/jetson_gyro_g4.sh check            device info (IMU part, firmware) and a 5 s IMU + depth record
#   bash tools/hwday/jetson_gyro_g4.sh static [SECONDS]  start the standing record (default 3630 s; at least 1830),
#                                                        detached on the Jetson, depth streaming beside it
#   bash tools/hwday/jetson_gyro_g4.sh status           running or not (its pid), rows and temperature rows so far
#   bash tools/hwday/jetson_gyro_g4.sh remount          60 s still record after the camera is back (gravity check)
#   bash tools/hwday/jetson_gyro_g4.sh fetch            copy the finished records to data/jetson_check/<day>/gyro_g4/
# HW_DAY (YYYY-MM-DD, default today) names the folders: ~/forklift/data/gyro_g4/<day>/ on the Jetson and
# data/jetson_check/<day>/ here. Passwords only from the environment (jetson_lib.sh).
export HW_DAY="${HW_DAY:-$(date +%F)}"
[[ "$HW_DAY" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}$ ]] || { echo "HW_DAY must be YYYY-MM-DD, got '$HW_DAY'"; exit 2; }
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
REMOTE="data/gyro_g4/$HW_DAY"
case "${1:-}" in
  prep)
    jsync
    jssh 'cd ~/forklift && .venv/bin/python -c "import pyrealsense2; print(\"pyrealsense2\", pyrealsense2.__version__)"' \
      || { echo "pyrealsense2 missing in the Jetson venv: use the laptop fallback (installing it is the user's call)"; exit 3; }
    ;;
  remount)
    jssh "cd ~/forklift && mkdir -p $REMOTE && test ! -e $REMOTE/remount.jsonl && PYTHONPATH=src .venv/bin/python tools/imu_record.py --out $REMOTE/remount.jsonl --seconds 60" \
      || { echo "the remount record failed (or remount.jsonl exists)"; exit 1; }
    ;;
  check)
    jsync
    jssh 'cd ~/forklift && .venv/bin/python -c "import pyrealsense2"' \
      || { echo "pyrealsense2 missing in the Jetson venv: stop here (installing it is the user's call)"; exit 3; }
    jssh "cd ~/forklift && mkdir -p $REMOTE && rm -f $REMOTE/check.jsonl && PYTHONPATH=src .venv/bin/python tools/imu_record.py --out $REMOTE/check.jsonl --seconds 5 --depth config/real/depth.yaml" \
      || { echo "the 5 s record (IMU + depth) failed: see the lines above"; exit 1; }
    # the header line: device, serial, firmware, USB, SDK and (where reported) the IMU part
    jssh "head -1 ~/forklift/$REMOTE/check.jsonl" | tee "$HW_OUT/gyro_g4_check_header.json"
    ;;
  static)
    secs="${2:-3630}"
    [[ "$secs" =~ ^[0-9]+$ ]] || { echo "SECONDS must be a whole number >= 1830"; exit 2; }
    secs=$((10#$secs))
    (( secs >= 1830 )) || { echo "SECONDS must be a whole number >= 1830"; exit 2; }
    # no jsync here: prep synced the code while the camera cooled, and the cold start waits on nothing
    jssh "cd ~/forklift && test ! -e $REMOTE/static.jsonl" || { echo "$REMOTE/static.jsonl exists on the Jetson: not overwritten"; exit 2; }
    # setsid + nohup: the record keeps going if the Wi-Fi ssh drops; stdin from /dev/null. Only the recorder goes to the
    # background; the pid is kept and the start is confirmed 8 s later (alive, the file growing).
    jssh "cd ~/forklift || exit 1; mkdir -p $REMOTE || exit 1
          PYTHONPATH=src setsid nohup .venv/bin/python tools/imu_record.py --out $REMOTE/static.jsonl --seconds $secs --depth config/real/depth.yaml > $REMOTE/static.log 2>&1 < /dev/null &
          pid=\$!; echo \$pid > $REMOTE/static.pid; sleep 8
          if kill -0 \$pid 2>/dev/null && test -s $REMOTE/static.jsonl; then echo started pid \$pid; else echo 'FAILED to start:'; cat $REMOTE/static.log; exit 1; fi" \
      || exit 1
    echo "standing record: $secs s from $(date +%T). Do not touch the truck or the camera until it ends ($(date -d "+$secs sec" +%T))."
    ;;
  status)
    jssh "cd ~/forklift/$REMOTE || exit 1
          pid=\$(cat static.pid 2>/dev/null)
          if [ -n \"\$pid\" ] && kill -0 \$pid 2>/dev/null; then echo RUNNING pid \$pid; else echo 'not running'; fi
          echo rows: \$(wc -l < static.jsonl 2>/dev/null)
          echo temperature rows: \$(grep -c '\"t\": \"temp\"' static.jsonl 2>/dev/null)
          tail -n 1 static.jsonl 2>/dev/null | grep -q '\"t\": \"footer\"' && echo 'footer written (finished)'
          tail -n 3 static.log 2>/dev/null"
    ;;
  fetch)
    mkdir -p "$HW_OUT/gyro_g4"
    for f in check.jsonl static.jsonl static.log remount.jsonl; do
      jssh "test -e ~/forklift/$REMOTE/$f" || continue
      [[ -e "$HW_OUT/gyro_g4/$f" ]] && { echo "$HW_OUT/gyro_g4/$f exists: not overwritten"; continue; }
      if [[ "$f" == static.* ]]; then  # never a record still being written: a copy taken then is cut mid-line
        jssh "cd ~/forklift/$REMOTE && ! { pid=\$(cat static.pid 2>/dev/null); [ -n \"\$pid\" ] && kill -0 \$pid 2>/dev/null; }" \
          || { echo "the standing record is still running: fetch after it ends"; exit 2; }
      fi
      if [[ "$f" == *.jsonl ]]; then
        jssh "tail -n 1 ~/forklift/$REMOTE/$f | grep -q '\"t\": \"footer\"'" \
          || echo "WARNING: $f has no footer as its last line (the recorder died?) -- copied, the fit will refuse it"
      fi
      want=$(jssh "sha256sum < ~/forklift/$REMOTE/$f" | cut -d' ' -f1)
      jssh "cat ~/forklift/$REMOTE/$f" > "$HW_OUT/gyro_g4/$f.part"
      got=$(sha256sum < "$HW_OUT/gyro_g4/$f.part" | cut -d' ' -f1)
      if [[ -n "$want" && "$want" == "$got" ]]; then
        mv "$HW_OUT/gyro_g4/$f.part" "$HW_OUT/gyro_g4/$f"
        echo "$f: $(wc -c < "$HW_OUT/gyro_g4/$f") bytes, sha256 matches"
      else
        echo "$f: sha256 differs ($want vs $got): the partial copy stays as $f.part, run fetch again"; exit 1
      fi
    done
    ;;
  *) sed -n '2,12p' "${BASH_SOURCE[0]}"; exit 2;;
esac
