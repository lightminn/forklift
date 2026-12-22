#!/usr/bin/env bash
# Hardware day, on the Jetson: the 12-21 insertion once more, then the pallet recorded from farther and farther (plan
# 2026-12-22-pallet-align-insert 4, items 4 and 5) in one call. THE TRUCK MOVES: somebody holds STOP the whole time.
#   bash tools/hwday/pallet_far_record.sh check   the prerequisites and one look; nothing moves
#   bash tools/hwday/pallet_far_record.sh go      look, near, look, deep, WAIT for the ruler, out, look; then back 0.5, 0.3,
#                                                 0.2 m with 14 s recorded standing after each
# Before it: the pallet square before the forks, the tips 25-30 cm off its face, the forks down; 3.2 m free behind that
# face; the console running with --camera off and recording. After deep it waits until RULER exists, for the truck to go
# back out: write it only once nobody is near the forks, with the two gaps in it (mm: the pallet's left end to the left
# fork's outside edge, the right end to the right one's):  echo "120 98" > ~/hwday_looks/ruler
# It ends at the first refusal, STOP or failure (exit 1) and never clears a STOP. One line a step also goes to
# LOOKS/far_record.log. REPO (this checkout), PY (its .venv's python), LOOKS (~/hwday_looks), RULER_S (1800), FREE_GB (10),
# PORT (8765) may be set.
# Run it with ssh -t. A dropped ssh ends it too: the leg under way ends and gives the truck back, no other follows.
set -uo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO="${REPO:-$(cd -- "$HERE/../.." && pwd -P)}"
PY="${PY:-$REPO/.venv/bin/python}"
LOOKS="${LOOKS:-$HOME/hwday_looks}"
RULER="$LOOKS/ruler"
PORT="${PORT:-8765}"
OUT="$(mktemp -d)" CAM=""
tell() {
  echo "[$(date +%T)] $*" >> "$LOOKS/far_record.log"
  echo "[$(date +%T)] $*"
}
cam_end() {
  [ -n "$CAM" ] || return 0
  kill -INT "$CAM" 2>/dev/null
  wait "$CAM" 2>/dev/null
  CAM=""
  tell "카메라: $(grep '저장' "$OUT/cam" | tail -1)"
}
end() { tell "끝냄: $*"; exit 1; }
trap 'cam_end; rm -rf "$OUT"' EXIT
trap 'exit 130' INT TERM HUP PIPE
cam_on() {  # the camera in the background, until its live picture is new
  rm -f "$LOOKS/live.jpg"
  "$PY" "$HERE/pallet_cam.py" --repo "$REPO" --out "$LOOKS" > "$OUT/cam" 2>&1 &
  CAM=$!
  for _ in $(seq 120); do
    [ -s "$LOOKS/live.jpg" ] && return 0
    kill -0 "$CAM" 2>/dev/null || break
    sleep 0.5
  done
  tail -5 "$OUT/cam"
  end "카메라가 안 켜짐"
}
ask() {  # $1: insert = on only with "들어가도 됩니다"; face = the face read is enough (what follows only backs away)
  local ok=0 line
  "$PY" "$HERE/pallet_cam.py" --ask --out "$LOOKS" > "$OUT/ask" 2>&1 || ok=1
  line="$(grep -m1 '읽은 프레임' "$OUT/ask" || tail -1 "$OUT/ask")"
  cp "$LOOKS/latest.json" "$LOOKS/far_record_$(date +%H%M%S).json" 2>/dev/null
  if [ "$ok" = 0 ]; then tell "보기: 들어가도 됩니다 · $line"; return 0; fi
  cat "$OUT/ask"
  [ "$1" = face ] && grep -q '포크 끝→앞면' "$OUT/ask" && { tell "보기: 앞면은 읽음(넣기는 거절) · $line"; return 0; }
  end "보기가 '들어가도 됩니다' 가 아님 · $line"
}
leg() {  # $1 the name, the rest the command
  local name="$1" rc=0
  shift
  unstopped
  # tee outlives a Ctrl+C or a dropped ssh: the leg's own way out (disarm, release) must not fail on a print
  "$PY" "$@" 2>&1 | (trap '' INT HUP PIPE; exec tee "$OUT/leg") || rc=1
  tell "$name: $([ "$rc" = 0 ] && echo 끝남 || echo 실패) · $(grep -E '간 거리|중단' "$OUT/leg" | tail -1 | sed 's/^ *//') · $(grep '^\[.*기록 ' "$OUT/leg" | tail -1 | sed 's/.*기록 //')"
  [ "$rc" = 0 ] || end "$name 이(가) 안 됨"
  grep -q '정리: disarm ack, lease_release ack' "$OUT/leg" || end "무장 해제나 조종권 반납이 확인되지 않음: 콘솔에서 보세요"
  local kept
  kept="$(grep '^\[.*기록 ' "$OUT/leg" | tail -1 | sed 's/.*기록 //')"
  [ -s "$kept" ] || end "$name 의 기록 파일을 못 찾음"
  gen="$(console "$kept")" || end "$name 뒤 STOP 이나 모드 변경이 있었거나 콘솔에 안 붙음"
}
console() {  # the console's control generation, standing idle: a STOP, or one cleared since, makes it another. $1: the log
  # of the leg just ended, whose hand-back it must follow with nothing between (PAUSED's generation, one more for the lease)
  local path
  "$PY" "$HERE/drive_run.py" back 0.5 --dry-run --repo "$REPO" --port "$PORT" --log-dir "$OUT/log" > "$OUT/dry" 2>&1 || return 1
  path="$(grep '^\[.*기록 ' "$OUT/dry" | tail -1 | sed 's/.*기록 //')"
  "$PY" - "$path" ${1:+"$1"} <<'PYEND'
import json, sys
idle, *leg = [[json.loads(x) for x in open(p, encoding="utf-8")] for p in sys.argv[1:]]
idle = [r for r in idle if r.get("e") == "state"]
gen = idle[-1]["control_gen"]
if any(r["mode"] == "STOPPED" or r["armed"] or r["control_gen"] != gen for r in idle):
    sys.exit(1)
if leg:
    back = [r["msg"]["control_gen"] for r in leg[0] if r.get("e") == "reply" and r["msg"].get("of") == "mode_request" and r["msg"]["t"] == "ack"]
    if not back or gen != back[-1] + 1:
        sys.exit(1)
print(gen)
PYEND
}
unstopped() {  # each leg is a new connection, which would take a cleared STOP for the ordinary start
  [ "$(console)" = "$gen" ] || end "그 사이 STOP 이나 모드 변경이 있었음"
}
record() {
  "$PY" "$HERE/pallet_cam.py" --repo "$REPO" --out "$LOOKS" --max-s 14 > "$OUT/rec" 2>&1 || { tail -5 "$OUT/rec"; end "녹화 실패 ($1)"; }
  local n
  n="$(sed -n 's/^프레임 \([0-9]*\) 저장.*/\1/p' "$OUT/rec" | tail -1)"
  [ "${n:-0}" -ge 150 ] || { tail -5 "$OUT/rec"; end "녹화가 짧음 ($1): ${n:-0} 장"; }
  tell "녹화 $1: $(grep '^프레임' "$OUT/rec" | tail -1)"
}

case "${1:-}" in check | go) ;; *) sed -n '2,14p' "$0"; exit 2 ;; esac
mkdir -p "$LOOKS"
[ -x "$PY" ] || end "파이썬이 없음: $PY"
[ -s "$LOOKS/teach.json" ] || end "$LOOKS/teach.json 이 없음(줄자 보정): ~/hwday_scripts/looks/teach.json 을 복사하세요"
free=$(df --output=avail -BG "$HOME" | tail -1 | tr -dc 0-9)
[ "$free" -ge "${FREE_GB:-10}" ] || end "디스크가 ${free} GB 남음(${FREE_GB:-10} GB 필요)"
mkdir -p "$OUT/log"
gen="$(console)" || { tail -5 "$OUT/dry"; end "콘솔에 안 붙었거나 STOP 이거나 이미 무장됨"; }
cam_on
if [ "$1" = check ]; then ask insert; grep '카메라' "$OUT/ask"; tell "확인 끝(움직이지 않음), 디스크 ${free} GB"; exit 0; fi
no_ruler() {  # nothing written before it is asked for lets the truck go
  [ -e "$RULER" ] || return 0
  mv "$RULER" "$RULER.$(date -r "$RULER" +%m%d_%H%M%S)" && [ ! -e "$RULER" ] || end "전의 $RULER 을 치우지 못함"
}
no_ruler

insert() { leg "$1" "$HERE/insert_run.py" "$1" --repo "$REPO" --port "$PORT" --looks "$LOOKS"; }
ask insert
insert near
ask insert
insert deep
cam_end
no_ruler
tell "자로 재세요. 포크 곁에서 모두 물러난 뒤: echo \"왼쪽 오른쪽\" > $RULER"
gaps=""
for ((i = 0; i < ${RULER_S:-1800}; i++)); do
  gaps="$(cat "$RULER" 2>/dev/null)"
  [[ "$gaps" =~ ^[0-9]+\ +[0-9]+$ ]] && break  # the whole file: one line, two numbers
  gaps=""
  sleep 1
done
[ -n "$gaps" ] || end "자로 잰 두 값(mm)이 안 옴"
tell "자: $gaps mm (왼쪽 오른쪽)"
insert out
cam_on
ask face
cam_end
at=0.5
for m in 0.5 0.3 0.2; do
  at=$(awk "BEGIN{print $at + $m}")
  leg "뒤로 $m m" "$HERE/drive_run.py" back "$m" --repo "$REPO" --port "$PORT"
  record "렌즈 앞 약 $at m"
done
tell "모두 끝남. 가져올 것: $LOOKS, ~/hwday_logs, ~/hwday_scripts/logs, ~/hwday_video 의 마지막 폴더 셋, 콘솔 기록"
