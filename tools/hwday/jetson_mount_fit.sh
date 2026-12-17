#!/usr/bin/env bash
# The camera mount fitted from three poses of the bundled pallet (docs/plans/2026-12-17-mount-from-pallet.md), from the
# laptop in one line:
#   HW_DAY=<day> bash tools/hwday/jetson_mount_fit.sh            capture on the truck's Jetson, copy back, judge
#   HW_DAY=<day> bash tools/hwday/jetson_mount_fit.sh fit <DIR>  judge a copied capture folder again (no Jetson)
#   HW_DAY=<day> bash tools/hwday/jetson_mount_fit.sh check <DIR>  after `camera-mount` was run again: the same captures
#                                      through the mount the Jetson's depth.yaml holds now, with no fit
#   HW_DAY=<day> bash tools/hwday/jetson_mount_fit.sh far        optional: one pose 1.75 m away at 640 and 848, is it read
# After `real_calibrate.py camera-mount` (the captures state the mount of the Jetson's depth.yaml) and with the Jetson
# synced (the capture tool, the cell lists and vehicle.yaml's fork_spacing). No sync here: the Jetson's depth.yaml holds that measurement.
# The console is stopped for the captures and started again when it was running, on every exit. At each prompt: place the
# pallet roughly, tape the four numbers off the forks, take the ruler away, type them. Exit: the judgement's (0 within 20 mm,
# 1 over it, 2 not judged). Passwords only from the environment (jetson_lib.sh).
HW_REPO="${HW_REPO:-$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)}"
PY=python3
[[ -x /home/light/anaconda3/bin/python ]] && PY=/home/light/anaconda3/bin/python
judge() {
  (cd "$HW_REPO" && PYTHONPATH=src:. "$PY" tools/mount_from_pallet.py "$1" --json "$1/mount_fit.json")
}
if [[ "${1:-}" == fit ]]; then
  [[ -d "${2:-}" ]] || { echo "usage: jetson_mount_fit.sh fit <capture folder>"; exit 2; }
  judge "$(cd -- "$2" && pwd -P)"; exit $?
fi
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
UNIT=forklift-console
if [[ "${1:-}" == check ]]; then
  [[ -d "${2:-}" ]] || { echo "usage: jetson_mount_fit.sh check <capture folder>"; exit 2; }
  dir="$(cd -- "$2" && pwd -P)"
  jssh "cat ~/forklift/config/real/depth.yaml" > "$dir/depth_stored.yaml"
  (cd "$HW_REPO" && PYTHONPATH=src:. "$PY" tools/mount_from_pallet.py "$dir" --check "$dir/depth_stored.yaml" --json "$dir/mount_check.json")
  exit $?
fi
far=""; [[ "${1:-}" == far ]] && far=far_
name="mount_$far$(date +%Y%m%d_%H%M%S)"
state="$(jssh "systemctl --user is-active $UNIT" 2>/dev/null | tail -1 || true)"
restore() { if [[ "$state" == active ]]; then jssh "systemctl --user start $UNIT" || echo "start the console by hand: systemctl --user start $UNIT"; fi; }
trap restore EXIT
jssh "systemctl --user stop $UNIT" || true
cap='PYTHONPATH=src .venv/bin/python -u tools/capture_d435i_noise.py --distance-method tape --color --mount-from config/real/depth.yaml --fps 15 --frames 30 --warmup-s 60'
cells='--cells config/real/mount_fit_cells.yaml --profile 640x480'
[[ -n "$far" ]] && cells='--cells config/real/mount_far_cells.yaml --profile 640x480 --profile 848x480'
# -t: the prompts and Ctrl+C reach the capture tool
SSHPASS="$JETSON_SSH_PASS" sshpass -e ssh -t "${JOPTS[@]}" "$JHOST" "cd ~/forklift && $cap --out ~/recog_runs/$name $cells" \
  || { echo "the capture stopped: see above (~/recog_runs/$name on the Jetson)"; exit 2; }
mkdir -p "$HW_OUT/$name"
jssh "tar -C ~/recog_runs/$name -cf - ." | tar -xf - -C "$HW_OUT/$name"
echo "captures in $HW_OUT/$name"
set +e
if [[ -n "$far" ]]; then
  (cd "$HW_REPO" && PYTHONPATH=src:. "$PY" tools/mount_from_pallet.py "$HW_OUT/$name" --widths); exit $?
fi
judge "$HW_OUT/$name"; exit $?
