#!/usr/bin/env bash
# 2026-12-08 (hardware-day mock review 11): the Jetson's morning status before section 0 of the survey field sheet
# (docs/plans/2026-12-03-real-survey-field-sheet.md). Read only: nothing is started, stopped or synced.
#   HW_DAY=<day> bash tools/hwday/jetson_morning.sh
# Prints the clock, the three user services, the board device and its USB product string, then `morning ok` or
# `morning: <problems>`; exit 0 / 1, and 2 when ssh does not answer (run jetson_find.sh first). The board passes only
# as a normal OPEN image that is not a diagnostic or bench one (build_policy: the real executor refuses commissioning,
# HIL and locked boards); forklift-scan must be loaded and active (0-A reads its socket before 0-0 restarts it).
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
if ! jssh true 2>/dev/null; then
  echo "ssh to $JHOST does not answer: HW_DAY=${HW_DAY:-<day>} bash tools/hwday/jetson_find.sh (mDNS fails on some" \
       "LANs; it writes the address it found to $HW_OUT/host.txt), then run this again" >&2
  exit 2
fi
rc=0
jssh 'bash -s' <<'REMOTE' 2>&1 | tee "$HW_OUT/morning.txt" || rc=$?
bad=()
year=$(date -u +%Y)
echo "clock: $(date -u +%FT%TZ) ntp_synchronized=$(timedatectl show -p NTPSynchronized --value 2>/dev/null || echo unknown)"
[ "$year" -ge 2026 ] || bad+=("clock_${year}:timedatectl")
for u in forklift-scan forklift-console forklift-teleop-console forklift-bench-console; do
  load=$(systemctl --user show -p LoadState --value "$u" 2>/dev/null || echo unknown)
  act=$(systemctl --user is-active "$u" 2>/dev/null || true)
  echo "unit $u: $load $act"
  if [ "$u" = forklift-scan ] && [ "$load" != loaded ]; then bad+=("scan_service_not_installed")
  elif [ "$u" = forklift-scan ] && [ "$act" != active ]; then bad+=("scan_service_${act:-unknown}"); fi
  if [ "$u" = forklift-bench-console ] && [ "$act" = active ]; then bad+=("bench_console_holds_the_board"); fi
  if [ "$u" = forklift-console ] && [ "$act" = active ]; then
    # the hub's backend now (plan 2026-12-10-console-hub): a bench one holds the board as the bench unit did
    port=$(set -a; . "${XDG_CONFIG_HOME:-$HOME/.config}/forklift-console/env" >/dev/null 2>&1; echo "${CONSOLE_PORT:-8765}")
    hub_mode=$(~/forklift/.venv/bin/python -c 'import json, sys, urllib.request
s = json.load(urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/hub/status", timeout=3))
print((s.get("child") or {}).get("mode") or "none")' "$port" 2>/dev/null || echo unread)
    echo "console hub: backend $hub_mode"
    if [ "$hub_mode" = bench ]; then bad+=("bench_mode_holds_the_board"); fi
  fi
done
if [ -e /dev/forklift-mcu ]; then
  kind=$(cd ~/forklift && PYTHONPATH=src .venv/bin/python - <<'PY' 2>&1
import os
import sys
sys.path.insert(0, "tools")
from real_mcu_link import usb_product_for_rdev
from forklift_core.mcu_link.build_policy import estop_waived
from forklift_core.plant.bench_limits import any_bench_image
from forklift_core.plant.judgement import diagnostic_image
p = usb_product_for_rdev(os.stat("/dev/forklift-mcu").st_rdev)
t = (p or "").split()
if not p:
    kind = "unknown"
elif any_bench_image(p):
    kind = "bench"
elif diagnostic_image(p):
    kind = "diagnostic"
elif t[:3] == ["forklift-mcu", "normal", "OPEN"]:
    kind = "main"
else:
    kind = "_".join(t[1:3]).lower() or "unknown"   # normal_locked, commission_open, hil ...
print(kind + "\t" + str(p) + (" (e-stop waiver image)" if estop_waived(p) else ""))
PY
)
  echo "board: /dev/forklift-mcu, product ${kind#*	} (${kind%%	*} image)"
  case "${kind%%	*}" in
    main) ;;
    *) bad+=("board_${kind%%	*}_image");;
  esac
else
  echo "board: /dev/forklift-mcu missing"
  bad+=("no_board_device")
fi
if [ ${#bad[@]} -eq 0 ]; then echo "morning ok"; else echo "morning: ${bad[*]}"; exit 1; fi
REMOTE
exit "$rc"
