#!/usr/bin/env bash
# Check what the console hub needs to flash the board (docs/plans/2026-12-10-console-hub.md 7.5), as the service
# account on the Jetson, from the repository root. With the board in ROM DFU (BOOT0 held at power-on) it also checks
# the device node's access and that dfu-util sees exactly one device, printing dfu-util's path next to the sysfs name
# (the hub computes -p from sysfs: they must be the same form). Exit 0 only when every check passed; with --dfu, no
# board in ROM DFU is a failure too (order-sheet row 2b runs it so, the board held in DFU).
#   bash deploy/udev/check_dfu_rule.sh [--dfu]
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
rc=0
need_dfu=0
[ "${1:-}" = --dfu ] && need_dfu=1
fail() { echo "FAIL  $*"; rc=1; }
ok() { echo "ok    $*"; }
if [ ! -e /etc/udev/rules.d/99-forklift-dfu.rules ]; then
  fail "rule not installed (sudo bash deploy/udev/install_dfu_rule.sh)"
elif ! diff -q <(grep -v '^#' "$here/99-forklift-dfu.rules" | sed '/^\s*$/d') \
               <(grep -v '^#' /etc/udev/rules.d/99-forklift-dfu.rules | sed '/^\s*$/d') >/dev/null; then
  fail "the installed rule differs from the repository's"
else
  ok "rule installed"
fi
pid=$(systemctl --user show -p MainPID --value forklift-console 2>/dev/null || echo 0)
if [ -n "$pid" ] && [ "$pid" != 0 ] && [ -r "/proc/$pid/status" ]; then
  gids=$(sed -n 's/^Groups:\s*//p' "/proc/$pid/status")
  dialout=$(getent group dialout | cut -d: -f3)
  if [[ " $gids " == *" $dialout "* ]]; then ok "forklift-console (pid $pid) is in dialout"; else fail "forklift-console (pid $pid) is not in dialout (groups: $gids)"; fi
else
  if id -nG | tr ' ' '\n' | grep -qx dialout; then ok "this account is in dialout (forklift-console not running)"; else fail "this account is not in dialout"; fi
fi
if command -v dfu-util >/dev/null; then ok "$(dfu-util -V 2>&1 | head -1)"; else fail "dfu-util not installed"; fi
n=0
for d in /sys/bus/usb/devices/*; do
  [ "$(cat "$d/idVendor" 2>/dev/null)" = 0483 ] && [ "$(cat "$d/idProduct" 2>/dev/null)" = df11 ] || continue
  n=$((n + 1))
  node=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$d/busnum")" "$(cat "$d/devnum")")
  echo "      ROM DFU at sysfs $(basename "$d") ($(readlink -f "$d")), node $node: $(stat -c '%a %G' "$node")"
  [ -r "$node" ] && [ -w "$node" ] && ok "the node is readable and writable" || fail "no read/write access to $node"
done
if [ "$n" -eq 0 ] && [ "$need_dfu" -eq 1 ]; then
  fail "no board in ROM DFU (hold BOOT0 at power-on, then run this again)"
elif [ "$n" -eq 0 ]; then
  echo "      no board in ROM DFU now: hold BOOT0 at power-on and run this again with --dfu for the device checks"
elif [ "$n" -ne 1 ]; then
  fail "$n ROM DFU devices (the hub needs exactly one)"
elif command -v dfu-util >/dev/null; then
  list=$(dfu-util -l -d 0483:df11,0483:df11 2>&1)
  echo "$list" | grep -i 'found dfu' | head -3
  echo "$list" | grep -qi 'found dfu' && ok "dfu-util lists the device (compare its path= with the sysfs name above)" || fail "dfu-util lists no device"
fi
exit $rc
