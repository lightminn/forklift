#!/usr/bin/env bash
# Install the ROM DFU rule (99-forklift-dfu.rules) so the console hub can flash the board without root
# (docs/plans/2026-12-10-console-hub.md 7.5). Run as root on the Jetson, from the repository root:
#   sudo bash deploy/udev/install_dfu_rule.sh
# Then check with deploy/udev/check_dfu_rule.sh (as the service account, with the board in DFU for the full check).
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo "run as root: sudo bash $0" >&2; exit 2; }
here=$(cd "$(dirname "$0")" && pwd)
install -m 644 "$here/99-forklift-dfu.rules" /etc/udev/rules.d/99-forklift-dfu.rules
udevadm control --reload
udevadm trigger --subsystem-match=usb --attr-match=idVendor=0483
echo "installed /etc/udev/rules.d/99-forklift-dfu.rules"
