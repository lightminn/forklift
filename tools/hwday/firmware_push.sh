#!/usr/bin/env bash
# Put a board image on the Jetson for the console hub's flash control (docs/plans/2026-12-10-console-hub.md 7.2, 7.9):
# tools/firmware_image.py makes fw.bin + image.json from the ELF (refusing what the hub would not flash), then both go
# to ~/hwday/firmware/.upload-<pid> and replace ~/hwday/firmware/<label> (the old folder moved aside first; folders
# starting with '.' are never listed; mv -T fails rather than moving into a label another push made meanwhile).
# Needs ARM_GNU_TOOLCHAIN_DIR (the board build's) or the Arm tools on PATH.
#   bash tools/hwday/firmware_push.sh <build dir>/boards/weact_h743/fw.elf <label>      e.g. label normal, bench
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
[[ $# -eq 2 ]] || { echo "usage: $0 <fw.elf> <label>" >&2; exit 2; }
PY="${FORKLIFT_PY:-python3}"
[[ -x "$HW_REPO/.venv/bin/python" ]] && PY="$HW_REPO/.venv/bin/python"
[[ -n "${FORKLIFT_PY:-}" ]] && PY="$FORKLIFT_PY"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$PY" "$HW_REPO/tools/firmware_image.py" "$1" "$tmp/img" --label "$2" || exit 2  # the label is checked there
label="$2"
tar -C "$tmp/img" -cf - fw.bin image.json | jssh "set -e
d=\$HOME/hwday/firmware; mkdir -p \"\$d\"
u=\"\$d/.upload-\$\$\"; mkdir \"\$u\"; tar -C \"\$u\" -xf -
(cd \"\$u\" && sha256sum fw.bin)
if [ -e \"\$d/$label\" ]; then mv -T \"\$d/$label\" \"\$d/.old-\$\$\"; fi
mv -T \"\$u\" \"\$d/$label\"; rm -rf \"\$d/.old-\$\$\"
echo \"pushed \$d/$label\""
