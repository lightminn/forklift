#!/usr/bin/env bash
# Build the eight non-bench WeAct H743 images at two commits and compare their code (lift L2a-1 completion condition,
# docs/plans/2026-12-08-lift-l2a-multiturn-control.md 5; the non-bench image table a board-file PR carries).
#
#   firmware/tools/compare_images.sh <base-ref> <head-ref> <outdir> [<arm-gnu-toolchain-dir>]
#
# Each side is built in a detached worktree of this repository (the open builds' record checks need git) with the
# vehicle.yaml of that commit. Per image it writes <side>-<kind>.size (size -A), .dis (objdump -d), .bin (objcopy -O
# binary), .benchsyms, and prints one table row: whether objdump -d is identical, whether the loaded bytes are identical
# once the build commit the image carries (the vehicle header's git sha, in its banner strings) is written as the same
# text on both sides, and the allocated sections' sizes (text, data, bss, ...; the debug sections carry line numbers
# and are not compared). Exit 0 when every image's normalised bytes and allocated sizes match, 1 otherwise; objdump -d
# differs between two commits by the commit text alone. The worktrees and build directories are removed on exit.
set -euo pipefail
BASE=$1
HEAD=$2
OUT=$(realpath -m "$3") # absolute: the worktrees are added with git -C the repository
TC=${4:-$HOME/opt/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi}
PY=${FW_PYTHON:-python3}
REPO=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
SHA_BASE=$(git -C "$REPO" rev-parse "$BASE^{commit}")
SHA_HEAD=$(git -C "$REPO" rev-parse "$HEAD^{commit}")
mkdir -p "$OUT"
WORK=$(mktemp -d "$OUT/work.XXXX")
cleanup() {
  for w in base head; do
    if [ -d "$WORK/$w" ]; then git -C "$REPO" worktree remove --force "$WORK/$w" || true; fi
  done
  rm -rf "$WORK"
}
trap cleanup EXIT
IPR=docs/validation/2026-11-16-ipropi-protection-record.md
WVR=docs/validation/2026-11-18-estop-waiver-record.md
kinds=(normal normal_open commission_locked fw_open fw_single hil uart7 stall)
args_for() {
  case $1 in
    normal) echo "" ;;
    normal_open) echo "-DFW_MOTOR_OUTPUT=1 -DFW_BUILD=normal -DFW_IPROPI_PROTECTION_RECORD=$IPR -DFW_ESTOP_WAIVER_RECORD=$WVR" ;;
    commission_locked) echo "-DFW_BUILD=commission" ;;
    fw_open) echo "-DFW_MOTOR_OUTPUT=1 -DFW_BUILD=commission -DFW_IPROPI_PROTECTION_RECORD=$IPR" ;;
    fw_single) echo "-DFW_MOTOR_OUTPUT=1 -DFW_BUILD=commission -DFW_SINGLE_AXIS=1 -DFW_IPROPI_PROTECTION_RECORD=$IPR" ;;
    hil) echo "-DFW_BUILD=hil" ;;
    uart7) echo "-DFW_LINK=uart7" ;;
    stall) echo "-DFW_TEST_IWDG_STALL=5" ;;
  esac
}
same_bytes() { # base and head .bin equal once every prefix (>= 7 hex) of the base commit reads as the head commit's
  "$PY" - "$1" "$2" "$SHA_BASE" "$SHA_HEAD" <<'PY'
import sys
a, b = (open(p, "rb").read() for p in sys.argv[1:3])
base, head = (x.encode() for x in sys.argv[3:5])
for n in range(len(base), 6, -1):  # longest first, so a full sha is not split into a shorter prefix
    a = a.replace(base[:n], head[:n])
sys.exit(0 if a == b else 1)
PY
}
alloc() { # the allocated sections of size -A: name and size
  awk 'NR > 2 && $3 != 0 && $1 ~ /^\./ { print $1, $2 }' "$1"
}
for side in base head; do
  ref=$BASE
  [ "$side" = head ] && ref=$HEAD
  git -C "$REPO" worktree add -q --detach "$WORK/$side" "$ref"
  for k in "${kinds[@]}"; do
    b="$WORK/build-$side-$k"
    # shellcheck disable=SC2046
    cmake -S "$WORK/$side/firmware" -B "$b" -DFW_BOARD=weact_h743 -DARM_GNU_TOOLCHAIN_DIR="$TC" \
      -DCMAKE_TOOLCHAIN_FILE="$WORK/$side/firmware/boards/weact_h743/arm-gnu-13.3.cmake" \
      -DFW_PYTHON="$PY" $(args_for "$k") >"$OUT/$side-$k.cfg.log" 2>&1
    cmake --build "$b" -j4 >"$OUT/$side-$k.build.log" 2>&1
    elf=$(find "$b/boards/weact_h743" -maxdepth 1 -name '*.elf' | head -1)
    "$TC/bin/arm-none-eabi-size" -A "$elf" >"$OUT/$side-$k.size"
    "$TC/bin/arm-none-eabi-objdump" -d "$elf" | tail -n +3 >"$OUT/$side-$k.dis"
    "$TC/bin/arm-none-eabi-objcopy" -O binary "$elf" "$OUT/$side-$k.bin"
    "$TC/bin/arm-none-eabi-nm" "$elf" | grep -ci bench >"$OUT/$side-$k.benchsyms" || true
  done
done
rc=0
printf '| image | bytes (commit text normalised) | objdump -d | allocated sections | bench symbols (base/head) | text (base -> head) |\n|---|---|---|---|---|---|\n'
for k in "${kinds[@]}"; do
  byt=same
  same_bytes "$OUT/base-$k.bin" "$OUT/head-$k.bin" || byt=differs
  dis=same
  cmp -s "$OUT/base-$k.dis" "$OUT/head-$k.dis" || dis="differs"
  sec=same
  [ "$(alloc "$OUT/base-$k.size")" = "$(alloc "$OUT/head-$k.size")" ] || sec=differs
  [ "$byt" = same ] && [ "$sec" = same ] || rc=1
  tb=$(awk '$1 == ".text" { print $2 }' "$OUT/base-$k.size")
  th=$(awk '$1 == ".text" { print $2 }' "$OUT/head-$k.size")
  printf '| %s | %s | %s | %s | %s/%s | %s -> %s |\n' "$k" "$byt" "$dis" "$sec" "$(cat "$OUT/base-$k.benchsyms")" \
    "$(cat "$OUT/head-$k.benchsyms")" "$tb" "$th"
done
exit $rc
