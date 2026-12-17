#!/usr/bin/env bash
# One mock day's map and registration as the input of mock_timing.sh (docs/plans/2026-12-17-jetson-loop-timing.md), run
# where the day is:  bash tools/hwday/mock_timing_pack.sh DAY/j DAY_REPO KIND > day.tar
# DAY_REPO: the throw-away copy that day ran from (its config/real made the map). The survey's own records and the Python
# caches are left out: the operating run reads neither.
set -eu
j=$(realpath -e "$1"); repo=$(realpath -e "$2"); t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
mkdir -p "$t/j/home"; printf '%s\n' "$j" > "$t/was"; printf '%s\n' "$3" > "$t/kind"
cp -r "$repo/config/real" "$t/config_real"
(cd "$j/home" && tar --exclude='l4_pycache' --exclude='l4_pre_pycache' --exclude='survey.jsonl' -cf - maps) | tar -xf - -C "$t/j/home"
tar -C "$t" -czf - was kind config_real j
