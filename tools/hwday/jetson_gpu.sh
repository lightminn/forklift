#!/usr/bin/env bash
# (c) GPU wheels on the Jetson, from the laptop (plan docs/plans/2026-12-07-read-frame-speed.md 12): the repo's tracked
# files to ~/forklift (jsync), then one step of tools/hwday/gpu_setup.sh there. No sudo.
#   JETSON_USER=zetin JETSON_HOST=zetin@forklift-jetson.local bash tools/hwday/jetson_gpu.sh check|install|smoke|rollback
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
step="${1:-}"
case "$step" in
  check|install|smoke|rollback) ;;
  *) echo "usage: $0 check|install|smoke|rollback" >&2; exit 2 ;;
esac
jsync
jssh "cd ~/forklift && bash tools/hwday/gpu_setup.sh $step"
