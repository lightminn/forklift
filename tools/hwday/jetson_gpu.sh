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
# jetson_lib.sh prefers a cached data/jetson_check/<day>/host.txt over $JETSON_HOST; here an explicit JETSON_HOST
# wins, and whichever address it is, the machine's hostname is checked before anything is written to it (Codex GPU
# rounds 2-3 P2)
if [[ -n "${JETSON_HOST:-}" ]]; then JHOST="$JETSON_HOST"; fi
want="${JETSON_HOSTNAME:-forklift-jetson}"
got="$(jssh hostname)"
[[ "$got" == "$want" ]] || { echo "$JHOST is '$got', not '$want' (set JETSON_HOSTNAME to override)" >&2; exit 2; }
echo "target: $JHOST ($got)"
jsync
jssh "cd ~/forklift && bash tools/hwday/gpu_setup.sh $step"
