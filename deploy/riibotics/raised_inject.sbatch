#!/bin/bash
#SBATCH --job-name=raised_inject
#SBATCH --partition=compute
#SBATCH --gres=shard:2
#SBATCH --cpus-per-task=4
#SBATCH --mem=8G
#SBATCH --time=01:30:00
# Test only (A2b-2, docs/plans/2026-12-04-lift-height-a2b-perception.md; lead approval 2026-12-04): one Riibotics scene
# run of a raised job with a forced failure (run_transport.py --raised-inject), so its boundary record shows the
# runner's real failure path and replays it. The operating launchers -- riib_scene.sbatch, isaac_live.sbatch,
# slam_survey.sbatch -- refuse --raised-inject in EXTRA_ARGS; this wrapper is the one way in. It adds the format-2
# boundary record and VIDEO=off, and riib_scene.sbatch records RAISED_INJECT in riib_defaults.txt; the runner records the
# name in result.json (raised_inject, arguments, raised_end.inject).
#
# Usage: RAISED_INJECT=pick_obstacle|drop_obstacle|far_tilt|near_tilt|loaded_core|loaded_runner \
#   [every riib_scene.sbatch variable: SNAP SCENE_DIR SCENE ... MODE NEAR SEED EXTRA_ARGS] raised_inject.sbatch OUT
set -u
case "${RAISED_INJECT:-}" in
  pick_obstacle|drop_obstacle|far_tilt|near_tilt|loaded_core|loaded_runner) ;;
  *) echo "RAISED_INJECT=pick_obstacle|drop_obstacle|far_tilt|near_tilt|loaded_core|loaded_runner (test only)"; exit 2 ;;
esac
: "${SNAP:?the code checkout to run}"
[ "${VIDEO:-off}" = off ] || { echo "VIDEO=off: an injection run records its boundary, not videos"; exit 2; }
export RIIB_RAISED_INJECT=$RAISED_INJECT RIIB_RAISED_INJECT_FROM=raised_inject.sbatch VIDEO=off
export EXTRA_ARGS="${EXTRA_ARGS:-} --record-boundary --record-boundary-format 2"
exec bash "$SNAP/deploy/riibotics/riib_scene.sbatch" "$@"
