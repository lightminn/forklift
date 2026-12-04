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
# slam_survey.sbatch -- refuse --raised-inject in EXTRA_ARGS; this wrapper is the one way in: it sources
# riib_scene.sbatch, which takes RIIB_RAISED_INJECT only when this file (the snapshot's, byte for byte) is the one
# sourcing it -- run it with bash, or through tools/isaac_bundle.py. It adds the format-2
# boundary record and VIDEO=off, and riib_scene.sbatch records RAISED_INJECT in riib_defaults.txt; the runner records the
# name in result.json (raised_inject, arguments, raised_end.inject). DRY_RUN=1 passes through: riib_scene.sbatch prints
# RUNNER_ARGS and starts nothing (the bundle preflight, tools/isaac_bundle.py check, runs it so).
#
# Usage: RAISED_INJECT=pick_obstacle|drop_obstacle|far_tilt|near_tilt|loaded_core|loaded_runner|contacts_unreadable \
#   [every riib_scene.sbatch variable: SNAP SCENE_DIR SCENE ... MODE NEAR SEED EXTRA_ARGS] raised_inject.sbatch OUT
set -u
case "${RAISED_INJECT:-}" in
  pick_obstacle|drop_obstacle|far_tilt|near_tilt|loaded_core|loaded_runner|contacts_unreadable) ;;
  *) echo "RAISED_INJECT=pick_obstacle|drop_obstacle|far_tilt|near_tilt|loaded_core|loaded_runner|contacts_unreadable" \
       "(test only)"; exit 2 ;;
esac
: "${SNAP:?the code checkout to run}"
[ "${VIDEO:-off}" = off ] || { echo "VIDEO=off: an injection run records its boundary, not videos"; exit 2; }
export RIIB_RAISED_INJECT=$RAISED_INJECT VIDEO=off
export EXTRA_ARGS="${EXTRA_ARGS:-} --record-boundary --record-boundary-format 2"
# sourced, not run: the launcher reads this file as the one sourcing it (BASH_SOURCE), and every exit of its is this job's
source "$SNAP/deploy/riibotics/riib_scene.sbatch" "$@"
