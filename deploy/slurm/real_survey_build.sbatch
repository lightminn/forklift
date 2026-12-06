#!/bin/bash
#SBATCH --job-name=real_survey_build
#SBATCH --partition=compute
#SBATCH --cpus-per-task=2
#SBATCH --mem=4G
#SBATCH --time=00:45:00
# The real survey build (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-8, 2.7) on ws1: one
# `tools/real_survey_build.py all` of a survey folder. It reserves SURVEY_DIR/b<k>/, copies the settings under
# b<k>/inputs/ (their repository paths), and runs deploy/survey/real_survey_build.sh on the copies: the first mapping
# on the taped start, the fit of its marks, the final mapping on the fitted start (its bundle <folder>b<k>/ beside the
# survey folder), the final map's site check, and the L4 start check against a real-mode bridge on that bundle. It
# then runs the erase check on the final bundle (b<k>/erase.json) and writes SURVEY_DIR/site_survey_b<k>.json
# (site_survey/1). Exit (docs/plans/2026-12-05-survey-map-warn-not-refuse.md 2.3): 0 every check passed; 1 no map
# (registrable false) or warnings only (registrable true: register it, the warnings go with it); 2 the survey or its
# inputs refused, changed during the build, or a check not bound to this build (a mask touching the zone,
# b<k>/mask_refusal.json); 3 the environment (or the build's own files changed under it: a pass's rows, nodes, dump or
# graph copies, or the erase check's inputs); 5 warnings only and a supplement drive possible. The last stdout line is
# {ok, reason, report, build, registrable, refusals, warnings, fix, hint}: read registrable, not the exit code.
#   SITE_LAYOUT=<yaml> [VEHICLE=<yaml>] [LIDAR=<yaml>] [VENV_PY=<python>] [GRAPH_DUMP_CACHE=<dir>] \
#     [MASK_EDIT=<survey_mask_edit/1 json>] [NO_AUTO_ERASE=1] sbatch deploy/slurm/real_survey_build.sbatch SURVEY_DIR
# Run from the repository root (a snapshot); docker image forklift/ros2-dev:jazzy. VEHICLE / LIDAR / SITE_LAYOUT:
# relative to the root or absolute; the settings must be files of the repository (they are copied by their path).
# A synthetic survey (TEST ONLY):
#   $VENV_PY tests/fixtures/survey/make_survey.py <dir>/survey_synth  with  LIDAR=tests/fixtures/replay/lidar_test.yaml
#   and SITE_LAYOUT=tests/fixtures/survey/synth_room_layout.yaml
set -u
ROOT=$(pwd)
export VENV_PY=${VENV_PY:-/home/projects/forklift/.venv/bin/python}
export GRAPH_DUMP_CACHE=${GRAPH_DUMP_CACHE:-/home/projects/forklift/cache/slam_graph_dump}  # ws1's shared cache
abs() { case "$1" in /*) printf '%s' "$1" ;; *) printf '%s' "$ROOT/$1" ;; esac; }
if [ -z "${SITE_LAYOUT:-}" ]; then  # the same last line as the build's (plan 2.7-2)
  echo '{"ok": false, "reason": "input_refused: SITE_LAYOUT is required", "report": null, "build": null, "registrable": false, "refusals": [], "warnings": [], "fix": null, "hint": null}'; exit 2
fi
echo "job=${SLURM_JOB_ID:-local} survey=$1 start $(date -Is)" >&2
MASK=()
[ -n "${MASK_EDIT:-}" ] && MASK+=(--manual "$(abs "$MASK_EDIT")")
[ "${NO_AUTO_ERASE:-}" = 1 ] && MASK+=(--no-auto-erase)
"$VENV_PY" "$ROOT/tools/real_survey_build.py" all "$(realpath "$1")" --site-layout "$(abs "$SITE_LAYOUT")" \
  --vehicle "$(abs "${VEHICLE:-config/real/vehicle.yaml}")" --lidar "$(abs "${LIDAR:-config/real/lidar.yaml}")" \
  "${MASK[@]}"
RC=$?
echo "BUILD_EXIT $RC $(date -Is)" >&2  # stdout's last line stays the build's JSON
exit "$RC"
