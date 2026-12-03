#!/bin/bash
#SBATCH --job-name=real_survey_build
#SBATCH --partition=compute
#SBATCH --cpus-per-task=2
#SBATCH --mem=4G
#SBATCH --time=00:35:00
# The real survey build without a mask (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-7, PR-C2b/C2c) on the
# real SLAM stack, mapped twice: slam_toolbox (slam_toolbox_real_survey.yaml) + forklift_ros.isaac_slam_bridge
# (keyframe_gate every, persistent, the settings' laser) in one container; tools/real_survey_build.py drive sends
# the survey's chosen scans over the bridge's socket; slam_toolbox writes its pose graph when the drive closes the
# socket; a fresh container reads it back (tools/slam_bundle_container.sh, its slam_graph_dump kept in
# GRAPH_DUMP_CACHE by source and image, so it is not compiled on every build); tools/real_survey_build.py bundle
# writes the pass's bundle and build_report.json. OUT/first: the odometry on the taped start; OUT/fit.json: the
# marks' fit (its transform the start's placement); OUT/final: the odometry on the fitted start -- OUT/final/bundle
# is the candidate; OUT/site_check.json: its marks and start against the tape. A record that did not close cleanly,
# or was made under other settings, is refused (real_survey_build.py check) before any container starts.
#   [VEHICLE=<yaml>] [LIDAR=<yaml>] [VENV_PY=<python>] [GRAPH_DUMP_CACHE=<dir>] \
#     sbatch deploy/slurm/real_survey_build.sbatch OUT SURVEY_DIR
# Run from the repository root (a snapshot); docker image forklift/ros2-dev:jazzy. VEHICLE / LIDAR: relative to the
# root or absolute. A synthetic survey (TEST ONLY):
#   $VENV_PY tests/fixtures/survey/make_survey.py OUT/../survey_synth  with  LIDAR=tests/fixtures/replay/lidar_test.yaml
set -u
OUT=$(realpath -m "$1"); SURVEY=$(realpath "$2")
ROOT=$(pwd)
VENV_PY=${VENV_PY:-/home/projects/forklift/.venv/bin/python}
IMAGE=forklift/ros2-dev:jazzy
abs() { case "$1" in /*) printf '%s' "$1" ;; *) printf '%s' "$ROOT/$1" ;; esac; }
VEHICLE=$(abs "${VEHICLE:-config/real/vehicle.yaml}")
LIDAR=$(abs "${LIDAR:-config/real/lidar.yaml}")
PARAMS=ros2/src/forklift_bringup/config/slam_toolbox_real_survey.yaml
SETTINGS=(--vehicle "$VEHICLE" --lidar "$LIDAR")
mkdir -p "$(dirname "$OUT")"
mkdir "$OUT" 2>/dev/null || { echo "output $OUT exists: a new folder per build"; exit 2; }  # taken by this job alone
JOB=${SLURM_JOB_ID:-local$$}
CPUS=$(taskset -cp $$ | awk -F': ' '{print $2}')
NAME=real_survey_${JOB}
RB=real_survey_rb_${JOB}
trap 'docker rm -f "$NAME" "$RB" >/dev/null 2>&1' EXIT
echo "job=$JOB survey=$SURVEY vehicle=$VEHICLE lidar=$LIDAR start $(date -Is)"
LASER=$("$VENV_PY" "$ROOT/tools/real_survey_build.py" laser "${SETTINGS[@]}") \
  || { echo "cannot read the settings"; exit 3; }
echo "laser_xyz_yaw=$LASER"
"$VENV_PY" "$ROOT/tools/real_survey_build.py" check "$SURVEY" --laser="$LASER" "${SETTINGS[@]}" > "$OUT/check.json" \
  || { echo "survey refused: $(cat "$OUT/check.json")"; exit 2; }
IMAGE_ID=$(docker image inspect -f '{{.Id}}' "$IMAGE") || { echo "no image $IMAGE"; exit 4; }
# the read-back's dumper, built once per (source, image)
KEY=$(cat "$ROOT/tools/slam_graph_dump.cpp" <(printf '%s' "$IMAGE_ID") | sha256sum | cut -c1-16)
DUMPDIR=${GRAPH_DUMP_CACHE:-/home/projects/forklift/cache/slam_graph_dump}/$KEY
mkdir -p "$DUMPDIR"

# one mapping of the survey into $OUT/$1 (bridge, drive, read-back, bundle, build_report.json); $2...: drive arguments
# (the second mapping's --fit). Sets PASS_RC: the bundle step's exit, or the drive's refusal / failure (2 / 5)
map_pass() {
  local D=$OUT/$1; shift
  mkdir "$D" "$D/bridge" "$D/sock" "$D/readback" || { echo "cannot make $D"; PASS_RC=4; return; }
  # the names are reused between the passes: one left behind is reported here, not as a later name clash
  if docker container inspect "$NAME" >/dev/null 2>&1 || docker container inspect "$RB" >/dev/null 2>&1; then
    echo "a container of the previous pass is still there ($NAME / $RB)"; PASS_RC=4; return
  fi
  # the pass's token: its bridge container, its drive and its read-back each write it, the bundle needs all three
  local PASS_ID
  PASS_ID=$(od -An -N16 -tx1 /dev/urandom | tr -d ' \n')
  docker run -d --name "$NAME" --network none --cpuset-cpus "$CPUS" --memory 3g --group-add 2000 \
    -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e SLAM_SERIALIZE=/out/bundle/map \
    -e SLAM_PARAMS="/workspace/$PARAMS" -e SLAM_KEYFRAME_GATE=every -e SLAM_PASS_ID="$PASS_ID" \
    -v "$ROOT:/workspace:ro" -v "$D/bridge:/out" -v "$D/sock:/run/slam" \
    "$IMAGE_ID" bash /workspace/tools/slam_bridge_container.sh /run/slam/slam.sock /out "$LASER" persistent \
    >/dev/null || { echo "cannot start the bridge container"; PASS_RC=4; return; }
  "$VENV_PY" "$ROOT/tools/real_survey_build.py" drive "$D/sock/slam.sock" "$SURVEY" "$D/drive" --laser="$LASER" \
    --pass-id "$PASS_ID" "${SETTINGS[@]}" "$@" > "$D/drive.log" 2>&1
  local DRC=$?
  echo "$(basename "$D") drive exit $DRC $(date -Is)"
  if [ ! -e "$D/drive/sends.jsonl" ]; then
    # the drive ended before it was connected (refused: exit 2, or failed): the bridge still waits on its socket
    docker logs "$NAME" > "$D/bridge_container.log" 2>&1
    docker rm -f "$NAME" >/dev/null 2>&1
    echo "drive ended before connecting: $(tail -1 "$D/drive.log")"
    PASS_RC=$([ "$DRC" = 2 ] && echo 2 || echo 5)
    return
  fi
  # the bridge ends once the drive closed its socket; then slam_toolbox writes the graph (serialize_map up to 300 s)
  timeout 360 docker wait "$NAME" > "$D/bridge_container_exit" 2>/dev/null
  docker logs "$NAME" > "$D/bridge_container.log" 2>&1
  docker rm -f "$NAME" >/dev/null 2>&1
  echo "$(basename "$D") bridge exit $(cat "$D/bridge_container_exit") $(date -Is)"
  # read the saved graph back in a fresh container: no scan, the /map it makes from the graph alone is the grid
  local LOC=$D/readback/localization.yaml
  cp "$ROOT/$PARAMS" "$LOC"
  sed -i "s/^    mode: .*/    mode: localization\n    map_file_name: \/bundle\/map\n    map_start_pose: [0.0, 0.0, 0.0]/" "$LOC"
  if [ -f "$D/bridge/bundle/map.posegraph" ]; then
    docker run --rm --name "$RB" --network none --cpuset-cpus "$CPUS" --memory 3g --group-add 2000 \
      -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e SLAM_GRAPH_DUMP=/dumper/slam_graph_dump \
      -e SLAM_PASS_ID="$PASS_ID" \
      -v "$ROOT:/workspace:ro" -v "$DUMPDIR:/dumper" \
      -v "$D/bridge/bundle:/bundle:ro" -v "$LOC:/params.yaml:ro" -v "$D/readback:/out" \
      "$IMAGE_ID" bash /workspace/tools/slam_bundle_container.sh /bundle/map /out /params.yaml
    echo "$(basename "$D") readback exit $? ($(head -1 "$D/readback/dump_build.log" 2>/dev/null)) $(date -Is)"
  fi
  "$VENV_PY" "$ROOT/tools/real_survey_build.py" bundle "$SURVEY" --drive "$D/drive" --bridge "$D/bridge" \
    --container-exit "$D/bridge_container_exit" --readback "$D/readback" --slam-params "$ROOT/$PARAMS" \
    --image "$IMAGE_ID" "${SETTINGS[@]}" --out "$D/bundle" --report "$D/build_report.json"
  PASS_RC=$?
}

# plan 2.2-6: the first mapping on the taped start, the fit of its marks, the second mapping on the fitted start
map_pass first
echo "first BUILD $PASS_RC $(date -Is)"
[ "$PASS_RC" = 0 ] || { echo "BUILD_EXIT $PASS_RC first $(date -Is)"; exit "$PASS_RC"; }
"$VENV_PY" "$ROOT/tools/real_survey_build.py" fit "$OUT/first/build_report.json" --survey "$SURVEY" \
  --out "$OUT/fit.json" "${SETTINGS[@]}"
FRC=$?
[ "$FRC" = 0 ] || { echo "BUILD_EXIT $FRC fit $(date -Is)"; exit "$FRC"; }
map_pass final --fit "$OUT/fit.json" --first-report "$OUT/first/build_report.json"
echo "final BUILD $PASS_RC $(date -Is)"
[ "$PASS_RC" = 0 ] || { echo "BUILD_EXIT $PASS_RC final $(date -Is)"; exit "$PASS_RC"; }
# plan 2.2-7: the final map's marks (leave-one-out, direct) and its start
"$VENV_PY" "$ROOT/tools/real_survey_build.py" site-check "$OUT/final/build_report.json" --survey "$SURVEY" \
  --fit "$OUT/fit.json" --out "$OUT/site_check.json" "${SETTINGS[@]}"
SRC=$?
echo "BUILD_EXIT $SRC site-check $(date -Is)"
exit $SRC
