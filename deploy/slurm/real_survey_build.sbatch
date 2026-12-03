#!/bin/bash
#SBATCH --job-name=real_survey_build
#SBATCH --partition=compute
#SBATCH --cpus-per-task=2
#SBATCH --mem=4G
#SBATCH --time=00:20:00
# The real survey build's mapping run without a mask (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-5,
# PR-C2b) on the real SLAM stack: slam_toolbox (slam_toolbox_real_survey.yaml) + forklift_ros.isaac_slam_bridge
# (keyframe_gate every, persistent, the settings' laser) in one container; tools/real_survey_build.py drive sends
# the survey's chosen scans over the bridge's socket; slam_toolbox writes its pose graph when the drive closes the
# socket; a fresh container reads it back (tools/slam_bundle_container.sh, its slam_graph_dump kept in
# GRAPH_DUMP_CACHE by source and image, so it is not compiled on every build); tools/real_survey_build.py bundle
# writes OUT/bundle and OUT/build_report.json. A record that did not close cleanly, or was made under other settings,
# is refused (real_survey_build.py check) before any container starts.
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
mkdir "$OUT/bridge" "$OUT/sock" "$OUT/readback"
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
docker run -d --name "$NAME" --network none --cpuset-cpus "$CPUS" --memory 3g --group-add 2000 \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e SLAM_SERIALIZE=/out/bundle/map \
  -e SLAM_PARAMS="/workspace/$PARAMS" -e SLAM_KEYFRAME_GATE=every \
  -v "$ROOT:/workspace:ro" -v "$OUT/bridge:/out" -v "$OUT/sock:/run/slam" \
  "$IMAGE_ID" bash /workspace/tools/slam_bridge_container.sh /run/slam/slam.sock /out "$LASER" persistent \
  >/dev/null || { echo "cannot start the bridge container"; exit 4; }
"$VENV_PY" "$ROOT/tools/real_survey_build.py" drive "$OUT/sock/slam.sock" "$SURVEY" "$OUT/drive" --laser="$LASER" \
  "${SETTINGS[@]}" > "$OUT/drive.log" 2>&1
DRC=$?
echo "drive exit $DRC $(date -Is)"
if [ ! -e "$OUT/drive/sends.jsonl" ]; then
  # the drive ended before it was connected (refused: exit 2, or failed): the bridge still waits on its socket
  docker logs "$NAME" > "$OUT/bridge_container.log" 2>&1
  echo "drive ended before connecting: $(tail -1 "$OUT/drive.log")"
  RC=$([ "$DRC" = 2 ] && echo 2 || echo 5)
  echo "BUILD_EXIT $RC drive $DRC $(date -Is)"
  exit "$RC"
fi
# the bridge ends once the drive closed its socket; then slam_toolbox writes the graph (serialize_map up to 300 s)
timeout 360 docker wait "$NAME" > "$OUT/bridge_container_exit" 2>/dev/null
docker logs "$NAME" > "$OUT/bridge_container.log" 2>&1
docker rm -f "$NAME" >/dev/null 2>&1
echo "bridge exit $(cat "$OUT/bridge_container_exit") $(date -Is)"
# read the saved graph back in a fresh container: no scan, the /map it makes from the graph alone is the grid
LOC=$OUT/readback/localization.yaml
cp "$ROOT/$PARAMS" "$LOC"
sed -i "s/^    mode: .*/    mode: localization\n    map_file_name: \/bundle\/map\n    map_start_pose: [0.0, 0.0, 0.0]/" "$LOC"
if [ -f "$OUT/bridge/bundle/map.posegraph" ]; then
  docker run --rm --name "$RB" --network none --cpuset-cpus "$CPUS" --memory 3g --group-add 2000 \
    -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e SLAM_GRAPH_DUMP=/dumper/slam_graph_dump \
    -v "$ROOT:/workspace:ro" -v "$DUMPDIR:/dumper" \
    -v "$OUT/bridge/bundle:/bundle:ro" -v "$LOC:/params.yaml:ro" -v "$OUT/readback:/out" \
    "$IMAGE_ID" bash /workspace/tools/slam_bundle_container.sh /bundle/map /out /params.yaml
  echo "readback exit $? ($(cat "$OUT/readback/dump_build.log" 2>/dev/null | head -1)) $(date -Is)"
fi
"$VENV_PY" "$ROOT/tools/real_survey_build.py" bundle "$SURVEY" --drive "$OUT/drive" --bridge "$OUT/bridge" \
  --container-exit "$OUT/bridge_container_exit" --readback "$OUT/readback" --slam-params "$ROOT/$PARAMS" \
  --image "$IMAGE_ID" "${SETTINGS[@]}" --out "$OUT/bundle" --report "$OUT/build_report.json"
BRC=$?
echo "BUILD_EXIT $BRC drive $DRC $(date -Is)"
exit $BRC
