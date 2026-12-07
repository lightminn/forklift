#!/bin/bash
# The real survey build's container steps (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-8, 2.7-2/4), run by
# `tools/real_survey_build.py all` on one reserved build folder; it reads only the build's copies of the settings.
#   real_survey_build.sh BUILD SURVEY FINAL_BUNDLE
#   environment: VEHICLE LIDAR LAYER PARAMS LAYOUT (the copies under BUILD/inputs/), VENV_PY, [IMAGE] (default: the
#   operating launcher's image for this machine, `real_survey_build.py image`), [CPU_LIMIT] (a docker --cpus quota on
#   every container beside the cpuset; default 2 on aarch64 -- the Jetson, beside the console -- none elsewhere; an
#   empty value: none), [GRAPH_DUMP_CACHE]
#   (default ~/.cache/forklift/slam_graph_dump; ws1's sbatch passes the shared cache), [NO_AUTO_ERASE=1] (hand
#   rectangles only; BUILD/mask_edit.json, copied by `all`, holds them)
# Steps: the first mapping on the taped start (BUILD/first), the fit of its marks (BUILD/fit.json), the mask
# (BUILD/mask.json, plan 2.3-1..3: what the final mapping does not let in), when it is not empty the control mapping on
# the fitted start without it (BUILD/control: the erase check's alignment reference), the final mapping on the fitted
# start with the mask (BUILD/final, its bundle FINAL_BUNDLE beside the survey folder), the final map's site check
# (BUILD/site_check.json), and the L4 start check on the final bundle (BUILD/l4.json: the pre-check, then -- when it
# goes on -- a real-mode bridge container on the bundle and the check against it). Each mapping is slam_toolbox
# (the copied slam_toolbox_real_survey.yaml) + forklift_ros.isaac_slam_bridge in one container, the survey's chosen
# scans sent by `real_survey_build.py drive`, the graph read back in a fresh container (tools/slam_bundle_container.sh,
# its slam_graph_dump kept in GRAPH_DUMP_CACHE by source and image). Every container mounts the copies read-only.
# With a supplement (SURVEY/survey_sup1.jsonl, plan 2.3-6 / 2.9): the passes of the main record alone (first, fit,
# and the main mapping: fitted, masked, BUILD/main) read BUILD/survey_main (the main record's copy `all` made), then
# `select` picks the supplement scans near the main map's suspects (BUILD/select.json) and the control and final
# mappings send both records with that selection (--send-all), the final's mask placing the supplement through the
# control pass (--fallback-pass) when the mask is not empty.
# Exit: 0 every step ran to its verdict (the files say which passed); 1 a mapping or the fit failed (no final map), or
# the main drive did not end on its start (select: supplement_end_not_at_start, in BUILD/runner_reason); 2 the survey
# refused; 3 the environment (no image, a container that would not start, no bridge); 4 the mask touches the zone
# (BUILD/mask_refusal.json). On 2, 3 and 4, BUILD/runner_reason names the step.
set -u
BUILD=$(realpath "$1"); SURVEY=$(realpath "$2"); FINAL=$(realpath -m "$3")
# the main record alone for the main-only passes: the survey copy itself without a supplement
MAINS=$SURVEY
SUP=0
if [ -e "$SURVEY/survey_sup1.jsonl" ]; then SUP=1; MAINS=$BUILD/survey_main; fi
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
VENV_PY=${VENV_PY:-python3}
SETTINGS=(--vehicle "$VEHICLE" --lidar "$LIDAR")
TOOL=("$VENV_PY" "$ROOT/tools/real_survey_build.py")
# the image the operating launcher uses on this machine (deploy/ros2/scan_image_base.txt): one image id for the build,
# its L4 container and the live run (an empty answer stops below as no_image)
IMAGE=${IMAGE:-$("${TOOL[@]}" image)}
JOB=${SLURM_JOB_ID:-local$$}
CPUS=$(taskset -cp $$ | awk -F': ' '{print $2}')
# the containers' CPU: the cores this job may use (the Slurm allocation on ws1), and a quota on the Jetson so the
# console keeps the rest (Jetson plan 2.4; priority is the caller's `nice` on the whole `all`, inherited here)
case "${ARCH:-$(uname -m)}" in aarch64|arm64) CPU_LIMIT=${CPU_LIMIT-2} ;; *) CPU_LIMIT=${CPU_LIMIT-} ;; esac
LIMIT=(); [ -n "$CPU_LIMIT" ] && LIMIT=(--cpus "$CPU_LIMIT")
# this run's own container names: another build in the same job never shares them, so the trap removes only ours
RUN=$(od -An -N6 -tx1 /dev/urandom | tr -d ' \n')
NAME=real_survey_${JOB}_${RUN}
RB=real_survey_rb_${JOB}_${RUN}
L4N=real_survey_l4_${JOB}_${RUN}
trap 'docker rm -f "$NAME" "$RB" "$L4N" >/dev/null 2>&1' EXIT
stop() { printf '%s\n' "$2" > "$BUILD/runner_reason"; echo "BUILD_EXIT $1 $2 $(date -Is)"; exit "$1"; }
echo "job=$JOB survey=$SURVEY build=$BUILD vehicle=$VEHICLE lidar=$LIDAR start $(date -Is)"
LASER=$("${TOOL[@]}" laser "${SETTINGS[@]}") || stop 3 "settings_unreadable"
echo "laser_xyz_yaw=$LASER"
"${TOOL[@]}" check "$SURVEY" --laser="$LASER" "${SETTINGS[@]}" > "$BUILD/check.json" \
  || stop 2 "survey_refused: $(cat "$BUILD/check.json")"
[ "$SUP" = 0 ] || [ -f "$MAINS/survey.jsonl" ] || stop 2 "survey_refused: no main record copy $MAINS"
IMAGE_ID=$(docker image inspect -f '{{.Id}}' "$IMAGE") || stop 3 "no_image $IMAGE"
printf '%s\n' "$IMAGE_ID" > "$BUILD/image_id"
# the read-back's dumper, built once per (source, image)
KEY=$(bash "$ROOT/tools/slam_graph_dump_build.sh" key "$ROOT/tools/slam_graph_dump.cpp" "$IMAGE_ID") || stop 3 "graph_dump_key"
DUMPDIR=${GRAPH_DUMP_CACHE:-${XDG_CACHE_HOME:-$HOME/.cache}/forklift/slam_graph_dump}/$KEY
{ mkdir -p "$DUMPDIR" && [ -w "$DUMPDIR" ]; } || stop 3 "graph_dump_cache_not_writable $DUMPDIR"

# one mapping of the survey folder $3 into $BUILD/$1, its bundle into $2 (bridge, drive, read-back, bundle,
# build_report.json); $4...: drive arguments (the second mapping's --fit). Sets PASS_RC: the bundle step's exit, 2 the
# drive's refusal, 3 the environment
map_pass() {
  local D=$BUILD/$1 OUTB=$2 PS=$3; shift 3
  mkdir "$D" "$D/bridge" "$D/sock" "$D/readback" || { PASS_RC=3; PASS_WHY="cannot_make $D"; return; }
  # the names are reused between the passes: one left behind is reported here, not as a later name clash
  if docker container inspect "$NAME" >/dev/null 2>&1 || docker container inspect "$RB" >/dev/null 2>&1; then
    PASS_RC=3; PASS_WHY="container_left $NAME/$RB"; return
  fi
  # the pass's token: its bridge container, its drive and its read-back each write it, the bundle needs all three
  local PASS_ID
  PASS_ID=$(od -An -N16 -tx1 /dev/urandom | tr -d ' \n')
  docker run -d --name "$NAME" --network none --cpuset-cpus "$CPUS" ${LIMIT[@]+"${LIMIT[@]}"} --memory 3g --group-add 2000 \
    -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e SLAM_SERIALIZE=/out/bundle/map \
    -e SLAM_PARAMS=/params/slam.yaml -e SLAM_KEYFRAME_GATE=every -e SLAM_PASS_ID="$PASS_ID" \
    -v "$ROOT:/workspace:ro" -v "$PARAMS:/params/slam.yaml:ro" -v "$D/bridge:/out" -v "$D/sock:/run/slam" \
    "$IMAGE_ID" bash /workspace/tools/slam_bridge_container.sh /run/slam/slam.sock /out "$LASER" persistent \
    >/dev/null || { PASS_RC=3; PASS_WHY="bridge_container_not_started"; return; }
  "${TOOL[@]}" drive "$D/sock/slam.sock" "$PS" "$D/drive" --laser="$LASER" \
    --pass-id "$PASS_ID" "${SETTINGS[@]}" "$@" > "$D/drive.log" 2>&1
  local DRC=$?
  echo "$(basename "$D") drive exit $DRC $(date -Is)"
  if [ ! -e "$D/drive/sends.jsonl" ]; then
    # the drive ended before it was connected (refused: exit 2, or failed): the bridge still waits on its socket
    docker logs "$NAME" > "$D/bridge_container.log" 2>&1
    docker rm -f "$NAME" >/dev/null 2>&1
    if [ "$DRC" = 2 ]; then PASS_RC=2; PASS_WHY="drive_refused: $(tail -1 "$D/drive.log")"
    else PASS_RC=3; PASS_WHY="drive_not_connected: $(tail -1 "$D/drive.log")"; fi
    return
  fi
  # the bridge ends once the drive closed its socket; then slam_toolbox writes the graph (serialize_map up to 300 s)
  timeout 360 docker wait "$NAME" > "$D/bridge_container_exit" 2>/dev/null
  docker logs "$NAME" > "$D/bridge_container.log" 2>&1
  docker rm -f "$NAME" >/dev/null 2>&1
  echo "$(basename "$D") bridge exit $(cat "$D/bridge_container_exit") $(date -Is)"
  # read the saved graph back in a fresh container: no scan, the /map it makes from the graph alone is the grid
  local LOC=$D/readback/localization.yaml
  cp "$PARAMS" "$LOC"
  sed -i "s/^    mode: .*/    mode: localization\n    map_file_name: \/bundle\/map\n    map_start_pose: [0.0, 0.0, 0.0]/" "$LOC"
  if [ -f "$D/bridge/bundle/map.posegraph" ]; then
    docker run --rm --name "$RB" --network none --cpuset-cpus "$CPUS" ${LIMIT[@]+"${LIMIT[@]}"} --memory 3g --group-add 2000 \
      -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e SLAM_GRAPH_DUMP=/dumper/slam_graph_dump \
      -e SLAM_PASS_ID="$PASS_ID" \
      -v "$ROOT:/workspace:ro" -v "$DUMPDIR:/dumper" \
      -v "$D/bridge/bundle:/bundle:ro" -v "$LOC:/params.yaml:ro" -v "$D/readback:/out" \
      "$IMAGE_ID" bash /workspace/tools/slam_bundle_container.sh /bundle/map /out /params.yaml
    echo "$(basename "$D") readback exit $? ($(head -1 "$D/readback/dump_build.log" 2>/dev/null)) $(date -Is)"
  fi
  "${TOOL[@]}" bundle "$PS" --drive "$D/drive" --bridge "$D/bridge" \
    --container-exit "$D/bridge_container_exit" --readback "$D/readback" --slam-params "$PARAMS" \
    --image "$IMAGE_ID" "${SETTINGS[@]}" --out "$OUTB" --report "$D/build_report.json" > "$D/bundle.log" 2>&1
  PASS_RC=$?; PASS_WHY="bundle_exit $PASS_RC: $(tail -1 "$D/bundle.log")"
}

# plan 2.2-6: the first mapping on the taped start, the fit of its marks, the second mapping on the fitted start
map_pass first "$BUILD/first/bundle" "$MAINS"
echo "first BUILD $PASS_RC $(date -Is)"
case "$PASS_RC" in 0) ;; 2|3) stop "$PASS_RC" "first: $PASS_WHY" ;; *) echo "BUILD_EXIT 1 first"; exit 1 ;; esac
"${TOOL[@]}" fit "$BUILD/first/build_report.json" --survey "$MAINS" --out "$BUILD/fit.json" "${SETTINGS[@]}"
FRC=$?
# warn-not-refuse plan 2.3: a fit past the start tolerance (1, written, no problems) still places the build -- the
# report carries fit_not_ok as a warning; 1 without the file is the fit command failing before it wrote (fit_error)
case "$FRC" in
  0) ;;
  1) [ -f "$BUILD/fit.json" ] || stop 3 "fit_error"; echo "fit not ok: warning $(date -Is)" ;;
  2) stop 2 "fit_refused" ;;
  *) stop 3 "fit_error" ;;
esac
# plan 2.3-1..3: the mask from the first map (auto) and the hand edit `all` copied; touching the zone stops the build
MASKSTEP=()
[ "${NO_AUTO_ERASE:-}" = 1 ] && MASKSTEP+=(--no-auto-erase)
"${TOOL[@]}" mask "$BUILD" --slam-params "$PARAMS" "${SETTINGS[@]}" "${MASKSTEP[@]}" > "$BUILD/mask.log" 2>&1
MRC=$?
echo "mask exit $MRC $(date -Is)"
case "$MRC" in
  0) ;;
  4) stop 4 "mask_inside_zone" ;;
  2) stop 2 "mask_refused: $(tail -1 "$BUILD/mask.log")" ;;
  *) stop 3 "mask_exit $MRC: $(tail -1 "$BUILD/mask.log")" ;;
esac
# the hash of the bytes the mask step published: mask-empty and the final drive take only that mask (Codex C3c-2 code
# round 2 P2-1); the drive records it and the erase check reads mask.json against it
MSHA=$(tail -1 "$BUILD/mask.log" | grep -oE '"sha256": "[0-9a-f]{64}"' | grep -oE '[0-9a-f]{64}') \
  || stop 3 "mask_hash_unread"
FITARGS=(--fit "$BUILD/fit.json" --first-report "$BUILD/first/build_report.json")
MASKARGS=(--mask "$BUILD/mask.json" --mask-sha256 "$MSHA" --slam-params "$PARAMS")
SENDARGS=()
if [ "$SUP" = 1 ]; then
  # plan 2.3-6 / 2.9: the main record alone, fitted and masked -- the main map whose suspects the supplement revisits
  map_pass main "$BUILD/main/bundle" "$MAINS" "${FITARGS[@]}" "${MASKARGS[@]}"
  echo "main BUILD $PASS_RC $(date -Is)"
  case "$PASS_RC" in 0) ;; 2|3) stop "$PASS_RC" "main: $PASS_WHY" ;; *) echo "BUILD_EXIT 1 main"; exit 1 ;; esac
  "${TOOL[@]}" select "$BUILD" --slam-params "$PARAMS" --site-layout "$LAYOUT" "${SETTINGS[@]}" \
    > "$BUILD/select.log" 2>&1
  SRC=$?
  echo "select exit $SRC $(date -Is)"
  case "$SRC" in
    0) ;;
    1)  # survey again: nothing to place the supplement on -- only when select said so (Codex round 1 P2-5)
      if tail -1 "$BUILD/select.log" | "$VENV_PY" -c 'import json, sys
sys.exit(json.loads(sys.stdin.read()).get("reason") != "supplement_end_not_at_start")' 2>/dev/null; then
        stop 1 "supplement_end_not_at_start"
      fi
      stop 3 "select_exit 1: $(tail -1 "$BUILD/select.log")" ;;
    2) stop 2 "select_refused: $(tail -1 "$BUILD/select.log")" ;;
    *) stop 3 "select_exit $SRC: $(tail -1 "$BUILD/select.log")" ;;
  esac
  SSHA=$(tail -1 "$BUILD/select.log" | grep -oE '"sha256": "[0-9a-f]{64}"' | grep -oE '[0-9a-f]{64}') \
    || stop 3 "select_hash_unread"
  SENDARGS=(--send-all "$BUILD/select.json" --send-all-sha256 "$SSHA")
fi
FALLBACK=()
"${TOOL[@]}" mask-empty "$BUILD/mask.json" --sha256 "$MSHA" > /dev/null
case "$?" in
  0) ;;
  1) # the same scans on the same fitted start without the mask: the erase check's alignment reference
     map_pass control "$BUILD/control/bundle" "$SURVEY" "${FITARGS[@]}" "${SENDARGS[@]}"
     echo "control BUILD $PASS_RC $(date -Is)"
     case "$PASS_RC" in 0) ;; 2|3) stop "$PASS_RC" "control: $PASS_WHY" ;; *) echo "BUILD_EXIT 1 control"; exit 1 ;; esac
     # the supplement's scans are placed for the mask through the control pass's graph (plan 2.9)
     [ "$SUP" = 1 ] && FALLBACK=(--fallback-pass "$BUILD/control") ;;
  *) stop 3 "mask_unreadable" ;;
esac
map_pass final "$FINAL" "$SURVEY" "${FITARGS[@]}" "${MASKARGS[@]}" "${SENDARGS[@]}" "${FALLBACK[@]}"
echo "final BUILD $PASS_RC $(date -Is)"
case "$PASS_RC" in 0) ;; 2|3) stop "$PASS_RC" "final: $PASS_WHY" ;; *) echo "BUILD_EXIT 1 final"; exit 1 ;; esac
# plan 2.2-7: the final map's marks (leave-one-out, direct) and its start -- a failed check still goes on to L4, so the
# report shows every verdict
"${TOOL[@]}" site-check "$BUILD/final/build_report.json" --survey "$SURVEY" --fit "$BUILD/fit.json" \
  --out "$BUILD/site_check.json" "${SETTINGS[@]}"
[ "$?" = 2 ] && stop 2 "site_check_refused"
# plan 2.7-4: L4 on the final bundle -- the pre-check first (no bridge for a record it cannot judge), then the check
# against a real-mode bridge on the bundle with the copied mapping parameters and this build's laser
L4ARGS=(l4 --record "$BUILD/final/drive/records/survey.jsonl" --site-record "$SURVEY/site_record.yaml"
        --bundle "$FINAL" --layer "$LAYER" --out "$BUILD/l4.json" --image "$IMAGE_ID" --slam-params "$PARAMS"
        "${SETTINGS[@]}")
# the pre-check too runs the sources, not an older .pyc, from an empty bytecode cache of its own: its verdict decides
# whether the bridge starts at all
mkdir "$BUILD/l4_pre_pycache" || stop 3 "cannot_make l4_pre_pycache"
PYTHONPYCACHEPREFIX="$BUILD/l4_pre_pycache" "${TOOL[@]}" "${L4ARGS[@]}"
L4RC=$?
# exit 1 is a written verdict only with its file (an uncaught error also exits 1)
case "$L4RC" in
  1) [ -f "$BUILD/l4.json" ] || stop 3 "l4_precheck_error"; echo "BUILD_EXIT 0 l4-precheck $(date -Is)"; exit 0 ;;
  0) ;;
  *) stop 3 "l4_precheck_exit $L4RC" ;;
esac
mkdir "$BUILD/l4_sock" "$BUILD/l4_bridge" "$BUILD/l4_pycache" || stop 3 "cannot_make l4"
# the container's label and its docker inspect bind the L4 verdict to this bridge's image, parameters and bundle
L4TOKEN=$(od -An -N16 -tx1 /dev/urandom | tr -d ' \n')
# the bridge command is the tool's, byte for byte (the report compares the container's command with it)
L4SCRIPT=$("${TOOL[@]}" l4-script && printf x) || stop 3 "l4_script_unreadable"
L4SCRIPT=${L4SCRIPT%x}
# the judged code's hash before the bridge loads it; the l4 command compares it with its own at its start and end
L4CODE=$("${TOOL[@]}" code-sha256) || stop 3 "code_unreadable"
docker run -d --name "$L4N" --label "forklift.l4_token=$L4TOKEN" --entrypoint "" --network none --cpuset-cpus "$CPUS" ${LIMIT[@]+"${LIMIT[@]}"} --memory 3g --group-add 2000 \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog -e LASER="[${LASER//,/, }]" \
  -v "$ROOT:/workspace:ro" -v "$FINAL:/bundle:ro" -v "$PARAMS:/params/slam.yaml:ro" \
  -v "$BUILD/l4_sock:/run/slam" -v "$BUILD/l4_bridge:/out" \
  "$IMAGE_ID" bash -c "$L4SCRIPT" > /dev/null || stop 3 "l4_bridge_not_started"
# an empty bytecode cache of its own: the client runs the sources hashed, not an older .pyc
PYTHONPYCACHEPREFIX="$BUILD/l4_pycache" "${TOOL[@]}" "${L4ARGS[@]}" --socket "$BUILD/l4_sock/slam.sock" \
  --wait-s 120 --bridge-token "$L4TOKEN" \
  --code-sha256 "$L4CODE"
L4RC=$?
docker inspect "$L4N" > "$BUILD/l4_container.json" 2>/dev/null || { rm -f "$BUILD/l4_container.json"; }
docker logs "$L4N" > "$BUILD/l4_bridge_container.log" 2>&1
docker rm -f "$L4N" >/dev/null 2>&1
[ -f "$BUILD/l4.json" ] || stop 3 "l4_exit $L4RC without a verdict"
case "$L4RC" in 0|1) echo "BUILD_EXIT 0 l4 $L4RC $(date -Is)"; exit 0 ;; *) stop 3 "l4_exit $L4RC" ;; esac
