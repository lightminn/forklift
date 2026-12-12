#!/bin/bash
#SBATCH --job-name=slam_survey
#SBATCH --partition=compute
#SBATCH --gres=shard:1
#SBATCH --cpus-per-task=4
#SBATCH --mem=7G
#SBATCH --time=02:30:00
#SBATCH --signal=B:TERM@120
# A SLAM survey epoch (docs/plans/2026-10-20-slam-localization-session.md L2, S2): one epoch of the console's live
# runner -- the runner command is the one deploy/console/isaac_live.sbatch writes, word for word (a test holds the two
# together) -- in mapping mode, as every live session runs now. The console probe drives the survey's tour (TOUR: the
# path tools/survey_tour.py planned on this scene, driven by teleop with the runner's path tracker; plan L2 v2.5) or,
# without TOUR, pallet missions (CYCLE), and ends the session. Once the runner has closed its socket (no scan sent or being processed), the bridge has
# slam_toolbox write its pose graph (tools/slam_bridge_container.sh, SLAM_SERIALIZE); a fresh container then reads
# that graph back with no scan sent (tools/slam_bundle_container.sh) and tools/slam_survey_bundle.py writes the bundle
# (graph, grid from the read-back, manifest, map_id) and the survey's checks to OUT/bundle and OUT/survey_report.json.
#
#   BASE_SCENE=<scene.usda> FORKLIFT_URDF=<forklift.urdf> VENV_PY=<python> sbatch deploy/console/slam_survey.sbatch OUT
#   LAYER_BUDGET (config/layer_latency_budget.yaml, as isaac_live.sbatch; off: none): a survey made with it still
#   matches the bundles made before it (the budget is no shared input); compare surveys only at the same value
#   optional: PORT (8799), FACTOR (0.4), SEED (0), EXTRA_ARGS (split on spaces), TOUR (a tour .npz), TOUR_CONFIG
#   (config/slam_survey_tour.yaml: the judged region's aisles), PLAY_WARMUP_M (0: metres of near-straight passes before
#   the tour for the steering play learner, sim real defects plan 3.1), CYCLE (P-1:D-1,P-1:D-0, without TOUR: the missions,
#   pallet:destination), REFERENCE_RUN (a run of operational missions: its observation poses, its path recorded),
#   RIGID_RUN (a run of this scene whose scene.usda the moving check lists when the epoch exported none -- a tour
#   plans no mission, and the runner exports its stage when a mission plans; its stage provenance must match),
#   MAP_PARAMS (repository path of the mapping params; ros2/src/forklift_bringup/config/slam_toolbox_isaac_survey.yaml),
#   SCENE_FILE (a tools/riibotics_isaac_scenes.py scene, as isaac_live.sbatch takes it; unset: the factory hall),
#   EXPLORE (off; on: the autonomous survey's explorer drives instead of a TOUR or CYCLE, plan 2026-10-27 A-v6) with
#   EXPLORE_ZONE ("-1.0 7.0 -2.5 2.5": x_min x_max y_min y_max in the site frame), EXPLORE_TIME_S (2400), EXPLORE_PATH_M (150),
#   EXPLORE_POSE (unset: the probe's own, the console's map pose; odom / match: the odometry, or it corrected by the
#   standing looks' matches -- the PR-4c comparison against the truth, plan 6.7),
#   GYRO (off; measured: the gyro heading, gyro plan v5 A5) with GYRO_MODEL / GYRO_LAYER (repository paths: the model
#   and the obstacle layer with its age table; unset, the 10-23 pair) -- env.sh records them and their SHA-256
#
# Run from the repository root.
set -u
OUT=$(realpath -m "${1:?output directory}")
ROOT=$(pwd)
source "$ROOT/deploy/lib/term_relay.sh" || { echo "no $ROOT/deploy/lib/term_relay.sh" >&2; exit 2; }
# Path display plan (docs/plans/2026-11-14-path-display-perception-leak.md 2, lead decision 2026-11-14): the scene's
# display prims are seen by the perception cameras, so --path-display stage is diagnostic only. A survey refuses
# the diagnostic variable too.
pd_prev=""
for pd_w in $(IFS=$' \t\n'; set -f; printf '%s\n' ${EXTRA_ARGS:-}); do
  pd_o=${pd_w%%=*}
  if { [ "$pd_w" != "$pd_o" ] && [ "${pd_w#*=}" = stage ] && [ ${#pd_o} -ge 4 ] && [[ --path-display == "$pd_o"* ]]; } \
     || { [ "$pd_w" = stage ] && [ ${#pd_prev} -ge 4 ] && [[ --path-display == "$pd_prev"* ]]; }; then
    echo "EXTRA_ARGS --path-display stage: diagnostic only, never in this launcher's runs"; exit 2
  fi
  pd_prev=$pd_w
done
if [ -n "${FORKLIFT_PATH_DISPLAY_DIAGNOSTIC:-}" ]; then
  echo "FORKLIFT_PATH_DISPLAY_DIAGNOSTIC is diagnostic only, never in this launcher's runs"; exit 2
fi
: "${BASE_SCENE:?the base scene (.usda)}" "${FORKLIFT_URDF:?the forklift URDF the scene was built from}"
: "${VENV_PY:?the Isaac Python}"
# The SLAM odometry's encoders (plan 2026-10-25-team-spec-default, lead decision): the joint-angle model by default,
# reported on request (its own baselines; never mixed with the default's), nothing else (no other age table).
ENCODER_MODEL=${ENCODER_MODEL:-team_spec_quantized}
case "$ENCODER_MODEL" in reported|team_spec_quantized) ;; *) echo "ENCODER_MODEL must be reported or team_spec_quantized"; exit 2;; esac
case "${EXPLORE:-off}" in off) ;; on) [ -n "${TOUR:-}" ] && { echo "EXPLORE=on drives without a TOUR"; exit 2; }
  [ -n "${SCENE_FILE:-}" ] || { echo "EXPLORE=on needs SCENE_FILE (its walls are the verdict's truth)"; exit 2; } ;;
  *) echo "EXPLORE must be off or on"; exit 2;; esac
case "${EXPLORE_POSE:-}" in ''|map|odom|match) ;; *) echo "EXPLORE_POSE must be map, odom or match"; exit 2;; esac
GYRO=${GYRO:-off}
# gyro plan v5 A5: GYRO_MODEL / GYRO_LAYER name the model and the obstacle layer carrying the age table made for it
# (repository paths); unset, T2's 10-23 pair. They need GYRO=measured.
case "$GYRO" in
  off) [ -z "${GYRO_MODEL:-}${GYRO_LAYER:-}" ] || { echo "GYRO_MODEL / GYRO_LAYER need GYRO=measured"; exit 2; }
    GYRO_MODEL= GYRO_LAYER= ;;
  measured)
    [ "$ENCODER_MODEL" = team_spec_quantized ] || { echo "GYRO=measured needs ENCODER_MODEL=team_spec_quantized"; exit 2; }
    GYRO_MODEL=${GYRO_MODEL:-config/gyro_model_d435i_static_20261023.yaml}
    GYRO_LAYER=${GYRO_LAYER:-config/obstacle_layer_single_team_spec_gyro_d435i_static.yaml}
    for f in "$GYRO_MODEL" "$GYRO_LAYER"; do
      case "$f" in /*|*..*) echo "GYRO_MODEL / GYRO_LAYER are repository paths: $f"; exit 2;; esac
      [ -f "$ROOT/$f" ] || { echo "GYRO_MODEL / GYRO_LAYER: no $f in $ROOT"; exit 2; }
    done ;;
  *) echo "GYRO must be off or measured"; exit 2;; esac
# A2b-2 (lead approval 2026-12-04): the raised-job failure injection is test only, never in this launcher's runs (a
# unique prefix too, as the runner's parser takes it)
for ri_w in $(IFS=$' \t\n'; set -f; printf '%s\n' ${EXTRA_ARGS:-}); do
  ri_o=${ri_w%%=*}
  if [ ${#ri_o} -ge 4 ] && [[ --raised-inject == "$ri_o"* ]]; then
    echo "EXTRA_ARGS $ri_o: --raised-inject is test only (deploy/riibotics/raised_inject.sbatch)"; exit 2
  fi
done
# gyro plan v5 A5 (Codex A5 P2): the gyro heading comes from GYRO only, never from EXTRA_ARGS (a unique prefix too, as
# the runner's parser reads it), so the env file records what ran; a gyro run's layer comes from GYRO_LAYER
for g_w in $(IFS=$' \t\n'; set -f; printf '%s\n' ${EXTRA_ARGS:-}); do
  g_o=${g_w%%=*}
  [ ${#g_o} -ge 4 ] && [[ "$g_o" == --* ]] || continue
  [[ "$g_o" == *[*?[]* ]] && { echo "EXTRA_ARGS $g_o: no glob characters in an option (the runner gets the words as they expand)"; exit 2; }
  for g_full in --odometry-heading --gyro-model $([ "${GYRO:-off}" = measured ] && echo --obstacle-layer); do
    [[ "$g_full" == "$g_o"* ]] && { echo "EXTRA_ARGS $g_o: the gyro heading and its layer are set by GYRO, not EXTRA_ARGS"; exit 2; }
  done
done
D7_HOLD=${D7_HOLD:-on}  # the console's runner reads it: a TOUR has no D7 docking, a CYCLE survey holds as the console does
case "$D7_HOLD" in on|off) ;; *) echo "D7_HOLD must be on or off"; exit 2;; esac
FAR_EXPECTED=${FAR_EXPECTED:-on}  # the console's runner reads it: a TOUR has no far capture, a CYCLE binds it as the console does
case "$FAR_EXPECTED" in on|off) ;; *) echo "FAR_EXPECTED must be on or off"; exit 2;; esac
JOB=${SLURM_JOB_ID:-local$$}
# the survey's mapping params, relative to the repository (the bridge container sees it under /workspace)
MAP_PARAMS=${MAP_PARAMS:-ros2/src/forklift_bringup/config/slam_toolbox_isaac_survey.yaml}
[ -f "$ROOT/$MAP_PARAMS" ] || { echo "no mapping params $MAP_PARAMS"; exit 2; }
# SLAM window plan PR-1 (docs/plans/2026-12-10-slam-window-08.md): the survey params' 0.8 m search window broke both
# conveyor maps without the sparse-scan gate (11.5 m, 2.3 m), so a survey always passes the gate to its bridge -- 150
# unless given (outside the conveyors no recorded scan had fewer than 586 returns, so it never acts there); under 150
# refused (the conveyor's breaking keyframes had 8-29 returns)
SPARSE_MIN_RETURNS=${SPARSE_MIN_RETURNS:-150}
{ [[ "$SPARSE_MIN_RETURNS" =~ ^[0-9]{1,5}$ ]] && [ "$((10#$SPARSE_MIN_RETURNS))" -ge 150 ]; } \
  || { echo "SPARSE_MIN_RETURNS must be a count of returns of at least 150 (the survey's 0.8 m window needs the gate)"; exit 2; }
SPARSE_MIN_RETURNS=$((10#$SPARSE_MIN_RETURNS))
# a session scene file (the explore rooms, tools/explore_scenes.py) needs the near re-draw on, as the runner requires
# of every session (run_transport.py; riib passes it too); added to EXTRA_ARGS so the shared runner.sh stays as it is
if [ -n "${SCENE_FILE:-}" ]; then
  SCENE_FORMAT=$(PYTHONPATH=$ROOT/src "$VENV_PY" -c 'import json, sys; print(json.load(open(sys.argv[1])).get("format", ""))' \
    "$SCENE_FILE") || { echo "SCENE_FILE $SCENE_FILE does not read"; exit 2; }
  if [ "$SCENE_FORMAT" = riibotics_isaac_session_v1 ]; then
    case " ${EXTRA_ARGS:-} " in *" --near-capture-redraw "*) ;;
      *) EXTRA_ARGS="${EXTRA_ARGS:+$EXTRA_ARGS }--near-capture-redraw always";; esac
  fi
fi
mkdir -p "$OUT"
export OMNI_KIT_ACCEPT_EULA=YES OMP_NUM_THREADS=2 PYTHONPATH=$ROOT/src
CPU0=$(taskset -cp $$ | awk -F': ' '{print $2}' | cut -d, -f1 | cut -d- -f1)
GYRO_REC=""  # the model by the runner's own hash (GyroModel.load), the layer and its age table by bytes
if [ "$GYRO" = measured ]; then
  GYRO_REC=$("$VENV_PY" -c 'import shlex, sys
from forklift_core.localization.gyro import launcher_record
for k, v in launcher_record(*sys.argv[1:]).items(): print(f"{k}={shlex.quote(v)}")' "$ROOT" "$GYRO_MODEL" "$GYRO_LAYER") \
    || { echo "GYRO: the model or its layer's age table does not read"; exit 2; }
fi
if [ -n "${TOUR:-}" ]; then
  # sim real defects 3.4 (Codex curvature review 1 P2): a tour planned for one half play is never driven with another
  "$VENV_PY" -c 'import sys
sys.path.insert(0, sys.argv[1] + "/tools")
import argparse, numpy as np, survey_tour
p = argparse.ArgumentParser(add_help=False)  # read as the runner reads it: = form, the last one wins
p.add_argument("--steer-half-play-rad", type=float, default=0.0)
run = p.parse_known_args(sys.argv[3].split())[0].steer_half_play_rad
with np.load(sys.argv[2]) as t:
    tour = float(t["steer_half_play_rad"]) if "steer_half_play_rad" in t.files else 0.0
m = survey_tour.half_play_match(tour, {"steer_half_play_rad": run})
sys.exit(0 if m["ok"] else "TOUR planned for half play %s rad, EXTRA_ARGS drive %s rad" % (m["tour_rad"], m["run_rad"]))' \
    "$ROOT" "$TOUR" "${EXTRA_ARGS:-}" || exit 2
fi
{
  printf 'ROOT=%q\nBASE_SCENE=%q\nFORKLIFT_URDF=%q\nVENV_PY=%q\nJOB=%q\nCPU0=%q\n' \
    "$ROOT" "$BASE_SCENE" "$FORKLIFT_URDF" "$VENV_PY" "$JOB" "$CPU0"
  printf 'PORT=%q\nFACTOR=%q\nSEED=%q\nEXTRA_ARGS=%q\n' "${PORT:-8799}" "${FACTOR:-0.4}" "${SEED:-0}" "${EXTRA_ARGS:-}"
  printf 'MAP_PARAMS=%q\n' "$MAP_PARAMS"
  printf 'SPARSE_MIN_RETURNS=%q\n' "$SPARSE_MIN_RETURNS"  # the bridge's sparse-scan gate (SLAM window plan PR-1)
  # a survey maps: the runner's localization arguments stay off whatever the submitting shell exported (console P3)
  printf 'MAP_BUNDLE=\nMAP_START_POSE=\n'
  printf 'START_POSE=\n'  # nor does it relocalize: it starts at the scene's start (B-P2)
  printf 'RELOC_UNATTENDED=\nRELOC_WAIT_S=600\n'  # (read by the console's runner only with START_POSE)
  # the scene as the console runs it: SCENE_FILE (a scene file, e.g. a CT-2 session) or, unset, the factory hall
  printf 'SCENE_FILE=%q\n' "$([ -n "${SCENE_FILE:-}" ] && realpath "$SCENE_FILE")"
  printf 'ENCODER_MODEL=%q\n' "$ENCODER_MODEL"  # the console's runner reads it
  printf 'GYRO=%q\nGYRO_MODEL=%q\nGYRO_LAYER=%q\n' "$GYRO" "$GYRO_MODEL" "$GYRO_LAYER"  # gyro plan v5 A5
  [ -z "$GYRO_REC" ] || printf '%s\n' "$GYRO_REC" | grep -v -e '^GYRO_MODEL=' -e '^GYRO_LAYER='  # + the hashes
  printf 'D7_HOLD=%q\n' "$D7_HOLD"
  # the explorer's run (plan 2026-10-27 A-v6): recorded, read by the probe line below only
  printf 'EXPLORE=%q\nEXPLORE_ZONE=%q\nEXPLORE_TIME_S=%q\nEXPLORE_PATH_M=%q\nEXPLORE_POSE=%q\n' "${EXPLORE:-off}" \
    "${EXPLORE_ZONE:--1.0 7.0 -2.5 2.5}" "${EXPLORE_TIME_S:-2400}" "${EXPLORE_PATH_M:-150}" "${EXPLORE_POSE:-}"
  printf 'FAR_EXPECTED=%q\n' "$FAR_EXPECTED"
  # the G3 scan-step switches stay off in a survey (real-time plan 5.26-5.27): its maps are compared across runs
  printf 'FORKLIFT_GRID_CLEAR_KERNEL=0\nFORKLIFT_SHADOW_KERNEL=0\nLIDAR_CAST=loop\n'
  printf 'RETURN_START=off\nNEAR_END_STAND=off\n'  # ④⑤: the console's runner reads them; a survey keeps both off
  printf 'NEAR_OBSERVE_ARRIVAL=off\n'  # K1: needs the near-end stand on, which a survey keeps off
  printf 'SLAM_CHOICE=%q\n' "mapping (survey epoch)"  # the console's runner shows it (live-default plan 5d)
} > "$OUT/env.sh"

cat > "$OUT/bridge.sh" <<'EOT'
#!/bin/bash
# epoch $1, its directory $2: the console's bridge, writing slam_toolbox's pose graph to bridge/bundle/map at its end
. "$(dirname "$0")/env.sh"
mkdir -p "$2/bridge" "$2/sock"
docker run -d --name "slam_survey_${JOB}_e$1" --network none --cpuset-cpus "$CPU0" --memory 4g --group-add 2000 \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -e SLAM_SERIALIZE=/out/bundle/map -e SLAM_PARAMS="/workspace/$MAP_PARAMS" \
  -e SLAM_SPARSE_MIN_RETURNS="$SPARSE_MIN_RETURNS" \
  -v "$ROOT:/workspace:ro" -v "$2/bridge:/out" -v "$2/sock:/run/slam" \
  forklift/ros2-dev:jazzy bash /workspace/tools/slam_bridge_container.sh /run/slam/slam.sock /out "-0.12,0.0,1.05,0.0" persistent >/dev/null
EOT
cat > "$OUT/stop.sh" <<'EOT'
#!/bin/bash
. "$(dirname "$0")/env.sh"
if [ -n "$(docker ps -aq --filter "name=^slam_survey_${JOB}_e$1\$")" ]; then
  # the bridge ends by itself once the runner closed its socket; then the graph is written (serialize_map up to 300 s)
  # its exit code (the bridge's: 0 only for a clean end) is part of the bundle's finalize check
  timeout 360 docker wait "slam_survey_${JOB}_e$1" > "$(dirname "$0")/epoch_$1/bridge_container_exit" 2>/dev/null
  docker rm -f "slam_survey_${JOB}_e$1" >/dev/null
fi
EOT
cat > "$OUT/runner.sh" <<'EOT'
#!/bin/bash
# epoch $1, its directory $2, the port file $3, the session's map id $4 and survey bundle $5 (with MAP_BUNDLE)
. "$(dirname "$0")/env.sh"
cd "$ROOT"
# the G3 scan-step switches (env.sh): read by the modules at import; an EXTRA_ARGS --lidar-cast comes later and wins
export FORKLIFT_GRID_CLEAR_KERNEL="${FORKLIFT_GRID_CLEAR_KERNEL:-0}" FORKLIFT_SHADOW_KERNEL="${FORKLIFT_SHADOW_KERNEL:-0}"
LOC=()  # SLAM localization plan L7: localize on the survey bundle from the start (unset: online mapping)
[ -n "${MAP_BUNDLE:-}" ] && LOC=(--slam-map-bundle "$5" --expected-map-id "$4")
LAYOUT=(--min-obstacle-height-m 1.15 --prism-colliders --layout factory --grid-planning)
[ -n "${SCENE_FILE:-}" ] && LAYOUT=(--layout scene --scene-file "$SCENE_FILE")
# the SLAM odometry's encoders and the obstacle layer's age table drawn from the same model (the runner refuses a
# reported table for a team-spec model; PR #108's team-spec table)
LAYER=config/obstacle_layer_single.yaml
[ "$ENCODER_MODEL" = reported ] || LAYER=config/obstacle_layer_single_team_spec.yaml
GYRO_ARGS=()  # gyro plan v5 A5: a survey's gyro arm, on the layer with that model's age table (the console: GYRO=off)
if [ "${GYRO:-off}" = measured ]; then
  LAYER=$GYRO_LAYER
  GYRO_ARGS=(--odometry-heading gyro --gyro-model "$GYRO_MODEL")
fi
# the layer latency budget (docs/plans/2026-11-11-layer-latency-budget.md, the lead's decision 2026-11-11): a file kept
# apart from the obstacle-layer one (a survey bundle's shared input); LAYER_BUDGET=off runs without it
LAYER_BUDGET=${LAYER_BUDGET:-config/layer_latency_budget.yaml}
BUDGET=(--layer-latency-budget "$LAYER_BUDGET")
# K1 (env.sh): the near-leg loose arrival narrowed unless off (an EXTRA_ARGS --near-observe-arrival left it off here)
NOA_ARGS=()
[ "${NEAR_OBSERVE_ARRIVAL:-off}" = off ] || NOA_ARGS=(--near-observe-arrival "$NEAR_OBSERVE_ARRIVAL")
[ "$LAYER_BUDGET" = off ] && BUDGET=()
RELOC=()  # B-P2b: placed at START_POSE, the start found on the survey map; the epoch folder holds the estimate
# one word: a pose with a negative x would read as an option (Codex B-P2b review P2)
[ -n "${START_POSE:-}" ] && RELOC=("--start-pose=$START_POSE" --start-relocalize --reloc-dir "$2"
                                  --reloc-operator-timeout-s "$((RELOC_WAIT_S - 60))")
[ -n "${START_POSE:-}" ] && [ "${RELOC_UNATTENDED:-}" = 1 ] && RELOC+=(--reloc-unattended)
[ -n "${START_POSE:-}" ] && RELOC+=(--operator-placed-auto "${F1_AUTONOMY:-block}")  # plan 2026-11-08 2.5
# the repro batch's H0 (diagnostic): placed at START_POSE_KNOWN and known there; one word, as above
[ -n "${START_POSE_KNOWN:-}" ] && RELOC=("--start-pose=$START_POSE_KNOWN" --start-known)
POSE=()  # the unconfirmed position check (plan 2026-11-06-unconfirmed-validation 2); off: as before
[ "${POSE_CHECK:-off}" != off ] && POSE=(--pose-check "$POSE_CHECK")
[ "${POSE_CHECK:-off}" = on ] && POSE+=(--pose-check-bounds "$POSE_CHECK_BOUNDS")
[ -n "${POSE_CHECK_CONTACTS:-}" ] && POSE+=(--pose-check-contacts)
[ -n "${RELOC_INJECT:-}" ] && POSE+=("--reloc-inject=$RELOC_INJECT")  # one word: the kinds hold a space
REQ=()  # scene requirements plan: a profile to compare with and an override reason, both recorded by the runner
[ -n "${REQUIREMENTS_PROFILE:-}" ] && REQ+=(--requirements-profile "$REQUIREMENTS_PROFILE")
[ -n "${SCENE_REQUIREMENTS_OVERRIDE:-}" ] && REQ+=(--scene-requirements-override "$SCENE_REQUIREMENTS_OVERRIDE")
# shellcheck disable=SC2086 -- EXTRA_ARGS is a list of words by design
ARGS=(
  --base-scene "$BASE_SCENE" \
  --pallet-urdf sim/models/epal6_pallet/pallet.urdf --pallet-geometry config/pallet_geometry_epal6.yaml \
  --forklift-urdf "$FORKLIFT_URDF" --settings config/isaac_transport_measured.yaml \
  --delivery-straight-m 1.5 --alignment-straight-m 2.1 --withdrawal-m 0.55 --insertion-reserve-m 0.016 \
  "${LAYOUT[@]}" --fps 60 \
  --use-perception --pallet-prior config/pallet_prior_epal6.yaml --planning-target perception \
  --perception-mount carriage_low_measured --depth-quantize-mm 1 --record-slam --return-home \
  --obstacle-layer "$LAYER" ${BUDGET[@]+"${BUDGET[@]}"} --encoder-model "$ENCODER_MODEL" ${GYRO_ARGS[@]+"${GYRO_ARGS[@]}"} \
  --obstacle-act --seed "$SEED" \
  --slam-feedback "$2/sock/slam.sock" --slam-map-dir "$2/bridge" --slam-noise-seed "$SEED" \
  --d7-planner --d7-docking --d7-reapproach-hold "$D7_HOLD" --far-capture-expected "$FAR_EXPECTED" \
  --tyre-contact "${TYRE_CONTACT:-off}" \
  --live --live-supervised --live-port "$PORT" --live-port-file "$3" \
  --live-factor "$FACTOR" --live-web-root "$ROOT/console/web" --live-epoch "$1" --slam-choice "$SLAM_CHOICE" \
  --lidar-cast "${LIDAR_CAST:-loop}" \
  --return-start-backoff "${RETURN_START:-off}" --near-end-stand "${NEAR_END_STAND:-off}" \
  ${NOA_ARGS[@]+"${NOA_ARGS[@]}"} \
  $EXTRA_ARGS "${LOC[@]}" "${RELOC[@]}" "${POSE[@]}" "${REQ[@]}" \
  --output "$2/run")
if [ -n "${RUNNER_CHECK:-}" ]; then  # the launcher's preflight: these arguments, then the runner's own checks on them
  # an older runner would take --check-args for a Kit argument and start Isaac
  grep -q -- '"--check-args"' "$ROOT/sim/isaac/run_transport.py" \
    || { echo "preflight: $ROOT's runner has no --check-args: refused" >&2; exit 2; }
  echo RUNNER_ARGS
  printf '%s\n' "${ARGS[@]}"
  exec "$VENV_PY" "$ROOT/sim/isaac/run_transport.py" "${ARGS[@]}" --check-args
fi
PIN=()  # the session's CPUs when the launcher split them (env.sh SESSION_CPUS)
[ -n "${SESSION_CPUS:-}" ] && PIN=(taskset -c "$SESSION_CPUS")
exec "${PIN[@]}" "$VENV_PY" "$ROOT/sim/isaac/run_transport.py" "${ARGS[@]}" > "$2/run.log" 2>&1
EOT
chmod +x "$OUT/bridge.sh" "$OUT/stop.sh" "$OUT/runner.sh"
json() { "$VENV_PY" -c 'import json, sys; print(json.dumps(sys.argv[1:]))' "$@"; }
trap 'for c in $(docker ps -aq --filter "name=slam_(survey|readback)_${JOB}"); do docker rm -f "$c" >/dev/null; done' EXIT
echo "host=$(hostname) job=$JOB out=$OUT start $(date -Is)"
# Slurm's TERM ends the supervisor (which ends the runner and the bridge) and the probe: armed before the start, so a
# TERM however early reaches them (deploy/lib/term_relay.sh); the probe runs in the background, since bash holds a
# trapped TERM until a foreground command ends -- the probe waits for the session's end
term_relay_arm
# one epoch: a survey that failed is made again, not continued in a new scene
"$VENV_PY" "$ROOT/tools/live_supervisor.py" --out "$OUT" --port-file "$OUT/live_port.json" --max-epochs 1 \
  --bridge "$(json bash "$OUT/bridge.sh" '{epoch}' '{epoch_dir}')" \
  --bridge-stop "$(json bash "$OUT/stop.sh" '{epoch}')" \
  --bridge-ready "{epoch_dir}/bridge/bridge_ready" --exit-file "{epoch_dir}/run/exit_code" \
  --runner "$(json bash "$OUT/runner.sh" '{epoch}' '{epoch_dir}' '{port_file}')" > "$OUT/supervisor.log" 2>&1 &
term_relay_hold sup
SUP=$!
term_relay_add "$SUP"
if [ "${EXPLORE:-off}" = on ]; then
  # the autonomous survey's explorer (plan 2026-10-27 A-v6, PR-2a): no tour, no mission; EXPLORE_ZONE is the zone in
  # the site frame (the start's rear axle the origin, its heading +x), EXPLORE_TIME_S / EXPLORE_PATH_M its budgets
  read -r -a EZ <<< "${EXPLORE_ZONE:--1.0 7.0 -2.5 2.5}"
  PROBE_SCENARIO=(--scenario explore --explore-zone "${EZ[@]}" --explore-time-s "${EXPLORE_TIME_S:-2400}"
                  --explore-path-m "${EXPLORE_PATH_M:-150}" ${EXPLORE_POSE:+--explore-pose "$EXPLORE_POSE"})
elif [ -n "${TOUR:-}" ]; then
  PROBE_SCENARIO=(--scenario tour --tour-path "$TOUR" --tour-play-warmup-m "${PLAY_WARMUP_M:-0}")
else
  PROBE_SCENARIO=(--scenario cycle --cycle "${CYCLE:-P-1:D-1,P-1:D-0}")
fi
"$VENV_PY" "$ROOT/tools/live_console_probe.py" --port-file "$OUT/live_port.json" --report "$OUT/probe.json" \
  "${PROBE_SCENARIO[@]}" --end-session > "$OUT/probe.log" 2>&1 &
term_relay_hold probe
PROBE=$!
term_relay_add "$PROBE"
term_relay_wait "$PROBE"
prc=$TERM_RELAY_RC
echo "probe exit $prc $(date -Is)"
WD=""
if [ "${EXPLORE:-off}" = on ]; then
  # the explorer's probe ended the session, or could not (a refused or unanswered session_end, a closed socket): the
  # supervisor gets 600 s to finish the epoch, then its own TERM cleanup -- never the job's time limit (Codex PR-2a P2-4)
  ( exec >> "$OUT/explore_watchdog.log" 2>&1 < /dev/null
    sleep 600
    kill -0 "$SUP" 2>/dev/null && { echo "supervisor up 600 s after the probe: TERM $(date -Is)"; kill -TERM "$SUP"; } ) &
  WD=$!
fi
term_relay_wait "$SUP"
[ -n "$WD" ] && { pkill -P "$WD" 2>/dev/null; kill "$WD" 2>/dev/null; }
rc=$TERM_RELAY_RC
echo "supervisor exit $rc $(date -Is)"

# Read the saved graph back in a fresh container: no scan, the /map it makes from the graph alone is the grid.
EP=$OUT/epoch_1
mkdir -p "$OUT/readback"
LOC=$OUT/readback/localization.yaml
cp "$ROOT/$MAP_PARAMS" "$LOC"
sed -i "s/^    mode: .*/    mode: localization\n    map_file_name: \/bundle\/map\n    map_start_pose: [0.0, 0.0, 0.0]/" "$LOC"
if [ -f "$EP/bridge/bundle/map.posegraph" ]; then
  docker run --rm --name "slam_readback_${JOB}" --network none --cpuset-cpus "$CPU0" --memory 4g --group-add 2000 \
    -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$ROOT:/workspace:ro" -v "$EP/bridge/bundle:/bundle:ro" \
    -v "$LOC:/params.yaml:ro" -v "$OUT/readback:/out" \
    forklift/ros2-dev:jazzy bash /workspace/tools/slam_bundle_container.sh /bundle/map /out /params.yaml
  echo "readback exit $? $(date -Is)"
fi
# what can move in the survey's stage (the truck and the carried pallet only, or recorded)
RIGID_FROM=$EP/run/scene.usda RIGID_REF=()
if [ ! -f "$RIGID_FROM" ] && [ -n "${RIGID_RUN:-}" ]; then
  RIGID_FROM=$RIGID_RUN/scene.usda RIGID_REF=(--rigid-reference-run "$RIGID_RUN")
fi
[ -n "$RIGID_FROM" ] && [ -f "$RIGID_FROM" ] && "$VENV_PY" "$ROOT/tools/list_rigid_bodies.py" "$RIGID_FROM" \
  "$OUT/rigid_bodies.json" > "$OUT/rigid_bodies.log" 2>&1
EXPLORE_CHECK=()  # an autonomous survey: its verdict from the probe's report, the scene's walls and the zone (plan 6.6)
[ "${EXPLORE:-off}" = on ] && EXPLORE_CHECK=(--explore-probe "$OUT/probe.json" --scene-file "$SCENE_FILE"
                                            --explore-zone "${EZ[@]}")
"$VENV_PY" "$ROOT/tools/slam_survey_bundle.py" --epoch "$EP" --readback "$OUT/readback" \
  --rigid-bodies "$OUT/rigid_bodies.json" "${RIGID_REF[@]}" --tour-config "${TOUR_CONFIG:-$ROOT/config/slam_survey_tour.yaml}" \
  ${TOUR:+--tour-path "$TOUR" --probe "$OUT/probe.json"} --slam-params "$ROOT/$MAP_PARAMS" \
  --image "$(docker image inspect -f '{{.Id}}' forklift/ros2-dev:jazzy)" \
  ${REFERENCE_RUN:+--reference-run "$REFERENCE_RUN"} "${EXPLORE_CHECK[@]}" \
  --out "$OUT/bundle" --report "$OUT/survey_report.json"
brc=$?
echo "bundle exit $brc $(date -Is)"
if [ "${EXPLORE:-off}" = on ]; then
  # plan 6.6 (PR-2b): an autonomous survey's exit is its own verdict -- the probe and the supervisor ended cleanly,
  # the bundle was written and explore_check passed; report.ok (coverage, moving: tour and mission inputs) is recorded
  # beside it, its meaning unchanged
  ec=$("$VENV_PY" -c 'import json, sys
r = json.load(open(sys.argv[1]))
print("pass" if r.get("bundle_written") and (r.get("explore_check") or {}).get("ok") else "fail")' \
    "$OUT/survey_report.json" 2>/dev/null || echo fail)
  echo "explore check $ec $(date -Is)"
  [ "$prc" -ne 0 ] && exit "$prc"
  [ "$rc" -ne 0 ] && exit "$rc"
  [ "$ec" = pass ] && exit 0
  exit 1
fi
[ "$rc" -eq 0 ] && exit "$brc"
exit "$rc"
