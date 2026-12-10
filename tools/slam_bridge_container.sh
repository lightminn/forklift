#!/bin/bash
# Inside forklift/ros2-dev:jazzy: slam_toolbox (online sync, lifecycle autostart)
# plus forklift_ros isaac_slam_bridge, both on a localhost-only DDS.
# Usage: slam_bridge_container.sh <socket_path> <output_dir> <laser x,y,z,yaw> [persistent]
# persistent: a live session left up for hours keeps no map or reply record in memory (persistent console plan D8b)
# SLAM_SERIALIZE=<prefix> (environment): once the bridge has ended -- the runner closed its socket, so no scan is
# sent or being processed -- slam_toolbox writes its pose graph to <prefix>.posegraph/.data before it is stopped
# (a survey epoch, docs/plans/2026-10-20-slam-localization-session.md L2)
# SLAM_PARAMS=<yaml> (environment): the mapping params, the online config when unset (a survey epoch passes its own)
# SLAM_KEYFRAME_GATE=<live|every> (environment): the bridge's keyframe_gate, its own default when unset (the real
# survey build passes every: it chooses the keyframes itself, docs/plans/2026-12-03-real-survey-map.md 2.2-4)
# SLAM_SPARSE_MIN_RETURNS=<count> (environment): the bridge's sparse_min_returns (its own default 0 = off when unset or
# empty); the Riibotics launcher passes 150 for MODE=slam on conveyor / conveyor_raised (lead decision 2026-12-05)
# SLAM_MAP_BUNDLE=<folder> SLAM_EXPECTED_MAP_ID=<hex> SLAM_MAP_START_POSE=<x,y,yaw> (environment): localization on a
# survey bundle (SLAM localization plan L3, L4) instead of mapping
# SLAM_PASS_ID=<token> (environment): written to <output_dir>/pass_id -- the real survey build checks the graph it
# bundles was written by this pass's container (Codex C2c review 3 P2)
# (docs/plans/2026-10-04-online-slam-closed-loop.md)
set +u
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH=/workspace/ros2/src/forklift_ros:/workspace/src:${PYTHONPATH}
SOCKET=$1; OUT=$2; LASER=$3
PERSIST=false
[ "$4" = persistent ] && PERSIST=true
# Thresholds 0: slam_toolbox answers every scan; the bridge sends keyframes only (plan v3.4).
PARAMS=${SLAM_PARAMS:-/workspace/ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml}
mkdir -p "$OUT"
[ -n "${SLAM_PASS_ID:-}" ] && printf '%s\n' "$SLAM_PASS_ID" > "$OUT/pass_id"
LOC_ARGS=()
GATE_ARGS=()
[ -n "${SLAM_KEYFRAME_GATE:-}" ] && GATE_ARGS=(-p keyframe_gate:="$SLAM_KEYFRAME_GATE")
SPIN_ARGS=()
[ -n "${SLAM_SPIN_GUARD:-}" ] && SPIN_ARGS=(-p "spin_guard:=$([ "$SLAM_SPIN_GUARD" = on ] && echo true || echo false)")  # plan 2026-12-10-insert-depth 3b; ROS reads on/off as booleans
SPARSE_ARGS=()
[ -n "${SLAM_SPARSE_MIN_RETURNS:-}" ] && SPARSE_ARGS=(-p sparse_min_returns:="$SLAM_SPARSE_MIN_RETURNS")
SLAM=""
if [ -n "${SLAM_MAP_BUNDLE:-}" ]; then
  # SLAM localization plan L3/L4: the survey bundle (a mounted folder), the session's map id and the start pose
  # (map <- base_link, "x,y,yaw"). The mapping params with the localization keys and the adopted S1 variant (3/3,
  # no loop closure); an unusable bundle starts no slam_toolbox -- the bridge answers the first scan with the reason.
  : "${SLAM_EXPECTED_MAP_ID:?the session map id}" "${SLAM_MAP_START_POSE:?the start pose x,y,yaw}"
  # every value a float (tools/ros_float_list.py: rclpy refuses a list mixing integers and floats); a value that is
  # not a number stays as given and fails as before, its reason in pose_list.log
  POSE_LIST=$(python3 /workspace/tools/ros_float_list.py 3 "$SLAM_MAP_START_POSE" 2>"$OUT/pose_list.log") \
    || POSE_LIST=$SLAM_MAP_START_POSE
  LOC_ARGS=(-p localization_bundle:="$SLAM_MAP_BUNDLE" -p expected_map_id:="$SLAM_EXPECTED_MAP_ID"
            -p "map_start_pose:=[$POSE_LIST]")
  if python3 /workspace/tools/slam_localization_params.py "$PARAMS" "$OUT/localization_params.yaml" \
       "$SLAM_MAP_BUNDLE" "$SLAM_EXPECTED_MAP_ID" "$SLAM_MAP_START_POSE" > "$OUT/bundle_check.log" 2>&1; then
    ros2 launch slam_toolbox localization_launch.py slam_params_file:="$OUT/localization_params.yaml" \
      use_sim_time:=true autostart:=true > "$OUT/slam_toolbox.log" 2>&1 &
    SLAM=$!
  fi
else
  ros2 launch slam_toolbox online_sync_launch.py \
    slam_params_file:="$PARAMS" \
    use_sim_time:=true autostart:=true > "$OUT/slam_toolbox.log" 2>&1 &
  SLAM=$!
fi
python3 -m forklift_ros.isaac_slam_bridge --ros-args \
  -p socket_path:="$SOCKET" -p output_dir:="$OUT" -p "laser_xyz_yaw:=[$LASER]" -p persistent:=$PERSIST \
  "${LOC_ARGS[@]}" "${GATE_ARGS[@]}" "${SPARSE_ARGS[@]}" "${SPIN_ARGS[@]}" > "$OUT/bridge.log" 2>&1
STATUS=$?
if [ -n "${SLAM_SERIALIZE:-}" ]; then
  mkdir -p "$(dirname "$SLAM_SERIALIZE")"
  timeout 300 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$SLAM_SERIALIZE'}" > "$OUT/serialize.log" 2>&1
  echo "serialize exit $?" >> "$OUT/serialize.log"
fi
[ -n "$SLAM" ] && kill $SLAM 2>/dev/null
[ -n "$SLAM" ] && wait $SLAM 2>/dev/null
exit $STATUS
