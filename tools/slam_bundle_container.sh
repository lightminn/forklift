#!/bin/bash
# Inside forklift/ros2-dev:jazzy, after a survey epoch (SLAM localization plan docs/plans/2026-10-20-slam-localization-session.md
# L2, S2): read the saved pose graph back in a fresh container.
#   1. slam_graph_dump (built here) writes the graph's nodes (corrected base poses by scan stamp), its vertex and edge
#      counts and the grid karto makes from it;
#   2. slam_toolbox loads the graph in localization mode, no scan sent, and slam_map_grab keeps the /map it publishes
#      from that graph alone -- the bundle's grid.
# Usage: slam_bundle_container.sh <bundle prefix> <output_dir> <localization params>
set +u
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH=/workspace/ros2/src/forklift_ros:/workspace/src:${PYTHONPATH}
PREFIX=$1; OUT=$2; PARAMS=$3
mkdir -p "$OUT/dump" /tmp/build
# SLAM_PASS_ID=<token> (environment): this read-back's pass, beside the hashes of what it loaded (real survey build)
[ -n "${SLAM_PASS_ID:-}" ] && printf '%s\n' "$SLAM_PASS_ID" > "$OUT/pass_id"
dpkg-query -W -f '${Version}\n' ros-jazzy-slam-toolbox > "$OUT/slam_toolbox_version.txt" 2>&1
# SLAM_GRAPH_DUMP=<path>: a dumper built before (used as it is when executable, else built there once) -- a caller
# that keeps it between runs (keyed by the source and the image) does not compile it on every build; unset: built
# in /tmp for this run
DUMP=${SLAM_GRAPH_DUMP:-/tmp/build/slam_graph_dump}
if [ ! -x "$DUMP" ]; then
  mkdir -p "$(dirname "$DUMP")"
  # a name of its own (two first runs may build at once: each links its own file, the rename is atomic)
  TMP=$(mktemp "$DUMP.XXXXXXXX") || exit 4
  INC=$(for d in /opt/ros/jazzy/include/*/; do printf -- '-I%s ' "$d"; done)
  # shellcheck disable=SC2086 -- INC is a list of flags
  g++ -std=c++17 -O2 -I/opt/ros/jazzy/include $INC -I/usr/include/eigen3 /workspace/tools/slam_graph_dump.cpp \
    -o "$TMP" -L/opt/ros/jazzy/lib -Wl,-rpath,/opt/ros/jazzy/lib -lkartoSlamToolbox \
    -lboost_serialization -lboost_system -lboost_thread -ltbb > "$OUT/dump_build.log" 2>&1 \
    && chmod 755 "$TMP" && mv -f "$TMP" "$DUMP" || { rm -f "$TMP"; exit 4; }
else
  echo "prebuilt $DUMP" > "$OUT/dump_build.log"
fi
# the grid parameters slam_toolbox's /map uses (resolution, min_pass_through, occupancy_threshold)
read -r RES PASS THRESH < <(python3 - "$PARAMS" <<'EOF'
import sys, yaml
p = yaml.safe_load(open(sys.argv[1]))["slam_toolbox"]["ros__parameters"]
print(p["resolution"], p["min_pass_through"], p["occupancy_threshold"])
EOF
)
# the graph files read here, by hash: the bundle checks they are the files it copies (Codex C2c review 2 P2)
sha256sum "$PREFIX.posegraph" "$PREFIX.data" > "$OUT/input_sha256.txt" || exit 5
"$DUMP" "$PREFIX" "$OUT/dump" "$RES" "$PASS" "$THRESH" > "$OUT/dump.log" 2>&1 || exit 5
# the dump as the dumper left it, by hash: the bundle and the erase check read these bytes (C3c-2 Codex round 3 P2)
sha256sum "$OUT/dump/nodes.csv" "$OUT/dump/graph.json" "$OUT/dump/grid.u8" > "$OUT/dump_sha256.txt" || exit 5
ros2 launch slam_toolbox localization_launch.py slam_params_file:="$PARAMS" use_sim_time:=true autostart:=true \
  > "$OUT/slam_toolbox.log" 2>&1 &
SLAM=$!
python3 -m forklift_ros.slam_map_grab --ros-args -p output_dir:="$OUT" -p timeout_s:=120.0 > "$OUT/map_grab.log" 2>&1
STATUS=$?
kill $SLAM 2>/dev/null
wait $SLAM 2>/dev/null
exit $STATUS
