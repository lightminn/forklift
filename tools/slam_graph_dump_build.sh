#!/bin/bash
# The read-back's slam_graph_dump: its cache key and its one compile line, shared by the real survey runner
# (deploy/survey/real_survey_build.sh: key), the read-back container (tools/slam_bundle_container.sh: build) and the
# Jetson prebuild (tools/slam_graph_dump_prebuild.sh: both) -- docs/plans/2026-12-07-jetson-survey-runtime.md 2.3.
#   slam_graph_dump_build.sh key <slam_graph_dump.cpp> <image id>   (host) the first 16 hex of sha256(cpp bytes + id)
#   slam_graph_dump_build.sh build <dump path> <log>                 (inside the ROS image) compile to <dump path>;
#       a name of its own then an atomic rename (two first runs may build at once); exit 4 on a failed compile
set -u
case "${1:-}" in
  key)
    [ $# -eq 3 ] && [ -f "$2" ] && [ -n "$3" ] || { echo "usage: $0 key <cpp> <image id>" >&2; exit 2; }
    set -o pipefail
    cat "$2" <(printf '%s' "$3") | sha256sum | cut -c1-16 ;;
  build)
    [ $# -eq 3 ] || { echo "usage: $0 build <dump path> <log>" >&2; exit 2; }
    DUMP=$2; LOG=$3
    mkdir -p "$(dirname "$DUMP")" || exit 4
    TMP=$(mktemp "$DUMP.XXXXXXXX") || exit 4
    INC=$(for d in /opt/ros/jazzy/include/*/; do printf -- '-I%s ' "$d"; done)
    SRC=${SLAM_GRAPH_DUMP_SRC:-/workspace/tools/slam_graph_dump.cpp}
    # shellcheck disable=SC2086 -- INC is a list of flags
    g++ -std=c++17 -O2 -I/opt/ros/jazzy/include $INC -I/usr/include/eigen3 "$SRC" \
      -o "$TMP" -L/opt/ros/jazzy/lib -Wl,-rpath,/opt/ros/jazzy/lib -lkartoSlamToolbox \
      -lboost_serialization -lboost_system -lboost_thread -ltbb > "$LOG" 2>&1 \
      && chmod 755 "$TMP" && mv -f "$TMP" "$DUMP" || { rm -f "$TMP"; exit 4; } ;;
  *) echo "usage: $0 key|build ..." >&2; exit 2 ;;
esac
