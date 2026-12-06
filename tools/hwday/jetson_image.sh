# Sourced by jetson_lib.sh (bash): the arm64 scan image on the Jetson (docs/plans/2026-12-07-jetson-survey-runtime.md
# 2.2). Ready = the scan tag present AND the base tag at deploy/ros2/scan_image_base.txt's ID (the survey build and the
# operating launcher run on the base); checked before a load (a wrong base is not "already loaded") and after it (an
# old one-tag archive leaves the base missing). Every remote docker call names the local daemon the launcher uses: an
# exported DOCKER_HOST does not travel through jssh. Needs jssh (jetson_lib.sh).
JDOCKER="unix:///var/run/docker.sock"
# jscan_image_ready IMG BASE BASE_ID
jscan_image_ready() {
  jssh "docker -H $JDOCKER image inspect $1 >/dev/null 2>&1" || return 1
  local id
  id="$(jssh "docker -H $JDOCKER image inspect -f '{{.Id}}' $2" 2>/dev/null)" || return 1
  [[ "$id" == "$3" ]]
}
# jload_scan_image IMG TARBALL BASE BASE_ID: 0 ready (loaded now or before), 1 not
jload_scan_image() {
  if jscan_image_ready "$1" "$3" "$4"; then echo "already loaded"; return 0; fi
  [[ -e "$2" ]] || { echo "no $2 on this laptop (tools/scan_image_save_arm64.sh writes it)"; return 1; }
  if jssh 'command -v zstd >/dev/null'; then
    jssh "set -o pipefail; zstd -dc | docker -H $JDOCKER load" < "$2" || { echo "load failed"; return 1; }
  else
    ( set -o pipefail; zstd -dc "$2" | jssh "docker -H $JDOCKER load" ) || { echo "load failed"; return 1; }
  fi
  jscan_image_ready "$1" "$3" "$4" && return 0
  echo "after the load $1 is missing or $3 is not $4 (an old one-tag archive? repack with tools/scan_image_save_arm64.sh)"
  return 1
}
