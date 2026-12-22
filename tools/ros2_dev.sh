#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo_root="$(cd -- "${script_dir}/.." && pwd -P)"
image="${FORKLIFT_ROS2_IMAGE:-forklift/ros2-dev:jazzy}"
image_id=""  # set once the image is resolved to its ID (never taken from the environment)
host_uid="$(id -u)"
host_gid="$(id -g)"

docker_args=(
    run
    --rm
    --init
    --interactive
    --network bridge
    --cap-drop ALL
    --security-opt no-new-privileges
    --user "${host_uid}:${host_gid}"
    --workdir /workspace
    --mount "type=bind,src=${repo_root},dst=/workspace"
    --env HOME=/tmp/forklift-home
    --tmpfs "/tmp/forklift-home:rw,nosuid,nodev,size=64m,uid=${host_uid},gid=${host_gid},mode=0700"
)

# Bring-up 7a (docs/design/2026-11-12-real-scan-obstacle-layer.md 1.5): the A2M12 driver and the scan adapter, with
# only that device and the scan socket's folder passed in. The host binds the socket (tools/scan_check.py or the bridge).
if [[ "${1:-}" == "scan-a2m12" ]]; then
    device="${2:-}"
    sock_dir="${3:-/tmp/forklift-scan}"
    if [[ -z "${device}" || ! -e "${device}" ]]; then
        echo "usage: tools/ros2_dev.sh scan-a2m12 <device, e.g. /dev/ttyUSB0> [socket folder, /tmp/forklift-scan]" >&2
        echo "no such device: '${device}'" >&2
        exit 2
    fi
    mkdir -p -m 700 "${sock_dir}"  # made here: ours alone, whatever the umask (tools/scan_service.py make_scan_dir)
    # the image config/real/lidar.yaml scan_image names for this machine (7a-3 plan 5: the one place it is written)
    case "$(uname -m)" in
        x86_64) arch=amd64 ;;
        aarch64 | arm64) arch=arm64 ;;
        *) echo "no scan image for $(uname -m)" >&2; exit 2 ;;
    esac
    if [[ -n "${FORKLIFT_ROS2_SCAN_IMAGE:-}" ]]; then
        image="${FORKLIFT_ROS2_SCAN_IMAGE}"
    elif ! image="$(python3 "${repo_root}/tools/scan_image.py" configured --arch "${arch}")"; then
        exit 2
    fi
    if [[ -n "${FORKLIFT_ROS2_SCAN_IMAGE:-}" ]]; then
        echo "scan image overridden by FORKLIFT_ROS2_SCAN_IMAGE: ${image}" >&2
    fi
    # the image that runs, by ID (7a-3 plan 3: a timing bound is tied to the image ID, never to a tag)
    if ! image_id="$(docker image inspect --format '{{.Id}}' "${image}" 2>/dev/null)" || [[ -z "${image_id}" ]]; then
        echo "no scan image '${image}' here (docker load it first)" >&2
        exit 2
    fi
    image_tag="${image}"
    image="${image_id}"  # run what was inspected: a tag moved in between never runs under the recorded ID
    # this run's id: the node stamps it into every v2 scan (patch 0002), the adapter drops any other run's. Its first
    # digit is a-f, so the ROS parameter parser never reads it as a number (an all-digit id would be an integer)
    if [[ -n "${FORKLIFT_SCAN_RUN_ID:-}" ]]; then
        # the scan service's wrapper decides it (④a Task 3) and checks both adapters' status files against it
        if ! [[ "${FORKLIFT_SCAN_RUN_ID}" =~ ^[a-f][0-9a-f]{7,31}$ ]]; then
            echo "FORKLIFT_SCAN_RUN_ID must be 8-32 lowercase hex starting a-f, not '${FORKLIFT_SCAN_RUN_ID}'" >&2
            exit 2
        fi
        run_id="${FORKLIFT_SCAN_RUN_ID}"
    else
        run_id="$(od -An -N8 -tx1 /dev/urandom | tr -d ' \n')"
        run_id="$(printf '%x' $(( 10 + 0x${run_id:0:2} % 6 )))${run_id:1}"
    fi
    # the LiDAR's USB adapter as udev names it and this host (④a Task 2): vendor:product:serial, or
    # vendor:product:path=<ID_PATH> -- the port -- when the adapter has no serial or the device is given by its
    # /dev/serial/by-path link (two adapters with one serial); empty when udev cannot say (lidar_cfg.USB_FACT)
    # the node the link names, resolved once (Codex ④a impl round 1 P1, round 2 P2): docker's --device is
    # host:container[:perms] and a by-path name holds colons; udev is asked about the same node, so a link that moves
    # in between cannot pair one adapter's facts with another's scans. by-path is judged from the link's own name
    dev_node="$(readlink -f -- "${device}")"
    usb_id=""
    if command -v udevadm >/dev/null 2>&1; then
        props="$(udevadm info --query=property --name="${dev_node}" 2>/dev/null || true)"
        vid="$(sed -n 's/^ID_VENDOR_ID=//p' <<<"${props}")"
        pid="$(sed -n 's/^ID_MODEL_ID=//p' <<<"${props}")"
        serial="$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"${props}")"
        port="$(sed -n 's/^ID_PATH=//p' <<<"${props}")"
        [[ "${port}" =~ ^[A-Za-z0-9._:+-]+$ ]] || port=""
        [[ "${serial}" =~ ^[A-Za-z0-9._-]+$ ]] || serial=""
        if [[ "${vid}" =~ ^[0-9a-f]{4}$ && "${pid}" =~ ^[0-9a-f]{4}$ ]]; then
            if [[ -n "${port}" && ( -z "${serial}" || "${device}" == */serial/by-path/* ) ]]; then
                usb_id="${vid}:${pid}:path=${port}"
            elif [[ -n "${serial}" && "${device}" != */serial/by-path/* ]]; then
                # a by-path name was chosen because the serial does not tell the adapters apart: no port, no fact
                usb_id="${vid}:${pid}:${serial}"
            fi
        fi
    fi
    host_name="$(hostname)"
    echo "scan run ${run_id}: image ${image_tag} id ${image_id}, usb ${usb_id:-unknown}, host ${host_name}" >&2
    docker_args+=(
        --device "${dev_node}:${dev_node}"
        --group-add "$(stat -c %g "${dev_node}")"  # the device's own group, not a by-id link's
        --mount "type=bind,src=${sock_dir},dst=/run/forklift-scan"
    )
    driver="ros2 run sllidar_ros2 sllidar_node --ros-args -p serial_port:=${dev_node} -p serial_baudrate:=256000"
    # the scan mode lidar.yaml names (2026-12-07 plan 2: one place; the hardware-day switch is scan_image.py set-scan-mode)
    if ! mode_line="$(python3 "${repo_root}/tools/scan_image.py" scan-mode --sha)"; then
        exit 2
    fi
    read -r scan_mode lidar_sha <<<"${mode_line}"
    [[ "${scan_mode}" =~ ^[A-Za-z]+$ && "${lidar_sha}" =~ ^[0-9a-f]{64}$ ]] || { echo "bad scan-mode line" >&2; exit 2; }
    echo "scan mode ${scan_mode} (config/real/lidar.yaml scan_mode, sha256 ${lidar_sha})" >&2
    # this start's mode and the lidar.yaml bytes it came from (Codex impl r3 P2-1: scan_service_mode.sh binds them),
    # under a name no socket can take (socket names start with a letter or digit -- r4 P2-1). A record that cannot be
    # written is a warning: the driver starts all the same, and the service's mode check then has no verdict (r4 P3)
    if ! { printf '{"run_id": "%s", "scan_mode": "%s", "lidar_sha256": "%s"}\n' "${run_id}" "${scan_mode}" \
            "${lidar_sha}" > "${sock_dir}/._scan_launch.json.$$" \
            && mv -f "${sock_dir}/._scan_launch.json.$$" "${sock_dir}/_scan_launch.json"; }; then
        rm -f "${sock_dir}/._scan_launch.json.$$" || true
        echo "warning: ${sock_dir}/_scan_launch.json not written (the service mode check will give no verdict)" >&2
    fi
    driver+=" -p frame_id:=laser -p angle_compensate:=true -p scan_mode:=${scan_mode} -r scan:=/sensors/lidar/scan_raw"
    driver+=" -r scan_sdk:=/sensors/lidar/scan_raw_sdk"  # forklift patch 0001 (PR 7a-2)
    driver+=" -r scan_sdk_info:=/sensors/lidar/scan_sdk_info -p forklift_run_id:=${run_id}"  # patch 0002 (7a-3)
    # bench only (7a-2 timetable 1): hold each read scan this long before publishing it
    delay_ms="${FORKLIFT_SDK_PUBLISH_DELAY_MS:-0}"
    if ! [[ "${delay_ms}" =~ ^[0-9]{1,4}$ ]] || (( 10#${delay_ms} > 1000 )); then
        echo "FORKLIFT_SDK_PUBLISH_DELAY_MS must be 0-1000, not '${delay_ms}'" >&2
        exit 2
    fi
    delay_ms=$(( 10#${delay_ms} ))  # decimal, one value for the check, the argument and the log (0100 is 100)
    if (( delay_ms > 0 )); then
        driver+=" -p publish_delay_ms:=${delay_ms}"
        echo "bench: each scan held ${delay_ms} ms before it is published" >&2
    fi
    # bench only (7a-3 plan 4 (a)): patch 0002's receive-thread record, into a host folder of this run's own
    if [[ -n "${FORKLIFT_SDK_RX_LOG_DIR:-}" ]]; then
        mkdir -p "${FORKLIFT_SDK_RX_LOG_DIR}"
        docker_args+=(
            --mount "type=bind,src=$(cd -- "${FORKLIFT_SDK_RX_LOG_DIR}" && pwd -P),dst=/run/forklift-sdk-log"
            --env "FORKLIFT_SDK_RX_LOG=/run/forklift-sdk-log/sdk_rx_${run_id}.log"
        )
        echo "bench: SDK receive record ${FORKLIFT_SDK_RX_LOG_DIR}/sdk_rx_${run_id}.log" >&2
    fi
    # FORKLIFT_SCAN_SOURCE=sdk: the adapter reads the patched node's first-sample-stamped topic (the observe run and
    # the layer need it); raw (the default) keeps the teleop bridge's call-start stamps as they were
    adapter="python3 ros2/src/forklift_ros/forklift_ros/real_scan_adapter.py --socket /run/forklift-scan/scan.sock"
    source="${FORKLIFT_SCAN_SOURCE:-raw}"
    if [[ "${source}" != "raw" && "${source}" != "sdk" ]]; then
        echo "FORKLIFT_SCAN_SOURCE must be raw or sdk, not '${source}'" >&2
        exit 2
    fi
    adapter+=" --source ${source}"
    if [[ "${source}" == "raw" ]]; then
        adapter+=" --status-run-id ${run_id}"  # the status file only: raw frames keep their call-start form
    fi
    # the source facts every v2 frame carries (the host compares them with lidar.yaml timing.applies_to)
    sdk_facts=" --run-id ${run_id} --image-id $(printf '%q' "${image_id}") --host $(printf '%q' "${host_name}")"
    if [[ -n "${usb_id}" ]]; then
        sdk_facts+=" --usb-id $(printf '%q' "${usb_id}")"
    fi
    if [[ "${source}" == "sdk" ]]; then
        adapter+="${sdk_facts}"
    fi
    # FORKLIFT_SURVEY_SOCKET=<name> (real survey plan 2.1): a second adapter on the same driver, always the SDK topic
    # with this run's own facts (another run id would drop every v2 frame), sending to <socket folder>/<name> -- the
    # teleop bridge's --survey-socket records its frames raw. The first adapter (the floor permission's) is unchanged.
    survey_adapter=""
    if [[ -n "${FORKLIFT_SURVEY_SOCKET:-}" ]]; then
        if ! [[ "${FORKLIFT_SURVEY_SOCKET}" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]{0,62}$ ]] \
                || [[ "${FORKLIFT_SURVEY_SOCKET}" == "scan.sock" ]]; then
            echo "FORKLIFT_SURVEY_SOCKET must be a plain file name other than scan.sock, not '${FORKLIFT_SURVEY_SOCKET}'" >&2
            exit 2
        fi
        survey_adapter="python3 ros2/src/forklift_ros/forklift_ros/real_scan_adapter.py"
        survey_adapter+=" --socket /run/forklift-scan/${FORKLIFT_SURVEY_SOCKET} --source sdk${sdk_facts}"
        survey_adapter+=" --ros-args -r __node:=real_scan_adapter_survey"
        survey_adapter+=" & "
        echo "survey: a second adapter (sdk) to ${sock_dir}/${FORKLIFT_SURVEY_SOCKET}" >&2
    fi
    # the driver in the background of this shell (sourced here first), the adapter in front; on exit the whole
    # process group goes (ros2 run's node is its child)
    set -- bash -c "source /opt/sllidar_ws/install/setup.bash || exit 1; trap 'kill 0' EXIT; ${driver} & ${survey_adapter}${adapter}"
fi

if [[ -n "${FORKLIFT_DOCKER_NAME:-}" ]]; then
    docker_args+=(--name "${FORKLIFT_DOCKER_NAME}")  # so a caller can stop the container by name (tools/hwday)
fi

# The D435i device lock (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1): the host's lock folder at the path
# sensors/device_lock.py reads, with its .host marker (machine id / boot id, published here when absent, as the host's
# first entry point would: written aside and linked, so it appears whole or not at all) passed as FORKLIFT_HOST_ID -- a
# container process then locks the host's own file, and one given another folder or id is refused
# (camera_lock_dir_unbound). A marker that does not name this host (another's, or empty) stops the launcher. The root
# is fixed: the host's processes read /run/user, so the container must see that folder and no other.
lock_run_root="/run/user"
if [[ -d "${lock_run_root}/${host_uid}" ]]; then
    lock_dir="${lock_run_root}/${host_uid}/forklift-locks"
    mkdir -p -m 700 "${lock_dir}"
    this_host="$(cat /etc/machine-id 2>/dev/null || echo unknown)"
    this_host="${this_host//[[:space:]]/}/$(cat /proc/sys/kernel/random/boot_id 2>/dev/null || echo unknown)"
    this_host="${this_host//[[:space:]]/}"
    if [[ ! -e "${lock_dir}/.host" ]]; then
        marker_tmp="$(mktemp "${lock_dir}/.host.XXXXXX")"
        printf '%s' "${this_host}" > "${marker_tmp}"
        ln "${marker_tmp}" "${lock_dir}/.host" 2>/dev/null || true  # another got there first: checked below
        rm -f "${marker_tmp}"
    fi
    marker="$(cat "${lock_dir}/.host" 2>/dev/null || true)"
    if [[ "${marker}" != "${this_host}" ]]; then
        echo "ros2_dev.sh: camera_lock_dir_unbound: ${lock_dir}/.host says '${marker}', this host is '${this_host}'" >&2
        exit 2
    fi
    docker_args+=(
        --mount "type=bind,src=${lock_dir},dst=/run/user/${host_uid}/forklift-locks"
        --env "FORKLIFT_HOST_ID=${marker}"
    )
fi

# The image that runs, by its ID, and the same ID handed in as FORKLIFT_IMAGE_ID: a D435i capture's fingerprint names
# the image (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1), so the ID recorded must be the image executed --
# a tag moved between the inspect and the run never runs under it (the scan path above already resolved its ID)
if [[ -z "${image_id:-}" ]]; then
    if ! image_id="$(docker image inspect --format '{{.Id}}' "${image}" 2>/dev/null)" || [[ -z "${image_id}" ]]; then
        echo "ros2_dev.sh: no image '${image}' here (build or docker load it first)" >&2
        exit 2
    fi
    image="${image_id}"
fi
docker_args+=(--env "FORKLIFT_IMAGE_ID=${image_id}")

if [[ -t 0 && -t 1 ]]; then
    docker_args+=(--tty)
fi

if (( $# == 0 )); then
    set -- bash
fi

exec docker "${docker_args[@]}" "${image}" "$@"
