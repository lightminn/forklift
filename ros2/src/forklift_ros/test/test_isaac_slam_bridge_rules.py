"""The bridge's reply-status rule without ROS (plan v3 warm-up)."""

import importlib.util
import sys
import types
from pathlib import Path


def _rules():
    # Import only the rule class: stub the ROS modules the file imports.
    for name in (
        "rclpy", "rclpy.node", "rclpy.executors", "rclpy.qos", "rclpy.callback_groups", "builtin_interfaces.msg",
        "geometry_msgs.msg", "nav_msgs.msg", "rosgraph_msgs.msg", "sensor_msgs.msg", "tf2_msgs.msg",
    ):
        module = types.ModuleType(name)
        for attr in ("Node", "MultiThreadedExecutor", "DurabilityPolicy", "QoSProfile", "ReliabilityPolicy",
                     "Time", "PoseWithCovarianceStamped", "TransformStamped", "OccupancyGrid", "Odometry",
                     "Clock", "LaserScan", "TFMessage", "MutuallyExclusiveCallbackGroup"):
            setattr(module, attr, type(attr, (), {}))
        sys.modules.setdefault(name, module)
    path = Path(__file__).resolve().parents[1] / "forklift_ros/isaac_slam_bridge.py"
    spec = importlib.util.spec_from_file_location("bridge_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_bridge_sends_keyframes_to_a_thresholds_zero_slam_toolbox():
    """Plan v3.4: the gate is the bridge's; slam_toolbox answers every scan sent."""
    module = _rules()
    assert not hasattr(module, "WarmupState")
    assert module.slam_link.KeyframeGate().min_interval_ns == 500_000_000
    import yaml

    config = Path(__file__).resolve().parents[2] / (
        "forklift_bringup/config/slam_toolbox_isaac_online.yaml"
    )
    params = yaml.safe_load(config.read_text())["slam_toolbox"]["ros__parameters"]
    assert params["minimum_travel_distance"] == 0.0
    assert params["minimum_travel_heading"] == 0.0
    assert params["minimum_time_interval"] == 0.0


def test_online_loop_search_is_the_slam_link_mitigation():
    # docs/plans/2026-10-25-slam-link-failed.md 6.2: R4 + R5 + R7, a temporary mitigation (the keyframe cost still grows
    # about 1/8 as fast as before, not a fix); karto needs the smear at least half the loop search resolution
    import yaml

    config = Path(__file__).resolve().parents[2] / "forklift_bringup/config/slam_toolbox_isaac_online.yaml"
    params = yaml.safe_load(config.read_text())["slam_toolbox"]["ros__parameters"]
    assert params["loop_search_space_dimension"] == 4.0
    assert params["loop_search_space_resolution"] == 0.10
    assert params["loop_search_space_smear_deviation"] == 0.05
    assert params["loop_search_maximum_distance"] == 1.5
    assert params["loop_search_space_smear_deviation"] >= params["loop_search_space_resolution"] / 2
    assert params["do_loop_closing"] is True


def _grid(value=0, shape=(40, 50)):
    import numpy as np

    return np.full(shape, value, dtype=np.int8)


def _add(store, data, *, stamp_ns=1, after=0, origin=(0.0, 0.0, 0.0), frame_id="map"):
    store.add(stamp_ns=stamp_ns, resolution_m=0.05, width=data.shape[1], height=data.shape[0], origin=list(origin),
              data=data, after_scan_id=after, received_wall_s=float(stamp_ns), frame_id=frame_id)


def test_a_batch_bridge_keeps_every_map_and_saves_them_as_before(tmp_path):
    import json

    import numpy as np

    store = _rules().MapStore(tmp_path, persistent=False)
    _add(store, _grid(0), stamp_ns=1)
    _add(store, _grid(0), stamp_ns=2)
    store.save()
    maps = json.loads((tmp_path / "maps.json").read_text())
    assert [m["index"] for m in maps] == [0, 1]
    with np.load(tmp_path / "maps.npz") as arrays:
        assert sorted(arrays.files) == ["map_0000", "map_0001"]
    with np.load(tmp_path / "latest_map.npz") as latest:
        assert int(latest["index"]) == 1 and int(latest["stamp_ns"]) == 2


def test_a_persistent_bridge_keeps_no_map_in_memory_and_a_repeat_costs_nothing(tmp_path):
    """Plan D8b: slam_toolbox publishes the map every second; a session left standing got the same grid again each
    time and kept them all (10.6 MB a minute). A repeat bumps a count; a changed map goes to disk."""
    import json

    import numpy as np

    store = _rules().MapStore(tmp_path, persistent=True)
    for k in range(100):
        _add(store, _grid(0), stamp_ns=k + 1, after=3)
    _add(store, _grid(100), stamp_ns=200, after=9)  # the truck moved: a new map
    _add(store, _grid(100), stamp_ns=201, after=9)
    assert store.map_arrays == {} and store.maps == []
    with np.load(tmp_path / "latest_map.npz") as latest:  # the planner's file as before: every map, its own index
        assert int(latest["index"]) == 101 and int(latest["stamp_ns"]) == 201 and int(latest["after_scan_id"]) == 9
    store.save()
    lines = [json.loads(line) for line in (tmp_path / "maps.jsonl").read_text().splitlines()]
    kept = [line for line in lines if "repeat_of" not in line]
    assert [m["index"] for m in kept] == [0, 100]
    repeats = {line["repeat_of"]: line for line in lines if "repeat_of" in line}
    assert repeats[0]["repeats"] == 99 and repeats[0]["last_index"] == 99 and repeats[100]["repeats"] == 1
    assert sorted(p.name for p in (tmp_path / "maps").iterdir()) == ["map_000000.npz", "map_000100.npz"]
    with np.load(tmp_path / "maps" / "map_000100.npz") as m:
        assert (m["data"] == 100).all()
    assert not (tmp_path / "maps.json").exists() and not (tmp_path / "maps.npz").exists()


def test_a_map_with_the_same_cells_but_a_new_origin_is_a_new_map(tmp_path):
    store = _rules().MapStore(tmp_path, persistent=True)
    _add(store, _grid(0), stamp_ns=1)
    _add(store, _grid(0), stamp_ns=2, origin=(0.05, 0.0, 0.0))
    _add(store, _grid(0, shape=(41, 50)), stamp_ns=3, origin=(0.05, 0.0, 0.0))
    store.save()
    assert len(list((tmp_path / "maps").iterdir())) == 3


def test_persistent_reply_records_go_to_a_file_and_the_verdict_still_counts_failures(tmp_path):
    import json

    records = _rules().ReplyRecords(tmp_path, persistent=True)
    for i in range(50):
        records.append({"scan_id": i, "status": "processed", "stray_pose_stamps_ns": []})
    records.append({"scan_id": 50, "status": "failed", "stray_pose_stamps_ns": [7]})
    assert records.kept == [] and records.failed == 1 and records.any_stray
    records.save()
    lines = (tmp_path / "records.jsonl").read_text().splitlines()
    assert len(lines) == 51 and json.loads(lines[-1])["status"] == "failed"
    assert not (tmp_path / "bridge_records.json").exists()
    (tmp_path / "b").mkdir()  # save() makes the output folder first
    batch = _rules().ReplyRecords(tmp_path / "b", persistent=False)
    batch.append({"scan_id": 0, "status": "skipped", "stray_pose_stamps_ns": []})
    batch.save()
    assert json.loads((tmp_path / "b" / "bridge_records.json").read_text())[0]["status"] == "skipped"


def test_the_container_and_the_live_job_turn_persistence_on():
    root = Path(__file__).resolve().parents[4]
    script = (root / "tools" / "slam_bridge_container.sh").read_text()
    assert '-p persistent:=$PERSIST' in script and '[ "$4" = persistent ] && PERSIST=true' in script
    job = (root / "deploy" / "console" / "isaac_live.sbatch").read_text()
    assert '/run/slam/slam.sock /out "-0.12,0.0,1.05,0.0" persistent' in job


def test_a_repeat_run_keeps_the_first_maps_scan_id_and_stamp_and_a_new_frame_is_a_new_map(tmp_path):
    """Codex D8b round 1 P3: the video reads a map as present after its first after_scan_id; a repeat does not move
    it, and a repeated message keeps its own stamp."""
    import json

    store = _rules().MapStore(tmp_path, persistent=True)
    _add(store, _grid(0), stamp_ns=5, after=4)
    _add(store, _grid(0), stamp_ns=5, after=14)  # TRANSIENT_LOCAL redelivered: same message
    _add(store, _grid(0), stamp_ns=6, after=14, frame_id="odom")
    store.save()
    lines = [json.loads(line) for line in (tmp_path / "maps.jsonl").read_text().splitlines()]
    first = next(line for line in lines if line.get("index") == 0)
    assert first["after_scan_id"] == 4 and first["stamp_ns"] == 5
    run = next(line for line in lines if line.get("repeat_of") == 0)
    assert run["repeats"] == 1 and run["last_after_scan_id"] == 14 and run["last_stamp_ns"] == 5
    assert any(line.get("index") == 2 and line["frame_id"] == "odom" for line in lines)


def test_the_map_callback_cannot_hold_up_the_pose_and_the_reply_goes_before_its_record():
    """Codex D8b round 1 P2: the subscriptions shared the default mutually exclusive group, so compressing a map
    held the /pose callback the reply waits on; and the record was written before sendall."""
    src = (Path(__file__).resolve().parents[1] / "forklift_ros/isaac_slam_bridge.py").read_text()
    assert "callback_group=self.map_group" in src and "self.map_group = MutuallyExclusiveCallbackGroup()" in src
    assert src.index("conn.sendall(slam_link.encode_reply(reply))") < src.index("self.replies.append(record_)")


def test_a_slow_disk_does_not_hold_up_the_next_reply(tmp_path):
    """Codex D8b round 2 P2: the serve thread reads the next scan only after the record is appended; the runner's
    reply limit is 1 s. The file is written by a thread of its own; a full queue drops and counts."""
    import json
    import threading
    import time

    module = _rules()
    gate = threading.Event()
    records = module.ReplyRecords(tmp_path, persistent=True, queue_records=5)
    real = records._write_line

    def slow(line):
        gate.wait(5.0)
        real(line)

    records._write_line = slow
    started = time.monotonic()
    for i in range(8):
        records.append({"scan_id": i, "status": "processed", "stray_pose_stamps_ns": []})
    assert time.monotonic() - started < 0.2  # not one append waited on the disk
    assert records.failed == 0
    gate.set()
    records.save()
    lines = (tmp_path / "records.jsonl").read_text().splitlines()
    assert records.dropped >= 2 and len(lines) + records.dropped == 8
    assert [json.loads(line)["scan_id"] for line in lines] == sorted(json.loads(line)["scan_id"] for line in lines)


def test_a_line_being_written_at_the_deadline_is_counted_and_the_count_stays(tmp_path):
    """Codex D8b round 3 P2-1: the writer has taken a line it has not written when the close gives up."""
    import threading

    module = _rules()
    entered, gate = threading.Event(), threading.Event()
    records = module.ReplyRecords(tmp_path, persistent=True)

    def stuck(line):
        entered.set()
        gate.wait(5.0)

    records._write_line = stuck
    for i in range(3):
        records.append({"scan_id": i, "status": "processed", "stray_pose_stamps_ns": []})
    assert entered.wait(5.0)
    records.save(timeout_s=0.05)
    assert records.unsettled == 3 and records.dropped == 0
    gate.set()
    records._writer.join(5.0)
    assert records.unsettled == 3 and records.dropped == 0  # a late finish does not change what was reported


def test_the_status_says_pending_until_the_records_are_settled(tmp_path):
    """Codex D8b round 3 P2-2: the supervisor removes the container right after the runner ends; a status written
    before the records drained would read as final and clean."""
    import json
    import threading

    module = _rules()
    bridge = module.IsaacSlamBridge.__new__(module.IsaacSlamBridge)
    bridge.output_dir, bridge.cond, bridge.stray = tmp_path, threading.Condition(), []
    bridge.map_lock = threading.Lock()
    bridge.replies = module.ReplyRecords(tmp_path, persistent=True)
    bridge.map_store = module.MapStore(tmp_path, persistent=True)
    seen = {}
    real = bridge.replies.save

    def save(*a, **k):
        seen["during"] = json.loads((tmp_path / "bridge_status.json").read_text())
        real(*a, **k)

    bridge.replies.save = save
    bridge.save()
    assert seen["during"] == {"pending": True, "ok": False}
    final = json.loads((tmp_path / "bridge_status.json").read_text())
    assert final["ok"] is True and "pending" not in final and final["records_dropped"] == 0


def test_the_live_jobs_stop_waits_for_the_bridge_to_finish_before_removing_it():
    root = Path(__file__).resolve().parents[4]
    job = (root / "deploy" / "console" / "isaac_live.sbatch").read_text()
    stop = job[job.index('cat > "$OUT/stop.sh"'):]
    assert stop.index('timeout 45 docker wait "slam_bridge_${JOB}_e$1"') < stop.index('docker rm -f "slam_bridge_${JOB}_e$1"')


def _survey_bundle(tmp_path):
    import json

    import numpy as np

    from forklift_core.localization import slam_map as sm

    folder = tmp_path / "bundle"
    folder.mkdir()
    data = np.zeros((40, 40), np.int8)
    data[30, 5:35] = 100  # a wall 1.5 m ahead of the start (y 1.50-1.55)
    (folder / "map.posegraph").write_bytes(b"g")
    (folder / "map.data").write_bytes(b"d")
    np.savez(folder / "grid.npz", data=data, origin=np.array([-1.0, 0.0, 0.0]), resolution_m=0.05)
    hashes = {n: sm.file_sha256(folder / n) for n in sm.BUNDLE_FILES}
    (folder / "manifest.json").write_text(json.dumps({"format": sm.FORMAT, "map_id": sm.map_id_of(hashes),
                                                      "files": hashes}))
    return folder, sm.map_id_of(hashes), sm.Grid(data, (-1.0, 0.0, 0.0), 0.05)


def _wall_scan(module):
    import numpy as np

    # the laser at the start (base 0, 0, pi/2; mount x -0.12, so at y -0.12) looking at the wall: y 1.52 + 0.12
    return module.slam_link.Scan(6, 0.6, (0.0, 0.0, 0.0), np.full(3, 1.64, np.float32), -0.05, 0.05, 0.2, 12.0)


def test_a_localization_bridge_passes_a_loaded_map_and_scans_on_the_survey_walls(tmp_path):
    """SLAM localization plan L4: the 7th start-up reply carries the map id only when both checks pass."""
    import math

    module = _rules()
    folder, map_id, grid = _survey_bundle(tmp_path)
    start = (0.0, 0.0, math.pi / 2)
    loc = module.Localization.from_parameters(str(folder), map_id, start, [-0.12, 0.0, 1.05, 0.0])
    assert loc.error is None and loc.bundle.map_id == map_id
    for _ in range(3):
        loc.add_bootstrap(_wall_scan(module), (0.0, 0.0, math.pi / 2))
    assert loc.check().startswith("slam_map_not_loaded: no /map")  # no /map yet
    loc.map = grid
    assert loc.check() is None and loc.passed and loc.record()["map_loaded"]


def test_a_localization_bridge_names_why_it_refuses_to_start(tmp_path):
    import math

    import numpy as np

    module = _rules()
    folder, map_id, grid = _survey_bundle(tmp_path)
    laser = [-0.12, 0.0, 1.05, 0.0]
    assert module.Localization.from_parameters(str(folder), "0" * 64, (0, 0, 0), laser).error.startswith(
        "slam_map_mismatch: map_id")
    assert module.Localization.from_parameters(str(folder), "", (0, 0, 0), laser).error.startswith(
        "slam_map_mismatch: no expected map id")
    assert module.Localization.from_parameters("", map_id, (0, 0, 0), laser) is None  # mapping
    loc = module.Localization.from_parameters(str(folder), map_id, (0.0, 0.0, math.pi / 2), laser)
    loc.map = module.slam_map.Grid(np.zeros((40, 40), np.int8), (-1.0, 0.0, 0.0), 0.05)  # an empty graph's /map
    loc.add_bootstrap(_wall_scan(module), (0.0, 0.0, math.pi / 2))
    assert loc.check().startswith("slam_map_not_loaded: the /map shows 0.000")
    loc.map = grid
    loc.fractions, loc.poses = [], []
    for pose in ((0.0, 0.0, math.pi / 2), (0.0, 0.0, math.pi / 2), (0.3, 0.0, math.pi / 2)):  # the last 0.3 m off
        loc.add_bootstrap(_wall_scan(module), pose)
    assert loc.check().startswith("slam_not_localized")


def test_the_localization_params_change_only_the_localization_keys(tmp_path):
    import sys

    import yaml

    root = Path(__file__).resolve().parents[4]
    sys.path.insert(0, str(root / "tools"))
    import slam_localization_params as slp

    folder, map_id, _ = _survey_bundle(tmp_path)
    src = root / "ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml"
    out = tmp_path / "loc.yaml"
    assert slp.main([str(src), str(out), str(folder), map_id, "-2.0,0.0,0.0"]) == 0
    before = yaml.safe_load(src.read_text())["slam_toolbox"]["ros__parameters"]
    after = yaml.safe_load(out.read_text())["slam_toolbox"]["ros__parameters"]
    changed = {k for k in set(before) | set(after) if before.get(k) != after.get(k)}
    # only the localization keys: the mode, the map and the tool's own LOCALIZATION_KEYS (variant J since f42222ff)
    assert changed <= {"mode", "map_file_name", "map_start_pose"} | set(slp.LOCALIZATION_KEYS)
    assert {"mode", "map_file_name", "map_start_pose"} <= changed
    assert all(after[k] == v for k, v in slp.LOCALIZATION_KEYS.items())
    assert after["map_file_name"] == str(folder / "map") and after["map_start_pose"] == [-2.0, 0.0, 0.0]
    assert slp.main([str(src), str(tmp_path / "no.yaml"), str(folder), "0" * 64, "0,0,0"]) == 1
    assert not (tmp_path / "no.yaml").exists()


def test_variant_j_holds_its_loop_search_whatever_the_mapping_config():
    # Codex mitigation review P2: J inherited the loop search resolution and smear from the online config, so the
    # mapping mitigation changed localization too. J pins the values the bounded-graph plan's S2 replays measured
    # (0.10 m / 0.05 m: those replays ran on the mitigated config), the distance and window as before.
    import sys

    root = Path(__file__).resolve().parents[4]
    sys.path.insert(0, str(root / "tools"))
    import slam_localization_params as slp

    for mapping in ({"loop_search_space_resolution": 0.05, "loop_search_space_smear_deviation": 0.03},
                    {"loop_search_space_resolution": 0.10, "loop_search_space_smear_deviation": 0.05}):
        p = slp.localization_params({"slam_toolbox": {"ros__parameters": dict(mapping)}}, "map", [0, 0, 0])
        p = p["slam_toolbox"]["ros__parameters"]
        assert (p["loop_search_space_resolution"], p["loop_search_space_smear_deviation"]) == (0.10, 0.05)
        assert (p["loop_search_maximum_distance"], p["loop_search_space_dimension"]) == (2.0, 3.0)


def test_a_localization_bridge_drops_or_keeps_later_maps_by_its_parameter():
    """Online-SLAM plan criterion 4 (H map measurement, lead decision (a) 2026-11-13): by default a localization
    bridge keeps only the first /map after the first processed scan and then drops the subscription (plan L3, so
    slam_toolbox skips the grid rebuild); keep_map_subscription (default off, replay jobs only) stores every later map
    as a mapping bridge does, without changing the map the start check adopted."""
    policy = _rules().map_policy
    # mapping bridge: every map stored, none adopted
    assert policy(localizing=False, adopted=False, first_processed=False, keep=False) == (True, False)
    # localization before the first processed scan: stored, not adopted (Codex S3 review P2)
    assert policy(localizing=True, adopted=False, first_processed=False, keep=False) == (True, False)
    # the first map after the first processed scan: stored and adopted
    assert policy(localizing=True, adopted=False, first_processed=True, keep=False) == (True, True)
    # after adoption: ignored by default, stored (never re-adopted) with the parameter
    assert policy(localizing=True, adopted=True, first_processed=True, keep=False) == (False, False)
    assert policy(localizing=True, adopted=True, first_processed=True, keep=True) == (True, False)


def test_keep_map_subscription_is_off_unless_a_replay_job_asks_for_it():
    root = Path(__file__).resolve().parents[4]
    src = (root / "ros2/src/forklift_ros/forklift_ros/isaac_slam_bridge.py").read_text()
    assert 'self.declare_parameter("keep_map_subscription", False)' in src
    assert "if not self.keep_map_subscription:\n" in src  # the drop after the start check is conditional
    live = (root / "tools" / "slam_bridge_container.sh").read_text() + (
        root / "deploy" / "console" / "isaac_live.sbatch").read_text()
    assert "keep_map_subscription" not in live and "KEEP_MAP_SUBSCRIPTION" not in live
    replay = (root / "tools" / "slam_cost_container.sh").read_text()
    assert '[ "${KEEP_MAP_SUBSCRIPTION:-0}" = 1 ] && LOC_ARGS+=(-p keep_map_subscription:=true)' in replay
    job = (root / "deploy" / "slurm" / "slam_cost_replay.sbatch").read_text()
    assert '-e KEEP_MAP_SUBSCRIPTION="${KEEP_MAP_SUBSCRIPTION:-0}"' in job


def test_a_kept_subscription_stores_later_maps_and_leaves_the_adopted_map_alone(tmp_path):
    """Codex keep-map review P3: on_map itself, not the policy alone -- after adoption a second, different map is
    ignored by default and stored with keep_map_subscription, while loc.map stays the first map either way."""
    import threading
    from types import SimpleNamespace as NS

    import numpy as np

    module = _rules()

    def msg(value, sec):
        return NS(header=NS(stamp=NS(sec=sec, nanosec=0), frame_id="map"),
                  info=NS(resolution=0.05, width=5, height=4,
                          origin=NS(position=NS(x=0.0, y=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
                  data=[value] * 20)

    for keep, stored in ((False, 1), (True, 2)):
        bridge = object.__new__(module.IsaacSlamBridge)
        bridge.keep_map_subscription = keep
        bridge.cond, bridge.map_lock, bridge.last_scan_id = threading.Condition(), threading.Lock(), 7
        (tmp_path / str(keep)).mkdir()
        bridge.map_store = module.MapStore(tmp_path / str(keep), persistent=False)
        bridge.localization = NS(map=None, first_processed=True)
        bridge.on_map(msg(0, 1))  # adopted for the start check
        first = bridge.localization.map
        assert first is not None and int(np.asarray(first.data).max()) == 0
        bridge.on_map(msg(100, 2))  # a later, different map
        assert bridge.localization.map is first
        bridge.map_store.save()
        maps = np.load(tmp_path / str(keep) / "maps.npz")
        assert len([k for k in maps.files if k.startswith("map_")]) == stored, (keep, maps.files)


def _bag_publishers(module):
    class Bag:
        def __init__(self, **kw):
            self.__dict__.update(kw)

        def __getattr__(self, name):
            if name.startswith("__"):
                raise AttributeError(name)
            value = Bag()
            setattr(self, name, value)
            return value

    sent = []

    class Pub:
        def publish(self, msg):
            sent.append(msg)

    module.TransformStamped, module.Odometry, module.LaserScan = Bag, Bag, Bag
    module.TFMessage = lambda transforms: transforms
    module.Clock = lambda clock: clock
    module.ros_time = lambda stamp_s: stamp_s
    return Bag, Pub, sent


def test_the_tf_slam_toolbox_searches_around_is_the_spin_guards_prior_when_given():
    """Plan 2026-12-10-insert-depth-lidar-check 3b: odom -> base_link (and /odom) from the prior; without one, from
    the raw odometry as before. The reply's correction is computed from the raw odometry in serve(), untouched."""
    import numpy as np

    module = _rules()
    Bag, Pub, sent = _bag_publishers(module)
    node = Bag(clock_pub=Pub(), tf_pub=Pub(), odom_pub=Pub(), scan_pub=Pub())
    scan = module.slam_link.Scan(3, 1.0, (1.0, 0.0, 0.0), np.ones(4, np.float32), 0.0, 0.1, 0.2, 12.0)
    for prior, x in ((None, 1.0), ((0.57, 0.0, 0.0), 0.57)):
        sent.clear()
        module.IsaacSlamBridge.publish_scan(node, scan, send_scan=False, prior=prior)
        tf, odom = sent[1][0], sent[2]
        assert tf.transform.translation.x == x and odom.pose.pose.position.x == x


def test_the_bridge_guard_is_raw_through_start_up_and_corrects_a_spin_between_processed_scans():
    """The guard starts on the first processed scan after start-up; a scan SLAM processes 0.46 m on by the encoders
    but 0.03 m by the scans goes out with its prior already 0.43 back."""
    import math

    import numpy as np

    from forklift_core.localization.travel_check import SpinGuard

    module = _rules()
    walls = [((-3.0, -2.0), (4.0, -2.0)), ((4.0, -2.0), (4.0, 2.5)), ((4.0, 2.5), (-3.0, 2.5)),
             ((-3.0, 2.5), (-3.0, -2.0)), ((1.0, -2.0), (1.0, -1.2)), ((2.5, 2.5), (2.5, 1.6))]

    def ranges(x_laser):
        out = np.full(720, np.inf, np.float32)
        for k, a in enumerate(np.linspace(-math.pi, math.pi, 720, endpoint=False)):
            dx, dy = math.cos(a), math.sin(a)
            for (ax, ay), (bx, by) in walls:
                ex, ey = bx - ax, by - ay
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                t = ((ax - x_laser) * ey - ay * ex) / den
                u = ((ax - x_laser) * dy - ay * dx) / den
                if 0.05 < t < out[k] and 0.0 <= u <= 1.0:
                    out[k] = t
        return out

    node = types.SimpleNamespace(spin_guard=SpinGuard(mount=(-0.12, 0.0, 0.0), budget_s=30.0))  # not timing this
    prior = lambda sid, true_x, odom_x, kind, startup: module.IsaacSlamBridge.guard_prior(  # noqa: E731
        node, module.slam_link.Scan(sid, float(sid), (odom_x, 0.0, 0.0), ranges(true_x - 0.12), -math.pi,
                                    2 * math.pi / 720, 0.2, 12.0), kind, startup)
    assert prior(1, 0.0, 0.0, "expect_pose", 1) == (0.0, 0.0, 0.0)  # start-up
    assert prior(2, 0.0, 0.46, "expect_pose", 5) == (0.46, 0.0, 0.0)  # still start-up: raw, not checked
    assert prior(3, 0.0, 0.46, "expect_pose", None) == (0.46, 0.0, 0.0)  # the first after: the reference
    assert prior(4, 0.03, 0.92, "local", None) == (0.92, 0.0, 0.0)  # not processed: not checked
    p = prior(5, 0.03, 0.92, "expect_pose", None)
    assert node.spin_guard.record()["events"][-1]["verdict"] == "over", node.spin_guard.record()["events"][-1]
    assert abs(p[0] - 0.49) < 0.01


def test_the_survey_launcher_hands_spin_guard_to_the_bridge():
    root = Path(__file__).resolve().parents[4]
    sbatch = (root / "deploy/console/slam_survey.sbatch").read_text()
    container = (root / "tools/slam_bridge_container.sh").read_text()
    assert "SPIN_GUARD=${SPIN_GUARD:-off}" in sbatch and '-e SLAM_SPIN_GUARD="$SPIN_GUARD"' in sbatch
    assert "printf 'SPIN_GUARD=%q\\n' \"$SPIN_GUARD\"" in sbatch  # env.sh: the bridge script sources it
    assert '"${SPIN_ARGS[@]}"' in container
    # Codex impl review 2 P1: ROS 2 parses on / off as booleans, so the shell's on|off goes in as true / false and
    # the bridge declares a boolean (a string declaration refused the default off at start)
    import subprocess
    line = next(x for x in container.splitlines() if x.startswith("[ -n \"${SLAM_SPIN_GUARD:-}\" ]")).split("  #")[0]
    for value, ros in (("on", "spin_guard:=true"), ("off", "spin_guard:=false")):
        out = subprocess.run(["bash", "-c", f'SPIN_ARGS=(); {line}; printf "%s\\n" "${{SPIN_ARGS[@]}}"'],
                             env={"SLAM_SPIN_GUARD": value, "PATH": "/usr/bin:/bin"}, capture_output=True, text=True)
        assert out.stdout.split() == ["-p", ros]
    bridge = (root / "ros2/src/forklift_ros/forklift_ros/isaac_slam_bridge.py").read_text()
    assert 'self.declare_parameter("spin_guard", False)' in bridge and 'get_parameter("spin_guard").value is True' in bridge
