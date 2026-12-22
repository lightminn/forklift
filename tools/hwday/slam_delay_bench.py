"""How late the operating SLAM's answers come on this computer, on a room's own map and survey record.

The record of a survey build is played in real time through the code the operating run uses -- ``RealScanSource``, the
layer's intake, ``RealSlamSource(mode="operating")`` -- against the operating run's own bridge container, which
localizes on the finished map (``real_slam_launch.BRIDGE_SCRIPT``). The survey build's start check (``survey_l4``)
does this up to the start; here it goes on through the drive. A scan is handed over when the truck's computer received
it then, so the sensor's own delay is in the figures. The lead 2026-12-23: the operating run drops an answer that comes
more than ``LATE_S`` after its scan's first beam, and stands once its last used one is over ``SLAM_MAX_AGE_S`` old.

    python tools/hwday/slam_delay_bench.py ~/map_bundles/hand1_s1 --out DIR [--seconds 200] [--load] [--record CUT]
    python tools/hwday/slam_delay_bench.py --cut survey.jsonl CUT.jsonl.gz --seconds 150     (the laptop: its first part)

Every 10 s what was measured so far is written (``slam_delay.partial.json``, ``events.jsonl``) and said in one line, so
a computer that loses its power leaves it on both ends.

``--load``: the obstacle map and its permission check computed beside it ten times a second, as in a transport. The
board, the console and the LiDAR are not opened. Nothing here judges: it writes ``slam_delay.json`` and prints it."""

from __future__ import annotations

import argparse
import collections
import gzip
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from dataclasses import replace
from pathlib import Path

ROOT = Path(os.environ.get("FORKLIFT_TREE") or Path(__file__).resolve().parents[2])
for p in (ROOT / "src", ROOT / "tools"):
    sys.path.insert(0, str(p))
TICK_NS = 20_000_000
LIMITS_S = (0.25, 0.30, 0.35, 0.40, 0.50)
CUT_MORE_S = 10.0  # kept past the seconds asked for: the start check looks a few seconds on, whatever is played


def quantiles(xs) -> dict | None:
    xs = sorted(xs)
    return None if not xs else {"n": len(xs), **{k: round(1e3 * xs[int(q * (len(xs) - 1))], 1) for k, q in
                                                 (("p50_ms", 0.5), ("p90_ms", 0.9), ("p99_ms", 0.99), ("max_ms", 1.0))}}


class Standing:
    """The loop ticks the truck would stand on: the newest answer the run took is over the age limit. ``tick`` is called
    on every tick after the answers were read; a scan source boundary takes the last answer's word away, as the
    operating loop does."""

    def __init__(self, max_age_s: float) -> None:
        self.max_age_ns, self.newest, self.over, self.n, self.boundaries, self._read = max_age_s * 1e9, None, 0, 0, 0, 0
        self.floor_ns = -1  # the loop's ``before_scan_boundary``

    def boundary(self, now_ns: int) -> None:
        self.newest, self.floor_ns = None, now_ns
        self.boundaries += 1

    def tick(self, now_ns: int, events) -> None:
        for e in events[self._read:]:
            if e.get("t") == "reply" and e.get("phase") == "ready" and e.get("passed") \
                    and e["flo_ns"] >= self.floor_ns:
                self.newest = e["flo_ns"]
        self._read = len(events)
        if self.newest is not None:
            self.n += 1
            self.over += now_ns - self.newest > self.max_age_ns

    def figures(self) -> dict:
        s_ = TICK_NS * 1e-9
        return {"standing_s": round(self.over * s_, 2), "judged_s": round(self.n * s_, 1), "boundaries": self.boundaries,
                "standing_share": round(self.over / self.n, 3) if self.n else None, "max_age_s": self.max_age_ns * 1e-9}


def summarize(events, offered: dict, *, late_s: float) -> dict:
    """``events``: ``RealSlamSource.events``; ``offered``: scan key -> the ns it was offered to SLAM. The scans sent
    after the start check only; ``unanswered``: sent, no answer (yet)."""
    sent = {e["scan_id"]: e for e in events if e.get("t") == "scan_sent" and e.get("phase") == "ready"}
    got = [r for r in events if r.get("t") == "reply" and r["scan_id"] in sent and r.get("phase") == "ready"]
    total = [(r["received_ns"] - r["flo_ns"]) * 1e-9 for r in got]
    late = sum(r.get("why") == "late" for r in got)
    at = {i: offered.get(tuple(e["key"])) for i, e in sent.items()}
    return {
        "answers": len(got), "unanswered": len(set(sent) - {r["scan_id"] for r in got}), "late": late, "late_share": round(late / len(got), 3) if got else None,
        "late_s": late_s, "slam": quantiles([(r["received_ns"] - sent[r["scan_id"]]["ns"]) * 1e-9 for r in got]),
        "first_beam_to_offer": quantiles([(at[i] - e["flo_ns"]) * 1e-9 for i, e in sent.items() if at[i]]),
        "wait_for_the_last_answer": quantiles([(e["ns"] - at[i]) * 1e-9 for i, e in sent.items() if at[i]]),
        "first_beam_to_answer": quantiles(total),
        "late_share_at": {f"{lim:.2f}": round(sum(t > lim for t in total) / len(total), 3) for lim in LIMITS_S}
        if total else None}


def cut(record: Path, out: Path, seconds: float) -> int:
    """The record's rows a run of ``seconds`` reads: up to CUT_MORE_S past them from its ``survey_start``, ended there."""
    end = None
    with open(record, encoding="utf-8") as src, gzip.open(out, "wt", encoding="utf-8") as dst:
        for line in src:
            row = json.loads(line)
            if row.get("t") == "survey_start":
                end = int(row["host_ns"] + (seconds + CUT_MORE_S) * 1e9)
            at = row.get("host_recv_ns", row.get("host_ns"))
            if row.get("t") == "survey_end":
                dst.write(line)
                return 0
            if end is not None and at is not None and at > end:
                dst.write(json.dumps({"t": "survey_end", "host_ns": end, "cut_s": seconds}) + "\n")
                return 0
            dst.write(line)
    raise SystemExit(f"{out} is not to be used: the record " +
                     ("has no survey_start" if end is None else "breaks off before its end and before the seconds asked"))


def cut_refusal(record: Path, whole: Path, seconds: float) -> str | None:
    """Why this part is not the one to play for ``seconds``: of another survey than ``whole`` (the header row of each),
    or ended by the cut before the run would."""
    with open(record, "rb") as a, open(whole, "rb") as b:
        if json.loads(a.readline()) != json.loads(b.readline()):
            return "the part is of another survey than the folder"
        a.seek(max(0, record.stat().st_size - 4096))
        b.seek(max(0, whole.stat().st_size - 262144))
        end, tail = a.read().splitlines()[-1], b.read().splitlines()
    last = json.loads(end)
    if last.get("cut_s") is None and end not in tail:
        return "the part ends neither at the survey's own end nor at a cut's"
    if last.get("cut_s") is not None and last["cut_s"] < seconds:
        return f"the part was cut for {last['cut_s']:g} s, {seconds:g} s are asked"
    return None


class Kept:
    """What was measured so far, on the disk and on the screen every ``every_s``: written beside the loop, whose own
    20 ms ticks say which answer is late."""

    def __init__(self, out: Path, every_s: float = 10.0) -> None:
        self.out, self.every_s, self.at, self.n, self.busy = out, every_s, time.monotonic(), 0, None

    def write(self, name: str, text: str, mode: str = "w") -> None:
        with open(self.out / name, mode) as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())

    def events(self, events) -> None:
        self.write("events.jsonl", "".join(json.dumps(e, default=list) + "\n" for e in events[self.n:]), "a")
        self.n = len(events)

    def tick(self, events, figures) -> None:
        if time.monotonic() - self.at < self.every_s or (self.busy is not None and self.busy.is_alive()):
            return
        self.at = time.monotonic()
        self.busy = threading.Thread(target=self._write, args=(events, figures), daemon=True)
        self.busy.start()

    def wait(self) -> None:
        if self.busy is not None:
            self.busy.join(30.0)

    def _write(self, events, figures) -> None:
        events, got = list(events), figures()
        self.events(events)
        self.write("slam_delay.partial.json", json.dumps(got, indent=1) + "\n")
        print("SOFAR " + json.dumps({k: got[k] for k in ("record_s", "answers", "unanswered", "late", "slam",
                                                        "first_beam_to_answer", "late_share_at", "standing_s",
                                                        "judged_s")}), flush=True)


def play(inputs, sock, *, map_id, start_rear, settings, seconds: float, kept=None,
         fault=lambda: None) -> tuple[dict, list]:
    """The operating tick's order (``survey_l4.run``), on past the start check to ``seconds`` after the scene's start.
    SLAM reads the record's clock too: it stands until the bridge takes scans, then runs with this computer's. Past the
    end no scan is given any more, and the answers still out are waited for as long as the operating run waits.
    ``fault``: why the run is worth nothing any more (the load beside it died), or None."""
    from forklift_core.live import real_autonomy, survey_l4
    from forklift_core.live import real_slam_source as rss
    from forklift_core.live.real_run import RUN_REPLY_WAIT_S
    from forklift_core.live.real_sources import RealScanSource
    from forklift_core.localization import slam_real_link as rl
    from forklift_core.localization.start_reloc import base_from_rear

    track, scene, offset = inputs.track, inputs.scene, float(settings.rear_offset_m)
    end_ns = min(int(inputs.end_ns), int(scene.lo_ns + seconds * 1e9))
    clk = survey_l4.RecordClock(lo_ns=scene.lo_ns)
    history: collections.deque = collections.deque(maxlen=survey_l4.HISTORY)
    offered: dict = {}

    class Link(rss.RealSlamLink):
        def write(self, frame, kind, done=None, gate=None) -> bool:
            if kind == "start":  # the bridge judges the start's deadline on this computer's clock, not the record's
                hello = rl.decode(frame[4:])
                frame = rl.encode_hello(replace(hello, deadline_ns=time.monotonic_ns() + int(rss.SEED_WAIT_S * 1e9)))
            return super().write(frame, kind, done, gate)

    class Gate(survey_l4._SceneGate):  # noqa: SLF001 -- the start check's own gate, with the offer's time kept
        def offer(self, s) -> None:
            offered[tuple(s.key)] = int(clk())
            super().offer(s)

    slam = rss.RealSlamSource(
        Link(sock, clock=clk), mode="operating", map_id=map_id, start_ns=track.ref_ns,
        start_pose=base_from_rear(tuple(float(v) for v in start_rear), offset), odom_history=lambda: history,
        odom_base=lambda: base_from_rear(history[-1][2], offset) if history else (0.0, 0.0, 0.0),
        odom_gen=lambda: 0, boot=lambda: 0, rear_offset_m=offset, clock=clk, reply_wait_s=RUN_REPLY_WAIT_S,
        base_from_laser=tuple(float(v) for v in settings.laser_xyz_yaw))
    gate = Gate(slam, scene.lo_ns, track)
    data = [d for d in inputs.data if d[0] <= end_ns]
    source = RealScanSource(survey_l4.RecordSocket(data, clock=clk), inputs.lidar_cfg, track.ref_ns, slam=gate,
                            clock=clk)
    layer: collections.Counter = collections.Counter()
    entries, nxt, began, end_why = list(track.entries), 0, time.monotonic(), "record_ended"
    tick_at = time.monotonic_ns()
    slow, stand = 0, Standing(real_autonomy.SLAM_MAX_AGE_S)

    def figures() -> dict:
        return {"record_s": round((min(clk(), end_ns) - scene.lo_ns) * 1e-9, 1), "slow_ticks": slow,
                "slam_counts": dict(slam.counts), "source_counts": dict(source.counts), "layer_counts": dict(layer),
                **summarize(list(slam.events), dict(offered), late_s=rss.LATE_S), **stand.figures()}

    def no_more(_now: int) -> None:
        return None

    while True:
        rec = clk()
        if rec >= end_ns and slam._pump != no_more:  # noqa: SLF001 -- what is out is waited for, nothing more is sent
            slam._pump = no_more  # noqa: SLF001
            if slam.link.retract("scan"):  # not one byte of it went before the end
                break
        while nxt < len(entries) and entries[nxt][1] <= track.sec(rec):
            history.append(entries[nxt])
            slam.odom_step(entries[nxt])
            nxt += 1
        try:
            if rec < end_ns:
                if source.scan_source_events(rec):
                    stand.boundary(rec)
                got = source.scans(rec)
                if source.fatal is not None:
                    end_why = f"scan source: {source.fatal}"
                    break
                survey_l4._deliver(source, gate, got, inputs.sensors, layer, inputs.evidence)  # noqa: SLF001
            slam.replies(rec)
        except rss.SlamSourceFatal as exc:
            end_why = f"slam: {exc}"
            break
        t = slam.target
        if t is not None and t["state"] in ("scans", "ready", "not_localized"):
            clk.run_on()
        if t is not None and t["state"] == "not_localized":
            end_why = "not_localized"
            break
        if rec < end_ns:
            stand.tick(rec, slam.events)
        elif slam._inflight is None or \
                rec >= end_ns + RUN_REPLY_WAIT_S * 1e9:
            break
        if clk.held and time.monotonic() - began > 60.0:
            end_why = "the bridge took no scan in 60 s"
            break
        if fault() is not None:
            end_why = fault()
            break
        if kept is not None:
            kept.tick(slam.events, figures)
        tick_at += TICK_NS
        now = time.monotonic_ns()
        if now >= tick_at:
            slow += 1
            tick_at += ((now - tick_at) // TICK_NS + 1) * TICK_NS
        time.sleep(max(0, tick_at - time.monotonic_ns()) / 1e9)
    return {"end": end_why, **figures()}, list(slam.events)


def load_child(stop: Path, out: Path) -> int:
    """The obstacle map and its permission check on a full grid ten times a second until ``stop`` is there."""
    import real_layer_budget as rlb

    _lay, job = rlb.build(1800, 0.3, 6, 0)
    took, at = rlb.timed(lambda: rlb._compute(rlb.fresh(job)), 5)[:0], time.monotonic()  # noqa: SLF001 -- warmed up
    stop.with_name("ready").touch()
    while not stop.exists():
        took += rlb.timed(lambda: rlb._compute(rlb.fresh(job)), 1)  # noqa: SLF001
        if len(took) % 100 == 0:
            out.write_text(json.dumps(quantiles(took)))
        at = max(at + 0.1, time.monotonic())
        time.sleep(max(0.0, at - time.monotonic()))
    out.write_text(json.dumps(quantiles(took)))
    return 0


def shown(cmd: str) -> str:
    done = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=10)
    return done.stdout.strip()


def machine() -> dict:
    """What else ran: read only."""
    return {"load": Path("/proc/loadavg").read_text().strip(), "power": shown("nvpmodel -q 2>/dev/null | head -2"),
            "console": shown("systemctl --user is-active forklift-console 2>/dev/null"),
            "scan_service": shown("systemctl --user is-active forklift-scan 2>/dev/null"),
            "camera_process": shown("pgrep -fc '[d]435i_owner' 2>/dev/null"),
            "containers": shown("docker ps --format '{{.Names}}'").split()}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("survey", type=Path, nargs="?",
                    help="the survey folder <name>_s<n>, its map <name>_s<n>b<k> beside it")
    ap.add_argument("--build", type=int, default=1)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--seconds", type=float, default=200.0, help="of the record, from its start")
    ap.add_argument("--load", action="store_true")
    ap.add_argument("--load-child", type=Path, nargs=2, help=argparse.SUPPRESS)
    ap.add_argument("--record", type=Path, help="this part of the survey's record (--cut) in place of the whole")
    ap.add_argument("--cut", type=Path, nargs=2, metavar=("RECORD", "OUT"))
    a = ap.parse_args(argv)
    if a.cut:
        return cut(*a.cut, a.seconds)
    if a.load_child:
        return load_child(*a.load_child)
    if a.survey is None or a.out is None:
        ap.error("the survey folder and --out are needed")
    import real_survey_build as rsb
    import yaml

    from forklift_core.live import real_slam_launch, survey_l4
    from forklift_core.live.real_run import real_layer_cfg
    from forklift_core.live.site_record import load_site_record

    survey = a.survey.expanduser().resolve()
    build, bundle = survey / f"b{a.build}", survey.parent / f"{survey.name}b{a.build}"
    kinds = json.loads((build / "inputs.json").read_text())["kinds"]
    files = {k: build / "inputs" / v for k, v in kinds.items()}
    settings = rsb.load_settings(files["vehicle"], files["lidar"])
    layer_raw = yaml.safe_load(files["layer"].read_text())
    lidar_cfg = rsb.l4_lidar_config(settings, layer_raw)
    print("reading the record ...", flush=True)
    began = time.monotonic()
    whole = build / "final/drive/records/survey.jsonl"
    record = a.record or whole
    why = cut_refusal(a.record, whole, a.seconds) if a.record else None
    if why is not None:
        print(f"not run: {why}")
        return 2
    inputs = survey_l4.l4_inputs(record, vehicle=settings.vehicle,
                                 params=settings.params, lidar_cfg=lidar_cfg,
                                 layer_cfg=real_layer_cfg(layer_raw, lidar_cfg))
    print(f"read in {time.monotonic() - began:.1f} s", flush=True)
    if inputs.scene is None or inputs.end_ns is None:
        print("the record has no start still or no end")
        return 2
    out = a.out.expanduser().resolve()
    out.mkdir(parents=True)
    image = subprocess.run(["docker", "image", "inspect", "-f", "{{.Id}}", (build / "image_id").read_text().strip()],
                           capture_output=True, text=True, check=True).stdout.strip()
    name, before, child = f"fk_slam_delay_{uuid.uuid4().hex}", machine(), None
    cid, load_fault = None, None
    with tempfile.TemporaryDirectory(prefix="fksd.") as tmp:
        sock_dir, bridge = Path(tmp) / "s", out / "bridge"
        sock_dir.mkdir()
        bridge.mkdir()
        argv_ = real_slam_launch.create_argv(
            cli=["docker"], name=name, label=name, image_id=image,
            laser=real_slam_launch.laser_list(settings.laser_xyz_yaw), repo=ROOT, bundle=bundle,
            params=files["slam_params"], sock_dir=sock_dir, out=bridge, cpus="2", cpuset=None)  # as the operating run starts it
        # its own label key: the operating launcher never takes this container for one of its leftovers
        argv_ = [x.replace(real_slam_launch.LABEL_KEY, "forklift.slam_delay") for x in argv_]
        try:
            # only the container docker says it made is removed below
            cid = subprocess.run(argv_, check=True, stdout=subprocess.PIPE, text=True).stdout.strip()
            subprocess.run(["docker", "start", cid], check=True, stdout=subprocess.DEVNULL)
            if a.load:
                child = subprocess.Popen([sys.executable, __file__, "--load-child", str(Path(tmp) / "stop"),
                                          str(out / "load.json")])
                till = time.monotonic() + 60.0
                while not (Path(tmp) / "ready").exists():
                    if child.poll() is not None or time.monotonic() > till:
                        raise SystemExit(f"the load beside it did not start (exit {child.poll()})")
                    time.sleep(0.2)
            sock, till = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM), time.monotonic() + 60.0
            while True:
                try:
                    sock.connect(str(sock_dir / "slam.sock"))
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    if time.monotonic() > till:
                        raise
                    time.sleep(0.5)
            print("playing ...", flush=True)
            kept = Kept(out)
            result, events = play(inputs, sock, map_id=json.loads((bundle / "manifest.json").read_text())["map_id"],
                                  start_rear=load_site_record(survey / "site_record.yaml").start_rear,
                                  settings=settings, seconds=a.seconds, kept=kept, fault=lambda: None if child is None
                                  or child.poll() is None else f"the load beside it ended (exit {child.poll()})")
            sock.close()
        finally:
            (Path(tmp) / "stop").touch()
            if child is not None:
                try:
                    if child.wait(timeout=10) != 0:
                        load_fault = f"the load beside it ended with exit {child.returncode}"
                except subprocess.TimeoutExpired:
                    child.kill()
                    load_fault = "the load beside it did not end"
            if cid:
                logs = subprocess.run(["docker", "logs", cid], capture_output=True, text=True)
                subprocess.run(["docker", "rm", "-f", cid], capture_output=True)
                (out / "bridge.log").write_text(logs.stdout + logs.stderr)
    result = {"kind": "slam_delay/1", "survey": str(survey), "build": a.build, "loaded": bool(a.load),
              "load": json.loads((out / "load.json").read_text()) if (out / "load.json").exists() else None,
              "search_m": yaml.safe_load(files["slam_params"].read_text())["slam_toolbox"]["ros__parameters"].get(
                  "correlation_search_space_dimension"), "before": before, "after": machine(), "load_fault": load_fault, "record": str(record), **result}
    kept.wait()
    kept.write("slam_delay.json", json.dumps(result, indent=1) + "\n")
    kept.events(events)
    print(json.dumps(result, indent=1))
    return 0 if result["end"] == "record_ended" and result["answers"] and load_fault is None else 1


if __name__ == "__main__":
    sys.exit(main())
