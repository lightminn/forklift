"""TEST ONLY: ``tools/real_autonomy.py --run --client real`` on the mock day's model MCU. The command line refuses a pty
("a real MCU never links by pty"), and that stays: this calls ``run_real`` with a board opening of its own, after every
other refusal of the command line's first step ran as it is, and only for the pty the world's bench.json proves is the
MCU model's (the teleop bridge's --bench check). The USB product and serial are the operating test's. Everything else
-- the assembly, the preconditions, the SLAM bridge, the rate guard, the recovery claim -- is the operating run's own."""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for p in ("tools", "tests/integration"):
    sys.path.insert(0, str(REPO / p))

import fence  # noqa: E402
import logins  # noqa: E402
import real_autonomy as tool  # noqa: E402
import truck_model_args  # noqa: E402

from forklift_core.hostclock import PairClock, mono_ns  # noqa: E402
from forklift_core.live.model_peer import (  # noqa: E402
    model_alive_refusal,
    model_peer_refusal,
)

SERIAL, PRODUCT = "E2E0OPERATING0000000001", truck_model_args.product()


def log_poses(path: Path) -> None:
    """The run's own rear pose on the map at its ticks (10 Hz), beside the truth: read after each tick, nothing given
    back to the loop. judge.py compares the two."""
    from forklift_core.live.real_loop import RealLoop

    f, cycle, n = open(path, "a", buffering=1 << 13), RealLoop.cycle, [0]  # noqa: SIM115 -- the run's whole life
    waits = open(path.with_name("preparing.jsonl"), "a", buffering=1)  # noqa: SIM115

    def logged(self, now_ns, *a, **k):
        out = cycle(self, now_ns, *a, **k)
        n[0] += 1
        if n[0] % 5 == 0 and self._rear_now is not None:
            f.write(f"{int(now_ns)},{','.join(f'{v:.5f}' for v in self._rear_now)},{self.core.ms.phase}\n")
        if n[0] % 25 == 0 and self.core.commands.status in ("accepted", "preparing"):
            waits.write(json.dumps(preparing(self, int(now_ns))) + "\n")
        return out

    RealLoop.cycle = logged


def preparing(loop, now_ns: int) -> dict:
    """What the mission's preparation waits on (2 Hz): the run's record and its console do not say."""
    core, layer = loop.core, loop.real_layer
    inst = getattr(layer, "_installed", None)  # noqa: SLF001
    return {"ns": now_ns, "pending": None if core.pending is None else str(getattr(core.pending, "site", None)), "pending_since": None if core.pending is None else core.pending.t,
            "grid_need": core.grid_need is not None, "ready": loop._ready(now_ns, "drive"),  # noqa: SLF001
            "planning_ready": loop.frozen is not None and loop._planning_ready(),  # noqa: SLF001
            "applied": [repr(float(v)) for v in core.obstacle["applied"]],
            "want": str(loop._planning_key()), "version": core.obstacle["version"],  # noqa: SLF001
            "installed": None if inst is None else {"planning": None if inst["planning"] is None
                                                    else str(inst["planning"][0]), "key": str(inst.get("key"))},
            "layer": str(getattr(layer, "state", None)), "frozen": loop.frozen is not None,
            "async_plans": core.state.get("async_plans", [])[-2:]}


def camera(world: Path):
    """MOCK_CAMERA=1: the operating benches' D435i, level and never lost, and its readings of the world's own pallet from
    where the world has the truck; sure of it as near as the truck's was (tests/integration/relook_hil.py)."""
    import fake_d435i_owner
    import fake_recognition
    import relook_hil
    import yaml

    deck_cm = yaml.safe_load((REPO / "config/real/bundled_pallet_measurements.yaml").read_text())["deck_outline_cm"]["value"]
    reads = {"truth": str(world), "depth_m": deck_cm[1] / 100, "c_sure_m": relook_hil.SURE_M, "c_far_frames": 3,
             "log": str(world / "reads.jsonl")}
    fake_recognition.install(reads)
    fence.waive("real_autonomy.py --run", "the D435i", "made up: a level IMU, and the world's pallet where a read is asked for")
    return fake_d435i_owner.factory({"serial": "SN-D435I-MOCK", "profile": "ab" * 32, "approvable": True, "hz": 200,
                                     "owner_log": str(world / "owner.jsonl"), "reads": reads, "mount_record": None})


def main() -> int:
    args = tool.build_parser().parse_args()
    if not args.run or args.client != "real" or args.precheck or args.recovery_state is not None:
        print('{"run": false, "refused": ["mock_day_only_the_operating_run"], "opened": []}')
        return 2
    fence.keep_inside(**{k: getattr(args, k) for k in ("bundle_root", "registry", "s10a", "site_record", "out_dir")})
    tool._HUB_FD = args.hub_fd = tool._hub_pipe(args.hub_fd)  # noqa: SLF001 -- as its main
    tool._camera_choice(args)  # noqa: SLF001
    if not args.camera_off:
        args.imu_device = "d435i"
    why = tool._resolve_or_refuse(args)  # noqa: SLF001
    refused = [why] if why is not None else [r for r in tool.real_run_refused(args) if r != "real_device_is_pty"]
    bench = fence.bench()
    logins.install()
    for _ in range(5):  # a login of this user on the shared host leaves the scan incomplete for some seconds
        peer = model_peer_refusal(args.device, bench)
        if peer != "peer_scan_incomplete":
            break
        time.sleep(3.0)
    if peer is not None:
        refused.append(f"mock_day_not_the_model:{peer}")
    if refused:
        tool._write({"run": False, "refused": refused, "opened": []}, None)  # noqa: SLF001
        return 2
    from forklift_core.live.site_pointer import PATH_FIELDS, read_pointer

    root = os.environ.get("SLAM_BUNDLE_ROOT")
    pointer = read_pointer(root)
    fence.keep_inside(SLAM_BUNDLE_ROOT=root, **{k: pointer.get(k) for k in PATH_FIELDS if k != "bundle_root"})
    fence.waive("real_autonomy.py --run", "real_device_is_pty", "the board is the model MCU; the model-peer check instead")
    fence.waive("real_autonomy.py --run", "the model-peer scan of ssh logins", "a login's sshd and (sd-pam) cannot be read on the "
                "shared host; every other process of this user is still scanned")
    fence.waive("real_autonomy.py --run", "USB product and serial", f"a pty has none: {PRODUCT} / {SERIAL}")

    def factory(rlt, run_id):
        def product(fd):  # the fd just opened, not the path checked before: the same pty, the same model still on it
            if os.fstat(fd).st_rdev != bench["pts_rdev"] or model_alive_refusal(args.device, bench) is not None:
                raise OSError("the opened port is not the mock day's model any more")
            return PRODUCT

        # the model's MCU clock follows this host's MONOTONIC: its RAW twin is MONOTONIC too (as the teleop bridge's)
        return lambda device: rlt.RealTtyTransport.open(
            device, claim=run_id, allow_pty=True, clock=PairClock(raw=mono_ns), product_reader=product,
            serial_reader=lambda _fd: SERIAL)

    tool._operating_factory = factory  # noqa: SLF001
    from forklift_core.live import real_run

    if hasattr(real_run, "pallet_side_margin") and os.environ.get("MOCK_KIND") != "bundled":  # the world's pallet is not the bundled one the run knows the walls of
        real_run.pallet_side_margin = lambda _cfg: 0.045
        fence.waive("real_autonomy.py --run", "the pocket's side margin", "the bundled pallet's 45 mm on the world's "
                    "pallet: the followed insert is judged by the bundled one")
    world = Path(os.environ["MOCK_DAY_BENCH"]).parent
    log_poses(world / "robot_pose.csv")
    return tool.run_real(args, owner_factory=None if args.camera_off else camera(world))


if __name__ == "__main__":
    sys.exit(main())
