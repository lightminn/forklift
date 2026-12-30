#!/usr/bin/env python3
"""The real truck's autonomy executor (docs/design/2026-11-19-real-assembly.md, docs/design/2026-11-20-real-hil-6a.md).

``--dry-assemble`` (4b): the core is assembled from the repository's real settings without opening a device, the
assembly record written, and the exit code says whether the assembly is structurally sound (0) or refused (2).
Readiness needs the link, the SLAM link and the layer, which a dry assembly does not have: it is recorded as not
ready, not as an error.

``--run --hil`` (6a-2b, design 10.3): the wall-clock run on the MCU model behind a pty this process makes, with the
synthetic sources (scan, SLAM, IMU) of ``forklift_core.live.real_run`` -- the one assembly the real-input run (PR 7)
reuses with its sources swapped. ``--run`` with a device (a real MCU) is refused before anything is opened: the real
MCU's AUTO waits for S10's preconditions. The loaders, the geometry and the checks are the dry assembly's
(``real_run``).

``--run --client real --device D`` (the operating unlock U1, docs/plans/2026-11-26-real-operating-assembly.md 2.1,
2.4): the real board opened with the executor lock on its fd, its USB identity read and its first STATE waited for --
nothing is ever written -- then S10's operating preconditions judged and printed (``--precheck``); without it, the
operating run (plan 6.1) assembles and runs only when that list is empty."""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time
import uuid
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[1]
# hardware-day review item 10 (2026-12-08; docs/plans/2026-12-07-read-frame-speed.md 8.1): this process runs the real
# control loop, so its BLAS is single-threaded -- set before numpy is first imported (the forklift_core imports below)
# whether or not the launcher read the service's environment file
for _blas in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[_blas] = "1"

from forklift_core.hostclock import PairClock, mono_ns  # noqa: E402
from forklift_core.live.real_run import map_occupancy, mission_geometry  # noqa: E402,F401 -- re-exported (tests)
from forklift_core.live.real_loop import mission_counts  # noqa: E402 -- the end record's F1/validation counts
from forklift_core.live.handover_gate import HandoverGate, write_close_verdict, write_end_reason  # noqa: E402
from forklift_core.live.signal_stop import SignalStop  # noqa: E402

EXIT_FAILED = 1
SLAM_LAUNCH = "launch"  # --slam-bridge launch (or omitted): the operating run starts its own bridge


# docs/plans/2026-12-29-leg-ends.md: this file there puts the leg ends back as they were, whatever the console asks for
LEG_ENDS_OFF = Path.home() / "hwday_looks" / "leg_ends_off"
LONG_WAYS = Path.home() / "hwday_looks" / "long_ways"
# docs/plans/2026-12-30-slow-wheel-goes-on.md: with this file there a wheel off its asked speed for half a second ends the run, as before
WHEEL_OFF_ENDS = Path.home() / "hwday_looks" / "wheel_off_ends"


def _sha(path: Path) -> str:
    import hashlib

    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dry_assemble(s10a_path: Path, settings_path: Path, vehicle_path: Path, map_bundle: Path | None,
                 out: Path | None, watch_path: Path | None = None, transport_mode: str = "full"):
    import yaml

    from forklift_core.live import real_assembly as asm
    from forklift_core.live import real_autonomy as ra
    from forklift_core.live import real_run as rr
    from forklift_core.plant.real_vehicle import chassis_model_path

    record = {"s10a": str(s10a_path), "settings": str(settings_path), "vehicle": str(vehicle_path),
              "map_bundle": None if map_bundle is None else str(map_bundle), "transport_mode": transport_mode}
    try:
        record["hashes"] = {name: _sha(path) for name, path in (("s10a", s10a_path), ("settings", settings_path),
                                                                 ("vehicle", vehicle_path))}
        cfg = ra.load_s10a(s10a_path)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as err:
        record.update(assembled=False, refused=[f"settings_unreadable:{err}"])
        _write(record, out)
        return 2
    try:
        data = rr.read_settings(settings_path)
        occupancy, map_id = None, None
        if map_bundle is not None:
            map_id, occupancy = rr.read_map(map_bundle, cfg)
        vehicle, kin = rr.read_vehicle(vehicle_path)
        # the watches as the live assembly builds them (safety wiring design 4: one build_watches for both)
        watch_path = REPO / "config/real/safety_watch.yaml" if watch_path is None else watch_path
        watches = asm.build_watches(data, watch_path, vehicle.wheel_radius_m)
    except asm.AssemblyRefused as err:
        record.update(assembled=False, refused=err.reasons)
        _write(record, out)
        return 2
    record["watch"] = {"path": str(watch_path), "sha256": _sha(watch_path), "imu": watches.imu_policy}
    settings, planner, cap = rr.planning_settings(data, kin)
    try:
        if cfg.pallet_depth_m is None or cfg.pallet_width_m is None:
            raise asm.AssemblyRefused(ra.s10a_refusal(cfg, map_id))
        urdf = chassis_model_path(vehicle_path).parent / "forklift.urdf"
        geometry = rr.mission_geometry(urdf, cfg.pallet_depth_m, cfg.pallet_width_m, insert_m=rr.kind_insert_m(
            cfg.pallet_kind, size=(cfg.pallet_depth_m, cfg.pallet_width_m)))
        _, rear_offset, _ = rr.chassis_reference(urdf)
        hooks = asm.RealHooks(lift_m=lambda: float("nan"), odom_base=lambda: None, ready=lambda t, i: None,
                              started=lambda *a: None, record=lambda *a: None, geometry=geometry)
        core = asm.assemble(
            cfg=cfg, loaded_map_id=map_id, geometry=geometry, pallet_geometry=None, kinematics=kin,
            settings=settings, planner_config=planner, travel_config=planner, speeds=data["speeds"],
            mission_stages=data["mission_stages"], curvatures={"preview": cap},
            layer=SimpleNamespace(known_enabled=False), applied=(0.0, 0.0, 0.0),
            slam_tracker=SimpleNamespace(mode="none", applied=None), jobs=None, hooks=hooks,
            extra_options=rr.core_options(settings, rear_offset),
            stop_at_lift=transport_mode == "s10",
            full_transport_allowed=True)
    except asm.AssemblyRefused as err:
        record.update(assembled=False, refused=err.reasons)
        _write(record, out)
        return 2
    plan = rr.check_plan(cfg, planner, geometry, occupancy)
    record.update(asm.assembly_record(core, cfg, {"planner": cap, "tracker": cap, "preview": cap}),
                  assembled=True, check_plan=plan.status, ready="not_ready:link:no_state (dry assembly)")
    written = _write(record, out)
    # nothing placed in the settings is no failure: it is placed on the operating console's map (map placement D7)
    return 0 if (plan.success or plan.status == rr.NOT_PLACED) and written else 2


def run_refused(device: str | None, out: Path | None) -> int:
    """``--run`` without ``--hil``: nothing is opened. A device is refused by name before any transport exists (the
    real MCU's AUTO waits for S10's preconditions); without one the run names the HIL path."""
    reason = "device_refused:s10_preconditions" if device is not None else "run_needs_hil"
    _write({"run": False, "device": device, "refused": [reason], "opened": []}, out)
    return 2


REAL_FIRST_STATE_S = 2.0


def _resolve_or_refuse(args) -> str | None:
    """The mode for any entry (``main`` or a direct caller of ``run_real`` / ``run_hil`` / ``run_real_precheck``),
    always judged on the flags as they are now -- a mode resolved earlier on the same namespace is overwritten, never
    trusted, and the flags are never rewritten (Codex PR-c2 impl round 2 P1-1). ``args.transport_mode`` holds that
    judgement for the rest of this run: the assembly, the record and the end verdict read it through
    ``resolved_mode``, whatever the flags do afterwards (round 3 P2-1). The refusal, else None -- judged before
    anything is made (round 1 P1-1)."""
    mode, why = transport_mode(args)
    args.transport_mode = mode
    return why


def attended_or_all(args, facts, reasons) -> tuple:
    """``(refused, warned)``: every reason refused, or split by ``--attended`` (``real_preconditions.attended_split``)."""
    from forklift_core.live import real_preconditions as rp

    if args.attended is None:
        return reasons, []
    return rp.attended_split(facts, reasons, args.attended, args.stop_check, now=time.time())


def attended_refused(args) -> list:
    """``--stop-check`` is read by ``--attended`` alone, under a decision this code knows."""
    from forklift_core.live import real_preconditions as rp

    if args.attended is None:
        return [] if args.stop_check is None else ["stop_check_needs_attended"]
    return [] if args.attended in rp.ATTENDED_DECISIONS else ["attended_decision"]


def run_real_precheck(args) -> int:
    """U1's real path (plan 2.1, 2.4): open, read the identity and the first STATE, judge, print, close. The transport
    is never granted and nothing is written to the board."""
    sys.path.insert(0, str(REPO / "tools"))
    import real_loop_transport as rlt
    import yaml

    from forklift_core.live import real_preconditions as rp
    from forklift_core.live import real_run as rr
    from forklift_core.live.executor_lock import DeviceBusy
    from forklift_core.live.real_loop import real_host
    from forklift_core.live.synthetic import SyntheticRefused, device_identity  # noqa: F401 -- the pty refusal below
    from forklift_core.mcu_link.build_policy import Client

    why = _resolve_or_refuse(args)
    if why is not None:
        _write({"run": False, "refused": [why], "opened": []}, None)
        return 2
    record = {"run": False, "client": "real", "device": args.device, "opened": [],
              "transport_mode": args.transport_mode}
    if args.out is not None and not _plain_output(args.out, args.device):
        # the record never goes to a device (the board itself or an alias of it): nothing is written anywhere
        _write({**record, "refused": ["out_not_a_regular_file"]}, None)
        return 2
    if args.out is not None and os.path.lexists(args.out):
        # a REAL invocation never cuts an existing file -- another run's record, say (Codex U3e-1 impl round 1 P2-4)
        _write({**record, "refused": ["out_exists"]}, None)
        return 2
    if args.device is None:
        record["refused"] = ["real_needs_device"]
        _write(record, None)
        return 2
    bad = _inputs_refused({k: v for k, v in real_inputs(args).items() if k not in ("site_record", "registry")})
    bad += _vehicle_files_refused(args.vehicle) if not bad else []
    bad += attended_refused(args)
    if bad:  # a FIFO would block the judgement's read with the device lock held (Codex U3e-1 impl round 2 P2-3)
        record["refused"] = bad
        _write(record, None)
        return 2
    if _is_pty(args.device):
        record["refused"] = ["real_device_is_pty"]  # a real MCU never links by pty (the model's bench is HIL's)
        _write(record, None)
        return 2
    try:
        tr = rlt.RealTtyTransport.open(args.device)
    except DeviceBusy as busy:
        record["refused"] = [f"device_busy:{busy}"]
        _write(record, None)
        return 2
    except OSError as err:
        record["refused"] = [f"device_unopenable:{type(err).__name__}:{err}"]
        _write(record, None)
        return 2
    record["opened"] = [args.device]
    try:
        host = real_host(rr.RUN_HOST_CFG, client=Client.REAL)
        record["identity_events"] = [{"kind": e.kind, **dict(e.detail)} for e in host.link_identity(tr.usb_product)]
        end = time.monotonic() + REAL_FIRST_STATE_S
        while host.state is None and time.monotonic() < end:
            try:
                tr.receive(host, time.monotonic_ns())
            except rlt.DeviceLost as lost:
                record["refused"] = [f"device_lost:{lost}"]
                _write(record, None)
                return 2
            time.sleep(0.005)
        board = rr.board_facts(host, tr)
        record["board"] = board
        try:
            facts = rp.gather(record_path=args.preconditions, lidar_path=args.lidar_config, imu_path=args.imu_config,
                              settings_path=args.settings, s10a_path=args.s10a or REPO / "config/real/s10a.yaml",
                              layer_path=args.layer, budget_path=args.budget, vehicle_path=args.vehicle,
                              watch_path=args.watch, board=board, lift_timed_path=args.lift_timed)
            record["refused"], attended = attended_or_all(args, facts, rp.operating_preconditions(facts))
            # 17-a (Codex impl r1 P2-4): a raised pick's plan and C11 carry proof, as the operating run judges them
            record["refused"] += rr.precheck_lift_refusal(
                args.s10a or REPO / "config/real/s10a.yaml", args.settings, args.vehicle,
                ((facts.record or {}).get("items") or {}).get("lift"), by_time=facts.lift_by_time,
                timed_path=args.lift_timed)
            # refusal bundle 2 (plan 1.5 #11): what an operating run would go on with on nominal values; the exit
            # code is the refusals' alone
            record["warnings"] = rp.operating_warnings(facts) + attended
            record["imu_qualified"] = rp.imu_qualified(facts)
        except rp.GATHER_ERRORS as err:
            record["refused"] = [f"precondition:facts_unreadable:{type(err).__name__}:{err}"]
        from forklift_core.live import real_lift_plan as rlp

        record["hints"] = rlp.refusal_hints(record["refused"])  # 17-a: what to do (lead 2026-12-08)
        written = _write(record, args.out, exclusive=True)
        return 2 if record["refused"] or not written else 0
    finally:
        os.close(tr.fd)


# --- the operating REAL run (unlock U3e-1, docs/plans/2026-11-26-real-operating-assembly.md 6.1) ---------------------
# HIL / replay arguments that have no meaning on the operating run (refused, not ignored)
REAL_FORBIDDEN = (("hil", False), ("hil_model", None), ("hil_model_arg", None), ("hil_steer_play", None),
                  ("hil_inject", None),
                  ("hil_slam_bridge", None), ("replay", None), ("allow_synthetic", False), ("map_bundle", None),
                  ("hil_rate_rho", None))
# the HIL run's MCU clock-rate bound (plan 2026-12-10-rate-guard-autonomy-observe): the pty model's clock follows the
# host's MONOTONIC, and the operating 0.001 needs about 30 s of baseline on the HIL round trips (the teleop HIL tests'
# 0.05 verifies in about a second)
HIL_RATE_RHO = 0.05


def _hil_rate_rho(args) -> float:
    """The HIL run's rate bound: ``--hil-rate-rho``, else 0.05 -- but a replay (7r, a judgement run) keeps the
    operating 0.001 unless told otherwise (Codex plan r2 P2-2)."""
    from forklift_core.live import real_run as rr

    if args.hil_rate_rho is not None:
        return float(args.hil_rate_rho)
    return rr.RUN_RATE_RHO if getattr(args, "replay", None) is not None else HIL_RATE_RHO
def _rate_marks(args, prep) -> dict:
    """The run head's rate bound; a replay on any other bound than the operating one is no evidence (Codex impl r1
    P2-4: a relaxed bound verifies sooner and narrows nothing, so C14 and every judgement must not read it)."""
    from forklift_core.live import real_run as rr
    from forklift_core.live.synthetic import OUTPUT_MARKS

    rho = _hil_rate_rho(args)
    relaxed = prep.replay is not None and rho != rr.RUN_RATE_RHO
    return {"rate_rho": rho, **(dict(OUTPUT_MARKS, rate_rho_relaxed=True) if relaxed else {})}


LOOPBACK = ("127.0.0.1", "localhost", "::1")


def real_inputs(args) -> dict:
    """The operating run's configuration and record files (checked as regular files before the device opens). The day's
    stop check is one only when it is there: without it the attended try is warned (lead 2026-12-24)."""
    check = args.stop_check if args.stop_check is not None and os.path.exists(args.stop_check) else None
    return {"s10a": args.s10a or REPO / "config/real/s10a.yaml", "settings": args.settings, "vehicle": args.vehicle,
            "watch": args.watch, "layer": args.layer, "budget": args.budget, "lidar_config": args.lidar_config,
            "imu_config": args.imu_config,
            "preconditions": args.preconditions, "site_record": args.site_record, "registry": args.registry,
            "stop_check": check, **_owner_inputs(args)}


def _owner_inputs(args) -> dict:
    """With --imu-device: depth.yaml, and camera_owner.yaml when it exists (optional: absent is the diagnostic owner)."""
    if getattr(args, "imu_device", None) is None:
        return {}
    out = {"depth_config": args.depth_config}
    if os.path.lexists(args.camera_owner_config):
        out["camera_owner_config"] = args.camera_owner_config
    return out


def real_run_refused(args) -> list:
    """Step 1 (plan 6.1): everything judged before anything is opened -- the REAL run's own arguments, the HIL and
    replay arguments refused, the inputs regular files (a FIFO would block a read with the device lock held, Codex
    U3e-1 round 3 P2-3), the output folder new and the console's address."""
    out = [f"real_with_{name}" for name, default in REAL_FORBIDDEN if getattr(args, name, default) != default]
    if args.out is not None:
        out.append("real_run_takes_out_dir_not_out")  # the run keeps run.jsonl in --out-dir and prints its end
    if args.device is None:
        out.append("real_needs_device")
    elif _is_pty(args.device):
        out.append("real_device_is_pty")
    for name in ("scan_socket", "site_record", "bundle_root", "out_dir"):  # --slam-bridge omitted: launched
        if getattr(args, name) is None:
            out.append(f"real_needs_{name}")
    if args.duration_s is not None and not 0 < float(args.duration_s) <= 3600:
        out.append("duration_s")  # PR-c2 C10: omitted is an hour (real_run.session_duration)
    if args.out_dir is not None and os.path.lexists(args.out_dir):
        out.append("out_dir_exists")  # a run's record is never written over an earlier one
    out += _inputs_refused(real_inputs(args)) + attended_refused(args)
    if args.vehicle is not None and not any(r.endswith(":vehicle") for r in out):
        out += _vehicle_files_refused(args.vehicle)
    if args.host not in LOOPBACK and not args.console_lan:
        out.append("console_host_needs_console_lan")
    if args.console_lan and not args.console_origin_host:
        out.append("console_lan_needs_origin_host")
    return out


def _inputs_refused(inputs: dict) -> list:
    """Every input a regular file (``stat``: a FIFO, a device or a missing file refused by name)."""
    import stat as stat_

    out = []
    for name, path in inputs.items():
        if path is None:
            continue
        try:
            st = os.stat(path)
        except OSError:
            out.append(f"input_missing:{name}")
            continue
        if not stat_.S_ISREG(st.st_mode):
            out.append(f"input_not_regular:{name}")
    return out


def _vehicle_files_refused(vehicle) -> list:
    """The chassis model vehicle.yaml names and the URDF beside it -- read by the judgement too -- regular files
    (Codex U3e-1 implementation round 3 P2-2)."""
    import yaml

    from forklift_core.plant.real_vehicle import chassis_model_path

    try:
        params = chassis_model_path(vehicle)
    except (OSError, ValueError, TypeError, AttributeError, yaml.YAMLError) as err:
        return [f"input_unreadable:vehicle:{type(err).__name__}"]
    return _inputs_refused({"chassis_model": params, "chassis_urdf": params.parent / "forklift.urdf"})


def real_origin_hosts(args) -> tuple:
    hosts = ("127.0.0.1", "localhost")
    return hosts + ((str(args.console_origin_host),) if args.console_lan else ())


def new_run_id() -> str:
    """One executor start's run id: the durable recovery record's generation for this run's claim
    (docs/design/2026-12-03-p4-recovery-record.md: one run id per executor start, a new claim per reconnection)."""
    return uuid.uuid4().hex


def _operating_factory(rlt, run_id: str):
    """The operating board's opening with this run's recovery claim (transport plan PR-a 6): without it the
    transport's ``ownership`` is None and the loop's recovery tick, insert record and record close stay inert. The
    record lives in the vehicle's one state directory (``recovery_record.default_paths``)."""
    return lambda device: rlt.RealTtyTransport.open(device, claim=run_id)


def _record_state(sources) -> str | None:
    """--record-recognition: the folder kept, the reason it did not start, or None (no recognition feed)."""
    feed = getattr(sources, "recognition_feed", None)
    rec = getattr(feed, "recorder", None)
    return str(rec.folder) if rec is not None else getattr(feed, "record_error", None)


def _recorder_status(held) -> dict | None:
    rec = getattr(getattr(getattr(held, "sources", None), "recognition_feed", None), "recorder", None)
    return None if rec is None else rec.status()


def _camera_choice(args) -> None:
    """Review 18: ``--imu-device none`` is the operating run without the camera (``camera_off``, no IMU device);
    idempotent, so ``main`` and a direct ``run_real`` caller (the end-to-end child) read it alike."""
    if getattr(args, "imu_device", None) == "none":
        args.camera_off, args.imu_device = True, None
    elif not hasattr(args, "camera_off"):
        args.camera_off = False


def run_real(args, *, transport_factory=None, owner_factory=None) -> int:
    """The operating run (plan 6.1 steps 2-12). ``transport_factory(device)`` opens the board -- the real
    ``RealTtyTransport.open`` unless a test hands one in (the end-to-end test's pty; the CLI never does). The judgement
    is the assembly's own: nothing here can make it empty."""
    sys.path.insert(0, str(REPO / "tools"))
    import real_loop_transport as rlt

    from forklift_core import own_cores
    from forklift_core.live import real_run as rr
    from forklift_core.live.real_assembly import AssemblyRefused

    _camera_choice(args)  # review 18: a direct caller's --imu-device none, as main reads it
    refused = [why] if (why := _resolve_or_refuse(args)) is not None else []
    refused += [f"real_with_{n}" for n, on in (("hil", bool(getattr(args, "hil", False))),
                                                 ("replay", getattr(args, "replay", None) is not None)) if on]
    if refused:  # a direct caller skips main's checks: these never reach a folder or a device (round 1 P1-1)
        _write({"run": False, "refused": refused, "opened": []}, None)
        return 2
    run_id = new_run_id()
    factory = transport_factory or _operating_factory(rlt, run_id)
    stop = SignalStop()
    old = {s: signal.signal(s, lambda *_: stop.set()) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        out_dir = Path(args.out_dir)
        try:
            out_dir.mkdir(parents=True, exist_ok=False)
            record = rr.RunRecord(out_dir / "run.jsonl", opener=rr.exclusive_record_opener)
        except OSError as err:
            _write({"run": False, "refused": [f"record_unopenable:{type(err).__name__}:{err}"], "opened": []}, None)
            return 2
        end = {"t": "end", "reason": None, "opened": []}
        held = SimpleNamespace(run_id=run_id, tr=None, fd_closed=False, server=None, run=None, sources=None,
                               slam_launch=None, slam_socket=None, scan_path=None, scan_receiver=None, prep=None, trace=None, owner_hold=None,
                               owner_face=None, duration=None, body_code=None, final=None,
                               cores=own_cores.take())  # before the preparation: it starts the plan worker
        code = EXIT_FAILED
        try:
            code = _real_body(args, rlt, rr, AssemblyRefused, record, held, end, stop, factory,
                              owner_factory or _hold_d435i_owner)
        except Exception as err:  # noqa: BLE001 -- recorded as the end; the cleanup below still runs
            import traceback

            held.trace = traceback.format_exc()  # printed after the cleanup: no stderr write while the device is held
            end["reason"] = end["reason"] or f"exception:{type(err).__name__}:{err}"
            code = EXIT_FAILED
        finally:
            held.body_code = code
            ok = _real_cleanup(held, record, end)
            if held.trace:
                try:
                    sys.stderr.write(held.trace)
                except Exception:  # noqa: BLE001 -- a closed stderr changes nothing once the device is released
                    pass
        # PR-c2: the one final verdict the console was shown (record incomplete -> 3; a kept claim or camera -> 1)
        final = getattr(held, "final", None) or rr.final_verdict(code, ok, end)
        return final["exit"]
    finally:
        own_cores.give_back()
        for s, h in old.items():
            signal.signal(s, h)


def _remaining(deadline: float) -> float:
    return deadline - time.monotonic()


def _open_board(factory, device, rlt, held, end) -> int | None:
    """Step 4's opening: None with ``held.tr`` set, or the exit code with the end row's reason. A claim whose release
    timed out after a failed opening (Codex P4b-1 round 1 P2-1) kept the fd: ``release_timeout``, a failure."""
    from forklift_core.live.executor_lock import DeviceBusy

    try:
        held.tr = factory(device)
    except rlt.ClaimReleaseTimeout as err:
        held.release_timeout = True
        end["release_timeout"] = True
        end["reason"] = f"release_timeout:open:{err}"
        return EXIT_FAILED
    except DeviceBusy as busy:
        end["reason"] = f"device_busy:{busy}"
        return 2
    except OSError as err:
        end["reason"] = f"device_unopenable:{type(err).__name__}:{err}"
        return 2
    return None


def _bundled_spec():
    """(spec, sha256 of the measurement bytes) of the bundled toy pallet, or None when the file does not build
    (recognition then stays off as ``no_spec``; the run goes on)."""
    import hashlib

    try:
        import yaml

        if str(REPO) not in sys.path:
            sys.path.insert(0, str(REPO))  # tools.bundled_spec imports tools.bundled_pallet_model
        from tools.bundled_spec import DEFAULT_MEASUREMENTS, build

        raw = Path(DEFAULT_MEASUREMENTS).read_bytes()
        return build(yaml.safe_load(raw.decode("utf-8"))), hashlib.sha256(raw).hexdigest()
    except Exception:  # noqa: BLE001 -- optional: an unreadable file turns recognition off, never the run (r3 P2-3)
        return None


def _hold_d435i_owner(cfgs, keep=None):
    """The D435i owner from the configs prep kept (5b-2b): its serial locked, the owner built with that lock; nothing
    written to the device until the holder starts it. ``keep``: ``(serial, lock)`` after a #27 reset."""
    from d435i_owner import hold_d435i

    return hold_d435i(cfgs.depth, cfgs.camera, accel_hz=cfgs.imu.accel_hz, gyro_hz=cfgs.imu.gyro_hz,
                      accel_gap_s=cfgs.gap_max_s, provisional_ring=True, keep=keep)


def _hold_camera(rr, prep, held, end, owner_factory) -> int | None:
    """Step 5b (5b-2 plan step 4): the camera's lock and owner, then -- under that lock -- the owner's files compared
    with prep's bytes (``config_changed_since_prep``), then the owner started and its IMU face kept for the sources.
    From the lock on, the run's cleanup owns it (``_close_camera``): released if never started, closed then released
    once a start was tried. None, or the exit code with the end row's reason; no byte has gone to the board."""
    from forklift_core.sensors.device_lock import CameraLockRefused

    def refuse(reasons):
        end["reason"] = f"refused:{reasons}"
        end["refused"] = list(reasons)
        return 2

    cfgs = rr.owner_configs(prep.owner_files)
    try:
        held.owner_hold = hold = owner_factory(cfgs)
    except CameraLockRefused as err:
        return refuse([f"camera:{err}"])
    except (RuntimeError, ImportError, OSError) as err:
        return refuse([f"camera_unopenable:{type(err).__name__}:{err}"])
    changed = rr.owner_config_changed(prep.paths, prep.hashes)
    if changed:
        return refuse(changed)
    try:
        hold.start()
    except (RuntimeError, OSError, ValueError) as err:
        return refuse([f"camera_start_failed:{type(err).__name__}:{err}"])
    import d435i_owner as d4  # the factory already imported it (the SDK is imported by hold_d435i, not here)

    missing = hold.owner.wait_first(d4.FIRST_SAMPLE_S)
    if missing and hold.owner.loss_probe() is None:  # a reported loss is the loss path's, never a reset (r1 P2-2)
        # #27 (lead 2026-12-07): a stream that never started -- the owner closed with its serial's lock kept, the
        # device hardware-reset once, a fresh owner on that serial started again; before the sources and the console,
        # never while driving. What stays wrong is a warning, not a refusal (Codex #27 r1 P2-3): the run goes on and
        # C7 judges the accelerometer as always (imu:unqualified keeps the autonomy off)
        t0 = time.monotonic()
        reset = getattr(owner_factory, "reset_device", None) or d4.reset_device  # a test factory brings its own
        still, why = list(missing), None
        try:
            new, info = d4.reset_and_rehold(
                hold, lambda serial, lock: owner_factory(cfgs, keep=(serial, lock)), reset=reset,
                # a loss reported while the owner closed is the loss path's: no reset (Codex #27 r2 P2-4)
                go=lambda owner: None if owner.loss_probe() is None else f"lost:{owner.loss_probe()}")
        except Exception as err:  # noqa: BLE001 -- a close, reset or rebuild that failed: the camera is off
            info, why = {}, f"{type(err).__name__}: {err}"
            if hold.lock is None:  # the old owner closed and its lock handed on (released by the failure)
                held.owner_hold = None
        else:
            held.owner_hold = hold = new
            changed = rr.owner_config_changed(prep.paths, prep.hashes)
            if changed:
                return refuse(changed)
            try:
                hold.start()
            except Exception as err:  # noqa: BLE001 -- the fresh owner did not start: the camera is off
                why = f"camera_start_failed:{type(err).__name__}:{err}"
            else:
                still = hold.owner.wait_first(d4.FIRST_SAMPLE_S)
                if hold.owner.loss_probe() is not None:
                    still = []  # lost meanwhile: the loss path's
        held.camera_reset = {"missing": list(missing), "still_missing": list(still), "why": why, **info,
                             "spent_s": time.monotonic() - t0}
        end["camera_reset"] = dict(held.camera_reset)
        if why is not None:
            held.camera_off_reason = f"camera_reset:{why}"  # no owner face, no recognition; the run goes on
            return None
        # what stays silent takes away only what rests on it (Codex #27 r2 P2-5): no accel -> no IMU face (C7 reads it
        # as unqualified at once, not only at the arming gate); no depth -> no recognition feed
        if "a" in still:
            held.imu_off_reason = "camera_reset:accel_silent"
        if "depth" in still:
            held.recognition_off_reason = "camera_reset:depth_silent"
    try:
        held.owner_face = hold.owner.imu_face()
    except (RuntimeError, OSError, ValueError) as err:
        return refuse([f"camera_start_failed:{type(err).__name__}:{err}"])
    return None


def _close_camera(held, end) -> None:
    """The owner closed after the sources (the IMU face detached first), then its lock released; a failed close keeps
    the lock (the process end frees it) and is named in the end row."""
    hold = getattr(held, "owner_hold", None)
    if hold is None:
        return
    try:
        hold.close()
    except Exception as err:  # noqa: BLE001 -- the record still closes
        end["camera_close_failed"] = f"{type(err).__name__}: {err}"



def _screen_lines(lines) -> None:
    """The start's warning lines on stderr, one each. A stderr that cannot be written (its reader gone: a broken pipe)
    drops the rest: the record keeps every warning, and a screen line is never a reason to stop the start (refusal
    bundle 2, Codex impl r2 P2-3)."""
    for line in lines:
        try:
            print(line, file=sys.stderr, flush=True)
        except OSError:
            return


def _launches(args) -> bool:
    """--slam-bridge omitted or ``launch``: the run starts its own operating bridge (slam launch hook 1.1)."""
    return getattr(args, "slam_bridge", None) in (None, SLAM_LAUNCH)


def _slam_cores(text: str) -> str:
    from forklift_core import own_cores

    own_cores.slam_text(text)
    return text


def _slam_bridge(args, prep, held, end, record, stop, deadline) -> int | None:
    """Step 3c: ``held.slam_socket`` -- the launched bridge's (``held.slam_launch``, closed by the cleanup) or the given
    one (a warning row and screen line) -- or the exit code of a refused launch, which opens nothing."""
    from forklift_core import own_cores
    from forklift_core.live import real_slam_launch as rsl

    held.slam_launch = None
    if not _launches(args):
        held.slam_socket = str(args.slam_bridge)
        record.put({"t": "warning", "kind": "slam_bridge_given", "socket": held.slam_socket})
        _screen_lines([f"slam_bridge_given: the run attaches to {held.slam_socket} (a bridge started by hand)"])
        return None
    try:
        held.slam_launch = rsl.start(prep, out_dir=Path(args.out_dir), timeout_s=max(0.001, _remaining(deadline)),
                                     stop=stop, cpuset=own_cores.slam_text(getattr(args, "slam_cores", "others")))
    except rsl.LaunchRefused as err:
        end["reason"] = f"refused:{[err.reason]}"
        end["refused"] = [err.reason]
        end["slam_launch"] = {"reason": err.reason, "detail": err.detail}
        _screen_lines([f"{err.reason}: the SLAM bridge did not start" + (f" ({err.detail})" if err.detail else "")])
        return 2
    held.slam_socket = held.slam_launch.socket
    record.put({"t": "slam_launch", "socket": held.slam_socket, "warnings": list(held.slam_launch.warnings),
                "record": str(getattr(held.slam_launch, "record", ""))})
    _screen_lines([f"slam_launch_warning: {w}" for w in held.slam_launch.warnings])
    return None


def _site_values(src, *, row=None, hashes=None) -> dict:
    """The values the current-site check compares: the four paths (resolved) and the registration, from the run
    (``src`` its RunPaths, with its prepared row and hashes) or from the pointer (``src`` the pointer dict)."""
    from forklift_core.live import site_pointer as sp

    get = (lambda k: src.get(k)) if isinstance(src, dict) else (lambda k: getattr(src, k, None))
    out = {k: (os.path.realpath(get(k)) if get(k) is not None else None) for k in sp.PATH_FIELDS}
    if isinstance(src, dict):
        out.update({k: src.get(k) for k in ("registration_id", "map_id", "s10a_sha256", "site_record_sha256")})
    else:
        out.update(registration_id=(row or {}).get("registration_id"), map_id=(row or {}).get("map_id"),
                   s10a_sha256=(hashes or {}).get("s10a"), site_record_sha256=(hashes or {}).get("site_record"))
    return out


def _current_site(prep, end, stop=None, deadline=None) -> int | None:
    """Step 3c's check (``site_pointer.current_site_refusal``): None when the prepared registration is the current
    one, else exit 2 with the reasons, and the end row's ``current_site`` naming the run's values beside the
    pointer's -- what has to match (lead 2026-12-08: the reason and the value to match shown). The registry's lock is
    waited on only to the start deadline and not past a signal (Codex impl round 1 P2-1)."""
    from forklift_core.live import site_pointer as sp

    site = getattr(prep, "site", None)
    row = getattr(site, "row", None) or {}
    hashes = getattr(prep, "hashes", None) or {}
    stale = sp.current_site_refusal(prep.paths, row=row, s10a_sha256=hashes.get("s10a"),
                                    site_record_sha256=hashes.get("site_record"),
                                    wait_s=max(0.001, _remaining(deadline)), stop=stop)
    if not stale:
        return None
    if stop is not None and stop.is_set() or stale == [f"{sp.STALE}:stopped"]:
        end["reason"] = "signal"
        return EXIT_FAILED
    run = _site_values(prep.paths, row=row, hashes=hashes)
    try:
        ptr = _site_values(sp.read_pointer(prep.paths.bundle_root))
    except (ValueError, OSError, TypeError) as err:
        ptr = {"error": str(err)}
    end["reason"] = f"refused:{list(stale)}"
    end["refused"] = list(stale)
    end["current_site"] = {"run": run, "pointer": ptr}
    lines = []
    for why in stale:
        key = why.split(":")[-1]
        if key in run:
            lines.append(f"{why}: this run {run.get(key)} / current site {ptr.get(key, ptr.get('error'))}")
        elif key == "registry_busy":
            lines.append(f"{why}: a registration holds the registry until the start deadline; start again once it ends")
        else:
            lines.append(f"{why}: register again or give the current site's files ({sp.POINTER} under the bundle root)")
    _screen_lines(lines)
    return 2


def named_table(args):
    """The ``--steer-link`` file, or None (not given, or ``none``)."""
    named = getattr(args, "steer_link", None)
    return None if named is None or str(named) == "none" else named


def run_paths(args):
    """The operating run's files and options, as its preparation takes them."""
    from forklift_core.live import real_run as rr

    # the truck's own table unless told (lead 2026-12-23); one named that does not read is refused, not run without
    link, off = rr.default_steer_link() if args.steer_link is None else (named_table(args), None)
    return rr.RunPaths(s10a=real_inputs(args)["s10a"], settings=args.settings, vehicle=args.vehicle, watch=args.watch,
                       layer=args.layer, budget=args.budget, hil=False,
                       lidar_config=args.lidar_config, imu_config=args.imu_config, preconditions=args.preconditions,
                       site_record=args.site_record, registry=args.registry, bundle_root=args.bundle_root,
                       imu_owner=args.imu_device is not None, depth=args.depth_config,
                       camera_owner=args.camera_owner_config, full_transport=resolved_mode(args) == "full",
                       one_mission=args.one_mission,
                       attended=args.attended, stop_check=args.stop_check,
                       insert_depth_check=args.insert_depth_check,
                       insert_follow_slam=args.insert_follow_slam, lift_timed=args.lift_timed,
                       swing_creep=args.swing_creep, cusp_presteer=args.cusp_presteer, wheel_start=args.wheel_start,
                       leg_ends="off" if LEG_ENDS_OFF.exists() else args.leg_ends,
                       short_ways="off" if LONG_WAYS.exists() else args.short_ways,
                       wheel_off="ends" if WHEEL_OFF_ENDS.exists() else "told",
                       narrow_aisle=args.narrow_aisle,
                       c_relook=args.c_relook, steer_link=link, steer_link_off=off,
                       insert_depth_dir=None if args.out_dir is None else Path(args.out_dir))


def _real_body(args, rlt, rr, AssemblyRefused, record, held, end, stop, factory, owner_factory) -> int:
    if str(REPO) not in sys.path:
        sys.path.insert(0, str(REPO))  # console.live, as tools/teleop_bridge.py
    from console.live.server import LiveServer, MediaStore  # noqa: F401 -- imported before the device opens

    from forklift_core import own_cores
    from forklift_core.live.real_loop import real_host
    from forklift_core.mcu_link.build_policy import Client

    # step 3: the preparation (the operating paths: the site record, the registry, the bundle root)
    paths = run_paths(args)
    try:
        held.prep = prep = rr.prepare_run(paths, stop=stop)
    except AssemblyRefused as err:
        end["reason"] = f"refused:{err.reasons}"
        end["refused"] = list(err.reasons)
        return 2
    except rr.RunCancelled:
        end["reason"] = "signal_while_preparing"
        return EXIT_FAILED
    try:
        startup = rr.run_time_setting(prep.data, "real_startup_max_s", 30.0)
    except AssemblyRefused as err:  # a malformed setting is a structural refusal, before the device (impl r1 P3)
        end["reason"] = f"refused:{err.reasons}"
        end["refused"] = list(err.reasons)
        return 2
    deadline = time.monotonic() + startup
    record.put(rr.header_row(prep, synthetic=False, extra={"client": "real", "device": str(args.device),
                                                           "run_id": getattr(held, "run_id", None),
                                                           # the requested duration (None: computed once the
                                                           # sources are assembled, in the session row; PR-c2 C10)
                                                           "duration_s": None if args.duration_s is None
                                                           else float(args.duration_s),
                                                           "transport_mode": resolved_mode(args),
                                                           "attended": args.attended,
                                                           "console_lan": bool(args.console_lan),
                                                           "slam_bridge": "launch" if _launches(args)
                                                           else "given",
                                                           "blas": {k: v for k, v in os.environ.items() if k.endswith("_NUM_THREADS")}}))
    record.put({"t": "own_cores", "run": getattr(held, "cores", None), "others": own_cores.others_text(),
                "slam": own_cores.slam_text(getattr(args, "slam_cores", "others"))})
    _screen_lines(rr.run_warning_lines(prep))  # a warned survey map: one screen line each, the head row keeps figures
    # refusal bundle 2 (plan 2.2 path 2): the nominal-value warnings, one screen line each, before the board opens
    _screen_lines(rr.precondition_warning_lines(prep))
    # step 3b: the scan socket, this run's own under the receiver's lifetime lock (④a Task 1), claimed before the
    # board (Codex ④a impl round 1 P2): a live receiver's name is refused with nothing opened, a stale one replaced
    # inside the lock, and only the inode bound here is removed at the end -- an ending run's cleanup never unlinks a
    # newer run's receiver (impl round 1 P2-2)
    from forklift_core.sensors.scan_receiver import ReceiverBusy

    try:
        _claim_scan_socket(args.scan_socket, held)
    except ReceiverBusy as busy:
        end["reason"] = _scan_busy_reason(busy)
        return 2
    except OSError as err:
        end["reason"] = f"scan_socket:{type(err).__name__}:{err}"
        return 2
    if stop is not None and stop.is_set():  # a signal during the claim: the board is never opened (round 2 P2)
        end["reason"] = "signal"
        return EXIT_FAILED
    # step 3c (2026-12-08 slam launch hook): the operating SLAM bridge, this run's own unless a socket is given, then
    # the current site checked right before the board (launcher plan 1.2: the window from the check to the board is
    # the shortest it can be); either refusal opens nothing
    code = _slam_bridge(args, prep, held, end, record, stop, deadline)
    if code is not None:
        return code
    code = _current_site(prep, end, stop, deadline)
    if code is not None:
        return code
    if stop is not None and stop.is_set() or _remaining(deadline) <= 0:
        end["reason"] = "signal" if stop is not None and stop.is_set() else "real_startup_slow:slam_launch"
        return EXIT_FAILED
    # step 4: the board, its lock taken on the opened fd, its identity read from that fd
    code = _open_board(factory, args.device, rlt, held, end)
    if code is not None:
        return code
    tr = held.tr
    end["opened"].append(str(args.device))
    host = real_host(rr.RUN_HOST_CFG, client=Client.REAL)
    tr.on_event = record.put
    for e in host.link_identity(tr.usb_product):
        record.put({"t": "identity", "kind": e.kind, **dict(e.detail)})
    # step 5: the first STATE (a REAL board: the transport keeps it; never the HIL check)
    while tr.first_state is None:
        if stop.is_set():
            end["reason"] = "signal"
            return EXIT_FAILED
        if _remaining(deadline) <= 0:
            end["reason"] = "real_startup_slow:first_state"
            return EXIT_FAILED
        try:
            tr.receive(host, time.monotonic_ns())
        except rlt.DeviceLost as lost:
            end["reason"] = f"device_lost:{lost}"
            return EXIT_FAILED
        time.sleep(0.005)
    boot = int(tr.first_state.boot_id)
    # step 5b (5b-2b): the camera, locked after the board and before the sources; its files judged under its lock
    if args.imu_device is not None:
        code = _hold_camera(rr, prep, held, end, owner_factory)
        if code is not None:
            return code
        reset = getattr(held, "camera_reset", None)
        if reset is not None:
            # #27: the reset's own time is the start's, not a slow step's; what stayed wrong is a warning
            deadline += float(reset["spent_s"])
            record.put({"t": "warning", "kind": "camera_reset", **reset})
            tail = (f"; the camera is off ({reset['why']}): no recognition, C7 keeps the autonomy off" if reset["why"]
                    else f"; still silent: {','.join(reset['still_missing'])}" if reset["still_missing"] else "")
            _screen_lines([f"camera_reset: {','.join(reset['missing'])} did not start; the D435i was reset once"
                           + tail])
    # step 6: the sources, on a copy of the receiver claimed in step 3b
    try:
        sock = _scan_copy(held)
    except OSError as err:
        end["reason"] = f"scan_socket:{type(err).__name__}:{err}"
        return 2
    try:
        spent = _start_place(rr, prep, host, tr, sock, record, stop)
    except rlt.DeviceLost as lost:
        sock.close()
        end["reason"] = f"device_lost:{lost}"
        return EXIT_FAILED
    deadline += spent  # its own time, not a slow step's
    try:
        camera_off = getattr(held, "camera_off_reason", None)
        imu_off = camera_off or getattr(held, "imu_off_reason", None)
        recognition_off = camera_off or getattr(held, "recognition_off_reason", None)
        owner = None if held.owner_hold is None or recognition_off else held.owner_hold.owner
        held.sources = sources = rr.make_real_sources(prep, host, tr, scan_sock=sock, slam_socket=held.slam_socket,
                                                      imu_device=None if imu_off else held.owner_face,
                                                      connect_timeout_s=max(0.001, _remaining(deadline)),
                                                      owner=owner,
                                                      recognition_spec=None if getattr(owner, "ring", None) is None
                                                      else _bundled_spec(),
                                                      insert_deck_dir=Path(args.out_dir) / "insert_deck",
                                                      # the round tool's own switch (tools/hwday/pallet_go.py): one file for both
                                                      insert_steer_file=Path.home() / "hwday_looks" / "insert_steer",
                                                      record_recognition_dir=Path(args.out_dir) / "recognition"
                                                      if getattr(args, "record_recognition", False) else None)
        if args.imu_device is not None:  # C7's answer for the owner's IMU, with its reason (5b-2 plan step 5)
            record.put({"t": "imu_c7", "qualified": bool(sources.imu_qualified),
                        "reason": imu_off or sources.imu_reason})
        # the recognition feed (2026-12-05 feed plan): on, or off with its reason -- never a refusal of the run
        record.put({"t": "recognition_feed", "on": sources.recognition is not None,
                    "reason": "imu_device_none" if getattr(args, "camera_off", False)
                    else recognition_off or sources.recognition_reason,
                    "warnings": None if sources.recognition is None or sources.recognition.warnings is None
                    else sources.recognition.warnings(),
                    **({"record": _record_state(sources)} if getattr(args, "record_recognition", False) else {})})
        # step 7: the assembly -- its operating judgement kept on the run (plan 6.1)
        held.run = run = rr.assemble_run(prep, sources, events=record.put)
        run.loop.start_choice = prep.start_choice
        run.loop.leave_place = lambda pose, by: _write_place(prep, run, pose, by)
        run.loop.run_id = held.run_id  # 10b-2 (Codex round 4 P3): the handoff joins the run record by it
        reset = getattr(held, "camera_reset", None)
        if reset is not None:  # #27: the console's preconditions show it first (user 2026-12-08: the reason on top)
            run.loop.camera_notice = {"missing": list(reset["missing"]), "still_missing": list(reset["still_missing"]),
                                      "why": reset["why"], "camera_off": bool(camera_off),
                                      "imu_off": bool(imu_off), "recognition_off": bool(recognition_off)}
        held.duration = rr.session_duration(requested_s=args.duration_s)  # PR-c2 C10
    except AssemblyRefused as err:
        from forklift_core.live import real_lift_plan as rlp

        end["reason"] = f"refused:{err.reasons}"
        end["refused"] = list(err.reasons)
        hints_ = rlp.refusal_hints(err.reasons)
        if hints_:  # 17-a: the refusal comes before the console -- its remedy on the end row and stderr
            end["hints"] = hints_
            for h_ in hints_:
                print(f"{h_['reason']}: {h_['text']}", file=sys.stderr, flush=True)
        return 2
    if stop.is_set() or _remaining(deadline) <= 0:
        end["reason"] = "signal" if stop.is_set() else "real_startup_slow:assembly"
        return EXIT_FAILED
    # step 8: the permission -- every STATE that came during the assembly read first, until nothing is pending and the
    # device is not hung up (a reboot, a bad build or a lost device since the first STATE refuses), then the judgement
    # the assembly passed on, on the boot the first STATE named (impl round 1 P2-1: one read could leave some behind)
    why = _drain(tr, host, deadline, stop, rlt)
    if why is not None:
        end["reason"] = why
        return EXIT_FAILED
    end["judgement"] = run.judgement
    if not tr.grant(run.judgement, boot):
        end["reason"] = "grant_refused"
        return 2
    # step 9 (console): within what is left of the start, its late bind closed by the cancel flag
    cancel = threading.Event()
    store = MediaStore()
    _console_map(prep, run, store)
    held.server = server = LiveServer(prep.channels, store, prep.welcome, host=args.host, port=args.port,
                                      web_root=Path(args.web_root) if args.web_root else None, cancel=cancel,
                                      origin_hosts=real_origin_hosts(args))
    try:
        left = _remaining(deadline)
        if left <= 0:
            raise RuntimeError("no time left")
        server.start(timeout_s=left)
    except RuntimeError:
        cancel.set()
        server._ready.wait(2.0)  # noqa: SLF001 -- a bind after the flag closes itself
        end["reason"] = "real_startup_slow:console"
        return EXIT_FAILED
    if stop.is_set() or _remaining(deadline) <= 0:  # a signal or the start's end while the console bound
        end["reason"] = "signal" if stop.is_set() else "real_startup_slow:console"
        return EXIT_FAILED
    started = {"console": f"http://{args.host}:{server.port}/", "port": server.port, "session_epoch": prep.epoch}
    if args.console_lan:
        # the 2026-10-13 console decision: authentication later -- until then anyone on this network may take the lease
        started["warning"] = "console_lan: no authentication -- anyone who can reach this address may take the lease"
        record.put({"t": "warning", "kind": "console_lan", "host": args.host, "origin_host": args.console_origin_host})
    print(json.dumps(started), flush=True)
    # step 10: the session and the run; from the session's first act every exit goes through the closing
    end["duration"] = held.duration
    _hub_gate(args, run)
    reason, closing = _run_session(run, sources, held.duration["applied_s"], stop, record, held, end,
                                   duration=held.duration)
    try:
        _leave_place(prep, run)
    except Exception as err:  # noqa: BLE001 -- the next start looks at the whole map without it
        end.setdefault("end_fields_error", f"leave_place:{type(err).__name__}:{err}")
    # step 11: the permission revoked and the fd released at once (the lock with it), the blocking cleanup after
    _release_device(held, "closing")
    _hub_verdict(args, closing, reason)
    # PR-c2 exit contract: the body's verdict -- the end cause kept, the verdict beside it; the full transport needs
    # mission_done with this claim's insert record closed (after the close wait above)
    try:
        loop = run.loop
        ir = getattr(loop, "_insert_record", None)
        end["insert_record"] = None if ir is None else {k: ir.get(k) for k in ("recovery_id", "mission_id", "state")}
        try:  # refusal bundle 1 (plan 2.6): the SLAM end's class and the teleop line's evidence
            end["slam_end"] = loop.slam_end_fields(time.monotonic_ns())
        except Exception as err:  # noqa: BLE001 -- no SLAM end is no teleop line
            end.setdefault("end_fields_error", f"slam_end:{type(err).__name__}:{err}")
        return rr.operating_verdict(end, closing, reason, list(loop.session.results), mode=resolved_mode(args),
                                    insert_record=ir, closes_under_way=loop.closes_under_way())
    except Exception as err:  # noqa: BLE001 -- no verdict is no clean run
        end.setdefault("end_fields_error", f"verdict:{type(err).__name__}:{err}")
        end["verdict"] = "end_fields_error"
        return EXIT_FAILED


def _start_place(rr, prep, host, tr, sock, record, stop) -> float:
    """Step 6a (docs/plans/2026-12-25-operating-start-place.md): where on the map the truck stands, by its own scans. One
    place: the run starts there. Several or none: it comes up at the survey's start, held until a person says
    (``prep.start_choice``). Returns the seconds it took."""
    from forklift_core.live import start_place as sp
    from forklift_core.live.real_loop import START_TOL_M, START_TOL_RAD
    from forklift_core.live.real_sources import RealScanSource

    if prep.map_grid is None or prep.lidar is None:
        record.put({"t": "start_place", "status": "no_map", "start_rear": list(prep.cfg.start_rear)})
        return 0.0  # no map of the place to look on
    began = time.monotonic()
    src = RealScanSource(sock, prep.lidar, prep.start_ns)

    def read_scans():
        now = time.monotonic_ns()
        src.scan_source_events(now)
        got = src.scans(now)
        if src.fatal is not None:  # what ends a run ends it here too: the run's own source starts anew on this socket
            raise rr.AssemblyRefused([src.fatal])
        return got

    left = sp.read_place(prep.paths.bundle_root, prep.map_id)
    try:
        got = sp.look_now(prep, read_board=lambda: tr.receive(host, time.monotonic_ns()), board=lambda: sp.board_of(host.state),
                          read_scans=read_scans, now_s=lambda: (time.monotonic_ns() - prep.start_ns) / 1e9, left=left,
                          look_config=REPO / "config/real/goto_look.yaml", stopped=stop.is_set)
    except (OSError, ValueError) as err:  # a settings file that does not read
        got = {"status": "none", "pose": None, "candidates": [], "why": f"error:{type(err).__name__}:{err}"[:200]}
    if got["status"] == "found":
        if got["seed"] == "person_unmatched":
            sp.forget_place(prep.paths.bundle_root)  # good for one start: the next looks at the whole map again
        if not sp.at_start(got["pose"], prep.cfg.start_rear, START_TOL_M, START_TOL_RAD):
            prep.cfg = replace(prep.cfg, start_rear=tuple(got["pose"]))
    else:
        prep.start_choice = {"id": uuid.uuid4().hex[:8], "candidates": got["candidates"], "why": got["why"], "said": False}
    prep.start_known = sp.known({**got, "pose": prep.cfg.start_rear}, left)  # of the pose the run starts from
    record.put({"t": "start_place", **got, "start_rear": list(prep.cfg.start_rear), "known": prep.start_known})
    if prep.start_choice is not None:
        _screen_lines([f"start_place: {got['why']}: the truck's place on the map is the operator's to say"])
    return time.monotonic() - began


def _write_place(prep, run, pose, by: str) -> bool:
    from forklift_core.live import start_place as sp

    return sp.write_place(prep.paths.bundle_root, map_id=prep.map_id, pose=pose, board=sp.board_of(run.loop.host.state), by=by)


def _leave_place(prep, run) -> None:
    """The truck's place at the run's end, for the next console's start (``start_place``)."""
    loop = run.loop
    if loop.start_choice is None and loop.manual_only is None and (rear := loop.rear_in_map()) is not None:
        _write_place(prep, run, rear, "operating")


def _console_map(prep, run, store) -> None:
    """The survey map for the console's map (docs/plans/2026-12-17-map-placement.md 4), made once before the session: the
    teleop site map's own picture, put where the server serves it, its declaration in ``real_status.map``. A map that
    cannot be drawn is a note: the run needs no picture. The truck's outline goes into the welcome with it."""
    import numpy as np

    from console.vehicle_outline import DLS08_MEASURED_CHASSIS

    prep.welcome["capabilities"]["chassis"] = dict(DLS08_MEASURED_CHASSIS)
    placement = getattr(run.loop, "placement", None)
    if placement is None:
        return
    try:
        import teleop_site_map as tsm

        grid, occ = prep.map_grid, prep.occupancy
        if grid is not None:
            data, origin, res = np.asarray(grid.data), grid.origin, float(grid.resolution_m)
        else:
            data = np.where(np.asarray(occ.occupied).T, 100, 0).astype(np.int8)
            origin, res = (occ.origin_x_m, occ.origin_y_m), float(occ.resolution_m)
        h, w = data.shape
        site = tsm.SiteMap(map_id=prep.map_id, registration_id=None, start_pose=tuple(prep.cfg.start_rear),
                           origin_m=(float(origin[0]), float(origin[1])), resolution_m=res, width=int(w), height=int(h),
                           png=tsm.encode_png(data), label=tsm.LABEL_SITE, source="site")
        store.put_static(site.url, "image/png", site.png)
        placement.site_map = site.declaration()
    except Exception as err:  # noqa: BLE001 -- the page shows the truck and the spots without it
        print(json.dumps({"map_picture": f"off: {type(err).__name__}: {err}"}), file=sys.stderr, flush=True)


def _hub_gate(args, run) -> None:
    """A hub-started run (plan 2026-12-10-console-hub 3): the hand-over gate before the session's first act."""
    if getattr(args, "handover_gate", False):
        run.loop.set_handover(HandoverGate())


def _hub_verdict(args, closing, reason) -> None:
    """The closing's verdict for the console hub's ``--hub-fd`` (confirmed only on a confirmed closing DISARM)."""
    if getattr(args, "hub_fd", None) is None:
        return
    ok = closing == "confirmed"
    write_close_verdict(args.hub_fd, mode="operating", stop="confirmed" if ok else "unconfirmed",
                        reason=None if ok else str(closing), detail={"end_reason": reason})


def _run_session(run, sources, duration_s, stop, record, held, end, duration=None):
    """Step 10: the session, the run and -- whatever ends it, a non-Exception too -- the closing, with the closing's
    verdict and times in the end row before anything propagates (impl round 5 P3). No stderr write before the closing:
    a closed or full pipe would skip or stall it while the device is held, so the trace is kept as text and printed
    after the device is released (impl round 4 P2-2)."""
    reason = closing = None
    try:
        now = time.monotonic_ns()
        run.start_session(now)
        record.put({"t": "session", "ns": now, **({} if duration is None else {"duration": duration})})
        try:  # PR-c2 4b: the full transport without row 4b's approval starts with that warning
            run.loop.start_warnings(run.loop._t(now))  # noqa: SLF001
            issues = getattr(run.loop, "inside_free_start_issues", None)
            if isinstance(issues, dict):  # the end names the states row 4b could not free (round 6 P2)
                end["inside_free_unapproved"] = sorted(issues)
        except Exception as err:  # noqa: BLE001 -- a warning never stops the session
            end.setdefault("end_fields_error", f"start_warnings:{type(err).__name__}:{err}")
        run.freeze_gc = True  # the start-up's objects frozen out of the collections, once before the first tick
        reason = run.run(float(duration_s), stop=stop, record=record)
    except Exception as err:  # noqa: BLE001 -- the closing below still runs while the link lives
        import traceback

        held.trace = traceback.format_exc()
        reason = f"exception:{type(err).__name__}:{err}"
    finally:
        end["reason"] = reason or end["reason"] or "exception:BaseException"
        try:
            closing = run.close(record=record)
        except Exception as err:  # noqa: BLE001
            closing = f"closing_exception:{type(err).__name__}:{err}"
        end["closing"] = closing
        try:  # the IMU delay spread's final row, after the closing (5b-2 plan step 6)
            pace = getattr(run, "imu_delay", None) or rr_imu_pace()
            pace.tick(getattr(sources, "imu", None), record, time.monotonic_ns(), final=True)
        except Exception as err:  # noqa: BLE001 -- the check then reads the record as undecidable
            end.setdefault("end_fields_error", f"imu_delay_diag:{type(err).__name__}:{err}")
        try:  # the DISARM evidence first, on its own (impl round 6 P3)
            loop = run.loop
            end.update(closing_started_ns=loop.closing_started_ns, closing_confirmed_ns=loop.closing_confirmed_ns,
                       closing_disarms=[list(d) for d in loop.closing_disarms])
        except Exception as err:  # noqa: BLE001 -- the closing verdict above is already in the end row
            end["end_fields_error"] = f"closing:{type(err).__name__}:{err}"
        reason = _settle_closes(run, end, reason, held)
        try:
            loop = run.loop
            end.update(results=list(loop.session.results), permit=loop.permit.state,
                       permit_reason=loop.permit.reason, counts=dict(sources.counts),
                       # bundle 5a (Codex impl r1 P2-4): the scan source's single-frame drops, the layer's sparse
                       # and empty scans, in the operating record too
                       scan_counts=dict(getattr(getattr(sources, "scans", None), "counts", {}) or {}),
                       layer_counts=dict(getattr(getattr(run, "layer", None), "counts", {}) or {}),
                       mission_counts=mission_counts(loop.session.results), ticks=run.ticks,
                       # C14: every bypass applied in the session (between missions too) and the end's boundary
                       bypass_events=[dict(e) for e in getattr(loop, "bypass_events", [])],
                       end_due_ns=getattr(run, "end_due_ns", None))
            _end_snapshot_fields(loop, end)
        except Exception as err:  # noqa: BLE001
            end.setdefault("end_fields_error", f"summary:{type(err).__name__}:{err}")
        try:  # the accepted scans' valid-share distribution, computed only now, after the closing (plan 2026-12-07 D2a)
            layer = getattr(run, "layer", None)
            if layer is not None and hasattr(layer, "valid_summary"):
                end["scan_valid_summary"] = layer.valid_summary()
        except Exception as err:  # noqa: BLE001 -- a field record never stops the session's end
            end.setdefault("end_fields_error", f"scan_valid_summary:{type(err).__name__}:{err}")
    return reason, closing


def _end_snapshot_fields(loop, end) -> None:
    """#23 C3: the end snapshot (where a clean deadline or the stop flag was found) and that mission's stall warnings in
    the return -- what the console's deadline handoff reads from the final verdict."""
    snap = getattr(loop, "end_snapshot", None)
    end["end_snapshot"] = None if snap is None else dict(snap)
    end["stall_warnings"] = None if snap is None or snap.get("mission_id") is None \
        else int(loop.stall_warnings(snap["mission_id"]))


def rr_imu_pace():
    from forklift_core.live.real_run import ImuDelayPace

    return ImuDelayPace()


def _settle_closes(run, end, reason, held=None):
    """P4b-2b-3b: after the closing and before the release, a record close under way waited for (at most 1.0 s, its
    answer given at most 0.5 s to go out through the server's own queues); what came or did not in the end row's
    ``record_close``. A claimed link the wait revoked (a close's ``NotOwner``) ends the run as that revocation, not as
    the clean reason it had (Codex round 1 P2-3). Returns the session's reason."""
    settle = getattr(run, "settle_record_closes", None)
    if settle is None:
        return reason
    drained = getattr(getattr(held, "server", None), "control_drained", None)  # LiveServer: on its loop thread
    try:
        if drained is not None:
            got = settle(sent=drained)
        else:
            got = settle()
    except Exception as err:  # noqa: BLE001 -- the release goes on
        got = {"error": f"{type(err).__name__}:{err}"}
    if got is not None:
        end["record_close"] = got
    tr = getattr(getattr(run, "sources", None), "transport", None)
    if (reason in ("deadline", "signal", "replay_eof", "mission_done") and tr is not None
            and getattr(tr, "ownership", None) is not None and getattr(tr, "revoked", None) is not None):
        reason = f"revoked:{tr.revoked}"
        end["reason"] = reason
    return reason


def _claim_scan_socket(path, held) -> None:
    """The operating run's scan receiver (plan 6.1; ④a Task 1): ``scan_receiver.claim`` at ``path`` -- the lifetime
    lock first, a live receiver refused (``ReceiverBusy``), a stale name replaced inside the lock -- registered on
    ``held`` at once, so the cleanup owns the name, the receiving socket and the lock from the claim on. Taken before
    the board opens (Codex ④a impl round 1 P2): a busy name ends the run with nothing opened."""
    from forklift_core.sensors.scan_receiver import claim

    held.scan_receiver, held.scan_path = claim(path), str(path)


def _scan_copy(held):
    """Step 6: the sources' non-blocking copy of the claimed receiver. They may close it first (a failure in
    ``make_real_sources``) while the receiver still holds the name until the cleanup removes it."""
    return held.scan_receiver.sock.dup()


def _scan_busy_reason(busy) -> str:
    holder = busy.holder
    return "scan_socket_busy:unlocked" if holder is None else f"scan_socket_busy:pid={holder.get('pid')}"


def _drain(tr, host, deadline: float, stop, rlt) -> str | None:
    """Every byte pending on the board's fd read (each a STATE the transport and host take in order) and a hang-up
    seen, within the start's deadline; None when the fd is quiet and the device present."""
    import select

    poller = select.poll()
    poller.register(tr.fd, select.POLLIN | select.POLLHUP | select.POLLERR)
    while True:
        if stop.is_set():
            return "signal"
        if _remaining(deadline) <= 0:
            return "real_startup_slow:grant"
        ready = poller.poll(0)
        if not ready:
            return None if tr.lost is None else f"device_lost:{tr.lost}"
        try:
            tr.receive(host, time.monotonic_ns())
        except rlt.DeviceLost as lost:
            return f"device_lost:{lost}"
        if any(ev & (select.POLLHUP | select.POLLERR) for _fd, ev in ready) and not any(
                ev & select.POLLIN for _fd, ev in ready):
            return "device_lost:hangup"


def _release_device(held, why: str) -> None:
    """The transport's one release path (P4b-1 1-5): the permission revoked, a recovery claim released, the fd closed.
    A release that timed out twice leaves the transport ``abandoned`` with the fd kept: ``held.release_timeout`` makes
    the end row say so and the run exit failed. The second call (the normal closing, then the ``finally``) does
    nothing."""
    tr = held.tr
    if tr is None or held.fd_closed or getattr(held, "release_timeout", False):
        return
    if tr.discard_fd(why):
        held.fd_closed = True
    else:
        held.release_timeout = True


FINAL_DRAIN_S = 0.5  # PR-c2: the final verdict's bounded drain to the console


def _real_cleanup(held, record, end) -> bool:
    """Step 11's order: the device first (revoke, one close), the scan socket's name (still held, so it cannot be
    taken over first), the sources and workers, the camera and the record -- a step that fails does not skip the next.
    PR-c2 "two results, in order": the console stays up until the record's verdict (``record.close(end)``, which
    decides exit 3), then gets the session's final verdict (``final_verdict``, the CLI's exit too) with a bounded
    drain, and only then stops. True when the record is complete."""
    from forklift_core.live import real_run as rr

    ok = False
    try:
        _release_device(held, "run_end")
    finally:
        if held.tr is not None:  # the teleop handoff checks this on the run's own end (Codex PR-c2 impl round 3 P1-3)
            end["claim_released"] = bool(held.fd_closed) and not getattr(held, "release_timeout", False)
        try:
            left = _remove_scan_path(held)  # while the socket is still held: no receiver can take the name over first
        except Exception as err:  # noqa: BLE001 -- recorded; the sources and the bridge still close (Codex r1 P2-2)
            left = f"{type(err).__name__}:{err}"
        if left is not None:
            end["scan_socket_left"] = {"path": held.scan_path, "why": left}
        try:
            if held.run is not None:
                end["workers_late"] = held.run.close_workers()
            else:
                late = []
                for fn in (() if held.sources is None else held.sources.closers):
                    try:
                        fn()
                    except Exception as err:  # noqa: BLE001 -- recorded (Codex feed round 3 P2-3)
                        late.append(f"source_closer:{err}")
                if late:
                    end["workers_late"] = late
                if held.prep is not None and held.prep.jobs is not None:
                    held.prep.jobs.close()
        finally:
            _close_slam_launch(held, end)  # after the sources: their SLAM client closed, the bridge ends by itself
            try:
                _close_camera(held, end)  # after the sources: the IMU face is detached by their closer first
            finally:
                try:
                    lost = None if held.tr is None else held.tr.lost
                    if lost is not None:
                        end["device_lost"] = dict(lost)
                    if getattr(held, "release_timeout", False):
                        end["release_timeout"] = True  # the claim could not be released: the fd was kept (P4b-1 1-5)
                    rec_status = _recorder_status(held)
                    if rec_status is not None:  # --record-recognition, closed with the sources above
                        end["recognition_record"] = rec_status
                    ok = record.close(end)
                    held.final = rr.final_verdict(getattr(held, "body_code", EXIT_FAILED), ok, end)
                    _publish_final(held)
                finally:
                    stopped = None
                    if held.server is not None:
                        try:
                            stopped = held.server.stop()
                        except Exception as err:  # noqa: BLE001 -- printed with the end
                            stopped = f"{type(err).__name__}:{err}"
                    _write({"run": True, "end": end, "record_complete": ok, "final": getattr(held, "final", None),
                            "server_stopped": stopped}, None)
    return ok


def _close_slam_launch(held, end) -> None:
    """The launched bridge closed (``real_slam_launch.close``: never raises, bounded by its 40 s budget) once the
    device is released and the sources closed; its result in the end row. Every path after a launch reaches it."""
    launch = getattr(held, "slam_launch", None)
    if launch is None:
        return
    from forklift_core.live import real_slam_launch as rsl

    try:
        end["slam_launch_close"] = rsl.close(launch)
    except Exception as err:  # noqa: BLE001 -- close never raises; anything else is recorded, the cleanup goes on
        end["slam_launch_close"] = {"ok": False, "reason": f"close_raised:{type(err).__name__}:{err}"}


def _publish_final(held) -> None:
    """The session's final verdict to the console, then at most ``FINAL_DRAIN_S`` for it to go out."""
    server, prep = held.server, held.prep
    if server is None or prep is None or getattr(held, "final", None) is None:
        return
    try:
        prep.channels.put(None, {"t": "real_final", "session_epoch": prep.epoch, **held.final})
        deadline = time.monotonic() + FINAL_DRAIN_S
        while time.monotonic() < deadline and not server.control_drained(timeout_s=0.05):
            time.sleep(0.01)
    except Exception:  # noqa: BLE001 -- the CLI's exit and the printed end still carry it
        pass


def _remove_scan_path(held) -> str | None:
    """This run's scan receiver ended (``Receiver.close``: its name removed only while it is still this run's inode,
    then its socket closed, then its lock released). A name it bound but could not remove is returned so the end row
    names it (impl round 5 P2). The second call does nothing."""
    r, held.scan_receiver = getattr(held, "scan_receiver", None), None
    return None if r is None else r.close()


def _plain_output(out: Path, device: str | None) -> bool:
    """``--out`` may be a regular file or a new name -- never a device, a FIFO or the board's own node."""
    import stat as stat_

    try:
        st = os.stat(out)
    except FileNotFoundError:
        return True
    except OSError:
        return False
    if not stat_.S_ISREG(st.st_mode):
        return False
    if device is not None:
        try:
            dev = os.stat(device)
            return not (dev.st_ino == st.st_ino and dev.st_dev == st.st_dev)
        except OSError:
            return True
    return True


def _is_pty(device: str) -> bool:
    import stat as stat_

    from forklift_core.live import model_peer

    try:
        st = os.stat(device)
    except OSError:
        return False
    return stat_.S_ISCHR(st.st_mode) and os.major(st.st_rdev) in model_peer.PTY_SLAVE_MAJORS


_HUB_FD: int | None = None  # --hub-fd, set by main(): every printed result's reasons also go to the hub (PR-3)


def _hub_pipe(fd: int | None) -> int | None:
    """``--hub-fd`` only when it is an inherited pipe now, before anything is opened: a number that is not one is never
    written to (a later open, the board's own, could take a closed number; Codex PR-3 r1 P2-3)."""
    import stat as stat_

    if fd is None:
        return None
    try:
        return fd if stat_.S_ISFIFO(os.fstat(fd).st_mode) else None
    except (OSError, ValueError, OverflowError):
        return None


def _end_reasons(record: dict) -> list[str]:
    """A printed result's reasons for the hub's top row: its refusal list, else its end row's refusals or reason."""
    if record.get("refused"):
        return [str(x) for x in record["refused"]]
    end = record.get("end")
    if isinstance(end, dict):
        if end.get("refused"):
            return [str(x) for x in end["refused"]]
        return [str(end["reason"])] if end.get("reason") else []
    return [str(end)] if end else []


def _write(record: dict, out: Path | None, exclusive: bool = False) -> bool:
    """The record printed (one JSON document) and, with ``out``, written whole to a regular file only: the file is
    opened without following a link and without blocking, and checked on the opened fd itself before one byte is
    written (never a device, a FIFO, a socket -- the real board's own node or an alias of it; Codex unlock U1 review
    round 2 P2-1). A refused or failed output is reported inside the same document (``out_error``) and returns False."""
    import stat as stat_

    err = None
    if out is not None:
        text = json.dumps(record, indent=2, default=str).encode()
        try:
            fd = os.open(out, os.O_WRONLY | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC
                         | (os.O_EXCL if exclusive else 0), 0o644)
        except OSError as exc:
            err = f"{type(exc).__name__}:{exc}"
        else:
            try:
                if not stat_.S_ISREG(os.fstat(fd).st_mode):
                    err = "not_a_regular_file"
                else:
                    os.ftruncate(fd, 0)
                    view = memoryview(text)
                    while view:
                        view = view[os.write(fd, view):]  # every byte, not the first write's count
            except OSError as exc:
                err = f"{type(exc).__name__}:{exc}"
            finally:
                os.close(fd)
    printed = record if err is None else {**record, "out_error": err}
    print(json.dumps(printed, indent=2, default=str), flush=True)
    write_end_reason(_HUB_FD, mode="operating", why=_end_reasons(record))
    return err is None


# --- the HIL run (design 10.3) ---------------------------------------------------------------------------------------
INJECTIONS = ("scan", "scan_lost", "slam", "tx", "tx_keep", "tx_partial", "tx_release", "axis_push", "leg_end_block", "next_leg_block")
LEG_END_BLOCK_M = 0.004  # leg_end_block: this much more left to a gear change than where the tracker ends the leg


def parse_injections(items) -> list:
    """``name:ms`` -- ms after the first moving DRIVE this run wrote (every injection starts with a non-zero command
    live, design 6); refused before anything is opened."""
    out = []
    for item in items or ():
        name, _, ms = str(item).partition(":")
        if name not in INJECTIONS or not ms.isdigit():
            raise ValueError(f"hil_inject_invalid:{item}")
        out.append((name, int(ms)))
    return sorted(out, key=lambda x: x[1])


class Injector:
    """The test-only injections (design 6, 10.2, 10.8), each ``ms`` after the first moving normal DRIVE this run wrote,
    recorded with the other sources' newest sample times. ``tx`` cuts every write until the closing, ``tx_keep``
    through the closing too (an undelivered closing DISARM); ``tx_partial`` arms a condition: the first moving normal
    DRIVE written after a DRIVE the model took (the STATE's ``last_rx_seq`` naming a DRIVE this run wrote) gets its
    first 4 bytes out, and the rest of that frame only meets EAGAIN until ``tx_release`` -- the poison and the DISARM
    after its abandonment pass. ``leg_end_block`` holds the model's wheels (SIGUSR2) once, the first time after it that
    a transport or return leg (a narrow aisle's approach too) is within ``LEG_END_BLOCK_M`` of where the tracker ends it at its gear change, and
    lets them go once the loop's stop for it is settled (the next leg, or a new path). ``next_leg_block`` has the
    obstacle map say once, at the next leg it is asked of, that something stands on it."""

    def __init__(self, items, run, record, model_pid=None) -> None:
        self.todo, self.run, self.record, self.model_pid = list(items), run, record, model_pid
        self.push_armed, self.pushed = False, False  # axis_push: SIGUSR1 to the model at the next holding frame
        self.block_armed, self.blocked, self.block_stopped = False, None, False  # leg_end_block; the held (tracker, leg)
        self.t0 = None  # the first moving DRIVE's write (host ns)
        self.tx_cut = self.tx_keep = False
        self.partial_armed = False
        self.partial_seq = None
        self.released = False
        self.drives_written: set = set()
        run.sources.transport.inject = self._inject

    def _booked(self, seq):
        return next((f for f in self.run.loop.book.frames if f.seq == (int(seq) & 0xFFFF)), None)

    def _inject(self, fd, data, frame):
        if self.tx_cut or self.tx_keep:
            return 0  # every write meets EAGAIN (the send alone cut; STATEs go on)
        if frame is None or not self.partial_armed or self.released:
            return None
        seq = int(frame.seq) & 0xFFFF
        if self.partial_seq is None:
            if frame.kind != "DRIVE" or len(data) != len(frame.data):
                return None  # only a first write starts it
            host = self.run.sources.host
            booked = self._booked(seq)
            last = None if host.state is None else int(host.state.last_rx_seq) & 0xFFFF
            if booked is None or booked.kind != "drive" or float(booked.speed_mps) == 0.0 \
                    or last not in self.drives_written:
                return None
            n = os.write(fd, data[:4])
            if n > 0:  # a 0-byte or refused first write is no half frame (round 1 P2)
                self.partial_seq = seq
                self.record.put({"t": "inject_partial", "seq": seq, "bytes": int(n), "ns": time.monotonic_ns(),
                                 "after_accepted": last})
            return n
        return 0 if seq == self.partial_seq else None  # the rest of that frame only

    def note_written(self, kind, seq, written_ns) -> None:
        if kind != "DRIVE":
            return
        self.drives_written.add(int(seq) & 0xFFFF)
        booked = self._booked(seq)
        if self.push_armed and not self.pushed and booked is not None and booked.kind in ("hold", "stop") \
                and self.model_pid is not None:
            # design 2 (가): the plant pushed while a position-holding frame holds it (the model's own options say how
            # far); the watch sees it only through the next STATEs
            os.kill(self.model_pid, signal.SIGUSR1)
            self.pushed = True
            self.record.put({"t": "inject_push", "ns": int(written_ns), "seq": int(seq) & 0xFFFF})
        if self.t0 is None and booked is not None and booked.kind == "drive" and float(booked.speed_mps) != 0.0:
            self.t0 = int(written_ns)
            self.record.put({"t": "inject_t0", "ns": self.t0, "seq": int(seq) & 0xFFFF})

    def _leg_end_block(self, now_ns: int) -> None:
        core = self.run.loop.core
        phase = getattr(core.ms, "phase", None)
        if self.blocked is not None:
            stop = getattr(core.hooks.cusp_monitor(), "stop", None)
            self.block_stopped = self.block_stopped or stop is not None
            tracker = core.trackers.get(phase)
            passed = tracker is not self.blocked[0] or int(tracker.leg_index) != self.blocked[1]
            # settled, or the leg ended without a stop (let go sooner, the wheels' leftover duty rolls the truck on)
            if stop is None and (self.block_stopped or passed):
                os.kill(self.model_pid, signal.SIGUSR2)
                self.block_armed, self.blocked = False, None
                self.record.put({"t": "inject_unblock", "ns": int(now_ns), "stopped": self.block_stopped})
            return
        on = phase in core.STOP_REPLAN_PHASES or (phase == "approach" and core._aisle_approach())  # noqa: SLF001
        tracker = core.trackers.get(phase) if on else None
        if tracker is None or int(tracker.leg_end_index) >= len(tracker.path_arrays()[0]) - 1:
            return  # no gear change ends this leg
        left = float(tracker.leg_remaining_m())
        if left <= float(tracker.leg_end_window_m()) + LEG_END_BLOCK_M:
            os.kill(self.model_pid, signal.SIGUSR2)
            self.blocked = (tracker, int(tracker.leg_index))
            self.record.put({"t": "inject_block", "ns": int(now_ns), "phase": phase, "leg": int(tracker.leg_index),
                             "remaining_m": left})

    def _next_leg_block(self) -> None:
        layer = self.run.loop.core.obstacle["layer"]

        def once(way, **how):
            del layer.next_leg_blocked  # the layer's own answers again
            self.record.put({"t": "inject_next_leg", "ns": time.monotonic_ns(), "poses": len(way)})
            return "occupied"

        layer.next_leg_blocked = once

    def tick(self, now_ns: int) -> None:
        if self.block_armed and self.model_pid is not None:
            self._leg_end_block(now_ns)
        while self.t0 is not None and self.todo and now_ns >= self.t0 + self.todo[0][1] * 1_000_000:
            name, ms = self.todo.pop(0)
            src = self.run.sources
            if name == "scan":
                src.scans.stop_delivery = True
            elif name == "scan_lost":
                src.scans.events.append(("lost", src.scans.sensor))
            elif name == "slam":
                src.slam.stop_delivery = True
            elif name == "tx":
                self.tx_cut = True
            elif name == "tx_keep":
                self.tx_keep = True
            elif name == "tx_partial":
                self.partial_armed = True
            elif name == "tx_release":
                self.released = True
            elif name == "axis_push":
                self.push_armed = True
            elif name == "leg_end_block":
                self.block_armed = True
            elif name == "next_leg_block":
                self._next_leg_block()
            loop = self.run.loop
            self.record.put({"t": "inject", "name": name, "ms": ms, "ns": int(now_ns),
                             "last_scan_s": dict(self.run.layer.last_scan_s),
                             "scan_delivered_s": getattr(src.scans, "last_delivered_s", None),
                             "slam_fresh_ns": getattr(loop, "_fresh_ns", None),
                             "state_age_s": src.host.health(int(now_ns)).state_age_s})


def _first_state(host, transport, pty, stop, rlt) -> str | None:
    """Wait up to HIL_FIRST_STATE_S for a STATE of a verified HIL board (design 1 ①)."""
    end = time.monotonic() + rlt.HIL_FIRST_STATE_S
    while time.monotonic() < end:
        if stop.is_set():
            return "signal"
        if pty.poll() is not None:
            transport.peer_exited()
            return f"device_lost:model_exit:{pty.poll()}"
        try:
            transport.receive(host, time.monotonic_ns())
        except Exception as err:  # noqa: BLE001 -- a lost device
            lost = getattr(transport, "lost", None)
            return lost["reason"] if lost else f"receive:{type(err).__name__}"
        if transport.hil_plant:
            return None
        if host.state is not None:
            return f"hil_refused:{int(host.state.flags)}"
        time.sleep(0.005)
    return "hil_no_state"


def run_hil(args) -> int:
    """10.3's order: ① arguments (before anything is opened) ② preparation (before the model; a signal cancels it)
    ③ the pty and the model ④ the host and the transport, the first STATE ⑤ the sources ⑥ the assembly ⑦ the console
    ⑧ the session ⑨ the run -- then the closing, and the cleanup with the model first."""
    sys.path.insert(0, str(REPO / "tools"))
    import real_loop_transport as rlt

    refused = [why] if (why := _resolve_or_refuse(args)) is not None else []
    if args.s10a is None:
        args.s10a = REPO / "config/real/s10a_hil.yaml"  # as main (a direct caller, round 1 P1-1)
    if args.device is not None:
        refused.append("device_with_hil")
    if args.hil_model is None:
        refused.append("hil_model_missing")
    if args.duration_s is None or not 0 < float(args.duration_s) <= 3600:
        refused.append("duration_s")
    if args.out_dir is None:
        refused.append("out_dir_required")  # a run keeps its record (round 1 P2)
    model_args = list(args.hil_model_arg or ())
    refused += [f"hil_model_arg_reserved:{a}" for a in model_args if str(a) in rlt.RESERVED_MODEL_ARGS]
    if getattr(args, "hil_steer_play", None) is not None:
        # real play PR-2b: the plant's dead band and the LiDAR's wheel-side truth from one value
        from forklift_core.live.hil_truth import parse_steer_play

        try:
            parse_steer_play(args.hil_steer_play)
        except ValueError:
            refused.append("hil_steer_play")
        if args.replay is not None:
            refused.append("steer_play_on_replay")
    try:
        injections = parse_injections(args.hil_inject)
    except ValueError as err:
        refused.append(str(err))
        injections = []
    if args.hil_slam_bridge is not None and any(name == "slam" for name, _ in injections):
        refused.append("hil_inject_slam_with_bridge")  # the real source has no stop switch: stop the bridge instead
    if args.replay is not None:
        # PR 7 7r plan 4: the replay's SLAM is the real source; its scans have no injection hooks
        if args.hil_slam_bridge is None:
            refused.append("replay_needs_slam_bridge")
        refused += [f"replay_inject:{name}" for name, _ in injections if name in ("scan", "scan_lost")]
    if refused:
        _write({"run": False, "refused": refused, "opened": []}, None)
        return 2
    stop = SignalStop()
    old = {s: signal.signal(s, lambda *_: stop.set()) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        return _run_hil(args, rlt, stop, model_args, injections)
    finally:
        for s, h in old.items():
            signal.signal(s, h)


def _run_hil(args, rlt, stop, model_args, injections) -> int:
    from forklift_core.live import real_run as rr
    from forklift_core.live.real_assembly import AssemblyRefused

    paths = rr.RunPaths(s10a=args.s10a, settings=args.settings, vehicle=args.vehicle, watch=args.watch,
                        layer=args.layer, budget=args.budget,  # as the operating run (Codex flaky-tests round 1 P2)
                        map_bundle=args.map_bundle, hil=True, replay=args.replay, lidar_config=args.lidar_config,
                        imu_config=args.imu_config, allow_synthetic=bool(args.allow_synthetic),
                        full_transport=resolved_mode(args) == "full",
                        layer_file_inside_free=bool(getattr(args, "layer_file_inside_free", False)),
                        insert_depth_check=getattr(args, "insert_depth_check", "off"),
                        insert_follow_slam=getattr(args, "insert_follow_slam", "on"),
                        swing_creep=getattr(args, "swing_creep", "on"),
                        cusp_presteer=getattr(args, "cusp_presteer", "off"),
                        narrow_aisle=getattr(args, "narrow_aisle", "off"),
                        short_ways=getattr(args, "short_ways", "on"),
                        steer_link=named_table(args),
                        wheel_start=getattr(args, "wheel_start", "on"),
                        lift_timed=getattr(args, "lift_timed", rr.RunPaths.lift_timed),
                        insert_depth_dir=None if args.out_dir is None else Path(args.out_dir))
    try:
        prep = rr.prepare_run(paths, stop=stop)
    except AssemblyRefused as err:
        _write({"run": False, "refused": err.reasons}, None)
        return 2
    except rr.RunCancelled:
        _write({"run": False, "end": "signal_while_preparing"}, None)
        return EXIT_FAILED
    out_dir = Path(args.out_dir)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        record = rr.RunRecord(out_dir / "run.jsonl")
    except OSError as err:
        prep.jobs.close()
        _write({"run": False, "end": f"record_unopenable:{err}"}, None)
        return rr.EXIT_RECORD
    held = SimpleNamespace(pty=None, server=None, run=None, sources=None, claimed=None, claim_dir_fd=None)
    end = {"t": "end", "reason": None}
    code = EXIT_FAILED
    try:
        code = _hil_body(args, rlt, rr, AssemblyRefused, prep, record, held, end, stop, model_args, injections)
    except Exception as err:  # noqa: BLE001 -- recorded as the end; the cleanup below still runs, model first
        import traceback

        traceback.print_exc()
        end["reason"] = end["reason"] or f"exception:{type(err).__name__}:{err}"
        code = EXIT_FAILED
    finally:
        truth = getattr(held.sources, "hil_truth", None)
        if truth is not None:
            end["hil_wheel_truth"] = truth.summary()  # real play PR-2b: the loop's pose against the wheel side
            try:  # each STATE's mirrored wheel, compared with the model's axis log (Codex PR-2b r1 P2)
                with open(Path(args.out_dir) / "hil_truth.log", "w") as fh:
                    fh.writelines(truth.trace_lines())
            except OSError as err:
                end["hil_truth_log"] = f"unwritable:{err}"
        ok = _cleanup(held, prep, record, end)
    return _hil_exit(end, ok, code)


def _hil_exit(end: dict, ok: bool, code: int) -> int:
    """The HIL run's exit code from its end row, the record's completeness and the body's verdict."""
    from forklift_core.live import real_run as rr

    if not ok or end.get("model_exit") == 4:
        return rr.EXIT_RECORD  # the host's record or the model's log is not complete (round 1 P2)
    if end.get("claim_released") is False:
        return EXIT_FAILED  # Codex round 19 P2: the claim still held (its fd kept)
    if code == rr.EXIT_OK and end.get("model_exit") != 0:
        return EXIT_FAILED  # the model ended other than by the closing's own stop
    return code


def _hil_body(args, rlt, rr, AssemblyRefused, prep, record, held, end, stop, model_args, injections) -> int:
    from forklift_core.live.real_loop import real_host
    from forklift_core.live.synthetic import SyntheticRefused
    from forklift_core.mcu_link.build_policy import Client

    # ③ the pty and the model (the model's own end: the duration + HIL_MODEL_EXTRA_S from here)
    try:
        held.pty = rlt.HilPty(args.hil_model, float(args.duration_s), model_args,
                              steer_play=getattr(args, "hil_steer_play", None))
    except rlt.HilRefused as err:
        end["reason"] = str(err)
        return 2
    model_start = time.monotonic()
    record.put(rr.header_row(prep, synthetic=True, uninspected=held.pty.uninspected, model_args=model_args,
                             extra={"model": str(args.hil_model), "model_sha256": _sha(Path(args.hil_model)),
                                    "model_pid": held.pty.proc.pid,
                                    "duration_s": float(args.duration_s), "injections": injections,
                                    "steer_play": getattr(args, "hil_steer_play", None),
                                    "transport_mode": resolved_mode(args),
                                    # 7r plan 4: what was replayed and the output marks
                                    **({} if prep.replay is None else prep.replay.head()),
                                    **_rate_marks(args, prep)}))
    for line in rr.run_warning_lines(prep):
        print(line, file=sys.stderr, flush=True)
    # ④ the host and the transport: the first STATE of a verified HIL board
    host = real_host(rr.RUN_HOST_CFG, client=Client.HIL)
    # the HIL model's MCU clock follows MONOTONIC (mcu_model.c): its twin is MONOTONIC too (Codex impl r1 P2)
    transport = rlt.LoopTtyTransport(held.pty.slave, clock=PairClock(raw=mono_ns))
    transport.on_event = record.put
    if getattr(args, "recovery_state", None):
        # transport plan PR-a 6: the opt-in recovery claim on the pty, in this run's own state directory
        try:
            held.claimed = transport
            run_id = new_run_id()
            own, held.claim_dir_fd = _hil_claim(transport, held.pty.slave, Path(args.recovery_state), run_id)
            record.put({"t": "recovery_claim", "run_id": run_id, "status": own.record.status,
                        "unconfirmed": bool((own.record.opened or {}).get("unconfirmed"))})
        except Exception as err:  # noqa: BLE001 -- a failed claim fails the opening (stop side)
            held.claimed = None
            end["reason"] = f"recovery_claim_failed:{type(err).__name__}:{err}"
            return EXIT_FAILED
    why = _first_state(host, transport, held.pty, stop, rlt)
    if why is not None:
        end["reason"] = why
        return EXIT_FAILED
    # ⑤ the sources ⑥ the assembly (the same host and transport)
    try:
        held.sources = sources = rr.make_run_sources(prep, host, transport, slam_socket=args.hil_slam_bridge,
                                                     steer_play=getattr(args, "hil_steer_play", None))
        held.run = run = rr.assemble_run(prep, sources, events=record.put,
                                         rate_rho=_hil_rate_rho(args))
    except (AssemblyRefused, SyntheticRefused) as err:
        end["reason"] = f"refused:{getattr(err, 'reasons', err)}"
        return 2
    # ⑦ the console, within what is left of the startup budget (a late bind closes itself on the cancel flag)
    if str(REPO) not in sys.path:
        sys.path.insert(0, str(REPO))  # console.live, as tools/teleop_bridge.py
    from console.live.server import LiveServer, MediaStore

    cancel = threading.Event()
    store = MediaStore()
    _console_map(prep, run, store)
    held.server = server = LiveServer(prep.channels, store, prep.welcome, host=args.host, port=args.port,
                                      web_root=Path(args.web_root) if args.web_root else None, cancel=cancel)
    left = rlt.HIL_STARTUP_MAX_S - (time.monotonic() - model_start)
    try:
        if left <= 0:
            raise RuntimeError("no time left")
        server.start(timeout_s=left)
    except RuntimeError:
        cancel.set()
        server._ready.wait(2.0)  # noqa: SLF001 -- a bind after the flag closes itself
        end["reason"] = "hil_startup_slow"
        return EXIT_FAILED
    if time.monotonic() - model_start > rlt.HIL_STARTUP_MAX_S:
        end["reason"] = "hil_startup_slow"
        return EXIT_FAILED
    print(json.dumps({"console": f"http://{args.host}:{server.port}/", "port": server.port,
                      "session_epoch": prep.epoch}), flush=True)
    # ⑧ the session (its first DISARM at once) ⑨ the run -- from the session's first act on, every exit goes through
    # the closing below (round 2 P3)
    inj = None
    _hub_gate(args, run)
    try:
        now = time.monotonic_ns()
        run.start_session(now)
        record.put({"t": "session", "ns": now})
        try:  # 17-a: the raised plan's start warning on the HIL line too, as the operating session (_run_session)
            run.loop.start_warnings(run.loop._t(now))  # noqa: SLF001
        except Exception as err:  # noqa: BLE001 -- a warning never stops the session
            end.setdefault("end_fields_error", f"start_warnings:{type(err).__name__}:{err}")
        if injections:
            inj = Injector(injections, run, record, model_pid=held.pty.proc.pid)
            put = run.loop.events

            def events(ev):
                if ev.get("t") == "frame_written":
                    inj.note_written(ev.get("kind"), ev.get("seq"), ev.get("written_ns"))
                put(ev)

            run.loop.events = events
        run.freeze_gc = True  # as the operating session (``_run_session``): once before the first tick
        reason = run.run(float(args.duration_s), stop=stop, model_exit=held.pty.poll, record=record,
                         before_tick=None if inj is None else inj.tick)
    except Exception as err:  # noqa: BLE001 -- the closing below still runs while the link lives (rounds 1-2)
        import traceback

        traceback.print_exc()
        reason = f"exception:{type(err).__name__}:{err}"
    end["reason"] = reason
    if inj is not None:
        inj.tx_cut = False  # the cut send was the injection; the closing's DISARM goes out (tx_keep keeps it cut)
    try:
        closing = run.close(record=record)
    except Exception as err:  # noqa: BLE001
        closing = f"closing_exception:{type(err).__name__}:{err}"
    reason = _settle_closes(run, end, reason, held)
    _hub_verdict(args, closing, reason)
    loop = run.loop
    end.update(closing=closing, closing_started_ns=loop.closing_started_ns, closing_confirmed_ns=loop.closing_confirmed_ns,
               closing_disarms=[list(d) for d in loop.closing_disarms],
               disarm_decisions=[list(d) for d in loop.disarm_decisions],
               axis_watch_times=[list(d) for d in loop.axis_watch_times], results=list(loop.session.results),
               permit=loop.permit.state, permit_reason=loop.permit.reason, counts=dict(sources.counts),
               slam_counts=dict(getattr(sources.slam, "counts", {}) or {}),
               # bundle 5a: the scan source's and the layer's own counts (single-frame drops, sparse and empty scans)
               scan_counts=dict(getattr(getattr(sources, "scans", None), "counts", {}) or {}),
               layer_counts=dict(getattr(getattr(run, "layer", None), "counts", {}) or {}),
               reloc_dropped=dict(loop.reloc_dropped),
               # PR 7 design 6.1, 7 (7c-2b): the seeds, the F1 block and its events, and the missions counted for the
               # F1 and validation figures (f1-bypassed ones left out)
               seed_log=[dict(r) for r in getattr(loop, "seed_log", [])],
               f1_block=None if getattr(loop, "f1_block", None) is None else dict(loop.f1_block),
               reloc_events=[dict(e) for e in getattr(loop, "reloc_events", [])],
               mission_counts=mission_counts(loop.session.results),
               ticks=run.ticks, records_kept=len(loop.records),
               bypass_events=[dict(e) for e in getattr(loop, "bypass_events", [])],  # C14: the session's bypasses
               end_due_ns=getattr(run, "end_due_ns", None),  # C14: the next boundary when the run ended
               hil_check_round=getattr(loop, "hil_check_round", None))
    _end_snapshot_fields(loop, end)
    if sources.replay is not None:
        end["replay"] = sources.replay.summary()  # 7r plan 4: the replay's counts
        end["replay"]["layer"] = dict(getattr(run.layer, "counts", {}) or {})  # scans taken, dropped, installs
    ok_reasons = ("deadline", "signal", "replay_eof", "mission_done")  # PR-a 8: the full transport's own end
    # transport plan PR-a 8: the full transport also needs its last mission done (else deadline_before_done)
    ir = getattr(loop, "_insert_record", None)
    end["insert_record"] = None if ir is None else {k: ir.get(k) for k in ("recovery_id", "mission_id", "state")}
    try:  # refusal bundle 1 (plan 2.6): the SLAM end's class, as the operating session records it
        end["slam_end"] = loop.slam_end_fields(time.monotonic_ns())
    except Exception as err:  # noqa: BLE001 -- no SLAM end is no teleop line
        end.setdefault("end_fields_error", f"slam_end:{type(err).__name__}:{err}")
    code, verdict = rr.exit_verdict(closing, reason, loop.session.results, ok_reasons,
                                    full_transport=resolved_mode(args) == "full", insert_record=ir,
                                    closes_under_way=loop.closes_under_way())
    if verdict != reason:
        end["reason"] = verdict
    return code


def _hil_claim(transport, slave: int, state_dir: Path, run_id: str):
    """Transport plan PR-a 6: the HIL link's recovery claim on its pty, the record in ``state_dir`` (this run's own
    directory, never the vehicle's state directory). Returns (ownership, directory fd): the directory checked is
    pinned by that fd and every record operation goes through ``/proc/self/fd/<fd>`` (Codex transport round 21 P1:
    a name swapped after the check never receives the writes). The caller closes the fd after the release."""
    from forklift_core.live import recovery_record as rec

    state_dir = Path(state_dir).expanduser().absolute()  # the one path the check and the claim both use
    _refuse_vehicle_state(state_dir, rec)
    state_dir.mkdir(parents=True, exist_ok=True)
    dfd = os.open(state_dir, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        pinned = Path(f"/proc/self/fd/{dfd}")
        _refuse_vehicle_state(pinned, rec)  # again, on the directory object the claim will use
        paths = rec.RecordPaths(record=pinned / rec.RECORD_NAME, lock=pinned / rec.LOCK_NAME)
        return transport.claim(run_id, os.ttyname(slave), paths), dfd
    except BaseException:
        os.close(dfd)
        raise


def _refuse_vehicle_state(state_dir: Path, rec) -> None:
    """Codex transport rounds 19-20 P1: the HIL claim never touches the vehicle's record -- its state directory (the
    env's and the default), an alias of it, or a record / lock that is a link or the same file object as the
    vehicle's (a bind mount, a hard link: ``samefile``) is refused (``ValueError``) before anything is written."""
    mine = Path(state_dir)
    vehicles = [Path(p).expanduser().absolute() for p in (rec.default_paths().record.parent, rec.DEFAULT_STATE_DIR)]

    def same(a: Path, b: Path) -> bool:
        if a.resolve() == b.resolve():
            return True
        try:
            return os.path.samefile(a, b)
        except OSError:  # one of them does not exist: not the same object
            return False

    for v in vehicles:
        if same(mine, v):
            raise ValueError(f"recovery_state_is_vehicle:{state_dir}")
        for name in (rec.RECORD_NAME, rec.LOCK_NAME):
            if same(mine / name, v / name):
                raise ValueError(f"recovery_state_is_vehicle:{mine / name}")
    for name in (rec.RECORD_NAME, rec.LOCK_NAME):
        if (mine / name).is_symlink():
            raise ValueError(f"recovery_state_is_vehicle:{mine / name} is a link")


def _cleanup(held, prep, record, end) -> bool:
    """The model first (its exit code completes a device loss's reason), then the server, the workers (the plan
    worker last) and the record; a step that fails does not skip the next. True when the record is complete."""
    model_code = late = None
    claimed = getattr(held, "claimed", None)
    if claimed is not None:
        end["claim_released"] = claimed.release_claim()  # PR-a 6: released before the pty's fd closes
    try:
        if held.pty is not None:
            # Codex round 19 P2: a release timed out twice keeps the claimed fd (the vehicle's discard_fd); the model
            # still ends, and the run fails (_hil_exit)
            model_code = held.pty.close(keep_fd=end.get("claim_released") is False)
    finally:
        try:
            if held.server is not None:
                end["server_stopped"] = held.server.stop()
        finally:
            try:
                if held.run is not None:
                    late = held.run.close_workers()
                else:
                    # no run assembled: what the sources hold (the SLAM bridge's socket) closed here (7c-1b-2b)
                    for fn in (() if held.sources is None else held.sources.closers):
                        try:
                            fn()
                        except Exception:  # noqa: BLE001
                            pass
                    if prep.jobs is not None:
                        prep.jobs.close()
            finally:
                dfd = getattr(held, "claim_dir_fd", None)
                # the writer confirmed stopped (no run: none was started); a writer still alive or a failed close
                # may still reach /proc/self/fd/<fd> -- kept, the process end closes it (Codex round 23 P2)
                writer_done = held.run is None or (late is not None and not any(
                    str(x).startswith("recovery_writer") for x in late))
                if dfd is not None and end.get("claim_released") is not False and writer_done:
                    # the pinned state directory, once the workers (the recovery writer among them) stopped and
                    # nothing is held in it (Codex transport round 22 P2); kept with a claim still held
                    held.claim_dir_fd = None
                    os.close(dfd)
                tr = None if held.run is None else held.run.sources.transport
                lost = None if tr is None else tr.lost
                if lost is not None:
                    end["device_lost"] = (f"device_lost:model_exit={model_code}:"
                                          f"stream_tainted={int(lost['stream_tainted'])}:first={lost['first']}")
                end.update(model_exit=model_code, workers_late=late)
                ok = record.close(end)
                _write({"run": True, "end": end, "record_complete": ok}, None)
                if not ok:
                    print(f"record incomplete: {record.incomplete or record.failed}", file=sys.stderr)
    return ok


def build_parser() -> argparse.ArgumentParser:
    """The command line (shared by ``main`` and the end-to-end test's child, which calls ``run_real`` itself)."""
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-assemble", action="store_true")
    mode.add_argument("--run", action="store_true",
                      help="the wall-clock run: --hil (the model; --replay replays a record on it) or --client real "
                           "on the operating board")
    ap.add_argument("--hil", action="store_true", help="run on the MCU model behind this process's own pty")
    ap.add_argument("--hil-model", default=None, help="the mcu_model executable")
    ap.add_argument("--hil-model-arg", action="append", default=None,
                    help="one argument for the model (repeat; --hil-model-arg=--accept-log --hil-model-arg=PATH)")
    ap.add_argument("--hil-steer-play", default=None, metavar="UP:DOWN[:W0]",
                    help="real play PR-2b: a fixed steering dead band in the model's plant (--steer-play) and the "
                         "LiDAR cast from the wheel-side truth; the end row's hil_wheel_truth is the loop's pose gap")
    ap.add_argument("--hil-inject", action="append", default=None,
                    help="tests only: name:ms after the first moving DRIVE written "
                         "(scan|scan_lost|slam|tx|tx_keep|tx_partial|tx_release|axis_push|leg_end_block|next_leg_block)")
    ap.add_argument("--hil-rate-rho", type=float, default=None,
                    help=f"--hil: the MCU clock-rate guard's bound (default {HIL_RATE_RHO}; the operating run's is "
                         "0.001 and refuses this argument)")
    ap.add_argument("--hub-fd", type=int, default=None,
                    help="the console hub's pipe (plan 2026-12-10-console-hub 3): the closing's verdict as one line")
    ap.add_argument("--handover-gate", action="store_true",
                    help="hub-started: no session DISARM while the board brakes, no ARM before this connection saw a "
                         "stand")
    ap.add_argument("--hil-slam-bridge", default=None,
                    help="--hil: the real SLAM source on a real-mode bridge's Unix socket (PR 7 7c-1b-2b) instead of "
                         "the synthetic SLAM")
    ap.add_argument("--replay", type=Path, default=None,
                    help="--run --hil --hil-slam-bridge: an observe record's LiDAR and IMU replayed behind the HIL run "
                         "(PR 7 7r; refused unless --lidar-config / --imu-config carry measured bounds)")
    ap.add_argument("--lidar-config", type=Path, default=REPO / "config/real/lidar.yaml",
                    help="--replay: the LiDAR config the layer and SLAM both take")
    ap.add_argument("--imu-config", type=Path, default=REPO / "config/real/imu.yaml",
                    help="--replay: the IMU source config")
    ap.add_argument("--allow-synthetic", action="store_true",
                    help="--replay: a synthetic record may be replayed (the output is marked not_for_judgement)")
    ap.add_argument("--duration-s", type=float, default=None, help="--hil: required, 0 < s <= 3600")
    ap.add_argument("--full-transport", action="store_true",
                    help="the full transport mission -- the default (PR-c2 C6); refused with --stop-at-lift and on a "
                         "--replay")
    ap.add_argument("--stop-at-lift", action="store_true",
                    help="S10: the mission stops at the carry height (the replay's mode; PR-c2 C6)")
    ap.add_argument("--insert-follow-slam", choices=("on", "off"), default="on",
                    help="--run: with the pocket check bypassed, the registered pallet's insert follows the SLAM's "
                         "corrections to its end (default), or holds one from before the pocket (off)")
    ap.add_argument("--swing-creep", choices=("on", "off"), default="on",
                    help="--run: in transport and return_home, halve the creep while the steering swings, down to "
                         "0.015 m/s; a leg that stalls on it gets its creep back with a warning "
                         "(docs/plans/2026-12-18-swing-creep.md; on by default, off turns it off)")
    ap.add_argument("--cusp-presteer", choices=("on", "off"), default="off",
                    help="--run: in transport and return_home, a new leg whose steering is more than the creep "
                         "threshold away stands and steers first, at most 10 s, then goes on with a warning "
                         "(docs/plans/2026-12-19-cusp-presteer.md; off by default)")
    ap.add_argument("--leg-ends", choices=("on", "off"), default="on",
                    help="--run: a gear change, a stand to look from and a step nearer the pallet are taken as reached 2 cm "
                         "before them, and a motion a little over the permission's limit is slowed to it, not cut to zero "
                         "(docs/plans/2026-12-29-leg-ends.md; on by default, off, or the file ~/hwday_looks/leg_ends_off, as "
                         "before)")
    ap.add_argument("--short-ways", choices=("on", "off"), default="on",
                    help="--run: a way joins its goal with gear changes and no more than 4 m longer than straight, not with one "
                         "gear however long (docs/plans/2026-12-29-shorter-ways.md; on by default, off, or the file "
                         "~/hwday_looks/long_ways, as before)")
    ap.add_argument("--narrow-aisle", choices=("on", "off"), default="off",
                    help="--run: in an aisle hardly longer than the truck, turn on the spot where the planner finds no way, "
                         "and drive straight at a pallet only as far as it needs "
                         "(docs/plans/2026-12-27-scaled-aisle-trailer.md; off by default)")
    ap.add_argument("--steer-link", type=Path, default=None, metavar="PATH|none",
                    help="--run: steer through the measured play table; --client real: config/real/steer_link.yaml by "
                         "default, off with a warning when the truck has none, off with none; --hil: only when given "
                         "(docs/plans/2026-12-22-operating-link-play.md)")
    ap.add_argument("--wheel-start", choices=("on", "off"), default="on",
                    help="--run: from a stand the drive asks 0.09 m/s (a supervised mission too, its 0.06 from there "
                         "on) until both wheels turn, and the wheel watch and the stall windows count from there "
                         "(docs/validation/2026-12-22-low-speed-start/README.md; on by default, off as before)")
    ap.add_argument("--c-relook", choices=("on", "off"), default="off",
                    help="--run --client real: a C observation that did not read the pallet is made once more from the "
                         "same stand, then after up to two straight moves the truck makes itself (0.10 m, then 0.20 m the "
                         "other way; 5 s shown before each), confirmed together with the B start "
                         "(docs/design/2026-12-22-c-relook-mission-path.md; off by default)")
    ap.add_argument("--one-mission", action="store_true",
                    help="--run --client real: end after the first completed transport (an unattended run); without it "
                         "the console takes the next pallet until --duration-s or a signal")
    ap.add_argument("--attended", metavar="DECISION",
                    help="--run --client real: a try with a person beside the truck and STOP in reach -- the "
                         "preconditions that only say not measured or not recorded are warned instead of refused "
                         "(lead-2026-12-22-attended)")
    ap.add_argument("--stop-check", type=Path,
                    help="with --attended: the day's file from tools/attended_stop_check.py; without it, or with a stop "
                         "not made, the run is warned; a stop made and failed refuses it")
    ap.add_argument("--insert-depth-check", choices=("off", "observe"), default="off",
                    help="--run: the insert-depth check observed on each insertion (B3, records and warnings only; "
                         "its files under --out-dir/insert_depth); a run argument so that no hashed file changes")
    ap.add_argument("--lift-timed", type=Path, default=REPO / "config/real/lift_timed.yaml",
                    help="--run: the lift's speed by drive time, used only while its encoder does not read "
                         "(docs/plans/2026-12-17-lift-by-drive-time.md)")
    ap.add_argument("--layer-file-inside-free", action="store_true",
                    help="--run --hil: keep the layer file's inside-body value (the synthetic HIL otherwise frees the "
                         "body's cells on the beams alone; transport plan PR-c1 C5)")
    ap.add_argument("--recovery-state", default=None,
                    help="--run --hil: take the durable recovery record's claim on the pty, the record in this "
                         "directory (a run's own, never the vehicle's; transport plan PR-a 6)")
    ap.add_argument("--device", default=None, help="--run --client real: the real board's tty")
    ap.add_argument("--client", choices=("hil", "real"), default=None,
                    help="--run --client real: the operating run (unlock U3e-1); with --precheck: open the real board "
                         "read-only and judge S10's operating preconditions only (U1)")
    ap.add_argument("--precheck", action="store_true",
                    help="--run --client real: judge the preconditions on the board's first STATE, write nothing, exit")
    ap.add_argument("--scan-socket", default=None, help="--client real: the scan container's datagram socket path")
    ap.add_argument("--slam-bridge", default=None,
                    help="--client real: omitted or 'launch' starts this run's own operating SLAM bridge; a path "
                         "attaches to a bridge started by hand (tools/real_slam_bridge.py)")
    ap.add_argument("--slam-cores", type=_slam_cores, default="others",
                    help="--client real, this run's own SLAM bridge: 'others' (default) the truck computer's cores the "
                         "control loop does not have, 'any' every core, or a list such as 3,4 -- not measured on the "
                         "truck yet")
    ap.add_argument("--record-recognition", action="store_true",
                    help="--run --client real only: keep every recognition observation's input (the window's depth "
                         "frames, stand pose, correction, range, decision values) and a result summary in "
                         "<out-dir>/recognition/ for an offline replay of the real gates (lead 2026-12-08). A writer "
                         "thread; stops by itself below 5 GB free on that disk (recognition/events.jsonl), the run "
                         "goes on")
    ap.add_argument("--imu-device", choices=("d435i", "none"), default=None,
                    help="--run --client real only: the operating IMU from the D435i owner (5b-2b); C7 qualifies it. "
                         "The owner also holds the recognition feed's ring, so the operating run takes d435i when the "
                         "argument is left out (hardware-day review 18); none runs without the camera on purpose")
    ap.add_argument("--depth-config", type=Path, default=REPO / "config/real/depth.yaml",
                    help="with --imu-device: the owner's depth.yaml (its mount.record ties the level reference)")
    ap.add_argument("--camera-owner-config", type=Path, default=REPO / "config/real/camera_owner.yaml",
                    help="with --imu-device: camera_owner.yaml (absent: the owner's ring diagnostic only)")
    ap.add_argument("--site-record", type=Path, default=None, help="--client real: the site record (plan 2.8)")
    ap.add_argument("--bundle-root", type=Path, default=None, help="--client real: SLAM_BUNDLE_ROOT (plan 2.8)")
    ap.add_argument("--registry", type=Path, default=REPO / "config/slam_map_bundles.yaml",
                    help="--client real: the map bundle registry")
    ap.add_argument("--console-lan", action="store_true",
                    help="--client real: serve the console on --host other than loopback (no authentication yet)")
    ap.add_argument("--console-origin-host", default=None,
                    help="--client real --console-lan: the host the tablet's browser uses for this console")
    ap.add_argument("--preconditions", type=Path, default=REPO / "config/real/s10_preconditions.yaml",
                    help="--client real: S10's human-confirmed precondition record")
    ap.add_argument("--s10a", "--config", dest="s10a", type=Path, default=None,
                    help="the S10-A file (default config/real/s10a.yaml; --run --hil: config/real/s10a_hil.yaml)")
    ap.add_argument("--settings", type=Path, default=REPO / "config/real/autonomy.yaml")
    ap.add_argument("--vehicle", type=Path, default=REPO / "config/real/vehicle.yaml")
    ap.add_argument("--watch", type=Path, default=REPO / "config/real/safety_watch.yaml")
    ap.add_argument("--layer", type=Path, default=REPO / "config/real/obstacle_layer_real.yaml",
                    help="the obstacle layer (its stop model is C13's; --client real and --hil)")
    ap.add_argument("--budget", type=Path, default=REPO / "config/real/obstacle_layer.yaml",
                    help="the layer latency budget file (--client real and --hil)")
    ap.add_argument("--map-bundle", type=Path, default=None,
                    help="the surveyed map bundle (verified by its manifest; its map id must be s10a.yaml's)")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--out-dir", type=Path, default=None, help="--run: the run record's folder (run.jsonl), required")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=0)
    ap.add_argument("--web-root", default=str(REPO / "console/web"), help="the console's pages (as the teleop bridge)")
    return ap


def transport_mode(args) -> tuple:
    """PR-c2 C6: the one transport mode every branch reads, ``(mode, refusal)``. The operating and synthetic HIL runs
    default to the full transport (``"full"``); ``--stop-at-lift`` is S10's stop at the carry height (``"s10"``); a
    ``--run --hil --replay`` keeps S10 -- its inputs carry no unloading or return -- and refuses ``--full-transport``.
    ``--full-transport`` is still accepted (it is the default); both flags together are refused."""
    stop, full = bool(getattr(args, "stop_at_lift", False)), bool(getattr(args, "full_transport", False))
    if stop and full:
        return None, "stop_at_lift_and_full_transport"
    replay = (getattr(args, "replay", None) is not None and bool(getattr(args, "run", False))
              and bool(getattr(args, "hil", False)))
    if replay and full:
        return None, "full_transport_not_in_replay"
    return ("s10" if replay or stop else "full"), None


def resolved_mode(args) -> str:
    """The mode this run's entry judged (``_resolve_or_refuse``, Codex PR-c2 impl round 3 P2-1); a namespace no entry
    judged gets the flags' own mode -- a refused pair raises (every entry prints it first)."""
    mode = getattr(args, "transport_mode", None)
    if mode is not None:
        return mode
    mode, why = transport_mode(args)
    if why is not None:
        raise ValueError(why)
    return mode


def main(argv=None) -> int:
    global _HUB_FD
    args = build_parser().parse_args(argv)
    _HUB_FD = args.hub_fd = _hub_pipe(args.hub_fd)  # the closing verdict writes through the same checked fd (r2 P2-3)
    why = _resolve_or_refuse(args)
    if why is not None:
        # printed only, before any branch can write --out or open a device (PR-c2 C6)
        _write({"run": False, "refused": [why], "opened": []}, None)
        return 2
    if args.recovery_state is not None and not (args.run and args.hil and args.client != "real"):
        _write({"run": False, "refused": ["recovery_state_hil_only"], "opened": []}, None)
        return 2
    if (args.attended is not None or args.stop_check is not None) and not (
            args.run and args.client == "real" and not args.hil and args.replay is None):
        # no other branch reads them: a HIL, replay or dry run would drop them without a word (Codex attended r1 P2)
        _write({"run": False, "refused": ["attended_only_on_the_operating_run"], "opened": []}, None)
        return 2
    if getattr(args, "record_recognition", False) and not (args.run and args.client == "real" and not args.precheck
                                                            and not args.hil and args.replay is None):
        _write({"run": False, "refused": ["record_recognition_only_on_the_operating_run"], "opened": []}, None)
        return 2
    if args.imu_device is not None and not (args.run and args.client == "real" and not args.precheck):
        # printed only, before any branch can write --out or open a device (5b-2 plan step 4)
        _write({"run": False, "refused": ["imu_device_only_on_the_operating_run"], "opened": []}, None)
        return 2
    if args.run and args.client == "real" and args.precheck:
        if args.hil or args.replay is not None:  # printed only: a REAL invocation never writes --out early
            _write({"run": False, "refused": ["real_with_hil" if args.hil else "real_with_replay"], "opened": []}, None)
            return 2
        return run_real_precheck(args)
    if args.run and args.client == "real" and not args.precheck:
        # hardware-day review 18 (Codex N11): the D435i owner is also the recognition feed's ring -- an operating run
        # without the argument used to run with recognition silently off; now it opens the camera, and only an explicit
        # --imu-device none runs without it (the record's recognition_feed row names that reason)
        _camera_choice(args)
        if not args.camera_off:
            args.imu_device = "d435i"
        # the operating run's arguments are judged before any other branch, and its refusals are printed only: an
        # --out given to it never cuts a file (Codex U3e-1 round 3 P2-2)
        refused = real_run_refused(args)
        if refused:
            _write({"run": False, "refused": refused, "opened": []}, None)
            return 2
        return run_real(args)
    if args.replay is not None and not (args.run and args.hil):
        _write({"run": False, "refused": ["replay_needs_run_hil"], "opened": []}, args.out)
        return 2
    if args.run:
        if args.client == "real":
            if args.hil:
                _write({"run": False, "refused": ["real_with_hil"], "opened": []}, args.out)
                return 2
            return run_real_precheck(args)
        if not args.hil:
            return run_refused(args.device, args.out)
        if args.s10a is None:
            args.s10a = REPO / "config/real/s10a_hil.yaml"
        return run_hil(args)
    if args.device is not None or args.hil:
        return run_refused(args.device or "hil", args.out)
    return dry_assemble(args.s10a or REPO / "config/real/s10a.yaml", args.settings, args.vehicle, args.map_bundle,
                        args.out, args.watch, resolved_mode(args))


if __name__ == "__main__":
    sys.exit(main())
