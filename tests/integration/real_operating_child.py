"""TEST ONLY: the operating REAL run (``tools/real_autonomy.run_real``) as a child of the end-to-end test
(tests/integration/test_real_run_operating.py, operating plan 2026-11-26 6.1).

The command line refuses a pty, so this child calls ``run_real`` itself with the test's transport factory. The test
hands the child its pty's slave fd (``fd``, inherited); the child takes that fd only -- never a path -- and only when
it is a pty slave: anything else (a real tty, a file) and the child refuses before any test identity is given (Codex U3e-1 implementation round 1 P1). On that fd, ``RealTtyTransport.open`` runs as on the board
(the executor lock taken first, the fd set raw) with the operating product string and serial the test gives. Every write the transport makes -- each frame's first write, each continuation and
the frame-less resync bytes -- is logged with its byte count (``writes.jsonl``), so "no motion byte" is judged on
what reached the device. The precondition judgement runs as it is (U3e-2 removed the unlock's lock).

usage: python real_operating_child.py <config.json>"""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

import real_autonomy as tool  # noqa: E402
import real_loop_transport as rlt  # noqa: E402



def _the_tests_pty(fd: int) -> bool:
    import os
    import stat

    from forklift_core.live.model_peer import PTY_SLAVE_MAJORS

    try:
        st = os.fstat(fd)
    except OSError:
        return False
    return stat.S_ISCHR(st.st_mode) and os.major(st.st_rdev) in PTY_SLAVE_MAJORS


def _slowed(*, plan_x: float, stall_s: float, every_s: float) -> None:
    """The truck's computer on this host: every planner answer kept back until ``plan_x`` times as long as it took, and,
    while an answer is waited for with the truck not driving, the control loop stopped for ``stall_s`` each ``every_s``."""
    from forklift_core.live import real_autonomy as ra
    from forklift_core.live.real_loop import RealLoop
    from forklift_core.planning.plan_worker import PlanWorker

    asked, submit, poll = {}, PlanWorker.submit, PlanWorker.poll

    def submit_(self, name, payload):
        at = time.monotonic()
        job = submit(self, name, payload)
        asked[job] = at
        return job

    def poll_(self, job):
        came = self.arrival(job)
        if came is not None and time.monotonic() < came + (plan_x - 1.0) * (came - asked.get(job, came)):
            return None
        return poll(self, job)

    PlanWorker.submit, PlanWorker.poll = submit_, poll_
    cycle, last = RealLoop.cycle, [0.0]

    def cycle_(self, now_ns):
        if self.core.job_pending() and self.permit.state not in (ra.ARMING, ra.READY, ra.DRIVING) \
                and time.monotonic() - last[0] > every_s:
            time.sleep(stall_s)
            last[0] = time.monotonic()
            print(json.dumps({"stalled_s": stall_s, "permit": str(self.permit.state)}), file=sys.stderr, flush=True)
        return cycle(self, now_ns)

    RealLoop.cycle = cycle_


def main() -> int:
    cfg = json.loads(Path(sys.argv[1]).read_text())
    if os.environ.get("FK_LINED_MM"):  # the room beside the blades the insert is begun with
        from forklift_core.live.real_loop import RealLoop

        RealLoop.LINED_UP_GAP_M = float(os.environ["FK_LINED_MM"]) / 1000
    fd = int(cfg["fd"])
    if not _the_tests_pty(fd):
        print(json.dumps({"run": False, "refused": ["child_fd_not_a_pty"]}), flush=True)
        return 2  # before the judgement is touched or any identity handed out
    log = open(cfg["writes_log"], "a", buffering=1)  # noqa: SIM115 -- open for the run's whole life

    class LoggedTransport(rlt.RealTtyTransport):
        def _os_write(self, data, path, frame=None):
            n = super()._os_write(data, path, frame)
            log.write(json.dumps({"ns": time.monotonic_ns(), "path": path, "kind": getattr(frame, "kind", None),
                                  "seq": getattr(frame, "seq", None), "n": int(n or 0)}) + "\n")
            return n

    def opener(path, before_config=None, before_close=None):
        if before_config is not None:
            before_config(fd)  # the executor lock (and the recovery claim) on this very fd first, as on the board
        try:
            rlt._raw(fd)  # noqa: SLF001
            os.set_blocking(fd, False)  # as the board's open_raw leaves it: a full pty is EAGAIN, never a wait
        except BaseException:
            # as open_raw (Codex PR-c2 impl round 5 P3): the claim handed back first; False keeps the fd open
            if before_close is None or before_close(fd) is not False:
                os.close(fd)
            raise
        return fd

    claim = {}
    if cfg.get("recovery_state") is not None:  # PR-c2: the operating opening's recovery claim, as _operating_factory
        import uuid

        from forklift_core.live import recovery_record as rec

        run_id = uuid.uuid4().hex
        tool.new_run_id = lambda: run_id  # the run's id is the claim's generation, as on the board
        state = Path(cfg["recovery_state"])
        claim = {"claim": run_id, "recovery_paths": rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME)}

    def factory(device):
        # the model's MCU clock follows this host's MONOTONIC (mcu_model.c): its "RAW" twin is MONOTONIC too, as the
        # HIL run's (plan 2026-12-10-rate-guard-autonomy-observe; the board's own default is a real RAW PairClock)
        from forklift_core.hostclock import PairClock, mono_ns

        return LoggedTransport.open(device, opener=opener, allow_pty=True, clock=PairClock(raw=mono_ns),
                                    product_reader=lambda _fd: cfg["product"],
                                    serial_reader=lambda _fd: cfg["serial"], **claim)

    args = tool.build_parser().parse_args(cfg["argv"])
    # the rate guard's bound: the HIL tests' quick 0.05 (the operating 0.001 needs about 30 s of baseline on the pty);
    # ``rate_rho`` in the config overrides it (the test that checks the operating bound verifies in time)
    from forklift_core.live import real_run as _rrun

    _rrun.RUN_RATE_RHO = float(cfg.get("rate_rho", 0.05))
    if os.environ.get("FK_ON_SITE"):  # so many pallets in the room, whatever the kinds' file says
        _rrun.kind_on_site = lambda *a, **k: int(os.environ["FK_ON_SITE"])
    if cfg.get("record_close_fails"):  # PR-c2: the run record's end not written whole (exit 3 on both sides)
        from forklift_core.live import real_run as rrun

        closing = rrun.RunRecord.close

        def close_fails(self, end, *a, **k):
            closing(self, end, *a, **k)
            return False

        rrun.RunRecord.close = close_fails
    slow = dict(cfg.get("slow") or {})
    if slow.get("truck") is not None:
        sys.path.insert(0, str(REPO / "tests" / "integration"))
        import truck_load

        truck_load.install(**slow.pop("truck"))
    if slow:
        _slowed(**slow)
    owner_factory = None
    if cfg.get("fake_owner") is not None:  # 5b-2b: the D435i owner faked (tests/integration/fake_d435i_owner.py)
        sys.path.insert(0, str(REPO / "tests" / "integration"))
        import fake_d435i_owner

        owner_factory = fake_d435i_owner.factory(cfg["fake_owner"])
        if cfg["fake_owner"].get("reads") is not None:
            import fake_recognition

            fake_recognition.install(cfg["fake_owner"]["reads"])
    if cfg.get("fork_camera") is not None:
        sys.path.insert(0, str(REPO / "tests" / "integration"))
        import fake_fork_camera

        fake_fork_camera.install(cfg["fork_camera"])
    try:
        return tool.run_real(args, transport_factory=factory, owner_factory=owner_factory)
    finally:
        log.close()


if __name__ == "__main__":
    sys.exit(main())
