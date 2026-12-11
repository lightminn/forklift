"""The console hub's flash job (docs/plans/2026-12-10-console-hub.md 7.4, 7.9; ③a-2): entry, the maintenance state,
the watcher writing on a board in ROM DFU, the app's return, cancel / retry, restarts and the boot mode, the CLIs --
against a fake sysfs and a fake dfu-util (tests/unit/live/fake_usb.py)."""

from __future__ import annotations

import asyncio
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "live"))
import console_hub as ch  # noqa: E402
from fake_usb import BENCH, NORMAL, FakeSys, Runner, make_image  # noqa: E402

from forklift_core.live import flash_state as fs  # noqa: E402
from forklift_core.live.firmware_flash import Location  # noqa: E402

FAKE = [sys.executable, str(Path(__file__).with_name("fake_hub_child.py"))]
CTRL = "platform/3610000.usb"
LOC = Location(CTRL, "2.3")


def free_port() -> int:
    import socket

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Rig:
    def __init__(self, tmp_path: Path, *, register=True, rule=True, app=True, runner=None, modes=("teleop",)):
        self.tmp = tmp_path
        self.sysfs = FakeSys(tmp_path / "root")
        self.fw = tmp_path / "firmware"
        make_image(self.fw, "normal", NORMAL)
        make_image(self.fw, "bench", BENCH)
        self.rule = tmp_path / "repo.rules"
        self.rule.write_text('SUBSYSTEM=="usb", ATTR{idProduct}=="df11", MODE="0660", GROUP="dialout"\n')
        self.installed = tmp_path / "etc.rules"
        if rule:
            self.installed.write_text(self.rule.read_text())
        self.state = tmp_path / "state"
        if register:
            fs.Store(self.state).write_board("UID1", LOC, replace=False)
        if app:
            self.app = self.sysfs.app(1, "2.3", "UID1", product=NORMAL)
        self.runner = runner or Runner(on_step=self.power_cycle_on_leave)
        self.modes = modes
        self.dfu = None

    def config(self) -> ch.FlashConfig:
        return ch.FlashConfig(self.state, self.fw, installed_rule=self.installed, repo_rule=self.rule,
                              sys_root=self.sysfs.sys, dev_root=self.sysfs.dev, dfu_util="dfu-util",
                              groups=lambda: {"dialout"}, run=self.runner, poll_s=0.02, app_wait_s=0.5)

    def hub(self) -> ch.Hub:
        device = self.tmp / "mcu"
        device.write_text("")
        return ch.Hub({m: FAKE for m in self.modes}, device=str(device), child_port=free_port(), web_root=None,
                      origins=frozenset(), env=dict(os.environ), stop_limits={m: 3.0 for m in ch.MODES},
                      start_limit_s=8.0, lock_wait_s=0.5, restart_delay_s=0.2, flash=self.config())

    def boot0(self):
        """BOOT0 held at power-on: the app goes, the ROM DFU device comes at the same port."""
        if getattr(self, "app", None) is not None:
            self.sysfs.remove(self.app)
            self.app = None
        self.dfu = self.sysfs.usb(1, "2.3", "0483", "df11", devnum=9)

    def power_cycle_on_leave(self, step, product=None, serial="UID1"):
        if step == "leave":
            self.sysfs.remove(self.dfu)
            self.dfu = None
            self.app = self.sysfs.app(1, "2.3", serial, product=product or self.job_identity)

    job_identity = NORMAL


async def until(pred, timeout=5.0):
    end = asyncio.get_running_loop().time() + timeout
    while not pred():
        if asyncio.get_running_loop().time() > end:
            raise AssertionError("timed out")
        await asyncio.sleep(0.02)


def sha(rig, label):
    return json.loads((rig.fw / label / "image.json").read_text())["sha256"]


def test_without_a_state_dir_the_hub_has_no_flashing(tmp_path):
    async def body():
        hub = ch.Hub({}, device=str(tmp_path / "mcu"), child_port=free_port(), web_root=None, origins=frozenset())
        assert hub.status()["flash"] is None and hub.firmware_info() == {"t": "hub_firmware", "configured": False}
        assert await hub.flash_start("normal", "x") == (False, "flash_not_configured")
        assert hub.resume_flash() is None
    asyncio.run(body())


@pytest.mark.parametrize("setup,why", [
    (dict(register=False), "등록된 보드 없음"),
    (dict(rule=False), "DFU udev 규칙 미설치"),
    (dict(app=False), "보드 없음"),
])
def test_a_new_flash_needs_the_rule_a_registered_board_and_that_board_running(tmp_path, setup, why):
    async def body():
        rig = Rig(tmp_path, **setup)
        hub = rig.hub()
        assert why in hub.firmware_info()["entry"]
        ok, reply = await hub.flash_start("normal", sha(rig, "normal"))
        assert not ok and why in reply and hub.job is None and not rig.state.joinpath("maintenance").exists()
    asyncio.run(body())


def test_another_board_or_a_changed_or_missing_image_is_refused(tmp_path):
    async def body():
        rig = Rig(tmp_path, app=False)
        rig.app = rig.sysfs.app(1, "2.3", "UID9", product=NORMAL)
        hub = rig.hub()
        ok, reply = await hub.flash_start("normal", sha(rig, "normal"))
        assert not ok and "등록된 보드가 아님" in reply
        rig.sysfs.remove(rig.app)
        rig.app = rig.sysfs.app(1, "2.3", "UID1", product=NORMAL)
        assert await hub.flash_start("normal", "0" * 64) == (False, "image_changed")
        assert await hub.flash_start("nope", "0" * 64) == (False, "image_missing")
        assert hub.job is None
    asyncio.run(body())


def test_a_flash_stops_the_console_writes_on_boot0_and_ends_done_with_the_boot_mode_held(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        hub = rig.hub()
        ok, _ = await hub.switch("teleop")
        assert ok and hub.child is not None
        ok, why = await hub.flash_start("normal", sha(rig, "normal"))
        assert ok, why
        j = hub.job
        assert hub.child is None and hub.mode == "off" and j.stage == "waiting_dfu" and j.prompt
        assert not j.write_started and hub.last_stop["mode"] == "teleop"
        assert json.loads((rig.state / "maintenance/state.json").read_text())["stage"] == "waiting_dfu"
        assert await hub.switch("teleop") == (False, "maintenance")
        assert await hub.revert() == (False, "maintenance")
        rig.boot0()
        await until(lambda: hub.job.stage == "done")
        assert hub.job.write_started and hub.job.attempts == 1
        assert [c[0] for c in rig.runner.calls] == ["download", "upload", "leave"]
        assert rig.runner.written == (rig.fw / "normal/fw.bin").read_bytes()
        await hub.shutdown()
        # the power cycle restarts the hub too: done holds the boot mode, the page's choice ends it
        hub2 = rig.hub()
        assert hub2.resume_flash().stage == "done"
        assert await hub2.switch("teleop", why="boot") == (False, "maintenance")
        ok, _ = await hub2.switch("off")
        assert ok and hub2.job is None and not (rig.state / "maintenance").exists()
        assert len(list((rig.state / "history").iterdir())) == 1
        await hub2.shutdown()
    asyncio.run(body())


def test_cancel_only_before_anything_is_written_and_only_with_the_current_job(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        assert await hub.flash_cancel("old") == (False, "stale_job")
        assert await hub.flash_cancel(hub.job.job_id) == (True, None)
        assert hub.job is None and hub.mode == "off"
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        hub.job.write_started = True
        assert await hub.flash_cancel(hub.job.job_id) == (False, "write_started")
        await hub.shutdown()
    asyncio.run(body())


def test_a_failed_step_is_failed_and_a_retry_keeps_the_target_and_write_started(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        rig.runner = Runner(codes={"upload": 1})
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "failed")
        j = hub.job
        assert j.step == "upload" and j.write_started and "exit 1" in j.reason
        assert await hub.flash_cancel(j.job_id) == (False, "write_started")
        old = j.job_id
        assert await hub.flash_retry("stale", "bench", sha(rig, "bench")) == (False, "stale_job")
        rig.runner.codes = {}
        rig.runner.on_step = lambda step: rig.power_cycle_on_leave(step, product=BENCH)
        assert await hub.flash_retry(old, "bench", sha(rig, "bench")) == (True, None)
        assert hub.job.job_id != old and hub.job.history == [old] and hub.job.write_started
        assert hub.job.location == LOC.public() and hub.job.identity == BENCH
        await until(lambda: hub.job.stage == "done")
        assert hub.job.attempts == 2 and len(list((rig.state / "maintenance").glob("attempt-*"))) == 2
        await hub.shutdown()
    asyncio.run(body())


def test_another_board_coming_back_is_failed_not_done(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        rig.runner = Runner(on_step=lambda step: rig.power_cycle_on_leave(step, serial="UID9"))
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "failed")
        assert hub.job.step == "app" and "UID9" in hub.job.reason
        await hub.shutdown()
    asyncio.run(body())


def test_a_second_dfu_device_is_shown_and_never_written(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        rig.sysfs.usb(1, "2.4", "0483", "df11", devnum=11)
        await until(lambda: hub.dfu_seen == {"count": 2, "at_board": 1})
        await asyncio.sleep(0.1)
        assert rig.runner.calls == [] and hub.job.stage == "waiting_dfu"
        await hub.shutdown()
    asyncio.run(body())


def test_a_held_lease_refuses_the_flash_controls(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        hub = rig.hub()
        hub.lease_holder, hub.lease_ids = "tab-b", {"tab-b": "L1"}
        assert await hub.flash_start("normal", sha(rig, "normal"), client_id="tab-a") == (False,
                                                                                          "lease_held_by_another")
        assert (await hub.flash_start("normal", sha(rig, "normal"), client_id="tab-b", lease_id="L1"))[0]
        await hub.shutdown()
    asyncio.run(body())


def test_a_hub_stopped_mid_write_resumes_waiting_with_write_started(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        gate = asyncio.Event()

        async def stuck(argv, timeout):
            await gate.wait()  # never set: the service stops meanwhile
            return 0, ""

        rig.runner = stuck
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "writing" and hub.job.write_started)
        await hub.shutdown()
        assert json.loads((rig.state / "maintenance/state.json").read_text())["stage"] == "writing"
        hub2 = rig.hub()
        rig.runner = Runner(on_step=rig.power_cycle_on_leave)
        hub2.flash_cfg.run = rig.runner
        j = hub2.resume_flash()
        assert j.stage in ("waiting_dfu", "writing") and j.write_started
        await until(lambda: hub2.job.stage == "done")
        await hub2.shutdown()
    asyncio.run(body())


def test_a_state_file_that_does_not_read_holds_the_hub_as_failed(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        (rig.state / "maintenance").mkdir(parents=True)
        (rig.state / "maintenance/state.json").write_text("{")
        hub = rig.hub()
        j = hub.resume_flash()
        assert j.stage == "failed" and "손상" in j.reason
        assert await hub.switch("teleop", why="boot") == (False, "maintenance")
        assert await hub.flash_cancel(j.job_id) == (False, "write_started")
        await hub.shutdown()
    asyncio.run(body())


def _args(state, **kw):
    base = dict(state_dir=str(state), register_board=False, replace_board=False, end_maintenance=False, why=None)
    base.update(kw)
    return SimpleNamespace(**base)


def test_the_clis_refuse_beside_a_running_hub_and_record_what_they_did(tmp_path):
    rig = Rig(tmp_path, register=False)
    said = []
    store = fs.Store(rig.state)
    fd = ch.take_hub_lock(store)
    assert ch.run_cli(_args(rig.state, register_board=True), sys_root=rig.sysfs.sys, dev_root=rig.sysfs.dev,
                      out=said.append) == 2 and "멈추세요" in said[-1]
    os.close(fd)
    assert ch.run_cli(_args(rig.state, register_board=True), sys_root=rig.sysfs.sys, dev_root=rig.sysfs.dev,
                      out=said.append) == 0
    assert store.board()["serial"] == "UID1"
    assert ch.run_cli(_args(rig.state, register_board=True), sys_root=rig.sysfs.sys, dev_root=rig.sysfs.dev,
                      out=said.append) == 2 and "replace" in said[-1]
    rig.sysfs.app(1, "2.4", "UID2", tty="ttyACM1")
    assert ch.run_cli(_args(rig.state, replace_board=True), sys_root=rig.sysfs.sys, dev_root=rig.sysfs.dev,
                      out=said.append) == 2 and "exactly one" in said[-1]
    assert ch.run_cli(_args(rig.state, end_maintenance=True, why="x"), out=said.append) == 1
    store.begin()
    store.save(fs.Job(job_id="j1", stage="failed", label="normal", identity=NORMAL, sha256="0", size=1,
                      serial="UID1", location=LOC.public(), write_started=True))
    assert ch.run_cli(_args(rig.state, end_maintenance=True), out=said.append) == 2
    assert ch.run_cli(_args(rig.state, end_maintenance=True, why="board replaced"), out=said.append) == 0
    j = store.load()
    assert j.stage == "ended" and j.why == "board replaced" and j.step == "failed"


def test_after_another_board_answered_a_retry_needs_the_registered_board_back_first(tmp_path):
    """Codex 3a-2 r1 P1: a UID seen to be wrong is never written to by a retry's BOOT0."""
    async def body():
        rig = Rig(tmp_path)
        rig.runner = Runner(on_step=lambda step: rig.power_cycle_on_leave(step, serial="UID9"))
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "failed" and hub.job.step == "app")
        ok, why = await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal"))
        assert not ok and "UID9" in why and hub.job.stage == "failed"
        rig.sysfs.remove(rig.app)  # no app at all: still not the job's board confirmed
        rig.app = None
        ok, why = await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal"))
        assert not ok and "UID1" in why
        rig.app = rig.sysfs.app(1, "2.3", "UID1", product=NORMAL)  # the job's board is back
        rig.runner.on_step = rig.power_cycle_on_leave
        assert (await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal")))[0]
        await hub.shutdown()
    asyncio.run(body())


def test_a_write_that_raises_is_failed_not_stuck_in_writing(tmp_path):
    async def body():
        rig = Rig(tmp_path)

        async def broken(argv, timeout):
            raise FileNotFoundError("dfu-util")

        rig.runner = broken
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "failed")
        assert hub.job.step == "error" and "FileNotFoundError" in hub.job.reason and hub.job.write_started
        await hub.shutdown()
    asyncio.run(body())


def test_a_refused_pin_or_a_closing_hub_leaves_a_done_job_holding_the_boot_mode(tmp_path, monkeypatch):
    async def body():
        rig = Rig(tmp_path)
        store = fs.Store(rig.state)
        store.begin()
        store.save(fs.Job(job_id="d1", stage="done", label="normal", identity=NORMAL, sha256="0", size=1,
                          serial="UID1", location=LOC.public(), write_started=True))
        hub = rig.hub()
        hub.resume_flash()

        def refuse(img, folder):
            raise ch.ff.FlashError("이미지가 목록 확인 뒤 바뀜: sha256")

        monkeypatch.setattr(ch.ff, "pin", refuse)
        ok, why = await hub.flash_start("normal", sha(rig, "normal"))
        assert not ok and "sha256" in why
        assert hub.job.job_id == "d1" and store.load().stage == "done"
        hub.request_close()
        assert await hub.switch("teleop") == (False, "closing")
        assert store.load().stage == "done"
        await hub.shutdown()
    asyncio.run(body())


def test_boot0_waits_for_the_boards_lock_after_a_retry_or_a_restart(tmp_path, monkeypatch):
    async def body():
        rig = Rig(tmp_path)
        store = fs.Store(rig.state)
        store.begin()
        store.save(fs.Job(job_id="w1", stage="writing", label="normal", identity=NORMAL, sha256="0", size=1,
                          serial="UID1", location=LOC.public(), write_started=True))
        held = {"pid": 4242, "tool": "bringup.py"}
        monkeypatch.setattr(ch, "path_holder", lambda dev: held)
        hub = rig.hub()
        j = hub.resume_flash()
        await asyncio.sleep(0.15)
        assert j.stage == "waiting_dfu" and not hub.job.prompt
        monkeypatch.setattr(ch, "path_holder", lambda dev: None)
        await until(lambda: hub.job.prompt)
        await hub.shutdown()
    asyncio.run(body())


def test_a_verified_flash_whose_app_never_comes_back_can_be_written_again(tmp_path):
    async def body():
        rig = Rig(tmp_path)

        def no_app(step):  # the leave answers but no app ever enumerates
            if step == "leave":
                rig.sysfs.remove(rig.dfu)
                rig.dfu = None

        rig.runner = Runner(on_step=no_app)
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "verified" and bool(hub.job.reason))
        rig.runner.on_step = rig.power_cycle_on_leave
        assert (await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "done")
        await hub.shutdown()
    asyncio.run(body())


def test_cancel_loses_to_a_write_under_way(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        gate = asyncio.Event()
        inner = Runner(on_step=rig.power_cycle_on_leave)

        async def slow(argv, timeout):
            await gate.wait()
            return await inner(argv, timeout)

        rig.runner = slow
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "writing")
        assert await hub.flash_cancel(hub.job.job_id) in ((False, "switching"), (False, "write_started"))
        gate.set()
        await until(lambda: hub.job.stage == "done")
        await hub.shutdown()
    asyncio.run(body())


def test_the_service_holds_hub_lock_and_does_not_start_the_boot_mode_over_an_open_job(tmp_path):
    """amain itself (not resume_flash called by hand): the CLIs refuse beside it, and CONSOLE_MODE does not start."""
    async def body():
        rig = Rig(tmp_path)
        store = fs.Store(rig.state)
        store.begin()
        store.save(fs.Job(job_id="d1", stage="done", label="normal", identity=NORMAL, sha256="0", size=1,
                          serial="UID1", location=LOC.public(), write_started=True))
        mark = tmp_path / "started"
        child = tmp_path / "child.sh"
        child.write_text(f"#!/bin/sh\ntouch {mark}\nsleep 30\n")
        child.chmod(0o755)
        args = ch.build_parser().parse_args(["--port", str(free_port()), "--child-port", str(free_port()),
                                             "--device", str(tmp_path / "mcu"), "--mode", "teleop",
                                             "--child", f"teleop={child}", "--web-root", "",
                                             "--state-dir", str(rig.state), "--firmware-root", str(rig.fw)])
        task = asyncio.get_running_loop().create_task(ch.amain(args))
        await until(lambda: rig.state.joinpath("hub.lock").exists())
        await asyncio.sleep(0.5)
        said = []
        assert ch.run_cli(_args(rig.state, register_board=True), sys_root=rig.sysfs.sys, dev_root=rig.sysfs.dev,
                          out=said.append) == 2 and "멈추세요" in said[-1]
        assert not mark.exists()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
    asyncio.run(body())


def test_a_verified_retry_is_refused_when_another_uid_is_at_the_place_and_the_job_fails(tmp_path):
    """Codex 3a-2 r2 P1: the retry decides a verified job before its app wait does."""
    async def body():
        rig = Rig(tmp_path)

        def no_app(step):
            if step == "leave":
                rig.sysfs.remove(rig.dfu)
                rig.dfu = None

        rig.runner = Runner(on_step=no_app)
        hub = rig.hub()
        hub.flash_cfg.app_wait_s = 60.0  # the wait would not end by itself during the test
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "verified")
        hub.job.reason = "앱이 돌아오지 않음 (30 s): 전원을 껐다 켜세요 (BOOT0 없이)"
        rig.app = rig.sysfs.app(1, "2.3", "UID9", product=NORMAL)
        ok, why = await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal"))
        assert not ok and "UID9" in why
        assert hub.job.stage == "failed" and hub.job.step == "app"
        await hub.shutdown()
    asyncio.run(body())


def test_the_board_record_does_not_change_under_an_open_job(tmp_path):
    rig = Rig(tmp_path)
    store = fs.Store(rig.state)
    store.begin()
    store.save(fs.Job(job_id="j1", stage="failed", label="normal", identity=NORMAL, sha256="0", size=1,
                      serial="UID1", location=LOC.public(), write_started=True, step="app"))
    said = []
    assert ch.run_cli(_args(rig.state, replace_board=True), sys_root=rig.sysfs.sys, dev_root=rig.sysfs.dev,
                      out=said.append) == 2 and "--end-maintenance" in said[-1]


def test_the_same_boards_wrong_product_is_retried_without_confirmation(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        rig.runner = Runner(on_step=lambda step: rig.power_cycle_on_leave(step, product=BENCH))
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "failed")
        assert hub.job.step == "product"
        rig.sysfs.remove(rig.app)
        rig.app = None  # the app gone again: a retry is still allowed (the same UID was seen)
        rig.runner.on_step = rig.power_cycle_on_leave
        assert (await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal")))[0]
        await hub.shutdown()
    asyncio.run(body())


def test_retry_and_cancel_change_nothing_after_the_service_stop(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        hub.request_close()
        assert await hub.flash_cancel(hub.job.job_id) == (False, "closing")
        hub.job.stage = "failed"
        assert await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal")) == (False, "closing")
        await hub.shutdown()
    asyncio.run(body())


def test_a_new_job_replaces_a_done_one_with_a_state_file_at_every_step(tmp_path):
    st = fs.Store(tmp_path)
    st.begin()
    st.save(fs.Job(job_id="d1", stage="done", label="normal", identity=NORMAL, sha256="0", size=1, serial="UID1",
                   location=LOC.public(), write_started=True))
    new = tmp_path / "maintenance.new"
    new.mkdir()
    fs.write_json(new / "state.json", fs.Job(job_id="n1", stage="waiting_dfu", label="normal", identity=NORMAL,
                                             sha256="0", size=1, serial="UID1", location=LOC.public()).public())
    assert st.load().job_id == "d1" and not new.exists()  # cut before the old one moved: dropped, the old holds
    import shutil

    new.mkdir()
    fs.write_json(new / "state.json", fs.Job(job_id="n1", stage="waiting_dfu", label="normal", identity=NORMAL,
                                             sha256="0", size=1, serial="UID1", location=LOC.public()).public())
    shutil.move(str(st.dir), tmp_path / "history-x")
    assert st.load().job_id == "n1" and not new.exists()  # cut between the renames: the swap is finished
    pin = tmp_path / "pin.bin"
    pin.write_bytes(b"x")
    st.replace(fs.Job(job_id="n2", stage="waiting_dfu", label="normal", identity=NORMAL, sha256="0", size=1,
                      serial="UID1", location=LOC.public()), pin)
    assert st.load().job_id == "n2" and (st.dir / "fw.bin").read_bytes() == b"x"


@pytest.mark.parametrize("field,value", [("attempts", "1"), ("write_started", 1), ("prompt", "yes"),
                                         ("history", "a1")])
def test_a_job_field_of_the_wrong_type_is_a_corrupt_state(tmp_path, field, value):
    st = fs.Store(tmp_path)
    st.dir.mkdir(parents=True)
    data = fs.Job(job_id="a", stage="writing", label="normal", identity=NORMAL, sha256="0", size=1, serial="UID1",
                  location=LOC.public(), write_started=True).public()
    data[field] = value
    st.state.write_text(json.dumps(data))
    j = st.load()
    assert j.stage == "failed" and "손상" in j.reason and j.write_started


def test_the_watcher_never_shows_boot0_while_a_console_runs_or_a_switch_holds_the_lock(tmp_path, monkeypatch):
    """Codex 3a-2 r2 P2: a watcher left from an earlier job must not prompt before the new job's console stopped."""
    async def body():
        rig = Rig(tmp_path)
        store = fs.Store(rig.state)
        store.begin()
        store.save(fs.Job(job_id="w1", stage="waiting_dfu", label="normal", identity=NORMAL, sha256="0", size=1,
                          serial="UID1", location=LOC.public()))
        monkeypatch.setattr(ch, "path_holder", lambda dev: None)
        hub = rig.hub()
        hub.child = SimpleNamespace(mode="teleop")  # a console still closing
        hub.resume_flash()
        await asyncio.sleep(0.15)
        assert not hub.job.prompt
        hub.child = None
        async with hub._lock:  # a switch under way
            await asyncio.sleep(0.15)
            assert not hub.job.prompt
        await until(lambda: hub.job.prompt)
        await hub.shutdown()
    asyncio.run(body())


def test_an_app_without_access_keeps_the_job_verified_and_waiting(tmp_path):
    async def body():
        rig = Rig(tmp_path)

        def locked_app(step):
            rig.power_cycle_on_leave(step)
            if step == "leave":
                (rig.sysfs.dev / "ttyACM0").chmod(0)

        rig.runner = Runner(on_step=locked_app)
        hub = rig.hub()
        hub.flash_cfg.app_wait_s = 0.2
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "verified" and "권한" in (hub.job.reason or ""))
        (rig.sysfs.dev / "ttyACM0").chmod(0o600)
        await until(lambda: hub.job.stage == "done")
        await hub.shutdown()
    asyncio.run(body())


def test_another_uid_seen_by_a_refused_retry_is_kept_after_that_board_turns_dfu(tmp_path):
    """Codex 3a-2 r3 P1: failed/upload, UID9 at the place refuses a retry; UID9 in DFU still refuses the next."""
    async def body():
        rig = Rig(tmp_path)
        rig.runner = Runner(codes={"upload": 1})
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "failed")
        rig.sysfs.remove(rig.dfu)
        rig.dfu = None
        rig.app = rig.sysfs.app(1, "2.3", "UID9", product=NORMAL)
        ok, why = await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal"))
        assert not ok and "UID9" in why and hub.job.mismatch
        rig.boot0()  # UID9 into DFU: no app to compare any more
        ok, why = await hub.flash_retry(hub.job.job_id, "normal", sha(rig, "normal"))
        assert not ok and "UID1" in why and rig.runner.calls[-1][0] == "upload"  # nothing written since
        await hub.shutdown()
    asyncio.run(body())


def test_another_uid_among_two_apps_fails_the_verified_job(tmp_path):
    async def body():
        rig = Rig(tmp_path)

        def two(step):
            if step == "leave":
                rig.sysfs.remove(rig.dfu)
                rig.dfu = None
                rig.sysfs.app(1, "2.3", "UID9", product=NORMAL)
                rig.sysfs.app(1, "2.4", "UID1", product=NORMAL, tty="ttyACM1")

        rig.runner = Runner(on_step=two)
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.boot0()
        await until(lambda: hub.job.stage == "failed")
        assert hub.job.step == "app" and "UID9" in hub.job.mismatch
        await hub.shutdown()
    asyncio.run(body())


def test_another_uid_at_the_place_while_waiting_fails_the_job_before_any_write(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        hub = rig.hub()
        assert (await hub.flash_start("normal", sha(rig, "normal")))[0]
        rig.sysfs.remove(rig.app)
        rig.app = rig.sysfs.app(1, "2.3", "UID9", product=NORMAL)  # boards swapped before BOOT0
        await until(lambda: hub.job.stage == "failed")
        rig.boot0()
        await asyncio.sleep(0.15)
        assert hub.job.mismatch and rig.runner.calls == []
        await hub.shutdown()
    asyncio.run(body())


def test_a_swap_cut_before_the_old_job_moved_never_comes_back_after_a_mode_press(tmp_path):
    async def body():
        rig = Rig(tmp_path)
        store = fs.Store(rig.state)
        store.begin()
        store.save(fs.Job(job_id="d1", stage="done", label="normal", identity=NORMAL, sha256="0", size=1,
                          serial="UID1", location=LOC.public(), write_started=True))
        new = rig.state / "maintenance.new"
        new.mkdir()
        fs.write_json(new / "state.json", fs.Job(job_id="n1", stage="waiting_dfu", label="normal",
                                                 identity=NORMAL, sha256="0", size=1, serial="UID1",
                                                 location=LOC.public()).public())
        hub = rig.hub()
        assert hub.resume_flash().job_id == "d1" and not new.exists()
        assert (await hub.switch("off"))[0]
        await hub.shutdown()
        assert rig.hub().resume_flash() is None
    asyncio.run(body())


def test_a_failed_swap_leaves_the_hub_on_what_is_on_disk(tmp_path, monkeypatch):
    async def body():
        rig = Rig(tmp_path)
        real = fs.Store.replace

        def then_fail(self, job, pin_src):
            real(self, job, pin_src)
            raise OSError("fsync")

        monkeypatch.setattr(fs.Store, "replace", then_fail)
        hub = rig.hub()
        ok, why = await hub.flash_start("normal", sha(rig, "normal"))
        assert not ok and "fsync" in why
        assert hub.job is not None and hub.job.stage == "waiting_dfu"  # the job on disk holds the hub
        assert await hub.switch("teleop") == (False, "maintenance")
        await hub.shutdown()
    asyncio.run(body())


def test_a_step_of_the_wrong_type_is_a_corrupt_state(tmp_path):
    st = fs.Store(tmp_path)
    st.dir.mkdir(parents=True)
    data = fs.Job(job_id="a", stage="failed", label="normal", identity=NORMAL, sha256="0", size=1, serial="UID1",
                  location=LOC.public(), write_started=True).public()
    data["step"] = ["app"]
    st.state.write_text(json.dumps(data))
    assert "손상" in st.load().reason
