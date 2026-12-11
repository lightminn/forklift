"""The hub's flash module (docs/plans/2026-12-10-console-hub.md 7.3): images, udev readiness, sysfs locations, the
three dfu-util steps and the app's return -- against a fake sysfs and a fake runner."""

import asyncio
import hashlib
import json
import os
import struct
from pathlib import Path

import pytest

from forklift_core.live import firmware_flash as ff

NORMAL = "forklift-mcu normal OPEN fw-0-gabcdefabcdef rec=1f4207f4 waiver=0a1b2c3d"
BENCH = "forklift-mcu commission OPEN fw-0-gabcdefabcdef rec=1f4207f4 lim=lr1 bench16"
CTRL = "platform/3610000.usb"


def fw_bytes(ident: str = NORMAL, link: str = "usb", sp: int = 0x20020000, reset: int = 0x08000299,
             size: int = 1024) -> bytes:
    """An image's bytes as objcopy makes them: the vector table, then g_build_info somewhere in .text."""
    body = struct.pack("<II", sp, reset) + b"\0" * 200
    body += f"{ident} link={link} cc=13.3.rel1".encode() + b"\0"
    body += f"{ident}".encode() + b"\0"  # the USB descriptor's copy: no link=, not counted
    return body + b"\xff" * (size - len(body))


# ---- images ---------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("ident,ok", [
    (NORMAL, True), (BENCH, True),
    (NORMAL.replace("gabcdefabcdef", "gabcdefabcdef-dirty"), False),  # a dirty build
    ("forklift-mcu normal OPEN fw-0-gabcdefabcdef rec=1f4207f4", False),  # no waiver
    ("forklift-mcu commission OPEN fw-0-gabcdefabcdef rec=1f4207f4 lim=lr1", False),  # commission, not bench16
    ("forklift-mcu commission OPEN fw-0-gabcdefabcdef rec=1f4207f4 lim=lr1 sa1", False),  # fw-single
    ("forklift-mcu hil locked fw-0-gabcdefabcdef", False),
    ("forklift-mcu normal locked fw-0-gabcdefabcdef", False),
    ("forklift-mcu normal OPEN unknown rec=1f4207f4 waiver=0a1b2c3d", False),  # git describe failed
    ("forklift-mcu normal OPEN bc0f97f8a0fe rec=1f4207f4 waiver=0a1b2c3d", True),  # no tag: the 12 hex alone
    (NORMAL + " waiver=0a1b2c3d", False),  # two waivers
    ("", False),
])
def test_only_the_open_normal_and_the_bench_image_are_allowed(ident, ok):
    assert (ff.allowed(ident) is None) is ok


def _image(root: Path, label: str, ident: str = NORMAL, data: bytes | None = None, **over):
    data = fw_bytes(ident) if data is None else data
    d = root / label
    d.mkdir(parents=True)
    (d / "fw.bin").write_bytes(data)
    meta = {"label": label, "identity": ident, "sha256": hashlib.sha256(data).hexdigest(), "size": len(data)}
    meta.update(over)
    (d / "image.json").write_text(json.dumps(meta))
    return d


def test_the_image_list_marks_each_problem_and_keeps_good_ones(tmp_path):
    _image(tmp_path, "normal")
    _image(tmp_path, "bench", BENCH)
    _image(tmp_path, "short", size=999)
    _image(tmp_path, "hash", sha256="0" * 64)
    _image(tmp_path, "hil", "forklift-mcu hil locked fw-0-gabcdefabcdef")  # a hand-placed json: no exception
    _image(tmp_path, "liar", NORMAL, data=fw_bytes(BENCH))  # json says normal, bytes say bench
    _image(tmp_path, "uart", NORMAL, data=fw_bytes(NORMAL, link="uart7"))
    _image(tmp_path, "vec", NORMAL, data=fw_bytes(NORMAL, reset=0x08100001))
    (tmp_path / "broken").mkdir()
    (tmp_path / "broken" / "image.json").write_text("{not json")
    (tmp_path / ".upload-x").mkdir()  # a folder being uploaded is never listed
    got = {i.label: i.problem for i in ff.images(tmp_path)}
    assert got["normal"] is None and got["bench"] is None
    assert got["short"] == "이미지 손상: size" and got["hash"] == "이미지 손상: sha256"
    assert got["hil"].startswith("허용 안 되는 이미지")
    assert "바이트" in got["liar"] and "link=uart7" in got["uart"] and "리셋 주소" in got["vec"]
    assert got["broken"].startswith("이미지 손상")
    assert ".upload-x" not in got
    assert ff.images(tmp_path / "missing") == []


def test_pinning_copies_the_checked_bytes_and_refuses_a_changed_file(tmp_path):
    d = _image(tmp_path / "img", "normal")
    (img,) = ff.images(tmp_path / "img")
    pinned = ff.pin(img, tmp_path / "m")
    assert pinned.read_bytes() == (d / "fw.bin").read_bytes()
    (d / "fw.bin").write_bytes(b"other")
    with pytest.raises(ff.FlashError, match="sha256"):
        ff.pin(img, tmp_path / "m2")


# ---- udev -------------------------------------------------------------------------------------------------------------
def test_udev_ready_needs_the_rule_the_group_and_dfu_util(tmp_path):
    repo = tmp_path / "repo.rules"
    repo.write_text('# c\nSUBSYSTEM=="usb", ATTR{idProduct}=="df11", MODE="0660", GROUP="dialout"\n')
    inst = tmp_path / "etc.rules"
    assert ff.udev_ready(inst, repo, {"dialout"}, "/usr/bin/dfu-util") == "DFU udev 규칙 미설치"
    inst.write_text(repo.read_text().replace("0660", "0666"))
    assert ff.udev_ready(inst, repo, {"dialout"}, "/usr/bin/dfu-util") == "DFU udev 규칙이 저장소 것과 다름"
    inst.write_text(repo.read_text())
    assert ff.udev_ready(inst, repo, set(), "/usr/bin/dfu-util") == "허브가 dialout 그룹이 아님"
    assert ff.udev_ready(inst, repo, {"dialout"}, None) == "dfu-util 없음"
    assert ff.udev_ready(inst, repo, {"dialout"}, "/usr/bin/dfu-util") is None


# ---- sysfs ------------------------------------------------------------------------------------------------------------
class FakeSys:
    """A /sys with usb devices under one controller and the bus/usb/devices links, plus /dev nodes."""

    def __init__(self, root: Path):
        self.root, self.sys, self.dev = root, root / "sys", root / "dev"
        (self.sys / "bus/usb/devices").mkdir(parents=True)
        (self.sys / "class/tty").mkdir(parents=True)
        self.dev.mkdir()

    def usb(self, bus: int, chain: str, vid: str, pid: str, devnum: int = 5, product: str | None = None,
            serial: str | None = None, ctrl: str = CTRL) -> Path:
        parts = chain.split(".")
        d = self.sys / "devices" / ctrl / f"usb{bus}"
        for k in range(1, len(parts) + 1):
            d = d / f"{bus}-{'.'.join(parts[:k])}"
        d.mkdir(parents=True, exist_ok=True)
        for name, v in (("idVendor", vid), ("idProduct", pid), ("busnum", str(bus)), ("devnum", str(devnum)),
                        ("product", product), ("serial", serial)):
            if v is not None:
                (d / name).write_text(v + "\n")
        link = self.sys / "bus/usb/devices" / d.name
        if link.is_symlink():
            link.unlink()
        link.symlink_to(os.path.relpath(d, link.parent))
        node = self.dev / "bus/usb" / f"{bus:03d}" / f"{devnum:03d}"
        node.parent.mkdir(parents=True, exist_ok=True)
        node.write_text("")
        return d

    def app(self, bus: int, chain: str, serial: str, product: str = NORMAL, tty: str = "ttyACM0", **kw) -> Path:
        d = self.usb(bus, chain, "0483", "5740", product=product, serial=serial, **kw)
        intf = d / f"{d.name}:1.0"
        (intf / "tty" / tty).mkdir(parents=True)
        t = self.sys / "class/tty" / tty
        t.symlink_to(os.path.relpath(intf / "tty" / tty, t.parent))
        (self.dev / tty).write_text("")
        return d

    def remove(self, d: Path):
        import shutil

        link = self.sys / "bus/usb/devices" / d.name
        link.unlink()
        shutil.rmtree(d)
        for t in list((self.sys / "class/tty").iterdir()):
            if not t.exists():  # its device is gone
                t.unlink()


@pytest.fixture
def fs(tmp_path):
    return FakeSys(tmp_path)


def test_a_location_is_the_controller_and_the_port_chain_whatever_the_bus_number(fs):
    a = fs.usb(1, "2.3", "0483", "df11")
    b = fs.usb(4, "2.3", "0483", "df11", ctrl=CTRL)  # the same port after a renumbering
    la, lb = ff.usb_location(a, fs.sys), ff.usb_location(b, fs.sys)
    assert la == lb == ff.Location(CTRL, "2.3")
    other = fs.usb(1, "2.3", "0483", "df11", ctrl="platform/3550000.usb")
    assert ff.usb_location(other, fs.sys) != la


def test_dfu_devices_and_app_boards_read_from_sysfs(fs):
    fs.usb(1, "2.3", "0483", "df11", devnum=7)
    fs.usb(1, "2.1", "1d6b", "0002")  # something else
    fs.app(2, "1", "UID1")
    (d,) = ff.dfu_devices(fs.sys, fs.dev)
    assert d.location == ff.Location(CTRL, "2.3") and d.path == "1-2.3"
    assert d.node == str(fs.dev / "bus/usb/001/007")
    (b,) = ff.app_boards(fs.sys, fs.dev)
    assert (b.location, b.serial, b.product, b.tty) == (ff.Location(CTRL, "1"), "UID1", NORMAL, "ttyACM0")
    assert b.access is True


# ---- flash ------------------------------------------------------------------------------------------------------------
class Runner:
    """A board in DFU: a download keeps the -D file's bytes at its -s address, an upload reads them back (or
    ``upload``, to fake a mismatch); ``codes`` by step name."""

    def __init__(self, upload: bytes | None = None, codes=None, on_step=None):
        self.upload, self.codes, self.calls, self.on_step = upload, dict(codes or {}), [], on_step
        self.written, self.addr = None, None

    async def __call__(self, argv, timeout):
        step = "download" if "-D" in argv else ("leave" if ":leave" in " ".join(argv) else "upload")
        self.calls.append((step, list(argv), timeout))
        if self.on_step:
            self.on_step(step)
        if step == "download":
            self.addr = argv[argv.index("-s") + 1]
            self.written = Path(argv[argv.index("-D") + 1]).read_bytes()
        if step != "download" and "-U" in argv:
            out = Path(argv[argv.index("-U") + 1])
            assert not out.exists(), "dfu-util -U does not overwrite"
            back = self.upload if self.upload is not None else (self.written or b"")
            out.write_bytes(back if step == "upload" else b"\0\0\0\0")
        return self.codes.get(step, 74 if step == "leave" else 0), f"{step} output"


def _setup_flash(tmp_path, fs):
    data = fw_bytes()
    pinned = tmp_path / "pin" / "fw.bin"
    pinned.parent.mkdir()
    pinned.write_bytes(data)
    loc = ff.Location(CTRL, "2.3")
    fs.usb(1, "2.3", "0483", "df11", devnum=7)
    return data, pinned, loc


def test_the_three_steps_run_on_the_bound_device_and_the_leave_74_passes(tmp_path, fs):
    data, pinned, loc = _setup_flash(tmp_path, fs)
    run = Runner()
    res = asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "a1", run=run, sys_root=fs.sys, dev_root=fs.dev))
    assert res.ok and res.step == "leave" and res.reason is None
    assert run.written == data and run.addr == "0x08000000"  # the bytes hashed, at the flash base
    assert run.calls[0][1][-1] == str(tmp_path / "a1" / "write.bin")  # the attempt's own copy, not the pin
    steps = [c[0] for c in run.calls]
    assert steps == ["download", "upload", "leave"]
    for _, argv, timeout in run.calls:
        assert argv[:7] == ["dfu-util", "-d", ",0483:df11", "-p", "1-2.3", "-n", "7"]
        assert timeout == ff.STEP_TIMEOUT_S
    assert run.calls[1][1][run.calls[1][1].index("-s") + 1] == f"0x08000000:{len(data)}"
    assert json.loads((tmp_path / "a1" / "steps.json").read_text())[0]["step"] == "download"


@pytest.mark.parametrize("codes,stops_at", [({"download": 1}, "download"), ({"upload": 1}, "upload"),
                                            ({"leave": 1}, "leave")])
def test_a_failed_step_stops_the_sequence(tmp_path, fs, codes, stops_at):
    data, pinned, loc = _setup_flash(tmp_path, fs)
    run = Runner(data, codes)
    res = asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "a", run=run, sys_root=fs.sys, dev_root=fs.dev))
    assert not res.ok and res.step == stops_at
    assert [c[0] for c in run.calls][-1] == stops_at


def test_a_readback_mismatch_never_leaves(tmp_path, fs):
    data, pinned, loc = _setup_flash(tmp_path, fs)
    run = Runner(data[:-1] + bytes([data[-1] ^ 0xFF]))
    res = asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "a", run=run, sys_root=fs.sys, dev_root=fs.dev))
    assert not res.ok and res.step == "compare" and [c[0] for c in run.calls] == ["download", "upload"]
    assert res.verified is False


def test_a_second_dfu_device_writes_nothing(tmp_path, fs):
    data, pinned, loc = _setup_flash(tmp_path, fs)
    fs.usb(1, "2.4", "0483", "df11", devnum=9)
    run = Runner(data)
    res = asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "a", run=run, sys_root=fs.sys, dev_root=fs.dev))
    assert not res.ok and res.step == "device" and "2 개" in res.reason and run.calls == []


def test_the_one_dfu_device_at_another_location_writes_nothing(tmp_path, fs):
    data, pinned, _ = _setup_flash(tmp_path, fs)
    run = Runner(data)
    res = asyncio.run(ff.flash(pinned, SHA(data), ff.Location(CTRL, "9"), tmp_path / "b", run=run, sys_root=fs.sys,
                               dev_root=fs.dev))
    assert not res.ok and res.step == "device" and "보드 자리에 있지 않음" in res.reason and run.calls == []


def test_the_device_changing_between_steps_stops_before_the_next(tmp_path, fs):
    data, pinned, loc = _setup_flash(tmp_path, fs)

    def renumber(step):
        if step == "download":
            fs.usb(1, "2.3", "0483", "df11", devnum=8)  # re-enumerated: another node

    run = Runner(data, on_step=renumber)
    res = asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "a", run=run, sys_root=fs.sys, dev_root=fs.dev))
    assert not res.ok and res.step == "device" and [c[0] for c in run.calls] == ["download"]
    assert res.write_started is True


def test_an_attempt_folder_is_never_reused(tmp_path, fs):
    data, pinned, loc = _setup_flash(tmp_path, fs)
    (tmp_path / "a").mkdir()
    with pytest.raises(ff.FlashError, match="attempt"):
        asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "a", run=Runner(data), sys_root=fs.sys, dev_root=fs.dev))


# ---- the app's return -------------------------------------------------------------------------------------------------
def test_the_app_back_needs_one_app_at_the_location_with_the_serial_and_identity(tmp_path, fs):
    loc = ff.Location(CTRL, "2.3")
    check = lambda: asyncio.run(ff.app_back(loc, "UID1", NORMAL, wait_s=0.2, sys_root=fs.sys, dev_root=fs.dev,
                                            poll_s=0.05))
    assert check().startswith("앱이 돌아오지 않음")
    a = fs.app(1, "2.3", "UID2")
    assert "UID2" in check()
    fs.remove(a)
    a = fs.app(1, "2.3", "UID1", product=BENCH)
    assert "제품 문자열" in check()
    fs.remove(a)
    fs.app(1, "2.3", "UID1")
    assert check() is None
    fs.app(1, "2.4", "UID9", tty="ttyACM1")
    assert check().startswith("앱 보드가 2 개")


def SHA(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def test_a_changed_pin_or_a_node_that_does_not_open_writes_nothing(tmp_path, fs):
    data, pinned, loc = _setup_flash(tmp_path, fs)
    run = Runner(data)
    res = asyncio.run(ff.flash(pinned, SHA(b"other"), loc, tmp_path / "a", run=run, sys_root=fs.sys, dev_root=fs.dev))
    assert not res.ok and res.step == "image" and run.calls == [] and not res.write_started
    (fs.dev / "bus/usb/001/007").chmod(0o400)
    res = asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "b", run=run, sys_root=fs.sys, dev_root=fs.dev))
    assert not res.ok and res.step == "device" and "열 수 없음" in res.reason and run.calls == []
    assert not res.write_started


def test_the_identity_comes_from_the_bytes_once():
    assert ff.identity_in_bytes(fw_bytes(BENCH)) == (BENCH, "usb")
    with pytest.raises(ff.FlashError, match="0 개"):
        ff.identity_in_bytes(b"\0" * 64)
    with pytest.raises(ff.FlashError, match="2 개"):
        ff.identity_in_bytes(fw_bytes() + fw_bytes())
    assert "스택 포인터" in ff.check_bytes(fw_bytes(sp=0x08000000), NORMAL)


def test_the_repository_rule_is_the_one_the_hub_accepts_and_its_scripts_parse(tmp_path):
    import subprocess

    root = Path(__file__).resolve().parents[3]
    rule = root / "deploy/udev/99-forklift-dfu.rules"
    (line,) = [ln for ln in rule.read_text().splitlines() if ln.strip() and not ln.startswith("#")]
    for part in ('ENV{DEVTYPE}=="usb_device"', 'ATTR{idVendor}=="0483"', 'ATTR{idProduct}=="df11"', 'MODE="0660"',
                 'GROUP="dialout"'):
        assert part in line
    inst = tmp_path / "99-forklift-dfu.rules"
    inst.write_text("# a local comment differs, the rule does not\n" + line + "\n")
    assert ff.udev_ready(inst, rule, {"dialout"}, "/usr/bin/dfu-util") is None
    for script in ("install_dfu_rule.sh", "check_dfu_rule.sh"):
        assert subprocess.run(["bash", "-n", str(root / "deploy/udev" / script)]).returncode == 0
    assert subprocess.run(["bash", "-n", str(root / "tools/hwday/firmware_push.sh")]).returncode == 0


@pytest.mark.parametrize("sp,ok", [(0x20020000, True), (0x24080000, True), (0x21000000, False), (0x20000000, False),
                                   (0x38010004, False)])
def test_the_stack_pointer_is_the_top_of_one_ram_bank(sp, ok):
    assert (ff.check_bytes(fw_bytes(sp=sp), NORMAL) is None) is ok


def test_an_empty_expected_uid_never_matches(tmp_path, fs):
    fs.app(1, "2.3", "", product=NORMAL)
    assert "비어 있음" in asyncio.run(ff.app_back(ff.Location(CTRL, "2.3"), "", NORMAL, wait_s=0.1, poll_s=0.05,
                                                  sys_root=fs.sys, dev_root=fs.dev))


def test_before_write_runs_once_just_before_the_download(tmp_path, fs):
    data, pinned, loc = _setup_flash(tmp_path, fs)
    seen = []
    run = Runner(on_step=lambda step: seen.append(step))
    res = asyncio.run(ff.flash(pinned, SHA(data), loc, tmp_path / "a", run=run, sys_root=fs.sys, dev_root=fs.dev,
                               before_write=lambda: seen.append("before")))
    assert res.ok and seen == ["before", "download", "upload", "leave"]
