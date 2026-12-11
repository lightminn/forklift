"""Flashing the WeAct H743 from the console hub over the ST ROM DFU (docs/plans/2026-12-10-console-hub.md 7.3).

The board enters ROM DFU when BOOT0 is held at power-on (the user's 12-08 decision; no software entry). Nothing
identifies the board while it is in ROM DFU (two boards reported the same ROM serial on 11-24), so the hub binds the
write to the board's USB *location* -- the controller's sysfs path and the port chain, not the bus number, which can
change across the Jetson reboot the power cycle brings -- and checks the app's UID before and after.

Pure functions plus one async runner; the hub owns the maintenance state.
"""

from __future__ import annotations

import asyncio
import contextlib
import hashlib
import json
import os
import re
import shutil
import struct
import time
from dataclasses import dataclass, field
from pathlib import Path

VID, DFU_PID, APP_PID = "0483", "df11", "5740"
FLASH_BASE = 0x08000000
FLASH_SIZE = 2 * 1024 * 1024
STEP_TIMEOUT_S = 120.0
LEAVE_OK = (0, 74)  # 74 is any I/O error in 0.11 (leaving without an answer among them): the app's return decides
DFU_UTIL = "dfu-util"
_WAIVER = re.compile(r"waiver=[0-9a-f]{8}")
# g_build_info (main.c) lands in .text: "<FW_IDENTITY> link=<kind> cc=<toolchain>", NUL-terminated
_BUILD_INFO = re.compile(rb"(forklift-mcu [\x20-\x7e]+?) link=([\x21-\x7e]+) cc=[\x20-\x7e]*\x00")
# the H743's RAM banks [start, end]: an initial stack pointer is at most the end of one (RM0433 memory map)
RAM_BANKS = ((0x20000000, 0x20020000), (0x24000000, 0x24080000), (0x30000000, 0x30048000), (0x38000000, 0x38010000))
# git describe --always --long: <tag>-<n>-g<12 hex>, or the 12 hex alone; "unknown" (git failed) is refused
_DESCRIBE = re.compile(r"(?:.+-\d+-g)?[0-9a-f]{12,40}")  # --abbrev=12 is a minimum (image_commit reads 12-40)
_USB_ROOT = re.compile(r"usb\d+")


class FlashError(RuntimeError):
    pass


# ---- images ---------------------------------------------------------------------------------------------------------
def allowed(identity: str) -> str | None:
    """None for an image the hub may flash: the open normal image with its e-stop waiver, or the bench image
    (``lim=lr1 bench16``), from a clean tree. Else the reason."""
    t = str(identity or "").split()
    if len(t) < 4 or t[0] != "forklift-mcu":
        return "제품 문자열이 아님"
    if t[3].endswith("-dirty"):
        return "dirty 빌드"
    if not _DESCRIBE.fullmatch(t[3]):
        return f"커밋을 알 수 없는 빌드 ({t[3]})"
    if t[1:3] == ["normal", "OPEN"]:
        return None if sum(1 for x in t if _WAIVER.fullmatch(x)) == 1 else "normal 이미지에 waiver= 가 하나가 아님"
    if t[1:3] == ["commission", "OPEN"]:
        return None if t[-2:] == ["lim=lr1", "bench16"] else "commission 이미지가 bench16 이 아님"
    return f"{t[1]} {t[2]} 이미지"


def identity_in_bytes(data: bytes) -> tuple[str, str]:
    """The image's own (identity, link) from ``g_build_info`` inside its bytes; exactly one, else FlashError."""
    found = _BUILD_INFO.findall(data)
    if len(found) != 1:
        raise FlashError(f"이미지 바이트 안의 build_info 가 {len(found)} 개")
    ident, link = found[0]
    return ident.decode("ascii"), link.decode("ascii")


def check_bytes(data: bytes, identity: str) -> str | None:
    """None when ``data`` is an image the hub may write as ``identity``: its own build_info names that identity with
    ``link=usb``, the identity is allowed, it fits the flash, and its vector table holds a stack pointer in RAM and a
    Thumb reset address inside the image (Codex 3a r2 P1-2)."""
    try:
        ident, link = identity_in_bytes(data)
    except FlashError as exc:
        return str(exc)
    if ident != identity:
        return f"image.json 의 제품 문자열이 바이트의 것과 다름 ({ident})"
    if link != "usb":
        return f"link={link} 이미지 (USB 만)"
    if (why := allowed(ident)) is not None:
        return why
    if not 8 <= len(data) <= FLASH_SIZE:
        return f"크기 {len(data)} B"
    sp, reset = struct.unpack_from("<II", data, 0)
    if not any(a < sp <= b for a, b in RAM_BANKS):
        return f"벡터 표의 스택 포인터 0x{sp:08x}"
    if not (reset & 1 and FLASH_BASE <= (reset & ~1) < FLASH_BASE + len(data)):
        return f"벡터 표의 리셋 주소 0x{reset:08x}"
    return None


@dataclass(frozen=True)
class Image:
    label: str
    folder: Path
    identity: str = ""
    sha256: str = ""
    size: int = 0
    problem: str | None = None

    def public(self) -> dict:
        return {"label": self.label, "identity": self.identity, "size": self.size, "sha256": self.sha256,
                "problem": self.problem}


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 16), b""):
            h.update(block)
    return h.hexdigest()


def images(root: Path) -> list[Image]:
    """Every ``<root>/<label>/image.json`` (a folder starting with ``.`` is an upload in progress), checked: the json
    readable, ``fw.bin`` of its size and sha256, and the identity allowed -- a hand-placed json gets no exception."""
    root = Path(root)
    if not root.is_dir():
        return []
    out = []
    for d in sorted(p for p in root.iterdir() if p.is_dir() and not p.name.startswith(".")):
        try:
            meta = json.loads((d / "image.json").read_text(encoding="utf-8"))
            ident, sha, size = str(meta["identity"]), str(meta["sha256"]), int(meta["size"])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            out.append(Image(d.name, d, problem=f"이미지 손상: image.json ({type(exc).__name__})"))
            continue
        problem = None
        data = None
        try:  # one read: the size, the hash and the checks are of the same bytes (Codex 3a-1 r2)
            if not 0 < size <= FLASH_SIZE or (d / "fw.bin").stat().st_size != size:
                problem = "이미지 손상: size"  # never read past the flash's size (r3)
            else:
                data = (d / "fw.bin").read_bytes()
        except OSError:
            problem = "이미지 손상: fw.bin 없음"
        if data is not None:
            if len(data) != size:
                problem = "이미지 손상: size"
            elif hashlib.sha256(data).hexdigest() != sha:
                problem = "이미지 손상: sha256"
            elif (why := check_bytes(data, ident)) is not None:
                problem = f"허용 안 되는 이미지: {why}"
        out.append(Image(d.name, d, ident, sha, size, problem))
    return out


def pin(image: Image, folder: Path) -> Path:
    """The chosen image's bytes copied into the maintenance folder and checked again there: what is written, read
    back and compared is this copy, whatever is pushed to the label later (Codex 3a r1 P1-3)."""
    if image.problem is not None:
        raise FlashError(image.problem)
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    tmp = folder / ".fw.bin.tmp"
    shutil.copyfile(image.folder / "fw.bin", tmp)
    if tmp.stat().st_size != image.size or _sha256(tmp) != image.sha256:
        tmp.unlink()
        raise FlashError("이미지가 목록 확인 뒤 바뀜: sha256")
    with open(tmp, "rb") as f:
        os.fsync(f.fileno())
    dest = folder / "fw.bin"
    os.replace(tmp, dest)
    return dest


# ---- udev -------------------------------------------------------------------------------------------------------------
def _rule_lines(path: Path) -> list[str]:
    return [ln.strip() for ln in path.read_text(encoding="utf-8").splitlines() if ln.strip() and not
            ln.lstrip().startswith("#")]


def udev_ready(installed: Path, repo_rule: Path, groups, dfu_util: str | None) -> str | None:
    """None when the hub can open the ROM DFU device itself: the repo's rule installed as it is, the hub's process in
    ``dialout`` (the rule's group) and ``dfu-util`` on PATH. Else the reason shown on the flash control."""
    try:
        have = _rule_lines(Path(installed))
    except OSError:
        return "DFU udev 규칙 미설치"
    try:
        want = _rule_lines(Path(repo_rule))
    except OSError:
        return "저장소에 DFU udev 규칙 없음"
    if have != want:
        return "DFU udev 규칙이 저장소 것과 다름"
    if "dialout" not in set(groups):
        return "허브가 dialout 그룹이 아님"
    if not dfu_util:
        return "dfu-util 없음"
    return None


def process_groups() -> set[str]:
    import grp

    names = set()
    for gid in os.getgroups() + [os.getegid()]:
        with contextlib.suppress(KeyError):
            names.add(grp.getgrgid(gid).gr_name)
    return names


# ---- sysfs ------------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Location:
    """A USB device's place: the controller's sysfs path (up to the root hub) and the port chain below it."""
    controller: str
    chain: str

    def public(self) -> dict:
        return {"controller": self.controller, "chain": self.chain}

    @classmethod
    def of(cls, d: dict | None) -> Location | None:
        if not isinstance(d, dict) or not isinstance(d.get("controller"), str) or not isinstance(d.get("chain"), str):
            return None
        return cls(d["controller"], d["chain"])


def _read(d: Path, name: str) -> str | None:
    try:
        return (d / name).read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return None


def usb_location(dev_dir: Path, sys_root: Path = Path("/sys")) -> Location | None:
    real = Path(os.path.realpath(dev_dir))
    try:
        parts = real.relative_to(Path(os.path.realpath(Path(sys_root) / "devices"))).parts
    except ValueError:
        return None
    for k, p in enumerate(parts):
        if _USB_ROOT.fullmatch(p):
            name = parts[-1]
            if "-" not in name or ":" in name:
                return None
            return Location("/".join(parts[:k]), name.split("-", 1)[1])
    return None


def _usb_devices(sys_root: Path):
    base = Path(sys_root) / "bus/usb/devices"
    if not base.is_dir():
        return
    for link in sorted(base.iterdir()):
        if ":" in link.name or link.name.startswith("usb"):
            continue  # interfaces and root hubs
        yield link


@dataclass(frozen=True)
class DfuDev:
    location: Location
    path: str  # dfu-util -p: <bus>-<chain>, taken now
    devnum: int  # dfu-util -n, from the same read
    node: str  # /dev/bus/usb/BBB/DDD


def dfu_devices(sys_root: Path = Path("/sys"), dev_root: Path = Path("/dev")) -> list[DfuDev]:
    out = []
    for d in _usb_devices(sys_root):
        if _read(d, "idVendor") != VID or _read(d, "idProduct") != DFU_PID:
            continue
        loc = usb_location(d, sys_root)
        bus, num = _read(d, "busnum"), _read(d, "devnum")
        if loc is None or not (bus or "").isdigit() or not (num or "").isdigit():
            continue
        out.append(DfuDev(loc, f"{int(bus)}-{loc.chain}", int(num), str(Path(dev_root) / "bus/usb" / f"{int(bus):03d}" /
                                                              f"{int(num):03d}")))
    return out


@dataclass(frozen=True)
class AppBoard:
    location: Location
    serial: str
    product: str
    tty: str
    access: bool


def app_boards(sys_root: Path = Path("/sys"), dev_root: Path = Path("/dev")) -> list[AppBoard]:
    """Every forklift-mcu app port (ST VCP 0483:5740 with a ``forklift-mcu *`` product string), with its location,
    UID serial, product and whether this process can read and write its tty."""
    out = []
    base = Path(sys_root) / "class/tty"
    if not base.is_dir():
        return out
    for t in sorted(base.iterdir()):
        if not t.name.startswith("ttyACM"):
            continue
        real = Path(os.path.realpath(t))  # .../<usb dev>/<intf>/tty/ttyACMn
        d = real.parent.parent.parent
        if _read(d, "idVendor") != VID or _read(d, "idProduct") != APP_PID:
            continue
        product = _read(d, "product") or ""
        if not product.startswith("forklift-mcu "):
            continue
        loc = usb_location(d, sys_root)
        if loc is None:
            continue
        node = Path(dev_root) / t.name
        out.append(AppBoard(loc, _read(d, "serial") or "", product, t.name,
                            os.access(node, os.R_OK | os.W_OK)))
    return out


# ---- flash ------------------------------------------------------------------------------------------------------------
@dataclass
class FlashResult:
    ok: bool
    step: str
    reason: str | None = None
    write_started: bool = False
    verified: bool = False
    steps: list = field(default_factory=list)


async def run_process(argv: list[str], timeout: float) -> tuple[int, str]:
    """One dfu-util step: its exit and output; killed at the timeout or when the hub's task is cancelled."""
    proc = await asyncio.create_subprocess_exec(*argv, stdin=asyncio.subprocess.DEVNULL,
                                                stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
    try:
        out, _ = await asyncio.wait_for(proc.communicate(), timeout)
    except (asyncio.TimeoutError, asyncio.CancelledError):
        with contextlib.suppress(ProcessLookupError):
            proc.kill()
        await proc.wait()
        raise
    return proc.returncode, out.decode(errors="replace")


def _bound(location: Location, node: str | None, sys_root, dev_root) -> tuple[DfuDev | None, str | None]:
    devs = dfu_devices(sys_root, dev_root)
    if len(devs) != 1:
        return None, f"ROM DFU 장치가 {len(devs)} 개 (1 개여야 함)"
    d = devs[0]
    if d.location != location:
        return None, f"ROM DFU 장치가 보드 자리에 있지 않음 ({d.location.controller} {d.location.chain})"
    if node is not None and d.node != node:
        return None, "ROM DFU 장치가 단계 사이에 다시 잡힘"
    return d, None


def _opens_rw(node: str) -> bool:
    try:
        os.close(os.open(node, os.O_RDWR | os.O_NONBLOCK))
    except OSError:
        return False
    return True


async def flash(pinned: Path, sha256: str, location: Location, attempt_dir: Path, *, run=run_process,
                sys_root: Path = Path("/sys"), dev_root: Path = Path("/dev"),
                dfu_util: str = DFU_UTIL, before_write=None) -> FlashResult:
    """Write, read back and compare, leave -- each step only on exactly one ROM DFU device at ``location`` with the
    node the first step saw. ``attempt_dir`` must be new (dfu-util -U does not overwrite). The pinned copy must still
    hash to ``sha256``, and the device node must open read-write before anything is written. ``before_write()`` runs
    just before the download step (the hub records ``write_started`` there)."""
    attempt_dir = Path(attempt_dir)
    try:
        attempt_dir.mkdir(parents=True)
    except FileExistsError:
        raise FlashError(f"attempt folder exists: {attempt_dir}") from None
    data = Path(pinned).read_bytes()
    res = FlashResult(False, "device")
    if hashlib.sha256(data).hexdigest() != sha256:
        res.step, res.reason = "image", "고정한 이미지 사본의 sha256 이 다름"
        return res
    node = None

    def record():
        (attempt_dir / "steps.json").write_text(json.dumps(res.steps, ensure_ascii=False, indent=1))

    async def step(name: str, args: list[str]) -> bool:
        nonlocal node
        dev, why = _bound(location, node, sys_root, dev_root)
        if dev is None:
            res.step, res.reason = "device", why
            res.steps.append({"step": "device", "before": name, "reason": why, "at": time.time()})
            record()
            return False
        node = dev.node
        # ROM mode only (",VID:PID"), at this path and device number from the same sysfs read (Codex 3a r2 P2-4)
        argv = [dfu_util, "-d", f",{VID}:{DFU_PID}", "-p", dev.path, "-n", str(dev.devnum), "-a", "0", *args]
        if name == "download":
            if not _opens_rw(dev.node):  # cold boot: sysfs can show before udev gives the node its mode
                res.step, res.reason = "device", f"{dev.node} 를 열 수 없음 (udev 규칙·dialout)"
                res.steps.append({"step": "device", "before": name, "reason": res.reason, "at": time.time()})
                record()
                return False
            res.write_started = True
            if before_write is not None:
                before_write()
        try:
            code, out = await run(argv, STEP_TIMEOUT_S)
        except asyncio.TimeoutError:
            code, out = None, f"timeout {STEP_TIMEOUT_S:g} s"
        res.steps.append({"step": name, "argv": argv, "exit": code, "output": out[-4000:], "at": time.time()})
        record()
        ok = code in (LEAVE_OK if name == "leave" else (0,))
        if not ok:
            res.step, res.reason = name, f"dfu-util {name} 실패 (exit {code})"
        return ok

    # what is written is the bytes just hashed, put in this attempt's own new folder (Codex 3a-1 r1 P1-1)
    write = attempt_dir / "write.bin"
    with open(write, "xb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    if not await step("download", ["-s", f"0x{FLASH_BASE:08x}", "-D", str(write)]):
        return res
    back = attempt_dir / "readback.bin"
    if not await step("upload", ["-s", f"0x{FLASH_BASE:08x}:{len(data)}", "-U", str(back)]):
        return res
    try:
        same = back.read_bytes() == data
    except OSError:
        same = False
    res.steps.append({"step": "compare", "equal": same, "at": time.time()})
    record()
    if not same:
        res.step, res.reason = "compare", "읽어 낸 내용이 이미지와 다름"
        return res
    res.verified = True
    if not await step("leave", ["-s", f"0x{FLASH_BASE:08x}:4:leave", "-U", str(attempt_dir / "leave.bin")]):
        return res
    res.ok, res.step = True, "leave"
    return res


_MISMATCH = ("앱이 다른 자리에 있음", "다른 보드 UID")


def app_mismatch(why: str | None) -> bool:
    """True for an app_back reason that names another board (another place or UID), not one still to come."""
    return bool(why) and why.startswith(_MISMATCH)


def board_at(location: Location, serial: str, *, sys_root: Path = Path("/sys"),
             dev_root: Path = Path("/dev")) -> str | None:
    """None unless an app now at ``location`` has another UID: the reason a retry for ``serial`` must not show BOOT0
    (r2 P1)."""
    for b in app_boards(sys_root, dev_root):
        if b.location == location and b.serial != serial:
            return f"{_MISMATCH[1]}: {b.serial} (기대 {serial})"
    return None


async def app_back(location: Location, serial: str, identity: str, *, wait_s: float = 30.0, poll_s: float = 0.5,
                   sys_root: Path = Path("/sys"), dev_root: Path = Path("/dev")) -> str | None:
    """None once exactly one forklift-mcu app runs at ``location`` with ``serial`` and ``product == identity``, and
    this process can open it; else, after ``wait_s``, the last reason. One app at another place or with another UID
    is answered at once (``app_mismatch`` is true for it): there is nothing to wait for (Codex 3a-2 r2 P1)."""
    if not serial:
        return "기대하는 보드 UID 가 비어 있음"
    end = time.monotonic() + wait_s
    why = "앱이 돌아오지 않음"
    while True:
        boards = app_boards(sys_root, dev_root)
        if (other := board_at(location, serial, sys_root=sys_root, dev_root=dev_root)) is not None:
            return other  # another UID at the place, however many apps there are (Codex 3a-2 r3 P1)
        if len(boards) > 1:
            why = f"앱 보드가 {len(boards)} 개"
        elif boards:
            b = boards[0]
            if b.location != location:
                return f"{_MISMATCH[0]} ({b.location.chain})"
            elif b.serial != serial:
                return f"{_MISMATCH[1]}: {b.serial} (기대 {serial})"
            elif b.product != identity:
                why = f"제품 문자열이 구운 이미지와 다름: {b.product}"
            elif not b.access:
                why = f"{b.tty} 읽기·쓰기 권한 없음"
            else:
                return None
        if time.monotonic() >= end:
            return why if why != "앱이 돌아오지 않음" else f"앱이 돌아오지 않음 ({wait_s:g} s)"
        await asyncio.sleep(poll_s)
