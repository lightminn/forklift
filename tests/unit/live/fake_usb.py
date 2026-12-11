"""A fake /sys + /dev with USB devices, a fake dfu-util runner and image folders, for the flash module and the hub
(docs/plans/2026-12-10-console-hub.md 7)."""

import hashlib
import json
import os
import shutil
import struct
from pathlib import Path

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


def make_image(root: Path, label: str, ident: str = NORMAL, data: bytes | None = None, **over):
    data = fw_bytes(ident) if data is None else data
    d = root / label
    d.mkdir(parents=True)
    (d / "fw.bin").write_bytes(data)
    meta = {"label": label, "identity": ident, "sha256": hashlib.sha256(data).hexdigest(), "size": len(data)}
    meta.update(over)
    (d / "image.json").write_text(json.dumps(meta))
    return d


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
        link = self.sys / "bus/usb/devices" / d.name
        link.unlink()
        shutil.rmtree(d)
        for t in list((self.sys / "class/tty").iterdir()):
            if not t.exists():  # its device is gone
                t.unlink()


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
