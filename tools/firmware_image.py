#!/usr/bin/env python3
"""Make the image folder the console hub flashes (docs/plans/2026-12-10-console-hub.md 7.2): ``fw.bin`` and
``image.json`` from a board build's ``fw.elf``, on the laptop that built it.

The image names itself: ``g_build_info`` (main.c, ``FW_IDENTITY link=<kind> cc=<toolchain>``) is merged into
``.text``, so the identity is read from the very bytes the hub writes (``firmware_flash.check_bytes``, which the hub
runs again on the Jetson). Refused: a dirty build, a link other than USB (the hub checks the app's return over USB),
any image the hub would not flash (the open normal image with its waiver, or the bench image), a bad vector table,
and an ELF whose loaded bytes are not one range from 0x08000000 inside the 2 MB flash.

The Arm tools come from ``$ARM_GNU_TOOLCHAIN_DIR/bin`` (the board build's own setting), else PATH.

    python tools/firmware_image.py <build dir>/boards/weact_h743/fw.elf <out folder> --label normal
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from forklift_core.live.firmware_flash import (  # noqa: E402
    FLASH_BASE,
    FLASH_SIZE,
    FlashError,
    check_bytes,
    identity_in_bytes,
)

LABEL = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,40}")


def tool(name: str) -> str:
    d = os.environ.get("ARM_GNU_TOOLCHAIN_DIR")
    return str(Path(d) / "bin" / name) if d else name


def load_range(readelf_l: str) -> tuple[int, int]:
    """The loaded flash range [start, end) from ``readelf -lW``'s LOAD rows (their physical addresses: the
    initialised data is loaded in flash and copied at reset). Refused unless one range from FLASH_BASE."""
    rows = []
    for line in readelf_l.splitlines():
        t = line.split()
        if t and t[0] == "LOAD":
            paddr, filesz = int(t[3], 16), int(t[4], 16)
            if filesz:
                rows.append((paddr, paddr + filesz))
    if not rows:
        raise ValueError("no LOAD segment with bytes")
    rows.sort()
    start, end = rows[0][0], rows[0][1]
    for a, b in rows[1:]:
        if a > end:  # objcopy -O binary would fill the hole: not the bytes the ELF loads
            raise ValueError(f"LOAD segments not contiguous: gap at 0x{end:08x}..0x{a:08x}")
        end = max(end, b)
    if start != FLASH_BASE:
        raise ValueError(f"image starts at 0x{start:08x}, not 0x{FLASH_BASE:08x}")
    if end - start > FLASH_SIZE:
        raise ValueError(f"image is {end - start} bytes, over the {FLASH_SIZE} byte flash")
    return start, end


def make(elf: Path, out: Path, label: str) -> dict:
    if not LABEL.fullmatch(label):
        raise ValueError(f"label {label!r}: letters, digits, '_', '.', '-' only")
    start, end = load_range(subprocess.run([tool("arm-none-eabi-readelf"), "-lW", str(elf)], check=True,
                                           capture_output=True, text=True).stdout)
    out.mkdir(parents=True, exist_ok=False)
    binp = out / "fw.bin"
    subprocess.run([tool("arm-none-eabi-objcopy"), "-O", "binary", str(elf), str(binp)], check=True)
    data = binp.read_bytes()
    try:
        if len(data) != end - start:
            raise ValueError(f"fw.bin is {len(data)} bytes, the LOAD range {end - start}")
        try:
            ident, link = identity_in_bytes(data)
        except FlashError as exc:
            raise ValueError(str(exc)) from None
        why = check_bytes(data, ident)
        if why is not None:
            raise ValueError(f"not flashed by the hub: {why} ({ident})")
    except ValueError:
        binp.unlink()
        out.rmdir()
        raise
    meta = {"label": label, "identity": ident, "link": link,
            "sha256": hashlib.sha256(data).hexdigest(), "size": len(data),
            "elf_sha256": hashlib.sha256(Path(elf).read_bytes()).hexdigest(),
            "made_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    (out / "image.json").write_text(json.dumps(meta, indent=1) + "\n")
    return meta


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("elf", type=Path)
    p.add_argument("out", type=Path, help="a new folder")
    p.add_argument("--label", required=True)
    a = p.parse_args(argv)
    try:
        meta = make(a.elf, a.out, a.label)
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(meta, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
