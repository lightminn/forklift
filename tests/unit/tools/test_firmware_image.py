"""tools/firmware_image.py (docs/plans/2026-12-10-console-hub.md 7.2, 7.9): the image folder the hub flashes, made
from an ELF -- with fake Arm tools standing in for readelf / objcopy."""

import importlib.util
import json
import struct
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("firmware_image", ROOT / "tools/firmware_image.py")
fi = importlib.util.module_from_spec(spec)
sys.modules["firmware_image"] = fi
spec.loader.exec_module(fi)

NORMAL = "forklift-mcu normal OPEN bc0f97f8a0fe rec=1f4207f4 waiver=17b73d71"
BENCH = "forklift-mcu commission OPEN 8a922485802b rec=1f4207f4 lim=lr1 bench16"
# readelf -lW of a real waived normal ELF (2026-12-12): .data loads in flash after .text, .bss has no file bytes
REAL_L = """
Program Headers:
  Type           Offset   VirtAddr   PhysAddr   FileSiz MemSiz  Flg Align
  EXIDX          0x00a6e4 0x080096e4 0x080096e4 0x00008 0x00008 R   0x4
  LOAD           0x001000 0x08000000 0x08000000 0x096ec 0x096ec R E 0x1000
  LOAD           0x00b000 0x20000000 0x080096ec 0x000a0 0x01588 RW  0x1000
"""


def test_the_load_range_reads_physical_addresses_and_skips_empty_segments():
    assert fi.load_range(REAL_L) == (0x08000000, 0x0800978C)
    bss = REAL_L + "  LOAD           0x000000 0x20001000 0x20001000 0x00000 0x00400 RW  0x1000\n"
    assert fi.load_range(bss) == (0x08000000, 0x0800978C)


@pytest.mark.parametrize("text,match", [
    ("  LOAD 0x0 0x08004000 0x08004000 0x100 0x100 R E 0x1000\n", "starts at"),
    ("  LOAD 0x0 0x08000000 0x08000000 0x100 0x100 R E 0x1000\n"
     "  LOAD 0x0 0x08100000 0x08100000 0x100 0x100 R E 0x1000\n", "not contiguous"),
    ("  LOAD 0x0 0x08000000 0x08000000 0x300000 0x300000 R E 0x1000\n", "over the"),
    ("  LOAD 0x0 0x08000000 0x08000000 0x100 0x100 R E 0x1000\n"
     "  LOAD 0x0 0x20000000 0x08000104 0x10 0x10 RW 0x1000\n", "not contiguous"),  # a 4-byte hole
    ("", "no LOAD"),
])
def test_the_load_range_refuses_what_is_not_one_flash_image(text, match):
    with pytest.raises(ValueError, match=match):
        fi.load_range(text)


def _bytes(ident, link="usb", reset=0x08000299, size=4096):
    b = struct.pack("<II", 0x20020000, reset) + b"\0" * 64 + f"{ident} link={link} cc=13.3.rel1".encode() + b"\0"
    return b + b"\xff" * (size - len(b))


def _fake_tools(tmp_path, data: bytes, size: int | None = None):
    """ARM_GNU_TOOLCHAIN_DIR with a readelf printing one LOAD of ``size`` and an objcopy writing ``data``."""
    d = tmp_path / "arm" / "bin"
    d.mkdir(parents=True)
    (tmp_path / "img.bin").write_bytes(data)
    (tmp_path / "fw.elf").write_bytes(b"\x7fELF stand-in")
    n = len(data) if size is None else size
    (d / "arm-none-eabi-readelf").write_text(
        f"#!/bin/sh\necho '  LOAD 0x001000 0x08000000 0x08000000 {n:#x} {n:#x} R E 0x1000'\n")
    (d / "arm-none-eabi-objcopy").write_text(f'#!/bin/sh\nfor a; do out="$a"; done\ncp {tmp_path / "img.bin"} "$out"\n')
    for f in d.iterdir():
        f.chmod(0o755)
    return tmp_path / "arm"


@pytest.mark.parametrize("ident", [NORMAL, BENCH])
def test_a_good_elf_makes_the_folder_the_hub_lists(tmp_path, monkeypatch, ident):
    from forklift_core.live import firmware_flash as ff

    monkeypatch.setenv("ARM_GNU_TOOLCHAIN_DIR", str(_fake_tools(tmp_path, _bytes(ident))))
    meta = fi.make(tmp_path / "fw.elf", tmp_path / "out" / "normal", "normal")
    assert meta["identity"] == ident and meta["link"] == "usb" and meta["size"] == 4096
    assert json.loads((tmp_path / "out/normal/image.json").read_text())["sha256"] == meta["sha256"]
    (img,) = ff.images(tmp_path / "out")
    assert img.problem is None and img.identity == ident


@pytest.mark.parametrize("data,size,match", [
    (_bytes(NORMAL, link="uart7"), None, "link=uart7"),
    (_bytes("forklift-mcu normal locked bc0f97f8a0fe"), None, "locked"),
    (_bytes(NORMAL.replace("a0fe", "a0fe-dirty")), None, "dirty"),
    (_bytes(NORMAL, reset=0x07000001), None, "리셋 주소"),
    (b"\0" * 64, None, "build_info"),
    (_bytes(NORMAL), 100, "LOAD range"),
])
def test_what_the_hub_would_not_flash_is_refused_and_leaves_nothing(tmp_path, monkeypatch, data, size, match):
    monkeypatch.setenv("ARM_GNU_TOOLCHAIN_DIR", str(_fake_tools(tmp_path, data, size)))
    with pytest.raises(ValueError, match=match):
        fi.make(tmp_path / "fw.elf", tmp_path / "out", "x")
    assert not (tmp_path / "out").exists()


@pytest.mark.parametrize("label", ["", ".hidden", "a/b", "x y", "a;b"])
def test_a_label_is_a_plain_folder_name(tmp_path, label):
    with pytest.raises(ValueError, match="label"):
        fi.make(tmp_path / "fw.elf", tmp_path / "out", label)
