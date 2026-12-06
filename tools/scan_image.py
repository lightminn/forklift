#!/usr/bin/env python3
"""The A2M12 scan image's tag, from its inputs (7a-3 plan 5): the forklift patches to sllidar_ros2,
deploy/ros2/Dockerfile.scan (the pinned SDK commit, the build and the SDK test) and the architecture's base image
(deploy/ros2/scan_image_base.txt: its reference and ID -- Codex 7a-3b round 1 P2-5). ``config/real/lidar.yaml``
``scan_image`` is the one place the tag is written; the build entry points compute it here and stop when the two
differ, and the launchers read it from there.

    python3 tools/scan_image.py tag --arch amd64|arm64     the tag the inputs give
    python3 tools/scan_image.py configured --arch ...      the tag lidar.yaml names
    python3 tools/scan_image.py check --arch ...           exit 1 (and say both) when they differ
    python3 tools/scan_image.py tarball --arch ...         the tarball name a built image is saved under
    python3 tools/scan_image.py base --arch ...            "<reference> <image ID>" of the base it is built over
    python3 tools/scan_image.py scan-mode                  the A2M12 scan mode lidar.yaml names (the launcher's)
    python3 tools/scan_image.py set-scan-mode Standard     the hardware day's one-line switch (2026-12-07 plan 2):
                                                           rewrites lidar.yaml's scan_mode line, nothing else

A timing bound is tied to the image ID that ran (lidar.yaml timing.applies_to.image_id), never to this tag: the tag
names the inputs, not the base image's bytes. Standard library only (ws1 compute nodes, the Jetson's system python).
"""

from __future__ import annotations

import argparse
import hashlib
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PATCHES = REPO / "deploy" / "ros2" / "sllidar_patches"
DOCKERFILE = REPO / "deploy" / "ros2" / "Dockerfile.scan"
LIDAR_YAML = REPO / "config" / "real" / "lidar.yaml"
BASES = REPO / "deploy" / "ros2" / "scan_image_base.txt"
_BASE = re.compile(r"^(amd64|arm64) (\S+) (sha256:[0-9a-f]{64})$")
REPOSITORY = "forklift/ros2-scan"
ARCHES = ("amd64", "arm64")
_TAG = re.compile(r"^forklift/ros2-scan:jazzy-s[0-9a-f]{8}(-arm64)?$")
_MODE_LINE = re.compile(r"^scan_mode:[ \t]*([A-Za-z]+)[ \t]*(#.*)?$")
_MODE_ROW = re.compile(r"^  ([A-Za-z]+):\s*\{.*\}\s*(#.*)?$")


def inputs(root: Path = REPO) -> list[Path]:
    """The patch files in their application order (by name), then the Dockerfile."""
    patches = sorted((root / "deploy" / "ros2" / "sllidar_patches").glob("*.patch"))
    return [*patches, root / "deploy" / "ros2" / "Dockerfile.scan"]


def base(arch: str, root: Path = REPO) -> tuple[str, str]:
    """(reference, image ID) of the base the image of ``arch`` is built over."""
    if arch not in ARCHES:
        raise ValueError(f"arch must be one of {ARCHES}")
    found = {}
    for line in (root / "deploy" / "ros2" / "scan_image_base.txt").read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        m = _BASE.match(line.strip())
        if not m or m.group(1) in found:
            raise ValueError(f"scan_image_base.txt: bad or repeated line {line!r}")
        found[m.group(1)] = (m.group(2), m.group(3))
    if arch not in found:
        raise ValueError(f"scan_image_base.txt: no {arch} base")
    return found[arch]


def digest(arch: str, root: Path = REPO) -> str:
    h = hashlib.sha256()
    for p in inputs(root):
        h.update(p.name.encode("utf-8") + b"\0" + p.read_bytes() + b"\0")
    ref, ident = base(arch, root)
    h.update(f"base {arch} {ref} {ident}".encode("utf-8"))
    return h.hexdigest()


def tag(arch: str, root: Path = REPO) -> str:
    if arch not in ARCHES:
        raise ValueError(f"arch must be one of {ARCHES}")
    return f"{REPOSITORY}:jazzy-s{digest(arch, root)[:8]}" + ("-arm64" if arch == "arm64" else "")


def configured(arch: str, path: Path = LIDAR_YAML) -> str:
    """lidar.yaml's ``scan_image.<arch>`` -- read without a YAML library: a top-level ``scan_image:`` block of
    ``  <arch>: <tag>`` lines (tests check it reads what yaml.safe_load reads)."""
    if arch not in ARCHES:
        raise ValueError(f"arch must be one of {ARCHES}")
    found, inside = {}, False
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if re.match(r"^scan_image:\s*(#.*)?$", line):
            inside = True
            continue
        if inside:
            if line.strip() == "" or line.lstrip().startswith("#"):
                continue
            m = re.match(r"^  ([a-z0-9]+):\s*(\S+)\s*(#.*)?$", line)
            if not m:
                break
            found[m.group(1)] = m.group(2)
    value = found.get(arch)
    if value is None or not _TAG.match(value):
        raise ValueError(f"{path}: scan_image.{arch} missing or not a scan image tag")
    return value


def _scan_mode_lines(text: str) -> list[int]:
    return [i for i, line in enumerate(text.splitlines()) if _MODE_LINE.match(line)]


def scan_modes(path: Path = LIDAR_YAML) -> list[str]:
    """The mode names of lidar.yaml's top-level ``scan_modes:`` block (``  <Name>: {...}`` lines), in order."""
    names, inside = [], False
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if re.match(r"^scan_modes:\s*(#.*)?$", line):
            inside = True
            continue
        if inside:
            if line.strip() == "" or line.lstrip().startswith("#"):
                continue
            m = _MODE_ROW.match(line)
            if not m:
                break
            names.append(m.group(1))
    if not names:
        raise ValueError(f"{path}: no scan_modes block")
    return names


def scan_mode(path: Path = LIDAR_YAML) -> str:
    """lidar.yaml's top-level ``scan_mode`` (the sllidar_node scan_mode the launcher passes) -- read without a YAML
    library; it must be one line and a mode of ``scan_modes`` (tests check it reads what yaml.safe_load reads)."""
    text = Path(path).read_text(encoding="utf-8")
    lines = _scan_mode_lines(text)
    if len(lines) != 1:
        raise ValueError(f"{path}: {len(lines)} scan_mode lines, not one")
    value = _MODE_LINE.match(text.splitlines()[lines[0]]).group(1)
    if value not in scan_modes(path):
        raise ValueError(f"{path}: scan_mode {value} is not in scan_modes {scan_modes(path)}")
    return value


def timing_bound_written(path: Path = LIDAR_YAML) -> bool:
    """Whether lidar.yaml's ``timing:`` block holds a bound: a ``basis`` or an ``applies_to`` that is not null (an
    empty value is a mapping on the lines below)."""
    inside = False
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if re.match(r"^timing:\s*(#.*)?$", line):
            inside = True
            continue
        if inside:
            if line.strip() == "" or line.lstrip().startswith("#"):
                continue
            if not line.startswith("  "):
                break
            m = re.match(r"^  (basis|applies_to):[ \t]*([^#]*?)[ \t]*(#.*)?$", line)
            if m and m.group(2) not in ("null", "~"):
                return True
    return False


def set_scan_mode(mode: str, path: Path = LIDAR_YAML) -> bool:
    """Rewrite the one ``scan_mode:`` line to ``mode`` (a mode of ``scan_modes``), keeping its comment and every other
    byte; True when the file changed. Refused while a timing bound is written for another mode (Codex plan r1 P2-5):
    a bound is taken on one answer type, and the loader refuses it under another -- clear the timing block (bound,
    basis, decision, document, applies_to back to null) and bench the new mode first."""
    if mode not in scan_modes(path):
        raise ValueError(f"{mode} is not in scan_modes {scan_modes(path)}")
    current = scan_mode(path)  # one line, a known mode now
    if mode != current and timing_bound_written(path):
        raise ValueError(f"a timing bound is written for {current}: set timing first_beam_err_s, basis, decision_id, "
                         f"basis_doc and applies_to back to null, switch, then bench {mode} for its own bound")
    raw = Path(path).read_bytes().decode("utf-8")
    lines = raw.splitlines(keepends=True)
    i = _scan_mode_lines(raw)[0]
    m = _MODE_LINE.match(lines[i].rstrip("\r\n"))
    end = lines[i][len(lines[i].rstrip("\r\n")):]
    new = f"scan_mode: {mode}" + (f"  {m.group(2)}" if m.group(2) else "") + end
    if new == lines[i]:
        return False
    lines[i] = new
    Path(path).write_bytes("".join(lines).encode("utf-8"))
    return True


def tarball(arch: str, path: Path = LIDAR_YAML) -> str:
    """The configured tag as a file name: forklift/ros2-scan:jazzy-sXXXXXXXX-arm64 -> ros2-scan-jazzy-sXXXXXXXX-arm64."""
    return configured(arch, path).split("/", 1)[1].replace(":", "-") + ".tar.zst"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("what", choices=("tag", "configured", "check", "tarball", "base", "scan-mode", "set-scan-mode"))
    ap.add_argument("mode", nargs="?", help="set-scan-mode: the mode (a scan_modes name in lidar.yaml)")
    ap.add_argument("--arch", choices=ARCHES)
    a = ap.parse_args(argv)
    if a.what in ("scan-mode", "set-scan-mode"):
        if a.arch is not None or (a.what == "set-scan-mode") != (a.mode is not None):
            ap.error(f"{a.what} takes {'a mode' if a.what == 'set-scan-mode' else 'nothing'} and no --arch")
    elif a.arch is None or a.mode is not None:
        ap.error(f"{a.what} takes --arch and no mode")
    try:
        if a.what == "scan-mode":
            print(scan_mode())
        elif a.what == "set-scan-mode":
            changed = set_scan_mode(a.mode)
            print(f"lidar.yaml scan_mode: {scan_mode()}" + ("" if changed else " (unchanged)"))
        elif a.what == "tag":
            print(tag(a.arch))
        elif a.what == "configured":
            print(configured(a.arch))
        elif a.what == "tarball":
            print(tarball(a.arch))
        elif a.what == "base":
            print(*base(a.arch))
        else:
            want, have = tag(a.arch), configured(a.arch)
            if want != have:
                print(f"lidar.yaml scan_image.{a.arch} is {have}, the inputs give {want}: update lidar.yaml",
                      file=sys.stderr)
                return 1
            print(want)
    except (OSError, ValueError) as exc:
        print(f"scan_image: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
