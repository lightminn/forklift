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
# the line readers below follow one written form and refuse every other (Codex implementation r1 P2-1): a comment
# needs whitespace before its '#' (YAML reads `Sensitivity#tail` as one value), a block is a top-level `key:` line
# with nothing after it but a comment, its rows indented two spaces, and a scan_modes row is one flow mapping line
_MODE_LINE = re.compile(r"^scan_mode:[ \t]*([A-Za-z]+)(?:[ \t]+(#.*))?[ \t]*$")
_MODE_ROW = re.compile(r"^  ([A-Za-z]+):[ \t]*\{[^{}#]*\}(?:[ \t]+#.*)?[ \t]*$")
_VALUE = re.compile(r"^[ \t]*(.*?)(?:[ \t]+#.*)?[ \t]*$")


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


_TOP_KEY = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*):(?:[ \t]|$)")


def _plain_top_keys(lines: list[str], path) -> None:
    """Every top-level line is a plain ``key:`` (no quoted, complex or anchored key, no document marker) and no key
    repeats -- the forms YAML reads that the line readers would not see (``"timing":``, a second ``"scan_mode":``;
    Codex implementation r2 P2-1)."""
    seen = set()
    for line in lines:
        if line.strip() == "" or line[:1].isspace() or line.startswith("#"):
            continue
        m = _TOP_KEY.match(line)
        if not m:
            raise ValueError(f"{path}: top-level line {line!r} is not a plain `key:` -- the form these readers follow")
        if m.group(1) in seen:
            raise ValueError(f"{path}: top-level key {m.group(1)} repeats")
        seen.add(m.group(1))


def _block(lines: list[str], key: str, path) -> list[str] | None:
    """The non-comment rows of the top-level ``key:`` block (None when there is no such key), refusing a second
    ``key`` line or a value on the key's own line (a flow mapping such as ``timing: {...}``)."""
    heads = [i for i, line in enumerate(lines) if re.match(rf"^{key}[ \t]*:", line)]
    if not heads:
        return None
    if len(heads) != 1 or not re.match(rf"^{key}:(?:[ \t]+#.*)?[ \t]*$", lines[heads[0]]):
        raise ValueError(f"{path}: {key} is not one `{key}:` line with its rows below -- the form these readers follow")
    rows = []
    for line in lines[heads[0] + 1:]:
        if line.strip() == "" or line.lstrip().startswith("#"):
            continue
        if not line[:1].isspace():
            break
        rows.append(line)
    return rows


def _scan_mode_lines(text: str, path=LIDAR_YAML) -> list[int]:
    lines = text.splitlines()
    found = [i for i, line in enumerate(lines) if re.match(r"^scan_mode[ \t]*:", line)]
    for i in found:
        if not _MODE_LINE.match(lines[i]):
            raise ValueError(f"{path}: scan_mode line {lines[i]!r} is not `scan_mode: <Name>` (a comment after "
                             f"whitespace)")
    return found


def scan_modes(path: Path = LIDAR_YAML, text: str | None = None) -> list[str]:
    """The mode names of lidar.yaml's top-level ``scan_modes:`` block (one ``  <Name>: {...}`` line each), in order;
    a row in another form (block style, other indentation) is refused rather than skipped. ``text``: the file's
    content already read (one read for every reader)."""
    lines = (Path(path).read_text(encoding="utf-8") if text is None else text).splitlines()
    _plain_top_keys(lines, path)
    rows = _block(lines, "scan_modes", path)
    names = []
    for line in rows or ():
        m = _MODE_ROW.match(line)
        if not m:
            raise ValueError(f"{path}: scan_modes row {line!r} is not `  <Name>: {{ans_type: .., sample_period_us: ..}}`")
        names.append(m.group(1))
    if not names:
        raise ValueError(f"{path}: no scan_modes block")
    if len(set(names)) != len(names):
        raise ValueError(f"{path}: scan_modes repeats a mode: {names}")
    return names


def _yaml_disagrees(path, mode: str, names: list[str], bound: bool | None, text: str | None = None) -> str | None:
    """Where PyYAML is importable, what it reads differently from the line readers (None when it agrees or is
    absent: the launcher's python3 may have no yaml, and the line readers stand alone there)."""
    try:
        import yaml
    except ImportError:
        return None
    try:
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8") if text is None else text) or {}
    except yaml.YAMLError as e:
        return f"YAML does not load: {e}".splitlines()[0]
    if d.get("scan_mode") != mode:
        return f"scan_mode {d.get('scan_mode')!r} (YAML) vs {mode!r}"
    if not isinstance(d.get("scan_modes"), dict) or list(d["scan_modes"]) != names:
        return f"scan_modes {d.get('scan_modes')!r} (YAML) vs {names}"
    if bound is not None:
        t = d.get("timing") or {}
        if not isinstance(t, dict) or (t.get("basis") is not None or t.get("applies_to") is not None) != bound:
            return f"timing basis/applies_to (YAML) vs bound written {bound}"
    return None


def scan_mode(path: Path = LIDAR_YAML, text: str | None = None) -> str:
    """lidar.yaml's top-level ``scan_mode`` (the sllidar_node scan_mode the launcher passes) -- read without a YAML
    library; it must be one line and a mode of ``scan_modes`` (tests check it reads what yaml.safe_load reads)."""
    if text is None:
        text = Path(path).read_text(encoding="utf-8")
    _plain_top_keys(text.splitlines(), path)
    lines = _scan_mode_lines(text, path)
    if len(lines) != 1:
        raise ValueError(f"{path}: {len(lines)} scan_mode lines, not one")
    value = _MODE_LINE.match(text.splitlines()[lines[0]]).group(1)
    names = scan_modes(path, text)
    if value not in names:
        raise ValueError(f"{path}: scan_mode {value} is not in scan_modes {names}")
    why = _yaml_disagrees(path, value, names, None, text)
    if why:
        raise ValueError(f"{path}: the line reader and YAML disagree: {why}")
    return value


def scan_mode_with_sha(path: Path = LIDAR_YAML) -> tuple[str, str]:
    """``scan_mode`` and the sha256 of the very bytes it was read from (one read): the launcher records both, so the
    mode a run started in is bound to a file version (Codex implementation r3 P2-1)."""
    data = Path(path).read_bytes()
    return scan_mode(path, data.decode("utf-8")), hashlib.sha256(data).hexdigest()


def timing_bound_written(path: Path = LIDAR_YAML) -> bool:
    """Whether lidar.yaml's ``timing:`` block holds a bound: a ``basis`` or an ``applies_to`` that is not null. Its
    keys sit two spaces in; deeper lines belong to the key above them, which must then have no value on its own line
    (an empty value with deeper lines below is a mapping, with none it is null). Any other form -- a flow mapping,
    keys at another indentation -- is refused: when a bound's absence cannot be read, the answer is not False."""
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    _plain_top_keys(lines, path)
    rows = _block(lines, "timing", path)
    if not rows:
        return False
    found, key, empty, deeper = False, None, False, False

    def close():
        return key in ("basis", "applies_to") and empty and deeper

    for line in rows:
        indent = len(line) - len(line.lstrip(" \t"))
        if "\t" in line[:indent]:
            raise ValueError(f"{path}: timing row {line!r} is indented with a tab")
        if indent == 2:
            found = found or close()
            m = re.match(r"^  ([A-Za-z_][A-Za-z0-9_]*):(.*)$", line)
            if not m:
                raise ValueError(f"{path}: timing row {line!r} is not `  <key>: <value>`")
            key, value = m.group(1), _VALUE.match(m.group(2)).group(1)
            if value.startswith("#"):
                value = ""
            empty, deeper = value == "", False
            if key in ("basis", "applies_to") and value not in ("", "null", "~", "Null", "NULL"):
                found = True
        elif indent > 2 and key is not None and empty:
            deeper = True
        else:
            raise ValueError(f"{path}: timing row {line!r} is not under a key at two spaces with an empty value")
    return found or close()


def set_scan_mode(mode: str, path: Path = LIDAR_YAML) -> bool:
    """Rewrite the one ``scan_mode:`` line to ``mode`` (a mode of ``scan_modes``), keeping its comment and every other
    byte; True when the file changed. Refused while a timing bound is written for another mode (Codex plan r1 P2-5):
    a bound is taken on one answer type, and the loader refuses it under another -- clear the timing block (bound,
    basis, decision, document, applies_to back to null) and bench the new mode first."""
    try:
        import yaml  # noqa: F401 -- a write is checked against YAML's reading too, never by the line readers alone
    except ImportError:
        raise ValueError("PyYAML is needed to switch the mode (the hardware day runs this on the laptop)") from None
    if mode not in scan_modes(path):
        raise ValueError(f"{mode} is not in scan_modes {scan_modes(path)}")
    current = scan_mode(path)  # one line, a known mode now
    bound = timing_bound_written(path)
    why = _yaml_disagrees(path, current, scan_modes(path), bound)
    if why:
        raise ValueError(f"{path}: the line readers and YAML disagree, nothing written: {why}")
    if mode != current and bound:
        raise ValueError(f"a timing bound is written for {current}: set timing first_beam_err_s, basis, decision_id, "
                         f"basis_doc and applies_to back to null, switch, then bench {mode} for its own bound")
    raw = Path(path).read_bytes().decode("utf-8")
    lines = raw.splitlines(keepends=True)
    i = _scan_mode_lines(raw, path)[0]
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
    ap.add_argument("--sha", action="store_true", help="scan-mode: also the sha256 of the bytes read (one line)")
    a = ap.parse_args(argv)
    if a.sha and a.what != "scan-mode":
        ap.error("--sha goes with scan-mode only")
    if a.what in ("scan-mode", "set-scan-mode"):
        if a.arch is not None or (a.what == "set-scan-mode") != (a.mode is not None):
            ap.error(f"{a.what} takes {'a mode' if a.what == 'set-scan-mode' else 'nothing'} and no --arch")
    elif a.arch is None or a.mode is not None:
        ap.error(f"{a.what} takes --arch and no mode")
    try:
        if a.what == "scan-mode":
            print(" ".join(scan_mode_with_sha(LIDAR_YAML)) if a.sha else scan_mode(LIDAR_YAML))
        elif a.what == "set-scan-mode":
            changed = set_scan_mode(a.mode, LIDAR_YAML)
            print(f"lidar.yaml scan_mode: {scan_mode(LIDAR_YAML)}" + ("" if changed else " (unchanged)"))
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
