"""PR-c2 C-hw (transport plan PR-c; replaces the hardware day's row 11c floor audit): the full transport became the
operating default, so an operating launch line in a script or runbook names its mode -- ``--stop-at-lift`` for S10,
``--full-transport`` for the transport. A line without either would silently change from S10 to the full transport.

Dated plans, designs and validation records are history and are not scanned."""

import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SCANNED = ("deploy/", "tools/", "docs/runbooks/", "docs/hwday/", "scripts/")
SUFFIXES = (".sh", ".sbatch", ".bash", ".md", ".txt", ".py")
LAUNCH = re.compile(r"real_autonomy(\.py)?\b.*--run\b.*--client[ =]real|real_autonomy(\.py)?\b.*--client[ =]real.*--run\b")


def launch_lines(text: str) -> list:
    """The operating run's launch lines (``--run --client real``, not ``--precheck``), a backslash continuation joined
    and a trailing ``# comment`` cut (a flag inside a comment is not given -- Codex PR-c2 impl round 1 P2-10)."""
    joined = re.sub(r"\\\n\s*", " ", text)
    lines = [re.sub(r"(^|\s)#.*$", "", line) for line in joined.splitlines()]
    return [line for line in lines if LAUNCH.search(line) and "--precheck" not in line]


def scanned_files() -> list:
    """The tracked files under SCANNED; without git (the ws1 test copy holds the tracked files only), every file."""
    try:
        out = subprocess.run(["git", "ls-files", *SCANNED], cwd=ROOT, capture_output=True, text=True, check=True)
        return out.stdout.split()
    except (OSError, subprocess.CalledProcessError):
        return sorted(str(p.relative_to(ROOT)) for d in SCANNED if (ROOT / d).is_dir()
                      for p in (ROOT / d).rglob("*") if p.is_file())


def test_the_launch_line_pattern_finds_an_operating_run_and_its_mode():
    s10 = "python tools/real_autonomy.py --run --client real \\\n  --device /dev/ttyACM0 --stop-at-lift\n"
    bare = "python3 tools/real_autonomy.py --run --client real --device D --out-dir O\n"
    pre = "tools/real_autonomy.py --run --client real --precheck --device D\n"
    assert len(launch_lines(s10)) == 1 and "--stop-at-lift" in launch_lines(s10)[0]
    assert launch_lines(bare) == [bare.strip()]
    assert launch_lines(pre) == []
    commented = "python tools/real_autonomy.py --run --client real --device D  # --stop-at-lift\n"
    (line,) = launch_lines(commented)
    assert "--stop-at-lift" not in line  # the flag in the comment is not given


def test_every_operating_launch_line_names_its_mode():
    bare = []
    for name in scanned_files():
        if not name.endswith(SUFFIXES) or name == "tools/real_autonomy.py":
            continue
        try:
            text = (ROOT / name).read_text(encoding="utf-8")
        except (OSError, UnicodeDecodeError):
            continue
        bare += [f"{name}: {line.strip()}" for line in launch_lines(text)
                 if "--stop-at-lift" not in line and "--full-transport" not in line]
    assert bare == [], "operating launch lines without --stop-at-lift or --full-transport:\n" + "\n".join(bare)
