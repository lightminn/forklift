"""docs/plans/2026-12-21-recognition-start-over-refusal.md stage 5: the run argument that turns C's relook on
(``--c-relook``), off by default -- the options of a run without it are as they were."""

import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]


def test_the_core_option_is_there_only_when_asked():
    from forklift_core.live.real_run import core_options

    settings = yaml.safe_load((REPO / "config/real/autonomy.yaml").read_text())
    assert "real_c_relook" not in core_options(settings, 0.2)
    assert core_options(settings, 0.2, c_relook=True)["real_c_relook"] is True


def test_the_run_argument_is_off_by_default_and_reaches_the_run_paths():
    from forklift_core.live.real_run import RunPaths

    sys.path.insert(0, str(REPO / "tools"))
    import real_autonomy as tool

    assert RunPaths.__dataclass_fields__["c_relook"].default == "off"
    base = ["--run", "--client", "real", "--device", "/dev/null"]
    assert tool.build_parser().parse_args(base).c_relook == "off"
    assert tool.build_parser().parse_args(base + ["--c-relook", "on"]).c_relook == "on"
