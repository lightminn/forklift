"""The mock day's model MCU is the measured truck unless MOCK_ARGS says otherwise: the loose steering link of
config/real/steer_link.yaml and the drive wheels' dry friction (tests/integration/mock_day/truck_model_args.py)."""
import re
import subprocess
import sys
from pathlib import Path

import pytest

from forklift_core.plant import steer_link

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "tests/integration/mock_day/truck_model_args.py"


def printed(*args):
    return subprocess.run([sys.executable, str(SCRIPT), *args], capture_output=True, text=True)


def test_the_default_model_has_the_measured_link_and_the_wheels_friction():
    words = printed().stdout.split()
    assert all(w.startswith("--model-arg=") for w in words)
    args = [w.removeprefix("--model-arg=") for w in words]
    assert args[args.index("--steer-link") + 1] == steer_link.load(use="loose").model_arg()
    assert args[args.index("--wheel-friction") + 1] == "0.06:0.09:0.03:0.15"
    assert args[args.index("--wheel-together") + 1] == "1"
    assert args[args.index("--catch-up-ms") + 1] == "200"


@pytest.mark.parametrize("name", ["mock_day.sbatch", "mock_ops.sbatch"])
@pytest.mark.parametrize(("given", "want"), [(None, "TRUCK"), ("", ""), ("--model-arg=--x", "--model-arg=--x")])
def test_the_launchers_take_it_only_when_mock_args_is_not_given(name, given, want):
    line = next(x for x in (REPO / "deploy/slurm" / name).read_text().splitlines() if re.match(r"MOCK_ARGS=", x))
    env = {"PATH": "/usr/bin:/bin", **({} if given is None else {"MOCK_ARGS": given})}
    out = subprocess.run(["bash", "-uc", f'HERE=h; run() {{ echo TRUCK; }}; {line}; echo "$MOCK_ARGS"'], env=env,
                         capture_output=True, text=True)
    assert (out.returncode, out.stdout.strip()) == (0, want)


@pytest.mark.parametrize("job", ("mock_day.sbatch", "mock_ops.sbatch"))
def test_the_operating_run_keeps_its_table_only_on_a_model_with_the_link(job):
    """The job's own lines from the model's arguments to ``LINK``, run by bash (Codex 2026-12-23 P2)."""
    lines = (REPO / "deploy/slurm" / job).read_text().splitlines()
    first = next(i for i, line in enumerate(lines) if line.startswith("MOCK_ARGS="))
    last = next(i for i, line in enumerate(lines) if "LINK=" in line)
    part = "\n".join(["run() { " + f"PYTHONPATH={REPO / 'src'} {sys.executable}" + ' "$@"; }',
                      f"HERE={REPO / 'tests/integration/mock_day'}", *lines[first:last + 1], 'echo "[$LINK]"'])

    def link(**env):
        return subprocess.run(["bash", "-c", part], env={"PATH": "/usr/bin:/bin", **env}, capture_output=True, text=True,
                              check=True).stdout.strip()

    assert link() == "[]"
    assert link(MOCK_ARGS="") == link(MOCK_ARGS="--model-arg=--steer-play --model-arg=0.04:0.03") == "[--steer-link none]"
