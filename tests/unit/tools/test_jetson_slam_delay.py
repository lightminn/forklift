"""tools/hwday/jetson_slam_delay.sh with the Jetson's ssh played by a local shell."""

import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]


def stub(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(0o755)


@pytest.fixture
def rig(tmp_path):
    hw = tmp_path / "repo/tools/hwday"
    hw.mkdir(parents=True)
    for name in ("jetson_slam_delay.sh", "slam_delay_bench.py", "jetson_lib.sh", "jetson_image.sh", "jsync_lib.sh"):
        shutil.copy(REPO / "tools/hwday" / name, hw / name)
    home = tmp_path / "home"
    # the last argument is the command on the Jetson
    stub(tmp_path / "bin/sshpass", f'#!/bin/bash\nexport HOME={home}\nexec bash -c "${{!#}}"\n')
    stub(tmp_path / "bin/systemctl", '#!/bin/bash\necho "${CONSOLE:-inactive}"\n')
    stub(home / "forklift/.venv/bin/python",
         '#!/bin/bash\necho "ARGS $*"; echo "TREE $FORKLIFT_TREE"\n[ -n "$NO_RESULT" ] && exit 3\n'
         'while [ "$1" != --out ]; do shift; done; mkdir -p "$2"; echo "{}" > "$2/slam_delay.json"; exit ${RC:-0}\n')

    def run(*args, trace=(), **env):
        done = subprocess.run(["bash", *trace, str(hw / "jetson_slam_delay.sh"), *args], capture_output=True, text=True, timeout=30,
                              env={**os.environ, "PATH": f"{tmp_path}/bin:{os.environ['PATH']}", "HW_DAY": "d",
                                   "JETSON_SSH_PASS": "x", **env})
        return done.returncode, done.stdout + done.stderr

    run.home, run.out = home, tmp_path / "repo/data/jetson_check/d"
    return run


def test_the_run_measures_the_jetsons_own_tree_and_brings_the_result_back(rig):
    rc, text = rig("alone")
    assert rc == 0, text
    assert f"{rig.home}/map_bundles/hand1_s1 --out" in text and "--seconds 150" in text and "--load" not in text
    assert f"TREE {rig.home}/forklift" in text and "WARN" not in text
    assert len(list(rig.out.glob("slam_delay_alone_*/out/slam_delay.json"))) == 1


def test_the_loaded_run_and_another_survey(rig):
    rc, text = rig("load", "hall_s2", "60")
    assert rc == 0 and "map_bundles/hall_s2 --out" in text and "--seconds 60 --load" in text, text


def test_a_console_left_on_is_said_not_refused(rig):
    rc, text = rig("alone", CONSOLE="active")
    assert rc == 0 and "WARN the console is on" in text, text


@pytest.mark.parametrize("env", [{"NO_RESULT": "1"}, {"RC": "1"}])
def test_a_run_that_failed_is_not_done(rig, env):
    rc, text = rig("alone", **env)
    assert rc == 1 and "FAIL" in text and "DONE" not in text, text


@pytest.mark.parametrize("args", [(), ("both",), ("alone", "a;b"), ("alone", "a", "x")])
def test_a_wrong_argument_runs_nothing(rig, args):
    rc, text = rig(*args)
    assert rc == 2 and "ARGS" not in text, text


def test_a_cut_made_on_the_laptop_is_sent_and_played(rig, tmp_path):
    import gzip

    cut = tmp_path / "cut.jsonl.gz"
    cut.write_bytes(gzip.compress(b'{"t": "header"}\n'))
    rc, text = rig("alone", CUT=str(cut))
    sent = list(rig.home.glob("slam_delay/*/record.jsonl"))
    assert rc == 0 and len(sent) == 1 and sent[0].read_text() == '{"t": "header"}\n', text
    assert f"--record {sent[0]}" in text
    rc, text = rig("alone", CUT=str(tmp_path / "none"))
    assert rc == 2 and "ARGS" not in text


def test_a_traced_shell_leaves_no_password_in_the_log(rig):
    rc, text = rig("alone", trace=("-x",), JETSON_SSH_PASS="s3cret")
    assert rc == 0 and "s3cret" not in text, text
    logs = "".join(p.read_text() for p in rig.out.glob("slam_delay_alone_*/log.txt"))
    assert logs and "s3cret" not in logs
