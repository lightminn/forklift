"""tools/hwday/jetson_compute_cost.sh (docs/plans/2026-12-11-jetson-compute-cost.md): refusals before any Jetson
contact, and the replay's 0.8 SETS line giving PR-2's mapping parameters."""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "tools/hwday/jetson_compute_cost.sh"


def tool(tmp_path, *args, env_extra=None):
    hw = tmp_path / "tools/hwday"
    shutil.copytree(ROOT / "tools/hwday", hw)  # the library sources its neighbours
    stub = tmp_path / "bin"
    stub.mkdir()
    (stub / "sshpass").write_text("#!/bin/sh\necho 'no Jetson in this test' >&2\nexit 255\n")
    (stub / "sshpass").chmod(0o755)
    # a placeholder for the library's required variable: nothing here reaches a Jetson
    env = {"PATH": f"{stub}:/usr/bin:/bin", "HOME": str(tmp_path), "HW_DAY": "2026-12-31",
           "JETSON_SSH_PASS": "unused-in-test", **(env_extra or {})}
    return subprocess.run(["bash", str(hw / "jetson_compute_cost.sh"), *args], env=env, capture_output=True,
                          text=True, timeout=60, stdin=subprocess.DEVNULL)


def test_syntax():
    assert subprocess.run(["bash", "-n", str(SCRIPT)]).returncode == 0


def test_usage_is_refused(tmp_path):
    p = tool(tmp_path)
    assert p.returncode == 2 and "usage" in p.stdout


def test_cpus_must_be_two_numbers(tmp_path):
    p = tool(tmp_path, "run", env_extra={"COST_CPUS": "4-5"})
    assert p.returncode == 2 and "COST_CPUS" in p.stdout


def test_cpus_must_differ(tmp_path):
    # taskset folds 4,4 into one CPU: SLAM and the driver would share it (Codex impl review 1 P2)
    p = tool(tmp_path, "run", env_extra={"COST_CPUS": "4,4"})
    assert p.returncode == 2 and "different" in p.stdout


def ready_tree(tmp_path, answers: str):
    """A clean origin/main tree with prepared inputs and an ssh stub: ``answers`` is shell matched on the remote
    command (``$cmd``) -- hostname answers forklift-jetson, the rest as the case says."""
    import subprocess as sp

    hw = tmp_path / "tools/hwday"
    shutil.copytree(ROOT / "tools/hwday", hw)
    shutil.copytree(ROOT / "deploy/ros2", tmp_path / "deploy/ros2")
    g = {"cwd": tmp_path, "check": True, "capture_output": True}
    sp.run(["git", "init", "-q"], **g)
    sp.run(["git", "add", "-A"], **g)
    sp.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qm", "t"], **g)
    sp.run(["git", "update-ref", "refs/remotes/origin/main", "HEAD"], **g)
    (tmp_path / ".gitignore").write_text("data/\nbin/\n")
    sp.run(["git", "add", ".gitignore"], **g)
    sp.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qm", "i"], **g)
    sp.run(["git", "update-ref", "refs/remotes/origin/main", "HEAD"], **g)
    inp = tmp_path / "data/jetson_check/2026-12-31/cost_inputs/clean_line2_s39"
    inp.mkdir(parents=True)
    for f in ("slam_records.json", "slam_log.npz", "day.tar"):
        (inp / f).write_text(f)
    sp.run("sha256sum slam_records.json slam_log.npz day.tar > SHA256SUMS", shell=True, **{**g, "cwd": inp})
    stub = tmp_path / "bin"
    stub.mkdir()
    (stub / "sshpass").write_text("#!/bin/bash\nfor cmd; do :; done\ncase \"$cmd\" in\n  hostname) echo forklift-jetson ;;\n"
                                  + answers + "\n  *) exit 255 ;;\nesac\n")
    (stub / "sshpass").chmod(0o755)
    env = {"PATH": f"{stub}:/usr/bin:/bin", "HOME": str(tmp_path), "HW_DAY": "2026-12-31",
           "JETSON_SSH_PASS": "unused-in-test"}
    return subprocess.run(["bash", str(hw / "jetson_compute_cost.sh"), "run"], env=env, capture_output=True, text=True,
                          timeout=60, stdin=subprocess.DEVNULL, cwd=tmp_path)


def test_an_unreadable_hub_state_stops_the_run(tmp_path):
    # Codex impl review 1 P1: an empty state let the stop go ahead and skipped the restore
    p = ready_tree(tmp_path, "")
    assert p.returncode == 2 and "could not be read" in p.stdout, p.stdout + p.stderr
    assert "jsync" not in p.stdout and "started on the Jetson" not in p.stdout


def test_a_hub_out_of_its_start_mode_stops_the_run(tmp_path):
    p = ready_tree(tmp_path, '  *pgrep*) echo active ;;\n  *hub/status*) echo "bench teleop False" ;;')
    assert p.returncode == 2 and "a restart would change it" in p.stdout, p.stdout + p.stderr


def test_run_without_prep_stops_before_the_jetson(tmp_path):
    p = tool(tmp_path, "run")
    assert p.returncode == 2 and "run prep first" in p.stdout


def test_the_08_sets_line_gives_the_mapping_params(tmp_path):
    # slam_cost_replay.sbatch's own sed on the online YAML equals PR-2's mapping YAML key by key
    y = tmp_path / "slam.yaml"
    shutil.copy(ROOT / "ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml", y)
    k, v = "correlation_search_space_dimension", "0.8"
    subprocess.run(["sed", "-i", f"s/^    {k}: .*/    {k}: {v}/", str(y)], check=True)
    mapping = ROOT / "ros2/src/forklift_bringup/config/slam_toolbox_isaac_online_mapping.yaml"
    assert yaml.safe_load(y.read_text()) == yaml.safe_load(mapping.read_text())


def test_the_sources_it_hashes_exist():
    text = SCRIPT.read_text()
    block = text[text.index("SOURCES=(") + len("SOURCES=("):text.index(")", text.index("SOURCES=("))]
    for f in block.split():
        assert (ROOT / f).is_file(), f


def job_env(tmp_path, hub="active", start_to="active", mode="teleop"):
    text = SCRIPT.read_text()
    start = text.index("<<'JOB'")
    body = text[text.index("\n", start) + 1:text.index("\nJOB\n", start)]
    venv = tmp_path / "forklift/.venv/bin"
    venv.mkdir(parents=True)
    # the hub's status answers from the stub's state: mode, not switching, backend listening when active
    (venv / "python").write_text(
        f"#!/bin/bash\ncase \"$*\" in\n  *hub/status*) [ \"$(cat {tmp_path}/hub)\" = active ] && echo \"$(cat {tmp_path}/mode)"
        " False True\" && exit 0; exit 1 ;;\nesac\nexit 1\n")
    (venv / "python").chmod(0o755)
    (tmp_path / "mode").write_text(mode)
    (tmp_path / "ccost/S").mkdir(parents=True)
    job = tmp_path / "job.sh"
    job.write_text(body)
    stub = tmp_path / "bin"
    stub.mkdir()
    calls = tmp_path / "calls"
    state = tmp_path / "hub"
    state.write_text(hub)
    (stub / "systemctl").write_text(
        f"#!/bin/bash\necho \"$*\" >> {calls}\ncase \"$*\" in\n"
        f"  *is-active*) cat {state} ;;\n  *stop*) echo inactive > {state} ;;\n  *start*) echo {start_to} > {state} ;;\n"
        "esac\nexit 0\n")
    (stub / "systemctl").chmod(0o755)
    env = {"PATH": f"{stub}:/usr/bin:/bin", "HOME": str(tmp_path), "STAMP": "S", "HUB_WAS": hub, "IMG": "x",
           "CPUS": "0,1", "HUB_MODE": "teleop"}
    return job, env, calls, state


def test_the_job_starts_the_hub_again_when_its_steps_fail(tmp_path):
    job, env, calls, state = job_env(tmp_path)
    p = subprocess.run(["bash", str(job)], env=env, capture_output=True, text=True, timeout=120,
                       stdin=subprocess.DEVNULL)
    st = (tmp_path / "ccost/S/status").read_text()
    assert "STEP_FAIL bench" in st and st.rstrip().endswith("JOB_EXIT 1"), st + p.stderr
    assert state.read_text().strip() == "active" and "--user stop forklift-console" in calls.read_text()


def test_the_job_starts_the_hub_again_when_killed(tmp_path):
    import signal
    import time

    job, env, calls, state = job_env(tmp_path)
    (tmp_path / "bin/nvpmodel").write_text("#!/bin/bash\nsleep 30\n")  # the first step blocks
    (tmp_path / "bin/nvpmodel").chmod(0o755)
    proc = subprocess.Popen(["bash", str(job)], env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, start_new_session=True)
    for _ in range(100):
        if state.read_text().strip() == "inactive":
            break
        time.sleep(0.05)
    os.killpg(proc.pid, signal.SIGTERM)  # systemd stops a unit's whole group
    proc.wait(timeout=30)
    st = (tmp_path / "ccost/S/status").read_text()
    assert "JOB_EXIT" in st and state.read_text().strip() == "active", st


def test_the_job_leaves_a_hub_it_did_not_stop(tmp_path):
    job, env, calls, state = job_env(tmp_path, hub="active")
    state.write_text("inactive")  # stopped by someone between the laptop's check and the job
    subprocess.run(["bash", str(job)], env=env, capture_output=True, timeout=60, stdin=subprocess.DEVNULL)
    st = (tmp_path / "ccost/S/status").read_text()
    assert "hub changed" in st and "start" not in calls.read_text().replace("started", "")


def test_a_hub_that_does_not_come_back_fails_the_job(tmp_path):
    # Codex impl review 2 P1: a failed start was recorded beside JOB_EXIT 0
    job, env, calls, state = job_env(tmp_path, start_to="failed")
    (tmp_path / "bin/seq").write_text("#!/bin/bash\necho 1\n")  # one look, not 90 s
    (tmp_path / "bin/seq").chmod(0o755)
    subprocess.run(["bash", str(job)], env=env, capture_output=True, timeout=120, stdin=subprocess.DEVNULL)
    st = (tmp_path / "ccost/S/status").read_text()
    assert "hub_after failed" in st and "JOB_EXIT 0" not in st, st


def test_a_mode_switched_before_the_stop_leaves_the_hub(tmp_path):
    job, env, calls, state = job_env(tmp_path, mode="bench")  # the laptop saw teleop
    subprocess.run(["bash", str(job)], env=env, capture_output=True, timeout=60, stdin=subprocess.DEVNULL)
    st = (tmp_path / "ccost/S/status").read_text()
    assert "hub mode changed" in st and "stop" not in calls.read_text() and state.read_text().strip() == "active"


def test_the_affinity_ranges_are_expanded():
    # Codex impl review 2 P2: the kernel writes 4-5, which the plain look-up refused
    text = SCRIPT.read_text()
    block = text[text.index('expanded=","'):text.index("done\n", text.index("for c in ${CPUS//,/ }; do case")) + 5]
    for aff, cpus, ok in (("4-5", "4,5", True), ("0,2-3", "0,3", True), ("4", "4,5", False), ("1-3", "4,5", False)):
        script = f"aff='{aff}'; CPUS='{cpus}'; fail=0\n{block}\necho FAIL=$fail"
        out = subprocess.run(["bash", "-c", script], capture_output=True, text=True).stdout
        assert ("FAIL=0" in out) == ok, (aff, cpus, out)


def test_a_failed_jsync_stops_the_run(tmp_path):
    # Codex impl review 3 P2: jsync | tee hid jsync's exit status
    p = ready_tree(tmp_path, '  *pgrep*) echo inactive ;;')
    assert p.returncode == 2 and "jsync failed" in p.stdout, p.stdout + p.stderr
    assert "PREFLIGHT" not in p.stdout


def test_the_loop_timing_is_the_last_step_and_an_unfinished_mission_is_a_result(tmp_path):
    # docs/plans/2026-12-17-jetson-loop-timing.md: nothing it does takes another step's result or the hub away
    for code, line, end in ((3, "mock_ops: the mission did not complete", None), (2, "STEP_FAIL mock_ops", None)):
        d = tmp_path / str(code)
        d.mkdir()
        job, env, calls, state = job_env(d)
        tool_ = d / "forklift/tools/hwday/mock_timing.sh"
        tool_.parent.mkdir(parents=True)
        tool_.write_text(f'echo "$@" > {d}/args\nexit {code}\n')
        subprocess.run(["bash", str(job)], env=env, capture_output=True, timeout=120, stdin=subprocess.DEVNULL)
        st = (d / "ccost/S/status").read_text()
        steps = [x for x in st.splitlines() if x.startswith("step ")]
        assert steps[-1] == "step mock_ops" and line in st and state.read_text().strip() == "active", st
        assert (d / "args").read_text().split() == [str(d / "forklift"), str(d / "ccost/in/day.tar"), str(d / "ccost/S")]
    assert "--exclude=./mock " in SCRIPT.read_text()  # the copied tree and the run's record stay on the Jetson


def test_mock_runs_only_the_operating_half(tmp_path):
    # 2026-12-22: a look at the operating run's start took the five to six minutes of the measurements before it
    job, env, calls, state = job_env(tmp_path)
    tool_ = tmp_path / "forklift/tools/hwday/mock_timing.sh"
    tool_.parent.mkdir(parents=True)
    tool_.write_text("echo ran\nexit 0\n")
    subprocess.run(["bash", str(job)], env={**env, "STEPS": "mock"}, capture_output=True, timeout=120,
                   stdin=subprocess.DEVNULL)
    st = (tmp_path / "ccost/S/status").read_text()
    assert [x for x in st.splitlines() if x.startswith("step")] == ["steps mock", "step mock_ops"], st
    assert "JOB_EXIT 0" in st and state.read_text().strip() == "active"


def test_close_runs_only_the_close_starts_plan(tmp_path):
    job, env, calls, state = job_env(tmp_path)
    subprocess.run(["bash", str(job)], env={**env, "STEPS": "close"}, capture_output=True, timeout=120,
                   stdin=subprocess.DEVNULL)
    st = (tmp_path / "ccost/S/status").read_text()
    assert [x for x in st.splitlines() if x.startswith("step")] == ["steps close", "step plan_close"], st
    assert "JOB_EXIT" in st and state.read_text().strip() == "active"


@pytest.mark.parametrize("measured, ok", [('{"rows": [{"s": 1}]}', True), ('{"rows": []}', False),
                                          ('{"rows": [{}]}', False), ('{"rows": [{"s": null}]}', False),
                                          ('{"rows": [{"s": NaN}]}', False), ("", False)])
def test_a_close_run_without_its_times_is_no_success(tmp_path, measured, ok):
    # Codex 2026-12-22 P2: its only result was missing with a warning alone
    text = SCRIPT.read_text()
    body = text[text.index("collect() {"):text.index("\n}\n", text.index("collect() {")) + 3]
    body = body.replace("/home/light/anaconda3/bin/python", sys.executable)  # the laptop's; the tests' own elsewhere
    run, far = tmp_path / "run", tmp_path / "ccost/S"
    run.mkdir(), far.mkdir(parents=True)
    (far / "status").write_text("steps close\nstep plan_close\nJOB_EXIT 0\n")
    if measured:
        (far / "plan_time.json").write_text(measured)
    script = f'jssh() {{ HOME={tmp_path} bash -c "$1"; }}\nRUN={run}; log={run}/log.txt\n{body}\ncollect S && echo GOOD'
    out = subprocess.run(["bash", "-c", script], capture_output=True, text=True, timeout=60,
                         env={**os.environ, "PYTHONOPTIMIZE": "1"}).stdout  # an assert is no check there
    assert ("GOOD" in out) == ok, out


@pytest.mark.parametrize("mode", ["mock", "close"])
def test_a_short_run_is_refused_as_run_is(tmp_path, mode):
    p = tool(tmp_path, mode)
    assert p.returncode == 2 and "run prep first" in p.stdout


def test_the_slam_start_is_read_from_the_bridges_events(tmp_path):
    ev = tmp_path / "run_1/slam/bridge/events.json"
    ev.parent.mkdir(parents=True)
    ev.write_text(json.dumps({"events": [
        {"event": "node_up", "k": 1, "t_s": 0.41},
        {"event": "lifecycle", "k": 1, "transition": "configure", "ok": True, "text": "configured", "t_s": 1.2},
        {"event": "stop", "k": 1}], "failures": [{"id": 1, "k": 1, "why": "x"}]}))
    out = subprocess.run([sys.executable, str(ROOT / "tools/hwday/slam_start.py"), str(tmp_path)], capture_output=True,
                         text=True)
    assert out.returncode == 0, out.stderr
    assert "node_up 0.41 s" in out.stdout and "configure 1.2 s" in out.stdout and "failed: x" in out.stdout
    (tmp_path / "e").mkdir()
    out = subprocess.run([sys.executable, str(ROOT / "tools/hwday/slam_start.py"), str(tmp_path / "e")],
                         capture_output=True, text=True)
    assert out.returncode == 0 and "no SLAM bridge record" in out.stdout
