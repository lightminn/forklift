"""tools/hwday/mock_timing.sh with mock_timing_pack.sh (docs/plans/2026-12-17-jetson-loop-timing.md): a packed day unpacks
into the copy and runs there; the repository itself is never written; a day that hangs is ended and still summed."""

import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
TOOLS = REPO / "tools" / "hwday"
TICKS = [{"t": "tick", "ns": 10**9 + k * 20_000_000, "interval_s": 0.02 if k else None, "branch": "auto", "phase": "approach",
          "permit": "DRIVING", "elapsed_s": 0.001} for k in range(4)]
RECORD = "\n".join(json.dumps(r) for r in TICKS) + "\n"


def tree(tmp_path, ops, modules=True):
    repo = tmp_path / "repo"
    for d in ("config/real/site", "tools/hwday", "tests/integration/mock_day", "deploy/slurm"):
        (repo / d).mkdir(parents=True)
    (repo / "config/real/vehicle.yaml").write_text("a: 1\n")
    (repo / "config/real/site/blank.yaml").write_text("b: 1\n")
    shutil.copy(TOOLS / "tick_intervals.py", repo / "tools/hwday/")
    (repo / "tests/integration/mock_day/copy_day.sh").write_text('mkdir -p "$2"\n')
    (repo / "deploy/slurm/mock_ops.sbatch").write_text(ops)
    day = tmp_path / "day"
    (day / "j/home/maps").mkdir(parents=True)
    shutil.copytree(repo, tmp_path / "day_repo")
    (tmp_path / "day_repo/config/real/vehicle.yaml").write_text("a: mock\n")
    (tmp_path / "day_repo/config/real/site/blank.yaml").write_text("b: mock\n")
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    for c in ("docker", "cmake", "cc", "ss"):
        (bin_ / c).write_text("#!/bin/sh\nexit 0\n")
        (bin_ / c).chmod(0o755)
    py = bin_ / "py"
    py.write_text(f'#!/bin/sh\nexec {sys.executable} "$@"\n')
    py.chmod(0o755)
    env = {**os.environ, "PATH": f"{bin_}:{os.environ['PATH']}", "VENV_PY": str(py), "PACK_PYLIB": "0"}
    with open(tmp_path / "day.tar", "wb") as f:
        subprocess.run(["bash", str(TOOLS / "mock_timing_pack.sh"), str(day / "j"), str(tmp_path / "day_repo"), "bundled"],
                       stdout=f, check=True, env=env)
    (tmp_path / "out").mkdir()
    return repo, env


def timed(tmp_path, repo, env, **more):
    return subprocess.run(["bash", str(TOOLS / "mock_timing.sh"), str(repo), str(tmp_path / "day.tar"), str(tmp_path / "out")],
                          capture_output=True, text=True, env={**env, **more}, timeout=90, stdin=subprocess.DEVNULL)


RAN = f"""cat config/real/vehicle.yaml config/real/site/blank.yaml > "$1/config"
mkdir -p "$1/home/hwday/operating/run_1"
cat > "$1/home/hwday/operating/run_1/run.jsonl" <<'R'
{RECORD}R
"""


def test_a_packed_day_runs_on_the_copys_own_settings(tmp_path):
    repo, env = tree(tmp_path, RAN + 'printf "operate\\t0\\t5\\n" > "$1/steps.tsv"\n')
    p = timed(tmp_path, repo, env)
    assert p.returncode == 0, p.stdout + p.stderr
    assert (tmp_path / "out/mock/day/config").read_text() == "a: mock\nb: mock\n"
    assert (repo / "config/real/vehicle.yaml").read_text() == "a: 1\n"
    assert json.loads((tmp_path / "out/loop_ticks.json").read_text())["ticks"]["n"] == 4


def test_the_maps_limits_are_the_trees_own_not_the_packed_days(tmp_path):
    """The day is packed once and measured on later code: its copy of the layer's limits was the old ones (2026-12-18)."""
    repo, env = tree(tmp_path, RAN + 'cat config/real/obstacle_layer.yaml > "$1/layer"; printf "operate\\t0\\t5\\n" > "$1/steps.tsv"\n')
    (repo / "config/real/obstacle_layer.yaml").write_text("overdue: now\n")
    (tmp_path / "day_repo/config/real/obstacle_layer.yaml").write_text("overdue: packed\n")
    with open(tmp_path / "day.tar", "wb") as f:
        subprocess.run(["bash", str(TOOLS / "mock_timing_pack.sh"), str(tmp_path / "day/j"), str(tmp_path / "day_repo"),
                        "bundled"], stdout=f, check=True, env=env)
    p = timed(tmp_path, repo, env)
    assert p.returncode == 0, p.stdout + p.stderr
    assert (tmp_path / "out/mock/day/layer").read_text() == "overdue: now\n"


def test_a_link_in_the_settings_is_refused_before_anything_is_written(tmp_path):
    repo, env = tree(tmp_path, RAN)
    outside = tmp_path / "real.yaml"
    outside.write_text("real\n")
    (repo / "config/real/vehicle.yaml").unlink()
    (repo / "config/real/vehicle.yaml").symlink_to(outside)
    p = timed(tmp_path, repo, env)
    assert p.returncode == 2 and outside.read_text() == "real\n", p.stdout + p.stderr


def test_a_day_that_does_not_end_is_ended_and_summed(tmp_path):
    ops = RAN + f"""export HOME="$1/home"
trap 'wait' TERM
{sys.executable} -c 'import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(300)' &
echo $! > "$1/child"
wait
"""
    repo, env = tree(tmp_path, ops)
    t0 = time.monotonic()
    p = timed(tmp_path, repo, env, MOCK_TIMING_LIMIT_S="3", MOCK_TIMING_GRACE_S="2")
    assert time.monotonic() - t0 < 40 and p.returncode == 3, p.stdout + p.stderr  # not completed, its ticks a result
    assert (tmp_path / "out/loop_ticks.json").exists()
    child = int((tmp_path / "out/mock/day/child").read_text())
    state = Path(f"/proc/{child}/stat")
    assert not state.exists() or state.read_text().rsplit(")", 1)[1].split()[0] == "Z"


def test_the_packed_modules_stand_in_where_the_python_has_no_pytest(tmp_path):
    """The Jetson's .venv is installed without the test extra (jetson_setup.sh)."""
    repo, env = tree(tmp_path, RAN + '"$VENV_PY" -c "import pytest; print(pytest.HERE)" > "$1/which" && printf "operate\\t0\\t5\\n" > "$1/steps.tsv"\n')
    bare = tmp_path / "bin/py"
    bare.write_text(f'''#!/bin/sh
exec {sys.executable} -c 'import sys, runpy
class No:
    def find_spec(self, name, path=None, target=None):
        if name == "pytest" and not any("pylib" in p for p in sys.path): raise ModuleNotFoundError(name)
sys.meta_path.insert(0, No()); a = sys.argv[1:]
if a[0] == "-c": sys.argv = ["-c", *a[2:]]; exec(a[1], {{"__name__": "__main__"}})
elif a[0] == "-": sys.argv = a; exec(sys.stdin.read(), {{"__name__": "__main__"}})
else: sys.argv = a; runpy.run_path(a[0], run_name="__main__")' "$@"
''')
    t = tmp_path / "t"
    t.mkdir()
    subprocess.run(["tar", "-xf", str(tmp_path / "day.tar"), "-C", str(t)], check=True)
    assert timed(tmp_path, repo, env).returncode == 2  # nothing packed: said so, nothing run
    shutil.rmtree(tmp_path / "out")
    (tmp_path / "out").mkdir()
    (t / "pylib").mkdir()
    (t / "pylib/pytest.py").write_text("HERE = 'packed'\n")
    subprocess.run(["tar", "-czf", str(tmp_path / "day.tar"), "-C", str(t), *[p.name for p in t.iterdir()]], check=True)
    p = timed(tmp_path, repo, env)
    assert p.returncode == 0, p.stdout + p.stderr
    assert (tmp_path / "out/mock/day/which").read_text() == "packed\n"


OWN = (REPO / "deploy/slurm/mock_ops.sbatch").read_text()


@pytest.mark.parametrize("lines,ok", [
    ("H:20002 C:20003", True), ("H:20002", True), ("X:20002 C:20003", False), ("H:20002 X:20003", False), ("C:20003", False),
    ("-:20002 C:20003", False), ("", False)])
def test_the_mock_day_speaks_to_its_own_hub_only(tmp_path, lines, ok):
    """Another hub on the ports would be asked to operate (Codex 2026-12-18): asked before every request of the day. H: this
    hub, C: its child, X: another program, -: an owner that is not told."""
    block = OWN[OWN.index("at_ports() {"):OWN.index("\n", OWN.index("at_ports() {"))] + "\n" \
        + OWN[OWN.index("hub_ours() {"):OWN.index("\n}\n", OWN.index("hub_ours() {")) + 3]
    out = "\n".join(f"LISTEN 0 1 127.0.0.1:{x.split(':')[1]} 0.0.0.0:*" + ("" if x[0] == "-" else f' users:((\"p\",pid=$' + x[0] + ",fd=3))")
                    for x in lines.split())
    script = f"""sleep 30 & X=$!
bash -c 'sleep 30 & echo $! > {tmp_path}/c; wait' & HUB=$!; H=$HUB
while [ ! -s {tmp_path}/c ]; do sleep 0.05; done; C=$(cat {tmp_path}/c); PORT=20002
ss() {{ [ -z "{'x' if out else ''}" ] || printf '%s\\n' "{out.replace(chr(34), chr(92) + chr(34)).replace(chr(92) * 2, chr(92))}" | grep -E "$(echo "$2" | grep -oE '[0-9]{{5}}' | paste -sd'|')"; }}
{block}
hub_ours; echo "OURS $?"; kill $X $C $HUB"""
    p = subprocess.run(["bash", "-c", script], capture_output=True, text=True, timeout=30)
    assert f"OURS {0 if ok else 1}" in p.stdout, p.stdout + p.stderr


def test_an_ss_that_fails_is_no_owner(tmp_path):
    """One reading for the whole judgement: a second one that failed passed as nobody else's (Codex 2026-12-18)."""
    block = OWN[OWN.index("at_ports() {"):OWN.index("\n}\n", OWN.index("hub_ours() {")) + 3]
    script = f"""PORT=20002; HUB=$$; n={tmp_path}/n
ss() {{ echo >> $n; [ "$(wc -l < $n)" -gt 1 ] && return 1; echo 'LISTEN 0 1 127.0.0.1:20002 0.0.0.0:* users:(("p",pid=1,fd=3))'; }}
{block}
hub_ours; echo "OURS $?\""""
    assert "OURS 1" in subprocess.run(["bash", "-c", script], capture_output=True, text=True, timeout=30).stdout


def test_every_request_of_the_day_asks_whose_hub_it_is_and_taken_ports_start_nothing():
    assert OWN.index("the ports are taken") < OWN.index("world.py")
    asks = [x for x in OWN.splitlines() if "person.py\"" in x or "person_two.py\"" in x]
    assert len(asks) == 4 and all(" asked " in x for x in asks), asks


def test_the_days_play_entry_is_written_anew_before_the_world_reads_it(tmp_path):
    """A packed day's entry was of the form before the last change and the world refused the file (ws1 29945)."""
    lines = OWN.splitlines()
    entry = next(k for k, x in enumerate(lines) if 'truck_config.py" play' in x)
    assert entry < next(k for k, x in enumerate(lines) if 'world.py" "$W"' in x)
    repo = tmp_path / "repo"
    for d in ("src", "tools", "config", "sim/models/dls08_measured", "tests"):
        shutil.copytree(REPO / d, repo / d, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    f = repo / "config/real/vehicle.yaml"
    d = yaml.safe_load(f.read_text())
    d["steering_control"]["play_compensation"] = {
        "mode": "fixed", "half_up_rad": 0.045, "half_down_rad": 0.045, "full_play_upper_rad": 0.117, "mechanism_end_rad": 0.529,
        "conditions": ["unloaded_forward"], "provenance": {"source": "seen", "measured": True, "until": "remeasured"},
        "evidence": {"record": "mock day", "e_up_rad": 0.045, "e_down_rad": 0.045, "cross_check": None, "lead_agreement": "mock"}}
    f.write_text(yaml.safe_dump(d, sort_keys=False))
    load = "import sys; from forklift_core.plant.real_vehicle import load_real_vehicle as l; l(sys.argv[1])"
    env = {**os.environ, "PYTHONPATH": str(repo / "src"), "MOCK_PLAY_ENTRY": "unmeasured:0.045"}
    assert subprocess.run([sys.executable, "-c", load, str(f)], env=env, capture_output=True).returncode != 0
    p = subprocess.run([sys.executable, str(repo / "tests/integration/mock_day/truck_config.py"), "play"], env=env, cwd=repo,
                       capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    p = subprocess.run([sys.executable, "-c", load, str(f)], env=env, capture_output=True, text=True)
    assert p.returncode == 0, p.stderr


def test_looking_for_what_is_left_says_nothing_of_others_processes():
    """Hundreds of "Permission denied" hid why the day stopped (ws1 29945)."""
    text = (REPO / "tools/hwday/mock_timing.sh").read_text()
    fn = text[text.index("left() {"):text.index("\n}\n", text.index("left() {")) + 3]
    p = subprocess.run(["bash", "-c", f"m=/nowhere\n{fn}\nleft"], capture_output=True, text=True, timeout=60)
    assert p.stdout == "" and p.stderr == "", p.stderr[:300]
