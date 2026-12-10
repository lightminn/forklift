"""tools/hwday/jetson_lead_morning.sh (lead request 2026-12-08): the seven steps in order, a failing step marked FAIL
with the next one still run, the copy guard (steps 2 and 4 only from origin/main), the teleop console stopped before the
equal table and rf_bench, the PASS/FAIL table with each step's file, and the ssh password never on a command line.

The script runs with the real jetson_lib.sh in a scratch checkout; the three sub-scripts are stand-ins and ssh is a
stand-in sshpass on PATH that hands the remote command to a fake Jetson."""

import os
import shutil
import subprocess
import tarfile
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SECRET = "pw-marker-7c1e"

FAKE_SSHPASS = r"""#!/usr/bin/env bash
# sshpass -e ssh -o A -o B ... HOST CMD...: the password only in SSHPASS, then the remote command to the fake Jetson
printf '%s\n' "$*" >> "$FAKE_DIR/argv.log"
[ "$1" = -e ] && [ "$2" = ssh ] && [ -n "${SSHPASS:-}" ] || { echo "fake sshpass: bad call" >&2; exit 98; }
shift 2
while [ "$1" = -o ]; do shift 2; done
shift  # the host
exec bash "$FAKE_DIR/jetson.sh" "$*"
"""

FAKE_JETSON = r"""#!/usr/bin/env bash
cmd="$1"
rc() { v="FAKE_RC_$1"; exit "${!v:-0}"; }
case "$cmd" in
  *"df -h"*)
    echo "call df" >> "$FAKE_DIR/calls.log"
    echo "/dev/nvme0n1p1  233G  100G  120G  46% /"
    echo "home_free_kib ${FAKE_FREE_KIB:-20971520}" ;;
  *console_mode.sh\ teleop*)
    echo "call console_mode teleop" >> "$FAKE_DIR/calls.log"
    printf '%-26s enabled=%s active=%s\n' forklift-console enabled active
    printf '%-26s enabled=%s active=%s\n' forklift-teleop-console disabled inactive
    printf '%-26s enabled=%s active=%s\n' forklift-bench-console disabled inactive
    rc TELEOP ;;
  *"systemctl --user stop"*)
    echo "call stop" >> "$FAKE_DIR/calls.log" ;;
  *"systemctl --user is-active"*)
    echo "call is-active" >> "$FAKE_DIR/calls.log"
    echo "${FAKE_TELEOP_STATE:-inactive}"
    [ "${FAKE_TELEOP_STATE:-inactive}" = active ] ;;
  TREE_REV=*)
    body="$(cat)"
    case "$body" in *equal_table.py*) ;; *) echo "not the equal table" >&2; exit 97;; esac
    echo "call equal $cmd" >> "$FAKE_DIR/calls.log"
    echo "CAP /home/z/recog_runs/rehearsal_20261207_1940/cap"
    echo "OUT /home/z/equal_20261209_080000"
    read -r d1 d2 <<< "${FAKE_DIFF:-0 0}"
    echo "== blas1 off vs on"
    echo "{\"reads\": 640, \"different\": $d1, \"time_a_s\": 10.0, \"time_b_s\": 9.0}"
    echo "== default off vs on"
    echo "{\"reads\": 640, \"different\": $d2, \"time_a_s\": 10.0, \"time_b_s\": 9.0}"
    e=0; [ "$d1" = 0 ] && [ "$d2" = 0 ] || e=1
    echo "EQUAL_EXIT $e" ;;
  "tar -C /home/z/equal_20261209_080000 -cf - .")
    echo "call tar" >> "$FAKE_DIR/calls.log"
    cat "$FAKE_DIR/equal.tar" ;;
  *rf_bench*)
    echo "call rf_bench" >> "$FAKE_DIR/calls.log"
    echo "s1fix p99 12 ms"
    rc RF ;;
  UNIT=*)
    cat > /dev/null
    echo "call console_restart $cmd" >> "$FAKE_DIR/calls.log"
    [ -n "${FAKE_NTP_LINE:-}" ] && echo "$FAKE_NTP_LINE"
    case "${FAKE_RC_CONSOLE:-0}" in
      0) echo "CONSOLE_UP port 8765 pid 4242, backend on 8770 after 21 s" ;;
      3) echo "port 8765 is held with the unit stopped:"; echo "LISTEN 0 5 127.0.0.1:8765 users:((python,pid=99,fd=3))" ;;
    esac
    rc CONSOLE ;;
  *)
    echo "fake jetson: unexpected $cmd" >&2; exit 96 ;;
esac
"""

STUB = r"""#!/usr/bin/env bash
echo "call {name} $*" >> "$FAKE_DIR/calls.log"
{body}
v="FAKE_RC_{var}"; exit "${{!v:-0}}"
"""

MORNING_BODY = r"""echo 'morning ok'
if [ -n "${FAKE_MOVE:-}" ]; then  # the checkout moves while the run waits (another terminal)
  cd "$(dirname "$0")/../.." && git -c user.name=t -c user.email=t@t commit -q --allow-empty -m moved
fi
if [ -n "${FAKE_HOST_MOVE:-}" ]; then  # jetson_find.sh in another terminal
  echo 192.168.0.99 > "$(dirname "$0")/../../data/jetson_check/2026-12-09/host.txt"
fi"""

SYNC_BODY = r"""echo "repo -> ~/forklift"
if [ -n "${FAKE_MOVE_IN_SYNC:-}" ]; then  # an edit lands while jsync waits for the Jetson
  cd "$(dirname "$0")/../.." && git -c user.name=t -c user.email=t@t commit -q --allow-empty -m edit
fi
echo "lidar.yaml jetson abc"
"""

GPU_BODY = r"""echo "JETSON_HOST=${JETSON_HOST:-}" >> "$FAKE_DIR/gpu_host.log"
if [ "$1" = smoke ]; then
  echo "target: z@j (forklift-jetson)"
  echo '{"procs": 1, "exit": 0}'
  echo '{"procs": 3, "exit": 0}'
fi
v="FAKE_RC_GPU_$1"; [ "${!v:-0}" = 0 ] || exit "${!v}"
"""


def _git(cwd: Path, *args: str) -> str:
    return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True,
                          env={"PATH": "/usr/bin:/bin", "HOME": str(cwd), "GIT_CONFIG_NOSYSTEM": "1"}).stdout.strip()


@pytest.fixture
def rig(tmp_path):
    repo = tmp_path / "repo"
    hw = repo / "tools" / "hwday"
    hw.mkdir(parents=True)
    for f in ("jetson_lead_morning.sh", "jetson_lib.sh", "jetson_image.sh", "jsync_lib.sh"):
        shutil.copy(REPO / "tools" / "hwday" / f, hw / f)
    (hw / "jetson_morning.sh").write_text(STUB.format(name="morning", var="MORNING", body=MORNING_BODY))
    (hw / "jetson_sync.sh").write_text(STUB.format(name="sync", var="SYNC", body="echo synced"))
    (hw / "jetson_gpu.sh").write_text(STUB.format(name="gpu", var="GPU", body=GPU_BODY))
    (hw / "jetson_sync.sh").write_text(STUB.format(name="sync", var="SYNC", body=SYNC_BODY))
    _git(repo, "init", "-q", "-b", "main")
    _git(repo, "add", ".")
    _git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qm", "c")
    _git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    fake = tmp_path / "fake"
    (fake / "bin").mkdir(parents=True)
    (fake / "bin" / "sshpass").write_text(FAKE_SSHPASS)
    (fake / "bin" / "sshpass").chmod(0o755)
    (fake / "jetson.sh").write_text(FAKE_JETSON)
    src = tmp_path / "equal_src"
    src.mkdir()
    (src / "blas1_off.json").write_text("{}")
    with tarfile.open(fake / "equal.tar", "w") as t:
        t.add(src / "blas1_off.json", arcname="./blas1_off.json")
    return repo, fake


def run(rig, **env):
    repo, fake = rig
    r = subprocess.run(["bash", str(repo / "tools" / "hwday" / "jetson_lead_morning.sh")], cwd=repo,
                       stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=120,
                       env={"PATH": f"{fake / 'bin'}:/usr/bin:/bin", "HOME": str(repo), "HW_DAY": "2026-12-09",
                            "JETSON_SSH_PASS": SECRET, "JETSON_HOST": "z@jetson", "FAKE_DIR": str(fake),
                            "GIT_CONFIG_NOSYSTEM": "1", **env})
    calls = (fake / "calls.log").read_text().splitlines() if (fake / "calls.log").exists() else []
    run_dirs = sorted((repo / "data" / "jetson_check" / "2026-12-09").glob("lead_morning_*"))
    assert len(run_dirs) == 1, r.stdout + r.stderr
    table = {}
    for line in (run_dirs[0] / "summary.txt").read_text().splitlines():
        p = line.split()
        if p and p[0].isdigit():
            table[int(p[0])] = (p[1], p[2], line)
    return r, calls, run_dirs[0], table


def verdicts(table):
    return [table[n][1] for n in range(1, 8)]


def test_every_step_in_order_and_the_table(rig):
    repo, fake = rig
    r, calls, out, table = run(rig)
    assert r.returncode == 0, r.stdout + r.stderr
    assert verdicts(table) == ["PASS"] * 7
    assert [t[0] for t in (table[n] for n in range(1, 8))] == ["morning", "sync", "teleop", "gpu", "equal", "rf_bench",
                                                               "console"]
    kinds = [c.split()[1] for c in calls]
    assert kinds == ["morning", "df", "sync", "console_mode", "gpu", "gpu", "gpu", "stop", "is-active", "equal", "tar",
                     "is-active", "rf_bench", "console_restart"]
    assert [c.split()[2] for c in calls if c.split()[1] == "gpu"] == ["check", "install", "smoke"]
    head = _git(repo, "rev-parse", "--short", "HEAD")
    assert f"TREE_REV={head} " in next(c for c in calls if " equal " in c)
    # the smoke's two JSON lines saved apart, the equal table's JSONs copied back, each step's file in the table
    assert (out / "4_gpu_smoke.jsonl").read_text().splitlines() == ['{"procs": 1, "exit": 0}', '{"procs": 3, "exit": 0}']
    assert (out / "5_equal_table" / "blas1_off.json").exists()
    summary = (out / "summary.txt").read_text()
    for f in ("1_morning.txt", "2_sync.txt", "3_teleop_unit.txt", "4_gpu.txt", "5_equal_table", "6_rf_bench.txt",
              "7_console.txt"):
        assert str(out / f) in summary
    assert "CONSOLE_UP port 8765 pid 4242, backend on 8770 after 21 s" in table[7][2]
    assert (fake / "gpu_host.log").read_text().splitlines() == ["JETSON_HOST=z@jetson"] * 3


def test_a_failing_step_is_marked_and_the_next_steps_still_run(rig):
    r, calls, out, table = run(rig, FAKE_RC_MORNING="1", FAKE_RC_SYNC="1", FAKE_RC_GPU_install="1",
                               FAKE_DIFF="0 3", FAKE_RC_RF="4", FAKE_RC_CONSOLE="1")
    assert r.returncode == 1
    assert verdicts(table) == ["FAIL", "FAIL", "PASS", "FAIL", "FAIL", "FAIL", "FAIL"]
    assert "compares at different 0: 1 of 2" in table[5][2] and "EQUAL_EXIT 1" in table[5][2]
    assert "run3.sh exit 4" in table[6][2]
    kinds = [c.split()[1] for c in calls]
    assert kinds.count("gpu") == 3 and "rf_bench" in kinds and kinds[-1] == "console_restart"
    # the sync's own check failed after its copy went through: the Jetson's tree is this HEAD
    assert "TREE_REV=unsynced_" not in next(c for c in calls if " equal " in c)


def test_low_disk_fails_the_morning_step(rig):
    r, calls, out, table = run(rig, FAKE_FREE_KIB=str(3 * 1048576))
    assert table[1][1] == "FAIL" and "home free 3 GiB (floor 10 GiB)" in table[1][2]
    assert verdicts(table)[1:] == ["PASS"] * 6


def test_off_main_the_copy_steps_do_not_run(rig):
    repo, fake = rig
    (repo / "x.txt").write_text("x")
    _git(repo, "add", "x.txt")
    _git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qm", "feature")
    r, calls, out, table = run(rig)
    assert r.returncode == 1
    assert table[2][1] == "FAIL" and "not run" in table[2][2] and "sync_main.sh" in table[2][2]
    assert table[4][1] == "FAIL" and "not run" in table[4][2]
    kinds = [c.split()[1] for c in calls]
    assert "sync" not in kinds and "gpu" not in kinds
    assert "TREE_REV=unsynced_" in next(c for c in calls if " equal " in c)


def test_tracked_edits_also_stop_the_copy(rig):
    repo, fake = rig
    (repo / "tools" / "hwday" / "jetson_sync.sh").write_text("#!/usr/bin/env bash\necho edited\n")
    r, calls, out, table = run(rig)
    assert table[2][1] == "FAIL" and "tracked edits" in table[2][2]
    assert "sync" not in [c.split()[1] for c in calls]


def test_a_running_console_holds_back_the_equal_table_and_rf_bench(rig):
    r, calls, out, table = run(rig, FAKE_TELEOP_STATE="active")
    assert table[5][1] == "FAIL" and "the teleop console is active" in table[5][2]
    assert table[6][1] == "FAIL" and "the teleop console is active" in table[6][2]
    kinds = [c.split()[1] for c in calls]
    assert "equal" not in kinds and "rf_bench" not in kinds and kinds[-1] == "console_restart"


def test_lead_steps_runs_only_those(rig):
    r, calls, out, table = run(rig, LEAD_STEPS="5 7")
    assert r.returncode == 0, r.stdout + r.stderr
    assert verdicts(table) == ["SKIP", "SKIP", "SKIP", "SKIP", "PASS", "SKIP", "PASS"]
    assert [c.split()[1] for c in calls] == ["stop", "is-active", "equal", "tar", "console_restart"]


def test_the_password_stays_out_of_every_command_line(rig):
    repo, fake = rig
    run(rig)
    argv = (fake / "argv.log").read_text()
    assert argv and SECRET not in argv
    code = "\n".join(line for line in (REPO / "tools" / "hwday" / "jetson_lead_morning.sh").read_text().splitlines()
                     if not line.lstrip().startswith("#"))
    assert "sshpass" not in code and "jsudo" not in code and "SUDO_PASS" not in code and "_PASS" not in code


def test_without_the_password_in_the_environment_nothing_runs(rig):
    repo, fake = rig
    r = subprocess.run(["bash", str(repo / "tools" / "hwday" / "jetson_lead_morning.sh")], cwd=repo,
                       stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60,
                       env={"PATH": f"{fake / 'bin'}:/usr/bin:/bin", "HOME": str(repo), "HW_DAY": "2026-12-09",
                            "FAKE_DIR": str(fake)})
    assert r.returncode != 0 and "JETSON_SSH_PASS" in r.stderr
    assert not (fake / "calls.log").exists()
    assert os.path.isdir(repo / "data" / "jetson_check" / "2026-12-09")  # jetson_lib's folder only
    assert not list((repo / "data" / "jetson_check" / "2026-12-09").glob("lead_morning_*"))


def test_a_sync_that_never_copied_leaves_the_tree_unsynced(rig):
    repo, fake = rig
    (repo / "tools" / "hwday" / "jetson_sync.sh").write_text(STUB.format(name="sync", var="SYNC", body="echo copy"))
    _git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qam", "sync stub without copy")
    _git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    r, calls, out, table = run(rig, FAKE_RC_SYNC="1", FAKE_RC_GPU_check="1", FAKE_RC_GPU_install="1",
                               FAKE_RC_GPU_smoke="1")
    assert table[2][1] == "FAIL" and table[4][1] == "FAIL"
    assert "TREE_REV=unsynced_" in next(c for c in calls if " equal " in c)


def test_a_gpu_step_that_went_through_counts_as_the_copy(rig):
    repo, fake = rig
    (repo / "tools" / "hwday" / "jetson_sync.sh").write_text(STUB.format(name="sync", var="SYNC", body="echo copy"))
    _git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qam", "sync stub without copy")
    _git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    r, calls, out, table = run(rig, FAKE_RC_SYNC="1", FAKE_RC_GPU_install="1")
    assert "TREE_REV=unsynced_" not in next(c for c in calls if " equal " in c)


def test_the_cached_address_is_the_one_every_step_uses(rig):
    repo, fake = rig
    day = repo / "data" / "jetson_check" / "2026-12-09"
    day.mkdir(parents=True)
    (day / "host.txt").write_text("192.168.0.77\n")
    run(rig)
    assert (fake / "gpu_host.log").read_text().splitlines() == ["JETSON_HOST=zetin@192.168.0.77"] * 3


def test_a_checkout_that_moves_during_the_run_stops_the_later_copies(rig):
    r, calls, out, table = run(rig, FAKE_MOVE="1")
    assert table[2][1] == "FAIL" and "moved" in table[2][2]
    assert table[4][1] == "FAIL" and "moved" in table[4][2]
    kinds = [c.split()[1] for c in calls]
    assert "sync" not in kinds and "gpu" not in kinds


def test_a_port_held_with_the_unit_stopped_is_a_fail(rig):
    r, calls, out, table = run(rig, FAKE_RC_CONSOLE="3")
    assert r.returncode == 1
    assert table[7][1] == "FAIL" and "is held with the unit stopped" in table[7][2]


def test_a_summary_that_cannot_be_written_still_exits_1_on_a_fail(rig):
    repo, fake = rig
    # a tee that cannot write summary.txt (a full laptop disk): the table still reaches the screen
    (fake / "bin" / "tee").write_text('#!/usr/bin/env bash\ncase "$*" in *summary.txt) cat; exit 1;; esac\n'
                                      'exec /usr/bin/tee "$@"\n')
    (fake / "bin" / "tee").chmod(0o755)
    r = subprocess.run(["bash", str(repo / "tools" / "hwday" / "jetson_lead_morning.sh")], cwd=repo,
                       stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=120,
                       env={"PATH": f"{fake / 'bin'}:/usr/bin:/bin", "HOME": str(repo), "HW_DAY": "2026-12-09",
                            "JETSON_SSH_PASS": SECRET, "JETSON_HOST": "z@jetson", "FAKE_DIR": str(fake),
                            "GIT_CONFIG_NOSYSTEM": "1", "FAKE_RC_RF": "1"})
    assert "rf_bench  FAIL" in r.stdout and r.returncode == 1


def test_a_checkout_changed_during_the_copy_is_a_fail_and_no_later_copy(rig):
    r, calls, out, table = run(rig, FAKE_MOVE_IN_SYNC="1")
    assert table[2][1] == "FAIL" and "changed during the copy" in table[2][2]
    assert table[4][1] == "FAIL" and "gpu" not in [c.split()[1] for c in calls]
    # the console is not installed or started from a tree that changed during the copy
    assert table[3][1] == "FAIL" and table[7][1] == "FAIL"
    kinds = [c.split()[1] for c in calls]
    assert "console_mode" not in kinds and "console_restart" not in kinds


def test_a_host_txt_changed_during_the_run_stops_the_sync(rig):
    r, calls, out, table = run(rig, FAKE_HOST_MOVE="1")
    assert table[2][1] == "FAIL" and "host.txt changed" in table[2][2]
    assert "sync" not in [c.split()[1] for c in calls]


def test_a_console_started_by_hand_holds_back_the_measurements(rig):
    r, calls, out, table = run(rig, FAKE_TELEOP_STATE="manual")
    assert table[5][1] == "FAIL" and "the teleop console is manual" in table[5][2]
    assert table[6][1] == "FAIL"
    kinds = [c.split()[1] for c in calls]
    assert "equal" not in kinds and "rf_bench" not in kinds


def test_the_held_port_filter_keeps_only_listeners_that_collide(tmp_path):
    text = (REPO / "tools" / "hwday" / "jetson_lead_morning.sh").read_text()
    line = next(x for x in text.splitlines() if "awk '$4 ~" in x)
    awk = line.split("| awk ", 1)[1].strip()
    ss_out = "\n".join(f"LISTEN 0 5 {a}:8765 0.0.0.0:* users:((x,pid=9,fd=3))" for a in
                       ("127.0.0.1", "0.0.0.0", "*", "[::]", "[::1]", "192.168.0.77")) + "\n"
    r = subprocess.run(["bash", "-c", f"awk {awk[4:] if awk.startswith('awk ') else awk}"], input=ss_out,
                       capture_output=True, text=True)
    kept = [x.split()[3].rsplit(":", 1)[0] for x in r.stdout.splitlines()]
    assert kept == ["127.0.0.1", "0.0.0.0", "*", "[::]"], r.stderr


# --- step 7 waits for the Jetson clock (lead 2026-12-08): CLOCK_MONOTONIC is slewed up to ~1 % for minutes after
# systemd-timesyncd's first sync, which is what gave the 12-08 RATE_OUT; the console is (re)started SETTLE_S after it

REMOTE_BIN = {
    "timedatectl": r"""[ "$*" = "show -p NTPSynchronized --value" ] || { echo "timedatectl $*" >&2; exit 9; }
echo "${FAKE_NTP:-yes}"
""",
    "journalctl": r"""echo "journalctl $*" >> "$FAKE_DIR/remote.log"
[ "$*" = "-b -u systemd-timesyncd -o short-monotonic --no-pager" ] || exit 9
[ -n "${FAKE_FIRST:-}" ] || exit 0
echo "[    3.100000] forklift-jetson systemd-timesyncd[457]: Network configuration changed, trying to establish connection."
echo "[ ${FAKE_FIRST}.527596] forklift-jetson systemd-timesyncd[457]: Initial clock synchronization to Tue 2026-12-08 22:00:32.527596 KST."
""",
    "systemctl": r"""echo "systemctl $*" >> "$FAKE_DIR/remote.log"
case "$*" in *"show -p MainPID"*) echo 4242;; esac""",
    "ss": r"""grep -q "systemctl --user start" "$FAKE_DIR/remote.log" 2>/dev/null || exit 0
case "$*" in
  *":8770"*) [ -n "${FAKE_V6:-}" ] && echo "LISTEN 0 5 [::1]:8770 [::]:* users:((other,pid=999,fd=3))"
             echo "LISTEN 0 5 ${FAKE_CADDR:-127.0.0.1}:8770 0.0.0.0:* users:((python,pid=4343,fd=7))" ;;
  *) echo "LISTEN 0 5 127.0.0.1:8765 0.0.0.0:* users:((python,pid=4242,fd=3))" ;;
esac
""",
    # the backend's parent: the hub (4242), unless a test names another process
    "ps": r"""[ "$*" = "-o ppid= -p 4343" ] || { echo "ps $*" >&2; exit 9; }
echo " ${FAKE_CPPID:-4242}"
""",
    "sleep": 'echo "sleep $*" >> "$FAKE_DIR/remote.log"',
}


def _remote_console(tmp_path, *, uptime_s, settle=None, **env):
    text = (REPO / "tools" / "hwday" / "jetson_lead_morning.sh").read_text()
    body = text.split('UNIT=$UNIT', 1)[1].split("<<'REMOTE'\n", 1)[1].split("\nREMOTE\n", 1)[0]
    bin_ = tmp_path / "rbin"
    bin_.mkdir()
    for name, code in REMOTE_BIN.items():
        (bin_ / name).write_text("#!/usr/bin/env bash\n" + code + "\n")
        (bin_ / name).chmod(0o755)
    (tmp_path / "uptime").write_text(f"{uptime_s}.42 99999.00\n")
    e = {"PATH": f"{bin_}:/usr/bin:/bin", "HOME": str(tmp_path), "FAKE_DIR": str(tmp_path), "UNIT": "u",
         "WAIT_S": "3", "PROC_UPTIME": str(tmp_path / "uptime"), **env}
    if settle is not None:
        e["SETTLE_S"] = str(settle)
    r = subprocess.run(["bash", "-c", body], capture_output=True, text=True, timeout=30, env=e)
    log = (tmp_path / "remote.log").read_text().splitlines() if (tmp_path / "remote.log").exists() else []
    return r, log


def test_a_console_start_within_five_minutes_of_the_first_sync_waits_then_restarts(tmp_path):
    r, log = _remote_console(tmp_path, uptime_s=250, FAKE_FIRST="100")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "NTP_WAIT 150 s (first sync 150 s ago)" in r.stdout and "CONSOLE_UP" in r.stdout
    # the wait comes before the console is stopped and started again
    assert log.index("sleep 150") < log.index("systemctl --user stop u") < log.index("systemctl --user start u")


def test_a_backend_port_held_by_another_process_is_not_the_console_up(tmp_path):
    """Codex PR-1b r1 P2-4: the hub's own port up is not enough; the backend port's listener must be the hub's child."""
    r, _log = _remote_console(tmp_path, uptime_s=1000, FAKE_FIRST="100", FAKE_CPPID="777")
    assert r.returncode == 1 and "CONSOLE_UP" not in r.stdout


def test_a_backend_port_listener_elsewhere_beside_the_childs_does_not_fail_it(tmp_path):
    """Codex PR-1b r2 P2-5: only the 127.0.0.1 listener (the backend's bind) is checked."""
    r, _log = _remote_console(tmp_path, uptime_s=1000, FAKE_FIRST="100", FAKE_V6="1")
    assert r.returncode == 0 and "CONSOLE_UP" in r.stdout, r.stdout + r.stderr


def test_a_backend_bound_to_every_address_is_up(tmp_path):
    """Codex PR-1b r3 P2-4: TELEOP_EXTRA --host 0.0.0.0 still serves the hub on 127.0.0.1."""
    r, _log = _remote_console(tmp_path, uptime_s=1000, FAKE_FIRST="100", FAKE_CADDR="0.0.0.0")
    assert r.returncode == 0 and "CONSOLE_UP" in r.stdout, r.stdout + r.stderr


def test_a_settled_clock_starts_at_once(tmp_path):
    r, log = _remote_console(tmp_path, uptime_s=1000, FAKE_FIRST="100")
    assert r.returncode == 0 and "NTP_SETTLED first sync 900 s ago" in r.stdout
    assert not any(x.startswith("sleep") and x != "sleep 1" for x in log)


def test_the_settle_time_is_settable(tmp_path):
    r, log = _remote_console(tmp_path, uptime_s=250, FAKE_FIRST="100", settle=200)
    assert "NTP_WAIT 50 s" in r.stdout and "sleep 50" in log


def test_an_unsynchronized_clock_is_named_and_not_waited_for(tmp_path):
    r, log = _remote_console(tmp_path, uptime_s=60, FAKE_NTP="no", FAKE_FIRST="100")
    assert r.returncode == 0 and "NTP_UNSYNCED" in r.stdout
    assert not any(x.startswith("sleep") and x != "sleep 1" for x in log)


def test_a_sync_time_missing_from_the_journal_is_read_again_then_waited_for_in_full(tmp_path):
    # timesyncd marks the kernel synchronized before it logs the first sync (Codex PR review P2)
    r, log = _remote_console(tmp_path, uptime_s=60)
    assert r.returncode == 0 and "NTP_SYNC_UNREAD waiting the whole 300 s" in r.stdout
    assert sum(x.startswith("journalctl") for x in log) == 6 and log.count("sleep 2") == 5
    assert log.index("sleep 300") < log.index("systemctl --user stop u")


@pytest.mark.parametrize("line, words", [
    ("NTP_WAIT 150 s (first sync 150 s ago)", "waited for the Jetson clock: 150 s (first sync 150 s ago)"),
    ("NTP_UNSYNCED", "NTP not synchronized"),
    ("NTP_SYNC_UNREAD waiting the whole 300 s", "first NTP sync time unread: waited the whole settle time"),
])
def test_the_console_row_names_the_clock(rig, line, words):
    r, calls, out, table = run(rig, LEAD_STEPS="7", FAKE_NTP_LINE=line)
    assert table[7][1] == "PASS" and words in table[7][2]


def test_the_settle_time_reaches_the_jetson(rig):
    r, calls, out, table = run(rig, LEAD_STEPS="7", LEAD_NTP_SETTLE_S="420")
    assert "SETTLE_S=420 " in next(c for c in calls if "console_restart" in c)
