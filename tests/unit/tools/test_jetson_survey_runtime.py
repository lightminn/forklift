"""The real survey build on the truck's Jetson (docs/plans/2026-12-07-jetson-survey-runtime.md): the runner's image
from the launcher's table, the containers' CPU quota beside the console, one dumper key and compile line for the
runner, the read-back and the prebuild, the arm64 tarball with both tags, and the prep scripts' readiness (scan tag
present and the base at the table's ID, before and after a load)."""
from __future__ import annotations

import hashlib
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

from tools import real_survey_build as rsb
from forklift_core.live import real_slam_launch

REPO = Path(__file__).resolve().parents[3]
RUNNER = REPO / "deploy/survey/real_survey_build.sh"
HELPER = REPO / "tools/slam_graph_dump_build.sh"
LOADER = REPO / "tools/hwday/jetson_image.sh"


# -- 2.1 the image -----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("machine", ["x86_64", "aarch64"])
def test_the_image_subcommand_prints_the_launchers_default(machine, capsys):
    assert rsb.main(["image", "--machine", machine]) == 0
    assert capsys.readouterr().out.strip() == real_slam_launch.default_image(REPO, machine)


def test_the_amd64_default_is_still_ws1_s_image(capsys):
    """ws1's builds keep the image they ran on before (the table's amd64 row)."""
    assert rsb.main(["image", "--machine", "x86_64"]) == 0
    assert capsys.readouterr().out.strip() == "forklift/ros2-dev:jazzy"


def test_the_runner_takes_the_image_from_the_subcommand_when_unset():
    src = RUNNER.read_text()
    assert 'IMAGE=${IMAGE:-$("${TOOL[@]}" image)}' in src
    assert src.index('TOOL=("$VENV_PY"') < src.index('IMAGE=${IMAGE:-')
    assert "IMAGE=${IMAGE:-forklift/ros2-dev:jazzy}" not in src


# -- 2.4 the CPU -------------------------------------------------------------------------------------------------

def _cpu_block() -> str:
    src = RUNNER.read_text()
    a = src.index('case "${ARCH:-$(uname -m)}"')
    b = src.index("\n", src.index("LIMIT=()", a))
    return src[a:b]


@pytest.mark.parametrize("env,expect", [
    ({"ARCH": "aarch64"}, "--cpus 2"),
    ({"ARCH": "aarch64", "CPU_LIMIT": "3"}, "--cpus 3"),
    ({"ARCH": "aarch64", "CPU_LIMIT": ""}, ""),  # an explicit empty value: no quota
    ({"ARCH": "x86_64"}, ""),  # ws1: the Slurm cpuset alone, as before
    ({"ARCH": "x86_64", "CPU_LIMIT": "4"}, "--cpus 4"),
    ({"ARCH": "aarch64", "NICE": "5"}, "--cpus 2"),  # another knob set does not drop the quota
])
def test_the_containers_cpu_quota(env, expect):
    clean = {k: v for k, v in os.environ.items() if k not in ("ARCH", "CPU_LIMIT", "NICE")}
    # under set -u, as the runner runs it (an empty array expands to nothing through the + guard)
    got = subprocess.run(["bash", "-c", "set -u\nCPUS=0-3\n" + _cpu_block()
                          + '\nprintf "%s " --cpuset-cpus "$CPUS" ${LIMIT[@]+"${LIMIT[@]}"}'], env={**clean, **env},
                         capture_output=True, text=True, check=True).stdout.strip()
    assert got == f"--cpuset-cpus 0-3 {expect}".strip()


def test_every_container_keeps_the_cpuset_and_takes_the_quota():
    src = RUNNER.read_text()
    runs = [ln for ln in src.splitlines() if "docker run" in ln]
    assert len(runs) == 3
    for ln in runs:
        assert '--cpuset-cpus "$CPUS" ${LIMIT[@]+"${LIMIT[@]}"}' in ln, ln
    assert "nice" not in "".join(runs)  # the L4 container's command stays the one the report checks


def test_the_l4_container_still_runs_the_checked_command_and_mounts():
    src = RUNNER.read_text()
    block = src[src.index('docker run -d --name "$L4N"'):src.index('bash -c "$L4SCRIPT"')]
    dests = [m.split(":")[1] for m in re.findall(r'-v "([^"]+)"', block)]
    assert sorted(dests) == sorted(rsb.L4_MOUNTS)
    assert '--entrypoint ""' in block and '"$IMAGE_ID" bash -c "$L4SCRIPT"' in src


# -- 2.3 the dumper ----------------------------------------------------------------------------------------------

def test_the_shared_key_is_the_old_formula(tmp_path):
    cpp = tmp_path / "x.cpp"
    cpp.write_bytes(b"int main() { return 2; }\n")
    image_id = "sha256:" + "ab" * 32
    got = subprocess.run(["bash", str(HELPER), "key", str(cpp), image_id], capture_output=True, text=True,
                         check=True).stdout.strip()
    assert got == hashlib.sha256(cpp.read_bytes() + image_id.encode()).hexdigest()[:16]
    assert subprocess.run(["bash", str(HELPER), "key", str(tmp_path / "none.cpp"), image_id],
                          capture_output=True).returncode != 0
    assert subprocess.run(["bash", str(HELPER), "key", str(cpp), ""], capture_output=True).returncode != 0


def test_the_runner_and_the_read_back_use_the_shared_helper():
    src = RUNNER.read_text()
    assert 'KEY=$(bash "$ROOT/tools/slam_graph_dump_build.sh" key "$ROOT/tools/slam_graph_dump.cpp" "$IMAGE_ID")' \
        ' || stop 3' in src
    assert "sha256sum | cut -c1-16" not in src
    rb = (REPO / "tools/slam_bundle_container.sh").read_text()
    assert 'bash /workspace/tools/slam_graph_dump_build.sh build "$DUMP" "$OUT/dump_build.log" || exit 4' in rb
    assert "g++" not in rb
    pre = (REPO / "tools/slam_graph_dump_prebuild.sh").read_text()
    assert "slam_graph_dump_build.sh key" in pre and "slam_graph_dump_build.sh build" in pre
    assert "--platform linux/arm64" in pre and "usage: slam_graph_dump" in pre
    # built and checked in its own folder, published after the usage check
    assert pre.index('[[ "$rc" == 2') < pre.index('mv -f "$work/slam_graph_dump" "$out/slam_graph_dump"')
    assert '-v "$work:/out"' in pre and '-v "$out:/out"' not in pre
    assert pre.count('-u "$(id -u):$(id -g)"') == 2  # the check runs as the user that built it (mktemp -d is 700)


def _fake_bin(tmp_path: Path, name: str, body: str) -> Path:
    d = tmp_path / "bin"
    d.mkdir(parents=True, exist_ok=True)
    f = d / name
    f.write_text("#!/bin/bash\n" + body)
    f.chmod(0o755)
    return d


def test_the_helper_builds_atomically_and_exits_4_on_a_failed_compile(tmp_path):
    ok = _fake_bin(tmp_path / "ok", "g++", 'while [ $# -gt 0 ]; do [ "$1" = -o ] && { echo bin > "$2"; }; shift;'
                   ' done\n')
    dump = tmp_path / "build" / "slam_graph_dump"
    log = tmp_path / "dump_build.log"
    env = {**os.environ, "PATH": f"{ok}:{os.environ['PATH']}"}
    r = subprocess.run(["bash", str(HELPER), "build", str(dump), str(log)], env=env, capture_output=True, text=True)
    assert r.returncode == 0 and dump.read_text() == "bin\n" and os.access(dump, os.X_OK)
    assert oct(dump.stat().st_mode & 0o777) == "0o755"
    assert not list(dump.parent.glob("slam_graph_dump.*"))  # no temporary left
    bad = _fake_bin(tmp_path / "bad", "g++", "echo 'no karto' >&2; exit 1\n")
    dump2 = tmp_path / "build2" / "slam_graph_dump"
    env = {**os.environ, "PATH": f"{bad}:{os.environ['PATH']}"}
    r = subprocess.run(["bash", str(HELPER), "build", str(dump2), str(log)], env=env, capture_output=True, text=True)
    assert r.returncode == 4 and not dump2.exists() and "no karto" in log.read_text()
    assert not list(dump2.parent.glob("slam_graph_dump.*"))


def test_the_uncached_read_back_keeps_its_tmp_default():
    rb = (REPO / "tools/slam_bundle_container.sh").read_text()
    assert "DUMP=${SLAM_GRAPH_DUMP:-/tmp/build/slam_graph_dump}" in rb
    assert 'echo "prebuilt $DUMP" > "$OUT/dump_build.log"' in rb


# -- 2.2 the tarball and the prep scripts' readiness -------------------------------------------------------------

FAKE_DOCKER = r'''
state="$FAKE_STATE"
[ "$1" = -H ] && shift 2
case "$1 $2" in
  "image inspect")
    shift 2; fmt=""; [ "$1" = -f ] && { fmt=1; shift 2; }
    f="$state/$(printf %s "$1" | tr '/:' '__')"
    [ -f "$f" ] || exit 1
    [ -n "$fmt" ] && cat "$f"; exit 0 ;;
esac
case "$1" in
  load) [ -e "$state/load_fails" ] && { cat > /dev/null; exit 1; }
        while read -r name id; do printf '%s\n' "$id" > "$state/$(printf %s "$name" | tr '/:' '__')"; done; exit 0 ;;
  save) shift; for n in "$@"; do f="$state/$(printf %s "$n" | tr '/:' '__')"; [ -f "$f" ] || exit 1
          printf '%s %s\n' "$n" "$(cat "$f")"; done; exit 0 ;;
esac
exit 9
'''


def _loader(tmp_path, state: dict, tarball_lines: list[str] | None, load_fails=False, remote_zstd=True,
            unzip_fails=False):
    st = tmp_path / "state"
    st.mkdir()
    for name, image_id in state.items():
        (st / name.replace("/", "_").replace(":", "_")).write_text(image_id + "\n")
    if load_fails:
        (st / "load_fails").write_text("")
    _fake_bin(tmp_path, "docker", FAKE_DOCKER)
    fail = 'cat "${2:-/dev/stdin}" > /dev/null; exit 1\n' if unzip_fails else ""
    binp = _fake_bin(tmp_path, "zstd", '[ "$1" = -dc ] || exit 9\n' + fail
                     + 'if [ -n "${2:-}" ]; then cat "$2"; else cat; fi\n')
    tar = tmp_path / "scan.tar.zst"
    if tarball_lines is not None:
        tar.write_text("".join(f"{ln}\n" for ln in tarball_lines))
    # the remote side: `command -v zstd` answered by the stub (the local zstd is on PATH either way)
    probe = "" if remote_zstd else 'case "$1" in "command -v zstd"*) return 1;; esac; '
    script = (f'set -euo pipefail\njssh() {{ {probe}bash -c "$1"; }}\nsource "{LOADER}"\n'
              f'jload_scan_image forklift/ros2-scan:t "{tar}" forklift/ros2-dev:b sha256:B')
    return subprocess.run(["bash", "-c", script], env={**os.environ, "PATH": f"{binp}:{os.environ['PATH']}",
                                                       "FAKE_STATE": str(st)},
                          capture_output=True, text=True, stdin=subprocess.DEVNULL), st


def _id(st: Path, name: str) -> str | None:
    f = st / name.replace("/", "_").replace(":", "_")
    return f.read_text().strip() if f.exists() else None


def test_ready_means_the_scan_tag_and_the_base_at_the_tables_id(tmp_path):
    r, st = _loader(tmp_path, {"forklift/ros2-scan:t": "sha256:S", "forklift/ros2-dev:b": "sha256:B"}, None)
    assert r.returncode == 0 and "already loaded" in r.stdout


def test_a_wrong_base_is_not_already_loaded_and_the_load_fixes_it(tmp_path):
    r, st = _loader(tmp_path, {"forklift/ros2-scan:t": "sha256:S", "forklift/ros2-dev:b": "sha256:OLD"},
                    ["forklift/ros2-scan:t sha256:S", "forklift/ros2-dev:b sha256:B"])
    assert r.returncode == 0, r.stdout + r.stderr
    assert "already loaded" not in r.stdout and _id(st, "forklift/ros2-dev:b") == "sha256:B"


def test_an_old_one_tag_archive_leaves_the_base_missing_not_ready(tmp_path):
    r, st = _loader(tmp_path, {}, ["forklift/ros2-scan:t sha256:S"])
    assert r.returncode == 1 and "scan_image_save_arm64.sh" in r.stdout


def test_a_failed_load_stops(tmp_path):
    r, st = _loader(tmp_path, {}, ["forklift/ros2-scan:t sha256:S", "forklift/ros2-dev:b sha256:B"],
                    load_fails=True)
    assert r.returncode == 1 and "load failed" in r.stdout


@pytest.mark.parametrize("remote_zstd", [True, False])
def test_a_failed_decompression_stops_on_either_side(tmp_path, remote_zstd):
    """pipefail in both branches: zstd failing (remote or local) is a failed load, not one docker load accepted."""
    r, st = _loader(tmp_path, {}, ["forklift/ros2-scan:t sha256:S", "forklift/ros2-dev:b sha256:B"],
                    remote_zstd=remote_zstd, unzip_fails=True)
    assert r.returncode == 1 and "load failed" in r.stdout


def test_the_local_branch_loads_when_the_jetson_has_no_zstd(tmp_path):
    r, st = _loader(tmp_path, {}, ["forklift/ros2-scan:t sha256:S", "forklift/ros2-dev:b sha256:B"],
                    remote_zstd=False)
    assert r.returncode == 0 and _id(st, "forklift/ros2-dev:b") == "sha256:B"


def test_no_tarball_stops(tmp_path):
    r, st = _loader(tmp_path, {}, None)
    assert r.returncode == 1 and "no " in r.stdout


def test_both_prep_scripts_use_the_shared_loader_with_the_base():
    for f in ("tools/hwday/jetson_prep.sh", "tools/hwday/jetson_a2m12.sh"):
        text = (REPO / f).read_text()
        assert 'scan_image.py" base --arch arm64' in text, f
        assert 'jload_scan_image "$img" "$tarball" "$base" "$base_id"' in text, f
        assert "docker load" not in text, f  # only through the loader
    lib = (REPO / "tools/hwday/jetson_lib.sh").read_text()
    assert 'source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_image.sh"' in lib
    loader = LOADER.read_text()
    assert "docker -H $JDOCKER" in loader and "set -o pipefail; zstd -dc | docker -H $JDOCKER load" in loader


def test_the_save_script_writes_both_tags_through_a_temporary(tmp_path):
    """Run with fake docker and zstd: both tags saved, the base checked against the table, the file replaced only
    after the whole pipe succeeded."""
    import scan_image as si  # tools/ is on the path

    tag = si.configured("arm64")
    base, base_id = (REPO / "deploy/ros2/scan_image_base.txt").read_text().split("\narm64 ")[1].split()[:2]
    st = tmp_path / "state"
    st.mkdir()
    (st / tag.replace("/", "_").replace(":", "_")).write_text("sha256:S\n")
    (st / base.replace("/", "_").replace(":", "_")).write_text(base_id + "\n")
    _fake_bin(tmp_path, "docker", FAKE_DOCKER)
    binp = _fake_bin(tmp_path, "zstd", 'out=""; while [ $# -gt 0 ]; do [ "$1" = -o ] && out="$2"; shift; done\n'
                     'cat > "$out"\n')
    out = tmp_path / "hw" / "scan.tar.zst"
    env = {**os.environ, "PATH": f"{binp}:{os.environ['PATH']}", "FAKE_STATE": str(st), "SCAN_TARBALL": str(out)}
    r = subprocess.run(["bash", str(REPO / "tools/scan_image_save_arm64.sh")], env=env, capture_output=True,
                       text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    assert out.read_text().splitlines() == [f"{tag} sha256:S", f"{base} {base_id}"]
    assert not list(out.parent.glob("*.tmp*"))
    (st / base.replace("/", "_").replace(":", "_")).write_text("sha256:OTHER\n")
    r = subprocess.run(["bash", str(REPO / "tools/scan_image_save_arm64.sh")], env=env, capture_output=True,
                       text=True)
    assert r.returncode != 0 and out.read_text().splitlines()[1] == f"{base} {base_id}"  # the old file kept
    # a pipe failing after the checks (docker save of a tag that vanished): the old file kept, no temporary left
    (st / base.replace("/", "_").replace(":", "_")).write_text(base_id + "\n")
    _fake_bin(tmp_path, "docker", FAKE_DOCKER.replace('  save) shift;', '  save) exit 1; shift;'))
    before = out.read_text()
    r = subprocess.run(["bash", str(REPO / "tools/scan_image_save_arm64.sh")], env=env, capture_output=True,
                       text=True)
    assert r.returncode != 0 and out.read_text() == before and not list(out.parent.glob("*.tmp*"))
    build = (REPO / "tools/scan_image_build_arm64.sh").read_text()
    assert 'SCAN_TARBALL="$tarball" bash tools/scan_image_save_arm64.sh' in build and "docker save" not in build


if __name__ == "__main__":  # pragma: no cover
    sys.exit(pytest.main([__file__, "-q"]))
