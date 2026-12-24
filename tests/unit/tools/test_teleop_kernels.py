"""The teleop bridge's kernels (2026-12-07, Jetson): numba when installed, else the reference kept (numpy is no faster
on the permit path); what it took, the warm-up time and the on-disk cache state go into the record header, and a
slow kernel is said on the console."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

from forklift_core import kernels  # noqa: E402

import teleop_bridge  # noqa: E402


@pytest.fixture
def restore_mode():
    before = kernels.mode()
    yield
    kernels.set_mode(before)


def test_prefer_compiled_takes_numba_only(monkeypatch, restore_mode):
    kernels.set_mode("reference")
    monkeypatch.setattr(kernels, "_ASKED", "auto")
    monkeypatch.setattr(kernels, "_fastest", lambda: "numpy")
    assert kernels.prefer_compiled() == "reference"  # without numba nothing changes
    if kernels.find_numba():
        monkeypatch.setattr(kernels, "_fastest", lambda: "numba")
        assert kernels.prefer_compiled() == "numba"


def test_prefer_compiled_keeps_a_named_mode(monkeypatch, restore_mode):
    kernels.set_mode("numpy")
    monkeypatch.setattr(kernels, "_ASKED", "numpy")
    monkeypatch.setattr(kernels, "_fastest", lambda: "numba")
    assert kernels.prefer_compiled() == "numpy"


def test_cache_state_reads_an_index_newer_than_its_source(tmp_path, monkeypatch):
    src = tmp_path / "control" / "permission_numba.py"
    src.parent.mkdir()
    src.write_text("x = 1\n")
    monkeypatch.setattr(kernels, "_PKG", tmp_path)
    monkeypatch.setattr(kernels, "NUMBA_MODULES", ("control/permission_numba.py",))
    st = kernels.cache_state()
    assert st["modules"] == 1 and st["with_index"] == 0 and st["fresh"] == 0
    cache = src.parent / "__pycache__"
    cache.mkdir()
    idx = cache / "permission_numba.walk-12.py312.nbi"
    idx.write_bytes(b"")
    os.utime(src, (2_000_000_000, 2_000_000_000))  # a deploy gave the source a newer time: the index is stale
    os.utime(idx, (1_000_000_000, 1_000_000_000))
    st = kernels.cache_state()
    assert st["with_index"] == 1 and st["fresh"] == 0
    os.utime(idx, (2_100_000_000, 2_100_000_000))
    assert kernels.cache_state()["fresh"] == 1


def test_start_kernels_head_and_note(monkeypatch, restore_mode):
    monkeypatch.setattr(kernels, "_ASKED", "auto")
    monkeypatch.setattr(kernels, "_fastest", lambda: "numpy")
    kernels.set_mode("reference")
    head = teleop_bridge.start_kernels()
    assert head["mode"] == "reference" and head["warm_up_s"] == 0.0 and head["numba"] is None
    note = teleop_bridge.kernel_note(head)
    assert note is not None and "reference" in note and "loop_slow" in note
    numba_head = {"mode": "numba", "numba": "0.68.1", "warm_up_s": 23.4, "cache": {"modules": 3, "fresh": 0}}
    assert "컴파일" in teleop_bridge.kernel_note(numba_head)
    warm = {"mode": "numba", "numba": "0.68.1", "warm_up_s": 0.9, "cache": {"modules": 3, "fresh": 3}}
    assert teleop_bridge.kernel_note(warm) is None  # a warm start says nothing


def test_the_bridge_computes_its_map_at_the_beams_cells(monkeypatch, restore_mode):
    """The same cells as over the whole grid in a quarter of the time (tests/unit/perception/test_grid_windows.py)."""
    from forklift_core.perception import obstacle_grid as og

    for name in ("CLEAR_KERNEL", "WINDOWS"):
        monkeypatch.setattr(og, name, False)
    monkeypatch.delenv(og.CLEAR_ENV, raising=False)
    monkeypatch.setattr(kernels, "_ASKED", "reference")
    kernels.set_mode("reference")
    assert teleop_bridge.start_kernels()["map_cells"] is True and og.CLEAR_KERNEL and og.WINDOWS


def test_freeze_startup_moves_the_startup_objects_out_of_collections():
    """Jetson 2026-12-07: a 208 ms generation-2 collection in a cycle; the bridge freezes before its loop, as the
    operating run does."""
    import gc

    made = [object()]  # made before the freeze, as the start-up's objects are
    try:
        row = teleop_bridge.freeze_startup()
        assert row["t"] == "gc_freeze" and row["frozen"] > 0 and row["collect_ms"] >= 0.0
        assert not any(o is made for o in gc.get_objects())  # out of every generation a collection walks
        # After the freeze the count can only fall (no other gc.freeze()/unfreeze() meanwhile): a frozen object another
        # thread drops leaves it, and nothing new joins it -- ws1 job 30720 recorded 1161600 and read 1161598 after.
        assert 0 < gc.get_freeze_count() <= row["frozen"]
    finally:
        gc.unfreeze()


def test_what_a_session_keeps_leaves_the_collections_too():
    """As the operating run (test_real_run.py): the loop's own keeping never makes a whole collection longer and longer."""
    import gc
    from types import SimpleNamespace as NS

    now, kept, whole = [0], [], []

    def cycle(_):
        kept.extend([] for _ in range(200))
        now[0] += 1_000_000

    def sleep(s):
        now[0] += int(round(s * 1e9))
        whole.append(len(gc.get_objects(generation=2)))
    try:
        teleop_bridge.run(NS(cycle=cycle, overruns=0, record=None), duration_s=30.0, clock=lambda: now[0], sleep=sleep, keep_frozen=True)
        assert len(kept) > 250_000 and max(whole[1500 // 2:]) < 80_000, (len(kept), max(whole[750:]))
    finally:
        gc.unfreeze()


def test_main_freezes_before_the_loop():
    src = (REPO / "tools" / "teleop_bridge.py").read_text()
    main = src[src.index("def _main("):]
    assert main.index("freeze_startup()") < main.index("run(bridge, duration_s=args.duration_s")
    assert "keep_frozen=True" in main


def test_a_numba_that_does_not_load_keeps_the_mode_and_says_why(monkeypatch, restore_mode):
    """Codex kernels r1 P2: numba found but failing to import or warm up (a numpy it does not support) must not stop
    the teleop start under auto; the session keeps its mode and the console says why."""
    kernels.set_mode("reference")
    monkeypatch.setattr(kernels, "_ASKED", "auto")
    monkeypatch.setattr(kernels, "find_numba", lambda: True)
    monkeypatch.setattr(kernels, "cache_state", lambda: {"modules": 3, "fresh": 0})
    monkeypatch.setattr(kernels, "_resolve", lambda name: name)  # set_mode("numba") without numba installed here

    def broken():
        raise ImportError("Numba needs NumPy 2.4 or less. Got NumPy 2.5.")

    monkeypatch.setattr(kernels, "_fastest", lambda: "numba")
    monkeypatch.setattr(kernels, "warm_up", broken)
    head = teleop_bridge.start_kernels()
    assert head["mode"] == "reference" and kernels.mode() == "reference" and "ImportError" in head["error"]
    assert "로드 실패" in teleop_bridge.kernel_note(head)
    monkeypatch.setattr(kernels, "_ASKED", "numba")  # a named mode fails as asked
    kernels.set_mode("numba")
    with pytest.raises(ImportError):
        teleop_bridge.start_kernels()


def test_an_unreadable_cache_state_does_not_stop_the_start(monkeypatch, restore_mode):
    """Codex kernels r1 P2: the cache state is a note; an error reading it leaves it unknown."""
    kernels.set_mode("reference")
    monkeypatch.setattr(kernels, "_ASKED", "reference")
    monkeypatch.setattr(kernels, "find_numba", lambda: True)

    def gone():
        raise FileNotFoundError("permission_numba.walk-12.py312.nbi")

    monkeypatch.setattr(kernels, "cache_state", gone)
    head = teleop_bridge.start_kernels()
    assert head["mode"] == "reference" and "FileNotFoundError" in head["cache"]["error"]


def test_the_dual_and_perf_dump_decorators_are_refused_beside_the_layer_thread():
    """Codex kernels r2 P2: their decorators switch the process-wide mode off the main thread (the scan worker)."""
    assert teleop_bridge.kernel_env_refusal({}) is None
    assert teleop_bridge.kernel_env_refusal({"FORKLIFT_KERNELS_DUAL": ""}) is None
    assert "FORKLIFT_KERNELS_DUAL" in teleop_bridge.kernel_env_refusal({"FORKLIFT_KERNELS_DUAL": "numba"})
    assert "FORKLIFT_PERF_DUMP" in teleop_bridge.kernel_env_refusal({"FORKLIFT_PERF_DUMP": "/tmp/x"})
    src = (REPO / "tools" / "teleop_bridge.py").read_text()
    main = src[src.index("def _main("):]
    assert main.index("kernel_env_refusal(os.environ)") < main.index("kernel_head = start_kernels()")


def test_cache_state_skips_an_index_removed_while_it_reads(tmp_path, monkeypatch):
    src = tmp_path / "control" / "permission_numba.py"
    (src.parent / "__pycache__").mkdir(parents=True)
    src.write_text("x = 1\n")
    (src.parent / "__pycache__" / "permission_numba.walk-12.py312.nbi").write_bytes(b"")
    monkeypatch.setattr(kernels, "_PKG", tmp_path)
    monkeypatch.setattr(kernels, "NUMBA_MODULES", ("control/permission_numba.py",))
    real_glob = Path.glob

    def vanishing(self, pattern):
        for p in real_glob(self, pattern):
            p.unlink()
            yield p

    monkeypatch.setattr(Path, "glob", vanishing)
    st = kernels.cache_state()
    assert st["with_index"] == 0 and st["fresh"] == 0
