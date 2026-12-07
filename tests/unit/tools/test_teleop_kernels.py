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


def test_freeze_startup_moves_the_startup_objects_out_of_collections():
    """Jetson 2026-12-07: a 208 ms generation-2 collection in a cycle; the bridge freezes before its loop, as the
    operating run does."""
    import gc

    try:
        row = teleop_bridge.freeze_startup()
        assert row["t"] == "gc_freeze" and row["frozen"] > 0 and row["frozen"] == gc.get_freeze_count()
        assert row["collect_ms"] >= 0.0
    finally:
        gc.unfreeze()


def test_main_freezes_before_the_loop():
    src = (REPO / "tools" / "teleop_bridge.py").read_text()
    main = src[src.index("def _main("):]
    assert main.index("freeze_startup()") < main.index("run(bridge, duration_s=args.duration_s")
