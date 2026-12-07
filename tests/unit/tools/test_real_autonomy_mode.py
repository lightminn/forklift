"""PR-c2 C6 (docs/plans/2026-12-03-real-full-pipeline.md, transport plan PR-c): one resolved transport mode.

The operating run and the synthetic HIL run default to the full transport; ``--stop-at-lift`` is S10's stop at the
carry height; ``--replay`` keeps S10 (its inputs carry no unloading or return). ``--full-transport`` is still accepted
(it is the default). The table holds for ``--run``, ``--dry-assemble`` and ``--precheck``; the replay column applies to
valid ``--run --hil`` calls only."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import real_autonomy as tool  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_real_autonomy_tool import bundle, filled  # noqa: E402


def _args(*argv):
    return tool.build_parser().parse_args(list(argv))


HIL = ("--run", "--hil")
REPLAY = ("--run", "--hil", "--replay", "r.jsonl")
OPERATING = ("--run", "--client", "real")


@pytest.mark.parametrize("base", [HIL, OPERATING, ("--dry-assemble",), ("--run", "--client", "real", "--precheck")])
def test_no_flag_is_the_full_transport_and_stop_at_lift_is_s10(base):
    assert tool.transport_mode(_args(*base)) == ("full", None)
    assert tool.transport_mode(_args(*base, "--full-transport")) == ("full", None)
    assert tool.transport_mode(_args(*base, "--stop-at-lift")) == ("s10", None)
    assert tool.transport_mode(_args(*base, "--stop-at-lift", "--full-transport")) == (
        None, "stop_at_lift_and_full_transport")


def test_the_replay_keeps_s10_and_refuses_the_full_transport_flag():
    assert tool.transport_mode(_args(*REPLAY)) == ("s10", None)
    assert tool.transport_mode(_args(*REPLAY, "--stop-at-lift")) == ("s10", None)
    assert tool.transport_mode(_args(*REPLAY, "--full-transport")) == (None, "full_transport_not_in_replay")
    assert tool.transport_mode(_args(*REPLAY, "--full-transport", "--stop-at-lift")) == (
        None, "stop_at_lift_and_full_transport")


def test_a_replay_outside_run_hil_is_not_the_replay_column():
    # the replay column applies to valid --run --hil calls only; elsewhere --replay is refused on its own
    assert tool.transport_mode(_args("--dry-assemble", "--replay", "r.jsonl")) == ("full", None)


@pytest.mark.parametrize("argv,reason", [
    (["--dry-assemble", "--stop-at-lift", "--full-transport"], "stop_at_lift_and_full_transport"),
    (["--run", "--client", "real", "--device", "/dev/null", "--stop-at-lift", "--full-transport"],
     "stop_at_lift_and_full_transport"),
    (["--run", "--client", "real", "--precheck", "--device", "/dev/null", "--stop-at-lift", "--full-transport"],
     "stop_at_lift_and_full_transport"),
    ([*REPLAY, "--full-transport"], "full_transport_not_in_replay"),
])
def test_a_refused_mode_is_printed_only_before_anything_opens(tmp_path, capsys, argv, reason):
    out = tmp_path / "out.json"
    assert tool.main([*argv, "--out", str(out)]) == 2
    rec = json.loads(capsys.readouterr().out)
    assert rec["refused"] == [reason] and rec["opened"] == []
    assert not out.exists()  # printed only: no --out is cut


def test_the_full_transport_is_no_longer_refused_on_the_operating_client(tmp_path, capsys):
    # the operating run's own refusals still apply, but never real_full_transport_before_pr_c
    for flags in ([], ["--full-transport"]):
        assert tool.main(["--run", "--client", "real", "--device", "/dev/null", *flags]) == 2
        rec = json.loads(capsys.readouterr().out)
        assert "real_full_transport_before_pr_c" not in rec["refused"], rec


@pytest.mark.parametrize("flags,mode,stop", [([], "full", False), (["--stop-at-lift"], "s10", True)])
def test_the_dry_assembly_assembles_and_prints_the_resolved_mode(tmp_path, flags, mode, stop):
    folder, map_id = bundle(tmp_path)
    out = tmp_path / "rec.json"
    code = tool.main(["--dry-assemble", "--s10a", str(filled(tmp_path, map_id)), "--map-bundle", str(folder),
                      "--out", str(out), *flags])
    rec = json.loads(out.read_text())
    assert code == 0, rec
    assert rec["transport_mode"] == mode and rec["options"]["s10_stop_at_lift"] is stop


# --- PR-c2 D3 / C10: the session row carries the duration; a capped one warns -------------------------------------
class _Rec:
    def __init__(self):
        self.rows = []

    def put(self, row):
        self.rows.append(row)


class _Loop:
    def __init__(self):
        self.warned = []
        self.session = SimpleNamespace(results=[])
        self.permit = SimpleNamespace(state="revoked", reason="closing")
        self.closing_started_ns = self.closing_confirmed_ns = None
        self.closing_disarms = []

    def _t(self, ns):
        return ns / 1e9

    def warn(self, t, kind, values, key=None):
        self.warned.append((kind, values))


class _Run:
    def __init__(self):
        self.loop, self.ticks, self.ran = _Loop(), 0, None

    def start_session(self, now):
        pass

    def run(self, duration_s, stop, record):
        self.ran = duration_s
        return "deadline"

    def close(self, record):
        return "confirmed"


@pytest.mark.parametrize("capped", [False, True])
def test_the_session_runs_the_applied_duration_and_a_capped_one_warns(capped):
    d = {"requested_s": None, "computed_s": 4000.0 if capped else 500.0, "applied_s": 3600.0 if capped else 500.0,
         "capped": capped}
    run, rec, end = _Run(), _Rec(), {"reason": None}
    tool._run_session(run, SimpleNamespace(counts={}), d["applied_s"], None, rec,  # noqa: SLF001
                      SimpleNamespace(trace=None), end, duration=d)
    assert run.ran == d["applied_s"]
    (row,) = [r for r in rec.rows if r.get("t") == "session"]
    assert row["duration"] == d
    want = [("duration_capped", {"computed_s": 4000.0, "applied_s": 3600.0})] if capped else []
    assert run.loop.warned == want


# --- PR-c2 "two results, in order": the console gets the record's verdict, then the final one, then stops ----------
class _Server:
    def __init__(self, order):
        self.order = order

    def control_drained(self, timeout_s=0.05):
        self.order.append("drained")
        return True

    def stop(self):
        self.order.append("server_stop")
        return True


class _Channels:
    def __init__(self, order):
        self.order, self.put_rows = order, []

    def put(self, conn, row):
        self.order.append("final")
        self.put_rows.append(row)


class _Record:
    def __init__(self, order, ok):
        self.order, self.ok = order, ok

    def close(self, end):
        self.order.append("record_close")
        return self.ok


def _cleanup_held(order, **kw):
    return SimpleNamespace(tr=None, fd_closed=True, scan_receiver=None, scan_path=None, run=None, sources=None,
                           prep=SimpleNamespace(jobs=None, channels=_Channels(order), epoch=3), server=_Server(order),
                           owner_hold=None, owner_face=None, body_code=0, final=None, **kw)


@pytest.mark.parametrize("record_ok,extra,want", [
    (True, {}, 0), (False, {}, 3), (True, {"camera_close_failed": "OSError: x"}, 1)])
def test_the_console_and_the_cli_show_the_same_final_verdict_after_the_record(monkeypatch, record_ok, extra, want):
    order = []
    held = _cleanup_held(order)
    end = {"reason": "mission_done", "verdict": "done", **extra}
    monkeypatch.setattr(tool, "_close_camera", lambda held_, end_: None)
    ok = tool._real_cleanup(held, _Record(order, record_ok), end)  # noqa: SLF001
    assert ok is record_ok
    assert order[:2] == ["record_close", "final"] and order[-1] == "server_stop", order
    (shown,) = held.prep.channels.put_rows
    assert shown["t"] == "real_final" and shown["exit"] == want and held.final["exit"] == want


def test_run_real_returns_the_final_verdict_the_console_was_shown(monkeypatch, tmp_path):
    def body(args, rlt, rr, refused, record, held_, end_, stop, factory, owner_factory):
        end_["verdict"] = "done"
        return 0

    def cleanup(held_, record, end_):
        held_.final = {"exit": 3, "verdict": "record_incomplete"}
        return False

    monkeypatch.setattr(tool, "_real_body", body)
    monkeypatch.setattr(tool, "_real_cleanup", cleanup)
    args = tool.build_parser().parse_args(["--run", "--client", "real", "--out-dir", str(tmp_path / "rec")])
    assert tool.run_real(args, transport_factory=lambda d: None) == 3


# --- Codex PR-c2 impl round 1 P1-1: a direct caller gets the same mode refusals before anything is made ------------
@pytest.mark.parametrize("extra,reason", [
    (["--replay", "r.jsonl"], "real_with_replay"),
    (["--hil"], "real_with_hil"),
    (["--stop-at-lift", "--full-transport"], "stop_at_lift_and_full_transport"),
])
def test_a_direct_run_real_refuses_before_its_folder_is_made(tmp_path, capsys, extra, reason):
    out = tmp_path / "rec"
    args = tool.build_parser().parse_args(["--run", "--client", "real", "--out-dir", str(out), *extra])
    assert tool.run_real(args, transport_factory=lambda d: None) == 2
    assert reason in json.loads(capsys.readouterr().out)["refused"]
    assert not out.exists()


def test_a_direct_run_hil_refuses_both_flags_and_takes_the_hil_s10a(tmp_path, capsys):
    args = tool.build_parser().parse_args(["--run", "--hil", "--stop-at-lift", "--full-transport",
                                          "--out-dir", str(tmp_path / "rec")])
    assert tool.run_hil(args) == 2
    assert "stop_at_lift_and_full_transport" in json.loads(capsys.readouterr().out)["refused"]
    ok = tool.build_parser().parse_args(["--run", "--hil"])
    assert tool._resolve_or_refuse(ok) is None and ok.transport_mode == "full"  # noqa: SLF001


def test_a_direct_precheck_refuses_both_flags_and_prints_the_mode(capsys):
    args = tool.build_parser().parse_args(["--run", "--client", "real", "--precheck", "--device", "/dev/null",
                                          "--stop-at-lift", "--full-transport"])
    assert tool.run_real_precheck(args) == 2
    assert json.loads(capsys.readouterr().out)["refused"] == ["stop_at_lift_and_full_transport"]


@pytest.mark.parametrize("flags,refused", [([], True), (["--stop-at-lift"], False)])
def test_an_early_insert_end_in_the_assemblys_own_options_refuses_the_full_transport(tmp_path, monkeypatch, flags,
                                                                                       refused):
    """Codex PR-c2 impl round 1 P2-10 (Ay-11): the refusal is checked on the options the assembly itself builds
    (``core_options``, shared by the dry and the run assembly), not on hand-made ones."""
    from forklift_core.live import real_run as rr

    real = rr.core_options
    monkeypatch.setattr(rr, "core_options", lambda *a, **k: {**real(*a, **k), "insert_end_here": True})
    folder, map_id = bundle(tmp_path)
    out = tmp_path / "rec.json"
    code = tool.main(["--dry-assemble", "--s10a", str(filled(tmp_path, map_id)), "--map-bundle", str(folder),
                      "--out", str(out), *flags])
    rec = json.loads(out.read_text())
    assert ("full_transport_needs_extract_handoff" in json.dumps(rec)) is refused, rec
    assert (code != 0) is refused


# --- Codex PR-c2 impl round 2 P1-1 ----------------------------------------------------------------------------------
def test_reused_arguments_are_judged_on_their_flags_of_now_not_a_mode_resolved_before(tmp_path, capsys):
    args = tool.build_parser().parse_args(["--run", "--client", "real", "--out-dir", str(tmp_path / "rec")])
    assert tool._resolve_or_refuse(args) is None and tool.resolved_mode(args) == "full"  # noqa: SLF001
    args.stop_at_lift = True  # the same namespace handed on with S10 asked for
    assert tool._resolve_or_refuse(args) is None and tool.resolved_mode(args) == "s10"  # noqa: SLF001
    args.full_transport = True  # and now both: refused, whatever was resolved before
    assert tool.run_real(args, transport_factory=lambda d: None) == 2
    assert "stop_at_lift_and_full_transport" in json.loads(capsys.readouterr().out)["refused"]
    with pytest.raises(ValueError, match="stop_at_lift_and_full_transport"):
        tool.resolved_mode(args)
    assert not (tmp_path / "rec").exists()


# --- Codex PR-c2 impl round 3 P2-1 ----------------------------------------------------------------------------------
def test_the_mode_an_entry_judged_holds_for_its_whole_run_whatever_the_flags_do_after():
    args = tool.build_parser().parse_args(["--run", "--client", "real"])
    assert tool._resolve_or_refuse(args) is None  # noqa: SLF001 -- the entry: full
    args.stop_at_lift = True  # a factory or a hook changing the namespace inside the run
    assert tool.resolved_mode(args) == "full"  # the assembly, the record and the end verdict read the entry's mode
    assert tool._resolve_or_refuse(args) is None and tool.resolved_mode(args) == "s10"  # noqa: SLF001 -- a new entry


# --- Codex PR-c2 impl round 3 P1-3: what the teleop handoff checks, from the run itself --------------------------------
@pytest.mark.parametrize("released", [True, False])
def test_the_final_verdict_names_the_device_release_and_this_insert_records_state(monkeypatch, released):
    order = []
    tr = SimpleNamespace(discard_fd=lambda why: released, lost=None)
    held = _cleanup_held(order)
    held.tr, held.fd_closed = tr, False
    end = {"reason": "signal", "verdict": "not_done",
           "insert_record": {"recovery_id": "r1", "mission_id": 3, "state": "closed"}}
    monkeypatch.setattr(tool, "_close_camera", lambda held_, end_: None)
    tool._real_cleanup(held, _Record(order, True), end)  # noqa: SLF001
    assert end["claim_released"] is released
    (shown,) = held.prep.channels.put_rows
    assert shown["claim_released"] is released and shown["insert_record"]["state"] == "closed"
    assert held.final["claim_released"] is released


def test_the_end_row_carries_the_end_snapshot_and_that_missions_return_stalls():
    # #23 C3: the operating and HIL end rows both take the loop's end snapshot and its mission's stall warnings
    snap = {"cause": "deadline", "mission_id": 4, "phase": "return_home"}
    loop = SimpleNamespace(end_snapshot=snap, stall_warnings=lambda mid: {4: 2}.get(mid, 0))
    end: dict = {}
    tool._end_snapshot_fields(loop, end)  # noqa: SLF001
    assert end == {"end_snapshot": snap, "stall_warnings": 2} and end["end_snapshot"] is not snap
    end = {}
    tool._end_snapshot_fields(SimpleNamespace(end_snapshot=None), end)  # noqa: SLF001
    assert end == {"end_snapshot": None, "stall_warnings": None}
