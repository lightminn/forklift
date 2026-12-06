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
