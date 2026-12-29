"""Persistent console plan D13 item 3: every reason a mission result can carry has an explanation on the screen
(console/web/js/results.js REASONS). The reasons are read from where results are made, by AST (keyword arguments
too -- Codex D13 impl round 2 P3): every ``terminate``, ``recovery_failed`` and ``end_mission`` call. A reason that is
a string, or starts with one, must be explained; one made at run time must be listed below with where its values
come from, so a new kind of reason cannot slip past unexplained."""

import ast
import json
import re
from pathlib import Path

from forklift_core.mission import delivery
from forklift_core.mission.failures import PREFIXES

ROOT = Path(__file__).resolve().parents[3]
SOURCES = ("src/forklift_core/mission/core.py", "src/forklift_core/mission/commands.py",
           "sim/isaac/run_transport.py", "sim/isaac/live_runtime.py",
           # 10b-2 (Codex impl round 2 P3): the real loop ends missions too (B preparation, first drive, off path)
           "src/forklift_core/live/real_loop.py")
# the call, which argument is the reason, and what the call puts before it
CALLS = {"terminate": (2, ""), "recovery_failed": (1, "recovery:"), "end_mission": (2, "")}
# reasons made at run time, by (file, expression): where their values come from (each covered below)
DYNAMIC = {
    ("sim/isaac/run_transport.py", "reason_"): "a raised failure classified MISSION or SCENE (failures.PREFIXES)",
    ("sim/isaac/run_transport.py", "core.commands.end_reason"): "a reason one of these calls already made",
    ("sim/isaac/live_runtime.py", "cmds.end_reason"): "a reason one of these calls already made",
    ("sim/isaac/live_runtime.py", "reason"): "end_mission's own argument, or the delivery verdict's reason",
    ("src/forklift_core/mission/core.py", "self.cargo.relation"): "recovery:<relation> -- under the recovery: head",
    ("src/forklift_core/mission/core.py", "why_b"): "_b_adoption_refusal: b_fork_clearance or b_plan_changed (10b-2)",
    ("src/forklift_core/mission/core.py", "why_c"): "c_transition_check: hold_expired_before_insert, c_region_exceeded, "
    "c_region_unknown, insert_start_misaligned, insert_yaw_bound, past_forward_limit, c_registration_lost (10b-3b-2), "
    "blade_way_blocked (2026-12-21 stage 2)",
    ("src/forklift_core/mission/core.py", "str(why_c)"): "the same verdict as text (10b-3b-2)",
    ("src/forklift_core/live/real_loop.py", "fd_end_"): "_first_drive_end: stop_ended or first_drive_unproven (10b-2)",
    ("src/forklift_core/live/real_loop.py", "GO_ASIDE"): "insert_aside (2026-12-29 lines up again)",
    ("src/forklift_core/live/real_loop.py", "dock_end_[1]"): "docking_end: insert_side_margin or insert_slam_jump, :before or "
    ":inside (2026-12-17 insert follow)",
    ("src/forklift_core/live/real_loop.py", "kind_"): "_cusp_stand's stop with no replan left: cusp_off_tolerance, "
    "cross_track_off or mid_leg_stall (PR-b 4+0)",
    ("src/forklift_core/live/real_loop.py", "why or 'clock_rate_unverified'"):
    "_arm_hold_reason: clock_rate_unverified, handover_unconfirmed or reverse_notice_unpublished (#892, hub PR-1a)",
}


def table_heads() -> list[str]:
    source = (ROOT / "console/web/js/results.js").read_text()
    body = source[source.index("export const REASONS = {"):source.index("};", source.index("export const REASONS"))]
    return [json.loads(m.group(1)) for m in re.finditer(r'^\s*("(?:[^"\\]|\\.)*")\s*:', body, re.M)]


def heads_of(node, prefix: str, file: str, unknown: list) -> set[str]:
    """The fixed heads a reason expression can start with; run-time parts not in DYNAMIC go to ``unknown``."""
    if isinstance(node, ast.Constant):
        return set() if node.value is None else {prefix + str(node.value)}
    if isinstance(node, ast.JoinedStr):
        first = node.values[0] if node.values else None
        if isinstance(first, ast.Constant):
            return {prefix + str(first.value)}
        if prefix:
            return {prefix}  # f"{...}" after a fixed prefix: explained by that prefix
        unknown.append((file, ast.unparse(node)))
        return set()
    if isinstance(node, ast.IfExp):
        return heads_of(node.body, prefix, file, unknown) | heads_of(node.orelse, prefix, file, unknown)
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = heads_of(node.left, prefix, file, unknown)
        if left:
            return left
    key = (file, ast.unparse(node))
    if key in DYNAMIC:
        return {prefix} if prefix else set()
    if isinstance(node, ast.IfExp) or prefix:
        return {prefix}
    unknown.append(key)
    return set()


def result_reasons() -> tuple[set[str], list]:
    found, unknown = set(), []
    for file in SOURCES:
        for node in ast.walk(ast.parse((ROOT / file).read_text())):
            if not isinstance(node, ast.Call):
                continue
            name = node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, "id", None)
            if name not in CALLS:
                continue
            index, prefix = CALLS[name]
            arg = next((k.value for k in node.keywords if k.arg in ("reason", "why")), None)
            if arg is None and len(node.args) > index:
                arg = node.args[index]
            if arg is not None:
                found |= heads_of(arg, prefix, file, unknown)
    return found, unknown


def explained(reason: str, heads: list[str]) -> bool:
    return any(reason.startswith(h) for h in heads)


def test_every_reason_a_result_can_carry_is_explained():
    heads = table_heads()
    found, unknown = result_reasons()
    assert not unknown, f"reasons made at run time with no entry in DYNAMIC: {unknown}"
    wanted = found | set(PREFIXES) | {delivery.MISSED, delivery.NOT_GROUNDED, delivery.FORK_INSIDE}
    missing = sorted(r for r in wanted if not explained(r, heads))
    assert not missing, missing


def test_the_scan_finds_the_calls_in_every_shape():
    found, _ = result_reasons()
    assert {"recovery:clear_out:budget", "recovery:trace_invalid", "prepare:timeout", "prepare:error:",
            "prepare:all_candidates_failed:", "prepare:teleop", "operator", "session_end"} <= found


def test_a_new_reason_by_keyword_or_at_run_time_is_caught(tmp_path, monkeypatch):
    """Codex D13 impl round 2 P3: cmds.terminate("failed", t, reason="...") passed the old regex scan."""
    found, unknown = set(), []
    tree = ast.parse('cmds.terminate("failed", t, reason="d13_unexplained_new_reason")\n'
                     'cmds.terminate("failed", t, made_now())\n')
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "terminate":
            arg = next((k.value for k in node.keywords if k.arg == "reason"), None) or node.args[2]
            found |= heads_of(arg, "", "x.py", unknown)
    assert "d13_unexplained_new_reason" in found and not explained("d13_unexplained_new_reason", table_heads())
    assert unknown == [("x.py", "made_now()")]


def test_every_classified_head_has_its_own_entry():
    """A classified head explained only by a shorter generic one would lose its meaning (near_field_contract is a
    session failure, near_field_ a mission's)."""
    assert not sorted(set(PREFIXES) - set(table_heads()))


def test_the_start_relocalizations_endings_are_session_failures_with_their_own_text():
    # B-P2c (start relocalization plan 1.2): each failure reason the phase can end a session with
    import sys

    sys.path.insert(0, str(ROOT / "sim/isaac"))
    import reloc_phase

    from forklift_core.mission import failures

    heads = table_heads()
    for status in ("invalid", "needs_operator", "failed", "bridge_timeout", "operator_timeout", "cancelled"):
        reason = reloc_phase.failure_reason({"status": status, "reason": "moved", "shown": []})
        assert failures.classify(reason) == failures.SESSION, reason
        head = reason.split(":", 1)[0]
        assert head in heads, head  # its own entry, not a longer head's


def test_a_far_capture_bound_to_its_zone_has_its_own_explanation():
    """Far target binding F1 (console session, 2026-10-28): a mission whose every stand found nothing inside its
    adoption rectangle ends with this reason (Isaac f1chk blocked queue); the longest head results.js picks
    (HEADS sorted by length) must name the zone, not the generic recognition shortfall."""
    reason = ("observe:all_candidates_exhausted:perception_no_pallet:no_expected_candidate:"
              "success;success;success;invalid_goal;success;success")
    heads = sorted(table_heads(), key=len, reverse=True)
    head = next(h for h in heads if reason.startswith(h))
    assert head == "observe:all_candidates_exhausted:perception_no_pallet:no_expected_candidate"
    # the inside-the-circle, outside-the-rectangle variant (core: no_expected_candidate:outside_zone) too
    assert next(h for h in heads if (reason.replace("candidate:", "candidate:outside_zone:")).startswith(h)) == head


def test_a_leg_that_ended_on_another_pallet_names_it():
    import shutil
    import subprocess

    import pytest

    if shutil.which("node") is None:
        pytest.skip("no node")
    codes = ["grid_wait_timeout:stop_replan: blocked_by_pallet:P-NEXT:", "grid_wait_timeout:stop_replan",
             "obstacle_live_plan_failed in return_home: blocked_by_pallet:P2,S1:no_path"]
    js = (f"import {{ reasonText }} from {json.dumps((ROOT / 'console/web/js/results.js').as_uri())};\n"
          f"console.log(JSON.stringify({json.dumps(codes)}.map((c) => reasonText(c).text)));")
    got = json.loads(subprocess.run(["node", "--input-type=module", "-e", js], capture_output=True, text=True,
                                    check=True).stdout)
    # without a named pallet no pallet is said to block (2026-12-18: its text now says to submit the same pallet)
    assert got[0] == "다른 팔레트가 길을 막았습니다 — P-NEXT" and "팔레트가" not in got[1] and "P-NEXT" not in got[1]
    assert got[2] == "다른 팔레트가 귀환 길을 막았습니다 — P2, S1"


def test_an_unanswered_arm_says_how_to_start_again():
    heads = table_heads()
    assert "real:arm_failed" in heads  # longer than "real:", so results.js picks it
    line = next(x for x in (ROOT / "console/web/js/results.js").read_text().splitlines() if '"real:arm_failed"' in x)
    assert "정지를 푼 뒤 다시 [시작]" in line


def test_a_mission_ended_before_a_blocked_way_says_so_and_how_to_go_on():
    import shutil
    import subprocess

    import pytest

    if shutil.which("node") is None:
        pytest.skip("no node")
    head = "real:exception:RealRequireFailed:obstacle_no_progress in "
    codes = [head + "approach: blocked", head + "approach", head + "insert: blocked"]
    js = (f"import {{ reasonText }} from {json.dumps((ROOT / 'console/web/js/results.js').as_uri())};\n"
          f"console.log(JSON.stringify({json.dumps(codes)}.map((c) => reasonText(c).text)));")
    got = json.loads(subprocess.run(["node", "--input-type=module", "-e", js], capture_output=True, text=True,
                                    check=True).stdout)
    assert "앞이 1분 동안 막혀" in got[0] and "[시작]" in got[0]
    assert "막혀" not in got[1] and "[시작]" in got[1]
    assert "포크" in got[2] and "[시작]" not in got[2]


def test_a_stop_that_could_not_be_replanned_says_what_to_do():
    """2026-12-18 (approach stop replan): a cusp stop the truck could not replan from -- on the approach's alignment
    straight, or with the replans spent -- and a stop replan that found no way in time tell the person what to do: a
    pallet not yet on the forks is submitted again from where the truck stands; a load on them is the field's."""
    import shutil
    import subprocess

    import pytest

    if shutil.which("node") is None:
        pytest.skip("no node")
    codes = ["cusp_off_tolerance", "grid_wait_timeout:stop_replan", "grid_wait_timeout",
             "real:exception:RealRequireFailed:grid_wait_timeout:stop_replan"]
    js = (f"import {{ reasonText }} from {json.dumps((ROOT / 'console/web/js/results.js').as_uri())};\n"
          f"console.log(JSON.stringify({json.dumps(codes)}.map((c) => reasonText(c).text)));")
    got = json.loads(subprocess.run(["node", "--input-type=module", "-e", js], capture_output=True, text=True,
                                    check=True).stdout)
    for text in got[:2]:
        assert "정지를 풀고" in text and "[시작]" in text and "포크에 짐" in text
    assert "찾지 못해" in got[1] and "지도" not in got[1]
    assert "지도" in got[2]  # a grid that never came keeps its own words
    assert got[3] == got[1]  # the real truck's end carries the prefix (Codex impl r2 P3-2)
