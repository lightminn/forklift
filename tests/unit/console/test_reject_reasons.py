"""Persistent console plan D3 item 5 (U19): every reason a vehicle can refuse a request with has a Korean text on the
screen (console/web/js/profile.js REJECT). The reasons are read from the source -- the live arbiter's ``_reply`` and
the fake vehicle's, positional or ``reason=`` -- and a run-time value is followed to where it is made: a name only
through the assignment in the same function that FLOWS names (Codex D3 impl round 1 P2: a name matched by spelling
alone let a new ``problem = "..."`` through), into the mission commands' returns, the targets check, the cargo's
refusal and the request ledger. A value no rule explains fails the test."""

import ast
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ARBITER = "src/forklift_core/safety/arbiter.py"
REC = "src/forklift_core/live/real_recognition.py"
RW = "src/forklift_core/live/recognition_worker.py"
BD = "src/forklift_core/perception/bundled_decision.py"
MOCK = "console/mock_vehicle/core.py"
COMMANDS = ("src/forklift_core/mission/commands.py",
            frozenset({"_submit", "_pause", "_resume", "_cancel", "_hold_on", "_hold_off"}))
# a run-time value, by (file, the expression), and where it is made: ("call", the called method's name -- the name
# must be assigned from that call in the same function -- then the sources to read), or ("direct", ...)
FLOWS = {
    (ARBITER, "problem"): ("call", "_generation_problem", [(ARBITER, frozenset({"_generation_problem"}))]),
    (ARBITER, "verdict"): ("call", "admit", "ledger"),
    (ARBITER, "rec['reason']"): ("direct", None, [COMMANDS]),
    ("src/forklift_core/mission/commands.py", "context.submit_refusal"): (
        "direct", None, [("src/forklift_core/mission/cargo.py", frozenset({"submit_refusal"})),
                         # U3b-1/U3b-2: the operating run's own judgement of each submit (Codex U3b-2 round 1 P3-2)
                         ("src/forklift_core/live/real_loop.py",
                          frozenset({"_operating_submit_refusal", "_operating_submit_refusal_of",
                                     "_recognition_submit_refusal"}))]),
    ("src/forklift_core/mission/commands.py", "refused"): (
        "call", "check_submit", [("src/forklift_core/mission/targets.py", frozenset({"check_submit"}))]),
    # B-P2c: the start relocalization's pick and retry refusals ((False, reason) returns, see ``returns``)
    (ARBITER, "why"): ("direct", None, [("src/forklift_core/localization/start_reloc.py",
                                         frozenset({"pick", "retry"}))]),
    # 5c-1 (real safety wiring design 5): the real requests' answers from the loop, its bypass refusal and the core's
    # field recovery verdict
    (ARBITER, "reason"): [("call", "real_request", [("src/forklift_core/live/real_loop.py",
                                                     frozenset({"_real_request_"}))]),
                          # the bench console (plan 2026-11-27 3.1): its requests' answers from the tool
                          ("call", "bench_request", [("tools/bench_console.py",
                                                      frozenset({"_on_request", "_start_clear"}))]),
                          # the real survey (plan 2026-12-03 2.1): the teleop bridge's recorder answers
                          ("call", "survey_request", [("tools/teleop_bridge.py", frozenset({"_survey_request"}))]),
                          # teleop degraded parts (plan 2.4, 2.7): parts_set / duty_cap_set, applied by the bridge
                          ("call", "parts_request", [("tools/teleop_bridge.py", frozenset({"_parts_request"}))]),
                          # the teleop screen's [결함 지우기] (lead 2026-12-08): the bridge decides
                          ("call", "fault_clear_request",
                           [("tools/teleop_bridge.py", frozenset({"_fault_clear_request"}))]),
                          # drive to a spot (plan 2026-12-22 D5): the bridge's goto session judges
                          ("call", "goto_request",
                           [("src/forklift_core/live/goto_session.py",
                             frozenset({"request"}))])],
    # drive to a spot: the goto session's request hands each kind to its own judge
    ("src/forklift_core/live/goto_session.py", "self._status(msg)"): ("direct", None, [("src/forklift_core/live/goto_session.py", frozenset({"_status"}))]),
    ("src/forklift_core/live/goto_session.py", "self._set(msg, now_mono, client_id, arbiter)"): ("direct", None, [("src/forklift_core/live/goto_session.py", frozenset({"_set"}))]),
    ("src/forklift_core/live/goto_session.py", "self._place(msg, now_mono, arbiter)"): ("direct", None, [("src/forklift_core/live/goto_session.py", frozenset({"_place"}))]),
    ("src/forklift_core/live/goto_session.py", "self._localize(msg)"): ("direct", None, [("src/forklift_core/live/goto_session.py", frozenset({"_localize"}))]),
    ("tools/teleop_bridge.py", "self.survey.request(kind, now_ns, mark=msg.get('mark'))"): (
        "direct", None, [("src/forklift_core/live/survey_record.py", frozenset({"request"}))]),
    ("src/forklift_core/live/survey_record.py", "why"): (
        "direct", None, [("src/forklift_core/live/survey_record.py", frozenset({"_request"}))]),
    ("tools/bench_console.py", "self._start_clear(msg, now)"): (
        "direct", None, [("tools/bench_console.py", frozenset({"_start_clear"}))]),
    # raised drop 2: the operator's 1 cm lift step while ``settled`` is asked, refused by the core
    ("src/forklift_core/live/real_loop.py", "core.nudge_lower(self._t(now_ns), -1 if msg['verdict'] == 'lift_down' else 1)"): (
        "direct", None, [("src/forklift_core/mission/core.py", frozenset({"nudge_lower"}))]),
    ("src/forklift_core/live/real_loop.py", "refusal"): (
        "call", "_bypass_refusal", [("src/forklift_core/live/real_loop.py", frozenset({"_bypass_refusal"}))]),
    # 10b-2 (Codex impl round 1 P1-2): a B confirmation naming geometry or a preview that changed since
    ("src/forklift_core/live/real_loop.py", "why_b"): (
        "call", "_b_confirm_refusal", [("src/forklift_core/live/real_loop.py", frozenset({"_b_confirm_refusal"}))]),
    # 5c-2 (design 6, 5): the relocalization attempt's refusals
    # the start place a person picked (docs/plans/2026-12-25-operating-start-place.md)
    ("src/forklift_core/live/real_loop.py", "self._start_place_request(msg, disarmed)"): (
        "direct", None, [("src/forklift_core/live/real_loop.py", frozenset({"_start_place_request"}))]),
    ("src/forklift_core/live/real_loop.py", "self._attempt_request(kind, msg, now_ns)"): (
        "direct", None, [("src/forklift_core/live/real_loop.py", frozenset({"_attempt_request"}))]),
    # U3b-2 (operating unlock plan 2.6): the operating run's D5 confirmation without a depth source
    ("src/forklift_core/live/real_loop.py", "why"): [
        ("call", "_d5_refusal", [("src/forklift_core/live/real_loop.py", frozenset({"_d5_refusal"}))]),
        ("call", "_operating_submit_refusal_of",
         [("src/forklift_core/live/real_loop.py", frozenset({"_operating_submit_refusal_of"}))]),
        # PR-c2 D4: the operating submit's start and placement checks, split out of _operating_submit_refusal
        ("call", "_operating_submit_place_refusal",
         [("src/forklift_core/live/real_loop.py", frozenset({"_operating_submit_place_refusal"}))]),
        ("call", "placement_refusal", [("src/forklift_core/live/real_case_a.py", frozenset({"placement_refusal"}))]),
        # 10b-1 (plan 3.4): a recognition registration's submit
        ("call", "submit_refusal", [(REC, frozenset({"submit_refusal"}))]),
        # P4b-2b-3: 'recovery done''s acceptance before the record's close
        ("call", "field_recovery_refusal",
         [("src/forklift_core/mission/core.py", frozenset({"field_recovery_refusal"}))])],
    # 10b-1 (plan 3.1-3.2): recognize and the candidate registration, answered by the recognition path
    ("src/forklift_core/live/real_loop.py", "observe_why"): (
        "call", "request", [(REC, frozenset({"request"}))]),
    ("src/forklift_core/live/real_loop.py",
     "self.recognition.register(msg, self._rec_view(now_ns), self._register_recognised)"): (
        "direct", None, [(REC, frozenset({"register"}))]),
    # map placement (docs/plans/2026-12-17-map-placement.md): place, and a typed pose that goes the same way
    ("src/forklift_core/live/real_loop.py", "self.placement.request(self, msg)"): (
        "direct", None, [("src/forklift_core/live/real_placement.py", frozenset({"request"}))]),
    ("src/forklift_core/live/real_loop.py", "self.placement.register(self, msg['pallet_id'], msg['pose'])"): (
        "direct", None, [("src/forklift_core/live/real_placement.py", frozenset({"request"}))]),
    ("src/forklift_core/live/real_placement.py", "self._drop_with_load(loop, msg)"): (  # plan 2026-12-29-drop-place-moves
        "direct", None, [("src/forklift_core/live/real_placement.py", frozenset({"_drop_with_load"}))]),
    ("src/forklift_core/live/real_placement.py", "why"): (
        "call", "place_pallet", [("src/forklift_core/live/real_placement.py", frozenset({"place_pallet"}))]),
    # map placement D9: the pick height; the lift plan's own reasons are read in the test below
    ("src/forklift_core/live/real_placement.py", "no_height"): (
        "call", "_height_why", [("src/forklift_core/live/real_placement.py", frozenset({"_height_why"}))]),
    ("src/forklift_core/live/real_placement.py", "err.reasons[0]"): ("direct", None, []),
    ("src/forklift_core/live/real_placement.py", "refused"): [  # on the forks, by the gaps (plans 2026-12-17)
        ("call", name, [("src/forklift_core/live/real_placement.py", frozenset({"_on_forks", "_by_gaps", "_truck_stood"}))])
        for name in ("_measured", "_truck_stood")],
    (REC, "out['why']"): ("direct", None, [(REC, frozenset({"_register_locked"}))]),
    (REC, "stale"): [("call", "currency", [(REC, frozenset({"currency"}))]),
                     ("call", "candidate_why", [(REC, frozenset({"candidate_why"}))])],
    (REC, "why"): [("call", "currency", [(REC, frozenset({"currency"}))]),
                   # 10b-3a: C's handoff at the request and at the candidate's check
                   ("call", "_c_request_why", [(REC, frozenset({"_c_request_why"}))]),
                   ("call", "_handoff_why", [(REC, frozenset({"_handoff_why"}))])],
    # Codex 10b-1 round 1: the submit judged at receipt, and an invalid recognition registration's confirmation
    (ARBITER, "admit"): ("call", "submit_admit", [("src/forklift_core/live/real_loop.py",
                                                   frozenset({"_submit_admit"}))]),
    ("src/forklift_core/live/real_loop.py", "invalid"): (
        "call", "registration_why", [(REC, frozenset({"registration_why"}))]),
    (REC, "out_of"): ("call", "range_check_c", [(BD, frozenset({"range_check_c"}))]),
    (BD, "_face_check(pallet_centre(face, deck_depth_m), rng)"): ("direct", None, [(BD, frozenset({"_face_check"}))]),
    (REC, "refused"): ("call", "register", [("src/forklift_core/live/real_loop.py",
                                             frozenset({"_register_recognised"}))]),
    (REC, "rw.recheck(cand, res, view.correction)"): ("direct", None, [(RW, frozenset({"recheck"}))]),
    # bundle 3 (plan 2026-12-05 1): a B candidate's gates on its projected face, and its members' blockage
    (REC, "rw.b_gate(cand, res, view.correction)"): ("direct", None, [(RW, frozenset({"b_gate"}))]),
    (REC, "rw.b_gate(reg.candidate, reg.result, view.correction)"): ("direct", None, [(RW, frozenset({"b_gate"}))]),
    # 10b-3a (Codex impl round 1): C's blockage gate and its frozen rivals judged again
    (REC, "rw.c_gate(cand)"): ("direct", None, [(RW, frozenset({"c_gate"}))]),
    # 10b-3a-ii: the C registration's fork fit, its frozen region and budget
    (REC, "c_why"): ("call", "c_register_why", [(REC, frozenset({"c_register_why"}))]),
    # Codex 3a-ii impl round 1 P2: the same preflight on the row (candidate_why) as at the registration
    (REC, "rw.c_gate(cand) or self.c_why(cand, res, view)"): (
        "direct", None, [(RW, frozenset({"c_gate"})), (REC, frozenset({"c_why"}))]),
    (REC, "first"): ("call", "c_register_why", [(REC, frozenset({"c_register_why"}))]),
    (REC, "self.c_preflight(inputs)"): (
        "direct", None, [("src/forklift_core/live/real_loop.py", frozenset({"_c_region_why"}))]),
    ("src/forklift_core/live/real_loop.py", "c_why"): (
        "call", "_c_region_why", [("src/forklift_core/live/real_loop.py", frozenset({"_c_region_why"}))]),
    (REC, "rw.c_gate(reg.candidate)"): ("direct", None, [(RW, frozenset({"c_gate"}))]),
    (RW, "c_rivals_why(cand, res, correction)"): ("direct", None, [(RW, frozenset({"c_rivals_why"}))]),
    (RW, "why"): ("call", "range_check_c", [(BD, frozenset({"range_check_c"}))]),
    ("src/forklift_core/live/real_loop.py", "done[1]"): (
        "direct", None, [("src/forklift_core/mission/core.py", frozenset({"field_recovery_done"}))]),
    # P4b-2b-3 (executor wiring design §2 item 10): 'recovery done' with a claim -- the core's acceptance, then the
    # record's close; its answer comes later through the arbiter's deferred reply
    ("src/forklift_core/mission/core.py", "why"): (
        "call", "field_recovery_refusal", [("src/forklift_core/mission/core.py", frozenset({"field_recovery_refusal"}))]),
    ("src/forklift_core/live/real_loop.py", "self._record_close_request(msg, now_ns)"): (
        "direct", None, [("src/forklift_core/live/real_loop.py", frozenset({"_record_close_request"}))]),
    ("src/forklift_core/live/real_loop.py", "DEFERRED"): ("direct", None, []),  # not a refusal: answered later
    (ARBITER, "answer"): ("direct", None, [("src/forklift_core/live/real_loop.py", frozenset({"_close_outcome"}))]),
    ("src/forklift_core/live/real_loop.py", "_close_reason(error)"): (
        "direct", None, [("src/forklift_core/live/real_loop.py", frozenset({"_close_reason"}))]),
    (MOCK, "verdict"): ("call", "admit", "ledger"),
    (MOCK, "reason"): [("call", "_valid", [(MOCK, frozenset({"_valid"}))]),
                       ("call", "_teleop_reason", [(MOCK, frozenset({"_teleop_reason"}))])],
}


REASON_ARG = {ARBITER: 2, MOCK: 1}


def parse(rel):
    return ast.parse((ROOT / rel).read_text())


def enclosing(tree):
    """Each node's innermost enclosing function."""
    owner = {}
    for fn in ast.walk(tree):
        if isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
            for node in ast.walk(fn):
                owner[id(node)] = fn  # a nested function walked later overrides: innermost wins
    return owner


def called(value):
    func = value.func if isinstance(value, ast.Call) else None
    return getattr(func, "attr", None) or getattr(func, "id", None)


def assigned_from(fn, name, method):
    """Whether every write to ``name`` in ``fn`` is an assignment from a call to ``method`` (a tuple target's first
    element too). Any other write -- annotated, augmented, walrus, a loop, ``with`` or comprehension target, or a
    later element of a tuple -- counts as unexplained (Codex D3 impl round 2 P2: ``problem: str = "..."`` slipped)."""
    sources = []

    def names_in(target):
        return [n for n in ast.walk(target) if isinstance(n, ast.Name) and n.id == name]

    for node in ast.walk(fn):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    if target.id == name:
                        sources.append(node.value)
                elif names_in(target):
                    elts = list(getattr(target, "elts", []))
                    first = elts[0] if elts else None
                    ok = isinstance(first, ast.Name) and first.id == name and len(names_in(target)) == 1
                    sources.append(node.value if ok else None)
        elif isinstance(node, (ast.AnnAssign, ast.AugAssign)) and names_in(node.target):
            sources.append(None)
        elif isinstance(node, ast.NamedExpr) and node.target.id == name:
            sources.append(None)
        elif isinstance(node, (ast.For, ast.AsyncFor, ast.comprehension)) and names_in(node.target):
            sources.append(None)
        elif isinstance(node, ast.withitem) and node.optional_vars is not None and names_in(node.optional_vars):
            sources.append(None)
        elif isinstance(node, (ast.MatchAs, ast.MatchStar)) and node.name == name:
            sources.append(None)  # a pattern capture (Codex D3 impl round 3 P2)
        elif isinstance(node, ast.MatchMapping) and node.rest == name:
            sources.append(None)
    return bool(sources) and all(v is not None and called(v) == method for v in sources)


def strings(node, rel, fn, unknown, pending):
    if isinstance(node, ast.Constant):
        return set() if node.value is None else {str(node.value)}
    if isinstance(node, ast.IfExp):
        return strings(node.body, rel, fn, unknown, pending) | strings(node.orelse, rel, fn, unknown, pending)
    key = (rel, ast.unparse(node))
    flow = FLOWS.get(key)
    if flow is None:
        unknown.append(key)
        return set()
    for how, method, targets in (flow if isinstance(flow, list) else [flow]):
        if how == "direct" or (isinstance(node, ast.Name) and fn is not None and assigned_from(fn, node.id, method)):
            pending.append(targets)
            return set()
    unknown.append(key)  # the name is not made where any rule says
    return set()


def returns(rel, names, unknown, pending):
    found = set()
    for fn in ast.walk(parse(rel)):
        if isinstance(fn, ast.FunctionDef) and fn.name in names:
            for ret in ast.walk(fn):
                if isinstance(ret, ast.Return) and ret.value is not None:
                    value = ret.value
                    if (isinstance(value, ast.Tuple) and len(value.elts) == 2 and isinstance(value.elts[0], ast.Constant)
                            and isinstance(value.elts[0].value, bool)):
                        # an (ok, reason) answer (B-P2c's StartRelocalizer): only a refusal's reason is a refusal
                        if value.elts[0].value is False:
                            found |= strings(value.elts[1], rel, fn, unknown, pending)
                        continue
                    if isinstance(value, ast.Tuple) and len(value.elts) == 2 and isinstance(value.elts[1], ast.Dict):
                        # a (reason or None, reply fields) answer (5c-1: the real loop's real requests)
                        found |= strings(value.elts[0], rel, fn, unknown, pending)
                        continue
                    found |= strings(value, rel, fn, unknown, pending)
    return found


def replies(rel, tree, unknown, pending):
    """Every reason given to ``_reply``: the live arbiter's third positional argument, ``reason=`` anywhere."""
    found, owner = set(), enclosing(tree)
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "_reply"):
            continue
        if any(isinstance(a, ast.Starred) for a in node.args) or any(k.arg is None for k in node.keywords):
            unknown.append((rel, ast.unparse(node)))  # unpacked arguments are not read (Codex D3 impl round 3 P2)
            continue
        arg = next((k.value for k in node.keywords if k.arg == "reason"), None)
        index = REASON_ARG[rel]  # the live arbiter: _reply(kind, request_id, reason); the fake: _reply(msg, reason)
        if arg is None and len(node.args) > index:
            arg = node.args[index]
        if arg is not None:
            found |= strings(arg, rel, owner.get(id(node)), unknown, pending)
    return found


def vehicle_reasons():
    unknown, pending, found, seen = [], [], set(), set()
    for rel in (ARBITER, MOCK):
        found |= replies(rel, parse(rel), unknown, pending)
    while pending:
        targets = pending.pop()
        if targets == "ledger":
            found |= {"stale", "busy"}  # RequestLedger.admit's refusals
            continue
        for rel, names in targets:
            if (rel, names) not in seen:
                seen.add((rel, names))
                found |= returns(rel, names, unknown, pending)
    return found, unknown


def table():
    source = (ROOT / "console/web/js/profile.js").read_text()
    body = source[source.index("export const REJECT = {"):source.index("};", source.index("export const REJECT"))]
    keys = []
    for m in re.finditer(r'^\s*("(?:[^"\\]|\\.)*"|[A-Za-z_]+)\s*:', body, re.M):
        k = m.group(1)
        keys.append(json.loads(k) if k.startswith('"') else k)
    return keys


def explained(reason, keys):
    return reason in keys or any(k.endswith(":") and reason.startswith(k) for k in keys)


def test_every_reason_a_vehicle_can_refuse_with_has_a_text():
    found, unknown = vehicle_reasons()
    assert not unknown, f"run-time refusal reasons with no rule in FLOWS: {unknown}"
    missing = sorted(r for r in found if not explained(r, table()))
    assert not missing, missing


def test_every_pick_height_refusal_has_a_text():
    source = "".join((ROOT / f"src/forklift_core/{p}").read_text() for p in ("live/real_lift_plan.py", "mission/lift_plan.py"))
    reasons = {f"lift_plan:{r}" for r in re.findall(r'LiftPlanRefused\("(\w+)"', source)}
    reasons |= set(re.findall(r'"((?:lift_plan|precondition):[\w:]+)"', source))
    assert len(reasons) >= 4 and [r for r in reasons if not explained(r, table())] == []


def test_the_scan_reaches_through_the_flows_and_the_fake_vehicle():
    """Codex D3 round 1 P2-3 (not_running, cargo_held) and impl round 1 P3 (the fake vehicle's reasons)."""
    found, _ = vehicle_reasons()
    assert {"not_running", "cargo_held", "already_there", "destination_occupied", "localization_lost", "stale",
            "busy", "no_feedback:rear_axle_speed", "stale_targets", "invalid", "fork_in_pocket", "load_present",
            "resume_failed"} <= found


def test_a_keyword_reason_and_a_name_made_elsewhere_are_caught():
    """Codex D3 impl round 1 P2: reason="novel" passed; so did problem = "novel" returned through _reply."""
    tree = ast.parse("class A:\n"
                     "    def f(self, kind, rid):\n"
                     "        return self._reply(kind, rid, reason='novel_reply')\n"
                     "    def g(self, kind, rid):\n"
                     "        problem = 'novel_flow'\n"
                     "        return self._reply(kind, rid, problem)\n")
    unknown, pending = [], []
    found = replies(ARBITER, tree, unknown, pending)
    assert "novel_reply" in found and not explained("novel_reply", table())
    assert unknown == [(ARBITER, "problem")] and not pending


def test_a_positional_fake_reason_and_an_annotated_rewrite_are_caught():
    """Codex D3 impl round 2 P2: _reply(msg, "novel") on the fake vehicle and problem: str = "novel" after the call."""
    fake = ast.parse("class V:\n    def f(self, msg):\n        return self._reply(msg, 'novel_mock_reply')\n")
    unknown, pending = [], []
    assert "novel_mock_reply" in replies(MOCK, fake, unknown, pending)
    live = ast.parse("class A:\n"
                     "    def g(self, kind, rid, msg):\n"
                     "        problem = self._generation_problem(msg)\n"
                     "        problem: str = 'novel_flow'\n"
                     "        return self._reply(kind, rid, problem)\n")
    unknown, pending = [], []
    replies(ARBITER, live, unknown, pending)
    assert unknown == [(ARBITER, "problem")] and not pending


def test_unpacked_arguments_and_a_pattern_capture_are_caught():
    """Codex D3 impl round 3 P2: **{"reason": ...} and *(...) passed; so did a match capture of the name."""
    tree = ast.parse("class A:\n"
                     "    def f(self, kind, rid):\n"
                     "        return self._reply(kind, rid, **{'reason': 'novel_expanded'})\n"
                     "    def g(self, kind, rid):\n"
                     "        return self._reply(*(kind, rid, 'novel_starred'))\n"
                     "    def h(self, kind, rid, msg):\n"
                     "        problem = self._generation_problem(msg)\n"
                     "        match 'novel_match':\n"
                     "            case problem:\n"
                     "                pass\n"
                     "        return self._reply(kind, rid, problem)\n")
    unknown, pending = [], []
    replies(ARBITER, tree, unknown, pending)
    assert len(unknown) == 3 and (ARBITER, "problem") in unknown and not pending


def close_result_reasons():
    """Reasons ``RealLoop._close_result`` assigns itself after ``_close_outcome`` -- the scan stops at that call."""
    tree = parse("src/forklift_core/live/real_loop.py")
    fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_close_result")
    return {n.value.value for n in ast.walk(fn)
            if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "reason" for t in n.targets)
            and isinstance(n.value, ast.Constant) and isinstance(n.value.value, str)}


def test_the_reasons_the_record_close_sets_after_the_scan_have_texts():
    """P4b-2b-3a Codex round 4 P3: record_closed_core_failed is set after the scanned call, so it is pinned here."""
    found = close_result_reasons()
    assert "record_closed_core_failed" in found, found
    missing = sorted(r for r in found if not explained(r, table()))
    assert not missing, missing


def test_every_condition_that_refuses_the_real_rearm_has_its_own_text():
    src = (ROOT / "src/forklift_core/live/real_autonomy.py").read_text()
    fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == "rearm_refusal")
    said = set()
    for n in ast.walk(fn):
        if isinstance(n, ast.Return) and isinstance(n.value, ast.Constant) and n.value.value is not None:
            said.add(n.value.value)
        elif isinstance(n, ast.Return) and isinstance(n.value, ast.JoinedStr):
            said.add(n.value.values[0].value)  # "permit_", "mcu_", "outstanding_": the value after it is shown as it is
    js = (ROOT / "console/web/js/profile.js").read_text()
    table = js[js.index("export const REARM_REFUSED = {"):]
    shown = set(re.findall(r"^  (\w+):", table[:table.index("\n};")], re.M))
    assert said and said == shown
