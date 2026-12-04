"""console/web/js/realrecognition.js (10b-1, docs/plans/2026-12-04-p8b-real-b-wiring.md 5.4): the recognition group's
decisions -- hidden when off, the candidate table, the candidate-only register request, waiting for the registered pose
and a newer list, the third confirmation line by stage, the submit's serial, the status signature and every observe
state's text."""

from __future__ import annotations

import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
JS = ROOT / "console/web/js/realrecognition.js"
PANEL = ROOT / "console/web/js/realpanel.js"
DRIVER = """
import * as R from "file://%s";
import * as P from "file://%s";
const base = {t: "real_status", session_epoch: 3, register_serial: 4, targets_revision: 7};
const rec = {enabled: true, approved: true, observe_only: false,
  observe: {observe_id: 2, stage: "B", pallet_id: "P1", stop_id: ["s", 1], n: 10, have: 4, status: "observing"},
  candidates: [{candidate_id: "B5", stage: "B", pallet_id: "P1", face_map: [2.0, 0.5, 0.0], face: 42,
                identity: "confirmed_shape", votes: 9, registrable: true, why: null, expires_in_s: 42.2,
                stop_id: ["s", 1]},
               {candidate_id: "B6", stage: "B", pallet_id: "P1", face_map: [2.1, 0.5, 0.0], face: 42,
                identity: "confirmed_shape", votes: 3, registrable: false, why: "stop_changed", expires_in_s: 1,
                stop_id: ["s", 1]}],
  registration: {pallet_id: "P1", stage: "B", candidate_id: "B5", register_serial: 4, targets_revision: 7,
                 scope: "approach", valid: true, why: null}};
const st = {...base, recognition: rec};
const out = {};
out.off = [R.recognitionOf({...base, recognition: null}), R.observeText({...base, recognition: null}),
           R.candidateRows({...base, recognition: null}), R.recognitionSig({...base, recognition: null})];
out.observe = R.observeText(st);
out.notice = [R.observeOnlyNotice(st), R.observeOnlyNotice({...base, recognition: {...rec, observe_only: true}})];
out.rows = R.candidateRows(st, (r) => `T:${r}`);
out.fields = R.candidateRegisterFields("P1", "B5");
const ack = {t: "ack", targets_revision: 7, register_serial: 4, stage: "B", scope: "approach", candidate_id: "B5"};
const reg = R.recognitionRegistered(ack, 3, "P1");
out.reg = reg;
out.regBad = R.recognitionRegistered({t: "reject"}, 3, "P1");
const tg = (rev, pose) => ({targets_revision: rev, pallets: [{pallet_id: "P1", pose}]});
out.pose = [R.registeredPose(reg, null), R.registeredPose(reg, tg(6, null)),
            R.registeredPose(reg, tg(7, {x_m: 2.15, y_m: 0.5, yaw_rad: 0.0})), R.registeredPose(reg, tg(8, null))];
out.current = [R.recognitionCurrent(reg, st),
               R.recognitionCurrent(reg, {...st, recognition: {...rec, registration: {...rec.registration,
                 register_serial: 5}}}),
               R.recognitionCurrent(reg, {...st, session_epoch: 4})];
out.third = [R.thirdLine("A", "P1"), R.thirdLine("B", "P1"), R.thirdLine("C", "P1")];
out.texts = [P.palletConfirmTexts(st)[2], P.palletConfirmTexts(st, reg)[2], P.palletConfirmTexts(st, {stage: "C",
  pallet: "P1"})[2], P.palletConfirmTexts(st).length, P.palletConfirmTexts(st, reg).length];
out.submit = [R.submitFields(reg, "P1", "D1", 7), R.submitFields({session_epoch: 3, stage: undefined}, "P1", "D1", 7)];
const sig = P.statusSig(st);
out.sig = [sig === P.statusSig(JSON.parse(JSON.stringify(st))),
           sig !== P.statusSig({...st, recognition: {...rec, observe: {...rec.observe, observe_id: 3}}}),
           sig !== P.statusSig({...st, recognition: {...rec, candidates: rec.candidates.slice(0, 1)}}),
           sig !== P.statusSig({...st, recognition: {...rec, registration: {...rec.registration, register_serial: 9}}})];
out.observeKeys = Object.keys(R.OBSERVE_TEXT);
out.regWhy = [R.registrationWhy(st), R.registrationWhy({...st, recognition: {...rec, registration: {
  ...rec.registration, valid: false, why: "camera_changed"}}}), R.registrationWhy({...base, recognition: null})];
out.candText = R.observeText({...st, recognition: {...rec, observe: {...rec.observe, status: "candidate"}}});
console.log(JSON.stringify(out));
"""


@pytest.fixture(scope="module")
def out():
    if NODE is None:
        pytest.skip("node not installed")
    r = subprocess.run([NODE, "--input-type=module", "-e", DRIVER % (JS, PANEL)], capture_output=True, text=True,
                       timeout=60, check=False)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_off_hides_the_group(out):
    assert out["off"] == [None, "", [], None]


def test_observe_line_and_observe_only_notice(out):
    assert out["observe"] == "관측 #2 · P1 · 프레임을 모으는 중 (4/10)"
    assert out["notice"] == ["", "관측만 — 인식 승인 전이라 등록·구동은 막혀 있음"]


def test_candidate_table(out):
    a, b = out["rows"]
    assert a["id"] == "B5" and a["registrable"] and a["why"] == "" and a["where"] == "(2.00, 0.50) m · 0.0°"
    assert a["votes"] == 9 and a["expires"] == "42 s"
    assert not b["registrable"] and b["why"] == "T:stop_changed"


def test_register_sends_the_candidate_only_and_waits_for_the_pose(out):
    assert out["fields"] == {"pallet_id": "P1", "candidate_id": "B5"}  # no pose key (plan 3.2)
    assert out["reg"] == {"session_epoch": 3, "revision": 7, "pallet": "P1", "serial": 4, "stage": "B",
                          "scope": "approach", "candidate_id": "B5", "pose": None}
    assert out["regBad"] is None
    # no targets / an older list: wait; that revision: the pose; a newer one first: register again
    assert out["pose"] == ["wait", "wait", [2.15, 0.5, 0.0], "changed"]


def test_the_registration_is_compared_with_the_vehicles(out):
    assert out["current"] == [True, False, False]


def test_the_third_line_by_stage(out):
    a, b, c = out["third"]
    assert a == "팔레트 윗면과 등록 사각형 안에 다른 물체 없음"
    assert b.startswith("팔레트 P1 가 화면의 후보 자리에 있고") and "B 관측부터 삽입이 끝날 때까지" in b
    assert c.startswith("팔레트 P1 가 화면의 C 후보 자리에 있고, ") and a in c and c.endswith("아무도 건드리지 않았음")
    texts = out["texts"]
    assert texts[0] == a and texts[1] == b and texts[2] == c and texts[3] == texts[4] == 6


def test_a_recognition_submit_carries_its_serial(out):
    assert out["submit"][0] == {"pallet_id": "P1", "destination_id": "D1", "targets_revision": 7, "register_serial": 4}
    assert "register_serial" not in out["submit"][1]


def test_the_status_signature_holds_the_recognition_group(out):
    assert out["sig"] == [True, True, True, True]


def test_every_observe_state_has_a_text(out):
    """Plan 3.5: every status the loop can put in real_status.recognition.observe.status."""
    src = (ROOT / "src/forklift_core/live/real_recognition.py").read_text()
    made = set(re.findall(r'_end\("([a-z_]+)"', src)) | {"observing", "computing"}
    made |= set(re.findall(r'discard\("([a-z_]+)"', src))  # an open observation dropped (round 1 P2-5)
    made |= set(re.findall(r'discard\("([a-z_]+)"', (ROOT / "src/forklift_core/live/real_loop.py").read_text()))
    made.discard("observe_again")  # the pallet's own candidates only: never an observation's end
    from forklift_core.live import recognition_worker as rw  # noqa: F401 -- the worker's result statuses
    results = {"candidate", "several", "none", "b_unresolved", "b_distance_out", "c_result", "c_unresolved",
               "c_ambiguous", "stop_changed", "relocalized", "mount_changed", "correction_moved", "range_changed",
               "outside_recognition_range", "face_direction", "range_revision_changed"}
    assert made | results <= set(out["observeKeys"])


def test_an_invalid_registration_blocks_the_confirmation_and_the_submit(out):
    """Codex 10b-1 round 1 P2-3: the vehicle's valid flag is read; P2-6: a result line never promises registration."""
    assert out["regWhy"] == [None, "camera_changed", None]
    assert "등록할 수" not in out["candText"]
