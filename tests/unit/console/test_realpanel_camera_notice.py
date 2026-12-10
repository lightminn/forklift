"""console/web/js/realpanel.js, #27: the operating start's D435i reset on the preconditions panel, first of the rows
(user 2026-12-08: the reason on top) -- what was silent, what stayed silent and what that turned off."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="needs Node to run console/web/js")

DRIVER = """
import * as P from "file://%s";
const pre = (camera) => ({t: "real_status", preconditions: {passed: ["C1"], runtime: [], warned: [], camera}});
const out = {};
out.ok = P.preconditionRows(pre({missing: ["g", "a"], still_missing: [], why: null, camera_off: false,
  imu_off: false, recognition_off: false}));
out.part = P.preconditionRows(pre({missing: ["a", "depth"], still_missing: ["a", "depth"], why: null,
  camera_off: false, imu_off: true, recognition_off: true}));
out.colour = P.preconditionRows(pre({missing: ["color"], still_missing: ["color"], why: null, camera_off: false,
  imu_off: false, recognition_off: false}));
out.off = P.preconditionRows(pre({missing: ["g"], still_missing: ["g"], why: "CameraResetFailed: not back",
  camera_off: true, imu_off: true, recognition_off: true}));
out.none = P.preconditionRows(pre(null));
console.log(JSON.stringify(out));
"""


def test_the_camera_reset_row_comes_first_and_names_what_it_turned_off(tmp_path):
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (ROOT / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([NODE, str(script)], capture_output=True, text=True, check=True).stdout)
    assert out["ok"][0] == {"key": "camera", "cls": "warn", "text": "카메라 재설정 1회(첫 표본 없음: 자이로·가속도계) — 정상"}
    assert out["ok"][1]["key"] == "passed"
    part = out["part"][0]
    assert part["cls"] == "blocked" and "아직 없음: 가속도계·깊이" in part["text"]
    assert "IMU 없음(C7 막힘" in part["text"] and "인식 꺼짐" in part["text"]
    assert out["colour"][0]["cls"] == "warn" and "아직 없음: 컬러" in out["colour"][0]["text"]
    off = out["off"][0]
    assert off["cls"] == "blocked" and off["text"].startswith("카메라 꺼짐") and "CameraResetFailed: not back" in off["text"]
    assert [r["key"] for r in out["none"]] == ["passed"]
