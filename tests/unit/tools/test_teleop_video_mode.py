"""Teleop console (e) design 2 (docs/plans/2026-12-07-teleop-video-mode.md): one video switch, computed once at the
bridge's start, read by both the page (the welcome's teleop_video) and the vehicle (ArbiterConfig.video_enabled) --
on only with a camera display, a colour delay bound with its basis that applies to the opened profile, and a bound
of 0.25 s or less."""

from __future__ import annotations

import copy
import io
import sys
from pathlib import Path

import pytest
import yaml

from forklift_core.plant.record_writer import InlineRecord
from forklift_core.sensors import camera_owner_cfg as coc

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import teleop_bridge as tb  # noqa: E402

PROFILE = "a" * 64


def owner(bound=None, *, applies=PROFILE, basis="measured"):
    raw = yaml.safe_load((REPO / "config" / "real" / "camera_owner.yaml").read_text(encoding="utf-8"))
    raw = copy.deepcopy(raw)
    t = raw["color"]["timing"]
    if bound is not None:
        t.update(delay_bound_s=bound, basis=basis, measured=basis == "measured",
                 applies_to={"profile_sha256": applies})
        if basis == "engineering":
            t.update(decision_id="lead-2026-12-07", basis_doc="docs/plans/2026-12-07-teleop-video-mode.md")
    return coc.camera_owner_from(raw)


def test_video_is_off_without_a_camera_display():
    bound, why = tb.video_switch(False, owner(0.12), PROFILE, 0.5)
    assert bound is None
    # Codex impl r1 P2-2: an unapprovable fingerprint (unknown SDK, host, image or device) never turns video on
    bound2, why2 = tb.video_switch(True, owner(0.12), PROFILE, 0.5, approvable=False)
    assert bound2 is None and "지문 미확인" in why2
    assert bound is None and "카메라" in why


def test_video_is_off_while_the_colour_delay_is_unmeasured():
    bound, why = tb.video_switch(True, owner(None), PROFILE, 0.5)
    assert bound is None and why == "영상 조종 꺼짐(카메라 지연 미측정) — 컬러 보기만"
    bound, why = tb.video_switch(True, None, PROFILE, 0.5)  # an older checkout without the file
    assert bound is None and why == "영상 조종 꺼짐(카메라 지연 미측정) — 컬러 보기만"


def test_video_is_off_when_the_bound_was_taken_on_another_profile():
    bound, why = tb.video_switch(True, owner(0.12, applies="b" * 64), PROFILE, 0.5)
    assert bound is None and "컬러 보기만" in why
    bound, _ = tb.video_switch(True, owner(0.12), None, 0.5)  # no opened profile
    assert bound is None


def test_video_is_off_when_the_bound_leaves_no_room_to_drive():
    bound, why = tb.video_switch(True, owner(0.26), PROFILE, 0.5)
    assert bound is None and "0.26" in why
    bound, why = tb.video_switch(True, owner(0.25), PROFILE, 0.5)  # 0.5 - 0.25 is the edge, still on
    assert bound == pytest.approx(0.25) and why is None


@pytest.mark.parametrize("basis", ["measured", "engineering"])
def test_video_is_on_with_a_bound_and_its_basis(basis):
    bound, why = tb.video_switch(True, owner(0.12, basis=basis), PROFILE, 0.5)
    assert bound == pytest.approx(0.12) and why is None


def test_the_welcome_declares_the_switch_and_its_reason():
    off = tb.welcome(7, video_off="영상 조종 꺼짐(카메라 지연 미측정) — 컬러 보기만")["capabilities"]
    assert off["teleop_video"] is False and off["teleop_video_off"].startswith("영상 조종 꺼짐")
    on = tb.welcome(7, video_off=None)["capabilities"]
    assert on["teleop_video"] is True and "teleop_video_off" not in on
    assert tb.welcome(7)["capabilities"]["teleop_video"] is False  # off unless the bridge says otherwise


class NoDevice:
    def receive(self, host, now_ns):
        return []

    def transmit(self, host, now_ns):
        return []


def test_the_bridge_gives_the_arbiter_and_the_welcome_the_same_switch():
    b = tb.Bridge(NoDevice(), safety_watch=False, record=InlineRecord(io.StringIO()))
    assert b.arbiter.config.video_enabled is False  # the real bridge passes it explicitly: off until set
    assert b.video_off == tb.VIDEO_OFF_UNMEASURED
    b.set_video(0.12, None)
    assert b.arbiter.config.video_enabled is True and b.video_off is None
    assert b.arbiter.config.camera_latency_bound_s == pytest.approx(0.12)
    assert tb.welcome(b.epoch, video_off=b.video_off)["capabilities"]["teleop_video"] is True
    b.set_video(None, "영상 조종 꺼짐(카메라 화면 없음)")
    assert b.arbiter.config.video_enabled is False
    assert tb.welcome(b.epoch, video_off=b.video_off)["capabilities"]["teleop_video_off"] == "영상 조종 꺼짐(카메라 화면 없음)"


def test_the_cli_sets_the_switch_before_the_console_starts():
    src = (REPO / "tools" / "teleop_bridge.py").read_text(encoding="utf-8")
    assert src.index("bridge.set_video(video_bound, video_why)") < src.index("server = LiveServer(")
    assert "video_off=bridge.video_off" in src


def test_video_stops_and_refusals_are_recorded_and_counted():
    b = tb.Bridge(NoDevice(), safety_watch=False, record=InlineRecord(io.StringIO()))
    a = b.arbiter
    a.events.append({"t": 1.0, "event": "disarm", "reason": "stale_video"})
    a.events.append({"t": 1.0, "event": "disarm", "reason": "operator"})
    a.events.append({"t": 2.0, "event": "latch_released", "reason": "stale_video"})
    rows = b._video_rows(2_000_000_000, {"video_brake": True})
    assert [r["event"] for r in rows] == ["disarm", "latch_released", "mcu_expiry"]
    assert b._video_rows(2_020_000_000, {}) == []  # its own index: each event once
    a.video_off_refused = 3
    (row,) = b._video_rows(2_040_000_000, {})
    assert row == {"t": "video", "event": "video_off", "count": 3, "t_mono": 2.04}
    a.video_off_refused = 9
    assert b._video_rows(2_500_000_000, {}) == []  # at most one refusal row a second
    (row,) = b._video_rows(3_100_000_000, {})
    assert row["count"] == 6
    s = b.video_summary()
    assert s["video_disarms"] == 1 and s["mcu_expiries"] == 1 and s["video_off_refused"] == 9
    assert s["frames_registered"] == 0 and s["video_on"] is False


def test_the_rows_are_written_after_the_transmit():
    src = (REPO / "tools" / "teleop_bridge.py").read_text(encoding="utf-8")
    body = src[src.index("    def cycle(self, now_ns: int) -> dict:"):]
    assert body.index("events += self.dev.transmit(self.host, now_ns)") < body.index("self._video_rows(now_ns, rec)")


def test_the_arbiter_counts_video_off_refusals():
    from forklift_core.safety.arbiter import Arbiter, ArbiterConfig

    assert Arbiter(1, ArbiterConfig(video_enabled=False), lambda: "t").video_off_refused == 0
    src = (REPO / "src" / "forklift_core" / "safety" / "arbiter.py").read_text(encoding="utf-8")
    i = src.index('if mode == "video" and not self.config.video_enabled:')
    assert "self.video_off_refused += 1" in src[i:i + 200]
