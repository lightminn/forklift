"""Why the truck is stopped, faulted or not arming, in words for the teleop console's top line (lead 2026-12-08: the
user had to ask every time; the fixed start guidance took the top line instead).

``why_view`` is display only: it decides nothing. Codes it does not know are shown as they are.
"""

from __future__ import annotations

from forklift_core.mcu_link.messages import PART_FAULTS, FaultFlag, Mode, RejectReason

CLEAR = "결함 지우기"
RESET = "보드 리셋(전원 껐다 켜기)"
REARM = "다시 무장"

# bit -> (Korean name, what to do)
FAULT_TEXT: dict[str, tuple[str, str]] = {
    "ESTOP_INPUT": ("비상정지 눌림", f"비상정지를 풀고 {CLEAR}"),
    "COMMAND_TIMEOUT": ("보드 명령 시간 초과(조종 명령이 늦게 옴)", f"{REARM} · 잦으면 Wi-Fi 확인"),
    "DRIVER_FAULT_L": ("왼쪽 바퀴 드라이버 결함", CLEAR),
    "DRIVER_FAULT_R": ("오른쪽 바퀴 드라이버 결함", CLEAR),
    "DRIVER_FAULT_M": ("조향 드라이버 결함", CLEAR),
    "DRIVER_FAULT_H": ("승강 드라이버 결함", CLEAR),
    "STEER_SENSOR_INVALID": ("조향 센서(KTH) 무효", "DEGRADE 면 조향을 끊고 계속 · 배선 확인"),
    "LIFT_SENSOR_INVALID": ("승강 센서(KTH) 무효", "DEGRADE 면 승강을 끊고 계속 · 배선 확인"),
    "OVERCURRENT_L": ("왼쪽 바퀴 모터 과전류", CLEAR),
    "OVERCURRENT_R": ("오른쪽 바퀴 모터 과전류", CLEAR),
    "OVERCURRENT_M": ("조향 모터 과전류", CLEAR),
    "OVERCURRENT_H": ("승강 모터 과전류", CLEAR),
    "DRIVER_NOT_READY": ("드라이버 준비 안 됨(모터 전원?)", f"배터리·주전원 확인 뒤 {CLEAR}"),
    "STEER_OUT_OF_RANGE": ("조향 범위 밖", f"바퀴를 가운데 쪽으로 돌린 뒤 {CLEAR}"),
    "LIFT_OUT_OF_RANGE": ("승강 범위 밖", f"포크를 범위 안으로 옮긴 뒤 {CLEAR}"),
    "CYCLE_OVERRUN": ("보드 제어 주기 초과", f"{CLEAR} · 반복되면 {RESET}"),
    "CURRENT_SENSE_INVALID": ("전류 측정 무효", RESET),
    "ENCODER_GAP": ("바퀴 엔코더 읽기 끊김", f"{CLEAR} · 배선 확인"),
    "ENCODER_STUCK_L": ("왼쪽 바퀴 엔코더 멈춤", f"{CLEAR} · 배선 확인"),
    "ENCODER_STUCK_R": ("오른쪽 바퀴 엔코더 멈춤", f"{CLEAR} · 배선 확인"),
    "ENCODER_POLARITY_L": ("왼쪽 바퀴 엔코더 방향 반대", f"{CLEAR} · 배선·부호 확인"),
    "ENCODER_POLARITY_R": ("오른쪽 바퀴 엔코더 방향 반대", f"{CLEAR} · 배선·부호 확인"),
    "ENCODER_JUMP_L": ("왼쪽 바퀴 엔코더 값 튐", f"{CLEAR} · 배선 확인"),
    "ENCODER_JUMP_R": ("오른쪽 바퀴 엔코더 값 튐", f"{CLEAR} · 배선 확인"),
    "COMMISSION_TIME_LIMIT": ("시운전 시간 상한", REARM),
}

# the bridge's and the arbiter's stop reasons (prefix before ':' when there is one)
STOP_TEXT: dict[str, str] = {
    # what the scans say of the way ahead (real_teleop.OBSTACLE_REASONS)
    "occupied": "가는 길에 물체가 있음",
    "edge": "가는 길이 살핀 넓이를 벗어남",
    "unknown": "가는 길에 아직 못 본 곳이 있음",
    "limit": "가는 길을 끝까지 살피지 못함",
    "motion_uncovered": "스캔 사이의 움직임을 재지 못함",
    "moving_fast": "빨리 움직여 스캔을 쓰지 못함",
    "turning_fast": "빨리 돌아 스캔을 쓰지 못함",
    "mcu_stopping": "보드가 스스로 멈춤",
    "mcu_fault": "보드 고장",
    "mcu_estop": "비상정지",
    "mcu_boot": "보드 재시작·드라이버 준비 중",
    "mcu_disarmed": "보드가 무장 해제됨",
    "mcu_link": "보드 연결 끊김",
    "mcu_arm_refused": "보드가 무장을 거부",
    "steering_invalid": "조향 측정 무효",
    "speed_invalid": "속도 측정 무효",
    "wheel_held": "바퀴가 안 돌아가 다른 길을 찾는 중",
    "wheel_stalled": "바퀴가 안 돌아감 · 걸린 것이 있는지 보세요",
    "overspeed": "속도 초과",
    "loop_slow": "브리지 주기가 느림",
    "clock_rate": "보드 시계 비율이 벗어남",
    "port_refused": "명령 변환 거부",
    "port_dropped": "명령을 보내지 못함",
    "port_blocked": "보드로 나가는 길이 막혀 명령을 보내지 못함",
    "video_brake_stale_video": "영상이 늦어 정지",
    "video_brake_link": "영상이 늦어 감속하던 중 보드 연결이 끊김",
    "video_brake_generation": "영상이 늦어 감속하던 중 보드가 다시 시작하거나 무장이 바뀜",
    "video_brake_fault": "영상이 늦어 감속하던 중 보드 결함",
    "video_brake_stop": "영상이 늦어 감속하던 중 정지",
    "video_brake_arbiter": "영상이 늦어 감속하던 중 운전 모드가 바뀜",
    "video_brake_mode": "영상이 늦어 감속하던 중 보드 상태가 바뀜",
    "video_brake_timeout": "영상이 늦어 감속했지만 제때 멈추지 못함",
    "escape": "벽 앞 탈출 보조 정지",
    "stop": "STOP 버튼",
    "expired": "조종 명령 만료(통신 지연)",
    "stale_video": "영상이 늦음",
    "lease_lost": "조종 권한을 잃음",
    "lease_expired": "조종 권한 만료",
    "operator_lost": "조종 화면의 신호가 5분 동안 돌아오지 않았거나 다른 화면이 조종권을 받음",
    "no_feedback": "차량 상태가 끊김",
    "not_stopped": "멈춤 확인 실패",
    "fault_clear": "결함 지우기 — 보드 재시작 뒤 새로 무장",
    # drive to a spot (goto_session)
    "goto_watch_lost": "이동을 누른 화면의 감시 신호가 끊김",
    "goto_page_gone": "이동을 누른 화면의 연결이 끊김",
    "goto_time_over": "30분을 기다려도 지켜보는 화면이 돌아오지 않음",
    "goto_client_gone": "이동 클라이언트가 끊김",
    # the safety watch (safety_watch.yaml)
    "watch_imu_gap": "기울기 센서 값이 끊김",
    "watch_imu_stale": "기울기 센서 값이 늦음",
    "watch_imu_moved": "기울기 센서 자세가 바뀜",
    "watch_tilt": "차가 기울어짐",
    "watch_current": "모터 전류가 한계를 넘음",
    "watch_wheel": "바퀴가 명령한 속도로 돌지 않음",
}

# the pauses a lost link (either way) is behind: what the top line says when the truck goes on
LINK_PAUSES = frozenset({"mcu_link", "mcu_stopping", "mcu_disarmed", "port_dropped", "port_blocked", "expired", "no_feedback",
                         "goto_watch_lost", "goto_page_gone"})

# a hand drive a passing silence ended (``hand_back.HandBack``)
HAND_PAUSES = {"hand_back": "연결이 돌아와 다시 준비하는 중",
               "hand_away": "조종하던 화면의 연결이 끊겨 서 있습니다 · 돌아오면 스스로 이어 갑니다",
               "hand_press": "연결이 10초 넘게 끊겨 서 있습니다 · 조종하던 화면에서 [이어 가기]를 누르세요"}

# who pressed STOP ("stop:<source>")
STOP_SOURCE: dict[str, str] = {
    "console": "화면",
    "key": "키보드",
    "gamepad": "게임패드",
    "goto_cancel": "이동 취소",
    "goto_state_lost": "이동 중 차량 상태가 끊겨 스스로 누름",
    "bench": "벤치 화면",
}

# what became of a CLEAR_FAULTS: the bridge's own outcomes, then the board's refusals (contract 3.2)
CLEAR_OUTCOME_TEXT: dict[str, str] = {
    "NOT_SENT": "결함 지우기가 보드로 나가지 못함 — 다시 누르세요",
    "TAKEN": "보드가 결함 지우기를 받았지만 다시 고장(드라이버 재초기화 실패 등) — 위 결함부터 확인",
    "UNANSWERED": "결함 지우기에 보드 응답이 확인되지 않음 — 다시 누르세요",
}
CLEAR_REFUSED_TEXT: dict[str, str] = {
    "SENSOR_INVALID": "센서 조건(KTH 범위 밖 또는 전류 측정 무효; f296d7d5d 이전 펌웨어는 KTH 무효도 거부)",
    "ESTOP_ACTIVE": "비상정지 입력이 눌려 있음",
    "BOOT_MISMATCH": "보드가 그사이 재시작됨 — 다시 누르세요",
}

ARM_WAIT_TEXT: dict[str, str] = {
    "no_state": "보드 상태가 오지 않음 — USB·전원 확인",
    "clock_rate": f"보드 시계 비율이 벗어남 — {RESET}",
    "clock_rate_unverified": "보드 시계 확인 중",
    "mcu_fault": f"보드 고장 — {CLEAR}",
    "mcu_estop": "비상정지 — 풀고 결함 지우기",
    "mcu_boot": "보드 드라이버 준비 중",
    "mcu_stopping": "보드가 멈추는 중",
    "mcu_armed": "이전 무장이 아직 끝나지 않음",
    "older_drive_may_act": "이전 명령이 끝나기를 기다림",
    "not_standing": "차가 멈추기를 기다림",
    "state_unknown": "보드 상태 모름",
    # the console hub's hand-over (plan 2026-12-10-console-hub 3): the previous mode's stop is checked here first
    "handover:no_state": "이전 모드 정지 확인 대기 — 보드 상태가 오지 않음",
    "handover:waiting_disarmed": "이전 모드 정지 확인 대기 — 보드가 DISARMED 가 되기를 기다림",
    "handover:standing": "이전 모드 정지 확인 중 — 바퀴 정지",
    "handover:no_wheel_measurement": "이전 모드 정지 확인 중 — 바퀴 측정 없음, DISARMED 유지로 대신함",
}


# lead 2026-12-11 (plan 2026-12-11-fw-minimal-stops row 13): an image built after that plan keeps driving with its
# current sense invalid -- its own overcurrent judgement pauses and only the driver chips' own protection (nFAULT) is
# left; the top line always says so, after whatever else it shows
CURRENT_WATCH_OFF = "전류 감시 꺼짐(칩 보호만)"


# a plain (not DEGRADE) arming's parts a newer image switched off by itself; a DEGRADE session shows them in its parts
# panel (Codex impl r1 #5)
PART_OFF_TEXT: dict[str, str] = {
    "STEER_SENSOR_INVALID": "조향 꺼짐(센서 무효)",
    "LIFT_SENSOR_INVALID": "승강 꺼짐(센서 무효)",
    "LIFT_OUT_OF_RANGE": "승강 끝 — 바깥쪽 출력 0",
    "ENCODER_JUMP_L": "왼쪽 바퀴 개루프(엔코더 값 튐)",
    "ENCODER_JUMP_R": "오른쪽 바퀴 개루프(엔코더 값 튐)",
    "ENCODER_STUCK_L": "왼쪽 바퀴 개루프(엔코더 멈춤)",
    "ENCODER_STUCK_R": "오른쪽 바퀴 개루프(엔코더 멈춤)",
    "ENCODER_POLARITY_L": "왼쪽 바퀴 개루프(엔코더 방향 반대)",
    "ENCODER_POLARITY_R": "오른쪽 바퀴 개루프(엔코더 방향 반대)",
}


def _part_notes(mcu_mode, fault_flags: int, degrade: bool) -> list[str]:
    """What the top line adds outside FAULT/ESTOP: the current watch off (lead 2026-12-11, always), and in a plain
    arming the parts switched off."""
    if mcu_mode in (None, Mode.FAULT, Mode.ESTOP):
        return []
    notes = [CURRENT_WATCH_OFF] if fault_flags & FaultFlag.CURRENT_SENSE_INVALID else []
    if not degrade and mcu_mode in (Mode.ARMED, Mode.STOPPING):
        notes += [t for n, t in PART_OFF_TEXT.items() if fault_flags & FaultFlag[n]]
    return notes


def fault_names(flags: int, degrade: bool = False) -> list[str]:
    """The set bits, the stopping ones first. In DEGRADE a KTH the arming cut is left out when anything else is set
    (it is on for the whole session)."""
    names = [f.name for f in FaultFlag if flags & f]
    if degrade:
        rest = [n for n in names if not FaultFlag[n] & PART_FAULTS]
        if rest:
            names = rest
    return names


def fault_line(names: list[str]) -> str:
    return " · ".join(f"{FAULT_TEXT.get(n, (n, ''))[0]}({n})" for n in names)


def _actions(names: list[str]) -> list[str]:
    out: list[str] = []
    for n in names:
        a = FAULT_TEXT.get(n, (n, ""))[1]
        if a and a not in out:
            out.append(a)
    return out


def stop_text(reason: str) -> str:
    if reason in STOP_TEXT:
        return STOP_TEXT[reason]
    head = reason.split(":", 1)[0]
    if head in STOP_TEXT:
        detail = reason.split(":", 1)[1]
        return f"{STOP_TEXT[head]}({STOP_SOURCE.get(detail, detail) if head == 'stop' else detail})"
    return reason


CLEAR_JUDGE_NS = 100_000_000


def clear_answer(st, rx_ns: int | None, sent_ns: int | None, seq: int | None, dropped_seq: int | None, *,
                 disarms_after: bool = False) -> str | None:
    """What became of a CLEAR_FAULTS, for the top line (Codex r2/r3 P2: a time alone proves no answer). ``st``, ``rx_ns``: the
    newest STATE and when it came; ``sent_ns``, ``seq``: the clear's queueing; ``dropped_seq``: the newest one dropped unsent.
    NOT_SENT -- dropped from the queue before the write (a DISARM drops a queued CLEAR_FAULTS);
    TAKEN -- the board accepted it (its last_rx_seq reached the clear's seq with no refusal: drive.c sets both) and
    is in FAULT again, e.g. the driver re-initialisation failed;
    the refusal's name -- a STATE read at least 100 ms after it shows a refusal and the seq not reached;
    UNANSWERED -- 100 ms later neither. ``disarms_after``: DISARMs went out behind it and nothing else, and those move
    last_rx_seq in a FAULT too; a clear taken leaves no refusal standing, so one that stands is the answer.
    None: no clear in this FAULT episode, or too early."""
    if st is None or sent_ns is None:
        return None
    if seq is not None and dropped_seq == seq:
        return "NOT_SENT"
    if rx_ns is None or rx_ns < sent_ns + CLEAR_JUDGE_NS:
        return None
    reached = seq is not None and ((int(st.last_rx_seq) - seq) & 0xFFFF) < 0x8000
    if reached and st.reject_reason == RejectReason.NONE:
        return "TAKEN"
    if st.reject_reason != RejectReason.NONE and (disarms_after or not reached):
        return st.reject_reason.name
    return "UNANSWERED"


def why_view(*, mcu_mode: Mode | None, fault_flags: int, mode: str, stop: tuple[str, int] | None,
             arm_wait: str | None, clock_progress: tuple[float, float] | None = None,
             degrade: bool = False, clear_answer: str | None = None,
             advisory: str | None = None, handover: dict | None = None,
             pause: tuple[str, str] | None = None) -> dict | None:
    """The top line: ``{"tone": "bad" | "wait", "text": str, "faults": [bit names], "clear": bool}`` or None.

    Order: the board faulted or in e-stop (CLEAR offered), then the console stopped (with the board's bits at the
    stop when the board stopped itself), then a stop that lifts by itself (``pause``: its reason and "auto" -- the client
    driving arms again --, "press" ([이어 가기]), "hand" or "resumed", just after it went on), then what keeps the arming waiting, then an obstacle the DEGRADE session only
    shows (``advisory``: the truck is not stopped for it, user 2026-12-08). A current sense the board reports invalid
    outside FAULT/ESTOP adds ``CURRENT_WATCH_OFF`` to the line, or is the line itself (lead 2026-12-11)."""
    out = _why_line(mcu_mode=mcu_mode, fault_flags=fault_flags, mode=mode, stop=stop, arm_wait=arm_wait,
                    clock_progress=clock_progress, degrade=degrade, clear_answer=clear_answer, advisory=advisory,
                    handover=handover, pause=pause)
    notes = _part_notes(mcu_mode, fault_flags, degrade)
    if not notes:
        return out
    if out is None:
        return {"tone": "wait", "text": " · ".join(notes), "faults": [], "clear": False}
    return {**out, "text": f"{out['text']} · {' · '.join(notes)}"}


def _why_line(*, mcu_mode, fault_flags, mode, stop, arm_wait, clock_progress, degrade, clear_answer, advisory,
              handover, pause=None) -> dict | None:
    if mcu_mode in (Mode.FAULT, Mode.ESTOP):
        names = fault_names(fault_flags, degrade)
        head = "비상정지" if mcu_mode == Mode.ESTOP else "고장"
        acts = _actions(names) or [CLEAR]
        text = f"{head}: {fault_line(names) or '결함 비트 없음'} — {' · '.join(acts)}"
        if clear_answer in CLEAR_OUTCOME_TEXT:
            text += f" · {CLEAR_OUTCOME_TEXT[clear_answer]}"
        elif clear_answer is not None:
            text += f" · 보드가 결함 지우기를 거부: {CLEAR_REFUSED_TEXT.get(clear_answer, clear_answer)}({clear_answer})"
        return {"tone": "bad", "text": text, "faults": names, "clear": True}
    if mode == "STOPPED" and stop is not None:
        reason, flags = stop
        text = f"정지: {stop_text(reason)}"
        names: list[str] = []
        if reason.startswith("mcu_"):
            names = fault_names(flags, degrade)
            if names:
                text += f" — {fault_line(names)}"
        acts = _actions(names)
        text += f" — {' · '.join(acts) if acts else REARM}"
        return {"tone": "bad", "text": text, "faults": names, "clear": False}
    if pause is not None:
        why, how = pause
        if how in HAND_PAUSES:
            return {"tone": "wait", "text": HAND_PAUSES[how], "faults": [], "clear": False}
        if how == "resumed":
            text = "통신이 돌아와 다시 출발합니다" if why.split(":", 1)[0] in LINK_PAUSES else "다시 출발합니다"
            return {"tone": "ok", "text": f"{text} (멈췄던 까닭: {stop_text(why)})", "faults": [], "clear": False}
        then = {"auto": "풀리면 스스로 이어 갑니다", "press": "주변을 보고 [이어 가기]를 누르세요"}.get(how, "무장하면 이어 갑니다")
        return {"tone": "wait", "text": f"잠깐 멈춤: {stop_text(why)} — {then}", "faults": [], "clear": False}
    if arm_wait is not None:
        w = ARM_WAIT_TEXT.get(arm_wait, arm_wait)
        if arm_wait == "clock_rate_unverified" and clock_progress is not None:
            w += f" {clock_progress[0]:.0f}/{max(clock_progress[1], clock_progress[0]):.0f} s"
        if arm_wait.startswith("handover:") and handover is not None:
            w += f" {handover['stand_s']:.1f}/{handover['need_s']:.1f} s"
            if handover.get("wheel_faults"):
                w += f" ({', '.join(handover['wheel_faults'])})"
        return {"tone": "wait", "text": f"무장 대기: {w}", "faults": [], "clear": False}
    if advisory is not None:
        return {"tone": "wait", "text": f"장애물 있음(사람 판단) — {stop_text(advisory)}", "faults": [], "clear": False}
    return None


__all__ = ["ARM_WAIT_TEXT", "CLEAR_JUDGE_NS", "CLEAR_OUTCOME_TEXT", "CLEAR_REFUSED_TEXT", "CURRENT_WATCH_OFF", "FAULT_TEXT", "PART_OFF_TEXT", "STOP_TEXT", "fault_line", "clear_answer", "fault_names", "stop_text", "why_view"]
