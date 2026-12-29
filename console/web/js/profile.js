// What this connection can do (welcome.capabilities, contract 3) and whether the
// picture on screen is still current. Display rules only; the vehicle decides.

// control: false is the monitor-only profile (gateway C2a): nothing on this page acts,
// STOP included.
export function controlProfile(capabilities) {
  if (!capabilities) return { control: false, mission: false, teleop: false, lift: false };
  const control = capabilities.control !== false;
  return {
    control,
    mission: control && capabilities.mission === true,
    teleop: control && (capabilities.teleop_direct === true || capabilities.teleop_video === true),
    lift: control && capabilities.lift === true,
  };
}

export const STALE_S = 1.0;

// stateAgeS: since the browser last received a state; poseAgeS: how old the pose already
// was when the vehicle sent that state (null when it does not say). The pose on screen is
// as old as both together.
export function staleness({ stateAgeS, poseAgeS }) {
  if (stateAgeS === null || stateAgeS === undefined) return { stale: true, text: "상태를 받지 못했습니다" };
  const age = stateAgeS + (poseAgeS ?? 0);
  if (age <= STALE_S) return { stale: false, text: "" };
  return { stale: true, text: `위치 ${age.toFixed(1)} s 전 · 지금 위치가 아닐 수 있습니다` };
}

// linkWelcome is the welcome of the control connection that is open now (null while
// reconnecting). Only that connection's own word turns STOP into the "cannot stop" notice;
// an old monitor-only welcome must never swallow a STOP meant for a vehicle that can stop.
export function stopIsRefused(linkWelcome) {
  return linkWelcome?.capabilities?.control === false;
}

// A pose or scan in another frame than the grid would be drawn misaligned (e.g. odom
// before map -> odom is known). Draw each only in the grid's frame; with no grid, draw
// the pose alone and a scan only in the pose's frame.
export function frameAgreement({ gridFrame, poseFrame, scanFrame }) {
  const base = gridFrame ?? poseFrame ?? null;
  const pose = !poseFrame || !gridFrame || poseFrame === gridFrame;
  const scan = Boolean(scanFrame) && (base === null || scanFrame === base);
  const note = gridFrame && poseFrame && poseFrame !== gridFrame ? `위치가 ${poseFrame} 좌표라 ${gridFrame} 지도 위에 그리지 않습니다` : null;
  return { pose, scan, note };
}

export function scanDrawable(scan) {
  return Boolean(scan) && scan.ageS <= STALE_S;
}

// What to do instead of STOP on a monitor-only link: the vehicle says (gateway
// --stop-instruction); without it, a neutral line rather than a device that may not exist.
export function stopInstruction(linkWelcome) {
  const text = linkWelcome?.capabilities?.stop_instruction;
  return typeof text === "string" && text.trim() ? text.trim() : "차량에서 직접 멈추는 수단을 쓰세요";
}

// Resume steps as [{name, result, reason}]: the fake vehicle sends that list, the live
// runner a map {name: "ok" | "pending" | "failed(reason)"} (both read contract 6).
export function resumeSteps(steps) {
  if (!steps) return null;
  if (Array.isArray(steps)) return steps;
  return Object.entries(steps).map(([name, value]) => {
    const m = /^failed\((.*)\)$/.exec(String(value));
    return { name, result: m ? "failed" : String(value), reason: m ? m[1] : null };
  });
}

// Rearm, entering TELEOP, a mission submit and a resume are refused (not_stopped) until the
// vehicle says the truck stands; a vehicle that does not report it judges the request.
// waivable: rearm and TELEOP entry, which the vehicle takes unconfirmed while it waives the stand
// (stand_waiver "lower_only": only lowering is allowed and the truck is still, plan D14; "speed_unmeasured":
// a DEGRADE session whose speed is not measured, so no stand can be confirmed at all -- teleop degraded parts 2.3).
const STAND_WAIVERS = ["lower_only", "speed_unmeasured"];
export function standWhy(st, { waivable = false } = {}) {
  if (waivable && STAND_WAIVERS.includes(st?.stand_waiver)) return null;
  return st?.stopped_confirmed === false ? "정지 확인을 기다리는 중" : null;
}

// The top line while armed in teleop and nothing is wrong: it drives only when it moves (or, its speed unread, is driven).
export function driveLine(st, hasLease) {
  if (!st?.armed || st.mode !== "TELEOP") return "";
  const speed = Number.isFinite(st.rear_axle_speed_mps) ? st.rear_axle_speed_mps : null;
  const duty = Array.isArray(st.parts?.applied_duty) ? st.parts.applied_duty : null;
  const moves = speed === null ? Boolean(duty?.some((d) => Math.abs(d ?? 0) > 0.01)) : Math.abs(speed) > 0.02;
  const now = moves ? "주행 중" : `${speed === null ? "" : "서 있음 · "}${hasLease ? "지금 몰 수 있습니다" : "다른 화면이 조종 중"}`;
  return `${now} · 속도 ${speed === null ? "—" : speed.toFixed(2)} m/s`
    + (duty ? ` · 출력 L ${(duty[0] ?? 0).toFixed(2)} R ${(duty[1] ?? 0).toFixed(2)}` : "");
}

// The rearm button: shown while STOPPED, usable with the lease once the truck stands.
export function rearmState(st, hasLease) {
  const shown = st?.mode === "STOPPED";
  if (!shown) return { shown, enabled: false, why: "" };
  if (!hasLease) return { shown, enabled: false, why: "조종 권한이 필요합니다" };
  const stand = standWhy(st, { waivable: true });
  if (stand) return { shown, enabled: false, why: stand };
  return { shown, enabled: true, why: "" };
}

// Resume: a paused or held mission, outside STOPPED and TELEOP, once the truck stands.
// hint: a cancel that became a recovery (forks in a pocket, plan D4) is paused by the PAUSED
// mode at once and moves only on a resume, which then finishes the cancel (U30 pc15).
export function resumeState({ state, mission, hasLease }) {
  const mode = state?.mode;
  if (!hasLease || !mission || !["paused", "held"].includes(mission.status) || mode === "STOPPED" || mode === "TELEOP") {
    return { enabled: false, why: "", hint: "" };
  }
  const phase = String(mission.phase || "");
  const hint = phase.startsWith("recover_") || phase === "clear_out" ? "재개하면 복구를 이어 가 취소를 마칩니다" : "";
  if (state?.start_block) {  // the vehicle-side F1 block (plan 2026-11-08 2.4)
    return { enabled: false, why: "출발 위치가 확인되지 않았습니다 · 자동 운행과 미션은 받지 않습니다", hint };
  }
  const stand = standWhy(state);
  return stand ? { enabled: false, why: stand, hint } : { enabled: true, why: "", hint };
}

// The fake vehicle names stops controlled_decel / safety_preempt, the live arbiter controlled / preempt.
const STOP_KINDS = {
  none: { label: "정지 종류 없음", level: "" },
  controlled: { label: "제어 감속", level: "warn" },
  controlled_decel: { label: "제어 감속", level: "warn" },
  preempt: { label: "안전 선점", level: "crit" },
  safety_preempt: { label: "안전 선점", level: "crit" },
};
export function stopKind(kind) {
  if (kind === null || kind === undefined) return { label: "정지 종류 —", level: "" };
  return STOP_KINDS[kind] ?? { label: String(kind), level: "" };
}

// The live runner names a pallet kind after its geometry file (pallet_geometry_epal6).
const PALLET_KINDS = { epal6: "EPAL 6", t11_06: "T11 ×0.6" };
export function palletKindLabel(kind) {
  if (!kind) return "종류 모름";
  const k = String(kind).replace(/^pallet_geometry_/, "");
  return PALLET_KINDS[k] ?? k;
}

// The drive permit: its limit may be unknown (null) while the reason is known.
// forbidReason: the state's teleop_forbidden_reason, which says why the arbiter forbade driving
export function permitText(permit, forbidReason = null) {
  if (!permit) return "판정 없음";
  const lim = Number.isFinite(permit.limit_mps) ? `${permit.limit_mps.toFixed(2)} m/s` : "모름";
  const why = permit.reason === "drive_forbidden" ? forbidText(forbidReason) || "수동 주행 금지" : permit.reason;
  return `${why} · 상한 ${lim}`;
}

// Why manual driving is refused: the fake vehicle's reasons and the live arbiter's policy (teleop_policy.py).
const FORBID = {
  state_forbids_teleop: "근접·삽입·승강 중이거나 포크가 포켓 안에 있어 수동 조종을 받지 않습니다",
  stopped_locked: "정지 상태입니다. 재무장해야 합니다",
  fork_in_pocket: "포크가 포켓 안에 있어 수동 조종을 받지 않습니다",
  near_section: "팔레트 근접 구간이라 수동 조종을 받지 않습니다",
  real_loaded: "실차에서는 팔레트를 실은 채 수동 조종하지 않습니다",
  near_section_unknown: "근접 구간인지 판단할 수 없어 수동 조종을 받지 않습니다",
  state_unknown: "적재·포크 상태를 알 수 없어 수동 조종을 받지 않습니다",
  // docs/validation/2026-11-12-teleop-smooth.md: only the tested setting is named (the registration's section 3)
  pacing: "시뮬레이션이 실시간을 따라가지 못해 수동 조종을 받지 않습니다 · 콘솔 기본 배속(0.4, catch-up 0)에서 직접 조작이 끊기지 않음을 확인했습니다(line_m 장면)",
  // persistent console plan D14: the recovery rows
  "recovery:lower_first": "포크가 들려 있습니다. 먼저 내려 주세요(내리기만 됩니다)",
  "recovery:ground_wait": "팔레트가 바닥에 놓였는지 확인하는 중입니다",
  "recovery:evidence": "삽입 기록을 믿을 수 없어 손으로 빼기를 열지 않습니다",
  "recovery:misaligned": "포켓 축에서 벗어났습니다. 이대로 빼면 팔레트가 끌립니다",
  "recovery:unknown": "팔레트 상태를 알 수 없어 내리기만 됩니다",
  "recovery:no_lift_measure": "승강 높이를 잴 수 없어 손 복구를 열지 않습니다",
  "recovery:no_steering": "조향각을 잴 수 없어 손으로 빼기를 열지 않습니다",
  "recovery:steering": "조향이 아직 0 으로 돌아오지 않아 멈춰 있습니다",
  "recovery:stage_unknown": "복구 단계를 알 수 없어 수동 조종을 받지 않습니다",
  // the unconfirmed position check (docs/plans/2026-11-02-unconfirmed-runner.md 2.3)
  pose_unconfirmed: "출발 위치가 확인되지 않았습니다 · 곧은 후진만 됩니다",
  "pose_unconfirmed:stroke": "한 번 누름의 후진 거리를 다 썼습니다 · 차가 선 뒤 손을 뗐다가 다시 누르세요",
  "pose_unconfirmed:total": "확인 전 후진 거리를 다 썼습니다",
  pose_checking: "출발 위치를 확인하는 중입니다",
  pose_ended: "출발 위치 확인이 끝나 세션을 끝냅니다",
};

// Plan D14: which lift buttons work (the policy's directions) and the travel shown beside the height.
export function liftControls(st) {
  const dirs = Array.isArray(st?.lift_dirs) ? st.lift_dirs : st?.lift_allowed ? [-1, 1] : [];
  const limit = Number.isFinite(st?.lift_limit_m) ? st.lift_limit_m : 0.28;
  return { up: dirs.includes(1), down: dirs.includes(-1), limitMm: Math.round(limit * 1000) };
}

// Plan D14: the straight reverse of a manual recovery is said wherever the drive is shown.
export function recoveryNote(st) {
  if (st?.drive_mode !== "reverse_straight") return "";
  if (st.pose_check && st.pose_check.status !== "confirmed" && !st.recovery) {
    return "확인 전 위치 · 곧은 후진만(한 번 누름 1 m) · 전진·조향·포크 없음";
  }
  return st.recovery?.stage === "manual_clear"
    ? "복구 후진(곧게) · 팔레트 구역을 벗어날 때까지"
    : "복구 후진(곧게, 인증 없음) · 전진·조향 없음";
}
export function forbidText(reason) {
  if (!reason) return "";
  if (FORBID[reason]) return FORBID[reason];
  const fb = /^no_feedback:(.+)$/.exec(reason);
  return fb ? `차량 피드백(${fb[1]})이 끊겨 수동 조종을 받지 않습니다` : reason;
}

// The page's "video stalled" notice in wall seconds: a slowed simulation (pacing target f < 1)
// sends its sim-rate camera 1/f times slower and the vehicle scales its own video limit by 1/f.
export function videoStaleAfterS(st) {
  const f = st?.pacing?.target_factor;
  return Number.isFinite(f) && f > 0 && f < 1 ? 1.0 / f : 1.0;
}

// What changed for this page between two states of one session that the operator should
// read in the log: the lease left this page, or the vehicle disarmed without being asked.
export function sessionChanges(prev, cur, { clientId, askedDisarm = false } = {}) {
  if (!prev || !cur || prev.session_epoch !== cur.session_epoch) return [];
  const out = [];
  if (prev.lease?.holder === clientId && cur.lease?.holder !== clientId) {
    out.push({ text: "조종 권한이 이 기기에서 풀렸습니다 (만료·해제·다른 기기)", level: "warn" });
  }
  if (prev.armed && !cur.armed && !askedDisarm) {
    out.push({ text: "차량이 조종 준비를 풀었습니다", level: "warn" });
  }
  return out;
}

// The camera's height for the display overlay: a carriage camera (rides_lift) moves with the
// lift, so its lift-0 placement plus the measured lift; null (draw nothing) while that is unknown.
export function cameraHeightM(model, st) {
  const z = model?.base_from_camera?.xyz_m?.[2];
  if (!Number.isFinite(z)) return null;
  if (!model.rides_lift) return z;
  return Number.isFinite(st?.lift_m) ? Math.round((z + st.lift_m) * 1e9) / 1e9 : null;
}

// A disarm this page asked for is excused only in the arm period it was asked in, and
// only for a few seconds; a later vehicle disarm after a re-arm is logged.
export function disarmAsked(asked, prev, nowMs) {
  return Boolean(asked) && prev?.arm_gen === asked.armGen && nowMs - asked.at < 3000;
}

// A refused request's reason as the operator reads it; an unknown code is shown as it is. Every reason the vehicle can
// send is here (tests/unit/console/test_reject_reasons.py reads them from the arbiter and the mission commands); a
// reason ending in ":" is a head (no_feedback:rear_axle_speed).
export const REJECT = {
  busy: "차량이 요청을 너무 많이 받고 있습니다 · 잠시 뒤 다시 보내세요",
  invalid: "요청이 올바르지 않습니다(없는 대상이거나 형식 오류)",
  lease_reserved: "끊긴 기기가 조종 권한을 되찾을 수 있는 시간입니다",
  mission_active: "진행 중인 미션이 있습니다",
  near_tracking_active: "근접 추적 중에는 일시정지할 수 없습니다",
  "no_feedback:": "차량 피드백(측정 속도)이 없습니다",
  no_lease: "조종 권한이 없습니다",
  not_stopped: "차가 멈췄는지 아직 확인되지 않았습니다",
  session_ending: "세션을 끝내는 중입니다",
  stale: "오래된 요청입니다(연결이 바뀌었거나 그 기록이 지워졌습니다)",
  stale_wait: "그사이 차가 서 있는 까닭이 바뀌었습니다 · 화면을 보고 다시 누르세요",
  stale_control: "그사이 제어 상태가 바뀌었습니다 · 화면을 보고 다시 보내세요",
  stale_epoch: "차량 세션이 바뀌었습니다",
  stale_lease: "조종 권한이 바뀌었습니다",
  stale_targets: "대상 목록이 바뀌었습니다 · 다시 고르세요",
  state_forbids_teleop: "지금 상태에서는 수동 조종을 할 수 없습니다",
  stopped_locked: "정지됨 상태입니다 · 재무장을 먼저 하세요",
  record_closing: "앞 넣기의 기록을 아직 닫지 못했습니다", // the truck lines up again after it is
  real_rearm_refused: "실차 재무장 조건이 아직 맞지 않습니다", // which one: REARM_REFUSED
  "not_ready:": "실차 준비 조건이 맞지 않습니다", // the real truck's submit refusal, its reason after (5c-1b r1 P3)
  // the real truck's console requests (5c-1, real safety wiring design 5)
  already_answered: "이 확인 요청에는 이미 답했습니다",
  armed: "무장 중에는 바꿀 수 없습니다 · 정지·DISARM 뒤에 하세요",
  commands_outstanding: "아직 처리되지 않은 명령이 남아 있습니다",
  lease_changed: "조종 권한이 바뀌어 우회 변경을 적용하지 않았습니다",
  no_open_recovery: "열린 현장 복구가 없습니다",
  // P4b-2b-2: with a durable record claimed, the console's 'recovery done' waits for the record's close (P4b-2b-3)
  record_close_unsupported: "이 실행은 복구 기록을 닫을 수 없어 '복구 끝' 을 받지 않습니다",
  // P4b-2b-3 (executor wiring design §2 item 10): 'recovery done' closes the durable record first
  record_unpaired: "이 현장 복구에 짝지어진 복구 기록이 없어 닫지 않았습니다 · 실행을 다시 시작하세요",
  record_close_busy: "복구 기록이 다른 작업에 잠겨 있습니다 · 잠시 뒤 다시 누르세요",
  record_close_failed: "복구 기록을 닫지 못했습니다(쓰기 실패) · 기록은 열린 채입니다, 다시 누르세요",
  record_close_uncertain: "저장 장치 오류로 복구 기록이 닫혔는지 확정하지 못했습니다 · 이 실행은 더 무장하지 않습니다, 실행을 다시 시작하세요",
  record_close_owner_lost: "이 실행이 장치 소유권을 잃어 복구 기록을 닫지 못했습니다 · 실행을 다시 시작하세요",
  record_close_boot_changed: "보드 연결이 끊기거나 바뀌어 복구 기록을 닫지 않았습니다 · 실행을 다시 시작하세요",
  record_close_stale: "열린 복구 기록이 이 현장 복구와 맞지 않아 닫지 않았습니다 · 화면을 다시 확인하고, 반복되면 실행을 다시 시작하세요",
  record_close_claim_changed: "닫는 사이 복구 상태가 바뀌어 이 결과를 적용하지 않았습니다 · 화면에 현장 복구가 남아 있으면 다시 누르세요",
  record_close_link_revoked: "실행이 끝나는 중이라 복구 기록을 닫지 않습니다",
  record_closed_core_failed: "복구 기록은 닫혔지만 차 쪽 상태 변경에 실패했습니다 · 실행을 다시 시작하세요",
  emergency_pending: "정지·DISARM 이 처리되는 중입니다 · 잠시 뒤 다시 보내세요",
  // 6a (real HIL design 5): a second unsettled request with the same id; a request refused by a failed vehicle tick
  duplicate_request: "같은 요청 번호가 아직 처리 중입니다 · 새 요청으로 다시 보내세요",
  tick_failed: "차 쪽 처리 중 오류로 이 요청을 받지 않았습니다 · 정지 상태를 확인하고 다시 보내세요",
  no_relocalization: "다시 확인할 위치가 없습니다(재위치가 열려 있지 않음)",
  no_start_pose: "시작 자세가 설정되지 않아 재위치를 받을 수 없습니다",
  slam_not_ready: "SLAM 이 아직 위치를 잡지 못해 재위치 확인을 받을 수 없습니다",
  seed_in_progress: "앞선 시작 자세 선언을 SLAM 이 처리하는 중입니다 · 끝난 뒤 다시 누르세요",
  // PR 7 7r-2: the HIL run's check of the board is lost (or the board restarted) -- nothing completes on it
  hil_check_lost: "HIL 보드 확인이 끊겼습니다 · 보드가 다시 확인될 때까지 재위치를 받을 수 없습니다",
  slam_stale: "차는 서 있지만 SLAM 응답이 낡았습니다 · 새 응답을 기다리세요",
  stale_relocalization: "그 재위치 세대는 지금 것이 아닙니다 · 화면을 다시 보세요",
  no_operator_request: "지금 열린 확인 요청이 없습니다",
  no_lift_step: "지금은 포크를 1 cm 씩 움직일 수 없습니다",
  not_bypassable: "이 검사는 우회할 수 없습니다(멈추는 쪽 검사)",
  // U3b-2: the operating run's D5 confirmation (docs/plans/2026-11-26-real-operating-assembly.md 2.6)
  operator_start_needs_registration: "시작 확인에 화면의 팔레트와 등록 번호가 없습니다 · 팔레트를 고르고 다시 확인하세요",
  targets_changed: "팔레트 등록이 바뀌었습니다 · 화면을 다시 보고 확인하세요",
  pallet_not_registered: "운전자가 등록한 팔레트 위치가 없습니다",
  recognition_off: "이 실행은 팔레트 인식이 꺼져 있습니다",
  // 10b-1: still observation and the candidate registration (plan 3.5)
  recognition_busy: "관측이 아직 진행 중입니다 · 끝난 뒤 다시 누르세요",
  recognition_not_approved: "인식 승인 전이라 관측만 됩니다 · 등록·구동은 막혀 있습니다",
  recognition_stage_not_ready: "이 단계의 인식은 아직 열리지 않았습니다",
  no_recognition_range: "이 팔레트의 자리가 아직 없습니다 · 지도에 놓거나 등록하세요",
  candidate_unknown: "그 후보가 없습니다 · 다시 관측하세요",
  candidate_expired: "후보의 기한이 지났습니다 · 다시 관측하세요",
  candidate_not_registrable: "등록할 수 없는 관측 결과입니다 · 다시 관측하세요",
  candidate_pallet_mismatch: "그 후보는 다른 팔레트를 관측한 것입니다",
  range_revision_changed: "인식 범위가 바뀌었습니다 · 다시 관측하세요",
  range_changed: "지금 위치 보정으로 다시 보니 범위 판정이 달라졌습니다 · 다시 관측하세요",
  outside_recognition_range: "팔레트 중심이 인식 범위 밖입니다",
  face_direction: "팔레트 앞면이 접근 방향과 맞지 않습니다",
  opening_blocked: "포크 구멍이 막혀 있어 등록할 수 없습니다",
  stop_changed: "관측 뒤 차가 움직였습니다 · 다시 관측하세요",
  camera_changed: "관측 뒤 카메라 연결이 바뀌었습니다 · 다시 관측하세요",
  correction_moved: "관측 뒤 위치 보정이 허용보다 크게 바뀌었습니다 · 다시 관측하세요",
  observed_again: "이 팔레트를 다시 관측했습니다 · 새 후보로 다시 등록하세요",
  mount_changed: "카메라 장착 기록이 바뀌었습니다 · 다시 관측하세요",
  relocalized: "관측 뒤 위치를 다시 잡았습니다 · 다시 관측하세요",
  recognition_mission_not_ready: "인식으로 등록한 팔레트의 작업은 아직 열리지 않았습니다",
  // 10b-2: the B approach-only mission
  c_mission_not_open: "C 작업은 아직 열리지 않았습니다 · B 접근까지만 됩니다",
  // 10b-3a: C observe and register on the B end's handoff
  no_handoff: "B 접근이 끝난 자리가 없습니다 · B 접근을 먼저 마치세요",
  handoff_pallet_mismatch: "B 접근을 마친 팔레트가 아닙니다",
  parent_moved: "B 접근을 마친 뒤 차가 움직였습니다 · B 부터 다시 하세요",
  parent_invalid: "이 C 후보의 B 인계가 더는 유효하지 않습니다 · B 부터 다시 하세요",
  c_ambiguous: "C 관측에 다른 팔레트로 보이는 물체가 함께 있습니다 · 다시 관측하세요",
  // 10b-3a-ii: the C registration's fork fit and its frozen region
  m_eff_negative: "포크 날 간격이 이 팔레트 포켓에 맞지 않습니다 · 날 간격을 19 cm 로 맞추세요",
  fork_fit_not_ready: "포크 끼워 보기 결과가 준비되지 않아 C 를 등록할 수 없습니다",
  c_region_unknown: "C 영역을 계산할 수 없습니다 (장애물 격자나 팔레트 폭이 없음)",
  b_inputs_unknown: "B 확인에 필요한 값이 없습니다(화면의 B 확인 불가 사유를 보세요)",
  b_geometry_changed: "화면에 그려진 B 영역이 지금과 다릅니다 · 새로 그려진 영역을 보고 다시 확인하세요",
  b_preview_changed: "화면의 새 경로 미리보기가 지금과 다릅니다 · 새 미리보기를 보고 다시 확인하세요",
  "b:start_unknown": "B 출발 위치를 모릅니다",
  "b:not_at_start": "B 관측 위치에 서 있지 않습니다 · 관측한 자리로 돌아가세요",
  "c:start_unknown": "C 출발 위치(B 끝 인계 자리)를 모릅니다",
  "c:not_at_start": "B 끝 인계 자리에 서 있지 않습니다 · 그 자리로 돌아가거나 B 부터 다시 하세요",
  b_range_unknown: "이 팔레트의 배치 범위가 없습니다",
  b_stop_unknown: "B 정지 거리 설정이 없습니다",
  b_stop_inside_forks: "B 정지 거리가 포크 끝보다 가깝습니다",
  clearance_unknown: "B 여유 값이 없습니다(recognition_bundled.yaml b_bounds)",
  b_fork_clearance: "계획 끝에서 포크 끝이 배치 범위에 너무 가깝습니다",
  b_plan_changed: "계획 경로가 확인한 영역을 벗어납니다 · 미리보기를 보고 다시 확인하세요",
  b_sweep_bound: "정지 거리 안에서 포크가 배치 범위나 확인 영역에 닿을 수 있어 멈췄습니다",
  b_off_path: "B 경로에서 허용보다 벗어나 멈췄습니다",
  first_drive_unproven: "첫 주행 명령이 적용된 것을 확인하기 전에 정지했습니다",
  stop_ended: "첫 주행 명령이 적용된 것을 확인하지 못했습니다",
  first_drive_wait: "첫 주행 명령의 적용 확인을 기다립니다",
  "rec_write:": "출발 직전 인식 등록 확인에 실패했습니다",
  pallet_not_registered: "등록된 팔레트 자세가 없습니다",
  registration_changed: "화면의 등록이 지금 등록과 다릅니다 · 새로 고친 뒤 다시 제출하세요",
  "d5_pocket:no_depth_source": "깊이 카메라가 없어 D5 포켓 우회를 켜야 제출할 수 있습니다",
  // 17-a: a raised pick on the real truck is A's alone and runs under the D5 bypass (the real D5 check is floor-based)
  "d5_pocket:raised_floor_based": "높은 면 집기는 D5 포켓 우회를 켜야 제출할 수 있습니다 (실차 D5 확인은 바닥 기준)",
  "precondition:C11:lift:carry_unproven": "C11 이 이 운반 높이를 증명하지 않았습니다 · C11 lift.hold 에 24.5 cm 줄자 행(state_lift_m 같이)을 더하거나 팔레트를 바닥(surface_m: 0)으로 다시 등록하세요",
  // map placement D9: the pick height chosen on the operating card (its own field says the range)
  lift_height_off: "승강 정보를 읽지 못해 높이를 고를 수 없습니다",
  "lift_plan:": "승강이 닿지 않는 높이입니다",
  "surface_unsupported:real_recognised": "높은 면 집기는 등록된 팔레트(A)만 합니다 · 인식 출발(B·C)은 받지 않습니다",
  "operator_start:unconfirmed": "이 팔레트·등록 번호의 시작 확인이 없습니다 · 화면을 보고 다시 확인하세요",
  "not_ready:operator_start:unconfirmed": "시작 확인이 없습니다 · 화면을 보고 확인한 뒤 제출하세요",
  // MCU clock-rate guard (plan 2026-12-10-rate-guard-autonomy-observe D4)
  "not_ready:link:clock_rate": "MCU 시계 속도가 범위를 벗어났습니다 · 실행기를 다시 켜고, 또 나면 보드 클록(HSE)을 점검하세요",
  // U3c (operating plan 2.7, 2.9): the precondition row of an IMU that did not qualify
  // U3c (Codex round 1 P3-2): the scan source's refusals the precondition row tells (real_sources.py), reason after
  "feed:": "스캔 수신을 거부했습니다",
  "frame:": "스캔 프레임이 자격을 잃었습니다",
  // U3c (Codex round 2): the truck moved after the six lines were ticked
  still_changed: "확인한 뒤 차가 움직였습니다 · 서 있는 지금 여섯 항목을 다시 확인하세요",
  // docs/validation/2026-12-22-imu-standing-tilt.md: the stand rewrites safety_watch.yaml, which the stop test's record binds
  "imu:unqualified": "IMU 기울기 기준이 없거나 카메라 연결이 바뀌었습니다 · 정지 시험을 기록하기 전이면 운영을 끄고 평평한 바닥에서 tools/real_calibrate.py imu-stand(약 10 초)를 돌리세요 · 이미 기록했거나 안 되면 imu 우회를 켜세요(우회 중에는 기울기 감시 꺼짐)",
  // U3b-1: the operating run's case A and run time
  run_time_short: "남은 실행 시간이 모자랍니다",
  "case_a:": "승인된 배치·경로(사례 A)가 아닙니다",
  not_disarmed: "DISARM 이 아직 확인되지 않았습니다",
  not_still: "차가 멈춰 있지 않습니다",
  gaps_not_here: "포크 끝이 팔레트 앞 60 cm 안에 있지 않습니다 · 앞에 멈춘 자리에서 잰 값은 차를 밀기 전에 넣으세요",
  stand_short: "차가 3 초 넘게 서 있어야 합니다 · 잠시 뒤 다시 누르세요",
  stale_operator_request: "그 확인 요청은 이미 바뀌었습니다 · 화면을 다시 보세요",
  start_place_known: "출발 자리는 이미 정해져 있습니다",
  stale_start_choice: "자리 목록이 바뀌었습니다 · 새 목록에서 다시 고르세요",
  start_place_not_written: "고른 자리를 적어 두지 못했습니다 · 다시 누르세요",
  stale_recovery: "그 현장 복구 번호는 지금 것이 아닙니다",
  state_unknown: "차량 상태를 알 수 없습니다",
  token_required: "이 요청은 연결 토큰이 있어야 합니다 · 콘솔을 다시 연결하세요",
  unknown_check: "모르는 검사 이름입니다",
  unknown_pallet: "등록 목록에 없는 팔레트입니다",
  unknown_destination: "이 실행의 내려놓을 자리가 아닙니다",
  unknown_support: "지도에 없는 받침입니다",
  unknown_mission: "그 미션은 지금 미션이 아닙니다",
  unsupported: "이 차량이 지원하지 않는 요청입니다",
  stopping: "차가 멈추는 중입니다",
  scene_damaged: "장면이 손상되어 자동 작업을 받지 않습니다 · 장면 초기화가 필요합니다",
  recovery_required: "앞 작업이 정리되지 않아 받을 수 없습니다 · 포크가 팔레트에서 빠져 있는지 보고, 화면에 [현장 복구 완료]가 있으면 누르세요",
  cargo_held: "포크에 팔레트가 실려 있습니다",
  relocalize_required: "현장 복구 뒤 위치를 다시 확인해야 받을 수 있습니다",
  localization_lost: "위치 추정 준비 중입니다",
  already_there: "그 팔레트는 이미 그 목적지에 있습니다",
  destination_occupied: "목적지를 다른 팔레트가 차지하고 있습니다",
  blocked: "다른 팔레트나 소품이 집거나 내려놓는 길을 막습니다", // a manual re-pick (2026-10-28), the blockers in detail
  held: "수동 조종으로 보류 중입니다",
  not_running: "실행 중인 미션이 없습니다",
  not_paused: "일시정지된 미션이 없습니다",
  recovering: "복구 중에는 취소 대신 일시정지하세요",
  not_held: "보류 중이 아닙니다",
  "permission_denied:": "주행 허가가 거절했습니다",
  // B-P2c: the start relocalization (docs/plans/2026-10-29-start-relocalization.md 1.3)
  relocalizing: "출발 위치를 찾는 중입니다 · 위치가 정해진 뒤에 보내세요",
  not_relocalizing: "출발 위치를 찾는 중이 아닙니다",
  reloc_stale_pick: "후보 목록이 바뀌었습니다 · 새 후보에서 다시 고르세요",
  reloc_pick_refused: "그 후보는 고를 수 없습니다",
  reloc_not_awaiting: "지금은 후보를 고르거나 다시 시도할 수 없습니다",
  reloc_operator_timeout: "고르기·다시 시도 시간이 지났습니다",
  // F1: the operator's placed pose (docs/plans/2026-10-31-operator-placed-start.md 1.2)
  reloc_place_invalid: "놓은 자세를 읽을 수 없습니다",
  reloc_place_limit: "놓기를 세 번 다 썼습니다 · 다시 시도하거나 세션을 끝내세요",
  // the unconfirmed position check (docs/plans/2026-11-02-unconfirmed-runner.md 2.3)
  pose_unconfirmed: "출발 위치가 확인되기 전입니다 · 곧은 후진으로 확인한 뒤에 보내세요",
  pose_ended: "출발 위치 확인이 끝났습니다 · 세션을 다시 시작하세요",
  // the vehicle-side F1 block (docs/plans/2026-11-08-f1-vehicle-block.md 2.4)
  operator_placed_start: "운전자가 놓은 출발 위치입니다 · 자동 운행과 미션은 받지 않습니다(수동 운전만)",
  // the bench console (docs/plans/2026-11-27-bench-console.md 3.1, B1): bench_run / clear_faults refusals
  bench_refused: "벤치 실행 요청이 거부됐습니다 · 함께 온 사유를 보세요",
  // drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D5): the bridge's goto session
  goal_id_used: "이미 쓴 이동 목표입니다 · 지도에서 다시 찍어 [이동]",
  goto_busy: "이동 클라이언트가 다른 연결에서 운전 중입니다",
  goto_handoff: "차를 이동 클라이언트에 넘기는 중입니다 · 되찾으려면 STOP",
  no_goto_client: "이동 클라이언트가 연결돼 있지 않습니다 · 콘솔을 다시 시작하세요",
  place_known: "차 위치가 이미 잡혔습니다",
  place_pending: "알려준 자리에서 위치를 맞추는 중입니다 · 끝나면 다시 [이동]",
  place_undecided: "먼저 지도에서 차가 실제로 있는 자리를 누르세요",
  stale_place: "지도에 맞는 자리가 바뀌었습니다 · 새로 표시된 자리를 누르세요",
  goto_running: "자동 이동 중입니다 · 새 목표는 멈춘 뒤에",
  no_goto_lease: "이동 클라이언트가 조종권을 갖고 있지 않습니다",
  not_goto_client: "이동 클라이언트만 보낼 수 있는 요청입니다",
  not_goal_setter: "이 이동 목표를 보낸 화면만 확인할 수 있습니다",
  goto_not_ready: "아직 넘길 수 없습니다 · 조종권은 그대로입니다",
  stale_snap: "화면에 보인 옮긴 자리가 바뀌었습니다 · 새 자리를 보고 다시 누르세요",
  wrong_map: "다른 지도의 이동 클라이언트입니다",
  wrong_area: "이동 클라이언트가 읽은 이동 구역이 다릅니다 · [이동 모드]를 다시 누르세요",
  // the real survey (docs/plans/2026-12-03-real-survey-map.md 2.1): the teleop bridge's recorder refusals
  survey_ended: "조사가 이미 끝났습니다 · 새 조사는 다리를 다시 띄워 시작하세요",
  explorer_attaching: "자동 탐사 준비 중입니다 · 준비되면 [조사 시작] 을 누르세요",
  survey_started: "조사가 이미 시작됐습니다",
  survey_not_started: "조사를 먼저 시작하세요",
  survey_no_marks: "보충 주행에는 확인 표시가 없습니다",
  survey_marks_full: "확인 표시 셋을 이미 다 찍었습니다",
  survey_mark_unknown: "현장 기록에 없는 표시입니다 · 도착한 표시(M1·M2·M3)를 골라 누르세요",
  survey_mark_repeated: "이미 찍은 표시입니다 · 아직 찍지 않은 표시로 가세요",
  board_not_ready: "보드가 아직 준비되지 않았습니다(연결 직후·초기화 중이거나 벤치 이미지가 아님)",
  busy_running: "이미 벤치 실행 중입니다 · 끝난 뒤 다시 보내세요",
  busy_clearing: "고장 해제 중입니다 · 끝난 뒤 다시 보내세요",
  stopped: "정지 확인을 기다리는 중입니다 · 보드가 멈춘 것이 확인되면 다시 보내세요",
  record_unavailable: "실행 기록을 만들 수 없습니다(디스크·경로 확인) · 기록 없이는 실행하지 않습니다",
  not_latched: "고장·비상정지 잠금 상태가 아닙니다 · 해제할 것이 없습니다",
  // the teleop screen's [결함 지우기] (lead 2026-12-08)
  no_state: "보드 상태가 오지 않습니다 · USB·전원을 확인하세요",
  outbox_full: "보낼 명령이 밀려 있습니다 · 잠시 뒤 다시 누르세요",
  // the wall escape (standing-direction-rule design 4.2)
  escape_no_offer: "탈출 제안이 바뀌었습니다 · 지금 보이는 버튼을 다시 누르세요",
  escape_stale: "탈출 제안이 이전 세대입니다 · 다시 확인하세요",
  escape_active: "이미 탈출 중입니다",
  stale_arm: "무장 세대가 바뀌었습니다 · 다시 확인하세요",
  not_teleop: "수동 조종이 아닙니다",
  not_armed: "무장하지 않았습니다",
  latched: "정지 잠금 중입니다",
  // the fake vehicle's own (console/mock_vehicle)
  fork_in_pocket: "포크가 팔레트 포켓 안에 있습니다",
  load_present: "포크에 짐이 실려 있습니다",
  resume_failed: "재개 확인에 실패했습니다",
};
// a blocked submit's detail, "pickup:P-2,delivery:P-1,props" (the vehicle's next_pick.pair_blockers)
const BLOCKER = { pickup: "집는 길", delivery: "내려놓는 길" };
function blockersText(detail) {
  return String(detail).split(",").filter(Boolean).map((b) => {
    if (b === "props") return "고정 소품";
    const [kind, id] = b.split(":");
    return BLOCKER[kind] ? `${BLOCKER[kind]}: ${id}` : b;
  }).join(" · ");
}
// the conditions of the real truck's rearm (real_autonomy.rearm_refusal): the run's record has the same word (a
// "rearm_refused" permit row). A key that ends in "_" is followed by the state it was in.
export const REARM_REFUSED = {
  permit_: "차가 아직 다시 무장할 수 있는 상태가 아닙니다 · 잠시 뒤 다시 누르세요",
  disarm_unconfirmed: "무장 해제(DISARM)가 아직 확인되지 않았습니다 · 잠시 뒤 다시 누르세요",
  state_stale: "보드의 새 상태가 오지 않습니다 · 보드 연결을 확인하세요",
  mcu_: "보드가 무장 해제 상태가 아닙니다",
  mcu_faults: "보드에 고장 표시가 남아 있습니다",
  old_command_may_act: "앞서 보낸 명령이 아직 유효할 수 있습니다 · 잠시 뒤 다시 누르세요",
  outstanding_: "앞서 보낸 명령이 처리됐는지 아직 확인되지 않았습니다 · 잠시 뒤 다시 누르세요",
  stop_unconfirmed: "차가 멈췄는지 아직 확인되지 않았습니다 · 잠시 뒤 다시 누르세요",
  stop_before_settled: "마지막 명령 뒤의 정지가 아직 확인되지 않았습니다 · 잠시 뒤 다시 누르세요",
};
function rearmRefusedText(detail) {
  const d = String(detail);
  const key = REARM_REFUSED[d] ? d : Object.keys(REARM_REFUSED).find((k) => k.endsWith("_") && d.startsWith(k));
  return key ? `${REARM_REFUSED[key]} (${d})` : d;
}
export function rejectText(reason, detail = null) {
  if (!reason) return reason;
  let text;
  if (REJECT[reason]) text = REJECT[reason];
  else {
    const head = Object.keys(REJECT).find((k) => k.endsWith(":") && reason.startsWith(k));
    text = head ? `${REJECT[head]} (${reason.slice(head.length)})` : reason;
  }
  if (reason === "real_rearm_refused" && detail) return `${text} · ${rearmRefusedText(detail)}`;
  return reason === "blocked" && detail ? `${text} (${blockersText(detail)})` : text;
}

// The S6 bridge's wall escape (docs/design/2026-11-12-standing-direction-rule.md 4.1-4.3): a button only while the
// vehicle offers one (Isaac and the mock never do), its press approving exactly that offer; while an escape runs,
// its progress instead.
const DIR_KO = { 1: "앞으로", "-1": "뒤로" };
const SIDE_KO = { 1: "앞", "-1": "뒤" };
export function escapeState(st, hasLease) {
  const offer = st?.escape_offer;
  const run = st?.escape;
  const running = run
    ? `벽 앞 탈출 중 · ${DIR_KO[run.direction] ?? ""} ${Math.max(...(run.travel_m ?? [0])).toFixed(2)} / ${run.budget_m} m · ${Number(run.elapsed_s ?? 0).toFixed(1)} / ${run.time_s} s`
    : "";
  if (!offer || run) return { shown: false, enabled: false, label: "", hint: "", running };
  const label = `벽 앞 탈출 · ${DIR_KO[offer.direction] ?? ""} 0.20 m`;
  const hint = `${SIDE_KO[offer.blocked] ?? ""} 쪽이 막혀 정지했습니다. 막힌 쪽을 직접 보고 누르세요 · 직진 저속, 한 번만`;
  return { shown: true, enabled: Boolean(hasLease), label, hint: hasLease ? hint : `조종 권한이 필요합니다 · ${hint}`, running };
}

// The approval's fields: the offer shown and the arm generation it stands under (null: nothing to approve).
export function escapeRequest(st) {
  const offer = st?.escape_offer;
  if (!offer || !Number.isInteger(offer.offer_id) || !Number.isInteger(st?.arm_gen)) return null;
  return { arm_gen: st.arm_gen, offer_id: offer.offer_id };
}

// The bench console's screen (docs/plans/2026-11-27-bench-console.md 4, 4.1): its words, kept here with the others.
export const BENCH_TEXT = {
  menu: "벤치",
  title: "모터 벤치",
  hint: "벤치 이미지(bench15) 전용 · 한 축 구동·위치 유지·회전 수·카운트 정지 · 판정은 보드의 기록으로",
  axis: { L: "L 왼쪽 바퀴", R: "R 오른쪽 바퀴", M: "M 조향", H: "H 승강" },
  source: { kth: "KTH(절대각)", none: "측정 없음", mt: "MT(모터축)" },
  mode: { duty: "듀티 구동", hold: "위치 유지", speed: "속도 유지(MT rev/s)", home: "호밍(H 바닥 → 원점)" },
  home: { downSign: "내리는 방향(듀티 부호)", downSigns: { "-1": "− 가 내림(기본)", 1: "+ 가 내림" },
    cap: "듀티 상한(기본 0.06)", ilim: "전류 제한 A(기본 1.5)", rps: "속도 rev/s(KTH, 기본 2)",
    backoff: "올림 회전(기본 0.5)", stillS: "바닥 판정 s(기본 0.3)", slowRatio: "바닥 속도 비율(기본 0.2)",
    bottomA: "바닥 전류 A(기본 0.3)", result: "호밍 결과", resultHelpRow: "호밍 판정 한계",
    resultHelp: "손으로 잡아 움직임을 바닥 속도 비율(기본 20 %) 아래로 늦추면 바닥으로 읽음 — 호밍 중 승강을 잡지 마세요. 바닥에서 2 회전 넘게 위, 매번 같은 시작 카운트에서 시작하세요(가까우면 기어가는 바닥을 못 찾을 수 있음)",
    hint: "내리는 방향은 아직 실측 전 — 처음엔 손을 스위치에 두고 방향부터 보세요. 바닥 = 움직임이 자유 하강의 20 % 아래로 떨어지고 전류가 오르거나 전류 제한에 걸린 0.3 s(자유 하강을 못 쟀으면 카운트가 멈춘 0.3 s; 손으로 잡아 늦춰도 바닥으로 읽으니 잡지 마세요), 원점 = 올린 뒤 멈춘 카운트" },
  memo: "메모(선택, 예: VM 12.4 V)",
  memoRow: "메모",
  speed: { rps: "목표 rev/s(모터축, 부호=방향)", cap: "듀티 상한(기본 0.2, 최대 1.0)", kp: "속도 kp(듀티/rev/s)",
    ki: "속도 ki(듀티/rev)", live: "속도", result: "속도 결과" },
  waitB2: "A1b 뒤에 열림",
  hold: {
    title: "위치 유지",
    target: "목표",
    targets: { "": "목표(기본: 지금 자리)", zero: "영점 고정(센서 원시 0)", here: "지금 자리 고정",
      abs: "정한 각도에 고정(원시 0–4095)", rel: "지금 자리에서 옮겨 고정(카운트, 4096 = 한 바퀴)" },
    // MT (an incremental count, plan 4.5 decision 12): here and here ± N counts only
    targetsMt: { "": "목표(기본: 지금 자리)", here: "지금 자리 고정", rel: "지금 자리에서 ±N 카운트(모터축 카운트)" },
    value: "값",
    cap: "출력 상한(손으로 잡으면 전류 제한 칸의 값에서 보드가 출력을 줄입니다)",
    kp: "세기(비례)",
    ki: "누적 보정(적분)",
    kd: "감쇠",
    kdNote: "감쇠는 실물 미시험 — 0 과 0.02 를 비교해 보세요",
    deadband: "허용 오차(카운트)",
    ilim: "전류 제한 A(기본 4, 0 이면 끔)", ilimRow: "전류 제한에 걸린 시간(한도의 90 % 이상)",
    heldRow: "구속 시간(위치 정지 + 전류 3 A 이상)",
    minDuty: "최소 출력", slew: "출력 변화 속도 듀티/s(기본 축마다 M 1.0 · L·R·H 6.0, 0 이면 제한 없음)",
    defaults: "비워 두면 기본값(축마다): 조향 M — 세기 0.5 · 허용 오차 30 · 최소 출력 0.12 · 출력 변화 1.0/s / 바퀴 L·R·승강 H(모터축) — 세기 0.006 · 누적 보정 0.05 · 허용 오차 250 · 최소 출력 0.05 · 출력 변화 6.0/s · 공통: 출력 상한 0.15 · 감쇠 0 · M 의 누적 보정 0 · 최소 출력은 상한보다 크면 상한 · 시간 1.2 s 미만은 1.2 s",
  },
  stopTurns: { kth: "N 회전에서 정지(센서축 회전 수)", mt: "모터축 N 회전에서 정지(호스트 설정 기준)" },
  runIlim: "전류 제한 A(속도 기본 4, 듀티 기본 끔, 0 이면 끔)",
  stopCounts: "N 카운트에서 정지",
  stopUnit: { turns: "회전 수로 정지", counts: "카운트로 정지" },
  // the derived wheel turn beside an MT stop (plan 4.5 decision 11: shown only; the units are the host's estimates)
  wheelTurns: (w, measured) => `= 바퀴 ${Number(w.toPrecision(4))} 회전${measured ? "" : "(추정값)"}`,
  measureOnly: "정지 없이 정한 시간 동안 이동량만 재기",
  countSign: { "1": "+1: 양의 출력에 카운트가 늘어남(기본)", "-1": "−1: 양의 출력에 카운트가 줄어듦" },
  countSignHint: "축·원천·모드를 바꿔도 칸은 비워지지 않습니다(듀티·시간은 축마다 따로 기억)",
  sameSetup: "실보드 묶음(5.1)과 같은 구성(모터 단독)",
  rangeMark: { unchecked: "실물 확인 범위: 아직 없음(5.1 결과 전)", inside: "실물 확인 범위 안",
    outside: "실물 확인 범위 밖", not_applicable: "실물 확인 범위: 해당 없음(위치 유지는 따로 확인 · MT 는 미장착)" },
  waitA1c: "아직 지원하지 않음(다음 단계)",
  bypass: { steer_range: "조향 범위", lift_range: "승강 범위", kth_invalid: "KTH 무효",
    progress_watch: "진행 감시(보드의 멈춤·역방향 정지)", kth_zero: "KTH 0x0000 판정",
    driver_fault: "드라이버 고장 래치(꺼 두면 과열 뒤 식으면 저절로 다시 붙음)",
    wheel_jump: "바퀴 MT 속도 상한(약 153 rev/s 넘는 표본 버림 · 꺼 두면 그대로 셈)",
    enc_stuck: "엔코더 멈춤 검출(호스트)", enc_polarity: "엔코더 극성 검출(호스트)" },
  bypassSession: "감시 다시 켜기(기본은 모두 꺼짐 · 고르면 그 감시를 켬)",
  advanced: "고급(이득·창·감시 켜기·출발 경사·구성)",
  rampS: "올림·내림 시간 s(비우면 듀티 0.5/s, 0 이면 끔)",
  // bench14 (user 2026-11-30): the drivers' handling for one run
  tsd: { label: "과열(TSD)", retry: "자동 재시도", latch: "래치(첫 과열에서 끝)" },
  ocp: { label: "과전류(OCP)", latch: "래치(실행 끝)", retry: "자동 재시도" },
  slew: { label: "슬루율 V/µs", "1.2": "1.2 느림(열 많음)", "6.7": "6.7 중간", "11.4": "11.4", "17": "17 빠름(KTH 흔들림)" },
  heatRow: "열 시험",
  drvRow: "드라이버 설정",
  startWhy: { no_lease: "조종 권한 받는 중", lease_other: "다른 화면이 조종 권한을 가짐", no_state: "보드 상태 기다리는 중",
    running: "실행 중", sending: "보내는 중", not_ready: "보드 준비 안 됨", latched: "고장 래치 — 고장 해제 먼저",
    clearing: "고장 해제 진행 중", drivers: "드라이버 다시 설정 중(뜨거우면 식을 때까지)" },
  runNote: (n) => `이번 실행: 듀티 ${n.duty} 로 ${n.seconds} s (${n.why === "kth_invalid" ? "KTH 무효 우회 중" : "원천 없음"}이라 위치 유지·거리 정지·측정은 적용 안 됨)`,
  advice: { rangeOff: "권장: 기구에서 모터를 분리하세요(부분 구성 절차 3 절) · 막지는 않습니다",
    highDutyDistance: "출력 0.4 를 넘는 회전 수 정지는 실물에서 확인되지 않았습니다 · 막지는 않습니다",
    mtUnverified: "실물 MT 미장착 — MT 결과는 카운트일 뿐 바퀴 움직임은 미검증(단위는 추정값) · 막지는 않습니다",
    countSignAgainst: "보드 설정의 엔코더 부호와 반대로 선언됨 — 차량 설정 확인 · 막지는 않습니다",
    signAgainstStrong: "⚠ 센서 방향 −1: 보드 엔코더 부호와 반대 — 위치 유지가 반대로 밀어 바퀴가 계속 돌 수 있음(막지는 않음)",
    kthInvalid: "KTH 무효 우회: 무효인 동안 위치 보호가 없습니다(범위 우회를 꺼도) — 기구가 끝까지 갈 수 있으니 모터를 기구에서 분리하세요 · 듀티 실행만 · 막지는 않습니다",
    liftHolding: "승강(H): 자잠김(또는 브레이크)이 없으면 제동·차단 때 포크가 내려갈 수 있음",
    unitsChanged: "콘솔 시작 뒤 차량 설정의 단위가 바뀜 — 화면의 바퀴 회전 환산은 옛 단위" },
  clearAdvice: "권장: 고장 해제 전에 VM 을 끄세요(주말 인계 6.5 절) · 막지는 않습니다",
  physicalSetup: { "": "물리 구성(선택)", coupled: "기구 결합", decoupled: "모터 분리", lifted: "바퀴 들어 올림" },
  start: "시작",
  stop: "STOP",
  disarm: "DISARM",
  clear: "고장 해제",
  cause: "원인(선택)",
  chipsMcu: "MCU 확인 우회",
  chipsHost: "호스트 우회",
  noBypass: "우회 없음",
  notReady: "보드 준비 안 됨",
  ready: "준비됨",
  phase: { recover: "직전 결과 확인", set: "설정 전송", arm: "무장", prep: "축 준비", first: "첫 명령 확인",
    drive: "구동", stop: "정지 중", rest: "멈춘 자리 관측", closed: "닫힘" },
  result: "결과",
  verdictRun: "실행·정리",
  verdictHold: "위치 유지 판정",
  verdictDistance: "회전 수·카운트 정지 판정",
  verdictMeasure: "이동량",
  verdictNone: "해당 없음",
  holdResult: { met: "목표에 머묾", unmet: "목표에 머물지 못함", failed: "실패", undecidable: "판정 불가",
    held: "판정 보류" },
  distanceResult: { reached: "도달", held: "잠정 도달 뒤 확인 못 함", waiting: "확인 대기",
    failed_loss: "확인 중 센서 끊김", missed: "도달 전에 끝남", failed_continuity: "카운트 연속성 깨짐" },
  // an MT count crossing is no verified motion (plan 4.5 decision 7): the same verdict, its words by source
  distanceResultMt: { reached: "카운트 기준 도달" },
  measureWithheld: "보류(믿을 기준 없음)",
  resultMissing: "판정 불가(보드 결과를 받지 못함)",
  startWords: { accepted: "받아들임", confirmed_by_result: "보드 결과로 확인", unconfirmed: "확인 못 함",
    no_drive_confirmed: "구동 안 함" },
  problems: { home_not_open: "호밍은 H(승강)의 KTH 원천에서만 됩니다 — 축·원천을 바꾸거나 모드를 바꾸세요",
    home_down_sign: "내리는 방향은 −1 또는 +1", home_cap: "듀티 상한은 0 보다 큰 숫자로", home_ilim: "전류 제한은 0 보다 큰 숫자(A)로",
    home_rps: "속도는 0 보다 큰 숫자로", home_backoff_turns: "올림 회전은 0 보다 큰 숫자로", home_still_s: "바닥 판정 시간은 0 보다 큰 숫자로",
    home_slow_ratio: "바닥 속도 비율은 0 과 1 사이 숫자로", home_bottom_a: "바닥 전류는 0 보다 큰 숫자(A)로",
    speed_rps: "목표 rev/s 를 0 이 아닌 숫자로(부호가 방향)", speed_cap: "듀티 상한은 0 보다 크고 1.0 이하로",
    speed_not_open: "속도 유지는 바퀴(L·R)의 MT 원천에서만 됩니다 — 축·원천을 바꾸거나 모드를 바꾸세요",
    speed_kp: "속도 kp 는 0 이상의 숫자로", speed_ki: "속도 ki 는 0 이상의 숫자로", run_ilim: "전류 제한은 0 이상의 숫자(A)로",
    ramp_s: "올림·내림 시간은 0 이상의 숫자로", count_sign: "센서 방향(+1 / −1)을 고르세요", hold_target: "위치 유지 목표를 고르세요",
    hold_value: "목표 값(정수 카운트)을 넣으세요", hold_cap: "출력 상한은 숫자로", hold_deadband: "허용 오차는 정수 카운트로",
    stop_turns: "회전 수는 0 보다 큰 숫자로", stop_turns_too_small: "회전 수가 한 카운트보다 작습니다",
    stop_counts: "카운트는 1 이상 2³¹−1 이하의 정수로",
    no_motor_cpr: "이 바퀴는 설정에 모터축 CPR 이 없습니다 — 카운트 정지를 쓰세요(위치 유지 불가)",
    kth_invalid_feedback: "KTH 무효 우회 중에는 거리 정지·위치 유지·측정을 쓸 수 없습니다 — 듀티 실행만 됩니다",
    duty: "출력(듀티)을 숫자로 넣으세요", duty_too_small: "출력이 너무 작습니다(0.0001 이상)", seconds: "시간을 넣으세요",
    hold_kp: "세기(비례)는 숫자로", hold_ki: "누적 보정(적분)은 숫자로", hold_kd: "감쇠는 숫자로",
    hold_min_duty: "최소 출력은 숫자로", bench_duty_max: "보드 출력 한도는 숫자로",
    bench_time_max: "보드 연속 출력 한도는 숫자로",
    window: "창 아래·위를 넣으세요", busy: "실행 중입니다" },
  runBypass: "실행 당시 우회",
  runBypassHost: "실행 당시 호스트 우회",
  kthSeenRow: "구동 중 KTH 무효",
  kthSeen: { true: "있었음(위치 수치 없음)", false: "보지 못함(유효가 증명된 것은 아님)", null: "결과를 받지 못해 확인 못 함" },
  previousRun: "직전 결과(회수)",
  copyError: "결과 사본 저장 실패(판정은 그대로)",
  rest: "멈춘 자리",
  restSettled: "100 Hz 관측에서 0.5 초 동안 마지막 값 ±2 카운트 안(정지 뒤 깜빡임 허용)",
  restUnchanged: "100 Hz 관측에서 0.5 초 동안 카운트 그대로(MT 는 읽기 신선도 확인 못 함)",
  holdInside: "허용 오차 안 관측",
  units: "단위",
  restLinkEnd: { reopened: "관측 중 보드 연결을 다시 열어 확인 못 함",
    link_reopened: "관측 중 보드 연결을 다시 열어 확인 못 함", link_lost: "관측 중 보드 연결이 끊겨 확인 못 함",
    rebooted: "관측 중 보드가 다시 시작돼 확인 못 함", changed: "관측 중 보드 연결 상태가 바뀌어 확인 못 함" },
  restNote: { reopened: "관측 중 보드 연결을 다시 엶", link_reopened: "관측 중 보드 연결을 다시 엶",
    link_lost: "관측 중 보드 연결 끊김", rebooted: "관측 중 보드 재부팅", disarm: "관측 중 무장 해제 요청(기록만)",
    tool_exit: "관측 중 도구 종료", stop: "관측 중 정지 요청(기록만)",
    bench_stop: "관측 중 벤치 정지 요청(기록만)", bench_disarm: "관측 중 무장 해제 요청(기록만)",
    lease_lost: "관측 중 조종권 잃음(기록만)", lease_expired: "관측 중 조종권 만료(기록만)",
    disconnected: "관측 중 화면 연결 끊김(기록만)", control_boundary: "관측 중 조종 경계(기록만)" },
  restWhy: { no_sample: "표본 없음", continuity: "카운트 연속성 깨짐", evidence_age: "센서 증거가 오래됨",
    too_short: "관측이 짧음" },
  boardCause: "보드가 끝낸 이유",
  recordComplete: "기록 완료",
  firstCommand: "첫 명령",
  labels: "참고",
  notes: { brake_end_unseen: "제동 끝을 1 초 동안 보지 못함", result_pair_absent: "결과 표본이 0.15 초 늦음" },
  ok: "정상",
  notOk: "실패",
  noResult: "아직 결과 없음",
  graph: "최근 10 s",
  replyRefused: "거부",
  replyOk: "받음",
};

// The bench back end's detail words (B1: bench_run refusals the server explains in ``detail``).
export function benchDetailText(detail) {
  const d = String(detail ?? "");
  if (d.startsWith("count_sign")) return "센서 방향(+1 / −1)을 고르세요";
  return d;
}
