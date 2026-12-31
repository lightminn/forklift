// The real panel's recognition group (10b-1, docs/plans/2026-12-04-p8b-real-b-wiring.md 4-5): observe, the candidate
// table, the candidate registration and what the confirmation and the submit carry for it. The decisions are here;
// realpanel_dom.js draws and sends.

// real_status.recognition.observe.status -> the line shown (plan 3.5: progress, results, discards)
export const OBSERVE_TEXT = {
  observing: "프레임을 모으는 중",
  computing: "판정하는 중",
  candidate: "후보 하나를 찾았습니다",  // registrable or not: the candidate table says (Codex 10b-1 round 1 P2-6)
  several: "후보가 여럿입니다 · 표에서 골라 등록하세요(추천 표시는 참고만)",
  low_confidence: "신뢰도가 낮은 후보입니다 · 경고를 보고 등록할 수 있습니다",
  none: "팔레트를 찾지 못했습니다",
  b_unresolved: "범위 안에 판정할 수 없는 물체가 있습니다",
  registered_from_map: "지도에 놓은 자리로 등록해 이 관측은 쓰지 않습니다",
  b_distance_out: "관측 거리가 승인 구간 밖입니다",
  c_result: "후보 하나를 찾았습니다",
  c_unresolved: "팔레트를 찾지 못했습니다",
  c_ambiguous: "다른 팔레트로 보이는 물체가 함께 있습니다 · 다시 관측하세요",
  parent_invalid: "판정 중 B 인계가 끝났습니다 · B 부터 다시 하세요",
  stop_ended: "관측 중 차가 움직였습니다",
  frames_short: "제한 시간 안에 프레임이 모이지 않았습니다",
  stop_changed: "관측 중 정지 구간이 바뀌었습니다",
  relocalized: "관측 중 위치를 다시 잡았습니다",
  mount_changed: "관측 중 카메라 장착 기록이 바뀌었습니다",
  correction_moved: "관측 중 위치 보정이 허용보다 크게 바뀌었습니다",
  range_changed: "지금 위치 보정으로 다시 보니 범위 판정이 달라졌습니다",
  camera_changed: "관측 중 카메라 연결이 바뀌었습니다",
  worker_failed: "판정 중 오류가 났습니다",
  outside_recognition_range: "팔레트 중심이 인식 범위 밖입니다",
  face_direction: "팔레트 앞면이 접근 방향과 맞지 않습니다",
  opening_blocked: "포크 구멍이 막혀 있습니다",
  range_revision_changed: "관측 중 인식 범위가 바뀌었습니다",
  lease_changed: "조종 권한이 바뀌어 관측과 후보를 버렸습니다",
  field_recovery: "현장 복구로 관측과 후보를 버렸습니다",
  placement_changed: "팔레트를 다시 놓아 관측과 후보를 버렸습니다 · 다시 관측하세요",
};

// A candidate's or registration's warnings (bundle 3, plan docs/plans/2026-12-05-recognition-attempt.md 3): shown,
// never blocking
export const WARN_TEXT = {
  unconfirmed: "형상 미확정",
  opening_unobserved: "구멍 관측 부족",
  distance: "관측 거리 승인 구간 밖",
  vote_short: "표 부족",
  frames_short: "프레임 부족",
  spec_provisional: "규격 임시값",
  oversize_in_range: "범위 안 큰 물체",
  correction_moved: "관측 뒤 위치 보정 변화",
  evidence_pending: "실차 검증 근거 대기",
  // 10b-2
  slam_bound_unqualified: "위치 오차 계획값",
  mount_unmeasured: "카메라 장착 공칭값",
  floor_refitted: "바닥이 설정과 달라 다시 잡음(카메라가 움직였거나 바닥이 꺾임)",
  blade_way_unseen: "포크가 지나갈 자리를 다 보지 못함 · 다시 관측하거나 직접 확인",
  floor_not_found: "일부 프레임에서 바닥을 못 잡아 설정값으로 읽음",
  b_stand_moved_back: "정지 지점 뒤로 이동",
  handoff_not_durable: "인계 메모리에만 있음",
  b_too_close: "B 출발이 가까움",
  b_reverse: "B 후진 포함",
  b_backs_off: "팔레트가 가까워 먼저 물러남",
  b_reads_first: "물러난 자리에서 팔레트를 보고 길을 다시 찾음",
  b_short_turns: "좁아서 짧게 앞뒤로 움직여 자리를 잡음",
  // plan 2026-12-17: the pallets seen beside the target
  other_pallet_close: "옆 팔레트 가까이 지남",
  platform_unseen_side: "플랫폼은 잰 크기만 피함",
  fork_trial_nominal: "포크 공칭 기하",
  // 10b-3a: C's shortfalls (Codex impl round 1)
  c_unconfirmed: "C 형상 미확정",
  c_low_votes: "C 표 부족",
  c_spread_wide: "C 관측 퍼짐 큼",
  c_competitor_seen: "다른 물체 한 번 보임",
  openings_unseen: "포크 구멍을 다 보지 못함",
  c_legs_unseen: "다리 깊이는 흐릿함 · 자리는 여러 장이 같음",
  // plan 2026-12-07: B registers the approach only; C carries the insertion at low confidence
  b_opening_blocked: "B 에서 포켓 막힘 관측",
  b_openings_unverified: "B 에서 포켓 관통 미확인",
  // 10b-3a-ii: the C registration's nominal fit and budget
  d7_budget: "명목 오차 예산 초과",
  fork_fit_estimated: "포켓 벽 추정값",
  fork_config_unmeasured: "포크 날 공칭 간격",
  // 10b-3b-2: the C mission's warnings (adoption, transition, insert) -- the run goes on
  depth_estimated: "팔레트 깊이 명목값",
  hold_budget: "위치 유지 한도 넘는 경로",
  case_reverse_unapproved: "C 접근에 후진 포함",
  support_short_predicted: "받침 길이 부족 예상",
  c_odom_terms_nominal: "C 주행 오차 명목값",
  insert_end_off_target: "삽입 끝 목표 어긋남",
  insert_end_not_fitting: "포크가 포켓 벽에 닿은 것으로 계산됨 · 그대로 듦",
  short_of_lift_minimum: "얕게 넣고 들기",
  pocket_height_estimated: "포켓 높이 추정값",
  lift_sample_unusable: "승강 측정값 없음",
  steer_response_nominal: "조향 축 응답 명목값",
  c_hold_retry: "위치 유지 만료 뒤 같은 C 재시도",
  insert_gap_narrow: "포크와 포켓 벽 사이 틈이 2.5 cm 보다 좁음 · 그대로 넣음",
};

export function warnText(w) {
  return WARN_TEXT[w] ?? w;
}

export const OBSERVE_ONLY_NOTICE = "관측만 — 인식 승인 전이라 등록·구동은 막혀 있음";

export function recognitionOf(status) {
  return status && status.recognition ? status.recognition : null;
}

// The observe line, or "" when there is none to show.
export function observeText(status) {
  const o = recognitionOf(status)?.observe;
  if (!o) return "";
  const text = OBSERVE_TEXT[o.status] ?? o.status;
  const have = o.status === "observing" ? ` (${o.have ?? 0}/${o.n})` : "";
  const frames = Array.isArray(o.frames) && o.frames[0] < o.frames[1] ? ` (프레임 ${o.frames[0]}/${o.frames[1]})` : "";
  const warn = (o.result_warnings ?? []).map(warnText).join(", ");
  return `관측 #${o.observe_id} · ${o.pallet_id} · ${text}${have}${frames}${o.reason ? ` · ${o.reason}` : ""}`
    + (warn ? ` · 경고: ${warn}` : "");
}

export function observeOnlyNotice(status) {
  return recognitionOf(status)?.observe_only ? OBSERVE_ONLY_NOTICE : "";
}

// The candidate table's rows: id, stage, map x, y, yaw (degrees), votes, confidence, warnings, whether it is the
// suggested one, whether it can be registered and why not -- grouped by pallet, by rank inside (bundle 3 plan 3; the
// operator picks by id, the suggestion is never registered by itself).
export function candidateRows(status, whyText = (r) => r) {
  const rec = recognitionOf(status);
  if (!rec) return [];
  const list = (rec.candidates ?? []).map((c, i) => ({ c, i }));
  list.sort((a, b) => String(a.c.pallet_id).localeCompare(String(b.c.pallet_id))
    || (a.c.rank ?? a.i) - (b.c.rank ?? b.i) || a.i - b.i);
  return list.map(({ c }) => {
    const f = Array.isArray(c.face_map) ? c.face_map.map(Number) : null;
    return {
      id: c.candidate_id, stage: c.stage, pallet: c.pallet_id,
      where: f ? `(${f[0].toFixed(2)}, ${f[1].toFixed(2)}) m · ${((f[2] * 180) / Math.PI).toFixed(1)}°` : "—",
      votes: c.votes, registrable: Boolean(c.registrable),
      confidence: c.confidence === "low" ? "낮음" : "높음",
      warnings: (c.warnings ?? []).map(warnText),
      suggested: Boolean(c.suggested && c.registrable),
      why: c.registrable ? "" : (c.why ? whyText(c.why) : (rec.approved ? "" : OBSERVE_ONLY_NOTICE)),
      expires: `${Number(c.expires_in_s).toFixed(0)} s`,
    };
  });
}

// The vehicle's recognition registration's warnings, as texts (never blocking).
export function registrationWarnings(status) {
  const r = recognitionOf(status)?.registration;
  return r ? (r.warnings ?? []).map(warnText) : [];
}

// The running C mission's warnings, as texts (10b-3b-2; never blocking).
export function missionWarnings(status) {
  return [...(status?.b_mission_warnings ?? []), ...(status?.c_mission_warnings ?? [])].map(warnText);
}

// 10b-3b-3: the C hold retry's line, from the vehicle's retry state now (never from the end's reason alone).
const RETRY_STEP = {
  pending: "정지를 확인하는 중",
  standing: "지금 자리에서 재위치추정을 마치면 같은 C 를 다시 등록합니다",
  bound: "같은 C 를 다시 등록했습니다 · C 확인 뒤 제출하세요",
};
const RETRY_END = {
  exhausted: "재시도 횟수를 다 써서 B 부터 다시 하세요",
  no_relocalization: "재위치추정이 열리지 않아 B 부터 다시 하세요",
  parent_moved: "정지 자리에서 움직여 B 부터 다시 하세요",
  odometry_broken: "주행거리계가 끊겨 B 부터 다시 하세요",
  relocalized: "다른 재위치추정이 있어 B 부터 다시 하세요",
  field_recovery: "현장 복구가 있어 B 부터 다시 하세요",
};
export function retryLine(status) {
  const rt = status?.c_retry;
  if (!rt) return "";
  if (rt.record) {
    return `C 재시도 ${rt.record.count}/${rt.max} · ${RETRY_STEP[rt.record.state] ?? rt.record.state}`;
  }
  if (rt.last) return `C 재시도 끝 · ${RETRY_END[rt.last.why] ?? `B 부터 다시 하세요(${rt.last.why})`}`;
  return "";
}

// docs/design/2026-12-22-c-relook-mission-path.md 2.4, 2.6: the vehicle's own C relook -- the move it shows before it
// leaves (direction and distance), the move under way, the C after it, or why the person decides now.
// docs/plans/2026-12-23-c-near-read.md 4: what it goes nearer for, and what the last look left unsure.
const RELOOK_FOR = {
  place: "팔레트 자리가 확실하지 않아", openings: "포크 구멍이 다 보이지 않아", blocked: "포크 구멍이 막힌 것처럼 보여",
};
const RELOOK_UNSURE = {
  place: "팔레트 자리가 확실하지 않습니다", openings: "포크 구멍을 다 보지 못했습니다",
};
const RELOOK_WHY = {
  hull_too_close: "팔레트까지 더 다가갈 자리가 없습니다", tip_too_close: "팔레트까지 더 다가갈 자리가 없습니다",
  surface_too_close: "앞에 있는 물건까지 더 다가갈 자리가 없습니다",
  ahead_unseen: "카메라 거리가 잘 안 잡혀 더 다가가지 않았습니다 · 렌즈가 가렸는지, 어두운지 보세요",
  lens_too_close: "이미 가까이 와 있습니다", outside_area: "움직일 수 있는 범위의 끝입니다",
  opening_blocked: "포크 구멍이 막혀 있습니다", relook_spent: "앞뒤로 움직이며 봐도 팔레트를 못 읽었습니다",
  few_reads: "서로 맞는 읽기가 모자랍니다", c_ambiguous: "팔레트가 둘로 보입니다", c_unresolved: "팔레트로 확인되지 않습니다",
  blade_way: "포크가 지나갈 자리에 물건이 보입니다", blade_way_blocked: "포크가 지나갈 자리에 물건이 보입니다", insert_aside: "카메라로 보니 포크가 팔레트 다리에 닿을 것 같습니다", stopped: "정지를 눌렀습니다", lease_changed: "조종 권한이 바뀌었습니다",
  lease_lost: "조종 권한이 없습니다", relocalized: "차의 위치를 다시 잡았습니다", odometry_broken: "바퀴 위치가 끊겼습니다",
  drop_changed: "내려놓을 자리가 바뀌었습니다", not_read_again: "다시 봤을 때 팔레트를 못 읽었습니다",
  handoff_gone: "차가 선 자리에서 움직였습니다", handoff_not_made: "차가 다 섰는지 확인하지 못했습니다", b_plan_changed: "팔레트 앞까지 가는 길이 계속 바뀝니다",
  not_read_back: "뒤로 물러난 자리에서 카메라가 팔레트를 못 읽었습니다",
  not_in_line: "다시 다가가도 팔레트와 반듯하게 서지 못했습니다", cusp_off_tolerance: "가던 길에서 멈춘 뒤 더 나아가지 못했습니다",
  mid_leg_stall: "가던 길에서 멈춘 뒤 더 나아가지 못했습니다", b_off_path: "길에서 자꾸 벗어납니다", cross_track_off: "길에서 자꾸 벗어납니다",
  invalid_start: "선 자리가 팔레트나 장애물에 너무 가까워 길을 못 냅니다", no_path: "팔레트까지 가는 길을 못 찾았습니다",
  b_fork_clearance: "팔레트에 너무 가까워 다시 다가갈 길을 못 냅니다",
};
const NO_WAY_IN = /^prepare:known:(blocked_by_pallet:[^:]*:)?(approach|insert):/;
// one press (docs/plans/2026-12-25-one-press-camera.md): what stopped the vehicle going on by itself, for the person
export function goesOnWhy(status) {
  const why = status?.c_relook?.why ?? "";
  const says = RELOOK_WHY[why] ?? RELOOK_WHY[why.split(":").at(-1)]
    ?? (why.startsWith("real:") ? "팔레트로 가던 중 차가 스스로 멈췄습니다" : NO_WAY_IN.test(why) ? "팔레트로 들어가는 길이 막혀 있습니다" : why); // the stop itself has its own line
  return why === "not_in_line" ? `${says}${outOfLine(status.c_relook)}` : says;
}
// how far aside and turned the camera last had the pallet: " (옆 5 cm, 3° 어긋남)"
function outOfLine(rl) {
  const at = rl.lines?.at(-1);
  if (!Number.isFinite(at?.side_m) || !Number.isFinite(at?.yaw_deg)) return "";
  return ` (옆 ${Math.round(Math.abs(at.side_m) * 100)} cm, ${Math.round(Math.abs(at.yaw_deg))}° 어긋남)`;
}
export function relookLine(status) {
  const rl = status?.c_relook;
  if (!rl) return "";
  if (rl.state === "observing" && rl.shut === "way_taken") {
    return `${rl.shut_step_m < 0 ? "뒤로 물러날" : "앞으로 다가갈"} 길에 무엇이 있어 비켜나기를 기다리며 다시 보는 중 · ${Math.floor(rl.shut_s ?? 0)}초째`;
  }
  if (rl.state === "observing" && rl.shut) {
    return `팔레트 앞에 무엇이 있어 비켜나기를 기다리며 다시 보는 중 · ${Math.floor(rl.shut_s ?? 0)}초째`;
  }
  if (rl.goes_on) {
    if (rl.state === "observing") return "팔레트 앞에서 카메라로 보는 중";
    if (rl.state === "going" && rl.why === "not_in_line") return `팔레트와 반듯하게 서려고 다시 다가가는 중 · ${rl.lines?.length ?? 1}번째${outOfLine(rl)}`;
    if (rl.why === "blade_way_blocked" && ["moved", "going"].includes(rl.state)) return "포크가 지나갈 자리에 물건이 보여 물러났다가 다시 읽는 중";
    if (NO_WAY_IN.test(String(rl.why)) && ["moved", "going"].includes(rl.state)) return "여기서는 팔레트로 들어가는 길이 없어, 자리를 옮겨 다시 읽는 중";
    if (rl.why === "not_read_back" && ["moved", "going"].includes(rl.state)) return "물러난 자리에서는 팔레트가 안 읽혀, 다시 다가가서 보는 중";
    if (rl.why === "insert_aside" && ["moved", "going"].includes(rl.state)) return "카메라로 보니 포크가 팔레트 다리에 닿을 것 같아, 물러났다가 다시 줄을 맞추는 중";
    if (rl.state === "read_back" || (rl.state === "going" && rl.why === "read_back")) return "팔레트를 읽었습니다 · 그 자리로 가는 길을 찾는 중";
    if (rl.state === "going") return rl.step === "way" ? (rl.why ? "가던 길에서 멈춰 길을 다시 정하는 중" : "길을 다시 정하는 중") : "팔레트를 읽었습니다 · 들어갈 준비를 하는 중";
    if (rl.state === "gone_in") return "";
    if (rl.why === "not_in_line" && ["waiting", "submitted", "moved"].includes(rl.state)) {
      return `팔레트와 반듯하게 서려고 뒤로 물러나는 중${outOfLine(rl)}`;
    }
  }
  const cm = Math.round(Math.abs(rl.step_m ?? 0) * 100);
  const dir = (rl.step_m ?? 0) > 0 ? "앞으로" : "뒤로";
  const moves = `이동 ${rl.moves ?? 0}번`;
  switch (rl.state) {
    case "observing": return `C 를 스스로 다시 보는 중 · ${moves}`;
    case "waiting": return `${RELOOK_FOR[rl.look_for] ?? "C 를 못 읽어"} ${dir} ${cm} cm 곧게 움직여 다시 봅니다 · ${rl.wait_s === 0 ? "곧" : `${rl.wait_s ?? 5} 초 뒤`} 출발`;
    case "submitted": return `${dir} ${cm} cm 곧게 움직이는 중`;
    case "moved": return `${dir} ${cm} cm 움직였습니다 · 다시 보는 중 · ${moves}`;
    case "read": return `다시 봐서 읽었습니다${RELOOK_UNSURE[rl.unsure] ? ` · ${RELOOK_UNSURE[rl.unsure]}` : ""} · C 를 확인하세요 · ${moves}`;
    case "person": return `스스로 다시 보기 끝 · 직접 판단하세요 (${RELOOK_WHY[rl.why] ?? rl.why ?? "?"}) · ${moves}`;
    default: return "";
  }
}

// 10b-3b-3 (Codex plan r1 P2-6): the vehicle registered the same C again by itself (no register ack); panel.registered
// takes it when the console holds no registration or an older one of that pallet in this session -- then the
// existing C confirmation and submit name it. null: nothing to take.
export function retryRegistered(status, registered, epoch) {
  const rt = status?.c_retry?.record;
  const reg = status?.recognition?.registration;
  if (!rt || rt.state !== "bound" || !reg || reg.stage !== "C" || reg.register_serial !== rt.register_serial
    || reg.pallet_id !== rt.pallet_id || status.session_epoch !== epoch) return null;
  if (registered && registered.session_epoch === epoch && (registered.pallet !== reg.pallet_id
    || !(registered.serial < reg.register_serial))) return null;
  return { session_epoch: epoch, revision: reg.targets_revision, pallet: reg.pallet_id, serial: reg.register_serial,
    stage: "C", scope: reg.scope, candidate_id: reg.candidate_id, pose: null };
}

// The candidate register request: the candidate's id only, never a pose (plan 3.2).
export function candidateRegisterFields(palletId, candidateId) {
  return { pallet_id: palletId, candidate_id: candidateId };
}

// panel.registered after a candidate registration's ack (plan 5.2); its pose comes with the targets.
export function recognitionRegistered(ack, epoch, palletId) {
  if (!ack || ack.t !== "ack" || !Number.isInteger(ack.targets_revision) || !Number.isInteger(ack.register_serial)) {
    return null;
  }
  return { session_epoch: epoch, revision: ack.targets_revision, pallet: palletId,
    serial: ack.register_serial, stage: ack.stage, scope: ack.scope, candidate_id: ack.candidate_id, pose: null };
}

export function isRecognitionRegistered(registered) {
  return Boolean(registered && (registered.stage === "B" || registered.stage === "C"));
}

// The registered pose from the targets (plan 5.2): "wait" until the targets of that revision come, "changed" when a
// newer revision came first (register again), else the [x, y, yaw] of the pallet.
export function registeredPose(registered, targets) {
  if (!registered || !targets || !Number.isInteger(targets.targets_revision)) return "wait";
  if (targets.targets_revision > registered.revision) return "changed";
  if (targets.targets_revision < registered.revision) return "wait";
  const p = (targets.pallets ?? []).find((x) => x.pallet_id === registered.pallet);
  const pose = p && (p.pose ?? null);
  if (!pose) return "changed";
  const v = [pose.x_m, pose.y_m, pose.yaw_rad];  // the targets message's pose (targets.py message)
  return v.map(Number).every(Number.isFinite) ? v.map(Number) : "changed";
}

// Whether this console's recognition registration is the vehicle's current one (plan 5.2: pallet, revision, serial
// and candidate -- the manual x, y, yaw inputs are not compared).
export function recognitionCurrent(registered, status) {
  const r = recognitionOf(status)?.registration;
  return Boolean(r && registered && registered.session_epoch === status.session_epoch && r.pallet_id === registered.pallet
    && r.targets_revision === registered.revision && r.register_serial === registered.serial
    && r.candidate_id === registered.candidate_id);
}

// Why the vehicle's recognition registration is no longer valid (Codex 10b-1 round 1 P2-3), or null.
export function registrationWhy(status) {
  const r = recognitionOf(status)?.registration;
  return r && r.valid === false ? (r.why ?? "invalid") : null;
}

// The third line of the six by the registration's stage (plan 5.3; scope cannot tell C from A).
export function thirdLine(stage, palletId) {
  const base = "팔레트 윗면과 등록 사각형 안에 다른 물체 없음";
  if (stage === "B") {
    return `팔레트 ${palletId} 가 화면의 후보 자리에 있고, 그 앞 통로에 다른 물체가 없으며, `
      + "B 관측부터 삽입이 끝날 때까지 팔레트·통로를 아무도 건드리지 않는다";
  }
  // Codex 3b-2 r1 P3 (R1): inside the region the LiDAR does not stop the insert -- the operator watches it
  if (stage === "C") {
    return `팔레트 ${palletId} 가 화면의 C 후보 자리에 있고, ${base}, B 관측 뒤 팔레트·통로를 아무도 건드리지 않았음`
      + " (삽입 중 등록 사각형 안은 LiDAR 가 장애물로 보지 않으니 현장에서 지켜봄)";
  }
  return base;
}

// The submit's fields: a recognition registration carries the serial the console showed (plan 3.4, 5.3).
export function submitFields(registered, palletId, destinationId, revision) {
  const f = { pallet_id: palletId, destination_id: destinationId, targets_revision: revision };
  if (isRecognitionRegistered(registered)) f.register_serial = registered.serial;
  return f;
}

// What a press depends on in the recognition group (plan 4: added to statusSig).
export function recognitionSig(status) {
  const rec = recognitionOf(status);
  if (!rec) return null;
  return [rec.observe ? rec.observe.observe_id : null,
    (rec.candidates ?? []).map((c) => [c.candidate_id, Boolean(c.registrable)]),
    rec.registration ? rec.registration.register_serial : null];
}
