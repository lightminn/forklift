// Drive to a spot on the survey map (docs/plans/2026-12-22-drive-to-spot.md D4, D5, D9): the decisions, pure (no DOM,
// no sockets). The bridge's state carries `goto` (its GotoSession.view(): map_id, zone, localize, snap, goal, status,
// ended, ready, handoff_ok) only in a --drive-map session. The page picks a spot (a click; a drag sets the heading),
// [이동] sends goto_set, a snap moved farther than 0.5 m asks a second press, and once the bridge says the truck may be
// handed over the page gives its lease to the goto client (lease_release handoff "goto") and keeps sending goto_watch
// every 0.25 s until the goal ends. [취소] is a STOP. After the end the page takes the lease back.
// Where the truck is (D8): when a look did not find it, a press at its place dragged to its front (goto_place) says so;
// when a look fits more than one place, each is drawn and a press on one chooses it.
import { screenToWorld } from "./mapview.js";

export const WATCH_MS = 250; // plan D5: the pressing page's keep-alive; the bridge stops after 1 s without it
export const STATE_LATE_MS = 1000; // plan D9: a state older than this turns the connection chip red
export const CHOICE_PX = 14; // a press on a drawn place's outline, or this near it, chooses it
export const TRUCK = { front: 1.29, rear: 0.17, half: 0.36 }; // the goto footprint about the rear axle, m (goto_drive.py)
export const MIDDLE_M = (TRUCK.front - TRUCK.rear) / 2; // the outline's middle, ahead of the rear axle
// a drawn place's number, [ahead of the rear axle, to its left], m: the first of these not taken by another number
const NUMBER_M = [[0.9, 0], [0.2, 0], [0.9, 0.25], [0.9, -0.25], [0.2, 0.25], [0.2, -0.25]];
const DRAG_PX = 12; // a shorter drag is a plain click: no heading asked

export const gotoOf = (state) => (state?.goto && typeof state.goto === "object" ? state.goto : null);

// plan D9: "차와 연결됨 · 상태 0.1 s 전" / late (red) / gone -- [kind, text] for the top bar's link chip
export function linkChip({ up, lastStateAtMs = null, nowMs = 0 }) {
  if (!up) return ["crit", "차와 끊김"];
  if (!Number.isFinite(lastStateAtMs)) return ["warn", "차와 연결됨 · 상태 없음"];
  const age = Math.max(0, nowMs - lastStateAtMs) / 1000;
  return [age * 1000 > STATE_LATE_MS ? "crit" : "ok", `차와 연결됨 · 상태 ${age.toFixed(1)} s 전`];
}

// The picked spot from a press and its release on the map: [x, y] and the heading the drag points (null: none asked).
export function pickFromGesture(view, w, h, down, up) {
  if (!view?.fitted) return null;
  const [x, y] = screenToWorld(view, w, h, down.x, down.y);
  if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
  return { xy: [x, y], yaw: dragYaw(down, up) };
}

// The heading a drag points, rad (null: too short to ask one). The screen's y grows down.
function dragYaw(down, up) {
  const drag = Math.hypot(up.x - down.x, up.y - down.y) >= DRAG_PX;
  return drag ? Math.atan2(-(up.y - down.y), up.x - down.x) : null;
}

// The client found the truck away from where the operator showed it (GotoSession.disputed): it can be shown again.
const disputed = (g) => {
  const look = g?.localize?.status === "accepted" ? g.localize.look : null;
  return Boolean(look && look.status === "accepted" && look.place_id && !look.held_shown);
};
// What is drawn as the truck's place is the operator's to deny ("none-right"): several places, or a disputed one.
export const placeDeniable = (g) => g?.localize?.candidates?.length > 1 || disputed(g);

// What a press on the map says about the truck's own place (D8): "choose" one of the places its look fits, "show"
// where it stands (a look did not find it, or what is drawn is not right -- noneRight), or null: nothing asked.
export function placeMode(g, { noneRight = false } = {}) {
  if (!g || g.goal?.handed) return null;
  const loc = g.localize ?? null;
  if (noneRight && placeDeniable(g)) return "show";
  if (loc?.candidates?.length > 1) return "choose";
  return loc && loc.status !== "accepted" && loc.look && loc.look.status !== "accepted" ? "show" : null;
}

// No place held: where the scans fit best, for the operator to say ({at, asks: hardly a wall fits where they showed it}); null else.
export function maybeHere(g) {
  const { localize: loc, place } = g ?? {};
  if (!loc || loc.status === "accepted" || g.goal?.handed || place && loc.look?.place_id !== place.place_id) return null;
  const at = loc.look?.asks ?? loc.look?.best;
  return at ? { at: at.pose, asks: Boolean(loc.look.asks) } : null;
}

// The truck's rear pose [x, y, yaw] from a press on its middle dragged to its front; null without a drag.
export function placeFromGesture(view, w, h, down, up) {
  const p = pickFromGesture(view, w, h, down, up);
  return p && p.yaw !== null ? [p.xy[0] - MIDDLE_M * Math.cos(p.yaw), p.xy[1] - MIDDLE_M * Math.sin(p.yaw), p.yaw] : null;
}

// Where each drawn place's number stands, map frame: inside its outline, 0.3 m from the ones before it, else as far
// from them as it goes.
export function placeNumbers(candidates) {
  const out = [];
  for (const [x, y, yaw] of candidates ?? []) {
    const at = NUMBER_M.map(([a, b]) => [x + a * Math.cos(yaw) - b * Math.sin(yaw), y + a * Math.sin(yaw) + b * Math.cos(yaw)]);
    const room = at.map((p) => Math.min(...out.map((q) => Math.hypot(p[0] - q[0], p[1] - q[1]))));
    const free = room.findIndex((d) => d > 0.3);
    out.push(at[free >= 0 ? free : room.indexOf(Math.max(...room))]);
  }
  return out;
}

// The candidate under a press (its index), or null; under several, the one whose number is nearest.
export function candidateHit(view, w, h, candidates, at) {
  if (!view?.fitted) return null;
  const [x, y] = screenToWorld(view, w, h, at.x, at.y);
  const grow = CHOICE_PX / view.scale;
  const numbers = placeNumbers(candidates);
  let best = null;
  (candidates ?? []).forEach(([px, py, yaw], i) => {
    const [dx, dy] = [x - px, y - py];
    const along = dx * Math.cos(yaw) + dy * Math.sin(yaw) - MIDDLE_M;
    const aside = dy * Math.cos(yaw) - dx * Math.sin(yaw);
    if (Math.abs(along) > MIDDLE_M + TRUCK.rear + grow || Math.abs(aside) > TRUCK.half + grow) return;
    const d = Math.hypot(x - numbers[i][0], y - numbers[i][1]);
    if (best === null || d < best.d) best = { i, d };
  });
  return best ? best.i : null;
}

// Why the last look found nothing (goto_drive.py's look: its own status, else the match's reason), in words.
const LOOK_TEXT = {
  no_scans: "라이다 스캔을 받지 못했습니다",
  no_mount: "라이다 설치 위치를 아직 받지 못했습니다",
  too_few_points: "보이는 벽이 너무 적습니다",
  no_overlap: "스캔이 지도의 벽과 겹치지 않습니다",
  few_inliers: "스캔이 지도의 벽과 맞지 않습니다",
  large_residual: "스캔이 지도의 벽과 어긋납니다",
  degenerate: "벽이 한쪽 방향뿐이라 위치가 정해지지 않습니다",
  not_converged: "맞춤이 한 자리로 모이지 않습니다",
  wide_cycle: "맞춤이 한 자리로 모이지 않습니다",
  not_unique: "맞춤이 한 자리로 모이지 않습니다",
  ambiguous: "가까이에 비슷하게 맞는 자리가 또 있습니다",
  bound: "찾아본 범위 끝에서 맞아 믿을 수 없습니다",
  moved: "맞추는 동안 차가 움직였습니다",
  not_chosen: "차가 있지 않다고 한 자리에만 맞습니다",
};
// the wheels' place kept where the scans alone did not say (goto_drive.py keep_place)
const KEPT_TEXT = {
  others_too_far: "비슷한 자리가 멀리 또 있어 바퀴로 온 자리로 갑니다",
  too_little_in_view: "벽과 꼭 맞지는 않지만 바퀴로 온 자리와 가까워 그 자리로 봅니다",
  where_it_drove_to: "벽과 잘 맞지는 않지만 조금밖에 안 달려 바퀴로 온 자리로 봅니다",
  less_on_the_walls: "지도와 다른 곳이 많아 바퀴로 온 자리에서 맞는 벽만으로 위치를 잡았습니다",
};
const SHOW_HINT = "지도에서 차가 있는 자리(차 한가운데)를 누른 채 차 앞쪽으로 끌어 주세요";
export const lookText = (look) => LOOK_TEXT[look?.status === "refused" ? look.reason : look?.status] ?? "스캔이 지도와 맞지 않습니다";

// The top line and the lines about the truck's own place; null: nothing to say.
function placeWords(g, { noneRight, askedGo, marking }) {
  const mode = placeMode(g, { noneRight });
  const loc = g.localize ?? null;
  const look = loc?.look ?? null;
  const place = g.place ?? null;
  if (place && !place.choose && look?.place_id !== place.place_id) {
    return { top: "알려준 자리에서 위치를 맞추는 중입니다 · 차를 세워 두세요" };
  }
  if (!mode) {
    if (loc?.status !== "accepted" || !look) return null;
    if (look.status === "accepted" && KEPT_TEXT[look.kept]) {
      return { warning: `${KEPT_TEXT[look.kept]} · 지도에 그려진 차 자리가 맞는지 보세요`,
        ...(look.corrected_m >= 0.005 ? { lines: [`위치를 ${fmtM(look.corrected_m)} 고쳤습니다`] } : {}) };
    }
    if (!look.place_id || !Number.isFinite(look.moved_m)) {
      // the whole map put the truck elsewhere than where it was drawn (goto_drive.py corrected_m)
      return look.corrected_m >= 0.005 ? { lines: [`위치를 ${fmtM(look.corrected_m)} 고쳤습니다`] } : null;
    }
    if (!look.held_shown) return { warning: "알려준 자리가 아닌 곳에서 위치가 잡혔습니다 · 지도에 그려진 차 자리가 맞는지 보세요" };
    return { lines: [`알려준 자리에서 ${fmtM(look.moved_m)} 떨어진 곳으로 위치를 잡았습니다`] };
  }
  if (mode === "choose" && place?.choose) return { top: "고른 자리로 위치를 맞추는 중입니다" };
  // the map's presses mark a pallet now: a drag asked for here would be one
  if (marking) return { top: "차 위치를 아직 모릅니다 · 지금 지도를 누르면 팔레트가 찍힙니다 · 차 자리를 알려주려면 [차 자리 찍기로]" };
  if (mode === "choose") {
    const n = loc.candidates.length;
    return { top: `${askedGo ? "아직 출발하지 않았습니다 · " : ""}지도에 맞는 자리가 ${n}곳입니다 · 차가 실제로 있는 자리를 누르세요` };
  }
  if (loc.status === "accepted") return { top: SHOW_HINT }; // the truck is not where it is drawn
  const maybe = maybeHere(g);
  if (maybe) {
    const drag = "다르면 차가 있는 자리를 누른 채 차 앞쪽으로 끌어 주세요";
    return { top: maybe.asks ? `벽과 잘 안 맞습니다, 그래도 여기인가요? · 맞으면 [여기가 맞습니다] · ${drag}`
      : `지도와 꼭 맞는 자리를 찾지 못해 가장 비슷한 자리를 그렸습니다 · 맞으면 [여기가 맞습니다] · ${drag}` };
  }
  const where = place && look?.place_id === place.place_id ? "알려준 자리에서도 " : "";
  return { top: `${where}위치를 찾지 못했습니다(${lookText(look)}) · ${SHOW_HINT}` };
}

// What a code from the bridge or the goto client means, in words (the top line).
export const REASON_TEXT = {
  // the client's localization (goto_localize)
  not_localized: "아직 지도에서 위치를 못 잡았습니다 · 차를 세워 두세요",
  encoders_restarted: "엔코더가 다시 시작됐습니다 · 차를 세워 두면 다시 맞춥니다",
  out_of_zone: "차가 이동할 수 있는 구역(점선) 밖입니다 · 손으로 구역 안에 옮기세요",
  wheels_unobserved: "바퀴 엔코더를 아직 확인하지 못했습니다 · 손으로 조금 앞뒤로 움직인 뒤 [이동]",
  // the snap (D4)
  no_spot: "그 근처에 차가 설 수 있는 자리가 없습니다",
  no_path: "그곳까지 갈 길이 없습니다",
  timeout: "길 찾기 시간이 다 됐습니다 · 조금 다른 곳을 찍어 보세요",
  plan_timeout: "길 찾기 시간이 다 됐습니다 · 조금 다른 곳을 찍어 보세요",
  // the drive's end
  lost: "가는 중 위치를 잃었습니다 · 차를 세워 다시 맞춘 뒤 새로 [이동]",
  no_belief: "위치 추정이 끊겼습니다 · 차를 세워 다시 맞춘 뒤 새로 [이동]",
  teleop_refused: "차가 원격 운전 모드로 들어가지 않았습니다 · 정지 상태면 재무장한 뒤 다시 [이동]",
  arm_refused: "차가 무장을 받지 않았습니다 · 위쪽의 무장 대기 이유를 확인하고 다시 [이동]",
  fix_not_sent: "차에 위치 맞춤 결과를 전하지 못해 멈췄습니다 · 다시 [이동]을 눌러 보세요",
  goal_missed: "목표에 섰다가 다시 확인한 위치가 세 번 모두 목표와 달라 멈췄습니다 · 남은 거리를 확인하세요",
  place_ambiguous: "지도에 맞는 자리가 둘 이상이라 멈췄습니다 · 차가 실제로 있는 자리를 지도에서 고르세요",
  left_teleop: "가는 중 운전 모드가 바뀌어 멈췄습니다 · 다시 가려면 [이동]",
  goto_watch_lost: "[이동]을 누른 화면의 신호가 끊겨 멈춰 기다립니다",
  place_changed: "차 위치를 새로 알려줘서 그 전의 이동은 끝냈습니다 · 다시 [이동]",
  // a leg's end (goto_drive.py, survey_tour.py's TourDriver)
  stalled: "한동안 나아가지 못해 멈췄습니다 · 차 앞뒤를 막은 것이 있으면 치우고 다시 [이동]",
  way_blocked: "길이 막혀 갈 길을 못 찾았습니다 · 막은 것을 치우거나 다른 곳을 찍어 다시 [이동]",
  steer_timeout: "조향이 목표 각도까지 돌지 않았습니다 · 바퀴가 걸렸는지 보고 다시 [이동]",
  stop_timeout: "방향을 바꾸려는데 차가 멈춘 것으로 확인되지 않았습니다 · 차가 선 뒤 다시 [이동]",
  not_standing: "차가 멈춘 것으로 확인되지 않아 끝냈습니다 · 차가 선 뒤 다시 [이동]",
  state_stale: "차량 상태가 끊겨 멈췄습니다 · 연결을 확인하고 다시 [이동]",
  feedback_missing: "속도나 조향 측정이 오지 않아 멈췄습니다 · 센서 표시를 확인하고 다시 [이동]",
  disarmed: "가는 중 무장이 풀렸고 다시 걸리지 않았습니다 · 위쪽의 정지 이유를 확인하고 다시 [이동]",
  teleop_not_entered: "차가 원격 운전 모드로 들어가지 않았습니다 · 재무장한 뒤 다시 [이동]",
  tracker_failed: "계획한 길에서 벗어나 멈췄습니다 · 다시 [이동]을 누르면 선 자리에서 새로 계획합니다",
  goto_page_gone: "[이동]을 누른 화면의 연결이 끊겨 멈춰 기다립니다",
  goto_time_over: "30분을 기다려도 지켜보는 화면이 돌아오지 않아 끝냈습니다 · 재무장한 뒤 다시 [이동]",
  goto_client_gone: "이동 클라이언트가 끊겨 넘기지 못했습니다 · 콘솔을 다시 시작하세요",
};
export const reasonText = (code) => (code ? REASON_TEXT[code] ?? REASON_TEXT[String(code).split(":")[0]]
  ?? `모르는 이유로 멈춰 있습니다(${code}) · 차와 주변을 확인하세요` : null);
// Why a goal ended: the client's own codes, else the bridge's stop in its words (stop_why.py); what to do about that
// one (a fault to clear, an e-stop to release, a re-arm) is the top line's to say.
export const endText = (ended) => (!ended?.reason ? null
  : ended.why && !REASON_TEXT[ended.reason] ? `${ended.why} · 화면 맨 위의 정지 안내대로 한 뒤 다시 [이동]` : reasonText(ended.reason));
// ends after which the truck's place is looked for anew
const LOST_ENDS = ["lost", "no_belief", "not_standing", "state_stale", "encoders_restarted"];
export const WARNING_TEXT = {
  near_slow: "장애물이 가까워 느리게 갑니다",
  way_again: "길이 막혀 다시 찾습니다",
  wait_scans: "라이다 값이 늦어 서서 기다립니다 · 들어오면 이어 갑니다",
  wait_place: "차 위치를 잠깐 놓쳐 서서 기다립니다 · 다시 잡으면 이어 갑니다",
  wait_state: "차의 답이 늦어 서서 기다립니다 · 돌아오면 이어 갑니다",
  lidar_off: "라이다를 꺼 두어 갈 수 없습니다 · 부품 표에서 라이다를 켜세요",
  layer_dead: "장애물 계산이 멈춰 갈 수 없습니다 · 원격조종 프로그램을 다시 켜세요",
  steer_short: "조향이 명령까지 다 안 돌아 선 각도로 달립니다",
  no_scans: "라이다 값이 들어오지 않아 서서 기다립니다 · 다시 들어오면 이어 갑니다",
  steer_estimate: "조향이 측정한 범위를 넘었습니다 · 여기서는 추정한 값으로 달립니다",
  // the client could not get closer, the truck already within 15 cm / 8° of the spot by its own pose
  short: "더 다가가지 못하고 15 cm 안에서 멈췄습니다 · 남은 거리를 확인하세요",
};
const PHASE_TEXT = { planning: "길 계획 중", driving: "가는 중", looking: "서서 위치 맞추는 중" };
const END_TEXT = { arrived: "도착", failed: "멈춤", stopped: "정지됨", returned: "조종권이 돌아옴", closed: "끝남" };

const fmtM = (m) => (m >= 1 ? `${m.toFixed(2)} m` : `${Math.round(m * 100)} cm`);

// The card: visible, the chip, the top line (why it stopped or cannot go), the lines, the buttons.
// The drive client ended and the console starts it again by itself, the truck standing meanwhile.
export const goneWords = (gone) => `차 자리를 찾는 프로그램이 꺼져 다시 켜고 있습니다 · ${gone.times}번째 · 까닭: ${gone.why} · 차는 서서 기다립니다`;

// sent: the goal_id this page set (null: none); pick: the spot picked on the map ({xy, yaw}) or null; marking: map
// presses mark a pallet now, so the card does not ask for a spot.
// noneRight: the operator said the truck is not where it is drawn; askedGo: [이동] pressed before the truck's place was.
export function gotoCard(g, { hasLease = false, pick = null, sent = null, pending = false, marking = false, noneRight = false, askedGo = false } = {}) {
  if (!g) return { visible: false };
  const goal = g.goal ?? null;
  const loc = g.localize ?? null;
  const lines = [];
  const buttons = [];
  let top = null;
  let warning = null;
  let chip = ["", "대기"];
  if (g.refused && g.child !== true) {
    // the goto client read another map or drive area than the bridge: the files changed as the session began
    return { visible: true, chip: ["crit", "이동할 수 없음"], lines, buttons, warning,
             top: "지도 파일이 바뀌었습니다 · [이동 모드]를 다시 누르세요" };
  }
  if (g.child_gone) {
    return { visible: true, chip: ["warn", "다시 켜는 중"], lines, buttons, warning, top: goneWords(g.child_gone) };
  }
  const mine = Boolean(goal && sent && goal.goal_id === sent);
  const mode = placeMode(g, { noneRight });
  const place = placeWords(g, { noneRight, askedGo, marking });
  const ended = g.ended ?? null;
  if (!goal) {
    if (ended) {
      const end = ended.end;
      const short = end === "arrived" && ended.warning === "short";
      chip = [end === "arrived" ? (short ? "warn" : "ok") : "crit", short ? "약속 안에 도착" : END_TEXT[end] ?? String(end)];
      if (short) warning = WARNING_TEXT.short;
      if (end === "arrived") lines.push(Number.isFinite(ended.error_m) ? `도착 · 위치 추정으로 ${fmtM(ended.error_m)} 남음` : "도착");
      else top = endText(ended) ?? END_TEXT[end] ?? String(end);
      if (g.ready && LOST_ENDS.includes(ended.reason)) { // looked for again since, and found
        chip = ["ok", "위치 다시 잡힘"];
        lines.push(`지난 이동: ${top}`);
        top = null;
      }
    }
    // the wheels first: until both MTs turned once no speed is measured and the truck cannot be seen standing
    if (g.wheels_ok === false) top ??= reasonText("wheels_unobserved");
    else if (place?.top) {
      // the last goal's end keeps its chip; what is asked of the operator now is the top line
      if (top) lines.push(top);
      top = place.top;
      if (!ended) chip = ["warn", mode === "choose" ? "차 자리 고르기" : "차 위치 모름"];
    }
    else if (!loc || loc.status !== "accepted") top ??= reasonText(loc?.reason ?? "not_localized");
    else if (loc.in_zone !== true) top ??= reasonText("out_of_zone");
    if (place?.lines) lines.push(...place.lines);
    warning ??= place?.warning ?? null;
    if (g.ready) {
      if (!ended) chip = ["ok", "위치 잡힘"];
      const again = ended && ended.end !== "arrived";
      if (pick) lines.push(again ? `찍은 곳이 남아 있습니다 · 다시 가려면 [이동]${marking ? "" : ", 바꾸려면 지도에서 다른 곳을 누르세요"}` : "찍은 곳으로 갈 수 있으면 [이동]");
      else if (!marking) lines.push("지도에서 갈 곳을 누르세요 · 끌면 도착 방향");
    }
    // undecided: the press is taken and answered with what is missing
    buttons.push({ kind: "go", label: "이동", enabled: Boolean(((g.ready && mode !== "show") || mode === "choose") && pick && hasLease && !pending) });
    if (maybeHere(g)) buttons.push({ kind: "it-is-here", label: "여기가 맞습니다", enabled: Boolean(hasLease && !pending) });
    if (placeDeniable(g)) {
      const [say, back] = loc.candidates?.length > 1 ? ["표시된 곳에 없음", "표시된 자리 다시 보기"] : ["차 위치 다시 알려주기", "잡힌 위치 그대로"];
      buttons.push({ kind: "none-right", label: noneRight ? back : say, enabled: Boolean(hasLease && !pending) });
    }
    if (!hasLease) lines.push("조종 권한을 받아야 [이동]을 누를 수 있습니다");
    if (g.erased === null) lines.push("지운 물건의 기록이 없어 현장 기록의 구역 안에서만 이동합니다 · 넓히려면 지도를 다시 만드세요");
    if (g.erased > 0) lines.push("점으로 채운 자리는 조사 때 있던 물건을 지운 곳이라 지나가지 않습니다");
    if (g.steer_table) lines.push(`조향 표: ${g.steer_table}`);
    return { visible: true, chip, top, lines, buttons, warning };
  }
  const snap = g.snap && g.snap.goal_id === goal.goal_id ? g.snap : null;
  const st = g.status ?? null;
  if (snap?.pose && Number.isFinite(snap.length_m)) {
    lines.push(`길 ${fmtM(snap.length_m)}${Number.isFinite(snap.free_m) ? ` · 방향 없이 가면 ${fmtM(snap.free_m)}(끌지 않고 누르기)` : ""}`);
  }
  if (place?.top) {
    chip = ["warn", mode === "choose" ? "차 자리 고르기" : "차 위치 모름"];
    top = place.top;
  } else if (goal.handed) {
    chip = ["warn", PHASE_TEXT[st?.phase] ?? "자동 운전 중"];
    if (Number.isFinite(st?.remaining_m)) lines.push(`남은 거리 ${fmtM(st.remaining_m)}`);
    warning = st?.warning ? WARNING_TEXT[st.warning] ?? st.warning : null;
    if (warning && Number.isFinite(st.waited_s)) warning += ` (${Math.floor(st.waited_s)}초째)`;
    // no page watches it: it stands with its goal kept. The page back within 10 s is enough, later somebody presses
    if (goal.waiting) {
      chip = ["warn", "멈춰 기다리는 중"];
      top = `${reasonText(goal.waiting.why)} · ${goal.waiting.press ? "주변을 보고 [이어 가기]를 누르면 이어서 갑니다" : "신호가 돌아오면 스스로 이어 갑니다"}`;
      if (goal.waiting.press) buttons.push({ kind: "resume", label: "이어 가기", enabled: true });
    }
    // the way it wants to go does not open from where it stands; too near to back off by itself (Codex 2026-12-22)
    if (g.held && !goal.waiting) {
      const what = g.held.blocked === "occupied" ? "장애물이 너무 가깝습니다" : "차 옆에 비었는지 모르는 칸이 있습니다";
      top = `${g.held.side === "behind" ? "뒤로" : "앞으로"} 출발하지 못하고 있습니다 · ${what} · 계속 서 있으면 [취소] 뒤 원격조종으로 조금 떼어 놓으세요`;
    }
    // plan (a): cells beside the truck with no fresh scan evidence, judged on the survey map instead
    const fb = g.permit_fallback ?? null;
    if (fb?.unseen_blocks === false) {
      lines.push("라이다가 못 본 곳은 막지 않습니다. 옆에서 지켜봐 주세요");
      if (fb.off) warning ??= "위치 확인이 끊겨 지도의 벽으로는 서지 않습니다 · 멈춰서 다시 확인할 때까지 특히 지켜봐 주세요";
    }
    if (fb && fb.free > 0) warning ??= `지금 라이다 값이 없는 차 옆 ${fb.free}칸을 지도 값으로 판단 중${fb.estimated ? " · 맞춤 오차는 추정값" : ""}`;
    // the look holds at another place of the map too: the survey's free cells are not used until one is left
    else if (fb?.off === "ambiguous") warning ??= "지도에 비슷한 자리가 또 있어 지도 값을 쓰지 않습니다 · 목표 앞에서 멈출 수 있습니다";
    if (place?.lines) lines.push(...place.lines);
    if (!mine) lines.push("다른 화면이 보낸 이동입니다");
  } else if (!snap) {
    chip = ["", "갈 자리 찾는 중"];
  } else if (!snap.pose) {
    chip = ["crit", "갈 수 없음"];
    top = reasonText(snap.reason);
    if (g.erased > 0) lines.push("점으로 채운 자리는 조사 때 있던 물건을 지운 곳이라 지나가지 않습니다");
    if (pick) lines.push("새로 찍은 곳으로 [이동]");
    else if (!marking) lines.push("지도에서 다른 곳을 누르세요");
    buttons.push({ kind: "go", label: "이동", enabled: Boolean(g.ready && pick && hasLease && !pending) });
  } else if (snap.confirm && !goal.confirmed) {
    chip = ["warn", "옮긴 자리 확인"];
    lines.push(`찍은 곳에서 ${fmtM(snap.moved_m ?? 0)} 옮긴 자리입니다 · 한 번 더 누르면 그리로 갑니다`);
    buttons.push({ kind: "confirm", label: "옮긴 자리로 이동", enabled: Boolean(mine && hasLease && !pending) });
  } else {
    chip = ["warn", g.handoff_ok ? "차에 넘기는 중" : "넘길 준비 중"];
    if (Number.isFinite(snap.moved_m) && snap.moved_m > 0.005) lines.push(`찍은 곳에서 ${fmtM(snap.moved_m)} 옮긴 자리로 갑니다`);
  }
  if (g.steer_table) lines.push(`조향 표: ${g.steer_table}`);
  buttons.push({ kind: "cancel", label: "취소 (정지)", enabled: true });
  return { visible: true, chip, top, lines, buttons, warning };
}

// What the page does on its own this frame: give the lease over once the bridge allows it, keep watching while the
// goal it set is live, take the lease back once that goal ended. done: {released, reclaimed} goal ids already acted on.
export function gotoActions(g, { hasLease = false, sent = null, done = {} } = {}) {
  const goal = g?.goal ?? null;
  const live = Boolean(goal && sent && goal.goal_id === sent);
  const release = live && g.handoff_ok === true && hasLease && done.released !== sent;
  const reclaim = Boolean(!live && sent && g?.ended?.goal_id === sent && !hasLease && done.reclaimed !== sent
    && done.released === sent);
  return { watch: live, release, reclaim };
}

// The goto client drives (its goal handed over, the lease its own): this page's manual teleop sends nothing -- the
// bridge would refuse every message (stale lease) and the stream only loads the bridge's process (2026-12-22 demo:
// an armed page kept sending 30 per second through the whole drive).
export function gotoDriving(g) {
  return Boolean(g?.goal?.handed);
}

// A spot can be picked: no goal, or a goal not handed over whose snap found no way (a new spot replaces it; the
// bridge takes a new goal id before the handover -- Codex E r2 P2-10).
export function pickOpen(g) {
  const goal = g?.goal ?? null;
  if (!goal) return Boolean(g);
  const snap = g.snap && g.snap.goal_id === goal.goal_id ? g.snap : null;
  return !goal.handed && Boolean(snap) && !snap.pose;
}

// The spot of a goal this page sent that ended short of it, to be picked again: last {goalId, pick} or null.
export function pickAgain(g, last) {
  const ended = g?.ended ?? null;
  return !g?.goal && last && ended?.goal_id === last.goalId && ended.end !== "arrived" ? last.pick : null;
}

// A picked spot is good only for the session and map it was picked on (Codex E r2 P1-3): {epoch, mapId} now.
export function pickValid(pick, { epoch = null, mapId = null, mapShown = false } = {}) {
  return Boolean(pick && mapShown && pick.epoch === epoch && pick.mapId === mapId && mapId !== null);
}

// The truck as the goto client places it (rear axle, map frame; Codex E r2 P1-4): its driving belief for the goal
// handed over, else its accepted look; null before it localized. The bridge's own pose in a drive session is the
// odometry from the survey start, not where the client found the truck.
export function gotoPose(g) {
  const goal = g?.goal ?? null;
  const st = g?.status ?? null;
  const ok = (p) => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite);
  if (goal?.handed && st && st.goal_id === goal.goal_id && ok(st.pose)) return st.pose;
  const loc = g?.localize ?? null;
  if (loc?.candidates?.length > 1) return null; // each place is drawn, none as the truck's
  return loc?.status === "accepted" && ok(loc.pose) ? loc.pose : null;
}

// What to draw: the picked spot, the goal and its snapped pose (both when moved), the path, the remaining distance.
// candidates: the places the look fits; shown: the rear pose the operator is showing, or showed and is not answered yet.
export function gotoDrawing(g, pick, { shown = null, noneRight = false } = {}) {
  if (!g) return null;
  const loc = g.localize ?? null;
  const place = g.place && !g.place.choose && loc?.status !== "accepted" ? g.place : null;
  const goal = g.goal ?? null;
  const snap = goal && g.snap?.goal_id === goal.goal_id ? g.snap : null;
  const st = goal?.handed ? g.status : null;
  const path = st?.path?.length > 1 ? st.path : snap?.path?.length > 1 ? snap.path : null;
  const target = snap?.pose ?? null;
  return {
    candidates: placeMode(g, { noneRight }) === "choose" ? loc.candidates : [],
    shown: shown ?? place?.pose ?? null,
    pick: pickOpen(g) ? pick : null,
    clicked: goal ? { xy: goal.goal, yaw: goal.yaw ?? null } : null,
    target,
    moved: Boolean(target && Number.isFinite(snap?.moved_m) && snap.moved_m > 0.005),
    path,
    remaining: Number.isFinite(st?.remaining_m) ? st.remaining_m : null,
    zone: Array.isArray(g.zone) && g.zone.length === 4 ? g.zone : null,
  };
}

// ---------------------------------------------------------------- [팔레트 찍기]: a pallet marked beside the goal press
// The press is the middle of the pallet's front face, the drag the way the forks go in. The numbers are those of
// tools/hwday/pallet_go.py go --pallet X Y YAW, and what is drawn is what its marked() makes of them (the lengths are
// held to it by tests/fixtures/pallet_mark/cases.json; tools/pallet_mark_cases.py writes that). The page starts
// nothing with it: the message a hub would need is docs/design/2026-12-22-pallet-mark-page.md's.
export const PALLET = {
  beforeM: 1.0, // the lens before the face where the drive over the map ends
  axleLensM: 0.959, // the rear axle (the pose driven) to the lens
  depthM: 0.295, // the pallet's box: along the forks, across them
  widthM: 0.455,
  truckM: [1.29, 0.17, 0.36], // the truck's outline: before, behind the rear axle, half its width
  spotMarginM: 0.2, // what the drive over the map keeps round that outline where it stands (the zone's edge too)
};
const rounded = (v, n) => Math.round(v * n) / n + 0; // + 0: no minus zero

// [x, y, yaw]: the face's middle on the map (m) and the way the forks go in (deg), rounded as they are written, so the
// box drawn is the one the copied numbers make. yaw null: not dragged yet (a pallet needs its way in). xy: the pressed
// spot on the map, taken once at the press -- the map may move under a held finger (it follows a driving truck).
export function palletFromGesture(xy, down, up) {
  const yaw = dragYaw(down, up);
  return [rounded(xy[0], 100), rounded(xy[1], 100), yaw === null ? null : rounded((yaw * 180) / Math.PI, 10)];
}

export const markArgs = ([x, y, deg]) => `--pallet ${x.toFixed(2)} ${y.toFixed(2)} ${deg.toFixed(1)}`;

// pallet_go.py's marked(): the goal's rear-axle pose and the pallet's box [centre x, y, yaw, depth, width], m and rad.
export function marked([x, y, deg]) {
  const yaw = (deg * Math.PI) / 180;
  const [c, s] = [Math.cos(yaw), Math.sin(yaw)];
  const [back, mid] = [PALLET.beforeM + PALLET.axleLensM, PALLET.depthM / 2];
  return { goal: [x - back * c, y - back * s, yaw], box: [x + mid * c, y + mid * s, yaw, PALLET.depthM, PALLET.widthM] };
}

// (along, across) points of a pose's own axes, on the map.
const placed = ([x, y, yaw], pts) => pts.map(([a, b]) => [x + a * Math.cos(yaw) - b * Math.sin(yaw), y + a * Math.sin(yaw) + b * Math.cos(yaw)]);

// What to draw of a marked pallet: its box, the face the forks go in by, the truck's outline where it is to stand, the
// lens there and the way from it to the face. Not dragged yet: the pressed point alone.
export function palletDrawing(pallet) {
  if (!pallet) return null;
  const at = [pallet[0], pallet[1]];
  if (pallet[2] === null) return { at };
  const { goal, box } = marked(pallet);
  const [d, w] = [box[3] / 2, box[4] / 2];
  const [front, rear, half] = PALLET.truckM;
  return { at, box: placed(box, [[-d, w], [d, w], [d, -w], [-d, -w]]), face: placed(box, [[-d, w], [-d, -w]]),
           stand: placed(goal, [[front, half], [front, -half], [-rear, -half], [-rear, half]]),
           lens: placed(goal, [[PALLET.axleLensM, 0]])[0], yaw: goal[2] };
}

// The mark's part of the card. marking: map presses mark a pallet now; pallet: the one marked; short: the last press was
// let go without a drag, which marks nothing.
export function markCard(g, { marking = false, pallet = null, short = false, hasLease = false } = {}) {
  if (!g || (!marking && !pallet)) return { visible: false };
  const whole = Boolean(pallet && pallet[2] !== null);
  const lines = [];
  let warning = null;
  if (marking) lines.push("팔레트 앞면의 가운데를 누른 채 포크가 들어가는 쪽으로 끄세요");
  if (marking && short) warning = "끌지 않아 찍히지 않았습니다 · 누른 채 포크가 들어가는 쪽으로 끄세요";
  if (whole) {
    lines.push(`점선은 차가 설 자리입니다 (카메라가 앞면 앞 ${PALLET.beforeM} m)`, "[이동]의 길은 이 팔레트를 피하지 않습니다",
               `아래 글을 pallet_go.py go 뒤에 붙여 실행합니다${hasLease ? " · 그 전에 조종 권한을 반납하세요" : ""}`);
    const [x0, x1, y0, y1] = Array.isArray(g.zone) && g.zone.length === 4 ? g.zone : [-Infinity, Infinity, -Infinity, Infinity];
    const r = PALLET.spotMarginM;
    if (palletDrawing(pallet).stand.some(([x, y]) => x < x0 + r || x > x1 - r || y < y0 + r || y > y1 - r)) {
      warning ??= "차가 설 자리가 지도 구역 밖이거나 끝에 너무 가깝습니다 · 실행하면 가까운 자리를 찾아보고, 팔레트에 맞출 수 없는 자리면 출발하지 않습니다";
    }
  }
  return { visible: true, lines, warning, args: whole ? markArgs(pallet) : null,
           numbers: whole ? `X ${pallet[0].toFixed(2)} m · Y ${pallet[1].toFixed(2)} m · YAW ${pallet[2].toFixed(1)}°` : null };
}

let counter = 0;
export const newGoalId = (nowMs) => `g${Math.round(nowMs)}-${(counter += 1)}`;
