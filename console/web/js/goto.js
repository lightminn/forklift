// Drive to a spot on the survey map (docs/plans/2026-12-22-drive-to-spot.md D4, D5, D9): the decisions, pure (no DOM,
// no sockets). The bridge's state carries `goto` (its GotoSession.view(): map_id, zone, localize, snap, goal, status,
// ended, ready, handoff_ok) only in a --drive-map session. The page picks a spot (a click; a drag sets the heading),
// [이동] sends goto_set, a snap moved farther than 0.5 m asks a second press, and once the bridge says the truck may be
// handed over the page gives its lease to the goto client (lease_release handoff "goto") and keeps sending goto_watch
// every 0.25 s until the goal ends. [취소] is a STOP. After the end the page takes the lease back.
import { screenToWorld } from "./mapview.js";

export const WATCH_MS = 250; // plan D5: the pressing page's keep-alive; the bridge stops after 1 s without it
export const STATE_LATE_MS = 1000; // plan D9: a state older than this turns the connection chip red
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

// What a code from the bridge or the goto client means, in words (the top line).
export const REASON_TEXT = {
  // the client's localization (goto_localize)
  not_localized: "아직 지도에서 위치를 못 잡았습니다 · 차를 세워 두세요",
  encoders_restarted: "엔코더가 다시 시작됐습니다 · 차를 세워 두면 다시 맞춥니다",
  out_of_zone: "차가 지도 구역 밖입니다 · 손으로 구역 안에 옮기세요",
  wheels_unobserved: "바퀴 엔코더를 아직 확인하지 못했습니다 · 손으로 조금 앞뒤로 움직인 뒤 [이동]",
  // the snap (D4)
  no_spot: "그 근처에 차가 설 수 있는 자리가 없습니다",
  no_path: "그곳까지 갈 길이 없습니다",
  timeout: "길 찾기 시간이 다 됐습니다 · 조금 다른 곳을 찍어 보세요",
  plan_timeout: "길 찾기 시간이 다 됐습니다 · 조금 다른 곳을 찍어 보세요",
  // the drive's end
  lost: "가는 중 위치를 잃었습니다 · 차를 세워 다시 맞춘 뒤 새로 [이동]",
  no_belief: "위치 추정이 끊겼습니다 · 차를 세워 다시 맞춘 뒤 새로 [이동]",
  teleop_refused: "차가 원격 운전 모드로 들어가지 않았습니다",
  arm_refused: "차가 무장을 받지 않았습니다",
  fix_not_sent: "차에 위치 맞춤 결과를 전하지 못해 멈췄습니다 · 다시 [이동]을 눌러 보세요",
  goal_missed: "목표에 섰다가 다시 확인한 위치가 세 번 모두 목표와 달라 멈췄습니다 · 남은 거리를 확인하세요",
  place_ambiguous: "지도에 비슷한 자리가 또 있어 도착인지 확인하지 못했습니다 · 차가 선 자리를 직접 확인하세요",
  left_teleop: "가는 중 운전 모드가 바뀌어 멈췄습니다",
  goto_watch_lost: "이 화면의 감시 신호가 끊겨 멈췄습니다",
  goto_page_gone: "[이동]을 누른 화면의 연결이 끊겨 멈췄습니다",
  goto_client_gone: "이동 클라이언트가 끊겨 넘기지 못했습니다 · 콘솔을 다시 시작하세요",
};
export const reasonText = (code) => (code ? REASON_TEXT[code] ?? String(code) : null);
export const WARNING_TEXT = {
  steer_short: "조향이 명령까지 다 안 돌아 선 각도로 달립니다",
  steer_estimate: "조향이 측정한 범위를 넘었습니다 · 여기서는 추정한 값으로 달립니다",
  // the client could not get closer, the truck already within 15 cm / 8° of the spot by its own pose
  short: "더 다가가지 못하고 15 cm 안에서 멈췄습니다 · 남은 거리를 확인하세요",
};
const PHASE_TEXT = { planning: "길 계획 중", driving: "가는 중", looking: "서서 위치 맞추는 중" };
const END_TEXT = { arrived: "도착", failed: "멈춤", stopped: "정지됨", returned: "조종권이 돌아옴", closed: "끝남" };

const fmtM = (m) => (m >= 1 ? `${m.toFixed(2)} m` : `${Math.round(m * 100)} cm`);

// The card: visible, the chip, the top line (why it stopped or cannot go), the lines, the buttons.
// sent: the goal_id this page set (null: none); pick: the spot picked on the map ({xy, yaw}) or null; marking: map
// presses mark a pallet now, so the card does not ask for a spot.
export function gotoCard(g, { hasLease = false, pick = null, sent = null, pending = false, marking = false } = {}) {
  if (!g) return { visible: false };
  const goal = g.goal ?? null;
  const loc = g.localize ?? null;
  const lines = [];
  const buttons = [];
  let top = null;
  let warning = null;
  let chip = ["", "대기"];
  const mine = Boolean(goal && sent && goal.goal_id === sent);
  const ended = g.ended ?? null;
  if (!goal) {
    if (ended) {
      const end = ended.end;
      const short = end === "arrived" && ended.warning === "short";
      chip = [end === "arrived" ? (short ? "warn" : "ok") : "crit", short ? "약속 안에 도착" : END_TEXT[end] ?? String(end)];
      if (short) warning = WARNING_TEXT.short;
      if (end === "arrived") lines.push(Number.isFinite(ended.error_m) ? `도착 · 위치 추정으로 ${fmtM(ended.error_m)} 남음` : "도착");
      else top = reasonText(ended.reason) ?? END_TEXT[end] ?? String(end);
    }
    // the wheels first: until both MTs turned once no speed is measured and the truck cannot be seen standing
    if (g.wheels_ok === false) top ??= reasonText("wheels_unobserved");
    else if (!loc || loc.status !== "accepted") top ??= reasonText(loc?.reason ?? "not_localized");
    else if (loc.in_zone !== true) top ??= reasonText("out_of_zone");
    if (g.ready) {
      if (!ended) chip = ["ok", "위치 잡힘"];
      if (pick) lines.push("찍은 곳으로 갈 수 있으면 [이동]");
      else if (!marking) lines.push("지도에서 갈 곳을 누르세요 · 끌면 도착 방향");
    }
    buttons.push({ kind: "go", label: "이동", enabled: Boolean(g.ready && pick && hasLease && !pending) });
    if (!hasLease) lines.push("조종 권한을 받아야 [이동]을 누를 수 있습니다");
    if (g.steer_table) lines.push(`조향 표: ${g.steer_table}`);
    return { visible: true, chip, top, lines, buttons, warning };
  }
  const snap = g.snap && g.snap.goal_id === goal.goal_id ? g.snap : null;
  const st = g.status ?? null;
  if (goal.handed) {
    chip = ["warn", PHASE_TEXT[st?.phase] ?? "자동 운전 중"];
    if (Number.isFinite(st?.remaining_m)) lines.push(`남은 거리 ${fmtM(st.remaining_m)}`);
    warning = st?.warning ? WARNING_TEXT[st.warning] ?? st.warning : null;
    // a standing truck starts one way only when the other way is open for a little too: say which side is in the way
    if (g.held) top = `${g.held.side === "behind" ? "뒤쪽" : "앞쪽"}이 막혀 출발하지 못하고 있습니다 · ${g.held.blocked === "occupied" ? "장애물" : "비었는지 모르는 칸"}`;
    // plan (a): cells beside the truck with no fresh scan evidence, judged on the survey map instead
    const fb = g.permit_fallback ?? null;
    if (fb?.unseen_blocks === false) {
      lines.push("라이다가 못 본 곳은 막지 않습니다. 옆에서 지켜봐 주세요");
      if (fb.off) warning ??= "위치 확인이 끊겨 지도의 벽으로는 서지 않습니다 · 멈춰서 다시 확인할 때까지 특히 지켜봐 주세요";
    }
    if (fb && fb.free > 0) warning ??= `지금 라이다 값이 없는 차 옆 ${fb.free}칸을 지도 값으로 판단 중${fb.estimated ? " · 맞춤 오차는 추정값" : ""}`;
    // the look holds at another place of the map too: the survey's free cells are not used until one is left
    else if (fb?.off === "ambiguous") warning ??= "지도에 비슷한 자리가 또 있어 지도 값을 쓰지 않습니다 · 목표 앞에서 멈출 수 있습니다";
    if (!mine) lines.push("다른 화면이 보낸 이동입니다");
  } else if (!snap) {
    chip = ["", "갈 자리 찾는 중"];
  } else if (!snap.pose) {
    chip = ["crit", "갈 수 없음"];
    top = reasonText(snap.reason);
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
  return loc?.status === "accepted" && ok(loc.pose) ? loc.pose : null;
}

// What to draw: the picked spot, the goal and its snapped pose (both when moved), the path, the remaining distance.
export function gotoDrawing(g, pick) {
  if (!g) return null;
  const goal = g.goal ?? null;
  const snap = goal && g.snap?.goal_id === goal.goal_id ? g.snap : null;
  const st = goal?.handed ? g.status : null;
  const path = st?.path?.length > 1 ? st.path : snap?.path?.length > 1 ? snap.path : null;
  const target = snap?.pose ?? null;
  return {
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
  beforeM: 1.5, // the lens before the face where the drive over the map ends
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
