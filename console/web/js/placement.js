// Placing the pallet and its drop on the survey map (docs/plans/2026-12-17-map-placement.md): the decisions, pure (no
// DOM, no sockets) -- what the drag means, which handle a press takes, what is wrong with a spot in words, and the one
// thing to do next. Drawing is placement_draw.js, wiring placement_dom.js. A pose is [x, y, yaw] in the map: the
// pallet's centre and the direction the truck drives in.
import { screenToWorld, worldToScreen } from "./mapview.js";
import { answerKey, checksKey, confirmWaitText, isSupport, liftSteps, liveSearchText, palletConfirmTexts, preconditionRows, requestText, reverseNow } from "./realpanel.js";
import { goesOnWhy, OBSERVE_TEXT, observeOnlyNotice, recognitionOf, registeredPose, relookLine } from "./realrecognition.js";

export const ITEM_TEXT = { pallet: "팔레트", drop: "내려놓을 자리" };
const DRAG_PX = 12; // a shorter drag sets no heading
export const HANDLE_M = 0.55; // the turn handle: this far out of the entry side
const HANDLE_PX = 16;
const BODY_PAD_PX = 8;
const ACTIVE = ["accepted", "preparing", "running", "paused", "resuming", "held", "cancelling", "recovering"];
const CARRIED = ["lift", "extract", "transport", "lower"];
const AT_DROP = ["withdraw", "settle", "return_home", "home_settle"];

export const placementOf = (status) => status?.placement ?? null;
export const missionActive = (status) => ACTIVE.includes(status?.mission?.status);
export const MODE_TEXT = { AUTO: "자동 주행", PAUSED: "대기", STOPPED: "정지됨" };
// Latched by nothing but a mission's own clean end: the next start's press rearms first (plan D8).
export const startRearms = (status) => Boolean(status?.permit?.start_rearms);
// What the top bar and the truck on the map show: a mission's own clean end is no stop anybody has to look into.
export const shownMode = (status) => (startRearms(status) ? "PAUSED" : status?.mode);
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

// On the forks: from the lift to the lowering's confirmed end, which takes the pallet off the map.
export const onForks = (status, ended = false) => (ended || missionActive(status)) && CARRIED.includes(status?.mission?.phase) && !(status.mission.phase === "lower" && !placementOf(status)?.pallet);

// The operating run sends no state message: what the map drawing needs of one, from real_status.map (null: no map yet).
export function displayState(status) {
  const map = status?.map;
  if (!map) return null;
  const carried = onForks(status);
  return { pose: map.pose ? { ...map.pose, frame: "map" } : null, site_map: map.site_map ?? null, view: { frame: "map" },
    mode: shownMode(status), mode_text: MODE_TEXT[shownMode(status)] ?? null, mission: null, load: carried ? { state: "loaded", pallet_id: status.placement?.pallet?.id } : null };
}

export function sizeOf(placement, item = "pallet") {
  const kind = placement?.[item]?.kind ?? placement?.pallet?.kind ?? placement?.default_kind;
  return (placement?.kinds ?? []).find((k) => k.id === kind) ?? { depth_m: 0.6, width_m: 0.8, label: "" };
}

// Which side the forks go into, of a pallet with two unlike sides: its width's, the only one the model has pockets in.
export function faceText(placement) {
  const { depth_m: d, width_m: w } = sizeOf(placement);
  return Math.abs(w - d) < 0.005 ? "" : `포크는 ${Math.round(w * 1000) / 10} cm 쪽 면으로 들어갑니다`;
}

// The centre of a pallet the camera told by its entry face.
export function candidateCentre(candidate, size) {
  const [x, y, yaw] = candidate.face_map;
  return [x + (size.depth_m / 2) * Math.cos(yaw), y + (size.depth_m / 2) * Math.sin(yaw), yaw];
}

// The camera's registration in force now, or null.
export function cameraRegistration(status, targets) {
  const reg = registeredNow(status, targets);
  return isCamera(reg) && !reg.invalid ? reg : null;
}

// Found by the camera, its pose not here yet: it comes with the targets of that revision (asked for by placement_dom).
export function poseWaiting(status, targets) {
  const reg = cameraRegistration(status, targets);
  return Boolean(reg && !reg.pose);
}

// What is drawn where: the pallet where the mission would go for it (the camera's pose once registered), on the forks
// the truck's, and once delivered in the drop.
export function shownItems(status, targets = null, local = null) {
  const p = placementOf(status);
  if (!p) return {};
  const phase = missionActive(status) ? status.mission.phase : null;
  const reg = cameraRegistration(status, targets);
  const out = {};
  for (const item of ["drop", "pallet"]) {
    const pose = local?.item === item ? local.pose : (item === "pallet" && p.pallet && reg?.pose) || p[item]?.pose;
    if (pose) out[item] = { pose, size: sizeOf(p, item), moving: local?.item === item, found: item === "pallet" && Boolean(reg?.pose) };
    if (out[item] && p[item]?.restored && !out[item].moving && !out[item].found) out[item].last = true;
  }
  if (onForks(status)) delete out.pallet;
  else if (out.drop && [...AT_DROP, "lower"].includes(phase)) { // put down; its own place is cleared once that is confirmed
    out.pallet = { size: sizeOf(p), moving: false, found: false, ...out.pallet, pose: out.drop.pose };
  }
  return out;
}

// ---------------------------------------------------------------- gestures
// A press (and drag) with a place button on: the press is the centre, the drag the drive-in direction; a plain click
// faces away from the truck, the way it would drive in.
export function placeGesture(view, w, h, down, up, truck) {
  const [x, y] = screenToWorld(view, w, h, down.x, down.y);
  let yaw = truck ? Math.atan2(y - truck.y_m, x - truck.x_m) : 0;
  if (Math.hypot(up.x - down.x, up.y - down.y) >= DRAG_PX) yaw = Math.atan2(down.y - up.y, up.x - down.x);
  return [x, y, yaw];
}

export function handlePoint(pose, size) {
  const r = size.depth_m / 2 + HANDLE_M;
  return [pose[0] - r * Math.cos(pose[2]), pose[1] - r * Math.sin(pose[2])];
}

// What a press takes: {item, part: "turn" | "body"}, the handles first, the pallet over the drop; null: pan the map.
export function hitItem(view, w, h, items, px, py) {
  for (const item of ["pallet", "drop"]) {
    const it = items[item];
    if (!it) continue;
    const [hx, hy] = worldToScreen(view, w, h, ...handlePoint(it.pose, it.size));
    if (Math.hypot(px - hx, py - hy) <= HANDLE_PX) return { item, part: "turn" };
  }
  for (const item of ["pallet", "drop"]) {
    const it = items[item];
    if (!it) continue;
    const [cx, cy] = worldToScreen(view, w, h, it.pose[0], it.pose[1]);
    const [c, s] = [Math.cos(it.pose[2]), Math.sin(it.pose[2])];
    const [dx, dy] = [px - cx, cy - py];
    if (Math.abs(dx * c + dy * s) <= (it.size.depth_m / 2) * view.scale + BODY_PAD_PX
      && Math.abs(-dx * s + dy * c) <= (it.size.width_m / 2) * view.scale + BODY_PAD_PX) return { item, part: "body" };
  }
  return null;
}

// The pallets earlier missions put down that lie there still (plan D8); one under the placed pallet or the drop is that
// pallet, or is gone.
export const putDown = (status) => (placementOf(status)?.put_down ?? []).filter((p) => !p.under);
const dropReused = (status) => (placementOf(status)?.put_down ?? []).some((p) => p.under === "drop");
const PUT_HIT_PX = 13;
// Where the mark that takes one off the map stands: its upper right corner on the screen.
export function putMark(view, w, h, pose, size) {
  const [x, y] = worldToScreen(view, w, h, pose[0], pose[1]);
  const [c, s] = [Math.abs(Math.cos(pose[2])), Math.abs(Math.sin(pose[2]))];
  return [x + ((c * size.depth_m + s * size.width_m) / 2) * view.scale, y - ((s * size.depth_m + c * size.width_m) / 2) * view.scale];
}

// The supports earlier jobs' pallets stood on, there until the operator takes one off the map, and the two the placed
// pallet and the drop stand on (docs/plans/2026-12-17-raised-drop.md 2): the front edge in line with the entry face.
export const standsOf = (status) => placementOf(status)?.stands ?? [];
export function supportUnder(status, item, pose) {
  const p = placementOf(status);
  const height = item === "pallet" ? p?.pick_height?.now_m : p?.drop_height?.chosen_m;
  const size = p?.support_size?.[item];
  if (!(height > 0) || !size || !pose || !(p.drop_height?.max_m > 0)) return null;
  if (item === "pallet" && (p.put_down ?? []).some((q) => q.under === "pallet")) return null; // on one recorded already
  const back = (size[0] - sizeOf(p, item).depth_m) / 2;
  return { pose: [pose[0] + back * Math.cos(pose[2]), pose[1] + back * Math.sin(pose[2]), pose[2]], depth_m: size[0], width_m: size[1], surface_m: height };
}
// Its mark is at the upper left: a pallet still on it has its own at the upper right, and the names are below.
export function standMark(view, w, h, stand) {
  const [mx, my] = putMark(view, w, h, stand.pose, stand);
  return [2 * worldToScreen(view, w, h, stand.pose[0], stand.pose[1])[0] - mx, my];
}
// What a press on a mark takes off: {item, id}, the nearest mark's -- on a small map a support's and its pallet's overlap.
export function markHit(view, w, h, status, px, py) {
  const size = sizeOf(placementOf(status));
  let best = null;
  for (const [item, p, [x, y]] of [...putDown(status).map((q) => ["pallet", q, putMark(view, w, h, q.pose, size)]),
    ...standsOf(status).map((q) => ["support", q, standMark(view, w, h, q)])]) {
    const d = Math.hypot(px - x, py - y);
    if (d <= PUT_HIT_PX && (!best || d < best.d)) best = { d, item, id: p.id };
  }
  return best && { item: best.item, id: best.id };
}

export function dragItem(hit, pose, view, w, h, down, now) {
  const [x0, y0] = screenToWorld(view, w, h, down.x, down.y);
  const [x1, y1] = screenToWorld(view, w, h, now.x, now.y);
  if (hit.part === "body") return [pose[0] + x1 - x0, pose[1] + y1 - y0, pose[2]];
  return [pose[0], pose[1], Math.atan2(pose[1] - y1, pose[0] - x1)]; // the handle is on the entry side
}

export function candidatePick(view, w, h, status, px, py) {
  let best = null;
  const size = sizeOf(placementOf(status));
  for (const c of recognitionOf(status)?.candidates ?? []) {
    if (!c.registrable || !Array.isArray(c.face_map)) continue;
    const [x, y] = worldToScreen(view, w, h, ...candidateCentre(c, size));
    const d = Math.hypot(px - x, py - y);
    if (d <= Math.max(24, 0.3 * view.scale) && (!best || d < best.d)) best = { d, id: c.candidate_id };
  }
  return best?.id ?? null;
}

// The supports offered for an item: all of them, or the vehicle's own for it (its two heights set at the start).
export const supportsFor = (p, item) => (p?.supports ?? []).filter((x) => !x.item || x.item === item);

// The request a pose becomes; kind and support as they are unless the caller names others.
export function placeFields(status, item, pose, change = {}) {
  const p = placementOf(status);
  const now = p?.[item];
  const id = now?.id ?? (item === "pallet" ? (p?.pallet_id ?? "P1") : (p?.drop_id ?? "D1"));
  if (pose === null) return { item, id, pose: null };
  const kind = change.kind ?? now?.kind ?? p?.default_kind;
  const support = change.support ?? now?.support ?? [(p?.kinds ?? []).find((k) => k.id === kind)?.support].find((s) => supportsFor(p, item).some((x) => x.id === s)) ?? supportsFor(p, item)[0]?.id;
  return { item, id, ...(item === "pallet" ? { kind } : {}), support, pose: [pose[0], pose[1], wrap(pose[2])],
    ...(change.camera === false ? { camera: false } : {}) };
}

// The pallet on the forks, registered where the truck stands (plan 2026-12-17-register-on-forks): the depth as typed, cm.
export function forksFields(status, text) {
  const cm = typeof text === "number" ? text : Number.parseFloat(text);
  if (!(cm > 0 && cm <= 100)) return null;
  const p = placementOf(status);
  return { item: "pallet", id: p?.pallet?.id ?? p?.pallet_id ?? "P1", forks: { depth_m: cm / 100 } };
}
// What the registration counts on: the SLAM's corrections taken to the insertion's end (the vehicle's `insert_follow`; a
// vehicle that does not say has none). The bypass [시작] turns on by itself is not worth a warning before it.
function followWarning(status) {
  const f = status?.insert_follow;
  if (f?.on || (f?.why === "d5_pocket_on" && placementOf(status)?.start_bypass?.includes("d5_pocket"))) return "";
  return f?.why === "d5_pocket_on" ? "포켓 확인 우회를 켜야 들어가는 동안 위치를 보정합니다" : "들어가는 동안 위치 보정이 꺼져 있습니다";
}
export function forksNote(status) {
  const p = placementOf(status);
  const moving = p?.pallet?.forks?.moving_m ?? 0;
  const text = moving > 0.01 ? `등록했지만 차 위치가 ${Math.ceil(moving * 1000)} mm 바뀌는 중이었습니다 · 몇 초 뒤 다시 누르세요`
    : p?.pallet?.forks ? "등록했습니다 · 다시 누르면 새로 등록합니다" : "45.5 cm 면으로 끼우고, 포크마다 좌우 틈이 같게 맞추세요";
  const why = followWarning(status);
  return why ? { tone: "bad", text: `${text} · 경고: ${why} · 포크가 크게 어긋날 수 있습니다` } : { tone: "", text };
}

// The gaps taped before the pockets (plan 2026-12-17-gap-correction), mm as typed: [left, right, the left tip to the
// face, the right one]; the last two both or neither.
const GAP_OK_MM = 20;
const PLAY_M = { bundled: 0.092 }; // a pocket's width less the 55 mm blade: past it the fork's inner side meets the middle leg
export function gapsFields(status, texts) {
  const p = placementOf(status);
  const [left, right, faceLeft, faceRight] = texts.map((t) => (String(t).trim() === "" ? null : Number(t)));
  if (!p?.pallet || ![left, right].every((v) => v !== null && Math.abs(v) <= 300)) return null;
  const faces = [faceLeft, faceRight].filter((v) => v !== null);
  if (faces.length === 1 || !faces.every((v) => v > 0 && v <= 1000)) return null;
  return { item: "pallet", id: p.pallet.id, gaps: { left_m: left / 1000, right_m: right / 1000,
    ...(faces.length ? { face_left_m: faceLeft / 1000, face_right_m: faceRight / 1000 } : {}) } };
}
// Numbers typed at one stand (the vehicle's `still_serial`) say nothing once the truck has moved: the form drops them.
export const gapsOfOldStand = (stand, status, texts) => texts.some((t) => String(t).trim() !== "") && (status?.still_serial ?? null) !== stand;
export function gapsNote(status, texts) {
  const note = gapsWords(status, texts);
  const apart = placementOf(status)?.fork_spacing_m; // the turn is taken over it: a person sees when the truck's differs
  return Number.isFinite(apart) ? { ...note, text: `${note.text} · 포크 중심 간격 ${(apart * 100).toFixed(1)} cm 기준` } : note;
}
function gapsWords(status, texts) {
  const typed = gapsFields(status, texts);
  if (typed) {
    const { left_m: left, right_m: right } = typed.gaps;
    const off = Math.abs(left - right) * 500;
    // the outer walls only: half the difference says nothing of the forks' own spacing
    if (left + right <= 0) return { tone: "bad", text: "두 포크가 포켓보다 넓게 벌어져 있습니다 · 포크 간격부터 맞추세요" };
    if (Math.min(left, right) <= 0) return { tone: "bad", text: `옆 어긋남 ${off.toFixed(1)} mm · ${left < right ? "왼쪽" : "오른쪽"} 포크가 벽에 걸립니다 · 옮긴 뒤 다시 접근해 재세요` };
    const play = PLAY_M[placementOf(status).pallet.kind];
    if (play && left + right >= 2 * play) return { tone: "bad", text: "두 포크가 포켓보다 좁게 모여 있습니다 · 포크 간격부터 맞추세요" };
    if (play && Math.max(left, right) >= play) return { tone: "bad", text: `옆 어긋남 ${off.toFixed(1)} mm · ${left > right ? "왼쪽" : "오른쪽"} 포크가 안쪽 받침에 걸립니다 · 옮긴 뒤 다시 접근해 재세요` };
    return off <= GAP_OK_MM + 1e-6 ? { tone: "ok", text: `옆 어긋남 ${off.toFixed(1)} mm · ${GAP_OK_MM} mm 안입니다` }
      : { tone: "bad", text: `옆 어긋남 ${off.toFixed(1)} mm · ${GAP_OK_MM} mm 를 넘습니다 · 옮긴 뒤 다시 접근해 재세요` };
  }
  const g = placementOf(status)?.pallet?.gaps;
  const why = followWarning(status);
  if (!g) return { tone: "", text: "포크 끝이 팔레트 앞 15–30 cm 일 때 멈추고, 왼쪽 포크의 바깥 틈과 오른쪽 포크의 바깥 틈을 재세요" };
  const text = `팔레트를 ${Math.round(g.moved_m * 1000)} mm 옮겼습니다`;
  if (!(g.tip_to_face_m > 0 && g.tip_to_face_m < 0.5)) return { tone: "bad", text: `${text} · 포크 끝이 팔레트 앞 ${Math.round(g.tip_to_face_m * 100)} cm 였습니다 · 앞에서 잰 값이 아니면 다시 재세요` };
  if (g.moving_m > 0.01) return { tone: "bad", text: `${text} · 차 위치가 ${Math.ceil(g.moving_m * 1000)} mm 바뀌는 중이었습니다 · 다시 재고 누르세요` };
  if (why) return { tone: "bad", text: `${text} · 경고: ${why}` };
  return { tone: "", text: `${text} · 시작하면 물러났다가 다시 들어갑니다` };
}

// ---------------------------------------------------------------- the judgement in words
const REASON_TEXT = {
  outside_zone: "작업 구역 밖입니다", on_wall: "벽이나 물건과 겹칩니다", on_truck: "차와 너무 가깝습니다",
  no_route_to_pallet: "팔레트까지 가는 길이 없습니다", no_route_out: "팔레트를 들고 빠져나올 길이 없습니다",
  no_route_to_drop: "내려놓을 자리까지 가는 길이 없습니다", no_route_home: "일을 마치고 돌아올 길이 없습니다",
  pallet_in_way: "앞서 내려놓은 팔레트가 길을 막고 있습니다", support_in_way: "받침이 길을 막고 있습니다",
  no_route: "길을 찾지 못했습니다", truck_boxed: "차가 벽이나 팔레트에 너무 붙어 출발할 수 없습니다",
};
// The judgement's reason: the same word of the vehicle, told apart by what is in the way.
const reasonOf = (c) => (c.reason === "pallet_in_way" && c.pallets?.length && c.pallets.every(isSupport) ? "support_in_way" : c.reason);
export function moveText(move) {
  if (!Array.isArray(move)) return "";
  const part = (v, plus, minus) => (Math.abs(v) < 0.025 ? "" : `${v > 0 ? plus : minus}으로 ${Math.round(Math.abs(v) * 100)} cm`);
  return [part(move[0], "오른쪽", "왼쪽"), part(move[1], "위쪽", "아래쪽")].filter(Boolean).join(", ");
}

// Whether the start goes by the camera: it looks from the pallet's front, so the way there may back up.
export function byCamera({ status, targets, skipCamera = null }) {
  const reg = registeredNow(status, targets);
  return isCamera(reg) || Boolean(recognitionOf(status) && !observeOnlyNotice(status) && skipCamera !== placementOf(status)?.rev);
}

// the way back is taken by a pallet put down earlier: the truck is not to be pushed back there
const behindText = (names) => (names.every(isSupport) ? "받침이 물러날 길을 막고 있습니다 · 집을 팔레트를 더 멀리 놓으세요" : BEHIND_TEXT);
const BEHIND_TEXT = "앞서 내려놓은 팔레트가 물러날 길을 막고 있습니다 · 치웠으면 지도에서 그 팔레트의 × 를 누르고, 아니면 집을 팔레트를 더 멀리 놓으세요";
const SEARCH_TELL_S = 3; // an easy spot is answered before: no count flashes by

// An ordinary spot takes 4 to 13 s in the mock slowed 4.5 times (ws1 33119; 84 and 128 s before the search was compiled):
// that is said with room, and only well after it the search is called long. It goes on until there is a way or none.
export const SEARCH_NOT_YET_S = 60;
export const SEARCH_USUAL = "보통 30초 안에 찾습니다";

// {tone, text} of the newest judgement, or null when nothing is placed or it is of an older placement. ``direct``: the
// start goes straight in, without the camera.
export function checkLine(status, { direct = true } = {}) {
  const p = placementOf(status);
  const c = p?.check;
  if (!c || c.rev !== p.rev || missionActive(status)) return null;
  if (c.state === "checking") {
    const s = c.for_s ?? 0; // how long the vehicle has looked for this route; absent while it has not begun
    if (s < SEARCH_TELL_S) return { tone: "wait", text: "놓은 자리를 확인하고 있습니다" };
    if (s < SEARCH_NOT_YET_S) return { tone: "wait", text: `길을 찾고 있습니다 · ${SEARCH_USUAL} · ${s}초째` };
    return { tone: "wait", text: `아직 길을 못 찾았습니다 · ${s}초째 찾고 있습니다 · 다른 자리를 찍어도 됩니다 · 구역 끝이나 다른 팔레트에서 더 띄우면 빨라질 수 있습니다` };
  }
  if (c.state === "ok" && c.too_close && direct) { // the numbers typed in the details start without the camera too
    if (c.pallets?.length) return { tone: "bad", text: `차에서 너무 가까워 먼저 물러나야 합니다 · ${behindText(c.pallets)}` };
    return { tone: "bad", text: "차에서 너무 가까워 바로 들어갈 수 없습니다 · 차를 뒤로 빼거나 팔레트를 더 멀리 놓으세요" };
  }
  // mock day 30125: a way past the search's second step -- told, not refused; before the camera's green line, which says
  // nothing of the way to the drop (Codex PR-1027 round 3 P2)
  if (c.state === "ok" && c.hard_route) {
    const to = moveText(c.easier);
    const near = c.too_close ? "카메라 없이 바로 들어가기에는 너무 가깝습니다" : "";
    if (c.unconfirmed) { // the check stopped there (lead 2026-12-18: within 30 s); the operator may still go
      return { tone: "warn", text: ["길이 좁아 끝까지 찾지 않았습니다 · 갈 수 있는지 확인하지 못했고 출발해도 몇 분 늦거나 못 갈 수 있습니다",
        to ? `내려놓을 자리를 ${to} 옮기기를 권합니다` : "벽·선반에서 1 m 넘게 띄우기를 권합니다", near].filter(Boolean).join(" · ") };
    }
    return { tone: "warn", text: ["갈 수 있습니다 · 길이 좁아 출발 뒤 길 찾기가 몇 분 늦거나 못 갈 수 있습니다",
      to ? `내려놓을 자리를 ${to} 옮기면 빨리 찾습니다` : "벽·선반에서 1 m 넘게 띄우면 빨리 찾습니다", near].filter(Boolean).join(" · ") };
  }
  if (c.state === "ok" && c.too_close) return { tone: "ok", text: "갈 수 있습니다 · 카메라 없이 바로 들어가기에는 너무 가깝습니다" };
  if (c.state === "ok") return { tone: "ok", text: c.path?.length ? "갈 수 있습니다 · 예상 경로를 그렸습니다" : "놓을 수 있는 자리입니다" };
  if (c.state !== "bad") return null;
  if (c.reason === "on_truck" && p.pallet?.forks) return { tone: "wait", text: "팔레트를 등록했습니다 · 포크를 곧게 뒤로 빼세요" };
  let why = (c.reason === "pallet_in_way" && reasonOf(c) === c.reason && c.pallets?.some(isSupport)
    ? "앞서 내려놓은 팔레트와 받침이 길을 막고 있습니다" : REASON_TEXT[reasonOf(c)]) ?? "쓸 수 없는 자리입니다";
  if (c.reason === "no_room_front") {
    why = c.item === "drop" ? "지게차가 팔레트를 내려놓고 빠질 자리가 부족합니다" : "지게차가 들어갈 앞자리가 부족합니다";
  }
  // raised drop 2: a support the LiDAR sees is a wall on the survey map -- only one below it can be used
  const raised = c.item === "drop" ? p.drop_height?.chosen_m : c.item === "pallet" ? p.pick_height?.now_m : 0;
  if (c.reason === "on_wall" && Number(raised) > 0) why += " · 받침이 라이다에 보이면 지도에 벽으로 남아 쓸 수 없습니다(라이다보다 낮은 받침만)";
  const to = moveText(c.move);
  const turn = c.reason === "no_room_front" ? "또는 방향을 돌려 보세요" : reasonOf(c) === "support_in_way" ? "팔레트나 내려놓을 자리를 옮기고, 받침을 치웠으면 지도에서 그 받침의 × 를 누르세요"
    : c.reason === "pallet_in_way" ? "치웠으면 지도에서 그 팔레트의 × 를 누르세요" : "";
  return { tone: "bad", text: [why, to && `${to} 옮기세요`, turn].filter(Boolean).join(" · ") };
}

export function guideText(guide) {
  if (!guide || guide.state === "ok") return "";
  const mv = guide.move ?? {};
  const cm = (v) => (Math.abs(v) >= 0.95 ? `${Math.abs(v).toFixed(1)} m` : `${Math.round(Math.abs(v) * 100)} cm`);
  const parts = [];
  if (Math.abs(mv.forward_m) >= 0.05) parts.push(`${mv.forward_m > 0 ? "앞" : "뒤"}으로 ${cm(mv.forward_m)}`.replace("뒤으로", "뒤로"));
  if (Math.abs(mv.left_m) >= 0.05) parts.push(`${mv.left_m > 0 ? "왼쪽" : "오른쪽"}으로 ${cm(mv.left_m)}`);
  if (Math.abs(mv.turn_deg) >= 5) parts.push(`${mv.turn_deg > 0 ? "왼쪽" : "오른쪽"}으로 ${Math.round(Math.abs(mv.turn_deg))}° 돌려서`);
  return `지도의 파란 자리에 차를 세우면 팔레트가 잘 보입니다${parts.length ? ` · 지금 자리에서 ${parts.join(", ")}` : ""}`;
}

// ---------------------------------------------------------------- the registration now, from the status alone
// What operator_start and mission_submit name: the camera's registration when there is one, else the placed pallet.
export function registeredNow(status, targets) {
  const p = placementOf(status)?.pallet;
  if (!p) return null;
  const r = recognitionOf(status)?.registration;
  const base = { session_epoch: status.session_epoch, pallet: p.id };
  if (r) {
    const reg = { ...base, revision: r.targets_revision, serial: r.register_serial, stage: r.stage, candidate_id: r.candidate_id };
    const pose = registeredPose(reg, targets);
    return { ...reg, pose: Array.isArray(pose) ? pose : null, invalid: r.valid === false ? (r.why ?? "invalid") : null };
  }
  return { ...base, revision: status.targets_revision, serial: p.register_serial ?? null, pose: p.pose, invalid: null };
}

// What the start confirms, the operating panel's six lines (realpanel.palletConfirmTexts) said plainly; the panel under
// "자세한 상태" keeps the full wording. [] on a run that asks for none.
export function startLines(status, reg) {
  if (!palletConfirmTexts(status, reg)) return [];
  const load = status.preconditions?.load ?? {};
  const last = status.b_preview?.pallet_id === reg?.pallet && status.b_preview?.hash
    ? ["지도에 새로 그려진 돌아가는 길과 그 둘레에도 사람이나 물건이 없습니다"] : [];
  const up = Number.isFinite(load.carry_m) && (Number(load.pick_surface_m) > 0 || Number(load.drop_surface_m) > 0) ? load.carry_m : load.lift_target_m;
  return [
    "포크가 비어 있고, 바닥까지 내려와 팔레트 밖에 있습니다",
    "팔레트의 포크 구멍 두 개가 비어 있습니다",
    "팔레트가 지도에 그려진 자리에 있고, 지도의 점선 구역에 사람이나 물건이 없습니다",
    "포크를 넣을 때까지 아무도 팔레트를 건드리지 않습니다",
    `팔레트를 들어 올릴 공간이 위로 비어 있습니다${Number.isFinite(up) ? ` (${up} m 들어 올림)` : ""}`,
    `시험용으로 정한 팔레트${load.test_pallet ? `(${load.test_pallet})` : ""}이고, 무게가 ${Number.isFinite(load.pallet_mass_kg) ? `${load.pallet_mass_kg} kg 이하입니다` : "정해 둔 값 이하입니다"}`,
    ...last,
    ...(goesOn(status, reg) ? ["팔레트 앞에서 카메라로 자리를 다시 읽고, 바로 넣고 들어 내려놓을 자리까지 갑니다"] : []),
    // c-relook 2.2 (Codex 5b-2 round 2 P1-2): what this start also allows, on the card the button sends it from
    ...(status.b_confirm?.relook === true && status.b_confirm?.pallet_id === reg?.pallet
      ? ["팔레트로 다가간 뒤 C 를 못 읽으면, 차가 스스로 세 번까지 곧게(10–20 cm) 앞뒤로 움직여 다시 봅니다 · 차의 앞뒤를 비워 둡니다"] : []),
  ];
}

// ---------------------------------------------------------------- the one thing to do next
const PHASE_TEXT = { planning: "경로를 계산하고 있습니다", observe: "출발을 준비하고 있습니다", approach: "팔레트로 가고 있습니다",
  insert: "포크를 넣고 있습니다", lift: "팔레트를 들고 있습니다", extract: "팔레트를 들고 빠져나오고 있습니다",
  transport: "내려놓을 자리로 가고 있습니다", lower: "팔레트를 내려놓고 있습니다", withdraw: "포크를 빼고 있습니다", settle: "포크를 빼고 있습니다", home_settle: "출발한 자리로 돌아가고 있습니다",
  return_home: "출발한 자리로 돌아가고 있습니다" };
// One press: the place on the map takes the truck to the pallet's front, the camera and the vehicle do the rest.
const goesOn = (status, reg) => status.b_confirm?.goes_on === true && status.b_confirm?.pallet_id === reg?.pallet;
export const STAGES = ["놓기", "카메라 확인", "시작"];

// ctx: {status, targets, mine, arm, skipCamera, pending, moving}. Returns {key, stage, title, text, lines, buttons,
// candidates, tone}; a button is {do, label, primary}. Nothing here closes a button the vehicle would take. A bad spot
// is advice on top of the step it would be anyway: its buttons stay, the suggested move comes first.
export function nextStep(ctx) {
  const step = stepOf(ctx);
  const notes = [];
  if (["camera", "start"].includes(step.key)) { // a spot kept from an earlier run: somebody may have moved the pallet
    const items = shownItems(ctx.status, ctx.targets);
    const old = ["pallet", "drop"].filter((i) => items[i]?.last).map((i) => ITEM_TEXT[i]);
    if (old.length) notes.push(`지도의 ${old.join(" · ")}는 지난번에 놓은 자리입니다 · 바뀌었으면 다시 찍으세요`);
    if (dropReused(ctx.status)) notes.push("내려놓을 자리에 지난번에 내려놓은 팔레트가 있습니다 · 치웠으면 그대로, 아니면 다시 찍으세요");
    step.text = [...notes, step.text].filter(Boolean).join(" · ");
  }
  const c = placementOf(ctx.status)?.check;
  const line = checkLine(ctx.status, { direct: !byCamera(ctx) });
  if (line?.tone !== "bad" || !["camera", "pick", "start"].includes(step.key)) return step;
  const title = c.state === "ok" && c.pallets?.length ? c.pallets.every(isSupport) ? "팔레트를 더 멀리 놓으세요" : "내려놓은 팔레트를 치우거나 자리를 바꾸세요" : c.state === "ok" ? "차와 팔레트 사이를 벌리세요" : c.reason === "truck_boxed" ? "차나 팔레트를 옮기세요" : reasonOf(c) === "support_in_way" ? "받침을 피해 자리를 바꾸세요" : c.reason === "pallet_in_way" ? "내려놓은 팔레트를 치우거나 자리를 바꾸세요" : `${c.item === "drop" ? "내려놓을 자리" : "팔레트"}를 옮기세요`;
  const move = Array.isArray(c.move) ? [{ do: "move", label: "추천 자리로 옮기기", primary: true }] : [];
  return { ...step, title, stage: 0, tone: "bad", text: [line.text, ...(c.state === "ok" ? notes : [])].join(" · "),
    buttons: [...move, ...step.buttons.map((b) => ({ ...b, primary: b.primary && !move.length }))] };
}

function stepOf(ctx) {
  const { status, targets, mine, arm = null, skipCamera = null, pending = false, moving = false } = ctx;
  const step = (key, stage, title, more = {}) => ({ key, stage, title, text: "", lines: [], buttons: [], candidates: [], tone: "", ...more });
  const p = placementOf(status);
  if (!p) return step("wait", 0, "차의 상태를 기다리고 있습니다");
  if (missionActive(status)) {
    if (status.operator_wait) return step("operator_wait", 2, "차가 서서 기다리고 있습니다", { text: "맨 위의 안내를 보세요", tone: "ask" });
    if (status.operator_request) {
      return step("answer", 2, "현장을 보고 답해 주세요", { text: requestText(status), tone: "ask",
        buttons: mine ? [{ do: "confirm", label: "확인했습니다", primary: true }, ...liftSteps(status).map(([what, label]) => ({ do: what, label })), { do: "reject", label: "아닙니다" }] : [{ do: "lease", label: "조종 권한 받기", primary: true }] });
    }
    // an approach that backs up: the panel with its warning is folded, so the card says it (the truck goes by itself)
    const back = reverseNow(status);
    const look = liveSearchText(status); // the panel is folded: the card says the live search too (Codex PR-1027 P3)
    const told = [back, look].filter(Boolean).join(" · ");
    return step("run", 2, PHASE_TEXT[status.mission.phase] ?? "작업을 하고 있습니다", told ? { text: told, tone: "ask" } : {});
  }
  // c-relook 2.4 (Codex 5b-2 rounds 2-3): the vehicle's own relook -- the move it is about to make, said on the card
  // ahead of the stop, rearm and placement cards (the latch it waits in is B's own; a placement edit is dropped)
  const lk = status.c_relook;
  if (recognitionOf(status) && lk && ["waiting", "submitted", "moved", "observing", "going"].includes(lk.state)) {
    return step("relook", 1, lk.state === "waiting" ? "차가 곧 스스로 움직여 다시 봅니다" : "차가 스스로 다시 보고 있습니다",
      { text: `${relookLine(status)} · 멈추려면 정지를 누르세요`, tone: lk.state === "waiting" ? "ask" : undefined });
  }
  if (!mine) return step("lease", 0, "조종 권한을 받으세요", { text: "받아야 팔레트를 놓고 차를 움직일 수 있습니다", buttons: [{ do: "lease", label: "조종 권한 받기", primary: true }] });
  if (status.restart_required) return step("restart", 2, "차의 프로그램을 다시 시작하세요", { text: "지난 작업을 정리하지 못했습니다", tone: "bad" });
  // open on a truck that has no record yet (its first run) and after a run that ended with the forks in: before the
  // rearm and the place, which it asks for anew
  if (Number.isInteger(status.field_recovery)) {
    return step("recovery", 2, "포크가 비어 있는지 보세요", { tone: "bad", buttons: [{ do: "recovery", label: "현장 복구 완료", primary: true }],
      text: "포크가 팔레트에서 빠져 있고 실린 것이 없으면 누르세요 · 처음 켰을 때와 지난 작업이 중간에 끝났을 때 나옵니다" });
  }
  if (status.mode === "STOPPED" || status.permit?.state === "LATCHED") {
    if (String(status.permit?.reason ?? "").endsWith("case_a:approach_reverse_in_d5_lead")) {
      const up = (v) => (Math.ceil(Number(v) * 10 - 1e-6) / 10).toFixed(1);
      const room = status.case_a_no_room;
      return step("rearm", 2, "물러날 자리가 모자랍니다", { tone: "bad", buttons: [{ do: "rearm", label: "정지 풀기", primary: true }],
        text: room?.pallets?.length ? `팔레트가 가까워 먼저 물러나야 합니다 · ${behindText(room.pallets)} · 그 뒤 정지를 풀고 [시작]을 누르세요`
          : `팔레트가 가까워 먼저 물러나야 합니다 · ${room ? `차 뒤로 약 ${up(room.need_m)} m 를 비우거나, 차를 ${up(room.push_m)} m 쯤` : "차를 2 m 쯤"} 뒤로 민 뒤 정지를 풀고 [시작]을 누르세요` });
    }
    if (!startRearms(status)) {
      return step("rearm", 2, "정지를 풀어 주세요", { text: "주변을 확인한 뒤 누르세요", tone: "bad", buttons: [{ do: "rearm", label: "정지 풀기", primary: true }] });
    }
  }
  if (Number.isInteger(status.relocalize_generation)) {
    if (status.relocalize_ready === false) {
      return step("relocalize", 2, "위치를 잡는 중입니다", { text: "차를 세워 두고 잠시 뒤 누르세요", more: true });
    }
    return step("relocalize", 2, "차의 위치를 다시 확인해 주세요", { text: "아래 '자세한 상태'에서 [재위치 확인]을 누르세요", tone: "bad", more: true });
  }
  for (const item of ["pallet", "drop"]) {
    if (p[item] && arm !== item) continue;
    if (arm && arm !== item) continue;
    const on = arm === item;
    const last = item === "pallet" && (status.mission?.status === "done" || status.mission?.phase === "complete" && status.mission?.end_reason === "complete") ? "지난 작업을 마쳤습니다 · " : item === "pallet" && status.mission?.end_reason ? "지난 작업이 중간에 끝났습니다 · " : "";
    return step(`place_${item}`, 0, item === "pallet" ? "팔레트를 지도에 놓으세요" : "내려놓을 자리를 지도에 놓으세요", {
      text: on ? ["지도에서 그 자리를 누르세요 · 누른 채 끌면 지게차가 들어가는 방향이 됩니다", item === "pallet" ? faceText(p) : ""].filter(Boolean).join(" · ") : `${last}실제로 ${item === "pallet" ? "있는" : "내려놓을"} 자리를 지도에서 찍으면 됩니다`,
      buttons: on ? [{ do: "disarm", label: "그만두기" }] : [{ do: `arm_${item}`, label: `${ITEM_TEXT[item]} 놓기`, primary: true }] });
  }
  const rec = recognitionOf(status);
  const reg = registeredNow(status, targets);
  if (p.camera_missing) { // the pallet's spot on the map alone only when the person says so
    return step("camera_missing", 1, "카메라가 켜지지 않았습니다", { tone: "bad",
      text: "운용을 다시 켜면 카메라도 다시 켭니다 · 카메라 없이 가면 지도에 찍은 자리 그대로 포크를 넣습니다",
      buttons: [{ do: "skip_camera", label: "카메라 없이 시작" }] });
  }
  // without the camera: only while the placed pallet's own registration is the one in force
  // D9: a pallet standing above the floor is picked from its own spot only, never from the camera's
  const raised = p.pick_height?.now_m > 0;
  if (raised && isCamera(reg)) {
    return step("raised_again", 1, "찍은 자리로 다시 정하세요", { text: "높은 곳의 팔레트는 카메라로 찾은 자리로는 집지 못합니다",
      buttons: [{ do: "skip_camera", label: "찍은 자리로 정하기", primary: true }] });
  }
  const camera = rec && !raised && !observeOnlyNotice(status) && !p.pallet.no_camera && (skipCamera !== p.rev || isCamera(reg));
  // the vehicle looked and could not go on by itself: the pallet put right, one press looks again and goes on
  if (camera && lk?.goes_on && lk.state === "person" && status.recognition_handoff) {
    return step("look_again", 1, "팔레트를 확인해 주세요", { tone: "ask",
      text: `${goesOnWhy(status)} · 팔레트를 바로 놓은 뒤 누르면 다시 읽고 이어서 들어갑니다`,
      buttons: [{ do: "go_on", label: "다시 읽고 들어가기", primary: true }, { do: "skip_camera", label: "카메라 없이 시작" }] });
  }
  const fromMap = rec?.registration?.from_map === true; // registered from its place on the map; the camera looks later
  const near = Boolean(status.recognition_handoff); // in front of the pallet: the near look comes next
  if (camera && (!isCamera(reg) || (reg.invalid && !fromMap) || (near && reg.stage !== "C"))) {
    const skip = { do: "skip_camera", label: "카메라 없이 시작" };
    const stage = near ? "C" : "B";
    const o = rec.observe;
    if (o?.status === "observing") return step("observing", 1, "팔레트를 찾고 있습니다", { text: `사진 ${o.have ?? 0}/${o.n} 장 · 차를 움직이지 마세요` });
    const found = (rec.candidates ?? []).filter((x) => x.registrable);
    const again = { do: `observe_${stage}`, label: "다시 찾기" };
    if (found.length) {
      return step("pick", 1, found.length > 1 ? "맞는 팔레트를 고르세요" : "이 팔레트가 맞나요?", {
        text: "그 자리에 실제 팔레트가 있는지 보고 고르세요 · 지도의 초록 팔레트를 눌러도 됩니다", buttons: [again, skip],
        candidates: found.map((x, i) => ({ id: x.candidate_id, n: i + 1, primary: Boolean(x.suggested) || found.length === 1,
          text: [`${i + 1}번`, Number.isFinite(x.placed_off_m) ? `찍은 자리에서 ${Math.round(x.placed_off_m * 100)} cm` : "", x.confidence === "low" ? "흐릿함" : "또렷함"].filter(Boolean).join(" · ") })) });
    }
    const lost = o && o.status !== "done" ? `${OBSERVE_TEXT[o.status] ?? "팔레트를 찾지 못했습니다"} · ` : o?.status === "done" ? "팔레트를 찾지 못했습니다 · " : "";
    return step("camera", 1, stage === "C" ? "가까이에서 한 번 더 확인하세요" : "카메라로 팔레트를 확인하세요", {
      text: lost + (guideText(rec.guide) || "지금 자리에서 팔레트가 잘 보입니다"),
      buttons: [{ do: `observe_${stage}`, label: "카메라로 확인", primary: true }, skip] });
  }
  // the pallet confirmation and the bypass a start without the camera needs are what the button itself gives
  const own = ["pallet_confirm", ...(p.start_bypass ?? [])];
  const blocked = preconditionRows(status).filter((r) => r.cls === "blocked" && !own.some((x) => r.key.endsWith(`:${x}`))).map((r) => r.text);
  const unseen = moving ? "바꾼 내용을 차에 보내면 시작할 수 있습니다" : poseWaiting(status, targets) ? "카메라로 찾은 자리를 받고 있습니다" : "";
  const wait = unseen || (reg?.invalid ? "stand" : confirmWaitText(reg, status, targets));
  const lines = startLines(status, reg);
  const first = reg?.stage === "B" && !goesOn(status, reg); // a far look: up to the pallet's front, where the near look follows
  const broke = status.mission?.end_reason === "b_plan_changed" ? "길이 바뀌어 멈췄습니다 · 지도의 새 길을 보세요 · "
    : /blocked_by_pallet:/.test(status.mission?.end_reason ?? "") ? "다른 팔레트가 길을 막아 끝났습니다 · 지도에서 확인하세요 · "
    : ["failed", "cancelled"].includes(status.mission?.status) ? "지난 작업이 중간에 끝났습니다 · " : "";
  return step("start", 2, first ? "현장을 보고 팔레트 앞까지 보내세요" : "현장을 보고 시작하세요", { lines,
    text: broke + (blocked.length ? `아직 시작할 수 없습니다 · ${blocked[0]}${blocked.length > 1 ? ` 외 ${blocked.length - 1}가지` : ""}` : unseen ? unseen : wait ? (Number.isInteger(status.still_serial) ? "차의 새 상태를 기다리고 있습니다" : "차가 멈추기를 기다리고 있습니다") : lines.length ? "아래가 모두 맞으면 누르세요" : ""),
    tone: blocked.length ? "bad" : "", more: blocked.length > 0,
    buttons: [{ do: "start", label: first ? "팔레트 앞까지 가기" : "시작", primary: true, off: pending || Boolean(wait) }] });
}

// What a drawn button acts on: a press that comes after it changed does nothing (Codex PR-1 round 2 P1-2).
export function pressKey(name, status, gens, targets) {
  const base = [name, status.session_epoch, gens.lease_id, status.lease?.holder ?? null];
  if (name === "start") {
    const reg = registeredNow(status, targets);
    return JSON.stringify([checksKey(status, gens, reg, palletConfirmTexts(status, reg) ?? []), reg?.pose, placementOf(status)?.drop]);
  }
  if (name === "rearm") return JSON.stringify([...base, status.control_gen, gens.control_gen]);
  if (name === "recovery") return JSON.stringify([...base, status.field_recovery]);
  if (["confirm", "reject", "lift_down", "lift_up"].includes(name)) return JSON.stringify([...base, answerKey(status)]);
  const p = placementOf(status);
  return JSON.stringify([...base, p?.rev, ...(name === "move" ? [p?.check?.item, p?.check?.pose, p?.check?.move] : [])]);
}

const isCamera = (reg) => Boolean(reg && (reg.stage === "B" || reg.stage === "C"));

// How long the run still takes missions; at 0 a full transport under way goes on to its end.
export function leftText(status) {
  const left = status?.run_left_s;
  if (!Number.isFinite(left)) return "";
  if (left > 0) return left < 60 ? "운영 시간이 1분도 남지 않았습니다" : `운영 시간이 ${Math.floor(left / 60)}분 남았습니다`;
  return missionActive(status) && status.transport_mode === "full" ? "운영 시간이 다 됐습니다 · 이 작업을 끝까지 한 뒤 꺼집니다" : "운영 시간이 다 돼 꺼지고 있습니다";
}
