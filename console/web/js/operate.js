// Moving a pallet by the operating run (docs/plans/2026-12-25-fewer-presses.md): what one press of [시작] asks for next
// until the mission runs, the request of each, and the card for each state. The vehicle judges and drives; this only
// orders the requests. Pure module: page.js gives it every state and draws, as with moves.js.
//
// A place is moves.js's: [x, y, deg], the middle of the front face on the map and the way the forks go in. The vehicle's
// is the pallet's centre, in radians.

import { DROP_TOO, highNotes, offered, PALLET_TOO, steps } from "./moves.js";
import { waitView } from "./operatorwait.js";
import { SEARCH_NOT_YET_S, SEARCH_USUAL, missionActive, onForks, placeFields, placementOf, registeredNow, startRearms } from "./placement.js";
import { under } from "./platforms.js";
import { rejectText } from "./profile.js";
import { startFields, submitRevision } from "./realpanel.js";
import { goesOnWhy, relookLine, submitFields } from "./realrecognition.js";
import { reasonText } from "./results.js";
import { CLEARS, createTask } from "./task.js";
import { RED, SELF, STILL, stopWords } from "./words.js";

const rad = (d) => (d * Math.PI) / 180;
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const SAME_M = 0.006; // the marks are whole centimetres
const SAME_RAD = 0.0018; // and tenths of a degree

export const isOperating = (st) => Boolean(st?.permit && st?.placement); // a state of the operating run's

// ------------------------------------------------------------------ places
export const sizeOf = (p) => (p?.kinds ?? []).find((k) => k.id === p.default_kind) ?? { depth_m: 0.295, width_m: 0.455 };
export function centreOf([x, y, deg], size) {
  const yaw = wrap(rad(deg));
  return [x + (size.depth_m / 2) * Math.cos(yaw), y + (size.depth_m / 2) * Math.sin(yaw), yaw];
}
export function faceOf([x, y, yaw], size) {
  return [x - (size.depth_m / 2) * Math.cos(yaw), y - (size.depth_m / 2) * Math.sin(yaw), Math.round((yaw * 1800) / Math.PI) / 10];
}
const same = (a, b) => Boolean(a && b) && Math.hypot(a[0] - b[0], a[1] - b[1]) < SAME_M && Math.abs(wrap(a[2] - b[2])) < SAME_RAD;

// the places as the vehicle has them, for a page opened while it runs: {pallet, drop}
export function placesNow(st) {
  const p = placementOf(st);
  const size = sizeOf(p);
  return { pallet: p?.pallet ? faceOf(p.pallet.pose, size) : null, drop: p?.drop ? faceOf(p.drop.pose, size) : null };
}

// Where the pallets it put down stand, the newest first (placement.put_down); one the next drop was laid over is gone, and so is one that cannot stand there any more (``gone``).
export function putPlaces(st) {
  const p = placementOf(st);
  return (p?.put_down ?? []).filter((q) => q.under !== "drop" && q.under !== "gone").map((q) => faceOf(q.pose, sizeOf(p))).reverse();
}

// Which of the two the vehicle does not have as marked; null: both are there.
function misplaced(st, job) {
  const p = placementOf(st);
  const size = sizeOf(p);
  if (!same(p.pallet?.pose, centreOf(job.pallet, size)) || Boolean(p.pallet.no_camera) !== (job.camera === false)) return "place_pallet";
  return same(p.drop?.pose, centreOf(job.drop, size)) && !otherHeight(p, job) ? null : "place_drop";
}
// job.high: of the platform the drop is marked on, 0 on the floor. The vehicle puts down at the height it was told last.
const otherHeight = (p, { high = null }) => high !== null && Boolean(p.drop_height) && Math.abs(p.drop_height.chosen_m - high) > 0.0005;
// how high the running vehicle puts down; null: it does not say, 0: on the floor alone
export const putMost = (st) => placementOf(st)?.drop_height?.max_m ?? null;

const otherMap = (st, hub) => {
  const [here, there] = [st?.map?.site_map?.map_id, hub?.survey?.drive_map?.map_id];
  return Boolean(here && there && here !== there);
};

// ------------------------------------------------------------------ what does not go, before the start
// What the operating run cannot do with these places, told as they are marked; [] when nothing is known against it. It
// keeps nobody from the start. platforms: platforms.js's list. most: the highest it puts down on.
export function limitsOf({ pallet = null, drop = null, platforms = [], hub = null, most = null }) {
  const out = [];
  const size = { depth_m: 0.295, width_m: 0.455 };
  const box = { deep: size.depth_m, half: size.width_m / 2 };
  if (pallet && under(platforms, pallet, box)) out.push("팔레트를 플랫폼 위에 찍었습니다. 운용 모드는 아직 바닥에 있는 팔레트만 집습니다.");
  if (drop) out.push(...highNotes({ drop: { on: under(platforms, drop, box)?.high ?? null, most: most || null } }));
  if (pallet && drop && overlap(centreOf(pallet, size), centreOf(drop, size), size)) out.push("팔레트와 내릴 곳이 겹칩니다. 내릴 곳을 옮기세요.");
  const reg = hub?.survey?.registered;
  const map = hub?.survey?.drive_map?.map_id;
  if (reg === undefined) return out; // a hub that does not say
  if (reg?.pending) out.push("이 지도를 운용 모드에 등록하는 중입니다. 끝난 뒤에 시작하세요.");
  else if (!reg?.map_id) out.push("운용 모드에 등록한 지도가 없습니다. 지도를 먼저 등록해야 합니다.");
  else if (map && reg.map_id !== map) out.push("운용 모드에는 다른 지도가 등록되어 있습니다. 지금 지도를 등록해야 합니다.");
  return out;
}
// two pallets of one size over each other: no side of either keeps them apart
function overlap(a, b, { depth_m: d, width_m: w }) {
  const corners = ([x, y, yaw]) => [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([i, j]) => [x + (i * d * Math.cos(yaw) - j * w * Math.sin(yaw)) / 2, y + (i * d * Math.sin(yaw) + j * w * Math.cos(yaw)) / 2]);
  const [p, q] = [corners(a), corners(b)];
  return [a[2], a[2] + Math.PI / 2, b[2], b[2] + Math.PI / 2].every((t) => {
    const on = (c) => c.map(([x, y]) => x * Math.cos(t) + y * Math.sin(t));
    const [u, v] = [on(p), on(q)];
    return Math.min(...u) < Math.max(...v) && Math.min(...v) < Math.max(...u);
  });
}

// ------------------------------------------------------------------ what to ask for next
// The board holds a fault: the press asks the vehicle to let it go, and the board decides. One that stays is a person's.
const faulted = (st) => (st.mode === "STOPPED" || st.permit.state === "LATCHED") && Boolean(st.why?.clear);
const recoveryOpen = (st) => Number.isInteger(st?.field_recovery);
const isCamera = (reg) => reg?.stage === "B" || reg?.stage === "C";

// What a press cannot get past: its job ends and the card says it. null: go on, or wait.
function stuck(job, st, hub) {
  if (st.restart_required) return "restart";
  if (otherMap(st, hub)) return "other_map";
  if (faulted(st) && job.clears >= CLEARS) return "fault";
  if (st.start_choice) return st.start_choice.said || (job.pick && job.pickId === st.start_choice.id) ? null : "choose_place"; // first: it starts the run anew
  if (recoveryOpen(st) && !job.forksClear) return "forks";
  if (st.manual_only_blocking) return "lost";
  if (job.kind === "start" && !recoveryOpen(st) && startUnknown(st) && !vouched(st, job)) return "start_place";
  if (job.kind !== "start" || recoveryOpen(st) || Number.isInteger(st.relocalize_generation) || misplaced(st, job)) return null;
  const p = placementOf(st);
  if (p.camera_missing) return "camera";
  return badNow(p) && job.camera !== false && !seen(st) ? "place" : null; // with a way there the vehicle is asked all the same
}
// Its scans did not find the truck where the map begins, and nothing looks for it any more. That it stands there all the
// same is a person's word: said by itself, it put a truck driven elsewhere at the map's start (mock 2026-12-25).
const startUnknown = (st) => Number.isInteger(st.relocalize_generation) && st.relocalize_ready === null
  && !(st.relocalize?.state === "waiting" && st.relocalize.generation === st.relocalize_generation);
// a person's word goes with one declaration: refused or void (the truck moved), it is asked for again
const vouched = (st, job) => Boolean(job.here) && (job.hereAt === undefined || job.hereAt === (st.relocalize?.attempt ?? null));
const badNow = (p) => p?.check?.rev === p?.rev && p?.check?.state === "bad";
const seen = (st, targets = null) => { const reg = registeredNow(st, targets); return isCamera(reg) && !reg.invalid; };

// the truck stands in the middle of its job until a person says to go on
const lostWait = (st) => (missionActive(st) && st.operator_wait && !st.operator_wait.resume ? st.operator_wait : null);

// The vehicle's scans fit more than one place of the map, or none: [[x, y, rad], …], the best first; null: its place is known
export const startPlaces = (st) => (isOperating(st) && st.start_choice && !st.start_choice.said ? { id: st.start_choice.id, places: st.start_choice.candidates ?? [] } : null);

// with the load on, no way into the drop: {move, pose, wall_m} of the nearest place that works (move null: none near by)
export const dropOffer = (st) => (missionActive(st) ? st.live_search?.drop ?? null : null);
const stillOffered = (st, to) => same(dropOffer(st)?.pose, to); // another place by now, or none: that press is over

// job.kind: "drop" ({to}: the load goes there instead), "start" ({pallet, drop, high: of the platform under the drop, camera, narrow: in a narrow aisle, forksClear, here, pick, pickId: the place picked of startPlaces}), "look" (the pallet put right: look again and go in) or "resume"
export function nextOfOperate({ job, st, hub, hasLease, targets = null, doing = null, asked = false, again = false, now = null }) {
  const since = job?.wants ?? null;
  if (job) job.wants = null; // what alone is missing for the start now that the way is found, and since when
  if (hub.mode !== "operating" || !hub.child || again && !hub.child.listening) return job && !doing && !asked ? "mode" : null;
  if (!job || !hub.child.listening || !isOperating(st)) return null;
  if (job.kind === "resume") return !lostWait(st) || movedSince(job, st) ? null : hasLease ? "resume" : (st.lease?.holder ?? null) === null ? "lease" : null;
  if (job.kind === "drop") return !stillOffered(st, job.to) ? null : hasLease ? "move_drop" : (st.lease?.holder ?? null) === null ? "lease" : null;
  if (missionActive(st)) return null;
  // a narrow aisle is an argument the run is started with: one that came up the other way is started anew
  // (a place to be picked first: it starts the run anew too)
  if (job.kind === "start" && !st.start_choice && typeof hub.narrow_aisle === "boolean" && hub.narrow_aisle !== Boolean(job.narrow)) return "mode";
  if (stuck(job, st, hub)) return null;
  if (!hasLease) return (st.lease?.holder ?? null) === null ? "lease" : null;
  // the place a person picked is the run's next start: written, and the run started anew
  if (st.start_choice) return !st.start_choice.said ? "start_place" : job.comes && asked ? null : "mode";
  if (faulted(st)) return "clear";
  if (recoveryOpen(st)) return "recovery";
  if (st.mode === "STOPPED" || st.permit.state === "LATCHED") return st.standing === false ? null : "rearm";
  if (job.kind === "look") return st.recognition_handoff ? "look" : null;
  if (Number.isInteger(st.relocalize_generation)) {
    const r = st.relocalize ?? {};
    if (r.state === "waiting" && r.generation === st.relocalize_generation) return null;
    return st.relocalize_ready === true ? "relocalize" : st.relocalize_ready === null && job.here && job.hereAt === undefined ? "declare" : null;
  }
  const put = misplaced(st, job);
  if (put) return put;
  // in front of the pallet, what the camera saw last being no more: no way is registered from here, it looks again and goes on
  if (st.recognition_handoff && st.c_relook?.goes_on && st.c_relook.state === "person" && job.camera !== false && !seen(st, targets)) return "look";
  const reg = registeredNow(st, targets);
  // the camera's way is not there yet: the vehicle registers it as soon as it stands and has one
  const wants = job.camera !== false && !seen(st, targets) || submitRevision(reg, st, targets) === null ? "registration"
    : startFields(reg, st, targets) !== null ? null : reg.serial !== st.register_serial ? "registration" : Number.isInteger(st.still_serial) ? "way_in" : "stand";
  if (wants) {
    const c = placementOf(st).check;
    if (c?.state === "ok" && c.rev === placementOf(st).rev) job.wants = { what: wants, at: since?.what === wants ? since.at : now };
    return null;
  }
  if (missingBypass(st, job)) return "bypass";
  return st.operator_start === true ? "submit" : "confirm";
}
// the checks a start goes without: the pocket reading the person gave up, and the tilt watch where the truck has no
// inertial sensor to look at (nothing else opens it, and a start would wait for ever; the card says it is off)
const missingBypass = (st, job) => [...(job?.camera === false ? placementOf(st)?.start_bypass ?? [] : []), ...(st.imu_unqualified ? ["imu"] : [])].find((c) => !st.bypassed?.includes(c)) ?? null;

const operateDone = (job, st, hub) => !isOperating(st) ? false : job.kind === "resume" ? !lostWait(st) || movedSince(job, st) : job.kind === "look" && !st.recognition_handoff ? true : job.kind === "drop" ? !stillOffered(st, job.to) : missionActive(st) || Boolean(hub?.mode === "operating" && stuck(job, st, hub));
// refused for a moment only: the look is asked for again (without the control, that first)
const SETTLES = ["not_still", "slam_stale", "recognition_busy", "armed", "no_lease", "stale_lease", "stale_control"];
// "go on" is said of the stand the person saw: once the truck has moved since, or its wheels were tried again, it is asked for again (the arbiter's stale_wait)
const movedSince = (job, st) => job.wait !== null && st.operator_wait.id !== job.wait && ["moved_in_silence", "wheels_stand"].includes(st.operator_wait.reason);
export const createOperateTask = ({ now }) => createTask({ now, next: nextOfOperate, done: operateDone, last: ["submit", "look", "resume", "move_drop"], keeps: (what, job, why) => what !== "look" || job.kind === "start" || SETTLES.includes(why),
  // the control is kept for the screen that broke off: this one asks no more, or it would drive on once that time is over
  ends: (what, why) => what === "declare" || why === "start_place_not_written" || what === "lease" && why === "lease_reserved" });

// The request a name stands for: {to: "hub" | "truck", type, fields}; null when the state no longer has what it names.
// job: the task's; targets: the session's newest target list.
export function operateRequest(what, { job = null, st, targets = null }) {
  const truck = (type, fields = {}) => ({ to: "truck", type, fields });
  const p = placementOf(st);
  const reg = registeredNow(st, targets);
  const ask = st?.operator_request;
  switch (what) {
    case "start_place": return truck("start_place", { id: job.pickId, pose: job.pick });
    case "mode":
      // over the run that took the person's word: what it still says ends nothing
      if (st?.start_choice?.said) job.comes = (s) => isOperating(s) && !s.start_choice?.said;
      else if (job?.kind === "start" && isOperating(st)) { const epoch = st.session_epoch; job.comes = (s) => isOperating(s) && s.session_epoch !== epoch; }
      return { to: "hub", type: "mode", fields: { to: "operating", ...(job?.kind === "start" ? { narrow_aisle: Boolean(job.narrow) } : {}) } };
    case "lease": return truck("lease");
    case "clear": return truck("fault_clear");
    case "rearm": return truck("rearm");
    case "recovery": return recoveryOpen(st) ? truck("recovery", { recovery_id: st.field_recovery, action: "done" }) : null;
    case "relocalize": return truck("relocalize_confirm", { generation: st.relocalize_generation });
    case "declare":
      job.hereAt = st.relocalize?.attempt ?? null; // used up
      return truck("relocalize_declare", { generation: st.relocalize_generation });
    case "resume": return truck("mission_resume", { mission_id: st.mission.mission_id, wait_id: st.operator_wait.id });
    case "place_pallet": return truck("place", placeFields(st, "pallet", centreOf(job.pallet, sizeOf(p)), { kind: p.default_kind, ...(job.camera === false ? { camera: false } : {}) }));
    case "place_drop": return truck("place", { ...placeFields(st, "drop", centreOf(job.drop, sizeOf(p))), ...(otherHeight(p, job) ? { surface_m: job.high } : {}) });
    case "move_drop": return truck("place", placeFields(st, "drop", job.to));
    case "bypass": return truck("check_bypass", { check: missingBypass(st, job), on: true, for_start: true });
    case "confirm": return truck("operator_start", startFields(reg, st, targets));
    case "submit": return truck("mission_submit", submitFields(reg, reg.pallet, p.drop.id, submitRevision(reg, st, targets)));
    case "look": return truck("recognize", { stage: "C", pallet_id: p.pallet.id, goes_on: true });
    case "yes":
    case "no": return ask ? truck("operator_answer", { kind: ask.kind, serial: ask.serial, verdict: what === "yes" ? "confirm" : "reject" }) : null;
    default: return null;
  }
}

// ------------------------------------------------------------------ what is drawn
// {truck: [x, y, rad], path: [[x, y], …], stage}: the rear axle and the way last looked up, on the map
export function operateScene(st) {
  const at = st?.map?.pose;
  const way = placementOf(st)?.check?.path;
  return { truck: at ? [at.x_m, at.y_m, at.yaw_rad] : null, path: way?.length > 1 ? way.map(([x, y]) => [x, y]) : null, stage: stageOf(st) };
}

// ------------------------------------------------------------------ the card
export const STAGES = ["ready", "goto", "look", "in", "lift", "carry", "down", "home"];
const NAME = { ready: "길 찾기", goto: "팔레트 앞으로 가기", look: "카메라로 팔레트 보기", in: "포크 넣기", lift: "팔레트 들기", carry: "내릴 곳으로 가기", down: "내려놓기", home: "처음 자리로 돌아오기" };
const SAY = { ready: "갈 길을 찾고 있습니다", goto: "팔레트 앞으로 가고 있습니다", look: "서서 팔레트를 보고 있습니다", in: "포크를 넣고 있습니다", lift: "팔레트를 들고 있습니다",
  carry: "내릴 곳으로 가고 있습니다", down: "팔레트를 내려놓고 있습니다", home: "처음 자리로 돌아오고 있습니다" };
const OF_PHASE = { planning: "ready", observe: "ready", approach: "goto", insert: "in", lift: "lift", extract: "lift", transport: "carry", lower: "down", withdraw: "down", settle: "down", home_settle: "home", return_home: "home" };
const LOOKS = ["observing", "waiting", "submitted", "moved", "going"]; // the vehicle goes on by itself
const looking = (st) => !missionActive(st) && Boolean(st?.c_relook?.goes_on) && LOOKS.includes(st.c_relook.state);

function stageOf(st) {
  if (looking(st)) return "look";
  if (!missionActive(st)) return null;
  const near = Boolean(st.c_relook?.goes_on) && st.c_relook.state === "gone_in";
  const s = OF_PHASE[st.mission.phase] ?? "ready";
  return near && (s === "ready" || s === "goto") ? "in" : s;
}

const ASKS = { lifted: "팔레트가 포크 위에 올라 바닥에서 떨어졌나요?", settled: "팔레트가 바닥에 다 내려앉았나요?", withdrawn: "포크가 팔레트에서 다 빠졌나요?",
  overhang: "팔레트가 받침 밖으로 나갑니다. 그대로 내려도 되나요?",
  way_clear: "차 뒤로 1 m 안에 사람이나 물건이 없나요?" };
const ASKS_MORE = { way_clear: "포크를 빼다가 라이다로 보이지 않는 바닥 앞에 섰습니다. 비어 있으면 [예]를 누르세요. 이어서 천천히 빼고, 무엇이 보이면 바로 섭니다." };
// the raise ended short: the pallet would go in over the platform with this little under it
const tooLow = (ask) => (Number.isFinite(ask.drop_room_m) ? `포크가 덜 올라왔습니다. 이대로 가면 팔레트 밑면과 플랫폼 사이가 ${(ask.drop_room_m * 100).toFixed(1)} cm 입니다. 팔레트가 플랫폼에 걸릴 것 같으면 [아니오]를 누르세요.` : null);
// what the run went on without anybody or anything having told it
const UNSURE = { lifted: { not_checked: () => "팔레트가 들렸는지는 확인하지 않았습니다." }, settled: {
  not_felt: () => "플랫폼에 닿은 것을 느끼지 못했습니다. 끝까지 내렸으니 놓은 것으로 보고 이어 갑니다.",
  current_off: (c) => c.on_m === 0 ? `바닥보다 ${Math.abs(c.off_m * 100).toFixed(0)} cm쯤 위에서 멈춘 것으로 보입니다. 팔레트가 무언가에 얹혔을 수 있으니 살펴 주세요. 놓은 것으로 보고 이어 갑니다.` : `적어 둔 플랫폼 높이보다 ${Math.abs(c.off_m * 100).toFixed(0)} cm ${c.off_m > 0 ? "위" : "아래"}에서 닿았습니다. 높이나 자리가 다를 수 있습니다.` } };
export function uncheckedLines(st) {
  const id = st?.mission?.mission_id ?? null;
  return [...(st?.imu_unqualified || st?.imu_off ? ["기울기 센서가 켜지지 않아, 차가 기울어도 스스로 서지 않습니다."] : []),
    ...(st?.self_checks ?? []).filter((c) => UNSURE[c.kind]?.[c.how] && (id === null || c.mission_id === id)).map((c) => UNSURE[c.kind][c.how](c))];
}
const notes = (list) => list.map((x) => `<p class="note">${x}</p>`).join("");
function list(st, stage, all = false) {
  const own = placementOf(st)?.pallet?.no_camera ? STAGES.filter((x) => x !== "look") : STAGES;
  return steps(own, all ? -1 : own.indexOf(stage), all ? own : [], (x) => NAME[x]);
}

const STUCK = {
  restart: ["운용 모드를 다시 켜야 합니다", "지난 작업을 정리하지 못했습니다. 누르면 다시 켭니다.", { label: "다시 켜기", act: "reopen" }],
  other_map: ["운용 모드가 다른 지도를 쓰고 있습니다", "지금 지도를 운용 모드에 등록한 뒤 다시 켜세요.", null],
  lost: ["차가 지도의 어디에 있는지 놓쳤습니다", "누르면 다시 켜서 지도 전체에서 찾습니다.", { label: "다시 켜기", act: "reopen" }],
  start_place: ["차의 자리를 확인해 주세요", "라이다로 본 모습이 지도와 맞지 않습니다. 차가 지도에 그려진 자리에 있으면 누르세요. 다른 곳에 있으면 다시 켜세요. 지도 전체에서 찾습니다.",
    { label: "그 자리에 있음, 시작", act: "start_here", moves: true }, [["reopen", "다시 켜기"]]],
  camera: ["카메라가 켜지지 않았습니다", "카메라의 USB 선을 보고 다시 켜세요. 카메라 없이 가면 지도에 찍은 자리 그대로 포크를 넣습니다.", { label: "다시 켜기", act: "reopen" }, [["blind", "카메라 없이 가기"]]],
};
const WALLS_HIDDEN = [STUCK.start_place[0], "새 물건이 벽을 가려 확실하지 않습니다. 차가 지도에 그려진 자리에 있으면 누르세요. 다른 곳에 있으면 다시 켜세요.", ...STUCK.start_place.slice(2)];
const PLACE = { outside_zone: "지도에서 다니기로 한 곳 밖입니다.", on_wall: "벽이나 물건과 겹칩니다.", on_truck: "차와 너무 가깝습니다.", no_route_to_pallet: "팔레트까지 가는 길이 없습니다.",
  no_route_out: "팔레트를 들고 빠져나올 길이 없습니다.", no_route_to_drop: "내릴 곳까지 가는 길이 없습니다.", no_route_home: "일을 마치고 돌아올 길이 없습니다.", pallet_in_way: "앞서 내려놓은 팔레트가 길을 막고 있습니다.",
  support_in_way: "플랫폼이 길을 막고 있습니다.", no_room_front: "차가 들어갈 앞자리가 모자랍니다.", no_route: "길을 찾지 못했습니다.", truck_boxed: "차가 벽이나 팔레트에 너무 붙어 있습니다." };
function badPlace(st) {
  const c = placementOf(st)?.check;
  const what = c?.item === "drop" ? "내릴 곳" : "팔레트 자리";
  const how = Array.isArray(c?.move) ? shift(c.move) : "";
  return [c?.reason === "truck_boxed" ? "차가 출발할 자리가 없습니다" : `${what}${what.endsWith("곳") ? "을" : "를"} 옮겨야 합니다`,
    `${PLACE[c?.reason] ?? "쓸 수 없는 자리입니다."} ${how ? `지도에서 ${how} 옮기면 됩니다.` : "지도에서 끌어 옮긴 뒤 누르세요."}`];
}
export function shift([dx, dy]) {
  const part = (v, plus, minus) => (Math.abs(v) < 0.025 ? "" : `${v > 0 ? plus : minus}으로 ${Math.round(Math.abs(v) * 100)} cm`);
  return [part(dx, "오른쪽", "왼쪽"), part(dy, "위쪽", "아래쪽")].filter(Boolean).join(", ");
}

// why the last mission ended by itself -> [what happened, what to do]; the vehicle's codes stay off the card
const ENDS = [
  [/^blocked_by_pallet:/, ["다른 팔레트가 길을 막았습니다", "지도에서 그 팔레트를 보고 치우거나 자리를 옮기세요."]],
  [/plan|route/, ["갈 길을 찾지 못했습니다", "차 둘레와 가는 길에 놓인 것을 치우고 누르세요."]],
  [/hold_expired|slam|locali/, ["차의 자리를 놓쳐 멈췄습니다", "차 둘레를 보고 누르세요."]],
];
const strandedAt = (st) => st?.c_relook?.goes_on && st.c_relook.state === "person" && st.c_relook.step === "stand" && !st.recognition_handoff;
function endWords(st) {
  if (st.why?.clear) {
    const { title, text } = stopWords(st.why);
    return [title, text];
  }
  const own = String(st.permit?.reason ?? "").startsWith("mission_end:");
  // it came up to the pallet and cannot look from there: the start does it all again from where it stands
  if (strandedAt(st) && (own || startRearms(st))) return ["팔레트 앞에서 멈췄습니다", `${goesOnText(st)} 차 둘레를 보고 누르면 여기서 다시 시작합니다.`];
  const said = own ? ENDS.find(([re]) => re.test(String(st.mission?.end_reason ?? "")))?.[1] : null;
  if (said) return said;
  if (own) return ["하던 일이 멈췄습니다", "차 둘레를 보고 누르세요. 까닭은 [정비]에 적혀 있습니다."];
  const { title, text } = stopWords(st.why);
  return [title, text];
}

const FORKS = { label: "포크 비었음, 시작", act: "start_clear", moves: true };

// v: {st: the operating run's state, or the last one kept, hub, task, marks, hasLease, live, doing, anew: new places were
// asked for, notes: limitsOf's, walls: moves.js wallNote's, kinds: placekind.js's choice}
export function operateView(v) {
  const { st, hub, task, marks, live = true } = v;
  const job = task?.job ?? null;
  const run = isOperating(st);
  const stopped = run && (st.mode === "STOPPED" || st.permit.state === "LATCHED") && !startRearms(st);
  if (hub?.failed && !hub.child?.listening && !hub.switching) {
    return { ...RED, title: "운용 모드를 켜지 못했습니다", text: "차의 전원과 보드의 USB 선을 보고 누르세요. 까닭은 [정비]에 적혀 있습니다.", go: { label: "다시 켜기", act: "reopen" }, stage: null, stopped };
  }
  if (run && (missionActive(st) || looking(st))) return runningCard(st, { stopped, live, job, task, clientId: v.clientId ?? null });
  if (run && !v.anew) {
    const rl = st.c_relook;
    // a STOP pressed here ends what it waited for: the card to let it go and start again (the lead, 2026-12-28)
    if (!job && !faulted(st) && !stopped && rl?.goes_on && rl.state === "person" && st.recognition_handoff && !recoveryOpen(st)) {
      return { ...STILL, title: "팔레트를 봐 주세요", text: `${goesOnText(st)} 팔레트를 바로 놓은 뒤 누르면 다시 읽고 이어서 들어갑니다.`, mid: list(st, "look"),
        go: { label: "다시 읽고 들어가기", act: "look", moves: true }, side: [["blind", "카메라 없이 가기"]], stage: "look", stopped };
    }
    if (!job && st.mission?.end_reason === "complete") {
      return { ...STILL, title: "다 옮겼습니다", text: "차가 처음 자리로 돌아왔습니다.", mid: notes(uncheckedLines(st)) + list(st, null, true), go: { label: "더 옮기기", act: "anew" }, side: [["home", "처음으로"]], stage: null, stopped: false };
    }
  }
  const why = run && job === null && marks?.pallet && marks?.drop ? stuck({ kind: "start", pallet: marks.pallet, drop: marks.drop }, st, hub) : null;
  if (job) return waitingCard(v, { stopped });
  return markCard(v, { stopped, why });
}

function goesOnText(st) {
  const says = goesOnWhy(st);
  return /[가-힣]/.test(says) ? `${says}.` : "카메라로 팔레트를 읽지 못했습니다.";
}

const QUIT = "STOP 을 누르면 그만둡니다.";
const WAY_OUT = ["extract", "withdraw"];
const DETOUR = ["다른 길을 찾고 있습니다", "아직 길을 못 찾았습니다"];
const NARROW_NO_WAY = "좁은 통로에서 길을 못 찾았습니다";
const BY_ROUND = [["roundinstead", "멈추고 한 바퀴로 바꾸기"]];
const ROUND_PASSES = "'한 바퀴'는 이런 통로도 지나갑니다.";
const DETOUR_NOT_YET_S = 60; // on the way another way is found in ten to thirty seconds, or it is long

// why the truck stands on its way, while it goes on by itself -> [what, what helps]
function standWords(st) {
  const s = (w) => `${Math.floor(Number(w.since_s))}초째 서 있습니다.`;
  const b = st.blocked_wait;
  const away = st.slow_hold?.why === "new_scans" ? st.slow_hold : st.prepare_wait?.on === "scans" ? st.prepare_wait : null;
  if (st.slow_hold?.why === "new_pose") return ["차의 위치를 다시 찾고 있습니다", `${s(st.slow_hold)} 라이다는 돌아왔습니다. 주변과 위치가 새로 나오면 스스로 다시 갑니다. ${QUIT}`];
  if (away) return ["라이다가 끊겨 기다립니다", `${s(away)} 돌아오면 스스로 다시 갑니다. 오래 가면 라이다 전원과 선을 봐 주세요. ${QUIT}`];
  if (st.covered_wait) return ["라이다 앞을 봐 주세요", `벽이 있어야 할 쪽에서 돌아오는 빛이 없습니다. ${s(st.covered_wait)} 가린 것을 치우면 스스로 이어 갑니다.`];
  if (b) {
    const unseen = b.why === "unknown"; // nothing stands there: nobody has seen it empty
    if (WAY_OUT.includes(b.phase)) { // backing the forks out: no other way to look for
      return unseen
        ? ["포크를 빼는 길을 다 보지 못해 서 있습니다", `${s(b)} 스스로 조금 더 빼 보고, 그래도 보이지 않으면 여기서 여쭙니다. 라이다를 가린 것이 있으면 치워 주세요.`]
        : ["포크를 빼는 길이 막혀 서 있습니다", `${s(b)} 차 가까이에 놓인 것을 치우면 스스로 이어서 뺍니다.`];
    }
    if (unseen) return ["앞을 아직 다 보지 못해 서 있습니다", `${s(b)} 조금 움직여 다시 보고, 보이는 곳으로 가는 길을 찾습니다${b.tries > 0 ? ` (${b.tries}번째)` : ""}. 라이다를 가린 것이 있으면 치워 주세요.`];
    return ["앞이 막혀 서 있습니다", `${s(b)} ${b.limit_s == null ? `다른 길을 ${b.tries > 0 ? `${b.tries}번 찾았고 계속 찾습니다` : "찾고 있습니다"}.` : `${Math.round(Number(b.limit_s))}초가 되면 일을 멈춥니다.`} 가는 길에 놓인 것을 치우면 스스로 이어 갑니다.`];
  }
  if (st.plan_wait?.detour) {
    return [DETOUR[Number(st.plan_wait.since_s) >= DETOUR_NOT_YET_S ? 1 : 0],
      `${s(st.plan_wait)}${st.plan_wait.tries ? ` ${st.plan_wait.tries}번째이고, 자리를 조금 옮겨서 가는 길도 찾습니다.` : ""} 계속 찾고 있고, 찾으면 스스로 이어 갑니다. ${QUIT}`];
  }
  const own = st.live_search; // the stage's own way, asked for again and again from where it stands
  if (own && Number(own.since_s) >= 5) {
    const last = { transport: "계속 이러면 STOP 을 누르고 내려놓을 자리를 벽에서 띄워 다시 찍어 주세요." }[own.phase] ?? QUIT;
    return [Number(own.since_s) >= DETOUR_NOT_YET_S ? "아직 길을 못 찾았습니다" : "갈 길을 찾고 있습니다",
      `${s(own)} 계속 찾고 있고, 찾으면 스스로 이어 갑니다. ${last}`];
  }
  const shut = st.prepare_wait?.no_way;
  if (shut) { // the job stays, and asks again: nothing to press once it is cleared
    const n = `${Math.floor(Number(shut.since_s))}초째 기다리고 있습니다.`;
    const again = `치우면 스스로 다시 갑니다. ${QUIT}`;
    if (shut.at) return ["팔레트 앞이 막혀 있습니다", `차가 팔레트 앞에 설 자리에 무언가 있습니다. 지도에 표시한 것을 ${again} ${n}`];
    if (shut.opened) return ["앞이 비었습니다", `길을 다시 찾고 있습니다. 찾으면 스스로 출발하니 차 앞에서 비켜 주세요. ${QUIT}`];
    if (shut.status === "approach:invalid_start") return ["차 바로 옆이 막혀 있습니다", `차가 선 자리에 무언가 너무 가까이 있습니다. ${again} ${n}`];
    if (shut.narrow) { // docs/plans/2026-12-31-narrow-aisle-approach.md
      const by = st.prepare_wait.search;
      const now = by?.long ? `다른 방법으로 더 촘촘하게 찾고 있습니다(${by.n}번째). 몇 분 걸릴 수 있습니다.`
        : by ? `다시 찾고 있습니다(${by.n}번째).` : `${shut.tries}번 찾았습니다. 잠시 뒤 다시 찾습니다.`;
      return [NARROW_NO_WAY, `${now} 찾으면 스스로 출발합니다. ${ROUND_PASSES}`];
    }
    return ["팔레트로 가는 길이 없습니다", `계속 다시 찾고 있습니다. 길에 놓인 것이 있으면 ${again} ${n}`];
  }
  if (st.prepare_wait) {
    const n = Number(st.prepare_wait.since_s);
    const by = st.prepare_wait.search;
    if (by?.narrow) return ["길을 찾고 있습니다", `${Math.floor(n)}초째입니다. 통로가 좁아 여러 번 방향을 바꾸는 길을 찾습니다(${by.n}번째). 찾으면 스스로 출발합니다. ${QUIT}`];
    return n >= SEARCH_NOT_YET_S
      ? ["아직 길을 못 찾았습니다", `${Math.floor(n)}초째 찾고 있습니다. ${QUIT} 그러면 다른 자리를 찍을 수 있습니다.`]
      : ["길을 찾고 있습니다", `${Math.floor(n)}초째입니다. 찾으면 스스로 출발합니다. ${QUIT}`];
  }
  return null;
}

// what the camera reads of the pallet while the forks go in
function insertCameraLine(st) {
  const c = st.insert_camera;
  if (!Number.isFinite(c?.tip_m) || !Number.isFinite(c?.side_m)) return "";
  const cm = Math.round(Math.abs(c.tip_m) * 100);
  const mm = Math.round(Math.abs(c.side_m) * 1000);
  return `카메라로 보니 포크 끝이 ${c.tip_m > 0 ? `팔레트 앞 ${cm} cm` : `팔레트 안 ${cm} cm`}, 팔레트는 포크 가운데에서 ${mm === 0 ? "벗어나지 않았습니다" : `${c.side_m > 0 ? "왼쪽" : "오른쪽"}으로 ${mm} mm 입니다`}${Number.isFinite(c.ends_gap_m) ? `. 이대로 끝까지 가면 포크 옆에 ${Math.round(Math.max(0, c.ends_gap_m) * 1000)} mm 남습니다` : ""}${c.steers ? ". 이 값으로 조향을 고치고 있습니다" : ""}`;
}

const DROP_WALL_M = 1.0; // farther from the map's walls something else is in the way
const BACKS_OFF = "팔레트가 가까워 먼저 조금 물러난 뒤 들어갑니다";
const PAST_UNSEEN = "플랫폼의 재지 못한 변을 넉넉히 피하는 길이 없어 잰 크기만 피해서 갑니다";
const pastUnseen = (st) => Boolean(st.b_mission_warnings?.includes("platform_unseen_side")
  || st.warnings?.some((w) => w.kind === "platform_unseen_side" && w.mission_id != null && w.mission_id === st.mission?.mission_id));
const READS_FIRST = "팔레트가 가까워 뒤로 물러나 카메라로 본 뒤 길을 다시 찾습니다";
function runningCard(st, { stopped, live, job, task, clientId }) {
  const stage = stageOf(st);
  const ask = missionActive(st) ? st.operator_request : null;
  const mid = notes(uncheckedLines(st)) + list(st, stage);
  const w = lostWait(st); // before a question: nothing takes its answer until the run goes on
  const kept = task?.refused?.step === "lease" && task.refused.why === "lease_reserved"; // for the screen that broke off
  if (w && live && (kept || job?.kind !== "resume")) {
    const { title, text, goOn } = waitView(st, { clientId });
    if (kept) return { ...STILL, title, text: "조종권이 처음 조종하던 화면에 남아 있습니다. 처음 조종하던 화면에서 누르세요. 그 화면을 쓸 수 없으면 10초쯤 뒤에 여기서 다시 누르세요.", mid, go: { label: "이어 가기", act: "resume", moves: true }, side: [], stage, stopped };
    if (!goOn) return { ...STILL, title, text: `${text.replaceAll(" · ", ". ")}.`, mid, side: [], stage, stopped }; // the other screen's to go on
    return { ...STILL, title, text: `${text.replaceAll(" · ", ". ")}.`, mid, go: { label: "이어 가기", act: "resume", moves: true }, side: [], stage, stopped };
  }
  if (ask) {
    return { ...STILL, title: ASKS[ask.kind] ?? "차를 보고 답해 주세요", text: tooLow(ask) ?? ASKS_MORE[ask.kind] ?? "차가 스스로 알 수 없어 기다리고 있습니다.", mid, go: { label: "예", act: "yes", moves: true }, side: [["no", "아니오"]], stage, stopped };
  }
  const offer = live ? dropOffer(st) : null;
  if (offer) {
    const near = Number.isFinite(offer.wall_m) && offer.wall_m < DROP_WALL_M ? `벽까지 ${Math.round(offer.wall_m * 100)} cm 라 놓을 수 없습니다.` : "그 둘레가 좁아 놓을 수 없습니다.";
    if (!offer.pose) return { ...STILL, title: "내릴 곳에 들어갈 수 없습니다", text: `${near} 가까이에는 놓을 수 있는 자리가 없습니다. 둘레에 놓인 것을 치우면 스스로 이어 갑니다. ${QUIT}`, mid, side: [], stage, stopped };
    return { ...STILL, title: "내릴 곳에 들어갈 수 없습니다", text: `${near} 지도에서 ${shift(offer.move)} 옮긴 자리는 됩니다.`, mid, go: { label: "그 자리에 놓기", act: "drop_there", moves: true }, side: [], stage, stopped };
  }
  const held = missionActive(st) && live ? standWords(st) : null;
  const again = missionActive(st) && live ? st.approach_again : null; // a narrow aisle: it goes on by itself, and may for long
  if (again && (!held || DETOUR.includes(held[0]))) {
    return { ...SELF, title: "통로가 좁아 길을 자꾸 다시 찾습니다", text: `${again.n}번째입니다. 방향을 바꿀 때마다 조금씩 어긋나서입니다. 계속 가 보지만 오래 걸리거나 닿지 못할 수 있습니다. ${ROUND_PASSES}`, mid, side: BY_ROUND, stage, stopped, running: true };
  }
  if (held) return { ...SELF, title: held[0], text: held[1], mid, side: again || held[0] === NARROW_NO_WAY ? BY_ROUND : [], stage, stopped, running: true };
  const blocked = live && looking(st) && st.c_relook.state === "observing" && st.c_relook.called ? st.c_relook : null;
  if (blocked?.shut === "way_taken") { // the look's own straight move, before or behind the truck
    const behind = blocked.shut_step_m < 0;
    return { ...SELF, title: `차 ${behind ? "뒤를" : "앞을"} 치워 주세요`, text: `팔레트를 다시 보러 ${behind ? "뒤로 물러날" : "앞으로 다가갈"} 길에 무언가 있습니다. ${Math.floor(Number(blocked.shut_s ?? 0))}초째 기다리고 있습니다. 치우고 비켜 주시면 스스로 이어 갑니다. ${QUIT}`,
      mid, side: [], stage, stopped, running: true };
  }
  if (blocked) { // docs/plans/2026-12-31-blocked-way-waits.md: the person is told, the job stays
    return { ...SELF, title: "팔레트 앞을 치워 주세요", text: `포크가 들어갈 앞에 무언가 보입니다. ${Math.floor(Number(blocked.shut_s ?? 0))}초째 기다리고 있습니다. 치우고 비켜 주시면 스스로 이어서 들어갑니다. ${QUIT}`,
      mid: `${mid}<p class="note">앞에 아무것도 없는데 계속 이러면 STOP 을 누른 뒤 [카메라 없이 가기]로 가세요.</p>`, side: [], stage, stopped, running: true };
  }
  const line = looking(st) ? relookLine(st) : stage === "in" ? insertCameraLine(st)
    : stage === "goto" && st.b_mission_warnings?.includes("b_backs_off")
      ? (st.b_mission_warnings.includes("b_reads_first") ? READS_FIRST : BACKS_OFF)
      : ["goto", "carry", "home"].includes(stage) && pastUnseen(st) ? PAST_UNSEEN : "";
  return { ...SELF, title: SAY[stage], text: !live ? "차 소식을 기다립니다." : /[가-힣]/.test(line) ? `${line.replaceAll(" · ", ", ")}.` : "", mid, side: [], stage, stopped, running: true };
}

// a press on its way to the mission: what it waits for
const LONG_MS = 40000;
const REFUSED_MS = 5000; // a start is refused now and then for a moment
const UNREGISTERED_MS = 8000; // the vehicle registers the pallet itself as soon as it has a way and stands
const WANTS = {
  registration: ["차가 팔레트 자리를 등록하지 못하고 있습니다", "갈 길은 찾았습니다. 지도에서 팔레트 자리를 조금 옮기면 다시 등록합니다."],
  stand: ["차가 선 자리를 확인하고 있습니다", "갈 길은 찾았습니다. 라이다로 차의 자리가 확인되면 스스로 이어 갑니다. 라이다를 가린 것이 있으면 치워 주세요."],
  way_in: ["팔레트 앞에 설 자리를 확인하지 못하고 있습니다", "갈 길은 찾았습니다. 지도에서 팔레트 자리를 조금 옮기면 다시 확인합니다."],
};
// the vehicle's codes stay off the card
function refusedText(why) {
  const text = rejectText(why ?? "").replace(/ \([^)]*\)$/, "");
  return /[가-힣]/.test(text) ? text.replaceAll(" · ", ". ") : "까닭은 [정비]에 적혀 있습니다";
}
function waitingCard({ st, hub, task, hasLease, clientId = null, now = null }, { stopped }) {
  const base = { ...STILL, title: "시작하고 있습니다", mid: "", side: [], stage: "ready", stopped };
  if (hub?.mode !== "operating" || !hub.child?.listening || !isOperating(st)) return { ...base, title: "운용 모드를 켜고 있습니다", text: "차는 아직 움직이지 않습니다." };
  if (!hasLease && ![null, clientId].includes(st.lease?.holder ?? null)) return { ...base, text: "다른 화면이 차를 몰고 있어 기다립니다. 그 화면에서 [처음] 으로 나가면 이어집니다." };
  if (st.standing === false) return { ...base, text: "차가 다 멈추기를 기다립니다." };
  const long = now !== null && now - task.job.at > LONG_MS;
  if (Number.isInteger(st.relocalize_generation)) return { ...base, title: "차의 자리를 찾고 있습니다", text: long ? "아직 찾지 못했습니다. 라이다가 가려지지 않았는지 보세요. 찾으면 스스로 이어 갑니다." : "차를 그대로 세워 두세요." };
  const put = misplaced(st, { camera: true, ...task.job });
  if (put && task.refused?.step === put) {
    const which = put === "place_drop" ? "내릴 곳" : "팔레트 자리";
    return { ...base, title: `차가 ${which}${put === "place_drop" ? "을" : "를"} 받지 않았습니다`, text: `${refusedText(task.refused.why)}. 지도에서 옮기면 이어서 출발합니다.`, marks: ["pallet", "drop"] };
  }
  if (put) return { ...base, text: "찍은 자리를 차에 보내고 있습니다." };
  const s = placementOf(st).check?.for_s ?? 0;
  const refused = task.refused;
  const wants = task.job.wants;
  // the camera reads a pallet on the floor alone: no waiting for it, and a person says whether it goes without
  if (task.job.camera !== false && !seen(st) && placementOf(st).pick_height?.now_m > 0) {
    return { ...base, title: "플랫폼 위의 팔레트입니다", text: "운용 모드의 카메라는 아직 바닥에 있는 팔레트만 읽습니다. 카메라 없이 전에 내려놓은 자리로 들어가거나, 팔레트를 바닥에 내려 다시 찍으세요.", side: [["blind", "카메라 없이 가기"]], marks: ["pallet", "drop"] };
  }
  if (!wants && ["confirm", "submit"].includes(refused?.step) && (long || now - refused.from > REFUSED_MS)) return { ...base, title: "차가 아직 출발하지 않았습니다", text: `${refusedText(refused.why)}. 풀리면 스스로 출발합니다. 그대로면 STOP 을 누른 뒤 [시작]을 다시 누르세요.` };
  if (wants && now - wants.at > UNREGISTERED_MS) {
    const [title, text] = WANTS[wants.what];
    return { ...base, title, text, ...(wants.what === "stand" ? {} : { marks: ["pallet", "drop"] }) };
  }
  if (s < 20 && long) return { ...base, title: "팔레트 앞으로 갈 길이 아직 없습니다", text: "차 둘레와 팔레트 앞에 놓인 것을 치우면 스스로 이어 갑니다. 지도에서 팔레트 자리를 옮겨도 됩니다.", marks: ["pallet", "drop"] };
  if (s >= SEARCH_NOT_YET_S) return { ...base, title: "아직 길을 못 찾았습니다", text: `${Math.floor(s)}초째 찾고 있습니다. 다른 자리를 찍어도 됩니다. ${QUIT}`, marks: ["pallet", "drop"] };
  return { ...base, title: "길을 찾고 있습니다", text: `${SEARCH_USUAL}.${s >= 1 ? ` ${Math.floor(s)}초째입니다.` : ""} 찾으면 스스로 출발하니 차 둘레를 비워 주세요. ${QUIT}` };
}

// choice: the places drawn to press on; with fewer than two the truck may be put anywhere by a drag. elsewhere: none of them
function choiceCard(places, elsewhere) {
  const title = "차가 있는 곳을 골라 주세요";
  const again = ["reopen", "다시 찾기"];
  if (elsewhere) return { title, text: "지도에서 차가 있는 곳을 누르고 포크 쪽으로 끌면 시작합니다.", choice: [], side: [again] };
  if (places.length > 1) return { title, text: `라이다로 본 모습이 ${places.length}곳과 비슷합니다. 지도에서 차가 있는 곳을 누르면 시작합니다.`, choice: places, side: [["elsewhere", "이 중에 없음"], again] };
  if (places.length) return { title, text: "라이다로 본 모습이 이곳과 비슷합니다. 맞으면 지도에서 그 차를 누르세요. 다른 곳이면 있는 곳을 누르고 포크 쪽으로 끄세요.", choice: places, side: [again] };
  return { title, text: "라이다로 본 모습과 맞는 곳을 찾지 못했습니다. 지도에서 차가 있는 곳을 누르고 포크 쪽으로 끌면 시작합니다.", choice: [], side: [again] };
}

function markCard({ st, marks, kinds = "", notes: told = [], task, elsewhere = false, offers = null, anew, walls = null }, { stopped, why }) {
  const base = { ...STILL, stage: null, stopped, marks: ["pallet", "drop"], side: [] };
  if (why && (STUCK[why] || why === "choose_place")) {
    if (why === "choose_place") {
      const card = choiceCard(startPlaces(st).places, elsewhere);
      if (task?.refused?.why === "start_place_not_written") card.text = `고른 자리를 차에 적지 못했습니다. 차의 저장 공간이 찼는지 보세요. ${card.text}`;
      return { ...RED, ...card, stage: null, stopped };
    }
    const [title, text, go, side = []] = why === "start_place" && st.start_walls_hidden ? WALLS_HIDDEN : STUCK[why];
    return { ...RED, title, text,  ...(go ? { go } : {}), side, stage: null, stopped };
  }
  const tags = `<ul class="jobs"><li>${marks?.pallet ? '<span class="tag p">팔레트</span>' : '<span class="tag none">팔레트 아직</span>'}${marks?.drop ? '<span class="tag d">내릴 곳</span>' : '<span class="tag none">내릴 곳 아직</span>'}${marks?.pallet ? '<button type="button" data-act="unmark">지우기</button>' : ""}</li></ul>`;
  if (!marks?.pallet) return { ...base, title: "팔레트가 있는 자리를 누르세요", text: offered(offers, marks) ? PALLET_TOO : "지도에서 포크가 들어갈 앞면을 누른 채, 포크가 들어갈 쪽으로 끕니다." };
  if (!marks.drop) return { ...base, title: "내릴 곳을 누르세요", text: offered(offers, marks) ? DROP_TOO : "팔레트를 놓을 자리를 누른 채, 차가 들어갈 쪽으로 끕니다.", mid: tags };
  const p = placementOf(st);
  const mid = tags + kinds + notes([...(walls ? [walls.text] : []), ...told, ...uncheckedLines({ imu_unqualified: st?.imu_unqualified, imu_off: st?.imu_off }), ...(isOperating(st) && why !== "place" && badNow(p) && !misplaced(st, { ...marks, camera: !p.pallet?.no_camera }) ? [badPlace(st).join(". ")] : [])]);
  // the forks may still hold something: the button says what pressing it tells the vehicle
  if (why === "forks") {
    const empty = "포크가 팔레트에서 빠져 있고 실린 것이 없으면 누르세요. 팔레트가 포크에 있으면 운전하기로 내려놓고 빠져나온 뒤에 누르세요.";
    const up = onForks(st, true);
    const [title, text] = faulted(st) ? endWords(st) : up ? ["팔레트를 들고 있을 수 있습니다", "팔레트를 옮기다가 일이 끝났습니다."] : ["포크가 비어 있나요?", "앞서 하던 일이 중간에 끝났거나 처음 켠 차입니다."];
    return { ...RED, title, text: text ? `${text} ${empty}` : empty, mid, go: FORKS, side: [], stage: null, stopped, marks: base.marks };
  }
  if (why === "place") {
    const [title, text] = badPlace(st);
    return { ...RED, title, text, mid, go: { label: "시작", act: "start", moves: true }, side: [], stage: null, stopped, marks: base.marks };
  }
  const stranded = strandedAt(st) && !anew;
  if (stopped || stranded) {
    const [title, text] = endWords(st);
    return { ...RED, title, text, mid, go: { label: stopped ? "정지 풀고 시작" : "다시 시작", act: "start", moves: true }, side: [], stage: null, stopped, marks: base.marks };
  }
  const never = String(st?.mission?.end_reason ?? "").startsWith("prepare:known:") ? notes([`${reasonText(st.mission.end_reason).text}. 그 길에 놓인 것을 치우거나 자리를 옮긴 뒤 누르세요.`]) : "";
  const no = ["confirm", "submit"].includes(task?.refused?.step) ? '<p class="note">차가 시작하지 않았습니다. 까닭은 [정비]에 적혀 있습니다.</p>' : "";
  return { ...base, title: "이대로 옮길까요?", text: "틀린 자리는 지도에서 끌어 고치세요. 끝나면 지금 자리로 돌아옵니다.", mid: no + never + mid, go: { label: "시작", act: "start", moves: true }, side: walls?.to ? [["drop_shift", "들어갈 수 있는 자리로 옮기기"]] : base.side };
}
