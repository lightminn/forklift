// Sending the truck to a place pressed on the map ([한 곳으로 보내기]): the place, what to ask for next until the truck has it,
// and the card. The bridge's goto session (src/forklift_core/live/goto_session.py) and its client judge, plan and drive; this
// only orders the requests: goto_set, a second press when the free spot lies farther off, the control handed over. Pure
// module: page.js gives it every state and draws.
//
// A place is {at: [x, y], yaw}: where the middle of the truck is to stand on the map, and the way it is to look (rad; null: any).

import { MIDDLE_M } from "./goto.js";
import { onDrive, placesOf, reckonsNoMore, startsIn, unplaced, unplacedCard, WAITING, wordOut } from "./moves.js";
import { createTask, liftStop } from "./task.js";
import { NEAR, RED, refusedWords, SELF, STILL, stopWords, waitWords } from "./words.js";

// ------------------------------------------------------------------ the place under the finger
const DRAG_PX = 12; // a shorter one is a press
const NEAR_PX = 30; // on the place already there: a drag turns it; elsewhere a drag moves the map

export function createSpot() {
  let p = null;
  let press = null; // {px: where the finger went down on the screen, to: the place it began on, aims: a drag turns it, was: the place before}
  return {
    get place() { return p; },
    clear() { p = press = null; },
    // a finger down at world (x, y): true when a drag from here gives the way to look, else the map moves under it
    down([x, y], scale, px) {
      const on = p && Math.hypot(p.at[0] - x, p.at[1] - y) * scale < NEAR_PX;
      press = { px, to: on ? p.at : [x, y], aims: on || p === null, was: p };
      if (press.aims) p = { at: press.to, yaw: null };
      return press.aims;
    },
    move([x, y], px) { // told on the screen: a map that moves under the finger keeps the same world point there
      if (!press || Math.hypot(px[0] - press.px[0], px[1] - press.px[1]) <= DRAG_PX) return;
      if (press.aims) p = { at: press.to, yaw: Math.atan2(y - press.to[1], x - press.to[0]) };
      else press = null; // the map is moved
    },
    up() {
      if (press && !press.aims) p = { at: press.to, yaw: null }; // a mere press elsewhere: there instead
      press = null;
    },
    letgo() { // a second finger, a cancelled press: it was the map that was meant
      if (press) p = press.was;
      press = null;
    },
    get held() { return press !== null; },
    get aims() { return Boolean(press?.aims); },
  };
}

// what goto_set carries: the rear axle's place
export const goalOf = ({ at: [x, y], yaw }) => ({ goal: yaw === null ? [x, y] : [x - MIDDLE_M * Math.cos(yaw), y - MIDDLE_M * Math.sin(yaw)], yaw });

// ------------------------------------------------------------------ what to ask for next
const mine = (g, job) => (g?.goal && job?.goalId && g.goal.goal_id === job.goalId ? g.goal : null);
const snapOf = (g) => (g?.goal && g.snap?.goal_id === g.goal.goal_id ? g.snap : null);
const asksAgain = (g) => Boolean(g?.goal && !g.goal.handed && !g.goal.confirmed && snapOf(g)?.pose && snapOf(g).confirm);
// the free spot this page showed at the second press, and no other: job.there
const agreed = (g, job) => Boolean(job.there) && String(job.there) === String(snapOf(g)?.pose);
const outside = (g) => g.localize?.status === "accepted" && g.localize.in_zone !== true;
const GIVEN_MS = 8000; // the control given to the drive client and not taken: asked for anew

function nextOfSpot({ job, st, hub, hasLease, doing, now }) {
  if (!job || !onDrive(hub) || !hub.child?.listening || !st?.goto || doing) return null;
  if (job.givenAt && now - job.givenAt < GIVEN_MS) return null; // the drive client takes it now: this page must not
  if (st.mode === "STOPPED") return liftStop(job, st, hasLease);
  if (!hasLease) return (st.lease?.holder ?? null) === null ? "lease" : null;
  const g = st.goto;
  if (!mine(g, job)) return g.ready ? "set" : null;
  if (asksAgain(g)) return agreed(g, job) ? "confirm" : null;
  return g.handoff_ok ? "handoff" : null;
}
// handed over, ended, or no way there: nothing more to ask for
function spotGoesOn(job, st) {
  const g = st.goto;
  if (g?.ended && job.goalId && g.ended.goal_id === job.goalId) return true;
  const goal = mine(g, job);
  if (goal?.handed || goal && snapOf(g) && !snapOf(g).pose) return true;
  return Boolean(g && !job.given && (placesOf(st) || unplaced(st) || g.wheels_ok === false || outside(g))); // first a person's part: its card
}
export const createSpotTask = ({ now }) => createTask({ now, next: nextOfSpot, done: spotGoesOn, last: [] });

// the goal this page keeps watching: the truck stands within a second of its silence
export const watched = (st, clientId) => {
  const goal = st?.goto?.goal;
  return goal && (goal.watcher ?? goal.setter) === clientId ? goal : null;
};

// ------------------------------------------------------------------ the card
const OPENS_MS = 20000; // a truck that names no map for longer has none to drive on
const GO_ON = "차 둘레를 보고 누르세요.";
const NO_WAY = { no_spot: "그 둘레에는 차가 설 자리가 없습니다.", no_path: "그곳까지 갈 길이 없습니다.", timeout: "길을 찾는 데 너무 오래 걸렸습니다.", plan_timeout: "길을 찾는 데 너무 오래 걸렸습니다." };
const ENDED = {
  lost: ["가는 중에 차 위치를 놓쳤습니다", "차를 세워 두면 다시 찾습니다."],
  no_belief: ["가는 중에 차 위치를 놓쳤습니다", "차를 세워 두면 다시 찾습니다."],
  encoders_restarted: ["바퀴를 세는 값이 다시 시작됐습니다", "차를 세워 두면 자리를 다시 찾습니다."],
  way_blocked: ["길이 막혀 멈췄습니다", "막은 것을 치우거나 다른 곳을 찍으세요."],
  no_path: ["갈 길을 찾지 못했습니다", "막은 것을 치우거나 다른 곳을 찍으세요."],
  stalled: ["더 나아가지 못해 멈췄습니다", "차 앞뒤를 막은 것이 있으면 치우세요."],
  steer_timeout: ["뒷바퀴가 다 돌지 않아 멈췄습니다", "바퀴에 걸린 것이 없는지 보세요."],
  goal_missed: ["찍은 자리에 맞춰 서지 못했습니다", "지도에서 남은 거리를 보세요."],
  place_ambiguous: ["지도에 맞는 자리가 둘 이상이라 멈췄습니다", "차가 실제로 있는 쪽을 고르면 다시 보낼 수 있습니다."],
  goto_client_gone: ["길을 찾는 프로그램이 꺼져 멈췄습니다", "되풀이되면 차의 전원을 껐다 켜세요."],
  goto_time_over: ["오래 기다려도 지켜보는 화면이 없어 끝냈습니다", ""],
  state_stale: ["차 소식이 끊겨 멈췄습니다", "연결이 돌아왔으면 누르세요."],
  feedback_missing: ["바퀴나 방향을 읽지 못해 멈췄습니다", "까닭은 [정비]에 적혀 있습니다."],
};
export const endedAt = (e) => ENDED[e?.reason] ?? ["가던 길에서 멈췄습니다", "차 둘레를 보고 누르세요. 까닭은 [정비]에 적혀 있습니다."];
const PHASE = { planning: "갈 길을 찾고 있습니다", looking: "서서 자리를 맞추고 있습니다" };
const metres = (m) => (m >= 1 ? `${m.toFixed(1)} m` : `${Math.round(m * 100)} cm`);
export const leftWords = (st) => {
  const { goal, status } = st?.goto ?? {};
  return goal?.handed && status?.goal_id === goal.goal_id && Number.isFinite(status.remaining_m) ? `${metres(status.remaining_m)} 남았습니다.` : "";
};
const SEND = { label: "출발", act: "send", moves: true };
const AGAIN = { label: "다시 보내기", act: "send", moves: true };
const OTHER = ["respot", "다른 곳 찍기"];
const HOW = "지도에서 차가 설 자리를 누르세요. 바라볼 쪽도 정하려면 누른 채 그쪽으로 끕니다.";

// v: {st, hub, task, tells: the round's task (it opens the map and tells the truck's place), place, sent: the goal this page
// sent last, nudging, hand(): the driving card, relives, doing, unfinished, hasLease, clientId, starting, lacks: how long the truck has named no map (ms)}
export function spotView(v) {
  const { st, hub, task, tells, place } = v;
  const job = task.job;
  if (hub && !hub.child?.listening && !hub.switching && hub.failed || ["mode", "use"].includes(tells.refused?.step) && tells.refused.why !== "lease_held_by_another") {
    return { ...RED, title: "지도를 열지 못했습니다", text: "차의 전원과 보드의 USB 선을 보고 누르세요. 까닭은 [정비]에 적혀 있습니다.", go: { label: "다시 열기", act: "reopen" } };
  }
  if (!onDrive(hub)) {
    if (!hub?.survey?.drive_map?.ready) return { ...STILL, title: "지도가 먼저 있어야 합니다", text: "지도를 한 번 만들어 두면 그 위에서 보낼 곳을 찍을 수 있습니다.", go: { label: "지도 만들기", act: "map" } };
    if (v.unfinished) return { ...STILL, title: "만들던 지도가 남아 있습니다", text: "차를 보내려면 지금 지도를 마저 만들거나 그만두어야 합니다.", go: { label: "지도 마저 만들기", act: "map" }, side: [["letmap", "만들던 지도 그만두기"]] };
    if (v.doing) return { ...SELF, title: `지금 ${v.doing}`, text: "그 일이 끝나거나 STOP 으로 멈추면 차를 보낼 수 있습니다." };
    if (tells.refused?.why === "lease_held_by_another") return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "다른 화면에서 차를 몰고 있습니다", text: NEAR };
  }
  if (!onDrive(hub) || hub.switching || !hub.child?.listening || !st) return { ...STILL, title: "지도를 여는 중입니다", text: startsIn(v.starting), far: "지금은 차에 닿지 않습니다" };
  if (v.relives) return { ...STILL, title: "차의 프로그램을 다시 켜고 있습니다", text: st.lease?.holder ? WAITING.lease : "10초쯤 걸립니다." };
  if (v.doing) return { ...SELF, title: `지금 ${v.doing}`, text: "그 일이 끝나거나 STOP 으로 멈추면 차를 보낼 수 있습니다." };
  const g = st.goto;
  if (g?.child_gone) return { ...STILL, title: "차 자리를 찾는 프로그램을 다시 켜고 있습니다", text: `꺼진 까닭: ${g.child_gone.why} (${g.child_gone.times}번째). 차는 서서 기다립니다. 되풀이되면 차의 전원을 껐다 켜세요.` };
  if (!g && !(v.lacks > OPENS_MS)) return { ...STILL, title: "지도를 여는 중입니다", text: startsIn(v.lacks) }; // the program before is still the one heard
  if (!g) return { ...STILL, title: "이 지도로는 차를 보낼 수 없습니다", text: "까닭은 [정비]에 적혀 있습니다." };
  const goal = g.goal;
  if (goal?.handed) {
    if (reckonsNoMore(g)) return { ...STILL, title: "장애물 계산이 멈춰 서 있습니다", text: "차의 프로그램을 다시 켜야 갈 수 있습니다.", go: { label: "다시 켜기", act: "relive" } };
    if (goal.waiting?.press) return { ...STILL, title: "지켜보는 화면이 없어 서 있습니다", text: GO_ON, go: { label: "이어 가기", act: "spoton", moves: true } };
    if (goal.waiting) return { ...STILL, title: "화면의 신호가 끊겨 서 있습니다", text: "신호가 돌아오면 스스로 이어 갑니다." };
    const w = waitWords(st.why)?.text;
    return { ...SELF, title: PHASE[g.status?.phase] ?? "찍은 곳으로 가고 있습니다", text: `<span data-live="left"></span> <span data-live="way"></span>${w ? ` ${w}` : ""}`, running: true, mid: `<p class="note">세우려면 STOP 을 누르세요.${watched(st, v.clientId) ? " 이 화면을 닫으면 차가 섭니다." : ""}</p>` };
  }
  if (v.nudging) {
    const card = v.hand();
    return card.driving ? { ...card, title: "차를 앞뒤로 조금 움직이세요", text: '바퀴가 도는 것이 보이고 손을 떼면 다음으로 넘어갑니다. <span data-live="speed"></span>' } : card;
  }
  const again = asksAgain(g) && job && mine(g, job);
  if (again && !agreed(g, job)) {
    return { ...STILL, title: `찍은 곳에서 ${metres(snapOf(g).moved_m ?? 0)} 옮긴 자리입니다`, text: "찍은 곳에는 차가 설 수 없어 가장 가까운 자리를 골랐습니다.", go: { label: "이 자리로 보내기", act: "sendthere", moves: true }, side: [OTHER] };
  }
  const stopped = st.mode === "STOPPED";
  if (job) {
    const held = stopped && task.refused && !refusedWords(task.refused.why) ? stopWords(st.why) : null;
    if (held) return { ...RED, title: held.title, text: held.text };
    const text = (st.lease?.holder ?? null) !== null && !v.hasLease && !job.givenAt ? WAITING.lease : stopped ? "차가 다 멈추기를 기다립니다."
      : !mine(g, job) && !g.ready ? "차가 지도 어디에 있는지 찾고 있습니다. 차를 그대로 세워 두세요." : refusedWords(task.refused?.why) || "곧 움직입니다. 차 둘레를 비워 주세요.";
    if (job.given) return { ...STILL, title: "곧 움직입니다", text: "차 둘레를 비워 주세요. 세우려면 STOP 을 누르세요." }; // the drive client's already: only a STOP takes it back
    return { ...STILL, title: mine(g, job) && !snapOf(g) ? "갈 자리를 찾고 있습니다" : "보낼 준비를 하고 있습니다", text, side: [["unpress", "그만두기"]] };
  }
  if ((st.lease?.holder ?? null) !== null && !v.hasLease && st.armed) return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "다른 화면에서 차를 몰고 있습니다", text: NEAR };
  const where = placesOf(st);
  if (where) return { ...STILL, title: "차가 어디에 있나요?", pick: "place", text: `지도에 맞는 자리가 ${where.length}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요.${tells.refused?.step === "place" ? " 맞는 자리가 그새 바뀌었으니 다시 누르세요." : ""}` };
  const lost = unplaced(st);
  if (lost) return unplacedCard(lost, v.byHand);
  if (wordOut(st) || tells.job?.kind === "place") return { ...STILL, title: "알려준 자리에서 맞춰 보고 있습니다", text: "차는 움직이지 않습니다." };
  if (g.wheels_ok === false) return { ...STILL, title: "먼저 차를 조금 움직여야 합니다", text: "차를 켠 뒤 바퀴가 아직 돌지 않았습니다. 앞뒤로 조금 몰면 보낼 수 있습니다.", go: { label: "조금 움직이기", act: "nudge", moves: true }, spot: true };
  if (outside(g)) return { ...STILL, title: "차가 다닐 수 있는 구역 밖에 있습니다", text: "[처음]의 운전하기로 지도 안쪽에 옮긴 뒤 보내세요.", spot: true };
  const none = !v.moved && goal && goal.goal_id === v.sent && snapOf(g) && !snapOf(g).pose ? NO_WAY[snapOf(g).reason] ?? "그곳으로 가는 길을 찾지 못했습니다." : null;
  const ended = !goal && g.ended?.goal_id === v.sent && v.sent ? g.ended : null;
  const finding = g.localize?.status === "accepted" ? "" : '<p class="note">차가 지도 어디에 있는지 아직 찾고 있습니다. 갈 곳은 먼저 찍어도 됩니다.</p>';
  if (ended?.end === "arrived" && !place) {
    return { ...STILL, title: "도착했습니다", text: `${ended.error_m > 0.03 ? `서기로 한 자리에서 ${metres(ended.error_m)} 떨어져 섰습니다. ` : ""}${ended.warning === "short" ? "더 다가갈 수 없어 거기서 마쳤습니다. " : ""}더 보내려면 지도에서 다음 자리를 누르세요.`, side: [["home", "처음으로"]], spot: true };
  }
  if (none) return { ...STILL, title: "그곳으로는 갈 수 없습니다", text: `${none} 지도에서 다른 곳을 누르세요.`, mid: finding, spot: true };
  if (stopped) {
    const w = stopWords(st.why);
    return { ...RED, title: w.title, text: `${w.text ? `${w.text} ` : ""}${place ? (v.sent ? "찍어 둔 곳으로 다시 보낼 수 있습니다." : "누르면 멈춤이 풀리고 찍은 곳으로 갑니다.") : HOW}`, mid: finding, go: place ? (v.sent ? AGAIN : SEND) : undefined, side: place ? [OTHER] : undefined, spot: true };
  }
  if (ended && place && !v.moved) {
    const [title, text] = endedAt(ended);
    return { ...STILL, title, text, mid: finding, go: AGAIN, side: [OTHER], spot: true };
  }
  if (!place) return { ...STILL, title: "어디로 보낼까요?", text: HOW, mid: finding, spot: true };
  return { ...STILL, title: "여기로 보낼까요?", text: "바라볼 쪽을 바꾸려면 찍은 자리에서 그쪽으로 끕니다. 다른 곳을 누르면 그리로 옮깁니다.", mid: finding, go: SEND, side: [["respot", "지우기"]], spot: true };
}
