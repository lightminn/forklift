// Moving a pallet from the page (docs/design/2026-12-24-console-prototype): the two places marked on the map, what to ask
// for next until the hub's round runs (tools/hub_round.py), and the card for each of its states. The round's own scripts
// judge and drive; this only orders the requests. Pure module: page.js gives it every state and draws.
//
// A place is [x, y, deg]: the middle of the front face on the map, and the way the forks go in.

import { standWhy } from "./profile.js";
import { NEAR, RED, refusedWords, SELF, STILL, stopWords, waitWords } from "./words.js";

// ------------------------------------------------------------------ the marks
export const BOX = { deep: 0.295, half: 0.2275 }; // the bundled pallet, as js/goto.js PALLET
const DRAG_PX = 12; // a shorter one is a press
export const tailM = (scale) => Math.max(0.75, 48 / scale); // the arrow behind a mark, long enough for a finger
const rad = (deg) => (deg * Math.PI) / 180;
export const ahead = ([x, y, deg], d) => [x + d * Math.cos(rad(deg)), y + d * Math.sin(rad(deg))];
const deg = (dy, dx) => Math.round((Math.atan2(dy, dx) * 1800) / Math.PI) / 10;
const cm = (v) => Math.round(v * 100) / 100;

export function createMarks() {
  const m = { pallet: null, drop: null };
  let drag = null;
  return {
    get pallet() { return m.pallet; },
    get drop() { return m.drop; },
    set(what, p) { m[what] = p ? [...p] : null; },
    clear(what = null) {
      if (what !== "drop") m.pallet = null;
      m.drop = null;
      drag = null;
    },
    get need() { return m.pallet === null ? "pallet" : m.drop === null ? "drop" : null; },
    // a finger down at world (x, y); true when it holds a mark, else the map moves. only: the marks that may change
    down([x, y], { scale, truck = null, only = ["pallet", "drop"] }) {
      const near = (p, px) => Math.hypot(p[0] - x, p[1] - y) * scale < px;
      const here = [...only].reverse().filter((k) => m[k] !== null);
      const by = here.find((k) => near(ahead(m[k], -tailM(scale)), 22));
      const on = by === undefined ? here.find((k) => near(ahead(m[k], 0.1), 30)) : undefined;
      if (by !== undefined) drag = { k: by, how: "turn" };
      else if (on !== undefined) drag = { k: on, how: "move", from: [m[on][0] - x, m[on][1] - y] };
      else {
        const k = m.pallet === null ? "pallet" : m.drop === null ? "drop" : null;
        if (k === null || !only.includes(k)) return false;
        const at = truck ?? [x - 1, y]; // not dragged: straight on from where the truck stands
        m[k] = [cm(x), cm(y), deg(y - at[1], x - at[0])];
        drag = { k, how: "aim", from: [x, y], made: true };
      }
      return true;
    },
    move([x, y], scale) {
      if (!drag) return;
      const p = m[drag.k];
      if (drag.how === "move") [p[0], p[1]] = [cm(x + drag.from[0]), cm(y + drag.from[1])];
      else if (drag.how === "turn") p[2] = deg(p[1] - y, p[0] - x);
      else if (Math.hypot(x - drag.from[0], y - drag.from[1]) * scale > DRAG_PX) p[2] = deg(y - drag.from[1], x - drag.from[0]);
    },
    up() { drag = null; },
    drop_new() { // a second finger: it was the map that was meant
      if (drag?.made) m[drag.k] = null;
      drag = null;
    },
    get held() { return drag !== null; },
  };
}

// ------------------------------------------------------------------ what to ask for next
const GAP_MS = 250;
const SLOW_MS = 1500;
const CLEARS = 3;
const LONG_MS = 10000; // no word from the truck for longer: a person presses again, as js/hands.js
export const onDrive = (hub) => hub?.mode === "teleop" && hub.teleop_variant?.kind === "drive";
const flashing = (hub) => Boolean(hub?.flash?.job && !["done", "ended"].includes(hub.flash.job.stage));

export function createTask({ now }) {
  let open = false; // the screen is on
  let job = null; // {kind: "start"|"next"|"place", fields, pose, ...}: "place" tells where the truck is, and nothing drives by it
  let busy = false;
  let nextAt = 0;
  let asked = false; // the drive over the map asked for
  let again = false; // once more, though the hub names it already: its program did not come up
  let refused = null; // {step, why}
  let seenAt = null; // the last word from the truck

  function next(st, { hub, hasLease, doing }) {
    if (!open || !hub || hub.switching || flashing(hub)) return null;
    const round = hub.round;
    if (!onDrive(hub) || again && !hub.child?.listening) return hub.survey?.drive_map?.ready && !doing && !asked ? "mode" : null;
    if (!job || !hub.child?.listening || !st) return null;
    const holder = st.lease?.holder ?? null;
    const other = holder !== null && !hasLease;
    if (job.kind === "place") return other ? null : !hasLease ? "lease" : job.pose ? "place" : "release";
    if (st.mode === "STOPPED") {
      if (other) return null;
      if (!hasLease) return "lease";
      if (st.why?.clear && job.clears < CLEARS) return "clear";
      return standWhy(st, { waivable: true }) ? null : "rearm";
    }
    if (job.pose) return hasLease ? "place" : other ? null : "lease";
    if (hasLease) return "release"; // the round's scripts take it themselves
    if (job.kind === "start") return round?.can?.start ? "start" : null;
    if (round?.can?.next) return "next";
    return null;
  }
  const end = () => { job = null; };

  return {
    enter() {
      open = true;
      asked = again = false;
      refused = null;
    },
    leave() {
      open = false;
      end();
    },
    // fields: what the last request carries; pose: the truck's own place, of several it could be in
    press(kind, st, { fields = {}, pose = null } = {}) {
      job = { kind, fields, pose, gen: st?.mode === "STOPPED" ? st.control_gen : null, holder: st?.lease?.holder ?? null, own: 0, clears: 0, up: st?.mode !== "STOPPED" };
      refused = null;
      nextAt = 0;
    },
    reopen() {
      asked = false;
      again = true;
      refused = null;
    },
    halt: end,
    observe(st, hub) {
      if (!st) return;
      const silent = seenAt !== null && now() - seenAt > LONG_MS;
      seenAt = now();
      if (!job) return;
      if (silent) return end();
      if (st.mode === "STOPPED") {
        // a STOP pressed since: over a truck that was let go already, or over the one that stood at the press
        const holder = st.lease?.holder ?? null;
        const more = job.gen === null ? 0 : st.control_gen - job.gen - (job.holder !== null && holder !== job.holder ? 1 : 0);
        if (job.up || more > job.own) return end();
        if (more > 0) job.own -= more;
        [job.gen, job.holder] = [st.control_gen, holder];
        if (st.why?.clear && job.clears >= CLEARS) return end();
      } else job.up = true;
      if (job.kind === "place" && !job.pose && !busy && st.lease?.holder == null) return end();
      if (job.kind === "next" && !job.pose && job.up && !busy && st.lease?.holder == null && hub?.round && !hub.round.can?.next) end(); // it goes on by itself, or there is nothing more
    },
    step(st, view, send) {
      if (job && seenAt !== null && now() - seenAt > LONG_MS) end(); // a tick may come back before the first state
      const what = busy || now() < nextAt ? null : next(st, view);
      if (what === null) return null;
      busy = true;
      const mine = job;
      if (what === "mode") [asked, again] = [true, false];
      if (what === "clear") mine.clears += 1;
      Promise.resolve(send(what, what === "place" ? { pose: mine.pose } : mine?.fields)).then((r) => {
        const no = r?.t === "reject" || r?.ok === false;
        const why = r?.reason ?? r?.why ?? null;
        refused = no && (what === "place" || !String(why).startsWith("stale")) && why !== "switching" ? { step: what, why } : null;
        if (what === "mode" && no) asked = why === "lease_held_by_another" || why === "switching" || why === "stale_epoch" ? false : asked;
        if (!no && what === "clear") mine.own += 1;
        if (what === "place") {
          mine.pose = null;
          if (no && job === mine) end(); // the places changed meanwhile: they are asked for anew
        }
        if (what === "start" || what === "next") {
          if (job === mine) end();
        }
        nextAt = now() + (no ? SLOW_MS : what === "clear" ? 1200 : GAP_MS);
      }).finally(() => { busy = false; });
      return what;
    },
    get job() { return job; },
    get refused() { return refused; },
    get asked() { return asked; },
  };
}

// ------------------------------------------------------------------ the card
const NAME = { ready: "포크와 바퀴 확인하기", goto: "팔레트 앞으로 가기", in: "포크 넣기", lift: "팔레트 들기", carry: "내릴 곳으로 가기", down: "내려놓기", home: "처음 자리로 돌아오기" };
const SAY = { ready: "움직일 준비를 하고 있습니다", goto: "팔레트 앞으로 가고 있습니다", in: "포크를 넣고 있습니다", lift: "팔레트를 들고 있습니다", carry: "내릴 곳으로 가고 있습니다",
  down: "팔레트를 내려놓고 있습니다", home: "처음 자리로 돌아오고 있습니다" };
const ON = { ready: "이어 가면 하던 일을 마저 합니다.", goto: "이어 가면 팔레트 앞으로 갑니다.", in: "이어 가면 포크를 마저 넣습니다.", lift: "이어 가면 팔레트를 듭니다.", carry: "이어 가면 내릴 곳으로 갑니다.",
  down: "이어 가면 마저 내려놓습니다.", home: "이어 가면 처음 자리로 돌아옵니다." };
const AS_STAGE = { wheels: "ready", far: "in", near: "in", out: "down" };

// why the round ended (tools/hub_round.py CODES) -> [what happened, what to do]
const ENDED = {
  stop: ["STOP 을 눌러 멈췄습니다", ""],
  carrying: ["팔레트가 포크에 실려 있는 것 같습니다", "포크와 팔레트를 보고 누르세요."],
  forks_not_down: ["포크가 바닥까지 내려가지 않았습니다", "포크 밑에 걸린 것이 없는지 보고 누르세요."],
  drop_unreachable: ["내릴 곳에 차가 들어갈 자리가 없습니다", "지도에서 내릴 곳을 끌어 옮긴 뒤 누르세요."],
  no_path: ["갈 길을 찾지 못했습니다", "차 둘레와 가는 길에 놓인 것을 치우고 누르세요."],
  place_unknown: ["차가 지도 어디에 있는지 모릅니다", "차를 손으로 조금 옮기거나, 벽이 잘 보이게 둘레를 치우고 누르세요."],
  lease: ["다른 화면이 차를 몰고 있어 멈췄습니다", "그 화면에서 [처음] 으로 나간 뒤 누르세요."],
  pallet_unread: ["카메라로 팔레트를 찾지 못했습니다", "차 앞에 팔레트가 똑바로 보이는지 보고 누르세요."],
  no_room: ["팔레트 옆에 남은 틈이 너무 좁습니다", "차와 팔레트 둘레를 치우고 누르세요."],
  camera: ["카메라가 켜지지 않았습니다", "카메라의 USB 선을 보고 누르세요."],
  wheels_stand: ["바퀴가 돌지 않아 멈췄습니다", "바퀴에 걸린 것을 빼고 누르세요."],
  wheel_encoder: ["바퀴가 도는 것을 읽지 못해 멈췄습니다", "바퀴의 센서 선이 꽂혀 있는지 보고 누르세요."],
  fault: ["차 안의 제어 보드가 멈춤 상태입니다", "차 둘레를 보고 누르세요."],
  steering: ["뒷바퀴 방향이 맞지 않아 멈췄습니다", "뒷바퀴에 걸린 것이 없는지 보고 누르세요."],
  lift: ["포크가 뜻대로 움직이지 않았습니다", "포크에 걸린 것이 없는지 보고 누르세요."],
  console: ["차 소식이 끊겨 멈췄습니다", "연결이 돌아왔으면 누르세요."],
  ended_by_person: ["그만두었습니다", ""],
};
export const endedWords = (code) => ENDED[code] ?? ["하던 일이 멈췄습니다", "차 둘레를 보고 누르세요. 까닭은 [정비]에 적혀 있습니다."];
const WAITING = { lease: "다른 화면이 차를 몰고 있어 기다립니다. 그 화면에서 [처음] 으로 나가면 이어집니다.", place_unknown: "차가 지도 어디에 있는지 찾고 있습니다.", camera: "카메라가 켜지기를 기다립니다." };

export const steps = (list, now, done) => `<ol class="steps">${list.map((x, i) => `<li class="${i === now ? "now" : done.includes(x) || (now >= 0 && i < now) ? "done" : ""}"${i === now ? ' aria-current="step"' : ""}>${NAME[x] ?? ""}</li>`).join("")}</ol>`;
// what a step does over and over (the hub's ``doing``), and how long the step has taken: a minute of the same words reads as a hang
const DOING = { countdown: "곧 움직입니다", arm: "움직일 준비를 하고 있습니다", roll: "바퀴를 조금 굴려 보고 있습니다", plan: "갈 길을 찾고 있습니다", find_place: "차가 어디 있는지 지도에서 찾고 있습니다",
  look: "서서 팔레트를 보고 있습니다", line_up: "포크를 팔레트에 맞추고 있습니다", step_back: "다시 보려고 물러나고 있습니다", step_nearer: "다시 보려고 다가가고 있습니다", go_in: "포크를 넣고 있습니다", pull_out: "포크를 빼고 있습니다" };
export const doingWords = (r) => (DOING[r.doing] ? `${DOING[r.doing]}${r.doing === "line_up" && r.doing_n > 1 ? ` (${r.doing_n}번째)` : ""}` : null);
export const tookWords = (s) => (!(s >= 20) ? "" : `이 단계를 ${s < 60 ? "" : `${Math.floor(s / 60)}분 `}${Math.floor(s % 60)}초째 하고 있습니다.`);
// come back to later, a round the person ended starts with new places; with the pallet on the forks it is gone on with first
export const setAside = (r) => Boolean(r?.can?.next && r.why_code === "ended_by_person" && !r.carrying);
const GO = { label: "이어 가기", act: "goon", moves: true };
const FINISH = ["finish", "그만하기"];
const ANEW = ["anew", "처음부터 다시 찍기"];
export const placesOf = (st) => ((st?.goto?.localize?.candidates?.length ?? 0) > 1 ? st.goto.localize.candidates : null);

// v: {st, hub, task, marks, watched: this page saw the round run, anew: new places were asked for, clientId, hasLease, doing, mapAct}
export function moveView(v) {
  const { st, hub, task, marks } = v;
  const r = hub?.round;
  if (!r) return { ...STILL, title: "이 화면에서는 팔레트를 옮길 수 없습니다", text: "차의 콘솔이 지도와 팔레트 기능 없이 켜져 있습니다. 까닭은 [정비]에서 봅니다." };
  const going = r.state === "running" || r.state === "stopping";
  const stage = AS_STAGE[r.stage] ?? r.stage;
  const list = steps(r.stages, r.step === null ? -1 : r.step - 1, r.done);
  const load = r.carrying ? "팔레트를 들고 있습니다. " : "";
  const stopped = st?.mode === "STOPPED";
  if (!going && !hub.child?.listening && !hub.switching && hub.failed || task.refused?.step === "mode" && task.refused.why !== "lease_held_by_another") {
    return { ...RED, title: "지도를 열지 못했습니다", text: "차의 전원과 보드의 USB 선을 보고 누르세요. 까닭은 [정비]에 적혀 있습니다.", go: { label: "다시 열기", act: "reopen" } };
  }
  if (!going && !onDrive(hub)) {
    if (!hub.survey?.drive_map?.ready) return { ...STILL, title: "지도가 먼저 있어야 합니다", text: "지도를 한 번 만들어 두면 그 위에서 팔레트와 내릴 곳을 찍을 수 있습니다.", go: { label: "지도 만들기", act: v.mapAct ?? "map" } };
    if (v.doing) return { ...SELF, title: `지금 ${v.doing}`, text: "그 일이 끝나거나 STOP 으로 멈추면 팔레트를 옮길 수 있습니다." };
    if (task.refused?.step === "mode" && task.refused.why === "lease_held_by_another") return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "다른 화면에서 차를 몰고 있습니다", text: NEAR };
  }
  if (!going && (!onDrive(hub) || hub.switching || !hub.child?.listening || !st)) return { ...STILL, title: "지도를 여는 중입니다", text: "10초쯤 걸립니다.", far: "지금은 차에 닿지 않습니다" };
  const where = placesOf(st);
  const job = task.job;
  const held = job && stopped && task.refused && !refusedWords(task.refused.why) ? stopWords(st.why) : null; // what keeps it: gone, it goes on by itself
  const waits = held ? { ...RED, title: held.title, text: held.text }
    : job ? { ...STILL, title: { start: "시작하고 있습니다", place: "알려준 자리에서 맞춰 보고 있습니다", next: "이어 가고 있습니다" }[job.kind], text: st.lease?.holder && !v.hasLease ? WAITING.lease : stopped && standWhy(st, { waivable: true }) ? "차가 다 멈추기를 기다립니다." : refusedWords(task.refused?.why) || (job.kind === "place" ? "차는 움직이지 않습니다." : "곧 움직입니다. 차 둘레를 비워 주세요."), mid: going || job.kind === "next" ? list : "" } : null;
  const notTaken = task.refused?.step === "next" ? '<p class="note">차가 이어 가지 않았습니다. 까닭은 [정비]에 적혀 있습니다.</p>' : "";
  if (stopped && !waits && (r.state === "running" || r.can?.next && !v.anew)) {
    const mine = !going && r.why_code === "ended_by_person"; // [그만하기]: its script stops the truck itself
    const w = mine ? { title: ENDED.ended_by_person[0], text: "" } : stopWords(st.why);
    return { ...RED, title: w.title, text: `${w.text ? `${w.text} ` : ""}${load}${ON[stage] ?? ON.ready}`, mid: notTaken + list, go: GO, side: [going ? FINISH : ANEW] };
  }
  if (waits && !going) return waits;
  const ask = { ...STILL, title: "차가 어디에 있나요?", pick: "next", mid: task.refused?.step === "place" ? '<p class="note">맞는 자리가 그새 바뀌었습니다. 다시 누르세요.</p>' : "" };
  if (going) {
    if (waits && stopped) return waits;
    if (r.state === "stopping") return { ...STILL, title: "그만두고 있습니다", text: "차를 세우고 조종권을 돌려놓는 중입니다.", mid: list };
    if (where && r.wait_code === "place_unknown") return { ...ask, text: `지도에 맞는 자리가 ${where.length}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요. 누르면 하던 일을 이어 갑니다.`, side: [FINISH] };
    const wait = r.wait ? WAITING[r.wait_code] ?? "" : "";
    const stands = r.wait_code === "lease" || r.wait_code === "place_unknown";
    return { ...(stands ? STILL : SELF), title: doingWords(r) ?? SAY[stage] ?? SAY.ready, text: wait || waitWords(st?.why)?.text || (stage === "ready" ? "포크를 바닥까지 내리고 앞뒤로 조금 움직입니다." : ""), mid: `${r.begun_again > 0 ? `<p class="note">끝까지 되지 않아 이 단계를 다시 하고 있습니다 (${r.begun_again + 1}번째). 오래 이어지면 [그만하기]를 누르고 [정비]를 보세요.</p>` : ""}<p class="note" data-live="took"></p>${list}`, side: [FINISH], running: true };
  }
  if (r.state === "stopped" && r.can?.next && !v.anew) {
    const [title, text] = endedWords(r.why_code);
    if (!r.home && r.stages.find((x) => !r.done.includes(x)) === "home") return { ...STILL, title: "돌아갈 자리를 모릅니다", text: "팔레트는 내려놓았습니다. 차는 [처음]의 운전하기로 옮기면 됩니다.", go: { label: "더 옮기기", act: "anew" }, side: [["home", "처음으로"]] };
    if (where) return { ...ask, text: `지도에 맞는 자리가 ${where.length}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요. 누르면 하던 일을 이어 갑니다.`, side: [ANEW] };
    return { ...(r.why_code === "ended_by_person" ? STILL : RED), title, text: `${text ? `${text} ` : ""}${load}${ON[stage] ?? ON.ready}`, mid: notTaken + list, go: GO, side: [ANEW], marks: r.why_code === "drop_unreachable" ? ["drop"] : null };
  }
  if (r.state === "done" && v.watched && !v.anew) return { ...STILL, title: "다 옮겼습니다", text: "차가 처음 자리로 돌아왔습니다.", go: { label: "더 옮기기", act: "anew" }, side: [["home", "처음으로"]] };
  // --- marking
  if (where) return { ...ask, pick: "place", text: `지도에 맞는 자리가 ${where.length}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요.` };
  const jobs = `<ul class="jobs"><li>${marks.pallet ? '<span class="tag p">팔레트</span>' : '<span class="tag none">팔레트 아직</span>'}${marks.drop ? '<span class="tag d">내릴 곳</span>' : '<span class="tag none">내릴 곳 아직</span>'}${marks.pallet ? '<button type="button" data-act="unmark">지우기</button>' : ""}</li></ul>`;
  const both = ["pallet", "drop"];
  const old = r.can?.next ? [["oldround", "하던 작업 보기"]] : null; // set aside: still there to go on with
  const onForks = !r.can?.next && r.carrying ? '<p class="note">포크에 팔레트가 실려 있으면 [처음]의 운전하기로 먼저 내려놓으세요.</p>' : ""; // a round of another map
  if (marks.need === "pallet") return { ...STILL, title: "팔레트가 있는 자리를 누르세요", text: "지도에서 포크가 들어갈 앞면을 누른 채, 포크가 들어갈 쪽으로 끕니다.", mid: onForks, side: old, marks: both };
  if (marks.need === "drop") return { ...STILL, title: "내릴 곳을 누르세요", text: "팔레트를 놓을 자리를 누른 채, 차가 들어갈 쪽으로 끕니다.", mid: jobs, marks: both };
  const no = task.refused && task.refused.step === "start" ? '<p class="note">차가 시작하지 않았습니다. 까닭은 [정비]에 적혀 있습니다.</p>' : "";
  return { ...(stopped ? RED : STILL), title: "이대로 옮길까요?", text: "틀린 자리는 지도에서 끌어 고치세요. 끝나면 지금 자리로 돌아옵니다.", mid: no + jobs + (v.placed ? "" : '<p class="note">차가 지도 어디에 있는지는 출발할 때 앞뒤로 조금 움직여 찾습니다.</p>'), go: { label: "시작", act: "start", moves: true }, marks: both };
}
