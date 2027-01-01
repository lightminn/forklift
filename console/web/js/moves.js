// Moving a pallet from the page (docs/design/2026-12-24-console-prototype): the two places marked on the map, what to ask
// for next until the hub's round runs (tools/hub_round.py), and the card for each of its states. The round's own scripts
// judge and drive; this only orders the requests. Pure module: page.js gives it every state and draws.
//
// A place is [x, y, deg]: the middle of the front face on the map, and the way the forks go in.

import { under as onPlatform } from "./platforms.js";
import { standWhy } from "./profile.js";
import { createTask, liftStop } from "./task.js";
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
    // a finger down at world (x, y); true when it holds a mark, else the map moves. only: the marks that may change; offers:
    // offered()'s, a press on one takes it as it is
    down([x, y], { scale, truck = null, only = ["pallet", "drop"], offers = null }) {
      const near = (p, px) => Math.hypot(p[0] - x, p[1] - y) * scale < px;
      const here = [...only].reverse().filter((k) => m[k] !== null);
      const by = here.find((k) => near(ahead(m[k], -tailM(scale)), 22));
      const on = by === undefined ? here.find((k) => near(ahead(m[k], 0.1), 30)) : undefined;
      const there = only.includes(offers?.what) && m[offers.what] === null ? offerAt(offers.places, [x, y], scale) : undefined;
      const over = there && { k: offers.what, there, from: [x, y] }; // under a mark's handle: a press that stays takes it, a drag is the handle's
      if (by !== undefined) drag = { k: by, how: "turn", over };
      else if (on !== undefined) drag = { k: on, how: "move", from: [m[on][0] - x, m[on][1] - y], over };
      else {
        const k = m.pallet === null ? "pallet" : m.drop === null ? "drop" : null;
        if (k === null || !only.includes(k)) return false;
        const at = truck ?? [x - 1, y]; // not dragged: straight on from where the truck stands
        m[k] = there ? [...there] : [cm(x), cm(y), deg(y - at[1], x - at[0])];
        drag = { k, how: "aim", from: [x, y], made: true };
      }
      return true;
    },
    move([x, y], scale) {
      if (!drag) return;
      if (drag.over) {
        if (Math.hypot(x - drag.over.from[0], y - drag.over.from[1]) * scale <= DRAG_PX) return;
        drag.over = undefined;
      }
      const p = m[drag.k];
      if (drag.how === "move") [p[0], p[1]] = [cm(x + drag.from[0]), cm(y + drag.from[1])];
      else if (drag.how === "turn") p[2] = deg(p[1] - y, p[0] - x);
      else if (Math.hypot(x - drag.from[0], y - drag.from[1]) * scale > DRAG_PX) m[drag.k] = [cm(drag.from[0]), cm(drag.from[1]), deg(y - drag.from[1], x - drag.from[0])]; // a person's own, over an offered one too
    },
    up() {
      if (drag?.over) m[drag.over.k] = [...drag.over.there];
      drag = null;
    },
    drop_new() { // a second finger: it was the map that was meant
      if (drag?.made) m[drag.k] = null;
      drag = null;
    },
    get held() { return drag !== null; },
  };
}

// ------------------------------------------------------------------ places taken with one press
// What the last job left: {pallet: where pallets were put down, drop: where the last one was picked up}. A pallet is taken
// up again from the side the forks came out of, so the place of a drop is a pallet's as it is, and the other way round.
// placed: where it came to stand; not known after the hub was started again: the drop as marked, the camera finds the rest
export function roundOffers(r) {
  const down = r && !["running", "stopping"].includes(r.state) && r.done?.includes("down");
  return { pallet: down && (r.placed ?? r.drop) ? [r.placed ?? r.drop] : [], drop: down && r.pallet ? [r.pallet] : [] };
}
export const nameUp = (s) => 34 + 0.24 * s; // px a place's name stands over it
// the offered place a press at world (x, y) is on: its box with a finger's room, or its name; the nearest of several
export function offerAt(places, [x, y], scale) {
  const off = (p) => {
    const [dx, dy, a] = [x - p[0], y - p[1], p[2] * Math.PI / 180];
    const [f, l] = [dx * Math.cos(a) + dy * Math.sin(a), dy * Math.cos(a) - dx * Math.sin(a)];
    const box = Math.max(Math.abs(f - BOX.deep / 2) - BOX.deep / 2, Math.abs(l) - BOX.half) * scale;
    const [nx, ny] = ahead(p, 0.15);
    const name = Math.max(Math.abs(x - nx) * scale - 50, Math.abs((y - ny) * scale - nameUp(scale)) - 13);
    return Math.min(box - 14, name);
  };
  return places.map((p) => [off(p), p]).filter(([d]) => d <= 0).sort((a, b) => a[0] - b[0])[0]?.[1];
}
// of those, the ones for the mark that is due now; null: none
export function offered(offers, marks) {
  const what = !marks?.pallet ? "pallet" : !marks.drop ? "drop" : null;
  const places = (what && offers?.[what] || []).filter((p) => what === "pallet" || Math.hypot(p[0] - marks.pallet[0], p[1] - marks.pallet[1]) > BOX.half * 2);
  return places.length ? { what, places } : null;
}
export const PALLET_TOO = "지도의 [옮긴 팔레트]를 누르면 그 자리로 고릅니다. 다른 팔레트는 포크가 들어갈 앞면을 누른 채, 들어갈 쪽으로 끕니다.";
export const DROP_TOO = "[지난번 자리]를 누르면 집었던 곳에 다시 놓습니다. 다른 곳은 놓을 자리를 누른 채, 차가 들어갈 쪽으로 끕니다.";

// ------------------------------------------------------------------ what to ask for next
export const onDrive = (hub) => hub?.mode === "teleop" && hub.teleop_variant?.kind === "drive";

// job.kind: "start" | "next" | "scan" | "place"; "scan" goes round a platform (platforms.js); "place" tells where the truck is, and nothing drives by it
function nextOfRound({ job, st, hub, hasLease, doing, asked, again, use }) {
  const round = hub.round;
  if (use) return doing || asked ? null : "use"; // another map to drive on
  if (!onDrive(hub) || again && !hub.child?.listening) return hub.survey?.drive_map?.ready && !doing && !asked ? "mode" : null;
  if (!job || !hub.child?.listening || !st) return null;
  const other = (st.lease?.holder ?? null) !== null && !hasLease;
  if (job.kind === "place") return other ? null : !hasLease ? "lease" : job.pose ? "place" : "release";
  if (st.mode === "STOPPED") return liftStop(job, st, hasLease);
  if (job.pose) return hasLease ? "place" : other ? null : "lease";
  if (hasLease) return "release"; // the round's scripts take it themselves
  if (job.kind === "start" || job.kind === "scan") return round?.can?.start ? job.kind : null;
  if (round?.can?.next) return "next";
  return null;
}
function roundGoesOn(job, st, hub) { // there is nothing more to ask for
  if (job.pose || st.lease?.holder != null) return false;
  return job.kind === "place" || job.kind === "next" && job.up && hub?.round && !hub.round.can?.next;
}
export const createRoundTask = ({ now }) => createTask({ now, next: nextOfRound, done: roundGoesOn, last: ["start", "next", "scan"] });

// ------------------------------------------------------------------ the card
const NAME = { ready: "포크와 바퀴 확인하기", goto: "팔레트 앞으로 가기", raise: "포크 올리기", in: "포크 넣기", lift: "팔레트 들기", clear: "플랫폼에서 물러나기", carry: "내릴 곳으로 가기", down: "내려놓기", home: "처음 자리로 돌아오기" };
const SAY = { ready: "움직일 준비를 하고 있습니다", goto: "팔레트 앞으로 가고 있습니다", raise: "포크를 플랫폼 높이로 올리고 있습니다", in: "포크를 넣고 있습니다", lift: "팔레트를 들고 있습니다",
  clear: "플랫폼에서 물러나고 있습니다", carry: "내릴 곳으로 가고 있습니다", down: "팔레트를 내려놓고 있습니다", home: "처음 자리로 돌아오고 있습니다" };
const ON = { ready: "이어 가면 하던 일을 마저 합니다.", goto: "이어 가면 팔레트 앞으로 갑니다.", raise: "이어 가면 포크를 플랫폼 높이로 올립니다.", in: "이어 가면 포크를 마저 넣습니다.", lift: "이어 가면 팔레트를 듭니다.",
  clear: "이어 가면 플랫폼에서 물러납니다.", carry: "이어 가면 내릴 곳으로 갑니다.", down: "이어 가면 마저 내려놓습니다.", home: "이어 가면 처음 자리로 돌아옵니다." };
const AS_STAGE = { wheels: "ready", far: "in", near: "in", out: "down" };

// why the round ended (tools/hub_round.py CODES) -> [what happened, what to do]
const ENDED = {
  stop: ["STOP 을 눌러 멈췄습니다", ""],
  carrying: ["팔레트가 포크에 실려 있는 것 같습니다", "포크와 팔레트를 보고 누르세요."],
  forks_not_down: ["포크가 바닥까지 내려가지 않았습니다", "포크 밑에 걸린 것이 없는지 보고 누르세요."],
  drop_unreachable: ["내릴 곳에 차가 들어갈 자리가 없습니다", "지도에서 내릴 곳을 끌어 옮긴 뒤 누르세요."],
  front_taken: ["팔레트 앞에 차가 설 자리가 없습니다", "팔레트 앞 2 m 안에 놓인 것이나 그려 둔 플랫폼이 없는지 보고 누르세요."],
  platform: ["그려 둔 플랫폼에 막혀 갈 길이 없습니다", "지도의 플랫폼이 실제 자리와 크기에 맞는지 보고 누르세요."],
  too_high: ["플랫폼이 높아 팔레트를 집지 못합니다", "지도에 적은 플랫폼 높이가 맞는지 보고 누르세요."],
  put_outside: ["팔레트가 플랫폼 밖으로 나갑니다", "그대로 내리려면 누르세요. 다른 곳에 놓으려면 [처음]의 운전하기로 옮겨 내려놓으세요."],
  platform_unsure: ["플랫폼이 지도에 그린 자리에서 안 보입니다", "그린 자리에 내리면 팔레트가 떨어질 수 있습니다. 플랫폼이 지도와 맞는지 보고 고르세요."],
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
// by_hand: a step was cut and nothing tells how far it got; what the person does first is told by the script's own sentence
const DRIVE_FIRST = "[처음]의 운전하기에서";
const BY_HAND = [
  [/올라갔는지/, ["포크가 얼마나 올라갔는지 모릅니다", `${DRIVE_FIRST} 팔레트가 다시 놓일 때까지 포크를 내린 뒤, 여기로 돌아와 누르세요.`]],
  [/내려왔는지/, ["포크가 얼마나 내려왔는지 모릅니다", `${DRIVE_FIRST} 팔레트가 바닥에서 10 cm 쯤 뜨게 포크를 맞춘 뒤, 여기로 돌아와 누르세요.`]],
  [/들어갔는지/, ["차가 얼마나 들어갔는지 모릅니다", `${DRIVE_FIRST} 팔레트를 플랫폼 위 놓을 자리까지 곧게 몰아 맞춘 뒤, 여기로 돌아와 누르세요. 그 자리에 내려놓습니다.`]],
  [/움직였는지/, ["차가 얼마나 물러났는지 모릅니다", `${DRIVE_FIRST} 팔레트가 플랫폼 밖으로 다 나오게 곧게 물러나고 포크를 바닥에서 10 cm 쯤까지 내린 뒤, 여기로 돌아와 누르세요.`]],
];
// put down on a platform: how far it would stand out, and one too high for that, both from the script's sentence
const outBy = (why) => { const cm = /밖으로 (\d+) ?cm/.exec(why)?.[1]; return cm && [`팔레트가 플랫폼 밖으로 ${cm} cm 나갑니다`, ENDED.put_outside[1]]; };
export const dropTooHigh = (r) => r.why_code === "too_high" && /못 놓/.test(r.why ?? "");
const TOLD = {
  by_hand: (why) => BY_HAND.find(([said]) => said.test(why))?.[1],
  put_outside: outBy,
  too_high: (why) => dropTooHigh({ why_code: "too_high", why }) && ["내릴 곳의 플랫폼이 높습니다", "지도에서 내릴 곳을 끌어 옮긴 뒤 누르세요."],
};
export const endedWords = (code, why = "") => TOLD[code]?.(why ?? "") || ENDED[code] || ["하던 일이 멈췄습니다", "차 둘레를 보고 누르세요. 까닭은 [정비]에 적혀 있습니다."];
export const WAITING = { lease: "다른 화면이 차를 몰고 있어 기다립니다. 그 화면에서 [처음] 으로 나가면 이어집니다.", place_unknown: "차가 지도 어디에 있는지 찾고 있습니다.", camera: "카메라가 켜지기를 기다립니다." };

export const steps = (list, now, done, name = (x) => NAME[x] ?? "") => `<ol class="steps">${list.map((x, i) => `<li class="${i === now ? "now" : done.includes(x) || (now >= 0 && i < now) ? "done" : ""}"${i === now ? ' aria-current="step"' : ""}>${name(x)}</li>`).join("")}</ol>`;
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
// the round stands before a platform it does not see where it is drawn: its buttons
const asked = (r, mid, resaw = {}) => r.why_code !== "platform_unsure" ? { mid, go: GO, side: [ANEW] }
  : { mid: `${resaw.busy ? '<p class="note">카메라로 재고 있습니다.</p>' : resaw.word ? `<p class="note">${resaw.word}</p>` : ""}${mid}`, marks: ["drop"],
    go: resaw.busy ? null : { ...GO, label: resaw.word && !resaw.warn ? "잰 자리에 놓기" : "그린 자리에 놓기" }, side: [...(resaw.busy ? [] : [["resee", "카메라로 다시 재기"]]), ANEW] };
// the truck's own reckoning of what is in the way ended: nothing drives until its program is started anew
export const reckonsNoMore = ({ goal, status } = {}) => Boolean(goal?.handed) && status?.goal_id === goal.goal_id && status.warning === "layer_dead";
// how long the truck's program takes to come up. ms: it is coming up for so long
export const startsIn = (ms) => (ms > 12000 ? "새로 올린 프로그램을 처음 켤 때는 1분쯤 걸립니다." : "10초쯤 걸립니다.");
// one chosen and not taken in yet (goto.place): not asked again
export const placesOf = (st) => ((st?.goto?.localize?.candidates?.length ?? 0) > 1 && !st.goto.place?.choose ? st.goto.localize.candidates : null);

// the person's word on where the truck is, not looked at yet
export const wordOut = (st) => {
  const { place, localize } = st?.goto ?? {};
  return Boolean(place && (place.choose || localize?.status !== "accepted" && localize?.look?.place_id !== place.place_id));
};
// No place held for some looks, or hardly a wall fits where the person put it: {at, asks}, drawn faint for them to say; null else
export const unplaced = (st) => {
  const l = st?.goto?.localize;
  if (!l || l.status === "accepted" || wordOut(st)) return null;
  const at = l.look?.asks ?? l.look?.best;
  return at ? { at: at.pose, asks: Boolean(l.look.asks) } : null;
};
// hand: they put it on the map themselves
export const unplacedCard = (u, hand, what = "place") => ({ ...STILL, lost: { ...u, hand, what },
  ...(hand ? { title: "차가 있는 곳에 놓아 주세요", text: "지도에서 차가 있는 곳을 누르고 포크 쪽으로 끄세요.", side: [["noputdown", "그만두기"]] }
    : { title: u.asks ? "벽과 잘 안 맞습니다. 그래도 여기인가요?" : "차가 여기 있나요?", text: u.asks ? "놓은 자리 둘레에서 가장 비슷한 곳을 지도에 흐리게 그렸습니다." : "지도와 꼭 맞는 자리를 찾지 못했습니다. 가장 비슷한 자리를 지도에 흐리게 그렸습니다.",
      go: { label: "여기가 맞습니다", act: "itishere" }, side: [["putdown", "지도에서 직접 놓기"]] }) });

// [다시 켜기] pressed: {pid: the program it was pressed on, ended: the round was seen ended} -> what now: "ask", "wait" or "over"
export function relives(r, st, hub) {
  if (hub.child && hub.child.pid !== r.pid || !hub.switching && !onDrive(hub)) return "over";
  const runs = ["running", "stopping"].includes(hub.round?.state);
  if (runs && r.ended) return "over"; // somebody's next one
  r.ended = !runs;
  return runs || hub.switching || (st?.lease?.holder ?? null) !== null ? "wait" : "ask";
}

// the round's steps; those at a platform are the round's only once it stands before the pallet, and shown from the beginning.
// high: its pallet was marked on a platform the forks reach
const stagesOf = (r, high) => (high && !r.stages.includes("raise") && !r.done.includes("goto") ? r.stages.flatMap((x) => (x === "goto" ? [x, "raise"] : x === "lift" ? [x, "clear"] : [x])) : r.stages);
// what a marked place on a platform cannot have done to it. on: the platform's height, null for the floor; most: the highest served, null for none
// whether a place is on the floor or on a platform the forks reach
export const served = (p) => Boolean(p) && (p.on === null || (p.most !== null && p.on <= p.most + 1e-9));
export function highNotes(raised) {
  const { pallet = null, drop = null } = raised ?? {};
  const upTo = (most) => `${Math.floor(most * 100 + 1e-6)} cm 까지`;
  const out = [];
  if (pallet && pallet.on !== null) {
    if (pallet.most === null) out.push("팔레트를 플랫폼 위에 찍었습니다. 아직은 바닥에 있는 팔레트만 집습니다.");
    else if (pallet.on > pallet.most + 1e-9) out.push(`팔레트가 놓인 플랫폼이 높습니다. ${upTo(pallet.most)} 집을 수 있습니다.`);
  }
  if (drop && drop.on !== null) {
    if (drop.most === null) out.push("내릴 곳을 플랫폼 위에 찍었습니다. 아직은 바닥에만 내려놓습니다.");
    else if (drop.on > drop.most + 1e-9) out.push(`내릴 곳의 플랫폼이 높습니다. ${upTo(drop.most)} 내려놓을 수 있습니다.`);
  }
  return out;
}

// ------------------------------------------------------------------ the floor before the drop
// What the truck takes of the floor before a pallet's face, from it back: again, to stand straight before it and come for it once
// more; out, to put it down and back out; half, to each side of the way; aside, how far it may stand off the middle for that.
// near: the operating run's straight in (planning/placement_check.py); round: the spots of the drive over the map (survey/goto.py
// snap_goal). tests/unit/planning/test_placement_check.py holds them to the planners' own.
export const FRONT = {
  near: { again: 2.45, out: 2.15, half: 0.43, aside: 0 },
  round: { again: 2.35, out: 2.15, half: 0.56, aside: 0.2 },
};
const AT_FACE_M = 0.1; // what the map shows this near the face is the pallet that stood there

// m of floor free before the face of ``at``, no farther than ``need.again``. ground: pagemap.js's groundOf, {free(x, y), step}
export function frontFree(ground, at, need) {
  const [c, s] = [Math.cos(rad(at[2])), Math.sin(rad(at[2]))];
  const step = ground.step / 2;
  const line = (mid) => {
    for (let d = AT_FACE_M; d < need.again; d += step) {
      for (let l = mid - need.half; l <= mid + need.half + 1e-9; l += step) {
        if (!ground.free(at[0] - d * c - l * s, at[1] - d * s + l * c)) return d;
      }
    }
    return need.again;
  };
  let best = line(0);
  for (let m = 0.1; m <= need.aside + 1e-9 && best < need.again; m += 0.1) best = Math.max(best, line(m), line(-m));
  return best;
}

// ------------------------------------------------------------------ the walls round the drop
// How near a wall of the map may stand to the operating run's last straight into a drop. The truck keeps off a wall it sees by its
// own clearance (FRONT.near half) and by how far off the wall may be from where it is seen: 0.26 m. planning/plan_worker.py's last try goes by the same (tests/unit/planning/test_placement_check.py).
export const WALLS = { beside: FRONT.near.half + 0.26, ahead: 0.06 + 0.26 };
const LOOK = { step: 0.05, reach: 1.5 }; // for a place near by, as placement_check.suggest_move
const WAYS = [4, 12, 0, 8, 2, 6, 10, 14, 1, 3, 5, 7, 9, 11, 13, 15].map((h) => (Math.PI * h) / 8); // to its sides first: the easiest said

// the wall nearest to the drop that keeps the truck out, in m from the pallet's own side or far edge; null: none does.
// walls: pagemap.js wallCells, step: the map's cell; stood: what the map shows under it is the pallet that stood there
export function wallBeside(walls, step, at, stood = true) {
  const [c, s] = [Math.cos(rad(at[2])), Math.sin(rad(at[2]))];
  let near = null;
  for (const [x, y] of walls) {
    const a = (x - at[0]) * c + (y - at[1]) * s - step / 2;
    const l = Math.abs((y - at[1]) * c - (x - at[0]) * s) - step / 2;
    if (a < -FRONT.near.out || a > BOX.deep + WALLS.ahead || l > WALLS.beside - 1e-9) continue;
    if (stood && a > -AT_FACE_M && a < BOX.deep && l < BOX.half) continue; // as the map was made
    if (a < -AT_FACE_M && l < FRONT.near.half) continue; // on the way in itself: frontNotes says that
    const gap = Math.hypot(Math.max(0, a - BOX.deep), Math.max(0, l - BOX.half));
    if (near === null || gap < near) near = gap;
  }
  return near;
}
const under = (ground, [x, y, deg]) => { // the floor there free as far as the pallet covers it
  const [c, s] = [Math.cos(rad(deg)), Math.sin(rad(deg))];
  for (let a = 0; a <= BOX.deep; a += ground.step / 2) for (let l = -BOX.half; l <= BOX.half; l += ground.step / 2) if (!ground.free(x + a * c - l * s, y + a * s + l * c)) return false;
  return true;
};
// told as the drop is marked: {text, to: the nearest place that goes, or null}; null: the walls leave it room. It keeps nobody
// from the start.
export function wallNote(walls, ground, drop, say) {
  if (!drop || !ground || !walls.length) return null;
  const gap = wallBeside(walls, ground.step, drop);
  if (gap === null) return null;
  const close = walls.filter(([x, y]) => Math.hypot(x - drop[0], y - drop[1]) < LOOK.reach + FRONT.near.out + 1);
  let to = null;
  for (let k = 1; to === null && k <= Math.round(LOOK.reach / LOOK.step); k += 1) {
    for (const turn of WAYS) {
      if (to !== null) break;
      const a = rad(drop[2]) + turn;
      const at = [drop[0] + k * LOOK.step * Math.cos(a), drop[1] + k * LOOK.step * Math.sin(a), drop[2]].map((v, i) => (i < 2 ? Math.round(v * 1000) / 1000 : v));
      if (wallBeside(close, ground.step, at, false) === null && under(ground, at) && frontFree(ground, at, FRONT.near) >= FRONT.near.out) to = at;
    }
  }
  const near = `내릴 곳이 벽까지 ${Math.round(gap * 100)} cm 라 차가 들어가지 못할 수 있습니다.`;
  return { to, text: to === null ? `${near} 가까이에는 들어갈 자리가 없습니다. 벽에서 먼 곳을 찍으세요.` : `${near} 지도에서 ${say([to[0] - drop[0], to[1] - drop[1]])} 옮기면 됩니다.` };
}
// How far the round moves a drop beside a drawn platform (survey/goto.py snap_goal): the loaded truck, straight back out as far as it goes, keeps the
// plan's 10 cm, 2 more and the 5 a platform is planned larger by from it, and what the map's cells round up. unseen: platforms.js, planned 0.8 m larger there
const LOADED = { front: BOX.deep + 0.11, back: 1.935, half: 0.36 }; // from the pallet's face: its far edge, skew, and to the truck's tail 0.75 m back
const OFF_PLATFORM_M = 0.195, UNSEEN_M = 0.8, MOVED = { step: 0.02, most: 0.18 };
const corners = ([x, y, deg], [a0, a1, b0, b1]) => { const [c, s] = [Math.cos(rad(deg)), Math.sin(rad(deg))]; return [[a0, b0], [a1, b0], [a1, b1], [a0, b1]].map(([a, b]) => [x + a * c - b * s, y + a * s + b * c]); };
function apart(p, q, degs) { // m between two rectangles by the best of their sides, below 0 where they meet
  let best = -Infinity;
  for (const deg of degs.flatMap((d) => [d, d + 90])) {
    const on = (r) => r.map(([x, y]) => x * Math.cos(rad(deg)) + y * Math.sin(rad(deg)));
    const [a, b] = [on(p), on(q)];
    best = Math.max(best, Math.min(...b) - Math.max(...a), Math.min(...a) - Math.max(...b));
  }
  return best;
}
export function platformNote(platforms, drop, box) {
  if (!drop || onPlatform(platforms, drop, box)) return [];
  const more = (p, e) => (p.unseen?.includes(e) ? UNSEEN_M : 0);
  const near = platforms.map((p) => [corners([p.x, p.y, p.deg], [-p.deep / 2 - more(p, "front"), p.deep / 2 + more(p, "back"), -p.wide / 2 - more(p, "right"), p.wide / 2 + more(p, "left")]), p.deg]);
  const goes = (at) => { const t = corners(at, [-LOADED.back, LOADED.front, -LOADED.half, LOADED.half]); return near.every(([q, deg]) => apart(t, q, [at[2], deg]) >= OFF_PLATFORM_M); };
  for (let k = 0; k <= Math.round(MOVED.most / MOVED.step); k += 1) {
    for (let n = 0; n < (k ? 24 : 1); n += 1) {
      const a = (Math.PI * n) / 12;
      if (goes([drop[0] + k * MOVED.step * Math.cos(a), drop[1] + k * MOVED.step * Math.sin(a), drop[2]])) return k ? [`플랫폼이 가까워 여기서 ${Math.round(k * MOVED.step * 100)} cm 옮겨 놓습니다.`] : [];
    }
  }
  return ["플랫폼이 가까워 20 cm 넘게 옮겨 놓거나 못 내릴 수 있습니다."];
}
// told as the drop is marked, on both ways of moving; it keeps nobody from the start. No map, no word.
export function frontNotes(ground, drop, need) {
  if (!ground || !drop) return [];
  const free = frontFree(ground, drop, need);
  if (free > need.again - 0.01) return [];
  const more = `${(Math.ceil((need.again - free) * 10 - 1e-6) / 10).toFixed(1)} m`;
  return [free >= need.out ? `여기는 내릴 수 있지만, 다시 집으려면 팔레트 앞이 ${more} 더 필요합니다.`
    : `내릴 곳 앞이 좁아 못 내릴 수 있습니다. 내리고 다시 집으려면 팔레트 앞이 ${more} 더 필요합니다.`];
}

// v: {st, hub, task, marks, front: frontNotes' and platformNote's, kinds: placekind.js's choice, watched: this page saw the round run, anew: new places were asked for, clientId, hasLease, doing, mapAct}
export function moveView(v) {
  const { st, hub, task, marks } = v;
  const r = hub?.round;
  if (!r) return { ...STILL, title: "이 화면에서는 팔레트를 옮길 수 없습니다", text: "차의 콘솔이 지도와 팔레트 기능 없이 켜져 있습니다. 까닭은 [정비]에서 봅니다." };
  const going = r.state === "running" || r.state === "stopping";
  const stage = AS_STAGE[r.stage] ?? r.stage;
  const list = steps(stagesOf(r, v.high), r.step === null ? -1 : r.step - 1, r.done);
  const out = r.lowered && stage === "down"; // down already: what is left is to back out
  const load = out ? "팔레트는 이미 내렸습니다. " : r.carrying ? "팔레트를 들고 있습니다. " : "", on = out ? "이어 가면 포크를 마저 뺍니다." : ON[stage] ?? ON.ready;
  const stopped = st?.mode === "STOPPED";
  const first = !going && ["by_hand", "put_outside", "platform_unsure"].includes(r.why_code) ? endedWords(r.why_code, r.why) : null; // to be done before it goes on
  if (!going && !hub.child?.listening && !hub.switching && hub.failed || ["mode", "use"].includes(task.refused?.step) && task.refused.why !== "lease_held_by_another") {
    return { ...RED, title: "지도를 열지 못했습니다", text: "차의 전원과 보드의 USB 선을 보고 누르세요. 까닭은 [정비]에 적혀 있습니다.", go: { label: "다시 열기", act: "reopen" } };
  }
  if (!going && (!onDrive(hub) || task.opens)) {
    if (!hub.survey?.drive_map?.ready && !task.opens) return { ...STILL, title: "지도가 먼저 있어야 합니다", text: "지도를 한 번 만들어 두면 그 위에서 팔레트와 내릴 곳을 찍을 수 있습니다.", go: { label: "지도 만들기", act: v.mapAct ?? "map" } };
    if (v.unfinished) return { ...STILL, title: "만들던 지도가 남아 있습니다", text: "팔레트를 옮기려면 지금 지도를 마저 만들거나 그만두어야 합니다.", go: { label: "지도 마저 만들기", act: "map" }, side: [["letmap", "만들던 지도 그만두기"]] };
    if (v.doing) return { ...SELF, title: `지금 ${v.doing}`, text: "그 일이 끝나거나 STOP 으로 멈추면 팔레트를 옮길 수 있습니다." };
    if (["mode", "use"].includes(task.refused?.step) && task.refused.why === "lease_held_by_another") return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "다른 화면에서 차를 몰고 있습니다", text: NEAR };
  }
  if (!going && (!onDrive(hub) || task.opens || hub.switching || !hub.child?.listening || !st)) return { ...STILL, title: "지도를 여는 중입니다", text: startsIn(v.starting), far: "지금은 차에 닿지 않습니다" };
  if (v.relives && !going) return { ...STILL, title: "차의 프로그램을 다시 켜고 있습니다", text: st.lease?.holder ? WAITING.lease : "10초쯤 걸립니다.", mid: list };
  const [where, lost] = [placesOf(st), unplaced(st)];
  const job = task.job;
  const held = job && stopped && task.refused && !refusedWords(task.refused.why) ? stopWords(st.why) : null; // what keeps it: gone, it goes on by itself
  const waits = held ? { ...RED, title: held.title, text: held.text }
    : job ? { ...STILL, title: { start: "시작하고 있습니다", place: "알려준 자리에서 맞춰 보고 있습니다", next: "이어 가고 있습니다" }[job.kind], text: st.lease?.holder && !v.hasLease ? WAITING.lease : stopped && standWhy(st, { waivable: true }) ? "차가 다 멈추기를 기다립니다." : refusedWords(task.refused?.why) || (job.kind === "place" ? "차는 움직이지 않습니다." : "곧 움직입니다. 차 둘레를 비워 주세요."), mid: going || job.kind === "next" ? list : "" } : null;
  const notTaken = task.refused?.step === "next" ? '<p class="note">차가 이어 가지 않았습니다. 까닭은 [정비]에 적혀 있습니다.</p>' : "";
  if (stopped && !waits && (r.state === "running" || r.can?.next && !v.anew)) {
    const mine = !going && r.why_code === "ended_by_person"; // [그만하기]: its script stops the truck itself
    const w = mine ? { title: ENDED.ended_by_person[0], text: "" } : first ? { title: first[0] } : stopWords(st.why);
    return { ...RED, title: w.title, text: first ? first[1] : `${w.text ? `${w.text} ` : ""}${load}${on}`, ...(going ? { mid: notTaken + list, go: GO, side: [FINISH] } : asked(r, notTaken + list, v.resaw)) };
  }
  if (waits && !going) return waits;
  const ask = { ...STILL, title: "차가 어디에 있나요?", pick: "next", mid: task.refused?.step === "place" ? '<p class="note">맞는 자리가 그새 바뀌었습니다. 다시 누르세요.</p>' : "" };
  if (going) {
    if (waits && stopped) return waits;
    if (r.state === "stopping") return { ...STILL, title: "그만두고 있습니다", text: "차를 세우고 조종권을 돌려놓는 중입니다.", mid: list };
    if (where && r.wait_code === "place_unknown") return { ...ask, text: `지도에 맞는 자리가 ${where.length}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요. 누르면 하던 일을 이어 갑니다.`, side: [FINISH] };
    if (lost && r.wait_code === "place_unknown") { // told, it goes on by itself
      const card = unplacedCard(lost, v.byHand, "next");
      return { ...card, side: [...card.side, FINISH] };
    }
    const wait = r.wait ? WAITING[r.wait_code] ?? "" : "";
    const stands = r.wait_code === "lease" || r.wait_code === "place_unknown";
    if (r.wait_code === "way_blocked") return { ...SELF, title: "포크 앞이 비기를 기다립니다", text: `${r.wait.replace(" — ", ". ")}. ${r.wait_s ?? 0}초째 기다리고 있습니다.`, mid: list, side: [FINISH], running: true };
    return { ...(stands ? STILL : SELF), title: doingWords(r) ?? SAY[stage] ?? SAY.ready, text: wait || waitWords(st?.why)?.text || (stage === "ready" ? "포크를 바닥까지 내리고 앞뒤로 조금 움직입니다." : '<span data-live="way"></span>'), mid: `${r.going_back ? '<p class="note">팔레트를 못 읽어서 앞자리로 다시 가서 봅니다. 그래도 못 읽으면 멈추고 알려 드립니다.</p>' : r.begun_again > 0 ? `<p class="note">끝까지 되지 않아 이 단계를 다시 하고 있습니다 (${r.begun_again + 1}번째). 오래 이어지면 [그만하기]를 누르고 [정비]를 보세요.</p>` : ""}${r.found ? `<p class="note">찍은 자리와 찾은 자리: ${r.found}</p>` : ""}<p class="note" data-live="took"></p>${list}`, side: [FINISH], ...(reckonsNoMore(st?.goto ?? {}) ? { go: { label: "다시 켜기", act: "relive" } } : {}), running: true };
  }
  if (r.state === "stopped" && r.can?.next && !v.anew) {
    const found = r.why_code === "place_unknown" && v.placed ? ["차 자리를 찾았습니다", ""] : null; // since: by itself, or told
    const [title, text] = first ?? found ?? endedWords(r.why_code, r.why);
    if (!r.home && r.stages.find((x) => !r.done.includes(x)) === "home") return { ...STILL, title: "돌아갈 자리를 모릅니다", text: "팔레트는 내려놓았습니다. 차는 [처음]의 운전하기로 옮기면 됩니다.", go: { label: "더 옮기기", act: "anew" }, side: [["home", "처음으로"]] };
    if (where && !first) return { ...ask, text: `지도에 맞는 자리가 ${where.length}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요. 누르면 하던 일을 이어 갑니다.`, side: [ANEW] };
    if (lost && !first) {
      const card = unplacedCard(lost, v.byHand);
      return { ...card, text: `${card.text} ${load}`.trim(), side: [...card.side, ANEW] };
    }
    return { ...(r.why_code === "ended_by_person" ? STILL : RED), title, text: first ? text : `${text ? `${text} ` : ""}${load}${on}`, marks: r.why_code === "drop_unreachable" || dropTooHigh(r) ? ["drop"] : null, ...asked(r, notTaken + list, v.resaw) };
  }
  if (r.state === "done" && v.watched && !v.anew) return { ...STILL, title: "다 옮겼습니다", text: "차가 처음 자리로 돌아왔습니다.", go: { label: "더 옮기기", act: "anew" }, side: [["home", "처음으로"]] };
  // --- marking
  if (where) return { ...ask, pick: "place", text: `지도에 맞는 자리가 ${where.length}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요.` };
  if (lost) return unplacedCard(lost, v.byHand);
  const jobs = `<ul class="jobs"><li>${marks.pallet ? '<span class="tag p">팔레트</span>' : '<span class="tag none">팔레트 아직</span>'}${marks.drop ? '<span class="tag d">내릴 곳</span>' : '<span class="tag none">내릴 곳 아직</span>'}${marks.pallet ? '<button type="button" data-act="unmark">지우기</button>' : ""}</li></ul>`;
  const both = ["pallet", "drop"];
  const old = r.can?.next ? [["oldround", "하던 작업 보기"]] : null; // set aside: still there to go on with
  const onForks = !r.can?.next && r.carrying ? '<p class="note">포크에 팔레트가 실려 있으면 [처음]의 운전하기로 먼저 내려놓으세요.</p>' : ""; // a round of another map
  if (marks.need === "pallet") return { ...STILL, title: "팔레트가 있는 자리를 누르세요", text: offered(v.offers, marks) ? PALLET_TOO : "지도에서 포크가 들어갈 앞면을 누른 채, 포크가 들어갈 쪽으로 끕니다.", mid: onForks + (v.placed ? "" : '<p class="note">차가 지도 어디에 있는지 아직 찾고 있습니다. 자리는 먼저 찍어도 됩니다.</p>'), side: old, marks: both };
  if (marks.need === "drop") return { ...STILL, title: "내릴 곳을 누르세요", text: offered(v.offers, marks) ? DROP_TOO : "팔레트를 놓을 자리를 누른 채, 차가 들어갈 쪽으로 끕니다.", mid: jobs, marks: both };
  const raised = [...highNotes(v.raised), ...(v.front ?? [])].map((x) => `<p class="note">${x}</p>`).join("");
  const no = task.refused && task.refused.step === "start" ? '<p class="note">차가 시작하지 않았습니다. 까닭은 [정비]에 적혀 있습니다.</p>' : "";
  return { ...(stopped ? RED : STILL), title: "이대로 옮길까요?", text: "틀린 자리는 지도에서 끌어 고치세요. 끝나면 지금 자리로 돌아옵니다.", mid: no + jobs + (v.kinds ?? "") + raised + (v.placed ? "" : '<p class="note">차가 지도 어디에 있는지는 출발할 때 앞뒤로 조금 움직여 찾습니다.</p>'), go: { label: "시작", act: "start", moves: true }, marks: both };
}
