// The page a person drives the truck with (docs/design/2026-12-24-console-presses-and-messages.md): connections, inputs,
// the teleop stream and the drawing. What to ask for is hands.js, what to say cards.js; the vehicle judges every
// command. The page before it is /old.

import { cameraExpired, cameraTakenAt } from "./camerafresh.js";
import { chooseClientId } from "./gate.js";
import { candidateHit, gotoDrawing, gotoPose, newGoalId, placeFromGesture } from "./goto.js";
import { safeCall } from "./gridimage.js";
import { createHands, drivable, selfDriving } from "./hands.js";
import { createHubLink } from "./hublink.js";
import { createInputs, padSnapshot } from "./inputs.js";
import { createMapView, panBy, screenToWorld, worldToScreen, zoomAt } from "./mapview.js";
import { BOX, createMarks, createRoundTask, dropTooHigh, FRONT, frontNotes, offered, onDrive, placesOf, platformNote, relives, roundOffers, served, setAside, tookWords, wallNote } from "./moves.js";
import { parseFrame } from "./media.js";
import { createOperateTask, dropOffer, isOperating, limitsOf, operateRequest, putMost, shift, startPlaces } from "./operate.js";
import { byOperating, createOperateKeep, holdsJob, operatePicture, operatingNow, otherMap } from "./operatepage.js";
import { createPlaceKind, kindView } from "./placekind.js";
import { drawPageMap, groundOf, wallCells } from "./pagemap.js";
import { along, asDrawn, cameraWord, createPlatforms, drove, heldScan, inside, LOST, measured, overScan, platformView, putOnto, scanAsk, scanWord, settle, toKeep, under } from "./platforms.js";
import { pageView, placeNote } from "./cards.js";
import { displayState, poseWaiting } from "./placement.js";
import { releasedField } from "./parts.js";
import { liftControls, rejectText, scanDrawable } from "./profile.js";
import { API, createSession } from "./protocol.js";
import { createScanMap, driftOf, scanEnds } from "./scanmap.js";
import { createGlide, createPlacing } from "./glide.js";
import { createSendGapMeter, pageReport } from "./sendgap.js";
import { driveSiteMap, fetchSiteBitmap, SiteMapFetcher, siteMapToDraw, viewGenMatches } from "./sitemap.js";
import { createSpot, createSpotTask, goalOf, leftWords, watched } from "./spot.js";
import { createSurveyTask, madeOf, newName, newTitle, START_MS, stoodOf, titleOf, unseenOf } from "./surveys.js";
import { batteryWords, createCountdown, forkHeight, forkWords, inWords, onTheWay, readyIn, STILL, waitWords } from "./words.js";

const $ = (id) => document.getElementById(id);
const now = () => performance.now();
const TELEOP_MIN_INTERVAL_MS = 33; // ~30 Hz: a fast display must not flood the link
const SILENT_MS = 1500; // the vehicle's ticks come every 50 ms: a socket that stands is no connection
const CHILD_MS = 4000; // the hub's next program was started: this page's connection follows it
const LET_GO_MS = 10000; // this window left for longer: the lease is given back

const css = getComputedStyle(document.documentElement);
const readColours = () => Object.fromEntries(["ink", "on-ink", "dark", "soft", "panel", "unseen", "floor", "wall", "go", "go-deep", "pallet", "drop", "bar", "edge", "alarm"].map((k) => [k, css.getPropertyValue(`--${k}`).trim()]));
let tok = readColours();
function wearTheme() {
  tok = readColours();
  document.querySelector('meta[name="theme-color"]').content = tok.bar;
}
wearTheme();

const randomId = () => (crypto.randomUUID ? crypto.randomUUID() : `${Date.now()}-${Math.random().toString(16).slice(2)}`);
function tabClientId() { // one id a tab, the same as /old's: the truck knows the tab whichever page it shows
  let stored = null;
  try {
    stored = sessionStorage.getItem("console.client_id");
  } catch { /* storage unavailable: the id lives for this page only */ }
  const { id, windowName } = chooseClientId({ stored, windowName: window.name, newId: randomId });
  window.name = windowName;
  try {
    sessionStorage.setItem("console.client_id", id);
  } catch { /* the same */ }
  return id;
}
const clientId = tabClientId();

const S = { r: null, screen: "home", care: false, up: false, ever: false, lastTickAt: null, downAt: null, doingBefore: false, low: false,
  chassis: null, scan: null, seen: createScanMap(), seenOf: null, seenAt: 0, wait: null, camera: { bitmap: null, lastAt: null }, cameraOff: false, onMap: [], viewGen: null, view: createMapView(),
  leftAt: null, said: [] };

// what the truck said, in its own words: only [정비] shows it
function note(text) {
  if (!text || S.said[0]?.text === text) return;
  S.said.unshift({ at: new Date(), text });
  S.said.length = Math.min(S.said.length, 80);
}

// ------------------------------------------------------------------ connections
let control = null;
const send = (msg) => { if (control?.readyState === WebSocket.OPEN) control.send(JSON.stringify(msg)); };
const session = createSession({ clientId, send, now, newId: randomId, onStaleToken: () => control?.close() });
const siteFetch = new SiteMapFetcher(fetchSiteBitmap, (why) => note(`지도 그림을 받지 못함: ${why}`));
const hands = createHands({ clientId, now });
const round = createRoundTask({ now });
const survey = createSurveyTask({ now });
const oper = createOperateTask({ now });
const going = createSpotTask({ now });
const tasks = [round, survey, oper, going];
const spot = createSpot();
function keptStop(id) {
  try {
    if (id) sessionStorage.setItem("page.stopped", id);
    return sessionStorage.getItem("page.stopped");
  } catch { return null; }
}
// sending the truck to a place: sent: the goal this page sent last; moved: the place was changed since; nudge: driven by hand until its
// wheels were seen turning; resume: {id, until}: [이어 가기], said again until the state shows it taken; map: the map the place is on
const G = { lacks: null, sent: null, moved: false, nudge: false, resume: null, map: null, held: keptStop(), again: keptStop() !== null }; // held: the goal a STOP was pressed on: not watched from then on; again: pressed before this page was loaded anew, perhaps never sent
const marks = createMarks();
const kind = createPlaceKind(); // what stands round the two places
const M = { watched: false, anew: null, can: null, pick: null, pickFor: null, pickId: null, elsewhere: null, down: null, aim: null, maybe: null, hand: false }; // the pallet screen: anew: new places are asked for, null until the round is known; which marks may change, a place asked for
// the map screen: {dismissed: the folder of a made map not wanted, name: as typed, handedAt: the explorer was given the truck, startAt: until then the
// truck stands before a person drives, hands: a person drives for the map}
const B = { dismissed: null, name: null, title: "", letGo: null, handedAt: null, startAt: null, stood: null, hands: false, pic: null };
// the map's platforms: on: they are drawn now; site, id: the map under them; kept: the hub's list as last taken over; sent: changes it has not answered yet; failed: not kept
// camera: {busy, word, warn} of the last press that measured one; spot: a point is asked for, to go round the platform there; tap: the press that tells it; scanned: one was gone round as this page looked on
const P = { on: false, site: null, id: null, kept: null, sent: 0, failed: false, camera: {}, spot: false, tap: null, scanned: false };
const MEASURES = 3; // of one press
let platformNo = 0;
const newPlatformId = () => `p${Date.now().toString(36)}${(platformNo += 1).toString(36)}`; // two may be made at once
const platforms = createPlatforms({ walls: () => wallCells(P.site), newId: newPlatformId });
const tellPlatform = (what, kind, platform) => {
  Object.assign(P, { sent: P.sent + 1, failed: false }); // said until the next change
  return said(what, hub.send(kind, { platform: { map_id: P.id, ...platform } })).then((r) => { // not kept: the hub's list again
    Object.assign(P, { sent: P.sent - 1 }, r.ok ? {} : { failed: true, kept: null });
    return r.ok;
  });
};
const keepPlatform = (p) => {
  if (!p) return;
  const kept = hub.status?.survey?.platforms?.[P.id]?.find((q) => q.id === p.id);
  const q = P.sent || !(kept || P.kept?.includes(`"${p.id}"`)) ? p : putOnto(platforms.was, p, kept && asDrawn(kept)); // one on its way, or not told of yet: what the hub tells is older
  if (!q) return P.kept = null; // another page removed it meanwhile
  platforms.put(q);
  tellPlatform("플랫폼", "platform_put", { platform: toKeep(q) });
};
const cameraSays = (word, warn = true) => { P.camera = { word, warn }; return null; };
async function measurePlatform(on = null) { // the one before the truck, where the camera has it: the truck stands, nothing moves. on: that one is meant, the platforms not drawn on
  const map = P.id, shown = () => (on || P.on) && P.id === map;
  if (P.camera.busy) return null;
  let r, at, moved;
  for (let left = MEASURES; left > 0; left -= 1) { // driven meanwhile: measured anew from where it stands now
    const [was, stood] = [truckAt(), session.state];
    if (!was) return cameraSays(cameraWord("no_place"));
    P.camera = { busy: true };
    r = await said("카메라로 재기", hub.send("platform_measure"));
    moved = drove(stood, session.state, was, truckAt());
    at = truckAt() ?? (moved ? null : was); // its place as it is known now: that may have been put right while it stood
    if (!r.ok || !moved || !shown()) break;
  }
  if (!on || !shown()) P.camera = {}; // one the round puts down on stays busy until it is kept
  if (!shown()) return null;
  if (!r.ok || moved) return cameraSays(on && !r.ok && String(r.why).startsWith("platform_not_seen") ? "카메라에 플랫폼이 안 보입니다. [처음]의 운전하기로 플랫폼 앞 1 m 안팎에 마주 서게 옮긴 뒤 다시 누르세요." : cameraWord(r.ok ? "moved" : r.why));
  const got = measured(r.got, at, platforms.list, (on ?? platforms.picked)?.id, newPlatformId);
  if (on && got[0].id !== on.id && platforms.list.some((p) => p.id === got[0].id)) return cameraSays("카메라에는 지도의 다른 플랫폼이 보입니다. [처음]의 운전하기로 내릴 플랫폼 앞에 마주 서게 옮긴 뒤 다시 누르세요.");
  if (on) got[0] = { ...got[0], id: on.id };
  got.forEach((p) => platforms.add(p));
  const kept = await Promise.all(got.map((p) => tellPlatform("플랫폼", "platform_put", { platform: toKeep(p) })));
  if (on && !kept.every(Boolean)) return cameraSays("잰 플랫폼을 저장하지 못했습니다. 연결을 보고 다시 재세요.");
  if (on) return got[0];
  platforms.pick(got[0].id);
  P.camera = { word: r.got.parts?.length ? "카메라로 잰 자리입니다. 다르면 끌어서 고치세요." : "앞 모서리와 너비는 카메라로 쟀습니다. 뒤쪽 끝은 안 보여 깊이는 짐작한 값이니 재서 적으세요.", warn: !r.got.parts?.length };
}
const scanning = () => Boolean(hub.status?.round?.scan?.running);
const roundBusy = () => ["running", "stopping"].includes(hub.status?.round?.state) || scanning();
function goRound(at) { // the truck goes round the platform there and measures it
  Object.assign(P, { spot: false, tap: null, camera: {} });
  round.press("scan", nowState(), { fields: { map_id: P.id, ...scanAsk(at ? null : platforms.picked, at, platforms.list, newPlatformId) } });
}
function watchScan() { // it began: its card and its platform are shown; it ended: what came of it
  const s = hub.status?.round?.scan;
  if (s?.running && S.screen === "move" && !operates()) Object.assign(P, { on: true, spot: false, scanned: true });
  if (!s || s.running || !P.scanned) return;
  Object.assign(P, { scanned: false, camera: scanWord(s) });
  platforms.pick(platforms.list.find((p) => inside(p, s.at))?.id ?? null);
}
function ofTheMap(site, id) { // the map shown now, and what was drawn on it: taken over when the hub's list changes, not under a hand
  P.site = site;
  const kept = JSON.stringify([id, hub.status?.survey?.platforms?.[id] ?? []]);
  if (id !== P.id) { // another map: nothing of the last one stays
    platforms.letgo();
    platforms.pick(null);
  } else if (kept === P.kept || platforms.held || P.sent) return; // an answer to an older change would undo the newest
  Object.assign(P, { id, kept });
  platforms.set((hub.status?.survey?.platforms?.[id] ?? []).map(asDrawn));
}
// what the one that moves the pallets does now: the round's tools as the hub says, the operating run itself (off yet: as those)
const mostHigh = () => {
  const run = operates() ? putMost(ran.shown(hub.status)) : null;
  return { pick: operates() ? null : hub.status?.survey?.lift_max_m ?? null, put: run === null ? hub.status?.survey?.put_max_m ?? null : run || null };
};
const flat = () => { // over: higher than this it is only driven round
  const most = Object.values(mostHigh()).filter((v) => v !== null);
  return { list: platforms.list, picked: P.on ? platforms.picked?.id : null, over: most.length ? Math.max(...most) : null };
};
// how high the platform under a marked place is, and the highest such the truck serves
const standing = (m, most) => m && { on: under(platforms.list, m, BOX)?.high ?? null, most };
const highUnder = (m) => under(platforms.list, m, BOX)?.high ?? 0;
const goes = (s) => Boolean(s && s.on !== null && s.most !== null && s.on <= s.most + 1e-9);
function settleDrop() { // on a platform the truck puts down on, the place goes to its edge
  const p = marks.drop && under(platforms.list, marks.drop, BOX);
  if (p && M.can?.includes("drop") && mostHigh().put !== null && p.high <= mostHigh().put + 1e-9) marks.set("drop", settle(p, marks.drop, BOX));
}
const countdown = createCountdown();
const BLANK = { ...STILL, title: "지도를 불러오지 못했습니다", text: "화면을 새로 고쳐도 안 나오면 [처음]의 지도 만들기에서 지도를 다시 고르세요." };
const glide = createGlide(); // the truck as drawn: between two states too
let placing = createPlacing();
const hub = createHubLink({ clientId, leaseId: () => session.generations.lease_id, onStatus: (st) => {
  const child = st.child ? `${st.child.pid} ${Boolean(st.child.listening)}` : null; // it may take longer to answer than the wait allowed for it
  if (st.switching || child !== S.child) Object.assign(S, { child, childAt: now() });
  note(st.failed ? `모드 전환 실패 (${st.failed.step}): ${st.failed.reason ?? ""}` : st.last_exit && !st.child ? `콘솔 종료 (${st.last_exit.mode}, exit ${st.last_exit.code})` : "");
} });
// the hub answers and no program of the truck runs under it: nothing is cut, there is nobody to reach yet
const programOff = () => Boolean(hub.live && (!hub.status?.child?.listening || hub.status.switching));
const live = () => document.visibilityState === "visible" && document.hasFocus();
const linkDown = () => !S.up || session.epoch === null || (S.lastTickAt !== null && now() - S.lastTickAt > SILENT_MS);

const report = (r) => {
  if (r?.t === "reject") note(`거부: ${rejectText(r.reason, r.detail)}`);
  return r;
};
const req = (type, fields) => session.request(type, fields).then(report);

const ASK = {
  mode: () => hub.send("mode", { to: "teleop" }).then((r) => {
    if (!r.ok) note(`모드 요청: ${r.why}`);
    return r;
  }),
  lease: () => session.leaseAsk ?? req("lease_request"),
  clear: () => req("fault_clear", {}),
  rearm: () => req("rearm"),
  teleop: () => req("mode_request", { to: "TELEOP" }),
  arm: () => req("arm"),
};
const nowState = () => (linkDown() ? null : session.state);
// pallets moved by the operating run ([정비] says so) instead of the round: its state now, the last one kept, the time targets were asked for
const ran = createOperateKeep();
const O = { targetsAt: -Infinity, by: null, roundAt: 0 };
const ROUND_AFTER_MS = 10000; // from the press to the job's end by it
const runNow = () => (linkDown() ? null : operatingNow(hub.status, session.realStatus));
const operates = () => byOperating(hub.status) && !round.opens && round.refused?.step !== "use"; // another map is opened as ever
const operateMarks = () => ran.marks(marks);
const kindNow = () => (operates() && kind.kind === "trailer" ? "wide" : kind.kind); // the operating run knows no trailer
const placesNow = () => (operates() ? operateMarks() : marks);
// what the map's walls say to the drop as it is marked now: worked out once for each place and map
const byWalls = { key: null, map: null, note: null };
function wallsNear() {
  const key = String(marks.drop);
  if (key !== byWalls.key || byWalls.map !== (P.site?.bitmap ?? null)) Object.assign(byWalls, { key, map: P.site?.bitmap ?? null, note: wallNote(wallCells(P.site), groundOf(P.site), marks.drop, shift) });
  return byWalls.note;
}
const gapsDrawn = () => (S.screen === "move" && kindNow() !== "wide" && M.can?.length === 2 && !marks.held ? kind.rules() : []);
function measureKind() { // it goes with the places marked: a job begun anew is on a wide floor again
  const { pallet, drop } = placesNow();
  if (S.screen !== "move" || !pallet || !drop) return pallet || drop || S.screen !== "move" ? null : kind.clear();
  if (marks.held) return;
  kind.marked(pallet, drop);
  if (kind.kind !== "wide") kind.measure(P.site?.bitmap ?? null, wallCells(P.site), P.site ? groundOf(P.site).step : 0.05, { pallet, drop });
}
function askOperate(what, job = null) {
  const r = operateRequest(what, { job, st: runNow(), targets: session.targets });
  if (r === null) return Promise.resolve({ ok: false, why: "stale" }); // gone meanwhile: the next state says what is due
  if (r.to === "hub") return said("운용 모드", hub.send(r.type, r.fields));
  return r.type === "lease" ? ASK.lease() : req(r.type, r.fields);
}
async function answerRun(what) { // a question of the run's: the lease went with a connection now and then
  if (!session.hasLease && (await ASK.lease())?.t !== "ack") return;
  askOperate(what);
}
const said = (what, p) => p.then((r) => {
  if (!r.ok) note(`${what}: ${r.why}`);
  return r;
});
const ASK_MOVE = {
  ...ASK,
  use: (map) => said("지도 바꾸기", hub.send("drive_map", { build: map })),
  mode: () => said("지도 열기", hub.send("mode", { to: "teleop", teleop: { kind: "drive" } })),
  place: ({ pose, sure }) => req("goto_place", { place_id: newGoalId(now()), pose, ...(sure === undefined ? { choose: true } : { sure }) }), // sure: the person's own word, none of the places it found
  release: () => req("lease_release"),
  start: (f) => said("시작", hub.send("round_start", { round: f })),
  next: (f) => said("이어 가기", hub.send("round_next", { round: f })),
  scan: (f) => said("플랫폼 재기", hub.send("platform_scan", { platform: f })).then((r) => {
    if (!r.ok) P.camera = { word: r.why === "round_carrying" ? "팔레트를 든 채로는 돌면서 재지 않습니다. 내려놓고 누르세요." : cameraWord(r.why), warn: true };
    return r;
  }),
};
const ASK_MAP = {
  ...ASK,
  mode: (f) => said("지도 만들기", hub.send("mode", { to: "teleop", teleop: { kind: "survey", ...f } })),
  begin: () => req("survey_start"),
  handoff: () => session.request("lease_release", { handoff: "explore" }).then((r) => {
    if (r?.t === "ack") B.handedAt = now();
    return report(r);
  }),
  halt: (f, job) => {
    Object.assign(job, { stopped: true, stoppedAt: now() });
    return session.stop("console").then(report);
  },
  end: () => req("survey_end"),
  build: ({ folder }) => said("지도 그리기", hub.send("survey_build", { folder })),
};
const ASK_SPOT = {
  ...ASK,
  set: (f, job) => req("goto_set", { goal_id: job.goalId, ...f }),
  lease: (f, job) => {
    return Promise.resolve(ASK.lease(f, job)).then((r) => { // not taken in time: asked for anew, and only this page's once it has it
      if (r?.t === "ack") job.given = false;
      return r;
    });
  },
  confirm: (f, job) => {
    const { goal } = session.state.goto;
    return req("goto_set", { goal_id: job.goalId, goal: goal.goal, yaw: goal.yaw, confirm: true, snap_pose: job.there });
  },
  handoff: (f, job) => {
    job.given = true; // from here on the truck may start: letting the press go takes nothing back
    return session.request("lease_release", { handoff: "goto" }).then((r) => {
      if (r?.t === "ack") job.givenAt = now();
      else job.given = false;
      return report(r);
    });
  },
};
function watchGoal() { // the truck stands within a second of this page's silence, whatever screen it shows
  const goal = linkDown() ? null : session.state?.goto?.goal;
  if (goal && G.again) {
    G.again = false;
    if (goal.goal_id === G.held) pressStop("console");
  }
  if (G.resume && (G.resume.id !== goal?.goal_id || !goal.waiting?.press || now() > G.resume.until)) G.resume = null;
  if (goal && goal.goal_id !== G.held && (G.resume || watched(session.state, clientId))) send({ t: "goto_watch", session_epoch: session.epoch, goal_id: goal.goal_id, ...(G.resume ? { resume: true } : {}) });
}
function followGoal(st) { // what a state changes on this screen by itself
  const g = st.goto;
  if (!g) return;
  if (g.map_id !== G.map) { // a place of another map means nothing here
    if (G.map !== null) spot.clear();
    G.map = g.map_id;
  }
  if (G.arrived !== g.ended?.goal_id && g.ended?.goal_id === G.sent && g.ended?.end === "arrived") {
    G.arrived = G.sent;
    if (!G.moved) spot.clear();
  }
  if (G.nudge && g.wheels_ok !== false && !inputs.read().active) {
    G.nudge = false;
    leaveDriving();
  }
}
// a map half made is not ended by opening another, unless a person let that one go; unknown while the truck says nothing
function halfMade(st) {
  const { teleop_variant: v, child } = hub.status ?? {};
  if (v?.kind !== "survey" || !child || B.letGo === v.name) return false;
  return !st || ["started", "ending"].includes(st.survey?.state);
}
function relive(st) { // asked for until another program runs; let go when anybody began something else on this one
  const { r } = S, { status } = hub;
  const what = r && hub.live ? relives(r, st, status) : null;
  if (what === "over") S.r = null;
  if (what !== "ask" || now() - r.at < 1000) return;
  r.at = now();
  ASK_MOVE.mode().then((x) => { if (!x.ok && !["lease_held_by_another", "switching", "stale_epoch"].includes(x.why)) S.r = null; });
}
function askNext() {
  const st = nowState();
  relive(st);
  const doing = selfDriving(st, hub.status, session.realStatus) ?? (halfMade(st) ? "survey" : null);
  const view = { hub: hub.live ? hub.status : null, hasLease: session.hasLease, doing };
  if (S.screen === "move" && operates()) {
    const { pallet, drop } = marks;
    if (oper.job?.kind === "start" && pallet && drop && !marks.held && !P.on) Object.assign(oper.job, { pallet: [...pallet], drop: [...drop], high: highUnder(drop) }); // moved while a way is looked for
    if (oper.job?.kind === "start" && (marks.held || P.on)) return; // still being moved, or a platform still being drawn: nothing starts for where it was
    oper.step(runNow(), { ...view, doing: doing === "operating" ? null : doing, targets: session.targets }, (what, _, job) => askOperate(what, job));
  } else if (S.screen === "go" && going.job) going.step(st, { ...view, doing: doing === "goto" ? null : doing }, (what, f, job) => ASK_SPOT[what](f, job));
  else if (S.screen === "move" || S.screen === "go" && !G.nudge || S.screen === "home" && round.job?.kind === "place") round.step(st, view, (what, f) => ASK_MOVE[what](f));
  else if (S.screen === "map" && survey.job) survey.step(st, view, (what, f, job) => ASK_MAP[what](f, job));
  else hands.step(st, { hasLease: session.hasLease, live: live(), hub: hub.live ? hub.status : null }, (what) => ASK[what]());
}

session.subscribe((msg) => {
  if (msg.t === "welcome") {
    if (msg.session_epoch !== S.epoch) Object.assign(S, { epoch: msg.session_epoch, scan: null, viewGen: null, cameraOff: false });
    siteFetch.reset();
    glide.reset();
    placing = createPlacing();
    dropCamera();
    S.chassis = msg.capabilities?.chassis ?? null;
    subscribeMedia();
  } else if (msg.t === "tick") {
    S.lastTickAt = now();
    const echo = session.echoMessage();
    if (echo) send(echo); // keeps the lease
  } else if (msg.t === "state") {
    S.stateAt = now();
    S.ever = true;
    siteFetch.onState(msg);
    follow(msg);
    note(msg.why?.text);
    hands.observe(msg, session.hasLease);
    for (const t of tasks) t.observe(msg, hub.status);
    startByHand(msg);
    followGoal(msg);
    askNext();
    letGoIfAsked(msg);
  } else if (msg.t === "real_status") {
    S.stateAt = now();
    S.ever = true;
    if (msg.map) siteFetch.onState(displayState(msg));
    if (!isOperating(msg)) return;
    ran.take(msg);
    note(msg.why?.text);
    oper.observe(msg, hub.status);
    if (oper.job && poseWaiting(msg, session.targets) && now() - O.targetsAt > 1000) { // the camera's place comes with the list
      O.targetsAt = now();
      session.request("targets_request", {});
    }
    if (O.roundAt && now() - O.roundAt > ROUND_AFTER_MS) O.roundAt = 0; // the stop was not taken: [정비] has the change
    else if (O.roundAt && !holdsJob(msg) && oper.job === null) {
      O.roundAt = 0;
      ACT.moveby({ dataset: { by: "round" } });
    }
    askNext();
    // nothing of it goes on and the pallet screen is left: anybody's
    if (session.hasLease && !holdsJob(msg) && oper.job === null && !hands.want && (S.screen !== "move" || S.care) && now() - releaseAt > 500) {
      releaseAt = now();
      req("lease_release");
    }
  } else if (msg.t === "event") {
    note([msg.kind, msg.reason, msg.phase, msg.status].filter(Boolean).join(" · "));
    if (msg.kind === "display_off" && String(msg.reason ?? "").startsWith("camera_rgb")) {
      S.cameraOff = true;
      dropCamera();
    }
  }
});

// the truck's newest place, for the picture: its own, or on a made map the wheels' with the drive client's placing
function follow(st) {
  const p = st.goto ? st.odom_wheel : st.pose;
  const stamp = (st.goto ? p?.stamp_s : p?.odom?.stamp_s) ?? now() / 1000 - (p?.age_s ?? 0); // a vehicle that tells no stamp: as it came
  if (![p?.x_m, p?.y_m, p?.yaw_rad, stamp].every(Number.isFinite)) return;
  const pose = [p.x_m, p.y_m, p.yaw_rad];
  const odometry = st.goto ? `wheels ${p.restarts}` : `${p.frame} ${st.view?.gen} ${p.odom?.restarts}`;
  const sentS = !st.goto && !p.odom ? now() / 1000 : (st.pose?.odom?.stamp_s ?? NaN) + (st.pose?.age_s ?? NaN); // the same clock
  glide.feed(pose, stamp, now(), { sentS: Number.isFinite(sentS) ? sentS : stamp, speed: st.rear_axle_speed_mps, odometry });
  if (!st.goto) return;
  placing.wheels(pose, odometry);
  S.placing = placing.word(gotoPose(st.goto), [st.goto.localize?.pose, st.goto.status?.pose]);
  if (S.placing) glide.put(S.placing, now());
}

function connectControl() {
  const ws = new WebSocket(`${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/api/v1/control`);
  control = ws;
  ws.addEventListener("open", () => {
    S.up = true;
    ws.send(JSON.stringify({ t: "hello", api: API, client_id: clientId }));
  });
  ws.addEventListener("message", (ev) => {
    let msg = null;
    try {
      msg = JSON.parse(ev.data);
    } catch {
      return;
    }
    session.onMessage(msg);
  });
  ws.addEventListener("close", () => {
    S.up = false;
    session.onDisconnect();
    going.halt(); // the truck takes a goal over only from the connection that set it: pressed again, the place stays
    if (control === ws) control = null;
    setTimeout(connectControl, 1000);
  });
}

let media = null;
function subscribeMedia() {
  if (media?.readyState === WebSocket.OPEN && session.epoch !== null) {
    media.send(JSON.stringify({ t: "media_subscribe", client_id: clientId, camera_rgb: { hz: 15 }, scan: { hz: 10 } }));
  }
}
function dropCamera() {
  S.camera.bitmap?.close?.();
  S.camera = { bitmap: null, lastAt: null, frame: null };
}
async function showCamera(head, body) {
  if (S.cameraOff) return;
  const bitmap = await createImageBitmap(new Blob([body.slice(0, head.jpeg_bytes ?? body.byteLength)], { type: "image/jpeg" }));
  if (S.cameraOff || head.session_epoch !== session.epoch || (S.camera.frame ?? -1) >= head.frame_id) {
    bitmap.close?.();
    return;
  }
  putPicture(bitmap, { frame: head.frame_id, lastAt: cameraTakenAt(now(), head.age_s), aged: Number.isFinite(head.age_s) });
}
function putPicture(bitmap, of) {
  S.camera.bitmap?.close?.();
  S.camera = { bitmap, ...of };
  const cv = $("camview");
  if (cv.width !== bitmap.width || cv.height !== bitmap.height) [cv.width, cv.height] = [bitmap.width, bitmap.height];
  cv.getContext("2d").drawImage(bitmap, 0, 0);
}
// in a round the camera is the round's own: the hub hands on the picture it draws anyway, asked for only while it is looked at
const eye = { asking: false, next: 0 };
async function askRoundPicture() {
  if (eye.asking || now() < eye.next || document.hidden || Number.isFinite(S.camera.frame)) return;
  Object.assign(eye, { asking: true, next: now() + 1000 });
  const at = now();
  try {
    const r = await fetch("/hub/round.jpg", { signal: AbortSignal.timeout(3000) });
    if (r.status === 200) {
      putPicture(await createImageBitmap(await r.blob()), { frame: null, lastAt: at - 1000 * (Number(r.headers.get("Picture-Age")) || 0), aged: true });
      eye.next = at + 400;
    } else if (S.camera.frame === null) dropCamera(); // none is drawn now
  } catch { /* the next one */ } finally {
    eye.asking = false;
  }
}
// the picture lies over a corner of the map: the right one, or the left while the truck or a mark is under it
function cornerOfPicture() {
  const cam = $("cam");
  const [w, h] = [cam.offsetWidth + 24, cam.offsetHeight + 24];
  const under = (left) => S.onMap.reduce((n, [x, y, weight]) => {
    const [a, b] = worldToScreen(S.view, map.clientWidth, map.clientHeight, x, y);
    return n + (a >= 0 && a <= map.clientWidth && b >= 0 && b < h && (left ? a < w : a > map.clientWidth - w) ? weight : 0);
  }, 0);
  const left = cam.hasAttribute("data-left");
  if (under(left) > under(!left)) cam.toggleAttribute("data-left");
}
// the growing map: begun again where the vehicle begins its placing again
function laySeen(head, ranges, drift) {
  const map = session.state?.survey?.folder ?? null; // one that is being made keeps all it saw
  const of = `${head.session_epoch} ${head.frame} ${head.view_gen} ${map}`;
  if (of === S.seenOf && now() - S.seenAt < 150) return; // every other one: all are drawn, to find a place takes longer
  S.seenAt = now();
  if (of !== S.seenOf) Object.assign(S, { seenOf: of, seen: createScanMap(map ? { keepS: 1e9 } : {}), stood: null, seenM2: 0, madeIn: map ? now() : null });
  S.seen.add(head, ranges, now() / 1000, drift);
}
function connectMedia() {
  const ws = new WebSocket(`${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/api/v1/media`);
  media = ws;
  ws.binaryType = "arraybuffer";
  ws.addEventListener("open", subscribeMedia);
  ws.addEventListener("message", (ev) => {
    if (!(ev.data instanceof ArrayBuffer)) return;
    const { head, body } = parseFrame(ev.data);
    if (head.session_epoch !== session.epoch) return;
    if (head.t === "camera") showCamera(head, body).catch(() => {});
    else if (head.t === "scan") {
      const ranges = new Float32Array(body.slice(0, head.count * 4));
      const pose = [head.pose.x_m, head.pose.y_m, head.pose.yaw_rad];
      const at = now() - (Number.isFinite(head.age_s) ? head.age_s * 1000 : 0);
      const same = S.scan && S.scan.frame === (head.frame ?? null) && S.scan.viewGen === (head.view_gen ?? null);
      const drift = same ? driftOf(S.scan.pose, S.scan.at / 1000, pose, at / 1000) : [0, 0, 0];
      S.scan = { points: scanEnds(head, ranges, pose, drift), pose, frame: head.frame ?? null, viewGen: head.view_gen ?? null, at };
      laySeen(head, ranges, drift);
    }
  });
  ws.addEventListener("close", () => {
    if (media === ws) media = null;
    setTimeout(connectMedia, 1000);
  });
}

// ------------------------------------------------------------------ STOP and letting go
function pressStop(source) {
  M.down = M.aim = P.tap = null; // a place being pressed starts nothing after it
  platforms.letgo();
  Object.assign(G, { resume: null, held: session.state?.goto?.goal?.goal_id ?? null }); // a watch must not come before a STOP kept back by the link
  keptStop(G.held);
  S.r = null;
  hands.halt("stop");
  for (const t of tasks) t.halt();
  if (!hands.want) B.hands = false; // not driving yet: a press goes on
  session.stop(source).then(report);
}
// armed without this page's operator driving (the window left, a pad gone, an arming answered late): asked back until it is
let disarmAt = -Infinity;
let releaseAt = -Infinity;
function letGoIfAsked(st) {
  if (!hands.want && tasks.every((t) => t.job === null) && session.hasLease && now() - releaseAt > 500) {
    releaseAt = now();
    session.request("lease_release").then(report); // it disarms too
  }
  if (st.armed && session.hasLease && !hands.go && now() - disarmAt > 500) {
    disarmAt = now();
    session.request("disarm");
  }
}
function leaveDriving() { // out of the drive screen: the truck stands and is anybody's
  hands.leave();
  if (session.state) letGoIfAsked(session.state);
}

// ------------------------------------------------------------------ inputs: the same as ever (js/inputs.js)
const inputs = createInputs({
  onRelease(reason) {
    send({ t: "input_state", visible: reason !== "hidden", focused: reason !== "blur", gamepad_lost: reason === "gamepad_lost" });
    if (hands.want && hands.go) hands.halt(reason === "gamepad_lost" ? "pad" : "away");
    if (session.state) letGoIfAsked(session.state);
  },
});
const KEYMAP = { KeyW: "w", KeyA: "a", KeyS: "s", KeyD: "d", KeyR: "r", KeyF: "f" };
addEventListener("keydown", (e) => {
  if (e.key === "Escape") pressStop("key"); // from anywhere, a text field too
  else if (!/^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName) && KEYMAP[e.code]) inputs.setKeys({ [KEYMAP[e.code]]: true }, { repeat: e.repeat });
});
addEventListener("keyup", (e) => { if (KEYMAP[e.code]) inputs.setKeys({ [KEYMAP[e.code]]: false }); });
document.addEventListener("visibilitychange", () => inputs.visibility(document.hidden));
addEventListener("gamepaddisconnected", (e) => inputs.padDisconnected(e.gamepad.index));
addEventListener("blur", () => inputs.focus(false));
addEventListener("focus", () => inputs.focus(true));

let padIndex = null;
let padStop = false;
function readPad() {
  const pads = Array.from(navigator.getGamepads?.() ?? []).filter((g) => g?.connected);
  const raw = pads.find((g) => g.index === padIndex) ?? pads[0] ?? null; // the pad in use, while it is there
  padIndex = raw?.index ?? null;
  const snap = padSnapshot(raw);
  if (snap?.buttons.stop && !padStop) pressStop("gamepad");
  padStop = Boolean(snap?.buttons.stop);
  return snap;
}

// the stick and the fork buttons: each its own finger, from its press to its release wherever that is
const held = { joy: null, fork: null };
function stick(e) {
  const box = $("joy").getBoundingClientRect();
  const r = box.width * 0.36;
  let [x, y] = [(e.clientX - box.left - box.width / 2) / r, (e.clientY - box.top - box.height / 2) / r];
  const n = Math.max(1, Math.hypot(x, y));
  [x, y] = [x / n, y / n];
  inputs.setTouch({ x, y: -y, stick: true });
  $("knob").style.transform = `translate(${x * r}px, ${y * r}px)`;
}
function dropJoy() {
  held.joy = null;
  inputs.setTouch({ x: 0, y: 0, stick: false });
  if ($("knob")) $("knob").style.transform = "";
}
// the keys and the gamepad move the drawn stick and buttons too
function showStick(read) {
  const [knob, box] = [$("knob"), $("joy")];
  if (!knob) return;
  const n = Math.max(1, Math.hypot(read?.speedRatio ?? 0, read?.curvatureRatio ?? 0));
  const [x, y] = [-(read?.curvatureRatio ?? 0) / n, -(read?.speedRatio ?? 0) / n];
  const to = Math.hypot(x, y) < 0.03 ? "" : `translate(${(x * 0.36 * box.offsetWidth).toFixed(1)}px, ${(y * 0.36 * box.offsetWidth).toFixed(1)}px)`;
  if (knob.style.transform !== to) knob.style.transform = to;
  for (const b of document.querySelectorAll("[data-fork]")) b.classList.toggle("on", Boolean(read) && Number(b.dataset.fork) === read.liftDir);
}
function dropFork() {
  held.fork = null;
  inputs.setTouch({ lift: 0 });
}
document.addEventListener("pointerdown", () => { M.saw = M.maybe; }, true);
document.addEventListener("keydown", () => { M.saw = null; }, true);
document.addEventListener("pointerdown", (e) => {
  const fork = e.target.closest?.("[data-fork]");
  const joy = e.target.closest?.("#joy");
  if (!fork && !joy) return;
  e.preventDefault();
  (fork ?? joy).setPointerCapture?.(e.pointerId);
  if (fork && held.fork === null) {
    held.fork = e.pointerId;
    inputs.setTouch({ lift: Number(fork.dataset.fork) });
  } else if (joy && held.joy === null) {
    held.joy = e.pointerId;
    stick(e);
  }
});
document.addEventListener("pointermove", (e) => { if (e.pointerId === held.joy && $("joy")) stick(e); });
for (const t of ["pointerup", "pointercancel", "lostpointercapture"]) {
  document.addEventListener(t, (e) => {
    if (e.pointerId === held.joy) dropJoy();
    if (e.pointerId === held.fork) dropFork();
  });
}

// ------------------------------------------------------------------ presses
function leaveMove() {
  S.r = null;
  for (const t of tasks) t.leave();
  B.hands = G.nudge = false;
  marks.up();
  spot.letgo();
}
// a survey begun for a person to drive: the truck stands first (its start is measured), then it is in their hands
function startByHand(st) {
  const sv = st.survey;
  if (sv?.state === "started" && B.stood !== sv.folder) Object.assign(B, { stood: sv.folder, startAt: now() + START_MS }); // whoever drives, from whatever screen, opened late too (frame)
  if (S.screen !== "map" || S.care || !B.hands || hands.want || st.survey?.state !== "started" || survey.job) return;
  if (st.mode === "STOPPED") { // a STOP came first: a press goes on
    B.hands = false;
    return;
  }
  hands.enter(st);
}
function beginMap(kind, more = {}) {
  const d = new Date();
  const name = newName(d);
  Object.assign(B, { hands: kind === "hand", handedAt: null, dismissed: madeOf(hub.status, null)?.folder ?? B.dismissed });
  survey.enter();
  survey.press(kind, nowState(), { fields: { name, title: (B.name ?? "").trim() || B.title || newTitle(d), ...more }, program: (st) => Boolean(st.survey?.folder?.startsWith(`${name}_`)) });
  B.name = null;
}
// on to what the map was made for
function openMap(map) {
  if (!map) return;
  ACT.move();
  marks.clear();
  const { folder, build, report_sha256 } = map;
  const dm = hub.status?.survey?.drive_map;
  if (!(onDrive(hub.status) && dm?.folder === folder && dm.build === build)) round.enter({ map: { folder, build, report_sha256 } });
}
const ACT = {
  itishere() { // the one that was drawn when the press began: another look may have drawn it elsewhere since
    const at = M.saw ?? M.maybe;
    if (at) itIs([...at], true);
  },
  putdown() { M.hand = true; },
  noputdown() { M.hand = false; },
  home() {
    S.care = false;
    if (S.screen !== "home") leaveDriving();
    leaveMove();
    S.screen = "home";
  },
  map() {
    S.care = false;
    leaveMove();
    S.screen = "map";
    Object.assign(B, { title: newTitle(new Date()), letGo: null });
    survey.enter();
  },
  auto() { beginMap("auto", { explore: true, finish: true }); },
  byhand() { beginMap("hand"); },
  surveyon() { survey.press("on", nowState()); },
  surveygo() { // the program stands ready, stopped before it began
    const alone = Boolean(session.state?.survey?.explorer);
    B.hands = !alone;
    survey.press(alone ? "auto" : "begin", nowState());
  },
  surveyhand() {
    const sv = session.state?.survey;
    B.hands = true;
    if (sv?.state !== "started") survey.press("begin", nowState());
    else hands.enter(nowState());
  },
  draw() {
    const sv = session.state?.survey;
    const folder = hub.status?.child && sv ? sv.folder : madeOf(hub.status, null)?.folder;
    leaveDriving();
    B.hands = false;
    if (folder) survey.press("draw", nowState(), { fields: { folder } });
  },
  dismiss() { B.dismissed = madeOf(hub.status, null)?.folder ?? null; },
  adopt() { openMap(madeOf(hub.status, null)); },
  use(b) { openMap(hub.status?.survey?.maps?.[Number(b.dataset.k)]); },
  letmap() { B.letGo = hub.status?.teleop_variant?.name ?? null; },
  unpress() {
    if (going.job?.given) return pressStop("console"); // handed over since the button was drawn
    for (const t of tasks) t.halt();
  },
  move() {
    S.care = false;
    S.screen = "move";
    Object.assign(M, { watched: false, anew: null });
    round.enter();
    oper.enter();
  },
  spot() {
    S.care = false;
    if (hands.want) leaveDriving();
    leaveMove();
    S.screen = "go";
    round.enter(); // it opens the map, and tells where the truck is when that is asked
    going.enter();
  },
  send() {
    if (!spot.place) return;
    const goalId = newGoalId(now());
    Object.assign(G, { sent: goalId, moved: false, nudge: false });
    going.press("go", nowState(), { fields: goalOf(spot.place), goalId, there: null });
  },
  sendthere() { if (going.job) going.job.there = nowState()?.goto?.snap?.pose ?? null; },
  respot() {
    ACT.unpress();
    spot.clear();
    Object.assign(G, { sent: null, moved: true });
  },
  spoton() {
    G.held = null;
    G.resume = { id: nowState()?.goto?.goal?.goal_id, until: now() + 3000 };
    watchGoal();
  },
  nudge() {
    G.nudge = true;
    hands.enter(nowState());
  },
  start() {
    measureKind(); // the places as they are at the press
    const walls = kind.fields();
    if (walls === null) return document.querySelector("[data-gap]")?.focus(); // the number the map does not show: its line says so
    kind.begun([marks.pallet, marks.drop]);
    round.press("start", nowState(), { fields: { pallet: marks.pallet, drop: marks.drop, ...walls } });
  },
  goon() {
    const r = hub.status?.round;
    const moved = (["drop_unreachable", "platform_unsure"].includes(r?.why_code) || r && dropTooHigh(r)) && marks.drop && String(marks.drop) !== String(r.drop);
    round.press("next", nowState(), { fields: moved ? { drop: marks.drop } : {} });
  },
  finish() {
    round.halt();
    said("그만하기", hub.send("round_stop"));
  },
  anew() {
    marks.clear();
    Object.assign(M, { anew: true, watched: false });
  },
  oldround() { M.anew = false; },
  plat() { Object.assign(P, { on: true, failed: false, spot: false, tap: null, camera: P.camera.busy ? P.camera : {} }); },
  platsee() { measurePlatform(); },
  async resee() { // the platform the round stands before, not seen where it is drawn: measured, and the place on it goes along
    const drop = marks.drop, on = drop && under(platforms.list, drop, BOX);
    if (!on) return void cameraSays("내릴 곳이 플랫폼 위에 있지 않습니다. 플랫폼 위로 끌어 옮기세요.");
    const was = { ...on }, p = await measurePlatform(was);
    if (!p) return;
    marks.set("drop", along(was, p, drop, BOX));
    cameraSays("카메라로 다시 쟀습니다. 내릴 곳도 잰 플랫폼에 맞춰 옮겼습니다.", false);
  },
  platround() { // the picked one, or the next one touched
    if (platforms.picked) goRound(null);
    else P.spot = true;
  },
  platnospot() { P.spot = false; },
  platstop() { said("그만하기", hub.send("round_stop")); },
  platdone() {
    P.on = false;
    platforms.pick(null);
    settleDrop();
  },
  platdel() {
    const p = platforms.picked;
    if (!p) return;
    platforms.remove();
    tellPlatform("플랫폼 지우기", "platform_del", { id: p.id });
  },
  unmark() { marks.clear(); },
  kind(b) { kind.choose(b.dataset.kind); },
  reopen() { round.reopen(); },
  relive() { // the round is ended first: the hub starts no program anew under a truck somebody holds
    if (!roundBusy()) { // sent to a place: a STOP ends that
      pressStop("console");
      S.r = { pid: hub.status?.child?.pid ?? null, at: now(), ended: true };
      return;
    }
    S.r = { pid: hub.status?.child?.pid ?? null, at: now(), ended: false };
    round.halt();
    said("다시 켜기", hub.send("round_stop")).then((x) => { if (!x.ok && x.why !== "round_none") S.r = null; }); // not heard: the button is still there
  },
  drive() {
    S.care = false;
    leaveMove();
    S.screen = "drive";
    if (selfDriving(nowState(), hub.status, session.realStatus)) hands.leave(); // its own card: the press that ends it is another
    else hands.enter(nowState());
  },
  takeover() {
    const st = nowState(); // a round goes on by itself once a STOP is lifted: it is ended with it
    const round = roundBusy() ? hub.send("round_stop") : null;
    hands.enter(st, { stopSent: Promise.all([session.stop("console").then(report), round]) });
  },
  resume() { hands.enter(nowState()); },
  roundinstead() { // the operating run's job is stopped first; the places marked stay
    pressStop("console");
    O.roundAt = now();
  },
  moveby(b) {
    const busy = holdsJob(runNow()) || oper.job !== null || roundBusy();
    if (busy) O.by = "move_by_busy";
    else said("옮기는 방법", hub.send("move_by", { by: b.dataset.by })).then((r) => { O.by = r.ok ? null : r.why; });
  },
  theme() { // the page's colours only: nothing is sent, nothing let go
    const root = document.documentElement;
    if (root.dataset.theme === "light") delete root.dataset.theme;
    else root.dataset.theme = "light";
    try {
      localStorage.setItem("page.theme", root.dataset.theme ?? "dark");
    } catch { /* this visit only */ }
    wearTheme();
  },
  care() { // out of the drive: its card is the only place that says the truck obeys the keys
    if (hands.want) ACT.home();
    for (const t of tasks) t.halt();
    B.hands = false;
    S.care = !S.care;
    O.by = null;
  },
  old(b) { // to the very part of the page before this one that the row names (js/arrive.js)
    if (S.screen === "drive") leaveDriving();
    location.href = `/old${b.dataset.at ? `#${b.dataset.at}` : ""}`;
  },
  "zoom-in"() { zoom(1.3); },
  "zoom-out"() { zoom(1 / 1.3); },
  fit() { Object.assign(S.view, { fitted: false, auto: true }); },
};
// the same presses while the operating run moves the pallets
const start = (more = {}) => {
  const { pallet, drop } = operateMarks();
  const st = runNow();
  if (pallet && drop) kind.begun([pallet, drop]);
  oper.press("start", st, { pallet, drop, high: drop && highUnder(drop), camera: true, narrow: kindNow() === "aisle", ...more, ...(st ? {} : { program: isOperating }) });
};
const newPlaces = () => {
  marks.clear();
  ran.ask();
};
const HAND = "by_hand"; // the press being dragged puts the truck on the made map
function itIs(pose, sure) { // sure: they saw where it is drawn, and how little fits there
  const what = S.shows?.lost?.what;
  if (!what || round.job?.pose) return; // said already, not answered yet
  M.hand = false;
  if (S.screen === "home") round.enter();
  round.press(what, nowState(), { pose, sure });
}
const ACT_OPERATE = {
  start: () => start(),
  start_clear: () => start({ forksClear: true }),
  elsewhere() { M.elsewhere = M.pickId; }, // none of the places drawn: it is set down by hand
  start_here: () => start({ here: true }), // the person says it stands where the map begins
  blind: () => start({ camera: false }),
  look: () => oper.press("look", runNow()),
  resume: () => oper.press("resume", runNow()),
  drop_there() {
    const st = runNow();
    const pose = st && dropOffer(st)?.pose;
    if (pose) oper.press("drop", st, { to: pose });
  },
  yes: () => answerRun("yes"),
  no: () => answerRun("no"),
  clear: () => ASK.clear(),
  reopen() {
    oper.enter();
    said("운용 모드", hub.send("mode", { to: "operating" })); // the same mode asked for again: started anew
  },
  anew: () => newPlaces(),
  unmark: () => newPlaces(),
  drop_shift() { if (byWalls.note?.to) marks.set("drop", byWalls.note.to); },
};
document.addEventListener("input", (e) => {
  if (e.target.id === "mapname-in") B.name = e.target.value;
  if (e.target.dataset?.gap) kind.type(e.target.dataset.gap, e.target.value === "" ? null : Number(e.target.value) / 100);
  if (e.target.dataset?.size && Number(e.target.value) > 0) keepPlatform(platforms.size(e.target.dataset.size, Number(e.target.value) / 100));
});
document.addEventListener("click", (e) => {
  const b = e.target.closest?.("[data-act]");
  if (!b) return;
  ((S.screen === "move" && !S.care && operates() && ACT_OPERATE[b.dataset.act]) || ACT[b.dataset.act])?.(b);
  b.blur();
  if (session.state && !linkDown()) hands.observe(session.state, session.hasLease);
  askNext();
  draw();
});
$("stop").addEventListener("pointerdown", (e) => { if (e.button === 0) pressStop("console"); });
$("stop").addEventListener("click", (e) => { if (e.detail === 0) pressStop("console"); }); // the keyboard's
addEventListener("pagehide", () => {
  leaveMove();
  leaveDriving();
});

// ------------------------------------------------------------------ the map under the hand
const map = $("map");
const ptr = new Map();
const at = (e) => { const r = map.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
function zoom(f, x = map.clientWidth / 2, y = map.clientHeight / 2) { if (S.view.fitted) zoomAt(S.view, map.clientWidth, map.clientHeight, x, y, f); }
const world = ([x, y]) => screenToWorld(S.view, map.clientWidth, map.clientHeight, x, y);
const truckAt = () => {
  const run = operatingNow(hub.status, session.realStatus);
  const p = otherMap(run, hub.status) ? null : run?.map?.pose;
  return session.state?.goto ? gotoPose(session.state.goto) : p ? [p.x_m, p.y_m, p.yaw_rad] : null;
};
const genNow = () => (session.state ?? runNow())?.control_gen;
map.addEventListener("pointerdown", (e) => {
  map.setPointerCapture(e.pointerId);
  const to = at(e);
  ptr.set(e.pointerId, to);
  M.down = M.aim = null;
  P.tap = null;
  if (ptr.size > 1) {
    platforms.letgo();
    spot.letgo();
    return marks.drop_new();
  }
  if (P.on && P.spot && e.button === 0 && S.view.fitted) return void Object.assign(P, { tap: to, tapGen: genNow() });
  if (P.on && scanning()) return; // the map is dragged: what stands there is the truck's to say
  if (P.on && e.button === 0 && S.view.fitted) return platforms.down(world(to), S.view.scale);
  if (S.screen === "map" || S.care || e.button !== 0 || !S.view.fitted) return;
  if (M.pick) Object.assign(M, { down: to, gen: genNow(), downId: M.pickId, on: S.screen });
  else if (S.screen === "go" && S.shows?.spot) spot.down(world(to), S.view.scale, to);
  else if (M.can && S.screen === "move") marks.down(world(to), { scale: S.view.scale, truck: truckAt(), only: M.can, offers: M.offers });
});
map.addEventListener("pointermove", (e) => {
  const was = ptr.get(e.pointerId);
  if (!was) return;
  const to = at(e);
  const far = M.down && Math.hypot(to[0] - M.down[0], to[1] - M.down[1]) > 10;
  const byHand = M.down && M.pickId !== null && M.pick?.length < 2; // no two places to tell apart: the truck may be set down where it is
  if (byHand) M.aim = far ? placeFromGesture(S.view, map.clientWidth, map.clientHeight, { x: M.down[0], y: M.down[1] }, { x: to[0], y: to[1] }) : null;
  else if (far) M.down = null; // the map is dragged
  if (P.tap && Math.hypot(to[0] - P.tap[0], to[1] - P.tap[1]) > 10) P.tap = null;
  if (byHand || M.down || P.tap) { /* not the map: a press on a place holds it still, or another place comes under it */ }
  else if (platforms.held && ptr.size === 1) platforms.move(world(to));
  else if (marks.held && ptr.size === 1) marks.move(world(to), S.view.scale);
  else if (spot.aims && ptr.size === 1) { /* it turns under the finger: below */ }
  else if (ptr.size === 1) panBy(S.view, to[0] - was[0], to[1] - was[1]);
  else {
    const other = [...ptr].find(([id]) => id !== e.pointerId)[1];
    zoom(Math.hypot(to[0] - other[0], to[1] - other[1]) / Math.max(20, Math.hypot(was[0] - other[0], was[1] - other[1])), ...other);
  }
  if (spot.held && ptr.size === 1) spot.move(world(to), to);
  ptr.set(e.pointerId, to);
});
for (const t of ["pointerup", "pointercancel"]) map.addEventListener(t, (e) => {
  ptr.delete(e.pointerId);
  marks.up();
  if (spot.held) {
    if (t === "pointerup" && S.screen === "go" && S.shows?.spot) {
      spot.up();
      G.moved = true;
    } else spot.letgo();
  }
  if (t === "pointerup" && P.tap && P.on && P.spot && P.tapGen === genNow()) goRound(world(P.tap));
  P.tap = null;
  keepPlatform(platforms.up());
  settleDrop();
  if (t === "pointerup" && M.down && M.pick && S.screen === M.on && !S.care && M.gen === genNow() && M.downId === M.pickId) { // where the truck is: on the release of a press that stayed, no STOP come under it
    const k = M.aim ? null : candidateHit(S.view, map.clientWidth, map.clientHeight, M.pick, { x: M.down[0], y: M.down[1] });
    const pose = M.aim ?? M.pick[k];
    if (pose && M.pickId === HAND) itIs(pose, false);
    else if (pose && M.pickId !== null) start({ pick: pose, pickId: M.pickId });
    else if (pose && S.screen === "drive") session.hasLease && ASK_MOVE.place({ pose }); // the control stays with the hands
    else if (pose) {
      if (S.screen === "home") round.enter();
      round.press(M.pickFor, nowState(), { pose });
    }
  }
  M.down = M.aim = null;
});
map.addEventListener("wheel", (e) => { e.preventDefault(); zoom(Math.exp(-e.deltaY * 0.0015), ...at(e)); }, { passive: false });

function onPicture(points) { // the newest scan's, as its map is
  const [x, y, a] = S.seen.fix;
  const [c, s] = [Math.cos(a), Math.sin(a)];
  return points.map((v, i) => (i % 2 ? y + points[i - 1] * s + v * c : x + v * c - points[i + 1] * s));
}
// the two places, where it comes back to and the way there: the round's own while it runs, else the marks
function movePicture(st) {
  const r = hub.status?.round;
  const live = r && !M.anew && (r.state === "running" || r.state === "stopping" || r.can?.next || (r.state === "done" && M.watched));
  const done = live ? r.done : [];
  return { offers: M.offers, pallet: live ? r.pallet : marks.pallet, drop: live && !M.can ? r.drop : marks.drop, home: live && r.state !== "done" && done.includes("goto") ? r.home : null,
    load: Boolean(live && r.carrying), down: done.includes("down"), edit: M.can ?? [], places: M.aim ? [M.aim] : M.pick, maybe: M.maybe, path: live ? gotoDrawing(st.goto, null)?.path ?? null : null };
}
// the place the truck is sent to: as marked, then where it is to stand and the way there; a goal of another page's too
function spotPicture(st) {
  const g = gotoDrawing(st?.goto, null);
  const has = st?.goto?.goal && (st.goto.goal.handed || going.job);
  return { edit: [], places: M.aim ? [M.aim] : M.pick, maybe: M.maybe, spot: S.screen === "go" && !st?.goto?.goal?.handed ? spot.place : null, target: has ? g?.target ?? null : null, path: has ? g?.path ?? null : null };
}
// a map just made, before it is opened: its picture from the hub
function madePicture(made) {
  const p = hub.status?.survey?.maps?.find((m) => m.folder === made.folder && m.build === made.build)?.picture;
  if (!p) return null;
  if (B.pic?.url !== p.url) {
    const pic = B.pic = { url: p.url, decl: p, bitmap: null };
    fetch(p.url).then((r) => r.blob()).then(createImageBitmap).then((b) => { pic.bitmap = b; }).catch(() => { if (B.pic === pic) B.pic = null; });
    S.view.fitted = false;
  }
  return B.pic?.bitmap ? B.pic : null;
}
// the operating run's map and place; before it is up the map that is in use, to mark places on
function drawOperate() {
  const run = operatingNow(hub.status, session.realStatus);
  const dm = hub.status?.survey?.drive_map;
  const other = otherMap(run ?? ran.shown(hub.status), hub.status);
  const has = run && !other ? displayState(run) : null;
  const own = has?.site_map ? siteMapToDraw(has.pose ? has : { ...has, pose: { frame: "map" } }, siteFetch.site, siteFetch.off) : null;
  const site = own ?? (dm?.ready && (!has?.site_map || has.site_map.map_id === dm.map_id) ? madePicture(dm) : null);
  const move = S.screen === "move" || run && holdsJob(run) ? operatePicture(other ? null : ran.shown(hub.status), { marks, keep: ran, edit: M.can ?? [], places: M.pick && M.aim ? [M.aim] : M.pick }) : null;
  if (move) move.offers = M.offers ?? move.offers;
  ofTheMap(site, own ? has.site_map.map_id : dm?.map_id ?? null);
  S.onMap = [[has?.pose && [has.pose.x_m, has.pose.y_m], 9], [move?.pallet, 1], [move?.drop, 1], ...(move?.offers?.places ?? []).map((p) => [p, 1])].filter(([p]) => p).map(([p, weight]) => [p[0], p[1], weight]);
  drawPageMap(map, { site, pose: site && !M.pick && has?.pose, chassis: S.chassis, move: site && move, platforms: site && flat(), rules: gapsDrawn(), held: ptr.size > 0 }, tok, S.view);
}
function drawMap() {
  const st = session.state;
  if (S.shows?.made ? false : S.screen === "move" && operates() ? !st?.goto : !st && operatingNow(hub.status, session.realStatus)) return drawOperate();
  if (S.shows?.made) {
    const site = madePicture(S.shows.made);
    ofTheMap(site, S.shows.made.map_id);
    return drawPageMap(map, { site, platforms: site && flat(), unseen: unseenOf(hub.status, S.shows.made), stood: stoodOf(hub.status, S.shows.made) }, tok, S.view);
  }
  if (S.shows?.picture && !st?.survey) return drawPageMap(map, { seen: S.seen }, tok, S.view);
  if (!st) { // the hub alone: the map in use, or what was seen last
    const dm = hub.status?.survey?.drive_map;
    const site = dm?.ready ? madePicture(dm) : null;
    return drawPageMap(map, site ? { site } : { seen: S.seen }, tok, S.view);
  } // the last picture stays under the veil
  if (st.view && st.view.gen !== S.viewGen) {
    if (S.viewGen !== null) S.view.fitted = false;
    S.viewGen = st.view.gen;
  }
  const site = st.goto ? driveSiteMap(st, siteFetch.site, siteFetch.off) : siteMapToDraw(st, siteFetch.site, siteFetch.off);
  const placed = st.goto ? gotoPose(st.goto) : null; // on a made map the truck is where the drive client found it
  if (!st.goto) glide.put(site ? [0, 0, 0] : S.seen.fix, now()); // on the growing picture; a site's map has the vehicle's own places
  const own = !st.goto && st.pose ? glide.at(now()) : null;
  if (own) S.stood = { at: now(), pose: { x_m: own[0], y_m: own[1], yaw_rad: own[2] } };
  // the vehicle tells no place for some half a second where it turns about: drawn where it was
  const kept = !st.goto && S.stood && now() - S.stood.at < 2000 ? S.stood.pose : null;
  const on = placed && S.placing ? glide.at(now()) ?? placed : placed;
  const pose = kept ?? (on ? { x_m: on[0], y_m: on[1], yaw_rad: on[2] } : null);
  const scan = !st.goto && S.scan && S.scan.frame === st.pose?.frame && viewGenMatches(S.scan.viewGen, st.view)
    && scanDrawable({ ageS: (now() - S.scan.at) / 1000 }) ? (site ? S.scan.points : onPicture(S.scan.points)) : null;
  const move = S.screen === "move" && operates() ? { ...operatePicture(null, { marks, keep: ran, edit: M.can ?? [] }), offers: M.offers } : S.screen === "move" || ["running", "stopping"].includes(hub.status?.round?.state) ? movePicture(st) : S.screen === "go" || st.goto?.goal?.handed ? spotPicture(st) : M.pick || M.maybe ? { places: M.aim ? [M.aim] : M.pick, maybe: M.maybe, edit: [] } : null;
  if (st.goto) ofTheMap(site, st.goto.map_id);
  S.onMap = [[pose && [pose.x_m, pose.y_m], 9], [move?.pallet, 1], [move?.drop, 1], [move?.home, 1], [move?.target ?? move?.spot?.at, 1], ...(move?.offers?.places ?? []).map((p) => [p, 1])].filter(([at]) => at).map(([at, weight]) => [at[0], at[1], weight]); // the truck before the marks
  drawPageMap(map, { site, seen: st.goto ? null : S.seen, scan, pose: M.pick ? null : pose, chassis: S.chassis, move, platforms: site && st.goto ? flat() : null, rules: gapsDrawn(), held: ptr.size > 0 }, tok, S.view);
}

// ------------------------------------------------------------------ the task column
let shown = "";
function draw() {
  const off = programOff();
  const st = off ? null : session.state;
  const down = !off && linkDown();
  if (!down) S.downAt = null;
  else S.downAt ??= now();
  if (!down && (st || runNow())) S.doingBefore = Boolean(selfDriving(st, hub.status, session.realStatus));
  if (S.screen === "move" && M.anew === null && hub.status?.round) M.anew = setAside(hub.status.round);
  const coming = hub.status?.switching || hub.status?.child && !hub.status.child.listening;
  S.startAt = coming ? S.startAt ?? now() : null;
  S.findAt = st?.goto && !gotoPose(st.goto) && !placesOf(st) ? S.findAt ?? now() : null;
  G.lacks = st && !st.goto ? G.lacks ?? now() : null;
  const offers = S.screen !== "move" ? null : operates() ? ran.offers(hub.status) : roundOffers(hub.status?.round);
  // nothing of the floor before a place it does not put down at (the operating run: on the floor alone)
  const [byRun, to] = [operates(), standing(marks.drop, mostHigh().put)];
  measureKind();
  const kinds = S.screen === "move" ? kindView(kindNow(), { run: byRun, aisle: kind.value("aisle") }) : "";
  const front = S.screen === "move" && kindNow() === "wide" && (byRun ? to?.on === null : served(to)) ? frontNotes(groundOf(P.site, st?.goto?.zone), marks.drop, byRun ? FRONT.near : FRONT.round) : [];
  if (S.screen === "move" && !byRun && kindNow() === "wide") front.push(...platformNote(platforms.list, marks.drop, BOX)); // a platform's own drop says nothing of it
  const walls = operates() && kindNow() === "wide" && to?.on === null && !oper.job && !marks.held ? wallsNear() : null;
  const seen0 = { starting: coming ? now() - S.startAt : null, finding: S.findAt === null ? null : now() - S.findAt, screen: S.screen, byHand: M.hand, hands, st, hub: hub.status, real: session.realStatus, link: { down: down || (!st && !session.benchState && !session.realStatus && !hub.status), since: S.downAt, ever: S.ever && !hub.status?.switching && now() - (S.childAt ?? -Infinity) > CHILD_MS },
    now: now(), hasLease: session.hasLease, clientId, doingBefore: S.doingBefore, map: { ...B, task: survey, name: B.title, handsOn: B.hands },
    move: { relives: S.r !== null, task: round, marks, offers, placed: Boolean(st?.goto && gotoPose(st.goto)), watched: M.watched && !scanning(), anew: M.anew,
      high: goes(standing(hub.status?.round?.pallet, mostHigh().pick)),
      resaw: P.camera, raised: { pallet: standing(marks.pallet, mostHigh().pick), drop: standing(marks.drop, mostHigh().put) }, front, kinds },
    spot: { task: going, tells: round, place: spot.place, sent: G.sent, moved: G.moved, nudging: G.nudge, lacks: G.lacks === null ? 0 : now() - G.lacks, relives: S.r !== null },
    oper: operates() ? { st: ran.shown(hub.status), live: runNow() !== null, task: oper, marks: operateMarks(), kinds, offers, walls, anew: ran.anew, elsewhere: M.elsewhere !== null && M.elsewhere === startPlaces(runNow())?.id,
      notes: [...limitsOf({ pallet: marks.pallet, drop: marks.drop, platforms: platforms.list, hub: hub.status, most: mostHigh().put }), ...front] } : null };
  const seen1 = pageView(seen0);
  // nothing can be marked where no map is drawn
  S.blankAt = S.screen === "move" && Array.isArray(seen1.marks) && seen1.marks.length === 2 && (operates() ? oper : round).job === null && !P.site ? S.blankAt ?? now() : null;
  const card0 = S.blankAt !== null && now() - S.blankAt > 4000 ? BLANK : seen1;
  // drawn on where the pallets are marked and on a map just made; not while the truck is at work, nor over what must be read
  const drawable = P.site && P.id && !S.care && !card0.gone && (S.screen === "move" ? scanning() && !operates() || (st?.goto || operates()) && Array.isArray(card0.marks) && card0.marks.length === 2 : card0.made?.drivable);
  if (!drawable) P.on = false;
  watchScan();
  if (scanning() && overScan(card0)) P.on = false;
  $("tool").hidden = P.on || !drawable;
  const v = P.on ? { ...STILL, ...platformView(platforms.picked, { max: mostHigh().pick, put: mostHigh().put, count: platforms.list.length, failed: P.failed, camera: operates() || !hub.status?.round ? null : { ...P.camera, at: hub.status.round.measuring }, scan: operates() || !hub.status?.round ? null : { ...hub.status.round.scan, spot: P.spot, press: heldScan(session.state?.goto?.goal) } }), made: card0.made } : P.failed && drawable ? { ...card0, mid: LOST + (card0.mid ?? "") } : card0;
  const r = hub.status?.round;
  if (["running", "stopping"].includes(r?.state) && !M.watched) { // from here on its places are the round's own
    Object.assign(M, { watched: S.screen === "move", anew: false });
    marks.clear();
  }
  if (v.marks?.length === 1 && marks.drop === null) for (const k of ["pallet", "drop"]) marks.set(k, r[k]);
  if (r?.state === "running" && !P.on) P.camera = {}; // gone on with: what it measured before is said no more
  Object.assign(M, { can: v.marks ?? null, offers: v.marks?.length === 2 ? offered(offers, operates() ? operateMarks() : marks) : null, pick: v.choice ?? (v.pick && round.job === null ? placesOf(st) : null), pickFor: v.pick === "here" ? "place" : v.pick,
    pickId: v.choice ? startPlaces(runNow())?.id ?? null : null, maybe: v.lost && !v.lost.hand ? v.lost.at : null });
  if (v.lost?.hand) Object.assign(M, { pick: [], pickId: HAND });
  if (!v.lost) M.hand = false;
  const left = countdown((st?.armed ? waitWords(st.why)?.left : null) ?? readyIn(st));
  S.wait = v.wait?.left ? { part: Math.max(v.wait.part, S.wait?.part ?? 0) } : null;
  const card = `<h2>${v.title}</h2>${v.text ? `<p>${v.text}</p>` : ""}${v.mid ?? ""}`;
  S.shows = v;
  const press = (v.go ? `<button class="go${v.go.moves ? " moves" : ""}" type="button" data-act="${v.go.act}">${v.go.label}</button>` : "")
    + (v.side ?? []).map(([act, label]) => `<button class="plain" type="button" data-act="${act}">${label}</button>`).join("");
  const inHand = (held.joy ?? held.fork) !== null && v.driving && S.heldOn === v.title; // the words round a held stick wait: a new card would let it go
  if (shown !== card + press && !inHand) {
    S.heldOn = v.driving ? v.title : null;
    shown = card + press;
    dropJoy();
    dropFork();
    $("card").innerHTML = card;
    if (B.name !== null && $("mapname-in")) $("mapname-in").value = B.name;
    $("press").innerHTML = press;
  }
  for (const e of document.querySelectorAll("[data-size]")) { // not under the person typing
    const cm = Math.round((platforms.picked?.[e.dataset.size] ?? 0) * 100);
    if (e !== document.activeElement && Number(e.value) !== cm) e.value = cm;
  }
  for (const e of document.querySelectorAll("[data-gap]")) {
    const m = kind.value(e.dataset.gap), shows = m === null ? "" : `${Math.round(m * 100)}`;
    if (e !== document.activeElement && e.value !== shows) e.value = shows;
  }
  $("tape").dataset.tone = v.tone;
  if ($("tapeword").textContent !== v.word) $("tapeword").textContent = v.word;
  $("stop").toggleAttribute("data-far", Boolean(v.far));
  $("stopnote").textContent = v.far ?? "Esc 키도 됩니다";
  $("stopnote").className = v.far ? "" : "key";
  $("veil").hidden = !v.gone;
  $("link").toggleAttribute("data-bad", Boolean(v.gone));
  $("link").lastElementChild.textContent = v.gone ? "끊김" : v.far ? "잇는 중" : "연결됨";
  const bat = batteryWords((st ?? runNow())?.battery, S.low);
  S.low = Boolean(bat?.low);
  $("bat").hidden = bat === null;
  $("bat").toggleAttribute("data-bad", S.low);
  if (bat) $("bat").lastElementChild.textContent = bat.text;
  $("back").hidden = S.screen === "home" && !S.care;
  $("where").textContent = S.care ? "정비" : { home: "지게차", drive: "운전하기", map: "지도 만들기", go: "한 곳으로 보내기", move: "팔레트 옮기기" }[S.screen];
  const dm = hub.status?.survey?.drive_map;
  const used = (st?.goto || S.screen === "move" && operates()) && dm ? hub.status.survey.maps?.find((m) => m.folder === dm.folder && m.build === dm.build) : null;
  $("mapname").textContent = used ? `지도: ${titleOf(used)}` : "";
  if (S.camera.bitmap && cameraExpired(S.camera, now())) dropCamera();
  if (S.screen === "move" && !S.care && v.running && r?.state === "running") askRoundPicture();
  $("cam").hidden = !(S.camera.bitmap && (v.driving || v.running) && !S.care);
  if (!$("cam").hidden && S.view.fitted) cornerOfPicture();
  $("care").hidden = !S.care;
  if (S.care) drawCare(st);
  // the parts of a card that change by themselves
  const set = (k, text) => document.querySelectorAll(`[data-live="${k}"]`).forEach((e) => { if (e.textContent !== text) e.textContent = text; });
  const lift = liftControls(st);
  if (r?.stage !== S.step?.stage || !["running", "stopping"].includes(r?.state)) S.step = { stage: r?.stage, at: now() };
  if (Number.isFinite(r?.stage_s) && r !== S.step.of) Object.assign(S.step, { of: r, at: now() - r.stage_s * 1000 }); // the hub's own clock, once a status
  set("kind", kind.says());
  set("took", tookWords((now() - S.step.at) / 1000));
  set("gone", S.downAt === null ? "" : `${Math.floor((now() - S.downAt) / 1000)}초`);
  set("finding", S.findAt === null ? "" : `${Math.floor((now() - S.findAt) / 1000)}초째 찾고 있습니다.`);
  const where = S.screen === "drive" && !S.doingBefore ? placeNote(seen0) : null;
  set("place", where ? `${where.title}${/[?]$/.test(where.title) ? "" : "."} ${where.still ?? where.text}` : "");
  set("way", onTheWay(st));
  set("left", leftWords(st));
  set("starting", S.startAt === null ? "" : `${Math.floor((now() - S.startAt) / 1000)}초 지났습니다.`);
  set("wake", inWords(left));
  set("speed", Number.isFinite(st?.rear_axle_speed_mps) ? `지금 초속 ${Math.abs(st.rear_axle_speed_mps).toFixed(1)} m 입니다.` : "");
  if (st?.survey && now() - (S.areaAt ?? 0) > 1000) Object.assign(S, { areaAt: now(), seenM2: S.seen.seenM2 });
  const mins = (ms) => (ms < 60000 ? `${Math.floor(ms / 1000)}초` : `${Math.floor(ms / 60000)}분 ${Math.floor(ms / 1000) % 60}초`);
  set("seen", S.madeIn ? `${mins(now() - S.madeIn)} 지났고, 바닥을 ${Math.round(S.seenM2 ?? 0)} m² 봤습니다.` : "");
  const began = hub.status?.survey?.build?.started;
  set("built", Number.isFinite(began) && Date.now() / 1000 >= began ? `${mins(Date.now() - began * 1000)} 지났습니다.` : "");
  set("forknote", v.driving ? forkWords(st) : "");
  set("lift", forkHeight(st));
  document.querySelectorAll('[data-live="ready"]').forEach((e) => { e.style.width = `${Math.round((S.wait?.part ?? 0) * 100)}%`; });
  document.querySelectorAll("[data-fork]").forEach((b) => b.classList.toggle("off", Boolean(v.driving) && !(b.dataset.fork === "1" ? lift.up : lift.down) && held.fork === null));
}

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
// each opens the page before this one at its own part (js/arrive.js)
const CARE = [["parts", "부품 켜고 끄기", "바퀴, 방향, 포크, 라이다의 지금 상태와 출력 한계"], ["health", "고장과 경고", "지금 난 고장과 까닭"],
  ["bench", "부품 하나씩 돌려 보기", "켜진 화면 위쪽에서 [벤치]를 누릅니다"], ["flash", "보드 프로그램 굽기", "목록, 굽기, 다시 시도"]];
let careShown = "";
const MOVE_BY = [["round", "한 바퀴", "팔레트 하나를 옮기고 처음 자리로 돌아옵니다. 콘솔을 켜면 늘 이것입니다."], ["operating", "운용 모드", "카메라로 확인하며 옮깁니다. 등록한 지도에서, 바닥에 있는 팔레트만 됩니다."]];
const NO_CHANGE = { move_by_busy: "팔레트를 옮기는 중에는 바꿀 수 없습니다. 끝나거나 STOP 으로 멈춘 뒤 다시 누르세요.", switching: "차의 프로그램이 바뀌는 중입니다. 조금 뒤 다시 누르세요." };
// which of the two [팔레트 옮기기] uses: always there; one that cannot be chosen says why
function moveBy() {
  const { status } = hub;
  const by_ = status?.move_by ?? null;
  const why = !status ? "차와 이어지면 고를 수 있습니다." : !status.modes?.includes("operating") ? "운용 모드는 지금 고를 수 없습니다. 콘솔이 운용 모드 없이 켜져 있습니다. 차에 운용 모드가 설치돼 있는지 보고 콘솔을 다시 켜세요." : "";
  const can = (by) => Boolean(status) && (by === "round" || !why);
  return `<h3>팔레트 옮기는 방법</h3><div class="maps ways">${MOVE_BY.map(([by, name, say]) => `<button class="mapitem way" type="button" data-act="moveby" data-by="${by}" aria-pressed="${by === by_}"${can(by) ? "" : " disabled"}><span><b>${name}</b><small>${say}</small></span></button>`).join("")}</div>${
    why || O.by ? `<p class="note">${why || (NO_CHANGE[O.by] ?? "바꾸지 못했습니다. 조금 뒤 다시 누르세요.")}</p>` : ""}`;
}
function drawCare(st) {
  const time = (d) => [d.getHours(), d.getMinutes(), d.getSeconds()].map((n) => String(n).padStart(2, "0")).join(":");
  const html = `<h2>정비</h2>${moveBy()}<h3>고치기와 시험</h3><p class="note">누르면 예전 화면의 그 자리가 열립니다. 돌아올 때는 거기서 [새 화면으로]를 누릅니다.</p>
    <div class="maps ways">${CARE.map(([at, name, say]) => {
    const not = at === "bench" && !hub.status?.modes?.includes("bench") || at === "flash" && !hub.status?.flash; // the hub has none of it
    return `<button class="mapitem way" type="button" data-act="old" data-at="${at}"${not ? " disabled" : ""}><span><b>${name}</b><small>${!not ? say : hub.status ? "이 차의 콘솔에 들어 있지 않습니다" : "차와 이어지면 열 수 있습니다"}</small></span></button>`;
  }).join("")}</div>
    <p><button class="link" type="button" data-act="old">예전 화면 전체 보기</button></p>
    <h3>차가 보낸 말</h3><table class="said">${S.said.map((x) => `<tr><th>${time(x.at)}</th><td>${esc(x.text)}</td></tr>`).join("") || "<tr><td>아직 없습니다.</td></tr>"}</table>`;
  if (html !== careShown) $("care").innerHTML = careShown = html;
}

// ------------------------------------------------------------------ loops
const gap = createSendGapMeter({ windowMs: 10000, warnMs: 200 });
let sentAt = 0;
function frame(t) {
  requestAnimationFrame(frame); // first: a throw below must not end the stream
  inputs.setPage(live());
  inputs.setPad(readPad());
  const st = session.state;
  const read = inputs.read();
  if (held.joy === null) showStick(hands.go && session.armed ? read : null);
  const r = hands.go && now() >= (B.startAt ?? 0) ? read : { ...read, active: false, speedRatio: 0, curvatureRatio: 0, liftDir: 0 };
  if (!session.armed) gap.reset();
  else if (st?.mode === "TELEOP" && session.hasLease && hands.want && t - sentAt >= TELEOP_MIN_INTERVAL_MS) {
    const cmd = session.teleopCommand({ mode: "direct", deadman: r.active, driveInputReleased: releasedField(st, read.driveReleased),
      liftInputReleased: releasedField(st, read.liftReleased), speedRatio: r.speedRatio, curvatureRatio: r.curvatureRatio, liftDir: r.liftDir,
      frameId: null, client: pageReport(document.visibilityState, document.hasFocus(), gap.pending(t)) });
    if (cmd) {
      send(cmd);
      sentAt = t;
      gap.onSend(t);
    }
  }
  if (!S.care) safeCall(drawMap);
}
setInterval(() => session.pump(), 100);
setInterval(watchGoal, 250);
setInterval(() => {
  inputs.setPage(live());
  askNext();
  if (live()) S.leftAt = null;
  else S.leftAt ??= now();
  if (S.leftAt !== null && now() - S.leftAt > LET_GO_MS && session.hasLease && !session.armed && oper.job === null && !holdsJob(ran.shown(hub.status))) session.request("lease_release");
  draw();
}, 100);
connectControl();
connectMedia();
requestAnimationFrame(frame);
window.pageStarted = true; // page.html's own watch on this code ends
if (new URLSearchParams(location.search).has("test")) window.page = { S, M, glide, session, hands, hub, round, survey, B, marks, drivable, P, platforms, oper, ran, going, spot, G };
