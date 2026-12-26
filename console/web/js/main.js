// Wiring: connections, inputs, the per-animation-frame teleop loop and rendering.
// The vehicle judges every command; this page only reports what it read and shows state.

import { arrive } from "./arrive.js";
import { drawCamera } from "./camera.js";
import { cameraExpired, cameraTakenAt } from "./camerafresh.js";
import { depthAccepts, depthLegend, emptyDepth } from "./depthview.js";
import { createFrameTracker } from "./frames.js";
import { chooseClientId, createTeleopGate, shouldReclaim, videoReady } from "./gate.js";
import { createInputs, hiddenEdge, padSnapshot } from "./inputs.js";
import { bindHold } from "./hold.js";
import { offRequest, releasedField } from "./parts.js";
import { surveyRequest } from "./survey.js";
import { drawMap, fitCanvas, palletAt } from "./map.js";
import { safeCall } from "./gridimage.js";
import { driveSiteMap, fetchSiteBitmap, SiteMapFetcher, siteMapToDraw, viewGenMatches } from "./sitemap.js";
import { createMapView, panBy, zoomAt, zoomPercent } from "./mapview.js";
import { decodeScan, parseFrame } from "./media.js";
import { API, createSession } from "./protocol.js";
import { createQueueWire } from "./queuewire.js";
import { AlarmBook, healthRows, queueStopText } from "./health.js";
import { log, render, renderPallets, renderTemplates, renderWizard } from "./ui.js";
import { controlProfile, disarmAsked, escapeRequest, frameAgreement, rejectText, scanDrawable, sessionChanges, staleness, stopIsRefused } from "./profile.js";
import { blockReason, nextAllowed, selectable, templatesFor } from "./wizard.js";
import { ConfirmGate, ResultsBook, standbyText } from "./results.js";
import { bayCheckKey, candidateAt, pickKey, placeActions, placeFromDrag, placeKey, previewKey, relocActions, relocOf } from "./reloc.js";
import { createSendGapMeter, pageReport } from "./sendgap.js";
import { bindRealPanel, renderRealPanel } from "./realpanel_dom.js";
import { caseAViewFor } from "./realpanel.js";
import { displayState, placementOf } from "./placement.js";
import { bindPlacement } from "./placement_dom.js";
import { bindGoto, drawGoto } from "./goto_dom.js";
import { gotoDriving } from "./goto.js";
import { bindOperatorWait } from "./operatorwait.js";
import { drawPlacement } from "./placement_draw.js";
import { createBenchController } from "./bench.js";
import { noteLeaseButton, renderBench, syncBench } from "./bench_dom.js";
import { hubGate, startHub } from "./hub_dom.js";
import { createHandBack } from "./handback.js";

const TELEOP_MIN_INTERVAL_MS = 33; // ~30 Hz cap: a fast display must not flood ticks
// R2-3 (b): a teleop is good for 0.30 s from the tick it echoes -- about 0.2 s from this page's send. Past that the MCU
// stops the truck and a profile trial is void. The page shows its recent send gaps and warns when covered.
const SEND_GAP_WARN_MS = 200;
const sendGap = createSendGapMeter({ windowMs: 10000, warnMs: SEND_GAP_WARN_MS });
let sendGapShownAt = 0;
let pageHiddenLogged = false;

function pageCovered() {
  return document.visibilityState !== "visible" || !document.hasFocus();
}

function updateCoverWarning() {
  const covered = m.session.armed && pageCovered();
  $("tele-hidden").hidden = !covered;
  if (covered && !pageHiddenLogged) {
    pageHiddenLogged = true;
    log("화면이 가려짐 · 이 탭이 앞에 있어야 텔레옵이 이어집니다(가려지면 시행 무효)", "warn");
  }
  if (!covered) pageHiddenLogged = false;
}

function showSendGap(now) {
  if (now - sendGapShownAt < 250) return;
  sendGapShownAt = now;
  const st = sendGap.stats(now);
  const el = $("tele-gap");
  el.textContent = st.count === 0 ? "송신 간격 —"
    : `송신 간격 p99 ${Math.round(st.p99_ms)} ms · 최대 ${Math.round(st.max_ms)} ms (10 s)`;
  el.classList.toggle("warn", st.warn);
}
const $ = (id) => document.getElementById(id);

function randomId() {
  return crypto.randomUUID ? crypto.randomUUID() : `${Date.now()}-${Math.random().toString(16).slice(2)}`;
}

// One unpredictable id per tab, kept across reloads so a refresh can reclaim the lease
// inside the vehicle's grace period (contract 2); a window opened from this tab gets
// its own id (gate.chooseClientId). Storage may be unavailable.
function tabClientId() {
  let stored = null;
  try {
    stored = sessionStorage.getItem("console.client_id");
  } catch {
    stored = null;
  }
  const { id, windowName } = chooseClientId({ stored, windowName: window.name, newId: randomId });
  window.name = windowName;
  try {
    sessionStorage.setItem("console.client_id", id);
  } catch {
    /* storage unavailable: the id lives for this page only */
  }
  return id;
}

function storedFlag(key) {
  try {
    return sessionStorage.getItem(key) === "1";
  } catch {
    return false;
  }
}

// teleop console (e) design 5: the old direct-view confirmation's keys, cleared once so nothing is left behind
try {
  sessionStorage.removeItem("console.need_direct_confirm");
  sessionStorage.removeItem("console.video_used");
} catch {
  /* storage unavailable */
}

function storeFlag(key, on) {
  try {
    if (on) sessionStorage.setItem(key, "1");
    else sessionStorage.removeItem(key);
  } catch {
    /* storage unavailable */
  }
}

const m = {
  results: new ResultsBook(), // plan D13
  confirm: new ConfirmGate(),
  sessionNote: null,
  standbyNote: null, // the supervisor's standby between runners (contract 6), cleared by a welcome
  sessionEnding: null,
  session: null,
  link: { up: false, tickGapMs: null, lastTickAt: null, mediaUp: false },
  welcomeAt: null, // status panel plan D2: when this control connection's welcome came (only what follows counts)
  gridWithdrawn: null, // the reason of a withdrawn grid
  standby: null, // the standby's own answer (contract 6), beside its note
  grid: null,
  scan: null, // {frame, points, at, approx, viewGen}
  // teleop console (c): the survey map fetched once per map_id; its own off switch (not mapOff)
  siteFetch: new SiteMapFetcher(fetchSiteBitmap, (reason) => {
    m.siteMapOff = reason;
    log(`현장 지도 표시 꺼짐: ${reason} — 국소 지도와 조종은 그대로`, "warn");
  }),
  siteMapOff: null,
  lastViewGen: null,
  mediaEpoch: null,
  frameNote: null,
  chassis: null,
  realAt: null, // when the newest real_status came
  cameraModel: null,
  camera: { bitmap: null, frameId: null, lastAt: null },
  depthDecl: null, // teleop console (d): the welcome's camera_depth declaration, null when not given
  depth: emptyDepth(),
  teleop: { gate: createTeleopGate(), lastSentAt: 0, lastRead: null },
  padStopHeld: false,
  cache: { phaseKey: "", targetsRev: null, loadKey: "" },
  dropUntil: 0,
  view: createMapView(),
  layers: { grid: true, lidar: true, plan: true, sweep: true },
  wz: { open: false, step: 1, template: null, query: "", confirmed: null, note: "" },
  stateAt: null,
  linkWelcome: null, // welcome of the control connection open now; null while reconnecting
};
const tok = {};
function readTokens() {
  const cs = getComputedStyle(document.documentElement);
  for (const k of ["map-bg", "map-grid", "map-free", "obst", "lidar", "accent", "warn", "ok", "crit", "robot", "robot-ink", "dest", "teleop", "fg", "muted", "panel", "line-2", "road", "road-in", "node", "station", "station-fill"]) {
    tok[k] = cs.getPropertyValue(`--${k}`).trim();
  }
  tok.font = getComputedStyle(document.body).fontFamily;
}

let control = null;
function send(msg) {
  if (control && control.readyState === WebSocket.OPEN) control.send(JSON.stringify(msg));
}

// The camera counts as on screen only while at least half of it is inside the viewport
// (IntersectionObserver also reports a collapsed window or a hidden view as outside) and
// the tab is shown. Video teleop relies on this: the vehicle sees the displayed frame age.
let camOnScreen = false;
new IntersectionObserver(
  (entries) => {
    for (const e of entries) {
      const was = camOnScreen;
      camOnScreen = e.isIntersecting && e.intersectionRatio >= 0.5;
      if (was && !camOnScreen) cameraLeftScreen();
    }
  },
  { threshold: [0, 0.5, 1] },
).observe(document.getElementById("cam"));
const cameraVisible = () => camOnScreen && !document.hidden;
// video teleop must not go on with the camera off screen: ask the vehicle to disarm now
// (the displayed frame also stops advancing, so the vehicle would expire it anyway)
function cameraLeftScreen() {
  frames.hidden(); // design 6: no frame counts as watched until one is drawn on screen again
  videoLostNow("카메라가 화면에서 사라짐");
}
// Teleop console (e) design 6 (Codex plan r2 P1-2, r3 P1-2): video lost while armed, or with an arm in flight, zeroes
// every command, video and direct, and asks for the disarm -- again while an arm stands (a refused disarm, an arm
// answered late) -- until the operator presses ARM again. A state from before the loss never lifts it.
// the picture is gone (the vehicle turned the camera display off, or no new picture came): nothing counts as watched
function cameraWithdrawn(why, final = false) {
  m.cameraGen = (m.cameraGen ?? 0) + 1; // a decode begun before this is dropped when it ends (Codex impl r1 P2-7)
  if (final) m.cameraOff = true; // the vehicle's display_off is for the session: no later picture (r2 P2-4)
  m.camera.bitmap?.close?.();
  m.camera = { ...m.camera, bitmap: null };
  frames.hidden();
  videoLostNow(why);
}
const SILENT_MS = 500; // the vehicle's ticks come every 50 ms
function videoLostNow(why) {
  if (!m.teleop.gate.videoLost()) return;
  m.teleop.mustDisarm = true;
  m.teleop.byVideo = true; // a drive that goes on by itself (handback.js) goes on with the picture, not without it
  // inputs held through the loss never drive after the next ARM (r2 P2-1, r3 P2-2); a picture lost because the whole
  // connection stood is no loss of its own: the drive goes on with the lever as it is, once the picture is back
  if (!(performance.now() - (m.link.lastTickAt ?? 0) > SILENT_MS)) inputs.latch("video_lost");
  if (m.session.armed && m.session.hasLease) pageDisarm(why);
  else log(`영상 조종 해제 · ${why}`, "warn");
}
function currentVideoReady() {
  return videoReady({ capabilities: m.linkWelcome?.capabilities, cameraVisible: cameraVisible(),
                      displayedFrameId: frames.displayedFrameId });
}
const frames = createFrameTracker({ raf: (cb) => requestAnimationFrame(cb), visible: cameraVisible });
const clientId = tabClientId();
// the vehicle no longer knows this connection's request token (persistent console plan D7): a new connection gets
// a new one (the close handler reconnects)
m.session = createSession({ clientId, send, now: () => performance.now(), newId: randomId,
  onStaleToken: () => control?.close() });
// console hub PR-2: the mode bar, only when the page is served through the hub (its /hub/status answers)
startHub({ clientId, leaseId: () => m.session.generations.lease_id, log, onEntered: openEnteredView })
  .then((hub) => { m.hub = hub; }); // the survey card's [지도 만들기] is the hub's request (PR-E)

// a bench switch this page asked: open the bench screen once it is mounted, the operator's own path to it, so its
// free-lease take runs (Codex PR-2 r1 P2-4) -- only while no later switch began (r2 P2-1); given up after a minute
function openEnteredView(mode, current) {
  if (mode !== "bench") return;
  const since = Date.now();
  const tick = () => {
    if (!current()) return;
    const rail = document.getElementById("bn-rail");
    if (rail) rail.click();
    else if (Date.now() - since < 60_000) setTimeout(tick, 250);
  };
  tick();
}
// mission queue plan D7: the queue in this tab's sessionStorage, the saved transports in localStorage (either may be
// unavailable: the queue then says it is not stored)
const storage = (name) => {
  try {
    return window[name];
  } catch {
    return null;
  }
};
m.queue = createQueueWire({ session: m.session, tabStore: storage("sessionStorage"), sharedStore: storage("localStorage"),
  clientId, nowMs: () => performance.now(), nowUnix: () => Date.now() / 1000, newId: randomId });
// status panel plan D3: the alarm book, kept in this tab's sessionStorage once the vehicle is known
m.alarms = new AlarmBook();
m.health = { rows: [], key: null, saved: -1 };
try {
  if (shouldReclaim(sessionStorage.getItem("console.held_lease"), clientId)) m.session.expectReclaim();
} catch {
  /* storage unavailable */
}

// the bench console (docs/plans/2026-11-27-bench-console.md 4.1): its screen exists only on a bench welcome
m.bench = createBenchController({ session: m.session, now: () => performance.now() });
// the bench page's own lease take: one request, resent by the shared loop at most until LEASE_ASK_MS, then dropped
// (never left pending into a reconnect or after another console took it: Codex auto-lease r2 P2-1)
const LEASE_ASK_MS = 1500;
let benchLeaseSeq = 0;
let leaseAskId = null; // the one lease request out, the page's own or the button's (Codex auto-lease r3 P2-2)
const forgetLeaseAsk = () => {
  if (leaseAskId !== null) m.session.forget(leaseAskId); // never resent into a new connection (r3 P2-1)
  leaseAskId = null;
};
const askLease = () => {
  if (leaseAskId !== null) return Promise.resolve(); // one at a time: the other path's request is the ask
  const id = `lease-${Date.now()}-${++benchLeaseSeq}`;
  leaseAskId = id;
  const answered = m.session.request("lease_request", {}, { requestId: id }).then(report);
  const cut = new Promise((resolve) => setTimeout(resolve, LEASE_ASK_MS));
  return Promise.race([answered, cut]).then(() => {
    if (leaseAskId === id) forgetLeaseAsk();
  });
};
const benchLease = askLease;

// hand driving after a short silence: this page asks for the truck again (handback.js); nothing the operator presses
m.handBack = createHandBack({ clientId, store: storage("sessionStorage") });
function handBackStep(st) {
  const picture = !m.teleop.byVideo || currentVideoReady();
  const step = m.handBack.step(st, performance.now(), { hasLease: m.session.hasLease, picture,
    live: Boolean(teleShown) && document.visibilityState === "visible" && document.hasFocus() }, (what) => {
    if (what === "lease") return m.session.leaseAsk ?? askLease();
    if (what === "teleop") return req("mode_request", { to: "TELEOP" });
    if (m.teleop.byVideo) m.teleop.gate.setMode("video", true);
    m.teleop.byVideo = false;
    m.teleop.mustDisarm = false; // as the button's: only a release after this undoes the arm
    return req("arm");
  });
  if (step === "lease") log("연결이 돌아와 조종 권한을 되찾습니다");
}
$("why-go").addEventListener("pointerdown", (e) => {
  if (e.button === 0) m.handBack.press(m.session.state);
});
$("why-go").addEventListener("click", (e) => {
  if (e.detail === 0) m.handBack.press(m.session.state); // the keyboard's activation
});
const benchHooks = () => ({ showView, pressStop, rejectText, requestLease: benchLease });

m.session.subscribe((msg) => {
  m.bench.onMessage(msg);
  if (msg.t === "welcome") {
    m.bench.onWelcome(msg);
    syncBench(m, benchHooks());
    if (msg.session_epoch !== m.mediaEpoch) {
      // a new vehicle session: nothing of the old one stays on screen
      m.grid = null;
      m.scan = null;
      m.gridWithdrawn = null;
      m.siteFetch.reset(); // a new session declares its own map (or none)
      m.placement.reset();
      m.siteMapOff = null;
      m.lastViewGen = null;
      m.mediaEpoch = msg.session_epoch;
      m.cameraOff = false; // the vehicle's display_off was for its own session (Codex impl r3 P2-3)
      m.cache.targetsRev = null; // the same revision number in a new session is a new list
      $("pallet-list").innerHTML = "";
      $("dest").innerHTML = "";
    }
    m.results.welcome(msg.session_epoch); // plan D13: the results seq starts again in a new session
    m.welcomeAt = performance.now();
    m.handBack.reconnected();
    m.standby = null;
    if (m.health.key === null && typeof msg.vehicle_id === "string") {
      m.health.key = `console.alarms.${msg.vehicle_id}.${clientId}`;
      try {
        m.alarms = AlarmBook.fromStorage(JSON.parse(sessionStorage.getItem(m.health.key) ?? "null"), Date.now() / 1000);
      } catch {
        m.alarms = new AlarmBook();
      }
    }
    m.queue.onWelcome(msg); // mission queue plan D6: a new session stops it
    standbyAsk += 1; // an answer still on its way is older than this welcome (Codex standby design P2-2)
    m.standbyNote = null;
    if (m.sessionEnding === "sim_reset" && msg.session_epoch !== m.endingEpoch) {
      m.sessionEnding = null; // the reset scene's new session is up
      m.sessionNote = null;
    }
    subscribeMedia(); // (re)subscribe now that the epoch is known: frames sent before it were dropped
    m.linkWelcome = msg;
    if (!stopIsRefused(msg)) $("nostop").hidden = true; // a vehicle that can stop: no stale notice
    frames.reset(msg.session_epoch);
    m.chassis = msg.capabilities?.chassis ?? null;
    m.cameraModel = msg.capabilities?.camera_model ?? null;
    m.camera = { bitmap: null, frameId: null, lastAt: null };
    depthWelcome(msg.capabilities?.media?.camera_depth ?? null);
    log(`${msg.vehicle_id}에 연결 · session ${msg.session_epoch}`);
  } else if (msg.t === "tick") {
    const now = performance.now();
    if (m.link.lastTickAt !== null) m.link.tickGapMs = now - m.link.lastTickAt;
    m.link.lastTickAt = now;
    const echo = m.session.echoMessage();
    if (echo) send(echo); // keeps the lease alive (contract 2)
  } else if (msg.t === "targets") {
    if (msg.targets_revision !== m.cache.targetsRev) {
      m.cache.targetsRev = msg.targets_revision;
      renderPallets(msg, () => {}, m.session.state?.load);
      if (m.wz.open) refreshWizard();
    }
  } else if (msg.t === "pick") {
    m.queue.onPick(msg); // CT-2: the vehicle's next pallet and destination for the queue's auto item
  } else if (msg.t === "missions") {
    m.results.update(msg); // plan D13: the results book (contract 5.2)
    m.queue.onResults(msg.results ?? []);
  } else if (msg.t === "event") {
    log(`${msg.kind}${msg.reason ? ` · ${msg.reason}` : ""}${msg.phase ? ` · ${msg.phase}` : ""}${msg.status ? ` · ${msg.status}` : ""}`, msg.kind.includes("stop") ? "crit" : "");
    // teleop console (e) design 6: the camera display turned off on the vehicle -- the picture and its frame id go,
    // and video is lost (the vehicle's own age judgement stops the truck either way)
    if (msg.kind === "display_off" && String(msg.reason ?? "").startsWith("camera_rgb")) cameraWithdrawn("카메라 표시 꺼짐", true);
  } else if (msg.t === "ack" && typeof msg.lease_id === "string") {
    try {
      sessionStorage.setItem("console.held_lease", clientId); // a reload right after this reclaims
    } catch {
      /* storage unavailable */
    }
  } else if (msg.t === "bench_state") {
    // the bench console: a lease it no longer gives this tab is not reclaimed by a reload (as the state branch does)
    try {
      if (!m.session.hasLease && msg.lease?.client_id !== clientId) sessionStorage.removeItem("console.held_lease");
    } catch {
      /* storage unavailable */
    }
  } else if (msg.t === "real_status") {
    m.realAt = performance.now();
    if (msg.map) m.siteFetch.onState(displayState(msg)); // the operating run's survey map (plan 2026-12-17)
  } else if (msg.t === "state") {
    m.stateAt = performance.now();
    m.link.lastStateAt = m.stateAt; // plan 2026-12-22 D9: the link chip's state age
    m.siteFetch.onState(msg); // teleop console (c): fetches a newly declared survey map once, off the frame loop
    m.queue.onState(msg); // mission queue plan D3, D4: silence, anomalies, the lease, last_result
    healthTick(); // status panel plan D3: also on each state (a background tab slows the timers, not the socket)
    const asked = disarmAsked(m.askedDisarm, m.prevState, performance.now());
    for (const c of sessionChanges(m.prevState, msg, { clientId, askedDisarm: asked })) log(c.text, c.level);
    if (m.prevState?.armed && !msg.armed) m.askedDisarm = null; // the excuse is used up by that disarm
    m.prevState = msg;
    handBackStep(msg);
    // plan D5 6c item 7: the pallet on the forks becomes pickable when the load names it -- the targets revision does
    // not change with it, so the list is drawn again here
    const loadKey = `${msg.load?.state ?? ""}|${msg.load?.pallet_id ?? ""}`;
    if (loadKey !== m.cache.loadKey) {
      m.cache.loadKey = loadKey;
      if (m.session.targets) {
        renderPallets(m.session.targets, () => {}, msg.load);
        if (m.wz.open) refreshWizard();
      }
    }
    if (msg.mode === "TELEOP" && m.lastMode !== "TELEOP") showTab("tele"); // controls on screen when teleop starts
    m.lastMode = msg.mode;
    try {
      // remembered across a reload so the page reclaims its lease (contract 2)
      if (m.session.hasLease) sessionStorage.setItem("console.held_lease", clientId);
      else if (msg.lease && msg.lease.holder !== clientId) sessionStorage.removeItem("console.held_lease");
    } catch {
      /* storage unavailable */
    }
  }
});

// Between runners the supervisor's standby serves the port (contract 6): ask it where the session is. An answer is
// used only if no welcome came since and it is the newest question; it is a note, never the vehicle's state.
let standbyAsk = 0;
async function askStandby() {
  const ask = ++standbyAsk;
  const abort = new AbortController();
  const timer = setTimeout(() => abort.abort(), 2000); // the request and its body
  let note = null;
  let raw = null;
  try {
    const r = await fetch("/api/v1/session", { cache: "no-store", signal: abort.signal });
    if (r.ok) {
      raw = await r.json();
      note = standbyText(raw);
    }
  } catch {
    note = null; // no standby (or no answer in time): the reconnects go on as before
    raw = null;
  } finally {
    clearTimeout(timer);
  }
  if (ask === standbyAsk && !m.linkWelcome) {
    m.standbyNote = note;
    m.standby = raw;
  }
}

function connectControl() {
  const ws = new WebSocket(`ws://${location.host}/api/v1/control`);
  control = ws;
  ws.addEventListener("open", () => {
    m.link.up = true;
    m.queue.onOpen();
    ws.send(JSON.stringify({ t: "hello", api: API, client_id: clientId }));
  });
  ws.addEventListener("message", (ev) => {
    try {
      m.session.onMessage(JSON.parse(ev.data));
    } catch {
      /* malformed message: ignore */
    }
  });
  ws.addEventListener("close", () => {
    m.link.up = false;
    m.confirm.cancel(); // plan D13: a confirm belongs to the connection it was armed on
    forgetLeaseAsk(); // first: an unanswered lease ask is neither resent nor reclaimed on the next welcome (r3 P2-1)
    m.session.onDisconnect(); // the old lease is not used again; the next welcome reclaims it
    m.bench.onDisconnect(); // its requests in flight are dropped, never resent; its screen goes until a bench welcome
    syncBench(m, benchHooks());
    m.queue.onDisconnect(); // mission queue plan D6: stopped, a running mission goes on
    m.linkWelcome = null; // until the next welcome, STOP is queued and resent (C1 rule)
    m.welcomeAt = null;
    if (control === ws) control = null;
    if (m.sessionEnding === "session_end") {
      // plan D13: the vehicle program ended on request and does not come back -- no reconnecting
      m.sessionNote = "세션 종료됨 · 차량 프로그램이 끝났고 다시 열리지 않습니다";
      return;
    }
    if (m.sessionEnding === "sim_reset") m.sessionNote = "장면 초기화 중 · 새 세션을 기다립니다";
    askStandby();
    const wait = Math.max(1000, m.dropUntil - performance.now());
    setTimeout(connectControl, wait);
  });
}

let media = null;
function subscribeMedia() {
  // only once the control connection has told us the session epoch; every subscribe
  // makes the vehicle send its current frames again
  if (media && media.readyState === WebSocket.OPEN && m.session.epoch !== null) {
    media.send(JSON.stringify({ t: "media_subscribe", client_id: clientId, camera_rgb: { hz: 15 }, scan: { hz: 10 }, grid: { hz: 1 } }));
  }
}

function connectMedia() {
  const ws = new WebSocket(`ws://${location.host}/api/v1/media`);
  media = ws;
  ws.binaryType = "arraybuffer";
  ws.addEventListener("open", () => {
    m.link.mediaUp = true;
    subscribeMedia();
  });
  ws.addEventListener("message", async (ev) => {
    if (!(ev.data instanceof ArrayBuffer)) return;
    const { head, body } = parseFrame(ev.data);
    const epoch = m.session.epoch;
    if (head.session_epoch !== epoch) return; // another session's frame
    if (head.t === "camera") {
      if (m.cameraOff) return; // turned off by the vehicle for this session
      const gen = m.cameraGen ?? 0;
      const bitmap = await createImageBitmap(new Blob([body.slice(0, head.jpeg_bytes ?? body.byteLength)], { type: "image/jpeg" }));
      // decoded: draw only if still the current session, not withdrawn meanwhile and newer than what is shown
      if ((m.cameraGen ?? 0) !== gen || !frames.shouldDraw(head.session_epoch, head.frame_id)) {
        bitmap.close?.();
        return;
      }
      m.camera.bitmap?.close?.();
      // its age at send taken off (a teleop picture carries age_s): a resent old picture is not fresh
      m.camera = { bitmap, frameId: head.frame_id, lastAt: cameraTakenAt(performance.now(), head.age_s),
                   aged: Number.isFinite(head.age_s) };
      $("p-cam").classList.remove("none"); // its size counts for the drawing
      drawCamera($("cam"), { ...m.camera, state: m.session.state, cameraModel: m.cameraModel, chassis: m.chassis }, tok);
      frames.drawn(head.session_epoch, head.frame_id);
    } else if (head.t === "scan") {
      // age from the vehicle's own count: a scan resent on resubscribe is not fresh
      const at = performance.now() - (Number.isFinite(head.age_s) ? head.age_s * 1000 : 0);
      m.scan = { frame: head.frame ?? null, points: decodeScan(head, body), at, approx: head.pose_at === "latest",
                 receivedAt: performance.now(), viewGen: head.view_gen ?? null };
    } else if (head.t === "grid") {
      m.grid = head.withdrawn ? null : { head, cells: new Uint8Array(body) }; // withdrawn: drop the old map
      m.gridWithdrawn = head.withdrawn ? String(head.reason ?? "사유 없음") : null;
    }
  });
  ws.addEventListener("close", () => {
    if (media === ws) {
      media = null;
      m.link.mediaUp = false;
    }
    if (m.sessionEnding === "session_end") return; // plan D13: the vehicle program ended; nothing comes back
    setTimeout(connectMedia, 1000);
  });
}

// ------------------------------------------------------------------ STOP
// Monitor-only connection (capabilities.control === false, gateway C2a): this page cannot
// stop the truck. Say so loudly instead of sending a request that does nothing. Until a
// welcome says so, STOP is sent as before (it is kept and resent until answered).
// A disarm this page asked for (or caused: STOP, leaving TELEOP) is not logged as the vehicle's.
function noteDisarmAsked() {
  m.askedDisarm = { at: performance.now(), armGen: m.session.state?.arm_gen };
}
function askDisarm() {
  noteDisarmAsked();
  return m.session.request("disarm").then(report);
}

function pressStop(source) {
  m.operatorWait?.cancel();
  m.handBack.letGo();
  m.queue.operatorAction("stop"); // mission queue plan D4: before anything else
  noteDisarmAsked();
  if (stopIsRefused(m.linkWelcome)) {
    $("nostop").hidden = false;
    log(`정지 불가 · 관찰 전용 연결 (${source})`, "crit");
    return;
  }
  m.session.stop(source).then(report);
}
$("nostop").onclick = () => {
  $("nostop").hidden = true;
};

// ------------------------------------------------------------------ inputs
const inputs = createInputs({
  onRelease(reason) {
    send({ t: "input_state", visible: reason !== "hidden", focused: reason !== "blur", gamepad_lost: reason === "gamepad_lost" });
    // armed now or by an arm answered later: zeros and a disarm until it lands (Codex no-deadman r3/r4 P2)
    m.teleop.mustDisarm = true;
    if (m.session.armed && m.session.hasLease) pageDisarm(reason); // an observer tab cannot disarm (no_lease)
  },
});

// The page's own disarm (a release, hidden or unfocused, an arm that landed after a release): one request in
// flight; a refused or lost one is asked again a second after its answer, for as long as the arm stands.
const PAGE_DISARM_RETRY_MS = 1000;
const pageDisarmState = { pending: false, answeredAt: -Infinity, logged: false };
function pageDisarm(why) {
  const st = pageDisarmState;
  if (st.pending || performance.now() - st.answeredAt < PAGE_DISARM_RETRY_MS) return;
  st.pending = true;
  if (!st.logged) log(`조종 준비 해제 요청 · ${why}`, "warn");
  st.logged = true;
  askDisarm().finally(() => {
    st.pending = false;
    st.answeredAt = performance.now();
  });
}

function report(r) {
  if (r && r.t === "reject") log(`거부 · ${rejectText(r.reason, r.detail)}`, "warn");
  return r;
}

const joy = $("joy");
const knob = $("knob");
function joyMove(e) {
  const rc = joy.getBoundingClientRect();
  const r = rc.width * 0.36;
  let dx = (e.clientX - (rc.left + rc.width / 2)) / r;
  let dy = (e.clientY - (rc.top + rc.height / 2)) / r;
  const n = Math.hypot(dx, dy);
  if (n > 1) {
    dx /= n;
    dy /= n;
  }
  inputs.setTouch({ x: dx, y: -dy });
  knob.style.transform = `translate(${dx * r}px, ${dy * r}px)`;
}
const joyOwner = bindHold(joy, (e) => {
  inputs.setTouch({ stick: true }); // a finger on the stick: the drive input is held (plan 2.8), even at its centre
  joyMove(e);
}, () => {
  inputs.setTouch({ x: 0, y: 0, stick: false });
  knob.style.transform = "";
});
joy.addEventListener("pointermove", (e) => {
  if (e.pointerId === joyOwner() && joy.hasPointerCapture(e.pointerId)) joyMove(e);
});
bindHold($("lift-up"), () => inputs.setTouch({ lift: 1 }), () => inputs.setTouch({ lift: 0 }));
bindHold($("lift-dn"), () => inputs.setTouch({ lift: -1 }), () => inputs.setTouch({ lift: 0 }));

// By physical key (KeyboardEvent.code): a Korean IME or AltGr changes ``key`` between keydown and keyup, which
// left a key down (Codex no-deadman review r2 P2). No deadman key (2026-12-04): letting go is zero.
const KEYMAP = { KeyW: "w", KeyA: "a", KeyS: "s", KeyD: "d", KeyR: "r", KeyF: "f" };
const typing = (e) => /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName);
addEventListener("keydown", (e) => {
  if (e.key === "Escape") {
    pressStop("key"); // also from a text field: STOP never waits for focus
    return;
  }
  if (typing(e)) return;
  const k = KEYMAP[e.code];
  if (k) inputs.setKeys({ [k]: true }, { repeat: e.repeat });
});
addEventListener("keyup", (e) => {
  const k = KEYMAP[e.code];
  if (k) inputs.setKeys({ [k]: false });
});
document.addEventListener("visibilitychange", () => inputs.visibility(document.hidden));
addEventListener("gamepaddisconnected", (e) => inputs.padDisconnected(e.gamepad.index));
addEventListener("blur", () => inputs.focus(false));
addEventListener("focus", () => inputs.focus(true));

function readPad() {
  let pads = [];
  try {
    pads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
  } catch {
    pads = [];
  }
  // stay with the pad in use; another pad is picked only when it is gone (inputs releases)
  const same = pads.find((g) => g && g.connected && g.index === m.padIndex);
  const raw = same ?? pads.find((g) => g && g.connected);
  m.padIndex = raw ? raw.index : null;
  const snap = padSnapshot(raw ?? null);
  $("gp").textContent = raw ? (snap ? `${snap.id.slice(0, 28)} · R2 전진 · L2 후진 · 왼쪽 스틱 조향` : "표준 매핑이 아닌 게임패드 · 사용 안 함") : "버튼을 한 번 누르세요";
  if (snap?.buttons.stop && !m.padStopHeld) pressStop("gamepad");
  m.padStopHeld = Boolean(snap?.buttons.stop);
  return snap;
}

// ------------------------------------------------------------------ buttons
const req = (type, fields) => m.session.request(type, fields).then(report);
const missionId = () => m.session.state?.mission?.mission_id;
$("lease").onclick = () => {
  noteLeaseButton(m.session.hasLease); // a release by hand stops the bench page's own take until a take by hand
  if (m.session.hasLease) m.handBack.letGo();
  return m.session.hasLease ? req("lease_release") : askLease();
};
$("stop").onclick = $("stop2").onclick = () => pressStop("console");
$("rearm").onclick = () => req("rearm");
// the DEGRADE parts (teleop degraded parts plan 2.4, 2.7): the operator's off per part and the duty cap -- applied at
// once, no confirmation step; the cap's edit hands the keys back to the controls (plan 2.8). On the press, not on
// click: renderParts rewrites the table on every STATE, so the button under a mouse down is gone by its mouse up and
// the browser makes no click (2026-12-08 floor run: no parts_set ever reached the bridge)
$("parts-table").addEventListener("pointerdown", (e) => {
  if (e.button !== 0) return; // the primary button only
  const part = e.target?.dataset?.part;
  const fields = part ? offRequest(m.session.state?.parts ?? null, part) : null;
  if (fields) req("parts_set", fields);
  e.target?.blur?.();
});
// the survey card (survey.js): start, the mark the button names, end -- the recorder judges each press
$("survey-buttons").addEventListener("click", (e) => {
  const r = surveyRequest(e.target?.dataset);
  if (!r || m.surveyPending) return;
  if (r.hub) { // [지도 만들기]: the hub checks the record, closes this console and builds (PR-E)
    m.hub?.send(r.kind, null, r.fields);
    e.target?.blur?.();
    return;
  }
  m.surveyPending = true; // every button waits for this answer
  const epoch = m.session.generations?.session_epoch;
  req(r.kind, r.fields).then((reply) => {
    if (r.kind === "survey_start" && reply?.t === "ack") m.surveyStart = { epoch, at: performance.now() }; // the 5 s wait
  }).finally(() => { m.surveyPending = false; });
  e.target?.blur?.(); // W/S drive again at once
});
// lead 2026-12-08: the board's CLEAR_FAULTS from the teleop screen; on the press (the banner is redrawn every STATE)
$("why-clear").addEventListener("pointerdown", (e) => {
  if (e.button !== 0) return;
  req("fault_clear", {});
});
$("why-clear").addEventListener("click", (e) => {
  if (e.detail === 0) req("fault_clear", {}); // the keyboard's activation (a mouse press went on pointerdown)
});
const dutyCap = $("duty-cap");
dutyCap.addEventListener("change", () => {
  const value = Number(dutyCap.value);
  if (Number.isFinite(value)) req("duty_cap_set", { value });
  dutyCap.blur(); // W/S drive again at once
});
dutyCap.addEventListener("keydown", (e) => {
  if (e.key === "Enter") dutyCap.blur(); // blur fires the change
});

// the wall escape (standing-direction-rule design 4.2): approves exactly the offer the last state showed
$("escape").onclick = () => {
  const fields = escapeRequest(m.session.state);
  if (fields) req("escape_approve", fields);
};
// plan D13: the session requests, each behind a two-step confirm bound to its epoch, lease and control generation
m.confirmKey = (kind) => {
  const g = m.session.generations;
  return { kind, epoch: g.session_epoch, leaseId: g.lease_id, controlGen: g.control_gen };
};
function sessionRequest(kind) {
  const step = m.confirm.click(m.confirmKey(kind), performance.now());
  if (step !== "send") return;
  req(kind).then((r) => {
    if (r && r.t === "ack") {
      m.sessionEnding = kind;
      m.endingEpoch = m.session.generations.session_epoch;
      m.sessionNote = kind === "session_end" ? "세션을 끝내는 중" : "장면 초기화 중 · 새 세션을 기다립니다";
      log(kind === "session_end" ? "세션 종료 요청 수락" : "장면 초기화 요청 수락", "warn");
    }
  });
}
// B-P2c: the operator's pick of a start candidate (two clicks on the same candidate of the same set) and the retry
function pickCandidate(reloc, index) {
  const key = pickKey(reloc, index, m.confirmKey("relocalize_pick"));
  const step = m.confirm.click(key, performance.now());
  if (step === "armed") log(`출발 위치 후보 ${index + 1} · 한 번 더 누르면 확정합니다`);
  if (step !== "send") return;
  // the armed key's generation and candidate: the set the operator looked at (Codex B-P2c design P2)
  req("relocalize_pick", { generation: key.generation, candidate: key.candidate }).then((r) => {
    if (r && r.t === "ack") log(`출발 위치 후보 ${index + 1} 로 정했습니다 · SLAM 을 그 위치에서 시작합니다`);
  });
}
$("reloc-cands").onclick = (e) => {
  const b = e.target.closest("button[data-candidate]");
  const reloc = relocOf(m.session.state);
  if (b && reloc && relocActions(reloc, m.session.hasLease).pick) pickCandidate(reloc, Number(b.dataset.candidate));
};
// F1 (docs/plans/2026-10-31-operator-placed-start.md 1.2): the operator places the start on the map (press where the
// truck stands, drag along its heading), sends it with two clicks, then confirms the preview with two clicks
m.placeMode = false;
m.placeGhost = null;
m.bayChecked = null; // the preview (bayCheckKey) whose bay the operator said is checked
$("reloc-bay-check").onchange = (e) => {
  const reloc = relocOf(m.session.state);
  m.bayChecked = e.target.checked && reloc ? bayCheckKey(reloc, m.session.generations.session_epoch) : null;
};
$("reloc-place").onclick = () => {
  const reloc = relocOf(m.session.state);
  if (!reloc || !placeActions(reloc, m.session.hasLease).place.enabled) return;
  m.placeMode = !m.placeMode;
  if (!m.placeMode) m.placeGhost = null;
  else log("지도에서 차가 선 자리를 누르고 앞쪽으로 끌어 놓으세요");
};
$("reloc-place-send").onclick = () => {
  const reloc = relocOf(m.session.state);
  const pose = m.placeGhost;
  if (!reloc || !pose || !placeActions(reloc, m.session.hasLease).place.enabled) return;
  const key = placeKey(reloc, pose, m.confirmKey("relocalize_place"));
  const step = m.confirm.click(key, performance.now());
  if (step === "armed") log("놓은 자세 · 한 번 더 누르면 그 근처를 맞춥니다");
  if (step !== "send") return;
  req("relocalize_place", { generation: key.generation, pose: key.pose }).then((r) => {
    if (r && r.t === "ack") {
      m.placeMode = false;
      m.placeGhost = null;
      log("놓은 자리 근처를 맞추는 중");
    }
  });
};
$("reloc-confirm").onclick = () => {
  const reloc = relocOf(m.session.state);
  if (!reloc || !placeActions(reloc, m.session.hasLease, m.bayChecked, m.session.generations.session_epoch).confirm) return;
  const key = previewKey(reloc, m.confirmKey("relocalize_place_confirm"));
  const step = m.confirm.click(key, performance.now());
  if (step === "armed") log("미리보기 · 한 번 더 누르면 이 위치로 정합니다");
  if (step !== "send") return;
  req("relocalize_place_confirm", { generation: key.generation, preview_id: key.preview_id }).then((r) => {
    if (r && r.t === "ack") log("놓은 위치로 정했습니다 · SLAM 을 그 위치에서 시작합니다");
  });
};
$("reloc-retry").onclick = () => {
  const reloc = relocOf(m.session.state);
  if (reloc && relocActions(reloc, m.session.hasLease).retry.enabled) req("relocalize_retry", { generation: reloc.generation });
};
$("s-end").onclick = () => sessionRequest("session_end");
$("s-reset").onclick = $("scene-reset").onclick = () => sessionRequest("sim_reset");
$("m-start").onclick = () => {
  const pallet = document.querySelector('input[name="pal"]:checked')?.value;
  const targets = m.session.targets;
  if (!pallet || !targets) return;
  m.queue.operatorAction("manual_submit"); // mission queue plan D4: a manual mission stops the queue first
  // not req(): this handler logs its own refusal (one line, not two)
  m.session.request("mission_submit", { pallet_id: pallet, destination_id: $("dest").value, targets_revision: targets.targets_revision }).then((r) => {
    if (r && r.t === "reject") {
      m.wz.note = `거부 · ${rejectText(r.reason, r.detail)}`;
      log(`작업 지시 거부 · ${rejectText(r.reason, r.detail)}`, "warn");
      if (r.reason === "stale_targets") wizardGo(2); // the list changed: pick again
      else refreshWizard();
    } else if (r) closeWizard();
  });
};
$("m-pause").onclick = () => {
  m.queue.operatorAction("pause"); // mission queue plan D4: the queue stops first
  req("mission_pause", { mission_id: missionId() });
};
$("m-resume").onclick = () => req("mission_resume", { mission_id: missionId() });
$("m-cancel").onclick = () => {
  m.queue.operatorAction("cancel");
  req("mission_cancel", { mission_id: missionId() });
};

// ------------------------------------------------------------------ mission queue (plan D8, D9)
function queueConfirm(kind, then) {
  if (m.confirm.click(m.confirmKey(kind), performance.now()) === "send") then();
}
$("q-resume").onclick = () => queueConfirm("queue_resume", () => {
  if (m.queue.resume()) log("대기열 재개");
});
$("q-stop").onclick = () => m.queue.stop(); // logged by the queue timer below
$("q-clear").onclick = () => queueConfirm("queue_clear", () => m.queue.clear());
$("q-items").addEventListener("click", (e) => {
  const b = e.target.closest("button[data-act]");
  if (!b || b.disabled) return;
  const id = b.dataset.id;
  const act = b.dataset.act;
  if (act === "up" || act === "down") m.queue.move(id, act === "up" ? -1 : 1);
  else if (act === "del") m.queue.remove(id);
  else m.queue.resolveUncertain(id, act); // drop | resubmit | clear (an auto item's one submit)
});
$("q-presets").addEventListener("click", (e) => {
  const b = e.target.closest("button");
  if (!b || b.disabled) return;
  if (b.dataset.preset) {
    if (m.queue.queuePreset(b.dataset.preset)) log(`대기열에 넣음 · ${b.textContent}`);
  } else if (b.dataset.unpreset) m.queue.removePreset(b.dataset.unpreset);
});
$("q-auto").onclick = () => {
  if (m.queue.addAuto()) log("대기열에 넣음 · 남은 팔레트 전부");
};
$("q-add").onclick = () => {
  const sel = wizardSelection();
  if (!sel.pallet || !sel.destination) return;
  m.queue.add({ pallet_id: sel.pallet, destination_id: sel.destination });
  log(`대기열에 넣음 · ${sel.pallet} → ${sel.destination}`);
  closeWizard();
};
$("q-save-preset").onclick = () => {
  const sel = wizardSelection();
  if (!sel.pallet || !sel.destination || !m.session.hasLease) return;
  const p = m.queue.savePreset({ pallet_id: sel.pallet, destination_id: sel.destination });
  if (p) {
    m.wz.note = `운반 저장됨 · ${p.label}`;
    refreshWizard();
  }
};
$("recover").onclick = () => req("recovery", { action: "withdraw_straight" });
$("t-enter").onclick = () => {
  m.handBack.byHand();
  return req("mode_request", { to: "TELEOP" });
};
$("t-exit").onclick = () => {
  m.handBack.letGo();
  noteDisarmAsked();
  req("mode_request", { to: "PAUSED" });
};
$("t-arm").onclick = () => {
  if (m.session.armed) {
    m.handBack.letGo();
    return askDisarm();
  }
  m.handBack.byHand();
  m.teleop.byVideo = false;
  m.teleop.mustDisarm = false; // only a release after this press undoes the arm
  return req("arm");
};
$("m-direct").onclick = () => {
  m.teleop.byVideo = false;
  return m.teleop.gate.setMode("direct");
};
$("m-video").onclick = () => {
  if (!m.teleop.gate.setMode("video", currentVideoReady())) log("영상 조종 불가 · 카메라 화면이 보이고 영상 조종이 켜져 있어야 합니다", "warn");
};
$("l-drop").onclick = () => {
  m.dropUntil = performance.now() + 3000;
  log("끊김 시험 · 제어 연결을 3초 닫습니다", "warn");
  control?.close();
};
const local = ["localhost", "127.0.0.1", "[::1]"].includes(location.hostname);
$("gp-note").hidden = local;

// ------------------------------------------------------------------ layout: views, tabs, layers, camera window
function showView(name) {
  for (const b of document.querySelectorAll(".rail-item")) {
    if (b.dataset.view === name) b.setAttribute("aria-current", "page");
    else b.removeAttribute("aria-current");
  }
  for (const p of document.querySelectorAll("[data-view-panel]")) p.hidden = p.dataset.viewPanel !== name;
}
for (const b of document.querySelectorAll(".rail-item")) b.onclick = () => showView(b.dataset.view);

function showTab(name) {
  const tele = name === "tele";
  $("tab-detail").setAttribute("aria-selected", String(!tele));
  $("tab-tele").setAttribute("aria-selected", String(tele));
  $("pane-detail").hidden = tele;
  $("pane-tele").hidden = !tele;
}
$("tab-detail").onclick = () => showTab("detail");
$("tab-tele").onclick = () => showTab("tele");
$("go-tele").onclick = () => showTab("tele");

function setLayer(name, on) {
  m.layers[name] = on;
  const b = document.querySelector(`.layers [data-layer="${name}"]`);
  if (b) b.setAttribute("aria-pressed", String(on));
  if (name === "lidar") {
    $("lidar-on").setAttribute("aria-pressed", String(on));
    $("lidar-off").setAttribute("aria-pressed", String(!on));
  }
}
for (const b of document.querySelectorAll(".layers [data-layer]")) b.onclick = () => setLayer(b.dataset.layer, !m.layers[b.dataset.layer]);
$("lidar-on").onclick = () => setLayer("lidar", true);
$("lidar-off").onclick = () => setLayer("lidar", false);
$("cam-toggle").onclick = () => {
  const pip = $("p-cam");
  const collapsed = pip.classList.toggle("collapsed");
  $("cam-toggle").setAttribute("aria-expanded", String(!collapsed));
  $("cam-toggle").textContent = collapsed ? "+" : "–";
};

// ------------------------------------------------------------------ depth window (teleop console (d))
// Its own window beside the colour camera, never over it, and its own media connection, open only while the
// window is open: a slow depth frame never closes the colour picture's socket (Codex plan review P1/P2).
let depthSock = null;
const depthOpen = () => !$("p-depth").hidden && !$("p-depth").classList.contains("collapsed");

function clearDepth(keepOrder = false) {
  m.depth.bitmap?.close?.();
  // expired: the picture goes but its session and frame stay the order a late decode is judged by (Codex depth r1 P3)
  m.depth = keepOrder ? { ...emptyDepth(), frameId: m.depth.frameId, epoch: m.depth.epoch } : emptyDepth();
  const cv = $("depth");
  cv.getContext("2d").clearRect(0, 0, cv.width, cv.height);
}

function depthWelcome(decl) {
  m.depthDecl = decl;
  const legend = depthLegend(decl);
  $("p-depth").hidden = legend === null;
  if (legend !== null) {
    $("depth-bar").style.background = legend.gradient;
    $("depth-near").textContent = legend.near;
    $("depth-far").textContent = legend.far;
  }
  clearDepth();
  if (depthSock) depthSock.close(); // the new session subscribes again (or the depth went away)
  else if (depthOpen()) connectDepth();
}

function subscribeDepth() {
  if (depthSock && depthSock.readyState === WebSocket.OPEN && m.session.epoch !== null && m.depthDecl) {
    depthSock.send(JSON.stringify({ t: "media_subscribe", client_id: clientId, camera_depth: { hz: m.depthDecl.max_hz ?? 5 } }));
  }
}

function connectDepth() {
  const ws = new WebSocket(`ws://${location.host}/api/v1/media`);
  depthSock = ws;
  ws.binaryType = "arraybuffer";
  ws.addEventListener("open", subscribeDepth);
  ws.addEventListener("message", async (ev) => {
    if (!(ev.data instanceof ArrayBuffer)) return;
    const { head, body } = parseFrame(ev.data);
    const receivedAt = performance.now(); // before the decode (Codex plan review P3)
    if (!depthAccepts(m.depth, head, m.session.epoch)) return;
    const bitmap = await createImageBitmap(new Blob([body], { type: "image/jpeg" }));
    // decoded: still this session, still newer, still open
    if (ws !== depthSock || !depthOpen() || !depthAccepts(m.depth, head, m.session.epoch)) {
      bitmap.close?.();
      return;
    }
    m.depth.bitmap?.close?.();
    m.depth = { bitmap, frameId: head.frame_id, epoch: head.session_epoch, receivedAt,
                lastAt: cameraTakenAt(receivedAt, head.age_s), aged: Number.isFinite(head.age_s) };
    drawDepth();
  });
  ws.addEventListener("close", () => {
    if (depthSock !== ws) return;
    depthSock = null;
    if (depthOpen() && m.depthDecl) setTimeout(() => { if (!depthSock && depthOpen()) connectDepth(); }, 1000);
  });
}

function drawDepth() {
  const cv = $("depth");
  const { w, h } = fitCanvas(cv);
  const c = cv.getContext("2d");
  c.setTransform(1, 0, 0, 1, 0, 0);
  c.fillStyle = "#07090c";
  c.fillRect(0, 0, w, h);
  if (m.depth.bitmap) c.drawImage(m.depth.bitmap, 0, 0, w, h);
}

$("depth-toggle").onclick = () => {
  const collapsed = $("p-depth").classList.toggle("collapsed");
  $("depth-toggle").setAttribute("aria-expanded", String(!collapsed));
  $("depth-toggle").setAttribute("aria-label", collapsed ? "깊이 펼치기" : "깊이 접기");
  $("depth-toggle").textContent = collapsed ? "+" : "–";
  $("depth-meta").textContent = collapsed ? "접힘" : "";
  if (collapsed) {
    if (depthSock) {
      const ws = depthSock;
      depthSock = null;
      ws.close();
    }
    clearDepth();
  } else if (!depthSock) {
    connectDepth();
  }
};

// ------------------------------------------------------------------ map: drag to pan, wheel / pinch to zoom, click a pallet
const mapCv = $("map");
const pointers = new Map();
let pinch = null;
let press = null;
const mapSize = () => {
  const rc = mapCv.getBoundingClientRect();
  return { rc, w: rc.width, h: rc.height };
};
mapCv.addEventListener("pointerdown", (e) => {
  try {
    mapCv.setPointerCapture(e.pointerId);
  } catch {
    /* pointer already gone */
  }
  pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  // the right or middle button, or Shift, always drags the map, whatever a plain drag does now (picking a spot, placing)
  const pan = pointers.size === 1 && (e.button === 1 || e.button === 2 || e.shiftKey);
  if (e.button === 1) e.preventDefault(); // no autoscroll
  press = pointers.size === 1 ? { x: e.clientX, y: e.clientY, moved: pan, pan } : null;
  if (pan) {
    /* no item, spot or pallet is taken by it */
  } else if (press && m.view.fitted) {
    const { rc, w, h } = mapSize();
    press.placing = m.placement.pointer.down({ x: e.clientX - rc.left, y: e.clientY - rc.top }, w, h);
    // drive to a spot (plan 2026-12-22 D9): in a drive-map session a press picks the spot, a drag its heading
    if (!press.placing) press.placing = m.goto.pointer.down({ x: e.clientX - rc.left, y: e.clientY - rc.top }, w, h);
  } else {
    m.placement.pointer.up(null, 0, 0, { click: false, cancelled: true }); // a second finger: a pinch, not a placement
    m.goto.pointer.up(null, 0, 0, { click: false, cancelled: true });
  }
  if (pointers.size === 2) {
    const [a, b] = [...pointers.values()];
    pinch = { d: Math.hypot(a.x - b.x, a.y - b.y), x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
  }
});
mapCv.addEventListener("pointermove", (e) => {
  const prev = pointers.get(e.pointerId);
  if (!m.view.fitted) return;
  const cur = { x: e.clientX, y: e.clientY };
  if (!prev || press?.placing) {
    const { rc, w, h } = mapSize();
    const at = { x: cur.x - rc.left, y: cur.y - rc.top };
    if (!m.goto.pointer.move(at, w, h)) m.placement.pointer.move(at, w, h); // dragging an item, or hovering one
    return;
  }
  pointers.set(e.pointerId, cur);
  if (pointers.size === 1 && m.placeMode && press && !press.pan) {
    // F1: in place mode a drag sets the placed pose's heading instead of panning (drawn as it goes)
    const { rc, w, h } = mapSize();
    const pose = placeFromDrag(m.view, w, h, { x: press.x - rc.left, y: press.y - rc.top },
                               { x: cur.x - rc.left, y: cur.y - rc.top });
    if (pose) m.placeGhost = pose;
    press.moved = true;
  } else if (pointers.size === 1) {
    panBy(m.view, cur.x - prev.x, cur.y - prev.y);
    if (press && Math.hypot(cur.x - press.x, cur.y - press.y) > 4) press.moved = true;
  } else if (pointers.size === 2 && pinch) {
    const [a, b] = [...pointers.values()];
    const d = Math.hypot(a.x - b.x, a.y - b.y);
    const { rc, w, h } = mapSize();
    const [x, y] = [(a.x + b.x) / 2, (a.y + b.y) / 2];
    m.view.follow = false; // a zoom anchored at the fingers cannot also follow the truck
    panBy(m.view, x - pinch.x, y - pinch.y); // both fingers moved together drag the map
    zoomAt(m.view, w, h, x - rc.left, y - rc.top, d / Math.max(1, pinch.d));
    pinch = { d, x, y };
  }
  $("map-follow").setAttribute("aria-pressed", String(m.view.follow));
});
function endPointer(e) {
  if (!pointers.has(e.pointerId)) return;
  pointers.delete(e.pointerId);
  if (pointers.size < 2) pinch = null;
  if (press && !press.pan && pointers.size === 0) {
    const { rc, w, h } = mapSize();
    const at = { x: e.clientX - rc.left, y: e.clientY - rc.top };
    const how = { click: !press.moved, cancelled: e.type !== "pointerup" };
    const taken = m.goto.pointer.up(at, w, h, how) || m.placement.pointer.up(at, w, h, how);
    if (taken) press = null;
  }
  if (e.type === "pointerup" && press && !press.moved && pointers.size === 0) {
    const { rc, w, h } = mapSize();
    const reloc = relocOf(m.session.state);
    if (reloc) {
      // B-P2c: while the start is unknown a click picks a candidate -- twice, bound to the set it was shown in
      const k = candidateAt(m.view, w, h, reloc, e.clientX - rc.left, e.clientY - rc.top);
      if (k !== null && relocActions(reloc, m.session.hasLease).pick) pickCandidate(reloc, k);
    } else {
      const p = palletAt(m.view, w, h, m.session.targets, e.clientX - rc.left, e.clientY - rc.top);
      if (selectable(p, m.session.state?.load)) openWizard({ pallet: p.pallet_id });
    }
  }
  if (pointers.size === 0) press = null;
}
for (const t of ["pointerup", "pointercancel"]) mapCv.addEventListener(t, endPointer);
mapCv.addEventListener("contextmenu", (e) => e.preventDefault()); // the right button drags the map
mapCv.addEventListener(
  "wheel",
  (e) => {
    if (!m.view.fitted) return;
    e.preventDefault();
    const { rc, w, h } = mapSize();
    m.view.follow = false;
    $("map-follow").setAttribute("aria-pressed", "false");
    zoomAt(m.view, w, h, e.clientX - rc.left, e.clientY - rc.top, Math.exp(-e.deltaY * 0.0015));
  },
  { passive: false },
);
$("map-fit").onclick = () => {
  m.view.fitted = false; // the next draw fits the world again
  m.view.follow = false;
  $("map-follow").setAttribute("aria-pressed", "false");
};
$("map-follow").onclick = () => {
  m.view.follow = !m.view.follow;
  if (m.view.follow) m.view.auto = false; // following sets the centre; the zoom stays where it is
  $("map-follow").setAttribute("aria-pressed", String(m.view.follow));
};

// ------------------------------------------------------------------ task assignment wizard
function wizardSelection() {
  return {
    template: m.wz.template,
    pallet: document.querySelector('input[name="pal"]:checked')?.value ?? null,
    destination: $("dest").value || null,
    revision: m.session.targets?.targets_revision ?? null,
  };
}
function blockCtx() {
  const st = m.session.state;
  return {
    state: st,
    canMission: controlProfile(m.session.welcome?.capabilities).mission,
    hasLease: m.session.hasLease,
    mode: st?.mode,
    mission: st?.mission,
  };
}
function refreshWizard() {
  if (!m.wz.open) return;
  const caps = m.session.welcome?.capabilities;
  const all = templatesFor(caps);
  if (m.wz.template && !all.some((t) => t.code === m.wz.template)) m.wz.template = null;
  const sel = wizardSelection();
  const c = m.wz.confirmed;
  if (m.wz.step === 3 && c && (c.pallet !== sel.pallet || c.destination !== sel.destination)) {
    // the reviewed targets changed under the dialog (list update): never submit a substitute
    m.wz.note = "대상 목록이 바뀌어 고른 대상이 달라졌습니다 · 다시 고르세요";
    m.wz.step = 2;
    m.wz.confirmed = null;
  }
  renderWizard(m.wz, {
    note: m.wz.note,
    nextOk: nextAllowed(m.wz.step, sel),
    selection: sel,
    template: all.find((t) => t.code === m.wz.template) ?? null,
    block: blockCtx(),
    hasLease: m.session.hasLease,
    queueRunning: m.queue.queue.run === "running",
  });
}
function drawTemplates() {
  const list = templatesFor(m.session.welcome?.capabilities, m.wz.query);
  renderTemplates(list, m.wz.template, (code) => {
    m.wz.template = code;
    drawTemplates();
    refreshWizard();
  });
}
function wizardGo(step) {
  m.wz.step = step;
  if (step === 3) {
    const sel = wizardSelection();
    m.wz.confirmed = { pallet: sel.pallet, destination: sel.destination };
  } else m.wz.confirmed = null;
  if (step === 1) drawTemplates();
  refreshWizard();
}
function openWizard({ pallet } = {}) {
  const why = blockReason(blockCtx());
  if (why) {
    log(`작업 지정 불가 · ${why}`, "warn");
    return;
  }
  const all = templatesFor(m.session.welcome?.capabilities);
  if (!m.wz.template && all.length === 1) m.wz.template = all[0].code;
  m.wz.open = true;
  m.wz.query = "";
  m.wz.note = "";
  $("wz-search").value = "";
  $("wz-why").textContent = "";
  $("wizard").hidden = false;
  for (const id of ["rail", "subbar", "body"]) document.querySelector(`.${id}`).inert = true; // STOP bar stays live
  if (pallet) {
    const input = document.querySelector(`input[name="pal"][value="${CSS.escape(pallet)}"]`);
    if (input && !input.disabled) input.checked = true;
  }
  wizardGo(pallet && m.wz.template ? 2 : 1);
}
function closeWizard() {
  m.wz.open = false;
  m.wz.confirmed = null;
  $("wizard").hidden = true;
  for (const id of ["rail", "subbar", "body"]) document.querySelector(`.${id}`).inert = false;
}
$("m-open").onclick = () => openWizard();
$("wz-close").onclick = $("wz-cancel").onclick = closeWizard;
$("wizard").addEventListener("pointerdown", (e) => {
  if (e.target === $("wizard")) closeWizard();
});
$("wz-next").onclick = () => {
  if (nextAllowed(m.wz.step, wizardSelection())) wizardGo(m.wz.step + 1);
};
$("wz-back").onclick = () => wizardGo(Math.max(1, m.wz.step - 1));
$("wz-search").addEventListener("input", (e) => {
  m.wz.query = e.target.value;
  drawTemplates();
});
$("pallet-list").addEventListener("change", () => {
  m.wz.note = "";
  refreshWizard();
});
$("dest").addEventListener("change", () => {
  m.wz.note = "";
  refreshWizard();
});

// ------------------------------------------------------------------ loops
// The teleop controls and their feedback must be on screen to drive: a tab switch, a view
// or a width change that hides them releases every input (C1 rule), whatever caused it.
let teleShown = null; // unknown until the first frame: opening on another tab hides nothing
function checkTeleVisible() {
  const shown = $("pane-tele").getClientRects().length > 0;
  if (hiddenEdge(teleShown, shown)) inputs.controlsHidden();
  teleShown = shown;
  const live = document.visibilityState === "visible" && document.hasFocus();
  inputs.setPage(live);
  // armed while the controls are hidden or the page is not live, or an arm that landed after a release (a late
  // ack): asked back, and again while it stands (a refused disarm, Codex no-deadman review r2-r4 P2)
  if (m.session.armed && (!shown || !live)) m.teleop.mustDisarm = true;
  if (m.session.armed && m.session.hasLease && m.teleop.mustDisarm) {
    pageDisarm(!shown ? "조종판이 화면에 없음" : !live ? "창이 가려졌거나 포커스를 잃음" : "무장 응답 전에 입력이 풀림");
  }
  if (!m.session.armed) pageDisarmState.logged = false;
}
// also off the frame loop: a hidden tab runs no frames, but its timers still run (throttled to about 1 Hz),
// so an arm answered while it is hidden is asked back then, not when the page comes back
setInterval(checkTeleVisible, 250);

function frame(now) {
  // the next frame first: a throw anywhere below must not end the loop that sends the teleop commands
  requestAnimationFrame(frame);
  checkTeleVisible();
  const st = m.session.state;
  const snap = readPad();
  inputs.setPad(snap);
  const read = inputs.read();
  // a disarm this page is asking for (a release, hidden, unfocused, an arm after a release): zeros until it lands
  const r = m.teleop.mustDisarm
    ? { ...read, active: false, speedRatio: 0, curvatureRatio: 0, liftDir: 0 } : read;
  m.teleop.lastRead = r;
  m.teleop.videoReady = currentVideoReady();
  if (m.teleop.gate.mode === "video" && !m.teleop.videoReady) videoLostNow("영상 조종 조건이 사라짐");
  const goDriving = gotoDriving(st?.goto); // the goto client holds the truck: no manual stream beside it
  const allowed = m.session.hasLease && teleShown && !goDriving; // hidden controls never drive
  if (!m.session.armed || goDriving) sendGap.reset(); // a gap across a disarm or a goto says nothing of this page's pace
  if (st && st.mode === "TELEOP" && m.session.armed && allowed && now - m.teleop.lastSentAt >= TELEOP_MIN_INTERVAL_MS) {
    const cmd = m.session.teleopCommand({
      mode: m.teleop.gate.mode,
      deadman: r.active, // the contract field: the operator's input is live (no deadman button since 2026-12-04)
      // the real controls, even while this page zeroes them for a disarm; a DEGRADE session's field only
      driveInputReleased: releasedField(st, read.driveReleased),
      liftInputReleased: releasedField(st, read.liftReleased),
      speedRatio: r.speedRatio,
      curvatureRatio: r.curvatureRatio,
      liftDir: r.liftDir,
      frameId: frames.displayedFrameId,
      client: pageReport(document.visibilityState, document.hasFocus(), sendGap.pending(now)),
    });
    if (cmd) {
      send(cmd);
      m.teleop.lastSentAt = now;
      const gap = sendGap.onSend(now);
      if (gap !== null && gap > SEND_GAP_WARN_MS && !pageCovered()) log(`텔레옵 송신 간격 ${Math.round(gap)} ms — 0.2 s 를 넘으면 차가 멈춥니다`, "warn");
    }
  }
  showSendGap(now);
  updateCoverWarning();
  // teleop console (c): only items placed under the state's view are drawn; a new view refits the map once
  const grid = m.grid && viewGenMatches(m.grid.head.view_gen ?? null, st?.view) ? m.grid : null;
  if (st?.view && st.view.gen !== m.lastViewGen) {
    if (m.lastViewGen !== null) m.view.fitted = false;
    m.lastViewGen = st.view.gen;
  }
  const placing = placementOf(m.session.realStatus); // the operating run: no state, the map and pose in real_status
  let shown = st ?? displayState(m.session.realStatus);
  // a drive session (PR-D/E, Codex E r2 P1-4): the truck where the goto client placed it, not the bridge's odometry
  // from the survey start; the live scan (placed by that odometry) is not drawn beside it
  const driveSession = Boolean(st?.goto);
  if (driveSession) {
    const gp = m.goto.pose();
    shown = { ...st, pose: gp ? { ...(st.pose ?? {}), frame: "map", x_m: gp[0], y_m: gp[1], yaw_rad: gp[2] } : null };
  }
  // a drive session: the drive map in its own frame, the bridge's odometry grid not drawn on it (Codex E r3 P2-5)
  const siteMap = driveSession ? driveSiteMap(st, m.siteFetch.site, m.siteMapOff)
    : siteMapToDraw(shown, m.siteFetch.site, m.siteMapOff);
  // a drive session draws no odometry grid: its frame does not judge the goto pose (the demo, PR-F: the truck hidden)
  const agree = frameAgreement({ gridFrame: driveSession ? null : grid?.head.frame ?? null, poseFrame: shown?.pose?.frame ?? null, scanFrame: m.scan?.frame ?? null });
  m.frameNote = agree.note;
  const scanOk = !driveSession && agree.scan && viewGenMatches(m.scan?.viewGen ?? null, st?.view)
    && scanDrawable(m.scan ? { ageS: (now - m.scan.at) / 1000 } : null);
  // B-P2c: the candidate a first click armed (drawn filled, its button says once more) until sent or timed out
  const armedKey = m.confirm.armed?.key;
  m.armedCandidate = armedKey?.kind === "relocalize_pick" && m.confirm.pending(armedKey, performance.now())
    ? armedKey.candidate : null;
  // a failed map draw turns off only the map (once, with a line in the log); the commands above already went out
  const drawn = m.mapOff ? null : safeCall(() => drawMap(
    $("map"),
    {
      grid: driveSession ? null : grid,
      siteMap,
      onSiteMapError: (reason) => m.siteFetch.turnOff(`그리기 실패: ${reason}`),
      scanPoints: scanOk ? m.scan.points : [],
      scanApprox: Boolean(m.scan?.approx),
      state: shown && !agree.pose ? { ...shown, pose: null } : shown,
      targets: placing ? { pallets: shown?.load ? (m.session.targets?.pallets ?? []).map((p) => ({ ...p, state: "carried" })) : [], destinations: [] }
        : m.session.targets, // the placed pallet and drop are drawPlacement's
      chassis: m.chassis,
      vehicleId: m.session.welcome?.vehicle_id,
      stale: m.stale,
      armedCandidate: m.armedCandidate,
      placeGhost: m.placeMode ? m.placeGhost : null,
      confirmRegion: m.realPanel?.confirmRegion ?? null, // U3c: the pallet confirmation's region
      // 10b-2 (Codex impl round 1 P1-2): the B confirmation's geometry and a refused plan's preview, drawn
      bConfirm: m.realPanel?.confirmRegion ? (m.session.realStatus?.b_confirm ?? null) : null,
      bPreview: m.realPanel?.confirmRegion ? (m.session.realStatus?.b_preview ?? null) : null,
      // refusal bundle 2 (plan 4): the operating A mission's adopted path, while that mission is the active one
      // the operating run's active mission is real_status's own (its tick state may carry none, Codex impl r1 P2-1)
      caseAView: caseAViewFor(m.session.realStatus, m.session.realStatus?.mission?.mission_id ?? missionId()),
    },
    tok,
    m.view,
    m.layers,
  ));
  if (placing && drawn?.ok) safeCall(() => drawPlacement($("map"), m.placement.drawing(), tok, m.view));
  if (m.goto.visible() && drawn?.ok) safeCall(() => drawGoto($("map"), m.goto.drawing(), tok, m.view));
  if (drawn && !drawn.ok) {
    m.mapOff = drawn.error;
    log(`지도 표시 꺼짐: ${drawn.error} — 조종은 그대로`, "warn");
  }
  const zp = zoomPercent(m.view);
  $("zoom-pct").textContent = zp === null ? "—" : `${Math.round(zp)}%`;
  if (cameraExpired(m.depth, performance.now())) {
    clearDepth(true); // no new depth picture: the old one is not kept (teleop console (d))
  }
  if (cameraExpired(m.camera, performance.now())) {
    // no new picture: the old one is not kept on screen (teleop console (b)), and it no longer counts as watched
    // for video (teleop console (e) design 6)
    cameraWithdrawn("새 카메라 영상 없음");
  }
  if (!m.camera.bitmap) drawCamera($("cam"), { state: st, cameraModel: m.cameraModel, chassis: m.chassis }, tok);
}

readTokens();
setInterval(readTokens, 1000);
setInterval(() => m.session.pump(), 100);
// the cover warning also when no frame runs (a hidden tab's frames are throttled to about 1 Hz)
document.addEventListener("visibilitychange", updateCoverWarning);
window.addEventListener("blur", updateCoverWarning);
window.addEventListener("focus", updateCoverWarning);

// ------------------------------------------------------------------ status and alarms (status panel plan)
function healthTick() {
  const q = m.queue.queue;
  m.health.rows = healthRows({
    nowMs: performance.now(), welcomeAt: m.welcomeAt, link: { up: m.link.up, mediaUp: m.link.mediaUp },
    sessionEnding: m.sessionEnding, caps: m.session.welcome?.capabilities ?? null,
    monitor: stopIsRefused(m.linkWelcome), hasLease: m.session.hasLease, clientId, state: m.session.state, stateAt: m.stateAt,
    depth: { open: depthOpen(), at: m.depth.lastAt, receivedAt: m.depth.receivedAt },
    cameraAt: m.camera.lastAt, scanAt: m.scan?.at ?? null, scanReceivedAt: m.scan?.receivedAt ?? null,
    grid: { present: Boolean(m.grid), withdrawnReason: m.gridWithdrawn }, standby: m.standby,
    siteMap: { shown: Boolean(m.siteFetch.site), off: m.siteMapOff },
    queue: { run: q.run, stopReason: q.stopReason, items: q.items.length, blocked: q.lastPickBlocked },
    bench: m.bench.visible ? { stateAt: m.bench.stateAt } : null,
    real: m.session.realStatus ? { at: m.realAt, pose: Boolean(m.session.realStatus.map?.pose) } : null,
  });
  const viewing = !$("v-health").hidden && !document.hidden;
  m.alarms.update(m.health.rows, performance.now(), Date.now() / 1000, { epoch: m.session.epoch, viewing });
  if (viewing) m.alarms.markSeen();
  if (m.health.key && m.alarms.version !== m.health.saved) {
    m.health.saved = m.alarms.version;
    try {
      sessionStorage.setItem(m.health.key, JSON.stringify(m.alarms.toStorage()));
    } catch {
      /* storage unavailable: the list lives for this page only */
    }
  }
}
setInterval(healthTick, 100);
// mission queue plan D3: its own 250 ms timer (animation frames stop in a hidden tab); a stop is logged once
let queueRun = m.queue.queue.run;
setInterval(() => {
  m.queue.tick();
  const q = m.queue.queue;
  if (queueRun === "running" && q.run === "stopped") log(`대기열 멈춤 · ${queueStopText(q.stopReason)}`, q.stopReason === "완료" ? "" : "warn");
  queueRun = q.run;
}, 250);
setInterval(() => {
  render(m);
  m.placement.sync();
  renderRealPanel(m, clientId); // 5c-1b: the real truck's operator panel
  m.placement.render();
  m.goto.render();
  m.operatorWait.render(); // the truck waits for this page's press: on top of everything
  renderBench(m, { rejectText }); // the bench screen, when there is one
  hubGate(m.session.benchState?.handover ?? null); // the bench console's hand-over gate beside the hub bar
  if (m.wz.open && m.session.state?.mode && ["AUTO", "TELEOP", "STOPPED"].includes(m.session.state.mode)) closeWizard();
  refreshWizard();
  const placing = !m.session.state && placementOf(m.session.realStatus);
  const heardAt = placing ? m.realAt : m.stateAt; // the operating run's pose comes with real_status
  const stale = staleness({
    stateAgeS: heardAt === null ? null : (performance.now() - heardAt) / 1000,
    poseAgeS: m.session.state?.pose?.age_s ?? null,
  });
  m.stale = m.session.state || placing ? stale.stale : false;
  $("stale-banner").hidden = !m.stale;
  $("stale-banner").textContent = stale.text;
}, 100);
bindRealPanel(m, rejectText, clientId);
m.placement = bindPlacement(m, { clientId, rejectText, askLease });
// the pick is taken only on the drive map the page draws (the site map of the goto's map id; Codex E r2 P1-3)
m.goto = bindGoto(m, { clientId, req, send, pressStop, askLease, log, mapShown: () => {
  const st = m.session.state;
  return Boolean(driveSiteMap(st, m.siteFetch.site, m.siteMapOff));
} });
m.operatorWait = bindOperatorWait(m, { clientId, askLease, rejectText, pressStop });
connectControl();
connectMedia();
$("to-new").hidden = location.pathname !== "/old"; // served by the hub, whose own page is the new one
arrive(location.hash, { find: $, showView, showTab, now: () => performance.now(), every: (f) => {
  const t = setInterval(f, 200);
  return () => clearInterval(t);
} });
requestAnimationFrame(frame);
