// The console's prototype: every value here is made up, nothing is sent anywhere. A made-up room, a truck that follows
// drawn curves, and the cards a person would see. view() says the whole task column from the state; the rest is a toy.
"use strict";
const $ = (id) => document.getElementById(id);
const css = getComputedStyle(document.documentElement);
const tok = (k) => css.getPropertyValue(`--${k}`).trim();
const C = Object.fromEntries(["ink", "soft", "line", "panel", "unseen", "floor", "wall", "go", "stop", "pallet", "drop"].map((k) => [k, tok(k)]));

// ------------------------------------------------------------------ the made-up room (m)
const ROOM = { w: 10, h: 7, res: 0.05 };
const SOLID = [[0, 0, 10, 0.12], [0, 6.88, 10, 7], [0, 0, 0.12, 7], [9.88, 0, 10, 7], [7.7, 5.3, 10, 7], [0, 4.5, 0.65, 6.2],
  [4.2, 6.3, 5.9, 7], [9.3, 1.2, 10, 2.9], [2.9, 0, 4.1, 0.45]];
const solid = (x, y) => SOLID.some(([a, b, c, d]) => x >= a && x < c && y >= b && y < d);
const [NX, NY] = [Math.round(ROOM.w / ROOM.res), Math.round(ROOM.h / ROOM.res)];
const cells = new Uint8Array(NX * NY); // 0 unseen, 1 floor, 2 wall
const total = (() => { let n = 0; for (let j = 0; j < NY; j += 1) for (let i = 0; i < NX; i += 1) if (!solid((i + 0.5) * ROOM.res, (j + 0.5) * ROOM.res)) n += 1; return n; })();
const sheet = Object.assign(document.createElement("canvas"), { width: NX, height: NY });
let sheetOld = true;
const rgb = (hex) => [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
function paintSheet() {
  const g = sheet.getContext("2d");
  const im = g.createImageData(NX, NY);
  const by = [rgb(C.unseen), rgb(C.floor), rgb(C.wall)];
  for (let k = 0; k < cells.length; k += 1) {
    const at = ((NY - 1 - Math.floor(k / NX)) * NX + (k % NX)) * 4;
    im.data.set([...by[cells[k]], cells[k] ? 255 : 0], at);
  }
  g.putImageData(im, 0, 0);
  sheetOld = false;
}
function look() { // what the LiDAR sees from here goes on the map
  for (let a = 0; a < 420; a += 1) {
    const [c, s] = [Math.cos((a * Math.PI) / 210), Math.sin((a * Math.PI) / 210)];
    for (let r = 0; r < 3.6; r += ROOM.res * 0.8) {
      const [i, j] = [Math.floor((T.x + r * c) / ROOM.res), Math.floor((T.y + r * s) / ROOM.res)];
      if (i < 0 || j < 0 || i >= NX || j >= NY) break;
      const wall = solid((i + 0.5) * ROOM.res, (j + 0.5) * ROOM.res);
      cells[j * NX + i] = wall ? 2 : 1;
      if (wall) break;
    }
  }
  sheetOld = true;
}
const seen = () => cells.reduce((n, v) => n + (v === 1), 0) / total;
const wholeMap = () => { for (let k = 0; k < cells.length; k += 1) cells[k] = solid(((k % NX) + 0.5) * ROOM.res, (Math.floor(k / NX) + 0.5) * ROOM.res) ? 2 : 1; sheetOld = true; };

// ------------------------------------------------------------------ the toy truck
const TRUCK = { front: 1.29, body: 0.93, rear: 0.17, half: 0.315 };
const T = { x: 1.7, y: 1.5, yaw: 0, v: 0, lift: 0, load: null };
const START = { x: 1.7, y: 1.5, yaw: 0 };
const ahead = (p, d) => ({ x: p.x + d * Math.cos(p.yaw), y: p.y + d * Math.sin(p.yaw), yaw: p.yaw });
function curve(a, b, back = false) { // a smooth way from pose a to pose b; back: the truck reverses along it
  const d = Math.hypot(b.x - a.x, b.y - a.y) * (back ? -1.1 : 1.25);
  const pts = [];
  for (let k = 0; k <= 60; k += 1) {
    const t = k / 60;
    const [h1, h2, h3, h4] = [2 * t ** 3 - 3 * t ** 2 + 1, t ** 3 - 2 * t ** 2 + t, -2 * t ** 3 + 3 * t ** 2, t ** 3 - t ** 2];
    const f = (p, q, m, n) => h1 * p + h2 * m * d + h3 * q + h4 * n * d;
    pts.push({ x: f(a.x, b.x, Math.cos(a.yaw), Math.cos(b.yaw)), y: f(a.y, b.y, Math.sin(a.yaw), Math.sin(b.yaw)) });
  }
  return withYaw(pts, back);
}
const line = (a, b, back = false) => withYaw(Array.from({ length: 13 }, (_, k) => ({ x: a.x + ((b.x - a.x) * k) / 12, y: a.y + ((b.y - a.y) * k) / 12 })), back);
function withYaw(pts, back) {
  pts.forEach((p, i) => {
    const [q, r] = [pts[Math.max(0, i - 1)], pts[Math.min(pts.length - 1, i + 1)]];
    p.yaw = Math.atan2(r.y - q.y, r.x - q.x) + (back ? Math.PI : 0);
  });
  return { pts, back, at: 0 };
}
const legLeft = (g) => { let d = 0; for (let i = Math.floor(g.at) + 1; i < g.pts.length; i += 1) d += Math.hypot(g.pts[i].x - g.pts[i - 1].x, g.pts[i].y - g.pts[i - 1].y); return d; };
function follow(g, speed, dt) { // true: at its end
  let go = speed * dt;
  while (go > 0 && g.at < g.pts.length - 1) {
    const i = Math.floor(g.at);
    const [p, q] = [g.pts[i], g.pts[i + 1]];
    const d = Math.hypot(q.x - p.x, q.y - p.y) || 1e-6;
    const step = Math.min(go / d, i + 1 - g.at);
    g.at += step;
    go -= step * d + 1e-9;
    const f = g.at - i;
    const turn = Math.atan2(Math.sin(q.yaw - p.yaw), Math.cos(q.yaw - p.yaw));
    Object.assign(T, { x: p.x + (q.x - p.x) * f, y: p.y + (q.y - p.y) * f, yaw: p.yaw + turn * f });
  }
  T.v = g.back ? -speed : speed;
  return g.at >= g.pts.length - 1;
}

// ------------------------------------------------------------------ the state
const S = {
  screen: "home", // home drive map move
  drive: false, // in the person's hands
  warm: 0, // the 18 s after the console is on, counted from its start and not from a press
  mapping: null, // {how: auto|hand, phase: go|draw|done, at, legs, name}
  round: null, // {jobs, k, stage, legs, wait, phase: mark|run|done}
  trouble: null, // {kind, at, was}: why it stands
  maps: [], current: null, name: "", clock: 0, camera: true, back: null,
};
const today = "12월 24일";
const MAPS = [
  { name: `${today} 오전`, size: "10.0 × 7.0 m", shape: "4,4 54,4 54,38 4,38" },
  { name: "12월 23일 시연", size: "13.0 × 7.0 m", shape: "4,8 40,8 40,3 55,3 55,36 4,36" },
];
const STAGES = [["ready", "차 위치 잡기"], ["goto", "팔레트 앞으로 가기"], ["in", "포크 넣기"], ["lift", "들기"], ["carry", "내릴 곳으로 가기"], ["down", "내려놓기"], ["home", "돌아오기"]];
const cur = () => S.round?.jobs[S.round.k];
const need = () => { const j = S.round?.jobs.at(-1); return !j ? null : !j.pallet ? "pallet" : !j.drop ? "drop" : null; };
const running = () => S.round?.phase === "run";
const exploring = () => S.mapping?.phase === "go" && S.mapping.how === "auto";
const byHand = () => (S.screen === "drive" && S.drive) || (S.screen === "map" && S.mapping?.phase === "go" && S.mapping.how === "hand");
const moving = () => !S.trouble && (running() || exploring());

// ------------------------------------------------------------------ what a press does
const ACT = {
  home() { S.screen = "home"; S.drive = false; closeCare(); if (!["go", "draw", "done"].includes(S.mapping?.phase)) S.mapping = null; if (S.round?.phase === "done") S.round = null; },
  drive() {
    S.screen = "drive";
    if (!running() && !exploring()) S.drive = true;
  },
  takeover() { S.round = null; S.mapping = null; S.trouble = null; T.load = null; ACT.drive(); },
  map() { S.screen = "map"; S.drive = false; S.mapping ??= { phase: "choose" }; S.name ||= `${today} ${S.maps.length ? "오후" : "오전"}`; },
  move() {
    if (!S.current) { ACT.map(); return; }
    S.screen = "move"; S.drive = false;
    S.round ??= { phase: "mark", jobs: [{}], k: 0, home: { x: T.x, y: T.y, yaw: T.yaw } };
  },
  auto() {
    cells.fill(0);
    const way = [[3.4, 1.7], [6.0, 1.5], [8.1, 1.6], [8.5, 3.3], [7.0, 4.3], [5.2, 4.9], [3.0, 5.4], [1.7, 4.4], [1.2, 2.9], [1.7, 1.5]];
    let p = { x: T.x, y: T.y, yaw: T.yaw };
    const legs = way.map(([x, y], i) => { const n = way[i + 1] ?? [3.4, 1.6]; const q = { x, y, yaw: Math.atan2(n[1] - (i ? way[i - 1][1] : p.y), n[0] - (i ? way[i - 1][0] : p.x)) }; const g = curve(p, q); p = q; return g; });
    S.mapping = { phase: "go", how: "auto", legs, at: 0 };
  },
  hand() { cells.fill(0); S.mapping = { phase: "go", how: "hand", at: 0 }; S.drive = true; },
  draw() { S.trouble = null; S.drive = false; S.mapping = { phase: "draw", at: 0 }; },
  adopt() { // the press goes on to what the map was made for
    S.current = { name: S.name || today, size: "10.0 × 7.0 m", shape: "4,4 44,4 44,12 54,12 54,38 4,38" };
    S.maps.unshift(S.current); S.name = ""; S.mapping = null; S.round = null;
    ACT.move();
  },
  again() { S.mapping = { phase: "choose" }; },
  start() { const r = S.round; r.jobs = r.jobs.filter((j) => j.pallet && j.drop); Object.assign(r, { phase: "run", k: r.jobs.findIndex((j) => !j.done), stage: "ready", legs: null }); },
  more() { S.round.jobs.push({}); },
  finish() { T.load = null; S.trouble = null; S.round = null; ACT.home(); },
  next() { S.round = null; ACT.move(); },
  resume() {
    const kind = S.trouble?.kind;
    S.trouble = null;
    if (kind === "fault") S.warm = 0.9;
  },
  care() { $("care").hidden = !$("care").hidden; },
  fit() { V.user = false; },
  "zoom-in"() { zoom(1.3); }, "zoom-out"() { zoom(1 / 1.3); },
};
const closeCare = () => { $("care").hidden = true; };
function stop() {
  if (S.trouble?.kind === "link") return;
  T.v = 0;
  if (running() || exploring() || byHand()) S.trouble = { kind: "stop", at: S.clock };
  else S.flash = S.clock; // standing already
}

// ------------------------------------------------------------------ the one card, from the state
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const ICON = {
  drive: '<svg viewBox="0 0 44 44"><circle cx="22" cy="22" r="17"/><circle cx="22" cy="22" r="4.5"/><path d="M5.5 19h12M26.500 19h12M22 26.500V39"/></svg>',
  map: '<svg viewBox="0 0 44 44"><path d="M5 9h20v8h14v20H5z"/><path d="M12 30c4-8 10-1 13-7" stroke-dasharray="3 4"/><circle cx="29" cy="24" r="2.500"/></svg>',
  move: '<svg viewBox="0 0 44 44"><path d="M4 32h34M8 32v6M21 32v6M34 32v6M4 38h34"/><rect x="10" y="12" width="22" height="16"/><path d="M21 12v6"/></svg>',
};
const choice = (act, icon, name, say, moves = false) => `<button class="choice${moves ? " moves" : ""}" type="button" data-act="${act}">${ICON[icon]}<b>${name}</b><span>${say}</span></button>`;
const steps = (list, now) => `<ol class="steps">${list.map(([key, name], i) => `<li class="${i < now ? "done" : i === now ? "now" : ""}"${i === now ? ' aria-current="step"' : ""}>${name}<em${i === now ? ' data-live="left"' : ""}></em></li>`).join("")}</ol>`;
const HANDS = (ready) => `<div class="hands${ready ? "" : " off"}"><div class="joy" id="joy" aria-label="누른 채 밀면 그쪽으로 갑니다"><span>앞으로</span><span>뒤로</span><div class="knob" id="knob"></div></div>
  <div class="forks"><button type="button" data-fork="1">포크 올리기</button><b data-live="lift"></b><button type="button" data-fork="-1">포크 내리기</button></div></div>`;
const KEYS = `<dl class="keys"><dt>키보드</dt><dd>W S 앞뒤, A D 방향, R F 포크</dd><dt>게임패드</dt><dd>R2 앞, L2 뒤, 왼쪽 스틱 방향, R1 L1 포크</dd></dl>`;
const jobList = (r) => `<ul class="jobs">${r.jobs.map((j, i) => `<li>${j.pallet ? `<span class="tag p">팔레트 ${i + 1}</span>` : `<span class="tag none">팔레트 ${i + 1} 아직</span>`}${j.drop ? `<span class="tag d">내릴 곳 ${i + 1}</span>` : j.pallet ? `<span class="tag none">내릴 곳 ${i + 1} 아직</span>` : ""}${j.pallet ? `<button type="button" data-act="drop-job" data-k="${i}">지우기</button>` : ""}</li>`).join("")}</ul>`;
const carrying = () => (T.load ? "팔레트를 들고 있습니다. " : "");
const onward = () => (running() ? { ready: "이어 가면 하던 일을 마저 합니다.", goto: "이어 가면 팔레트 앞으로 갑니다.", in: "이어 가면 포크를 마저 넣습니다.", lift: "이어 가면 팔레트를 듭니다.", carry: "이어 가면 내릴 곳으로 갑니다.", down: "이어 가면 마저 내려놓습니다.", home: "이어 가면 처음 자리로 돌아옵니다." }[S.round.stage]
  : exploring() ? "지금까지 본 곳은 남아 있습니다. 이어 가면 안 본 곳부터 돕니다." : "이어 가면 바로 몰 수 있습니다.");

function troubleView() {
  const k = S.trouble.kind;
  const go = { label: "이어 가기", act: "resume", moves: true };
  const side = running() ? [["finish", "그만하기"]] : exploring() ? [["draw", "여기까지로 지도 만들기"]] : [];
  const red = { tone: "stop", word: "차가 멈춰 있습니다" };
  if (k === "stop") return { ...red, title: "STOP 을 눌러 멈췄습니다", text: carrying() + onward(), go, side };
  if (k === "wheel") return { ...red, title: "왼쪽 바퀴가 걸려 멈췄습니다", text: `바퀴에 걸린 것을 빼고 누르세요. ${carrying()}${onward()}`, go, side };
  if (k === "fault") return { ...red, title: "바퀴 모터에 전류가 너무 많이 흘러 멈췄습니다", text: `차가 무언가를 밀고 있지 않은지 보세요. ${onward()}`, go, side };
  if (k === "away") return { tone: "idle", word: "차가 서 있습니다", title: "다른 창을 보는 동안 멈춰 두었습니다", text: "이 창으로 돌아왔으니 이어서 몰 수 있습니다.", go, side };
  if (k === "late") return { tone: "idle", word: "차가 서서 기다립니다", title: "연결이 돌아왔습니다", text: `${carrying()}${onward()} 오래 끊겨 있어서 스스로 움직이지 않고 기다렸습니다.`, go, side };
  if (k === "link") {
    const self = running() || exploring();
    return { tone: "stop", word: "다시 잇는 중입니다", title: '차와 끊겼습니다 <span data-live="gone"></span>', text: self ? "차는 하던 일을 계속하고 있을 수 있습니다. 다시 잇고 있습니다." : "차는 1초 안에 스스로 섭니다. 다시 잇고 있습니다.",
      mid: '<p class="note">10초 안에 돌아오면 누르지 않아도 이어집니다. 지도에 보이는 차는 끊기기 전 자리입니다.</p>', far: "지금은 차에 닿지 않습니다" };
  }
  if (k === "hung") return { tone: "stop", word: "차가 대답하지 않습니다", title: "차의 프로그램이 멈춰 다시 켜고 있습니다", text: "20초쯤 걸립니다. 차가 움직이고 있으면 차의 전원 스위치를 끄세요.", mid: '<div class="meter"><i data-live="hung"></i></div>', far: "지금은 차에 닿지 않습니다" };
  if (k === "other") return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "태블릿에서 차를 몰고 있습니다", text: "그 화면에서 [처음] 으로 나가면 여기서 바로 몰 수 있습니다. STOP 은 여기서도 됩니다." };
  if (k === "where") return { tone: "idle", word: "차가 서 있습니다", title: "차가 어디에 있나요?", text: "지도에 맞는 자리가 두 곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요. 누르면 하던 일을 이어 갑니다.", side };
  return null;
}

function view() {
  if (S.trouble) return troubleView();
  const still = { tone: "idle", word: "차가 서 있습니다" };
  const self = { tone: "self", word: "차가 스스로 움직입니다" };
  if (S.screen === "home") {
    const at = running() ? `<div class="doing"><b>팔레트를 옮기고 있습니다</b>${STAGES.find(([x]) => x === S.round.stage)[1]}</div>` : exploring() ? '<div class="doing"><b>지도를 만들고 있습니다</b>방을 돌고 있습니다</div>' : S.mapping?.phase === "draw" ? '<div class="doing"><b>지도를 만들고 있습니다</b>그리는 중입니다</div>' : S.mapping?.phase === "done" ? '<div class="doing"><b>지도가 다 됐습니다</b>[지도 만들기] 를 눌러 보고 쓰세요</div>' : "";
    return { ...(moving() ? self : still), title: "무엇을 할까요?", text: "", mid: `${at}<div class="choices">${choice("drive", "drive", "운전하기", "키보드, 게임패드, 화면으로 몹니다")}${choice("map", "map", "지도 만들기", S.current ? "새로 만들거나 다른 지도로 바꿉니다" : "아직 지도가 없습니다. 여기서 시작하세요")}${choice("move", "move", "팔레트 옮기기", S.current ? "지도에서 자리를 찍으면 차가 옮깁니다" : "지도를 먼저 만들어야 합니다")}</div>` };
  }
  if (S.screen === "drive") {
    if (!S.drive) return { ...self, title: running() ? "지금 팔레트를 옮기고 있습니다" : "지금 지도를 만들고 있습니다", text: "직접 몰려면 하던 일을 멈춰야 합니다.", go: { label: "멈추고 직접 몰기", act: "takeover" }, side: [[running() ? "move" : "map", "하던 일 보기"]] };
    if (S.warm < 1) return { ...still, title: "차를 준비하고 있습니다", text: '<span data-live="wake"></span> 뒤에 몰 수 있습니다.', mid: `<div class="meter"><i data-live="ready"></i></div>${HANDS(false)}${KEYS}` };
    return { tone: "hand", word: "지금 몰 수 있습니다", title: "직접 몰고 있습니다", text: '손을 떼면 바로 섭니다. <span data-live="speed"></span>', mid: HANDS(true) + KEYS };
  }
  if (S.screen === "map") {
    const m = S.mapping;
    const plan = [["go", m.how === "hand" ? "방을 한 바퀴 돌기" : "방 둘러보기"], ["draw", "지도 그리기"], ["done", "지도 보고 쓰기"]];
    if (m.phase === "choose") {
      return { ...still, title: "지도를 만들까요?", text: "차가 지나갈 바닥에서 팔레트와 낮은 물건을 치우세요. 차는 허리보다 낮은 물건을 못 봅니다.",
        mid: `<div class="choices">${choice("auto", "map", "자동으로 만들기", "차가 스스로 방을 돕니다. 5분쯤 걸립니다", true)}${choice("hand", "drive", "내가 몰면서 만들기", "벽을 따라 한 바퀴 돌면 됩니다")}</div>
        <label class="name">지도 이름<input id="name" value="${esc(S.name)}" maxlength="30"></label>
        ${S.maps.length ? `<h3>만들어 둔 지도로 바꾸기</h3><div class="maps">${S.maps.map((p, i) => `<button class="mapitem" type="button" data-act="use" data-k="${i}" aria-pressed="${p === S.current}"><svg viewBox="0 0 58 42"><polygon points="${p.shape}"/></svg><span><b>${esc(p.name)}</b>${p.size}</span>${p === S.current ? "쓰는 중" : ""}</button>`).join("")}</div>` : ""}` };
    }
    if (m.phase === "go" && m.how === "auto") {
      return { ...self, title: "방을 둘러보고 있습니다", text: '방의 <b data-live="seen"></b>를 봤습니다. 다 보면 처음 자리로 돌아와 스스로 지도를 그립니다.', mid: `<div class="meter"><i data-live="seenbar"></i></div>${steps(plan, 0)}`, side: [["draw", "여기까지로 지도 만들기"]] };
    }
    if (m.phase === "go") {
      const on = S.warm >= 1;
      return { ...(on ? { tone: "hand", word: "지금 몰 수 있습니다" } : still), title: on ? "벽을 따라 한 바퀴 도세요" : "차를 준비하고 있습니다", text: on ? '지도의 회색이 아직 안 본 곳입니다. 방의 <b data-live="seen"></b>를 봤습니다.' : '<span data-live="wake"></span> 뒤에 몰 수 있습니다.', mid: HANDS(on), go: on ? { label: "다 돌았어요", act: "draw" } : null };
    }
    if (m.phase === "draw") return { ...still, title: "지도를 그리고 있습니다", text: '3분쯤 걸립니다. <span data-live="elapsed"></span> 지났습니다. 그동안 팔레트를 놓아도 됩니다.', mid: `<div class="meter"><i data-live="drawbar"></i></div>${steps(plan, 1)}` };
    return { ...still, title: "지도가 다 됐습니다", text: "왼쪽 지도의 벽 모양이 방과 같으면 그대로 쓰세요.", go: { label: "이 지도 쓰기", act: "adopt" }, side: [["again", "다시 만들기"]] };
  }
  const r = S.round;
  if (r.phase === "mark") {
    const what = need();
    const n = r.jobs.length;
    if (what === "pallet") return { ...still, title: `${n > 1 ? `${n}번째 ` : ""}팔레트가 있는 자리를 누르세요`, text: "포크가 들어갈 앞면을 누른 채, 포크가 들어갈 쪽으로 끕니다.", mid: n > 1 ? jobList(r) : "", side: n > 1 ? [["drop-last", "더 안 옮기기"]] : [] };
    if (what === "drop") return { ...still, title: "내릴 곳을 누르세요", text: "팔레트를 놓을 자리를 누른 채, 차가 들어갈 쪽으로 끕니다.", mid: jobList(r) };
    return { ...still, title: n > 1 ? `${n}개를 차례로 옮깁니다` : "이대로 옮길까요?", text: "틀린 자리는 지도에서 끌어 고치세요. 끝나면 노란 점선 자리로 돌아옵니다.", mid: jobList(r), go: { label: "시작", act: "start", moves: true }, side: [["more", "팔레트 하나 더"]] };
  }
  if (r.phase === "run") {
    const last = r.k === r.jobs.length - 1;
    const list = STAGES.filter(([x]) => (last || x !== "home") && (r.k === 0 || x !== "ready"));
    const say = { ready: "차 위치를 잡고 있습니다", goto: "팔레트 앞으로 가고 있습니다", in: "포크를 넣고 있습니다", lift: "팔레트를 들고 있습니다", carry: "내릴 곳으로 가고 있습니다", down: "팔레트를 내려놓고 있습니다", home: "처음 자리로 돌아오고 있습니다" }[r.stage];
    return { ...self, title: say, text: r.stage === "ready" ? "앞뒤로 조금 움직여 지도에서 제 자리를 찾습니다." : r.jobs.length > 1 ? `${r.jobs.length}개 가운데 ${r.k + 1}번째입니다.` : "", mid: steps(list, list.findIndex(([x]) => x === r.stage)), side: [["finish", "그만하기"]] };
  }
  return { ...still, title: r.jobs.length > 1 ? `${r.jobs.length}개를 다 옮겼습니다` : "다 옮겼습니다", text: "차가 처음 자리로 돌아왔습니다.", go: { label: "더 옮기기", act: "next" }, side: [["home", "처음으로"]] };
}

let shown = "";
function draw() {
  const v = view();
  const card = `<h2>${v.title}</h2>${v.text ? `<p>${v.text}</p>` : ""}${v.mid ?? ""}`;
  const press = `${v.go ? `<button class="go${v.go.moves ? " moves" : ""}" type="button" data-act="${v.go.act}">${v.go.label}</button>` : ""}${(v.side ?? []).map(([a, l]) => `<button class="plain" type="button" data-act="${a}">${l}</button>`).join("")}`;
  if (shown !== card + press) {
    shown = card + press;
    if (joy.id !== null) letGo();
    $("card").innerHTML = card;
    $("press").innerHTML = press;
  }
  $("tape").dataset.tone = v.tone;
  if ($("tapeword").textContent !== v.word) $("tapeword").textContent = v.word;
  const gone = ["link", "hung"].includes(S.trouble?.kind);
  $("stop").toggleAttribute("data-far", gone);
  $("stopnote").textContent = v.far ?? "Esc 키도 됩니다";
  $("stopnote").className = v.far ? "" : "key";
  $("veil").hidden = !gone;
  $("link").toggleAttribute("data-bad", gone);
  $("link").lastElementChild.textContent = gone ? "끊김" : "연결됨";
  $("bat").toggleAttribute("data-bad", Boolean(S.low));
  $("bat").lastElementChild.textContent = S.low ? "11.1 V 충전하세요" : "12.6 V";
  $("back").hidden = S.screen === "home" && $("care").hidden;
  $("where").textContent = !$("care").hidden ? "정비" : { home: "지게차", drive: "운전하기", map: "지도 만들기", move: "팔레트 옮기기" }[S.screen];
  $("mapname").textContent = S.current && !["go", "draw", "done"].includes(S.mapping?.phase) ? `지도: ${S.current.name}` : "";
  $("cam").hidden = !(S.camera && !gone && ((byHand() && S.warm >= 1) || (running() && ["goto", "in"].includes(S.round.stage))));
  live();
}
const clockText = (s) => `${Math.floor(s / 60)}분 ${String(Math.floor(s % 60)).padStart(2, "0")}초`;
function live() {
  const set = (k, text) => document.querySelectorAll(`[data-live="${k}"]`).forEach((e) => { if (e.textContent !== text) e.textContent = text; });
  const bar = (k, f) => document.querySelectorAll(`[data-live="${k}"]`).forEach((e) => { e.style.width = `${Math.round(Math.min(1, f) * 100)}%`; });
  const part = seen();
  set("speed", `지금 초속 ${Math.abs(T.v).toFixed(1)} m 입니다.`);
  set("lift", `${Math.round(T.lift * 100)} cm`);
  set("seen", `${Math.round(part * 100)} %`);
  bar("seenbar", part);
  set("wake", `${Math.max(1, Math.ceil((1 - S.warm) * 18))}초`);
  bar("ready", S.warm);
  if (S.mapping?.phase === "draw") { set("elapsed", clockText(S.mapping.at * 20)); bar("drawbar", S.mapping.at / 9); }
  if (S.trouble) { set("gone", `${Math.floor(S.clock - S.trouble.at)}초`); bar("hung", (S.clock - S.trouble.at) / 6); }
  if (running()) {
    const left = (S.round.legs ?? []).reduce((d, g) => d + legLeft(g), 0);
    set("left", ["lift"].includes(S.round.stage) ? `${Math.round(T.lift * 100)} cm` : left > 0.05 ? `${left.toFixed(1)} m 남음` : "");
  } else set("left", S.mapping?.phase === "go" ? clockText(S.mapping.at * 8) : "");
}

// ------------------------------------------------------------------ time goes on
const hands = { x: 0, y: 0, fork: 0 };
const keys = {};
function readHands() {
  let [y, x, fork] = [(keys.KeyW ? 1 : 0) - (keys.KeyS ? 1 : 0), (keys.KeyD ? 1 : 0) - (keys.KeyA ? 1 : 0), (keys.KeyR ? 1 : 0) - (keys.KeyF ? 1 : 0)];
  const pad = [...(navigator.getGamepads?.() ?? [])].find((p) => p?.connected && p.mapping === "standard");
  if (pad) {
    y ||= pad.buttons[7].value - pad.buttons[6].value;
    x ||= Math.abs(pad.axes[0]) > 0.12 ? pad.axes[0] : 0;
    fork ||= (pad.buttons[5].pressed ? 1 : 0) - (pad.buttons[4].pressed ? 1 : 0);
    if (pad.buttons[1].pressed && !hands.pad) stop();
    hands.pad = pad.buttons[1].pressed;
  }
  return { x: x || hands.x, y: y || hands.y, fork: fork || hands.fork };
}
const blocked = (p) => [[1.29, 0.3], [1.29, -0.3], [0.6, 0.3], [0.6, -0.3], [-0.17, 0.3], [-0.17, -0.3]].some(([a, b]) => solid(p.x + a * Math.cos(p.yaw) - b * Math.sin(p.yaw), p.y + a * Math.sin(p.yaw) + b * Math.cos(p.yaw)));

function roundStep(dt) {
  const r = S.round;
  const j = cur();
  const at = (f, d) => ahead({ ...f }, d);
  const plans = {
    ready: () => [line(T, ahead(T, 0.3)), line(ahead(T, 0.3), T, true)],
    goto: () => [curve(T, at(j.pallet, -2.0))], in: () => [line(at(j.pallet, -2.0), at(j.pallet, -0.96))], lift: () => [],
    carry: () => { const out = at(j.pallet, -1.9); return [line(T, out, true), curve(out, at(j.drop, -2.0)), line(at(j.drop, -2.0), at(j.drop, -0.96))]; },
    down: () => [], home: () => [curve(T, r.home)],
  };
  r.legs ??= plans[r.stage]();
  const next = () => { const i = STAGES.findIndex(([x]) => x === r.stage); Object.assign(r, { stage: STAGES[i + 1]?.[0], legs: null }); };
  if (r.stage === "lift") { T.v = 0; T.lift = Math.min(0.1, T.lift + dt * 0.05); if (T.lift > 0.02) T.load = r.k + 1; if (T.lift >= 0.1) next(); return; }
  if (r.stage === "down" && T.lift > 0) { T.v = 0; T.lift = Math.max(0, T.lift - dt * 0.05); if (T.lift === 0) { T.load = null; j.done = true; r.legs = [line(T, at(j.drop, -1.9), true)]; } return; }
  if (r.legs.length && follow(r.legs[0], r.stage === "in" || r.legs[0].back ? 0.35 : 0.75, dt)) r.legs.shift();
  if (r.legs.length) return;
  if (r.stage === "down" && r.k < r.jobs.length - 1) Object.assign(r, { k: r.k + 1, stage: "goto", legs: null });
  else if (r.stage === "home") { T.v = 0; r.phase = "done"; } else next();
}
function step(dt) {
  S.clock += dt;
  if (S.trouble) {
    T.v = 0;
    const on = S.clock - S.trouble.at;
    if (S.trouble.kind === "link" && on > S.trouble.for) { if (S.trouble.for > 10) S.trouble = running() || exploring() || byHand() ? { kind: "late", at: S.clock } : null; else S.trouble = null; }
    if (S.trouble?.kind === "hung" && on > 6) S.warm = 1;
    if (S.trouble?.kind === "hung" && on > 6) S.trouble = running() || exploring() || byHand() ? { kind: "late", at: S.clock } : null;
    return;
  }
  S.warm = Math.min(1, S.warm + dt / 4);
  if (byHand() && S.warm >= 1) {
    const h = readHands();
    T.v += (h.y * 0.6 - T.v) * Math.min(1, dt * 6);
    if (Math.abs(T.v) < 0.01) T.v = 0;
    const yaw = T.yaw - T.v * h.x * 0.75 * dt;
    const p = { x: T.x + T.v * Math.cos(yaw) * dt, y: T.y + T.v * Math.sin(yaw) * dt, yaw };
    if (blocked(p)) T.v = 0; else Object.assign(T, p);
    T.lift = Math.max(0, Math.min(0.28, T.lift + h.fork * 0.06 * dt));
  } else if (!running() && !exploring()) T.v = 0;
  const m = S.mapping;
  if (m && m.phase !== "choose") m.at += dt;
  if (m?.phase === "go") {
    if (m.how === "auto") {
      if (follow(m.legs[0], 0.95, dt)) m.legs.shift();
      if (!m.legs.length) { look(); S.mapping = { phase: "draw", at: 0 }; }
    }
    if (!(m.tick > S.clock)) { look(); m.tick = S.clock + 0.12; }
  } else if (m?.phase === "draw" && m.at > 9) {
    wholeMap();
    S.mapping = { phase: "done", at: 0 };
  }
  if (running()) roundStep(dt);
}

// ------------------------------------------------------------------ the map
const cv = $("map");
const g = cv.getContext("2d");
const V = { s: 80, cx: 5, cy: 3.5, w: 1, h: 1, user: false };
const px = (x, y) => [V.w / 2 + (x - V.cx) * V.s, V.h / 2 - (y - V.cy) * V.s];
const mx = (a, b) => ({ x: V.cx + (a - V.w / 2) / V.s, y: V.cy - (b - V.h / 2) / V.s });
const zoom = (f) => { V.user = true; V.s = Math.max(24, Math.min(400, V.s * f)); };
function frame() {
  const rc = cv.getBoundingClientRect();
  const dpr = devicePixelRatio || 1;
  if (cv.width !== Math.round(rc.width * dpr) || cv.height !== Math.round(rc.height * dpr)) [cv.width, cv.height] = [Math.round(rc.width * dpr), Math.round(rc.height * dpr)];
  [V.w, V.h] = [rc.width, rc.height];
  if (!V.user) Object.assign(V, { s: Math.min((V.w - 36) / ROOM.w, (V.h - 36) / ROOM.h), cx: 5, cy: 3.5 });
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.fillStyle = C.unseen;
  g.fillRect(0, 0, V.w, V.h);
  if (sheetOld) paintSheet();
  g.imageSmoothingEnabled = false;
  const [x0, y0] = px(0, ROOM.h);
  g.drawImage(sheet, x0, y0, ROOM.w * V.s, ROOM.h * V.s);
  g.lineJoin = g.lineCap = "round";
  const marking = S.screen === "move" && S.round;
  if (moving()) for (const [i, leg] of (running() ? S.round.legs ?? [] : S.mapping.legs.slice(0, 2)).entries()) way(leg, i);
  if (marking) {
    const r = S.round;
    if (r.phase !== "done") place(r.home, C.go);
    r.jobs.forEach((j, i) => { if (j.drop) dropPlace(j.drop, i + 1, j.done); });
    r.jobs.forEach((j, i) => { if (j.pallet && !(T.load === i + 1)) pallet(j.done ? j.drop : j.pallet, i + 1, j.done); });
    r.jobs.forEach((j) => { if (j.pallet && j.drop && r.phase === "mark") link(j.pallet, j.drop); });
  }
  if (S.trouble?.kind === "where") WHERE.forEach((p, i) => { truck(p, 0.9); tag(ahead(p, 0.4), `${i + 1}`, C.ink); });
  else truck(T, 1);
}
const poly = (pts) => { g.beginPath(); pts.forEach(([x, y], i) => (i ? g.lineTo(...px(x, y)) : g.moveTo(...px(x, y)))); };
const local = (p, pts) => pts.map(([a, b]) => [p.x + a * Math.cos(p.yaw) - b * Math.sin(p.yaw), p.y + a * Math.sin(p.yaw) + b * Math.cos(p.yaw)]);
function way(leg, i) {
  poly(leg.pts.slice(Math.floor(leg.at)).map((p) => [p.x, p.y]));
  g.strokeStyle = C.ink; g.globalAlpha = i ? 0.35 : 0.8; g.lineWidth = 3; g.setLineDash(leg.back ? [3, 8] : []); g.stroke(); g.setLineDash([]); g.globalAlpha = 1;
}
function place(p, color) { // where it comes back to
  poly(local(p, [[1.29, 0.33], [1.29, -0.33], [-0.17, -0.33], [-0.17, 0.33]])); g.closePath();
  g.setLineDash([9, 6]); g.lineWidth = 3; g.strokeStyle = tok("go-deep") || color; g.stroke(); g.setLineDash([]);
}
function truck(p, a) {
  g.globalAlpha = a;
  const { front, body, rear, half } = TRUCK;
  g.fillStyle = C.ink;
  for (const s of [1, -1]) { poly(local(p, [[body, s * 0.2], [front, s * 0.2], [front, s * 0.09], [body, s * 0.09]])); g.closePath(); g.fill(); }
  if (T.load && p === T) { const q = ahead(p, 0.96); box(q, true); }
  poly(local(p, [[body, half - 0.05], [body, 0.05 - half], [body - 0.08, -half], [-rear, -half], [-rear, half], [body - 0.08, half]])); g.closePath();
  g.fillStyle = C.go; g.strokeStyle = C.ink; g.lineWidth = 2.5; g.fill(); g.stroke();
  poly(local(p, [[body - 0.1, 0.24], [body - 0.1, -0.24]])); g.lineWidth = Math.max(4, 0.07 * V.s); g.stroke(); // the mast
  poly(local(p, [[0.28, 0.12], [0.52, 0], [0.28, -0.12]])); g.lineWidth = 3; g.stroke(); // which way it looks
  g.globalAlpha = 1;
}
const D = { deep: 0.295, half: 0.2275 };
const tailAt = () => -Math.max(0.75, 48 / V.s); // long enough for a finger on a small map
function box(f) { // a pallet: its boards across the forks
  poly(local(f, [[0, D.half], [D.deep, D.half], [D.deep, -D.half], [0, -D.half]])); g.closePath(); g.fillStyle = C.pallet; g.fill(); g.strokeStyle = "#fff"; g.lineWidth = 1.5;
  for (const a of [0.33, 0.66]) { poly(local(f, [[D.deep * a, D.half], [D.deep * a, -D.half]])); g.stroke(); }
}
function arrow(f, color) {
  const [tail, tip] = local(f, [[tailAt(), 0], [-0.08, 0]]);
  poly([tail, tip]); g.strokeStyle = color; g.lineWidth = 4; g.stroke();
  poly(local(f, [[-0.24, 0.12], [-0.08, 0], [-0.24, -0.12]])); g.stroke();
  if (S.round?.phase === "mark") { const [a, b] = px(...tail); g.beginPath(); g.arc(a, b, 9, 0, 7); g.fillStyle = "#fff"; g.fill(); g.stroke(); }
}
function tag(p, text, color, hollow = false) {
  g.font = `600 15px ${css.getPropertyValue("--face")}`;
  const w = g.measureText(text).width + 16;
  const [a, b] = px(p.x, p.y);
  g.beginPath(); g.roundRect(a - w / 2, b - 13, w, 26, 4); g.fillStyle = hollow ? "#fff" : color; g.fill(); if (hollow) { g.strokeStyle = color; g.lineWidth = 2; g.stroke(); }
  g.fillStyle = hollow ? color : "#fff"; g.textAlign = "center"; g.textBaseline = "middle"; g.fillText(text, a, b + 1);
}
const beside = (f) => { const q = ahead(f, 0.15); const up = 34 / V.s + 0.24; return { x: q.x, y: q.y + up }; };
function pallet(f, n, done) { if (!done) arrow(f, C.pallet); box(f); tag(beside(f), done ? `팔레트 ${n} 놓음` : `팔레트 ${n}`, C.pallet); }
function dropPlace(f, n, done) {
  if (done) return;
  arrow(f, C.drop);
  poly(local(f, [[0, D.half + 0.05], [D.deep + 0.05, D.half + 0.05], [D.deep + 0.05, -D.half - 0.05], [0, -D.half - 0.05]])); g.closePath();
  g.fillStyle = "#fff"; g.fill(); g.strokeStyle = C.drop; g.lineWidth = 3; g.setLineDash([7, 5]); g.stroke(); g.setLineDash([]);
  tag(beside(f), `내릴 곳 ${n}`, C.drop, true);
}
function link(a, b) { poly([[a.x, a.y], [b.x, b.y]]); g.strokeStyle = C.soft; g.lineWidth = 2; g.setLineDash([2, 8]); g.stroke(); g.setLineDash([]); }
const WHERE = [{ x: 3.0, y: 2.0, yaw: 0 }, { x: 6.9, y: 4.4, yaw: Math.PI }];

function camera() { // a made-up picture: floor, wall and the pallet it looks at
  if ($("cam").hidden) return;
  const c = $("camview").getContext("2d");
  c.fillStyle = "#cfd6d8"; c.fillRect(0, 0, 320, 200); c.fillStyle = "#8d979b"; c.fillRect(0, 84, 320, 116); c.fillStyle = "#6f7a7f"; c.fillRect(0, 80, 320, 5);
  if (running()) { const d = Math.max(0.35, (S.round.legs?.[0] ? legLeft(S.round.legs[0]) : 0) + (S.round.stage === "goto" ? 1 : 0.1)); const s = Math.min(150, 90 / d); c.fillStyle = "#2f5f9f"; c.fillRect(160 - s / 2, 90 + s * 0.25, s, s * 0.32); c.fillStyle = "#16242c"; for (const a of [-0.33, 0.09]) c.fillRect(160 + a * s, 90 + s * 0.35, s * 0.24, s * 0.16); }
  c.fillStyle = "#16242c"; c.fillRect(96, 172, 34, 28); c.fillRect(190, 172, 34, 28);
}

// ------------------------------------------------------------------ hands on the map
const ptr = new Map();
let drag = null;
const at = (e) => { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
function take(a, b) { // the mark under a press: its tail turns it, its body moves it
  if (S.round?.phase !== "mark" || S.screen !== "move") return null;
  const near = (p, r) => { const [c, d] = px(p.x, p.y); return Math.hypot(a - c, b - d) < r; };
  for (const j of [...S.round.jobs].reverse()) for (const what of ["drop", "pallet"]) if (j[what] && near(ahead(j[what], tailAt()), 22)) return { f: j[what], how: "turn" };
  for (const j of [...S.round.jobs].reverse()) for (const what of ["drop", "pallet"]) if (j[what] && near(ahead(j[what], 0.1), 30)) return { f: j[what], how: "move" };
  return null;
}
cv.addEventListener("pointerdown", (e) => {
  cv.setPointerCapture(e.pointerId);
  const [a, b] = at(e);
  ptr.set(e.pointerId, [a, b]);
  if (ptr.size === 2) { if (drag?.made) delete drag.job[drag.what]; drag = null; return; }
  const p = mx(a, b);
  if (S.trouble?.kind === "where") { const k = WHERE.findIndex((w) => Math.hypot(ahead(w, 0.5).x - p.x, ahead(w, 0.5).y - p.y) < 1); if (k >= 0) { Object.assign(T, WHERE[k]); if (S.round) S.round.legs = null; S.trouble = null; } return; }
  if (S.trouble) return;
  const held = e.button === 0 && take(a, b);
  const what = e.button === 0 && S.screen === "move" && S.round?.phase === "mark" ? need() : null;
  if (held) drag = held;
  else if (what) {
    const job = S.round.jobs.at(-1);
    job[what] = { x: p.x, y: p.y, yaw: Math.atan2(p.y - T.y, p.x - T.x) }; // no drag: away from the truck
    drag = { f: job[what], how: "aim", from: [a, b], made: true, job, what };
  } else drag = { how: "pan" };
});
cv.addEventListener("pointermove", (e) => {
  const was = ptr.get(e.pointerId);
  if (!was) return;
  const [a, b] = at(e);
  if (ptr.size === 2) {
    const other = [...ptr].find(([id]) => id !== e.pointerId)[1];
    zoom(Math.hypot(a - other[0], b - other[1]) / Math.max(20, Math.hypot(was[0] - other[0], was[1] - other[1])));
    V.cx -= (a - was[0]) / 2 / V.s; V.cy += (b - was[1]) / 2 / V.s;
  } else if (drag?.how === "pan") { V.user = true; V.cx -= (a - was[0]) / V.s; V.cy += (b - was[1]) / V.s; }
  else if (drag) {
    const p = mx(a, b);
    if (drag.how === "move") { drag.f.x += (a - was[0]) / V.s; drag.f.y -= (b - was[1]) / V.s; }
    else if (drag.how === "turn") drag.f.yaw = Math.atan2(drag.f.y - p.y, drag.f.x - p.x);
    else if (Math.hypot(a - drag.from[0], b - drag.from[1]) > 12) drag.f.yaw = Math.atan2(p.y - drag.f.y, p.x - drag.f.x);
  }
  ptr.set(e.pointerId, [a, b]);
});
const off = (e) => { ptr.delete(e.pointerId); drag = null; };
cv.addEventListener("pointerup", off);
cv.addEventListener("pointercancel", off);
cv.addEventListener("contextmenu", (e) => e.preventDefault());
cv.addEventListener("wheel", (e) => { e.preventDefault(); const [a, b] = at(e); const p = mx(a, b); zoom(e.deltaY < 0 ? 1.12 : 1 / 1.12); const q = mx(a, b); V.cx += p.x - q.x; V.cy += p.y - q.y; }, { passive: false });

// ------------------------------------------------------------------ presses, the stick, the keys
const joy = { id: null };
function letGo() { joy.id = null; hands.x = hands.y = hands.fork = 0; const k = $("knob"); if (k) k.style.transform = ""; }
function stick(e) {
  const r = $("joy").getBoundingClientRect();
  let [x, y] = [(e.clientX - r.left - r.width / 2) / (r.width * 0.34), (e.clientY - r.top - r.height / 2) / (r.width * 0.34)];
  const n = Math.max(1, Math.hypot(x, y));
  [x, y] = [x / n, y / n];
  [hands.x, hands.y] = [Math.abs(x) > 0.12 ? x : 0, Math.abs(y) > 0.08 ? -y : 0];
  $("knob").style.transform = `translate(${x * r.width * 0.34}px, ${y * r.width * 0.34}px)`;
}
document.addEventListener("pointerdown", (e) => {
  const fork = e.target.closest?.("[data-fork]");
  if (fork) { hands.fork = Number(fork.dataset.fork); joy.id = e.pointerId; }
  else if (e.target.closest?.("#joy")) { joy.id = e.pointerId; e.preventDefault(); stick(e); }
});
document.addEventListener("pointermove", (e) => { if (e.pointerId === joy.id && !hands.fork && $("joy")) stick(e); });
for (const t of ["pointerup", "pointercancel"]) document.addEventListener(t, (e) => { if (e.pointerId === joy.id) letGo(); });
document.addEventListener("click", (e) => {
  const b = e.target.closest?.("[data-act]");
  if (!b) return;
  const { act, k } = b.dataset;
  if (act === "use") { S.current = S.maps[k]; wholeMap(); }
  else if (act === "drop-job") { S.round.jobs.splice(k, 1); if (!S.round.jobs.length) S.round.jobs.push({}); }
  else if (act === "drop-last") S.round.jobs.pop();
  else ACT[act]?.();
  draw();
});
$("stop").addEventListener("click", () => { stop(); draw(); });
document.addEventListener("input", (e) => { if (e.target.id === "name") S.name = e.target.value; });
addEventListener("keydown", (e) => { if (e.key === "Escape") { stop(); draw(); } else if (!/INPUT/.test(e.target.tagName)) keys[e.code] = true; });
addEventListener("keyup", (e) => { keys[e.code] = false; });
addEventListener("blur", () => { for (const k of Object.keys(keys)) keys[k] = false; letGo(); });

// ------------------------------------------------------------------ the prototype's own switches
const trouble = (kind, more = {}) => () => { S.trouble = { kind, at: S.clock, ...more }; };
const PROTO = [
  ["연결이 4초 끊김", trouble("link", { for: 4 })], ["연결이 12초 끊김", trouble("link", { for: 12 })], ["바퀴가 걸림", trouble("wheel")],
  ["모터 과전류", trouble("fault")], ["차 자리를 모름", trouble("where")], ["프로그램이 멈춤", trouble("hung")], ["다른 화면이 몰기", trouble("other")],
  ["다른 창 보고 옴", () => { if (byHand()) trouble("away")(); }], ["풀기", () => { S.trouble = null; }], ["배터리 낮음", () => { S.low = !S.low; }], ["카메라 없음", () => { S.camera = !S.camera; }],
  ["지도가 없는 처음", () => scene("first")], ["처음부터", () => scene("home")],
];
$("protobuttons").innerHTML = PROTO.map(([l], i) => `<button type="button" data-proto="${i}">${l}</button>`).join("");
$("protobuttons").addEventListener("click", (e) => { const i = e.target.dataset?.proto; if (i !== undefined) { PROTO[i][1](); draw(); } });
$("care").innerHTML = `<h2>정비</h2><p>차를 고치거나 시험할 때만 씁니다. 지금 화면에 있던 기능이 모두 여기로 옵니다.</p><table>${[
  ["차 상태", "바퀴·조향·승강·라이다 표와 끄기, 전류와 고장 기록, 배터리 전압, 속도와 출력 한계"], ["부품 하나씩 돌려 보기", "벤치 화면 전체"], ["보드 프로그램 굽기", "펌웨어 목록, 굽기, 다시 시도"],
  ["연결", "주소, 신호 간격, 접속한 화면, 끊김 시험"], ["기록", "일어난 일, 경보, 지난 작업 결과"], ["카메라로 확인하며 옮기기", "지금의 운용 모드 화면: 높이, 틈, 확인 항목"],
  ["시뮬레이터", "실차·Isaac·가짜 차 고르기, 장면 초기화, 세션 끝내기"], ["예전 화면", "/old 로 열립니다"]].map(([a, b]) => `<tr><th>${a}</th><td>${b}</td></tr>`).join("")}</table>`;

// ?scene=...: one of the moments, for a picture or a link
function scene(name) {
  Object.assign(S, { screen: "home", drive: false, warm: 1, mapping: null, round: null, trouble: null, maps: [...MAPS], current: MAPS[0], name: "", low: false });
  Object.assign(T, START, { v: 0, lift: 0, load: null });
  V.user = false; closeCare(); wholeMap();
  const skip = (s) => { for (let t = 0; t < s; t += 0.05) step(0.05); };
  const P1 = { x: 6.7, y: 2.1, yaw: -0.35 }, D1 = { x: 3.4, y: 5.0, yaw: 2.35 }, P2 = { x: 7.0, y: 3.9, yaw: 0.45 }, D2 = { x: 2.6, y: 3.7, yaw: 2.9 };
  const marked = (...jobs) => { ACT.move(); S.round.jobs = jobs; };
  const go = {
    home() {}, first() { cells.fill(0); Object.assign(S, { maps: [], current: null }); look(); },
    wake() { S.warm = 0.35; ACT.drive(); }, drive() { ACT.drive(); skip(4.2); }, choose() { ACT.map(); }, auto() { ACT.map(); ACT.auto(); skip(8.5); }, hand() { ACT.map(); ACT.hand(); skip(4.4); },
    draw() { ACT.map(); ACT.auto(); while (S.mapping.phase === "go") step(0.05); skip(4); }, made() { ACT.map(); ACT.auto(); while (S.mapping.phase !== "done") step(0.05); },
    mark() { marked({ pallet: { ...P1 } }); }, ready() { marked({ pallet: { ...P1 }, drop: { ...D1 } }); }, two() { marked({ pallet: { ...P1 }, drop: { ...D1 } }, { pallet: { ...P2 }, drop: { ...D2 } }); },
    run() { marked({ pallet: { ...P1 }, drop: { ...D1 } }); ACT.start(); skip(3); }, carry() { go.run(); while (S.round.stage !== "carry") step(0.05); skip(4.6); },
    stopped() { go.carry(); stop(); }, link() { go.carry(); trouble("link", { for: 60 })(); S.clock += 4; }, where() { go.run(); trouble("where")(); }, care() { ACT.care(); }, done() { go.run(); while (S.round.phase === "run") step(0.05); },
  };
  (go[name] ?? go.home)();
}
scene(new URLSearchParams(location.search).get("scene") ?? "home");
window.proto = { S, T, scene, step, px }; // for the pictures' script
let then = performance.now();
(function tick(now) {
  const dt = Math.min(0.1, Math.max(0, (now - then) / 1000));
  then = now;
  if (!new URLSearchParams(location.search).has("still")) step(dt);
  draw(); frame(); camera();
  requestAnimationFrame(tick);
})(then);
