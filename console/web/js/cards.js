// The new page's task column from what is known now: the tape (is the truck moving, and by whom), one card, one press.
// Everything a person reads there is made here. Pure module: page.js draws it.

import { drivable, selfDriving } from "./hands.js";
import { moveView, placesOf, startsIn, unplaced, unplacedCard, WAITING, wordOut } from "./moves.js";
import { spotView } from "./spot.js";
import { byOperating, operateCard } from "./operatepage.js";
import { madeOf, mapView } from "./surveys.js";
import { driveWords, NEAR, readyIn, RED, refusedWords, SELF, STILL, stopWords, waitWords } from "./words.js";

export const ICON = {
  drive: '<svg viewBox="0 0 44 44" aria-hidden="true"><circle cx="22" cy="22" r="17"/><circle cx="22" cy="22" r="4.5"/><path d="M5.5 19h12M26.5 19h12M22 26.5V39"/></svg>',
  map: '<svg viewBox="0 0 44 44" aria-hidden="true"><path d="M5 9h20v8h14v20H5z"/><path d="M12 30c4-8 10-1 13-7" stroke-dasharray="3 4"/><circle cx="29" cy="24" r="2.5"/></svg>',
  go: '<svg viewBox="0 0 44 44" aria-hidden="true"><path d="M27 39s11-11 11-20a11 11 0 0 0-22 0c0 9 11 20 11 20z"/><circle cx="27" cy="19" r="4"/><path d="M4 37h12" stroke-dasharray="3 4"/></svg>',
  move: '<svg viewBox="0 0 44 44" aria-hidden="true"><path d="M4 32h34M8 32v6M21 32v6M34 32v6M4 38h34"/><rect x="10" y="12" width="22" height="16"/><path d="M21 12v6"/></svg>',
};
const choice = (act, icon, name, say, moves = false) => `<button class="choice${moves ? " moves" : ""}" type="button" data-act="${act}">${ICON[icon]}<b>${name}</b><span>${say}</span></button>`;
export const HANDS = (ready) => `<div class="hands${ready ? "" : " off"}"><div class="joy" id="joy" aria-label="누른 채 밀면 그쪽으로 갑니다"><span>앞으로</span><span>뒤로</span><div class="knob" id="knob"></div></div>
  <div class="forks"><button type="button" data-fork="1">포크 올리기</button><b data-live="lift"></b><button type="button" data-fork="-1">포크 내리기</button><small>누르고 있는 동안 움직입니다</small></div>${ready ? "" : '<p class="soon">준비되면 저절로 켜집니다</p>'}</div>
  <p class="note forknote" data-live="forknote"></p>`;
export const KEYS = '<dl class="keys"><dt>키보드</dt><dd>W S 앞뒤, A D 방향, R F 포크</dd><dt>게임패드</dt><dd>R2 앞, L2 뒤, 왼쪽 스틱 방향, R1 L1 포크</dd></dl>';

const GO = { label: "이어 가기", act: "resume", moves: true };
const DOING = { round: "팔레트를 옮기고 있습니다", operating: "팔레트를 옮기고 있습니다", goto: "지도에서 찍은 곳으로 가고 있습니다",
  survey: "지도를 만들고 있습니다", scan: "플랫폼 둘레를 돌며 재고 있습니다" };

// On a made map, the truck's place not known yet: what is said of it, null once it is. Several places fit: the person chooses.
export function placeNote({ screen, st, finding, hasLease, move, byHand = false }) {
  if (!st?.goto) return null;
  const n = placesOf(st)?.length;
  if (wordOut(st) || n && move?.task?.job?.kind === "place") return { title: "알려준 자리에서 맞춰 보고 있습니다", text: st.lease?.holder && !hasLease ? WAITING.lease : screen === "drive" ? "" : "차는 움직이지 않습니다." };
  if (n && screen === "drive" && !hasLease) return { title: `지도에 맞는 자리가 ${n}곳입니다`, text: "몰 수 있게 되면 차가 있는 쪽을 지도에서 고릅니다." };
  if (n) return { title: "차가 어디에 있나요?", text: `지도에 맞는 자리가 ${n}곳입니다. 차가 실제로 있는 쪽을 지도에서 누르세요.${screen === "home" && move?.task?.refused?.step === "place" ? " 맞는 자리가 그새 바뀌었으니 다시 누르세요." : ""}`, pick: "here" };
  const lost = unplaced(st);
  if (lost && screen === "drive") return { title: "차가 지도 어디에 있는지 못 찾았습니다", text: "[처음]에서 알려 줄 수 있습니다. 조금 몰았다 세우면 다시 찾습니다." };
  if (lost) return unplacedCard(lost, byHand);
  if (!(finding >= 1000)) return null; // it is there before anyone could read this
  if (st.armed && st.rear_axle_speed_mps == null) return { title: "차가 아직 지도에 없습니다", text: "차를 조금 몰았다 세우면 자리를 찾습니다." };
  if (Math.abs(st.rear_axle_speed_mps ?? 0) > 0.02) return { title: "차가 아직 지도에 없습니다", text: "차를 세우면 자리를 찾습니다." };
  return { title: "차가 지도 어디에 있는지 찾고 있습니다", text: '차를 그대로 세워 두세요. <span data-live="finding"></span>', still: "차를 그대로 세워 두세요." };
}

// The hub's own state that keeps the truck's program from answering; null when it runs.
function program(hub) {
  const job = hub?.flash?.job;
  if (job && !["done", "ended"].includes(job.stage)) return { ...STILL, title: "보드 프로그램을 바꾸는 중입니다", text: "끝날 때까지 몰 수 없습니다. 진행은 [정비]에서 봅니다." };
  if (hub?.child?.stuck || hub?.switching?.why === "stuck") {
    return { tone: "stop", word: "차가 대답하지 않습니다", title: "차의 프로그램이 멈춰 다시 켜고 있습니다", text: "차가 움직이고 있으면 차의 전원 스위치를 끄세요.", far: "지금은 차에 닿지 않습니다" };
  }
  return null;
}

// v: {screen, hands, st, hub, real, link: {down, since, ever}, now, hasLease, clientId}. A hub that answers while no program of the
// truck runs is no cut: link.down is false, st null.
export function pageView(v) {
  const { screen, hands, st, hub, link, now } = v;
  const doing = selfDriving(st, hub, v.real);
  const stuck = program(hub);
  if (stuck?.far) return { ...stuck, gone: true };
  if (link.down && link.ever) {
    return { tone: "stop", word: "다시 잇는 중입니다", title: '차와 끊겼습니다 <span data-live="gone"></span>', gone: true, far: "지금은 차에 닿지 않습니다",
      text: v.doingBefore ? "차는 하던 일을 계속하고 있을 수 있습니다. 다시 잇고 있습니다." : "차는 1초 안에 스스로 섭니다. 다시 잇고 있습니다.",
      mid: `<p class="note">${screen === "drive" && hands.go && now - link.since < 10000 ? "10초 안에 돌아오면 누르지 않아도 이어집니다. " : ""}지도에 보이는 차는 끊기기 전 자리입니다.</p>` };
  }
  if (link.down && !(["move", "map", "go"].includes(screen) && hub) && !(screen === "home" && hub?.child && now - link.since < 10000)) return { tone: "idle", word: "차와 잇는 중입니다", title: "차를 찾고 있습니다", text: "차의 전원이 켜져 있으면 곧 이어집니다. 켠 지 얼마 안 됐으면 1분쯤 걸립니다.", far: "지금은 차에 닿지 않습니다" };
  const place = doing ? null : placeNote(v);
  if (screen === "home") {
    const starts = v.starting !== null && v.starting !== undefined || link.down;
    const note = stuck ? `<div class="doing"><b>${stuck.title}</b>${stuck.text}</div>` : doing ? `<div class="doing"><b>${doing === "goto" && st.goto.goal.waiting?.press ? "지켜보는 화면이 없어 서 있습니다" : DOING[doing]}</b>${doing === "goto" && st.goto.goal.waiting?.press ? "[한 곳으로 보내기]에서 이어 갑니다" : "세우려면 STOP 을 누르세요"}${["goto", "round"].includes(doing) ? '<br><span data-live="way"></span>' : ""}</div>`
      : st?.mode === "STOPPED" ? `<div class="doing"><b>${stopWords(st.why).title}</b>${stopWords(st.why).text || "할 일을 고르면 다시 움직일 수 있습니다"}</div>`
      : starts ? `<div class="doing"><b>차의 프로그램을 준비하고 있습니다</b>${startsIn(v.starting)} <span data-live="starting"></span></div>`
      : place ? `<div class="doing"><b>${place.title}</b>${place.text}</div>` : "";
    return { ...(doing ? SELF : st?.mode === "STOPPED" ? RED : st?.armed ? { tone: "hand", word: "다른 화면에서 몰고 있습니다" } : STILL), title: "무엇을 할까요?", text: stuck || doing || starts || st?.mode === "STOPPED" ? "" : driveWords(st, { mine: v.hasLease }), pick: note.includes(place?.title) ? place.pick : undefined, ...(note.includes(place?.title) && place.lost ? { lost: place.lost, go: place.go, side: place.side } : {}),
      mid: `${note}<div class="choices">${choice("drive", "drive", "운전하기", "키보드, 게임패드, 화면으로 몹니다")}${
        choice("map", "map", "지도 만들기", hub?.survey?.build?.state === "running" ? "지도를 그리고 있습니다" : madeOf(hub, v.map?.dismissed) ? "그린 지도가 나왔습니다. 보고 쓰세요" : hub?.survey?.drive_map?.ready ? "새로 만들거나 다른 지도로 바꿉니다" : "아직 지도가 없습니다. 여기서 시작하세요")}${choice("spot", "go", "한 곳으로 보내기", hub?.survey?.drive_map?.ready ? "지도에서 찍은 곳까지 차가 스스로 갑니다" : "지도를 먼저 만들어야 합니다")}${choice("move", "move", "팔레트 옮기기", !hub?.survey?.drive_map?.ready ? "지도를 먼저 만들어야 합니다" : byOperating(hub) ? "지도에서 자리를 찍으면 운용 모드로 옮깁니다" : "지도에서 자리를 찍으면 차가 옮깁니다")}</div>` };
  }
  if (stuck) return stuck;
  const other = (own) => (doing && doing !== own ? DOING[doing] : null);
  if (screen === "move" && v.oper) return operateCard({ ...v, ...v.oper, doing: other("operating"), unfinished: st?.survey?.state === "started" && doing === null });
  if (screen === "move") return moveView({ ...v, ...v.move, doing: other("round"), unfinished: st?.survey?.state === "started" && doing === null });
  if (screen === "go") return spotView({ ...v, ...v.spot, doing: other("goto"), unfinished: st?.survey?.state === "started" && doing === null, hand: () => driveView(v, null) });
  if (screen === "map") return mapView({ ...v, ...v.map, doing: other("survey"), drive: () => driveView(v, null), choices: (list) => `<div class="choices">${list.map((x) => choice(...x)).join("")}</div>` });
  const drive = driveView(v, doing);
  return { ...drive, pick: place?.pick, mid: `${drive.mid ?? ""}<p class="note" data-live="place"></p>` }; // its words come and go while the stick is held: the card stays
}

// driving by hand
function driveView(v, doing) {
  const { hands, st, hub, now } = v;
  const holder = st?.lease?.holder ?? null;
  const h = hands.halted;
  if (h === null && doing) {
    return { ...SELF, title: `지금 ${DOING[doing]}`, text: "직접 몰려면 하던 일을 멈춰야 합니다.", go: { label: "멈추고 직접 몰기", act: "takeover" } };
  }
  if (h && !hands.go) {
    if (h.kind === "away") return { ...STILL, title: "다른 창을 보는 동안 멈춰 두었습니다", text: "이 창으로 돌아왔으니 이어서 몰 수 있습니다.", go: GO };
    if (h.kind === "pad") return { ...STILL, title: "게임패드가 끊겨 멈췄습니다", text: "게임패드를 다시 잇거나, 키보드나 화면으로 이어서 모세요.", go: GO };
    if (h.kind === "late") return { ...STILL, title: "연결이 돌아왔습니다", text: "오래 끊겨 있어서 스스로 움직이지 않고 기다렸습니다. 이어 가면 바로 몰 수 있습니다.", go: GO };
    if (h.kind === "stop") return { ...RED, title: "STOP 을 눌러 멈췄습니다", text: "이어 가면 바로 몰 수 있습니다.", go: GO };
    const said = st?.why ? stopWords(st.why) : { title: "차가 멈췄습니다", text: "" };
    return { ...RED, title: said.title, text: said.text || "이어 가면 바로 몰 수 있습니다.", go: GO };
  }
  if (holder !== null && holder !== v.clientId) return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "다른 화면에서 차를 몰고 있습니다", text: NEAR };
  if (drivable(st, v.hasLease)) {
    return { tone: "hand", word: "지금 몰 수 있습니다", title: "직접 몰고 있습니다", text: '손을 떼면 바로 섭니다. <span data-live="speed"></span>', mid: HANDS(true) + KEYS, driving: true };
  }
  if (hub && !hub.switching && hands.programFailed && (!hub.child || hub.mode !== "teleop")) {
    return { ...RED, title: "차 프로그램이 켜지지 않습니다", text: "차의 전원과 보드의 USB 선을 보고 누르세요. 까닭은 [정비]에 적혀 있습니다.", go: { label: "다시 켜기", act: "resume" } };
  }
  // getting ready: what is waited for, with the time when the vehicle tells it
  const w = st?.armed ? waitWords(st.why) : null;
  const late = hands.refused && now - hands.refused.since > 1500 ? refusedWords(hands.refused.reason) : "";
  const text = (w ? w.left : readyIn(st)) ? '<span data-live="wake"></span> 몰 수 있습니다.' : w?.text || late || (hub?.switching || !hub?.child?.listening && hub ? `차의 프로그램을 켜고 있습니다. ${startsIn(v.starting)}` : "곧 몰 수 있습니다.");
  return { ...STILL, title: "차를 준비하고 있습니다", text, mid: `${w?.part != null ? '<div class="meter"><i data-live="ready"></i></div>' : ""}${HANDS(false)}${KEYS}`, wait: w };
}
