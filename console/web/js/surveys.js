// Making a map from the page (docs/design/2026-12-24-console-prototype): by itself (tools/explorer_child.py drives) or by
// hand, the map drawn by the hub (tools/hub_survey.py), the maps there are. What to ask for next, and the card for each
// state. Where it stands is read from the truck and the hub, never kept here: a page opened late shows the same. Pure module.

import { steps } from "./moves.js";
import { createTask, liftStop } from "./task.js";
import { NEAR, RED, refusedWords, SELF, STILL, stopWords } from "./words.js";

const STAND_MS = 2000; // stood before the record ends: the build looks for the end's stop there (js/survey.js STILL_HINT)
export const START_MS = 5000; // and after its start before driving off (js/survey.js START_WAIT_S)
const BUILDS = 8; // asked again while the hub is still letting go of the truck
const HANDED_MS = 6000; // from the handover to the explorer's first word
const two = (n) => String(n).padStart(2, "0");
// the folder's name (letters and digits only) and the one people read
export const newName = (d) => `map_${two(d.getMonth() + 1)}${two(d.getDate())}_${two(d.getHours())}${two(d.getMinutes())}${two(d.getSeconds())}`;
export const newTitle = (d) => `${d.getMonth() + 1}월 ${d.getDate()}일 ${d.getHours() < 12 ? "오전" : "오후"} ${d.getHours() % 12 || 12}시 ${two(d.getMinutes())}분`;
export function titleOf(m) {
  if (m?.title) return m.title;
  // a survey named on the page before this one or by hand: NAME_sN, N counting the surveys of that name
  const [, given, n] = /^(.+)_s(\d+)$/.exec(m?.folder ?? "") ?? [];
  if (given && !/^map_\d{4}_\d{6}$/.test(given)) return n === "1" ? given : `${given} (${n})`;
  const d = new Date((m?.made_at ?? 0) * 1000);
  return m?.made_at ? `${newTitle(d)}에 만든 지도` : "이름 없는 지도";
}

const surveying = (hub) => hub?.mode === "teleop" && hub.teleop_variant?.kind === "survey" && Boolean(hub.child?.listening);
const building = (hub) => hub?.survey?.build?.state === "running";
const waits = (x) => x?.state === "waiting" || x?.state === "driving" && x.waits === "person"; // for a person to hand it the truck

// job.kind: "auto" | "hand" (a new survey {name}), "on" (the explorer goes on), "begin" (this survey by hand),
// "draw" (a map of what was seen: {folder})
function nextOfSurvey({ job, st, hub, hasLease, asked, now }) {
  if (!job) return null;
  if (job.fields.name && hub.teleop_variant?.name !== job.fields.name) return asked ? null : "mode";
  const sv = surveying(hub) && !job.program ? st?.survey ?? null : null;
  const other = (st?.lease?.holder ?? null) !== null && !hasLease;
  if (job.kind === "draw") {
    if (building(hub)) return null;
    if (!sv || sv.folder !== job.fields.folder) return "build";
    if (sv.state === "ended") return sv.record ? "build" : null;
    if (sv.state !== "started") return null;
    if (other) return job.stopped ? null : "halt"; // the explorer's, or another page's hand: a STOP first
    if (!hasLease) return "lease";
    if (st.armed || st.stopped_confirmed === false) {
      job.stoodAt = null;
      return null; // the page disarms by itself
    }
    job.stoodAt ??= now;
    return now - job.stoodAt >= STAND_MS ? "end" : null;
  }
  if (!sv) return null;
  if (st.mode === "STOPPED") return liftStop(job, st, hasLease);
  if (other) return null;
  const x = sv.explorer;
  const alone = job.kind === "auto" || job.kind === "on";
  if (sv.state === "ready") {
    if (alone && (x?.state !== "attached" || x.holds_start)) return hasLease ? null : "lease"; // it comes up in some seconds
    return hasLease ? "begin" : "lease";
  }
  if (!alone || !waits(x)) return null;
  return hasLease ? "handoff" : "lease";
}
function surveyGoesOn(job, st, hub) {
  if (job.kind === "draw") return building(hub);
  const [sv, x] = [st.survey, st.survey?.explorer];
  if (!sv || job.program) return false;
  if (job.kind === "auto" || job.kind === "on") return !x || x.state === "ended" || sv.state === "ended";
  return sv.state !== "ready"; // begun: the person drives
}
export const createSurveyTask = ({ now }) => createTask({ now, next: nextOfSurvey, done: surveyGoesOn, last: ["handoff", "build"],
  keeps: (what, job) => what === "build" && (job.builds = (job.builds ?? 0) + 1) < BUILDS });

// ------------------------------------------------------------------ the card
const PLAN = [["go", "방 둘러보기"], ["draw", "지도 그리기"], ["done", "지도 보고 쓰기"]];
const plan = (k, hand) => steps(PLAN, k, [], ([x, name]) => (x === "go" && hand ? "방을 한 바퀴 돌기" : name));
const DRAW = (hand) => ["draw", hand ? "여기까지로 지도 그리기" : "여기까지로 지도 만들기"];
const finishes = (hub) => hub.teleop_variant?.finish === true; // the map is made by itself once the look round ends; the old page's surveys wait for a press
const SEEN = '<p class="note"><span data-live="seen"></span></p>';
// why the explorer ended before it was through (its report's end) -> what a person reads
const EXPLORE_ENDED = {
  aborted: "더 갈 길을 찾지 못했습니다", return_failed: "처음 자리로 돌아오는 길을 찾지 못했습니다", no_scans: "라이다 그림이 오지 않습니다",
  match_lost: "벽을 보고 제 자리를 찾지 못했습니다", t_reference_unmatched: "처음 자리에 돌아왔는지 알 수 없습니다", odometry_restart: "바퀴로 재던 자리를 잃었습니다",
  no_odometry_pose: "바퀴로 재는 자리를 읽지 못합니다", no_start_pose: "처음 자리를 재지 못했습니다", state_stale: "차 소식이 오지 않습니다",
};
const WAITS = { scans: "라이다 그림을 기다리고 있습니다. 오면 이어서 돕니다.", pose: "차가 제 자리를 재고 있습니다. 끝나면 이어서 돕니다.", lease: "조종권이 돌아오기를 기다립니다. 오면 이어서 돕니다." };
// why no map came of it: what the judge says is to be done (survey/drive_map_file.py fix)
const FIX = { resurvey: "방을 다시 둘러봐야 합니다.", rebuild: "그림을 다시 그려 보세요.", check_code: "까닭은 [정비]에 적혀 있습니다.", restore_settings: "둘러본 뒤에 차의 설정이 바뀌었습니다. 다시 둘러보세요." };

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const sameMap = (a, b) => Boolean(a && b && a.folder === b.folder && a.build === b.build);

function mapList(hub) {
  const dm = hub.survey.drive_map;
  const maps = hub.survey.maps ?? [];
  if (!maps.length) return "";
  return `<h3>만들어 둔 지도</h3><div class="maps">${maps.map((m, k) => {
    const on = dm?.ready && sameMap(dm, m);
    return `<button class="mapitem" type="button" data-act="use" data-k="${k}" aria-pressed="${on}">${m.picture ? `<i style="--pic:url(${esc(m.picture.url)})"></i>` : "<i></i>"}<span><b>${esc(titleOf(m))}</b><small>${on ? "지금 쓰는 지도" : "누르면 이 지도로 바꿉니다"}</small></span></button>`;
  }).join("")}</div>`;
}

// the made map not looked at yet: {folder, build, report_sha256, map_id}
export function madeOf(hub, dismissed) {
  const b = hub?.survey?.build;
  const r = b?.state === "done" || b?.state === "failed" ? b.result : null;
  return r && r.folder !== dismissed && !sameMap(hub.survey.drive_map, r) ? r : null;
}

// the places the look round left out ([{at, size_m, why}]), null where nobody counted them: then nothing is said of it
export const unseenOf = (hub, m) => hub?.survey?.maps?.find((x) => sameMap(x, m))?.unseen ?? null;
// where the explorer's truck stopped short of home, [x, y] on that map; null where it came home or a person took over there
const persons = (end) => ["left_teleop", "closed"].includes(String(end ?? "").replace(/^drive:/, ""));
export const stoodOf = (hub, m) => {
  const e = hub?.survey?.maps?.find((x) => sameMap(x, m))?.explored;
  return e?.at && !persons(e.end) ? e.at : null;
};
// what ended the look round before it had seen all it could; "" where it went to its end, or the end itself was another
const EARLY = { budget: "정한 거리나 시간을 다 써서", match_lost: "벽에 자리를 맞추지 못해", no_way: "선 자리에서 나아갈 길을 찾지 못해" };
export function endWords(hub, m) {
  const e = hub?.survey?.maps?.find((x) => sameMap(x, m))?.explored;
  return e?.end === "partial" && Object.hasOwn(EARLY, e.ended_by) ? `${EARLY[e.ended_by]} 일찍 돌아왔습니다. ` : "";
}
const LEFT_OUT = { no_way: "차가 들어갈 길을 찾지 못한 곳입니다", slow: "길을 찾는 계산이 제시간에 끝나지 않은 곳입니다", looked: "가서 봤지만 가려진 곳입니다",
  far: "돌아가는 거리에 비해 볼 것이 적어 두고 온 곳입니다", time: "둘러보기가 끝날 때까지 가지 못한 곳입니다" };
const LEFT_SHORT = { no_way: "길을 못 찾음", slow: "길 찾기가 늦음", looked: "가려짐", far: "멀고 볼 것이 적음", time: "가지 못함" };
const MOST = 40; // the truck sends no more than the 40 longest (live_console_probe.py)
export function unseenWords(list) {
  if (!Array.isArray(list)) return "";
  if (!list.length) return "방을 다 둘러봤습니다. ";
  const why = [...new Set(list.map((u) => u.why))], more = list.length >= MOST;
  const each = why.length < 2 || more ? [] : why.filter((w) => LEFT_SHORT[w]).map((w) => `${LEFT_SHORT[w]} ${list.filter((u) => u.why === w).length}`);
  return `못 본 곳이 ${list.length}군데 ${more ? "이상 " : ""}있습니다. ${more ? "큰 곳부터 " : ""}지도에 표시했습니다${each.length ? ` (${each.join(", ")})` : ""}. ${!more && why.length === 1 && LEFT_OUT[why[0]] ? `${LEFT_OUT[why[0]]}. ` : ""}`;
}

// v: {st, hub, task, dismissed, name, handedAt, startAt, now, hasLease, doing, drive: () => the driving card, choices(list)}
export function mapView(v) {
  const { st, hub, task, now } = v;
  const survey = hub?.survey;
  if (!survey || survey.problem) return { ...STILL, title: "이 화면에서는 지도를 만들 수 없습니다", text: "차의 콘솔이 지도 기능 없이 켜져 있습니다. 까닭은 [정비]에서 봅니다." };
  const job = task.job;
  const b = survey.build;
  if (b?.state === "running") {
    const part = Math.max(0, (b.step ?? 1) - 1) / (b.steps || 4);
    return { ...STILL, title: "지도를 그리고 있습니다", text: `몇 분 걸립니다. <span data-live="built"></span> 이 화면을 닫아도 계속 그립니다. 그동안 팔레트를 놓아도 됩니다.`,
      mid: `<div class="meter"><i style="width:${Math.round(100 * (part + 0.06))}%"></i></div>${plan(1)}`, picture: true };
  }
  const sv = surveying(hub) ? st?.survey ?? null : null;
  const x = sv?.explorer;
  const stopped = st?.mode === "STOPPED";
  const begun = sv && ["started", "ending", "ended"].includes(sv.state);
  const taken = (st?.lease?.holder ?? null) !== null && !v.hasLease;
  if (job && job.kind !== "draw" && !(job.kind === "on" && !stopped && !v.hasLease && taken)) {
    const late = refusedWords(task.refused?.why);
    return { ...STILL, title: job.kind === "on" ? "이어 가고 있습니다" : "차를 준비하고 있습니다",
      text: taken && !x ? `다른 화면이 차를 몰고 있어 기다립니다. ${NEAR}` : late || (job.fields.name && (job.program || !sv) ? "지도 만들 채비를 하고 있습니다. 20초쯤 걸립니다." : "곧 움직입니다. 차 둘레를 비워 주세요."),
      mid: plan(0, job.kind === "hand" || job.kind === "begin") };
  }
  // the explorer lets go a moment after the STOP: another page's hand is what stays
  if (job && taken && job.stopped && !(now - job.stoppedAt < 2000)) return { ...(stopped ? RED : { tone: "idle", word: "다른 화면이 몰고 있습니다" }), title: "다른 화면이 차를 쥐고 있습니다", text: "그 화면에서 [처음] 으로 나가면 이어서 지도를 그립니다.", mid: plan(0), side: [["unpress", "그리기 그만두기"]], picture: true };
  if (job) return { ...STILL, title: "지도 그릴 준비를 하고 있습니다", text: "차를 세우고 본 것을 저장하고 있습니다.", mid: plan(0), picture: true };
  if (begun && sv.state !== "started") return { ...STILL, title: "본 것을 저장하고 있습니다", text: "곧 지도를 그립니다.", mid: plan(0), side: sv.state === "ended" && sv.record ? [DRAW(false)] : [] };
  if (begun && x && !(x.state === "ended" && !["complete", "partial"].includes(x.end))) {
    // --- by itself
    if (stopped) {
      const w = stopWords(st.why);
      return { ...RED, title: w.title, text: `${w.text ? `${w.text} ` : ""}이어 가면 남은 곳을 마저 둘러봅니다.`, mid: SEEN + plan(0), go: { label: "이어 가기", act: "surveyon", moves: true }, side: [DRAW(false)] };
    }
    if (x.state === "ended") {
      return { ...STILL, title: Array.isArray(x.left) && !x.left.length ? "다 둘러봤습니다" : "갈 수 있는 곳을 둘러봤습니다", text: finishes(hub) ? "곧 스스로 지도를 그립니다." : "아래를 누르면 지도를 그립니다.", mid: SEEN + plan(0), side: [DRAW(false)] };
    }
    const handed = now - (v.handedAt ?? -Infinity) < HANDED_MS;
    if (waits(x) && !handed) {
      if (taken) return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "다른 화면에서 차를 몰고 있습니다", text: NEAR, mid: SEEN };
      return { ...STILL, title: "둘러보기를 멈춰 두었습니다", text: "이어 가면 남은 곳을 마저 둘러봅니다.", mid: SEEN + plan(0), go: { label: "이어 가기", act: "surveyon", moves: true }, side: [DRAW(false)] };
    }
    const how = x.waits && !handed ? WAITS[x.waits] ?? "" : "다 보면 처음 자리로 돌아와 스스로 지도를 그립니다.";
    return { ...(x.waits && !handed ? STILL : SELF), title: "방을 둘러보고 있습니다", text: how, mid: SEEN + plan(0), side: [DRAW(false)], running: true };
  }
  if (begun) {
    // --- by hand; or the explorer gave up and a person goes on
    const left = v.startAt === null ? 0 : Math.ceil((v.startAt - now) / 1000);
    const side = [DRAW(true)];
    if (v.handsOn) {
      const d = v.drive();
      if (d.driving && left > 0) return { ...STILL, title: `${left}초만 그대로 두세요`, text: "차가 처음 자리를 재고 있습니다.", mid: d.mid, side };
      if (d.driving) return { ...d, title: "벽을 따라 한 바퀴 도세요", text: "아직 안 본 곳은 지도에 비어 있습니다. 다 돌면 처음 자리로 돌아와 멈추세요.", mid: SEEN + d.mid, go: { label: "다 돌았습니다. 지도 그리기", act: "draw" } };
      return { ...d, side };
    }
    // not home, and nobody at the controls: the truck's program ends the survey here and the map is made (teleop_bridge.py _explored_step)
    if (finishes(hub) && x?.handed_back && !persons(x.end) && !stopped && st.mode === "PAUSED" && !taken && !v.hasLease) {
      const said = EXPLORE_ENDED[String(x.end ?? "").replace(/^drive:/, "")];
      return { ...STILL, title: "둘러보기가 끝났습니다", text: `${said ? `${said}. ` : ""}차는 지금 자리에 서 있습니다. 여기까지 본 것으로 곧 스스로 지도를 그립니다.`, mid: SEEN + plan(0),
        side: [["surveyhand", "직접 몰아 마저 돌기"], DRAW(false)] };
    }
    const why = x ? EXPLORE_ENDED[String(x.end ?? "").replace(/^drive:/, "")] ?? "까닭은 [정비]에 적혀 있습니다" : null;
    return { ...(stopped ? RED : STILL), title: x ? "스스로 둘러보기를 멈췄습니다" : "만들던 지도가 있습니다", text: x ? `${why}. 직접 몰아 마저 돌거나, 여기까지 본 것으로 그릴 수 있습니다.` : "마저 돌거나, 여기까지 본 것으로 그릴 수 있습니다.",
      mid: SEEN + plan(0, true), go: { label: "직접 몰아 마저 돌기", act: "surveyhand", moves: true }, side };
  }
  const made = madeOf(hub, v.dismissed);
  if (made?.drivable) return { ...STILL, title: "지도가 다 됐습니다", text: `${stoodOf(hub, made) ? "차는 처음 자리로 돌아오지 못하고 표시한 곳에 멈췄습니다. " : ""}${endWords(hub, made)}${unseenWords(unseenOf(hub, made))}지도의 벽 모양이 방과 같으면 그대로 쓰세요.`, mid: plan(2), go: { label: "이 지도 쓰기", act: "adopt" }, side: [["dismiss", "다시 만들기"]], picture: true, made };
  if (made) {
    const fix = made.refusals?.[0]?.fix;
    const redo = fix === undefined || fix === "rebuild";
    return { ...STILL, title: "지도가 되지 않았습니다", text: FIX[fix] ?? FIX.rebuild, mid: plan(1), go: redo ? { label: "다시 그리기", act: "draw" } : { label: "다시 둘러보기", act: "dismiss" }, side: redo ? [["dismiss", "처음부터 다시 만들기"]] : [], made };
  }
  // --- how
  if (sv?.state === "ready" && stopped && x?.state !== "ended") {
    const w = stopWords(st.why);
    return { ...RED, title: w.title, text: `${w.text ? `${w.text} ` : ""}이어 가면 지도 만들기를 시작합니다.`, mid: plan(0, !x), go: { label: "이어 가기", act: "surveygo", moves: true } };
  }
  if (v.doing) return { ...SELF, title: `지금 ${v.doing}`, text: "그 일이 끝나거나 STOP 으로 멈추면 지도를 만들 수 있습니다." };
  const unled = sv?.state === "ready" && x?.state === "ended" ? '<p class="note">차가 스스로 돌 준비를 하지 못했습니다. 다시 누르거나, 직접 몰면서 만드세요.</p>' : "";
  const [no1, off] = [task.refused, !hub.child?.listening && !hub.switching && hub.failed];
  const no = unled || (no1?.why === "lease_held_by_another" ? '<p class="note">다른 화면이 차를 몰고 있어 시작하지 못했습니다.</p>'
    : no1?.step === "build" ? '<p class="note">지도 그리기를 시작하지 못했습니다. 본 것은 저장돼 있습니다. 까닭은 [정비]에 적혀 있습니다.</p>'
      : off || no1 ? '<p class="note">차의 프로그램이 켜지지 않았습니다. 차의 전원과 보드의 USB 선을 보고 다시 누르세요.</p>' : "");
  return { ...(stopped ? RED : STILL), title: "지도를 만들까요?", text: "차가 지나갈 바닥에서 팔레트와 낮은 물건을 치우세요. 차는 허리보다 낮은 물건을 못 봅니다.",
    mid: `${no}${v.choices([["auto", "map", "자동으로 만들기", "차가 스스로 방을 돕니다", true], ["byhand", "drive", "내가 몰면서 만들기", "벽을 따라 한 바퀴 돌면 됩니다"]])}
      <label class="name">지도 이름<input id="mapname-in" value="${esc(v.name)}" maxlength="30" autocomplete="off"></label>${mapList(hub)}` };
}
