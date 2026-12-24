// The teleop console's survey card (docs/plans/2026-12-03-real-survey-map.md 2.1; the office-survey desk rehearsal
// 2026-12-07 found the bridge's survey requests had no buttons on the page). Shown only while the bridge records a
// survey (its state carries `survey`, the recorder's view): [조사 시작], then one [M<n> 도착] per mark of the site
// record not yet pressed, then [조사 끝]. The recorder judges every press (survey_* reasons, profile.js REJECT); the
// card only shows what it said and enables a button when the operator holds the lease. A supplement drive has no
// marks: start and end only.

export const START_WAIT_S = 5; // field sheet 4-2: stand still this long after [조사 시작] before driving off
// the build finds each mark's stop (at least 1 s measured still, within 5 s of the press) and the end's stop before
// the press (survey_build): the operator stops fully, presses, and stays 2 s (Codex office-survey r1 P2-4)
export const STILL_HINT = "표시: 완전히 멈춘 뒤 누르고 2 초 더 그대로 · 끝: 2 초 멈춘 뒤 [조사 끝]";

const STATE_TEXT = {
  ready: ["조사 전", ""],
  started: ["조사 중", "ok"],
  ending: ["기록을 닫는 중", "warn"],
  ended: ["조사 끝", ""],
};

// Why the explorer ended (its report's `explore.end`; live_console_probe.py explore_scenario, survey/explore.py) in the
// operator's words; an end not listed is shown as it is.
const EXPLORE_END_KO = {
  aborted: "더 갈 길을 찾지 못함", return_failed: "시작 T 로 돌아오는 길을 찾지 못함",
  no_scans: "멈춰 선 자리에서 쓸 수 있는 스캔이 없음", match_lost: "라이다로 위치를 맞추지 못함",
  t_reference_unmatched: "시작 T 에서 본 모습과 지금 자리가 맞지 않음", left_teleop: "조종이 끊김(STOP·정지 또는 조종권 회수)",
  odometry_restart: "바퀴로 잰 위치가 끊김", no_odometry_pose: "바퀴로 잰 위치가 없음", teleop_refused: "수동 조종으로 들어가지 못함",
  state_stale: "차 상태가 오지 않음", teleop_not_entered: "수동 조종으로 들어가지 못함",
  no_start_pose: "[조사 시작] 뒤 2 초 동안 멈춘 위치를 재지 못함", odometry_restart_at_start: "시작 위치를 재는 동안 바퀴 위치가 끊김",
  survey_started_before_explorer: "[조사 시작] 이 먼저 눌림", survey_not_started: "오래 기다려도 조사가 시작되지 않음",
  handoff_timeout: "오래 기다려도 [자동 탐사] 가 눌리지 않음", survey_without_zone: "현장 기록에 구역이 없음",
  closed: "콘솔 연결이 끊김", not_started: "프로그램을 켜지 못함", exited: "프로그램이 도중에 꺼짐",
};

// what a driving explorer stands and waits for (live_console_probe.py ``waiting``)
const EXPLORE_WAITS_KO = { scans: "라이다 스캔", pose: "바퀴로 잰 위치", lease: "조종권과 수동 조종" };

function exploreEndText(x) {
  const end = String(x.end ?? "").replace(/^drive:/, "");
  const text = EXPLORE_END_KO[end] ?? (end || "이유 모름");
  return end === "exited" && Number.isInteger(x.code) ? `${text} (exit ${x.code})` : text;
}

// The explorer this console started (state.survey.explorer, tools/explorer_child.py): how far it is, or why it ended.
// null: none was started (a survey by hand, or an explorer run from a terminal).
export function explorerLine(survey) {
  const x = survey?.explorer;
  if (!x || typeof x !== "object") return null;
  const state = survey.state ?? "ready";
  if (x.state === "ended") {
    if (x.end === "survey_ended_before_handoff" || x.end === "survey_ended_before_start") {
      return { cls: "", text: "자동 탐사 없이 조사를 끝냈습니다" };
    }
    const back = x.handed_back === false ? " · 조종권을 돌려받았는지 확인하지 못했습니다" : "";
    const finish = "조종 권한을 잡고 시작 T 에 맞춘 뒤 2 초 멈췄다가 [조사 끝]";
    if (x.end === "complete" || x.end === "partial") {
      // its word on the position comes with the lease it gives back; none came (the lease ran out): not told as home
      const sure = survey.explore_end?.uncertain === false;
      const look = !sure && survey.explore_end?.uncertain !== true ? " · 위치를 맞췄는지 전해지지 않았습니다. 시작 T 와 맞는지 눈으로 확인하세요" : "";
      const what = x.end === "complete" ? "자동 탐사 끝" : "자동 탐사 끝(구역을 다 보지는 못함)";
      return { cls: back || !sure ? "warn" : "ok",
               text: `${what}${sure ? " · 시작 T 로 돌아왔습니다" : look}${state === "started" ? ` · ${finish}` : ""}${back}` };
    }
    const next = state === "ready" ? "[조사 시작] 을 누르면 손으로 조사합니다. 자동으로 하려면 위에서 [조사 모드] 를 다시 누르세요"
      : state === "started" ? finish : "";
    return { cls: "warn", text: `자동 탐사가 멈췄습니다: ${exploreEndText(x)}${next ? ` · ${next}` : ""}${back}` };
  }
  if (state !== "ready" && state !== "started") return null;
  if (x.state === "starting") {
    return x.holds_start === false
      ? { cls: "warn", text: "자동 탐사 프로그램이 아직 붙지 않았습니다 · 지금 [조사 시작] 을 누르면 손으로 조사합니다" }
      : { cls: "", text: "자동 탐사 준비 중 · 준비되면 [조사 시작] 을 누를 수 있습니다" };
  }
  if (x.state === "driving" && x.waits === "person") {
    return { cls: "warn", text: "자동 탐사가 멈춰 있습니다 · 이어 가려면 STOP 을 풀고 조종 권한을 잡은 뒤 [자동 탐사]" };
  }
  if (x.state === "driving" && x.waits) return { cls: "warn", text: `자동 탐사가 멈춰 기다립니다: ${EXPLORE_WAITS_KO[x.waits] ?? x.waits} · 돌아오면 스스로 이어 갑니다` };
  if (x.state === "driving") return { cls: "ok", text: "자동 탐사 중 · 멈추려면 STOP" };
  if (state === "ready") return { cls: "ok", text: "자동 탐사 준비됨 · 시작 T 에 세우고 [조사 시작]" };
  if (x.state === "attached" && x.waits) return { cls: "warn", text: `자동 탐사가 시작 위치를 재려고 ${EXPLORE_WAITS_KO[x.waits] ?? x.waits}를 기다립니다 · 그대로 두세요` };
  return x.state === "attached" ? { cls: "", text: "자동 탐사가 시작 위치를 재는 중 · 그대로 두세요" }
    : { cls: "", text: "[자동 탐사] 를 누르면 여기서 바로 출발합니다 · 표시는 줄자로 채점할 때만 찍습니다" };
}

// the recorder's view and the page's own time of the start's ack (performance.now() ms, or null)
// pending: a press sent and not answered yet -- every button waits (a redraw never moves a second click onto another)
// hubBuild: the console hub can build this folder (its survey settings are on, PR-E)
export function surveyCard(survey, { hasLease = false, startedAtMs = null, nowMs = 0, pending = false,
                                     hubBuild = false } = {}) {
  if (!survey || typeof survey !== "object") return { visible: false };
  const state = typeof survey.state === "string" ? survey.state : "ready";
  const [text, cls] = STATE_TEXT[state] ?? [state, "warn"];
  const ids = Array.isArray(survey.mark_ids) ? survey.mark_ids.filter((id) => typeof id === "string") : [];
  const marked = new Set(Array.isArray(survey.marked) ? survey.marked : []);
  const buttons = [];
  const can = hasLease && !pending;
  const explorer = survey.explorer && typeof survey.explorer === "object" ? survey.explorer : null;
  if (state === "ready") {
    // an explorer attached after the start does nothing: the bridge holds the start until it is there (a minute at most)
    buttons.push({ kind: "survey_start", label: "조사 시작", enabled: can && explorer?.holds_start !== true });
  }
  if (state === "started") {
    // every mark keeps its place (a pressed one stays, disabled): a quick second click never lands on [조사 끝]
    for (const id of ids) {
      const done = marked.has(id);
      buttons.push({ kind: "survey_mark", mark: id, label: done ? `${id} ✓` : `${id} 도착`, enabled: can && !done });
    }
    // the autonomous survey (plan 2026-10-27 A-v6 PR-4b): after the last mark the page gives up the lease and the
    // explorer client takes it; always in its place (enabled with no mark in or all of them) so no click lands elsewhere
    if (survey.explore === true && ids.length > 0) {
      // one this console started must be there to take the truck; one run from a terminal is not known here
      buttons.push({ kind: "explore_handoff", label: "자동 탐사",
                     enabled: can && (marked.size === 0 || ids.every((id) => marked.has(id))) && (!explorer || explorer.state === "waiting" || explorer.waits === "person") });
    }
    buttons.push({ kind: "survey_end", label: "조사 끝", enabled: can });
  }
  let wait = null;
  if (state === "started" && Number.isFinite(startedAtMs)) {
    const left = START_WAIT_S - (nowMs - startedAtMs) / 1000;
    wait = left > 0 ? `${Math.ceil(left)} 초 그대로 두세요` : "출발";
  }
  const lines = [`표시 ${marked.size}/${ids.length}`, `스캔 ${Number(survey.scans) || 0}`];
  const dropped = Number(survey.dropped) || 0;
  const errors = Number(survey.write_errors) || 0;
  const rxError = survey.scan_rx_error ? String(survey.scan_rx_error) : null;
  const problems = [];
  if (dropped) problems.push(`버린 줄 ${dropped}`);
  if (errors) problems.push(`쓰기 오류 ${errors}`);
  if (rxError) problems.push(`스캔 수신 오류 ${rxError}`);
  // the explorer drives: what the LiDAR has not seen does not hold the truck (tools/teleop_bridge.py's words)
  if (survey.explore_unseen_shown === true) problems.push("라이다가 못 본 곳은 막지 않습니다. 옆에서 지켜봐 주세요");
  // an explorer started without matching its looks never notices that its position is wrong
  if (survey.explore_pose === "odom") {
    problems.push("정합 없이 자동 탐사 중 · 위치가 어긋나도 알 수 없습니다. 차를 지켜보고, 끝나면 시작 T 와 맞는지 눈으로 확인하세요");
  }
  // the autonomous survey ended without knowing where the truck stands (its last looks were refused): "home" is only
  // the odometry's word, so the operator looks at the T
  if (survey.explore_end?.uncertain === true) {
    const path = survey.explore_end.path_since_match_m;
    const since = Number.isFinite(path) ? ` (마지막 확인 뒤 ${path.toFixed(1)} m 이동)` : "";
    problems.push(`위치 불확실${since} · 차가 시작 T 에 섰는지 눈으로 확인하고 맞추세요`);
  }
  let result = null;
  if (state === "ended") {
    const complete = survey.record?.complete === true;
    result = complete
      ? { cls: "ok", text: hubBuild ? "기록 완료 · [지도 만들기] 를 누르면 콘솔을 닫고 지도를 만듭니다"
                                    : "기록 완료 · 다리를 끝내고 빌드합니다" }
      : { cls: "warn", text: hubBuild ? "기록에 빠진 데가 있습니다 · 지도는 만들 수 있습니다. 만든 뒤 모양을 확인하세요"
                                      : "기록에 빠진 데가 있습니다 · 다리를 끝내고 빌드한 뒤 지도 모양을 확인하세요" };
    if (hubBuild) buttons.push({ kind: "hub_build", label: "지도 만들기", enabled: hasLease && !pending });
  }
  return {
    visible: true, state, text, cls, buttons, wait, folder: String(survey.folder ?? ""),
    hint: state === "started" ? STILL_HINT : null,
    counts: lines.join(" · "), problems, result, explorer: explorerLine(survey),
    lease: hasLease ? null : "조종 권한을 받아야 누를 수 있습니다",
  };
}

// the request a button sends (main.js), or null for anything else
export function surveyRequest(dataset) {
  const kind = dataset?.survey;
  if (kind === "survey_start" || kind === "survey_end") return { kind, fields: {} };
  if (kind === "explore_handoff") return { kind: "lease_release", fields: { handoff: "explore" } }; // the explorer takes it next
  if (kind === "survey_mark" && typeof dataset.mark === "string" && dataset.mark) return { kind, fields: { mark: dataset.mark } };
  if (kind === "hub_build" && typeof dataset.folder === "string" && dataset.folder) {
    return { kind: "survey_build", hub: true, fields: { folder: dataset.folder } }; // the hub's request (PR-E)
  }
  return null;
}
