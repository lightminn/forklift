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
  if (state === "ready") buttons.push({ kind: "survey_start", label: "조사 시작", enabled: can });
  if (state === "started") {
    // every mark keeps its place (a pressed one stays, disabled): a quick second click never lands on [조사 끝]
    for (const id of ids) {
      const done = marked.has(id);
      buttons.push({ kind: "survey_mark", mark: id, label: done ? `${id} ✓` : `${id} 도착`, enabled: can && !done });
    }
    // the autonomous survey (plan 2026-10-27 A-v6 PR-4b): after the last mark the page gives up the lease and the
    // explorer client takes it; always in its place (enabled once every mark is in) so no click lands elsewhere
    if (survey.explore === true && ids.length > 0) {
      buttons.push({ kind: "explore_handoff", label: "자동 탐사", enabled: can && ids.every((id) => marked.has(id)) });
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
      : { cls: "crit", text: "기록이 완전하지 않습니다 · 빌드가 받지 않습니다 (4 부터 다시)" };
    // the build only on a record the recorder closed cleanly: the hub checks it too before it stops this console
    if (complete && hubBuild) buttons.push({ kind: "hub_build", label: "지도 만들기", enabled: hasLease && !pending });
  }
  return {
    visible: true, state, text, cls, buttons, wait, folder: String(survey.folder ?? ""),
    hint: state === "started" ? STILL_HINT : null,
    counts: lines.join(" · "), problems, result,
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
