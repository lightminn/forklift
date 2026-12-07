// The teleop console's survey card (docs/plans/2026-12-03-real-survey-map.md 2.1; the office-survey desk rehearsal
// 2026-12-07 found the bridge's survey requests had no buttons on the page). Shown only while the bridge records a
// survey (its state carries `survey`, the recorder's view): [조사 시작], then one [M<n> 도착] per mark of the site
// record not yet pressed, then [조사 끝]. The recorder judges every press (survey_* reasons, profile.js REJECT); the
// card only shows what it said and enables a button when the operator holds the lease. A supplement drive has no
// marks: start and end only.

export const START_WAIT_S = 5; // field sheet 4-2: stand still this long after [조사 시작] before driving off

const STATE_TEXT = {
  ready: ["조사 전", ""],
  started: ["조사 중", "ok"],
  ending: ["기록을 닫는 중", "warn"],
  ended: ["조사 끝", ""],
};

// the recorder's view and the page's own time of the start's ack (performance.now() ms, or null)
export function surveyCard(survey, { hasLease = false, startedAtMs = null, nowMs = 0 } = {}) {
  if (!survey || typeof survey !== "object") return { visible: false };
  const state = typeof survey.state === "string" ? survey.state : "ready";
  const [text, cls] = STATE_TEXT[state] ?? [state, "warn"];
  const ids = Array.isArray(survey.mark_ids) ? survey.mark_ids.filter((id) => typeof id === "string") : [];
  const marked = new Set(Array.isArray(survey.marked) ? survey.marked : []);
  const buttons = [];
  if (state === "ready") buttons.push({ kind: "survey_start", label: "조사 시작", enabled: hasLease });
  if (state === "started") {
    for (const id of ids) {
      if (!marked.has(id)) buttons.push({ kind: "survey_mark", mark: id, label: `${id} 도착`, enabled: hasLease });
    }
    buttons.push({ kind: "survey_end", label: "조사 끝", enabled: hasLease });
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
  let result = null;
  if (state === "ended") {
    const complete = survey.record?.complete === true;
    result = complete
      ? { cls: "ok", text: "기록 완료 · 다리를 끝내고 빌드합니다" }
      : { cls: "crit", text: "기록이 완전하지 않습니다 · 빌드가 받지 않습니다 (4 부터 다시)" };
  }
  return {
    visible: true, state, text, cls, buttons, wait, folder: String(survey.folder ?? ""),
    counts: lines.join(" · "), problems, result,
    lease: hasLease ? null : "조종 권한을 받아야 누를 수 있습니다",
  };
}

// the request a button sends (main.js), or null for anything else
export function surveyRequest(dataset) {
  const kind = dataset?.survey;
  if (kind === "survey_start" || kind === "survey_end") return { kind, fields: {} };
  if (kind === "survey_mark" && typeof dataset.mark === "string" && dataset.mark) return { kind, fields: { mark: dataset.mark } };
  return null;
}
