// The bench console's screen model (docs/plans/2026-11-27-bench-console.md 4, 4.1, 4.4 B2). Pure module: no DOM, no
// sockets. The back end (tools/bench_console.py) judges every request; this page shapes what the operator typed, keeps
// the bench requests it sent (dropped on a disconnect, never resent on the next connection) and the last 10 s for the
// graph. B2: a hold (position kept by the measured count), a stop after N turns or N counts, a measuring run --
// steering and lift on the KTH source, the wheels on the MT source (A1c-3, plan 4.5 decision 12: motor shaft turns, the
// wheel turns derived beside them); the second bypasses (A2-2, plan 4.6 decision 6): the KTH-invalid bit on steering
// and lift (a duty run only), the host's wheel encoder bypasses.

export const AXES = ["L", "R", "M", "H"];
export const DEFAULT_SOURCE = { L: "mt", R: "mt", M: "kth", H: "kth" };
export const KTH_CPR = 4096; // the KTH sensor's counts per turn (the back end's fixed value)
export const COUNTS_MAX = 2 ** 31 - 1; // a distance in counts: 1 .. 2^31-1 (plan 4.5 decision 11)
// every check a bench run turns off by default (user 2026-11-30) and the axes it applies to -- the bench10 image's
// BENCH_SET bits, then the host's own; a box ticked under 고급 keeps that check ON for the run (checks_on)
export const BYPASS = { steer_range: ["M"], lift_range: ["H"], kth_invalid: ["M", "H"],
  progress_watch: ["L", "R", "M", "H"], kth_zero: ["M", "H"], driver_fault: ["L", "R", "M", "H"],
  wheel_jump: ["L", "R"],
  enc_stuck: ["L", "R"], enc_polarity: ["L", "R"] };
export const HOST_BYPASS = ["enc_stuck", "enc_polarity"]; // never a BENCH_SET bit: the early stop leaves them out
export const GRAPH_WINDOW_MS = 10000;
export const HOLD_TARGETS = ["zero", "here", "abs", "rel"];
export const MT_HOLD_TARGETS = ["here", "rel"]; // an incremental count has no zero or absolute angle (plan 4.5)
export const HIGH_DUTY_DISTANCE = 0.4; // a distance stop above this duty is shown as unverified, never refused
const BENCH_REQUESTS = new Set(["bench_run", "bench_stop", "bench_disarm", "clear_faults"]);

export function isBenchWelcome(welcome) {
  return Boolean(welcome && welcome.session === "bench");
}

// Which inputs are open for this form (plan 4: fields that do not fit the source are disabled).
export function fieldState(form) {
  const axis = AXES.includes(form.axis) ? form.axis : "L";
  const measured = axis === "M" || axis === "H" ? "kth" : "mt"; // the axis's measured source (plan 0.1)
  // the KTH-invalid bit: nothing measured by the KTH starts with it -- the source is none, never back to kth (plan 4.6
  // decision 6, independent review P3)
  // every soft check is off by default; checks_on names those kept on (user 2026-11-30). The KTH-invalid bypass is
  // the back end's own for a source-none run on M or H, so the source list is always the axis's two
  const on = form.checks_on ?? [];
  const sources = [measured, "none"];
  const rangeName = axis === "M" ? "steer_range" : axis === "H" ? "lift_range" : null;
  const rangeOff = rangeName !== null && !on.includes(rangeName);
  const source = sources.includes(form.source) ? form.source : DEFAULT_SOURCE[axis];
  const kinv = measured === "kth" && source === "none" && !on.includes("kth_invalid");
  const counted = source === measured; // KTH on steering and lift, MT on a wheel
  // a speed run (2026-12-02): a wheel on its MT count, the duty set by the host's speed loop
  // a homing (2026-12-03): the lift on its KTH count, the duty set by the host's homing loop
  const mode = counted && form.mode === "hold" ? "hold"
    : counted && source === "mt" && form.mode === "speed" ? "speed"
      : counted && axis === "H" && form.mode === "home" ? "home" : "duty";
  const unit = form.stop_unit === "counts" ? "counts" : "turns"; // the shown stop field; the hidden one is not read
  const stopValue = num(unit === "counts" ? form.stop_counts : form.stop_turns);
  return {
    sources,
    source,
    mode,
    mt: counted && source === "mt",
    holdOpen: counted, // a hold needs the measured count
    speedOpen: counted && source === "mt", // a wheel's MT count
    homeOpen: counted && axis === "H", // the lift's KTH count
    holdTargets: source === "mt" ? MT_HOLD_TARGETS : HOLD_TARGETS,
    stopOpen: counted && mode === "duty", // a stop after N turns or N counts: a duty run on the measured count
    stopUnit: unit,
    stopValue,
    measureOpen: counted && mode === "duty" && stopValue === null,
    signNeeded: counted && (mode === "hold" || stopValue !== null || form.measure === true),
    kthInvalid: kinv,
    bypassOpen: Object.fromEntries(Object.entries(BYPASS).map(([name, axes]) => [name, axes.includes(axis)])),
    windowOpen: (axis === "M" || axis === "H") && !rangeOff,
    rangeOff,
    wheel: axis === "L" || axis === "R",
  };
}

// Python's round(): halves to the even neighbour (the back end's quantization, never JS Math.round's halves up)
function pyRound(x) {
  const f = Math.floor(x);
  const d = x - f;
  if (d > 0.5) return f + 1;
  if (d < 0.5) return f;
  return f % 2 === 0 ? f : f + 1;
}

function num(v) {
  if (v === "" || v === null || v === undefined) return null;
  const x = typeof v === "number" ? v : Number(v);
  return Number.isFinite(x) ? x : NaN;
}

// The run's kind as the back end reads it (plan 4.4 decision 2): a hold, a stop after N turns, a measuring run, or a
// plain duty run (a B1-style request with the KTH source stays a plain duty run).
export function runKind(form) {
  const fs = fieldState(form);
  if (fs.mode === "hold") return "hold";
  if (fs.mode === "speed") return "speed";
  if (fs.mode === "home") return "home";
  if (fs.stopOpen && fs.stopValue !== null) return "distance";
  if (fs.measureOpen && form.measure === true) return "measure";
  return "duty";
}

// What a change of axis, source or mode leaves behind: nothing (user 2026-11-30 -- every field keeps its last value;
// the duty and the time are kept per axis, starting at RUN_DEFAULTS). Returns the form keys to empty.
export function clearedOnChange(changed) {
  if (changed === "axis" || changed === "source" || changed === "mode" || changed === "kth_invalid") return [];
  // a switch between N turns and N counts empties both: the hidden one never goes out (plan 4.5 decision 12)
  if (changed === "stop_unit") return ["stop_turns", "stop_counts"];
  // a value typed for 'move by N counts' never goes out as an absolute angle, nor the other way (B2b r1 P1-2)
  if (changed === "hold_target") return ["hold_value"];
  return [];
}

// The duty and the time a run starts with on an axis never used on this page (user 2026-11-30): never an empty field.
// A hold remembers its own time apart from the duty runs' and starts at 30 s (user 2026-11-30: a hold under the duty
// runs' 1 s ended at once).
export const RUN_DEFAULTS = { duty: "0.1", seconds: "1" };
export const HOLD_SECONDS_DEFAULT = "30";
// The time field's memory slot for a mode: holds apart from every duty-like run (duty, distance, measure).
export function timeSlot(mode) {
  return mode === "hold" || mode === "speed" || mode === "home" ? mode : "duty";
}
// A homing's defaults (the back end's bench_home, 2026-12-03): every field may be left empty for these.
export const HOME_SECONDS_DEFAULT = "10";
export const HOME_DEFAULTS = { down_sign: "-1", cap: "0.06", ilim: "1.5", rps: "2", backoff_turns: "0.5",
  still_s: "0.3", slow_ratio: "0.2", bottom_a: "0.3" };
const HOME_FIELDS = [["home_down_sign", "down_sign"], ["home_cap", "cap"], ["home_ilim", "ilim"], ["home_rps", "rps"],
  ["home_backoff_turns", "backoff_turns"], ["home_still_s", "still_s"], ["home_slow_ratio", "slow_ratio"],
  ["home_bottom_a", "bottom_a"]];

// The homing's live line, or null: the phase, the count and the duty the loop sends.
export function homeLine(hm) {
  if (!hm || typeof hm !== "object") return null;
  const phase = { down: "내리는 중", turn: "바닥 — 방향 전환", backoff: "올리는 중", stop: "멈추는 중" }[hm.phase]
    ?? hm.phase ?? "—";
  const f = (v, d) => (v === null || v === undefined || !Number.isFinite(v) ? "—" : v.toFixed(d));
  return `${phase} · 카운트 ${hm.count ?? "—"} · 듀티 ${f(hm.duty, 3)}${hm.limited ? " · 전류 제한 중" : ""}`;
}

// The homing's result line, or null: the outcome, the bottom's time and current, the origin.
export function homeResultLine(hm) {
  if (!hm || typeof hm !== "object" || hm.outcome === undefined) return null;
  const words = { homed: "원점 잡음", bottom_not_found: "바닥 못 찾음", backoff_incomplete: "바닥 찾음 · 올리기 못 마침",
    count_lost: "바닥 찾음 · 카운트 끊김(원점 없음)", origin_unconfirmed: "바닥 찾음 · 정지 위치 미확인(원점 없음)",
    wrong_direction: "방향 반대로 멈춤(시작 0.3 s 안에 카운트가 내림 반대로 움직임 — 센서 방향 확인)",
    ended_early: "바닥 찾음 · 정상 끝이 아님(STOP·만료 등, 원점 없음)",
    sank_back: "바닥 찾음 · 멈춘 뒤 바닥 쪽으로 되밀림(원점 없음)" };
  const parts = [words[hm.outcome] ?? hm.outcome];
  if (hm.bottom_found) {
    parts.push(`바닥 ${hm.bottom_s} s · 카운트 ${hm.bottom_count} · 바닥 구간 평균 ${hm.bottom_window_a} A`);
    // the soft bottom's judgement (lead 2026-12-03): the free speed it compared with and the share left then
    if (hm.bottom_rule === "slowed") {
      const ref = hm.bottom_ref_rps !== undefined && hm.bottom_ref_rps !== null && hm.bottom_ref_rps !== hm.free_rps
        ? `(기준 ${hm.bottom_ref_rps} rev/s)` : "";
      parts.push(`자유 하강 ${hm.free_rps ?? "—"} rev/s · 판정 때 움직임 ${Math.round((hm.bottom_speed_ratio ?? 0) * 100)} %${ref}`
        + (hm.bottom_window_counts !== undefined && hm.bottom_window_counts !== null
          ? ` · 판정 창 카운트 폭 ${hm.bottom_window_counts}` : ""));
    }
    if (hm.travel_counts !== null && hm.travel_counts !== undefined) {
      // no free descent measured (judged by the standing rule), or an old record's count that never moved: already
      // at the bottom or too little duty
      const still = hm.bottom_rule !== undefined ? hm.bottom_rule === "standing" : hm.travel_counts <= 8;
      parts.push(`바닥까지 ${hm.travel_counts} 카운트${still ? "(자유 하강 없음 — 이미 바닥이거나 듀티 부족)" : ""}`);
    }
  }
  if (hm.backoff_end_count !== null && hm.backoff_end_count !== undefined) {
    parts.push(`올림 도달 카운트 ${hm.backoff_end_count}`);
  }
  if (hm.origin_count !== null && hm.origin_count !== undefined) {
    parts.push(`원점 카운트 ${hm.origin_count}(바닥에서 ${hm.backoff_counts})`);
  }
  parts.push(`최고 전류 ${hm.peak_current_a ?? "—"} A`);
  return parts.join(" · ");
}
// A speed run's first time on an axis (2026-12-02): long enough to settle and measure.
export const SPEED_SECONDS_DEFAULT = "10";
// A speed run's defaults (the back end's bench_speed): the cap at the bench image's wheel limit, the PI gains.
export const SPEED_DEFAULTS = { cap: "0.2", kp: "0.002", ki: "0.02" };
export const SPEED_CAP_MAX = 1.0; // the bench image's wheel limit (lim=lr1)

// The speed run's live line, or null: the target, the measured speed and the duty the loop sends.
export function speedLine(sp) {
  if (!sp || typeof sp !== "object") return null;
  const f = (v, d) => (v === null || v === undefined || !Number.isFinite(v) ? "—" : v.toFixed(d));
  return `목표 ${f(sp.target_rps, 1)} rev/s · 측정 ${f(sp.rps, 1)} rev/s · 듀티 ${f(sp.duty, 3)}`;
}

// The speed run's result line, or null: settle time, steady mean ± std, error to the target.
export function speedResultLine(sp) {
  if (!sp || typeof sp !== "object" || sp.mean_rps === undefined) return null;
  if (sp.mean_rps === null) return `측정 구간 없음(너무 짧거나 속도를 읽지 못함) · 최고 듀티 ${sp.peak_duty ?? "—"}`;
  const settle = sp.settled ? `정착 ${sp.settle_s.toFixed(2)} s` : "정착 안 됨(뒤쪽 절반으로 계산)";
  return `${settle} · 안정 구간 평균 ${sp.mean_rps.toFixed(2)} ± ${sp.std_rps.toFixed(2)} rev/s`
    + ` · 목표 ${sp.target_rps} 대비 ${sp.error_rps >= 0 ? "+" : ""}${sp.error_rps.toFixed(2)} rev/s`
    + ` (${sp.error_pct >= 0 ? "+" : ""}${sp.error_pct.toFixed(1)} %) · 최고 듀티 ${sp.peak_duty}`
    + (sp.kp !== undefined ? ` · kp ${sp.kp} · ki ${sp.ki} · 상한 ${sp.cap}` : "");
}
// bench14: the drivers' handling a run may ask (the back end's choices), and their defaults.
export const TSD_CHOICES = ["retry", "latch"];
export const OCP_CHOICES = ["latch", "retry"];
export const SLEW_CHOICES = [1.2, 6.7, 11.4, 17];
export const DRV_DEFAULTS = { tsd: "retry", ocp: "latch", slew: "6.7" };

// The heat test's line for a result (bench14), or null: the first driver fault's time, the current before it and the
// overheat share.
export function heatLine(heat) {
  if (!heat || typeof heat !== "object") return null;
  const first = heat.first_fault_s === null || heat.first_fault_s === undefined
    ? "드라이버 이상 없음" : `첫 드라이버 이상 ${heat.first_fault_s.toFixed(2)} s`
      + (heat.first_status !== null && heat.first_status !== undefined
        ? ` (0x${heat.first_status.toString(16).toUpperCase().padStart(2, "0")})` : "");
  const cur = heat.mean_ma === null || heat.mean_ma === undefined ? ""
    : ` · 그때까지 평균 ${(heat.mean_ma / 1000).toFixed(2)} A, 최대 ${(heat.max_ma / 1000).toFixed(2)} A`;
  const share = ` · 과열 표본 ${Math.round((heat.tsd_share ?? 0) * 100)} %`;
  return `열: ${first}${cur}${share} · 구동 ${(heat.driven_s ?? 0).toFixed(2)} s`;
}
export const CLEAR_CAUSE_DEFAULT = "벤치 고장 해제";

// Why the start is off, as one short word for beside the button (null: it is on). The lease first: the page takes a
// free one by itself (user 2026-11-30), so 'no_lease' stays only while another console holds it or the take is on
// its way.
export function startBlocked({ lease, state, runPending, clearPending = false }) {
  if (!lease) return state?.lease ? "lease_other" : "no_lease";
  if (!state) return "no_state";
  if (state.run) return "running";
  if (runPending) return "sending";
  if (clearPending || state.clear) return "clearing"; // the clear's own result first (Codex auto-lease r1 P2-6)
  if (!state.ready) return "not_ready";
  // a latched board drives nothing: the start would only record a no_drive run (2026-11-30 gui_1130c)
  if (["FAULT", "ESTOP"].includes(state.board?.mode)) return "latched";
  // bench14: the drivers are re-initialising (a SET's new handling) or a hot one is still cooling: the board retries
  // by itself, and an ARM now would be refused (Codex bench14 P3)
  if (state.board?.mode === "DISARMED" && state.board?.drivers_ready === false) return "drivers";
  return null;
}

// Whether the page should ask for the lease now: a bench session whose own state (this welcome's epoch) says nobody
// holds it, the page shown, no request of its own in flight, not asked in the last 3 s, and the operator has not
// released it by hand (then it waits for the operator's own take: Codex auto-lease r1 P2-1/P2-2, P3).
export function shouldTakeLease({ welcome, lease, state, lastAskMs, nowMs, inFlight = false, released = false,
  shown = true }) {
  if (welcome?.session !== "bench" || welcome?.capabilities?.control === false) return false;
  if (lease || !state || state.lease || inFlight || released || !shown) return false;
  if (welcome.session_epoch !== undefined && state.session_epoch !== welcome.session_epoch) return false;
  return lastAskMs === null || nowMs - lastAskMs >= 3000;
}

// What the start will actually send, in words, when a kept field is not part of it (Codex auto-lease r1 P2-3): the
// KTH-invalid bypass or the none source turns a hold or a stop into a plain timed duty run.
export function runNote(form) {
  const fs = fieldState(form);
  const asked = form.mode === "hold" || num(form.stop_turns) !== null || num(form.stop_counts) !== null
    || form.measure === true;
  if (!asked || runKind(form) !== "duty") return null;
  const duty = num(form.duty === "" || form.duty === undefined ? RUN_DEFAULTS.duty : form.duty);
  const secs = num(form.seconds === "" || form.seconds === undefined ? RUN_DEFAULTS.seconds : form.seconds);
  return { why: fs.kthInvalid ? "kth_invalid" : "source_none", duty, seconds: secs };
}

// The bypass boxes a change unticks: none (user 2026-11-30). A ticked bypass stays for the session, shown in the
// bypass chips and recorded with each run; one that does not belong to the picked axis is not sent (runFields).
export function bypassClearedOnChange(_changed) {
  return [];
}

// The bench_run fields from the form; problems are the page's own shape checks (the server judges the limits).
export function runFields(form) {
  const fs = fieldState(form);
  const problems = [];
  const axis = AXES.includes(form.axis) ? form.axis : null;
  if (!axis) problems.push("axis");
  const kind = runKind(form);
  // a hold's duty is its own cap field and may be left out (the back end then takes 0.15, as the CLI does); a duty
  // run's is the duty field -- one never stands in for the other (B2b r1 P1-1)
  // an emptied duty or time field takes RUN_DEFAULTS (user 2026-11-30: no field to fill); a typo stays a problem
  const duty = kind === "home" ? null : kind === "speed"
    ? num(form.speed_cap === "" || form.speed_cap === undefined ? SPEED_DEFAULTS.cap : form.speed_cap)
    : num(kind === "hold" ? form.hold_cap : (form.duty === "" || form.duty === undefined
      ? RUN_DEFAULTS.duty : form.duty));
  // an emptied time takes the kind's own start value (a homing 10 s: Codex home r1 P2-5)
  const seconds = num(form.seconds === "" || form.seconds === undefined
    ? (kind === "home" ? HOME_SECONDS_DEFAULT : RUN_DEFAULTS.seconds) : form.seconds);
  if (form.mode === "speed" && kind !== "speed") problems.push("speed_not_open"); // never a duty run instead
  if (form.mode === "home" && kind !== "home") problems.push("home_not_open"); // never a duty run instead (Codex P2)
  if (kind === "home") {
    // its cap is home.cap: no duty goes out (the back end refuses one beside it)
  } else if (kind === "speed") {
    // the server's one rule: from 0.0001 (the wire's step) to the cap's maximum (Codex bench15 r3 P3)
    if (duty === null || Number.isNaN(duty) || duty < 0.0001 || duty > SPEED_CAP_MAX) problems.push("speed_cap");
  } else if ((duty === null && kind !== "hold") || Number.isNaN(duty)) {
    problems.push(kind === "hold" ? "hold_cap" : "duty");
  }
  // the back end's own quantization check, the same kind and rounding: a distance run's duty must stay non-zero on the
  // wire (B2b r2 P2-1); the other kinds' small duties are the back end's to judge
  if (kind === "distance" && duty !== null && !Number.isNaN(duty) && pyRound(Math.abs(duty) * 10000) < 1) {
    problems.push("duty_too_small");
  }
  if (seconds === null || Number.isNaN(seconds)) problems.push("seconds");
  // a KTH-invalid run is a duty run whatever is left in the measured fields: its source is none, so runKind never
  // reads them and nothing of them is sent (user 2026-11-30: no check stands before the start for it)
  const fields = { axis, source: fs.source, mode: ["hold", "speed", "home"].includes(kind) ? kind : "duty", seconds,
    checks_on: (form.checks_on ?? []).filter((n) => fs.bypassOpen[n]) };
  if (duty !== null) fields.duty = duty;
  // the units this page derived its wheel turn and one-count check from: the back end refuses a run whose own read
  // differs (Codex A1c-3 r1 P2-2)
  if (kind !== "duty" && fs.mt && units(form)) fields.units_seen = units(form);
  if (kind !== "duty") {
    // the sensor's sign: +1 unless -1 is picked (user 2026-11-30; the bench measured S = +1)
    fields.count_sign = num(form.count_sign) === -1 ? -1 : 1;
    // the bundle's setup mark: a speed check's only, and never beside a setup that contradicts it (B2b r1 P2)
    if (form.same_setup === true && kind !== "hold" && kind !== "home"
        && !["coupled", "lifted"].includes(form.physical_setup)) {
      fields.same_setup_as_bundle = true;
    }
  }
  if (kind === "speed") {
    const rps = num(form.speed_rps);
    if (rps === null || Number.isNaN(rps) || rps === 0) problems.push("speed_rps");
    const speed = { rps };
    for (const [k, key] of [["speed_kp", "kp"], ["speed_ki", "ki"]]) {
      const v = num(form[k]);
      if (Number.isNaN(v) || (v !== null && v < 0)) problems.push(k);
      else if (v !== null) speed[key] = v;
    }
    fields.speed = speed;
  }
  if (kind === "home") {
    // every setting optional: an empty field takes the back end's default; a typo is a problem, never sent
    const home = {};
    for (const [k, key] of HOME_FIELDS) {
      const v = num(form[k]);
      if (v === null) continue;
      const ok = key === "down_sign" ? v === 1 || v === -1
        : key === "slow_ratio" ? Number.isFinite(v) && v > 0 && v < 1 : Number.isFinite(v) && v > 0;
      if (ok) home[key] = v; else problems.push(k);
    }
    fields.home = home;
  }
  if (kind === "hold") {
    // MT: here and rel only; none picked holds here (user 2026-11-30: no field to fill before the start)
    const t = fs.holdTargets.includes(form.hold_target) ? form.hold_target : (form.hold_target ? null : "here");
    if (!t) problems.push("hold_target");
    const hold = {};
    if (t === "zero" || t === "here") hold.target = t;
    else if (t) {
      const v = num(form.hold_value);
      if (v === null || Number.isNaN(v) || !Number.isInteger(v)) problems.push("hold_value");
      else hold.target = `${t}:${v}`;
    }
    for (const [k, key] of [["hold_kp", "kp"], ["hold_ki", "ki"], ["hold_kd", "kd"], ["hold_min_duty", "min_duty"],
      ["hold_slew", "slew"], ["hold_ilim", "ilim"]]) {
      const v = num(form[k]);
      if (Number.isNaN(v)) problems.push(k);
      else if (v !== null) hold[key] = v;
    }
    const db = num(form.hold_deadband);
    if (Number.isNaN(db) || (db !== null && !Number.isInteger(db))) problems.push("hold_deadband");
    else if (db !== null) hold.deadband = db;
    fields.hold = hold;
    if (fs.mt && units(form) && !units(form).motor_cpr) problems.push("no_motor_cpr"); // an MT hold needs the CPR
  } else if (kind === "distance" && fs.stopUnit === "counts") {
    const counts = fs.stopValue;
    if (Number.isNaN(counts) || !Number.isInteger(counts) || counts < 1 || counts > COUNTS_MAX) {
      problems.push("stop_counts");
    } else fields.stop = { counts };
  } else if (kind === "distance") {
    const turns = fs.stopValue;
    // the counts per turn: the KTH sensor's, or the wheel's motor shaft CPR as the console read it (none known: the
    // back end judges, and refuses a side without one)
    const cpr = fs.mt ? units(form)?.motor_cpr ?? null : KTH_CPR;
    if (Number.isNaN(turns) || turns === null || turns <= 0) problems.push("stop_turns");
    else if (fs.mt && units(form) && cpr === null) problems.push("no_motor_cpr"); // the side gives counts per wheel only
    else if (cpr !== null && pyRound(turns * cpr) < 1) problems.push("stop_turns_too_small"); // less than one count
    else fields.stop = { turns };
  } else if (kind === "measure") {
    fields.measure = true;
  }
  if (kind !== "hold" && kind !== "home") { // a homing's limit is home.ilim
    // bench16 (lead 2026-12-02): the board's current limit, A; empty: the back end's default (speed 4, others none)
    const v = num(form.run_ilim);
    if (Number.isNaN(v) || (v !== null && v < 0)) problems.push("run_ilim");
    else if (v !== null) fields.run_ilim = v;
  }
  // no limit fields: the back end fills the run axis's BENCH_SET limits from the duty (a hold's cap) and the time
  if (fs.windowOpen) {
    // optional (user 2026-11-30): both empty, the run ends by time and the board's limits; one of the two, a typo
    const lo = num(form.window_lo);
    const hi = num(form.window_hi);
    if (lo === null && hi === null) { /* no window */ } else if (lo === null || hi === null || Number.isNaN(lo)
        || Number.isNaN(hi)) problems.push("window");
    else fields.window = [lo, hi];
  }
  if (typeof form.physical_setup === "string" && form.physical_setup) fields.physical_setup = form.physical_setup;
  // a free note kept with the run (2026-12-02: the supply voltage read on a multimeter); never required
  if (typeof form.memo === "string" && form.memo.trim()) fields.memo = form.memo.trim().slice(0, 200);
  // bench14 (user 2026-11-30): the drivers' handling for this run -- overheat retry or latch, overcurrent latch or
  // retry, the output slew rate (V/us); a value not offered is a problem, never sent as something else
  if (form.tsd !== undefined && form.tsd !== "") {
    if (TSD_CHOICES.includes(form.tsd)) fields.tsd = form.tsd; else problems.push("tsd");
  }
  if (form.ocp !== undefined && form.ocp !== "") {
    if (OCP_CHOICES.includes(form.ocp)) fields.ocp = form.ocp; else problems.push("ocp");
  }
  if (form.slew !== undefined && form.slew !== "") {
    const sv = num(form.slew);
    if (SLEW_CHOICES.includes(sv)) fields.slew = sv; else problems.push("slew");
  }
  // the trapezoid's up and down time (고급): empty, the default |duty|/0.5 s; 0, none
  const rampS = num(form.ramp_s);
  if (kind !== "hold" && kind !== "home") { // no trapezoid on either: a value left in the field never blocks it
    if (Number.isNaN(rampS) || (rampS !== null && rampS < 0)) problems.push("ramp_s");
    else if (rampS !== null) fields.ramp_s = rampS;
  }
  return { fields, problems };
}

// The wheel's MT units the console read (its welcome's bench_units, MtUnits.record), or null.
export function units(form) {
  const u = form?.units?.[form?.axis];
  return u && typeof u === "object" ? u : null;
}

// A wheel turn derived from a stop typed in motor shaft turns or counts (plan 4.5 decision 11: shown only, never sent):
// counts / counts per wheel turn. null when the units are unknown.
export function wheelTurns(form) {
  const fs = fieldState(form);
  const u = units(form);
  const v = fs.stopValue;
  if (!fs.mt || !u || v === null || Number.isNaN(v) || !(u.counts_per_wheel_rev > 0)) return null;
  if (fs.stopUnit === "counts") return v / u.counts_per_wheel_rev;
  return u.motor_cpr ? (v * u.motor_cpr) / u.counts_per_wheel_rev : null;
}

// The back end's advisory names on the screen's keys.
const ADVISORY_KEYS = { high_duty_distance_unverified: "highDutyDistance", mt_signal_unverified: "mtUnverified",
  count_sign_against_board_encoder_sign: "countSignAgainst", kth_invalid_bypassed: "kthInvalid",
  lift_load_holding_premise: "liftHolding", units_changed: "unitsChanged" };
export function adviceKey(a) {
  return ADVISORY_KEYS[a] ?? a;
}

// Plan 0.2, 4.4 and 4.5: shown and recorded, never enforced.
export function advice(form) {
  const out = [];
  const fs = fieldState(form);
  if (fs.rangeOff) out.push("rangeOff");
  const kind = runKind(form);
  const duty = num(kind === "hold" ? form.hold_cap : form.duty);
  if (kind === "distance" && duty !== null && Math.abs(duty) > HIGH_DUTY_DISTANCE) out.push("highDutyDistance");
  if (fs.mt && kind !== "duty") {
    out.push("mtUnverified"); // MT is not fitted: counts, not a verified wheel motion (the back end says the same)
    if (num(form.count_sign) === -1) out.push("countSignAgainst");
  }
  if (fs.kthInvalid) {
    out.push("kthInvalid"); // no position protection while invalid (plan 4.6 decision 8)
    if (form.axis === "H") out.push("liftHolding");
  }
  return out;
}

// The checked-range mark before the start (plan 4.4 decision 2): the 5.1 bundle's range is not in yet, so a stop after
// N turns or a measuring run is 'unchecked'; a hold's gains and settling are checked apart. The result carries the back
// end's own mark.
export function rangeMarkBefore(form) {
  const kind = runKind(form);
  if (kind === "hold") return "not_applicable";
  if (fieldState(form).mt && (kind === "distance" || kind === "measure")) return "not_applicable"; // MT not fitted
  if (kind === "distance" || kind === "measure") return "unchecked";
  return null;
}

// The bypass chips: what the MCU confirmed (its BENCH_STATE) apart from what the host applies.
export function bypassChips(state) {
  const run = state?.run ?? null;
  const mcu = state?.bench?.mcu_bypass ?? [];
  return { mcu: [...mcu], host: [...(run?.bypass_host ?? [])], asked: [...(run?.bypass_asked ?? [])] };
}

// The result panel's rows from a bench_result (verdict 1 in B1; 2 and 3 with B2).
export function resultView(result) {
  if (!result) return null;
  const v = result.verdict?.run_cleanup ?? { ok: false, why: ["no_verdict"] };
  return {
    ok: Boolean(v.ok),
    why: [...(v.why ?? [])],
    closed: result.closed ?? null,
    stopReason: result.stop_reason ?? null,
    aborted: result.aborted ?? null,
    peakCurrentMa: Array.isArray(result.peak_current_ma) ? [...result.peak_current_ma] : null,
    heat: result.heat && typeof result.heat === "object" ? { ...result.heat } : null, // bench14
    speed: result.speed && typeof result.speed === "object" ? { ...result.speed } : null, // 2026-12-02
    home: result.home && typeof result.home === "object" ? { ...result.home } : null, // 2026-12-03
    memo: typeof result.memo === "string" ? result.memo : null,
    currentLimitedS: typeof result.current_limited_s === "number" ? result.current_limited_s : null, // bench15
    heldS: typeof result.held_s === "number" ? result.held_s : null, // bench15: still at 3 A or more
    drv: result.tsd ? { tsd: result.tsd, ocp: result.ocp ?? null, slew: result.slew ?? null } : null,
    record: result.record ?? null,
    axis: result.axis ?? null,
    kind: result.kind ?? "duty",
    start: result.start ?? null,
    labels: [...(v.labels ?? [])],
    notes: [...(result.notes ?? [])],
    lateAborts: [...(result.late_aborts ?? [])],
    boardCause: result.board_cause ?? null,
    cleanup: result.cleanup ?? null,
    recordComplete: result.record_complete ?? null,
    rangeMark: result.range_mark ?? null,
    advisories: [...(result.advisories ?? [])],
    source: result.source ?? null,
    units: result.units ?? null,
    holdVerdict: result.hold ? {
      result: result.hold.verdict?.result ?? null,
      why: [...(result.hold.verdict?.why ?? [])],
      endError: result.hold.verdict?.end_error ?? null,
      insideShare: result.hold.verdict?.settle?.samples
        ? result.hold.verdict.settle.inside / result.hold.verdict.settle.samples
        : Number.isFinite(result.hold.verdict?.inside_share) ? result.hold.verdict.inside_share : null,
      // a held MT hold: the time seen inside the deadband and why that cannot settle it (plan 4.5 decision 8)
      insideS: Number.isFinite(result.hold.verdict?.inside_s) ? result.hold.verdict.inside_s : null,
      note: result.hold.verdict?.note ?? null,
      entries: result.hold.entries?.label ?? null,
      target: result.hold.settings?.target ?? null,
    } : null,
    distanceVerdict: result.distance ? {
      result: result.distance.result ?? null,
      stopCounts: result.distance.stop_counts ?? null,
      movedAtCut: result.distance.moved_at_cut ?? null,
    } : null,
    measure: result.measure ? { moved: result.measure.moved ?? null, status: result.measure.status ?? null } : null,
    // the back end's rest position is its cumulative count (bench_session.rest_position)
    // the rest position, or only the back end's note when it was never confirmed (a reopening sends rest: null and
    // rest_note at the top level -- B2b r3 P2-3)
    rest: result.rest || result.rest_note ? { result: result.rest?.result ?? null,
      cumulative: result.rest?.cumulative ?? null, why: result.rest?.why ?? null,
      note: result.rest_note ?? result.rest?.note ?? null } : null,
    resultBypass: [...(result.bench_result?.result_bypass ?? result.bypass_mcu ?? [])],
    resultBypassHost: [...(result.bypass_host ?? [])], // the host bypass the run really applied
    // a KTH-invalid run: true seen, false not seen in the window, null the result unconfirmed; undefined not such a run
    kthInvalidSeen: result && "kth_invalid_seen" in result ? result.kth_invalid_seen : undefined,
    previous: result.previous_result ? {
      kind: result.previous_result.kind ?? null, stopReason: result.previous_result.stop_reason ?? null,
      target: result.previous_result.target ?? null,
      holdVerdict: result.previous_result.hold_verdict?.result ?? null,
      holdWhy: [...(result.previous_result.hold_verdict?.why ?? [])],
    } : null,
    copyError: result.copy_error ?? null,
    holdNotes: [...(result.hold?.notes ?? [])],
    distanceMissing: (result.kind === "distance" && !result.distance) || (result.kind === "measure" && !result.measure),
  };
}

// The firmware's 32-bit modular count step (forklift_core.mcu_link.messages.wheel_count_delta).
export function wheelDelta(newer, older) {
  const d = (newer - older + 2 ** 31) % 2 ** 32;
  return (d < 0 ? d + 2 ** 32 : d) - 2 ** 31;
}

// A clear_result's rows (6.5: what to check before VM goes back on).
export function clearView(c) {
  if (!c) return null;
  // no after (the board was lost): unknown, never "none" (round 3 P2-2)
  const faults = (v) => (!v ? "확인 불가" : v.fault_flags?.length ? v.fault_flags.join(", ") : "없음");
  return { result: c.result ?? null, why: c.why ?? null, cause: c.cause ?? null,
    before: { mode: c.before?.mode ?? null, faults: faults(c.before), driver: (c.before?.driver_status ?? []).join(" ") },
    after: { mode: c.after?.mode ?? null, faults: faults(c.after), driver: (c.after?.driver_status ?? []).join(" ") },
    ok: c.result === "cleared" };
}

// The last GRAPH_WINDOW_MS of bench_state samples (the screen stream; verdicts come from the board's own STATEs).
// the rest row: the back end sends rest null when the board's link changed during the observation -- a reopening, a
// loss or a reboot on the same link -- and its note is the first reason noted, which may be one of those or something
// noted before them (a STOP); the link change is always said, by name when the note names it (B2b r3 P2-3, r4 P2-1,
// r5 P2)
const LINK_ENDS = ["reopened", "link_reopened", "link_lost", "rebooted"];

export function restWords(r, T) {
  const linkEnd = r.result === null && LINK_ENDS.includes(r.note);
  const head = r.result === "settled_at_100hz" ? T.restSettled
    : r.result === "unchanged_at_100hz" ? T.restUnchanged // MT: the count unchanged, its freshness unknown
    : r.result === null ? (linkEnd ? T.restLinkEnd[r.note] : T.restLinkEnd.changed)
      : `확인 못 함${r.why ? `(${T.restWhy[r.why] ?? r.why})` : ""}`;
  const note = r.note && !linkEnd
    ? ` · ${T.restNote[r.note] ?? (String(r.note).startsWith("record_error") ? "관측 중 기록 오류" : r.note)}` : "";
  return head + note;
}

// The distinct targets a graph window actually draws, in the order they appear: only where two neighbouring samples
// both carry a target is a dashed segment drawn (a lone sample between gaps draws nothing), and the legend names each
// drawn target, so a later run's target never relabels an earlier run's line (B2b r3 P2-2, r4 P2-2)
export function targetsInWindow(series) {
  const ok = (s) => s.target != null && Number.isFinite(s.target);
  const out = [];
  for (let i = 1; i < series.length; i++) {
    if (!ok(series[i - 1]) || !ok(series[i])) continue;
    for (const t of [series[i - 1].target, series[i].target]) if (out.at(-1) !== t) out.push(t);
  }
  return out;
}

export class Graph {
  constructor(windowMs = GRAPH_WINDOW_MS) {
    this.windowMs = windowMs;
    this.samples = [];
  }

  push(atMs, state) {
    const b = state?.board;
    this.expire(atMs);
    if (!b) {
      // the board lost while the socket lives: a gap that breaks the lines (round 3 P2-4)
      if (this.samples.length && !this.samples.at(-1).gap) this.samples.push({ t: atMs, gap: true });
      return;
    }
    const run = state?.run ?? null;
    this.samples.push({ t: atMs, boot: b.boot_id ?? null, duty: [...(b.duty_e4 ?? [0, 0, 0, 0])],
      current: [...(b.current_ma ?? [0, 0, 0, 0])], steer: b.steering_rad ?? null, lift: b.lift_m ?? null,
      wheel: [...(b.wheel_count ?? [0, 0])],
      // the run's own count values (null until they are this run's, and across a pair gap: plan 4.4 decision 5)
      runAxis: run?.axis ?? null,
      holdError: Number.isFinite(run?.error_counts) ? run.error_counts : null,
      target: Number.isFinite(run?.target) ? run.target : null,
      deadband: Number.isFinite(run?.deadband) ? run.deadband : null,
      moved: Number.isFinite(run?.moved_counts) ? run.moved_counts : null });
  }

  // drop what is older than the window (called with each sample and by the screen with its clock)
  expire(atMs) {
    const cut = atMs - this.windowMs;
    while (this.samples.length && this.samples[0].t < cut) this.samples.shift();
  }

  clear() {
    this.samples = [];
  }

  // the measurement for an axis: steering rad (M), lift m (H), or the wheel count since the window's first sample
  series(axis) {
    const k = axis === "R" ? 1 : 0;
    // the count since the window's first sample of the same boot, by the firmware's 32-bit modular step
    // (messages.wheel_count_delta); a boot change breaks the line (null) and the count starts again from there
    let prev = null;
    let boot;
    let total = 0;
    const counts = this.samples.map((s) => {
      if (s.gap) {
        prev = null; // a board gap: the next sample starts again
        return null;
      }
      const c = s.wheel[k];
      if (prev === null || s.boot !== boot) {
        const reboot = prev !== null; // a boot change without a gap: this sample breaks the line
        prev = c;
        boot = s.boot;
        total = 0;
        return reboot ? null : 0;
      }
      total += wheelDelta(c, prev);
      prev = c;
      return total;
    });
    // a board gap carries no value of any kind: every field null, never undefined (B2b r3 P2-1)
    return this.samples.map((s, i) => (s.gap ? { t: s.t, value: null, duty: null, current: [null, null, null, null],
      holdError: null, target: null, deadband: null, moved: null } : {
      t: s.t,
      value: axis === "M" ? s.steer : axis === "H" ? s.lift : counts[i],
      duty: s.duty[AXES.indexOf(axis)] / 1e4,
      current: s.current,
      // a run's count values belong to its own axis: another axis's graph never shows them (B2b r1 P2)
      holdError: s.runAxis === axis ? s.holdError ?? null : null,
      target: s.runAxis === axis ? s.target ?? null : null,
      deadband: s.runAxis === axis ? s.deadband ?? null : null,
      moved: s.runAxis === axis ? s.moved ?? null : null,
    }));
  }
}

// The bench session on one console connection: what is shown, the bench requests in flight, the latest stream.
export function createBenchController({ session, now = () => Date.now() }) {
  let visible = false;
  let state = null;
  let result = null; // the bench_result of a run this tab started (matched by its request id)
  let previous = null; // the board's last result the stream carries (a run before this tab's, never attached to one)
  let clear = null;
  let runId = null; // the request id of this tab's latest bench_run
  let clearId = null; // the request id of this tab's latest clear_faults
  let stateAt = null; // when the latest bench_state of this connection came (the health row's stream age)
  const pending = new Map(); // request_id -> kind
  const replies = []; // {kind, t, reason, detail, at}
  let replySeq = 0; // every answer counted (the screen redraws on a new one even when the list is full)
  let runOpen = false; // this tab's start, from its send to its result, a refusal or a disconnect
  let clearOpen = false; // this tab's clear, likewise
  const graph = new Graph();

  function track(kind, promise, requestId) {
    pending.set(requestId, kind);
    promise.then((r) => {
      if (!pending.has(requestId)) return; // forgotten at a disconnect: its answer is not this connection's
      pending.delete(requestId);
      // accepted: its own result is the next one -- unless that result already came (a late ACK of a resend)
      // only this tab's latest start's ACK clears the result: an earlier run's late ACK never does (round 4 P2-1)
      if (kind === "bench_run" && r?.t === "ack" && requestId === runId && result?.request_id !== requestId) {
        result = null;
      }
      if (r?.t !== "ack" && kind === "bench_run" && requestId === runId) runOpen = false; // refused: no run
      if (r?.t !== "ack" && kind === "clear_faults" && requestId === clearId) clearOpen = false;
      replySeq += 1;
      replies.push({ kind, t: r?.t ?? "none", reason: r?.reason ?? null, detail: r?.detail ?? null, at: now() });
      while (replies.length > 20) replies.shift();
    });
  }

  function send(kind, fields) {
    if (!visible || !BENCH_REQUESTS.has(kind)) return null;
    const id = `bench-${kind}-${Math.random().toString(16).slice(2)}-${now()}`;
    if (kind === "bench_run") {
      runId = id;
      runOpen = true;
    }
    if (kind === "clear_faults") {
      clearId = id;
      clearOpen = true;
      clear = null; // a new attempt: an earlier clear's end is not shown as this one's
    }
    track(kind, session.request(kind, fields, { requestId: id }), id);
    return id;
  }

  return {
    onWelcome(msg) {
      const was = visible;
      visible = isBenchWelcome(msg);
      if (!visible || !was) {
        state = null;
        result = null;
        previous = null;
        clear = null;
        runId = null;
        clearId = null;
        runOpen = false;
        clearOpen = false;
        stateAt = null;
        replies.length = 0; // another connection's answers are not this screen's
        graph.clear();
      }
    },
    // the connection closed: the bench requests in flight are dropped, never resent on the next one (plan 4 (a''))
    onDisconnect() {
      for (const id of pending.keys()) session.forget(id);
      pending.clear();
      visible = false;
      state = null;
      stateAt = null;
      runOpen = false;
      clearOpen = false;
      replies.length = 0;
      graph.clear();
    },
    onMessage(msg) {
      if (!visible || !msg) return;
      if (msg.t === "bench_state" && msg.session_epoch === session.epoch) {
        state = msg;
        stateAt = now();
        graph.push(now(), msg);
        if (msg.last_result) previous = msg.last_result;
      } else if (msg.t === "bench_result") {
        if (msg.request_id === runId) {
          result = msg; // the run this tab asked for: ACK is acceptance, this is its end
          runOpen = false;
        }
        previous = msg;
      } else if (msg.t === "clear_result") {
        if (msg.request_id === clearId) {
          clear = msg; // this tab's clear: its end (ACK was only acceptance)
          clearOpen = false;
        }
      }
    },
    run(form) {
      // one start at a time: not while one is on its way or a run is going (round 2 P2-2)
      if (runOpen || state?.run) return { sent: null, problems: ["busy"] }; // until its own result (round 3 P2-1)
      const { fields, problems } = runFields(form);
      if (problems.length) return { sent: null, problems };
      return { sent: send("bench_run", fields), problems };
    },
    benchStop: () => send("bench_stop", {}),
    disarm: () => send("bench_disarm", {}),
    clearFaults(cause) {
      // an empty cause goes out as CLEAR_CAUSE_DEFAULT: no field to fill before the clear (user 2026-11-30)
      const c = String(cause ?? "").trim() || CLEAR_CAUSE_DEFAULT;
      if (clearOpen || state?.clear) return { sent: null, problems: ["busy"] }; // one clear at a time (P2-2)
      return { sent: send("clear_faults", { cause: c }), problems: [] };
    },
    get visible() {
      return visible;
    },
    get state() {
      return state;
    },
    get result() {
      return result;
    },
    get previous() {
      return previous;
    },
    get stateAt() {
      return stateAt;
    },
    get runPending() {
      return runOpen;
    },
    get clearPending() {
      return clearOpen;
    },
    get replySeq() {
      return replySeq;
    },
    get clear() {
      return clear;
    },
    get pending() {
      return [...pending.entries()];
    },
    get replies() {
      return [...replies];
    },
    graph,
  };
}
