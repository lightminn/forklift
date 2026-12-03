// The bench console's screen on the page (docs/plans/2026-11-27-bench-console.md 4, 4.1). The decisions are
// bench.js's; this file makes the '벤치' menu entry and its page only while the welcome is a bench session, removes
// both (and their handlers) on any other welcome or a disconnect, draws, and sends through the controller. The big
// STOP is the shared one (pressStop): the bench screen adds only its own requests.

import { AXES, BYPASS, DEFAULT_SOURCE, DRV_DEFAULTS, HOLD_SECONDS_DEFAULT, HOLD_TARGETS, OCP_CHOICES, RUN_DEFAULTS,
  SLEW_CHOICES, SPEED_DEFAULTS, SPEED_SECONDS_DEFAULT, TSD_CHOICES, adviceKey, advice, bypassChips, heatLine,
  HOME_DEFAULTS, HOME_SECONDS_DEFAULT, homeLine, homeResultLine, speedLine, speedResultLine, timeSlot,
  bypassClearedOnChange, runNote, shouldTakeLease, startBlocked,
  clearView, clearedOnChange,
  fieldState, rangeMarkBefore, restWords, resultView, runKind, targetsInWindow, units,
  wheelTurns } from "./bench.js";
import { BENCH_TEXT as T, benchDetailText } from "./profile.js";

const VIEW = "bench";
let mounted = null; // {rail, page, abort}
// the operator released the lease by hand: the page waits for the operator's own take (Codex auto-lease r1 P2-1)
let leaseReleased = false;
let leaseManualMs = null; // a take by hand counts as the page's own ask: never a second request beside it (r2 P2-2)
function lastAsk(a, b) {
  if (a === null) return b;
  return b === null ? a : Math.max(a, b);
}

export function noteLeaseButton(hadLease, nowMs = Date.now()) {
  leaseReleased = hadLease;
  if (!hadLease) leaseManualMs = nowMs;
}
// the board output limit a steering or lift run starts with: 0.2 (the M bench motor starts negative between 0.15 and
// 0.2, 2026-11-30 record); a wheel's stays empty (the image's own). Changed freely, never confirmed (user 2026-11-30)
// the hold's output cap a steering or lift hold starts with: 0.25, past the M bench motor's cogging at 0.12-0.15
// (2026-11-30 gui_1130d, 11-27 '0.12 sticks, 0.20 smooth'); the board limit above leaves it room. A wheel's stays empty
// (the back end's 0.15). No minimum output is set: a 0.2 floor kicks every small correction (the 0.2 oscillation that
// latched TSD on 2026-11-30)
export const HOLD_CAP_DEFAULT = { L: "0.15", R: "0.15", M: "0.15", H: "0.15" }; // the M bench tune (2026-11-30)
// a hold's output cap on every axis, 0.25 (user 2026-11-30); the board's limits follow the run (no limit fields)

const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v;
    else if (k === "text") e.textContent = v;
    else if (v !== false && v !== null && v !== undefined) e.setAttribute(k, v === true ? "" : String(v));
  }
  for (const kid of kids) if (kid) e.append(kid);
  return e;
};

function buildPage() {
  const axisSel = el("select", { id: "bn-axis", "aria-label": "축" },
    ...AXES.map((a) => el("option", { value: a, text: T.axis[a] })));
  const sourceSel = el("select", { id: "bn-source", "aria-label": "원천" });
  const modeSel = el("select", { id: "bn-mode", "aria-label": "모드" },
    el("option", { value: "duty", text: T.mode.duty }),
    el("option", { value: "hold", text: T.mode.hold }),
    el("option", { value: "speed", text: T.mode.speed }),
    el("option", { value: "home", text: T.mode.home }));
  const num = (id, label, step) => el("label", { class: "bn-field" }, el("span", { text: label }),
    el("input", { id, type: "number", step, "aria-label": label }));
  const check = (id, label) => el("label", { class: "bn-check" }, el("input", { id, type: "checkbox" }),
    el("span", { text: label }));
  const bypassRow = el("div", { class: "bn-row", id: "bn-bypass", "aria-label": T.bypassSession },
    el("span", { class: "hint", text: T.bypassSession }),
    ...Object.keys(BYPASS).map((n) => check(`bn-bp-${n}`, T.bypass[n])));
  // what the operator does not need to touch (user 2026-11-30): folded by default
  const setup = el("select", { id: "bn-setup", "aria-label": T.physicalSetup[""] },
    ...Object.entries(T.physicalSetup).map(([v, t]) => el("option", { value: v, text: t })));
  return el("section", { class: "page bench", id: "v-bench", "data-view-panel": VIEW, hidden: true },
    el("header", {}, el("h2", { text: T.title }), el("span", { class: "hint", text: T.hint })),
    el("div", { class: "bn-head" },
      el("span", { class: "mono", id: "bn-product", text: "—" }),
      el("span", { class: "chip", id: "bn-ready", text: T.notReady }),
      el("span", { class: "chip", id: "bn-mode-chip", text: "—" }),
      el("span", { class: "mono", id: "bn-driver", title: "드라이버 상태 네 바이트", text: "—" }),
      el("span", { class: "chip warn", id: "bn-chips", hidden: true })),
    el("div", { class: "bn-grid" },
      el("div", { class: "bn-col" },
        el("div", { class: "bn-row" }, axisSel, sourceSel, modeSel),
        el("div", { class: "bn-row" }, num("bn-duty", "출력(듀티)", "0.01"), num("bn-seconds", "시간 s", "0.1"),
          // bench16 (lead 2026-12-02): the board's current limit on a duty or speed run; a hold has its own below
          num("bn-run-ilim", T.runIlim, "0.1")),
        // bench14 (user 2026-11-30): the overheat's handling and the slew rate, in sight; the overcurrent's under 고급
        el("div", { class: "bn-row" },
          el("label", { class: "bn-field" }, el("span", { text: T.tsd.label }),
            el("select", { id: "bn-tsd", "aria-label": T.tsd.label },
              ...TSD_CHOICES.map((v) => el("option", { value: v, text: T.tsd[v] })))),
          el("label", { class: "bn-field" }, el("span", { text: T.slew.label }),
            el("select", { id: "bn-slew", "aria-label": T.slew.label },
              ...SLEW_CHOICES.map((v) => el("option", { value: String(v), text: T.slew[String(v)] }))))),
        // a speed run (2026-12-02): the target speed and the duty cap; the gains under 고급
        el("div", { class: "bn-row", id: "bn-speed-row", hidden: true },
          num("bn-speed-rps", T.speed.rps, "0.1"), num("bn-speed-cap", T.speed.cap, "0.01"),
          el("span", { class: "mono", id: "bn-speed-live" })),
        // a homing (2026-12-03): the direction down, the cap, the current limit, the speed, the back-off; the
        // bottom's judgement under 고급
        el("div", { class: "bn-row", id: "bn-home-row", hidden: true },
          el("label", { class: "bn-field" }, el("span", { text: T.home.downSign }),
            el("select", { id: "bn-home-down-sign", "aria-label": T.home.downSign },
              ...["-1", "1"].map((v) => el("option", { value: v, text: T.home.downSigns[v] })))),
          num("bn-home-cap", T.home.cap, "0.01"), num("bn-home-ilim", T.home.ilim, "0.1"),
          num("bn-home-rps", T.home.rps, "0.1"), num("bn-home-backoff", T.home.backoff, "0.1"),
          el("span", { class: "mono", id: "bn-home-live" })),
        el("div", { class: "hint", id: "bn-home-hint", hidden: true, text: T.home.hint }),
        el("div", { class: "bn-row", id: "bn-hold-row", hidden: true },
          el("label", { class: "bn-field" }, el("span", { text: T.hold.target }),
            el("select", { id: "bn-hold-target", "aria-label": T.hold.target },
              ...["", ...HOLD_TARGETS].map((t) => el("option", { value: t, text: T.hold.targets[t] })))),
          num("bn-hold-value", T.hold.value, "1"), num("bn-hold-cap", T.hold.cap, "0.01"),
          num("bn-hold-ilim", T.hold.ilim, "0.1")),
        el("div", { class: "hint", id: "bn-hold-hint", hidden: true }, el("div", { text: T.hold.defaults }),
          el("div", { class: "warn", text: T.hold.kdNote })),
        el("div", { class: "bn-row", id: "bn-stop-row", hidden: true },
          el("select", { id: "bn-stop-unit", "aria-label": T.stopUnit.turns },
            ...["turns", "counts"].map((u) => el("option", { value: u, text: T.stopUnit[u] }))),
          num("bn-stop-turns", T.stopTurns.kth, "0.01"), num("bn-stop-counts", T.stopCounts, "1"),
          el("span", { class: "hint", id: "bn-stop-wheel" }),
          check("bn-measure", T.measureOnly)),
        el("div", { class: "bn-row", id: "bn-sign-row", hidden: true },
          el("select", { id: "bn-count-sign", "aria-label": "센서 방향" },
            // +1 first, the default (user 2026-11-30); an explicit order (an object puts "-1" after "1" anyway)
            ...["1", "-1"].map((v) => el("option", { value: v, text: T.countSign[v] }))),
          el("span", { class: "chip warn", id: "bn-sign-warn", hidden: true, text: T.advice.signAgainstStrong,
            style: "white-space: normal" }), // the whole warning inside the narrow column (Codex P3)
          check("bn-same-setup", T.sameSetup),
          el("span", { class: "chip", id: "bn-range-mark", hidden: true })),
        el("div", { class: "hint", id: "bn-sign-hint", hidden: true, text: T.countSignHint }),
        el("details", { id: "bn-adv" }, el("summary", { text: T.advanced }),
          el("div", { class: "bn-row", id: "bn-home-judge", hidden: true },
            num("bn-home-still-s", T.home.stillS, "0.05"), num("bn-home-slow-ratio", T.home.slowRatio, "0.05"),
            num("bn-home-bottom-a", T.home.bottomA, "0.05")),
          el("div", { class: "bn-row", id: "bn-speed-gains", hidden: true },
            num("bn-speed-kp", T.speed.kp, "0.001"), num("bn-speed-ki", T.speed.ki, "0.001")),
          el("div", { class: "bn-row", id: "bn-hold-gains", hidden: true },
            num("bn-hold-kp", T.hold.kp, "0.1"), num("bn-hold-ki", T.hold.ki, "0.1"),
            num("bn-hold-kd", T.hold.kd, "0.01"), num("bn-hold-db", T.hold.deadband, "1"),
            num("bn-hold-min", T.hold.minDuty, "0.01"), num("bn-hold-slew", T.hold.slew, "0.1")),
          el("div", { class: "bn-row", id: "bn-window-row" }, num("bn-win-lo", "창 아래", "0.01"),
            num("bn-win-hi", "창 위", "0.01"), el("span", { class: "hint", id: "bn-win-unit" })),
          bypassRow,
          el("div", { class: "bn-row" }, num("bn-ramp-s", T.rampS, "0.1"), setup),
          el("div", { class: "bn-row" }, el("label", { class: "bn-field" }, el("span", { text: T.ocp.label }),
            el("select", { id: "bn-ocp", "aria-label": T.ocp.label },
              ...OCP_CHOICES.map((v) => el("option", { value: v, text: T.ocp[v] })))))),
        el("div", { class: "bn-advice warn", id: "bn-advice", hidden: true }),
        el("div", { class: "bn-row" },
          el("button", { class: "btn primary", id: "bn-start", type: "button", text: T.start }),
          el("button", { class: "stop bn-stop", id: "bn-stop", type: "button" }, el("b", { text: T.stop })),
          el("button", { class: "btn", id: "bn-disarm", type: "button", text: T.disarm }),
          el("span", { class: "hint", id: "bn-start-why", role: "status" })),
        el("div", { class: "bn-row" },
          el("input", { id: "bn-memo", type: "text", maxlength: "200", placeholder: T.memo, "aria-label": T.memo })),
        el("div", { class: "bn-row" },
          el("input", { id: "bn-cause", type: "text", placeholder: T.cause, "aria-label": T.cause }),
          el("button", { class: "btn", id: "bn-clear", type: "button", text: T.clear })),
        el("div", { class: "hint", text: T.clearAdvice }),
        el("div", { class: "hint", id: "bn-clear-result", role: "status" }),
        el("div", { class: "hint", id: "bn-msg", role: "status" })),
      el("div", { class: "bn-col" },
        el("div", { class: "hint", text: T.graph }),
        el("canvas", { id: "bn-graph", width: 640, height: 300, "aria-label": "벤치 그래프" }),
        el("div", { class: "bn-result", id: "bn-result" }, el("span", { class: "hint", text: T.noResult })))));
}

function buildRail() {
  // an icon as the other entries have: the narrow layout hides their text (app.css, max-width 1180px)
  const ns = "http://www.w3.org/2000/svg";
  const svg = document.createElementNS(ns, "svg");
  svg.setAttribute("viewBox", "0 0 24 24");
  svg.setAttribute("aria-hidden", "true");
  for (const d of ["M4 18h16", "M7 18V9l5-4 5 4v9", "M12 11v4"]) {
    const p = document.createElementNS(ns, "path");
    p.setAttribute("d", d);
    svg.append(p);
  }
  const b = el("button", { class: "rail-item", type: "button", "data-view": VIEW, id: "bn-rail", title: T.menu }, svg);
  b.append(T.menu);
  return b;
}

function form(m) {
  // a number field the browser could not read (e.g. '1e') is a typing error, never an empty field (B2b r1 P1-3)
  const v = (id) => {
    const e = document.getElementById(id);
    return e?.validity?.badInput || e?.dataset?.bad === "1" ? "NaN" : e?.value ?? "";
  };
  const c = (id) => document.getElementById(id)?.checked === true;
  return {
    axis: v("bn-axis"), source: v("bn-source"), mode: v("bn-mode"), duty: v("bn-duty"), seconds: v("bn-seconds"),
    hold_target: v("bn-hold-target"), hold_value: v("bn-hold-value"), hold_cap: v("bn-hold-cap"),
    hold_kp: v("bn-hold-kp"),
    hold_ki: v("bn-hold-ki"), hold_kd: v("bn-hold-kd"), hold_deadband: v("bn-hold-db"),
    hold_min_duty: v("bn-hold-min"), hold_slew: v("bn-hold-slew"), hold_ilim: v("bn-hold-ilim"), run_ilim: v("bn-run-ilim"), stop_turns: v("bn-stop-turns"), stop_counts: v("bn-stop-counts"),
    stop_unit: v("bn-stop-unit"), measure: c("bn-measure"),
    count_sign: v("bn-count-sign"), same_setup: c("bn-same-setup"),
    window_lo: v("bn-win-lo"),
    window_hi: v("bn-win-hi"), checks_on: Object.keys(BYPASS).filter((n) => c(`bn-bp-${n}`)),
    physical_setup: v("bn-setup"), ramp_s: v("bn-ramp-s"),
    tsd: v("bn-tsd"), ocp: v("bn-ocp"), slew: v("bn-slew"), memo: v("bn-memo"),
    home_down_sign: v("bn-home-down-sign"), home_cap: v("bn-home-cap"), home_ilim: v("bn-home-ilim"),
    home_rps: v("bn-home-rps"), home_backoff_turns: v("bn-home-backoff"), home_still_s: v("bn-home-still-s"),
    home_slow_ratio: v("bn-home-slow-ratio"), home_bottom_a: v("bn-home-bottom-a"),
    speed_rps: v("bn-speed-rps"), speed_cap: v("bn-speed-cap"), speed_kp: v("bn-speed-kp"), speed_ki: v("bn-speed-ki"),
    units: m?.session?.welcome?.bench_units ?? null, // the wheels' MT units (shown only; the back end reads its own)
  };
}

// Make or remove the bench menu and page so they exist exactly while the controller is visible.
export function syncBench(m, { showView, pressStop, rejectText, requestLease }) {
  const want = Boolean(m.bench?.visible);
  if (want && !mounted) {
    const abort = new AbortController();
    const rail = buildRail();
    const page = buildPage();
    document.querySelector(".rail")?.insertBefore(rail, document.querySelector(".rail-foot"));
    // the pages sit in the body grid's first column, before the side panel (as index.html lays out its own pages)
    const body = document.querySelector(".body");
    body?.insertBefore(page, body.querySelector(":scope > aside.detail"));
    const opt = { signal: abort.signal };
    rail.addEventListener("click", () => showView(VIEW), opt);
    const say = (text) => {
      const e = document.getElementById("bn-msg");
      if (e) e.textContent = text;
    };
    page.addEventListener("click", (ev) => {
      const id = ev.target.closest("button")?.id;
      if (id === "bn-start") {
        const r = m.bench.run(form(m));
        say(r.problems.length ? `입력 확인: ${r.problems.map((k) => T.problems[k] ?? k).join(" · ")}`
          : r.sent ? "보냄" : "보낼 수 없음");
        // the bypasses stay for the session (user 2026-11-30): nothing is unticked after a start
        if (r.sent) renderBench(m, { rejectText });
      } else if (id === "bn-stop") {
        pressStop("bench"); // the shared STOP: the same request the top STOP and Escape send
      } else if (id === "bn-disarm") {
        say(m.bench.disarm() ? "보냄" : "보낼 수 없음");
      } else if (id === "bn-clear") {
        const r = m.bench.clearFaults(document.getElementById("bn-cause")?.value);
        say(r.problems.includes("busy") ? "진행 중인 고장 해제가 있습니다"
          : r.sent ? "보냄" : "보낼 수 없음");
      }
    }, opt);
    page.addEventListener("change", (ev) => {
      const id = ev.target?.id;
      if (id === "bn-axis") {
        // the window belongs to its axis (rad for steering, m for lift: round 2 P1-2): each axis keeps its own last
        // window (user 2026-11-30), the source follows the axis
        const lo = document.getElementById("bn-win-lo");
        const hi = document.getElementById("bn-win-hi");
        const duty = document.getElementById("bn-duty");
        const secs = document.getElementById("bn-seconds");
        // a typo is kept as a typo, never restored as an empty field that would take the defaults (r1 P2-5)
        const keep = (e) => (e.validity?.badInput || e.dataset.bad === "1" ? "NaN" : e.value);
        const put = (e, val) => {
          e.dataset.bad = val === "NaN" ? "1" : "";
          e.value = val === "NaN" ? "" : val;
        };
        if (lo.dataset.axis) {
          mounted.windows[lo.dataset.axis] = [lo.value, hi.value];
          mounted.holdCap[lo.dataset.axis] = document.getElementById("bn-hold-cap").value;
          mounted.runs[lo.dataset.axis] = keep(duty);
        }
        // the duty: each axis's last, RUN_DEFAULTS the first time (user 2026-11-30); the time follows timeSlots below
        put(duty, mounted.runs[ev.target.value] ?? RUN_DEFAULTS.duty);
        [lo.value, hi.value] = mounted.windows[ev.target.value] ?? ["", ""];
        document.getElementById("bn-hold-cap").value =
          mounted.holdCap[ev.target.value] ?? HOLD_CAP_DEFAULT[ev.target.value] ?? "";
        lo.dataset.axis = ev.target.value;
        const srcSel = document.getElementById("bn-source");
        srcSel.dataset.list = "";
        srcSel.dataset.axis = "";
      }
      if (id === "bn-axis" || id === "bn-mode" || id === "bn-source" || id === "bn-bp-kth_invalid") {
        // the time is kept per axis and per mode slot (user 2026-11-30: a hold under the duty runs' 1 s ended at
        // once) -- a hold's 30 s the first time, a duty run's RUN_DEFAULTS
        const secs = document.getElementById("bn-seconds");
        const keepS = (e) => (e.validity?.badInput || e.dataset.bad === "1" ? "NaN" : e.value);
        if (mounted.timeKey) mounted.times[mounted.timeKey] = keepS(secs);
        // the run's own kind (a hold on source none goes out as a duty run: Codex bench14 P2)
        const slot = timeSlot(runKind(form(m)));
        mounted.timeKey = `${document.getElementById("bn-axis").value}:${slot}`;
        const val = mounted.times[mounted.timeKey] ?? (slot === "hold" ? HOLD_SECONDS_DEFAULT
          : slot === "speed" ? SPEED_SECONDS_DEFAULT : slot === "home" ? HOME_SECONDS_DEFAULT
            : RUN_DEFAULTS.seconds);
        secs.dataset.bad = val === "NaN" ? "1" : "";
        secs.value = val === "NaN" ? "" : val;
      }
      // a sign, a target, a stop typed for one axis or source never goes out with another (plan 4.4 decision 6)
      const changed = { "bn-axis": "axis", "bn-source": "source", "bn-mode": "mode",
        "bn-hold-target": "hold_target", "bn-stop-unit": "stop_unit" }[id];
      if (changed) clearFields(clearedOnChange(changed));
      // the bypass boxes an axis or source change unticks (plan 4.6 decision 6)
      for (const n of bypassClearedOnChange(changed)) {
        const box = document.getElementById(`bn-bp-${n}`);
        if (box) box.checked = false;
      }
      // the KTH-invalid bit turned on or off changes the source: the duty is typed again either way (Codex r1 P2-1)
      if (id === "bn-bp-kth_invalid") clearFields(clearedOnChange("kth_invalid"));
      renderBench(m, { rejectText });
    }, opt);
    // windows, holdCap: each axis's last window and hold cap, this mount
    mounted = { rail, page, abort, replies: 0, windows: {}, holdCap: {}, runs: {}, times: {}, timeKey: null,
      requestLease,
      leaseAskMs: null,
      leaseInFlight: false };
    document.getElementById("bn-duty").value = RUN_DEFAULTS.duty;
    document.getElementById("bn-seconds").value = RUN_DEFAULTS.seconds;
    // every check starts off (user 2026-11-30): the boxes under 고급 keep one on, unticked by default
    page.addEventListener("input", (ev) => {
      if (ev.target?.dataset?.bad) ev.target.dataset.bad = ""; // typed again: the browser's own reading counts
    }, opt);
    const axis0 = document.getElementById("bn-axis").value;
    document.getElementById("bn-win-lo").dataset.axis = axis0;
    mounted.timeKey = `${axis0}:${timeSlot(runKind(form(m)))}`;
    for (const [id, key] of [["bn-home-down-sign", "down_sign"], ["bn-home-cap", "cap"], ["bn-home-ilim", "ilim"],
      ["bn-home-rps", "rps"], ["bn-home-backoff", "backoff_turns"], ["bn-home-still-s", "still_s"],
      ["bn-home-slow-ratio", "slow_ratio"], ["bn-home-bottom-a", "bottom_a"]]) {
      document.getElementById(id).value = HOME_DEFAULTS[key];
    }
    document.getElementById("bn-speed-cap").value = SPEED_DEFAULTS.cap;
    document.getElementById("bn-speed-kp").value = SPEED_DEFAULTS.kp;
    document.getElementById("bn-speed-ki").value = SPEED_DEFAULTS.ki;
    document.getElementById("bn-tsd").value = DRV_DEFAULTS.tsd;
    document.getElementById("bn-ocp").value = DRV_DEFAULTS.ocp;
    document.getElementById("bn-slew").value = DRV_DEFAULTS.slew;
    document.getElementById("bn-hold-cap").value = HOLD_CAP_DEFAULT[axis0] ?? "";
    renderBench(m, { rejectText });
  } else if (!want && mounted) {
    const wasShown = !mounted.page.hidden;
    mounted.abort.abort(); // every handler of the bench page goes with it
    mounted.rail.remove();
    mounted.page.remove();
    mounted = null;
    if (wasShown) showView("monitor");
  }
}

// the previous run's hold verdict and its reasons, the label once when a reason already says it (B2b r3 P3)
function previousHold(p) {
  if (!p.holdVerdict) return "";
  const label = T.holdResult[p.holdVerdict] ?? p.holdVerdict;
  if (p.holdWhy.some((w) => String(w).startsWith(label))) return ` · ${p.holdWhy.join(", ")}`;
  return ` · ${label}${p.holdWhy.length ? `(${p.holdWhy.join(", ")})` : ""}`;
}

const FIELD_IDS = { duty: "bn-duty", hold_target: "bn-hold-target", hold_value: "bn-hold-value", hold_cap: "bn-hold-cap",
  hold_kp: "bn-hold-kp",
  hold_ki: "bn-hold-ki", hold_kd: "bn-hold-kd", hold_deadband: "bn-hold-db", hold_min_duty: "bn-hold-min",
  count_sign: "bn-count-sign", stop_turns: "bn-stop-turns", stop_counts: "bn-stop-counts", measure: "bn-measure",
  same_setup: "bn-same-setup" };

function clearFields(keys) {
  for (const k of keys) {
    const e = document.getElementById(FIELD_IDS[k]);
    if (!e) continue;
    if (e.type === "checkbox") e.checked = false;
    else if (e.tagName === "SELECT") e.selectedIndex = Math.max(0, [...e.options].findIndex((o) => o.value === ""));
    else e.value = "";
  }
}

function setText(id, text) {
  const e = document.getElementById(id);
  if (e && e.textContent !== text) e.textContent = text;
}

export function renderBench(m, { rejectText }) {
  if (!mounted || !m.bench?.visible) return;
  const st = m.bench.state;
  const run = st?.run;
  const f = form(m);
  const fs = fieldState(f);
  // the source list follows the axis
  const srcSel = document.getElementById("bn-source");
  const want = fs.sources.join(",");
  if (srcSel.dataset.list !== want || srcSel.dataset.axis !== f.axis) {
    srcSel.replaceChildren(...fs.sources.map((s) => el("option", { value: s, text: T.source[s] })));
    srcSel.dataset.list = want;
    srcSel.dataset.axis = f.axis;
    // a new axis starts on its own default (P3); a list without it (the KTH-invalid box: none only) shows its own
    srcSel.value = fs.sources.includes(DEFAULT_SOURCE[f.axis]) ? DEFAULT_SOURCE[f.axis] : fs.source;
  }
  setText("bn-win-unit", f.axis === "M" ? "rad(조향)" : f.axis === "H" ? "m(승강)" : "");
  for (const [n, open] of Object.entries(fs.bypassOpen)) {
    const box = document.getElementById(`bn-bp-${n}`);
    if (box) box.disabled = !open; // kept ticked for the session; runFields sends the picked axis's only (r1 P2-2)
  }
  document.getElementById("bn-window-row").hidden = !fs.windowOpen;
  // B2: the hold, the stop and the sign rows follow the axis, the source and the mode
  const modeSel = document.getElementById("bn-mode");
  modeSel.querySelector('option[value="hold"]').disabled = !fs.holdOpen;
  modeSel.querySelector('option[value="speed"]').disabled = !fs.speedOpen;
  modeSel.querySelector('option[value="home"]').disabled = !fs.homeOpen;
  // a hold whose source went (KTH-invalid, none) stays picked: runKind sends a duty run and runNote says so beside
  // Start for as long as it lasts (Codex auto-lease r2 P2-3; user 2026-11-30: nothing rewritten)
  const tgtSel = document.getElementById("bn-hold-target");
  const words = fs.mt ? T.hold.targetsMt : T.hold.targets;
  for (const o of tgtSel.options) {
    const open = o.value === "" || fs.holdTargets.includes(o.value);
    o.disabled = !open;
    o.hidden = !open;
    if (open && o.textContent !== words[o.value]) o.textContent = words[o.value];
  }
  // a target this source has no meaning for stays as picked (never turned into 'here'): runFields names it a problem
  // (Codex auto-lease r1 P2-4)
  const kind = runKind(form(m));
  document.getElementById("bn-hold-row").hidden = kind !== "hold";
  const runIlim = document.getElementById("bn-run-ilim");
  if (runIlim?.closest("label")) runIlim.closest("label").hidden = kind === "hold" || kind === "home";
  document.getElementById("bn-home-row").hidden = kind !== "home";
  document.getElementById("bn-home-hint").hidden = kind !== "home";
  document.getElementById("bn-home-judge").hidden = kind !== "home";
  setText("bn-home-live", kind === "home" ? homeLine(run?.home) ?? "" : "");
  document.getElementById("bn-speed-row").hidden = kind !== "speed";
  document.getElementById("bn-speed-gains").hidden = kind !== "speed";
  setText("bn-speed-live", kind === "speed" ? speedLine(run?.speed) ?? "" : "");
  document.getElementById("bn-hold-gains").hidden = kind !== "hold";
  document.getElementById("bn-hold-hint").hidden = kind !== "hold";
  const tgt = tgtSel.value;
  document.getElementById("bn-hold-value").closest("label").hidden = !(tgt === "abs" || tgt === "rel");
  document.getElementById("bn-stop-row").hidden = !fs.stopOpen;
  const turnsBox = document.getElementById("bn-stop-turns").closest("label");
  turnsBox.hidden = fs.stopUnit !== "turns";
  turnsBox.querySelector("span").textContent = fs.mt ? T.stopTurns.mt : T.stopTurns.kth;
  document.getElementById("bn-stop-counts").closest("label").hidden = fs.stopUnit !== "counts";
  const wheel = wheelTurns(f);
  setText("bn-stop-wheel", wheel === null ? "" : T.wheelTurns(wheel, units(f)?.measured === true));
  const measureBox = document.getElementById("bn-measure");
  measureBox.disabled = !fs.measureOpen; // kept as ticked; runKind reads it only while it is open (user 2026-11-30)
  const sameBox = document.getElementById("bn-same-setup");
  const contradicts = ["coupled", "lifted"].includes(document.getElementById("bn-setup").value);
  sameBox.disabled = contradicts || kind === "hold" || kind === "home"; // kept as ticked; sent only when it applies
  const signed = kind !== "duty";
  document.getElementById("bn-sign-row").hidden = !signed;
  // the MT count declared against the board's encoder sign: in plain sight beside the choice (2026-12-02
  // hold_L_212628 drove into a positive feedback), never a confirmation or a block
  document.getElementById("bn-sign-warn").hidden = !(signed && fs.mt && f.count_sign === "-1");
  document.getElementById("bn-sign-hint").hidden = !signed;
  document.getElementById("bn-duty").closest("label").hidden = ["hold", "speed", "home"].includes(kind); // own cap
  const mark = rangeMarkBefore(form(m));
  const markEl = document.getElementById("bn-range-mark");
  markEl.hidden = !mark;
  markEl.textContent = mark ? T.rangeMark[mark] : "";
  // the advisories of the run going on (the back end's own) while one goes, the form's otherwise
  // while a run goes: the back end's own advice (the motor-off advice) and advisories (the high-duty stop) together
  const adv = run ? [...(run.advice ?? []).map(() => "rangeOff"), ...(run.advisories ?? []).map(adviceKey)] : advice(f);
  const advEl = document.getElementById("bn-advice");
  advEl.hidden = adv.length === 0;
  advEl.textContent = adv.map((a) => T.advice[a] ?? a).join(" · ");
  // the head line
  setText("bn-product", st?.product ?? m.session.welcome?.product ?? "—");
  setText("bn-ready", st?.ready ? T.ready : `${T.notReady}${st?.not_ready ? ` · ${st.not_ready}` : ""}`);
  document.getElementById("bn-ready").className = `chip ${st?.ready ? "ok" : "warn"}`;
  setText("bn-mode-chip", `${st?.board?.mode ?? "—"}${run ? ` · ${T.phase[run.phase] ?? run.phase}` : ""}`);
  setText("bn-driver", st?.board ? `drv ${st.board.driver_status.join(" ")}` : "drv —");
  const chips = bypassChips(st);
  const chipEl = document.getElementById("bn-chips");
  chipEl.hidden = chips.mcu.length === 0 && chips.host.length === 0;
  chipEl.textContent = `우회 중: ${T.chipsMcu} ${chips.mcu.map((n) => T.bypass[n] ?? n).join(", ") || "—"} · `
    + `${T.chipsHost} ${chips.host.map((n) => T.bypass[n] ?? n).join(", ") || "—"}`;
  // the buttons: the start needs the lease and a ready board; DISARM and the clear need the lease
  const lease = m.session.hasLease;
  // a free lease is taken by the page itself (user 2026-11-30): no button to find before the first run
  const nowMs = Date.now();
  if (mounted.requestLease && shouldTakeLease({ welcome: m.session.welcome, lease, state: st,
    lastAskMs: lastAsk(mounted.leaseAskMs, leaseManualMs), nowMs, inFlight: mounted.leaseInFlight,
    released: leaseReleased,
    shown: !mounted.page.hidden })) {
    mounted.leaseAskMs = nowMs;
    mounted.leaseInFlight = true;
    const settle = () => {
      if (mounted) mounted.leaseInFlight = false;
    };
    Promise.resolve(mounted.requestLease()).then(settle, settle);
  }
  const why = startBlocked({ lease, state: st, runPending: m.bench.runPending, clearPending: m.bench.clearPending });
  document.getElementById("bn-start").disabled = why !== null;
  const note = why === null ? runNote(form(m)) : null; // the form as it is now, after the source list moved (r3 P2-3)
  setText("bn-start-why", why !== null ? (why === "not_ready" && st?.not_ready
    ? `${T.startWhy.not_ready} (${st.not_ready})` : T.startWhy[why] ?? why)
    : note ? T.runNote(note) : "");
  document.getElementById("bn-disarm").disabled = !lease;
  const latched = ["FAULT", "ESTOP"].includes(st?.board?.mode);
  // only a latched board is cleared, one attempt at a time (its own result closes it: round 3 P2-2)
  document.getElementById("bn-clear").disabled = !(lease && latched && !run && !m.bench.clearPending && !st?.clear);
  // the last reply
  const replies = m.bench.replies;
  const last = replies.at(-1);
  if (last && m.bench.replySeq !== mounted.replies) {
    // only a new answer is written over the line (a local input message stays until then; counted, not the list's
    // length, which stops growing at 20: round 3 P2-3)
    mounted.replies = m.bench.replySeq;
    const text = last.t === "ack" ? T.replyOk
      : `${T.replyRefused} · ${rejectText(last.reason)}${last.detail ? ` (${benchDetailText(last.detail)})` : ""}`;
    setText("bn-msg", `${last.kind}: ${text}`);
  }
  const cv = clearView(m.bench.clear);
  setText("bn-clear-result", cv ? `고장 해제: ${cv.ok ? "해제됨" : cv.result}${cv.why ? ` · ${cv.why}` : ""} · 전 ${cv.before.mode} `
    + `(${cv.before.faults}, drv ${cv.before.driver}) → 후 ${cv.after.mode ?? "—"} (${cv.after.faults}, drv ${cv.after.driver})` : "");
  renderResult(m);
  drawGraph(m, run?.axis ?? f.axis); // the axis being driven while a run goes, the picked one otherwise (P2-4)
}

function renderResult(m) {
  const own = m.bench.result;
  const v = resultView(own ?? m.bench.previous);
  const box = document.getElementById("bn-result");
  const key = JSON.stringify([Boolean(own), v]); // whose result it is belongs to the key (P2-2)
  if (box.dataset.key === key) return;
  box.dataset.key = key;
  if (!v) {
    box.replaceChildren(el("span", { class: "hint", text: T.noResult }));
    return;
  }
  const row = (k, val) => el("div", { class: "bn-kv" }, el("span", { class: "hint", text: k }), el("span", { text: val }));
  const hv = v.holdVerdict;
  const dv = v.distanceVerdict;
  const holdText = !hv ? T.verdictNone : `${T.holdResult[hv.result] ?? hv.result}`
    + `${hv.endError !== null ? ` · 끝 오차 ${hv.endError} 카운트` : ""}`
    + `${hv.insideShare !== null ? ` · 허용 오차 안 ${Math.round(hv.insideShare * 100)}%` : ""}`
    + `${hv.why.length ? ` · ${hv.why.join(", ")}` : ""}${hv.entries ? ` · ${hv.entries}` : ""}`
    + `${hv.insideS !== null ? ` · ${T.holdInside} ${hv.insideS} s` : ""}${hv.note ? ` · ${hv.note}` : ""}`;
  const measureText = !v.measure ? null : String(v.measure.status ?? "").startsWith("withheld")
    ? T.measureWithheld : `${v.measure.moved} 카운트${v.measure.status === "provisional" ? " (잠정)" : ""}`;
  const dWords = v.source === "mt" ? { ...T.distanceResult, ...T.distanceResultMt } : T.distanceResult;
  const distText = dv ? `${dWords[dv.result] ?? dv.result} · 목표 ${dv.stopCounts ?? "—"} · 차단 때 `
    + `${dv.movedAtCut ?? "—"} 카운트` : measureText ?? (v.distanceMissing ? T.resultMissing : T.verdictNone);
  box.replaceChildren(...[
    el("h3", { text: own ? T.result : `${T.result} · 직전 실행(이 탭이 시작한 실행이 아닐 수 있음)` }),
    row(T.verdictRun, `${v.ok ? T.ok : T.notOk}${v.why.length ? ` · ${v.why.join(", ")}` : ""}`),
    row(T.verdictHold, holdText),
    row(v.measure || v.kind === "measure" ? T.verdictMeasure : T.verdictDistance, distText),
    v.rest ? row(T.rest, `${v.rest.cumulative !== null ? `누계 ${v.rest.cumulative} 카운트 · ` : ""}`
      + `${restWords(v.rest, T)}`) : null,
    v.holdNotes.length ? row("메모", v.holdNotes.join(" · ")) : null,
    v.resultBypass.length ? row(T.runBypass, v.resultBypass.map((n) => T.bypass[n] ?? n).join(", ")) : null,
    v.resultBypassHost.length ? row(T.runBypassHost, v.resultBypassHost.map((n) => T.bypass[n] ?? n).join(", "))
      : null,
    v.kthInvalidSeen !== undefined ? row(T.kthSeenRow, T.kthSeen[String(v.kthInvalidSeen)]) : null,
    v.previous ? row(T.previousRun, `${v.previous.kind ?? "—"} · ${v.previous.stopReason ?? "—"}`
      + `${v.previous.target !== null ? ` · 목표 ${v.previous.target}` : ""}`
      + `${previousHold(v.previous)}`) : null,
    v.advisories.length ? row("안내", v.advisories.map((a) => T.advice[adviceKey(a)] ?? a).join(" · ")) : null,
    v.units ? row(T.units, unitsText(v.units)) : null,
    v.copyError ? row(T.copyError, v.copyError) : null,
    v.labels.length ? row(T.labels, v.labels.join(" · ")) : null,
    v.notes.length ? row("알림", v.notes.map((n) => T.notes[n] ?? n).join(" · ")) : null,
    v.rangeMark ? row("실물 확인", T.rangeMark[v.rangeMark] ?? v.rangeMark) : null,
    row("닫힘", v.closed ?? "—"),
    row("정지 원인", v.stopReason ?? "—"),
    v.boardCause && v.boardCause !== v.stopReason ? row(T.boardCause, v.boardCause) : null,
    row("중단", [v.aborted, ...v.lateAborts].filter(Boolean).join(", ") || "—"),
    v.start ? row(T.firstCommand, T.startWords[v.start] ?? v.start) : null,
    row("축", v.axis ?? "—"),
    row("최고 전류 mA", v.peakCurrentMa ? v.peakCurrentMa.join(" / ") : "—"),
    v.heat ? row(T.heatRow, heatLine(v.heat)) : null,
    v.speed ? row(T.speed.result, speedResultLine(v.speed) ?? "—") : null,
    v.home ? row(T.home.result, homeResultLine(v.home) ?? "—") : null,
    v.home ? row(T.home.resultHelpRow, T.home.resultHelp) : null, // the judgement's limit (lead 2026-12-03)
    v.memo ? row(T.memoRow, v.memo) : null,
    v.currentLimitedS !== null ? row(T.hold.ilimRow, `${v.currentLimitedS.toFixed(2)} s`) : null,
    v.heldS !== null ? row(T.hold.heldRow, `${v.heldS.toFixed(2)} s`) : null,
    v.drv ? row(T.drvRow, `${T.tsd.label} ${T.tsd[v.drv.tsd] ?? v.drv.tsd} · ${T.ocp.label} `
      + `${T.ocp[v.drv.ocp] ?? v.drv.ocp ?? "—"} · ${v.drv.slew ?? "—"} V/µs`) : null,
    v.recordComplete === false ? row(T.recordComplete, "아니오 · 기록 파일의 마지막 줄을 확인하세요") : null,
    row("기록", v.record ?? "—")].filter(Boolean)); // rows that do not apply are left out, never written as "null"
}

// the MT units a run used (MtUnits.record): the motor shaft CPR and gear, or counts per wheel turn, and their origin
function unitsText(u) {
  const per = u.motor_cpr ? `모터축 ${u.motor_cpr} 카운트/회전 × 감속 ${u.gear_ratio}` : "모터축 CPR 없음";
  const wheel = u.counts_per_wheel_rev ? ` = 바퀴 ${u.counts_per_wheel_rev} 카운트/회전` : "";
  return `${per}${wheel} · ${u.measured ? "측정값" : "추정값"} · 보드 설정과 일치는 확인 못 함`;
}

function drawGraph(m, axis) {
  const cv = document.getElementById("bn-graph");
  const ctx = cv?.getContext?.("2d");
  if (!ctx) return;
  const cs = getComputedStyle(document.documentElement);
  const col = (k, d) => cs.getPropertyValue(`--${k}`).trim() || d;
  const W = cv.width, H = cv.height, half = H / 2;
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = col("panel", "#111");
  ctx.fillRect(0, 0, W, H);
  m.bench.graph.expire(performance.now()); // the window by the clock, not only by arriving samples (P2-4)
  const ser = m.bench.graph.series(axis);
  if (ser.length < 2) return;
  const t0 = ser[0].t, t1 = ser.at(-1).t;
  const x = (t) => ((t - t0) / Math.max(1, t1 - t0)) * (W - 10) + 5;
  const line = (pts, y0, h, lo, hi, color) => {
    ctx.strokeStyle = color;
    ctx.beginPath();
    let started = false;
    for (const [t, v] of pts) {
      if (v === null || !Number.isFinite(v)) { started = false; continue; }
      const y = y0 + h - ((v - lo) / Math.max(1e-9, hi - lo)) * h;
      if (started) ctx.lineTo(x(t), y); else { ctx.moveTo(x(t), y); started = true; }
    }
    ctx.stroke();
  };
  const vals = ser.map((s) => s.value).filter((v) => v !== null && Number.isFinite(v));
  const lo = vals.length ? Math.min(...vals) : 0, hi = vals.length ? Math.max(...vals) : 1;
  line(ser.map((s) => [s.t, s.value]), 4, half - 8, lo, hi === lo ? lo + 1 : hi, col("accent", "#4af"));
  line(ser.map((s) => [s.t, s.duty]), 4, half - 8, -1, 1, col("warn", "#fa4"));
  // a hold's error to its target in counts (the run's own values only; null breaks the line)
  const errs = ser.map((s) => s.holdError).filter((e) => e !== null && Number.isFinite(e));
  if (errs.length) {
    const emax = Math.max(20, ...errs.map((e) => Math.abs(e)));
    // the target itself on the error's scale is the zero line: drawn dashed so 'at the target' reads at a glance
    ctx.setLineDash([4, 4]);
    line(ser.map((s) => [s.t, s.target == null ? null : 0]), 4, half - 8, -emax, emax, col("muted", "#999"));
    ctx.setLineDash([]);
    line(ser.map((s) => [s.t, s.holdError]), 4, half - 8, -emax, emax, col("lidar", "#c8f"));
    ctx.fillStyle = col("muted", "#999");
    ctx.font = "11px sans-serif";
    // every target the window draws, in order: a later run's target never relabels an earlier run's line (r3 P2-2)
    const tgs = targetsInWindow(ser);
    ctx.fillText(`목표까지 오차 ±${emax} 카운트 · 점선 = 목표${tgs.length ? ` ${tgs.join(" → ")}` : ""}`, W - 250, 14);
  }
  const cur = ser.flatMap((s) => s.current).filter((c) => c !== null);
  const cmax = Math.max(1, ...cur.map((c) => Math.abs(c)));
  ["ok", "lidar", "teleop", "crit"].forEach((k, i) =>
    line(ser.map((s) => [s.t, s.current[i] === null ? null : Math.abs(s.current[i])]), half + 4, half - 8, 0, cmax,
      col(k, "#8f8"))); // a board gap stays a gap, never a measured 0 mA (round 4 P2-3)
  ctx.fillStyle = col("muted", "#999");
  ctx.font = "11px sans-serif";
  const what = axis === "M" ? "조향 rad" : axis === "H" ? "승강 m" : "바퀴(MT) 카운트 변화";
  ctx.fillText(`${what} ${lo.toFixed(3)}…${hi.toFixed(3)} · 듀티 ±1`, 8, 14);
  ctx.fillText(`전류 L R M H · 최대 ${cmax} mA`, 8, half + 16);
}

export function benchMounted() {
  return mounted !== null;
}
