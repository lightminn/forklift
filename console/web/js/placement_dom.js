// Wiring of the map placement (docs/plans/2026-12-17-map-placement.md 3): the pointer on the map, the "what to do now"
// card and its buttons. The decisions are placement.js's, the drawing placement_draw.js's; the requests are the
// operating panel's own (real truck) plus `place`. Shown only while the vehicle's status carries a placement.
import { answerKey, askAgainText, startFields, submitRevision } from "./realpanel.js";
import { candidateRegisterFields, recognitionOf, submitFields } from "./realrecognition.js";
import { bindPickHeight, bindSupportSize, heightFields, heightRefusal, raisedDrops, spotOf } from "./pickheight.js";
import { gapsFields, gapsNote, gapsOfOldStand, forksFields, forksNote, byCamera, candidatePick, checkLine, dragItem, hitItem, ITEM_TEXT, leftText, missionActive, nextStep, placeFields, placeGesture,
  placementOf, poseWaiting, pressKey, markHit, registeredNow, shownItems, STAGES, startRearms, supportsFor } from "./placement.js";

const SENT_MS = 5000;
const TARGETS_MS = 1000;
const BYPASS_MS = 3000;
const REARM_MS = 3000;
const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
};

export function bindPlacement(m, { clientId, rejectText, askLease }) {
  const s = { arm: null, drag: null, local: null, spots: {}, hover: null, skipCamera: null, pending: false, picking: 0, asked: null, note: "", step: null, gapStand: null, sure: null };
  const home = { parent: $("real-panel").parentElement, next: $("real-panel").nextSibling };
  const status = () => m.session.realStatus;
  // only a status that came under this lease counts, as on the operating panel
  const mine = () => Boolean(m.session.hasLease && status()?.lease?.holder === clientId
    && m.session.realStatusLease === m.session.generations.lease_id);
  const editable = () => Boolean(placementOf(status()) && mine() && !missionActive(status()));
  const truck = () => status()?.map?.pose ?? null;
  const say = (text) => { s.note = text; };
  const ask = (type, fields) => m.session.request(type, fields).then((r) => {
    if (r?.t === "reject") say(`받아들여지지 않았습니다 · ${rejectText(r.reason, r.detail)}`);
    return r;
  });

  // where each was last put, or null where it was taken off, while the status does not carry that yet; else undefined
  const spot = (item) => {
    const c = s.spots[item];
    return c && performance.now() - c.sentAt <= SENT_MS && !(placementOf(status())?.rev >= c.rev) ? c.pose : undefined;
  };
  // The truck measures the pallet's spot itself (its forks, the gaps): where that is comes with the answer, and a height
  // or a size typed meanwhile goes after it, with that spot (Codex #1012 round 4).
  const measure = (fields) => {
    [s.arm, s.local] = [null, null];
    say("");
    const { spots } = s; // of this lease: a reset meanwhile leaves the new ones alone
    const last = spots.pallet; // put or taken off after this one went: that stands, not where this one found it
    const answer = ask("place", fields).then((r) => {
      if (r?.t === "ack" && (spots.pallet ?? last) === last) spots.pallet = { pose: r.pose, sentAt: performance.now(), rev: r.placement_rev };
      return r;
    });
    s.measuring = answer.catch(() => null);
    return answer;
  };
  const heights = ["pallet", "drop"].map((item) => bindPickHeight(m, { item, editable, async send(surface_m) {
    s.arm = null;
    say("");
    await s.measuring;
    return m.session.request("place", heightFields(status(), surface_m, item, spot(item))).then((r) => {
      if (r?.t === "reject" && !heightRefusal(r.reason)) say(`받아들여지지 않았습니다 · ${rejectText(r.reason, r.detail)}`);
      return r;
    });
  } }));
  const sizes = ["pallet", "drop"].map((item) => bindSupportSize(m, item, { editable, async send(fields) {
    s.arm = null;
    say("");
    await s.measuring;
    return ask("place", { ...fields, pose: spotOf(status(), item, spot(item)) });
  } }));
  const height = { render: () => [...heights, ...sizes].forEach((x) => x.render()), held: () => [...heights, ...sizes].some((x) => x.held()),
    waiting: () => [...heights, ...sizes].some((x) => x.waiting()), reset: () => [...heights, ...sizes].forEach((x) => x.reset()) };

  function place(item, pose, change) {
    s.arm = null;
    const local = pose && { item, pose, sentAt: performance.now() };
    const sent = { pose, sentAt: performance.now() };
    s.spots[item] = sent;
    s.local = local; // shown where it was put until the status carries it
    say("");
    return ask("place", placeFields(status(), item, pose, change)).then((r) => {
      if (r?.t === "ack") sent.rev = r.placement_rev;
      else if (s.spots[item] === sent) delete s.spots[item];
      if (s.local === local && local) {
        if (r?.t === "ack") local.rev = r.placement_rev;
        else s.local = null;
      }
      return r;
    });
  }

  // One press: the confirmation of what is on screen, then the mission. The vehicle still judges both.
  async function start() {
    const [st, targets] = [status(), m.session.targets];
    const reg = registeredNow(st, targets);
    const held = () => JSON.stringify([status()?.session_epoch, m.session.generations.lease_id, m.session.generations.control_gen]);
    let before = held();
    const fields = startFields(reg, st, targets);
    const revision = submitRevision(reg, st, targets);
    if (fields === null || revision === null) return say("차의 새 상태를 기다리고 있습니다 · 잠시 뒤 다시 누르세요");
    s.pending = true;
    try {
      if (startRearms(st)) { // the last mission's own end is all that holds the truck: the same press lets it go (plan D8)
        const r = await ask("rearm", {});
        if (r?.t !== "ack") return undefined;
        for (const t0 = performance.now(); !(status()?.control_gen === r.control_gen && m.session.generations.control_gen === r.control_gen && status().permit?.state === "OFF");) {
          if (performance.now() - t0 > REARM_MS) return say("차가 아직 준비되지 않았습니다 · 다시 누르세요");
          await new Promise((ok) => { setTimeout(ok, 50); });
        }
        if (JSON.stringify(JSON.parse(held()).slice(0, 2)) !== JSON.stringify(JSON.parse(before).slice(0, 2))) return say("그사이 조종 권한이 바뀌었습니다 · 다시 누르세요");
        before = held();
      }
      // without the camera the vehicle takes a start only under its pocket bypass (plan D5): on first, seen on, then the
      // confirmation -- of what was on screen at the press, which the vehicle still compares with its own
      for (const check of placementOf(st).start_bypass ?? []) {
        if ((await ask("check_bypass", { check, on: true, for_start: true }))?.t !== "ack") return undefined;
        for (const t0 = performance.now(); !status()?.bypassed?.includes(check);) {
          if (performance.now() - t0 > BYPASS_MS) return say("차가 아직 준비되지 않았습니다 · 다시 누르세요");
          await new Promise((r) => { setTimeout(r, 50); });
        }
      }
      if (held() !== before) return say("그사이 조종 권한이나 정지 상태가 바뀌었습니다 · 다시 누르세요");
      const ok = await ask("operator_start", fields);
      if (ok?.t !== "ack") return undefined;
      if (held() !== before) return say("그사이 조종 권한이나 정지 상태가 바뀌었습니다 · 다시 누르세요");
      say("");
      return await ask("mission_submit", submitFields(reg, reg.pallet, placementOf(st).drop.id, revision));
    } finally {
      s.pending = false;
    }
  }
  const keyOf = (name, st) => pressKey(name, st, m.session.generations, m.session.targets);

  function act(name, btn) {
    const st = status();
    const p = placementOf(st);
    if (name === "lease") return askLease();
    if (btn.dataset.key !== keyOf(name, st)) return say("그사이 상태가 바뀌었습니다 · 내용을 보고 다시 누르세요");
    if (name.startsWith("arm_")) { s.arm = name.slice(4); return say(""); }
    if (name === "disarm") { s.arm = null; return undefined; }
    if (name === "rearm") return ask("rearm", {}).then((r) => { if (r?.t === "ack") say(""); }); // why the one before was refused
    if (name === "recovery") {
      return ask("recovery", { recovery_id: st.field_recovery, action: "done" }).then((r) => { if (r?.t === "ack") say(""); });
    }
    // a finger still holds the pallet, or its new place is on the way: what is on the map is not the vehicle's yet
    if ((s.local || height.held()) && (name === "start" || name === "move" || name === "skip_camera" || name.startsWith("observe_"))) {
      return say("바꾼 내용을 차에 보낸 뒤 다시 누르세요");
    }
    if (name === "skip_camera") {
      if (!s.picking && !recognitionOf(st)?.registration && !st.recognition_handoff) { s.skipCamera = p.rev; return undefined; }
      // the camera's registration is not the placed pallet's: placed again as it was (after a
      // registration still on its way: requests are taken in order), then on without the camera
      return place("pallet", p.pallet.pose).then((r) => { if (r?.t === "ack") s.skipCamera = r.placement_rev; });
    }
    if (name === "move") {
      const c = p.check;
      const pose = c.pose; // where it was judged: the camera's once registered
      return pose && c.move ? place(c.item, [pose[0] + c.move[0], pose[1] + c.move[1], pose[2]]) : undefined;
    }
    if (name.startsWith("observe_")) return ask("recognize", { stage: name.slice(8), pallet_id: p.pallet.id });
    if (name === "start") return start();
    if (["confirm", "reject", "lift_down", "lift_up"].includes(name)) {
      const key = answerKey(st);
      if (!key) return undefined;
      const again = name === "confirm" ? askAgainText(st) : null;
      if (again && s.sure !== JSON.stringify(key)) {
        s.sure = JSON.stringify(key);
        return say(again);
      }
      if (again) say("");
      return ask("operator_answer", { kind: key.kind, serial: key.serial, verdict: name });
    }
    return undefined;
  }
  const pick = (id) => {
    s.picking += 1;
    return ask("pallet_register", candidateRegisterFields(placementOf(status()).pallet.id, id)).finally(() => { s.picking -= 1; });
  };

  $("op-card").addEventListener("click", (ev) => {
    const btn = ev.target.closest("button");
    if (!btn || btn.disabled) return;
    if (btn.dataset.candidate) pick(btn.dataset.candidate);
    else act(btn.dataset.do, btn);
  });
  $("op-forks").addEventListener("submit", (ev) => {
    ev.preventDefault();
    const fields = forksFields(status(), ev.target.querySelector("input").value);
    if (fields === null) return say("포크가 들어간 깊이를 cm 로 넣으세요");
    return measure(fields);
  });
  const gapTexts = () => [...$("op-gaps").querySelectorAll("input")].map((i) => i.value);
  $("op-gaps").addEventListener("submit", (ev) => {
    ev.preventDefault();
    const fields = gapsFields(status(), gapTexts());
    if (fields === null) return say("왼쪽 틈과 오른쪽 틈을 mm 로 넣으세요 (앞면까지 거리는 둘 다 넣거나 둘 다 비우세요)");
    return measure(fields).then((r) => { if (r?.t === "ack") ev.target.reset(); });
  });
  for (const item of ["pallet", "drop"]) {
    $(`op-place-${item}`).onclick = () => { s.arm = s.arm === item ? null : item; say(""); };
    $(`op-clear-${item}`).onclick = () => place(item, null);
    $(`op-num-${item}`).addEventListener("submit", (ev) => {
      ev.preventDefault();
      const v = [...ev.target.querySelectorAll("input")].map((i) => Number.parseFloat(i.value));
      if (v.every(Number.isFinite)) place(item, [v[0], v[1], (v[2] * Math.PI) / 180]);
      else say("가로, 세로, 방향을 모두 숫자로 넣으세요");
    });
  }
  for (const [id, item, field] of [["op-kind", "pallet", "kind"], ["op-support-pallet", "pallet", "support"], ["op-support-drop", "drop", "support"]]) {
    $(id).onchange = (ev) => {
      const pose = placementOf(status())?.[item]?.pose;
      if (pose) place(item, pose, { [field]: ev.target.value });
    };
  }
  document.addEventListener("keydown", (ev) => { if (ev.key === "Escape") { s.arm = null; s.drag = null; s.local = null; } });

  // ------------------------------------------------------------ the map's pointer: true when it is not a pan
  const pointer = {
    down(at, w, h) {
      if (!editable()) return false;
      if (s.arm) s.drag = { arm: s.arm, down: at };
      else {
        const items = shownItems(status(), m.session.targets, s.local);
        const gone = markHit(m.view, w, h, status(), at.x, at.y);
        if (gone) { s.drag = { gone, down: at }; return true; }
        const hit = hitItem(m.view, w, h, items, at.x, at.y);
        if (!hit) return false;
        s.drag = { hit, down: at, pose: items[hit.item].pose };
      }
      pointer.move(at, w, h);
      return true;
    },
    move(at, w, h) {
      const d = s.drag;
      if (!d) {
        s.hover = editable() && !s.arm ? hitItem(m.view, w, h, shownItems(status(), m.session.targets, s.local), at.x, at.y) : null;
        return false;
      }
      if (d.gone) return true;
      if (!d.arm && !d.moved && Math.hypot(at.x - d.down.x, at.y - d.down.y) < 4) return true; // a click moves nothing
      d.moved = true;
      s.local = d.arm ? { item: d.arm, pose: placeGesture(m.view, w, h, d.down, at, truck()) }
        : { item: d.hit.item, pose: dragItem(d.hit, d.pose, m.view, w, h, d.down, at) };
      return true;
    },
    up(at, w, h, { click, cancelled }) {
      const d = s.drag;
      s.drag = null;
      if (d) {
        if (cancelled) s.local = null;
        else if (d.gone) { if (click && editable()) ask("place", { ...d.gone, pose: null }); }
        else if (d.moved && s.local) place(s.local.item, s.local.pose);
        else if (click) { const id = candidatePick(m.view, w, h, status(), at.x, at.y); if (id && s.step?.key === "pick") pick(id); }
        return true;
      }
      if (click && !cancelled && s.step?.key === "pick") {
        const id = candidatePick(m.view, w, h, status(), at.x, at.y);
        if (id) pick(id);
      }
      return Boolean(placementOf(status())); // the assignment wizard is not this run's
    },
  };

  function fill(select, rows, value) {
    const key = rows.map((r) => r.id).join("|");
    if (select.dataset.key !== key) {
      select.replaceChildren(...rows.map((r) => { const o = el("option", "", r.label); o.value = r.id; return o; }));
      select.dataset.key = key;
    }
    if (value && document.activeElement !== select) select.value = value;
  }

  function render() {
    const st = status();
    const p = placementOf(st);
    document.body.classList.toggle("operating", Boolean(p));
    $("op-side").hidden = !p;
    const panel = $("real-panel");
    if (!p) { // a run without placement on this page again: the panel goes back where it was
      if (panel.parentElement === $("op-more")) home.parent.insertBefore(panel, home.next);
      $("op-check").hidden = true;
      return;
    }
    if (panel.parentElement !== $("op-more")) $("op-more").append(panel); // the full panel, folded under the card
    if (s.local && !s.drag && Number.isInteger(s.local.rev) && p.rev >= s.local.rev) s.local = null;
    if (!editable()) { // a drag cut short was never sent: it must not stay on the map as if it were
      s.arm = null;
      s.drag = null;
      if (!s.local?.sentAt) s.local = null;
    }
    if (s.local?.sentAt && performance.now() - s.local.sentAt > SENT_MS) s.local = null; // no answer: the vehicle's own
    const left = leftText(st);
    if ($("op-left").textContent !== left) $("op-left").textContent = left;
    const step = nextStep({ status: st, targets: m.session.targets, mine: mine(), arm: s.arm, skipCamera: s.skipCamera, pending: s.pending, moving: Boolean(s.local) || height.waiting() });
    s.step = step;
    // c-relook (Codex 5b-2 round 3 P1-1): the vehicle is about to move by itself -- a placement edit in hand is dropped
    if (step.key === "relook" && (s.arm || s.local)) [s.arm, s.drag, s.local] = [null, null, null];
    const sig = JSON.stringify([step, step.buttons.map((x) => keyOf(x.do, st)), s.note]);
    if ($("op-card").dataset.sig !== sig) {
      $("op-card").dataset.sig = sig;
      $("op-card").dataset.tone = step.tone;
      const stages = el("ol", "op-stages");
      STAGES.forEach((t, i) => { const li = el("li", i === step.stage ? "now" : i < step.stage ? "done" : "", t); stages.append(li); });
      const buttons = el("div", "op-buttons");
      for (const c of step.candidates) {
        const b = el("button", `btn op-cand${c.primary ? " primary" : ""}`, c.text);
        b.type = "button";
        b.dataset.candidate = c.id;
        buttons.append(b);
      }
      for (const x of step.buttons) {
        const b = el("button", x.primary ? "btn primary op-main" : "btn ghost", x.label);
        b.type = "button";
        b.dataset.do = x.do;
        b.dataset.key = keyOf(x.do, st);
        b.disabled = Boolean(x.off);
        buttons.append(b);
      }
      const lines = el("ul", "op-lines");
      for (const t of step.lines) lines.append(el("li", "", t));
      $("op-card").replaceChildren(stages, el("h2", "", step.title), ...(step.text ? [el("p", "", step.text)] : []),
        ...(step.lines.length ? [lines] : []), buttons, ...(s.note ? [el("p", "op-note", s.note)] : []));
      if (step.more) $("op-more").open = true;
    }
    const line = checkLine(st, { direct: !byCamera({ status: st, targets: m.session.targets, skipCamera: s.skipCamera }) });
    $("op-check").hidden = !line || Boolean(s.local && s.drag);
    if (line) { $("op-check").textContent = line.text; $("op-check").dataset.tone = line.tone; }
    const on = editable();
    $("op-forks").querySelector("button").disabled = !on;
    const note = forksNote(st);
    $("op-forks-note").textContent = note.text;
    $("op-forks-note").dataset.tone = note.tone;
    $("op-item-gaps").hidden = !p.pallet;
    $("op-gaps").querySelector("button").disabled = !on;
    if (gapTexts().every((t) => t === "")) s.gapStand = st?.still_serial ?? null; // the stand the next numbers are of
    if (gapsOfOldStand(s.gapStand, st, gapTexts())) {
      $("op-gaps").reset();
      say("차가 움직여 잰 틈을 지웠습니다 · 선 자리에서 다시 재세요");
    }
    const gap = gapsNote(st, gapTexts());
    $("op-gaps-note").textContent = gap.text;
    $("op-gaps-note").dataset.tone = gap.tone;
    $("op-item-pallet-kind").hidden = !p.pallet;
    for (const item of ["pallet", "drop"]) {
      const now = p[item];
      const b = $(`op-place-${item}`);
      b.textContent = `${ITEM_TEXT[item]} 다시 놓기`;
      b.setAttribute("aria-pressed", String(s.arm === item));
      b.disabled = !on;
      $(`op-item-${item}`).hidden = !now; // until it is placed the card's one button is enough
      $(`op-clear-${item}`).disabled = !on;
      const pose = s.local?.item === item ? s.local.pose : now?.pose;
      const form = $(`op-num-${item}`);
      if (!form.contains(document.activeElement)) {
        const v = pose ? [pose[0].toFixed(2), pose[1].toFixed(2), String(Math.round((pose[2] * 180) / Math.PI))] : ["", "", ""];
        [...form.querySelectorAll("input")].forEach((i, k) => { if (i.value !== v[k]) i.value = v[k]; });
      }
      form.querySelector("button").disabled = !on;
      fill($(`op-support-${item}`), supportsFor(p, item), now?.support);
      $(`op-support-${item}`).disabled = !on || !now;
    }
    for (const i of ["pallet", "drop"]) $(`op-support-${i}`).parentElement.hidden = Boolean(p.pick_height); // the height row says both
    height.render();
    $("op-drop-floor").hidden = raisedDrops(st);
    fill($("op-kind"), p.kinds ?? [], p.pallet?.kind ?? p.default_kind);
    $("op-kind").disabled = !on || !p.pallet;
    $("map").style.cursor = s.arm ? "crosshair" : s.hover ? (s.hover.part === "turn" ? "alias" : "move") : "";
  }

  // The operating panel, the map's confirm area and B preview, and the start all read this one registration (Codex PR-1
  // round 2 P1-1): what the start names is what is drawn
  function sync() {
    const st = status();
    if (!placementOf(st)) return;
    m.realPanel.registered = registeredNow(st, m.session.targets);
    // the camera's registration came (a press here, another page's, or the vehicle's own again): its pose is in the
    // targets, asked for until they are of that revision
    if (!poseWaiting(st, m.session.targets)) { s.asked = null; return; }
    if (s.asked !== null && performance.now() - s.asked < TARGETS_MS) return;
    s.asked = performance.now();
    m.session.request("targets_request", {});
  }

  return { pointer, render, sync, drawing: () => ({ status: status(), targets: m.session.targets, local: s.local, hover: s.hover, editable: editable(), chassis: m.chassis }),
    reset() { Object.assign(s, { arm: null, drag: null, local: null, spots: {}, skipCamera: null, asked: null, note: "" }); height.reset(); }, heightHeld: height.held };
}
