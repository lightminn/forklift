// Wiring of the map placement (docs/plans/2026-12-17-map-placement.md 3): the pointer on the map, the "what to do now"
// card and its buttons. The decisions are placement.js's, the drawing placement_draw.js's; the requests are the
// operating panel's own (real truck) plus `place`. Shown only while the vehicle's status carries a placement.
import { answerKey, checksKey, palletConfirmTexts, startFields, submitRevision } from "./realpanel.js";
import { candidateRegisterFields, submitFields } from "./realrecognition.js";
import { candidatePick, checkLine, dragItem, hitItem, ITEM_TEXT, missionActive, nextStep, placeFields, placeGesture,
  placementOf, registeredNow, shownItems, STAGES } from "./placement.js";

const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
};

export function bindPlacement(m, { clientId, rejectText, askLease }) {
  const s = { arm: null, drag: null, local: null, hover: null, skipBad: null, skipCamera: null, pending: false, note: "", step: null };
  const status = () => m.session.realStatus;
  const mine = () => Boolean(m.session.hasLease && status()?.lease?.holder === clientId);
  const editable = () => Boolean(placementOf(status()) && mine() && !missionActive(status()));
  const truck = () => status()?.map?.pose ?? null;
  const say = (text) => { s.note = text; };
  const ask = (type, fields) => m.session.request(type, fields).then((r) => {
    if (r?.t === "reject") say(`받아들여지지 않았습니다 · ${rejectText(r.reason, r.detail)}`);
    return r;
  });

  function place(item, pose, change) {
    s.arm = null;
    const local = pose && { item, pose };
    s.local = local; // shown where it was put until the status carries it
    say("");
    return ask("place", placeFields(status(), item, pose, change)).then((r) => {
      if (s.local === local && local) {
        if (r?.t === "ack") local.rev = r.placement_rev;
        else s.local = null;
      }
      return r;
    });
  }

  // One press: the confirmation of what is on screen, then the mission. The vehicle still judges both.
  async function start(drawn) {
    const [st, targets] = [status(), m.session.targets];
    const reg = registeredNow(st, targets);
    if (drawn !== startKey(st, reg)) return say("그사이 상태가 바뀌었습니다 · 내용을 보고 다시 누르세요");
    const fields = startFields(reg, st, targets);
    const revision = submitRevision(reg, st, targets);
    if (fields === null || revision === null) return say("차의 새 상태를 기다리고 있습니다 · 잠시 뒤 다시 누르세요");
    s.pending = true;
    try {
      const ok = await ask("operator_start", fields);
      if (ok?.t !== "ack") return undefined;
      say("");
      return await ask("mission_submit", submitFields(reg, reg.pallet, placementOf(st).drop.id, revision));
    } finally {
      s.pending = false;
    }
  }
  const startKey = (st, reg) => checksKey(st, m.session.generations, reg, palletConfirmTexts(st, reg) ?? []);

  function act(name, btn) {
    const st = status();
    const p = placementOf(st);
    if (name === "lease") return askLease();
    if (name.startsWith("arm_")) { s.arm = name.slice(4); return say(""); }
    if (name === "disarm") { s.arm = null; return undefined; }
    if (name === "rearm") return ask("rearm", {});
    if (name === "skip_bad") { s.skipBad = p.rev; return undefined; }
    if (name === "skip_camera") { s.skipCamera = p.rev; return undefined; }
    if (name === "move") {
      const c = p.check;
      const pose = p[c.item]?.pose;
      return pose && c.move ? place(c.item, [pose[0] + c.move[0], pose[1] + c.move[1], pose[2]]) : undefined;
    }
    if (name.startsWith("observe_")) return ask("recognize", { stage: name.slice(8), pallet_id: p.pallet.id });
    if (name === "start") return start(btn.dataset.key);
    if (name === "confirm" || name === "reject") {
      const key = answerKey(st);
      // the answer goes to the request that was on the button, never to one that came since
      if (!key || `${key.kind}:${key.serial}` !== btn.dataset.key) return say("확인할 내용이 바뀌었습니다 · 다시 보세요");
      return ask("operator_answer", { kind: key.kind, serial: key.serial, verdict: name });
    }
    return undefined;
  }
  const pick = (id) => ask("pallet_register", candidateRegisterFields(placementOf(status()).pallet.id, id))
    .then(() => m.session.request("targets_request", {}));

  $("op-card").addEventListener("click", (ev) => {
    const btn = ev.target.closest("button");
    if (!btn || btn.disabled) return;
    if (btn.dataset.candidate) pick(btn.dataset.candidate);
    else act(btn.dataset.do, btn);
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
        const items = shownItems(status(), s.local);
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
        s.hover = editable() && !s.arm ? hitItem(m.view, w, h, shownItems(status(), s.local), at.x, at.y) : null;
        return false;
      }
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
    if (!p) return;
    const panel = $("real-panel");
    if (panel.parentElement !== $("op-more")) $("op-more").append(panel); // the full panel, folded under the card
    if (s.local && !s.drag && Number.isInteger(s.local.rev) && p.rev >= s.local.rev) s.local = null;
    if (!editable()) { s.arm = null; s.drag = null; }
    const step = nextStep({ status: st, targets: m.session.targets, mine: mine(), arm: s.arm, skipBad: s.skipBad, skipCamera: s.skipCamera, pending: s.pending });
    s.step = step;
    const ans = answerKey(st);
    const key = step.key === "start" ? startKey(st, registeredNow(st, m.session.targets)) : ans ? `${ans.kind}:${ans.serial}` : "";
    const sig = JSON.stringify([step, key, s.note]);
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
        b.dataset.key = key;
        b.disabled = Boolean(x.off);
        buttons.append(b);
      }
      const lines = el("ul", "op-lines");
      for (const t of step.lines) lines.append(el("li", "", t));
      $("op-card").replaceChildren(stages, el("h2", "", step.title), ...(step.text ? [el("p", "", step.text)] : []),
        ...(step.lines.length ? [lines] : []), buttons, ...(s.note ? [el("p", "op-note", s.note)] : []));
      if (step.more) $("op-more").open = true;
    }
    const line = checkLine(st);
    $("op-check").hidden = !line || Boolean(s.local && s.drag);
    if (line) { $("op-check").textContent = line.text; $("op-check").dataset.tone = line.tone; }
    const on = editable();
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
      fill($(`op-support-${item}`), p.supports ?? [], now?.support);
      $(`op-support-${item}`).disabled = !on || !now;
    }
    fill($("op-kind"), p.kinds ?? [], p.pallet?.kind ?? p.default_kind);
    $("op-kind").disabled = !on || !p.pallet;
    $("map").style.cursor = s.arm ? "crosshair" : s.hover ? (s.hover.part === "turn" ? "alias" : "move") : "";
  }

  return { pointer, render, drawing: () => ({ status: status(), local: s.local, hover: s.hover, editable: editable(), chassis: m.chassis }),
    reset() { Object.assign(s, { arm: null, drag: null, local: null, skipBad: null, skipCamera: null, note: "" }); } };
}
