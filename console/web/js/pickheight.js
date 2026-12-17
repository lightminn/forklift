// The height the next pallet stands at and the one it is put on, chosen on the operating card
// (docs/plans/2026-12-17-map-placement.md D9, docs/plans/2026-12-17-raised-drop.md 3), with the support's size.
// The vehicle says what was chosen, what this pick uses (the floor for a pallet it put down earlier) and the highest
// it can take; whatever it does not take it refuses, and the reason and the range stand under the field.
import { missionActive, placeFields, placementOf } from "./placement.js";

const SENT_MS = 5000; // as placement_dom's: no answer, the vehicle's own again
export const pickHeight = (status) => placementOf(status)?.pick_height ?? null;
// The drop's, in the same words: what is chosen is what the next job does.
export const dropHeight = (status) => {
  const h = placementOf(status)?.drop_height;
  return h ? { ...h, now_m: h.chosen_m } : null;
};
const heightOf = (status, item) => (item === "drop" ? dropHeight(status) : pickHeight(status));
// Whether this vehicle puts a pallet on anything but the floor: only then are there supports to size.
export const raisedDrops = (status) => Boolean(dropHeight(status)?.max_m > 0 || dropHeight(status)?.chosen_m > 0);
const cm = (m) => (m * 100).toFixed(1).replace(/\.0$/, "");

// Centimetres as typed, to the millimetre, or null.
export function metres(text) {
  const v = Number.parseFloat(String(text).replace(",", "."));
  return Number.isFinite(v) && v >= 0 ? Math.round(v * 10) / 1000 : null;
}

export function rangeText(h) {
  if (!h) return "";
  if (h.off) return "승강 정보를 읽지 못해 지금은 바닥만 됩니다";
  return h.max_m > 0 ? `0–${cm(h.max_m)} cm 까지 됩니다` : "승강 확인 기록(C11)이 없어 지금은 바닥만 됩니다";
}

// Why a height was not taken; null for a refusal that is not the height's.
export function heightRefusal(reason) {
  if (reason === "lift_height_off") return "높이를 고를 수 없습니다";
  if (String(reason).startsWith("lift_plan:")) return "승강이 닿지 않는 높이입니다";
  return String(reason).startsWith("precondition:C11:lift") ? "이 높이는 승강 확인 기록(C11)이 없습니다" : null;
}

// {tone, text} under the field. ``refused``: {cm, reason} of the last height sent, until another is.
export function heightNote(status, { refused = null, open = false } = {}, item = "pallet") {
  const h = heightOf(status, item);
  if (!h) return { tone: "", text: "" };
  const does = item === "drop" ? "바닥에 놓습니다" : "바닥에서 집습니다";
  const why = refused === null ? null : heightRefusal(refused.reason);
  if (why) return { tone: "bad", text: `${refused.cm} cm: ${why} · ${rangeText(h)} · 지금은 ${h.now_m > 0 ? does.replace("바닥", `${cm(h.now_m)} cm`) : does}` };
  if (placementOf(status).pallet && h.now_m !== h.chosen_m) {
    return { tone: "", text: `앞서 내려놓은 팔레트라 ${h.now_m > 0 ? `${cm(h.now_m)} cm` : "바닥"}에서 집습니다 · 다음 팔레트는 ${h.chosen_m > 0 ? `${cm(h.chosen_m)} cm` : "바닥"}` };
  }
  if (open && !(h.chosen_m > 0)) return { tone: "", text: `높이를 적으세요 · ${rangeText(h)} · 적기 전에는 ${does}` };
  return { tone: "", text: missionActive(status) ? `작업이 끝나면 ${item === "drop" ? "놓을" : "다음 팔레트의"} 높이를 바꿀 수 있습니다` : rangeText(h) };
}

// The request a height becomes: the item's own spot again, or no spot yet. ``spot``: the one on its way to the vehicle,
// which the status does not carry yet (null: taken off the map).
const spotOf = (status, item, spot) => (spot === undefined ? placementOf(status)?.[item]?.pose ?? null : spot);
export function heightFields(status, surface_m, item = "pallet", spot = undefined) {
  return { ...placeFields(status, item, spotOf(status, item, spot)), surface_m };
}

// The support's depth and width as typed (cm), or null; and the request they become.
export function supportFields(status, item, texts, spot = undefined) {
  const v = texts.map((t) => metres(t));
  if (!v.every((x) => x !== null && x >= 0.1 && x <= 3)) return null;
  return { ...placeFields(status, item, spotOf(status, item, spot)), support_m: v };
}

// The row of a support's size: there while its item is off the floor, on a vehicle that uses it.
export function bindSupportSize(m, item, { editable, send, spot = () => undefined }) {
  const form = document.getElementById(`op-size-${item}`);
  const inputs = [...form.querySelectorAll("input")];
  const note = document.getElementById(`op-size-${item}-note`);
  const s = { sends: 0, press: null, bad: "" };
  const status = () => m.session.realStatus;
  let sent = null; // a size on its way holds the start, as a height does
  const waiting = () => {
    if (sent && (placementOf(status())?.rev >= sent.rev || performance.now() - sent.at > SENT_MS)) sent = null;
    return Boolean(sent);
  };
  // the press that left the row with another size starts nothing, taken or not (as bindPickHeight's)
  const held = () => waiting() || (s.press !== null && s.press !== s.sends);
  for (const kind of ["pointerdown", "keydown"]) document.addEventListener(kind, () => { s.press = s.sends; }, true);
  const shown = () => (placementOf(status())?.support_size?.[item] ?? []).map(cm);
  form.onsubmit = (ev) => ev.preventDefault();
  // both at once, when the row is left or at Enter: sent field by field, the second one was typed into a row on its way
  form.addEventListener("focusout", (ev) => { if (!form.contains(ev.relatedTarget)) push(); });
  form.addEventListener("keydown", (ev) => { if (ev.key === "Enter") push(); });
  function push() {
    const texts = inputs.map((i) => i.value);
    if (waiting()) return undefined;
    s.bad = "";
    if (!editable() || texts.join() === shown().join()) return render();
    s.sends += 1;
    const fields = supportFields(status(), item, texts, spot());
    if (fields === null) {
      s.bad = `${texts.map((t) => t || "빈 칸").join(" × ")}: 깊이와 너비를 10–300 cm 로 적으세요 · 지금은 ${shown().join(" × ")} cm`;
      return render();
    }
    const mine = { at: performance.now() };
    sent = mine;
    return send(fields).catch(() => null).then((r) => {
      if (r?.t === "ack") mine.rev = r.placement_rev;
      else if (sent === mine) sent = null;
      render();
    });
  }
  function render() {
    form.hidden = !(raisedDrops(status()) && heightOf(status(), item)?.chosen_m > 0);
    inputs.forEach((i, k) => {
      i.disabled = !editable() || waiting();
      if (!form.contains(document.activeElement) && !waiting()) i.value = shown()[k] ?? "";
    });
    const text = s.bad || (item === "drop" ? "지게차가 들어가는 쪽 끝을 팔레트 앞면에 맞추세요" : "");
    note.hidden = form.hidden || !text;
    if (note.textContent !== text) note.textContent = text;
    note.dataset.tone = s.bad ? "bad" : "";
  }
  return { render, waiting, held, reset() { s.bad = ""; } };
}

// The row on the card. ``send(surface_m)`` gives the vehicle's answer.
export function bindPickHeight(m, { editable, send, item = "pallet" }) {
  const $ = (id) => document.getElementById(id);
  const [box, sel, input, note] = ["", "-mode", "-cm", "-note"].map((x) => $(`op-${item === "drop" ? "drop-" : ""}height${x}`));
  const s = { open: false, refused: null, sent: null, sends: 0, press: null };
  const status = () => m.session.realStatus;
  // A height on its way: until the status carries it nothing starts (Codex PR-7 round 2 P1-1: the truck went at the
  // height before, the new one refused).
  function waiting() {
    const { sent } = s;
    if (sent && (placementOf(status())?.rev >= sent.rev || performance.now() - sent.at > SENT_MS)) s.sent = null;
    return Boolean(s.sent);
  }
  // Whether what is pressed now was pressed before the height last went out: leaving the field for the button sends it,
  // and a refusal can be back before that press ends (Codex PR-7 round 3 P1-1).
  const held = () => waiting() || (s.press !== null && s.press !== s.sends);
  for (const kind of ["pointerdown", "keydown"]) document.addEventListener(kind, () => { s.press = s.sends; }, true);
  async function put(surface_m) {
    const sent = { at: performance.now() };
    s.sends += 1;
    Object.assign(s, { sent, refused: null });
    render();
    const r = await send(surface_m).catch(() => null);
    if (r?.t === "ack") sent.rev = r.placement_rev;
    else {
      if (s.sent === sent) s.sent = null;
      if (r?.t === "reject" && heightRefusal(r.reason)) s.refused = { cm: cm(surface_m), reason: r.reason };
    }
    render();
  }
  sel.onchange = () => {
    s.open = sel.value === "cm";
    s.refused = null;
    if (!s.open && heightOf(status(), item)?.chosen_m > 0) put(0);
    else { render(); if (s.open) input.focus(); }
  };
  const typed = () => {
    const v = metres(input.value);
    if (v !== null && !waiting() && editable() && v !== heightOf(status(), item)?.chosen_m) put(v);
    else { s.refused = null; input.blur(); render(); } // the field says the one in force again
  };
  input.onchange = typed;
  function render() {
    const h = heightOf(status(), item);
    box.hidden = !h || (item === "drop" && !raisedDrops(status()));
    if (box.hidden) return;
    const on = editable() && !waiting();
    const raised = s.open || h.chosen_m > 0;
    if (document.activeElement !== sel) sel.value = raised ? "cm" : "floor";
    sel.disabled = !on || Boolean(h.off) || !(h.max_m > 0 || h.chosen_m > 0);
    input.parentElement.hidden = !raised;
    input.disabled = !on;
    if (document.activeElement !== input && !waiting()) input.value = h.chosen_m > 0 ? cm(h.chosen_m) : "";
    const n = heightNote(status(), s, item);
    if (note.textContent !== n.text) note.textContent = n.text;
    note.dataset.tone = n.tone;
  }
  return { render, waiting, held, reset() { Object.assign(s, { open: false, refused: null, sent: null }); } };
}
