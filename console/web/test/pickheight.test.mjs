import { test } from "node:test";
import assert from "node:assert/strict";
import { bindPickHeight, bindSupportSize, heightFields, heightNote, metres, raisedDrops, rangeText, spotOf, supportFields } from "../js/pickheight.js";
import { faceText, nextStep } from "../js/placement.js";
import { rejectText } from "../js/profile.js";

const base = (h = {}, more = {}) => ({
  session_epoch: "s", mode: "PAUSED", permit: { state: "OFF" }, mission: { status: "idle" }, targets_revision: 3, warnings: [],
  recognition: { approved: true, observe_only: false, observe: null, candidates: [], registration: null },
  placement: { rev: 2, pallet_id: "P1", drop_id: "D1", default_kind: "t", kinds: [{ id: "t", depth_m: 0.4, width_m: 0.3, support: "pallet_support" }],
    supports: [{ id: "pallet_support", item: "pallet" }, { id: "drop_support", item: "drop" }],
    pallet: { id: "P1", kind: "t", support: "pallet_support", pose: [4, 3, 0], register_serial: 2 },
    drop: { id: "D1", support: "drop_support", pose: [6, 1, 0] }, put_down: [], start_bypass: [], check: null,
    pick_height: { chosen_m: 0, now_m: 0, max_m: 0.162, off: null, ...h } }, ...more });

test("centimetres become metres to the millimetre; what is no height is none", () => {
  assert.deepEqual(["12", "12.34", "12,5", "0", "", "-3", "x"].map(metres), [0.12, 0.123, 0.125, 0, null, null, null]);
});

test("a height not taken says why and up to where, at the field", () => {
  const s = base();
  assert.deepEqual(heightNote(s), { tone: "", text: "0–16.2 cm 까지 됩니다" });
  assert.deepEqual(heightNote(s, { refused: { cm: "25", reason: "lift_plan:surface_too_high" } }),
    { tone: "bad", text: "25 cm: 승강이 닿지 않는 높이입니다 · 0–16.2 cm 까지 됩니다 · 지금은 바닥에서 집습니다" });
  assert.match(heightNote(s, { open: true }).text, /적기 전에는 바닥에서/);
  assert.match(heightNote(s, { refused: { cm: "15", reason: "precondition:C11:lift:carry_unproven" } }).text, /확인 기록\(C11\)이 없습니다 · 0–16\.2 cm/);
  assert.equal(heightNote(s, { refused: { cm: "15", reason: "mission_active" } }).tone, ""); // not the height's: the card says it
  assert.match(rangeText({ max_m: 0, off: "x" }), /읽지 못해 지금은 바닥만/);
  assert.match(rangeText({ max_m: 0, off: null }), /C11/);
  assert.equal(heightNote({ placement: { pallet: null } }).text, ""); // a vehicle from before: no row at all
});

test("a pallet the truck put down itself is picked off the floor, and the page says so", () => {
  const s = base({ chosen_m: 0.12, now_m: 0 });
  assert.match(heightNote(s).text, /바닥에서 집습니다 · 다음 팔레트는 12 cm/);
  s.placement.pallet = null;
  assert.equal(heightNote(s).text, "0–16.2 cm 까지 됩니다");
});

test("during a mission the height waits for the next pallet", () => {
  assert.match(heightNote(base({}, { mission: { status: "running", phase: "lift" } })).text, /작업이 끝나면 다음 팔레트/);
});

test("the request keeps the spot, and names none when there is none", () => {
  const s = base();
  assert.deepEqual(heightFields(s, 0.12), { item: "pallet", id: "P1", kind: "t", support: "pallet_support", pose: [4, 3, 0], surface_m: 0.12 });
  s.placement.pallet = null;
  assert.deepEqual(heightFields(s, 0.12), { item: "pallet", id: "P1", pose: null, surface_m: 0.12 });
});

test("a raised pallet goes to the start without the camera's step", () => {
  const step = (h) => nextStep({ status: base(h), targets: { targets_revision: 3, pallets: [], destinations: [] }, mine: true }).key;
  assert.equal(step({}), "camera");
  assert.equal(step({ chosen_m: 0.12, now_m: 0.12 }), "start");
  assert.equal(step({ chosen_m: 0.12, now_m: 0 }), "camera"); // on the floor all the same
  const seen = base({ chosen_m: 0.12, now_m: 0.12 });
  seen.recognition.registration = { pallet_id: "P1", stage: "B", valid: true, targets_revision: 3, register_serial: 3, pose: [4, 3, 0] };
  const back = nextStep({ status: seen, targets: { targets_revision: 3, pallets: [], destinations: [] }, mine: true });
  assert.deepEqual([back.key, back.buttons[0].do], ["raised_again", "skip_camera"]); // registered on the full panel all the same
});

const raised = (h = {}, more = {}) => { const s = base(more); Object.assign(s.placement, { drop_height: { chosen_m: 0.1, max_m: 0.162, off: null, ...h }, support_size: { pallet: [0.4, 0.3], drop: [0.5, 0.6] }, stands: [] }); return s; };

test("the drop's height has its own words, and shows only on a truck that puts pallets up there", () => {
  assert.equal(raisedDrops(base()), false);
  assert.equal(raisedDrops(raised({ chosen_m: 0, max_m: 0 })), false);
  assert.equal(raisedDrops(raised()), true);
  assert.equal(heightNote(raised({ chosen_m: 0 }), { refused: { cm: "25", reason: "lift_plan:surface_too_high" } }, "drop").text,
    "25 cm: 승강이 닿지 않는 높이입니다 · 0–16.2 cm 까지 됩니다 · 지금은 바닥에 놓습니다");
  assert.match(heightNote(raised(), { refused: { cm: "25", reason: "lift_plan:surface_too_high" } }, "drop").text, /지금은 10 cm에 놓습니다$/);
  assert.deepEqual(heightFields(raised(), 0.1, "drop", [3, 1, 0]).pose, [3, 1, 0]); // moved, the status still from before
  assert.equal(heightFields(raised(), 0.1, "drop", null).pose, null); // taken off, as well
  assert.deepEqual([spotOf(raised(), "drop", [3, 1, 0]), spotOf(raised(), "drop", null)], [[3, 1, 0], null]);
  assert.deepEqual(heightFields(raised(), 0.1, "drop"), { item: "drop", id: "D1", support: "drop_support", pose: [6, 1, 0], surface_m: 0.1 });
});

test("a pallet put up there is picked from there, whatever is chosen for the next", () => {
  assert.match(heightNote(raised({}, { chosen_m: 0, now_m: 0.1 })).text, /10 cm에서 집습니다 · 다음 팔레트는 바닥$/);
});

test("a support's size goes with its item's spot; no size is no request", () => {
  assert.deepEqual(supportFields(raised(), "drop", ["50", "62,5"]).support_m, [0.5, 0.625]);
  for (const t of [["", "50"], ["5", "50"], ["50", "400"]]) assert.equal(supportFields(raised(), "drop", t), null);
});

test("the size row is there while its item is off the floor, and holds the start while on its way", async () => {
  const inputs = [{ value: "" }, { value: "" }];
  const on = {};
  const note = { dataset: {} };
  const form = { querySelectorAll: () => inputs, contains: (x) => inputs.includes(x), addEventListener: (k, f) => { on[k] = f; } };
  globalThis.document = { getElementById: (id) => (id.endsWith("-note") ? note : form), activeElement: null, addEventListener: (k, f) => { on[`doc_${k}`] = f; } };
  try {
    const m = { session: { realStatus: raised() } };
    let answer; let asked = 0; let sent;
    const size = bindSupportSize(m, "drop", { editable: () => true, send: (f) => { [asked, sent] = [asked + 1, f]; return new Promise((ok) => { answer = ok; }); } });
    size.render();
    assert.deepEqual([form.hidden, inputs.map((i) => i.value)], [false, ["50", "60"]]);
    on.focusout({ relatedTarget: null });
    assert.equal(asked, 0); // as it is
    inputs[0].value = "55";
    on.focusout({ relatedTarget: inputs[1] });
    assert.equal(asked, 0); // on to the other one: both go together
    inputs[1].value = "65";
    on.focusout({ relatedTarget: null });
    assert.deepEqual([asked, size.waiting(), sent.support_m], [1, true, [0.55, 0.65]]);
    answer({ t: "reject", reason: "mission_active" });
    await new Promise((ok) => { setTimeout(ok, 0); });
    assert.deepEqual([size.waiting(), inputs[0].value], [false, "50"]);
    on.doc_pointerdown(); // on the start button: leaving the row refuses the size, and that press starts nothing
    inputs[0].value = "55"; inputs[1].value = "9";
    on.focusout({ relatedTarget: null });
    assert.deepEqual([asked, size.waiting(), size.held(), note.dataset.tone], [1, false, true, "bad"]);
    assert.match(note.textContent, /^55 × 9: .*10–300 cm 로 적으세요 · 지금은 50 × 60 cm$/);
    on.doc_pointerdown();
    assert.equal(size.held(), false);
    m.session.realStatus = raised({ chosen_m: 0 });
    size.render();
    assert.equal(form.hidden, true);
  } finally { delete globalThis.document; }
});

test("the reasons read as words elsewhere too", () => {
  assert.match(rejectText("lift_plan:surface_too_high"), /승강이 닿지 않는 높이/);
  assert.match(rejectText("lift_height_off"), /높이를 고를 수 없습니다/);
});

test("a height on its way holds the start; the one refused leaves the field at the one in force", async () => {
  const box = () => ({ dataset: {}, parentElement: {}, value: "", focus() {}, blur() {} });
  const els = { "op-height": box(), "op-height-mode": box(), "op-height-cm": box(), "op-height-note": box() };
  const on = {};
  globalThis.document = { getElementById: (id) => els[id], activeElement: null, addEventListener: (k, f) => { on[k] = f; } };
  try {
    const m = { session: { realStatus: base() } };
    let answer;
    const h = bindPickHeight(m, { editable: () => true, send: () => new Promise((ok) => { answer = ok; }) });
    const type = (v) => { els["op-height-mode"].value = "cm"; els["op-height-mode"].onchange(); els["op-height-cm"].value = v; els["op-height-cm"].onchange(); };
    const settle = () => new Promise((ok) => { setTimeout(ok, 0); });
    on.pointerdown(); // on the start button: leaving the field sends the height
    type("25");
    assert.equal(h.waiting(), true);
    answer({ t: "reject", reason: "lift_plan:surface_too_high" });
    await settle();
    assert.deepEqual([h.waiting(), h.held()], [false, true]); // the same press ends after the refusal: it starts nothing
    on.pointerdown();
    assert.equal(h.held(), false);
    assert.equal(els["op-height-cm"].value, "");
    assert.match(els["op-height-note"].textContent, /^25 cm: .*지금은 바닥에서 집습니다$/);
    type("12");
    answer({ t: "ack", placement_rev: 3 });
    await settle();
    assert.equal(h.waiting(), true); // taken, but the page's status is from before
    m.session.realStatus = base({ chosen_m: 0.12, now_m: 0.12 });
    m.session.realStatus.placement.rev = 3;
    h.render();
    assert.equal(h.waiting(), false);
    assert.equal(els["op-height-cm"].value, "12");
  } finally { delete globalThis.document; }
});

test("while placing the pallet the card says which side the forks go into", () => {
  const p = base().placement;
  p.kinds[0] = { ...p.kinds[0], depth_m: 0.295, width_m: 0.455 };
  assert.equal(faceText(p), "포크는 45.5 cm 쪽 면으로 들어갑니다");
  p.kinds[0].depth_m = 0.455;
  assert.equal(faceText(p), ""); // the sides are alike
});
