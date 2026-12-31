import assert from "node:assert/strict";
import { test } from "node:test";
import { gapsFields, gapsNote, gapsOfOldStand, forksFields, forksNote, candidateCentre, candidatePick, checkLine, displayState, dragItem, guideText, handlePoint, hitItem, leftText, moveText, nextStep, placeFields, placeGesture, poseWaiting, pressKey, putDown, markHit, putMark, registeredNow, shownItems, shownMode, standMark, startLines, supportsFor, supportUnder } from "../js/placement.js";
import { worldToScreen } from "../js/mapview.js";
import { liftEstimateText, preconditionRows, runWarningRows, startFields } from "../js/realpanel.js";
import { goesOnWhy, relookLine } from "../js/realrecognition.js";

const view = { cx: 4, cy: 3, scale: 100, fitted: true };
const [W, H] = [800, 600];
const size = { depth_m: 0.4, width_m: 0.3 };
const P = (x, y) => { const [a, b] = worldToScreen(view, W, H, x, y); return { x: a, y: b }; };
const near = (a, b, tol = 1e-6) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < tol, `${a} != ${b}`));
const base = (over = {}) => ({ session_epoch: 7, targets_revision: 3, register_serial: 2, still_serial: 1, mode: "PAUSED",
  register_region: { pallet_id: "P1", targets_revision: 3, register_serial: 2, region: [4, 3, 1, 1, 0] },
  placement: { rev: 4, default_kind: "t", kinds: [{ id: "t", ...size, support: "floor" }, { id: "e", depth_m: 0.6, width_m: 0.8, support: "rack" }],
    supports: [{ id: "floor" }, { id: "rack" }], pallet: { id: "P1", kind: "t", support: "floor", pose: [4, 3, 0], register_serial: 2 },
    drop: { id: "D1", support: "floor", pose: [6, 1, 0] }, check: { rev: 4, item: null, state: "ok", path: [[0, 0, 1], [1, 0, 1]] } },
  recognition: { approved: true, observe: null, candidates: [], registration: null, guide: { state: "ok" } }, ...over });
const step = (status, more = {}) => nextStep({ status, targets: null, mine: true, ...more });

test("a click faces away from the truck, a drag sets the way in", () => {
  near(placeGesture(view, W, H, P(4, 3), P(4, 3), { x_m: 4, y_m: 1 }), [4, 3, Math.PI / 2]);
  near(placeGesture(view, W, H, P(4, 3), P(3, 3), { x_m: 4, y_m: 1 }), [4, 3, Math.PI]);
});

test("the handle is on the entry side, turns the item, the body moves it, elsewhere pans", () => {
  const items = { pallet: { pose: [4, 3, 0], size } };
  const handle = handlePoint([4, 3, 0], size);
  assert.ok(handle[0] < 4);
  const turn = hitItem(view, W, H, items, P(...handle).x, P(...handle).y);
  assert.deepEqual(turn, { item: "pallet", part: "turn" });
  near(dragItem(turn, [4, 3, 0], view, W, H, P(...handle), P(4, 2)), [4, 3, Math.PI / 2]); // handle below: drive up
  const body = hitItem(view, W, H, items, P(4.1, 3.1).x, P(4.1, 3.1).y);
  assert.deepEqual(body, { item: "pallet", part: "body" });
  near(dragItem(body, [4, 3, 0.2], view, W, H, P(4, 3), P(5, 2.5)), [5, 2.5, 0.2]);
  assert.equal(hitItem(view, W, H, items, P(2, 1).x, P(2, 1).y), null);
});

test("a place request keeps kind and support, wraps the heading, and a new kind brings its own support only when none is set", () => {
  const s = base();
  assert.deepEqual(placeFields(s, "pallet", [1, 2, 0.5]), { item: "pallet", id: "P1", kind: "t", support: "floor", pose: [1, 2, 0.5] });
  assert.equal(placeFields(s, "pallet", [1, 2, 0], { kind: "e" }).kind, "e");
  near([placeFields(s, "drop", [1, 2, 4]).pose[2]], [4 - 2 * Math.PI]);
  assert.deepEqual(placeFields(s, "drop", null), { item: "drop", id: "D1", pose: null });
  s.placement.pallet = null;
  s.placement.default_kind = "e";
  assert.deepEqual(placeFields(s, "pallet", [0, 0, 0]), { item: "pallet", id: "P1", kind: "e", support: "rack", pose: [0, 0, 0] });
});

test("the pallet on the forks: the depth goes in metres, and the page says to back out while the truck is under it", () => {
  const s = base();
  assert.deepEqual(forksFields(s, "17.5"), { item: "pallet", id: "P1", forks: { depth_m: 0.175 } });
  assert.equal(forksFields(s, ""), null);
  assert.equal(forksFields(s, "0"), null);
  s.placement.pallet.forks = { depth_m: 0.175 };
  s.placement.check = { rev: 4, item: "pallet", state: "bad", reason: "on_truck", move: null };
  assert.equal(checkLine(s).text, "팔레트를 등록했습니다 · 포크를 곧게 뒤로 빼세요");
  delete s.placement.pallet.forks;
  assert.equal(checkLine(s).text, "차와 너무 가깝습니다");
});

test("numbers taped at one stand are dropped once the truck moved", () => {
  const typed = ["46", "", "", ""];
  assert.equal(gapsOfOldStand(5, { still_serial: 5 }, typed), false);
  assert.equal(gapsOfOldStand(5, { still_serial: null }, typed), true);
  assert.equal(gapsOfOldStand(5, { still_serial: 6 }, typed), true);
  assert.equal(gapsOfOldStand(5, { still_serial: 6 }, ["", "", "", ""]), false);
  assert.equal(gapsOfOldStand(null, {}, typed), false);
});

test("the taped gaps: half their difference is the side error, 20 mm of it goes in", () => {
  const s = base({ insert_follow: { on: true, why: null } });
  assert.deepEqual(gapsFields(s, ["12", "30", "", ""]).gaps, { left_m: 0.012, right_m: 0.03 });
  assert.deepEqual(gapsFields(s, ["12", "30", "200", "204"]).gaps, { left_m: 0.012, right_m: 0.03, face_left_m: 0.2, face_right_m: 0.204 });
  for (const bad of [["12", "", "", ""], ["12", "30", "200", ""], ["x", "30", "", ""], ["12", "400", "", ""]]) assert.equal(gapsFields(s, bad), null);
  assert.match(gapsNote(s, ["26", "66", "", ""]).text, /20\.0 mm · 20 mm 안/);
  assert.equal(gapsNote(s, ["26", "67", "", ""]).tone, "bad");
  assert.doesNotMatch(gapsNote(s, ["26", "66", "", ""]).text, /간격/);
  s.placement.fork_spacing_m = 0.19;
  assert.match(gapsNote(s, ["26", "66", "", ""]).text, /포크 중심 간격 19\.0 cm 기준$/);
  assert.match(gapsNote(s, ["13", "-11", "", ""]).text, /오른쪽 포크가 벽에/); // 12 mm aside, and it would not go in
  assert.match(gapsNote(s, ["-5", "-5", "", ""]).text, /포크 간격부터/);
  s.placement.pallet.kind = "bundled";
  assert.match(gapsNote(s, ["113", "114", "", ""]).text, /좁게 모여/); // the forks set too near each other, in the middle
  assert.match(gapsNote(s, ["70", "94", "", ""]).text, /오른쪽 포크가 안쪽 받침에/);
  assert.equal(gapsNote(s, ["46", "46", "", ""]).tone, "ok");
  s.placement.pallet.gaps = { moved_m: 0.009, tip_to_face_m: 0.22, moving_m: 0 };
  assert.match(gapsNote(s, ["", "", "", ""]).text, /9 mm 옮겼습니다 · 시작하면/);
  s.placement.pallet.gaps.tip_to_face_m = 1.2;
  assert.match(gapsNote(s, ["", "", "", ""]).text, /120 cm/);
  s.placement.pallet = null;
  assert.equal(gapsFields(s, ["12", "30", "", ""]), null);
});

test("the registration on the forks warns when the insertion does not follow the SLAM", () => {
  assert.match(forksNote(base()).text, /경고/); // a vehicle that does not say
  assert.match(forksNote(base({ insert_follow: { on: false, why: "switched_off" } })).text, /보정이 꺼져/);
  assert.match(forksNote(base({ insert_follow: { on: false, why: "d5_pocket_on" } })).text, /우회를 켜야/);
  const s = base({ insert_follow: { on: false, why: "d5_pocket_on" } });
  s.placement.start_bypass = ["d5_pocket"]; // [시작] turns it on itself
  assert.equal(forksNote(s).tone, "");
  const ok = base({ insert_follow: { on: true, why: null } });
  assert.equal(forksNote(ok).tone, "");
  ok.placement.pallet.forks = { depth_m: 0.175, moving_m: 0.004 };
  assert.match(forksNote(ok).text, /^등록했습니다/);
  ok.placement.pallet.forks.moving_m = 0.025;
  assert.match(forksNote(ok).text, /25 mm .*다시 누르세요/);
  ok.placement.pallet.forks.moving_m = 0.0104;
  assert.match(forksNote(ok).text, /11 mm .*다시 누르세요/);
});

test("a bad spot says why and which way on the screen; an older judgement says nothing", () => {
  const s = base();
  s.placement.check = { rev: 4, item: "pallet", state: "bad", reason: "on_wall", move: [-0.2, 0.1] };
  assert.equal(checkLine(s).text, "벽이나 물건과 겹칩니다 · 왼쪽으로 20 cm, 위쪽으로 10 cm 옮기세요");
  assert.equal(moveText([0, -0.95]), "아래쪽으로 95 cm");
  s.placement.check.rev = 3;
  assert.equal(checkLine(s), null);
});

test("a raised spot on a wall says a support the LiDAR sees is a wall on the map", () => {
  const s = base();
  s.placement.drop_height = { chosen_m: 0.1, max_m: 0.16 };
  s.placement.check = { rev: 4, item: "drop", state: "bad", reason: "on_wall", move: null };
  assert.match(checkLine(s).text, /^벽이나 물건과 겹칩니다 · 받침이 라이다에 보이면 지도에 벽으로 남아/);
  s.placement.drop_height.chosen_m = 0;  // on the floor: the wall is a wall
  assert.equal(checkLine(s).text, "벽이나 물건과 겹칩니다");
  s.placement.pick_height = { chosen_m: 0.12, now_m: 0.12, max_m: 0.16 };
  s.placement.check.item = "pallet";
  assert.match(checkLine(s).text, /라이다보다 낮은 받침만/);
});

test("a pallet put down earlier in the way: the page says it can be taken off the map", () => {
  const s = base();
  s.placement.check = { rev: 4, item: null, state: "bad", reason: "pallet_in_way", move: null, pallets: ["P-S10-2"] };
  assert.match(checkLine(s).text, /앞서 내려놓은 팔레트가 길을 막고 있습니다 · 치웠으면 지도에서/);
  assert.match(step(s).title, /치우거나 자리를 바꾸세요/);
});

test("a support in the way is called one", () => {
  const s = base();
  s.placement.check = { rev: 4, item: null, state: "bad", reason: "pallet_in_way", move: null, pallets: ["support-1", "drop_support"] };
  assert.match(checkLine(s).text, /^받침이 길을 막고 있습니다 · .*받침의 × 를/);
  assert.equal(step(s).title, "받침을 피해 자리를 바꾸세요");
  s.placement.check.pallets.push("P1-2");
  assert.match(checkLine(s).text, /^앞서 내려놓은 팔레트와 받침이/);
});

test("a bad spot is advice: it can be moved at one press, and the step's own buttons stay", () => {
  const s = base();
  s.placement.check = { rev: 4, item: "pallet", state: "bad", reason: "on_wall", move: [-0.2, 0] };
  assert.deepEqual(step(s).buttons.map((b) => [b.do, Boolean(b.primary)]), [["move", true], ["observe_B", false], ["skip_camera", false]]);
  assert.deepEqual(step(s, { skipCamera: 4 }).buttons.map((b) => b.do), ["move", "start"]); // no press more than without it
  assert.equal(step(s, { skipCamera: 4 }).key, "start");
});

test("one step at a time: lease, pallet, drop, camera, pick, start, answers", () => {
  const s = base();
  const p = s.placement;
  assert.equal(step(s, { mine: false }).key, "lease");
  const [pallet, drop] = [p.pallet, p.drop];
  p.pallet = null; p.drop = null; p.check = null;
  assert.equal(step(s).key, "place_pallet");
  p.pallet = pallet;
  assert.equal(step(s).key, "place_drop");
  assert.equal(step(s, { arm: "pallet" }).key, "place_pallet"); // placing again
  p.drop = drop;
  assert.equal(step(s).buttons[0].do, "observe_B");
  assert.equal(step({ ...s, recognition_handoff: { pallet_id: "P1" } }).buttons[0].do, "observe_C");
  s.recognition.observe = { status: "observing", have: 3, n: 10 };
  assert.equal(step(s).key, "observing");
  s.recognition.observe = { status: "done", have: 10, n: 10 };
  s.recognition.candidates = [{ candidate_id: "c1", registrable: true, suggested: true, face_map: [3.8, 3, 0], placed_off_m: 0.05 }, { candidate_id: "c2", registrable: false, face_map: [5, 3, 0] }];
  assert.deepEqual(step(s).candidates.map((c) => [c.id, c.primary]), [["c1", true]]);
  assert.equal(candidatePick(view, W, H, s, P(4, 3).x, P(4, 3).y), "c1");
  assert.equal(candidatePick(view, W, H, s, P(5, 3).x, P(5, 3).y), null); // not registrable
  s.recognition.registration = { candidate_id: "c1", stage: "B", valid: true, targets_revision: 3, register_serial: 2 };
  assert.equal(step(s).key, "start");
  assert.equal(step(s).buttons[0].label, "팔레트 앞까지 가기"); // a far look starts the approach only
  assert.equal(step({ ...s, recognition_handoff: { pallet_id: "P1" }, recognition: { ...s.recognition, candidates: [] } }).buttons[0].do, "observe_C");
  s.recognition.registration.valid = false;
  assert.equal(step(s).key, "pick");
  const run = { ...s, mission: { status: "running", phase: "lift" }, operator_request: { kind: "lifted", serial: 5 } };
  assert.equal(step(run).key, "answer");
  assert.equal(step({ ...run, operator_request: null }).key, "run");
});

test("without the camera the placed pallet itself is what the start names", () => {
  const s = base();
  assert.equal(step(s, { skipCamera: 4 }).key, "start");
  assert.equal(step(s, { skipCamera: 3 }).key, "camera"); // placed again since
  const reg = registeredNow(s, null);
  assert.deepEqual([reg.pallet, reg.revision, reg.serial, reg.stage, reg.session_epoch], ["P1", 3, 2, undefined, 7]);
  assert.ok(step({ ...s, recognition: null }).key === "start");
});

test("the start waits for the truck to stand, and says what blocks it without closing the button", () => {
  assert.equal(step(base({ still_serial: null }), { skipCamera: 4 }).buttons[0].off, true);
  assert.equal(step(base(), { skipCamera: 4 }).buttons[0].off, false);
});

test("the start's lines are plain: no internal names and no dashes for missing values", () => {
  for (const load of [undefined, { lift_target_m: 0.05, pallet_mass_kg: 3.7, test_pallet: "T" }]) {
    const lines = startLines(base({ preconditions: { load } }), { stage: "B", pallet: "P1" });
    assert.equal(lines.length, 6);
    assert.doesNotMatch(lines.join(" "), /—|C11|S10|관측|undefined|NaN/);
  }
  assert.deepEqual(startLines(base({ register_serial: null }), null), []);
});

test("the pallet on the forks is the truck's, then it lies in the drop", () => {
  const s = base({ mission: { status: "running", phase: "transport" }, map: { pose: { x_m: 1, y_m: 1, yaw_rad: 0 }, site_map: { map_id: "m" } } });
  assert.equal(shownItems(s).pallet, undefined);
  assert.deepEqual(displayState(s).load, { state: "loaded", pallet_id: "P1" });
  assert.equal(displayState(s).pose.frame, "map");
  s.mission.phase = "withdraw";
  assert.deepEqual(shownItems(s).pallet.pose, [6, 1, 0]);
  assert.equal(displayState(s).load, null);
  assert.equal(displayState(base()), null);
});

test("the camera guide says how to drive there from here", () => {
  assert.equal(guideText({ state: "far", move: { forward_m: -1.2, left_m: 0.2, turn_deg: -10 } }),
    "지도의 파란 자리에 차를 세우면 팔레트가 잘 보입니다 · 지금 자리에서 뒤로 1.2 m, 왼쪽으로 20 cm, 오른쪽으로 10° 돌려서");
  assert.equal(guideText({ state: "ok" }), "");
});

test("a candidate is told by its entry face and drawn and picked at its centre; once registered the pallet is there", () => {
  const c = { face_map: [4, 3, Math.PI / 2] };
  near(candidateCentre(c, size), [4, 3.2, Math.PI / 2]);
  const s = base();
  s.recognition.registration = { candidate_id: "c1", stage: "B", valid: true, targets_revision: 3, register_serial: 2 };
  const targets = { targets_revision: 3, pallets: [{ pallet_id: "P1", pose: { x_m: 4.1, y_m: 2.9, yaw_rad: 0.1 } }] };
  assert.deepEqual(shownItems(s, targets).pallet.pose, [4.1, 2.9, 0.1]);
  assert.equal(shownItems(s, targets).pallet.found, true);
  s.recognition.registration.valid = false;
  assert.deepEqual(shownItems(s, targets).pallet.pose, [4, 3, 0]);
});

test("the pallet confirmation the start gives is not what blocks the start", () => {
  const row = (item) => ({ id: "C8", item, state: "blocked", why: "x" });
  const at = (item) => step(base({ preconditions: { runtime: [row(item)] } }), { skipCamera: 4 });
  assert.doesNotMatch(at("pallet_confirm").text, /시작할 수 없습니다/);
  assert.match(at("scan").text, /시작할 수 없습니다/);
});

test("the bypass a start without the camera turns on itself does not read as blocked", () => {
  const s = base({ recognition: null, preconditions: { runtime: [{ id: "C8", item: "d5_pocket", state: "blocked", why: "x" }] } });
  assert.match(step(s).text, /시작할 수 없습니다/); // nothing turns it on
  s.placement.start_bypass = ["d5_pocket"];
  assert.doesNotMatch(step(s).text, /시작할 수 없습니다/);
});

test("each item is offered its own supports when the vehicle's two heights differ", () => {
  const s = base();
  s.placement.supports = [{ id: "pallet_support", item: "pallet" }, { id: "drop_support", item: "drop" }];
  s.placement.kinds[0].support = "pallet_support";
  assert.deepEqual(supportsFor(s.placement, "drop").map((x) => x.id), ["drop_support"]);
  Object.assign(s.placement, { pallet: null, drop: null });
  assert.equal(placeFields(s, "pallet", [1, 2, 0]).support, "pallet_support");
  assert.equal(placeFields(s, "drop", [1, 2, 0]).support, "drop_support");
});

test("the pallet is drawn in the drop from the moment its lowering is confirmed", () => {
  const s = base({ mission: { status: "running", phase: "lower" }, map: { pose: { x_m: 0, y_m: 0, yaw_rad: 0 } } });
  assert.equal(displayState(s).load.state, "loaded");
  assert.equal(shownItems(s).pallet, undefined);
  s.placement.pallet = null;
  assert.equal(displayState(s).load, null);
  assert.deepEqual(shownItems(s).pallet.pose, [6, 1, 0]);
});

test("a spot kept from an earlier run is told apart until it is placed again or the camera finds it", () => {
  const s = base({ recognition: null });
  assert.doesNotMatch(step(s).text, /지난번/);
  s.placement.pallet.restored = true;
  assert.ok(shownItems(s).pallet.last && !shownItems(s).drop.last);
  assert.match(step(s).text, /지난번에 놓은 자리/);
  assert.equal(step(s).buttons.at(-1).do, "start"); // told, not refused
  assert.ok(!shownItems(s, null, { item: "pallet", pose: [4, 2, 0] }).pallet.last);
});

test("a changed B plan is named, with what to look at before going on", () => {
  const s = base({ mission: { status: "failed", end_reason: "b_plan_changed" }, b_preview: { pallet_id: "P1", hash: "h" } });
  assert.match(step(s, { skipCamera: 4 }).text, /새 길/);
  assert.equal(startLines(s, { stage: "B", pallet: "P1" }).length, 7);
});

test("a press names what was on the button: another session's question, another STOP or a moved pallet is not it", () => {
  const gens = { session_epoch: 7, lease_id: "l", control_gen: 10 };
  const s = base({ control_gen: 10, lease: { holder: "me" }, operator_request: { kind: "lifted", serial: 1 } });
  assert.notEqual(pressKey("confirm", s, gens, null), pressKey("confirm", { ...s, session_epoch: 8 }, gens, null));
  assert.notEqual(pressKey("rearm", s, gens, null), pressKey("rearm", s, { ...gens, control_gen: 11 }, null));
  assert.notEqual(pressKey("start", s, gens, null), pressKey("start", { ...s, register_serial: 3 }, gens, null));
  assert.notEqual(pressKey("move", s, gens, null), pressKey("move", { ...s, placement: { ...s.placement, rev: 5 } }, gens, null));
  assert.equal(pressKey("confirm", s, gens, null), pressKey("confirm", { ...s, targets_revision: 9 }, gens, null));
});

test("a camera registration whose pose has not come is not drawn as found and starts nothing; its coming changes the press", () => {
  const s = base();
  s.recognition.registration = { candidate_id: "c1", stage: "C", valid: true, targets_revision: 4, register_serial: 3 };
  const list = (rev) => ({ targets_revision: rev, pallets: [{ pallet_id: "P1", pose: { x_m: 4.1, y_m: 2.9, yaw_rad: 0.1 } }] });
  assert.equal(poseWaiting(s, list(3)), true);
  assert.equal(shownItems(s, list(3)).pallet.found, false);
  const start = (targets) => step(s, { targets }).buttons.find((b) => b.do === "start");
  assert.equal(start(list(3)).off, true);
  assert.match(step(s, { targets: list(3) }).text, /받고 있습니다/);
  assert.equal(poseWaiting(s, list(4)), false);
  assert.equal(shownItems(s, list(4)).pallet.found, true);
  const gens = { session_epoch: 7, lease_id: "l", control_gen: 10 };
  assert.notEqual(pressKey("start", s, gens, list(3)), pressKey("start", s, gens, list(4)));
});

test("while a pallet is being moved the start waits for the vehicle to have it", () => {
  const at = (moving) => step(base(), { skipCamera: 4, moving }).buttons.find((b) => b.do === "start").off;
  assert.equal(at(true), true);
  assert.match(step(base(), { skipCamera: 4, moving: true }).text, /바꾼 내용/);
});

test("going on without the camera holds only for the placed pallet's own registration", () => {
  const s = base();
  s.recognition.registration = { candidate_id: "c1", stage: "B", valid: true, targets_revision: 3, register_serial: 2 };
  s.recognition_handoff = { pallet_id: "P1" };
  assert.deepEqual(step(s, { skipCamera: 4 }).buttons.map((b) => b.do), ["observe_C", "skip_camera"]);
});

test("a press belongs to the lease it was drawn under, and a suggested move to its own judgement", () => {
  const gens = { session_epoch: 7, lease_id: "l", control_gen: 10 };
  const s = base({ operator_request: { kind: "lifted", serial: 1 } });
  assert.notEqual(pressKey("confirm", s, gens, null), pressKey("confirm", s, { ...gens, lease_id: "l2" }, null));
  const bad = (x) => ({ ...s, placement: { ...s.placement, check: { item: "pallet", state: "bad", pose: [x, 3, 0], move: [0.2, 0] } } });
  assert.notEqual(pressKey("move", bad(4), gens, null), pressKey("move", bad(4.1), gens, null));
});

test("a pallet put down stays drawn in the drop after its own place was cleared", () => {
  const s = base({ mission: { status: "running", phase: "withdraw" } });
  s.placement = { ...s.placement, pallet: null, drop: { id: "D1", pose: [5, 1, 0] } };
  assert.deepEqual(shownItems(s).pallet.pose, [5, 1, 0]);
});

test("the run's time left is shown, and past it that the job under way is still finished", () => {
  assert.equal(leftText(base()), ""); // a vehicle that does not say
  assert.equal(leftText(base({ run_left_s: 2530 })), "운영 시간이 42분 남았습니다");
  assert.equal(leftText(base({ run_left_s: 30 })), "운영 시간이 1분도 남지 않았습니다");
  const last = { run_left_s: 0, mission: { status: "running", phase: "transport" } };
  assert.match(leftText(base({ ...last, transport_mode: "full" })), /이 작업을 끝까지 한 뒤 꺼집니다/);
  assert.match(leftText(base({ ...last, transport_mode: "s10" })), /꺼지고 있습니다/); // ends at its time
  assert.match(leftText(base({ run_left_s: 0 })), /꺼지고 있습니다/);
});

test("a mission's own clean end is released by the next start; anything else asks for it", () => {
  const latched = (more) => base({ mode: "STOPPED", permit: { state: "LATCHED", reason: "mission_end:complete", ...more } });
  assert.equal(step(latched({ start_rearms: true })).key, "camera");
  assert.equal(step(latched({ start_rearms: true }), { skipCamera: 4 }).key, "start");
  assert.equal(step(latched({ start_rearms: false })).key, "rearm");
  assert.equal(shownMode(latched({ start_rearms: true })), "PAUSED"); // no red stop where nothing is wrong
  assert.equal(shownMode(latched({ start_rearms: false })), "STOPPED");
  assert.equal(step(latched({})).key, "rearm"); // a vehicle that does not say
  const map = { pose: null, site_map: null };
  assert.equal(displayState({ ...latched({ start_rearms: true }), map }).mode_text, "대기");
  assert.equal(displayState({ ...latched({}), map }).mode_text, "정지됨");
});

test("a support is on the map with a mark of its own, and the placed item's is drawn under it", () => {
  const s = base();
  Object.assign(s.placement, { stands: [{ id: "support-1", pose: [5, 4, 0], depth_m: 0.5, width_m: 0.6, surface_m: 0.1 }],
    drop_height: { chosen_m: 0.1, max_m: 0.162 }, support_size: { pallet: [0.4, 0.3], drop: [0.5, 0.6] } });
  const [x, y] = standMark(view, W, H, s.placement.stands[0]);
  near([x, y], [P(4.75, 4.3).x, P(4.75, 4.3).y]);
  assert.deepEqual(markHit(view, W, H, s, x + 3, y), { item: "support", id: "support-1" });
  const far = { ...view, scale: 30 }; // the two marks overlap: the nearer is meant
  s.placement.stands[0] = { ...s.placement.stands[0], depth_m: size.depth_m, width_m: size.width_m };
  s.placement.put_down = [{ id: "P1-2", pose: [5, 4, 0], under: null }];
  assert.deepEqual(markHit(far, W, H, s, ...standMark(far, W, H, s.placement.stands[0])), { item: "support", id: "support-1" });
  assert.deepEqual(markHit(far, W, H, s, ...putMark(far, W, H, [5, 4, 0], size)), { item: "pallet", id: "P1-2" });
  const under = supportUnder(s, "drop", [6, 1, 0]);
  near([under.pose[0] - 0.25], [6 - size.depth_m / 2]); // the front edges in line
  assert.equal(supportUnder(s, "pallet", [4, 3, 0]), null); // on the floor
  s.placement.drop_height = { chosen_m: 0, max_m: 0.162 };
  assert.equal(supportUnder(s, "drop", [6, 1, 0]), null);
});

test("what was put down before is on the map with a mark that takes it off, unless something is placed over it", () => {
  const s = base();
  s.placement.put_down = [{ id: "P1-2", pose: [5, 4, Math.PI / 2], under: null }, { id: "P1-3", pose: [6, 1, 0], under: "drop" }];
  assert.deepEqual(putDown(s).map((p) => p.id), ["P1-2"]);
  const [x, y] = putMark(view, W, H, [5, 4, Math.PI / 2], size);
  near([x, y], [P(5.15, 4.2).x, P(5.15, 4.2).y]);
  assert.deepEqual(markHit(view, W, H, s, x + 5, y - 5), { item: "pallet", id: "P1-2" });
  assert.equal(markHit(view, W, H, s, P(5, 4).x, P(5, 4).y), null);
  assert.match(step(s).text, /^내려놓을 자리에 지난번에 내려놓은 팔레트가 있습니다/); // said, not asked
  s.placement.put_down.pop();
  assert.doesNotMatch(step(s).text, /지난번에 내려놓은/);
});

test("a spot that could not be judged is told of that placing only", () => {
  const s = base({ warnings: [{ kind: "placement_check_failed", rev: 4, detail: "died" }] });
  assert.equal(runWarningRows(s).length, 1);
  s.placement.rev = 5;
  assert.equal(runWarningRows(s).length, 0);
});

test("a live search after a failed plan is said on the card, the panel being folded", () => {
  // Codex PR-1027 round 1 P3: mock day 30125 stood minutes with the card saying only that it was on its way
  const running = (more) => base({ mission: { status: "running", mission_id: "m2", phase: "transport" }, warnings: [], ...more });
  assert.equal(step(running()).text, "");
  const s = step(running({ live_search: { phase: "transport", failed: 2, since_s: 61.2 } }));
  assert.equal(s.tone, "ask");
  assert.match(s.text, /내려놓을 자리로 가는 길을 찾는 중 · 61초째 · 차는 서 있습니다 · 오래 걸리면 작업을 멈추고/);
});

test("an approach that backs up says so on the card itself, for its own mission and only on the approach", () => {
  const reverse = { reverse_m: 0.86, reverse_after_m: 0, starts_after_s: 5 };
  const at = (phase, view) => base({ mission: { status: "running", mission_id: "m2", phase }, warnings: [], // the list keeps eight
    case_a_view: { mission_id: "m2", replanned_since: false, reverse, ...view } });
  const s = step(at("approach", {}));
  assert.match(s.text, /먼저 0\.86 m 후진.*뒤쪽을 비우세요.*5초 뒤 출발/);
  assert.equal(s.tone, "ask");
  assert.deepEqual(s.buttons, []); // told, nothing asked
  assert.equal(step(at("insert", {})).text, "");
  for (const view of [{ mission_id: "m1" }, { reverse: null }, { replanned_since: true }]) assert.equal(step(at("approach", view)).text, "");
  // the full panel keeps it too once the warning has been pushed out of the list, and says it once while it is there
  assert.equal(runWarningRows(at("approach", {})).filter((r) => r.text.includes("후진")).length, 1);
  const listed = { ...at("approach", {}), warnings: [{ kind: "case_a_path", mission_id: "m2", reasons: ["case_a:approach_reverse"], ...reverse }] };
  assert.equal(runWarningRows(listed).filter((r) => r.text.includes("후진")).length, 1);
});

test("refused for no room to back off, the page says how much room is missing and how far to push the truck", () => {
  const near = (reason, more) => step(base({ mode: "STOPPED", permit: { state: "LATCHED", reason }, ...more }));
  const why = "exception:RealRequireFailed:case_a:approach_reverse_in_d5_lead";
  const got = near(why, { case_a_no_room: { need_m: 0.86, push_m: 0.65 } });
  assert.equal(got.key, "rearm");
  assert.match(got.title, /물러날 자리가 모자랍니다/);
  assert.match(got.text, /차 뒤로 약 0\.9 m.*0\.7 m 쯤 뒤로 민 뒤 정지를 풀고 \[시작\]/);
  assert.match(near(why).text, /2 m 쯤 뒤로 민 뒤/); // a vehicle that does not tell the numbers
  const behind = near(why, { case_a_no_room: { need_m: 0.86, push_m: 0.65, pallets: ["P1-2"] } });
  assert.match(behind.text, /내려놓은 팔레트가 물러날 길을 막고 있습니다.*× 를 누르/);
  assert.doesNotMatch(behind.text, /뒤로 민/); // not into that pallet
  assert.doesNotMatch(near("stop", { case_a_no_room: { need_m: 0.86, push_m: 0.65 } }).text, /뒤로 민/);
});

test("a drop whose way in was hard to find is a warning with one easier move, never a refusal", () => {
  // mock day 30125: the screen took (5.4, -1.5) after minutes of search, the live plan never found it
  const s = base();
  const plain = step(s);
  s.placement.check.hard_route = true;
  const line = checkLine(s);
  assert.equal(line.tone, "warn");
  assert.match(line.text, /갈 수 있습니다 · 길이 좁아 출발 뒤 길 찾기가 몇 분 늦거나 못 갈 수 있습니다 · 벽·선반에서 1 m 넘게 띄우면/);
  assert.deepEqual([step(s).key, step(s).tone, step(s).buttons], [plain.key, plain.tone, plain.buttons]); // told, not blocked
  s.placement.check.easier = [-0.8, 0];
  assert.match(checkLine(s).text, /내려놓을 자리를 왼쪽으로 80 cm 옮기면 빨리 찾습니다/);
  assert.doesNotMatch(checkLine(s).text, /1 m 넘게 띄우면/); // the move says it
  s.placement.check.unconfirmed = true; // the check stopped at the second step: not said to be reachable
  assert.equal(checkLine(s).tone, "warn");
  assert.match(checkLine(s).text, /끝까지 찾지 않았습니다 · 갈 수 있는지 확인하지 못했고.*왼쪽으로 80 cm 옮기기를 권합니다/);
  assert.doesNotMatch(checkLine(s).text, /^갈 수 있습니다/);
  delete s.placement.check.easier;
  assert.match(checkLine(s).text, /벽·선반에서 1 m 넘게 띄우기를 권합니다/);
  assert.deepEqual([step(s).key, step(s).tone, step(s).buttons], [plain.key, plain.tone, plain.buttons]); // still the operator's
  s.placement.check.too_close = true; // by the camera: the way to the drop is still not known (Codex PR-1027 round 3 P2)
  assert.equal(checkLine(s, { direct: false }).tone, "warn");
  assert.match(checkLine(s, { direct: false }).text, /확인하지 못했고.*카메라 없이 바로 들어가기에는 너무 가깝습니다/);
  assert.equal(checkLine(s).tone, "bad"); // straight in: the refusal of its own goes first
  delete s.placement.check.unconfirmed;
  assert.equal(checkLine(s, { direct: false }).tone, "warn");
  assert.equal(checkLine(s).tone, "bad");
});

test("a pallet too close to drive straight in is told where the camera has no part, not before", () => {
  const s = base();
  s.placement.check.too_close = true;
  assert.equal(checkLine(s, { direct: false }).tone, "ok");
  assert.match(checkLine(s, { direct: false }).text, /카메라 없이 바로 들어가기에는 너무 가깝습니다/);
  assert.equal(step(s).key, "camera"); // the camera's way goes up to the pallet's front first
  assert.notEqual(step(s).tone, "bad");
  const direct = step(s, { skipCamera: 4 });
  assert.deepEqual([direct.key, direct.tone, direct.title], ["start", "bad", "차와 팔레트 사이를 벌리세요"]);
  assert.match(direct.text, /차에서 너무 가까워 바로 들어갈 수 없습니다/);
  assert.ok(direct.buttons.some((b) => b.do === "start" && !b.off)); // told, not blocked
  delete s.recognition; // no camera on this run
  assert.equal(step(s).tone, "bad");
  assert.equal(checkLine(s).tone, "bad");
  s.placement.check.pallets = ["P1-3"]; // the way back is another pallet's: the truck is not sent back
  assert.match(checkLine(s).text, /내려놓은 팔레트가 물러날 길을 막고 있습니다/);
  assert.doesNotMatch(checkLine(s).text, /차를 뒤로 빼/);
  delete s.placement.check.pallets;
  s.placement.put_down = [{ id: "P1-2", pose: [6, 1, 0], under: "drop" }]; // still where this one goes: said as well
  assert.match(step(s).text, /너무 가까워.*지난번에 내려놓은 팔레트가 있습니다/);
});

test("a long search says how long, as the vehicle counts it, and what helps", () => {
  const s = base();
  const said = (for_s) => { s.placement.check = { rev: 4, state: "checking", for_s }; return checkLine(s).text; };
  assert.equal(said(undefined), "놓은 자리를 확인하고 있습니다");
  assert.equal(said(1), "놓은 자리를 확인하고 있습니다");
  for (const t of [8, 59]) assert.equal(said(t), `길을 찾고 있습니다 · 보통 30초 안에 찾습니다 · ${t}초째`);
  assert.match(said(60), /^아직 길을 못 찾았습니다 · 60초째 찾고 있습니다 · 다른 자리를 찍어도 됩니다 · .*더 띄우면/); // still looking
});

test("an open field recovery is the one next thing, its button named and bound to that recovery", () => {
  const s = base({ field_recovery: 1 });
  const at = step(s);
  assert.equal(at.key, "recovery");
  assert.deepEqual(at.buttons.map((b) => [b.do, b.label]), [["recovery", "현장 복구 완료"]]);
  assert.match(at.text, /처음 켰을 때/);
  assert.equal(step({ ...s, mode: "STOPPED" }).key, "recovery");
  assert.equal(step(s, { mine: false }).key, "lease");
  assert.notEqual(step(base({ field_recovery: null })).key, "recovery");
  const gens = { lease_id: "l", control_gen: 1 };
  assert.notEqual(pressKey("recovery", s, gens, null), pressKey("recovery", { ...s, field_recovery: 2 }, gens, null));
});

test("a lift without its encoder shows an estimated height, and on a raised pick why it may miss", () => {
  const e = { height_m: 0.081, error_m: 0.012, lost: false, uncertain: false, duty_differs: false, raised: null };
  assert.equal(liftEstimateText(e), "높이 추정 약 8.1 cm(구동 시간) · 오차 ±1.2 cm");
  assert.equal(liftEstimateText(null), "");
  assert.match(liftEstimateText({ ...e, lost: true }), /마지막으로 잰 높이/);
  assert.match(liftEstimateText({ ...e, raised: { error_m: 0.03, room_m: 0.01 } }), /3\.0 cm 가 구멍 여유 1\.0 cm 보다/);
  assert.match(liftEstimateText({ ...e, raised: { error_m: 0.01, room_m: 0.02 } }), /어긋날 수 있습니다/);
  assert.deepEqual(runWarningRows(base({ warnings: [], lift_estimate: e })).map((r) => r.key), ["lift_estimate"]);
  assert.deepEqual(runWarningRows(base({ warnings: [] })), []);
  const [row] = preconditionRows({ preconditions: { warned: [{ precondition: "C11", file: "record", key: "lift_by_time" }] } });
  assert.match(row.text, /C11 승강 엔코더 없음/);
});

test("an operating run without a steering table says why on the preconditions row", () => {
  for (const [key, want] of [["absent", /표가 없음/], ["unreadable", /읽지 못함/], ["rigid", /유격 없음/]]) {
    const [row] = preconditionRows({ preconditions: { warned: [{ precondition: "C12", file: "steer_link", key }] } });
    assert.equal(row.cls, "warn");
    assert.match(row.text, want);
    assert.match(row.text, /보정 없이 조향/);
  }
});

test("the relocalize card says the truck is still finding its place, and asks for the press once it can be taken", () => {
  const card = (ready) => step(base({ relocalize_generation: 2, standing: true, ...(ready === undefined ? {} : { relocalize_ready: ready }) }));
  assert.deepEqual([card(false).title, card(false).text, card(false).tone], ["위치를 잡는 중입니다", "차를 세워 두고 잠시 뒤 누르세요", ""]);
  for (const ready of [true, null, undefined]) assert.equal(card(ready).title, "차의 위치를 다시 확인해 주세요"); // an older truck sends none
});

test("the next place after a finished run says it finished, also once the truck is idle again (mock day 29797)", () => {
  const ask = (mission) => step(base({ mission, placement: { ...base().placement, pallet: null } }));
  assert.equal(ask({ phase: "complete", status: "idle", end_reason: "complete" }).key, "place_pallet");
  for (const status of ["done", "idle"]) assert.match(ask({ phase: "complete", status, end_reason: "complete" }).text, /^지난 작업을 마쳤습니다/);
  assert.match(ask({ phase: "transport", status: "idle", end_reason: "cancelled" }).text, /^지난 작업이 중간에 끝났습니다/);
  // a run stopped on its way keeps the end of the one before it
  assert.match(ask({ phase: "return_home", status: "idle", end_reason: "complete" }).text, /^지난 작업이 중간에 끝났습니다/);
  assert.doesNotMatch(ask({ phase: "idle", status: "idle", end_reason: null }).text, /지난 작업/);
});

test("a pallet put down on a support: what to look at, and the forks stepped when their height is estimated", () => {
  const asked = (operator_request) => step({ ...base(), mission: { status: "running", phase: "lower" }, operator_request });
  const settled = asked({ kind: "settled", serial: 3, drop_surface_m: 0.1, lift_steps: false });
  assert.match(settled.text, /받침에 닿고, 포크와 팔레트 사이가 벌어졌는지/);
  assert.deepEqual(settled.buttons.map((b) => b.do), ["confirm", "reject"]);
  assert.deepEqual(asked({ kind: "settled", serial: 3, drop_surface_m: 0.1, lift_steps: true }).buttons.map((b) => b.do), ["confirm", "lift_down", "lift_up", "reject"]);
  assert.match(asked({ kind: "settled", serial: 3 }).text, /바닥에 완전히 닿았는지/);
  assert.match(asked({ kind: "withdrawn", serial: 4, drop_surface_m: 0.1, tips_over: true }).text, /아직 받침 위에/);
  assert.doesNotMatch(asked({ kind: "withdrawn", serial: 4, drop_surface_m: 0.1, tips_over: false }).text, /아직 받침 위에/);
  assert.match(asked({ kind: "overhang", serial: 5, overhang_m: 0.084 }).text, /받침 밖으로 8 cm/);
  assert.match(asked({ kind: "lifted", serial: 2, pick_surface_m: 0, drop_room_m: 0.035 }).text, /3\.5 cm 만 남습니다/);
});

test("the vehicle's own relook is named on the card: the start lines include it, and the waiting move is told", () => {
  const s = base({ b_confirm: { pallet_id: "P1", register_serial: 2, key: "k", relook: true } });
  const lines = startLines(s, { stage: "B", pallet: "P1" });
  assert.equal(lines.length, 7);
  assert.match(lines.at(-1), /스스로 세 번까지 곧게/);
  assert.equal(startLines(base(), { stage: "B", pallet: "P1" }).length, 6);
  const w = step({ ...s, recognition_handoff: { pallet_id: "P1" }, c_relook: { state: "waiting", step_m: -0.1, moves: 0, wait_s: 5 } });
  assert.equal(w.key, "relook");
  assert.match(w.text, /뒤로 10 cm/);
  assert.match(w.text, /정지/);
  assert.notEqual(step({ ...s, c_relook: { state: "person", why: "spent" } }).key, "relook");
});

test("the waiting relook comes ahead of the B latch's rearm card and of a placement edit", () => {
  const s = base({ mode: "STOPPED", permit: { state: "LATCHED" }, recognition_handoff: { pallet_id: "P1" },
    c_relook: { state: "waiting", step_m: 0.1, moves: 0, wait_s: 5 } });
  assert.equal(step(s).key, "relook");
  assert.equal(step(s, { arm: "pallet" }).key, "relook");
  assert.match(step(s).text, /앞으로 10 cm/);
});

// docs/plans/2026-12-25-one-press-camera.md
const mapReg = (over = {}) => {
  const s = base({ b_confirm: { pallet_id: "P1", register_serial: 2, key: "k", relook: true, goes_on: true }, preconditions: { load: {} },
    operator_start_binding: null });
  s.recognition.registration = { candidate_id: "M1", stage: "B", valid: true, targets_revision: 3, register_serial: 2, from_map: true, ...over };
  return s;
};

test("a pallet placed on the map starts with one press, the camera and the rest named under it", () => {
  const st = step(mapReg());
  assert.deepEqual([st.key, st.buttons.map((b) => [b.do, b.label])], ["start", [["start", "시작"]]]);
  const reg = { session_epoch: 7, pallet: "P1", revision: 3, serial: 2, stage: "B" };
  assert.deepEqual(startFields(reg, mapReg()), { pallet_id: "P1", targets_revision: 3, register_serial: 2, still_serial: 1, b_key: "k", relook: true, goes_on: true });
});

test("its registration ended with the stand: the same card waits, no other press", () => {
  const st = step(mapReg({ valid: false, why: "stop_changed" }));
  assert.deepEqual([st.key, st.buttons[0].off], ["start", true]);
});

test("not read, the reason and one press that looks again and goes on", () => {
  const s = mapReg();
  s.recognition_handoff = { pallet_id: "P1" };
  s.c_relook = { goes_on: true, state: "observing", moves: 0 };
  assert.equal(step(s).key, "relook");
  s.c_relook = { goes_on: true, state: "person", why: "opening_blocked", moves: 1 };
  const st = step(s);
  assert.deepEqual([st.key, st.buttons.map((b) => b.do)], ["look_again", ["go_on", "skip_camera"]]);
  assert.match(st.text, /포크 구멍이 막혀 있습니다/);
});

test("out of line: it says it comes up again, and in the end by how much", () => {
  const lines = [{ why: "gap", side_m: -0.052, yaw_deg: 3.02, gap_m: -0.011 }];
  const s = mapReg();
  s.recognition_handoff = { pallet_id: "P1" };
  s.c_relook = { goes_on: true, state: "going", step: "way", why: "not_in_line", lines, moves: 0 };
  assert.equal(relookLine(s), "팔레트와 반듯하게 서려고 다시 다가가는 중 · 1번째 (옆 5 cm, 3° 어긋남)");
  s.c_relook = { goes_on: true, state: "going", step: "way", why: "cusp_off_tolerance", moves: 0 };
  assert.equal(relookLine(s), "가던 길에서 멈춰 길을 다시 정하는 중");
  for (const state of ["moved", "going"]) {
    s.c_relook = { goes_on: true, state, step: "way", why: "blade_way_blocked", moves: 0 };
    assert.match(relookLine(s), /물건이 보여 물러났다가 다시 읽는 중/);
  }
  for (const state of ["moved", "going"]) {
    s.c_relook = { goes_on: true, state, step: "way", why: "insert_aside", aside: 1, moves: 0 };
    assert.match(relookLine(s), /다리에 닿을 것 같아, 물러났다가 다시 줄을 맞추는 중/);
  }
  for (const state of ["moved", "going"]) {
    s.c_relook = { goes_on: true, state, step: "way", why: "prepare:known:approach:invalid_start", no_way: 1, moves: 0 };
    assert.match(relookLine(s), /들어가는 길이 없어, 자리를 옮겨 다시 읽는 중/);
  }
  for (const state of ["moved", "going"]) {
    s.c_relook = { goes_on: true, state, step: "way", why: "not_read_back", moves: 0 };
    assert.match(relookLine(s), /물러난 자리에서는 팔레트가 안 읽혀, 다시 다가가서 보는 중/);
  }
  s.c_relook = { goes_on: true, state: "waiting", step_m: -0.13, wait_s: 0, why: "not_in_line", lines, moves: 0 };
  assert.match(relookLine(s), /반듯하게 서려고 뒤로 물러나는 중/);
  for (const goes_on of [true, false]) {
    s.c_relook = { state: "observing", goes_on, shut: "opening_blocked", shut_s: 7.4 };
    assert.match(relookLine(s), /무엇이 있어 비켜나기를 기다리며 다시 보는 중 · 7초째/);
  }
  s.c_relook = { goes_on: true, state: "person", why: "prepare:known:approach:invalid_start", moves: 0 };
  assert.match(goesOnWhy(s), /너무 가까워/);
  for (const why of ["prepare:known:insert:straight_collision", "prepare:known:blocked_by_pallet:P2:approach:no_path_now"]) {
    s.c_relook.why = why;
    assert.match(goesOnWhy(s), /들어가는 길이 막혀 있습니다/);
  }
  s.c_relook.why = "blade_way_blocked";
  assert.match(goesOnWhy(s), /포크가 지나갈 자리에 물건이 보입니다/);
  s.c_relook.why = "real:first_byte:rec_write:stop_changed";
  assert.match(goesOnWhy(s), /스스로 멈췄습니다/);
  s.c_relook = { goes_on: true, state: "person", why: "not_in_line", lines, moves: 0 };
  assert.match(step(s).text, /다시 다가가도 팔레트와 반듯하게 서지 못했습니다 \(옆 5 cm, 3° 어긋남\)/);
});

test("without the camera is said to the vehicle with the place", () => {
  assert.equal(placeFields(base(), "pallet", [1, 2, 0], { camera: false }).camera, false);
  const s = base();
  s.placement.pallet.no_camera = true;
  assert.equal(step(s).key, "start");
});

test("a run whose camera did not come up goes from the map's spot only when told to", () => {
  const s = base();
  s.recognition = null;
  s.placement.camera_missing = true;
  assert.deepEqual([step(s).key, step(s).buttons.map((b) => b.do)], ["camera_missing", ["skip_camera"]]);
  s.placement.camera_missing = false;
  assert.equal(step(s).key, "start");
});
