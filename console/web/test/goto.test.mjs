import { test } from "node:test";
import assert from "node:assert/strict";
import { candidateHit, gotoActions, gotoCard, gotoDrawing, gotoDriving, gotoOf, gotoPose, linkChip, pickAgain, pickFromGesture, pickOpen, pickValid, placeMode, placeNumbers, reasonText, STATE_LATE_MS, WARNING_TEXT, WATCH_MS } from "../js/goto.js";

const LOC = { status: "accepted", pose: [0, 0, 0], in_zone: true, reason: null, seed: "start" };
const view = (over = {}) => ({ map_id: "m", zone: [-4, 6, -4, 4], child: true, localize: LOC, snap: null, status: null,
  ended: null, goal: null, ready: true, handoff_ok: false, ...over });
const goal = (over = {}) => ({ goal_id: "g1", goal: [3.6, -1.2], yaw: null, confirmed: false, handed: false, ...over });
const snap = (over = {}) => ({ goal_id: "g1", pose: [3.6, -1.2, 0.3], moved_m: 0, reason: "as_clicked", confirm: false,
  path: [[0, 0], [2, -1], [3.6, -1.2]], ...over });
const kinds = (c) => c.buttons.map((b) => [b.kind, b.enabled]);

test("the plan's rates: watch every 0.25 s, a state older than 1 s is late", () => {
  assert.equal(WATCH_MS, 250);
  assert.equal(STATE_LATE_MS, 1000);
});

test("a session without a drive map shows no card", () => {
  assert.equal(gotoOf({}), null);
  assert.equal(gotoCard(null).visible, false);
});

test("the link chip: gone, no state yet, fresh, late", () => {
  assert.deepEqual(linkChip({ up: false }), ["crit", "차와 끊김"]);
  assert.equal(linkChip({ up: true })[0], "warn");
  assert.deepEqual(linkChip({ up: true, lastStateAtMs: 1000, nowMs: 1100 }), ["ok", "차와 연결됨 · 상태 0.1 s 전"]);
  assert.equal(linkChip({ up: true, lastStateAtMs: 1000, nowMs: 2000 })[0], "ok"); // at 1 s: still fresh
  assert.equal(linkChip({ up: true, lastStateAtMs: 1000, nowMs: 2001 })[0], "crit");
});

test("a click picks the spot with no heading, a drag sets the heading it points", () => {
  const v = { fitted: true, scale: 100, cx: 0, cy: 0 };
  const click = pickFromGesture(v, 400, 300, { x: 300, y: 150 }, { x: 304, y: 152 });
  assert.equal(click.yaw, null);
  assert.ok(Math.abs(click.xy[0] - 1) < 1e-9 && Math.abs(click.xy[1]) < 1e-9);
  const up = pickFromGesture(v, 400, 300, { x: 300, y: 150 }, { x: 300, y: 100 }); // dragged up the screen = +y
  assert.ok(Math.abs(up.yaw - Math.PI / 2) < 1e-9);
  assert.equal(pickFromGesture({ fitted: false }, 400, 300, { x: 0, y: 0 }, { x: 0, y: 0 }), null);
});

test("[이동] waits for the localization, the zone, a picked spot and the lease", () => {
  const pick = { xy: [3.6, -1.2], yaw: null };
  assert.deepEqual(kinds(gotoCard(view(), { hasLease: true, pick })), [["go", true]]);
  assert.deepEqual(kinds(gotoCard(view(), { hasLease: true })), [["go", false]]);
  assert.deepEqual(kinds(gotoCard(view(), { hasLease: false, pick })), [["go", false]]);
  const lost = gotoCard(view({ ready: false, localize: null }), { hasLease: true, pick });
  assert.deepEqual(kinds(lost), [["go", false]]);
  assert.equal(lost.top, reasonText("not_localized"));
  const out = gotoCard(view({ ready: false, localize: { ...LOC, in_zone: false } }), { hasLease: true, pick });
  assert.equal(out.top, reasonText("out_of_zone"));
  const wheels = gotoCard(view({ ready: false, wheels_ok: false }), { hasLease: true, pick });
  assert.equal(wheels.top, reasonText("wheels_unobserved")); // the strict permit gives no speed before both MTs
  assert.deepEqual(kinds(wheels), [["go", false]]);
});

test("a goal set: finding the spot, then [취소] only", () => {
  const c = gotoCard(view({ goal: goal() }), { hasLease: true, sent: "g1" });
  assert.equal(c.chip[1], "갈 자리 찾는 중");
  assert.deepEqual(kinds(c), [["cancel", true]]);
});

test("a snap moved more than 0.5 m asks the second press; a failed snap says why and lets a new spot go", () => {
  const moved = gotoCard(view({ goal: goal(), snap: snap({ moved_m: 0.8, confirm: true }) }), { hasLease: true, sent: "g1" });
  assert.deepEqual(kinds(moved), [["confirm", true], ["cancel", true]]);
  assert.match(moved.lines[0], /80 cm/);
  const other = gotoCard(view({ goal: goal(), snap: snap({ moved_m: 0.8, confirm: true }) }), { hasLease: true, sent: "g0" });
  assert.equal(other.buttons[0].enabled, false); // only the page that set it confirms it
  const none = gotoCard(view({ goal: goal(), snap: snap({ pose: null, reason: "no_path", path: null }) }),
    { hasLease: true, sent: "g1", pick: { xy: [1, 1], yaw: null } });
  assert.equal(none.top, reasonText("no_path"));
  assert.deepEqual(kinds(none), [["go", true], ["cancel", true]]);
});

test("driving: the phase, the remaining distance, the steering estimate warning", () => {
  const st = { phase: "driving", remaining_m: 2.345, reason: null, path: [[0, 0], [1, 1]], pose: [1, 1, 0], error_m: null,
    warning: "steer_estimate" };
  const c = gotoCard(view({ goal: goal({ handed: true }), snap: snap(), status: st }), { sent: "g1" });
  assert.equal(c.chip[1], "가는 중");
  assert.deepEqual(c.lines, ["남은 거리 2.35 m"]);
  assert.match(c.warning, /측정한 범위/);
  assert.deepEqual(kinds(c), [["cancel", true]]);
});

test("the end: arrived with the remaining distance, a stop with its reason on top", () => {
  const ok = gotoCard(view({ ended: { goal_id: "g1", end: "arrived", reason: null, error_m: 0.066 } }), { hasLease: true });
  assert.deepEqual(ok.chip, ["ok", "도착"]);
  assert.equal(ok.top, null);
  assert.match(ok.lines[0], /7 cm/);
  const stop = gotoCard(view({ ended: { goal_id: "g1", end: "stopped", reason: "goto_watch_lost", error_m: null } }));
  assert.equal(stop.top, reasonText("goto_watch_lost"));
  const failed = gotoCard(view({ ready: false, ended: { goal_id: "g1", end: "failed", reason: "lost", error_m: null } }));
  assert.equal(failed.chip[0], "crit");
  assert.equal(failed.top, reasonText("lost"));
  assert.match(reasonText("something_new"), /모르는 이유.*something_new/); // an unknown code stays readable
});

test("the page's own steps: release once allowed, watch while live, take the lease back after its goal ended", () => {
  const ready = view({ goal: goal(), snap: snap(), handoff_ok: true });
  assert.deepEqual(gotoActions(ready, { hasLease: true, sent: "g1" }), { watch: true, release: true, reclaim: false });
  assert.equal(gotoActions(ready, { hasLease: true, sent: "g1", done: { released: "g1" } }).release, false);
  assert.equal(gotoActions(ready, { hasLease: true, sent: "g0" }).release, false); // not this page's goal
  assert.equal(gotoActions(view({ goal: goal(), snap: snap() }), { hasLease: true, sent: "g1" }).release, false);
  const handed = view({ goal: goal({ handed: true }), handoff_ok: false });
  assert.deepEqual(gotoActions(handed, { hasLease: false, sent: "g1", done: { released: "g1" } }),
    { watch: true, release: false, reclaim: false });
  const ended = view({ ended: { goal_id: "g1", end: "arrived", reason: null, error_m: 0.05 } });
  assert.deepEqual(gotoActions(ended, { hasLease: false, sent: "g1", done: { released: "g1" } }),
    { watch: false, release: false, reclaim: true });
  assert.equal(gotoActions(ended, { hasLease: false, sent: "g1", done: { released: "g1", reclaimed: "g1" } }).reclaim, false);
  assert.equal(gotoActions(ended, { hasLease: false, sent: "g1" }).reclaim, false); // never handed: nothing to take back
});

test("the drawing: the pick before a goal, the clicked spot and the snapped one, the driving path over the snap's", () => {
  const pick = { xy: [1, 2], yaw: null };
  assert.deepEqual(gotoDrawing(view(), pick).pick, pick);
  const moved = gotoDrawing(view({ goal: goal(), snap: snap({ moved_m: 0.4 }) }), pick);
  assert.equal(moved.pick, null);
  assert.deepEqual(moved.clicked, { xy: [3.6, -1.2], yaw: null });
  assert.equal(moved.moved, true);
  assert.equal(moved.path.length, 3);
  const st = { phase: "driving", remaining_m: 1.2, path: [[0, 0], [9, 9]] };
  const driving = gotoDrawing(view({ goal: goal({ handed: true }), snap: snap(), status: st }), null);
  assert.deepEqual(driving.path, [[0, 0], [9, 9]]);
  assert.equal(driving.remaining, 1.2);
  assert.deepEqual(driving.zone, [-4, 6, -4, 4]);
});

// Codex E r2 P1-3 / P1-4 / P2-10
test("a spot is picked only with no goal or after a snap found no way, and only for its session and map", () => {
  const g = { map_id: "A", goal: null, snap: null };
  assert.equal(pickOpen(g), true);
  const goal = { goal_id: "g1", goal: [1, 0], yaw: null, confirmed: false, handed: false };
  assert.equal(pickOpen({ ...g, goal }), false); // looking for the way
  assert.equal(pickOpen({ ...g, goal, snap: { goal_id: "g1", pose: null, reason: "no_path" } }), true);
  assert.equal(pickOpen({ ...g, goal, snap: { goal_id: "g1", pose: [1, 0, 0] } }), false);
  assert.equal(pickOpen({ ...g, goal: { ...goal, handed: true }, snap: { goal_id: "g1", pose: null } }), false);
  assert.equal(pickOpen(null), false);
  const pick = { xy: [1, 0], yaw: null, epoch: 7, mapId: "A" };
  assert.equal(pickValid(pick, { epoch: 7, mapId: "A", mapShown: true }), true);
  assert.equal(pickValid(pick, { epoch: 8, mapId: "A", mapShown: true }), false); // a new session
  assert.equal(pickValid(pick, { epoch: 7, mapId: "B", mapShown: true }), false); // another map
  assert.equal(pickValid(pick, { epoch: 7, mapId: "A", mapShown: false }), false); // the odometry frame drawn
  const failed = { ...g, goal, snap: { goal_id: "g1", pose: null, reason: "no_path" } };
  assert.deepEqual(gotoDrawing(failed, pick).pick, pick);
  const c = gotoCard({ ...failed, ready: true, child: true, wheels_ok: true, localize: { status: "accepted", in_zone: true } },
                     { hasLease: true, pick, sent: "g1" });
  assert.ok(c.buttons.find((b) => b.kind === "go").enabled);
});

test("the truck is drawn where the goto client placed it: driving belief, else its accepted look, else nothing", () => {
  const goal = { goal_id: "g1", goal: [1, 0], yaw: null, confirmed: true, handed: true };
  assert.deepEqual(gotoPose({ goal, status: { goal_id: "g1", pose: [1, 2, 0.1] }, localize: { status: "accepted", pose: [0, 0, 0] } }),
                   [1, 2, 0.1]);
  assert.deepEqual(gotoPose({ goal: null, localize: { status: "accepted", pose: [0.5, 0, 0] } }), [0.5, 0, 0]);
  assert.equal(gotoPose({ goal: null, localize: { status: "lost", pose: null } }), null);
  assert.equal(gotoPose({ goal: null, localize: null }), null);
  // an old goal's status is not this goal's pose
  assert.deepEqual(gotoPose({ goal, status: { goal_id: "g0", pose: [9, 9, 0] }, localize: { status: "accepted", pose: [0, 0, 0] } }),
                   [0, 0, 0]);
});

test("a drive session draws its map whatever frame the bridge's odometry placement is in (Codex E r3 P2-5)", async () => {
  const { driveSiteMap } = await import("../js/sitemap.js");
  const site = { mapId: "A", bitmap: {} };
  const st = { site_map: { map_id: "A" }, goto: { map_id: "A" }, view: { frame: "odom" }, pose: { frame: "odom" } };
  assert.deepEqual(driveSiteMap(st, site, null), { decl: st.site_map, bitmap: site.bitmap });
  assert.equal(driveSiteMap({ ...st, goto: { map_id: "B" } }, site, null), null);
  assert.equal(driveSiteMap({ ...st, goto: undefined }, site, null), null);
  assert.equal(driveSiteMap(st, site, "off"), null);
  assert.equal(driveSiteMap(st, { mapId: "A", bitmap: null }, null), null);
});

test("an arrival held short inside the promise is shown with its warning and the distance left", () => {
  const g = { ready: true, wheels_ok: true, localize: { status: "accepted", in_zone: true },
    ended: { goal_id: "g1", end: "arrived", reason: null, error_m: 0.129, warning: "short" } };
  const c = gotoCard(g, { hasLease: true });
  assert.deepEqual(c.chip, ["warn", "약속 안에 도착"]);
  assert.equal(c.warning, WARNING_TEXT.short);
  assert.ok(c.lines.some((l) => l.includes("13 cm 남음")));
  const plain = gotoCard({ ...g, ended: { ...g.ended, warning: null, error_m: 0.06 } }, { hasLease: true });
  assert.deepEqual(plain.chip, ["ok", "도착"]);
  assert.equal(plain.warning, null);
});

test("the page's manual teleop stops only while the goto client drives the handed-over goal", () => {
  assert.equal(gotoDriving(null), false);
  assert.equal(gotoDriving({ goal: null, ready: true }), false); // no goal: the operator drives
  assert.equal(gotoDriving({ goal: { goal_id: "g", handed: false } }), false); // snapping or handing: the lease is the page's
  assert.equal(gotoDriving({ goal: { goal_id: "g", handed: true } }), true);
  assert.equal(gotoDriving({ goal: null, ended: { goal_id: "g", end: "arrived" } }), false); // ended: back to the page
});

test("a truck kept standing says which side is in the way", () => {
  const base = { goal: goal({ handed: true }), snap: snap(), status: { goal_id: "g1", phase: "driving", remaining_m: 0.4, warning: null } };
  assert.equal(gotoCard(view({ ...base, held: null }), { sent: "g1" }).top, null);
  assert.match(gotoCard(view({ ...base, held: { side: "behind", blocked: "unknown" } }), { sent: "g1" }).top, /^뒤로 출발하지 못.*모르는 칸/);
  assert.match(gotoCard(view({ ...base, held: { side: "ahead", blocked: "occupied" } }), { sent: "g1" }).top, /^앞으로 출발하지 못.*장애물.*원격조종/);
});

test("the survey fallback's cells show as a warning while the truck drives", () => {
  const st = { goal_id: "g1", phase: "driving", remaining_m: 0.4, warning: null };
  const base = { goal: goal({ handed: true }), snap: snap(), status: st };
  assert.equal(gotoCard(view(base), { sent: "g1" }).warning, null);
  const off = gotoCard(view({ ...base, permit_fallback: { free: 0, occupied: 3, refused: 0, off: "look_refused" } }), { sent: "g1" });
  assert.equal(off.warning, null);
  const on = gotoCard(view({ ...base, permit_fallback: { free: 12, occupied: 0, refused: 0, off: null } }), { sent: "g1" });
  assert.match(on.warning, /12칸을 지도 값으로/);
  assert.doesNotMatch(on.warning, /추정값/);
  const est = gotoCard(view({ ...base, permit_fallback: { free: 12, estimated: true, off: null } }), { sent: "g1" });
  assert.match(est.warning, /맞춤 오차는 추정값/); // the look's error bounds not measured: said, not refused
  const two = gotoCard(view({ ...base, permit_fallback: { free: 0, off: "ambiguous" } }), { sent: "g1" });
  assert.match(two.warning, /비슷한 자리/);
  const both = gotoCard(view({ ...base, status: { ...st, warning: "short" }, permit_fallback: { free: 12 } }), { sent: "g1" });
  assert.equal(both.warning, WARNING_TEXT.short); // the arrival's own warning first
});

test("the card says which steering table is in use, and a motor driven as it stands", () => {
  for (const v of [view({ steer_table: "수리 전 12-21" }), view({ steer_table: "수리 전 12-21", goal: goal({ handed: true }) })]) {
    assert.ok(gotoCard(v).lines.includes("조향 표: 수리 전 12-21"));
  }
  assert.ok(!gotoCard(view()).lines.some((l) => l.startsWith("조향 표")));
  assert.equal(gotoCard(view({ goal: goal({ handed: true }), status: { goal_id: "g1", phase: "driving", warning: "steer_short" } })).warning,
    WARNING_TEXT.steer_short);
});

test("a goto that unseen floor does not hold says so all the time it drives, and warns while the look is gone", () => {
  const base = { goal: goal({ handed: true }), snap: snap(), status: { goal_id: "g1", phase: "driving", remaining_m: 0.4, warning: null } };
  const note = "라이다가 못 본 곳은 막지 않습니다. 옆에서 지켜봐 주세요";
  const on = gotoCard(view({ ...base, permit_fallback: { free: 0, unseen_blocks: false, off: null } }), { sent: "g1" });
  assert.ok(on.lines.includes(note) && on.warning === null);
  const off = gotoCard(view({ ...base, permit_fallback: { free: 0, unseen_blocks: false, off: "look_refused" } }), { sent: "g1" });
  assert.ok(off.lines.includes(note));
  assert.match(off.warning, /지도의 벽으로는 서지 않습니다/);
  assert.ok(!gotoCard(view({ ...base, permit_fallback: { free: 0, unseen_blocks: true, off: null } }), { sent: "g1" }).lines.includes(note));
});

// D8: the operator shows where the truck is
const lost = (look = {}, over = {}) => view({ ready: false, place: null,
  localize: { status: "none", pose: null, in_zone: false, reason: "not_localized", candidates: [],
    look: { status: "refused", reason: "few_inliers", place_id: null, held_shown: false, moved_m: null, ...look } }, ...over });
const TWO = [[0, 0, 0], [0, 4, 0]];
const two = (over = {}) => view({ ready: false, place: null, localize: { ...LOC, candidates: TWO, look: { status: "accepted" } }, ...over });

test("the truck's place is asked only once a look failed, or while the look fits several places", () => {
  assert.equal(placeMode(null), null);
  assert.equal(placeMode(view()), null); // found normally: no extra step
  assert.equal(placeMode(view({ localize: null })), null); // the first look is still out
  assert.equal(placeMode(view({ localize: { status: "none", look: null, candidates: [] } })), null);
  assert.equal(placeMode(lost()), "show");
  assert.equal(placeMode(lost({ status: "no_scans", reason: null })), "show");
  assert.equal(placeMode(two()), "choose");
  assert.equal(placeMode(two(), { noneRight: true }), "show");
  assert.equal(placeMode(two({ goal: goal({ handed: true }) })), null);
});

test("a look that failed says why and asks for the place; the shown place is answered with where it matched or why not", () => {
  const c = gotoCard(lost(), { hasLease: true });
  assert.match(c.top, /^위치를 찾지 못했습니다\(스캔이 지도의 벽과 맞지 않습니다\).*차 앞쪽으로 끌어/);
  assert.equal(c.chip[1], "차 위치 모름");
  const place = { place_id: "p1", pose: [1, 2, 0.5], choose: false };
  assert.match(gotoCard(lost({}, { place })).top, /위치를 맞추는 중/);
  const no = gotoCard(lost({ place_id: "p1", reason: "degenerate" }, { place })).top;
  assert.match(no, /^알려준 자리에서도 위치를 찾지 못했습니다\(벽이 한쪽 방향뿐/);
  const found = (look) => gotoCard(view({ localize: { ...LOC, candidates: [], look: { status: "accepted", place_id: "p1", held_shown: true, moved_m: 0.31, ...look } } }));
  assert.equal(found({}).top, null);
  assert.ok(found({}).lines.includes("알려준 자리에서 31 cm 떨어진 곳으로 위치를 잡았습니다"));
  assert.match(found({ held_shown: false, moved_m: 3 }).warning, /알려준 자리가 아닌 곳/);
  const ended = gotoCard(lost({}, { ended: { goal_id: "g1", end: "failed", reason: "lost" } }));
  assert.match(ended.top, /위치를 찾지 못했습니다/); // what to do now on top, why the goal ended under it
  assert.ok(ended.lines.includes(reasonText("lost")));
  assert.equal(gotoCard(lost({}, { wheels_ok: false })).top, reasonText("wheels_unobserved"));
});

test("two places: [이동] asks for the truck's place first, each place is drawn and none as the truck's", () => {
  const pick = { xy: [3, 1], yaw: null };
  const c = gotoCard(two(), { hasLease: true, pick });
  assert.match(c.top, /자리가 2곳입니다/);
  assert.deepEqual(kinds(c), [["go", true], ["none-right", true]]);
  assert.match(gotoCard(two(), { hasLease: true, pick, askedGo: true }).top, /^아직 출발하지 않았습니다/);
  assert.match(gotoCard(two(), { hasLease: true, noneRight: true }).top, /차 앞쪽으로 끌어/);
  assert.match(gotoCard(two({ place: { place_id: "p", pose: TWO[1], choose: true } })).top, /맞추는 중/);
  assert.equal(gotoPose(two()), null);
  assert.deepEqual(gotoDrawing(two(), pick).candidates, TWO);
  assert.deepEqual(gotoDrawing(two(), pick).pick, pick); // kept for the next [이동]
  assert.deepEqual(gotoDrawing(view(), pick).candidates, []);
  const place = { place_id: "p1", pose: [1, 2, 0.5], choose: false };
  assert.deepEqual(gotoDrawing(lost({}, { place }), null).shown, [1, 2, 0.5]);
  assert.deepEqual(gotoDrawing(lost({}, { place }), null, { shown: [3, 3, 0] }).shown, [3, 3, 0]);
});

test("found away from the shown place: the operator can show it again, and take that back", () => {
  const g = view({ place: null, localize: { ...LOC, candidates: [], look: { status: "accepted", place_id: "p1", held_shown: false, moved_m: 3.9 } } });
  const pick = { xy: [3, 1], yaw: null };
  const c = gotoCard(g, { hasLease: true, pick });
  assert.equal(placeMode(g), null); // a press still picks where to go
  assert.match(c.warning, /알려준 자리가 아닌 곳/);
  assert.deepEqual(c.buttons.map((b) => [b.kind, b.label, b.enabled]), [["go", "이동", true], ["none-right", "차 위치 다시 알려주기", true]]);
  const again = gotoCard(g, { hasLease: true, pick, noneRight: true });
  assert.equal(placeMode(g, { noneRight: true }), "show");
  assert.match(again.top, /차 앞쪽으로 끌어/);
  assert.deepEqual(again.buttons.map((b) => [b.kind, b.label, b.enabled]), [["go", "이동", false], ["none-right", "잡힌 위치 그대로", true]]);
  // sent, and the client looks: said so, also once it dropped the place it had
  const place = { place_id: "p2", pose: [1, 2, 0], choose: false };
  assert.match(gotoCard({ ...g, place }, { noneRight: true }).top, /위치를 맞추는 중/);
  assert.match(gotoCard({ ...g, place, ready: false, localize: { ...g.localize, status: "none", pose: null } }).top, /위치를 맞추는 중/);
  assert.equal(gotoCard(two(), { hasLease: true, noneRight: true }).buttons[1].label, "표시된 자리 다시 보기");
});

test("a press on a drawn place's outline chooses it", () => {
  const v = { fitted: true, scale: 50, cx: 0, cy: 2 };
  const at = (x, y) => ({ x: 200 + 50 * x, y: 150 - 50 * (y - 2) });
  assert.equal(candidateHit(v, 400, 300, TWO, at(1.2, 4.3)), 1); // its front corner
  assert.equal(candidateHit(v, 400, 300, TWO, at(-0.3, 0.1)), 0); // a finger's width behind
  assert.equal(candidateHit(v, 400, 300, TWO, at(0, 2)), null);
  assert.equal(candidateHit(v, 400, 300, [[0, 0, 0], [0.9, 0, 0]], at(1.4, 0)), 1); // both under it: the nearer number
  assert.equal(candidateHit(v, 400, 300, [[0, 0, 0], [0.4, 0, 0]], at(1.3, 0)), 1); // on the second's number
  const facing = [[0, 0, 0], [1.12, 0, Math.PI]]; // one outline, two headings: the numbers are apart
  assert.deepEqual([candidateHit(v, 400, 300, facing, at(0.9, 0)), candidateHit(v, 400, 300, facing, at(0.22, 0))], [0, 1]);
  const nose = [[0, 0, 0], [1.8, 0, Math.PI]]; // nose to nose: the second's number moves off the first's
  assert.deepEqual(placeNumbers(nose).map((p) => p.map((q) => Math.round(q * 100) / 100)), [[0.9, 0], [1.6, 0]]);
  assert.deepEqual([candidateHit(v, 400, 300, nose, at(0.9, 0)), candidateHit(v, 400, 300, nose, at(1.6, 0))], [0, 1]);
  const three = [[0, 0, 0], [0.2, 0, 0], [1.3, 0, Math.PI]];
  placeNumbers(three).forEach(([x, y], i) => assert.equal(candidateHit(v, 400, 300, three, at(x, y)), i)); // each its own
  assert.equal(candidateHit({ fitted: false }, 400, 300, TWO, at(0, 0)), null);
});

test("the press on the map: a drag sends the truck's place, a press on a drawn one its choice, [이동] waits for it", async () => {
  const els = {};
  const el = () => ({ dataset: {}, listeners: {}, addEventListener(t, f) { this.listeners[t] = f; }, setAttribute() {} });
  const [doc, timer] = [globalThis.document, globalThis.setInterval];
  globalThis.document = { getElementById: (id) => (els[id] ??= el()), addEventListener() {} };
  globalThis.setInterval = () => 0;
  try {
    const { bindGoto } = await import("../js/goto_dom.js");
    const m = { view: { fitted: true, scale: 50, cx: 0, cy: 2 }, session: { hasLease: true, generations: { session_epoch: 1 }, state: { goto: lost() } } };
    const sent = [];
    const b = bindGoto(m, { req: (t, f) => { sent.push([t, f]); return Promise.resolve({ t: "ack" }); }, send() {}, pressStop() {},
      askLease() {}, log() {}, mapShown: () => true });
    const settle = () => new Promise((r) => { setImmediate(r); });
    const press = async (from, to, how = { cancelled: false }) => {
      assert.equal(b.pointer.down(from, 400, 300), true);
      b.pointer.move(to, 400, 300);
      b.pointer.up(to, 400, 300, how);
      await settle();
    };
    const at = (x, y) => ({ x: 200 + 50 * x, y: 150 - 50 * (y - 2) });
    await press(at(1, 3), at(1, 3)); // no drag: which way the truck faces is not known
    await press(at(1, 3), at(1, 4), { cancelled: true });
    assert.equal(sent.length, 0);
    await press(at(1, 3), at(1, 4));
    assert.equal(sent[0][0], "goto_place");
    assert.equal(sent[0][1].choose, false);
    sent[0][1].pose.forEach((v, i) => assert.ok(Math.abs(v - [1, 3 - 0.56, Math.PI / 2][i]) < 1e-9)); // pressed on its middle
    // two places: a press elsewhere still picks the spot, [이동] sends nothing, the press on a place chooses it
    m.session.state = { goto: two() };
    await press(at(3, 2), at(3, 2));
    const click = (kind) => els["goto-buttons"].listeners.click({ target: { dataset: { goto: kind } } });
    click("go");
    await settle();
    assert.equal(sent.length, 1);
    assert.match(b.top(), /^아직 출발하지 않았습니다/);
    await press(at(0.1, 4), at(0.1, 4));
    assert.deepEqual([sent[1][0], sent[1][1].pose, sent[1][1].choose], ["goto_place", TWO[1], true]);
    // none of them: a drag shows the truck's own place
    click("none-right");
    click("none-right"); // taken back: the places are drawn and chosen from again
    assert.equal(b.drawing().candidates.length, 2);
    click("none-right");
    await press(at(0, 4), at(1, 4));
    assert.equal(sent[2][1].choose, false);
    // found: the pick made before is still there and [이동] goes
    m.session.state = { goto: view() };
    click("go");
    await settle();
    assert.deepEqual([sent[3][0], sent[3][1].goal.map((v) => Math.round(v * 1e6) / 1e6)], ["goto_set", [3, 2]]);
  } finally {
    [globalThis.document, globalThis.setInterval] = [doc, timer];
  }
});

test("a goal that ended short of its spot leaves the spot picked, once and for the page that sent it", () => {
  const last = { goalId: "g1", pick: { xy: [3.6, -1.2], yaw: 0.5 } };
  const at = (end, over = {}) => view({ ended: { goal_id: "g1", end, reason: "stalled", error_m: null }, ...over });
  assert.equal(pickAgain(at("failed"), last), last.pick);
  assert.equal(pickAgain(at("stopped"), last), last.pick);
  assert.equal(pickAgain(at("arrived"), last), null);
  assert.equal(pickAgain(at("failed"), null), null); // another page's goal, or taken back already
  assert.equal(pickAgain(at("failed"), { ...last, goalId: "g0" }), null);
  assert.equal(pickAgain(at("failed", { goal: goal({ goal_id: "g2" }) }), last), null); // a new goal goes
  const c = gotoCard(at("failed"), { hasLease: true, pick: last.pick });
  assert.deepEqual(kinds(c), [["go", true]]); // one press
  assert.ok(c.lines.some((l) => l.startsWith("찍은 곳이 남아 있습니다")));
});

test("a lost truck found again says so and keeps why the last goal ended; another end keeps its reason on top", () => {
  const lost = (over) => gotoCard(view({ ended: { goal_id: "g1", end: "failed", reason: "lost", error_m: null }, ...over }));
  assert.equal(lost({ ready: false }).chip[1], "멈춤");
  assert.equal(lost({}).chip[1], "위치 다시 잡힘");
  assert.equal(lost({}).top, null);
  assert.ok(lost({}).lines.includes(`지난 이동: ${reasonText("lost")}`));
  const stalled = gotoCard(view({ ended: { goal_id: "g1", end: "failed", reason: "stalled", error_m: null } }));
  assert.deepEqual([stalled.chip[1], stalled.top], ["멈춤", reasonText("stalled")]);
});

test("the bridge's stop reads in its words with what to do, an unknown code in a sentence that keeps it", () => {
  const top = (reason, why = null) => gotoCard(view({ ended: { goal_id: "g1", end: "stopped", reason, why, error_m: null } })).top;
  assert.equal(top("speed_invalid", "속도 측정 무효"), "속도 측정 무효 · 화면 맨 위의 정지 안내대로 한 뒤 다시 [이동]");
  assert.doesNotMatch(top("mcu_estop", "비상정지"), /재무장/); // released first: the top line says how
  assert.equal(top("goto_watch_lost", "이동을 누른 화면의 감시 신호가 끊김"), reasonText("goto_watch_lost"));
  assert.equal(top("tracker_failed:off_path"), reasonText("tracker_failed"));
  assert.match(top("brand_new"), /모르는 이유로 .*brand_new.*확인하세요/);
});

test("the card says how long the way is, and how short without the heading asked", () => {
  const lines = (over) => gotoCard(view({ goal: goal({ handed: true }), snap: snap(over) }), { hasLease: false, sent: "g1" }).lines;
  assert.ok(lines({ length_m: 12.4, free_m: 4.59 }).includes("길 12.40 m · 방향 없이 가면 4.59 m(끌지 않고 누르기)"));
  assert.ok(lines({ length_m: 3.5, free_m: null }).includes("길 3.50 m"));
  assert.ok(!lines({}).some((l) => l.startsWith("길 "))); // an older client
});

test("a place the whole map corrected is said, standing and on the way", () => {
  const loc = { ...LOC, candidates: [], look: { status: "accepted", place_id: null, held_shown: false, moved_m: null, corrected_m: 0.8 } };
  assert.ok(gotoCard(view({ localize: loc }), {}).lines.includes("위치를 80 cm 고쳤습니다"));
  const way = view({ localize: loc, goal: goal({ handed: true }), snap: snap(), status: { phase: "driving", remaining_m: 1 } });
  assert.ok(gotoCard(way, { sent: "g1" }).lines.includes("위치를 80 cm 고쳤습니다"));
  const not = { ...loc, look: { ...loc.look, corrected_m: null } };
  assert.ok(!gotoCard(view({ localize: not }), {}).lines.some((l) => l.includes("고쳤습니다")));
});

test("a map with erased places says what the dots are, before a drive and where no way was found", () => {
  const dots = (c) => c.lines.some((l) => l.startsWith("점으로 채운 자리"));
  assert.ok(dots(gotoCard(view({ erased: 40 }), { hasLease: true })));
  assert.ok(dots(gotoCard(view({ erased: 40, goal: goal(), snap: snap({ pose: null, reason: "no_path" }) }), { hasLease: true, sent: "g1" })));
  assert.ok(!dots(gotoCard(view({ erased: 0 }), { hasLease: true })));
  assert.ok(!dots(gotoCard(view(), { hasLease: true }))); // an older bridge
});

test("without the record of what was erased the page says the zone is all there is", () => {
  const zoned = (c) => c.lines.some((l) => l.includes("현장 기록의 구역 안에서만"));
  assert.ok(zoned(gotoCard(view({ erased: null }), { hasLease: true })));
  assert.ok(!zoned(gotoCard(view({ erased: 0 }), { hasLease: true })));
  assert.ok(!zoned(gotoCard(view(), { hasLease: true }))); // an older bridge
});

test("a client that read another map or drive area: why nothing can start and what to do, no buttons", () => {
  for (const refused of ["wrong_map", "wrong_area"]) {
    const c = gotoCard(view({ child: false, ready: false, localize: null, refused }), { hasLease: true, pick: { xy: [1, 1], yaw: null } });
    assert.equal(c.chip[0], "crit");
    assert.match(c.top, /이동 모드.*다시/);
    assert.deepEqual(c.buttons, []);
  }
  assert.ok(gotoCard(view({ refused: null }), { hasLease: true }).buttons.length > 0);
});
