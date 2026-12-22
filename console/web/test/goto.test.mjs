import { test } from "node:test";
import assert from "node:assert/strict";
import { gotoActions, gotoCard, gotoDrawing, gotoDriving, gotoOf, gotoPose, linkChip, pickFromGesture, pickOpen, pickValid, reasonText, STATE_LATE_MS, WARNING_TEXT, WATCH_MS } from "../js/goto.js";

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
  const failed = gotoCard(view({ ended: { goal_id: "g1", end: "failed", reason: "lost", error_m: null } }));
  assert.equal(failed.chip[0], "crit");
  assert.equal(failed.top, reasonText("lost"));
  assert.equal(reasonText("something_new"), "something_new"); // an unknown code is shown as it is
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
  assert.match(gotoCard(view({ ...base, held: { side: "behind", blocked: "unknown" } }), { sent: "g1" }).top, /^뒤쪽이 막혀 출발하지 못.*모르는 칸/);
  assert.match(gotoCard(view({ ...base, held: { side: "ahead", blocked: "occupied" } }), { sent: "g1" }).top, /^앞쪽이 막혀 .*장애물/);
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
