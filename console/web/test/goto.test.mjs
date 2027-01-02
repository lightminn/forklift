import { mock, test } from "node:test";
import assert from "node:assert/strict";
import { worldToScreen } from "../js/mapview.js";
import { readFileSync } from "node:fs";
import { maybeHere, candidateHit, gotoActions, gotoCard, gotoDrawing, gotoDriving, gotoOf, gotoPose, linkChip, markArgs, markCard, marked, PALLET, palletDrawing, palletFromGesture, pickAgain, pickFromGesture, pickOpen, pickValid, placeMode, placeNumbers, reasonText, STATE_LATE_MS, WARNING_TEXT, WATCH_MS } from "../js/goto.js";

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

test("a truck slowed or held by something near it says that, not a fault", () => {
  const said = (phase, warning) => gotoCard(view({ goal: goal({ handed: true }), status: { goal_id: "g1", phase, warning } })).warning;
  assert.equal(said("driving", "near_slow"), "장애물이 가까워 느리게 갑니다");
  assert.equal(said("looking", "way_again"), "길이 막혀 다시 찾습니다");
  const waits = gotoCard(view({ goal: goal({ handed: true }), status: { goal_id: "g1", phase: "driving", warning: "wait_scans", waited_s: 7.4 } })).warning;
  assert.equal(waits, "라이다 값이 늦어 서서 기다립니다 · 들어오면 이어 갑니다 (7초째)");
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

// ------------------------------------------------------------------------------- [팔레트 찍기]
// written by tools/pallet_mark_cases.py out of tools/hwday/pallet_go.py's marked()
const TABLE = JSON.parse(readFileSync(new URL("../../../tests/fixtures/pallet_mark/cases.json", import.meta.url), "utf8"));
const near = (got, want, eps = 1e-9) => {
  assert.equal(got.length, want.length);
  got.forEach((v, i) => assert.ok(Math.abs(v - want[i]) < eps, `${got} is not ${want}`));
};
const VIEW = { fitted: true, scale: 100, cx: 0, cy: 0 };
const [W, H] = [400, 300];

test("a marked pallet's goal and box are pallet_go.py's own", () => {
  near([PALLET.beforeM, PALLET.axleLensM, PALLET.depthM, PALLET.widthM], [TABLE.before_m, TABLE.axle_lens_m, TABLE.depth_m, TABLE.width_m]);
  near(PALLET.truckM, TABLE.truck_m);
  near([PALLET.spotMarginM], [TABLE.spot_margin_m]);
  assert.ok(TABLE.cases.length >= 8);
  for (const c of TABLE.cases) {
    const got = marked(c.pallet);
    near(got.goal, c.goal);
    near(got.box, c.box);
  }
});

test("the drawing: the lens 1.0 m before the face, the box behind it, the truck's outline off the pallet", () => {
  for (const { pallet } of TABLE.cases) {
    const d = palletDrawing(pallet);
    const gap = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
    assert.ok(Math.abs(gap(d.lens, d.at) - 1.0) < 1e-9);
    near([0, 1].map((i) => (d.face[0][i] + d.face[1][i]) / 2), d.at); // the pressed point is the face's middle
    assert.ok(Math.abs(gap(...d.face) - TABLE.width_m) < 1e-9);
    const along = (q) => (q[0] - d.at[0]) * Math.cos(d.yaw) + (q[1] - d.at[1]) * Math.sin(d.yaw);
    assert.ok(Math.abs(Math.max(...d.box.map(along)) - TABLE.depth_m) < 1e-9 && Math.abs(Math.min(...d.box.map(along))) < 1e-9);
    assert.ok(Math.abs(Math.max(...d.stand.map(along)) - (1.29 - 0.959 - 1.0)) < 1e-9); // the tips, 0.67 m short of the face
  }
  assert.deepEqual(palletDrawing([1, 2, null]), { at: [1, 2] });
  assert.equal(palletDrawing(null), null);
});

test("the press is the face's middle, the drag the way in, both as they are written", () => {
  assert.deepEqual(palletFromGesture([1.234, 0], { x: 323.4, y: 150 }, { x: 323.4, y: 90 }), [1.23, 0, 90]); // dragged up the screen
  assert.deepEqual(palletFromGesture([-1, -1], { x: 100, y: 250 }, { x: 40, y: 260 }), [-1, -1, -170.5]);
  assert.equal(palletFromGesture([-1, -1], { x: 100, y: 250 }, { x: 105, y: 250 })[2], null); // not dragged
  assert.equal(markArgs([3.6, -1.2, 90]), "--pallet 3.60 -1.20 90.0");
  assert.equal(markArgs(palletFromGesture([-0.001, -0.001], { x: 199.9, y: 150.1 }, { x: 260, y: 150.11 })), "--pallet 0.00 0.00 0.0"); // no -0.00
});

test("the mark's card: how to mark, a press that was not dragged, the numbers, a stand outside the zone", () => {
  assert.equal(markCard(null, { marking: true }).visible, false);
  assert.equal(markCard(view()).visible, false);
  const how = markCard(view(), { marking: true });
  assert.match(how.lines[0], /앞면의 가운데/);
  assert.equal(how.args, null);
  assert.match(markCard(view(), { marking: true, short: true }).warning, /찍히지 않았습니다/);
  const c = markCard(view(), { pallet: [3.6, -1.2, 0] });
  assert.equal(c.numbers, "X 3.60 m · Y -1.20 m · YAW 0.0°");
  assert.equal(c.args, "--pallet 3.60 -1.20 0.0");
  assert.equal(c.warning, null);
  assert.ok(c.lines.some((l) => l.includes("[이동]의 길은 이 팔레트를 피하지 않습니다")));
  assert.ok(!c.lines.some((l) => l.includes("반납")));
  assert.ok(markCard(view(), { pallet: [3.6, -1.2, 0], hasLease: true }).lines.some((l) => l.includes("반납")));
  assert.match(markCard(view(), { pallet: [-2.5, 0, 0] }).warning, /구역 밖.*출발하지 않습니다/); // the truck's rear at x -4.63, the zone from -4
  assert.match(markCard(view(), { pallet: [-1.7, 0, 0] }).warning, /너무 가깝/); // its rear at -3.83: inside, nearer than 0.2 m
  assert.equal(markCard(view(), { pallet: [-1.6, 0, 0] }).warning, null); // at -3.73
});

test("while a pallet is being marked the goal card asks for no spot", () => {
  const asks = (c) => c.lines.some((l) => l.includes("갈 곳을 누르세요"));
  assert.ok(asks(gotoCard(view(), { hasLease: true })));
  assert.ok(!asks(gotoCard(view(), { hasLease: true, marking: true })));
});

// goto_dom.js on a page of plain objects: the elements by id, their click handlers, no canvas
async function page(run) {
  const els = {};
  const element = () => ({ dataset: {}, textContent: "", hidden: false, attrs: {}, on: {}, addEventListener(t, f) { this.on[t] = f; },
    setAttribute(name, v) { this.attrs[name] = v; }, rect: { left: 0, top: 0 }, getBoundingClientRect() { return this.rect; } });
  const [kept, sentReqs, logs, sends, asked] = [globalThis.document, [], [], [], []];
  globalThis.document = { getElementById: (id) => (els[id] ??= element()), addEventListener() {} };
  mock.timers.enable({ apis: ["setInterval"] });
  try {
    const { bindGoto } = await import("../js/goto_dom.js");
    const m = { view: { ...VIEW }, session: { state: { goto: view() }, generations: { session_epoch: 7 }, hasLease: true } };
    const shown = { map: true };
    const ui = bindGoto(m, { clientId: "me", req: (t, body) => { sentReqs.push([t, body]); return Promise.resolve({ t: "ack" }); }, send: (msg) => sends.push(msg),
      pressStop() {}, askLease: () => asked.push(1), log: (text) => logs.push(text), mapShown: () => shown.map });
    const drag = (from, to, how = {}) => {
      const took = ui.pointer.down({ x: from[0], y: from[1] }, W, H);
      ui.pointer.move({ x: to[0], y: to[1] }, W, H);
      ui.pointer.up({ x: to[0], y: to[1] }, W, H, { cancelled: false, ...how });
      ui.render();
      return took;
    };
    const click = (id, target = {}) => { els[id].on.click({ target }); ui.render(); };
    ui.render();
    await run({ els, m, ui, drag, click, shown, sentReqs, logs, sends, asked });
  } finally {
    mock.timers.reset();
    globalThis.document = kept;
  }
}

test("a goal press picks as before with a pallet marked, and [이동] sends the same", async () => {
  await page(async ({ els, ui, drag, click, sentReqs }) => {
    assert.equal(els["goto-mark"].hidden, true);
    assert.equal(drag([300, 150], [300, 100]), true);
    const plain = structuredClone(ui.drawing().pick);
    assert.equal(ui.drawing().pallet, null);
    click("goto-markmode");
    assert.equal(els["goto-markmode"].attrs["aria-pressed"], "true");
    assert.equal(els["goto-pickmode"].attrs["aria-pressed"], "false");
    assert.equal(drag([200, 150], [260, 150]), true);
    assert.deepEqual(ui.drawing().pick, plain); // the goal picked stays as it was
    assert.deepEqual(ui.drawing().pallet.at, [0, 0]);
    assert.equal(els["goto-mark-args"].textContent, "--pallet 0.00 0.00 0.0");
    click("goto-pickmode"); // back to the goal: picking, not the map's moving
    assert.equal(els["goto-pickmode"].attrs["aria-pressed"], "true");
    drag([300, 150], [300, 100]);
    assert.deepEqual(ui.drawing().pick, plain);
    assert.deepEqual(ui.drawing().pallet.at, [0, 0]); // the pallet stays
    click("goto-buttons", { dataset: { goto: "go" } });
    const [[t, body]] = sentReqs;
    assert.equal(t, "goto_set");
    assert.deepEqual(Object.keys(body), ["goal_id", "goal", "yaw"]);
    assert.deepEqual([body.goal, body.yaw], [plain.xy, plain.yaw]);
  });
});

test("the goal's own button still turns picking off and on when no pallet is being marked", async () => {
  await page(({ els, drag, click }) => {
    click("goto-pickmode");
    assert.equal(els["goto-pickmode"].textContent, "지금 끌면 지도가 움직임 · 누르면 찍기로");
    assert.equal(drag([300, 150], [300, 100]), false); // the map's own pan
    click("goto-pickmode");
    assert.equal(drag([300, 150], [300, 100]), true);
  });
});

test("a mark stays through a press not dragged, a second finger and a drive; the button or another map clears it", async () => {
  await page(({ els, m, ui, drag, click, shown, logs }) => {
    click("goto-markmode");
    drag([200, 150], [200, 90]);
    const at = els["goto-mark-args"].textContent;
    assert.equal(at, "--pallet 0.00 0.00 90.0");
    drag([300, 150], [303, 150]);
    assert.equal(els["goto-mark-warning"].hidden, false);
    assert.equal(els["goto-mark-args"].textContent, at);
    drag([300, 150], [350, 150], { cancelled: true });
    assert.equal(els["goto-mark-args"].textContent, at);
    m.session.state = { goto: view({ goal: goal({ handed: true }) }) };
    m.session.generations.session_epoch = 8; // a bridge started again on the same map
    ui.render();
    assert.deepEqual(ui.drawing().pallet.at, [0, 0]);
    shown.map = false; // the site map not on the screen: nothing in its coordinates is drawn, the numbers stay
    assert.equal(ui.drawing().pallet, null);
    assert.equal(els["goto-mark-args"].textContent, at);
    shown.map = true;
    click("goto-mark-clear");
    assert.equal(ui.drawing().pallet, null);
    drag([200, 150], [260, 150]);
    m.session.state = { goto: view({ map_id: "other" }) };
    ui.render();
    assert.equal(ui.drawing().pallet, null);
    assert.ok(logs.some((l) => l.includes("지도가 바뀌어")));
  });
});

test("the card stays as it is from the press to the let go, so the map under the finger does not move", async () => {
  await page(({ els, ui, drag, click }) => {
    const seen = () => Object.entries(els).filter(([id]) => id.startsWith("goto-")).map(([id, e]) => [id, e.hidden, e.textContent, e.innerHTML]);
    const press = (from, to, args) => {
      const before = (ui.render(), seen());
      ui.pointer.down({ x: from[0], y: from[1] }, W, H);
      ui.render();
      assert.deepEqual(seen(), before);
      ui.pointer.move({ x: to[0], y: to[1] }, W, H);
      ui.render();
      assert.deepEqual(seen(), before);
      assert.ok(ui.drawing().pallet.box); // the map shows the one being dragged
      ui.pointer.up({ x: to[0], y: to[1] }, W, H, { cancelled: false });
      ui.render();
      assert.equal(els["goto-mark-args"].textContent, args);
    };
    click("goto-markmode");
    press([200, 150], [260, 150], "--pallet 0.00 0.00 0.0"); // the first
    drag([300, 150], [303, 150]); // not dragged: its warning is on the card
    press([300, 150], [300, 90], "--pallet 1.00 0.00 90.0"); // over the marked one
  });
});

test("the spot pressed stays the spot when the map moves under a held finger", async () => {
  await page(({ els, m, ui, click }) => {
    click("goto-markmode");
    ui.pointer.down({ x: 200, y: 150 }, W, H);
    [m.view.cx, m.view.scale] = [0.22, 130]; // the view follows a driving truck, and is zoomed
    ui.pointer.move({ x: 230, y: 150 }, W, H);
    assert.deepEqual(ui.drawing().pallet.at, [0, 0]);
    ui.pointer.up({ x: 200, y: 90 }, W, H, { cancelled: false });
    ui.render();
    assert.equal(els["goto-mark-args"].textContent, "--pallet 0.00 0.00 90.0");
  });
});

test("the map moved on the page during the drag (a warning of the truck's above it) turns nothing", async () => {
  await page(({ els, ui, click }) => {
    click("goto-markmode");
    ui.pointer.down({ x: 200, y: 150 }, W, H);
    els.map.rect = { left: 0, top: 30 }; // the map 30 px lower: the finger's spot on it is 30 px higher
    ui.pointer.move({ x: 230, y: 120 }, W, H);
    ui.pointer.up({ x: 260, y: 120 }, W, H, { cancelled: false });
    ui.render();
    assert.equal(els["goto-mark-args"].textContent, "--pallet 0.00 0.00 0.0");
  });
});

test("another map under a held finger: the pallet dragged on the first is not drawn on it, nor marked when let go", async () => {
  await page(({ els, m, ui, click, shown }) => {
    click("goto-markmode");
    ui.pointer.down({ x: 200, y: 150 }, W, H);
    ui.pointer.move({ x: 260, y: 150 }, W, H);
    assert.ok(ui.drawing().pallet.box);
    m.session.state = { goto: view({ map_id: "other" }) };
    shown.map = false; // its picture not here yet
    assert.equal(ui.drawing().pallet, null);
    shown.map = true;
    m.session.state = { goto: view() }; // and back: the press stays lost
    assert.equal(ui.drawing().pallet, null);
    assert.equal(ui.pointer.up({ x: 260, y: 150 }, W, H, { cancelled: false }), true); // still the mark's own press: no click on the map
    ui.render();
    assert.equal(els["goto-mark-args"].textContent, "");
  });
});

test("the map's drawing: the thick face and the arrow's tip where the pallet was pressed, the dashed stand before it", async () => {
  const kept = globalThis.window;
  globalThis.window = { devicePixelRatio: 1 };
  try {
    const { drawGoto } = await import("../js/goto_dom.js");
    const strokes = [];
    const fills = [];
    let [pts, dash] = [[], []];
    const ctx = { lineWidth: 0, setTransform() {}, beginPath() { pts = []; }, moveTo(...q) { pts.push(q); }, lineTo(...q) { pts.push(q); },
      closePath() {}, setLineDash(v) { dash = v; }, arc() {}, strokeRect() {}, fillRect() {}, fillText() {}, measureText: () => ({ width: 30 }),
      stroke() { strokes.push({ pts, width: this.lineWidth, dashed: dash.length > 0 }); }, fill() { fills.push(pts); } };
    const cv = { width: W, height: H, getContext: () => ctx };
    const pallet = palletDrawing([0.5, 0.2, 90]); // the forks go in up the screen
    drawGoto(cv, { ...gotoDrawing(view(), null), pallet }, { font: "x" }, VIEW);
    const at = (q) => worldToScreen(VIEW, W, H, ...q);
    const face = strokes.find((l) => l.width === 4);
    face.pts.forEach((q, i) => near(q, at(pallet.face[i])));
    face.pts.forEach((q) => assert.ok(Math.abs(q[1] - 130) < 1e-9)); // across the way in, at the pressed height
    const stand = strokes.find((l) => l.dashed);
    stand.pts.forEach((q, i) => near(q, at(pallet.stand[i])));
    assert.ok(stand.pts.every((q) => q[1] > 130)); // below the face: the truck comes from there
    const tip = fills.find((q) => q.length === 3);
    near(tip[0], [250, 130]);
    assert.ok(tip.slice(1).every((q) => q[1] > 130)); // the head's back is on the truck's side
    strokes.length = 0;
    drawGoto(cv, gotoDrawing(view(), null), { font: "x" }, VIEW);
    assert.equal(strokes.length, 0); // no pallet: nothing of it
  } finally {
    globalThis.window = kept;
  }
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

test("marking a pallet while the truck's place is asked: the map marks until the button or 'show the truck' says otherwise", async () => {
  await page(async ({ els, m, ui, drag, click, sentReqs }) => {
    m.session.state = { goto: lost() };
    click("goto-markmode");
    assert.equal(els["goto-pickmode"].textContent, "차 자리 찍기로");
    assert.match(ui.top(), /누르면 팔레트가 찍힙니다/); // not "drag the truck's place": that drag would be a pallet
    drag([200, 150], [260, 150]);
    assert.equal(sentReqs.length, 0); // a pallet, not the truck's place
    assert.deepEqual(ui.drawing().pallet.at, [0, 0]);
    click("goto-pickmode");
    drag([200, 150], [260, 150]);
    assert.equal(sentReqs[0][0], "goto_place");
    m.session.state = { goto: two() };
    click("goto-markmode");
    click("goto-buttons", { dataset: { goto: "none-right" } });
    assert.equal(els["goto-markmode"].attrs["aria-pressed"], "false");
    await new Promise((r) => { setImmediate(r); });
    drag([200, 150], [260, 150]);
    assert.deepEqual([sentReqs[1][0], sentReqs[1][1].choose], ["goto_place", false]);
    assert.deepEqual(ui.drawing().pallet.at, [0, 0]); // the mark stays
  });
});

test("a press under way when the map's presses change their meaning is dropped, and is no click on the map", async () => {
  await page(async ({ els, m, ui, click, drag, sentReqs }) => {
    const held = (button) => {
      ui.pointer.down({ x: 200, y: 150 }, W, H);
      ui.pointer.move({ x: 240, y: 150 }, W, H);
      click(...button);
      assert.equal(ui.pointer.move({ x: 260, y: 150 }, W, H), true);
      assert.equal(ui.pointer.up({ x: 260, y: 150 }, W, H, { cancelled: false }), true);
      assert.equal(ui.pointer.up({ x: 260, y: 150 }, W, H, { cancelled: false }), false); // that one press only
      ui.render();
    };
    m.session.state = { goto: lost() };
    held(["goto-markmode"]); // the truck's place, turned into marking
    assert.equal(sentReqs.length, 0);
    assert.equal(els["goto-mark-args"].textContent, "");
    held(["goto-pickmode"]); // a pallet, turned back
    assert.equal(sentReqs.length, 0);
    assert.equal(ui.drawing().pallet, null);
    m.session.state = { goto: two() };
    click("goto-markmode");
    held(["goto-buttons", { dataset: { goto: "none-right" } }]);
    assert.deepEqual([sentReqs.length, ui.drawing().pallet], [0, null]);
  });
});

test("[이동] with two places while marking: the next press chooses the truck's place, and no pallet", async () => {
  await page(async ({ els, m, ui, drag, click, sentReqs }) => {
    drag([300, 150], [300, 100]);
    m.session.state = { goto: two() };
    click("goto-markmode");
    click("goto-buttons", { dataset: { goto: "go" } });
    assert.equal(sentReqs.length, 0);
    assert.equal(els["goto-markmode"].attrs["aria-pressed"], "false");
    assert.match(ui.top(), /^아직 출발하지 않았습니다/);
    drag([210, 150], [210, 150]);
    assert.deepEqual([sentReqs[0][0], sentReqs[0][1].choose], ["goto_place", true]);
    assert.equal(ui.drawing().pallet, null);
  });
});

test("a goal's drag dropped by the mode leaves the spot picked before it, or none", async () => {
  await page(({ ui, drag, click, els }) => {
    const half = () => {
      ui.pointer.down({ x: 250, y: 120 }, W, H);
      ui.pointer.move({ x: 280, y: 120 }, W, H);
      click("goto-markmode");
      ui.pointer.up({ x: 290, y: 120 }, W, H, { cancelled: false });
      ui.render();
    };
    half();
    assert.equal(ui.drawing().pick, null);
    click("goto-pickmode");
    drag([300, 150], [300, 100]);
    const before = structuredClone(ui.drawing().pick);
    half();
    assert.deepEqual(ui.drawing().pick, before);
    assert.equal(els["goto-mark-args"].textContent, "");
  });
});

test("a place the whole map corrected is said, standing and on the way", () => {
  const loc = { ...LOC, candidates: [], look: { status: "accepted", place_id: null, held_shown: false, moved_m: null, corrected_m: 0.8 } };
  assert.ok(gotoCard(view({ localize: loc }), {}).lines.includes("위치를 80 cm 고쳤습니다"));
  const way = view({ localize: loc, goal: goal({ handed: true }), snap: snap(), status: { phase: "driving", remaining_m: 1 } });
  assert.ok(gotoCard(way, { sent: "g1" }).lines.includes("위치를 80 cm 고쳤습니다"));
  for (const [kept, words] of [["others_too_far", "비슷한 자리가 멀리 또 있어"], ["too_little_in_view", "벽과 꼭 맞지는 않지만 바퀴로 온 자리와 가까워"],
    ["where_it_drove_to", "벽과 잘 맞지는 않지만 조금밖에 안 달려 바퀴로 온 자리로"]]) {
    const card = gotoCard(view({ localize: { ...loc, look: { ...loc.look, kept } } }), {});
    assert.ok(card.warning.startsWith(words) && card.lines.includes("위치를 80 cm 고쳤습니다"));
  }
  assert.ok(!gotoCard(view({ localize: loc }), {}).warning);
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

test("the goal waits for its page: on by itself within the time, then a press from any page, no lease needed", () => {
  const st = { goal_id: "g1", phase: "driving", remaining_m: 2.1 };
  const at = (waiting, opts = {}) => gotoCard(view({ goal: goal({ handed: true, setter: "me", waiting }), snap: snap(), status: st,
    held: { side: "ahead", blocked: "occupied" } }), { sent: "g1", ...opts });
  const short = at({ why: "goto_watch_lost", press: false });
  assert.match(short.top, /스스로 이어 갑니다/);
  assert.deepEqual(kinds(short), [["cancel", true]]);
  const long = at({ why: "goto_page_gone", press: true }, { sent: null });
  assert.match(long.top, /\[이어 가기\]/);
  assert.deepEqual(kinds(long), [["resume", true], ["cancel", true]]);
  assert.equal(long.chip[1], "멈춰 기다리는 중");
  assert.deepEqual(kinds(at(null)), [["cancel", true]]);
});

for (const [who, setter, back] of [["the pallet script's", "script", 0], ["this page's own", "me", 1]])
  test(`[이어 가기] on ${who} goal is said until taken, and only the goal's own page takes the lease back`, async () => {
    await page(async ({ m, ui, click, sends, asked }) => {
      m.session.hasLease = false;
      const at = (waiting, extra = {}) => { m.session.state.goto = view({ goal: goal({ goal_id: "p1", handed: true, setter, waiting, ...extra }) }); ui.render(); };
      at({ why: "goto_watch_lost", press: true });
      click("goto-buttons", { dataset: { goto: "resume" } });
      mock.timers.tick(250); // the bridge may only see this one: a connection's newest watch alone is kept
      assert.deepEqual(sends.map((x) => [x.t, x.goal_id, x.resume]), [["goto_watch", "p1", true], ["goto_watch", "p1", true]]);
      at(null, { watcher: "me" });
      sends.length = 0;
      mock.timers.tick(250);
      at({ why: "goto_watch_lost", press: true }, { watcher: "me" }); // a later wait asks for a press of its own
      mock.timers.tick(250);
      assert.deepEqual(sends.map((x) => x.resume), [undefined, undefined]);
      m.session.state.goto = view({ goal: null, ended: { goal_id: "p1", end: "arrived" } });
      mock.timers.tick(250);
      assert.equal(asked.length, back);
    });
  });

test("the old page, too: where the scans fit best is offered, and hardly a wall at the shown place is asked about once more", () => {
  const best = { pose: [1, 2, 0.5], share: 0.49 };
  assert.equal(maybeHere(lost()), null);
  const card = gotoCard(lost({ best }), { hasLease: true });
  assert.match(card.top, /가장 비슷한 자리를 그렸습니다/);
  assert.ok(card.buttons.some((b) => b.kind === "it-is-here" && b.enabled));
  const asks = lost({ best, place_id: "p1", asks: { pose: [3, 1, 0], share: 0.2 } }, { place: { place_id: "p1", choose: false, pose: [3, 1, 0] } });
  assert.deepEqual(maybeHere(asks), { at: [3, 1, 0], asks: true });
  assert.match(gotoCard(asks, { hasLease: true }).top, /그래도 여기인가요/);
  assert.equal(maybeHere(lost({ best }, { place: { place_id: "p2", choose: false, pose: [3, 1, 0] } })), null);
});
