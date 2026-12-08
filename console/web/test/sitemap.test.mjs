import { test } from "node:test";
import assert from "node:assert/strict";
import { poseSourceChip, slamPoseRow, SiteMapFetcher, siteGridLike, siteMapToDraw, viewGenMatches } from "../js/sitemap.js";
import { healthRows } from "../js/health.js";

const decl = { map_id: "abc", url: "/api/v1/site_map/abc.png", frame: "map", origin_m: [-2, -1], resolution_m: 0.05,
  width: 40, height: 20, label: "현장 지도" };
const mapState = { site_map: decl, view: { frame: "map", source: "start_odometry", gen: 3 },
  pose: { frame: "map", x_m: 0, y_m: 0, yaw_rad: 0 } };

test("an item is drawn only under the view it was placed in", () => {
  assert.equal(viewGenMatches(3, { gen: 3 }), true);
  assert.equal(viewGenMatches(2, { gen: 3 }), false);
  assert.equal(viewGenMatches(null, { gen: 3 }), true); // a vehicle that sends no view_gen (the simulation)
  assert.equal(viewGenMatches(2, undefined), true);
});

test("the declaration stands in for the grid's bounds", () => {
  assert.deepEqual(siteGridLike(decl).head, { origin_m: [-2, -1], width: 40, height: 20, resolution_m: 0.05 });
  assert.equal(siteGridLike(null), null);
});

test("the site map is drawn only in the map view, for the declared map, while not off", () => {
  const site = { mapId: "abc", bitmap: {} };
  assert.deepEqual(siteMapToDraw(mapState, site, null), { decl, bitmap: site.bitmap });
  assert.equal(siteMapToDraw({ ...mapState, view: { frame: "odom", source: "odom", gen: 4 } }, site, null), null);
  assert.equal(siteMapToDraw({ ...mapState, pose: { ...mapState.pose, frame: "odom" } }, site, null), null);
  assert.equal(siteMapToDraw(mapState, { mapId: "other", bitmap: {} }, null), null);
  assert.equal(siteMapToDraw({ ...mapState, site_map: undefined }, site, null), null);
  assert.equal(siteMapToDraw(mapState, site, "그리기 실패"), null);
});

test("one fetch per map id; a failed fetch turns off only the site map", async () => {
  const urls = [];
  const offs = [];
  const f = new SiteMapFetcher(async (url) => { urls.push(url); return { closed: false, close() { this.closed = true; } }; },
    (why) => offs.push(why));
  await f.onState(mapState);
  assert.equal(f.onState(mapState), null); // the same map is not fetched again
  assert.deepEqual(urls, [decl.url]);
  assert.equal(f.site.mapId, "abc");
  const bad = new SiteMapFetcher(async () => { throw new Error("HTTP 404"); }, (why) => offs.push(why));
  await bad.onState(mapState);
  assert.equal(bad.site, null);
  assert.match(bad.off, /HTTP 404/);
  assert.equal(offs.length, 1);
  assert.equal(bad.onState({ ...mapState, site_map: { ...decl, map_id: "new" } }), null); // off for the session
  f.reset();
  assert.equal(f.site, null);
});

test("a fetch of an earlier session never turns off the next session's map", async () => {
  const offs = [];
  let fail;
  const f = new SiteMapFetcher(() => new Promise((_, reject) => { fail = reject; }), (why) => offs.push(why));
  const late = f.onState(mapState);
  await Promise.resolve();
  f.reset(); // a new session
  fail(new Error("HTTP 404"));
  await late;
  assert.equal(f.off, null);
  assert.deepEqual(offs, []);
});

test("the health panel has a site map row only when the vehicle declares a map or the page turned it off", () => {
  const base = { nowMs: 1000, welcomeAt: 0, link: { up: true, mediaUp: true }, sessionEnding: null,
    caps: { media: { scan: {}, grid: {} } }, monitor: false, hasLease: true, clientId: "c", stateAt: 900,
    cameraAt: null, scanAt: null, scanReceivedAt: null, standby: null,
    queue: { run: false, stopReason: null, items: 0, blocked: null }, bench: null };
  const keys = (rows) => rows.map((row) => row.key);
  const none = healthRows({ ...base, state: { pose: null }, grid: { present: true }, siteMap: { shown: false, off: null } });
  assert.ok(!keys(none).includes("site_map"));
  const shown = healthRows({ ...base, state: mapState, grid: { present: false, withdrawnReason: "map_view" },
    siteMap: { shown: true, off: null } });
  const row = shown.find((x) => x.key === "site_map");
  assert.equal(row.level, "ok");
  assert.match(row.value, /지도 보기/);
  assert.equal(shown.find((x) => x.key === "grid").level, "ok"); // the grid withdrawn for the map view is no warning
  const off = healthRows({ ...base, state: mapState, grid: { present: false }, siteMap: { shown: false, off: "HTTP 404" } });
  assert.equal(off.find((x) => x.key === "site_map").level, "warn");
});

test("the location chip names the pose's source in words, never undefined", () => {
  assert.deepEqual(poseSourceChip(null), ["warn", "위치 없음"]);
  assert.deepEqual(poseSourceChip({ x_m: 0 }), ["ok", "출처 모름"]);
  assert.deepEqual(poseSourceChip({ source: "odom" }), ["ok", "국소"]);
  assert.deepEqual(poseSourceChip({ source: "start_odometry" }), ["ok", "출발점 기준 주행거리"]);
  assert.deepEqual(poseSourceChip({ source: "mock_truth" }), ["", "정답 위치(가짜 차량)"]);
  assert.deepEqual(poseSourceChip({ source: "amcl" }), ["ok", "amcl"]);
});

test("the SLAM pose's status is one health row and the detail label, only when the vehicle sends it", async () => {
  const { slamLabel } = await import("../js/results.js");
  assert.equal(slamPoseRow(undefined), null);
  assert.deepEqual(slamPoseRow({ state: "off", why: "lidar_timing_unmeasured" }), ["off", "꺼짐 · 라이다 시각 오차 미측정(7a-3)"]);
  assert.deepEqual(slamPoseRow({ state: "localized" }), ["ok", "위치 확인"]);
  assert.deepEqual(slamPoseRow({ state: "lost", why: "stale" }), ["warn", "위치 잃음 · 위치 갱신 끊김"]);
  // f-2: the live path's states and reasons in words
  assert.deepEqual(slamPoseRow({ state: "starting", why: null }), ["unknown", "시작 중"]);
  assert.deepEqual(slamPoseRow({ state: "starting", why: "hold_still" }), ["unknown", "시작 중 · 차를 세워 두세요"]);
  assert.deepEqual(slamPoseRow({ state: "localizing", why: null }), ["unknown", "위치 찾는 중 · 차를 세워 두세요"]);
  assert.deepEqual(slamPoseRow({ state: "off", why: "moved_during_start" }), ["off", "꺼짐 · 시작 확인 중 차가 움직임"]);
  assert.deepEqual(slamPoseRow({ state: "off", why: "launch:slam_launch:busy" }),
    ["off", "꺼짐 · SLAM 브리지 시작 실패(slam_launch:busy)"]);
  assert.deepEqual(slamPoseRow({ state: "off", why: "something_new" }), ["off", "꺼짐 · something_new"]);
  assert.equal(slamLabel({ slam_pose: { state: "off", why: "check_map" } }).text,
    "SLAM 위치 꺼짐 · 확인용 지도(등록된 현장 아님)");
  assert.equal(slamLabel({}).text, "온라인 작성 또는 모름"); // the Isaac console's field is read as before
  const base = { nowMs: 1000, welcomeAt: 0, link: { up: true, mediaUp: true }, sessionEnding: null,
    caps: { media: { scan: {}, grid: {} } }, monitor: false, hasLease: true, clientId: "c", stateAt: 900,
    cameraAt: null, scanAt: null, scanReceivedAt: null, standby: null,
    queue: { run: false, stopReason: null, items: 0, blocked: null }, bench: null,
    grid: { present: true }, siteMap: { shown: false, off: null } };
  const rows = healthRows({ ...base, state: { pose: null, slam_pose: { state: "off", why: "check_map" } } });
  const row = rows.find((x) => x.key === "slam_pose");
  assert.ok(row && row.level === "off" && row.label === "SLAM 위치", JSON.stringify(row));
  assert.ok(!rows.some((x) => x.key === "slam"), "the start check's row would repeat the same words");
  assert.ok(!healthRows({ ...base, state: { pose: null } }).some((x) => x.key === "slam_pose"));
});
