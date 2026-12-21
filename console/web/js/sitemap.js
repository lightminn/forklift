// The teleop console's survey map background (teleop console (c), docs/plans/2026-12-07-teleop-console-site-map.md).
//
// The vehicle declares the map in its state (`site_map`: map_id, url, frame "map", origin_m, resolution_m, width,
// height, label) only while it is attached, and says which view the pose is drawn in (`view`: frame, source, gen).
// The page fetches the PNG once per map_id over HTTP and decodes it off the frame loop; the map is drawn under the
// scan and the truck only in the map view. Scan and grid items carry the `view_gen` they were placed under: one of
// another view is not drawn (a scan placed in odom never lands on the map, nor one placed on the map on the odom grid).

// An item placed under the state's view (or a vehicle that sends no view, as the simulation).
export function viewGenMatches(itemGen, view) {
  return view == null || itemGen == null || itemGen === view.gen;
}

// The declaration as a grid-like object for the map's bounds (worldBounds, contentBounds read head only).
export function siteGridLike(decl) {
  if (!decl) return null;
  return { head: { origin_m: decl.origin_m, width: decl.width, height: decl.height, resolution_m: decl.resolution_m } };
}

// What to draw now: the fetched map when the state still declares it and the pose is in the map view.
export function siteMapToDraw(state, site, off) {
  if (off || !site?.bitmap || !state?.site_map) return null;
  if (state.site_map.map_id !== site.mapId || state.view?.frame !== "map" || state.pose?.frame !== "map") return null;
  return { decl: state.site_map, bitmap: site.bitmap };
}

// A drive session's map (drive to a spot, Codex E r3 P2-5): the site map of the goto's map id, whatever frame the
// bridge's own odometry placement is in (a hold or an odometry restart ends that placement for good, while the goto
// client places the truck on the map by its own looks).
export function driveSiteMap(state, site, off) {
  if (off || !site?.bitmap || !state?.site_map || !state.goto) return null;
  if (state.site_map.map_id !== site.mapId || state.site_map.map_id !== state.goto.map_id) return null;
  return { decl: state.site_map, bitmap: site.bitmap };
}

// One fetch per map_id; `fetchBitmap(url)` resolves to an ImageBitmap-like object. A failure turns off only the site
// map (`onOff(reason)`), never the frame loop or the other displays.
export class SiteMapFetcher {
  constructor(fetchBitmap, onOff) {
    this.fetchBitmap = fetchBitmap;
    this.onOff = onOff;
    this.site = null; // {mapId, bitmap}
    this.pending = null; // the map_id being fetched
    this.off = null;
    this.token = 0;
  }

  onState(state) {
    const decl = state?.site_map;
    if (this.off || !decl || decl.map_id === this.site?.mapId || decl.map_id === this.pending) return null;
    const mapId = decl.map_id;
    const token = this.token; // a fetch of an earlier session answers into nothing
    this.pending = mapId;
    return Promise.resolve()
      .then(() => this.fetchBitmap(decl.url))
      .then((bitmap) => {
        if (token !== this.token || this.pending !== mapId) {
          bitmap?.close?.();
          return;
        }
        this.site?.bitmap?.close?.();
        this.site = { mapId, bitmap };
        this.pending = null;
      })
      .catch((error) => {
        if (token !== this.token) return;
        this.pending = null;
        this.turnOff(`불러오기 실패: ${String(error?.message ?? error)}`);
      });
  }

  turnOff(reason) {
    if (this.off) return;
    this.off = reason;
    this.site?.bitmap?.close?.();
    this.site = null;
    this.onOff(reason);
  }

  reset() {
    this.token += 1;
    this.site?.bitmap?.close?.();
    this.site = null;
    this.pending = null;
    this.off = null;
  }
}

// The browser's fetch: the PNG over HTTP, decoded with createImageBitmap (off the frame loop).
export async function fetchSiteBitmap(url) {
  const res = await fetch(url, { cache: "no-store" });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return createImageBitmap(await res.blob());
}

// The pose label's source words.
export const VIEW_SOURCE_TEXT = { start_odometry: "출발점 기준 주행거리", slam: "SLAM", odom: "국소" };

// The detail panel's location chip: [kind, text] for a state.pose (the teleop bridge's source is its view's; a
// publisher that names none gets a word, never "undefined").
export function poseSourceChip(pose) {
  if (!pose) return ["warn", "위치 없음"];
  if (pose.source === "mock_truth") return ["", "정답 위치(가짜 차량)"];
  if (typeof pose.source !== "string" || pose.source === "") return ["ok", "출처 모름"];
  return ["ok", VIEW_SOURCE_TEXT[pose.source] ?? pose.source];
}

// Teleop console (f): state.slam_pose -- {state, why} -- in words (tools/teleop_slam.py names the codes).
export const SLAM_POSE_WHY = {
  surveying: "조사 주행 중",
  no_site_map: "현장 지도 끔",
  check_map: "확인용 지도(등록된 현장 아님)",
  no_site: "현장 지도 묶음 경로 없음",
  lidar_unreadable: "라이다 설정을 못 읽음",
  no_record: "기록 폴더 없음",
  lidar_timing_unmeasured: "라이다 시각 오차 미측정(7a-3)",
  mount_unmeasured: "라이다 장착 위치 미측정(S7)",
  mount_override: "라이다 장착 위치를 손으로 바꿈",
  // f-2: the live path's own
  site_changed: "현장이 바뀜(콘솔 다시 시작)",
  no_sdk_socket: "라이다 SDK 소켓 못 엶",
  bridge_connect: "SLAM 브리지 연결 실패",
  waiting_for_placement: "출발점 배치 기다림",
  hold_still: "차를 세워 두세요",
  start_not_localized: "시작 위치를 지도에서 못 찾음",
  moved_during_start: "시작 확인 중 차가 움직임",
  no_state_at_ready: "시작 확인 때 차 상태가 끊김",
  stale: "위치 갱신 끊김",
  input_break: "주행 기록이 끊김(콘솔 다시 시작)",
  source_fatal: "SLAM 응답 오류",
  internal: "내부 오류",
};
const SLAM_POSE_STATE = { starting: "시작 중", localizing: "위치 찾는 중", localized: "위치 확인", lost: "위치 잃음", off: "꺼짐" };

function slamPoseWhy(why) {
  if (typeof why === "string" && why.startsWith("launch:")) return `SLAM 브리지 시작 실패(${why.slice(7)})`;
  return SLAM_POSE_WHY[why] ?? why;
}

// [health level, value] for the health panel's SLAM pose row; null when the vehicle sends no slam_pose.
export function slamPoseRow(sp) {
  if (!sp || typeof sp !== "object") return null;
  const word = SLAM_POSE_STATE[sp.state] ?? String(sp.state ?? "모름");
  const why = sp.why ? ` · ${slamPoseWhy(sp.why)}` : sp.state === "localizing" ? " · 차를 세워 두세요" : "";
  const level = sp.state === "localized" ? "ok" : sp.state === "lost" ? "warn" : sp.state === "off" ? "off" : "unknown";
  return [level, `${word}${why}`];
}
