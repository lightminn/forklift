// The new page's words: what the vehicle and the hub say, as a person reads it. A code this file does not know is never
// put on the card: the card says what is sure and [정비] keeps the vehicle's own line. Pure module.
//
// The vehicle's top line is src/forklift_core/live/stop_why.py's: its tone, its text, the board's fault bits.

// the tape's words
export const STILL = { tone: "idle", word: "차가 서 있습니다" };
export const RED = { tone: "stop", word: "차가 멈춰 있습니다" };
export const SELF = { tone: "self", word: "차가 스스로 움직입니다" };
export const NEAR = "그 화면에서 [처음] 으로 나가면 여기서 바로 몰 수 있습니다. STOP 은 여기서도 됩니다.";

const SIDE = { L: "왼쪽 바퀴", R: "오른쪽 바퀴", M: "방향 바꾸는 장치", H: "포크" };
const AGAIN = "되풀이되면 차의 전원을 껐다 켜세요.";

// a fault bit -> [what happened, what to do]
function fault(name) {
  const side = SIDE[name.slice(-1)];
  if (name === "ESTOP_INPUT") return ["비상정지 단추가 눌려 있습니다", "차의 비상정지 단추를 풀고 누르세요."];
  if (name === "COMMAND_TIMEOUT") return ["조종 신호가 늦게 와서 멈췄습니다", "자주 그러면 차 가까이에서 몰아 보세요."];
  if (name.startsWith("OVERCURRENT_")) return [`${side}에 힘이 너무 걸려 멈췄습니다`, "차가 무언가를 밀고 있지 않은지 보세요."];
  if (name.startsWith("DRIVER_FAULT_")) return [`${side} 모터가 스스로 멈췄습니다`, `걸린 것이 없는지 보세요. ${AGAIN}`];
  if (name === "DRIVER_NOT_READY") return ["모터에 전원이 들어오지 않습니다", "배터리와 주전원 스위치를 보세요."];
  if (name === "STEER_OUT_OF_RANGE") return ["뒷바퀴가 너무 많이 꺾였습니다", "바퀴를 가운데 쪽으로 돌려 놓고 누르세요."];
  if (name === "LIFT_OUT_OF_RANGE") return ["포크가 끝까지 갔습니다", "포크를 가운데 쪽으로 옮겨 놓고 누르세요."];
  if (name === "STEER_SENSOR_INVALID") return ["뒷바퀴 방향을 읽지 못합니다", AGAIN];
  if (name === "LIFT_SENSOR_INVALID") return ["포크 높이를 읽지 못합니다", AGAIN];
  if (name.startsWith("ENCODER_")) return [`${name === "ENCODER_GAP" ? "바퀴" : side} 회전을 제대로 읽지 못해 멈췄습니다`, AGAIN];
  if (name === "CURRENT_SENSE_INVALID") return ["모터 전류를 읽지 못합니다", "차의 전원을 껐다 켜세요."];
  if (name === "CYCLE_OVERRUN") return ["차 안의 제어 보드가 느려져 멈췄습니다", AGAIN];
  return null;
}

// a part of the vehicle's line -> [what happened, what to do]; the first that fits
const STOPS = [
  ["STOP 버튼(이동 중 차량 상태", ["차 소식이 끊겨 멈췄습니다", ""]],
  ["STOP 버튼", ["STOP 을 눌러 멈췄습니다", ""]],
  ["emergency_event", ["STOP 을 눌렀거나 연결이 바뀌어 멈췄습니다", ""]], // it came between the judgement and the write: the run does not tell which
  ["비상정지", ["비상정지 단추가 눌려 있습니다", "차의 비상정지 단추를 풀고 누르세요."]],
  ["바퀴가 안 돌아감", ["바퀴가 돌지 않아 멈췄습니다", "바퀴에 걸린 것을 빼고 누르세요."]],
  ["바퀴가 명령한 속도로", ["바퀴가 제대로 돌지 않아 멈췄습니다", "바퀴에 걸린 것을 빼고 누르세요."]],
  ["모터 전류가 한계", ["모터에 힘이 너무 걸려 멈췄습니다", "차가 무언가를 밀고 있지 않은지 보세요."]],
  ["차가 기울어짐", ["차가 기울어져 멈췄습니다", "차가 바로 서 있는지 보세요."]],
  ["기울기 센서", ["기울기 센서가 끊겨 멈췄습니다", AGAIN]],
  ["속도 초과", ["너무 빨라져 멈췄습니다", ""]],
  ["보드 연결 끊김", ["차 안의 제어 보드와 연결이 끊겼습니다", "보드의 USB 선과 전원을 보세요."]],
  ["보드 상태가 오지 않음", ["차 안의 제어 보드가 대답하지 않습니다", "보드의 USB 선과 전원을 보세요."]],
  ["보드로 나가는 길", ["차 안의 제어 보드가 대답하지 않습니다", "보드의 USB 선과 전원을 보세요."]],
  ["보드 재시작", ["차 안의 제어 보드가 다시 켜졌습니다", ""]],
  ["영상이 늦", ["카메라 그림이 늦어 멈췄습니다", ""]],
  ["조종 명령 만료", ["조종 신호가 끊겨 멈췄습니다", ""]],
  ["조종 권한", ["조종 신호가 끊겨 멈췄습니다", ""]],
  ["조종자 연결이 끊긴", ["조종 신호가 끊겨 멈췄습니다", ""]],
  ["조향 측정 무효", ["뒷바퀴 방향을 읽지 못해 멈췄습니다", AGAIN]],
  ["속도 측정 무효", ["바퀴 회전을 읽지 못해 멈췄습니다", AGAIN]],
];

// why: the state's why; -> {title, text}, always in plain words
export function stopWords(why) {
  const known = (Array.isArray(why?.faults) ? why.faults : []).map(fault).find(Boolean)
    ?? STOPS.find(([part]) => String(why?.text ?? "").includes(part))?.[1];
  const [title, text] = known ?? ["차가 스스로 멈췄습니다", "차 둘레를 보고 누르세요. 까닭은 [정비]에 적혀 있습니다."];
  return { title, text };
}

// While it is armed and the board's own arming waits: {text, part}, part 0..1 when the vehicle tells how far it is.
export function waitWords(why) {
  const said = String(why?.text ?? "");
  if (!said.startsWith("무장 대기")) return null;
  const n = /([\d.]+)\/([\d.]+) s/.exec(said);
  const [at, of] = n ? [Number(n[1]), Number(n[2])] : [null, null];
  const count = of > 0 ? { part: Math.min(1, at / of), left: Math.max(1, Math.ceil(of - at)) } : { part: null, left: null };
  if (said.includes("시계 확인 중")) return { text: "", ...count };
  if (said.includes("상태가 오지 않음")) return { text: "차 안의 제어 보드가 대답하지 않습니다. 보드의 USB 선과 전원을 보세요.", part: null, left: null };
  if (said.includes("멈추기를") || said.includes("정지 확인")) return { text: "차가 다 멈추기를 기다립니다.", ...count, left: null };
  if (said.includes("보드 고장") || said.includes("비상정지")) return { text: "차 안의 제어 보드가 멈춤 상태입니다.", part: null, left: null };
  return { text: "", ...count };
}

// The board's clock is checked from the moment the truck's program is up, armed or not (state.notes): seconds left, null when it is over.
export function readyIn(st) {
  const n = /시계 확인 중 ([\d.]+)\/([\d.]+) s/.exec((st?.notes ?? []).join("\n"));
  return n ? Math.max(1, Math.ceil(Number(n[2]) - Number(n[1]))) : null;
}

// That estimate goes up and down by several seconds: told as the lowest so far, on every screen.
export function createCountdown() {
  let low = null;
  return (left) => low = left === null ? null : Math.min(low ?? Infinity, left);
}
export const inWords = (left) => (left === null || left <= 2 ? "곧" : `${left}초 뒤에`);

// On the first screen: whether the truck can be driven now, else why not. st: null while no teleop program answers.
export function driveWords(st, { mine = false } = {}) {
  if (!st) return "[운전하기]를 누르면 준비한 뒤 몰 수 있습니다.";
  const notes = (st.notes ?? []).join("\n");
  if (notes.includes("MCU STATE 없음")) return "지금은 몰 수 없습니다. 차 안의 제어 보드가 대답하지 않습니다. 보드의 USB 선과 전원을 보세요.";
  if (st.lease?.holder != null && !mine) return "지금은 몰 수 없습니다. 다른 화면이 차를 쓰고 있습니다. 그 화면에서 [처음] 으로 나가면 됩니다.";
  if (notes.includes("시계 속도 확인이 범위 밖")) return "지금은 몰 수 없습니다. 차의 시계가 아직 맞지 않습니다. 몇 분 뒤 [정비]의 예전 화면에서 [이동 모드]를 눌러 프로그램을 다시 켜세요.";
  if (st.mode !== "STOPPED" && st.why?.faults?.length) {
    const w = stopWords(st.why);
    return `지금은 몰 수 없습니다. ${w.title}. ${w.text}`.trim();
  }
  if (st.teleop_allowed === false || st.drive_allowed === false) return "지금은 몰 수 없습니다. 까닭은 [정비]에 적혀 있습니다.";
  if (readyIn(st) !== null) return '몰 준비를 하고 있습니다. <span data-live="wake"></span> 몰 수 있습니다.';
  if (notes.includes("시계 확인 중")) return "몰 준비를 하고 있습니다. 곧 몰 수 있습니다."; // how long is not known yet
  return "지금 몰 수 있습니다. [운전하기]를 누르세요.";
}

// the lift's encoder, else the camera on the forks, else the lift's drive time since the camera last told
export function forkHeight(st) {
  const f = st?.fork ?? st?.lift_estimate;
  if (Number.isFinite(st?.lift_m)) return `${Math.round(st.lift_m * 100)} cm`;
  return Number.isFinite(f?.height_m) ? `약 ${Math.round(f.height_m * 100)} cm${f.source === "camera" ? "" : " (시간으로 셈)"}` : "";
}

// Why the fork buttons do nothing now; "" when they work.
export function forkWords(st) {
  const j = st?.parts?.lift_jog;
  const dirs = Array.isArray(st?.lift_dirs) ? st.lift_dirs : st?.lift_allowed ? [-1, 1] : [];
  if (dirs.length) return "";
  const why = [j?.raise?.why, j?.lower?.why, j?.why].filter(Boolean);
  if (why.some((w) => ["drive_input", "wheels_settling", "stand_unconfirmed", "motion_held"].includes(w))) return "포크는 차가 멈춰 있을 때만 움직입니다.";
  if (st?.parts?.lift === "off" || why.includes("lift_off")) return "포크가 꺼져 있습니다. [정비]의 [부품 켜고 끄기]에서 켭니다.";
  if (why.includes("release_first")) return "단추를 놓았다가 다시 누르세요.";
  if (!j && !st?.lift_allowed && st?.rear_axle_speed_mps) return "포크는 차가 멈춰 있을 때만 움직입니다.";
  return "이 차는 지금 포크를 움직일 수 없습니다. 까닭은 [정비]에 적혀 있습니다.";
}

// Why a request of the page was not taken, when it says more than "not yet"; "" otherwise.
const NOT_YET = { state_forbids_teleop: "지금은 차가 몰 수 없는 상태라고 합니다.", busy: "차가 바쁩니다. 곧 다시 해 봅니다.",
  board_not_ready: "차 안의 제어 보드가 아직 준비되지 않았습니다.", no_state: "차 안의 제어 보드가 대답하지 않습니다. 보드의 USB 선과 전원을 보세요.",
  not_stopped: "차가 다 멈추기를 기다립니다.", mission_active: "차가 하던 일이 아직 끝나지 않았습니다.",
  session_ending: "차 프로그램이 꺼지는 중입니다." };
export function refusedWords(reason) {
  const r = String(reason ?? "");
  if (r.startsWith("no_feedback")) return "차 소식이 아직 오지 않습니다.";
  return NOT_YET[r] ?? "";
}

// The battery beside the connection: null when the board tells none.
export function batteryWords(bat, wasLow = false) {
  const v = Number.isFinite(bat?.v) ? bat.v : null;
  if (v === null) return null;
  const low = Number.isFinite(bat.low_v) && v < bat.low_v + (wasLow ? 0.2 : 0); // it sags while a motor pulls
  return { low, text: low ? `${v.toFixed(1)} V 충전하세요` : `${v.toFixed(1)} V` };
}

// what holds up a truck driving over the map by itself, of its own warnings (goto.status.warning): reasons, not faults
const ON_THE_WAY = { near_slow: "장애물이 가까워 느리게 갑니다.", way_again: "길이 막혀 다시 찾습니다.", no_scans: "라이다 값이 들어오지 않아 서서 기다립니다. 다시 들어오면 이어 갑니다.",
  wait_scans: "라이다 값이 늦어 서서 기다립니다. 들어오면 이어 갑니다.", wait_place: "차 위치를 잠깐 놓쳐 서서 기다립니다. 다시 잡으면 이어 갑니다.",
  wait_state: "차의 답이 늦어 서서 기다립니다. 돌아오면 이어 갑니다.", lidar_off: "라이다가 꺼져 있어 갈 수 없습니다. [정비]의 [부품 켜고 끄기]에서 켜세요.",
  layer_dead: "장애물 계산이 멈춰 갈 수 없습니다. 팔레트 옮기기 화면에서 [다시 켜기]를 누르세요." };
export const onTheWay = (st) => {
  const { goal, status } = st?.goto ?? {};
  const said = goal?.handed && status?.goal_id === goal.goal_id ? ON_THE_WAY[status.warning] ?? "" : "";
  return said && Number.isFinite(status.waited_s) ? `${said} (${Math.floor(status.waited_s)}초째)` : said;
};
