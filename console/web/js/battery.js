// The battery chip in the top bar, on every tab. The low line comes with the state (config/real/battery.yaml low_v);
// it only colours the screen. The voltage sags while a motor pulls, so low clears HYST_V above the line.
const HYST_V = 0.2;

export function batteryChip(bat, wasLow = false) {
  if (!bat) return null; // a back end without a battery reading
  const v = Number.isFinite(bat.v) ? bat.v : null;
  const line = Number.isFinite(bat.low_v) ? bat.low_v : null;
  if (v === null) return { low: false, tone: "", text: "배터리 — V", title: "보드가 전압을 아직 안 보냄" };
  const low = line !== null && (v < line || (wasLow && v < line + HYST_V));
  const about = bat.measured ? "" : "약 ";
  return {
    low, tone: low ? "crit" : "",
    text: low ? `배터리 낮음 ${about}${v.toFixed(1)} V` : `배터리 ${about}${v.toFixed(1)} V`,
    title: [line === null ? "" : `${line.toFixed(1)} V 아래면 빨갛게 표시(차를 멈추지는 않음)`,
      bat.measured ? "" : "멀티미터로 맞춰 보지 않은 환산값"].filter(Boolean).join(" · "),
  };
}
