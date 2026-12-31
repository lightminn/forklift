// What stands round the two marked places: a wide floor, a narrow aisle or a trailer (docs/plans/2026-12-27-scaled-aisle-trailer.md).
// The person says which; how wide the aisle is and how near the trailer's walls stand is measured on the made map, and each number
// can be typed over. The round takes them as tools/hwday/pallet_round.py --aisle, --beside and --drop-beside, the operating run
// the aisle alone and without a number. Pure module: page.js gives it the map's cells and draws.
//
// A place is moves.js's: [x, y, deg], the middle of the front face and the way the forks go in; metres.

import { BOX } from "./moves.js";

export const KINDS = [["wide", "넓은 곳"], ["aisle", "좁은 통로"], ["trailer", "트레일러"]];
// as tools/hwday/pallet_go.py AISLE_M, BESIDE_M (tests/unit/tools/test_hub_round.py holds them together)
export const AISLE_M = [1.7, 4.0];
export const BESIDE_M = [0.38, 3.0];
const OPPOSITE = { half: 2.0, from: 1.0, least: 8 }; // looked for so far to each side of the pallet's middle, from so far before its face; in so many of the map's rows
const POST = { half: 0.6, least: 2 }; // and a post alone, where the truck itself backs and turns: a single cell is none
const SIDES = { from: -1.0, to: 0.5, near: 0.3, least: 6 }; // the walls beside: along so much of the way in and the pallet
const TRAILER_WIDE_M = 2.5; // a wall on each side, farther apart than this: no trailer (temporary: 1.45 m is ours, 2.6 m the company's)
const LINE_M = 0.08; // cells of one wall lie within
const TURNS = Array.from({ length: 17 }, (_, i) => Math.tan(((i - 8) * Math.PI) / 180)); // a place marked by hand is some degrees off the wall

const rad = (deg) => (deg * Math.PI) / 180;
const cm = (v) => Math.round(v * 100) / 100;
const clamp = (v, [a, b]) => Math.min(b, Math.max(a, v));

// The nearest wall of [[t, d], ...] (d: how far off at t along it), its distance at t = 0: the first line ``least`` of them lie on, at
// the turn that most do. null: none.
function nearestLine(points, least) {
  let best = null;
  for (const k of TURNS) {
    const at = points.map(([t, d]) => d - k * t).sort((a, b) => a - b);
    for (let i = 0; i + least <= at.length; i += 1) {
      if (at[i + least - 1] - at[i] > LINE_M) continue;
      const on = at.slice(i).filter((v) => v <= at[i] + LINE_M);
      const off = Math.abs(k);
      if (best === null || on.length > best.n || on.length === best.n && off < best.off) best = { n: on.length, off, d: on[Math.floor(on.length / 2)] };
      break;
    }
  }
  return best?.d ?? null;
}
// of each row of the map across the way looked, the first cell
function firsts(cells, step) {
  const rows = new Map();
  for (const [t, d] of cells) {
    const k = Math.round(t / step);
    if (!(rows.get(k)?.[1] <= d)) rows.set(k, [t, d]);
  }
  return [...rows.values()];
}
const seenFrom = (cells, [x, y, deg]) => {
  const [c, s] = [Math.cos(rad(deg)), Math.sin(rad(deg))];
  return cells.map(([u, v]) => [(u - x) * c + (v - y) * s, (v - y) * c - (u - x) * s]); // along the way in, to the left of it
};

// from the pallet's face to what stands opposite; null: nothing within AISLE_M on the map. cells: the map's walls ([x, y] each), step: its cell
export function oppositeOf(cells, step, at) {
  const far = seenFrom(cells, at).filter(([a, l]) => -a >= OPPOSITE.from && -a <= AISLE_M[1] + step && Math.abs(l) <= OPPOSITE.half).map(([a, l]) => [l, -a]);
  const rows = firsts(far, step), wall = nearestLine(rows, OPPOSITE.least);
  const near = rows.filter(([l]) => Math.abs(l) <= POST.half).map(([, d]) => d).sort((a, b) => a - b);
  const post = near.find((d, i) => near[i + POST.least - 1] - d <= LINE_M) ?? null;
  const d = wall === null || post === null ? wall ?? post : post < wall - LINE_M ? post : wall; // of one wall, its line
  return d === null ? null : cm(d); // the middle of its cell: a wall of a map the truck made stands up to a cell nearer than it is (198 cm were 194, 2026-12-27)
}
// from the pallet's middle line to the walls, [left, right] as the truck goes in; null: not between two walls of a trailer
export function besideOf(cells, step, at) {
  const mid = BOX.deep / 2;
  const near = seenFrom(cells, at).filter(([a, l]) => a >= SIDES.from && a <= SIDES.to && Math.abs(l) >= SIDES.near && Math.abs(l) <= TRAILER_WIDE_M);
  const [left, right] = [1, -1].map((side) => nearestLine(firsts(near.filter(([, l]) => l * side > 0).map(([a, l]) => [a - mid, l * side]), step), SIDES.least));
  if (left === null || right === null || left + right > TRAILER_WIDE_M) return null;
  return [cm(left - step / 2), cm(right - step / 2)]; // the wall is somewhere in its cell: its near side
}

const SAME_M = 0.3; // a place as near to one of the job before is that one
const PLACES = { pallet: ["pallet_left", "pallet_right"], drop: ["drop_left", "drop_right"] };

export function createPlaceKind() {
  let kind = "wide";
  let typed = {}; // over what was measured; null: emptied by the person
  let got = {};
  let was = null;
  let last = null; // {kind, places} of the job begun last
  let fresh = true; // nothing chosen for these places yet
  const value = (what) => (what in typed ? typed[what] : got[what] ?? null);
  const pair = (where) => { // a wall on one side alone: the other as far as the round takes
    const v = PLACES[where].map(value);
    return v.every((x) => x === null) ? null : v.map((x) => x ?? BESIDE_M[1]);
  };
  return {
    get kind() { return kind; },
    choose(k) { if (KINDS.some(([x]) => x === k)) [kind, fresh] = [k, false]; },
    clear() { [kind, typed, was, got, fresh] = ["wide", {}, null, {}, true]; },
    begun(places) { last = { kind, places: places.map((p) => [...p]) }; },
    // both places are marked: back between those of the job before, it is where that one was
    marked(pallet, drop) {
      if (!fresh) return;
      fresh = false;
      if (last && [pallet, drop].every((p) => last.places.some((q) => Math.hypot(p[0] - q[0], p[1] - q[1]) <= SAME_M))) kind = last.kind;
    },
    value,
    // a number of the person's, in metres; null: none
    type(what, m) {
      typed[what] = m !== null && Number.isFinite(m) && m > 0 ? m : null;
      if (what === "aisle" && typed.aisle === null) delete typed.aisle; // emptied: what the map says again; beside a place, emptied is no wall there
    },
    // the places and the map (its picture, to know it by) as they are now; what was typed for a place goes with it when it is moved
    measure(map, cells, step, { pallet, drop }) {
      if (was && was.map === map && String(was.pallet) === String(pallet) && String(was.drop) === String(drop)) return;
      for (const [k, p] of [["pallet", pallet], ["drop", drop]]) if (was && String(was[k]) !== String(p)) for (const x of [...PLACES[k], ...(k === "pallet" ? ["aisle"] : [])]) delete typed[x];
      was = { map, pallet: pallet && [...pallet], drop: drop && [...drop] };
      const opposite = (p) => p && oppositeOf(cells, step, p);
      got = { aisle: opposite(pallet) ?? opposite(drop) ?? null }; // the truck lines up by it before the pallet alone (pallet_go.py); put down, it drives by the map
      for (const [k, p] of [["pallet", pallet], ["drop", drop]]) [got[PLACES[k][0]], got[PLACES[k][1]]] = (p && besideOf(cells, step, p)) ?? [null, null];
    },
    // what the round is told, {} for a wide floor; null: the number it needs is neither on the map nor typed
    fields() {
      if (kind === "wide") return {};
      if (kind === "aisle") return value("aisle") === null ? null : { aisle: clamp(value("aisle"), AISLE_M) };
      const [a, b] = ["pallet", "drop"].map((k) => pair(k)?.map((v) => clamp(v, BESIDE_M)) ?? null);
      return a === null && b === null ? null : { ...(a && { beside: a }), ...(b && { drop_beside: b }) };
    },
    // measured lines to draw on the map: [[from, to, "198 cm"], ...]
    rules() {
      if (!was || kind === "wide") return [];
      const out = [];
      const line = ([x, y, deg], from, to, m) => {
        const [c, s] = [Math.cos(rad(deg)), Math.sin(rad(deg))];
        const P = ([a, l]) => [x + a * c - l * s, y + a * s + l * c];
        out.push([P(from), P(to), `${Math.round(m * 100)} cm`]);
      };
      if (kind === "aisle") {
        const d = value("aisle");
        if (d !== null && was.pallet) line(was.pallet, [0, 0], [-d, 0], d);
        return out;
      }
      for (const k of ["pallet", "drop"]) {
        if (!was[k]) continue;
        const [l, r] = PLACES[k].map(value);
        if (l !== null) line(was[k], [BOX.deep / 2, 0], [BOX.deep / 2, l], l);
        if (r !== null) line(was[k], [BOX.deep / 2, 0], [BOX.deep / 2, -r], r);
      }
      return out;
    },
    // what is said under the numbers; "" when they are as measured and nothing is to be known
    says() {
      if (kind === "aisle") {
        const d = value("aisle");
        if (d === null) return "지도에서 맞은편 벽을 찾지 못했습니다. 팔레트 앞면에서 맞은편까지를 재서 적으세요.";
        if (d < AISLE_M[0]) return `${AISLE_M[0]} m 보다 좁으면 차가 돌지 못할 수 있습니다.`;
        if (d > AISLE_M[1]) return `${AISLE_M[1]} m 보다 넓으면 [넓은 곳]으로 하면 됩니다.`;
        return "지도에서 잰 값입니다. 틀리면 고치세요.";
      }
      if (kind !== "trailer") return "";
      const all = ["pallet", "drop"].map((k) => PLACES[k].map(value));
      if (all.flat().every((v) => v === null)) return "지도에서 트레일러 벽을 찾지 못했습니다. 트레일러 안에 있는 자리만, 팔레트 가운데에서 양쪽 벽까지를 재서 적으세요.";
      if (all.flat().some((v) => v !== null && v < BESIDE_M[0])) return `벽이 팔레트 가운데에서 ${BESIDE_M[0] * 100} cm 보다 가까우면 차가 들어가지 못할 수 있습니다.`;
      return "지도에서 잰 값입니다. 틀리면 고치세요. 빈칸은 벽이 없는 자리입니다.";
    },
  };
}

// ------------------------------------------------------------------ on the last card
const field = (what, label) => `<label>${label}<span><input type="number" inputmode="decimal" min="1" step="1" data-gap="${what}" aria-label="${label} cm">cm</span></label>`;
// The camera itself needs 2.1 m to stand where it reads the pallet. Coming round to there and going in was finished in the mock at 2.5 and
// 2.6 m, and since 2026-12-31 at 2.4 m too, not at 2.35 m (docs/plans/2026-12-31-narrow-aisle-approach.md)
export const CAMERA_AISLE_M = 2.4;
const NO_TRAILER = "트레일러는 운용 모드로 아직 못 합니다. [정비]에서 '한 바퀴'로 바꾸면 고를 수 있습니다.";
// kind: the one chosen; run: the operating run moves the pallets. The numbers go into the fields, and says() into data-live="kind", by page.js
// aisle: its measured width, for the operating run
export function kindView(kind, { run = false, aisle = null } = {}) {
  const buttons = KINDS.map(([k, name]) => `<button type="button" data-act="kind" data-kind="${k}" aria-pressed="${k === kind}"${run && k === "trailer" ? " disabled" : ""}>${name}</button>`).join("");
  const tight = run && kind === "aisle" && aisle !== null && aisle < CAMERA_AISLE_M
    ? `<p class="note">지도에서 잰 통로 폭이 ${aisle.toFixed(2)} m 입니다. ${CAMERA_AISLE_M} m 보다 좁으면 운용 모드는 도중에 설 수 있습니다. '한 바퀴'는 됩니다. <button type="button" class="link" data-act="moveby" data-by="round">한 바퀴로 바꾸기</button></p>` : "";
  const more = run ? `${tight}<p class="note">${kind === "aisle" ? "통로의 벽은 차가 지도와 라이다로 스스로 봅니다. " : ""}${NO_TRAILER}</p>`
    : kind === "aisle" ? `<div class="sizes one">${field("aisle", "팔레트 앞면에서 맞은편까지")}</div>`
      : kind === "trailer" ? `<div class="sizes two">${field("pallet_left", "집을 자리 왼쪽 벽")}${field("pallet_right", "집을 자리 오른쪽 벽")}${field("drop_left", "내릴 자리 왼쪽 벽")}${field("drop_right", "내릴 자리 오른쪽 벽")}</div>` : "";
  return `<div class="kinds" role="group" aria-label="팔레트가 있는 곳">${buttons}</div>${more}${run || kind === "wide" ? "" : '<p class="note" data-live="kind"></p>'}`;
}
