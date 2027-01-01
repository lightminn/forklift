// The platforms of a map (docs/design/2026-12-24-console-prototype): low boxes the LiDAR passes over, drawn by a person and kept with
// the map. Drawn corner to corner along the wall beside, then moved, turned, or an edge pulled. Pure module: page.js gives
// it the finger in map metres and draws.
//
// {id, x, y, deg, deep, wide, high}: the middle on the map, deep along deg, wide across it, high above the floor; metres.
// measured: the camera put it where it is; moved or turned by hand since, it did not. The round tool asks before it puts a pallet on one it
// does not see and nobody measured (tools/hwday/pallet_put.py).
// unseen: the edges the truck could not see as it went round to measure it: where it guesses them, until a person sets them.

const rad = (deg) => (deg * Math.PI) / 180;
const cm = (v) => Math.round(v * 100) / 100;
export const LEAST = 0.1; // smaller is no platform: the press of a finger that slipped
export const MOST = 100; // as live/site_platforms.py MOST_M
export const HIGH = 0.1; // the height a new one starts with
const NEAR_M = 0.8; // the walls that give a new one its direction
const FLUSH_M = 0.08; // an edge so near a wall stands against it

// map metres into the platform's own frame (a along deg, b across) and back
export const into = (p, [x, y]) => {
  const [c, s] = [Math.cos(rad(p.deg)), Math.sin(rad(p.deg))];
  return [(x - p.x) * c + (y - p.y) * s, (y - p.y) * c - (x - p.x) * s];
};
export const outOf = (p, [a, b]) => {
  const [c, s] = [Math.cos(rad(p.deg)), Math.sin(rad(p.deg))];
  return [p.x + a * c - b * s, p.y + a * s + b * c];
};
export const inside = (p, at) => { const [a, b] = into(p, at); return Math.abs(a) <= p.deep / 2 && Math.abs(b) <= p.wide / 2; };
// The platform a pallet marked at [x, y, deg] (the middle of its face, the way the forks go in) stands on, by the pallet's middle
// as tools/hwday/pallet_go.py stands_on; null: the floor
const LEAST_HIGH = 0.02;
export const under = (list, [x, y, deg], box) => list.find((p) => p.high >= LEAST_HIGH && inside(p, [x + (box.deep / 2) * Math.cos(rad(deg)), y + (box.deep / 2) * Math.sin(rad(deg))])) ?? null;
// a place [x, y, deg] on the platform ``was``, on the same platform ``p`` as it is now, which may name another of its sides the front
export const along = (was, p, [x, y, deg], box) => {
  const turn = p.deg - was.deg - 90 * Math.round((p.deg - was.deg) / 90);
  return settle(p, [...outOf({ ...p, deg: turn }, into({ ...was, deg: 0 }, [x, y])), deg + turn], box);
};
// A place to put down on ``p``, set square to it with the face just inside the edge the truck comes over: further in than 8 cm the
// truck meets the platform before the forks are in. The way it was marked says which edge. As it was on one too small for that.
const LIP = [0.01, 0.07];
const mm = (v) => Math.round(v * 1000) / 1000;
export function settle(p, at, box) {
  const turn = 90 * Math.round((at[2] - p.deg) / 90);
  const [c, s] = [Math.round(Math.cos(rad(turn))), Math.round(Math.sin(rad(turn)))];
  const [a, b] = into(p, at);
  const [long, across] = c ? [p.deep / 2, p.wide / 2] : [p.wide / 2, p.deep / 2];
  const most = Math.min(LIP[1], 2 * long - box.deep / 2 - 0.01); // the pallet's middle stays over it
  if (most < LIP[0]) return at;
  const deg = Math.round((((p.deg + turn + 540) % 360) - 180) * 10) / 10;
  const side = Math.max(0, across - box.half);
  let [u, v] = [a * c + b * s, b * c - a * s];
  const fits = (eps) => u + long >= LIP[0] - eps && u + long <= most + eps && Math.abs(v) <= side + eps;
  if (deg === at[2] && fits(0.002)) return at; // as it was set before, its millimetres rounded
  if (u + long < LIP[0] || u + long > most) u = (LIP[0] + most) / 2 - long;
  if (Math.abs(v) > side) v = Math.sign(v) * side;
  return [...outOf(p, [u * c - v * s, u * s + v * c]).map(mm), deg];
}
export const EDGES = { front: [-1, 0], back: [1, 0], left: [0, 1], right: [0, -1] };
export const edgeAt = (p, e) => outOf(p, [EDGES[e][0] * p.deep / 2, EDGES[e][1] * p.wide / 2]);
export const turnAt = (p, scale) => outOf(p, [p.deep / 2 + 34 / scale, p.wide / 2 + 34 / scale]);

// The direction of the wall by a place, 0 to 90 degrees (a box has four such), or null where too little of one is near: the
// turn at which the cells fall on the fewest lines.
export function wallAngle(cells, [x, y], within = NEAR_M) {
  const near = cells.filter(([u, v]) => Math.hypot(u - x, v - y) < within);
  if (near.length < 6) return null;
  const lines = (deg) => {
    const [c, s] = [Math.cos(rad(deg)), Math.sin(rad(deg))];
    const n = new Map();
    for (const [u, v] of near) for (const k of [`a${Math.round((u * c + v * s) / 0.05)}`, `b${Math.round((v * c - u * s) / 0.05)}`]) n.set(k, (n.get(k) ?? 0) + 1);
    return [...n.values()].reduce((sum, k) => sum + k * k, 0);
  };
  let best = [0, -1];
  for (let deg = 0; deg < 90; deg += 1) { const got = lines(deg); if (got > best[1]) best = [deg, got]; }
  return best[0];
}

// as the hub keeps one (live/site_platforms.py), and back
export const toKeep = (p) => ({ id: p.id, pose: [p.x, p.y, rad(p.deg)], depth_m: p.deep, width_m: p.wide, surface_m: p.high, ...(p.unseen?.length ? { unseen: [...p.unseen] } : {}), ...(p.measured ? { measured: true } : {}) });
export const asDrawn = ({ id, pose, depth_m, width_m, surface_m, unseen, measured: by }) => ({ id, x: pose[0], y: pose[1], deg: Math.round((pose[2] * 1800) / Math.PI) / 10, deep: depth_m, wide: width_m, high: surface_m, ...(unseen?.length ? { unseen } : {}), ...(by ? { measured: true } : {}) });
const setBy = (p, ...edges) => { if (p.unseen) p.unseen = p.unseen.filter((e) => !edges.includes(e)); };

// What the camera has before the truck (tools/hwday/pallet_look.py platform: metres and rad from the rear axle), as platforms on the
// map, the truck standing at ``truck`` [x, y, rad]: one or two, a board with a step at its far end being two. One drawn there already,
// ``picked`` before the others, is measured anew instead of a second one put on it. A picked one more than PICKED_M away is another platform.
const PICKED_M = 0.6;
export function measured(got, truck, list, picked, newId) {
  const t = { x: truck[0], y: truck[1], deg: (truck[2] * 180) / Math.PI };
  const seen = got.parts?.length ? got.parts : [[got.front[0], got.front[1], got.front[2], null, got.width_m]];
  const left = [...list].sort((a, b) => (b.id === picked) - (a.id === picked));
  return seen.map(([x, y, w, deep, wide]) => {
    const deg = t.deg + (w * 180) / Math.PI;
    const p = { x: 0, y: 0, deg: Math.round((((deg + 540) % 360) - 180) * 10) / 10, deep, wide: cm(wide), high: cm(Math.max(0.01, got.surface_m)) };
    const place = (d) => { // its middle; where the far end is not seen the measured point is the front edge's
      const at = deep === null ? [x + (d / 2) * Math.cos(w), y + (d / 2) * Math.sin(w)] : [x, y];
      return outOf(t, at).map(cm);
    };
    const at = place(deep ?? wide);
    const over = (q) => inside(q, at) || inside({ ...p, x: at[0], y: at[1], deep: deep ?? wide }, [q.x, q.y]);
    const k = left.findIndex((q) => over(q) || q.id === picked && Math.hypot(q.x - at[0], q.y - at[1]) < PICKED_M);
    const old = k < 0 ? null : left.splice(k, 1)[0];
    const across = old && Math.abs(Math.sin(rad(old.deg - p.deg))) > Math.SQRT1_2;
    const d = cm(deep ?? (old ? (across ? old.wide : old.deep) : wide));
    const [px, py] = place(d);
    const far = old && ["back", "left", "front", "right"][(Math.round((p.deg - old.deg) / 90) + 8) % 4]; // the side of it that is its far one from here
    const guess = deep === null && (!old || old.unseen?.includes(far)); // nobody said how deep
    return { ...p, id: old?.id ?? newId(), x: px, y: py, deep: d, measured: true, ...(guess ? { unseen: ["back"] } : {}) };
  });
}
// whether the truck drove between two states of the console: by the wheels' counts, else by its place. Standing, its place on the map alone may be put right by some cm
const DROVE = 2000, WENT_M = 0.1, WENT_RAD = 0.05; // counts: 4 mm (409600 a turn); standing they go up to 0.3 mm either way
export function drove(was, now, from, to) {
  const counts = (s) => (s?.parts?.mt?.wheels ?? []).map((w) => w.count);
  const [a, b] = [counts(was), counts(now)];
  if (a.length && a.length === b.length && [...a, ...b].every(Number.isFinite)) return a.some((v, i) => Math.abs((b[i] - v) | 0) > DROVE);
  return Boolean(from && to) && (Math.hypot(to[0] - from[0], to[1] - from[1]) > WENT_M || Math.cos(to[2] - from[2]) < Math.cos(WENT_RAD));
}
const LACKS = { nothing: "앞에 플랫폼이", front: "플랫폼의 앞 모서리가", left: "플랫폼의 왼쪽 옆이", right: "플랫폼의 오른쪽 옆이" };
const lackWord = (lacks, was = false) => {
  if (lacks[0] === "fit") return `보이는 모양이 네모난 플랫폼과 잘 안 ${was ? "맞았" : "맞"}습니다.`;
  const what = lacks.includes("left") && lacks.includes("right") ? "플랫폼의 양옆이" : LACKS[lacks[0]] ?? "플랫폼의 앞 모서리와 양옆이 한 번에";
  return `${what} 안 ${was ? "보였습니다" : "보입니다"}.`;
};
// ``at``: {looks, lacks} the hub tells while it looks; none: it has not begun to
// its own drive waits for [이어 가기]: not one that was sent somewhere before it (drive_run.py names itself so)
export const heldScan = (goal) => Boolean(goal?.waiting?.press && String(goal.setter).startsWith("hwday-drive-"));
export const seeingWord = (at) => (at?.looks ? `카메라로 ${at.looks + 1}번째 보는 중입니다. 앞에서는 ${lackWord(at.lacks ?? [], true)}` : "카메라로 재는 중입니다. 카메라를 켜면 십여 초 걸립니다.");
const CAMERA_KO = { round_running: "한 바퀴가 도는 동안에는 잴 수 없습니다.", measuring: "재는 중입니다.",
  round_not_drive_mode: "지도 위 이동 화면에서만 잴 수 있습니다.", moved: "재는 동안 차가 움직였습니다. 서 있을 때 다시 누르세요.", no_place: "차가 지도의 어디에 있는지 모릅니다. 먼저 차 위치를 잡으세요." };
const NOT_SEEN = "platform_not_seen";
const notSeen = (lacks) => `${lackWord(lacks)} [차가 돌면서 재기]를 누르면 차가 다가가 여러 자리에서 봅니다. 고른 플랫폼이 있으면 바로 그리로 가고, 없으면 지도에서 누른 곳으로 갑니다. 손으로 옮기려면 플랫폼 앞 1 m 안팎에 마주 서서 다시 누르세요.`;
export const cameraWord = (why) => String(why).startsWith(NOT_SEEN) ? notSeen(String(why).slice(NOT_SEEN.length + 1).split(",")) : CAMERA_KO[why] ?? (String(why).startsWith("camera") ? "카메라가 답하지 않습니다. 잠시 뒤 다시 누르세요." : "카메라로 재지 못했습니다. 다시 누르세요.");

// The truck goes round one and measures it (hub_round.py scan_start): what to ask for, by the picked one or the point touched. One
// drawn there is measured anew; the hub names a second rectangle of it with -2 and so on.
export function scanAsk(p, at, list, newId) {
  const on = p ?? list.find((q) => inside(q, at));
  return { id: on ? on.id.replace(/-[2-4]$/, "") : newId(), at: (at ?? [p.x, p.y]).map(cm) };
}
const GUESSED = "점선으로 그린 변은 차가 못 본 곳이라 추정한 자리입니다. 실제로는 더 길 수 있어, 지도에서 이동할 때 그 너머 80 cm 까지 비켜 갑니다. 재 보고 끌어서 고치면 그 자리까지만 비켜 갑니다.";
// what is asked of a person, or tells that the truck is out of reach, before the card of a platform being gone round
export const overScan = (card) => Boolean(card.gone || card.lost || card.pick === "place");
export function scanWord({ ok, why = null, unseen = [], drawn = false }) {
  if (!ok) return { word: `${why ?? "재다가 멈췄습니다"}.${drawn ? " 그때까지 본 만큼 그려 두었습니다." : ""}`, warn: true };
  return { word: unseen.length ? `차가 돌면서 쟀습니다. ${GUESSED}` : "차가 사방을 돌면서 쟀습니다. 다르면 끌어서 고치세요.", warn: false };
}

// what one hand changed, put onto what is kept by now (another page may have changed the rest); null: removed meanwhile
export function putOnto(was, p, kept) {
  if (!was) return p;
  if (!kept) return null;
  return { ...kept, ...Object.fromEntries(Object.entries(p).filter(([k, v]) => was[k] !== v)) };
}

export function createPlatforms({ walls = () => [], newId }) {
  let list = [];
  let picked = null;
  let drag = null;
  let was = null; // the held one as it was taken
  const of = (id) => list.find((p) => p.id === id) ?? null;
  // the edge being pulled, set against a wall that runs along it
  const flush = (p, a, b, along) => {
    const cells = walls().map((w) => into(p, w));
    const v = along ? a : b;
    const near = cells.filter(([u, w]) => Math.abs((along ? u : w) - v) < FLUSH_M && Math.abs(along ? w : u) < (along ? p.wide : p.deep) / 2);
    if (near.length < 4) return v;
    const mean = near.reduce((sum, c) => sum + (along ? c[0] : c[1]), 0) / near.length;
    return mean;
  };
  const fit = (p, lo, hi) => { // its two corners in its own frame: the middle and the size
    [p.x, p.y] = outOf(p, [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2]).map(cm);
    [p.deep, p.wide] = [cm(Math.abs(hi[0] - lo[0])), cm(Math.abs(hi[1] - lo[1]))];
  };
  return {
    get list() { return list; },
    get picked() { return of(picked); },
    set(next) { // as the hub keeps them; not under a hand
      if (drag) return;
      list = next.map((p) => ({ ...p }));
      if (!of(picked)) picked = null;
    },
    get was() { return was; },
    pick(id) { picked = of(id)?.id ?? null; },
    remove(id = picked) {
      list = list.filter((p) => p.id !== id);
      if (picked === id) picked = null;
    },
    size(what, v) { // typed, metres
      const p = of(picked);
      was = p && { ...p };
      if (p && ["deep", "wide", "high"].includes(what) && Number.isFinite(v) && v > 0) {
        p[what] = Math.min(MOST, Math.max(0.01, cm(v)));
        setBy(p, ...({ deep: ["front", "back"], wide: ["left", "right"] }[what] ?? []));
      }
      return p;
    },
    down(at, scale) {
      this.take(at, scale);
      was = drag.how === "draw" ? null : { ...of(drag.id) };
    },
    take(at, scale) {
      const reach = 24 / scale;
      const far = (q) => Math.hypot(q[0] - at[0], q[1] - at[1]);
      const near = (q) => far(q) < reach;
      const p = of(picked);
      if (p && near(turnAt(p, scale))) {
        const [a, b] = into(p, at);
        drag = { id: p.id, how: "turn", off: Math.atan2(b, a) };
        return;
      }
      const edge = p && Object.keys(EDGES).find((e) => near(edgeAt(p, e)) && far(edgeAt(p, e)) < far([p.x, p.y])); // a small one is moved by its middle
      if (edge) { drag = { id: p.id, how: edge }; return; }
      const on = [...list].reverse().find((q) => inside(q, at));
      if (on) {
        picked = on.id;
        drag = { id: on.id, how: "move", from: [on.x - at[0], on.y - at[1]] };
        return;
      }
      const made = { id: newId(), x: at[0], y: at[1], deg: wallAngle(walls(), at) ?? 0, deep: 0, wide: 0, high: HIGH };
      list = [...list, made];
      picked = made.id;
      drag = { id: made.id, how: "draw", from: at };
    },
    move(at) {
      const p = drag && of(drag.id);
      if (!p) return;
      if (drag.how === "move") [p.x, p.y] = [cm(at[0] + drag.from[0]), cm(at[1] + drag.from[1])];
      else if (drag.how === "turn") {
        const d = ((Math.atan2(at[1] - p.y, at[0] - p.x) - drag.off) * 180) / Math.PI;
        const wall = wallAngle(walls(), [p.x, p.y], Math.max(p.deep, p.wide) / 2 + 0.3);
        const by = wall === null ? null : wall + 90 * Math.round((d - wall) / 90);
        p.deg = by !== null && Math.abs(d - by) < 6 ? by : Math.round(d * 10) / 10;
      } else if (drag.how === "draw") {
        const f = { ...p, x: drag.from[0], y: drag.from[1] };
        const [a, b] = into(f, at);
        [p.x, p.y] = drag.from;
        fit(p, [Math.min(0, a), Math.min(0, b)], [Math.max(0, a), Math.max(0, b)]);
      } else {
        const [ea, eb] = EDGES[drag.how];
        const [a, b] = into(p, at);
        const [lo, hi] = [[-p.deep / 2, -p.wide / 2], [p.deep / 2, p.wide / 2]];
        if (ea) (ea > 0 ? hi : lo)[0] = ea * Math.max(LEAST - p.deep / 2, ea * flush(p, a, b, true));
        else (eb > 0 ? hi : lo)[1] = eb * Math.max(LEAST - p.wide / 2, eb * flush(p, a, b, false));
        fit(p, lo, hi);
        setBy(p, drag.how);
      }
    },
    up() { // the platform changed, to keep; null when nothing was
      const p = drag && of(drag.id);
      const how = drag?.how;
      drag = null;
      if (!p) return null;
      if (how === "draw" && (p.deep < LEAST || p.wide < LEAST)) { this.remove(p.id); return null; }
      if (was && JSON.stringify(was) === JSON.stringify(p)) return null; // only looked at: another page's change of it stands
      if (how === "move" || how === "turn") p.measured = false; // where a hand put it
      return p;
    },
    add(p) { list = [...list.filter((q) => q.id !== p.id), { ...p }]; },
    put(p) { list = list.map((q) => (q.id === p.id ? { ...p } : q)); },
    letgo() { // a second finger: the map is meant, the platform is where it was
      if (drag?.how === "draw") this.remove(drag.id);
      else if (drag) list = list.map((p) => (p.id === drag.id ? was : p));
      drag = null;
    },
    get held() { return drag !== null; },
  };
}

export const LOST = '<p class="warn">플랫폼을 저장하지 못해 되돌렸습니다. 연결을 보고 다시 하세요.</p>';
const field = (what, label) => `<label>${label}<span><input type="number" inputmode="decimal" min="1" step="1" data-size="${what}" aria-label="${label} cm">cm</span></label>`;
// what the truck does with a pallet on a platform so high, picking up and putting down each by its own limit
function goodFor(high, max, put) {
  const [picks, puts] = [max, put].map((most) => most !== null && high <= most + 1e-9);
  const upTo = (most) => `높이 ${Math.floor(most * 100 + 1e-6)} cm 까지`;
  if (picks && puts) return '<p class="note">이 위의 팔레트를 집고, 이 위에 내려놓을 수 있습니다.</p>';
  if (picks) return `<p class="note">이 위에 놓인 팔레트를 집을 수 있습니다. 내려놓기는 ${put === null ? "아직 바닥에만" : `${upTo(put)}만`} 됩니다.</p>`;
  if (puts) return `<p class="note">이 위에 내려놓을 수 있습니다. 집기는 ${max === null ? "아직 바닥에서만" : `${upTo(max)}만`} 됩니다.</p>`;
  if (max === null && put === null) return '<p class="note">아직은 피해 다니기만 합니다. 팔레트는 바닥에서만 집고 내립니다.</p>';
  const can = [max !== null && `집기는 ${upTo(max)}`, put !== null && `내려놓기는 ${upTo(put)}`].filter(Boolean).join(", ");
  return `<p class="warn">플랫폼이 높습니다. ${can} 됩니다. 이 플랫폼은 피해 다니기만 합니다.</p>`;
}
// max, put: the highest surface a pallet is picked up from and put down on (metres), null where none is
export function platformView(p, { max = null, put = null, count = 0, failed = false, camera = null, scan = null }) {
  // scan: {running, cut, press, looks, spot} of the truck going round one, null where it cannot be sent; spot: the point is asked for
  if (scan?.running && scan.cut) return { title: "차와 잠깐 끊겨 기다리고 있습니다", text: "다시 이어지면 멈춘 자리에서 이어서 잽니다. 지금까지 본 것은 그대로 있습니다.", side: [["platstop", "그만하기"]] };
  if (scan?.running && scan.press) return { title: "지켜보는 신호가 끊겨 서 있습니다", text: "주변을 보고 [이어 가기]를 누르면 이어서 잽니다.", go: { label: "이어 가기", act: "spoton", moves: true }, side: [["platstop", "그만하기"]] };
  if (scan?.running) {
    return { tone: "auto", word: "스스로 움직이는 중입니다", title: "플랫폼 둘레를 돌며 재고 있습니다", text: `${scan.looks ? `지금까지 ${scan.looks}곳에서 봤습니다. ` : ""}사방을 다 보면 끝납니다. 본 만큼 지도에 그립니다.`, side: [["platstop", "그만하기"]] };
  }
  if (scan?.spot) return { title: "잴 플랫폼을 누르세요", text: "지도에서 플랫폼의 가운데쯤을 한 번 누르면 차가 둘레를 돌며 잽니다.", side: [["platnospot", "그만두기"]] };
  // camera: {busy, at, word, warn} of the press that measures, null where the camera is another's (the operating run's)
  const word = camera?.busy ? `<p class="note">${seeingWord(camera.at)}</p>` : camera?.word ? `<p class="${camera.warn ? "warn" : "note"}">${camera.word}</p>` : "";
  const lost = (failed ? LOST : "") + word;
  const see = camera && !camera.busy ? [["platsee", "카메라로 재어 넣기"], ...(scan ? [["platround", "차가 돌면서 재기"]] : [])] : [];
  if (!p) {
    return { title: "플랫폼을 그리세요", text: "지도에서 플랫폼이 놓인 자리를 모서리에서 맞은편 모서리까지 끕니다.",
      mid: lost + (count ? '<p class="note">그려 둔 것을 누르면 고칠 수 있습니다.</p>' : ""), go: { label: "다 그렸습니다", act: "platdone" }, side: see };
  }
  const flat = Math.abs(Math.cos(rad(p.deg))) >= Math.SQRT1_2 - 1e-9; // 가로 is the side that lies across the picture
  return { title: "플랫폼", text: "차는 이 자리를 피해 다닙니다. 크기를 재서 적으면 더 정확합니다.",
    mid: `${lost}<div class="sizes">${field(flat ? "deep" : "wide", "가로")}${field(flat ? "wide" : "deep", "세로")}${field("high", "높이")}</div>${goodFor(p.high, max, put)}${p.unseen?.length && !word.includes(GUESSED) ? `<p class="note">${GUESSED}</p>` : ""}`,
    go: { label: "다 그렸습니다", act: "platdone" }, side: [...see, ["platdel", "이 플랫폼 지우기"]] };
}
