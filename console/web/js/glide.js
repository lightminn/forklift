// The truck between two words of the vehicle: its place comes ten times a second and the page draws sixty, so it is drawn
// where it is by now -- the last place carried on by its speed and turn -- and never later than it is known. What a new
// word or a new placing puts right is taken in over a few frames, not in one. Display only, and pure: the caller's clock.

export const AHEAD_MS = 300; // with no new word it goes no further than this
const SOFT_MS = 80; // how fast what was wrong goes away
const JUMP_M = 1.5; // further off than this it is another place, not a correction
const CLOCKS = 60; // receipts the vehicle's clock is told by

export const over = (f, [x, y, a]) => { // the pose f * p
  const [c, s] = [Math.cos(f[2]), Math.sin(f[2])];
  return [f[0] + x * c - y * s, f[1] + x * s + y * c, f[2] + a];
};
const back = ([x, y, a]) => [-x * Math.cos(a) - y * Math.sin(a), x * Math.sin(a) - y * Math.cos(a), -a];
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const gap = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) + Math.abs(wrap(a[2] - b[2]));

export function createGlide() {
  let clocks = []; // receipt minus sending, on the vehicle's clock: the least of them is the way here without a wait
  let last = null; // {at, stamp, pose, v, w} in the odometry's frame
  let run = null; // which odometry
  let frame = [0, 0, 0]; // the odometry's frame on the picture
  let off = [0, 0, 0]; // what is still to be put right, on the picture
  let offAt = 0;

  const carried = (now) => {
    const t = Math.min(Math.max(0, now - last.at), AHEAD_MS) / 1000;
    const [x, y, a] = last.pose;
    const mid = a + (last.w * t) / 2;
    return [x + last.v * t * Math.cos(mid), y + last.v * t * Math.sin(mid), a + last.w * t];
  };
  const left = (now) => off.map((v) => v * Math.exp(-(now - offAt) / SOFT_MS));
  const at = (now) => {
    const [p, o] = [over(frame, carried(now)), left(now)];
    return [p[0] + o[0], p[1] + o[1], p[2] + o[2]];
  };
  function change(now, how) { // what is drawn now stays where it is, and goes over to the new
    const was = last && at(now);
    how();
    const is = over(frame, carried(now));
    off = was ? [was[0] - is[0], was[1] - is[1], wrap(was[2] - is[2])] : [0, 0, 0];
    if (Math.hypot(off[0], off[1]) > JUMP_M || Math.abs(off[2]) > 1) off = [0, 0, 0];
    offAt = now;
  }

  return {
    // pose [x, y, yaw] measured at stampS of the vehicle's clock, sent at sentS, come at ``now`` (ms); speed: its own, m/s, or null
    feed(pose, stampS, now, { sentS = stampS, speed = null, odometry = "" } = {}) {
      if (run !== odometry) [run, last] = [odometry, null];
      if (last?.stamp === stampS) return;
      clocks = [...clocks, now - sentS * 1000].slice(-CLOCKS);
      const dt = last ? stampS - last.stamp : 0;
      let [v, w] = [0, 0];
      if (dt > 0.02 && dt < 0.5) {
        w = wrap(pose[2] - last.pose[2]) / dt;
        const mid = last.pose[2] + (w * dt) / 2;
        v = ((pose[0] - last.pose[0]) * Math.cos(mid) + (pose[1] - last.pose[1]) * Math.sin(mid)) / dt;
      }
      if (Number.isFinite(speed)) v = speed;
      change(now, () => { last = { at: stampS * 1000 + Math.min(...clocks), stamp: stampS, pose, v, w }; });
    },
    // where the odometry's frame lies on the picture
    put(to, now) {
      if (last === null) frame = to;
      else if (gap(to, frame) > 0) change(now, () => { frame = to; });
    },
    at: (now) => (last === null ? null : at(now)),
    get known() { return last !== null; },
    reset() { [clocks, last, run, off] = [[], null, null, [0, 0, 0]]; },
  };
}

// On a made map the drive client says where the truck is once a second, its placing on the wheels' pose of a moment before.
// The placing is told from the wheels' poses of late: while it stands the same, one of them gives it exactly, and that says
// how long the word is under way.
const STOOD = 15; // states: longer than from one word of the client to the next
export function createPlacing() {
  let past = []; // the wheels' poses, the newest last
  let run = null;
  let lag = 1; // so many poses ago
  let said = null;
  let by = []; // the placings it may mean, the newest pose's first
  let before = []; // the poses told with the last state: one of them again is old news
  let stood = 0; // so many poses the same
  let placing = null;
  return {
    wheels(pose, odometry) {
      if (run !== odometry) [run, past, placing] = [odometry, [], null];
      stood = past.length && gap(past.at(-1), pose) < 0.002 ? stood + 1 : 0;
      past = [...past, pose].slice(-6);
    },
    // the client's word, one of the poses ``told`` in this state; the placing, null while there is none
    word(pose, told = [pose]) {
      const old = before.some((p) => p && pose && gap(p, pose) === 0);
      before = pose === null ? [] : told;
      if (pose === null) [said, placing] = [null, null];
      else if (past.length && !old) {
        said = pose;
        by = past.map((p) => over(pose, back(p))).reverse();
        const same = placing === null ? -1 : by.findIndex((f) => Math.hypot(f[0] - placing[0], f[1] - placing[1]) + Math.abs(wrap(f[2] - placing[2])) < 1e-3);
        if (same >= 0) lag = same;
        else placing = by[Math.min(lag, by.length - 1)];
      }
      if (placing && stood >= STOOD) { // said as it came to stand here, and taken for a pose on the way: put right. An older word stays as it was taken
        const here = over(said, back(past.at(-1)));
        placing = by.find((f) => Math.hypot(f[0] - here[0], f[1] - here[1]) < 0.01 && Math.abs(wrap(f[2] - here[2])) < 0.005) ?? placing;
      }
      return placing;
    },
  };
}
