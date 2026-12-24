// Hand driving in one press: what the page asks for next -- the console mode, the lease, a STOP's release, TELEOP, the
// arming -- until the truck can be driven, and why it does not go on by itself. The vehicle judges each request; this only
// orders them. Pure module: page.js gives it every state and sends what it names.
//
// ``go`` is the operator's press. It ends with a STOP, the board's own stop, this window left, a gamepad gone, a silence of
// more than 10 s (the vehicle's own word, live/hand_back.py): one more press goes on. A shorter silence keeps it.

import { standWhy } from "./profile.js";
import { waitWords } from "./words.js";

const GAP_MS = 250; // after an answer: the next state shows what it did
const SLOW_MS = 700; // after a refusal
const CLEARS = 3; // a fault that stays after so many clears is a person's

// What the truck does by itself now, which driving by hand would end: "round" | "survey" | "goto" | "operating" | null
export function selfDriving(st, hub) {
  if (["running", "stopping"].includes(hub?.round?.state)) return "round";
  if (hub?.mode === "operating" && hub.child?.listening && !hub.switching) return "operating";
  if (st?.goto?.goal?.handed) return "goto";
  const x = st?.survey?.explorer;
  if (x?.state === "driving" && x.waits !== "person") return "survey";
  return null;
}

export const drivable = (st, hasLease) => Boolean(st?.armed && hasLease && st.mode === "TELEOP" && !waitWords(st.why));

export function createHands({ clientId, now }) {
  let want = false; // the drive screen is open
  let go = false;
  let halted = null; // {kind: "stop"|"stopped"|"away"|"pad"|"late"|"dropped", at}
  let passUntil = 0; // a STOP that stands since before the press (or was sent by it) is passed
  let passStop = false;
  let driven = false; // since the press the truck was in the person's hands
  let clears = 0;
  let hubAsked = false;
  let busy = false;
  let nextAt = 0;
  let refused = null; // {reason, detail, step, since}

  const halt = (kind) => {
    if (go || kind === "stop") halted = { kind, at: now() };
    go = false;
    driven = false;
  };
  const press = ({ stopSent = false } = {}) => {
    go = true;
    passStop = true;
    passUntil = now() + (stopSent ? 2000 : 0);
    halted = null;
    driven = false;
    clears = 0;
    hubAsked = false;
    refused = null;
    nextAt = 0;
  };

  function next(st, { hasLease, live, hub = null }) {
    if (!want || !go || !live) return null;
    if (hub) {
      if (hub.switching || hub.flash?.job && !["done", "ended"].includes(hub.flash.job.stage)) return null;
      if (hub.mode !== "teleop" || (!hub.child && !hubAsked)) return "mode";
      if (!hub.child?.listening) return null;
    }
    if (!st || now() < passUntil) return null;
    const holder = st.lease?.holder ?? null;
    if (holder !== null && holder !== clientId) return null;
    if (!hasLease) return "lease";
    if (st.why?.clear && clears < CLEARS) return "clear";
    if (st.mode === "STOPPED") return standWhy(st, { waivable: true }) ? null : "rearm";
    if (st.mode === "PAUSED") return standWhy(st, { waivable: true }) || st.teleop_allowed === false ? null : "teleop";
    if (st.mode === "TELEOP" && !st.armed && !st.stop_latch) return "arm";
    return null;
  }

  return {
    enter(o) {
      want = true;
      press(o);
    },
    press,
    leave() {
      want = go = driven = false;
      halted = null;
    },
    halt,
    // every state, before next()
    observe(st, hasLease) {
      if (!want || !st) return;
      const holder = st.lease?.holder ?? null;
      if (st.mode === "STOPPED") {
        if (go && !passStop) halt("stopped");
      } else if (now() >= passUntil) passStop = false;
      if (holder !== null && holder !== clientId) {
        if (now() >= passUntil) passStop = false; // another's truck: their STOP is not this press's to lift
        driven = false;
        return;
      }
      if (st.why?.clear && clears >= CLEARS) halt("stopped");
      if (drivable(st, hasLease)) {
        driven = true;
        refused = null;
      } else if (go && driven && !st.armed) {
        const back = st.hand_back?.client_id === clientId ? st.hand_back : null;
        if (back?.how !== "auto") halt(back ? "late" : "dropped");
      }
    },
    next,
    // send(what) -> the answer
    step(st, view, send) {
      const what = busy || now() < nextAt ? null : next(st, view);
      if (what === null) return null;
      busy = true;
      if (what === "clear") clears += 1;
      if (what === "mode") hubAsked = true;
      Promise.resolve(send(what)).then((r) => {
        const no = r?.t === "reject" && !String(r.reason).startsWith("stale") && r.reason !== "superseded";
        if (no) refused = { reason: r.reason, detail: r.detail ?? null, step: what, since: refused?.since ?? now() };
        nextAt = now() + (what === "clear" ? 1200 : no ? SLOW_MS : GAP_MS);
      }).finally(() => { busy = false; });
      return what;
    },
    get want() { return want; },
    get go() { return go; },
    get halted() { return halted; },
    get refused() { return refused; },
  };
}
