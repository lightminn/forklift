// Hand driving in one press: what the page asks for next -- the console mode, the lease, a STOP's release, TELEOP, the
// arming -- until the truck can be driven, and why it does not go on by itself. The vehicle judges each request; this only
// orders them. Pure module: page.js gives it every state and sends what it names.
//
// ``go`` is the operator's press. It ends with a STOP, the board's own stop, this window left, a gamepad gone, a silence of
// more than 10 s (the vehicle's own word, live/hand_back.py): one more press goes on. A shorter silence keeps it.

import { standWhy } from "./profile.js";
import { ACTIVE } from "./results.js";
import { waitWords } from "./words.js";

const GAP_MS = 250; // after an answer: the next state shows what it did
const SLOW_MS = 700; // after a refusal
const LONG_MS = 10000; // no word from the truck for longer: a person presses again (live/hand_back.py)
const CLEARS = 3; // a fault that stays after so many clears is a person's

// What the truck does by itself now, which driving by hand would end: "round" | "scan" | "survey" | "goto" | "operating" | null
export function selfDriving(st, hub, real = null) {
  if (["running", "stopping"].includes(hub?.round?.state)) return "round";
  if (hub?.round?.scan?.running) return "scan"; // round a platform, measuring it
  if (hub?.mode === "operating" && !hub.switching && ACTIVE.includes(real?.mission?.status)) return "operating";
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
  let passStop = false; // the STOP that stood at the press (or was sent by it) is lifted; a later one is not
  let ackWait = false; // the press's own STOP is on its way
  let stood = null; // that STOP as last seen {gen, holder}: the vehicle counts every STOP, over one that stands too
  let own = 0; // counts of this page's own that are still to come (the STOP it sent; a fault_clear taken stops the truck once more)
  let seenAt = null; // the last word from the truck
  let backId = null; // the hand-back that was there at the press already
  let driven = false; // since the press the truck was in the person's hands
  let clears = 0;
  const hubAsk = { asked: false, at: null }; // at: when it was answered
  let busy = false;
  let nextAt = 0;
  let refused = null; // {reason, detail, step, since}

  const halt = (kind) => {
    if (go || kind === "stop") halted = { kind, at: now() };
    go = false;
    driven = false;
  };
  const standing = (st) => (st?.mode === "STOPPED" ? { gen: st.control_gen, holder: st.lease?.holder ?? null } : null);
  // st: the state on the screen at the press; stopSent: the STOP the press sent first, until it is answered
  const press = (st = null, { stopSent = null } = {}) => {
    go = true;
    passStop = !st || st.mode === "STOPPED" || stopSent !== null;
    stood = stopSent !== null && st ? { gen: st.control_gen, holder: st.lease?.holder ?? null } : standing(st);
    ackWait = stopSent !== null;
    stopSent?.finally(() => { ackWait = false; });
    seenAt = now();
    backId = st?.hand_back?.id ?? null;
    halted = null;
    driven = false;
    clears = 0;
    own = stopSent !== null ? 1 : 0;
    hubAsk.asked = false;
    refused = null;
    nextAt = 0;
  };

  function next(st, { hasLease, live, hub = null }) {
    if (!want || !go || !live || ackWait) return null;
    if (hub) {
      if (hub.switching || hub.flash?.job && !["done", "ended"].includes(hub.flash.job.stage)) return null;
      if (hub.mode !== "teleop" || (!hub.child && !hubAsk.asked)) return hubAsk.asked ? null : "mode";
      if (!hub.child?.listening) return null;
    }
    if (!st) return null;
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
    enter(st, o) {
      want = true;
      press(st, o);
    },
    leave() {
      want = go = driven = false;
      halted = null;
    },
    halt,
    // every state, before next()
    observe(st, hasLease) {
      if (!want || !st) return;
      const holder = st.lease?.holder ?? null;
      if (go && now() - seenAt > LONG_MS) halt("late");
      seenAt = now();
      const is = standing(st);
      if (is === null) {
        if (!ackWait) passStop = false;
      } else if (go && !ackWait) {
        // counted up: somebody pressed STOP again -- but for one of a lease that went and the page's own
        const more = stood === null ? 0 : is.gen - stood.gen - (stood.holder !== null && is.holder !== stood.holder ? 1 : 0);
        if (!passStop || more > own) halt("stopped");
        else if (more > 0) own -= more;
      }
      if (!ackWait) stood = is; // until the press's own STOP is answered: as it was at the press
      if (holder !== null && holder !== clientId) {
        driven = false;
        return;
      }
      if (st.why?.clear && clears >= CLEARS) halt("stopped");
      if (drivable(st, hasLease)) {
        driven = true;
        refused = null;
      } else if (go && !st.armed) {
        const back = st.hand_back?.client_id === clientId && st.hand_back.id !== backId ? st.hand_back : null;
        if (back?.how === "press") halt("late");
        else if (driven && !back) halt("dropped");
      }
    },
    next,
    // send(what) -> the answer
    step(st, view, send) {
      if (view.hub?.switching || (view.hub && !view.hub.child?.listening)) seenAt = now(); // its program starts: no silence of the way
      const what = busy || now() < nextAt ? null : next(st, view);
      if (what === null) return null;
      busy = true;
      if (what === "clear") clears += 1;
      if (what === "mode") {
        Object.assign(hubAsk, { asked: true, at: null });
        [passStop, stood] = [true, null]; // another program: its first state is what the press was for
      }
      Promise.resolve(send(what)).then((r) => {
        const no = r?.t === "reject" && !String(r.reason).startsWith("stale") && r.reason !== "superseded";
        if (no) refused = { reason: r.reason, detail: r.detail ?? null, step: what, since: refused?.since ?? now() };
        if (what === "clear" && r?.t === "ack") own += 1;
        nextAt = now() + (what === "clear" ? 1200 : no ? SLOW_MS : GAP_MS);
      }).finally(() => {
        busy = false;
        if (what === "mode") hubAsk.at = now();
      });
      return what;
    },
    get want() { return want; },
    get go() { return go; },
    get halted() { return halted; },
    get programFailed() { return hubAsk.asked && hubAsk.at !== null && now() - hubAsk.at > 1000; }, // asked for and answered: still off is a failure
    get refused() { return refused; },
  };
}
