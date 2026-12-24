// Hand driving goes on by itself after a short silence (lead 2026-12-24, live/hand_back.py). The vehicle says in its
// state whose drive a passing silence ended; that page asks for the truck again as its operator would: the lease,
// TELEOP, the arming. Pure module: main.js gives it the state and sends what it names.

import { standWhy } from "./profile.js";

export const BACK_TEXT = "연결이 돌아와 다시 준비하는 중";
const AGAIN_MS = 300; // between two asks: a refused one is asked again on a later state

const KEY = "console.let_go";

export function createHandBack({ clientId, store = null }) {
  // this page's operator stopped or let go of the truck: a person arms next. Kept over a reload of the tab, as its id is
  let stopped = false;
  try {
    stopped = store?.getItem(KEY) === clientId;
  } catch {
    /* storage unavailable */
  }
  const setStopped = (v) => {
    stopped = v;
    try {
      if (v) store?.setItem(KEY, clientId);
      else store?.removeItem(KEY);
    } catch {
      /* storage unavailable */
    }
  };
  let pressed = null; // the offer [이어 가기] was pressed for
  let busy = false;
  let askedAt = -Infinity;

  const mine = (st) => (st?.hand_back?.client_id === clientId && !stopped ? st.hand_back : null);
  const going = (o) => o !== null && (o.how === "auto" || pressed === o.id);

  return {
    // STOP, 조종 준비 풀기, 수동 조종 끝, 권한 놓기
    letGo() {
      setStopped(true);
    },
    // the operator arms or enters by hand: what was let go before is over
    byHand() {
      setStopped(false);
    },
    press(st) {
      const o = mine(st);
      if (o) pressed = o.id;
    },
    // a new connection: an answer of the old one may never come
    reconnected() {
      busy = false;
    },
    // { text, button } for the top line on this page; null: the vehicle's own line
    line(st) {
      const o = mine(st);
      if (!o) return null;
      if (!going(o)) return { text: null, button: true };
      // the vehicle names what a longer arming waits for: its line then
      return { text: st.lease?.holder === clientId && o.how === "auto" ? null : BACK_TEXT, button: false };
    },
    // what to ask for on this state: "lease" | "teleop" | "arm" | null. live: the controls are on screen, the page
    // visible and focused. picture: false while the operator drove by video and no picture is back yet
    next(st, { hasLease, live, picture = true }) {
      const o = mine(st);
      if (!going(o) || !live) return null;
      if (!hasLease) return st.lease?.holder == null ? "lease" : null;
      if (st.mode === "PAUSED") return standWhy(st, { waivable: true }) || st.teleop_allowed === false ? null : "teleop";
      if (st.mode === "TELEOP" && !st.armed && !st.stop_latch && picture) return "arm";
      return null;
    },
    // send(step) -> a promise of the answer; one ask at a time
    step(st, now, view, send) {
      const what = busy || now - askedAt < AGAIN_MS ? null : this.next(st, view);
      if (what === null) return null;
      busy = true;
      askedAt = now;
      Promise.resolve(send(what)).finally(() => { busy = false; });
      return what;
    },
  };
}
