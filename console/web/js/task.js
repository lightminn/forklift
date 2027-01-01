// One press of a person, carried through several requests to the truck and the hub: what is asked for next, one at a time,
// until the job is done -- and what ends it sooner: a STOP pressed since, a silence, the screen left. The vehicle and the
// hub judge each request; this only orders them (moves.js, surveys.js say in which order). Pure module.

import { standWhy } from "./profile.js";

const GAP_MS = 250; // after an answer: the next state shows what it did
const SLOW_MS = 1500; // after a refusal
const LONG_MS = 10000; // no word from the truck for longer: a person presses again, as js/hands.js
export const CLEARS = 3; // a fault that stays after so many clears ends the press: the person looks at the truck

const flashing = (hub) => Boolean(hub?.flash?.job && !["done", "ended"].includes(hub.flash.job.stage));

// the STOP that stood at the press, lifted
export function liftStop(job, st, hasLease) {
  if (!hasLease) return (st.lease?.holder ?? null) !== null ? null : "lease";
  if (st.why?.clear && job.clears < CLEARS) return "clear";
  return standWhy(st, { waivable: true }) ? null : "rearm";
}

// next({job, st, hub, hasLease, doing, asked, again, use}): what to ask for now, or null; done(job, st, hub): nothing more
// to ask for; last: the requests a job ends with once
// answered, unless keeps(what, job) says a refused one is asked again; ends(what, why): a refusal that ends the job
export function createTask({ now, next: order, done, last, keeps = () => false, ends = () => false }) {
  let open = false; // the screen is on
  let job = null; // {kind, fields, pose, ...}
  let busy = false;
  let nextAt = 0;
  let asked = false; // the hub's program asked for
  let again = false; // once more, though the hub names it already: its program did not come up
  let use = null; // the made map to open
  let refused = null; // {step, why, from: since when it is refused one time after another}
  let seenAt = null; // the last word from the truck
  const end = () => { job = null; };
  const letting = (st) => Boolean(st.why?.clear) && job.clearing && (busy || now() < nextAt);

  return {
    enter({ map = null } = {}) {
      open = true;
      asked = again = false;
      use = map;
      refused = null;
    },
    leave() {
      open = false;
      end();
    },
    // fields: what the last request carries; pose: the truck's own place, of several it could be in
    // wait: the question open then, for a press that answers it
    // program: (st) -> this state is of the program the job started; what the one before said ends nothing. comes: the
    // same, of the one its next request to the hub starts
    press(kind, st, { fields = {}, pose = null, program = null, ...more } = {}) {
      job = { kind, fields, pose, program, ...more, gen: st?.mode === "STOPPED" ? st.control_gen : null, holder: st?.lease?.holder ?? null, wait: st?.operator_wait?.id ?? null, own: 0, clears: 0, up: st?.mode !== "STOPPED", at: now() };
      refused = null;
      nextAt = 0;
    },
    reopen() {
      asked = false;
      again = true;
      refused = null;
    },
    halt: end,
    observe(st, hub) {
      if (!st) return;
      const silent = seenAt !== null && now() - seenAt > LONG_MS && !job?.leaving;
      seenAt = now();
      if (!job) return;
      if (job.program) {
        if (!job.program(st)) return;
        if (st.mode === "STOPPED") return end(); // it comes up free: stopped since the press, a person's STOP may be among it
        Object.assign(job, { program: null, gen: null, holder: null, up: false });
      } else if (silent) return end();
      if (st.mode === "STOPPED") {
        // a STOP pressed since: over a truck that was let go already, or over the one that stood at the press
        const holder = st.lease?.holder ?? null;
        const more = job.gen === null ? 0 : st.control_gen - job.gen - (job.holder !== null && holder !== job.holder ? 1 : 0);
        if (!job.stopped && (job.up || more > job.own)) return end();
        if (more > 0) job.own -= more;
        [job.gen, job.holder] = [st.control_gen, holder];
        if (letting(st)) return; // the last clear is on its way: this state may be from before it
        if (st.why?.clear && job.clears >= CLEARS) return end();
      } else job.up = true;
      if (!busy && done(job, st, hub)) end();
    },
    step(st, view, send) {
      if (job && !job.program && !job.leaving && seenAt !== null && now() - seenAt > LONG_MS) end(); // a tick may come back before the first state
      const { hub } = view;
      const what = busy || now() < nextAt || !open || !hub || hub.switching || flashing(hub) ? null : order({ ...view, job, st, asked, again, use, now: now() });
      if (what === null) return null;
      busy = true;
      const mine = job;
      if (what === "mode" || what === "use") [asked, again] = [true, false];
      if (mine) {
        mine.clearing = what === "clear";
        mine.leaving = what === "mode" || what === "use"; // the program ends for the next one: until the hub has answered (it may take a minute) its silence says nothing
      }
      if (what === "clear") mine.clears += 1;
      Promise.resolve(send(what, what === "place" ? { pose: mine.pose, ...("sure" in mine ? { sure: mine.sure } : {}) } : what === "use" ? use : mine?.fields, mine)).then((r) => {
        const no = r?.t === "reject" || r?.ok === false;
        if (mine) mine.leaving = false;
        const why = r?.reason ?? r?.why ?? null;
        const soon = ["lease_held_by_another", "switching", "stale_epoch"].includes(why); // the hub's: asked again
        const before = refused?.step === what ? refused.from : null;
        refused = no && (what === "place" || !String(why).startsWith("stale")) && why !== "switching" ? { step: what, why, from: before ?? now() } : null;
        if (what === "mode" || what === "use") {
          if (no) asked = soon ? false : asked;
          else {
            use = null;
            if (mine?.comes) mine.program = mine.comes; // from here on the one before says nothing to it; a STOP until now did
          }
          if (no && !soon && mine && job === mine) end();
        }
        if (!no && what === "clear") mine.own += 1;
        if (what === "place") {
          mine.pose = null;
          if (no && job === mine) end(); // the places changed meanwhile: they are asked for anew
        }
        if (no && job === mine && ends(what, why)) end();
        if (last.includes(what) && job === mine && !(no && keeps(what, mine, why))) end();
        nextAt = now() + (no ? SLOW_MS : what === "clear" ? 1200 : GAP_MS);
      }).finally(() => { busy = false; });
      return what;
    },
    get job() { return job; },
    get refused() { return refused; },
    get asked() { return asked; },
    get opens() { return use !== null; },
  };
}
