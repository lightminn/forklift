// The operating run on the page's pallet screen, beside operate.js: which state counts now, the last one kept, the cards that
// come before a place can be marked, and what is drawn. The hub says what moves the pallets (move_by, set in [정비]). Pure module.

import { dropOffer, faceOf, isOperating, operateScene, operateView, placesNow, putPlaces, sizeOf } from "./operate.js";
import { missionActive, onForks, placementOf } from "./placement.js";
import { NEAR, RED, SELF, STILL } from "./words.js";

export const byOperating = (hub) => hub?.move_by === "operating";
// the operating run's state while its program answers; null: there is none to go by
export const operatingNow = (hub, real) => (hub?.mode === "operating" && hub.child?.listening && !hub.switching && isOperating(real) ? real : null);
// it drives, or stands in the middle of the job: the lease is not let go
const LOOKS = ["observing", "waiting", "submitted", "moved", "going"];
export const holdsJob = (st) => Boolean(st) && (missionActive(st) || Boolean(st.c_relook?.goes_on) && (LOOKS.includes(st.c_relook.state) || Boolean(st.recognition_handoff)));

export function createOperateKeep() {
  let last = null; // the newest state of this run of the program
  let places = { pallet: null, drop: null }; // the job's, as the vehicle had them: it takes the pallet off the map as it puts it down
  let anew = false; // new places were asked for since the last job
  return {
    take(st) {
      if (last && last.session_epoch !== st.session_epoch) places = { pallet: null, drop: null };
      last = st;
      if (!missionActive(st)) return;
      anew = false;
      const now = placesNow(st);
      places = { pallet: now.pallet ?? places.pallet, drop: now.drop ?? places.drop };
    },
    ask() { anew = true; },
    get anew() { return anew; },
    get places() { return places; },
    // moves.js offered(): from the vehicle's own record; where the last one was picked up is free once it was put down
    offers(hub) {
      const st = this.shown(hub);
      if (!st || otherMap(st, hub)) return null;
      const pallet = putPlaces(st);
      return { pallet, drop: pallet.length && !placesNow(st).pallet && places.pallet ? [places.pallet] : [] };
    },
    // the places to start with: the page's, or the last job's while nothing was marked since (a page opened late)
    marks: (mine) => (anew || mine.pallet || mine.drop || !places.pallet || !places.drop ? mine : places),
    // the state to show: the newest one, its program ended too; none of the one before while the next comes up
    shown: (hub) => (hub?.mode === "operating" && !hub.switching && (!hub.child || hub.child.listening) ? last : null),
  };
}

// the run holds another map than the one in use, where places are marked: it is shown only while the truck drives on it
export const otherMap = (run, hub) => {
  const [mine, used] = [run?.map?.site_map?.map_id, hub?.survey?.drive_map];
  return Boolean(mine && used?.ready && mine !== used.map_id && !holdsJob(run));
};

const NOTE = '<p class="note">운용 모드로 옮깁니다.</p>';
const said = (card) => ({ ...card, mid: NOTE + (card.mid ?? "") });

// v: {st: createOperateKeep().shown, live, hub, task, marks, hasLease, clientId, now, anew, notes, doing, unfinished}
export function operateCard(v) {
  const { st, hub, task } = v;
  const busy = holdsJob(st) && Boolean(hub.child);
  if (!busy) {
    if (!hub.survey?.drive_map?.ready) return { ...STILL, title: "지도가 먼저 있어야 합니다", text: "지도를 한 번 만들어 두면 그 위에서 팔레트와 내릴 곳을 찍을 수 있습니다.", go: { label: "지도 만들기", act: "map" } };
    if (v.unfinished) return { ...STILL, title: "만들던 지도가 남아 있습니다", text: "팔레트를 옮기려면 지금 지도를 마저 만들거나 그만두어야 합니다.", go: { label: "지도 마저 만들기", act: "map" }, side: [["letmap", "만들던 지도 그만두기"]] };
    if (v.doing) return { ...SELF, title: `지금 ${v.doing}`, text: "그 일이 끝나거나 STOP 으로 멈추면 팔레트를 옮길 수 있습니다." };
    if (task.refused?.step === "mode" && task.refused.why === "lease_held_by_another") return { tone: "idle", word: "다른 화면이 몰고 있습니다", title: "다른 화면에서 차를 몰고 있습니다", text: NEAR };
    // its program ended in the middle of a job: what it did last is all that is known
    if (st && missionActive(st) && !hub.child && !hub.switching && !hub.failed && !task.job && !v.anew) {
      return said({ ...RED, title: "옮기던 중에 운용 모드가 꺼졌습니다", text: `${onForks(st) ? "팔레트가 포크에 실려 있을 수 있습니다. " : ""}차와 포크를 보고 누르세요. 까닭은 [정비]에 적혀 있습니다.`, go: { label: "처음부터 다시 찍기", act: "anew" }, side: [["home", "처음으로"]] });
    }
  }
  return said(operateView(hub.child || !missionActive(st) ? v : { ...v, st: null }));
}

// what drawPageMap takes of the pallet move: moves.js's places, and the way it is on now
export function operatePicture(st, { marks, keep, edit = [], places = null }) {
  const runs = missionActive(st);
  const done = !runs && st?.mission?.end_reason === "complete" && !keep.anew;
  const stage = st ? operateScene(st).stage : null;
  const at = runs || done ? keep.places : marks;
  const load = Boolean(st && onForks(st));
  // it stands where it was put: told so, or already off the vehicle's map
  const down = done || runs && !load && (stage === "home" || stage === "down");
  const there = st && dropOffer(st)?.pose;
  const offers = there ? { what: "drop", places: [faceOf(there, sizeOf(placementOf(st)))], label: "놓을 수 있는 자리" } : null;
  return { offers, shut: st?.prepare_wait?.no_way?.at ?? null, pallet: at.pallet ?? (down ? at.drop : null), drop: at.drop, home: null, load, down, edit, places, path: runs && st.path?.length > 1 ? st.path : null };
}
