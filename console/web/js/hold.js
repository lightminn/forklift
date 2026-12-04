// Press-and-hold controls (the touch stick and the fork buttons).
// One pointer owns a control from its press to its release: a second finger neither takes it over
// nor, when lifted, lets go of the first one's push (Codex no-deadman review P2).
export function bindHold(el, onDown, onUp) {
  let owner = null;
  el.addEventListener("pointerdown", (e) => {
    if (el.disabled || el.getAttribute("aria-disabled") === "true") return;
    e.preventDefault();
    if (owner !== null) return;
    owner = e.pointerId;
    el.setPointerCapture(e.pointerId);
    onDown(e);
  });
  for (const t of ["pointerup", "pointercancel", "lostpointercapture"]) {
    el.addEventListener(t, (e) => {
      if (e.pointerId !== owner) return;
      owner = null;
      onUp(e);
    });
  }
  el.addEventListener("contextmenu", (e) => e.preventDefault());
  return () => owner;
}
