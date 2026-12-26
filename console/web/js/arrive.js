// /old#parts and the like: a row of the new page's [정비] opens this page at the part it names. The part may come only with
// the vehicle's first state, so it is looked for a while; found, it is brought into sight and framed. Nothing is sent.

// view: a rail item's; tab: the side column's; at: the element, open: it is a button that only opens a list
export const PARTS = {
  parts: { view: "monitor", tab: "tele", at: "parts" },
  health: { view: "health", at: "v-health" },
  bench: { view: "monitor", at: "hub-modes" },
  flash: { view: "monitor", at: "hub-fw-open", open: true },
  goto: { view: "monitor", tab: "tele", at: "goto" },
};
const LOOK_MS = 20000;
const FRAME_MS = 6000;

export function arrive(hash, { find, showView, showTab, now, every }) {
  const to = PARTS[String(hash ?? "").replace(/^#/, "")];
  if (!to) return null;
  showView(to.view);
  if (to.tab) showTab(to.tab);
  const until = now() + LOOK_MS;
  const stop = every(() => {
    const e = find(to.at);
    const there = e && e.offsetParent !== null && !e.disabled;
    if (!there && now() < until) return;
    stop();
    if (!there) return;
    e.scrollIntoView({ block: "center" });
    if (to.open) return e.click();
    e.classList.add("here");
    setTimeout(() => e.classList.remove("here"), FRAME_MS);
  });
  return to;
}
