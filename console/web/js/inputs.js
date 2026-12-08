// Merges touch, keyboard and gamepad into one teleop input (design 5.2, 5.5).
// Pure module: main.js feeds it events and reads it once per animation frame.

const DEADZONE = 0.08;
const TRIGGER_DEADZONE = 0.05;

// No deadman since 2026-12-04 (user: "데드맨은 없애. 조종 불편함 … 트리거로 앞뒤 움직이고 스틱으로 조향하고").
// Any non-neutral control drives and letting go is zero. A source counts as ``active`` while it is not neutral and
// not latched by a release; ``active`` is what main.js sends in the teleop message's ``deadman`` field, so the
// server, the arbiter, the profile drive and every record keep their meaning ("the operator's input is live").

// Raw Gamepad API object -> numbers and booleans; null for a missing or non-standard pad
// (axis indices differ on non-standard layouts, which could command full speed).
// Game mapping (standard layout): R2 (7) forward, L2 (6) back, analog; left stick X (axes[0]) steers;
// R1 (5) or d-pad up (12) raises the forks, L1 (4) or d-pad down (13) lowers them; circle/B (1) is STOP.
export function padSnapshot(gamepad) {
  if (!gamepad || gamepad.mapping !== "standard") return null;
  const pressed = (i) => {
    const b = gamepad.buttons?.[i];
    return Boolean(b && (b.pressed === true || (typeof b.value === "number" && b.value > 0.5)));
  };
  const value = (i) => {
    const b = gamepad.buttons?.[i];
    if (!b) return 0;
    if (typeof b.value === "number" && Number.isFinite(b.value)) return Math.max(0, Math.min(1, b.value));
    return 0;
  };
  return {
    id: String(gamepad.id ?? "gamepad"),
    index: Number.isInteger(gamepad.index) ? gamepad.index : -1,
    axes: Array.from(gamepad.axes ?? [], (a) => (Number.isFinite(a) ? a : 0)),
    triggers: { r2: value(7), l2: value(6) },
    buttons: { liftUp: pressed(5) || pressed(12), liftDown: pressed(4) || pressed(13), stop: pressed(1) },
  };
}

// Controls that were on screen and left it (tab switch, width change). The page's first
// frame has no "before": a page opened on another tab has not hidden anything.
export function hiddenEdge(wasShown, shown) {
  return wasShown === true && !shown;
}

function padRatios(pad) {
  const r2 = pad.triggers?.r2 ?? 0, l2 = pad.triggers?.l2 ?? 0;
  const speed = (r2 > TRIGGER_DEADZONE ? r2 : 0) - (l2 > TRIGGER_DEADZONE ? l2 : 0);
  const steer = pad.axes[0] ?? 0;
  return {
    speed,
    steer: Math.abs(steer) > DEADZONE ? steer : 0,
    // both lift buttons together cancel out (hardware-day review item 6): no lift, and not released either
    lift: pad.buttons.liftUp && pad.buttons.liftDown ? 0 : pad.buttons.liftUp ? 1 : pad.buttons.liftDown ? -1 : 0,
    held: r2 > TRIGGER_DEADZONE || l2 > TRIGGER_DEADZONE || Math.abs(steer) > DEADZONE || pad.buttons.liftUp || pad.buttons.liftDown,
  };
}

const KEY_CONTROLS = ["w", "a", "s", "d", "r", "f"];
const touchHeld = (t) => Math.abs(t.x) > DEADZONE || Math.abs(t.y) > DEADZONE || t.lift !== 0;
const keysHeld = (k) => KEY_CONTROLS.some((c) => k[c]);

// The fore-aft controls' real release (teleop degraded parts plan 2.8): keyboard W and S both up, the pad's triggers
// both in their deadzone, no finger on the stick; null while it cannot be known. Steering and forks are not the
// drive input. It is sent as drive_input_released: a DEGRADE bridge keeps its halved cap until it reads true.
function combineReleased(parts) {
  if (parts.includes(false)) return false;
  return parts.includes(null) ? null : true;
}

export function createInputs({ onRelease }) {
  let touch = { x: 0, y: 0, lift: 0, stick: false };
  // W / S whose keyup a release may have swallowed (true), or seen physically down by an auto-repeat this page did
  // not see begin ("held"); cleared by the key's next own event
  const keyUnknown = { w: false, s: false, r: false, f: false }; // r / f: the lift's release (item 6)
  let keys = {};
  let pad = null;
  let pageLive = true; // the page is visible and focused (main.js reports it every frame)
  // After a release a source that was held must go neutral once before it counts again; one
  // that was neutral counts at its next use (a keyboard reports only on key events, so latching
  // it while idle swallowed its whole first press).
  const latched = { touch: false, gamepad: false };
  // Keys: a release drops them all (a blur can swallow their keyup) and an auto-repeat never starts a key
  // that is not down here, so a key held through a release, or pressed in a text field, drives only from
  // a fresh press; other keys and the touch stick are never blocked by it (Codex no-deadman review P2/P3).

  function latchHeld(reason) {
    latched.touch = latched.touch || touchHeld(touch);
    for (const c of ["w", "s", "r", "f"]) keyUnknown[c] = keyUnknown[c] || Boolean(keys[c]);
    keys = {};
    // the pad is sampled once a frame, so a trigger pulled since its last sample is unknown here: it must
    // show neutral once after any release (a neutral sample unlatches it at once; Codex no-deadman r5 P2)
    latched.gamepad = true;
  }

  function release(reason) {
    latchHeld(reason);
    onRelease(reason);
  }

  function unlatch(source, held) {
    if (latched[source] && !held) latched[source] = false;
  }

  return {
    setTouch(partial) {
      touch = { ...touch, ...partial };
      unlatch("touch", touchHeld(touch));
    },
    // ``repeat``: the browser's auto-repeat of a key that is still down (KeyboardEvent.repeat)
    setKeys(partial, { repeat = false } = {}) {
      for (const [c, down] of Object.entries(partial)) {
        if (down && repeat && !keys[c]) { // a press this page did not see begin
          if (c in keyUnknown) keyUnknown[c] = "held"; // but the key is down: the drive input is not released
          continue;
        }
        if (c in keyUnknown) keyUnknown[c] = false;
        keys = { ...keys, [c]: down };
      }
    },
    // Visible and focused (document.visibilityState, document.hasFocus()). While not, nothing drives and
    // whatever is held then is latched, so a trigger pressed before an arm reply or a blur event is not
    // taken when the page comes back (Codex no-deadman review P2).
    // Coming back, the pad must show neutral once: it is not polled while the page is hidden, so a
    // trigger pressed meanwhile would otherwise count at the first frame (Codex no-deadman review r2 P2).
    setPage(live) {
      const back = !pageLive && Boolean(live);
      pageLive = Boolean(live);
      if (!pageLive) latchHeld("page");
      if (back) latched.gamepad = true;
    },
    setPad(snapshot) {
      if (snapshot === null) {
        if (pad !== null) {
          pad = null;
          release("gamepad_lost");
        }
        return;
      }
      if (pad !== null && (snapshot.index !== pad.index || snapshot.id !== pad.id)) {
        pad = snapshot; // a different pad took over: release as if the old one was lost
        release("gamepad_lost");
        return;
      }
      if (pad === null) latched.gamepad = true; // a pad that appears already pressed waits for neutral too
      pad = snapshot;
      unlatch("gamepad", padRatios(pad).held);
    },
    // gamepaddisconnected for the pad in use: release at once, even if the same index
    // is back before the next poll (the Gamepad API may reuse indices)
    padDisconnected(index) {
      if (pad !== null && pad.index === index) {
        pad = null;
        release("gamepad_lost");
      }
    },
    visibility(hidden) {
      if (hidden) {
        pageLive = false; // until a frame finds the page visible and focused again (setPage)
        release("hidden");
      }
    },
    focus(focused) {
      if (!focused) {
        pageLive = false;
        release("blur");
      }
    },
    // video lost (teleop console (e) design 6): whatever is held now counts again only once it is let go -- each
    // input on its own, so a W held through the loss stays out when a S pressed with it is let go (Codex impl r3
    // P2-2); not a release (the page asks for the disarm itself)
    latch(reason) {
      latchHeld(reason);
    },
    // the teleop controls and their feedback left the screen (tab switch)
    controlsHidden() {
      release("controls_hidden");
    },
    read() {
      const pr = pad ? padRatios(pad) : null;
      const driveReleased = () => {
        if (!pageLive) return null;
        const kb = keys.w || keys.s || keyUnknown.w === "held" || keyUnknown.s === "held" ? false
          : keyUnknown.w || keyUnknown.s ? null : true;
        const gp = pad === null ? true
          : !((pad.triggers?.r2 ?? 0) > TRIGGER_DEADZONE || (pad.triggers?.l2 ?? 0) > TRIGGER_DEADZONE);
        return combineReleased([kb, gp, !touch.stick]);
      };
      let source, held, speedRatio, curvatureRatio, liftDir;
      if (pr && pr.held && !latched.gamepad) { // a pad waiting for neutral does not hide the keys or the touch stick
        source = "gamepad";
        held = true;
        speedRatio = pr.speed;
        curvatureRatio = -pr.steer;
        liftDir = pr.lift;
      } else if (keysHeld(keys)) {
        source = "keyboard";
        held = true;
        speedRatio = (keys.w ? 1 : 0) - (keys.s ? 1 : 0);
        curvatureRatio = (keys.a ? 1 : 0) - (keys.d ? 1 : 0);
        liftDir = keys.r && keys.f ? 0 : keys.r ? 1 : keys.f ? -1 : 0;
      } else {
        source = touchHeld(touch) ? "touch" : pad ? "gamepad" : "touch";
        held = touchHeld(touch) && !latched.touch;
        speedRatio = Math.abs(touch.y) > DEADZONE ? touch.y : 0;
        curvatureRatio = Math.abs(touch.x) > DEADZONE ? -touch.x : 0;
        liftDir = touch.lift;
      }
      if (!pageLive) {
        latchHeld("page");
        held = false;
      }
      // controls that cancel out (A+D, W+S, both triggers alike) command nothing: not a live input either, so
      // the profile drive never reads them as its hold (Codex no-deadman review r3 P2)
      if (held && speedRatio === 0 && curvatureRatio === 0 && liftDir === 0) held = false;
      if (!held) {
        speedRatio = 0;
        curvatureRatio = 0;
        liftDir = 0;
      }
      // the lift controls' real release (item 6): R1/L1/d-pad, R/F and the touch lift button all up; null while it
      // cannot be known. A press on the real truck counts only after a release was reported
      const liftReleased = () => {
        if (!pageLive) return null;
        const gp = pad === null ? true : !(pad.buttons?.liftUp || pad.buttons?.liftDown);
        const kb = keys.r || keys.f || keyUnknown.r === "held" || keyUnknown.f === "held" ? false
          : keyUnknown.r || keyUnknown.f ? null : true;
        return combineReleased([kb, gp, touch.lift === 0]);
      };
      const clamp = (v) => Math.max(-1, Math.min(1, Number.isFinite(v) ? v : 0));
      return { active: held, driveReleased: driveReleased(), liftReleased: liftReleased(), speedRatio: clamp(speedRatio), curvatureRatio: clamp(curvatureRatio), liftDir, source, padId: pad?.id ?? null };
    },
  };
}
