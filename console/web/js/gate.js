// Small pure gates used by main.js (design 5.3, contract 2).

// Teleop console (e), docs/plans/2026-12-07-teleop-video-mode.md designs 5 and 6: no confirmation of any kind --
// the user's rule (no deadman, no confirmation in teleop) holds on every console. The vehicle still judges the video's
// age and disarms; driving on is one ARM.
//
// Video is selectable only while it is offered (the welcome's teleop_video), the camera is on screen and a frame was
// drawn while it was (the frame tracker's displayed id, cleared when the camera leaves the screen).
export function videoReady({ capabilities, cameraVisible, displayedFrameId }) {
  return capabilities?.teleop_video === true && cameraVisible === true && Number.isInteger(displayedFrameId);
}

export function createTeleopGate() {
  let mode = "direct";
  return {
    // false (and no change) for video that is not ready or an unknown mode
    setMode(next, ready = false) {
      if (next !== "direct" && next !== "video") return false;
      if (next === "video" && !ready) return false;
      mode = next;
      return true;
    },
    // the camera left the screen, was withdrawn or is no longer offered: back to direct; true when it was video
    videoLost() {
      const was = mode === "video";
      mode = "direct";
      return was;
    },
    get mode() {
      return mode;
    },
  };
}

// One id per tab, kept across reloads. sessionStorage is copied into windows opened from
// this one, window.name is not: an id whose window.name marker is missing is a copy.
export function chooseClientId({ stored, windowName, newId }) {
  const mark = (id) => `forklift-console:${id}`;
  if (stored && windowName === mark(stored)) return { id: stored, windowName };
  const id = newId();
  return { id, windowName: mark(id) };
}

// The reload flag stores the client id that held the lease; a tab with another id (for
// example one opened from this tab, which copies sessionStorage) must not reclaim it.
export function shouldReclaim(storedHolder, clientId) {
  return typeof storedHolder === "string" && storedHolder === clientId;
}
