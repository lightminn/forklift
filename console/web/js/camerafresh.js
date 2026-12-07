// Teleop console (b): a camera picture's time on this page and its expiry. The vehicle sends each teleop picture
// with its age at send (age_s, from its own monotonic clock); the page takes that off the arrival, so a picture resent
// after a resubscribe never looks fresh, and clears one older than CAMERA_STALE_MS (the vehicle stops sending after
// 1 s without a new frame; the page keeps no last picture beyond this). An item without age_s (Isaac's) keeps the old
// behaviour: counted from its arrival and never cleared here.

export const CAMERA_STALE_MS = 1500;

export function cameraTakenAt(nowMs, ageS) {
  return Number.isFinite(ageS) ? nowMs - Math.max(0, ageS) * 1000 : nowMs;
}

export function cameraExpired(cam, nowMs) {
  return Boolean(cam?.bitmap) && cam.aged === true && nowMs - cam.lastAt > CAMERA_STALE_MS;
}
