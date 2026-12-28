// console/1 control-connection session (docs/interfaces/2026-10-13-operator-console-contract-draft.md).
// Pure module: no DOM, no sockets. The caller supplies send(), now() and newId().
// Freshness is judged by the vehicle; this module only echoes what it last received.

import { applyRealStatus } from "./realstatus.js";

export const API = "console/1";
const STALE = new Set(["stale_epoch", "stale_lease", "stale_control", "stale_arm", "stale_seq"]);

export function createSession({ clientId, send, now, newId, retryMs = 500, onStaleToken = () => {} }) {
  let epoch = null;
  let leaseId = null;
  let controlGen = null;
  let armGen = null;
  let armed = false;
  let lastTick = null;
  let seq = 0;
  let seqArmGen = null;
  let state = null;
  let welcome = null;
  let reclaim = false; // held the lease when the connection dropped
  let leaseAsk = null; // the answer of the lease request under way, whoever asked: a second one would be refused
  let targets = null;
  let realStatus = null; // the real truck's real_status (5c-1), the newest of this session
  let realStatusAt = null; // when it came, by this page's clock
  let askedBackAt = null; // when the lost control was last asked for again
  let realStatusLease = null; // the lease this console held when that status came (5c-1b: a status from before a
  // lease was taken back does not open the real panel's buttons)
  let benchState = null; // the bench console's bench_state (plan 2026-11-27 4.1), the newest of this session
  let realFinal = null; // PR-c2: the real run's final verdict (real_final), of this session
  // persistent console plan D7: the connection's request token (from its welcome) and its seq; none from a back end
  // that gives none (the fake vehicle)
  let requestToken = null;
  let requestSeq = 0;
  const pending = new Map(); // request_id -> {msg, resolve, lastSent}
  const listeners = new Set();

  function emit(event) {
    for (const fn of listeners) fn(event);
  }

  function settle(id, result) {
    const p = pending.get(id);
    if (!p) return;
    pending.delete(id);
    p.resolve(result);
  }

  function dropSession(reason) {
    // every request of the old session ends, except STOP: it keeps being sent until a
    // vehicle answers (contract 1, rule 0: STOP runs whatever the generations)
    for (const [id, p] of [...pending]) {
      if (p.msg.t !== "stop") settle(id, { t: "reject", request_id: id, reason });
    }
    leaseId = null;
    lastTick = null;
    state = null; // nothing of the old session is shown as current
    targets = null;
    realStatus = null;
    realStatusLease = null;
    realFinal = null;
    benchState = null;
    armed = false;
    controlGen = null;
    armGen = null;
    seq = 0;
    seqArmGen = null;
  }

  function onMessage(msg) {
    if (!msg || typeof msg.t !== "string") return;
    switch (msg.t) {
      case "welcome":
        if (epoch !== null && msg.session_epoch !== epoch) {
          dropSession("stale_epoch");
          reclaim = false; // a restarted vehicle has no lease to give back
        }
        epoch = msg.session_epoch;
        welcome = msg;
        requestToken = Number.isInteger(msg.request_token) ? msg.request_token : null;
        requestSeq = 0; // a new token, its own seq
        // a STOP pressed while nothing went through is said first: the control taken back may set the truck going again
        for (const p of pending.values()) {
          if (p.msg.t !== "stop") continue;
          p.lastSent = now();
          send(p.msg);
        }
        if (reclaim) {
          reclaim = false;
          // a lease request sent on the old connection may be answered from the vehicle's
          // result cache with a lease that no longer exists: drop it and ask again
          for (const [id, p] of [...pending]) {
            if (p.msg.t === "lease_request") settle(id, { t: "reject", request_id: id, reason: "superseded" });
          }
          request("lease_request", { back: true }); // within the vehicle's grace period (contract 2); nobody pressed anything
        }
        break;
      case "tick":
        if (msg.session_epoch === epoch) lastTick = { state_seq: msg.state_seq, token: msg.token };
        break;
      case "state":
        if (msg.session_epoch !== epoch) return;
        // the plan rides a state only when it changes (contract 6): keep the last one until a state says otherwise
        state = "plan" in msg || !state ? msg : { ...msg, plan: state.plan ?? null };
        controlGen = msg.control_gen;
        armGen = msg.arm_gen;
        armed = Boolean(msg.armed);
        if (msg.lease && msg.lease.holder !== clientId) leaseId = null;
        break;
      case "ack":
      case "reject": {
        if (typeof msg.lease_id === "string") leaseId = msg.lease_id;
        if (typeof msg.arm_gen === "number") armGen = msg.arm_gen;
        // stale (the ledger forgot it, or not this connection's token): an older connection's request just ends;
        // this connection's own token stale means the vehicle no longer knows it -- a new connection is needed
        const asked = pending.get(msg.request_id);
        const current = msg.reason === "stale" && asked && requestToken !== null
          && asked.msg.request_token === requestToken;
        settle(msg.request_id, msg);
        if (current) onStaleToken();
        break;
      }
      case "targets":
        targets = msg;
        break;
      case "real_status": {
        // the real truck (5c-1): its generation and lease holder, as a state would give them
        const v = applyRealStatus(msg, epoch, clientId);
        if (!v.accepted) return;
        realStatus = msg;
        realStatusAt = now();
        controlGen = v.controlGen;
        if (!v.leaseHeld) leaseId = null;
        realStatusLease = leaseId;
        // the truck stands for a lost operator (operatorwait.js): this page, or the one whose signal is waited for
        const w = msg.operator_wait;
        if (w && w.left_s !== null && w.client_id) {
          w.mine = w.client_id === clientId;
          // the link was slow, not gone: the control ran out with the connection still open, and nothing else asks for it
          if (w.mine && !msg.lease?.holder && !leaseAsk && !(now() - askedBackAt < 1000 && askedBackAt !== null)) {
            askedBackAt = now();
            request("lease_request", { back: true });
          }
        }
        break;
      }
      case "real_final":
        // PR-c2 "two results, in order": the session's final verdict after the run record closed
        if (msg.session_epoch !== epoch) return;
        realFinal = msg;
        break;
      case "bench_state": {
        // the bench console (plan 2026-11-27 4.1): its generation and lease holder, as a state would give them; only
        // the bench back end sends it
        if (msg.session_epoch !== epoch || welcome?.session !== "bench") return; // this socket's bench session only
        if (Number.isInteger(msg.control_gen)) controlGen = msg.control_gen;
        const holder = msg.lease ? msg.lease.client_id : null;
        if (holder !== clientId) leaseId = null;
        benchState = msg;
        break;
      }
      default:
        break;
    }
    emit(msg);
  }

  // opts.requestId: an id the caller chose (the mission queue records it before the request goes out)
  function request(type, fields = {}, opts = {}) {
    // generations the page does not know yet are left out, never sent as null
    const msg = { t: type, request_id: opts.requestId ?? newId() };
    if (epoch !== null) msg.session_epoch = epoch;
    if (leaseId !== null) msg.lease_id = leaseId;
    if (controlGen !== null) msg.control_gen = controlGen;
    if (requestToken !== null) {
      msg.request_token = requestToken;
      msg.request_seq = ++requestSeq; // a resend is this same message
    }
    Object.assign(msg, fields);
    const answer = new Promise((resolve) => {
      pending.set(msg.request_id, { msg, resolve, lastSent: now() });
      send(msg);
    });
    if (type === "lease_request") {
      leaseAsk = { id: msg.request_id, answer };
      answer.then(() => { if (leaseAsk?.id === msg.request_id) leaseAsk = null; });
    }
    return answer;
  }

  // Unanswered requests are resent with the same request_id; a stale reject ends the
  // request and is returned as is (contract 1: never auto-resend with new generations).
  function pump() {
    const t = now();
    for (const p of pending.values()) {
      if (t - p.lastSent >= retryMs) {
        p.lastSent = t;
        send(p.msg);
      }
    }
  }

  // STOP needs no lease; like other reliable requests it is resent with the same
  // request_id until answered (the vehicle executes every copy, which is safe).
  function stop(source) {
    const msg = { t: "stop", request_id: newId(), source };
    if (epoch !== null) msg.session_epoch = epoch; // never null: the vehicle runs STOP without it
    return new Promise((resolve) => {
      pending.set(msg.request_id, { msg, resolve, lastSent: now() });
      send(msg);
    });
  }

  // Stop sending a request and drop its answer when it comes (the mission queue, once it has stopped, sends nothing
  // more for that submit; the request already out cannot be taken back). Its promise never settles.
  function forget(requestId) {
    pending.delete(requestId);
    if (leaseAsk?.id === requestId) leaseAsk = null;
  }

  // The control connection closed: the old lease may not be used any more.
  function onDisconnect() {
    const asking = [...pending.values()].some((p) => p.msg.t === "lease_request");
    if (leaseId !== null || asking) reclaim = true;
    leaseId = null;
    lastTick = null;
    armed = false;
    benchState = null; // nothing of the old connection's bench stream opens a button on the next one
  }

  function teleopCommand({ mode, deadman, speedRatio, curvatureRatio, liftDir, frameId, client, driveInputReleased,
    liftInputReleased }) {
    if (!armed || lastTick === null || armGen === null || leaseId === null) return null;
    if (seqArmGen !== armGen) {
      seqArmGen = armGen;
      seq = 0;
    }
    seq += 1;
    const msg = {
      t: "teleop",
      session_epoch: epoch,
      lease_id: leaseId,
      control_gen: controlGen,
      arm_gen: armGen,
      seq,
      echo: { ...lastTick },
      mode,
      deadman: Boolean(deadman),
      speed_ratio: clampRatio(speedRatio),
      curvature_ratio: clampRatio(curvatureRatio),
      lift_dir: liftDir > 0 ? 1 : liftDir < 0 ? -1 : 0,
    };
    if (mode === "video" && Number.isInteger(frameId)) msg.frame_echo = { frame_id: frameId };
    // teleop degraded parts plan 2.8: the fore-aft controls' real release (true / false / null = unknown)
    if (driveInputReleased === true || driveInputReleased === false || driveInputReleased === null) {
      msg.drive_input_released = driveInputReleased;
    }
    // the real truck's lift (hardware-day review item 6): both lift controls up (true / false / null = unknown)
    if (liftInputReleased === true || liftInputReleased === false || liftInputReleased === null) {
      msg.lift_input_released = liftInputReleased;
    }
    if (client) msg.client = client; // the page's own report (send gap, visible, focused): recorded, never a decision
    return msg;
  }

  function echoMessage() {
    if (lastTick === null || leaseId === null) return null;
    return { t: "echo", session_epoch: epoch, lease_id: leaseId, echo: { ...lastTick } };
  }

  return {
    onMessage,
    onDisconnect,
    expectReclaim() {
      reclaim = true; // a reloaded page that held the lease
    },
    request,
    forget,
    pump,
    stop,
    teleopCommand,
    echoMessage,
    subscribe(fn) {
      listeners.add(fn);
      return () => listeners.delete(fn);
    },
    isStale: (reason) => STALE.has(reason),
    get state() {
      return state;
    },
    get welcome() {
      return welcome;
    },
    get targets() {
      return targets;
    },
    get realStatus() {
      return realStatus;
    },
    get realStatusAt() {
      return realStatusAt;
    },
    get realStatusLease() {
      return realStatusLease;
    },
    get realFinal() {
      return realFinal;
    },
    get benchState() {
      return benchState;
    },
    get generations() {
      return { session_epoch: epoch, lease_id: leaseId, control_gen: controlGen, arm_gen: armGen };
    },
    get hasLease() {
      return leaseId !== null;
    },
    get leaseAsk() {
      return leaseAsk?.answer ?? null;
    },
    get armed() {
      return armed;
    },
    get epoch() {
      return epoch;
    },
  };
}

function clampRatio(v) {
  const x = Number.isFinite(v) ? v : 0;
  return Math.max(-1, Math.min(1, x));
}
