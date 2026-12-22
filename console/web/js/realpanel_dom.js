// The real truck's operator panel on the page (docs/design/2026-11-19-real-safety-wiring.md 5.1, 5c-1b): register a
// pallet, confirm the start, submit with the registered revision, answer the operator check bound to what was
// pressed, finish a field recovery, bypass checks, rearm. The decisions are realpanel.js's; this file draws and sends.

import { answerKey, answerStillOpen, askAgainText, bypassButtons, checksKey, clockRateNotice, confirmRegion, confirmWaitText, manualOnlyNotice, palletConfirmTexts,
  panelShown, poseOf, preconditionRows, regionText, scanSparseRows, scanNoReturnRows, relocalizeClosedWhy, relocalizeResult, relocalizeView, startFields, startStateText, bStartText, statusIsMine,
  statusSig, submitClosedWhy, submitRevision, toggleShown, missionLine, modeLine, requestText, runWarningRows, scopeText,
  finalText } from "./realpanel.js";
import { reasonText } from "./results.js";
import { candidateRegisterFields, candidateRows, isRecognitionRegistered, observeOnlyNotice, observeText,
  missionWarnings, relookLine, retryLine, retryRegistered, recognitionCurrent, recognitionOf, recognitionRegistered, registeredPose, registrationWarnings,
  registrationWhy, submitFields, warnText }
  from "./realrecognition.js";

const $ = (id) => document.getElementById(id);
const TOGGLE_WAIT_MS = 2000; // a toggle not seen in real_status by then: told it did not apply

export function bindRealPanel(m, rejectText, clientId) {
  const panel = { registered: null, opKey: null, pressKey: null, toggle: null, targetsAsked: null, note: "" };
  m.realPanel = panel;
  panel.rejectText = rejectText; // the render's precondition rows (U3c)
  const say = (text) => {
    panel.note = text;
    const el = $("rp-msg");
    if (el) el.textContent = text;
  };
  const gens = () => m.session.generations;
  // every send: the session, the lease and the status object the buttons were last drawn for, still current and this
  // console's (5c-1b r1 P2-2, r2 P2-2) -- else dropped
  const ctxNow = () => ({ epoch: gens().session_epoch, lease: gens().lease_id, sig: statusSig(m.session.realStatus) });
  const same = (a, b) => Boolean(a && b && a.epoch === b.epoch && a.lease === b.lease && a.sig === b.sig);
  const inputOf = (ev) => (ev && Number.isInteger(ev.pointerId) && ev.pointerId >= 0 ? `p${ev.pointerId}` : "kbd");
  // Every panel button: the context drawn when its press began, per button and per input (pointer id or keyboard).
  // A click is resolved ONCE to its press (r10 P2-1) and passes only when that press's context, what is drawn and
  // now all agree (r5 P2, r6 P2-1). A pointer click needs its own press record -- never the newest drawing. A click
  // without a pointer id (older Safari) takes the single pointer press on that button; two, or none after a pointer
  // press, is ambiguous: refused, and the button stays refused until a fresh press starts with no pointer down
  // (r8-r10: the other pointer's click of the same moment is refused too).
  panel.press = {}; // key -> {input: drawn context}
  panel.pointerPressed = {}; // key -> a pointer pressed it since its last click
  panel.blocked = {}; // key -> refused until a fresh press with no pointer down
  panel.down = new Set(); // pointer inputs down now
  const panelEl = $("real-panel");
  const keyOf = (btn) => btn.id || `check:${btn.dataset.check}`;
  const begin = (ev) => {
    const btn = ev.target.closest("button");
    if (!btn || !panelEl.contains(btn)) return;
    const key = keyOf(btn);
    const input = inputOf(ev);
    if (input !== "kbd") {
      if (panel.blocked[key] && panel.down.size === 0) delete panel.blocked[key]; // a fresh press, nothing else down
      panel.pointerPressed[key] = true;
    }
    (panel.press[key] ??= {})[input] = panel.drawn ? { ...panel.drawn } : null; // what was drawn (r6 P2-1)
  };
  document.addEventListener("pointerdown", (ev) => { begin(ev); panel.down.add(inputOf(ev)); }, true);
  panelEl.addEventListener("keydown", (ev) => {
    if (ev.key !== "Enter") return;
    if (ev.repeat) { ev.preventDefault(); return; } // a held Enter clicks no panel button again (r6 P2-2)
    begin(ev);
  }, true);
  const forget = (input, keep) => {
    for (const [key, rec] of Object.entries(panel.press)) {
      if (input in rec && !(keep && keep(key))) {
        delete rec[input];
        if (panel.pressKey[key]) delete panel.pressKey[key][input];
      }
    }
  };
  const btnOf = (key) => (key.startsWith("check:") ? panelEl.querySelector(`button[data-check="${key.slice(6)}"]`) : $(key));
  // a pointer released off a button: no click follows there (r9 P2); a cancelled one: none anywhere (r5 P3)
  document.addEventListener("pointerup", (ev) => {
    const input = inputOf(ev);
    panel.down.delete(input);
    forget(input, (key) => { const b = btnOf(key); return Boolean(b && b.contains(ev.target)); });
  }, true);
  document.addEventListener("pointercancel", (ev) => { panel.down.delete(inputOf(ev)); forget(inputOf(ev)); }, true);
  // the click's press: {input, ctx} or {refused: true}
  const resolve = (key, ev) => {
    const rec = panel.press[key] || {};
    let input = inputOf(ev);
    // a click without a pointer id after a pointer press: not current Chrome -- unsupported, told once (scope 2026-11-19)
    if (input === "kbd" && panel.pointerPressed[key] && !("kbd" in rec)) $("rp-unsupported").hidden = false;
    if (panel.blocked[key]) {
      delete rec.kbd; // a keyboard press refused while blocked is consumed (r11 P3)
      return { refused: true };
    }
    if (input === "kbd" && !("kbd" in rec)) {
      const pointers = Object.keys(rec).filter((k) => k !== "kbd");
      if (pointers.length === 1) input = pointers[0];
      else if (pointers.length > 1 || panel.pointerPressed[key]) {
        panel.blocked[key] = true; // ambiguous: this and any click of the same moment refused (r10 P2-2)
        for (const k of pointers) forget(k);
        return { refused: true };
      }
    }
    const has = input in rec;
    const ctx = has ? rec[input] : null;
    if (has) delete rec[input];
    // a pointer click without its own press is refused; a keyboard-less synthetic click with no press at all: drawn
    if (!has && (input !== "kbd" || panel.pointerPressed[key])) return { refused: true };
    if (input !== "kbd") delete panel.pointerPressed[key];
    return { input, ctx: has ? ctx : panel.drawn };
  };
  const clickOk = (r) => !r.refused && same(r.ctx, ctxNow()) && same(panel.drawn, ctxNow()) && panel.mine;
  const guard = (fn, key) => (ev) => {
    const r = resolve(key, ev);
    if (!clickOk(r)) {
      if (r.input && panel.pressKey && panel.pressKey[key]) delete panel.pressKey[key][r.input]; // consumed (r6 P3)
      return say("세션·권한·상태가 바뀌었습니다 · 화면을 다시 보세요");
    }
    return fn(ev, r.input);
  };
  const send = (type, fields, okText) => m.session.request(type, fields).then((r) => {
    if (r && r.t === "reject") say(`거부 · ${rejectText(r.reason, r.detail)}`);
    else if (r && okText) say(okText);
    return r;
  });
  $("rp-register").onclick = guard(() => {
    const d = { epoch: gens().session_epoch };
    const pose = poseOf($("rp-x").value, $("rp-y").value, $("rp-yaw").value);
    const pallet = $("rp-pallet").value;
    if (!pallet || !pose) return say("팔레트와 자세(x, y, yaw)를 넣으세요");
    send("pallet_register", { pallet_id: pallet, pose }, "등록했습니다").then((r) => {
      if (r && r.t === "ack" && Number.isInteger(r.targets_revision)) {
        // what was sent, and (U3c) the register serial the vehicle gave it on a run with the per-pallet confirmation
        panel.registered = { session_epoch: d.epoch, revision: r.targets_revision, pallet, pose,
          serial: Number.isInteger(r.register_serial) ? r.register_serial : null };
        const now = poseOf($("rp-x").value, $("rp-y").value, $("rp-yaw").value);
        if ($("rp-pallet").value !== pallet || !now || now.some((v, i) => Math.abs(v - pose[i]) > 1e-9)) {
          say("등록했습니다 · 그 사이 입력을 바꿨으니 지금 입력으로 다시 등록하세요"); // (r8 P3)
        } else if (recognitionOf(m.session.realStatus)) {
          say("등록했습니다 · 직접 입력한 자세로 바꿨으니 이 팔레트의 인식 등록·확인은 무효입니다"); // (plan 5.2)
        }
        m.session.request("targets_request", {}); // the list with the registered pose
      }
    });
  }, "rp-register");
  $("rp-start").onclick = guard(() => {
    if (panel.toggle) return say("우회 변경이 적용되기를 기다립니다");
    const st = m.session.realStatus;
    const wait = confirmWaitText(panel.registered, st, m.session.targets);
    if (wait) return say(wait); // the registration kept when only the moment is not right (round 4 P3)
    const fields = startFields(panel.registered, st, m.session.targets);
    if (fields === null) return say("팔레트를 (다시) 등록한 뒤 확인하세요");
    const texts = palletConfirmTexts(st, panel.registered);
    if (texts !== null) {
      // U3c (plan 2.6): the six lines ticked for exactly the registration, lease and region on screen now
      // (Codex round 1 P1-1), and the inputs still name the registration
      const reg = panel.registered;
      const recog = isRecognitionRegistered(reg);
      if (recog && (reg.pose === null || !recognitionCurrent(reg, st))) {
        return say(reg.pose === null ? "등록 자세를 받는 중입니다" : "인식 등록이 바뀌었습니다 · 다시 등록하세요");
      }
      if (recog && registrationWhy(st) !== null) {
        return say(`인식 등록이 무효입니다 · ${rejectText(registrationWhy(st))}`); // (Codex 10b-1 round 1 P2-3)
      }
      if (!confirmRegion(reg, st, m.session.targets)) return say("확인할 영역이 아직 오지 않았습니다 · 잠시 뒤 다시 보세요");
      const box = $("rp-checks");
      const boxes = [...box.querySelectorAll("input[type=checkbox]")];
      if (box.dataset.key !== checksKey(st, gens(), reg, texts) || boxes.length !== texts.length
        || boxes.some((b) => !b.checked)) return say("여섯 항목을 모두 눈으로 확인하고 표시하세요");
      const pose = poseOf($("rp-x").value, $("rp-y").value, $("rp-yaw").value);
      if (!recog && ($("rp-pallet").value !== reg.pallet || !pose
        || pose.some((v, i) => Math.abs(v - reg.pose[i]) > 1e-9))) {
        return say("등록한 뒤 팔레트나 자세를 바꿨습니다 · 다시 등록하세요");
      }
      for (const b of boxes) b.checked = false; // consumed by this one send (Codex round 1 P2-2)
    }
    if (m.placement?.heightHeld()) return say("바꾼 높이를 차에 보낸 뒤 다시 누르세요");
    send("operator_start", fields, "시작 확인을 보냈습니다");
  }, "rp-start");
  // U3c (Codex round 1 P1-1): an edit of the pallet or the pose unticks the six lines, even if edited back
  for (const id of ["rp-pallet", "rp-x", "rp-y", "rp-yaw"]) {
    $(id).addEventListener("input", () => {
      for (const b of $("rp-checks").querySelectorAll("input[type=checkbox]")) b.checked = false;
    });
  }
  $("rp-submit").onclick = guard(() => {
    if (m.placement?.heightHeld()) return say("바꾼 높이를 차에 보낸 뒤 다시 누르세요");
    if (panel.toggle) return say("우회 변경이 적용되기를 기다립니다"); // from the toggle's send on (r2 P2-3)
    const rev = submitRevision(panel.registered, m.session.realStatus, m.session.targets);
    if (rev === null) return say("팔레트를 (다시) 등록하세요");
    // the inputs still name what was registered (r7 P2-1: an edited pose after the registration is not sent under it)
    const reg = panel.registered;
    const recog = isRecognitionRegistered(reg);
    const pose = poseOf($("rp-x").value, $("rp-y").value, $("rp-yaw").value);
    if (recog) {
      // plan 5.2: the vehicle's current recognition registration, its pose received
      if (reg.pose === null) return say("등록 자세를 받는 중입니다");
      if (!recognitionCurrent(reg, m.session.realStatus)) return say("인식 등록이 바뀌었습니다 · 다시 등록하세요");
      const invalid = registrationWhy(m.session.realStatus);
      if (invalid !== null) return say(`인식 등록이 무효입니다 · ${rejectText(invalid)}`);
    } else if ($("rp-pallet").value !== reg.pallet || !pose || pose.some((v, i) => Math.abs(v - reg.pose[i]) > 1e-9)) {
      return say("등록한 뒤 팔레트나 자세를 바꿨습니다 · 다시 등록하세요");
    }
    send("mission_submit", submitFields(reg, recog ? reg.pallet : $("rp-pallet").value, $("rp-dest").value, rev),
      "작업 지시를 보냈습니다").then((r) => {
      if (r && r.t === "reject" && r.reason === "stale_targets") {
        panel.registered = null; // register again with the new list (r1 P2-4)
        m.session.request("targets_request", {});
      }
    });
  }, "rp-submit");
  // 10b-1 (plan 5.1-5.2): observe, and register a candidate by its id (no pose); the pose comes with the targets
  $("rp-observe").onclick = guard(() => {
    const pallet = $("rp-pallet").value;
    if (!pallet) return say("팔레트를 고르세요");
    send("recognize", { stage: $("rp-rec-stage").value, pallet_id: pallet }, "관측을 시작했습니다");
  }, "rp-observe");
  $("rp-rec-cands").addEventListener("click", (ev) => {
    const btn = ev.target.closest("button[data-candidate]");
    if (!btn) return;
    guard(() => {
      const d = { epoch: gens().session_epoch };
      const pallet = btn.dataset.pallet;
      send("pallet_register", candidateRegisterFields(pallet, btn.dataset.candidate), "인식 후보를 등록했습니다 · 등록 자세를 받는 중")
        .then((r) => {
          const reg = recognitionRegistered(r, d.epoch, pallet);
          if (reg) {
            panel.registered = reg;
            m.session.request("targets_request", {}); // the pallet's registered pose (plan 5.2)
            // bundle 3 (plan 3): the registration's warnings are shown, never blocking
            const w = (r.warnings ?? []).map(warnText);
            if (w.length) say(`인식 후보를 등록했습니다 · 경고: ${w.join(", ")} · 등록 자세를 받는 중`);
          }
        });
    }, btn.id)(ev);
  });
  // the operator answer: the key of the request on screen when the press began (r1 P2-1)
  // a press record per button and per input (pointer id, or the keyboard) -- a click uses only its own input's
  // record (r3 P2-2, r4 P2-2: a second pointer, on either button, does not change the first one's)
  panel.pressKey = { "rp-confirm": {}, "rp-reject": {} };
  const press = (id, input) => { panel.pressKey[id][input] = panel.opKey ? { ...panel.opKey } : null; };
  for (const id of ["rp-confirm", "rp-reject"]) {
    $(id).onpointerdown = (ev) => press(id, inputOf(ev));
    $(id).onkeydown = (ev) => {
      if (ev.key !== "Enter") return; // Enter only: Space would also click a focused button (r2 P3)
      if (ev.repeat) { ev.preventDefault(); return; } // a held key does not take a newer request (r2 P2-1)
      press(id, "kbd");
    };
  }
  const answer = (verdict, ev, input) => {
    const id = verdict === "confirm" ? "rp-confirm" : "rp-reject";
    const records = panel.pressKey[id];
    // its own input's record; none at all (a click with no press seen): the request drawn now
    const key = input in records ? records[input] : (Object.keys(records).length ? null : panel.opKey);
    delete records[input];
    if (!answerStillOpen(key, m.session.realStatus)) return say("확인 요청이 바뀌었습니다 · 화면을 다시 보세요");
    const again = verdict === "confirm" ? askAgainText(m.session.realStatus) : null;
    if (again && panel.sure !== JSON.stringify(key)) {
      panel.sure = JSON.stringify(key);
      return say(again);
    }
    send("operator_answer", { kind: key.kind, serial: key.serial, verdict }, verdict === "confirm" ? "확인했습니다" : "거부했습니다");
  };
  $("rp-confirm").onclick = guard((ev, input) => answer("confirm", ev, input), "rp-confirm");
  $("rp-reject").onclick = guard((ev, input) => answer("reject", ev, input), "rp-reject");
  $("rp-recovery").onclick = guard(() => {
    const st = m.session.realStatus;
    const drawn = panel.recoveryId;
    // the newest number, the same as drawn, under the session it was drawn for (r1 P2-2)
    if (!Number.isInteger(drawn) || !st || st.field_recovery !== drawn) {
      return say("현장 복구 번호가 바뀌었습니다 · 다시 보세요");
    }
    send("recovery", { recovery_id: drawn, action: "done" }, "현장 복구 완료를 보냈습니다");
  }, "rp-recovery");
  $("rp-rearm").onclick = guard(() => send("rearm", {}, "재무장을 보냈습니다"), "rp-rearm");
  // 5c-2 (design 6, 9): the generation sent is the one drawn when the press began -- guard() refuses the click when
  // the status signature (it holds relocalize_generation) changed since, so the drawn and the current one are equal
  const relocalize = (type, okText) => () => {
    const gen = m.session.realStatus && m.session.realStatus.relocalize_generation;
    if (!Number.isInteger(gen)) return say("다시 확인할 위치가 없습니다");
    send(type, { generation: gen }, okText).then((r) => {
      if (r && r.t === "ack") {
        panel.relocAck = { session_epoch: gens().session_epoch, generation: r.generation, attempt: r.attempt, type };
      }
    });
  };
  $("rp-reloc-confirm").onclick = guard(relocalize("relocalize_confirm", "재위치 확인을 보냈습니다 · 판정을 기다립니다"),
    "rp-reloc-confirm");
  $("rp-reloc-declare").onclick = guard(relocalize("relocalize_declare", "시작 자세 선언을 보냈습니다 · 판정을 기다립니다"),
    "rp-reloc-declare");
  $("rp-bypass").onclick = (ev) => {
    const btn = ev.target.closest("button[data-check]");
    if (!btn || btn.disabled) return;
    const ok = clickOk(resolve(`check:${btn.dataset.check}`, ev));
    if (!ok) return say("세션·권한·상태가 바뀌었습니다 · 화면을 다시 보세요");
    if (panel.toggle) return say("앞선 우회 변경이 적용되기를 기다립니다"); // one at a time (r2 P2-3)
    // tracked from the send: the submit and the start check are closed at once; the 2 s run from the ack
    const toggle = { check: btn.dataset.check, on: btn.dataset.bypassed !== "true", at: null,
      epoch: gens().session_epoch, lease: gens().lease_id }; // bound to the session and lease (r3 P3)
    panel.toggle = toggle;
    say("우회 변경을 보냈습니다");
    m.session.request("check_bypass", { check: toggle.check, on: toggle.on }).then((r) => {
      // dropped, or another session or lease by now: its answer tells nothing (r5-r6 P3)
      if (panel.toggle !== toggle || toggle.epoch !== gens().session_epoch || toggle.lease !== gens().lease_id) {
        if (panel.toggle === toggle) {
          panel.toggle = null;
          say(""); // its note goes with it (r7 P3)
        }
        return;
      }
      if (r && r.t === "ack") {
        toggle.at = performance.now();
        say("다음 틱에 적용합니다");
      } else {
        panel.toggle = null; // refused or lost: nothing to wait for
        if (r && r.t === "reject") say(`거부 · ${rejectText(r.reason, r.detail)}`);
      }
    });
  };
}

export function renderRealPanel(m, clientId) {
  const el = $("real-panel");
  if (!el) return;
  const st = m.session.realStatus;
  const finalOnly = !panelShown(st) && finalText(m.session.realFinal);
  if (finalOnly) {
    // a session that ended before its first status still shows its final verdict (Codex PR-c2 impl round 1 P2-6)
    if (m.realPanel) m.realPanel.confirmRegion = null;
    el.hidden = false;
    $("rp-status").textContent = finalOnly;
    return;
  }
  el.hidden = !panelShown(st);
  if (el.hidden) {
    if (m.realPanel) m.realPanel.confirmRegion = null; // a new session without a status: no old region on the map
    return;
  }
  const panel = m.realPanel;
  const gens = m.session.generations;
  // only a status received while this lease was held counts (r2 P2-2; protocol.js records it at receipt)
  const mine = statusIsMine(st, gens, clientId) && m.session.realStatusLease === gens.lease_id;
  panel.mine = mine;
  panel.drawn = { epoch: gens.session_epoch, lease: gens.lease_id, sig: statusSig(st) };
  if (panel.registered && panel.registered.session_epoch !== gens.session_epoch) panel.registered = null;
  const retried = retryRegistered(st, panel.registered, gens.session_epoch); // 10b-3b-3: the same C registered again
  if (retried) {
    panel.registered = retried;
    m.session.request("targets_request", {}); // its pose comes with the targets, as after a register ack
  }
  if (isRecognitionRegistered(panel.registered) && panel.registered.pose === null) {
    // plan 5.2: the registered pose from the targets of that revision; a newer list first: register again
    const p = registeredPose(panel.registered, m.session.targets);
    if (p === "changed") {
      panel.registered = null;
      panel.note = "등록이 바뀌었습니다 · 다시 등록하세요";
      $("rp-msg").textContent = panel.note;
    } else if (Array.isArray(p)) {
      panel.registered.pose = p;
    }
  }
  // the target list once per session when none came with the welcome (r1 P2-5)
  if (!m.session.targets && panel.targetsAsked !== gens.session_epoch && gens.session_epoch !== null) {
    const epoch = gens.session_epoch;
    panel.targetsAsked = epoch; // one in flight; a refusal clears it to ask again (r2 P2-5)
    m.session.request("targets_request", {}).then((r) => {
      if (r && r.t === "reject") {
        if (panel.targetsAsked === epoch) panel.targetsAsked = null;
        panel.note = `대상 목록을 받지 못했습니다 · ${r.reason} · 다시 요청합니다`;
        $("rp-msg").textContent = panel.note;
      }
    });
  }
  // a toggle shown, or not by its deadline (then told; r1 P2-3)
  let t = panel.toggle;
  if (t && (t.epoch !== gens.session_epoch || t.lease !== gens.lease_id)) {
    panel.toggle = t = null; // another session or lease: that toggle tells nothing of this one (r3 P3)
    panel.note = ""; // nor its waiting note (r4 P3)
    $("rp-msg").textContent = "";
  }
  if (t && t.at !== null && (toggleShown(t, st) || performance.now() - t.at > TOGGLE_WAIT_MS)) {
    panel.note = toggleShown(t, st) ? "우회 변경이 적용됐습니다" // (r2 P3)
      : "우회 변경이 적용되지 않았습니다 · 실차 상태의 우회 목록을 보세요";
    $("rp-msg").textContent = panel.note;
    panel.toggle = null;
  }
  const linkUp = !m.link || m.link.up !== false;
  const fresh = linkUp && m.session.realStatusLease !== null && m.session.realStatusLease === gens.lease_id;
  // PR-c2: the transport mode on the status line; the session's final verdict once the run has ended
  const final = finalText(m.session.realFinal);
  const shown = final || (st ? [`허가 ${st.permit?.state ?? "—"} · ${missionLine(st, reasonText)}`, modeLine(st)]
    .filter(Boolean).join(" · ") : "실차 상태 대기 중");
  // disconnected, or reconnected with no status of this lease yet: the last received values, said so (r12-r13 P3)
  $("rp-status").textContent = fresh ? shown : `${linkUp ? "새 상태 대기" : "연결 끊김"} · 마지막 수신 값: ${shown}`;
  el.classList.toggle("stale", !fresh);
  const fill = (sel, items, idKey) => {
    const want = items.map((x) => x[idKey]).join("|");
    if (sel.dataset.items === want) return;
    const keep = sel.value;
    sel.innerHTML = items.map((x) => `<option value="${x[idKey]}">${x[idKey]}</option>`).join("");
    sel.dataset.items = want;
    if (items.some((x) => x[idKey] === keep)) sel.value = keep;
  };
  fill($("rp-pallet"), m.session.targets?.pallets ?? [], "pallet_id");
  fill($("rp-dest"), m.session.targets?.destinations ?? [], "destination_id");
  const why = mine ? submitClosedWhy(st, true, Boolean(panel.toggle)) : "이 콘솔의 실차 상태가 아닙니다(권한·세션)";
  for (const id of ["rp-register", "rp-start", "rp-submit"]) $(id).disabled = why !== null;
  $("rp-why").textContent = why ?? "";
  $("rp-rearm").hidden = !(mine && (st.permit?.state === "LATCHED" || st.mode === "STOPPED"));
  $("rp-start-state").textContent = [startStateText(st), bStartText(st), scopeText(st)].filter(Boolean).join(" · ");
  // U3c (plan 2.9): the precondition rows -- pass grey, blocked red, bypassed orange
  // bundle 5a: an open sparse or empty scan episode follows as an orange warning row
  // bundle 5b: the no-return clearing's warnings (unmeasured mount, ring-off directions, format, closed sectors)
  // PR-c2: the run's live warnings (duration_capped, run_time_short, withdraw_blocked, the zero cap, a record close)
  const rows = [...preconditionRows(st, panel.rejectText ?? ((r) => r)), ...scanSparseRows(st), ...scanNoReturnRows(st),
    ...runWarningRows(st)];
  const pre = $("rp-pre");
  const rowSig = rows.map((r) => `${r.key}:${r.cls}:${r.text}`).join("|");
  if (pre.dataset.sig !== rowSig) {
    pre.replaceChildren(...rows.map((r) => {
      const div = document.createElement("div");
      div.className = `rp-pre ${r.cls}`;
      div.textContent = r.text;
      return div;
    }));
    pre.dataset.sig = rowSig;
  }
  pre.hidden = rows.length === 0;
  // U3c (plan 2.6): the region the confirmation would bind, then the six lines -- only for this console's current
  // registration, unticked again whenever the session, lease, registration, generation or lines change
  // 10b-1 (plan 5.1): the recognition group -- hidden when the run has recognition off
  const rec = recognitionOf(st);
  $("rp-rec").hidden = rec === null;
  if (rec !== null) {
    const notice = observeOnlyNotice(st);
    $("rp-rec-notice").hidden = notice === "";
    $("rp-rec-notice").textContent = notice;
    const rw = registrationWarnings(st); // the registration's warnings now (a correction moving after the ack)
    const mw = missionWarnings(st); // 10b-3b-2: the C mission's warnings while it runs
    const rl = retryLine(st); // 10b-3b-3: the C hold retry's state
    const lk = relookLine(st); // c-relook: the vehicle's own relook and the move it is about to make
    $("rp-rec-observe").textContent = observeText(st) + (rw.length ? ` · 등록 경고: ${rw.join(", ")}` : "")
      + (mw.length ? ` · C 임무 경고: ${mw.join(", ")}` : "") + (rl ? ` · ${rl}` : "") + (lk ? ` · ${lk}` : "");
    $("rp-observe").disabled = why !== null;
    const crows = candidateRows(st, panel.rejectText ?? ((r) => r));
    const csig = JSON.stringify([crows, why, mine]);
    const cands = $("rp-rec-cands");
    if (cands.dataset.sig !== csig) {
      cands.replaceChildren(...crows.map((c) => {
        const row = document.createElement("div");
        row.className = `rp-cand${c.registrable ? "" : " off"}`; // a candidate that cannot be registered: grey
        row.textContent = `${c.suggested ? "★추천 " : ""}${c.pallet} · ${c.id} · ${c.stage} · ${c.where} · ${c.votes}표 · 신뢰도 `
          + `${c.confidence} · 남은 ${c.expires}${c.warnings.length ? ` · 경고: ${c.warnings.join(", ")}` : ""}`
          + `${c.why ? ` · ${c.why}` : ""} `;
        const b = document.createElement("button");
        b.className = "btn";
        b.type = "button";
        b.id = `rp-rec-reg-${c.id}`;
        b.dataset.candidate = c.id;
        b.dataset.pallet = c.pallet;
        b.textContent = "등록";
        b.disabled = !c.registrable || why !== null;
        row.append(b);
        return row;
      }));
      cands.dataset.sig = csig;
    }
  }
  const texts = palletConfirmTexts(st, panel.registered);
  const region = texts === null ? null : confirmRegion(panel.registered, st, m.session.targets);
  panel.confirmRegion = region; // the map draws it (main.js)
  const checks = $("rp-checks");
  checks.hidden = texts === null;
  $("rp-start").textContent = texts === null ? "시작 확인" : "팔레트 확인";
  const ckey = region ? checksKey(st, gens, panel.registered, texts) : `wait:${confirmWaitText(panel.registered, st, m.session.targets)}`;
  if (checks.dataset.key !== ckey) {
    const head = document.createElement("div");
    head.className = "hint";
    head.textContent = region ? regionText(region, st.register_region?.kind ?? null)
      : confirmWaitText(panel.registered, st, m.session.targets);
    checks.replaceChildren(head, ...(region ? texts : []).map((text, i) => {
      const label = document.createElement("label");
      const box = document.createElement("input");
      box.type = "checkbox";
      box.id = `rp-check-${i + 1}`;
      label.append(box, ` ${i + 1}. ${text}`);
      return label;
    }));
    checks.dataset.key = ckey;
  }
  const key = answerKey(st);
  panel.opKey = key;
  $("rp-op").textContent = key ? `확인 요청 #${key.serial} · ${requestText(st) || key.kind}` : "열린 확인 요청 없음";
  $("rp-confirm").disabled = $("rp-reject").disabled = !key || !mine;
  panel.recoveryId = st && Number.isInteger(st.field_recovery) ? st.field_recovery : null;
  $("rp-recovery").hidden = panel.recoveryId === null;
  $("rp-recovery").disabled = !mine;
  $("rp-recovery").textContent = panel.recoveryId === null ? "" : `현장 복구 #${panel.recoveryId} 완료`;
  // 5c-2 (design 6, 9): the relocalization row
  const rv = relocalizeView(st);
  const told = relocalizeResult(panel.relocAck, st);
  $("rp-reloc").hidden = !rv.open && !told;
  const STATE = { waiting: "판정 대기", confirmed: "확인됨", declared: "선언으로 확인됨", refused: "거부됨", idle: "" };
  $("rp-reloc-state").textContent = rv.open ? `재위치 필요 · 세대 ${rv.generation}` + (told
    ? ` · ${STATE[told.state] ?? told.state}${told.reason ? ` (${told.reason})` : ""}` : "") + (rv.gap ? ` · 시작과 ${rv.gap}` : "")
    : (told ? `재위치 ${STATE[told.state] ?? told.state}` : "");
  $("rp-standing").textContent = rv.standing ? "정지 ✓" : "정지 아님";
  const clock = clockRateNotice(st);
  $("rp-clock").hidden = clock === null;
  $("rp-clock").textContent = clock ? clock.text : "";
  $("rp-clock").classList.toggle("warn", Boolean(clock && clock.warn));
  const manual = manualOnlyNotice(st);
  $("rp-manual-only").hidden = manual === "";
  $("rp-manual-only").textContent = manual;
  const rwhy = mine ? relocalizeClosedWhy(st, true) : "이 콘솔의 실차 상태가 아닙니다(권한·세션)";
  for (const id of ["rp-reloc-confirm", "rp-reloc-declare"]) {
    $(id).disabled = rwhy !== null;
    $(id).dataset.why = rwhy ?? "";
  }
  const buttons = bypassButtons(st, mine);
  const sig = buttons.map((b) => `${b.check}:${b.bypassed}:${b.enabled}:${b.why}`).join("|"); // the reason too (r1 P3)
  const box = $("rp-bypass");
  if (box.dataset.sig !== sig) {
    box.innerHTML = buttons.map((b) => `<button class="btn${b.bypassed ? " warn" : ""}" type="button" data-check="${b.check}" data-bypassed="${b.bypassed}"${b.enabled ? "" : " disabled"} title="${b.why ?? ""}">${b.label} · ${b.bypassed ? "우회 중" : "켬"}</button>`).join("");
    box.dataset.sig = sig;
  }
}
