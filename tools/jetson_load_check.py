#!/usr/bin/env python3
"""C14 ``jetson_load`` (docs/plans/2026-12-07-c14-jetson-load-check.md, s10 fill order row 31): one operating run's
record (``run.jsonl`` of tools/real_autonomy.py, run on the Jetson with the scan source, the bridge and the runner)
judged for the 50 Hz tick, the STATE age, the 25 ms send gate over the normal DRIVE candidates and the layer's deadline
events, with the seven binds ``s10_preconditions.yaml``'s ``jetson_load`` takes proposed from the record and the run's
own ``lidar.yaml``. The tool writes no approval: the entry it proposes is the lead's and the user's to enter.

    python tools/jetson_load_check.py <run folder or run.jsonl> --lidar config/real/lidar.yaml [--arch arm64]
        [--json c14.json]

Exit 0 passed, 1 failed, 2 cannot tell (an incomplete record, a bind that cannot be told, another lidar file)."""

from __future__ import annotations

import argparse
import datetime as _dt
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import yaml

TICK_NS = 20_000_000          # real_run.TICK_NS: the 50 Hz schedule
SKIP_FACTOR = 1.5             # an interval this many ticks long skipped a boundary
GATE_BUDGET_NS = 25_000_000   # real_loop tick_slow: SLOW_TICK_S - EVIDENCE_READ_MAX_S after the tick's start
MIN_CANDIDATES = 500          # row 31: provisional, the normal DRIVE candidates that reached the gate
GATE_FAILS = ("tick_slow", "write_late", "measurement_stale", "evidence_slow")
LAYER_EVENTS = ("layer_overdue", "layer_latency_exceeded", "layer_first_map_missing", "layer_worker_dead")
STOP_FILES = ("layer", "budget", "odometry_age", "vehicle", "watch")  # real_preconditions.STOP_FILES
EXIT_PASS, EXIT_FAIL, EXIT_UNDECIDABLE = 0, 1, 2
TAKEN_SOURCE = "taken_source:"  # lidar_cfg.TAKEN_SOURCE
NR1_ANS = (0x81, 0x82, 0x83, 0x85)  # real_preconditions.NR1_ANS (patch 0003's nr1 answer types)
NORMAL_ENDS = ("deadline", "signal", "replay_eof", "mission_done")  # real_run.stop_reason's clean ends


def policy_sha256(head_policy) -> str:
    """real_preconditions.no_return_policy_sha256's hash of a policy head (sorted JSON, no spaces)."""
    return hashlib.sha256(json.dumps(head_policy, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


def _dist_ms(ns) -> dict:
    a = np.asarray(ns, dtype=np.float64) / 1e6
    if a.size == 0:
        return {"n": 0, "p50_ms": None, "p99_ms": None, "max_ms": None}
    return {"n": int(a.size), "p50_ms": float(np.percentile(a, 50)), "p99_ms": float(np.percentile(a, 99)),
            "max_ms": float(a.max())}


def _ticks(rows, end_due_ns=None) -> dict:
    """The run's own ticks (the closing has its own schedule), by the boundary each one ran for (``due_ns``, the
    runner's ``first + k x 20 ms``): a step of more than one period between two ticks' boundaries skipped one. A
    record without ``due_ns`` cannot tell a skip (the start's own offset is unknown): None."""
    ticks = [r for r in rows if r.get("t") == "tick" and r.get("ns") is not None and r.get("branch") != "closing"]
    iv = [int(round(float(r["interval_s"]) * 1e9)) for r in ticks if r.get("interval_s") is not None]
    el = [int(round(float(r["elapsed_s"]) * 1e9)) for r in ticks if r.get("elapsed_s") is not None]
    if not ticks or any(r.get("due_ns") is None for r in ticks):
        return {"ticks": len(ticks), "skipped": None, "late": _dist_ms([]), "interval": _dist_ms(iv),
                "elapsed": _dist_ms(el)}
    due = [int(r["due_ns"]) for r in ticks]
    if end_due_ns is not None:
        due.append(int(end_due_ns))  # the boundary the next tick would have run for: a skip after the last tick
    skipped = sum(max(0, (b - a) // TICK_NS - 1) for a, b in zip(due, due[1:]))
    late = [int(r["ns"]) - d for r, d in zip(ticks, due)]
    return {"ticks": len(ticks), "skipped": skipped, "late": _dist_ms(late), "interval": _dist_ms(iv),
            "elapsed": _dist_ms(el)}


def _state(rows, max_age_s, end) -> dict:
    """Each tick's STATE age at its start (the newest STATE received at or before it -- a STATE read inside the tick
    is recorded before the tick row but received after its start), every gap between two receipts, and the stale
    refusals and a lost link the record names."""
    limit = None if max_age_s is None else int(round(float(max_age_s) * 1e9))
    newest, ages, before, rx_seen = None, [], 0, []
    held = []  # receipts recorded but after the current tick's start
    for r in rows:
        if r.get("t") == "state" and r.get("rx_ns") is not None:
            rx_seen.append(int(r["rx_ns"]))
            held.append(int(r["rx_ns"]))
        elif r.get("t") == "tick" and r.get("ns") is not None:
            ns = int(r["ns"])
            ok = [x for x in held if x <= ns]
            if ok:
                newest = max(ok) if newest is None else max(newest, max(ok))
            held = [x for x in held if x > ns]
            if newest is None:
                before += 1
            else:
                ages.append(ns - newest)
    rx = sorted(rx_seen)
    gaps = [b - a for a, b in zip(rx, rx[1:])]
    stale = sum(1 for r in rows if r.get("t") == "cause" and str(r.get("why")) == "measurement_stale")
    lost = "link_lost" in str((end or {}).get("reason")) or "link_lost" in str((end or {}).get("closing")) \
        or bool((end or {}).get("device_lost"))
    over = None if limit is None else sum(1 for a in ages if a > limit)
    gaps_over = None if limit is None else sum(1 for g in gaps if g > limit)
    return {"max_age_ms": None if limit is None else limit / 1e6, "before_first_state": before, "over": over,
            "gaps_over": gaps_over, "stale_refusals": stale, "link_lost": lost, "age": _dist_ms(ages),
            "gap": _dist_ms(gaps)}


def _gate(rows) -> dict:
    """The normal DRIVE candidates: a DRIVE gate row with a judged time, not a half-written frame being finished,
    whose frame (the newest queued under its 16-bit seq) was queued as a drive; each one's ``ns0`` against the start
    of the tick it belongs to (the next tick row: the loop records a tick's gate rows before its tick row). Any timing
    refusal in the record fails it, the gate's and the send's alike."""
    purpose: dict = {}
    pending, budgets, verdicts, fails, first_tick = [], [], {}, 0, None
    for r in rows:
        t = r.get("t")
        if t == "frame_queued":
            purpose[r.get("seq")] = r.get("purpose")
        elif t == "gate":
            v = str(r.get("verdict"))
            verdicts[v] = verdicts.get(v, 0) + 1
            if v.split(":", 1)[0] in GATE_FAILS:
                fails += 1
            if r.get("kind") == "DRIVE" and not r.get("continuing") and purpose.get(r.get("seq")) == "drive" \
                    and r.get("ns0") is not None:
                pending.append(int(r["ns0"]))
        elif t == "tick" and r.get("ns") is not None:
            if "tick_slow" in str(r.get("reason") or ""):
                fails += 1  # the send's own tick_slow is only in the tick's reason
            if pending and first_tick is None:
                first_tick = int(r["ns"])
            budgets.extend(ns0 - int(r["ns"]) for ns0 in pending)
            pending = []
    over = sum(1 for b in budgets if b > GATE_BUDGET_NS)
    return {"candidates": len(budgets), "min_candidates": MIN_CANDIDATES, "over_budget": over,
            "budget_ms": GATE_BUDGET_NS / 1e6, "after_tick": _dist_ms(budgets), "timing_refusals": fails,
            "verdicts": verdicts, "unmatched": len(pending), "first_candidate_tick_ns": first_tick}


def _event_ns(r):
    for k in ("ns", "ns0", "decided_ns"):
        if r.get(k) is not None:
            return int(r[k])
    return None


def _layer(rows, head, end, window_start_ns) -> dict:
    """The recorded deadline events. A transient ``layer_overdue`` before the first normal DRIVE candidate's tick
    (the start-up, while the odometry history the layer's placement needs is still being built) is reported apart
    and not judged; a latch (``layer_latency_exceeded``), a dead worker or a map late for over a second (waited for since
    2026-12-18, the mission's end before) counts wherever it is."""
    events, start_events = [], []
    for r in rows:
        t = r.get("t")
        txt = None
        if t == "cause":
            txt = str(r.get("why"))
        elif t == "gate":
            txt = str(r.get("verdict"))
        elif t == "frame_queued":
            txt = str(r.get("why") or "")
        elif t == "tick" and r.get("overdue_since") is not None:
            txt = "layer_overdue"
        if txt and any(e in txt for e in LAYER_EVENTS):
            ns = _event_ns(r)
            latch = any(e in txt for e in LAYER_EVENTS[1:]) or (
                t == "tick" and ns is not None and head.get("start_ns") is not None
                and (ns - int(head["start_ns"])) / 1e9 - float(r["overdue_since"]) > 1.0)
            early = window_start_ns is None or (ns is not None and ns < window_start_ns)
            (start_events if early and not latch else events).append({"t": t, "what": txt, "ns": ns})
    counts = (end or {}).get("layer_counts") or {}
    nr = head.get("no_return")
    return {"recorded_deadline_events": len(events), "first_events": events[:5],
            "start_up_events": len(start_events), "first_start_up_events": start_events[:5],
            "window_start_ns": window_start_ns,
            "installs": int(counts.get("installs") or 0), "layer_counts": counts,
            "promotion_policy_active": None if nr is None else not nr.get("disabled", False),
            "not_recorded": "each use's last beam -> first use latency, a transient overdue cleared before the "
                            "watchdog saw it, and whether promotion and the planning snapshot ran together (lead "
                            "2026-12-07, docs/plans/2026-12-07-scan-standard-mode-c14-key.md 3)"}


def _taken_sources(end) -> dict:
    """``taken_source:<image_id>|<ans_type>|<ranges>`` counters of the run's scan source (end ``scan_counts``)."""
    counts = (end or {}).get("scan_counts") or {}
    return {k[len(TAKEN_SOURCE):]: int(v) for k, v in counts.items() if str(k).startswith(TAKEN_SOURCE) and v}


def _binds(head, end, lidar_raw, arch) -> tuple[dict, list, dict]:
    why = []
    hashes = head.get("hashes") or {}
    stop = {n: hashes.get(n) for n in STOP_FILES}
    if any(not isinstance(v, str) or len(v) != 64 for v in stop.values()):
        why.append("binds:stop_files")
    images = lidar_raw.get("scan_image") if isinstance(lidar_raw.get("scan_image"), dict) else {}
    tag = images.get(arch)
    mode = lidar_raw.get("scan_mode")
    modes = lidar_raw.get("scan_modes") if isinstance(lidar_raw.get("scan_modes"), dict) else {}
    mode_ans = (modes.get(mode) or {}).get("ans_type") if isinstance(modes.get(mode), dict) else None
    timing = lidar_raw.get("timing") if isinstance(lidar_raw.get("timing"), dict) else {}
    applies = timing.get("applies_to") if isinstance(timing.get("applies_to"), dict) else {}
    taken = _taken_sources(end)
    image = ranges = None
    seen = {"taken_sources": taken, "applies_to_image_id": applies.get("image_id"), "mode_ans_type": mode_ans}
    if len(taken) != 1:
        why.append(f"binds:scan_source ({len(taken)} image/format kinds taken, needs exactly 1)")
    else:
        image_id, ans, fmt = next(iter(taken)).split("|")
        expected = None if mode_ans is None else ("nr1" if int(mode_ans) in NR1_ANS else "nan0")
        seen["expected_ranges"] = expected
        if str(ans) != str(mode_ans):
            why.append(f"binds:scan_mode (the frames answered {ans}, {mode} is {mode_ans})")
        elif fmt != expected:
            why.append(f"binds:scan_ranges (the frames gave {fmt}, {mode} gives {expected})")
        else:
            ranges = fmt
        if image_id != applies.get("image_id"):
            why.append("binds:scan_image (the frames' image is not lidar.yaml timing.applies_to.image_id)")
        else:
            image = image_id
    nr = head.get("no_return")
    # the kernels the run computed with (real_run.prepare_run: kernels.prefer_fast): C14 is the Jetson's load with
    # numba (installed 2026-12-07); a run on other kernels measured another load
    kern = head.get("kernels") if isinstance(head.get("kernels"), dict) else {}
    kmode = kern.get("mode")
    if kmode is not None and kmode != "numba":
        why.append(f"binds:kernels (the run computed with {kmode}; C14 is measured with numba)")
    out = {"stop_files": stop, "kernels": "numba" if kmode == "numba" else None, "scan_image_tag": tag if isinstance(tag, str) and tag else None,
           "scan_image": image, "scan_mode": mode if isinstance(mode, str) and mode else None, "scan_ranges": ranges,
           "no_return_policy_sha256": None if nr is None else policy_sha256(nr)}
    why += [f"binds:{k}" for k, v in out.items() if k != "stop_files" and v is None
            and not any(w.startswith(f"binds:{k}") for w in why)]
    return out, why, seen


def _kind(head) -> str:
    """operating (the real board), replay_hil (7r: a real observe record replayed against the HIL model -- s10 row
    31's load run) or hil (the model alone, no scan source)."""
    if not head.get("synthetic"):
        return "operating"
    return "replay_hil" if (head.get("hashes") or {}).get("replay_record") else "hil"


def check(run_path, lidar_path, *, arch: str = "arm64") -> dict:
    run_path = Path(run_path)
    if run_path.is_dir():
        run_path = run_path / "run.jsonl"
    data = run_path.read_bytes()  # the rows judged and the sha256 reported come from these same bytes
    rows, bad = [], 0
    for line in data.decode("utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            bad += 1  # a line cut while it was written (the last) or damaged: the record is not read whole
            continue
        if isinstance(row, dict):
            rows.append(row)
        else:
            bad += 1
    head = next((r for r in rows if r.get("t") == "head"), None) or {}
    end = rows[-1] if rows and rows[-1].get("t") == "end" else None
    undecidable = []
    if bad:
        undecidable.append(f"unreadable_lines:{bad}")
    if end is None:
        undecidable.append("no_end_row (the record's last row is not its end)")
    elif end.get("record_incomplete"):
        undecidable.append(f"record_incomplete:{end['record_incomplete']}")
    if not head:
        undecidable.append("no_head_row")
    marks = [k for k in ("not_for_judgement", "synthetic_inputs") if head.get(k)]
    if marks:
        undecidable.append(f"rehearsal:{'+'.join(marks)} (a synthetic record or a config outside config/real)")
    bypassed = sorted({str(b) for r in ((end or {}).get("results") or []) if isinstance(r, dict)
                       for b in (r.get("bypassed") or [])}
                      | {str(e.get("check")) for e in ((end or {}).get("bypass_events") or [])
                         if isinstance(e, dict) and e.get("event") == "bypass_on"})
    if "layer_timing" in bypassed:
        undecidable.append("bypass:layer_timing (the layer's deadline was not watched)")
    lidar_bytes = Path(lidar_path).read_bytes()
    if hashlib.sha256(lidar_bytes).hexdigest() != (head.get("hashes") or {}).get("lidar"):
        undecidable.append("lidar:not_the_runs_file")
    lidar_raw = yaml.safe_load(lidar_bytes.decode("utf-8")) or {}

    ticks = _ticks(rows, (end or {}).get("end_due_ns"))
    state = _state(rows, head.get("state_max_age_s"), end)
    gate = _gate(rows)
    layer = _layer(rows, head, end, gate["first_candidate_tick_ns"])
    binds, bind_why, sources = _binds(head, end, lidar_raw, arch)
    kind = _kind(head)

    fail, unknown = [], []
    if ticks["skipped"] is None:
        unknown.append("tick:no due_ns in the tick rows (a record from before the C14 check)")
    elif ticks["skipped"]:
        fail.append(f"tick:{ticks['skipped']} skipped 50 Hz boundaries")
    reason, closing = str((end or {}).get("reason")), (end or {}).get("closing")
    if end is not None and (reason not in NORMAL_ENDS or closing != "confirmed" or end.get("device_lost")
                            or "end_fields_error" in end):
        fail.append(f"end:{reason} (closing {closing}) -- not a clean end of the run")
    if state["over"] is None:
        undecidable.append("state:no max age in the head")
    else:
        if state["over"]:
            fail.append(f"state:{state['over']} ticks with a STATE older than {state['max_age_ms']} ms")
        if state["gaps_over"]:
            fail.append(f"state:{state['gaps_over']} gaps between STATEs past {state['max_age_ms']} ms")
    if state["stale_refusals"]:
        fail.append(f"state:{state['stale_refusals']} measurement_stale refusals")
    if state["link_lost"]:
        fail.append("state:the link was lost")
    if gate["candidates"] < MIN_CANDIDATES:
        fail.append(f"gate:{gate['candidates']} normal DRIVE candidates (needs {MIN_CANDIDATES})")
    if gate["over_budget"]:
        fail.append(f"gate:{gate['over_budget']} candidates past {gate['budget_ms']} ms")
    if gate["timing_refusals"]:
        fail.append(f"gate:{gate['timing_refusals']} timing refusals ({', '.join(GATE_FAILS)})")
    if layer["recorded_deadline_events"]:
        fail.append(f"layer:{layer['recorded_deadline_events']} recorded deadline events")
    if layer["installs"] < 1 or not sum(_taken_sources(end).values()):
        fail.append("layer:no scan was taken and installed")
    if layer["promotion_policy_active"] is False:
        fail.append("layer:the no-return policy was off (head no_return disabled)")

    # a record that cannot be read whole (or is no evidence: a rehearsal, an unwatched layer) says nothing; a complete
    # one that breaches a limit fails whatever its binds and its tick schedule; one inside every limit passes only
    # with the skips told and all seven binds told
    unknown += bind_why
    if undecidable:
        verdict, why = "undecidable", undecidable + fail + unknown
    elif fail:
        verdict, why = "fail", fail + unknown
    else:
        verdict, why = ("undecidable", unknown) if unknown else ("pass", [])
    out = {"verdict": verdict, "why": why, "kind": kind, "run": str(run_path),
           "ticks": ticks, "state": state, "gate": gate, "layer": layer, "binds": binds,
           "scan_sources": sources, "bypassed": bypassed, "end": {"reason": reason, "closing": closing}}
    # the tool's own summary for the lead and the user, not the YAML entry itself (that takes status: pass and an
    # evidence path in the repository)
    out["proposed_entry"] = {
        "result": {"pass": "passed", "fail": "failed"}.get(verdict), "kind": kind,
        "record": {"path": str(run_path), "sha256": hashlib.sha256(data).hexdigest()},
        "date": _dt.date.today().isoformat(), "binds": binds,
        "host": "not recorded: that the source, the bridge and the runner shared one host is the operator's"}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run", type=Path, help="the run folder or its run.jsonl")
    ap.add_argument("--lidar", type=Path, required=True, help="the lidar.yaml the run read (its sha256 is checked)")
    ap.add_argument("--arch", default="arm64", help="the scan image architecture the run ran (default arm64)")
    ap.add_argument("--json", type=Path, default=None, help="write the whole result here")
    a = ap.parse_args(argv)
    r = check(a.run, a.lidar, arch=a.arch)
    if a.json is not None:
        a.json.parent.mkdir(parents=True, exist_ok=True)
        a.json.write_text(json.dumps(r, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({k: r[k] for k in ("verdict", "why", "kind")}, ensure_ascii=False))
    print(f"ticks {r['ticks']['ticks']} skipped {r['ticks']['skipped']} late {r['ticks']['late']} "
          f"interval {r['ticks']['interval']}")
    print(f"STATE age {r['state']['age']} over {r['state']['over']}")
    g = r["gate"]
    print(f"gate candidates {g['candidates']} over {g['over_budget']} after tick {g['after_tick']} "
          f"refusals {g['timing_refusals']}")
    print(f"layer recorded deadline events {r['layer']['recorded_deadline_events']} "
          f"(start-up {r['layer']['start_up_events']}) installs {r['layer']['installs']}")
    print(f"end {r['end']['reason']} closing {r['end']['closing']} bypassed {r['bypassed']}")
    print(f"binds {json.dumps(r['binds'], ensure_ascii=False)}")
    return {"pass": EXIT_PASS, "fail": EXIT_FAIL}.get(r["verdict"], EXIT_UNDECIDABLE)


if __name__ == "__main__":
    sys.exit(main())
