"""Judge of the gyro plan v5 stage C (docs/plans/2026-10-21-gyro-heading-odometry.md 9.5), fixed before the results.

The input is the registration's run list (``gyro_v5_runs/1`` JSON), in registration order -- C-b line_1_m -> line_2_m ->
aisle_rack with the seeds ascending inside a scene and each scene's spare after its main seeds, C-a the seeds ascending
with its two spares last::

    {"format": "gyro_v5_runs/1",
     "cb": [{"scene": "line_1_m", "seed": 30, "spare": false,
             "attempts": [{"steer": "<riib OUT>", "gyro": "<riib OUT>", "external": {"steer": null, "gyro": null}}]},
            ...],
     "ca": [{"scene": "factory", "seed": 20, "spare": false, "attempts": [...]}, ...]}

A pair's attempts are its pair runs (the first, then each ``_r1`` re-run of both arms); the last one counts and a
bundle's inner retries are inside one attempt (its OUT is the last try). ``external`` names an external cause the run
files cannot show (the Slurm state from sacct -- ``CANCELLED``, ``NODE_FAIL`` -- or ``bundle_infra`` when the bundle
launcher re-ran it on its own infra signs and it still ended so); null when none was confirmed.

A C-b OUT holds ``run/result.json`` and ``riib_defaults.txt``; a C-a OUT holds ``survey_report.json``,
``bundle/manifest.json``, ``env.sh`` and ``epoch_1/run/result.json``.

Rules (9.5): the classification (external / the arm's own failure / unknown missing / expected refusal), the pair
re-run cap (C-b 6, C-a 4: spare swaps included, taken in registration order), the excluded-pair cap (C-b 3, C-a 2),
the two verdicts when a pair stays unknown missing -- (가) without it, (나) with it filled worst for the gyro -- and the
seven items Ca1-Ca3, Cb1-Cb4. An item whose (가) and (나) differ, or below its minimum of joint pairs, is undecidable,
and an undecidable item makes the final verdict undecidable. A0: a pair whose arms differ in anything but the gyro
(the launcher's record, the recorded arguments, the obstacle layer YAML apart from its age table) is a set-up error,
not judged, re-run with the same seed.

    python -m tools.gyro_v5_judge runs.json --repo <snapshot> --out judge.json
"""

from __future__ import annotations

import argparse
import json
import math
import shlex
import sys
from pathlib import Path

import yaml

from tools.t2_drift_judge import EXPECTED_REFUSAL, forbidden, loss_mm

FORMAT = "gyro_v5_runs/1"
ARMS = ("steer", "gyro")
# 9.5 "확인된 외부 실패" (prefixes of failure_reason); a gyro failure (gyro_first_bias_timeout, slam_gyro_fault) is not one
EXTERNAL_REASONS = ("Camera did not produce RGB", "plan_worker_dead", "slam_map_", "slam_prewarm_timeout")
RERUN_CAP = {"cb": 6, "ca": 4}
EXCLUDED_CAP = {"cb": 3, "ca": 2}
MIN_PAIRS = {"Ca1": 7, "Cb1": 10, "Cb3": 10}
TIE_M = 0.001  # Ca1 / Cb1: a difference under 1 mm is a tie
ALPHA = 0.05
CA2_POSITION_M = 0.10
CB3_MEDIAN_MM, CB3_MAX_MM = 3.0, 10.0
INF = math.inf
MISSING = None  # an unknown-missing value (no file, or a required metric null / not finite)
# the arguments a pair's arms may differ in: the gyro's own, and the obstacle layer (its YAML compared apart)
ARM_ARGUMENTS = ("odometry_heading", "gyro_model", "obstacle_layer")
# env.sh lines a survey pair may differ in: the job, its CPU and its console port (the gyro's own: GYRO*)
SURVEY_ENV_OWN = ("JOB", "CPU0", "PORT")


# ---------------------------------------------------------------- reading


def _json(path: Path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _external_reason(result: dict | None) -> str | None:
    reason = str((result or {}).get("failure_reason") or "")
    return reason if reason and any(reason.startswith(p) for p in EXTERNAL_REASONS) else None


def riib_defaults(out: Path) -> dict | None:
    try:
        text = (out / "riib_defaults.txt").read_text()
    except OSError:
        return None
    return dict(w.split("=", 1) for line in text.splitlines() for w in line.split() if "=" in w)


def survey_env(out: Path) -> dict | None:
    try:
        text = (out / "env.sh").read_text()
    except OSError:
        return None
    env = {}
    for line in text.splitlines():
        if "=" in line and not line.lstrip().startswith("#"):
            k, v = line.split("=", 1)
            words = shlex.split(v) if v else []
            env[k.strip()] = words[0] if len(words) == 1 else " ".join(words)
    return env


def _arguments(result: dict | None, out: Path) -> dict:
    """The recorded arguments without the gyro's own and without values naming the run's own directory."""
    own = str(out.resolve())
    return {k: v for k, v in ((result or {}).get("arguments") or {}).items()
            if k not in ARM_ARGUMENTS and not (isinstance(v, str) and own in v)}


def _layer(result: dict | None, repo: Path):
    path = ((result or {}).get("arguments") or {}).get("obstacle_layer")
    if path is None:
        return None
    p = Path(path) if Path(path).is_absolute() else repo / path
    try:
        cfg = yaml.safe_load(p.read_text())
    except (OSError, yaml.YAMLError):
        return {"unreadable": str(p)}
    return {k: v for k, v in (cfg or {}).items() if k != "odometry_age"}


def read_cb(out: Path) -> dict:
    """A riib run: its result (or None), outcome, metrics and set-up record."""
    result = _json(out / "run" / "result.json")
    return {"kind": "cb", "out": out, "result": result, "defaults": riib_defaults(out)}


def read_ca(out: Path) -> dict:
    report = _json(out / "survey_report.json")
    return {"kind": "ca", "out": out, "report": report, "manifest": _json(out / "bundle" / "manifest.json"),
            "result": _json(out / "epoch_1" / "run" / "result.json"), "env": survey_env(out)}


# ---------------------------------------------------------------- per-run metrics


def _inserted(result: dict) -> bool:
    return any(t.get("to") == "insert" for t in result.get("transitions") or [])


def cb_metrics(run: dict) -> dict:
    """outcome (complete / expected_refusal / mission_failure), position (m), loss (mm, None = not inserted), forbidden
    (0/1), slam_failure (0/1); a value the run should have and has not is MISSING."""
    r = run["result"]
    if r is None:
        return {"missing_file": True}
    if r.get("success") and r.get("phase") == "complete":
        outcome = "complete"
    elif "bottom_deck_refused" in (r.get("mission_result"), r.get("phase")) or any(
            str(r.get("failure_reason") or "").startswith(p) for p in EXPECTED_REFUSAL):
        outcome = "expected_refusal"
    else:
        outcome = "mission_failure"
    position = ((r.get("slam_summary") or {}).get("raw_position_max_m"))
    loss = loss_mm(r)
    if loss is None and _inserted(r):
        loss = MISSING  # inserted, no clearance recorded
        loss_state = "missing"
    else:
        loss_state = "value" if loss is not None else "not_inserted"
    reason = str(r.get("failure_reason") or "")
    return {"outcome": outcome,
            "position_m": position if _finite(position) else MISSING,
            "loss_mm": loss if loss is None or _finite(loss) else MISSING,
            "loss_state": loss_state if loss is None or _finite(loss) else "missing",
            "forbidden": forbidden(r), "slam_failure": int(reason.startswith("slam_")), "failure_reason": reason or None}


def ca_metrics(run: dict, scene: str) -> dict:
    rep = run["report"]
    if rep is None:
        return {"missing_file": True}
    world = rep.get("world") or {}
    args = ((run["manifest"] or {}).get("run") or {}).get("arguments") or {}
    manifest_scene = Path(args["scene_file"]).stem if args.get("layout") == "scene" and args.get("scene_file") \
        else args.get("layout")
    comparable = bool((rep.get("tour") or {}).get("ok") and rep.get("bundle_written")
                      and world.get("nodes") and world.get("paired") == world.get("nodes")
                      and (rep.get("coverage") or {}).get("ok") and manifest_scene == scene)
    pos, yaw = world.get("position_max_m"), world.get("yaw_max_rad")
    return {"comparable": comparable,
            "position_m": (pos if _finite(pos) else MISSING) if comparable else None,
            "yaw_rad": (yaw if _finite(yaw) else MISSING) if comparable else None}


def _has_missing(m: dict) -> bool:
    if m.get("missing_file"):
        return True
    if "outcome" in m:  # C-b: the position only matters on a complete run
        return (m["outcome"] == "complete" and m["position_m"] is MISSING) or m["loss_state"] == "missing"
    return m["comparable"] and (m["position_m"] is MISSING or m["yaw_rad"] is MISSING)


# ---------------------------------------------------------------- pairs


def setup_mismatch(kind: str, steer: dict, gyro: dict, repo: Path) -> list[str]:
    """A0: what the two arms differ in apart from the gyro; [] when they match."""
    diffs = []
    if kind == "cb":
        ds, dg = steer["defaults"], gyro["defaults"]
        if ds is None or dg is None:
            return ["riib_defaults.txt missing"] if steer["result"] is not None and gyro["result"] is not None else []
        if ds.get("GYRO") != "off" or dg.get("GYRO") != "measured":
            diffs.append(f"GYRO steer={ds.get('GYRO')} gyro={dg.get('GYRO')}")
        for k in sorted(set(ds) | set(dg)):
            if not k.startswith("GYRO") and ds.get(k) != dg.get(k):
                diffs.append(f"riib_defaults {k}: {ds.get(k)} != {dg.get(k)}")
    else:
        es, eg = steer["env"], gyro["env"]
        if es is not None and eg is not None:
            if es.get("GYRO", "off") != "off" or eg.get("GYRO") != "measured":
                diffs.append(f"GYRO steer={es.get('GYRO')} gyro={eg.get('GYRO')}")
            for k in sorted(set(es) | set(eg)):
                if not k.startswith("GYRO") and k not in SURVEY_ENV_OWN and es.get(k) != eg.get(k):
                    diffs.append(f"env.sh {k}: {es.get(k)} != {eg.get(k)}")
        if steer["report"] is not None and gyro["report"] is not None:
            # 9.4 C-a: a seed's two arms drive the same tour file
            ts, tg = ((r["report"].get("coverage") or {}).get("tour_sha256") for r in (steer, gyro))
            if ts is None or ts != tg:
                diffs.append(f"tour file steer={ts} gyro={tg}")
    rs, rg = steer["result"], gyro["result"]
    if rs is not None and rg is not None:
        a_s, a_g = _arguments(rs, steer["out"]), _arguments(rg, gyro["out"])
        for k in sorted(set(a_s) | set(a_g)):
            if a_s.get(k) != a_g.get(k):
                diffs.append(f"argument {k}: {a_s.get(k)!r} != {a_g.get(k)!r}")
        if (rg.get("arguments") or {}).get("odometry_heading") != "gyro":
            diffs.append("the gyro arm ran no gyro heading")
        if (rs.get("arguments") or {}).get("odometry_heading", "steering") != "steering":
            diffs.append("the steering arm ran a gyro heading")
        if _layer(rs, repo) != _layer(rg, repo):
            diffs.append("obstacle layer differs apart from its age table")
    return diffs


def attempt_state(kind: str, attempt: dict, scene: str, repo: Path) -> dict:
    """external / setup_error / valid (with per-arm metrics, possibly holding MISSING values)."""
    read = read_cb if kind == "cb" else read_ca
    runs = {arm: read(Path(attempt[arm])) for arm in ARMS}
    external = {arm: (attempt.get("external") or {}).get(arm) or _external_reason(runs[arm]["result"]) for arm in ARMS}
    if any(external.values()):
        return {"state": "external", "external": {a: v for a, v in external.items() if v}}
    diffs = setup_mismatch(kind, runs["steer"], runs["gyro"], repo)
    if diffs:
        return {"state": "setup_error", "diffs": diffs}
    metrics = {arm: (cb_metrics(runs[arm]) if kind == "cb" else ca_metrics(runs[arm], scene)) for arm in ARMS}
    missing = [arm for arm in ARMS if _has_missing(metrics[arm])]
    return {"state": "missing" if missing else "valid", "missing_arms": missing, "metrics": metrics}


def select_pairs(kind: str, entries: list[dict], repo: Path) -> dict:
    """The judged pairs after the re-run cap and the spare swaps (9.5 "시도"), and the excluded count."""
    budget = RERUN_CAP[kind]
    judged, excluded, notes = [], [], []
    waiting = {}  # scene -> main pairs ended external, in registration order, waiting for a spare
    for e in entries:
        label = f"{e['scene']}_s{e['seed']}"
        attempts = e.get("attempts") or []
        if e.get("spare"):
            queue = waiting.get(e["scene"]) or []
            if not queue:
                if attempts:
                    notes.append(f"{label}: a spare run with no external main pair to replace -- not judged")
                continue
            if not attempts:
                continue
            if budget < 1:
                notes.append(f"{label}: spare swap beyond the re-run cap")
                continue
            budget -= 1
            main = queue.pop(0)
        else:
            main = None
        if not attempts:
            excluded.append((label, "no attempt"))
            continue
        extra = len(attempts) - 1
        if extra > budget:
            excluded.append((label, "re-run beyond the cap"))
            budget = 0
            continue
        budget -= extra
        st = attempt_state(kind, attempts[-1], e["scene"], repo)
        st["label"] = label if main is None else f"{label} (for {main})"
        if st["state"] == "external":
            if main is None:
                waiting.setdefault(e["scene"], []).append(label)
            else:
                waiting.setdefault(e["scene"], []).insert(0, main)  # the next spare may still replace it
                notes.append(f"{label}: the spare ended external too")
            continue
        if st["state"] == "setup_error":
            excluded.append((st["label"], "set-up error: " + "; ".join(st["diffs"])))
            continue
        judged.append(st)
        if st["state"] == "missing":
            excluded.append((st["label"], "unknown missing: " + ",".join(st["missing_arms"])))
    for scene, queue in waiting.items():
        excluded.extend((m, "external, no spare left") for m in queue)
    return {"judged": judged, "excluded": excluded, "notes": notes, "reruns_left": budget}


# ---------------------------------------------------------------- statistics


def sign_p(wins: int, losses: int) -> float:
    """One-sided exact sign test: P(X >= wins), X ~ Bin(wins + losses, 1/2)."""
    n = wins + losses
    return sum(math.comb(n, i) for i in range(wins, n + 1)) / 2 ** n if n else 1.0


def median(values: list[float]) -> float:
    v = sorted(values)
    n = len(v)
    if not n:
        raise ValueError("no values")
    if n % 2:
        return v[n // 2]
    a, b = v[n // 2 - 1], v[n // 2]
    return a if a == b else (a + b) / 2  # inf + inf stays inf; never inf - inf


def _diff(g: float, s: float) -> float:
    if g == INF:
        return INF  # a gyro value filled worst is worse than anything, an infinite steering value included
    if s == INF:
        return -INF
    return g - s


def paired_sign(diffs: list[float], tie: float) -> dict:
    wins = sum(d < -tie for d in diffs)
    losses = sum(d > tie for d in diffs)
    return {"pairs": len(diffs), "gyro_smaller": wins, "gyro_larger": losses, "ties": len(diffs) - wins - losses,
            "p_gyro_smaller": sign_p(wins, losses), "p_gyro_larger": sign_p(losses, wins)}


# ---------------------------------------------------------------- items


def _cb_values(pair: dict, variant: str):
    """(steer, gyro) metrics with the unknown-missing values filled for variant (나) ('fill'); None to leave the pair
    out (variant (가) on a pair with a missing value)."""
    ms, mg = pair["metrics"]["steer"], pair["metrics"]["gyro"]
    if pair["state"] == "missing" and variant == "drop":
        return None
    return ms, mg


def cb_items(pairs: list[dict], variant: str) -> dict:
    cb1, cb3_diffs, cb3_g, cb3_s = [], [], [], []
    count = {"complete": [0, 0], "not_inserted": [0, 0], "forbidden": [0, 0], "slam": [0, 0]}
    record_inf = []
    for pair in pairs:
        v = _cb_values(pair, variant)
        if v is None:
            continue
        ms, mg = v
        if all(not m.get("missing_file") and m["outcome"] == "expected_refusal" for m in (ms, mg)):
            continue  # both refused as expected: a tie, out of every item
        miss_s, miss_g = ms.get("missing_file", False), mg.get("missing_file", False)
        # Cb1
        both_complete = (miss_s or ms["outcome"] == "complete") and (miss_g or mg["outcome"] == "complete")
        if miss_s or miss_g:
            cb1.append(INF)  # 9.5 (나): either side missing -> the gyro loses the pair
        elif both_complete:
            ps, pg = ms["position_m"], mg["position_m"]
            cb1.append(INF if ps is MISSING or pg is MISSING else pg - ps)
        # the V-G0 ranking with failures at +inf (recorded only)
        if not (miss_s or miss_g):
            fs = ms["position_m"] if ms["outcome"] == "complete" and ms["position_m"] is not MISSING else INF
            fg = mg["position_m"] if mg["outcome"] == "complete" and mg["position_m"] is not MISSING else INF
            record_inf.append(0.0 if fs == fg == INF else _diff(fg, fs))
        # Cb3: a missing arm counts as inserted (gyro +inf, steering: the pair's difference +inf, not in its max)
        ins_s = miss_s or ms["loss_state"] in ("value", "missing")
        ins_g = miss_g or mg["loss_state"] in ("value", "missing")
        if ins_s and ins_g:
            g = INF if miss_g or mg["loss_mm"] is MISSING else mg["loss_mm"]
            s = None if miss_s or ms["loss_mm"] is MISSING else ms["loss_mm"]
            cb3_diffs.append(INF if s is None else _diff(g, s))
            cb3_g.append(g)
            if s is not None:
                cb3_s.append(s)
        # counts (Cb2, Cb3's not-inserted and contacts, Cb4): a missing gyro run is worst, a missing steering run best
        for i, (m, missing, worst) in enumerate(((ms, miss_s, False), (mg, miss_g, True))):
            if missing:
                count["complete"][i] += 0 if worst else 1
                count["forbidden"][i] += 1 if worst else 0
                count["slam"][i] += 1 if worst else 0
                continue
            count["complete"][i] += m["outcome"] == "complete"
            count["not_inserted"][i] += m["loss_state"] == "not_inserted"
            count["forbidden"][i] += m["forbidden"]
            count["slam"][i] += m["slam_failure"]
    out = {}
    sign = paired_sign(cb1, TIE_M)
    out["Cb1"] = {**sign, "pass": None if len(cb1) < MIN_PAIRS["Cb1"] else sign["p_gyro_smaller"] <= ALPHA,
                  "worse": None if len(cb1) < MIN_PAIRS["Cb1"] else sign["p_gyro_larger"] <= ALPHA}
    out["Cb1_failures_inf"] = paired_sign(record_inf, TIE_M)
    out["Cb2"] = {"complete_steer": count["complete"][0], "complete_gyro": count["complete"][1],
                  "pass": count["complete"][1] >= count["complete"][0] - 1}
    if len(cb3_diffs) < MIN_PAIRS["Cb3"]:
        out["Cb3"] = {"pairs": len(cb3_diffs), "pass": None}
    else:
        med = median(cb3_diffs)
        g_max, s_max = max(cb3_g), (max(cb3_s) if cb3_s else -INF)
        contact_ok = (count["forbidden"][1] == 0 if count["forbidden"][0] == 0
                      else count["forbidden"][1] <= count["forbidden"][0])
        ni_ok = count["not_inserted"][1] <= count["not_inserted"][0] + 1
        out["Cb3"] = {"pairs": len(cb3_diffs), "median_diff_mm": med, "gyro_max_mm": g_max, "steer_max_mm": s_max,
                      "forbidden_steer": count["forbidden"][0], "forbidden_gyro": count["forbidden"][1],
                      "not_inserted_steer": count["not_inserted"][0], "not_inserted_gyro": count["not_inserted"][1],
                      "pass": bool(med <= CB3_MEDIAN_MM and g_max <= s_max + CB3_MAX_MM and contact_ok and ni_ok)}
    out["Cb4"] = {"slam_steer": count["slam"][0], "slam_gyro": count["slam"][1],
                  "pass": count["slam"][1] <= count["slam"][0]}
    return out


def ca_items(pairs: list[dict], variant: str) -> dict:
    ca1, pos = [], {"steer": [], "gyro": []}
    yaw = {"steer": [], "gyro": []}
    comparable = {"steer": 0, "gyro": 0}
    for pair in pairs:
        if pair["state"] == "missing" and variant == "drop":
            continue
        m = pair["metrics"]
        miss = {a: m[a].get("missing_file", False) or (m[a]["comparable"] and (
            m[a]["position_m"] is MISSING or m[a]["yaw_rad"] is MISSING)) for a in ARMS}
        for a in ARMS:
            if miss[a]:
                worst = a == "gyro"
                comparable[a] += 0 if worst else 1
                pos[a].append(INF if worst else 0.0)
                yaw[a].append(INF if worst else 0.0)
            elif m[a]["comparable"]:
                comparable[a] += 1
                pos[a].append(m[a]["position_m"])
                yaw[a].append(m[a]["yaw_rad"])
        if miss["steer"] or miss["gyro"]:
            ca1.append(INF)
        elif m["steer"]["comparable"] and m["gyro"]["comparable"]:
            ca1.append(m["gyro"]["position_m"] - m["steer"]["position_m"])
    out = {}
    sign = paired_sign(ca1, TIE_M)
    out["Ca1"] = {**sign, "pass": None if len(ca1) < MIN_PAIRS["Ca1"] else sign["p_gyro_smaller"] <= ALPHA}
    if not pos["gyro"]:
        out["Ca2"] = {"pass": False, "reason": "no comparable gyro map"}
    elif not yaw["steer"]:
        out["Ca2"] = {"pass": None, "reason": "no comparable steering map for the heading median"}
    else:
        pm, ym_g, ym_s = median(pos["gyro"]), median(yaw["gyro"]), median(yaw["steer"])
        out["Ca2"] = {"gyro_position_median_m": pm, "gyro_yaw_median_rad": ym_g, "steer_yaw_median_rad": ym_s,
                      "pass": bool(pm <= CA2_POSITION_M and ym_g <= ym_s)}
    out["Ca3"] = {"comparable_steer": comparable["steer"], "comparable_gyro": comparable["gyro"],
                  "pass": comparable["gyro"] >= comparable["steer"] - 1}
    return out


def _merge(a: dict, b: dict) -> dict:
    """An item's verdict from (가) and (나): the same pass / fail, else undecidable (None)."""
    out = {}
    for k in a:
        pa, pb = a[k].get("pass"), b[k].get("pass")
        out[k] = {"pass": pa if pa == pb else None, "drop": a[k], "fill": b[k]}
        if "worse" in a[k]:
            wa, wb = a[k]["worse"], b[k]["worse"]
            out[k]["worse"] = wa if wa == wb else None
    return out


def judge(runs: dict, repo: Path) -> dict:
    if runs.get("format") != FORMAT:
        raise ValueError(f"not a {FORMAT} run list")
    report, items = {}, {}
    for kind, item_fn, names in (("ca", ca_items, ("Ca1", "Ca2", "Ca3")), ("cb", cb_items, ("Cb1", "Cb2", "Cb3", "Cb4"))):
        sel = select_pairs(kind, runs.get(kind) or [], repo)
        merged = _merge(item_fn(sel["judged"], "drop"), item_fn(sel["judged"], "fill"))
        over = len(sel["excluded"]) > EXCLUDED_CAP[kind]
        for n in names:
            items[n] = None if over else merged[n]["pass"]
        report[kind] = {"judged_pairs": len(sel["judged"]), "excluded": [list(x) for x in sel["excluded"]],
                        "excluded_over_cap": over, "reruns_left": sel["reruns_left"], "notes": sel["notes"],
                        "items": merged}
        if kind == "cb":
            cb1_worse = None if over else merged["Cb1"]["worse"]
    report["items"] = items
    if any(v is None for v in items.values()):
        verdict = "판정 불가"
    elif all(items.values()):
        verdict = "자이로가 낫다"
    elif all(items[k] for k in ("Ca1", "Ca2", "Ca3", "Cb2", "Cb3", "Cb4")) and not items["Cb1"]:
        if cb1_worse is None:
            verdict = "판정 불가"
        else:
            verdict = "나음이 보이지 않음(운반 위치 악화)" if cb1_worse else "조사 지도만 낫다"
    else:
        verdict = "나음이 보이지 않음"
    report["failed"] = sorted(k for k, v in items.items() if v is False)
    report["verdict"] = verdict
    return report


def _jsonable(x):
    if isinstance(x, float) and not math.isfinite(x):
        return "inf" if x > 0 else "-inf"
    if isinstance(x, dict):
        return {k: _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    return x


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", type=Path, help=f"the registration's {FORMAT} run list")
    ap.add_argument("--repo", type=Path, required=True, help="the snapshot the runs ran from (obstacle layer YAMLs)")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    report = judge(json.loads(args.runs.read_text()), args.repo)
    args.out.write_text(json.dumps(_jsonable(report), indent=1, allow_nan=False))
    print(report["verdict"], json.dumps(report["items"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
