"""Judge of the gyro plan v5 stage C (docs/plans/2026-10-21-gyro-heading-odometry.md 9.4-9.5), fixed before the results.

The input is the registration's run list (``gyro_v5_runs/1`` JSON): every registered main pair (``REGISTRATION``) and
whichever spares ran, each with its pair attempts in order (the first, then each ``_r1`` re-run of both arms)::

    {"format": "gyro_v5_runs/1",
     "cb": [{"scene": "line_1_m", "seed": 30,
             "attempts": [{"steer": "<riib OUT>", "gyro": "<riib OUT>", "external": {"steer": null, "gyro": null}}]},
            ...],
     "ca": [{"scene": "factory", "seed": 20, "attempts": [...]}, ...]}

The last attempt of a pair counts (a bundle's inner retries are inside one attempt: its OUT is the last try).
``external`` names an external cause the run's own files cannot show: ``bundle_infra`` (the bundle launcher re-ran it
on its infra signs and its last try still ended so -- read even when the runner wrote its exception as the failure,
but never over a completed run or a gyro failure), or the Slurm state from sacct (``CANCELLED``, ``NODE_FAIL``), read
only for a run that left no result of its own (a survey's: its epoch's ``result.json``).
A same-seed re-run counts only where 9.5 / A0 ask for one (after a set-up error, or after the first unknown missing);
a pair whose owed re-run falls past the cap is out of every item and counted as excluded.

A C-b OUT holds ``run/result.json`` and ``riib_defaults.txt``; a C-a OUT holds ``survey_report.json``,
``bundle/manifest.json``, ``env.sh``, ``probe.json`` and ``epoch_1/run/result.json``.

What it applies (9.5): the classification (external / the arm's own failure / unknown missing / expected refusal);
the pair re-runs in registration order -- a main pair's own re-runs and its spare swap charged at the main pair's place,
capped (C-b 6, C-a 4) -- and the re-runs the rules still ask for (``pending``: no verdict until they ran); the
excluded-pair cap (C-b 3, C-a 2); for a pair left unknown missing, two verdicts, (가) without it and (나) filled worst
for the gyro, per metric; the seven items; ties under 1 mm (differences taken in whole micrometres). A0: a pair whose
arms differ in anything but the gyro (the launcher's record, the recorded arguments, the obstacle layer YAML apart from
its age table, a survey's tour), or that does not run NEAR=on without continuous near tracking, is a set-up error:
re-run with the same seed. A run list that does not match the registration (a pair missing or extra, a run directory
used twice, a run whose own record names another scene or seed) is refused outright.

Recorded beside the verdict, not judged: Ca1's and Cb1's ranking with failures at +inf, the expected refusals, the
per-scene counts, and per run the cycle time and the gyro's warm-up record. The hold-release jump, recovery time and
unloading error are read from the runs themselves.

    python -m tools.gyro_v5_judge runs.json --repo <snapshot> --out judge.json
"""

from __future__ import annotations

import argparse
import json
import math
import shlex
import sys
from decimal import Decimal
from pathlib import Path

import yaml

from tools.t2_drift_judge import EXPECTED_REFUSAL, NOMINAL_GAP_MM, cycle_s, forbidden

FORMAT = "gyro_v5_runs/1"
ARMS = ("steer", "gyro")
# 9.4 C-b / C-a: (scene, main seeds, spare seeds) in registration order
REGISTRATION = {"cb": (("line_1_m", tuple(range(30, 35)), (45,)), ("line_2_m", tuple(range(35, 40)), (46,)),
                       ("aisle_rack", tuple(range(40, 45)), (47,))),
                "ca": (("factory", tuple(range(20, 28)), (28, 29)),)}
# 9.5 "확인된 외부 실패" (prefixes of failure_reason); a gyro failure (gyro_first_bias_timeout, slam_gyro_fault) is not one
EXTERNAL_REASONS = ("Camera did not produce RGB", "plan_worker_dead", "slam_map_", "slam_prewarm_timeout")
# 9.5 "자이로의 실패": the gyro arm's own mission failure, whatever else the run's log shows
GYRO_FAILURES = ("gyro_first_bias_timeout", "slam_gyro_fault")
# the run list's external flag for a run the bundle launcher re-ran on its infra signs and that still ended so: read
# even when the run wrote a result (the runner records the exception, e.g. CUDA out of memory, as its failure)
BUNDLE_INFRA = "bundle_infra"
RERUN_CAP = {"cb": 6, "ca": 4}
EXCLUDED_CAP = {"cb": 3, "ca": 2}
MIN_PAIRS = {"Ca1": 7, "Cb1": 10, "Cb3": 10}
# values are compared as the decimals recorded (Decimal of the shortest repr), so the bounds hold exactly
TIE_M = Decimal("0.001")  # Ca1 / Cb1: a difference under 1 mm is a tie
ALPHA = 0.05
CA2_POSITION_M = Decimal("0.10")
CB3_MEDIAN_MM, CB3_MAX_MM = Decimal("3"), Decimal("10")
INF = Decimal("Infinity")
MISSING = "missing"  # an unknown-missing value (a required metric null / not finite)
# recorded arguments a pair's arms may differ in: the gyro's own, the obstacle layer (its YAML compared apart) and a
# survey's console port (9.4: concurrent sessions take their own PORT)
ARM_ARGUMENTS = ("odometry_heading", "gyro_model", "obstacle_layer", "live_port")
# result.json records both arms must share (9.4: the same snapshot)
RUN_HASHES = ("script_sha256", "source_sha256", "scene_sha256", "pallet_urdf_sha256", "forklift_urdf_sha256", "python")
# env.sh lines a survey pair may differ in: the job, its CPU and its console port (the gyro's own: GYRO*)
SURVEY_ENV_OWN = ("JOB", "CPU0", "PORT")


class RunListError(ValueError):
    """The run list does not match the registration."""


# ---------------------------------------------------------------- reading


def _json(path: Path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def dec(v):
    """A recorded number as the decimal it was written as; MISSING when null / not finite."""
    return Decimal(repr(float(v))) if _finite(v) else MISSING


def loss_dec(result: dict):
    """T2's insertion loss (86.25 - 1000 min gap, mm) in decimals; None when no gap was recorded, MISSING when one is
    not finite."""
    lat = ((result or {}).get("lateral_clearance_min_m") or {}).get("insert") or {}
    gaps = [lat.get(k) for k in ("left", "right") if lat.get(k) is not None]
    if not gaps:
        return None
    if not all(_finite(g) for g in gaps):
        return MISSING
    return Decimal(repr(NOMINAL_GAP_MM)) - 1000 * min(Decimal(repr(float(g))) for g in gaps)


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


def read_run(kind: str, out: Path) -> dict:
    if kind == "cb":
        return {"out": out, "result": _json(out / "run" / "result.json"), "defaults": riib_defaults(out)}
    return {"out": out, "report": _json(out / "survey_report.json"), "manifest": _json(out / "bundle" / "manifest.json"),
            "probe": _json(out / "probe.json"), "result": _json(out / "epoch_1" / "run" / "result.json"),
            "env": survey_env(out)}


def comparable_map(run: dict, scene: str) -> bool:
    """9.5's survey map fit for comparison: tour arrived, bundle written, every node paired, coverage, the
    registered scene in the manifest."""
    rep = run["report"]
    if rep is None:
        return False
    world = rep.get("world") or {}
    args = ((run["manifest"] or {}).get("run") or {}).get("arguments") or {}
    manifest_scene = Path(args["scene_file"]).stem if args.get("layout") == "scene" and args.get("scene_file") \
        else args.get("layout")
    return bool((rep.get("tour") or {}).get("ok") and rep.get("bundle_written")
                and world.get("nodes") and world.get("paired") == world.get("nodes")
                and (rep.get("coverage") or {}).get("ok") and manifest_scene == scene)


def _external(kind: str, run: dict, flag, scene: str) -> str | None:
    """The confirmed external cause of a run's end, if any. Its recorded reason first; then the run list's flag, unless
    the run ended on a gyro failure or reached what it is judged on (a complete transport; a survey's comparable map):
    the bundle launcher's infra verdict over anything else, a Slurm state only where the run recorded no failure of
    its own."""
    result = run["result"]
    reason = str((result or {}).get("failure_reason") or "")
    if reason and any(reason.startswith(p) for p in EXTERNAL_REASONS):
        return reason
    if not flag or reason.startswith(GYRO_FAILURES):
        return None
    if kind == "cb":
        completed = result is not None and bool(result.get("success"))
    else:
        completed = comparable_map(run, scene)
    if completed:
        return None
    if flag == BUNDLE_INFRA:
        return flag
    return None if reason else flag  # a Slurm state does not override the run's own recorded failure


# ---------------------------------------------------------------- per-run metrics


def cb_metrics(run: dict) -> dict:
    """outcome, position (m; MISSING on a complete run without it), loss state and value (mm), forbidden, slam failure;
    ``file`` False when the run left no result."""
    r = run["result"]
    if r is None:
        return {"file": False}
    reason = str(r.get("failure_reason") or "")
    if r.get("success") and r.get("phase") == "complete":
        outcome = "complete"
    elif "bottom_deck_refused" in (r.get("mission_result"), r.get("phase")) or any(
            reason.startswith(p) for p in EXPECTED_REFUSAL):
        outcome = "expected_refusal"
    else:
        outcome = "mission_failure"
    position = (r.get("slam_summary") or {}).get("raw_position_max_m")
    loss = loss_dec(r)
    inserted = any(t.get("to") == "insert" for t in r.get("transitions") or [])
    if loss is not None and loss != MISSING:
        loss_state = "value"
    elif inserted or loss is not None:
        loss_state, loss = MISSING, None  # inserted, no (finite) clearance recorded
    else:
        loss_state = "not_inserted"
    return {"file": True, "outcome": outcome,
            "position_m": dec(position) if outcome == "complete" else None,
            "loss_state": loss_state, "loss_mm": loss, "forbidden": forbidden(r),
            "slam_failure": int(reason.startswith("slam_")), "failure_reason": reason or None,
            "cycle_s": cycle_s(r) if outcome == "complete" else None,
            "gyro_prewarm": (r.get("gyro_heading") or {}).get("prewarm")}


def ca_metrics(run: dict, scene: str) -> dict:
    rep = run["report"]
    reason = (run["result"] or {}).get("failure_reason")
    if rep is None:
        # no report (the bundle tool writes one after any epoch): the epoch's own recorded failure is that arm's
        # failure, a map that is not comparable; with none recorded the run is unknown missing
        if reason:
            return {"file": True, "comparable": False, "position_m": None, "yaw_rad": None, "failure_reason": reason}
        return {"file": False}
    world = rep.get("world") or {}
    comparable = comparable_map(run, scene)
    pos, yaw = world.get("position_max_m"), world.get("yaw_max_rad")
    return {"file": True, "comparable": comparable,
            "position_m": dec(pos) if comparable else None,
            "yaw_rad": dec(yaw) if comparable else None,
            "failure_reason": reason}


def missing_in(kind: str, m: dict, arm: str) -> set:
    """The metrics an arm's unknown-missing values touch: Ca2pos is the gyro arm's position (Ca2's position median),
    Ca2yaw either arm's heading (Ca2's heading medians)."""
    gyro_pos = {"Ca2pos"} if arm == "gyro" else set()
    if not m["file"]:
        return {"Cb1", "Cb2", "Cb3", "Cb4"} if kind == "cb" else {"Ca1", "Ca2yaw", "Ca3"} | gyro_pos
    out = set()
    if kind == "cb":
        if m["position_m"] == MISSING:
            out.add("Cb1")
        if m["loss_state"] == MISSING:
            out.add("Cb3")
    else:
        if m["position_m"] == MISSING:
            out |= {"Ca1"} | gyro_pos
        if m["yaw_rad"] == MISSING:
            out.add("Ca2yaw")
    return out


# ---------------------------------------------------------------- pairs


def _scene_of_file(path) -> str | None:
    if not path:
        return None
    stem = Path(path).stem
    return stem[:-len("_side")] if stem.endswith("_side") else stem


def check_identity(kind: str, run: dict, scene: str, seed: int, label: str) -> None:
    """A run whose own record names another scene or seed than its registration row (RunListError)."""
    args = (run["result"] or {}).get("arguments") or {}
    if run["result"] is not None:  # the scene / spawn seed and the sensor (gyro) noise seed: both recorded, both the row's
        for key in ("seed", "slam_noise_seed"):
            v = args.get(key)
            if not (isinstance(v, int) and not isinstance(v, bool) and v == seed):
                raise RunListError(f"{label}: {run['out']} ran {key} {v!r}")
    if kind == "cb":
        named = _scene_of_file((run["defaults"] or {}).get("SCENE_FILE")) or _scene_of_file(args.get("scene_file"))
        if named is not None and named != scene:
            raise RunListError(f"{label}: {run['out']} ran scene {named}")
    else:
        if run["env"] is not None and "SEED" in run["env"] and int(run["env"]["SEED"]) != seed:
            raise RunListError(f"{label}: {run['out']} ran seed {run['env']['SEED']}")
        margs = ((run["manifest"] or {}).get("run") or {}).get("arguments") or {}
        named = _scene_of_file(margs.get("scene_file")) if margs.get("layout") == "scene" else margs.get("layout")
        if named is not None and named != scene:
            raise RunListError(f"{label}: {run['out']} mapped scene {named}")


def _arguments(result: dict | None, out: Path) -> dict:
    """The recorded arguments without the arm's own and without values naming the run's own directory."""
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


def setup_mismatch(kind: str, steer: dict, gyro: dict, repo: Path) -> list[str]:
    """A0: what the two arms differ in apart from the gyro, a set-up evidence missing, or a fixed condition not met."""
    diffs = []
    if kind == "cb":
        ds, dg = steer["defaults"], gyro["defaults"]
        if ds is None or dg is None:
            return ["riib_defaults.txt missing (the set-up cannot be checked)"]
        if ds.get("GYRO") != "off" or dg.get("GYRO") != "measured":
            diffs.append(f"GYRO steer={ds.get('GYRO')} gyro={dg.get('GYRO')}")
        for arm, d in (("steer", ds), ("gyro", dg)):
            if d.get("MODE") != "slam" or d.get("NEAR") != "on":  # A0: both arms NEAR=on (the re-observation)
                diffs.append(f"{arm}: MODE={d.get('MODE')} NEAR={d.get('NEAR')} (A0 fixes slam, on)")
        for k in sorted(set(ds) | set(dg)):
            if not k.startswith("GYRO") and ds.get(k) != dg.get(k):
                diffs.append(f"riib_defaults {k}: {ds.get(k)} != {dg.get(k)}")
    else:
        es, eg = steer["env"], gyro["env"]
        if es is None or eg is None:
            return ["env.sh missing (the set-up cannot be checked)"]
        if es.get("GYRO", "off") != "off" or eg.get("GYRO") != "measured":
            diffs.append(f"GYRO steer={es.get('GYRO')} gyro={eg.get('GYRO')}")
        for k in sorted(set(es) | set(eg)):
            if not k.startswith("GYRO") and k not in SURVEY_ENV_OWN and es.get(k) != eg.get(k):
                diffs.append(f"env.sh {k}: {es.get(k)} != {eg.get(k)}")
        # 9.4 C-a: a seed's two arms drive the same tour (the probe's record, there whether or not a map came of it)
        ts, tg = (((r["probe"] or {}).get("tour") or {}).get("path") for r in (steer, gyro))
        if ts is not None and tg is not None and ts != tg:
            diffs.append(f"tour steer={ts} gyro={tg}")
        hs, hg = (((r["report"] or {}).get("coverage") or {}).get("tour_sha256") for r in (steer, gyro))
        if hs is not None and hg is not None and hs != hg:
            diffs.append(f"tour file hash steer={hs} gyro={hg}")
    rs, rg = steer["result"], gyro["result"]
    for arm, r in (("steer", rs), ("gyro", rg)):
        if r is not None and (r.get("arguments") or {}).get("near_tracking"):
            diffs.append(f"{arm}: continuous near tracking on (A0: off in both arms)")
        if kind == "cb" and r is not None and (r.get("arguments") or {}).get("near_capture_redraw") != "always":
            # A0: NEAR=on is the re-observation, riib's --near-capture-redraw always (an EXTRA_ARGS could change it)
            diffs.append(f"{arm}: near_capture_redraw {(r.get('arguments') or {}).get('near_capture_redraw')!r} "
                         "(A0: always)")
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
        for k in RUN_HASHES:  # 9.4: one snapshot -- what the runner records of its code, assets and interpreter
            if rs.get(k) != rg.get(k):
                diffs.append(f"{k}: {rs.get(k)!r} != {rg.get(k)!r}")
    return diffs


def attempt_state(kind: str, attempt: dict, scene: str, seed: int, label: str, repo: Path) -> dict:
    """external / setup_error / missing / valid, with per-arm metrics."""
    runs = {arm: read_run(kind, Path(attempt[arm])) for arm in ARMS}
    for arm in ARMS:
        check_identity(kind, runs[arm], scene, seed, label)
    flags = attempt.get("external") or {}
    external = {arm: _external(kind, runs[arm], flags.get(arm), scene) for arm in ARMS}
    if any(external.values()):
        return {"state": "external", "external": {a: v for a, v in external.items() if v}}
    diffs = setup_mismatch(kind, runs["steer"], runs["gyro"], repo)
    if diffs:
        return {"state": "setup_error", "diffs": diffs}
    metrics = {arm: (cb_metrics(runs[arm]) if kind == "cb" else ca_metrics(runs[arm], scene)) for arm in ARMS}
    missing = {arm: sorted(missing_in(kind, metrics[arm], arm)) for arm in ARMS}
    out = {"state": "missing" if any(missing.values()) else "valid", "missing": missing, "metrics": metrics,
           "scene": scene}
    if kind == "cb":  # the SLAM set-up (a record before SLAM window plan PR-2 has no SLAM_WINDOW: it ran 0.5)
        d = runs["steer"]["defaults"] or {}
        out["slam"] = (d.get("SLAM_WINDOW", "0.5"), d.get("SPARSE_MIN_RETURNS", "0"))
    return out


def check_run_list(kind: str, entries: list[dict]) -> dict:
    """The rows by (scene, seed); RunListError when they are not the registration's (every main pair once, spares only
    from the registration, no run directory used twice)."""
    rows, outs = {}, set()
    allowed = {(s, n) for s, mains, spares in REGISTRATION[kind] for n in (*mains, *spares)}
    for e in entries:
        key = (e.get("scene"), e.get("seed"))
        if key not in allowed:
            raise RunListError(f"{kind}: {key} is not a registered pair")
        if key in rows:
            raise RunListError(f"{kind}: {key} listed twice")
        rows[key] = e
        for a in e.get("attempts") or []:
            for arm in ARMS:
                out = str(Path(a[arm]).resolve())
                if out in outs:
                    raise RunListError(f"{kind}: {a[arm]} is used twice")
                outs.add(out)
    for scene, mains, _ in REGISTRATION[kind]:
        for seed in mains:
            if not (rows.get((scene, seed)) or {}).get("attempts"):
                raise RunListError(f"{kind}: the main pair {scene} seed {seed} has no attempt")
    return rows


def select_pairs(kind: str, entries: list[dict], repo: Path) -> dict:
    """The judged pairs after the re-run rules (9.5 "시도"), the excluded ones, and the re-runs still owed."""
    rows = check_run_list(kind, entries)
    budget = RERUN_CAP[kind]
    judged, excluded, pending, notes = [], [], [], []
    used_spares = set()

    def resolve(scene, seed, role):
        """Charge one row's attempts and decide it: ("judged"|"external"|"excluded"|"pending", detail)."""
        nonlocal budget
        label = f"{scene}_s{seed}"
        attempts = rows[(scene, seed)]["attempts"]

        def owed(states):  # A0: a set-up error is re-run with the same seed; 9.5: an unknown missing pair once
            last = states[-1]["state"]
            return last == "setup_error" or (last == "missing" and all(x["state"] != "missing" for x in states[:-1]))

        states, capped = [attempt_state(kind, attempts[0], scene, seed, label, repo)], False
        for n, a in enumerate(attempts[1:], 2):
            if not owed(states):  # a same-seed re-run the rules do not ask for does not replace a result
                notes.append(f"{label}: attempt {n} and after not counted -- 9.5 asks for no same-seed re-run after "
                             f"a {states[-1]['state']} attempt")
                break
            if budget < 1:
                notes.append(f"{label}: attempt {n} and after past the re-run cap, not counted")
                capped = True
                break
            budget -= 1
            states.append(attempt_state(kind, a, scene, seed, label, repo))
        st = states[-1]
        st["label"] = label + role
        if st["state"] == "external":
            return "external", st
        if owed(states):
            if capped or budget < 1:  # 9.5: a pair the cap leaves without its re-run is out of the comparison
                why = f"re-run owed past the cap ({st['state']})"
                return "excluded", (st["label"], why + (": " + "; ".join(st["diffs"]) if "diffs" in st else ""))
            budget -= 1  # reserved in registration order
            return "pending", f"{label}: re-run the pair with the same seed ({st['state']})"
        return "judged", st

    for scene, mains, spares in REGISTRATION[kind]:
        for seed in mains:
            kind_, detail = resolve(scene, seed, "")
            while kind_ == "external":
                free = [n for n in spares if n not in used_spares]
                if not free:
                    kind_, detail = "excluded", (f"{scene}_s{seed}", "external, no spare left")
                    break
                spare = free[0]
                if budget < 1:
                    kind_, detail = "excluded", (f"{scene}_s{seed}", "external, the spare swap beyond the cap")
                    break
                if not (rows.get((scene, spare)) or {}).get("attempts"):
                    used_spares.add(spare)  # reserved for this pair: the next external pair takes the next spare
                    budget -= 1
                    kind_, detail = "pending", f"{scene}_s{seed}: external -- run spare seed {spare} for it"
                    break
                used_spares.add(spare)
                budget -= 1  # the swap, at the main pair's place
                notes.append(f"{scene}_s{seed}: external ({detail['external']}), replaced by seed {spare}")
                kind_, detail = resolve(scene, spare, f" (for {scene}_s{seed})")
            if kind_ == "judged":
                judged.append(detail)
                if detail["state"] == "missing":
                    excluded.append((detail["label"], "unknown missing: " + json.dumps(detail["missing"])))
            elif kind_ == "excluded":
                excluded.append(detail)
            elif kind_ == "pending":
                pending.append(detail)
        for spare in spares:
            if spare not in used_spares and (rows.get((scene, spare)) or {}).get("attempts"):
                notes.append(f"{scene}_s{spare}: a spare run with no external main pair to replace -- not judged")
    setups = slam_setup_mix(judged) if kind == "cb" else []
    if setups:  # pairs on different SLAM set-ups are not pooled: every entry point sees none judged (Codex PR-2 impl 2)
        excluded += [(p["label"], "SLAM set-up mix: " + "; ".join(setups)) for p in judged]
        judged = []
    return {"judged": judged, "excluded": excluded, "pending": pending, "notes": notes, "reruns_left": budget,
            "slam_setups": setups}


# ---------------------------------------------------------------- statistics


def sign_p(wins: int, losses: int) -> float:
    """One-sided exact sign test: P(X >= wins), X ~ Bin(wins + losses, 1/2)."""
    n = wins + losses
    return sum(math.comb(n, i) for i in range(wins, n + 1)) / 2 ** n if n else 1.0


def median(values: list):
    v = sorted(values)
    n = len(v)
    if not n:
        raise ValueError("no values")
    if n % 2:
        return v[n // 2]
    a, b = v[n // 2 - 1], v[n // 2]
    return a if a == b else (a + b) / 2  # inf + inf stays inf; never inf - inf


def diff_m(g, s) -> Decimal:
    """gyro - steering (Decimal metres in), exact; +inf when the gyro's is +inf, -inf when only the steering's is."""
    if g == INF:
        return INF
    if s == INF:
        return -INF
    return g - s


def paired_sign(diffs: list) -> dict:
    wins = sum(d <= -TIE_M for d in diffs)
    losses = sum(d >= TIE_M for d in diffs)
    return {"pairs": len(diffs), "gyro_smaller": wins, "gyro_larger": losses, "ties": len(diffs) - wins - losses,
            "p_gyro_smaller": sign_p(wins, losses), "p_gyro_larger": sign_p(losses, wins)}


# ---------------------------------------------------------------- items


def cb_items(pairs: list[dict], variant: str) -> dict:
    """Cb1-Cb4 over the judged C-b pairs; ``variant`` "drop" (가) leaves a pair out of an item its missing values touch,
    "fill" (나) fills them worst for the gyro (9.5)."""
    fill = variant == "fill"
    cb1, cb3_diffs, cb3_g, cb3_s, ranking = [], [], [], [], []
    count = {k: [0, 0] for k in ("complete", "not_inserted", "forbidden", "slam", "expected_refusal")}
    for pair in pairs:
        ms, mg = pair["metrics"]["steer"], pair["metrics"]["gyro"]
        miss = {arm: set(pair["missing"][arm]) for arm in ARMS}
        if ms["file"] and mg["file"] and ms["outcome"] == mg["outcome"] == "expected_refusal":
            count["expected_refusal"][0] += 1
            count["expected_refusal"][1] += 1
            continue  # both refused as expected: a tie, out of every item
        for i, m in enumerate((ms, mg)):
            count["expected_refusal"][i] += bool(m["file"] and m["outcome"] == "expected_refusal")
        # Cb1: either side missing -> the gyro loses the pair, counted among the joint pairs
        if "Cb1" in miss["steer"] | miss["gyro"]:
            if fill:
                cb1.append(INF)
        elif ms["outcome"] == mg["outcome"] == "complete":
            cb1.append(diff_m(mg["position_m"], ms["position_m"]))
        # recorded only: failures and missing runs at +inf, as V-G0 ranked them
        fs, fg = (m["position_m"] if m["file"] and m["outcome"] == "complete" and m["position_m"] != MISSING else INF
                  for m in (ms, mg))
        ranking.append(Decimal(0) if fs == fg == INF else diff_m(fg, fs))
        # Cb2 / Cb4: outcome counts (a missing gyro run worst, a missing steering run best)
        for item, key in (("Cb2", "complete"), ("Cb4", "slam")):
            if item in miss["steer"] | miss["gyro"] and not fill:
                continue
            for i, (m, arm) in enumerate(((ms, "steer"), (mg, "gyro"))):
                if item in miss[arm]:
                    worst = arm == "gyro"
                    count[key][i] += (0 if worst else 1) if key == "complete" else (1 if worst else 0)
                else:
                    count[key][i] += (m["outcome"] == "complete") if key == "complete" else m["slam_failure"]
        # Cb3: a missing arm counts as inserted; the gyro's value +inf and contact 1, the steering's difference +inf,
        # out of its max, contact 0; the pair joins the joint pairs
        ms3, mg3 = "Cb3" in miss["steer"], "Cb3" in miss["gyro"]
        if (ms3 or mg3) and not fill:
            continue
        ins_s = ms3 or ms["loss_state"] == "value"
        ins_g = mg3 or mg["loss_state"] == "value"
        if ms3 or mg3 or (ins_s and ins_g):
            cb3_diffs.append(INF if ms3 or mg3 else mg["loss_mm"] - ms["loss_mm"])
            if mg3:
                cb3_g.append(INF)
            elif ins_g:
                cb3_g.append(mg["loss_mm"])
            if not ms3 and ins_s:
                cb3_s.append(ms["loss_mm"])
        count["forbidden"][0] += 0 if ms3 else ms["forbidden"]
        count["forbidden"][1] += 1 if mg3 else mg["forbidden"]
        count["not_inserted"][0] += 0 if ms3 else ms["loss_state"] == "not_inserted"
        count["not_inserted"][1] += 0 if mg3 else mg["loss_state"] == "not_inserted"
    out = {}
    sign = paired_sign(cb1)
    short = len(cb1) < MIN_PAIRS["Cb1"]
    out["Cb1"] = {**sign, "pass": None if short else sign["p_gyro_smaller"] <= ALPHA,
                  "worse": None if short else sign["p_gyro_larger"] <= ALPHA}
    out["Cb1_failures_inf"] = paired_sign(ranking)
    out["Cb2"] = {"complete_steer": count["complete"][0], "complete_gyro": count["complete"][1],
                  "pass": count["complete"][1] >= count["complete"][0] - 1}
    cb3 = {"pairs": len(cb3_diffs), "forbidden_steer": count["forbidden"][0], "forbidden_gyro": count["forbidden"][1],
           "not_inserted_steer": count["not_inserted"][0], "not_inserted_gyro": count["not_inserted"][1]}
    if len(cb3_diffs) < MIN_PAIRS["Cb3"]:
        out["Cb3"] = {**cb3, "pass": None}
    else:
        med = median(cb3_diffs)
        g_max = max(cb3_g) if cb3_g else -INF
        s_max = max(cb3_s) if cb3_s else -INF
        contact_ok = (count["forbidden"][1] == 0 if count["forbidden"][0] == 0
                      else count["forbidden"][1] <= count["forbidden"][0])
        ni_ok = count["not_inserted"][1] <= count["not_inserted"][0] + 1
        out["Cb3"] = {**cb3, "median_diff_mm": med, "gyro_max_mm": g_max, "steer_max_mm": s_max,
                      "pass": bool(med <= CB3_MEDIAN_MM and g_max <= s_max + CB3_MAX_MM and contact_ok and ni_ok)}
    out["Cb4"] = {"slam_steer": count["slam"][0], "slam_gyro": count["slam"][1],
                  "pass": count["slam"][1] <= count["slam"][0]}
    out["expected_refusals"] = {"steer": count["expected_refusal"][0], "gyro": count["expected_refusal"][1]}
    return out


def ca_items(pairs: list[dict], variant: str) -> dict:
    fill = variant == "fill"
    ca1, ranking = [], []
    pos_g, yaw = [], {"steer": [], "gyro": []}
    comparable = {"steer": 0, "gyro": 0}
    for pair in pairs:
        m = pair["metrics"]
        miss = {arm: set(pair["missing"][arm]) for arm in ARMS}
        both = miss["steer"] | miss["gyro"]

        def value(arm, key):  # MISSING, None (no comparable map) or the value
            return MISSING if not m[arm]["file"] else m[arm][key]

        if "Ca1" in both:
            if fill:
                ca1.append(INF)  # either side missing -> the gyro loses the pair
        elif m["steer"]["comparable"] and m["gyro"]["comparable"]:
            ca1.append(diff_m(m["gyro"]["position_m"], m["steer"]["position_m"]))
        # recorded only: a missing run or a map that is not comparable at +inf
        fs, fg = (m[a]["position_m"] if m[a]["file"] and m[a]["comparable"] and m[a]["position_m"] != MISSING else INF
                  for a in ARMS)
        ranking.append(Decimal(0) if fs == fg == INF else diff_m(fg, fs))
        # Ca2, each metric apart: the gyro's position median (its arm alone) and both arms' heading medians; (나) a
        # missing gyro value +inf, a missing steering one 0
        if "Ca2pos" not in both or fill:
            p = value("gyro", "position_m")
            if p is not None:
                pos_g.append(INF if p == MISSING else p)
        if "Ca2yaw" not in both or fill:
            for arm in ARMS:
                y = value(arm, "yaw_rad")
                if y is not None:
                    yaw[arm].append((INF if arm == "gyro" else Decimal(0)) if y == MISSING else y)
        # Ca3: a missing gyro run is no comparable map, a missing steering one is
        if "Ca3" in both and not fill:
            continue
        for arm in ARMS:
            comparable[arm] += (arm == "steer") if "Ca3" in miss[arm] else m[arm]["comparable"]
    out = {}
    sign = paired_sign(ca1)
    out["Ca1"] = {**sign, "pass": None if len(ca1) < MIN_PAIRS["Ca1"] else sign["p_gyro_smaller"] <= ALPHA}
    out["Ca1_failures_inf"] = paired_sign(ranking)
    if not pos_g or not yaw["gyro"]:
        out["Ca2"] = {"pass": False, "reason": "no comparable gyro map"}
    elif not yaw["steer"]:
        out["Ca2"] = {"pass": None, "reason": "no comparable steering map for the heading median"}
    else:
        pm, ym_g, ym_s = median(pos_g), median(yaw["gyro"]), median(yaw["steer"])
        out["Ca2"] = {"gyro_position_median_m": pm, "gyro_yaw_median_rad": ym_g, "steer_yaw_median_rad": ym_s,
                      "pass": bool(pm <= CA2_POSITION_M and ym_g <= ym_s)}
    out["Ca3"] = {"comparable_steer": comparable["steer"], "comparable_gyro": comparable["gyro"],
                  "pass": comparable["gyro"] >= comparable["steer"] - 1}
    return out


def _merge(a: dict, b: dict) -> dict:
    """An item's verdict from (가) and (나): the same pass / fail, else undecidable (None)."""
    out = {}
    for k in a:
        if "pass" not in a[k]:
            out[k] = {"drop": a[k], "fill": b[k]}
            continue
        pa, pb = a[k]["pass"], b[k]["pass"]
        out[k] = {"pass": pa if pa == pb else None, "drop": a[k], "fill": b[k]}
        if "worse" in a[k]:
            wa, wb = a[k]["worse"], b[k]["worse"]
            out[k]["worse"] = wa if wa == wb else None
    return out


def slam_setup_mix(pairs: list[dict]) -> list[str]:
    """C-b pools its pairs into one verdict: they share one SLAM window, and each scene one sparse gate (SLAM window
    plan PR-2, Codex implementation review 1 P2: two pairs each agreeing within itself may still differ)."""
    windows = sorted({p["slam"][0] for p in pairs if "slam" in p})
    out = [f"SLAM_WINDOW differs across the pairs: {windows}"] if len(windows) > 1 else []
    for scene in sorted({p["scene"] for p in pairs}):
        gates = sorted({p["slam"][1] for p in pairs if p["scene"] == scene and "slam" in p})
        if len(gates) > 1:
            out.append(f"{scene}: SPARSE_MIN_RETURNS differs across its pairs: {gates}")
    return out


def per_scene(pairs: list[dict]) -> dict:
    """Recorded only: each C-b scene's complete counts and Cb1 signs over its observed pairs."""
    out = {}
    for pair in pairs:
        scene = pair["scene"]
        ms, mg = pair["metrics"]["steer"], pair["metrics"]["gyro"]
        row = out.setdefault(scene, {"pairs": 0, "complete_steer": 0, "complete_gyro": 0, "cb1": []})
        row["pairs"] += 1
        row["complete_steer"] += bool(ms["file"] and ms["outcome"] == "complete")
        row["complete_gyro"] += bool(mg["file"] and mg["outcome"] == "complete")
        if (ms["file"] and mg["file"] and ms["outcome"] == mg["outcome"] == "complete"
                and MISSING not in (ms["position_m"], mg["position_m"])):
            row["cb1"].append(diff_m(mg["position_m"], ms["position_m"]))
    return {s: {**{k: v for k, v in r.items() if k != "cb1"}, "cb1": paired_sign(r["cb1"])} for s, r in out.items()}


def run_records(pairs: list[dict]) -> list[dict]:
    """Recorded only, per judged run: outcome, failure, cycle time and the gyro's warm-up record."""
    rows = []
    for pair in pairs:
        for arm in ARMS:
            m = pair["metrics"][arm]
            rows.append({"pair": pair["label"], "arm": arm, **{k: m.get(k) for k in (
                "outcome", "failure_reason", "position_m", "loss_mm", "cycle_s", "gyro_prewarm", "comparable",
                "yaw_rad") if k in m}})
    return rows


def judge(runs: dict, repo: Path) -> dict:
    if runs.get("format") != FORMAT:
        raise RunListError(f"not a {FORMAT} run list")
    report, items, pending = {}, {}, []
    cb1_worse = None
    for kind, item_fn, names in (("ca", ca_items, ("Ca1", "Ca2", "Ca3")), ("cb", cb_items, ("Cb1", "Cb2", "Cb3", "Cb4"))):
        sel = select_pairs(kind, runs.get(kind) or [], repo)
        pending += sel["pending"]
        merged = _merge(item_fn(sel["judged"], "drop"), item_fn(sel["judged"], "fill"))
        over = len(sel["excluded"]) > EXCLUDED_CAP[kind]
        setups = sel["slam_setups"]
        over = over or bool(setups)
        for n in names:
            items[n] = None if over else merged[n]["pass"]
        report[kind] = {"judged_pairs": len(sel["judged"]), "excluded": [list(x) for x in sel["excluded"]],
                        "excluded_over_cap": over, "pending": sel["pending"], "reruns_left": sel["reruns_left"],
                        "notes": sel["notes"], "items": merged, "runs": run_records(sel["judged"])}
        if kind == "cb":
            report[kind]["slam_setups"] = setups
            report[kind]["per_scene"] = per_scene(sel["judged"])
            cb1_worse = None if over else merged["Cb1"]["worse"]
    report["items"] = items
    report["failed"] = sorted(k for k, v in items.items() if v is False)
    if pending:
        report["items"] = {k: None for k in items}
        report["verdict"] = "재실행 대기"  # 9.5 still asks for re-runs: no verdict yet
        return report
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
    report["verdict"] = verdict
    return report


def _jsonable(x):
    if isinstance(x, Decimal):
        x = float(x)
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
