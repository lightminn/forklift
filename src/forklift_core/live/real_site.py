"""The operating REAL run's site bundle (docs/plans/2026-11-26-real-operating-assembly.md 2.8, C6; unlock U2b).

The operating assembly takes its map bundle from the registry alone (no bundle given by hand), found by the site record
it reads itself and the one odometry model it builds:

- ``resolve_site`` (before the map is loaded): the site record's bytes hashed, the registry's row for that hash and
  ``REAL_ENCODER_MODEL`` (``slam_bundle_registry.lookup_site``: none, or two, refuse), the bundle folder
  ``bundle_root / row["folder"]`` (a plain name), and the row's survey report -- read once under the bundle root, its
  sha256 the row's;
- ``check_site`` (once prep knows the chassis and the vehicle): the report against the files this run reads -- its
  site record hash, encoder model, ``config_sha256.lidar`` and ``.chassis`` (``lidar.yaml`` and the chassis URDF as
  hashed at the start of the preparation), ``vehicle_calibration_id``, its ``map_id`` (the row's and S10-A's), and its
  start pose (map <- base_link) taken to the rear axle within the live loop's start tolerance of S10-A's taped start,
  and S10-A's ``bounds`` the report's ``zone`` (the field the build kept every occupancy in and erased nothing of:
  real survey plan 2.6, Codex plan round 9 -- wider bounds on the same map would plan where nothing was checked), and
  the S10-A bytes the row was registered with (``s10a_sha256``, plan 2.7-2).

Every refusal is ``precondition:site_bundle:<what>``, never bypassable: the way out is a new survey and registration
(plan 2.8; the survey follows the calibration, plan 4).

A survey whose quality checks failed is still used, with warnings (docs/plans/2026-12-05-survey-map-warn-not-refuse.md):
``survey_judgement`` is the one rule the build, the registry, the registration tool and this module share. A quality
verdict bound to this build that failed is a warning (``SURVEY_WARN``); no map, a changed input, a verdict not bound to
this build, a broken block or a check not run is a refusal with the way to fix it (``FIX_OF``). C6 adds its own
warnings (the start off the tape, the lidar / chassis / vehicle calibration changed since the survey) to
``SiteBundle.warnings``, which the run's head row and the console read (the pipeline's side)."""

from __future__ import annotations

import hashlib
import importlib.util
import io
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
PREFIX = "precondition:site_bundle"
# The one odometry model the operating executor builds (``plant.real_vehicle.RealOdometry`` on the measured vehicle
# file, ``real_run.assemble_run``): the identifier a real site survey's report and its registry row carry
# (``encoder_model``) and the key the operating assembly looks its row up by (plan 2.8). Never a free string: a survey
# made with another odometry model has another row or none. (Kept here, not in ``real_vehicle``, which the simulation's
# mission core imports.)
REAL_ENCODER_MODEL = "real_wheel_odometry/1"
SITE_REPORT_KIND = "site_survey/1"

# --- the shared judgement of a site survey report (warn-not-refuse plan 1.1) -----------------------------------------
JUDGEMENT = 2  # the report form whose blocks this judgement reads; an older report is taken under the older rule only
# The way to fix each refusal (plan 1.1 table): a refusal not listed (the report's form, an unknown reason) is rebuild.
FIX_OF = {
    "no_scans": "resurvey",
    "settings_changed": "restore_settings", "settings_not_the_copies": "restore_settings",
    "records_settings_mismatch": "restore_settings",
    "site_record_changed": "restore_record",
    "final_build_not_ok": "rebuild", "records_changed": "rebuild", "input_changed": "rebuild",
    "site_layout_changed": "rebuild", "l4_inputs_mismatch": "rebuild", "check_map_mismatch": "rebuild",
    "check_layout_mismatch": "rebuild", "erase_unbound": "rebuild", "site_check_unbound": "rebuild",
    "erase_not_run": "rebuild",
    "settings_changed_while_registering": "reregister",  # the registration tool's own
}
SURVEY_REFUSE = frozenset(FIX_OF) - {"settings_changed_while_registering"}  # the build's reasons that refuse
SURVEY_WARN = frozenset({"fit_not_ok", "site_check_not_ok", "l4_not_passed", "erase_not_passed"})
FIX_ORDER = ("resurvey", "restore_settings", "restore_record", "rebuild", "reregister")  # one line names the first
FIX_HINT = {
    "resurvey": "주행을 다시 한다",
    "restore_settings": "조사 때의 lidar·vehicle 설정으로 되돌린 뒤 [다시 만들기]. 새 설정을 쓰려면 다시 주행",
    "restore_record": "현장 기록(site_record.yaml) 원본을 되돌린 뒤 [다시 만들기]. 원본이 없으면 다시 주행",
    "rebuild": "[다시 만들기](재주행 없음, 약 2 분)",
    "reregister": "조사 때 설정(보고서의 lidar·chassis 해시, 보정 ID)을 확인·복원한 뒤 등록을 다시",
}
L4_COMBOS = frozenset({("precheck", "fail"), ("precheck", "unjudged"), ("run", "pass"), ("run", "fail"),
                       ("run", "unjudged")})
_NEW_ONLY = frozenset({"registrable", "refusals", "warnings"})  # fields only a judgement-2 report writes


class SiteRefused(ValueError):
    def __init__(self, what: str) -> None:
        super().__init__(what)
        self.reason = f"{PREFIX}:{what}"


@dataclass(frozen=True)
class SiteBundle:
    row: dict
    bundle: Path
    report: dict
    hashes: dict = field(default_factory=dict)  # site_record, registry, site_report: the bytes judged
    # survey -> registry -> c6 warnings (plan 2.2), one per (what, which); the list grows in check_site
    warnings: list = field(default_factory=list)


def _registry_module():
    """``tools/slam_bundle_registry.py`` (its ``lookup_site``, the registration's own rule). A missing or broken file
    refuses (``registry_tool``) and leaves no half-made module behind for a retry."""
    name = "slam_bundle_registry"
    if name in sys.modules and hasattr(sys.modules[name], "lookup_site"):
        return sys.modules[name]
    path = REPO / "tools/slam_bundle_registry.py"
    try:
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    except Exception as err:  # noqa: BLE001 -- any failure to load the rule is a refusal, never an escape
        sys.modules.pop(name, None)
        raise SiteRefused(f"registry_tool:{type(err).__name__}") from err
    return module


def _read(path, what: str) -> bytes:
    try:
        return Path(path).read_bytes()
    except OSError as err:
        raise SiteRefused(f"{what}_unreadable:{type(err).__name__}") from err


def _hex64(v) -> bool:
    return isinstance(v, str) and len(v) == 64 and all(c in "0123456789abcdef" for c in v)


def _num(v):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def _sub(block, key) -> dict:
    v = block.get(key) if isinstance(block, dict) else None
    return v if isinstance(v, dict) else {}


def fix_of(what: str) -> str:
    return FIX_OF.get(what, "rebuild")


def refusal_first(refusals: list):
    """The refusal one line shows: the first by ``FIX_ORDER`` (a resurvey is never hidden behind a rebuild)."""
    if not refusals:
        return None
    return min(refusals, key=lambda r: FIX_ORDER.index(r["fix"]) if r["fix"] in FIX_ORDER else len(FIX_ORDER))


def merge_warnings(target: list, new) -> list:
    """Append each of ``new`` whose (what, which) ``target`` does not hold yet (the first source stays)."""
    have = {(w.get("what"), w.get("which")) for w in target}
    for w in new:
        key = (w.get("what"), w.get("which"))
        if key not in have:
            target.append(dict(w))
            have.add(key)
    return target


def _fit_warning(fit: dict) -> dict:
    t = fit.get("transform")
    t = [_num(v) for v in t] if isinstance(t, list) and len(t) == 3 else [None] * 3
    lim = _sub(fit, "limits")
    return {"what": "fit_not_ok", "source": "survey",
            "placement_m": None if None in t[:2] else math.hypot(t[0], t[1]),
            "placement_rad": None if t[2] is None else abs(t[2]),
            "limits": {"placement_m": _num(lim.get("position_m")), "placement_rad": _num(lim.get("yaw_rad"))}}


def _check_warning(chk: dict) -> dict:
    start, lim, slim = _sub(chk, "start"), _sub(chk, "limits"), _sub(_sub(chk, "start"), "limits")
    return {"what": "site_check_not_ok", "source": "survey",
            "position_max_m": _num(chk.get("position_max_m")), "yaw_max_rad": _num(chk.get("yaw_max_rad")),
            "start_m": _num(start.get("position_m")), "start_rad": _num(start.get("yaw_rad")),
            "limits": {"position_m": _num(lim.get("position_m")), "yaw_rad": _num(lim.get("yaw_rad")),
                       "start_m": _num(slim.get("position_m")), "start_rad": _num(slim.get("yaw_rad"))}}


def _legacy(report: dict, map_id) -> list:
    """An older report (no ``judgement``): the whole older rule, or a refusal (plan 1.1, Codex round 3 P1-2)."""
    out = []
    l4, erase, check = (_sub(report, k) for k in ("l4", "erase", "site_check"))
    if report.get("ok") is not True:
        out.append("legacy:not_ok")
    if l4.get("verdict") != "pass":
        out.append("legacy:l4_not_passed")
    if erase.get("verdict") != "pass":
        out.append("legacy:erase_not_passed")
    if not (_hex64(map_id) and all(part.get("map_id") == map_id for part in (l4, erase, check))):
        out.append("legacy:check_map_mismatch")
    return out


def survey_judgement(report, map_id) -> tuple[list, list]:
    """``(refusals, warnings)`` of a site survey report expected to be of the map ``map_id`` (plan 1.1-1.2): each
    refusal ``{"what", "fix"}``, each warning ``{"what", "source": "survey", ...figures}``. The report's own ``ok``,
    ``registrable``, ``refusals`` and ``warnings`` are not read: the top ``reasons`` and the blocks speak."""
    from forklift_core.live.survey_erase import erase_block_problem

    refusals: list = []

    def refuse(what):
        if all(r["what"] != what for r in refusals):
            refusals.append({"what": what, "fix": fix_of(what)})

    if not isinstance(report, dict) or report.get("kind") != SITE_REPORT_KIND:
        return [{"what": "report_kind", "fix": "rebuild"}], []
    if not _hex64(map_id) or report.get("map_id") != map_id:
        refuse("map_id")
    if "judgement" not in report:
        if _NEW_ONLY & report.keys():
            refuse("judgement_missing")
        else:
            for what in _legacy(report, map_id):
                refuse(what)
        return refusals, []
    j = report["judgement"]
    if type(j) is not int or j != JUDGEMENT:
        return [{"what": "judgement_unsupported", "fix": "rebuild"}], []
    warnings: list = []
    reasons = report.get("reasons")
    if not (isinstance(reasons, list) and all(isinstance(r, str) for r in reasons)):
        refuse("report_unreadable")
        reasons = []
    for r in dict.fromkeys(reasons):
        if r in SURVEY_REFUSE:
            refuse(r)
        elif r not in SURVEY_WARN:
            refuse(f"report_reason_unknown:{r}")
    listed = set(reasons) & SURVEY_WARN
    built = report.get("map_id")

    def same_map(block):
        return _hex64(built) and block.get("map_id") == built

    fit = report.get("fit")
    if not isinstance(fit, dict):
        refuse("report_unreadable")
        fit = {}
    elif fit.get("ok") is not True or "fit_not_ok" in listed:
        warnings.append(_fit_warning(fit))
    chk = report.get("site_check")
    if not isinstance(chk, dict):
        refuse("site_check_unbound")
    else:
        bound = (_hex64(chk.get("fit_sha256")) and _hex64(fit.get("sha256")) and chk["fit_sha256"] == fit["sha256"]
                 and chk.get("problems") == [] and isinstance(chk.get("problems"), list))
        if not bound:
            refuse("site_check_unbound")
        if not same_map(chk):
            refuse("check_map_mismatch")
        if bound and same_map(chk) and (
                "site_check_not_ok" in listed or not all(_sub(chk, k).get("ok") is True
                                                         for k in ("loo", "direct", "start"))):
            warnings.append(_check_warning(chk))
    l4 = report.get("l4")
    if not isinstance(l4, dict) or (l4.get("stage"), l4.get("verdict")) not in L4_COMBOS:
        refuse("report_unreadable")
    elif not same_map(l4):
        refuse("check_map_mismatch")
    elif l4["verdict"] != "pass" or "l4_not_passed" in listed:
        warnings.append({"what": "l4_unjudged" if l4["verdict"] == "unjudged" else "l4_failed", "source": "survey",
                         "reason": l4.get("reason") if isinstance(l4.get("reason"), str) else None,
                         "stage": l4["stage"]})
    erase = report.get("erase")
    verdict = erase.get("verdict") if isinstance(erase, dict) else None
    if not isinstance(erase, dict):
        refuse("report_unreadable")
    elif verdict == "not_run":
        refuse("erase_not_run")
    elif verdict == "unbound" or erase_block_problem(erase):
        refuse("erase_unbound")
    elif not same_map(erase):
        refuse("check_map_mismatch")
    elif verdict == "fail" or "erase_not_passed" in listed:
        warnings.append({"what": "erase_not_passed", "source": "survey", "reasons": list(erase["reasons"])})
    return refusals, warnings


def resolve_site(*, site_record, registry, bundle_root, encoder_model: str) -> SiteBundle:
    """The row, bundle folder and report (``SiteRefused`` naming the first problem)."""
    import yaml

    if site_record is None:
        raise SiteRefused("site_record_unset")
    if bundle_root is None:
        raise SiteRefused("bundle_root_unset")
    rec = _read(site_record, "site_record")
    rec_sha = hashlib.sha256(rec).hexdigest()
    raw = _read(registry, "registry")
    try:
        book = yaml.safe_load(raw.decode("utf-8"))
    except (UnicodeDecodeError, yaml.YAMLError) as err:
        raise SiteRefused(f"registry_unreadable:{type(err).__name__}") from err
    if not isinstance(book, dict) or not isinstance(book.get("bundles"), list) \
            or not all(isinstance(r, dict) for r in book["bundles"]):
        raise SiteRefused("registry_unreadable:shape")
    registry_tool = _registry_module()  # its own refusal (registry_tool:...), never read as two rows (round 2 P3)
    try:
        row = registry_tool.lookup_site(book, rec_sha, encoder_model)
    except (KeyError, TypeError) as err:
        raise SiteRefused(f"registry_unreadable:{type(err).__name__}") from err
    except ValueError as err:
        raise SiteRefused("two_rows") from err
    if row is None:
        raise SiteRefused("no_row")
    folder, rep = row.get("folder"), row.get("survey_report")
    if not (isinstance(folder, str) and folder and folder not in (".", "..") and "/" not in folder
            and "\\" not in folder):
        raise SiteRefused("row_folder")
    if not (isinstance(rep, dict) and isinstance(rep.get("path"), str) and rep["path"] and _hex64(rep.get("sha256"))):
        raise SiteRefused("row_report")
    root = Path(bundle_root).resolve()
    bundle = (root / folder).resolve()
    if bundle.parent != root:
        raise SiteRefused("row_folder_outside_root")  # a link out of the root is no folder of it
    report_path = (root / rep["path"]).resolve()
    if root not in report_path.parents:
        raise SiteRefused("row_report_outside_root")
    rbytes = _read(report_path, "report")
    if hashlib.sha256(rbytes).hexdigest() != rep["sha256"]:
        raise SiteRefused("report_sha")
    try:
        report = json.loads(rbytes.decode("utf-8"))
    except (UnicodeDecodeError, ValueError) as err:
        raise SiteRefused("report_unreadable") from err
    # the report against itself here (its checks on its own map); which map this run expects is check_site's ``map_id``
    refusals, warnings = survey_judgement(report, report.get("map_id") if isinstance(report, dict) else None)
    refusals = [r for r in refusals if r["what"] != "map_id"]
    if refusals:  # one stable reason, then the way to fix it (real_run passes the reason string alone)
        first = refusal_first(refusals)
        raise SiteRefused(f"report_not_accepted:{first['what']}:fix={first['fix']}")
    registry_warnings = [w for w in row.get("warnings") or []
                         if isinstance(w, dict) and isinstance(w.get("what"), str) and w.get("source") == "registry"]
    return SiteBundle(row=row, bundle=bundle, report=report,
                      hashes={"site_record": rec_sha, "registry": hashlib.sha256(raw).hexdigest(),
                              "site_report": rep["sha256"]},
                      warnings=merge_warnings(list(warnings), registry_warnings))


def _pose3(v) -> bool:
    return (isinstance(v, list) and len(v) == 3
            and all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v))


def read_site_map(site: SiteBundle, expected_map_id):
    """``(map_id, Grid)`` of the row's bundle, every file read once and hashed and parsed from the same bytes (the
    shared ``slam_map.load_bundle`` reads the grid twice: Codex U2b round 1 P2-3). ``SiteRefused`` naming the first
    problem; a bundle whose map is not S10-A's is ``map_id``."""
    from forklift_core.localization import slam_map as sm

    folder = site.bundle
    try:
        manifest = json.loads(_read(folder / "manifest.json", "bundle_manifest").decode("utf-8"))
    except (UnicodeDecodeError, ValueError) as err:
        raise SiteRefused("bundle_manifest_unreadable") from err
    if not isinstance(manifest, dict) or not isinstance(manifest.get("files"), dict) \
            or manifest.get("format") != sm.FORMAT:
        raise SiteRefused("bundle_manifest_unreadable")
    raw = {name: _read(folder / name, "bundle_file") for name in sm.BUNDLE_FILES}
    hashes = {name: hashlib.sha256(b).hexdigest() for name, b in raw.items()}
    if hashes != manifest.get("files"):
        raise SiteRefused("bundle_files")
    actual = sm.map_id_of(hashes)
    if actual != manifest.get("map_id"):
        raise SiteRefused("bundle_files")
    if expected_map_id is None or actual != expected_map_id:
        raise SiteRefused("map_id")
    try:
        with np.load(io.BytesIO(raw["grid.npz"])) as z:
            grid = sm.Grid(np.asarray(z["data"], np.int8), tuple(float(v) for v in z["origin"]),
                           float(z["resolution_m"]))
    except (OSError, ValueError, KeyError, TypeError) as err:
        raise SiteRefused("bundle_grid") from err
    if (grid.data.ndim != 2 or not grid.data.size or len(grid.origin) != 3 or not all(map(math.isfinite, grid.origin))
            or not (math.isfinite(grid.resolution_m) and grid.resolution_m > 0)):
        raise SiteRefused("bundle_grid")
    return actual, grid


def check_site(site: SiteBundle, *, encoder_model: str, lidar_sha256, chassis_sha256, calibration_id, map_id,
               start_rear, rear_offset_m: float, tol_m: float, tol_rad: float, bounds, s10a_sha256) -> list:
    """Every ``precondition:site_bundle:<what>`` the report and the row show against this run (empty: they agree);
    what only widens the error (the start off the tape, a settings file changed since the survey) and the survey's own
    warnings go to ``site.warnings`` instead (warn-not-refuse plan 1.2; calling twice adds nothing). ``s10a_sha256``: the S10-A bytes this run parsed, which must be the ones the registration checked and bound into
    the row (real survey plan 2.7-2, Codex C3 round 3 P2: a row without the hash was not written by the registration
    tool and is refused too)."""
    r, row = site.report, site.row
    out = []

    def bad(what):
        out.append(f"{PREFIX}:{what}")

    if not (_hex64(s10a_sha256) and row.get("s10a_sha256") == s10a_sha256):
        bad("s10a_mismatch")

    if r.get("site_record_sha256") != site.hashes.get("site_record"):
        bad("site_record")
    if r.get("encoder_model") != encoder_model or row.get("encoder_model") != encoder_model:
        bad("encoder_model")
    cfg = r.get("config_sha256") if isinstance(r.get("config_sha256"), dict) else {}
    warns = []
    for which, survey, now in (("lidar", cfg.get("lidar"), lidar_sha256), ("chassis", cfg.get("chassis"), chassis_sha256),
                               ("vehicle_calibration", r.get("vehicle_calibration_id"), calibration_id)):
        if now is None:
            bad(which)  # this run could not read its own file: nothing to compare, not a change
        elif survey != now:  # the map opens; only its error grows (plan 1.2)
            short = (lambda v: v[:12] if _hex64(v) else v) if which != "vehicle_calibration" else (lambda v: v)
            warns.append({"what": "config_changed", "source": "c6", "which": which,
                          "survey": short(survey) if isinstance(survey, str) else None, "now": short(now)})
    if not map_id or r.get("map_id") != map_id or row.get("map_id") != map_id:
        bad("map_id")
    refusals, survey_warns = survey_judgement(r, map_id)
    for ref in refusals:
        if ref["what"] != "map_id":  # named once above
            bad(f"report_not_accepted:{ref['what']}:fix={ref['fix']}")
    start = r.get("start_pose")
    ok_start = _pose3(start)
    if not ok_start:
        bad("start_pose")
    elif not (_pose3(row.get("start_pose")) and all(abs(float(a) - float(b)) <= 1e-9
                                                     for a, b in zip(row["start_pose"], start))):
        bad("row_start")  # the row's start is the report's (registered from it): the hello and relocalization read it
    else:
        x, y, yaw = (float(v) for v in start)
        rear = (x - rear_offset_m * math.cos(yaw), y - rear_offset_m * math.sin(yaw), yaw)  # start_reloc.rear_from_base
        tape = [float(v) for v in start_rear]
        d = math.hypot(rear[0] - tape[0], rear[1] - tape[1])
        dyaw = abs(math.remainder(rear[2] - tape[2], math.tau))
        if d > tol_m or dyaw > tol_rad:  # relocalization or the mission's start check may still stop it
            warns.append({"what": "start", "source": "c6", "start_m": d, "start_rad": dyaw, "tol_m": float(tol_m),
                          "tol_rad": float(tol_rad)})
    if not _same_zone(r.get("zone"), bounds):
        bad("bounds_mismatch")
    merge_warnings(site.warnings, survey_warns + warns)
    return out


def _same_zone(zone, bounds) -> bool:
    """The report's ``zone`` and S10-A's ``bounds`` (x_min, x_max, y_min, y_max): the same four finite numbers."""
    try:
        a = [float(v) for v in zone]
        b = [float(v) for v in bounds]
    except (TypeError, ValueError):
        return False
    return len(a) == len(b) == 4 and all(math.isfinite(v) for v in a + b) and all(
        abs(x - y) <= 1e-9 for x, y in zip(a, b, strict=True))


__all__ = ["FIX_HINT", "FIX_OF", "FIX_ORDER", "JUDGEMENT", "PREFIX", "REAL_ENCODER_MODEL", "SITE_REPORT_KIND",
           "SURVEY_REFUSE", "SURVEY_WARN", "SiteBundle", "SiteRefused", "check_site", "fix_of", "merge_warnings",
           "read_site_map", "refusal_first", "resolve_site", "survey_judgement"]
