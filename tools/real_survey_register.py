#!/usr/bin/env python3
"""Register a real site survey's build in the operating registry (docs/plans/2026-12-03-real-survey-map.md 2.7, C3b).

    python tools/real_survey_register.py <survey folder> --build <k> --site-layout <YAML> \\
        --registry $SLAM_BUNDLE_ROOT/site_registry.yaml --vehicle <YAML> --lidar <YAML>
    python tools/real_survey_register.py --restore <journal> --site-layout <YAML> --registry ... --vehicle ... --lidar ...

The operating registry is ``$SLAM_BUNDLE_ROOT/site_registry.yaml`` (``operating: true`` at its top) and this tool is the
only one that writes it (``slam_bundle_registry`` add / add-site / mark refuse it). Its folder is the bundle root: the
survey folder ``<name>_s<n>/`` is a direct child of it, the build's bundle is ``<root>/<name>_s<n>b<k>``, its report
``<survey>/site_survey_b<k>.json`` and the site record ``<survey>/site_record.yaml``.

A registration:

0. under the registry's lock, recovers a registration stopped between its registry replace and its pointer
   (``site_registry.pending`` names its journal: the registry's row carries the journal's ``registration_id`` -> the
   pointer is written and the journal committed, else it is aborted; the journal's folder is synced before the
   marker goes);
1. reads the report with the shared judgement (``real_site.survey_judgement``: a refusal is exit 6 with its ``fix``
   and ``hint``; quality failures are warnings the row, the journal and the line carry) and builds the S10-A from the
   template
   ``config/real/s10a.yaml``, the site record (start), the report (map, zone) and the layout's first pallet and drop
   slot (one it does not have: the size and support of ``config/real/pallet_kinds.yaml`` and no pose, placed on the
   operating console's map later);
2. reserves j (``register_b<k>_r<j>.json`` made with ``O_CREAT|O_EXCL``) and writes ``s10a_b<k>_r<j>.yaml``;
3. checks the candidate row with add-site's own checks (``candidate_site_row``) plus a 128-bit ``registration_id`` and
   the S10-A's ``s10a_sha256``, on a copy of the registry with the REAL ``prepare_run`` (no plan worker);
4. under the lock: recovery again, and the registry unchanged since the copy (else from 3, at most three times);
5. journal ``committing`` -> marker -> registry -> pointer (``current_site.json``) -> journal ``committed`` -> marker
   removed, every write durable (temporary file, fsync, rename, folder fsync).

A rerun of a finished registration (same build, same S10-A bytes, or the same restore, whose journal the pointer names
and whose row is alive) checks the candidate and ``prepare_run`` again on the live registry and returns it -- only when,
under the lock after recovery, the row and the pointer still name it; else it is a new registration. ``--restore``
registers a committed journal's S10-A bytes again in a new j (its S10-A, report, site record and bundle unchanged; the
layout given is the site's current one, for the fixed objects).

The last stdout line is ``{ok, state, reason, fix, hint, warnings, s10a, site_record, registry, map_id,
registration_id, bundle, journal, recovered}`` (``warnings``: the report's, the row's start and C6's, at this
registration; docs/plans/2026-12-05-survey-map-warn-not-refuse.md 2.5); exit 0 registered, 2 input refused, 3 environment (IO), 6 registration refused (this request replaced
nothing), 7 registered but the pointer or journal not finished (run the same command again). A signal stops it with the
shell's 128+n (Python: -n); the next run recovers.
"""

from __future__ import annotations

import argparse
import contextlib
import fcntl
import hashlib
import json
import os
import secrets
import sys
import traceback
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))
import slam_bundle_registry as reg  # noqa: E402

from forklift_core.live import real_site as rs  # noqa: E402
from forklift_core.live import site_pointer as sp  # noqa: E402
from forklift_core.live import site_record as sr  # noqa: E402
from forklift_core.live.real_assembly import AssemblyRefused  # noqa: E402
from forklift_core.live.real_run import RunPaths, prepare_run  # noqa: E402
from forklift_core.live.real_site import REAL_ENCODER_MODEL  # noqa: E402
from forklift_core.localization import slam_map as sm  # noqa: E402

TEMPLATE = ROOT / "config" / "real" / "s10a.yaml"
KINDS = ROOT / "config" / "real" / "pallet_kinds.yaml"
JOURNAL_KIND = "site_registration/1"
RETRIES = 3  # steps 3-4: the registry changed under the candidate this many times -> registry_contended


class Stop(Exception):
    def __init__(self, code: int, reason: str, state: str | None = None, fix: str | None = None) -> None:
        super().__init__(reason)
        self.code, self.reason, self.state, self.fix = code, reason, state, fix


def _warnings_of(row: dict, prep, lidar: str | None = None) -> list:
    """The registration's warnings: the row's (survey, registry), then the prepared run's C6 ones (plan 2.5). A
    settings file changed between the candidate check and ``prepare_run`` (C6's ``config_changed``) is no warning
    here: ``settings_changed_while_registering`` (Codex plan round 3 P2-6) -- but for the lidar file checked here whose
    change draws no part of the map (``lidar``, ``_lidar_now``), which stays one."""
    got = rs.merge_warnings([], [w for w in row.get("warnings") or [] if isinstance(w, dict)])
    c6 = list(getattr(getattr(prep, "site", None), "warnings", None) or [])
    if any(w.get("what") == "config_changed" and (w.get("which"), w.get("now")) != ("lidar", lidar) for w in c6):
        raise Stop(6, "settings_changed_while_registering", fix="reregister")
    got = rs.merge_warnings(got, c6)
    if getattr(prep, "check_plan_ok", True) is False:
        # lead 2026-12-08 (hardware-day mock review 15): registered with a warning; the pallet or the drop is placed
        # elsewhere on the operating console's map (map placement D7), or the layout's moved
        got = rs.merge_warnings(got, [{"what": "check_plan_failed", "source": "register",
                                       "status": str(getattr(prep, "check_plan", None)), "fix": "move_layout"}])
    return got


class _NoJobs:
    """``prepare_run``'s plan worker for a check: none is started (``check_plan`` runs before the factory)."""

    alive = True

    def close(self) -> None:
        pass


def _unlink(path) -> None:
    os.unlink(path)


def _sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def _fsync_file(path) -> None:
    fd = os.open(str(path), os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def jbytes(j: dict) -> bytes:
    return (json.dumps(j, indent=1, sort_keys=True) + "\n").encode("utf-8")


def read_journal(path) -> dict:
    j = json.loads(Path(path).read_bytes().decode("utf-8"))
    if not isinstance(j, dict) or j.get("kind") != JOURNAL_KIND:
        raise ValueError(f"{path} is not a {JOURNAL_KIND} journal")
    return j


def reserve(survey: Path, k: int) -> tuple[int, Path]:
    """The smallest free j for build k: its journal made with ``O_CREAT|O_EXCL`` (two registrations never share a j;
    the S10-A of that j is written only by the one that made the journal)."""
    j = 1
    while True:
        path = Path(survey) / f"register_b{k}_r{j}.json"
        try:
            fd = os.open(str(path), os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
        except FileExistsError:
            j += 1
            continue
        os.close(fd)
        return j, path


def unplaced(layout, *, pick_surface_m=None, drop_surface_m=None) -> dict:
    """What the S10-A says of a pallet or a drop slot the layout does not have (map placement D7): the default
    kind's size and the support heights from ``pallet_kinds.yaml`` or the command, no pose -- it is placed on the operating console's
    map. An option for one the layout has is an argument error: the layout's own is used."""
    if layout.pallets and pick_surface_m is not None:
        raise Stop(2, "arguments: --pick-surface-m is for a layout without a pallet")
    if layout.drop_slots and drop_surface_m is not None:
        raise Stop(2, "arguments: --drop-surface-m is for a layout without a drop slot")
    try:
        book = yaml.safe_load(KINDS.read_bytes().decode("utf-8"))
        kind = book["default"]
        size = book["kinds"][kind]
        out = {"pallet": {"kind": str(kind), "depth_m": float(size["depth_m"]), "width_m": float(size["width_m"]),
                          "surface_m": float(book["pick_surface_m"] if pick_surface_m is None else pick_surface_m)},
               "destination": {"surface_m": float(book["drop_surface_m"] if drop_surface_m is None
                                                  else drop_surface_m)}}
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as err:
        raise Stop(2, f"input:{KINDS.name}:{type(err).__name__}:{err}") from err
    return out


def s10a_bytes(*, record, layout, map_id: str, **options) -> bytes:
    """The S10-A of a registration (plan 2.7-2 step 2): the template with the map, the record's start (also the wait
    pose), the zone as bounds, the layout's first pallet (kind, size, the check pose) and first drop slot -- one the
    layout does not have under the template's name, without a pose (``unplaced``, its ``options``)."""
    d = yaml.safe_load(TEMPLATE.read_text())
    rest = unplaced(layout, **options)
    start = [float(v) for v in record.start_rear]
    d.update(map_id=map_id, start_rear=start, bounds=[float(v) for v in record.zone], wait_pose=list(start),
             check_pallet_pose=None)
    used = {item.id for item in (*layout.pallets, *layout.drop_slots, *layout.fixed_objects)}

    def free(name):  # the template's name unless the layout gave it to something else: ids are the run's own
        while name in used:
            name += "-1"
        return name

    d["pallet"] = {"id": free(d["pallet"]["id"]), **rest["pallet"]}
    d["destination"] = {"id": free(d["destination"]["id"]), "pose": None, **rest["destination"]}
    if layout.pallets:
        pal = layout.pallets[0]
        d["check_pallet_pose"] = [float(v) for v in pal.pose]  # layout poses: yaw already in radians
        d["pallet"] = {"id": pal.id, "kind": pal.type, "depth_m": float(pal.depth_m), "width_m": float(pal.width_m),
                       "surface_m": float(pal.surface_m)}  # 17-a: the support heights travel with the poses
    if layout.drop_slots:
        slot = layout.drop_slots[0]
        d["destination"] = {"id": slot.id, "pose": [float(v) for v in slot.pose], "surface_m": float(slot.surface_m)}
    return yaml.safe_dump(d, sort_keys=False).encode("utf-8")


def _pointer_fields(jr: dict) -> dict:
    return {"s10a": jr["s10a"]["path"], "site_record": jr["site_record"]["path"], "registry": jr["registry"],
            "bundle_root": jr["bundle_root"], "journal": jr["journal"], "map_id": jr["map_id"],
            "registration_id": jr["registration_id"], "s10a_sha256": jr["s10a"]["sha256"],
            "site_record_sha256": jr["site_record"]["sha256"]}


def recover(root: Path, registry: Path, res: dict) -> None:
    """Step 0 / 4 (under the lock): finish or abort the registration the marker names (module docstring)."""
    pending = root / sp.PENDING
    if not os.path.lexists(pending):
        return
    step, jpath = "read", None
    try:
        jpath = Path(os.path.realpath(pending.read_text().strip()))
        # only a journal of this root's survey folders, for this registry (Codex C3b code round 1 P2: a copied root's
        # marker names the original's journal) -- the path is judged before it is read (round 2 P3)
        if jpath.parent.parent != root or not jpath.name.startswith("register_b"):
            step = "foreign"
            raise ValueError(f"the marker names {jpath}, not a journal of {root}")
        jr = read_journal(jpath)
        if jr.get("journal") != str(jpath) or jr.get("registry") != str(registry) or jr.get("bundle_root") != str(root):
            step = "foreign"
            raise ValueError(f"the marker names {jpath}, a journal of another registry")
        if jr.get("state") == "committing":
            step = "registry"
            row = jr.get("row") or {}
            live = reg.lookup_site(reg.read(registry, missing_ok=True), row["site_record_sha256"],
                                   row["encoder_model"])
            if live is not None and live.get("registration_id") == jr.get("registration_id"):
                step = "pointer"
                reg.durable_write(root / sp.POINTER, sp.pointer_bytes(**_pointer_fields(jr)))
                jr["state"] = "committed"
            else:
                jr["state"] = "aborted"
            step = "journal"
            reg.durable_write(jpath, jbytes(jr))
        elif jr.get("state") not in ("committed", "aborted"):
            raise ValueError(f"the marked journal is {jr.get('state')!r}")
        step = "sync"
        reg.sync_dir(jpath.parent)  # a committed / aborted journal is trusted only once its folder is synced
        step = "unlink"
        _unlink(pending)
        step = "root_sync"  # the marker is gone already: the next run finds nothing to recover
        reg.sync_dir(root)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as err:
        raise Stop(3, f"recovery_io:{step}:{jpath}:{type(err).__name__}:{err}") from err
    res["recovered"].append({"journal": str(jpath), "result": jr["state"]})


def _abort(jpath: Path, jr: dict, pending: Path | None) -> str:
    """Before the registry was replaced: the journal aborted, then the marker removed (a failure leaves it to
    recovery, which aborts a committing journal whose row is not in the registry). The state reached."""
    try:
        jr["state"] = "aborted"
        reg.durable_write(jpath, jbytes(jr))
    except OSError:
        return "committing"
    if pending is not None and os.path.lexists(pending):
        with contextlib.suppress(OSError):
            _unlink(pending)
            reg.sync_dir(pending.parent)
    return "aborted"


def _refuse(jpath: Path, jr: dict, code: int, reason: str, fix: str | None = None):
    jr.update(state="refused", reason=reason)
    with contextlib.suppress(OSError):
        reg.durable_write(jpath, jbytes(jr))
    raise Stop(code, reason, state="refused", fix=fix)


def _link_chain(path) -> set:
    """Every directory entry a writer may lock the file by, each as its real directory plus its own name (whatever
    spelling a writer was given, ``<name>.lock`` opens in that directory): the path as given, each link it goes
    through (a writer replaces the link it was given) and the file at the end. A relative link is read from its own
    real directory, so ``..`` under a linked directory goes where the kernel goes (Codex code rounds 3-6 P1)."""
    def entry(p):
        return os.path.join(os.path.realpath(os.path.dirname(p)), os.path.basename(p))

    names, cur = set(), os.path.join(os.getcwd(), os.fspath(path))
    for _ in range(40):  # the kernel's own limit on links followed
        names.add(entry(cur))
        if not os.path.islink(cur):
            break
        target = os.readlink(cur)
        cur = target if os.path.isabs(target) else os.path.join(os.path.realpath(os.path.dirname(cur)), target)
    names.add(os.path.realpath(path))
    return names


@contextlib.contextmanager
def _settings_held(a):
    """The lidar and vehicle settings held against ``patch_config`` (the calibration tool's writer takes the same
    ``<file>.lock``) from the last settings check to the end of the commit (Codex code round 2 P1: a calibration
    replacing a file between the check and the registry write). Shared: two registrations do not block each other.
    The chassis URDF is written only by the model generator on a development checkout (plan 5)."""
    with contextlib.ExitStack() as stack:
        for path in sorted(_link_chain(a.lidar) | _link_chain(a.vehicle)):  # whichever name a writer was given
            f = stack.enter_context(open(f"{path}.lock", "a+"))  # noqa: PTH123
            fcntl.flock(f, fcntl.LOCK_SH)
        yield


def _lidar_now(a, body: dict, survey: Path) -> str | None:
    """The lidar file's hash as C6 names it (its first 12), where it is the report's but for what draws no part of the map;
    else None."""
    try:
        now = Path(a.lidar).read_bytes()
        if reg.survey_lidar_sha256(body, survey, now) != body["config_sha256"]["lidar"]:
            return None
    except (OSError, KeyError, TypeError):
        return None
    return hashlib.sha256(now).hexdigest()[:12]


def _settings_moved(a, body: dict, s10a: Path, survey: Path | None = None) -> bool:
    """The lidar settings, the chassis URDF or the vehicle calibration now are not the report's: read again in the lock
    just before the commit, after the candidate check and ``prepare_run`` (Codex code round 1 P1-4). A file that cannot
    be read counts as moved."""
    try:
        start = reg._s10a_start(s10a, a.vehicle)
        now = (start["chassis_sha256"], start["calibration_id"])
    except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError):  # round 2 P2: a broken file
        return True
    cfg = body.get("config_sha256") if isinstance(body.get("config_sha256"), dict) else {}
    return now != (cfg.get("chassis"), body.get("vehicle_calibration_id")) or _lidar_now(a, body, survey or Path()) is None


def _commit(res: dict, *, root: Path, registry: Path, jpath: Path, jr: dict, row: dict, cand: bytes) -> int:
    """Step 5, under the lock."""
    pending = root / sp.PENDING
    jr.update(state="committing", row=row)
    try:
        reg.durable_write(jpath, jbytes(jr))
    except OSError as err:  # no marker yet: never recovered, an attempt that did not start
        raise Stop(3, f"commit_io:journal:{err}", state=_abort(jpath, jr, None)) from err
    try:
        reg.durable_write(pending, (str(jpath) + "\n").encode("utf-8"))
    except OSError as err:
        raise Stop(3, f"commit_io:pending:{err}", state=_abort(jpath, jr, pending)) from err
    try:
        reg.durable_write(registry, cand)
    except reg.ReplacedNotSynced as err:  # renamed: the registry is replaced, the marker stays for recovery
        raise Stop(7, f"commit_io:registry_not_synced:{err}", state="committing") from err
    except OSError as err:  # before the rename: the registry is as it was
        raise Stop(3, f"commit_io:registry:{err}", state=_abort(jpath, jr, pending)) from err
    try:
        reg.durable_write(root / sp.POINTER, sp.pointer_bytes(**_pointer_fields(jr)))
    except OSError as err:
        raise Stop(7, f"commit_io:pointer:{err}", state="committing") from err
    jr["state"] = "committed"
    try:
        reg.durable_write(jpath, jbytes(jr))
    except OSError as err:
        raise Stop(7, f"commit_io:journal_committed:{err}", state="committing") from err
    try:
        _unlink(pending)
        reg.sync_dir(root)
    except OSError as err:
        raise Stop(7, f"commit_io:pending_remove:{err}", state="committed") from err
    res["state"] = "committed"
    return 0


def _sync_inputs(bundle: Path, report: Path, survey: Path, record: Path, root: Path) -> None:
    """What the row will point at reaches the disk before the journal commits (Codex C3b round 1 P2): the bundle's
    files and folder, the report and the survey folder (the builder hard-linked the report in), the site record, the
    root. Durability, not a check (``load_bundle`` / ``candidate_site_row`` checked them)."""
    try:
        for name in (*sm.BUNDLE_FILES, "manifest.json"):
            _fsync_file(bundle / name)
        reg.sync_dir(bundle)
        _fsync_file(report)
        _fsync_file(record)
        reg.sync_dir(survey)
        reg.sync_dir(root)
    except OSError as err:
        raise Stop(3, f"sync_inputs:{err}") from err


def _run_paths(a, *, s10a: Path, record: Path, registry: Path, root: Path) -> RunPaths:
    return RunPaths(s10a=s10a, hil=False, site_record=record, registry=registry, bundle_root=root,
                    vehicle=a.vehicle, lidar_config=a.lidar)


def _candidate(a, *, bundle: Path, report: Path, record: Path, layout_bytes: bytes, s10a: Path) -> dict:
    try:
        return reg.candidate_site_row(name=bundle.name, bundle=bundle, report=report, site_record=record,
                                      layout_bytes=layout_bytes, site_layout=a.site_layout, s10a=s10a,
                                      vehicle=a.vehicle, lidar=a.lidar)
    except (ValueError, KeyError, TypeError, OSError) as err:
        raise Stop(6, f"candidate:{err}") from err


def _registry_book(registry: Path) -> tuple[bytes | None, dict]:
    """The operating registry's bytes and contents (none yet: an empty operating one)."""
    try:
        raw = registry.read_bytes()
    except FileNotFoundError:
        return None, {"operating": True, "bundles": []}
    except OSError as err:
        raise Stop(3, f"registry_unreadable:{err}") from err
    try:
        book = yaml.safe_load(raw.decode("utf-8"))
    except (UnicodeDecodeError, yaml.YAMLError) as err:
        raise Stop(2, f"registry_unreadable:{type(err).__name__}") from err
    if not isinstance(book, dict) or book.get("operating") is not True:
        raise Stop(2, f"not_operating_registry: {registry} has no operating: true")
    return raw, book


def _prior(root: Path, survey: Path, k: int, s10a_sha: str, restores) -> tuple[Path, dict] | None:
    """The finished registration a rerun returns: the journal the pointer names, of this build, committed, with these
    S10-A bytes and the same restore."""
    try:
        ptr = sp.read_pointer(root)
        jpath = Path(ptr["journal"])
        jr = read_journal(jpath)
    except (OSError, ValueError, KeyError, TypeError):
        return None
    if (jpath.parent != survey or not jpath.name.startswith(f"register_b{k}_r") or jr.get("state") != "committed"
            or jr.get("build") != k or (jr.get("s10a") or {}).get("sha256") != s10a_sha
            or jr.get("restores") != restores or jr.get("registration_id") != ptr.get("registration_id")):
        return None
    return jpath, jr


def _still_active(root: Path, registry: Path, jpath: Path, jr: dict, prep=None) -> bool:
    """Under the lock: the pointer names this journal, the registry's row is its registration and -- when the rerun's
    ``prepare_run`` passed -- the start's own check (``pointer_refusal`` on that prep) passes too (Codex C3b code
    round 1 P2: a pointer naming the journal with another S10-A path would return 0 and then refuse every start)."""
    try:
        ptr = sp.read_pointer(root)
        row = jr["row"]
        live = reg.lookup_site(reg.read(registry), row["site_record_sha256"], row["encoder_model"])
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
        return False
    rid = jr.get("registration_id")
    if not (ptr.get("journal") == str(jpath) and ptr.get("registration_id") == rid and live is not None
            and live.get("registration_id") == rid):
        return False
    return prep is None or not sp.pointer_refusal(
        ptr, row=prep.site.row, live_row=live, s10a_sha256=prep.hashes.get("s10a"),
        site_record_sha256=prep.hashes.get("site_record"), paths=prep.paths)


def register(a, res: dict) -> int:
    registry = Path(os.path.realpath(a.registry))
    if registry.name != sp.REGISTRY:
        raise Stop(2, f"registry_name:{registry.name} (the operating registry is <root>/{sp.REGISTRY})")
    root = registry.parent
    if not root.is_dir():
        raise Stop(2, f"registry_root_missing:{root}")
    res["registry"] = str(registry)
    with reg.locked(registry):  # step 0: before anything of this request can refuse
        recover(root, registry, res)

    restores = None
    if a.restore is not None:
        old = Path(os.path.realpath(a.restore))
        survey = old.parent
        if survey.parent != root:
            raise Stop(2, f"outside_root:{old}")
        try:
            oldj = read_journal(old)
            k = int(oldj["build"])
        except (OSError, ValueError, KeyError, TypeError) as err:
            raise Stop(2, f"restore_unreadable:{err}") from err
        if oldj.get("state") != "committed":
            raise Stop(2, f"restore_not_committed:{oldj.get('state')}")
        restores = str(old)
    else:
        survey = Path(os.path.realpath(a.survey))
        if survey.parent != root:
            raise Stop(2, f"outside_root:{survey}")
        k = int(a.build)
    bundle, report, record_path = root / f"{survey.name}b{k}", survey / f"site_survey_b{k}.json", \
        survey / "site_record.yaml"
    res.update(site_record=str(record_path), bundle=str(bundle))
    try:
        layout_bytes = Path(a.site_layout).read_bytes()
        layout = sr.load_site_layout(a.site_layout, data=layout_bytes)
        record_bytes = record_path.read_bytes()
        record = sr.load_site_record(record_path, data=record_bytes)
        report_bytes = report.read_bytes()
        body = json.loads(report_bytes.decode("utf-8"))
    except (OSError, ValueError) as err:
        raise Stop(2, f"input:{type(err).__name__}:{err}") from err
    _registry_book(registry)  # a registry that is not the operating one is refused before anything is written

    # step 1: the shared judgement (the report against its own map; the bundle's is the candidate's check)
    map_id = body.get("map_id") if isinstance(body, dict) else None
    refusals, warnings = rs.survey_judgement(body, map_id)
    if refusals:
        first = rs.refusal_first(refusals)
        raise Stop(6, f"report_not_accepted:{first['what']}", fix=first["fix"])
    if body.get("encoder_model") != REAL_ENCODER_MODEL:
        raise Stop(6, f"encoder_model:{body.get('encoder_model')!r}")
    res.update(map_id=map_id, warnings=warnings)

    if restores is not None:
        s10a_old = Path(oldj["s10a"]["path"])
        try:
            s10a = s10a_old.read_bytes()
        except OSError as err:
            raise Stop(2, f"restore_changed:s10a:{err}") from err
        for name, have in (("s10a", s10a), ("report", report_bytes), ("site_record", record_bytes)):
            if _sha(have) != (oldj.get(name) or {}).get("sha256"):
                raise Stop(2, f"restore_changed:{name}")
        if oldj.get("map_id") != map_id:
            raise Stop(2, "restore_changed:map_id")
        try:
            sm.load_bundle(bundle, map_id)
        except sm.MapBundleError as err:
            raise Stop(2, f"restore_changed:bundle:{err}") from err
    else:
        s10a = s10a_bytes(record=record, layout=layout, map_id=map_id, pick_surface_m=a.pick_surface_m,
                          drop_surface_m=a.drop_surface_m)
    s10a_sha = _sha(s10a)

    # a rerun of a finished registration (Codex C3b rounds 1-2)
    prior = _prior(root, survey, k, s10a_sha, restores)
    if prior is not None:
        jpath, jr = prior
        s10a_path = Path(jr["s10a"]["path"])
        row = _candidate(a, bundle=bundle, report=report, record=record_path, layout_bytes=layout_bytes,
                         s10a=s10a_path)
        prep = None
        try:
            prep = prepare_run(_run_paths(a, s10a=s10a_path, record=record_path, registry=registry, root=root),
                               jobs_factory=_NoJobs)
            outcome = None
        except AssemblyRefused as err:
            outcome = ";".join(err.reasons)
        if prep is not None:  # this check's warnings, the journal's own left as written (plan 2.5)
            res["warnings"] = _warnings_of(row, prep, _lidar_now(a, body, survey))
        with reg.locked(registry):
            recover(root, registry, res)
            if _still_active(root, registry, jpath, jr, prep):
                res.update(journal=str(jpath), s10a=str(s10a_path), registration_id=jr["registration_id"],
                           state="committed")
                if outcome is not None:
                    raise Stop(6, f"prepare_run:{outcome}", state="committed")
                if _settings_moved(a, body, s10a_path, survey):  # round 2 P2: changed after this check's prepare_run
                    raise Stop(6, "settings_changed_while_registering", state="committed", fix="reregister")
                return 0
        # replaced meanwhile: a new registration

    # step 2: reserve j, the S10-A
    j, jpath = reserve(survey, k)
    s10a_path = survey / f"s10a_b{k}_r{j}.yaml"
    rid = secrets.token_hex(16)
    jr = {"kind": JOURNAL_KIND, "state": "reserved", "build": k, "j": j, "journal": str(jpath),
          "survey": str(survey), "bundle": str(bundle), "registry": str(registry), "bundle_root": str(root),
          "map_id": map_id, "restores": restores, "registration_id": rid, "row": None,
          "s10a": {"path": str(s10a_path), "sha256": s10a_sha},
          "report": {"path": str(report), "sha256": _sha(report_bytes)},
          "site_record": {"path": str(record_path), "sha256": _sha(record_bytes)},
          "layout": {"path": os.path.realpath(a.site_layout), "sha256": _sha(layout_bytes)}}
    res.update(journal=str(jpath), s10a=str(s10a_path), registration_id=rid, state="reserved")
    try:
        reg.durable_write(jpath, jbytes(jr))
        reg.durable_write(s10a_path, s10a)
    except OSError as err:
        raise Stop(3, f"reserve_io:{err}", state="reserved") from err

    # step 3: the candidate
    try:
        row = _candidate(a, bundle=bundle, report=report, record=record_path, layout_bytes=layout_bytes,
                         s10a=s10a_path)
    except Stop as err:
        _refuse(jpath, jr, err.code, err.reason)
    if (row.get("survey_report") or {}).get("sha256") != jr["report"]["sha256"] \
            or row.get("site_record_sha256") != jr["site_record"]["sha256"]:
        _refuse(jpath, jr, 2, "input_changed")
    row = {**row, "registration_id": rid, "s10a_sha256": s10a_sha}
    for _attempt in range(RETRIES):
        try:
            src, book = _registry_book(registry)
        except Stop as err:
            _refuse(jpath, jr, err.code, err.reason)
        cand = reg.dump(reg.put(book, row))
        copy = root / f".site_registry.cand-{rid}.yaml"
        try:
            copy.write_bytes(cand)
            prep = prepare_run(_run_paths(a, s10a=s10a_path, record=record_path, registry=copy, root=root),
                               jobs_factory=_NoJobs)
        except AssemblyRefused as err:
            _refuse(jpath, jr, 6, f"prepare_run:{';'.join(err.reasons)}")
        except OSError as err:
            _refuse(jpath, jr, 3, f"candidate_copy:{err}")
        finally:
            with contextlib.suppress(OSError):
                _unlink(copy)
        try:
            jr["warnings"] = res["warnings"] = _warnings_of(row, prep, _lidar_now(a, body, survey))  # plan 2.5
        except Stop as err:
            _refuse(jpath, jr, err.code, err.reason, fix=err.fix)
        _sync_inputs(bundle, report, survey, record_path, root)
        # step 4
        with reg.locked(registry):
            recover(root, registry, res)
            try:
                now = registry.read_bytes()
            except FileNotFoundError:
                now = None
            if now == src:
                held = contextlib.ExitStack()
                try:
                    held.enter_context(_settings_held(a))
                except OSError as err:
                    held.close()
                    _refuse(jpath, jr, 3, f"settings_lock:{err}")
                with held:  # the settings checked are the settings committed with
                    if _settings_moved(a, body, s10a_path, survey):
                        _refuse(jpath, jr, 6, "settings_changed_while_registering", fix="reregister")
                    return _commit(res, root=root, registry=registry, jpath=jpath, jr=jr, row=row, cand=cand)
    _refuse(jpath, jr, 6, "registry_contended")
    return 6  # not reached


class _Parser(argparse.ArgumentParser):
    def error(self, message):  # the last line is the result even for bad arguments (Codex C3b code round 1 P2)
        self.print_usage(sys.stderr)
        raise Stop(2, f"arguments:{message}")


def main(argv=None) -> int:
    ap = _Parser(description=__doc__.splitlines()[0])
    ap.add_argument("survey", type=Path, nargs="?", help="the survey folder <name>_s<n>/ under the bundle root")
    ap.add_argument("--build", type=int, default=None, help="the build k (site_survey_b<k>.json)")
    ap.add_argument("--restore", type=Path, default=None, help="a committed registration journal to register again")
    ap.add_argument("--site-layout", type=Path, required=True)
    ap.add_argument("--pick-surface-m", type=float, default=None,
                    help="a layout without a pallet: the top of what it will stand on, m above the floor")
    ap.add_argument("--drop-surface-m", type=float, default=None,
                    help="a layout without a drop slot: the top of what the pallet will be put on")
    ap.add_argument("--registry", type=Path, required=True, help="$SLAM_BUNDLE_ROOT/site_registry.yaml")
    ap.add_argument("--vehicle", type=Path, required=True)
    ap.add_argument("--lidar", type=Path, required=True)
    res = {"ok": False, "state": None, "reason": None, "fix": None, "hint": None, "warnings": [], "s10a": None,
           "site_record": None, "registry": None, "map_id": None, "registration_id": None, "bundle": None,
           "journal": None, "recovered": []}
    try:
        a = ap.parse_args(argv)
        if (a.restore is None) == (a.survey is None) or (a.restore is None and a.build is None) \
                or (a.restore is not None and a.build is not None):
            raise Stop(2, "arguments: <survey folder> --build k, or --restore <journal>")
        code = register(a, res)
    except Stop as err:
        code, res["reason"] = err.code, err.reason
        if err.state is not None:
            res["state"] = err.state
        if err.fix is not None:
            res.update(fix=err.fix, hint=rs.FIX_HINT[err.fix])
    except Exception as err:  # noqa: BLE001 -- the last line is always the result
        traceback.print_exc(file=sys.stderr)
        code, res["reason"] = 3, f"internal:{type(err).__name__}:{err}"
    res["ok"] = code == 0
    print(json.dumps(res))
    return code


if __name__ == "__main__":
    sys.exit(main())
