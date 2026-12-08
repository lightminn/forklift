"""The real truck's current site pointer (docs/plans/2026-12-03-real-survey-map.md 2.7-1, 2.7-2).

``$SLAM_BUNDLE_ROOT/current_site.json`` names the last registration that finished (``tools/real_survey_register.py``):
the site record, S10-A, operating registry and bundle root it registered, its map, its ``registration_id`` and journal,
and the S10-A and site record hashes. The registration writes it under the registry's lock, durably.

The process that runs a job checks it with ``current_site_refusal`` right after its own ``prepare_run`` returned and
immediately before the board link is opened (no earlier read of the pointer counts; Codex C3b rounds 3-5): under the
registry's lock (shared), with no registration stopped between its registry replace and its pointer
(``site_registry.pending``), the pointer, the registry's live row for the run's site record and the row the run
prepared must be one registration, with the S10-A and site record bytes the run read, at the paths the run took.
Every refusal is ``current_site_stale:<what>``.
"""

from __future__ import annotations

import fcntl
import json
import os
from pathlib import Path

POINTER = "current_site.json"
POINTER_KIND = "current_site/1"
REGISTRY = "site_registry.yaml"  # the operating registry's one name: $SLAM_BUNDLE_ROOT/site_registry.yaml
PENDING = "site_registry.pending"  # a registration between its registry replace and its pointer (recovery's marker)
STALE = "current_site_stale"
PATH_FIELDS = ("s10a", "site_record", "registry", "bundle_root")
POINTER_FIELDS = (*PATH_FIELDS, "journal", "map_id", "registration_id", "s10a_sha256", "site_record_sha256")


def pointer_bytes(**fields) -> bytes:
    """The pointer file's bytes (every ``POINTER_FIELDS`` given, paths absolute)."""
    missing = [k for k in POINTER_FIELDS if k not in fields]
    if missing or set(fields) - set(POINTER_FIELDS):
        raise ValueError(f"pointer fields: missing {missing}, unknown {sorted(set(fields) - set(POINTER_FIELDS))}")
    body = {"kind": POINTER_KIND, **{k: str(fields[k]) if k in (*PATH_FIELDS, "journal") else fields[k]
                                     for k in POINTER_FIELDS}}
    return (json.dumps(body, indent=1, sort_keys=True) + "\n").encode("utf-8")


def read_pointer(root) -> dict:
    """The pointer under ``root`` (ValueError when it is missing, unreadable or not a pointer)."""
    try:
        body = json.loads((Path(root) / POINTER).read_bytes().decode("utf-8"))
    except (OSError, UnicodeDecodeError, ValueError) as err:
        raise ValueError(f"no readable pointer under {root}: {err}") from err
    if not isinstance(body, dict) or body.get("kind") != POINTER_KIND or not all(k in body for k in POINTER_FIELDS):
        raise ValueError(f"{Path(root) / POINTER} is not a {POINTER_KIND} pointer")
    return body


def _real(p) -> str | None:
    try:
        return os.path.realpath(p) if p is not None else None
    except (TypeError, ValueError):
        return None


def pointer_refusal(pointer: dict, *, row: dict, live_row: dict | None, s10a_sha256, site_record_sha256,
                    paths) -> list:
    """The comparison alone: ``pointer`` (read), ``row`` (the row the run prepared), ``live_row`` (the registry's row for
    the run's site record now), the S10-A and site record bytes the run read and its ``RunPaths``."""
    out = []

    def bad(what):
        if f"{STALE}:{what}" not in out:
            out.append(f"{STALE}:{what}")

    if live_row is None:
        bad("registration_id")
        live_row = {}
    rid = pointer.get("registration_id")
    if not (isinstance(rid, str) and rid and row.get("registration_id") == rid == live_row.get("registration_id")):
        bad("registration_id")
    for name, ran in (("s10a_sha256", s10a_sha256), ("site_record_sha256", site_record_sha256)):
        if not (ran and pointer.get(name) == ran == row.get(name) == live_row.get(name)):
            bad(name)
    if not (pointer.get("map_id") and pointer.get("map_id") == row.get("map_id") == live_row.get("map_id")):
        bad("map_id")
    for name in PATH_FIELDS:
        mine = _real(getattr(paths, name, None))
        if mine is None or _real(pointer.get(name)) != mine:
            bad(f"paths:{name}")
    return out


def _lock_shared_within(lock, wait_s: float, stop) -> str | None:
    """The shared lock taken without blocking, retried every 50 ms: None once held, ``stopped`` when ``stop`` is set,
    ``registry_busy`` past ``wait_s``."""
    import time

    end = time.monotonic() + max(0.0, wait_s)
    while True:
        if stop is not None and stop.is_set():
            return "stopped"
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_SH | fcntl.LOCK_NB)
            return None
        except BlockingIOError:
            pass
        left = end - time.monotonic()
        if left <= 0:
            return "registry_busy"
        time.sleep(min(0.05, left))


def current_site_refusal(paths, *, row: dict, s10a_sha256, site_record_sha256, wait_s: float | None = None,
                         stop=None) -> list:
    """Empty when the run's prepared registration is the current one (module docstring); else the
    ``current_site_stale:<what>`` reasons. ``paths``: the run's ``RunPaths`` (``prep.paths``); ``row``,
    ``s10a_sha256``, ``site_record_sha256``: ``prep.site.row``, ``prep.hashes["s10a"]``, ``prep.hashes["site_record"]``.
    ``wait_s`` (the operating run's start deadline, 2026-12-08 slam launch hook): the registry's lock is waited on at
    most this long, and not past ``stop`` -- ``registry_busy`` / ``stopped``; None waits as long as the lock is held.
    """
    import yaml

    from forklift_core.live import real_site as rs

    registry = _real(getattr(paths, "registry", None))
    root = _real(getattr(paths, "bundle_root", None))
    if registry is None or root is None:
        return [f"{STALE}:paths:{'registry' if registry is None else 'bundle_root'}"]
    try:
        lock = open(registry + ".lock", "rb")  # noqa: SIM115 -- held for the whole check
    except OSError:
        return [f"{STALE}:lock_missing"]  # no registration ever took this registry's lock
    with lock:
        if wait_s is None:
            fcntl.flock(lock.fileno(), fcntl.LOCK_SH)
        else:
            busy = _lock_shared_within(lock, float(wait_s), stop)
            if busy is not None:
                return [f"{STALE}:{busy}"]
        try:
            if os.path.lexists(os.path.join(root, PENDING)):
                return [f"{STALE}:pending"]
            try:
                pointer = read_pointer(root)
            except ValueError:
                return [f"{STALE}:pointer_unreadable"]
            try:
                book = yaml.safe_load(Path(registry).read_bytes().decode("utf-8"))
                live = rs._registry_module().lookup_site(book, site_record_sha256, rs.REAL_ENCODER_MODEL)  # noqa: SLF001
            except (OSError, UnicodeDecodeError, yaml.YAMLError, ValueError, KeyError, TypeError, AttributeError,
                    rs.SiteRefused):
                return [f"{STALE}:registry_unreadable"]
            return pointer_refusal(pointer, row=row or {}, live_row=live, s10a_sha256=s10a_sha256,
                                   site_record_sha256=site_record_sha256, paths=paths)
        finally:
            fcntl.flock(lock.fileno(), fcntl.LOCK_UN)
