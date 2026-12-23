"""The teleop bridge's survey record (docs/plans/2026-12-03-real-survey-map.md 2.1).

One folder per survey drive, ``<bundle root>/<name>_s<n>/`` (the first free n; the registration takes only raw records
under its report's folder, so the build writes its reports here too, plan 2.6): ``site_record.yaml`` (the site record's
bytes, copied once) and ``survey.jsonl``:

- a header: the teleop record's schema with ``survey`` (name, drive, the site record's sha256, the scan socket) and
  the configuration identity the bridge passes;
- every STATE the host took, with its read time, its connection number ``conn`` and its delay bound ``delay_bound_s``
  (``odom_history.odom_entry`` leaves a STATE without a bound out);
- the survey socket's datagrams as received (``survey_scan``: receipt ns and the frame, base64) -- never judged here;
  the build judges the whole record with one fresh feed. They arrive on a thread of their own, and every row is turned
  into JSON on the writer's thread: nothing here runs on the 50 Hz loop beyond a queue put;
- the operator's ``survey_start``, three ``survey_mark`` (each naming one of the site record's marks, once: ``id``)
  and ``survey_end``; after the end, STATEs (``after_end``) until
  one was measured after the button by its delay bound (receipt - bound > the end's time), at most ``END_TAIL_S`` --
  only for the build's end-still check (plan 2.2-4), never for the map;
- a supplement drive (plan 2.3-6: around a suspected spot, from and back to the start mark) goes into the same folder
  as ``survey_sup1.jsonl`` -- one only, only after the main record ended cleanly (its footer ``ended`` with no drop or
  failed write), only with the folder's site record, only on the main drive's boot (its monotonic stamps continue the
  main record's) -- and takes no marks; the survey socket is bound before the file is made, so a failed start leaves
  no supplement behind;
- a footer (``ended``, scans, marks, the writer's dropped and failed writes), flushed to the disk;
- then, only when the record ended with nothing dropped or failed (the sync included -- a failed ``fsync`` is counted
  after the footer was written, so the footer alone cannot show it), ``<record>.ok``: the record's sha256, synced and
  renamed into place. ``survey_complete`` is what the supplement and the build read (plan 2.1).

The end closes the record on a thread (the flush of a large record never stalls the control loop); the console reads
``view()`` for the state and, once closed, the writer's counts."""

from __future__ import annotations

import base64
import fcntl
import hashlib
import json
import os
import re
import select
import tempfile
import threading
import time
from pathlib import Path

from forklift_core.plant.record_writer import RecordWriter

SCHEMA = "teleop_bridge_record/1"  # the registration's teleop kind; ``survey`` in the header marks a survey record
KINDS = ("survey_start", "survey_mark", "survey_end")
MARKS = 3  # the site record's check marks (live/site_record.MARK_COUNT)
MAX_ROWS = 4000  # the queue's bound: about 400 s of scans held if the disk stalls; beyond, rows drop and are counted
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,47}")
RECV_MAX = 1 << 16
SYNC_EVERY_S = 1.0  # what a power cut may cost (``finish_cut`` ends the record where it stopped)
END_TAIL_S = 0.5  # after survey_end: the longest wait for a STATE measured after the button (plan 2.2-4)


def sha256(path) -> str:
    """Read in chunks: a ten-minute survey record is about 150 MB (Codex code review P2)."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def footer_clean(last, survey_end_seen: bool) -> bool:
    """A survey record's last row closes it cleanly: ``survey_end`` was recorded, and the footer says it ended with
    nothing dropped, no failed write and the scan receiver alive to the end."""
    return bool(survey_end_seen and isinstance(last, dict) and last.get("t") == "footer" and last.get("ended") is True
                and last.get("dropped") == 0 and last.get("write_errors") == 0 and last.get("scan_rx_error") is None)


def survey_complete(path) -> dict | None:
    """The footer of a survey record that ended cleanly by its ``.ok`` (the record's current sha256) -- else None. The
    marker's rename is the record's completion (the record and the marker's bytes were synced before it), so what this
    reads and the recorder's ``complete`` agree (Codex plan rounds 15-17)."""
    r = _clean_record(path)
    return None if r is None else r[1]


def clean_record(path) -> tuple | None:
    """``(header, footer, sha256)`` of a record that ended cleanly by its ``.ok``, from one read of the record: the hash
    the marker names, the header and the footer are the same bytes (a record replaced between two reads cannot pass
    with another's header -- Codex code re-review 4 P2); else None. The build records the hash it mapped (PR-C2b)."""
    r = clean_record_buttons(path)
    return None if r is None else r[:3]


def clean_record_buttons(path) -> tuple | None:
    """``clean_record`` and, from the same read, the first ``host_ns`` of ``survey_start`` / ``survey_end``
    (``pair_problem``'s times, ``button_ns``): ``(header, footer, sha256, buttons)``."""
    p = Path(path)
    try:
        want = Path(str(p) + ".ok").read_text(encoding="ascii").strip()
        head, last, ended, digest, buttons = _main_record(p)
    except (OSError, UnicodeDecodeError):
        return None
    return (head, last, digest, buttons) if digest == want and footer_clean(last, ended) else None


PAIR_SETTINGS = (("survey", "site_record_sha256"), ("config", "vehicle", "calibration_id"), ("lidar", "sha256"),
                 ("chassis_urdf", "sha256"))


def pair_problem(main_head: dict, main_end_ns, sup_head: dict, sup_start_ns) -> str | None:
    """Why a supplement record is not its survey record's pair (plan 2.3-6, Codex C3c-2b sketch rounds 2-3), from the
    two headers and the two button times: the main record is not a supplement; the supplement is marked one
    (``survey.supplement == 1``) of the same survey (``survey.name`` / ``survey.drive``); the same site record, vehicle
    calibration, lidar file and chassis URDF; the same boot; and its ``survey_start`` after the main record's
    ``survey_end`` (host clock, one boot). A second survey's supplement copied beside the first agrees on site,
    settings and boot; its name, drive or start does not. The registration and the build call this one rule.
    ``main_end_ns`` / ``sup_start_ns``: the time of the record's one such button row, None when it has none or more
    than one (``button_ns``; Codex C3c-2b-1 code round 1 P2-4: the build and the registration judge the same row).
    The marks are exact: the main record has no ``survey.supplement`` (absent or null), the supplement the integer 1;
    the name a non-empty string and the drive a positive integer, the same in both."""
    ms, ss = main_head.get("survey") or {}, sup_head.get("survey") or {}
    if not isinstance(ms, dict) or not isinstance(ss, dict) or ms.get("supplement") is not None:
        return "survey_is_a_supplement"
    if not _int(ss.get("supplement")) or ss["supplement"] != 1:
        return "supplement_not_marked"
    name, drive = ms.get("name"), ms.get("drive")
    if not (isinstance(name, str) and name and _int(drive) and drive >= 1) \
            or ss.get("name") != name or not _int(ss.get("drive")) or ss["drive"] != drive:
        return "supplement_other_survey"
    if any(_field(sup_head, k) != _field(main_head, k) or _field(main_head, k) is None for k in PAIR_SETTINGS):
        return "supplement_other_settings"
    if main_head.get("host_boot_id") is None or sup_head.get("host_boot_id") != main_head["host_boot_id"]:
        return "supplement_other_boot"
    if not (_int(main_end_ns) and _int(sup_start_ns)) or sup_start_ns <= main_end_ns:
        return "supplement_before_end"
    return None


def _int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def button_ns(buttons: dict, kind: str):
    """The ``host_ns`` of a record's one ``kind`` button row, an integer (not a bool); None when it has none or more
    than one, or its time is not an integer (Codex C3c-2b-1 code round 3 P2: 11.5 or true passed the build)."""
    seen = buttons.get(kind) or []
    return seen[0] if len(seen) == 1 and _int(seen[0]) else None


def record_pair_problem(main_path, sup_path) -> str | None:
    """``pair_problem`` of two record files, each read once and judged clean on that read (its ``.ok`` naming that
    read's hash, ``survey_end`` and a clean footer) -- else ``record_incomplete``."""
    seen = [clean_record_buttons(p) for p in (main_path, sup_path)]
    if None in seen:
        return "record_incomplete"
    (mh, _, _, mb), (sh, _, _, sb) = seen
    return pair_problem(mh, button_ns(mb, "survey_end"), sh, button_ns(sb, "survey_start"))


def _clean_record(path) -> tuple | None:
    r = clean_record(path)
    return None if r is None else r[:2]


def _write_ok(path: Path) -> None:
    """``<record>.ok`` (as ``tools/real_observe.write_ok_marker``): a fresh file, every byte written, synced, renamed."""
    data = (sha256(path) + "\n").encode("ascii")
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".ok.", dir=path.parent)
    try:
        try:
            off = 0
            while off < len(data):
                n = os.write(fd, data[off:])
                if n <= 0:
                    raise OSError("short write of the .ok marker")
                off += n
            os.fsync(fd)
        finally:
            os.close(fd)
        os.replace(tmp, Path(str(path) + ".ok"))
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


CUT_NAME = "survey.cut.jsonl"  # the record as it was left, beside the one ``finish_cut`` ended


def closed(path) -> bool:
    """Whether a record's last row is its footer (with or without its ``.ok``): the recorder is done with it."""
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - (1 << 16)))
            rows = f.read().split(b"\n")
        return json.loads([r for r in rows if r.strip()][-1]).get("t") == "footer"
    except (OSError, ValueError, IndexError, AttributeError):
        return False


def finish_cut(folder) -> dict | None:
    """A survey whose record did not end cleanly (its console killed, the power lost, a row dropped, a failed sync) is
    ended where it stopped, so that what was driven becomes a map: ``survey.jsonl`` written again with its whole rows,
    a ``survey_end`` at the last time in it when there was none, and a clean footer that says so (``cut``); the
    original stays as ``survey.cut.jsonl``. ``None`` when it ended cleanly already. ``ValueError``: being recorded, or
    never started. The build tells it (``record_cut``); what is missing in it shows as any gap does."""
    folder = Path(folder)
    path, kept = folder / "survey.jsonl", folder / CUT_NAME
    if survey_complete(path) is not None:
        return None
    lock = _lock_folder(folder)
    tmp = folder / ".survey.finish.jsonl"
    try:
        if survey_complete(path) is not None:
            return None
        started = ended = False
        torn = scans = marks = last_ns = 0
        foot = None
        with open(path, "rb") as f, open(tmp, "wb") as out:
            for raw in f:
                try:
                    row = json.loads(raw)
                    t = row["t"]
                except (ValueError, KeyError, TypeError):
                    torn += bool(raw.strip())
                    continue
                if t == "footer":
                    foot = row
                    continue
                started, ended = started or t == "survey_start", ended or t == "survey_end"
                scans += t == "survey_scan"
                marks += t == "survey_mark"
                last_ns = max(last_ns, int(row.get("host_ns") or 0), int(row.get("host_recv_ns") or 0))
                out.write(raw if raw.endswith(b"\n") else raw + b"\n")
            if not started:
                raise ValueError(f"{folder.name} holds no survey: it was never started")
            cut = {"end_added": not ended, "torn": torn, "footer": foot}
            rows = [] if ended else [{"t": "survey_end", "host_ns": last_ns}]
            rows.append({"t": "footer", "ended": True, "end_ns": last_ns, "scans": scans, "marks": marks,
                         "scan_rx_error": None, "after_end_states": 0, "measured_after_end": False, "dropped": 0,
                         "write_errors": 0, "cut": cut})
            out.write("".join(json.dumps(r) + "\n" for r in rows).encode())
            out.flush()
            os.fsync(out.fileno())
        if not kept.exists():  # a finish that stopped half-way leaves the first original
            os.link(path, kept)
        os.replace(tmp, path)
        _fsync_dir(folder)
        _write_ok(path)
        _fsync_dir(folder)
        return cut
    finally:
        tmp.unlink(missing_ok=True)
        os.close(lock)


def _fsync_dir(path: Path) -> None:
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _write_synced(path: Path, data: bytes) -> None:
    """A new file whose bytes reach the disk before anything depends on it (the folder entry is synced apart)."""
    with open(path, "xb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


LOCK_NAME = ".survey.lock"


def _lock_folder(folder: Path) -> int:
    """The survey folder's lock, held by the one bridge recording into it until its close (a second bridge on the same
    folder is refused before it touches anything -- Codex code re-review P1: it would take a running supplement for one
    never started and delete it). The process's end releases it."""
    fd = os.open(folder / LOCK_NAME, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise ValueError(f"{folder.name} is being recorded by another bridge") from None
    return fd


def _field(d: dict, key: tuple):
    for k in key:
        d = d.get(k) if isinstance(d, dict) else None
    return d


def _never_started(path: Path) -> bool:
    """A record the operator never started (no ``survey_start`` row): it holds no survey and may be replaced."""
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                try:
                    if json.loads(line).get("t") == "survey_start":
                        return False
                except (ValueError, AttributeError):
                    continue
    except OSError:
        return False
    return True


class SurveyRecorder:
    def __init__(self, path: Path, writer: RecordWriter, *, state_row, sock=None, sock_path=None,
                 clock=time.monotonic_ns, mark_ids: tuple = ()) -> None:
        self.folder, self.path = path.parent, path
        self.w, self.state_row, self.clock = writer, state_row, clock
        self.state = "ready"
        self.marks = 0
        self.mark_ids = tuple(mark_ids)  # the site record's marks, each pressed once by name; () for a supplement
        self.marked: list = []
        self.scans = 0
        self._lock = threading.Lock()
        self._sock, self._sock_path = sock, sock_path
        self._stop = threading.Event()
        self._rx = None
        self._closer = None
        self._closed = threading.Event()
        self._tail_done = threading.Event()  # set: no more after-end STATEs (one was measured after the end, or cap)
        self._end_ns: int | None = None
        self._after_end = 0
        self._measured_after_end = False
        self.rx_error: str | None = None  # the scan receiver's end by a socket error: the record misses scans
        self._folder_lock: int | None = None  # the folder's lock (set by open / open_supplement), released by close
        self.close_result: dict | None = None
        if sock is not None:
            self._rx = threading.Thread(target=self._receive, name="survey-scans", daemon=True)
            self._rx.start()

    @classmethod
    def open(cls, root, name: str, *, site_record, header: dict, state_row, scan_socket=None,
             clock=time.monotonic_ns) -> SurveyRecorder:
        """The next free ``<name>_s<n>`` under ``root`` (made here, never reused), the site record copied into it, the
        record opened new and its header queued, and -- with ``scan_socket`` -- the survey socket bound."""
        if not isinstance(name, str) or NAME.fullmatch(name) is None:
            raise ValueError(f"the survey name {name!r} is not a plain folder name")
        root = Path(root)
        if not root.is_dir():
            raise ValueError(f"the bundle root {root} is not a folder")
        site_bytes = Path(site_record).read_bytes()  # read once: the copy and the hash are these bytes
        from forklift_core.live.site_record import load_site_record

        # the presses name these marks (Codex C2c review 1 P2): a site record that does not load starts no survey
        mark_ids = tuple(m.id for m in load_site_record(site_record, site_bytes).marks)
        n = 1
        while True:
            folder = root / f"{name}_s{n}"
            try:
                folder.mkdir()
                break
            except FileExistsError:
                n += 1
        lock = _lock_folder(folder)
        try:
            # the site record's bytes, the folder's own entry and the folder in the root reach the disk now: a power
            # cut after the end must not lose what the build and a supplement read (Codex code review P1)
            _write_synced(folder / "site_record.yaml", site_bytes)
            _fsync_dir(folder)
            _fsync_dir(root)
            survey = {"name": name, "drive": n, "site_record_sha256": hashlib.sha256(site_bytes).hexdigest()}
            rec = cls._start(folder / "survey.jsonl", survey, header, state_row, scan_socket, clock, mark_ids)
        except BaseException:
            if not (folder / "survey.jsonl").exists():  # nothing was recorded: the folder goes again
                (folder / "site_record.yaml").unlink(missing_ok=True)
                (folder / LOCK_NAME).unlink(missing_ok=True)
                folder.rmdir()
            os.close(lock)
            raise
        rec._folder_lock = lock
        return rec

    @classmethod
    def open_supplement(cls, folder, *, site_record, header: dict, state_row, scan_socket=None,
                        clock=time.monotonic_ns) -> SurveyRecorder:
        """A supplement drive's record in an existing survey folder (plan 2.3-6): ``survey_sup1.jsonl``, refused when
        one exists already, unless the site record's bytes are the folder's own copy, and unless ``header``'s
        ``host_boot_id`` is the main record's."""
        folder = Path(folder)
        m = re.fullmatch(r"(.+)_s([1-9][0-9]*)", folder.name)
        if m is None or not (folder / "survey.jsonl").is_file() or not (folder / "site_record.yaml").is_file():
            raise ValueError(f"{folder} is not a survey folder (<name>_s<n> with survey.jsonl and site_record.yaml)")
        lock = _lock_folder(folder)  # first: nothing below is judged or removed while another bridge records here
        try:
            rec = cls._open_supplement(folder, m, site_record=site_record, header=header, state_row=state_row,
                                       scan_socket=scan_socket, clock=clock)
        except BaseException:
            os.close(lock)
            raise
        rec._folder_lock = lock
        return rec

    @classmethod
    def _open_supplement(cls, folder: Path, m, *, site_record, header, state_row, scan_socket, clock):
        site_bytes = Path(site_record).read_bytes()
        if site_bytes != (folder / "site_record.yaml").read_bytes():
            raise ValueError(f"the site record {site_record} is not the one {folder.name} was surveyed with")
        sup = folder / "survey_sup1.jsonl"
        if sup.exists():
            if not _never_started(sup):
                raise ValueError(f"{folder.name} has its supplement already: one only, else survey again from the start")
            # a supplement whose bridge stopped before [survey start] (the device busy, a crash) holds no drive: it
            # does not use the one supplement up (Codex code review P2)
            Path(str(sup) + ".ok").unlink(missing_ok=True)
            sup.unlink()
        main = _clean_record(folder / "survey.jsonl")  # one read: what the .ok names is what is checked below
        if main is None:
            raise ValueError(f"{folder.name}'s main record did not end cleanly (survey_end, a footer with no drop or "
                             "failed write, its .ok): survey again from the start")
        main_head, main_foot = main
        if main_foot.get("measured_after_end") is not True:
            raise ValueError(f"{folder.name}'s main record has no STATE measured after [survey end]: its end still "
                             "cannot be judged, so no supplement can join it -- survey again from the start")
        if (main_head.get("survey") or {}).get("site_record_sha256") != hashlib.sha256(site_bytes).hexdigest():
            # the folder's copy edited after the main drive: compared with what the main record was made with, not
            # with itself (Codex code re-review P2)
            raise ValueError(f"the site record is not the one {folder.name}'s main record was made with")
        if main_head.get("host_boot_id") is None or main_head.get("host_boot_id") != header.get("host_boot_id"):
            raise ValueError(f"{folder.name} was surveyed on another boot of this host: its stamps do not continue")
        for what, key in (("lidar file", ("lidar", "sha256")), ("chassis URDF", ("chassis_urdf", "sha256")),
                          ("vehicle calibration", ("config", "vehicle", "calibration_id"))):
            # the registration takes both records only with the same settings: a supplement on changed ones would use
            # the one supplement up on records that can never be registered together (Codex code re-review 3 P2)
            if _field(main_head, key) != _field(header, key):
                raise ValueError(f"the {what} is not the one {folder.name}'s main record was made with: put it back, "
                                 "or survey again from the start")
        k = 1
        survey = {"name": m.group(1), "drive": int(m.group(2)), "supplement": k,
                  "site_record_sha256": hashlib.sha256(site_bytes).hexdigest()}
        return cls._start(folder / f"survey_sup{k}.jsonl", survey, header, state_row, scan_socket, clock, ())

    @classmethod
    def _start(cls, path: Path, survey: dict, header: dict, state_row, scan_socket, clock, mark_ids: tuple):
        sock = None
        if scan_socket is not None:  # bound first: a socket that cannot be bound leaves no record (nor uses a supplement)
            from forklift_core.sensors.scan_feed import bind_socket

            sock = bind_socket(scan_socket)
        try:
            sink = open(path, "x", encoding="utf-8")  # noqa: SIM115 -- the writer thread owns it
        except BaseException:
            if sock is not None:
                sock.close()  # its own name only: a newer receiver's name is never removed (④a Task 1)
            raise
        writer = None
        try:  # the writer or the scan thread failing to start gives the record and the receiver back (Codex ④a impl r1)
            writer = RecordWriter(sink, max_rows=MAX_ROWS, fsync=True, sync_every_s=SYNC_EVERY_S)
            writer.put_row({"t": "header", "schema": SCHEMA, **header,
                            "survey": {**survey, "scan_socket": None if scan_socket is None else str(scan_socket)}})
            return cls(path, writer, state_row=state_row, sock=sock, sock_path=scan_socket, clock=clock,
                       mark_ids=mark_ids)
        except BaseException:
            try:
                if writer is not None:
                    writer.close()
                else:
                    sink.close()
            finally:
                if sock is not None:
                    sock.close()
            raise

    # --- the loop's side: queue puts only ---------------------------------------------------------------------------
    def put_state(self, sample, *, read_ns, conn, delay_bound_s) -> None:
        after = self.state == "ending"
        if self.state == "ended" or (after and self._tail_done.is_set()):
            return

        def row(sample=sample, read_ns=read_ns, conn=conn, d=delay_bound_s, after=after):
            r = self.state_row(sample)
            if read_ns is not None:
                r["read_ns"] = read_ns
            r["conn"] = conn
            r["delay_bound_s"] = d
            if after:
                r["after_end"] = True  # for the end-still check only (plan 2.2-4)
            return r

        if not after:
            self.w.put_lazy(row)
            return
        with self._lock:  # the closer sets _tail_done under the lock: no row is offered once the writer closes
            if self._tail_done.is_set():
                return
            self.w.put_lazy(row)
            self._after_end += 1
            if delay_bound_s is not None and int(sample.host_ns) - float(delay_bound_s) * 1e9 > self._end_ns:
                self._measured_after_end = True
                self._tail_done.set()

    def request(self, kind: str, now_ns: int, mark=None) -> tuple:
        """``(None, fields)`` when done, ``(reason, fields)`` refused; ``fields`` carries ``view()``. ``mark``: the
        site record's mark a ``survey_mark`` names."""
        with self._lock:
            why = self._request(kind, int(now_ns), mark)
        return why, {"survey": self.view()}

    def _request(self, kind: str, now_ns: int, mark=None) -> str | None:
        if kind not in KINDS:
            return "invalid"
        if self.state in ("ending", "ended"):
            return "survey_ended"
        if kind == "survey_start":
            if self.state == "started":
                return "survey_started"
            self.state = "started"
            self.w.put_row({"t": "survey_start", "host_ns": now_ns})
            return None
        if self.state != "started":
            return "survey_not_started"
        if kind == "survey_mark":
            if not self.mark_ids:
                return "survey_no_marks"  # a supplement: the site check is the main drive's
            if self.marks >= len(self.mark_ids):
                return "survey_marks_full"
            if not isinstance(mark, str) or mark not in self.mark_ids:
                return "survey_mark_unknown"
            if mark in self.marked:
                return "survey_mark_repeated"
            self.marks += 1
            self.marked.append(mark)
            self.w.put_row({"t": "survey_mark", "index": self.marks, "id": mark, "host_ns": now_ns})
            return None
        self.w.put_row({"t": "survey_end", "host_ns": now_ns})
        self._end_ns = now_ns
        self.state = "ending"
        self._closer = threading.Thread(target=self._end, args=(now_ns,), name="survey-close", daemon=True)
        self._closer.start()
        return None

    def view(self) -> dict:
        return {"state": self.state, "folder": self.folder.name, "file": self.path.name, "marks": self.marks,
                "marked": list(self.marked), "mark_ids": list(self.mark_ids),  # the console card's buttons
                "scans": self.scans, "scan_rx_error": self.rx_error,
                "dropped": self.w.dropped, "write_errors": self.w.write_errors, "record": self.close_result}

    # --- the scan thread ------------------------------------------------------------------------------------------------
    def _receive(self) -> None:
        sock = self._sock
        while not self._stop.is_set():
            try:
                ready, _, _ = select.select([sock], [], [], 0.05)
            except (OSError, ValueError) as exc:  # the socket gone under the receiver
                self.rx_error = f"{type(exc).__name__}: {exc}"
                return
            if not ready:
                continue
            while True:
                try:
                    data = sock.recv(RECV_MAX)
                except (BlockingIOError, InterruptedError):
                    break
                except OSError as exc:
                    # the receiver ends: the record misses every scan after this, so it never closes clean (Codex code
                    # review P1); the console shows it at once (view)
                    self.rx_error = f"{type(exc).__name__}: {exc}"
                    return
                ns = self.clock()
                with self._lock:  # the end's row and state change are under the same lock: no scan after survey_end
                    if self.state in ("ending", "ended"):
                        continue
                    self.scans += 1
                    self.w.put_lazy(lambda data=data, ns=ns: {"t": "survey_scan", "host_recv_ns": ns,
                                                              "frame": base64.b64encode(data).decode("ascii")})

    # --- the end ----------------------------------------------------------------------------------------------------
    def _end(self, now_ns: int) -> None:
        self._tail_done.wait(END_TAIL_S)
        with self._lock:
            self._tail_done.set()
        self._close(now_ns, True)

    def _close(self, now_ns: int, ended: bool) -> None:
        self._stop.set()
        if self._rx is not None:
            self._rx.join(1.0)
        if self._sock is not None:
            self._sock.close()  # removes its own name only, then releases the receiver's lock (④a Task 1)
        foot = {"ended": ended, "end_ns": now_ns, "scans": self.scans, "marks": self.marks,
                "scan_rx_error": self.rx_error}
        if ended:
            foot["after_end_states"] = self._after_end
            foot["measured_after_end"] = self._measured_after_end  # false: the build cannot judge the end still
        self.close_result = self.w.close(foot, timeout_s=30.0)
        r = self.close_result
        complete = (ended and r["finished"] and r["unwritten"] == 0 and r["dropped"] == 0 and r["write_errors"] == 0
                    and self.rx_error is None)
        try:
            _fsync_dir(self.folder)
        except OSError:
            complete = False
            self.close_result = {**self.close_result, "dir_fsync": False}
        if complete:
            try:
                _write_ok(self.path)  # the completion: the record and its folder entry reached the disk before it
            except OSError:
                complete = False
                self.close_result = {**self.close_result, "ok_written": False}
            else:
                try:  # the marker's own folder entry: a failure here is reported, not a withdrawal (round 17)
                    _fsync_dir(self.folder)
                except OSError:
                    self.close_result = {**self.close_result, "ok_durable": False}
        self.close_result = {**self.close_result, "complete": complete}
        self.state = "ended"
        self._closed.set()

    def wait_closed(self, timeout_s: float) -> dict:
        self._closed.wait(timeout_s)
        return self.view()

    def close(self, now_ns: int) -> dict:
        """The bridge's exit: an unfinished survey is closed without an end (``ended`` false); a running close is
        waited for."""
        with self._lock:
            never = self.state == "ready"
            if self.state in ("ready", "started"):
                self.state = "ending"
                self._tail_done.set()
                self._closer = threading.Thread(target=self._close, args=(int(now_ns), False), daemon=True)
                self._closer.start()
        view = self.wait_closed(35.0)
        if never and self._closed.is_set():
            self._discard()
            view = {**view, "discarded": True}
        if self._folder_lock is not None:
            os.close(self._folder_lock)  # the folder is free for the next drive (after the discard: Codex re-review P1)
            self._folder_lock = None
        return view

    def _discard(self) -> None:
        """A record never started holds no survey: it goes, and a main drive's folder with it (its number is not
        reused by ``open``'s mkdir, which only skips folders that exist -- so the next drive may take it again)."""
        Path(str(self.path) + ".ok").unlink(missing_ok=True)
        self.path.unlink(missing_ok=True)
        if self.path.name == "survey.jsonl":
            (self.folder / "site_record.yaml").unlink(missing_ok=True)
            (self.folder / LOCK_NAME).unlink(missing_ok=True)
            try:
                self.folder.rmdir()
            except OSError:
                pass


def _main_record(path: Path) -> tuple:
    """``(header, last row, survey_end seen, sha256, buttons)`` of a survey record, all from one read (in lines: a
    survey is about 150 MB); ``buttons`` every ``host_ns`` of ``survey_start`` / ``survey_end`` rows. A torn line leaves
    the hash whole and the record not clean (no last row, no end)."""
    head, last, ended, torn, buttons = {}, {}, False, False, {}
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for i, raw in enumerate(f):
            h.update(raw)
            if torn or not raw.strip():
                continue
            try:
                row = json.loads(raw)
            except ValueError:
                torn = True
                continue
            if not isinstance(row, dict):
                torn = True
                continue
            if i == 0:
                head = row
            ended = ended or row.get("t") == "survey_end"
            if row.get("t") in ("survey_start", "survey_end"):
                buttons.setdefault(row["t"], []).append(row.get("host_ns"))
            last = row
    return (head, {}, False, h.hexdigest(), {}) if torn else (head, last, ended, h.hexdigest(), buttons)
