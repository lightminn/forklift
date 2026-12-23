"""A survey build as the console hub runs it (tests/unit/tools/test_console_hub_survey.py): ``all FOLDER --site-layout
L``, progress on stderr, the result line last on stdout. Behaviour from FAKE_BUILD (comma separated):
  ok        build b1 written (report, final report, bundle -- tests/unit/survey/drive_map_fixture.py), exit 5 (warnings
            only: the hub must judge by the report, not the code)
  no_map    no report, the line's reason ``mapping_failed``, exit 1
  refused   a report whose reasons refuse (``input_changed``) with the bundle written, exit 2
  env       the environment's stop, exit 3, no report; ``env_once``: the first time only
  sleep     sleeps 120 s first (a build still running)
The argv and VENV_PY go to FAKE_BUILD_LOG when set."""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "survey"))
import drive_map_fixture as fx  # noqa: E402


def main() -> int:
    opts = [o for o in os.environ.get("FAKE_BUILD", "ok").split(",") if o]
    if os.environ.get("FAKE_BUILD_LOG"):
        Path(os.environ["FAKE_BUILD_LOG"]).write_text(json.dumps({"argv": sys.argv[1:],
                                                                  "venv_py": os.environ.get("VENV_PY")}))
    assert sys.argv[1] == "all" and sys.argv[3] == "--site-layout", sys.argv
    folder = Path(sys.argv[2])
    print("first mapping", file=sys.stderr, flush=True)
    if "sleep" in opts:
        time.sleep(120)
    print("final mapping", file=sys.stderr, flush=True)
    if "env" in opts or ("env_once" in opts and not (folder / "env_seen").exists()):
        (folder / "env_seen").write_text("x" + ((folder / "env_seen").read_text() if (folder / "env_seen").exists() else ""))
        print(json.dumps({"ok": False, "reason": "l4_bridge_not_started", "report": None, "build": None}))
        return 3
    if "no_map" in opts:
        (folder / "b1").mkdir()
        print(json.dumps({"ok": False, "reason": "mapping_failed", "report": None, "build": str(folder / "b1")}))
        return 1
    rep = fx.report(ok=False, reasons=["input_changed"]) if "refused" in opts else None
    fx.make_build(folder.parent, folder.name, rep=rep)
    print(json.dumps({"ok": rep is None, "reason": None, "report": str(folder / "site_survey_b1.json"),
                      "build": str(folder / "b1")}))
    return 2 if rep is not None else 5


if __name__ == "__main__":
    sys.exit(main())
