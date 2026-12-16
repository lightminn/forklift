"""TEST ONLY: ``tools/real_survey_register.py`` on the mock day's survey. The tool refuses a rehearsal's record, and that
stays; this passes over that ONE refusal (lead 2026-12-17), for a record whose header names this very day's model MCU
(its bench, process and start time), and calls the tool's own main. The record keeps its mark, every other refusal
stops the registration, and the registry, the pointer and the bundle stay in the day's folder or nothing starts."""

from __future__ import annotations

import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for p in ("tools", "src"):
    sys.path.insert(0, str(REPO / p))

import fence  # noqa: E402
import real_survey_register as tool  # noqa: E402

from forklift_core.live import synthetic  # noqa: E402


def main() -> int:
    argv = sys.argv[1:]
    if sum(a.startswith("--reg") for a in argv) != 1 or any(a.startswith("--res") or "=" in a for a in argv):
        print('{"ok": false, "reason": "mock_day: one --registry, given as two words, and no --restore"}')
        return 2
    fence.keep_inside(survey=argv[0], registry=argv[argv.index("--registry") + 1],
                      SLAM_BUNDLE_ROOT=os.environ.get("SLAM_BUNDLE_ROOT"))
    refuse, bench = synthetic.refuse_or_mark, fence.bench()

    def of_this_day(rows, *, allow):
        try:
            return refuse(rows, allow=allow)
        except synthetic.SyntheticRefused as exc:
            if not all((r.get("synthetic") or {}).get("bench") == bench for r in rows if r.get("t") == "header"):
                raise
            fence.waive("real_survey_register.py", "synthetic survey record", str(exc))
            return refuse(rows, allow=True)

    synthetic.refuse_or_mark = of_this_day
    return tool.main(argv)


if __name__ == "__main__":
    sys.exit(main())
