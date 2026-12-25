#!/usr/bin/env python3
"""Hardware day: a stage's program started before its turn (pallet_round.py): Python, the imports and the settings all the stages share,
most of the 0.9 s it takes on the truck's computer, are over by the time the stage before it ends. Until it is told what to run it opens no connection, no
camera and no file of the round, and it ends by itself when the round that started it is gone.

  ahead.py FD REPO      FD: the pipe it is told on, one line of JSON: the script and its arguments

The script is then run as ``python SCRIPT ...`` runs it, in a process used once: only modules that a script does not find changed by
another one are imported here (insert_run.py sets drive_run.py's speeds, so it is not)."""
import contextlib
import json
import os
import runpy
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def shared(repo):
    """What cannot be imported or read now is the script's own to do, and to say."""
    was = list(sys.path)
    with contextlib.suppress(Exception):
        import drive_run  # noqa: F401
    with contextlib.suppress(Exception):
        import pallet_look as pl

        read, at = pl.setup(Path(repo)), Path(repo)  # the spec, the camera's place and the recognition's settings: the same all round
        again, pl.setup = pl.setup, lambda repo=pl.REPO: read if Path(repo) == at else again(repo)
        import forklift_core.plant.lift_timed  # noqa: F401
        import forklift_core.plant.real_vehicle  # noqa: F401
        import forklift_core.survey.pallet_align  # noqa: F401
    sys.path[:] = was + [p for p in sys.path if p not in was]


def main():
    import own_cores

    own_cores.keep_off()
    shared(sys.argv[2])
    with os.fdopen(int(sys.argv[1]), encoding="utf-8") as told:
        line = told.readline()
    if not line.endswith("\n"):
        return  # the round ended, or was killed, without a stage for it
    sys.argv = json.loads(line)
    with contextlib.suppress(OSError):  # ps and top tell which stage it is: its command line stays this file's
        Path("/proc/self/comm").write_text(Path(sys.argv[0]).name)
    runpy.run_path(sys.argv[0], run_name="__main__")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:  # Ctrl+C at the terminal reaches it too
        sys.exit(130)
