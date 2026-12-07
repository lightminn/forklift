"""Frame reads the read-pool tests hand to spawned children (importable by name: spawn passes ``sys.path``)."""
from __future__ import annotations

import os
import signal
import time


def read(scene, spec, *, stage, b_openings_through=None, params=None):
    """``scene``: a value echoed back, or an instruction: ``("bad",)`` raises, ``("stop",)`` stops the child,
    ``("die",)`` ends it, ``("sleep", s, value)`` waits ``s`` seconds first."""
    if isinstance(scene, tuple):
        what = scene[0]
        if what == "bad":
            raise ValueError("bad frame")
        if what == "stop":
            os.kill(os.getpid(), signal.SIGSTOP)
        if what == "die":
            os._exit(3)
        if what == "sleep":
            time.sleep(scene[1])
            scene = scene[2]
    return {"scene": scene, "spec": spec, "stage": stage, "through": b_openings_through, "params": params,
            "pid": os.getpid()}


def same_as_parent(scene, spec, *, stage, b_openings_through=None, params=None):
    """No PID: the parent's own call gives the same dict."""
    out = read(scene, spec, stage=stage, b_openings_through=b_openings_through, params=params)
    out.pop("pid")
    return out
