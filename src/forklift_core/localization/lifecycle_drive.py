"""One lifecycle transition of a node over its own services, for a caller whose executor spins elsewhere.

The real SLAM bridge asked with the ``ros2 lifecycle`` CLI before: a new process that starts Python, joins the graph and
looks for the node, three times a start. That took 11 s of the start's 20 s on ws1 and all of it on the Jetson
(2026-12-22, "Node not found" at the end); the node itself takes a fraction of a second. No ROS import here: the caller
gives the two calls, each returning a future (``done()``, ``result()``).
"""

from __future__ import annotations

import time

UNCONFIGURED, INACTIVE, ACTIVE = 1, 2, 3  # lifecycle_msgs/State PRIMARY_STATE_*
TRANSITIONS = {"configure": 1, "activate": 3}  # lifecycle_msgs/Transition TRANSITION_*
GOAL = {"configure": INACTIVE, "activate": ACTIVE}
DONE = {"configure": "configured", "activate": "activated"}
STATE_ASK_S = 1.0  # a change unanswered this long: its state is asked too, and again this often (a late answer counts)
POLL_S = 0.01


def reach(ask_change, ask_state, transition: str, *, cancelled, limit_s: float, clock=time.monotonic,
          sleep=time.sleep) -> tuple[bool | None, str]:
    """Ask ``transition`` once and wait for it: ``(True, text)`` done, ``(False, why)`` refused or no answer within
    ``limit_s``, ``(None, "cancelled")``. ``ask_change(transition)`` returns None when the stop came before it."""
    t0 = clock()
    change = ask_change(transition)
    if change is None:
        return None, "cancelled"
    states, asked = [], t0
    while True:
        if cancelled():
            return None, "cancelled"
        now = clock()
        if change.done():
            if change.result().success:
                return True, DONE[transition]
            return False, f"{transition} refused by the node"
        for state in [s for s in states if s.done()]:
            states.remove(state)
            if state.result().current_state.id == GOAL[transition]:
                return True, f"{DONE[transition]} (its answer lost, read from the state)"
        if now - t0 >= limit_s:
            return False, f"no answer in {limit_s:g} s"
        if now - asked >= STATE_ASK_S:
            asked = now
            try:
                states.append(ask_state())
            except Exception:  # noqa: BLE001, S110 -- only a second look: the change's own answer still counts
                pass
        sleep(POLL_S)
