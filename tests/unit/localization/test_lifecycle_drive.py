"""Bringing a lifecycle node to a state over its own services (no ``ros2`` CLI process: on the Jetson three of them
took the whole 20 s of a start, 2026-12-22)."""

from __future__ import annotations

from types import SimpleNamespace as NS

import pytest

from forklift_core.localization import lifecycle_drive as ld


class Node:
    """The node's two services on a fake clock: ``change`` moves the state after ``takes_s`` and answers, unless
    ``mute`` (its answer lost); ``get`` answers at once, but not while a change runs (one thread there)."""

    def __init__(self, *, takes_s=0.3, mute=False, refuses=False, state=ld.UNCONFIGURED):
        self.now, self.state, self.takes_s, self.mute, self.refuses = 0.0, state, takes_s, mute, refuses
        self.changes, self.busy_until, self.target = [], 0.0, None

    def clock(self):
        return self.now

    def sleep(self, s):
        self.now += s
        if self.target is not None and self.now >= self.busy_until:
            self.state, self.target = self.target, None

    def change(self, transition):
        self.changes.append(transition)
        self.busy_until = self.now + self.takes_s
        if not self.refuses:
            self.target = ld.GOAL[transition]
        end = self.busy_until
        return NS(done=lambda: not self.mute and self.now >= end, result=lambda: NS(success=not self.refuses))

    def get(self):
        asked = max(self.now, self.busy_until if self.target is not None else 0.0)
        return NS(done=lambda: self.now >= asked,
                  result=lambda: NS(current_state=NS(id=self.state, label=str(self.state))))

    def reach(self, transition, **kw):
        kw = {"cancelled": lambda: False, "limit_s": 20.0, **kw}
        return ld.reach(self.change, self.get, transition, clock=self.clock, sleep=self.sleep, **kw)


def test_configure_then_activate_take_only_what_the_node_takes():
    n = Node()
    assert n.reach("configure") == (True, "configured") and n.reach("activate") == (True, "activated")
    assert n.changes == ["configure", "activate"] and n.state == ld.ACTIVE and n.now < 0.8


def test_a_lost_answer_is_read_from_the_state_and_the_change_is_asked_once():
    n = Node(mute=True)
    ok, text = n.reach("configure")
    assert ok and "answer lost" in text and n.changes == ["configure"] and n.now < 3.0


def test_a_slow_change_is_waited_for():
    # reading a large map: no second configure, no early end
    n = Node(takes_s=12.0)
    assert n.reach("configure") == (True, "configured") and n.changes == ["configure"]


def test_a_refused_change_says_so():
    ok, text = Node(refuses=True).reach("configure")
    assert not ok and "refused" in text


def test_no_answer_ends_at_the_limit():
    n = Node(takes_s=100.0)
    ok, text = n.reach("configure", limit_s=20.0)
    assert not ok and "no answer in 20" in text and n.now == pytest.approx(20.0, abs=0.1)


def test_a_cancel_ends_the_wait_and_a_change_not_yet_asked_is_not():
    n = Node(takes_s=5.0)
    assert n.reach("configure", cancelled=lambda: n.now >= 1.0) == (None, "cancelled") and n.now < 1.1
    n = Node()
    n.change = lambda transition: None  # the caller's own check under its lock: the stop came first
    assert n.reach("configure") == (None, "cancelled")


def test_a_lost_state_answer_is_asked_again():
    n, asked = Node(mute=True), []
    get = n.get
    lost = NS(done=lambda: False, result=lambda: None)
    n.get = lambda: asked.append(n.now) or (lost if len(asked) < 3 else get())
    ok, _ = n.reach("configure")
    assert ok and len(asked) == 3 and n.changes == ["configure"] and n.now < 5.0


def test_a_state_ask_that_raises_leaves_the_change_alone():
    n = Node(takes_s=2.5)

    def get():
        raise RuntimeError("failed to send request")

    n.get = get
    assert n.reach("configure") == (True, "configured") and n.changes == ["configure"]


def test_a_state_answer_slower_than_the_asking_still_counts():
    # Codex: the change's answer lost, every state answer 1.2 s late
    n = Node(mute=True)

    def get():
        at = n.now + 1.2
        return NS(done=lambda: n.now >= at, result=lambda: NS(current_state=NS(id=n.state)))

    n.get = get
    ok, _ = n.reach("configure")
    assert ok and n.changes == ["configure"] and n.now < 3.0
