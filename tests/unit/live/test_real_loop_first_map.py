"""The operating start's first obstacle map (mock day 2026-12-17): nothing starts before it, a late one is no latch, and
one that never comes ends with its own reason."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_layer import FIRST_MAP_MAX_S

from real_loop_rig import PALLET, Rig, asm


def rig():
    r = Rig(frames=True, operator="confirm_all", real_layer=True)
    w = r.layer.worker
    submit = w.submit

    def slow_with_a_scan(job, fn):  # an empty grid's result comes at once, the first with a scan takes its time
        if job["newest_scan_s"] is None:
            w.done.append((job, fn(job)))
        else:
            submit(job, fn)

    w.held, w.submit = True, slow_with_a_scan
    r.start()
    return r


@pytest.mark.parametrize("late_s", [0.5, 1.5, 2.5])
def test_no_mission_starts_before_the_first_map_and_a_late_one_is_no_latch(late_s):
    r = rig()
    rev = asm.register_pallet(r.core, next(iter(r.core.targets.pallets)), PALLET)
    for k in range(int(late_s / 0.02)):
        r.tick()
        assert r.permit.state == ra.OFF, (k, r.loop.records[-1])
        if k % 10 == 5:
            r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=rev)
            r.tick()
            assert r.core.commands.status != "running" and r.permit.state == ra.OFF, k
    r.layer.worker.held = False
    r.layer.worker.step()
    r.tick(20)
    assert r.permit.state == ra.OFF and r.layer.ok(r.loop._t(r.now))  # noqa: SLF001
    r.submit()
    for _ in range(400):
        r.tick()
        if r.permit.state == ra.DRIVING:
            break
    assert r.permit.state == ra.DRIVING, (r.permit.state, r.core.commands.end_reason, r.loop.records[-1])


def test_a_first_map_that_never_comes_latches_with_its_reason():
    r = rig()
    why = None
    for _ in range(int((FIRST_MAP_MAX_S + 1.0) / 0.02)):
        rec = r.tick()
        if r.permit.state == ra.LATCHED:
            why = rec.reason
            break
    assert why == "layer_first_map_missing"
