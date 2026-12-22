# python play_case.py MODE(rigid|before|after) SEED : one survey by the real probe on the fake truck
import json, math, random, sys, time
sys.path[:0] = ['src', 'tools', 'tests/unit/tools', 'tests/unit/survey']
import numpy as np, pytest
import test_probe_explore_scenario as t
from room_sim import Room
mode, seed = sys.argv[1], int(sys.argv[2])
r = random.Random(seed)
# the handover room with its two blocks moved and a third in half of the rooms, kept off the driven part (x 0-4.5, y 0)
b1x, b1h = r.uniform(5.2, 6.4), r.uniform(1.2, 2.2); b2x, b2h = r.uniform(0.5, 3.0), r.uniform(0.6, 1.2)
boxes = [(b1x, b1x + 0.4, 3.0 - b1h, 3.0), (b2x, b2x + 1.0, -3.0, -3.0 + b2h)]
if r.random() < 0.5:
    x = r.uniform(5.6, 6.8); boxes.append((x, x + 0.4, -3.0, -3.0 + r.uniform(0.5, 1.3)))
m3 = (r.uniform(3.2, 4.2), r.uniform(-0.3, 0.3), math.radians(r.uniform(-12, 12)))
err = (r.gauss(0, 0.46), r.gauss(0, 0.46)); short = (r.uniform(1.1, 5.4), r.uniform(1.1, 5.4))
mp = pytest.MonkeyPatch(); mp.setattr(t.decide_apart, 'DecideApart', t.InlineApart)
script = [(1.0, 'start'), (5.0, 'm3', *m3), (8.0, 'marks'), (10.0, 'release')]
kw = {} if mode == 'rigid' else dict(vehicle=t.LooseVehicle, table=mode == 'after', err_deg=err, short_deg=short)
t0 = time.time(); room, v = t._handoff(mp, script, boxes=boxes, explore_pose='match', **kw)
rep = v.report['explore']; x, y, yaw = v.true; p = np.asarray(v.path)
i0 = 1; d = np.hypot(*np.diff(p[i0:, :2], axis=0).T) if len(p) > 2 else np.zeros(1)
legs = rep['legs']; hit = room.overlaps(v.path); at = None
if hit:
    lo, hi = 1, len(p)
    while lo < hi:
        m = (lo + hi) // 2
        if room.overlaps(v.path[:m + 1]): hi = m
        else: lo = m + 1
    at = [round(float(a), 2) for a in p[min(lo, len(p) - 1)]] + [round(float(d[:lo].sum()), 1)]
print('CASE ' + json.dumps(dict(mode=mode, seed=seed, end=rep['end'], legs=len(legs), leg_ends=[(l['kind'], l.get('end'), l.get('outcome')) for l in legs],
    home_off_m=round(math.hypot(x, y), 3), home_yaw_deg=round(math.degrees(math.remainder(yaw, 2 * math.pi)), 1), path_m=round(float(d.sum()), 1), sim_s=round(v.clock.t),
    touched=bool(hit), at=at, warnings=sorted({w['warning'] for w in rep['warnings']}), planner_k=rep.get('planner_curvature_inv_m'),
    coverage=rep.get('coverage'), err=[round(e, 2) for e in err], short=[round(e, 1) for e in short], push=[l.get('steer_push_top_deg') for l in legs], looks=len(rep['looks']), s=round(time.time() - t0)), default=str))
