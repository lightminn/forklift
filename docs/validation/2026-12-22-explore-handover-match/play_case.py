# VARIANT(now|new) HALL(site|wide|repeat) SEED : the hand drive T -> M1 -> M2 -> M3 with the odometry's drift, then the survey
import json, math, random, sys, time, collections
sys.path[:0] = ['src', 'tools', 'tests/unit/tools', 'tests/unit/survey']
import numpy as np, pytest
import test_probe_explore_scenario as t
import forklift_core.survey.standing_match as sm
variant, hall, seed = sys.argv[1], sys.argv[2], int(sys.argv[3])
r = random.Random(seed); far = 4.0 if hall == 'site' else 6.0
if hall == 'site':
    Z0, Z = t.explore_scenes.ROOM_SITE, t.explore_scenes.ZONE_SITE
    x = r.uniform(5.2, 6.4); y = r.uniform(0.5, 3.0); boxes = [(x, x + .4, 3 - r.uniform(1.2, 2.2), 3.0), (y, y + 1, -3.0, -3 + r.uniform(.6, 1.2))]
elif hall == 'wide':
    Z0 = Z = (-1.5, 13.0, -6.0, 6.0); boxes = []
    for cx, cy in ((3.0, -3.2), (4.5, 3.2), (9.0, -2.4), (9.5, 3.0), (1.5, 3.5)):
        x, y = cx + r.uniform(-.8, .8), cy + r.uniform(-.8, .8); boxes.append((x, x + r.uniform(.4, 1.2), y, y + r.uniform(.4, 1.2)))
elif hall == 'teeth':  # a plain wall on one side, thin teeth 0.4-0.8 m apart along the other: every tooth looks like the next
    Z0 = Z = (-1.5, 16.5, -5.0, 2.6); gap, at = r.uniform(.4, .8), r.uniform(0, .4); boxes = [(a, a + .05, 2.0, 2.6) for a in np.arange(-1.4 + at, 16.4, gap)]
else:  # teeth every 1.5 m on both sides of a long hall, one odd thing in it
    Z0 = Z = (-1.5, 16.5, -2.6, 2.6); boxes = [(a, a + .4, s0, s1) for a in np.arange(-.75, 16, 1.5) for s0, s1 in ((-2.6, -1.9), (1.9, 2.6))]
    if r.random() < .5: x = r.uniform(3, 10); boxes.append((x, x + r.uniform(.3, .8), 1.4, 1.9))
t.explore_scenes.ROOM_SITE, t.explore_scenes.ZONE_SITE = Z0, Z
kd, kr = r.gauss(0, .025), math.radians(r.gauss(0, .25))  # the odometry's drift per metre: across, and turned
script, od = [(1.0, 'start')], 0.0
for i, f in enumerate((1/3, 2/3, 1.0)):
    q = (far * f + r.uniform(-.2, .2), r.uniform(-.2, .2), math.radians(r.uniform(-8, 8)))
    e = q[0]; o = (q[0] * (1 + r.gauss(0, .015)), q[1] + kd * e + .5 * kr * e * e, q[2] + kr * e)
    script.append((5.0 + 5 * i, 'm3', *q, *o))
script += [(20.0, 'marks'), (22.0, 'release')]
err = (r.gauss(0, .46), r.gauss(0, .46)); short = (r.uniform(1.1, 5.4), r.uniform(1.1, 5.4))
who, st = [], []
class V(t.LooseVehicle):
    def __init__(self, *a, **k): who.append(self); super().__init__(*a, **k)
_M = sm.StandingMatcher
class M(_M):
    def __init__(self, fp, mount, config=None): super().__init__(fp, mount, sm.StandingMatchConfig() if variant == 'now' else sm.StandingMatchConfig(range_max_m=14.0) if variant == 'back' else config)
    def look(self, *a, **k):
        res = super().look(*a, **k)
        if variant == 'back' and res.status == 'refused':
            keep, self.cfg = self.cfg, sm.StandingMatchConfig()
            again = super().look(*a, **k); self.cfg = keep
            res = again if again.status != 'refused' else res
        tr = who[0].true if who else (0, 0, 0)
        st.append((res.status if res.status != 'refused' else res.reason, round(math.dist(res.rear[:2], tr[:2]), 3), round(abs(math.degrees(math.remainder(res.rear[2] - tr[2], 2 * math.pi))), 2), res.stats.get('inlier_fraction'), bool(who and 'explore' in who[0].report and 'handover_site' in who[0].report['explore'])))
        return res
sm.StandingMatcher = M
if variant != 'new': t.lcp.HAND_LOOK_TRIES = 0
mp = pytest.MonkeyPatch(); mp.setattr(t.decide_apart, 'DecideApart', t.InlineApart)
t0 = time.time(); room, v = t._handoff(mp, script, boxes=boxes, explore_pose='match', vehicle=V, table=True, err_deg=err, short_deg=short, zone=Z, path_m=30.0)
rep = v.report['explore']; ac = [s for s in st if s[0] == 'accepted']
print('CASE ' + json.dumps(dict(mode=f'{hall}-{variant}', seed=seed, end=rep['end'], touched=bool(room.overlaps(v.path[1:])), home=round(math.dist(v.true[:2], (0, 0)), 3), why=collections.Counter(s[0] for s in st),
    hand=[s[0] for s in st if not s[4]], acc_err=max((s[1] for s in ac), default=None), acc_yaw=max((s[2] for s in ac), default=None), wrong=sum(s[1] > .15 or s[2] > 1.5 for s in ac), min_share=min((s[3] for s in ac), default=None), s=round(time.time() - t0)), default=str))
