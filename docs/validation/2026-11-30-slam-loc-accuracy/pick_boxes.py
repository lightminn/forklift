"""Box positions for the change arm, second draft (pilot 1: the bridge refused to start with fractions 0.64): the start
scan, cast on the survey grid, keeps its endpoint fraction >= START_MIN with the boxes in; among such sets, the boxes
nearest the mission route (more exposure). Greedy, 0.25 m candidates, the first draft's clearances."""
import json, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, 'src')
from forklift_core.localization.slam_map import Grid

W = sys.argv[1] if len(sys.argv) > 1 else '.'  # a folder holding the ws1 paths test_runs/riibotics/... and artifacts/slam_bundles/...
W = W.rstrip('/') + '/'
B = {'line_m': 'line_m_team_spec_quantized_0ff9e3bdff13', 'random_m': 'random_m_team_spec_quantized_0facac3eea66'}
START_MIN, MAX_BOXES, MIN_BOXES = 0.90, 6, 2
APPROACH_M = 3.5
ANG = -math.pi + 2 * math.pi / 1600 * np.arange(1600)
LASER_X = -0.12  # base_link -> laser; the start pose is the rear axle 0.34 m behind base_link


def cast(grid, lx, ly, yaw):
    d, (ox, oy, _), r = grid.data, grid.origin, grid.resolution_m
    a = yaw + ANG
    out = np.full(1600, np.inf)
    for i, ang in enumerate(a):
        c, s = math.cos(ang), math.sin(ang)
        for t in np.arange(0.2, 12.0, r / 2):
            x, y = lx + c * t, ly + s * t
            col, row = int((x - ox) / r), int((y - oy) / r)
            if not (0 <= row < d.shape[0] and 0 <= col < d.shape[1]):
                break
            if d[row, col] > 50:
                out[i] = t
                break
    return out


def box_hits(lx, ly, yaw, b):
    a = yaw + ANG
    dx, dy = np.cos(a), np.sin(a)
    with np.errstate(divide='ignore', invalid='ignore'):
        tx1 = (b[0] - 0.3 - lx) / dx; tx2 = (b[0] + 0.3 - lx) / dx
        ty1 = (b[1] - 0.3 - ly) / dy; ty2 = (b[1] + 0.3 - ly) / dy
    tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    return np.where((tmax >= tmin) & (tmin > 0.2) & (tmin < 12.0), tmin, np.inf)


def fraction(walls, boxes_t):
    hit_box = boxes_t < walls  # the box is nearer than the wall (or there was no wall)
    valid_after = np.isfinite(np.minimum(walls, boxes_t))
    on_wall = np.isfinite(walls) & ~hit_box
    return on_wall.sum() / max(valid_after.sum(), 1)


def seg_dist(p, a, b):
    a, b, p = map(np.asarray, (a, b, p))
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
    return float(np.linalg.norm(p - (a + t * ab)))


out = {}
for scene, bd in B.items():
    g = Grid.from_npz(Path(W + f'artifacts/slam_bundles/{bd}/grid.npz'))
    d, (ox, oy, _), r = g.data, g.origin, g.resolution_m
    sc = json.load(open(W + f'test_runs/riibotics/scenes_ct1_a770031/{scene}_session.json'))
    sr = sc['start_rear']
    yaw = sr['yaw_rad']
    lx = sr['x_m'] + (0.34 + LASER_X) * math.cos(yaw)
    ly = sr['y_m'] + (0.34 + LASER_X) * math.sin(yaw)
    walls = cast(g, lx, ly, yaw)
    start = (sr['x_m'], sr['y_m'])
    pal = {p['pallet_id']: (p['nominal']['x_m'], p['nominal']['y_m']) for p in sc['pallets']}
    dst = {p['destination_id']: (p['x_m'], p['y_m']) for p in sc['destinations']}
    segs = []
    for pid, did in sc['sequence']:
        segs += [(start, pal[pid]), (pal[pid], dst[did]), (dst[did], start)]
    # the approach corridors (pilot 2: a box beside D-1's approach made the transport goal invalid): from each pallet
    # and destination back along its heading APPROACH_M (the forks enter along the slot's heading)
    heads = {p['pallet_id']: p['nominal']['yaw_rad'] for p in sc['pallets']}
    heads.update({p['destination_id']: p['yaw_rad'] for p in sc['destinations']})
    for key, (x0, y0) in list(pal.items()) + list(dst.items()):
        h = heads[key]
        segs.append(((x0, y0), (x0 - APPROACH_M * math.cos(h), y0 - APPROACH_M * math.sin(h))))
    pts = [start] + list(pal.values()) + list(dst.values())
    wp = [tuple(w[:2]) for p in sc['pallets'] for w in p['observation_waypoints']]

    def free_clear(x, y, clear=0.6):
        c0, c1 = int((x - clear - ox) / r), int((x + clear - ox) / r)
        r0, r1 = int((y - clear - oy) / r), int((y + clear - oy) / r)
        if r0 < 0 or c0 < 0 or r1 >= d.shape[0] or c1 >= d.shape[1]:
            return False
        return bool((d[r0:r1 + 1, c0:c1 + 1] == 0).all())

    cands = []
    for x in np.arange(-6, 5.0, 0.25):
        for y in np.arange(-11, 8, 0.25):
            if not free_clear(x, y):
                continue
            dr = min(seg_dist((x, y), a, b2) for a, b2 in segs)
            dp = min(math.dist((x, y), p) for p in pts + wp)
            dm = min((math.dist((x, y), (q['rectangle']['x_m'], q['rectangle']['y_m'])) for q in sc['static_props']),
                     default=9.0)
            if dr >= 1.5 and dp >= 1.5 and dm >= 1.5:
                cands.append((float(x), float(y), dr, box_hits(lx, ly, yaw, (x, y))))
    cands.sort(key=lambda c: c[2])  # nearest the route first
    pick, cur = [], np.full(1600, np.inf)
    for c in cands:
        if len(pick) == MAX_BOXES:
            break
        if any(math.dist(c[:2], q[:2]) < 2.0 for q in pick):
            continue
        trial = np.minimum(cur, c[3])
        if fraction(walls, trial) >= START_MIN:
            pick.append(c)
            cur = trial
    f = fraction(walls, cur)
    print(scene, 'start wall beams', int(np.isfinite(walls).sum()), 'boxes', len(pick), 'start fraction', round(f, 3))
    for c in pick:
        print('  box', c[0], c[1], 'route', round(c[2], 2), 'start beams', int(np.isfinite(c[3]).sum()),
              'from start', round(math.dist(c[:2], start), 2))
    assert len(pick) >= MIN_BOXES, scene
    out[scene] = {"boxes": [{"x_m": c[0], "y_m": c[1], "length_m": 0.6, "width_m": 0.6, "height_m": 1.5, "yaw_rad": 0.0}
                            for c in pick], "start_fraction_cast": round(float(f), 3),
                  "plan": "docs/plans/2026-11-30-slam-localization-accuracy.md 2.1 (third draft after pilot 2)"}
json.dump(out, open(sys.argv[2] if len(sys.argv) > 2 else 'boxes_draft.json', 'w'), indent=1)
