"""What each steering table says a drive over the map turned, leg by leg, against the matched map poses (no gyro in it).

    python docs/validation/2026-12-22-steer-table/on_goto.py RECORD_FOLDER OLD.yaml NEW.yaml      (from the repo's root)

The play operator is stepped through every state of the record; a leg is from one accepted standing look to the next."""

import json
import math
import sys

sys.path.insert(0, "src")
from forklift_core.plant import steer_link as sl
from forklift_core.plant.real_vehicle import load_real_vehicle
D, old, new = sys.argv[1:4]
car = load_real_vehicle("config/real/vehicle.yaml")
k = [2 * math.pi * r / n for r, n in zip(car.wheel_radius_m, car.counts_per_wheel_rev, strict=True)]
rows = []
for line in open(D + "/teleop.jsonl"):
    if '"t": "state"' in line:
        r = json.loads(line)
        rows.append((r["host_ns"] / 1e9, r["steering_rad"], r["wheel_count_left"], r["wheel_count_right"]))
looks = [l for l in json.load(open(D + "/goto_drive.json"))["goto"]["looks"] if l["status"] == "accepted"]


def d32(a, b):
    return (a - b + 2**31) % 2**32 - 2**31


print("leg  way(m)  map(deg)  wheels(deg)  old  new   err_old err_new")
E = {"old": [], "new": [], "enc": []}
for a, b in zip(looks[:-1], looks[1:], strict=True):
    out = {}
    for name, path in (("old", old), ("new", new)):
        link, w, yaw, way, enc, last = sl.load(path), 0.0, 0.0, 0.0, 0.0, None
        for t, q, l, r in rows:
            if q is None or not math.isfinite(q):
                continue
            w = link.step(w, q)
            if last and a["wall"] < t <= b["wall"]:
                dl, dr = d32(l, last[0]) * k[0], d32(r, last[1]) * k[1]
                ds = (dl + dr) / 2
                way, yaw, enc = way + abs(ds), yaw + ds * math.tan(w) / 0.66, enc + (dr - dl) / car.track_m
            last = (l, r)
        out[name] = yaw
    m = math.remainder(b["pose"][2] - a["pose"][2], 2 * math.pi)
    if way < 0.3:
        continue
    for n, v in (("old", out["old"]), ("new", out["new"]), ("enc", enc)):
        E[n].append((v - m, way))
    print(f"{way:6.2f} {math.degrees(m):8.1f} {math.degrees(enc):8.1f} {math.degrees(out['old']):8.1f} {math.degrees(out['new']):8.1f}   {math.degrees(out['old']-m):+6.1f} {math.degrees(out['new']-m):+6.1f}")
for n, e in E.items():
    # the mean wheel angle's error it stands for: dyaw = way * dwheel / L
    print(n, "rms deg heading", round(math.degrees(math.sqrt(sum(x * x for x, _ in e) / len(e))), 2), "| as wheel deg", round(math.degrees(math.sqrt(sum((x * .66 / s) ** 2 for x, s in e) / len(e))), 2))
