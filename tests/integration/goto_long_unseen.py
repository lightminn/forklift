"""tools/goto_drive.py with the map unseen for 10 m more than it was, once, at the first stand among a trailer's walls (x > 4.2 m) on the
way to a narrow goal, and that goal too far to be driven on to: the way out to where the map was matched, and in again."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import goto_drive as gd

keep, on, told = gd.GotoClient.keep_place, gd.GotoClient.goes_on, []


def keep_place(self, m, res, others, wheels, path, rec, drove):
    at = rec.get("believed")
    if not told and self.narrow_to is not None and self.narrow_to[0] > 4.2 and at is not None and at[0] > 4.2 and "map" in rec:
        told.append(1)
        m.driven_at_accept -= m.cfg.lost_m
        self.live_path -= m.cfg.lost_m
        gd.NEAR_END_M = 0.0
    try:
        return keep(self, m, res, others, wheels, path, rec, drove)
    finally:
        gd.NEAR_END_M = 1.0


gd.GotoClient.keep_place = keep_place
if __name__ == "__main__":
    raise SystemExit(gd.main())
