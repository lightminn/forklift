"""TEST ONLY: turn this checkout (a throw-away copy) into "the truck's repository after day 1" for the mock day
(docs/plans/2026-12-17-mock-day-chain.md 2-2). The real values are not known yet: the files keep their provisional
numbers and say ``measured`` -- what the day-1 sheet will fill. No judgement code is touched. Never run it in a
repository that is committed from: it refuses a folder with a .git.

    python truck_config.py day1                 config/real measured, the LiDAR's timing bound given
    python truck_config.py lidar                the LiDAR's timing bound alone, the rest as committed (MOCK_ATTENDED)
    python truck_config.py play                 ``MOCK_PLAY_ENTRY`` alone, before anything reads vehicle.yaml
    python truck_config.py s10 BUNDLE_ROOT      after the registration: config/real/s10_preconditions.yaml filled for
                                                the registered site (current_site.json)
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "src"))

import test_real_run_operating as op  # noqa: E402 -- its Site: the one place a whole S10 record is written

REAL = REPO / "config" / "real"


def leaves(d, at=()):
    if isinstance(d, dict):
        for k, v in d.items():
            yield from leaves(v, (*at, str(k)))
    else:
        yield ".".join(at), d


def day1() -> None:
    """Each value put in is listed in the day's world/truck_values.json: the final table's lines."""
    names = ("vehicle.yaml", "obstacle_layer.yaml", "safety_watch.yaml", "obstacle_layer_real.yaml", "lidar.yaml")
    before = {n: dict(leaves(yaml.safe_load((REAL / n).read_text()))) for n in names}
    fill()
    after = {n: dict(leaves(yaml.safe_load((REAL / n).read_text()))) for n in names}
    out = Path(os.environ["MOCK_DAY_BENCH"]).parent / "truck_values.json"
    out.write_text(json.dumps({n: {k: [before[n].get(k), v] for k, v in after[n].items() if before[n].get(k) != v}
                               for n in names}, ensure_ascii=False, indent=1, default=str))


def fill() -> None:
    for name in ("vehicle.yaml", "obstacle_layer.yaml", "safety_watch.yaml", "obstacle_layer_real.yaml"):
        d = op._measured(yaml.safe_load((REAL / name).read_text()))  # noqa: SLF001
        if name == "vehicle.yaml":
            d["lift"]["travel_m"]["provenance"]["measured"] = False  # the model is the single-turn lift (as op.Site)
        (REAL / name).write_text(yaml.safe_dump(d, sort_keys=False))
    lidar_bound()


def lidar_bound() -> None:
    lidar = yaml.safe_load((REAL / "lidar.yaml").read_text())
    lidar["timing"].update(first_beam_err_s=0.002, basis="engineering", decision_id="D-MOCK-DAY", basis_doc=op.BOUND,
                           applies_to=dict(op.SDK_FACTS))
    lidar["mount"]["measured"] = True
    (REAL / "lidar.yaml").write_text(yaml.safe_dump(lidar, sort_keys=False))


def play_entry(half_rad: float) -> None:
    """``MOCK_PLAY_ENTRY``: what rows 4 / 4a of the order sheet would enter for the model's own steering play (the same
    half both ways, ``world.py --model-arg=--steer-play``): the compensation on in every condition."""
    d = yaml.safe_load((REAL / "vehicle.yaml").read_text())
    d["steering_control"]["play_compensation"] = {
        "mode": "fixed", "half_up_rad": half_rad, "half_down_rad": half_rad, "full_play_upper_rad": 2 * half_rad,
        "mechanism_end_rad": 0.529,
        "conditions": ["unloaded_forward", "unloaded_reverse", "loaded_forward", "loaded_reverse"],
        "evidence": {"record": "mock_day", "e_up_rad": 0.005, "e_down_rad": 0.005,
                     "cross_check": {"complete": True, "crossed": True, "at_cap": False, "uncrossed_m": 0.0,
                                     "mismatch_m": 0.0}, "lead_agreement": "mock day"},
        "provenance": {"source": "mock_day", "measured": True, "until": "remeasured"}}
    (REAL / "vehicle.yaml").write_text(yaml.safe_dump(d, sort_keys=False))


def unmeasured_play_entry(half_rad: float) -> None:
    """``MOCK_PLAY_ENTRY=unmeasured:0.045``: the order sheet's fallback, as its own command prints it."""
    d = yaml.safe_load((REAL / "vehicle.yaml").read_text())
    if d["steering_control"].pop("play_compensation", None) is not None:  # of an older form the command refuses the file
        (REAL / "vehicle.yaml").write_text(yaml.safe_dump(d, sort_keys=False))
    out = subprocess.run([sys.executable, str(REPO / "tools/play_compensation_entry.py"), "--unmeasured", str(half_rad),
                          "--record", "mock day", "--lead", "mock day", "--source", "seen_2026_12_08"],
                         capture_output=True, text=True, check=True, env={**os.environ, "PYTHONPATH": str(REPO / "src")})
    d["steering_control"].update(yaml.safe_load(out.stdout))
    (REAL / "vehicle.yaml").write_text(yaml.safe_dump(d, sort_keys=False))


def play_from_environment() -> None:
    if os.environ.get("MOCK_PLAY_ENTRY"):
        kind, _, half = os.environ["MOCK_PLAY_ENTRY"].rpartition(":")
        (unmeasured_play_entry if kind == "unmeasured" else play_entry)(float(half))


class Truck(op.Site):
    """The operating test's site with this checkout's own files and the S10-A the registration wrote."""

    def __init__(self, bundle_root: str) -> None:  # noqa: super().__init__ makes a temporary site: not here
        from forklift_core.live.site_pointer import read_pointer

        self.cfg, self.record = REAL, REAL / "s10_preconditions.yaml"
        self.s10a = Path(read_pointer(bundle_root)["s10a"])

    def paths(self) -> dict:
        return {**super().paths(), "s10a_path": self.s10a}


def main() -> int:
    if (REPO / ".git").exists():
        print(f"{REPO} is a git checkout: the mock day's settings go into a throw-away copy only", file=sys.stderr)
        return 2
    if sys.argv[1:] == ["day1"]:
        day1()
    elif sys.argv[1:] == ["lidar"]:
        lidar_bound()
    elif sys.argv[1:] == ["play"]:
        play_from_environment()
    elif len(sys.argv) == 3 and sys.argv[1] == "s10":
        play_from_environment()
        truck = Truck(sys.argv[2])
        record = truck.full_record()
        if any(len(job[1]) > 3 for job in json.loads(os.environ.get("MOCK_TWO_SPOTS", "[]"))):
            # a raised drop's carry height held with the encoder read beside the tape, as the raised-drop HIL writes it
            record["items"]["lift"]["hold"].append({"raised_cm": 24.0, "sag_cm_after_60s": 0.2, "state_lift_m": 0.24})
        truck.write_record(record)
        (Path(os.environ["MOCK_DAY_BENCH"]).parent / "truck_s10.yaml").write_bytes(truck.record.read_bytes())
    else:
        print(__doc__, file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
