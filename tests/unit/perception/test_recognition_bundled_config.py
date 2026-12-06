"""config/real/recognition_bundled.yaml and its loader (design 1, 3.5, 5)."""
import dataclasses
from pathlib import Path

import pytest
import yaml

from forklift_core.perception import bundled_recognition as br

PATH = "config/real/recognition_bundled.yaml"


def test_the_file_loads_and_matches_the_code_defaults():
    cfg = br.load_recognition_config(PATH)
    assert cfg["b_observe_distance_m"] == 1.75 and cfg["c_stop_distance_m"] == 0.8
    raw = yaml.safe_load(Path(PATH).read_text())
    default = br.BundledParams()
    # the values the file states are the code's defaults: tuning changes both together
    for k, v in raw["format_params"]["bundled"].items():
        assert getattr(default, k) == v, k
    assert cfg["params"] == default


@pytest.mark.parametrize("change", [
    lambda r: r["format_params"].update(epal6={}),
    lambda r: r["format_params"]["bundled"].update(not_a_field=1),
    lambda r: r["decision"].pop("n_c_frames"),
    lambda r: r.update(c_stop_distance_m=1.8),
    lambda r: r.update(extra=1),
    lambda r: r.update(b_observe_distance_m=1.45),  # outside the B cells
    lambda r: r["b_bounds"].pop("stop_error_m"),
    lambda r: r["b_bounds"].update(cross_track_max_m=-0.1),
    lambda r: r["b_bounds"].update(slam_pose_error_qualified="no"),
])
def test_drift_is_refused(tmp_path, change):
    raw = yaml.safe_load(Path(PATH).read_text())
    change(raw)
    p = tmp_path / "r.yaml"
    p.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError):
        br.load_recognition_config(p)


def test_every_bundled_param_is_a_dataclass_field():
    names = {f.name for f in dataclasses.fields(br.BundledParams)}
    assert set(yaml.safe_load(Path(PATH).read_text())["format_params"]["bundled"]) <= names
