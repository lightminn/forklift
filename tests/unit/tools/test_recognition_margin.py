"""tools/recognition_margin.py on the truck day's committed depth frames (plan 2026-12-21-recognition-start-over-refusal)."""
import numpy as np
import pytest

from tools import recognition_margin as m


@pytest.fixture(scope="module")
def frames():
    return m.load()


def test_the_fixture_holds_five_stands_of_four_frames(frames):
    assert set(frames.sets) == {"look1", "look2", "after", "fail", "test"}
    assert all(z.shape == (4, 480, 640) and z.dtype == np.uint16 for z in frames.sets.values())
    assert all(not z[:, :200].any() and (z[:, 200:] > 0).mean() > 0.5 for z in frames.sets.values())
    assert frames.scale == pytest.approx(0.001, abs=1e-6)


def test_the_reference_floor_is_the_same_at_every_stand(frames):
    got = [m.reference_mount(m.metres(z[0], frames.scale), frames.k) for z in frames.sets.values()]
    heights = [t[2] for _, t in got]
    assert 0.32 < min(heights) and max(heights) < 0.36 and max(heights) - min(heights) < 0.01
    for r, _ in got:
        assert np.allclose(r @ r.T, np.eye(3), atol=1e-9) and np.linalg.det(r) == pytest.approx(1.0)


def test_a_wrong_mount_is_off_by_what_was_asked():
    r, t = m.wrong(np.eye(3), [0.6, 0.0, 0.3], (2, 0, 0))
    assert np.allclose(r, np.eye(3)) and t[2] == pytest.approx(0.32)
    s = np.sin(np.radians(2.0))
    r, t = m.wrong(np.eye(3), [0.6, 0.0, 0.3], (0, 2, 0))
    assert r @ [1, 0, 0] == pytest.approx([np.sqrt(1 - s * s), 0, -s]) and t[2] == pytest.approx(0.3)  # nose down
    r, _ = m.wrong(np.eye(3), [0.6, 0.0, 0.3], (0, 0, 2))
    assert r @ [0, 1, 0] == pytest.approx([0, np.sqrt(1 - s * s), s])  # the left side up


def test_a_window_says_how_many_frames_it_had(frames):
    few = m.Frames({"look2": frames.sets["look2"]}, frames.k, frames.scale)
    got = m.windows(few, jobs=1)["look2"]
    assert got["frames"] == 4 and "frames_short" in got["flags"] and got["status"] == "c_result"


def test_the_pallet_is_read_as_well_two_centimetres_or_two_degrees_off(frames):
    """Stage 2 of the plan: before it nothing was read once the stated floor was 2 cm or 2 deg off."""
    got = m.mount(frames, per_set=1, errors=((0, 0, 0), (2, 0, 0), (0, -2, 0), (-2, 2, 2)), jobs=1)
    assert got["no_reference_floor"] == 0 and got["frames"] == 5
    assert got["read"][(0, 0, 0)] >= 3
    assert all(n >= got["read"][(0, 0, 0)] - 1 for n in got["read"].values()), got["read"]


def test_a_missing_recording_is_told_not_read(tmp_path, capsys):
    assert m.main(["mount", "--frames", str(tmp_path / "gone")]) == 0
    assert "SKIPPED" in capsys.readouterr().out
