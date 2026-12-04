"""tools/bundled_scenes.py: the bundled pallet's CPU scenes (design 4) -- band, split, expected outcomes, read-once."""
import pytest

from tools import bundled_scenes as S
from tools import recognition_scenes as rs
from tools import recognition_sequences as rq


def test_the_band_is_its_own():
    dev, ev = S.catalogue("dev"), S.catalogue("eval")
    seeds = [s.seed for s in dev + ev]
    keys = [(s.case, s.seed, s.face_x) for s in dev + ev]
    assert len(set(keys)) == len(keys)  # a BH pair shares its seed and differs in distance
    assert all(1_200_000 <= x < 1_250_000 for x in (s.seed for s in dev))
    assert all(1_250_000 <= x < 1_300_000 for x in (s.seed for s in ev))
    assert max(r.seed for r in rs.catalogue_bottomless()) < 1_200_000
    assert min(rq.SEQUENCE_BANDS.values()) >= 1_300_000


def test_the_recognition_catalogue_is_untouched():
    assert rs.catalogue_digest(rs.catalogue()) == rs.CATALOGUE_DIGEST_2026_10_27


def test_recipes_are_reproducible_and_carry_their_expectation():
    assert S.recipe("BP", 3, "dev") == S.recipe("BP", 3, "dev")
    assert {s.expected for s in S.catalogue("dev", ("BP",))} == {"pallet"}
    assert {s.expected for s in S.catalogue("dev", ("BN",))} == {"none"}
    assert {s.expected for s in S.catalogue("dev", ("BX",))} == {"pallet", "undetermined"}
    bh = S.catalogue("dev", ("BH",))
    assert {s.expected for s in bh} == {"none"} and {s.stage for s in bh} == {"B"}
    assert {s.face_x for s in bh} == {1.5, 2.0}
    for near, far in zip(bh[0::2], bh[1::2], strict=True):  # the same bar, pose and noise at both distances
        assert (near.face_x, far.face_x) == (1.5, 2.0) and near.seed == far.seed
        assert (near.extra, near.y, near.yaw_deg) == (far.extra, far.y, far.yaw_deg)
    # the bar stays in the blades' band and within the insertion depth
    assert all(0.0275 <= s.extra[0] - 0.005 and s.extra[0] + 0.005 <= 0.0525 and s.extra[1] <= 0.18 for s in bh)
    # B cannot see the setback: the flat front is judged at C only (design 3.3)
    assert {s.stage for s in S.catalogue("dev", ("BN",)) if s.kind == "flat"} == {"C"}
    assert {s.stage for s in S.catalogue("dev", ("BN",)) if s.kind.startswith("plate")} == {"B"}


@pytest.mark.parametrize("case, rank", [("BP", 1), ("BP", 3), ("BN", 0), ("BN", 9), ("BX", 0), ("BX", 1),
                                        ("BH", 1)])
def test_one_scene_of_each_comes_out_as_expected(case, rank):
    spec = S.synthetic_spec()
    scene = S.recipe(case, rank, "dev")
    params = S.br.load_recognition_config(S.CONFIG)["params"]
    row = S.score(scene, S.judge(S.render(scene, spec), spec, scene.stage, params))
    assert row["ok"], row
    assert row["n_false"] == 0


def test_the_judge_does_not_take_the_placement():
    import inspect
    assert list(inspect.signature(S.judge).parameters) == ["frame", "spec", "stage", "params"]


def test_the_eval_band_is_read_once_whole_whatever_the_folder(tmp_path, monkeypatch):
    monkeypatch.setattr(S, "COUNTS", {"BP": 0, "BN": 0, "BX": 0})
    ledger = tmp_path / "reads.jsonl"
    with pytest.raises(SystemExit, match="whole"):
        S.run("eval", ("BP",), None, tmp_path / "a", ledger=ledger)
    with pytest.raises(SystemExit, match="whole"):
        S.run("eval", ("BP", "BN", "BX"), 3, tmp_path / "a", ledger=ledger)
    assert not ledger.exists()
    S.run("eval", ("BP", "BN", "BX"), None, tmp_path / "a", ledger=ledger)
    with pytest.raises(SystemExit, match="read already"):
        S.run("eval", ("BP", "BN", "BX"), None, tmp_path / "b", ledger=ledger)
    assert len(ledger.read_text().splitlines()) == 1


def test_the_results_carry_their_conditions(tmp_path, monkeypatch):
    monkeypatch.setattr(S, "COUNTS", {"BP": 1, "BN": 0, "BX": 0})
    import json
    S.run("dev", ("BP",), None, tmp_path)
    doc = json.loads((tmp_path / "bundled_scenes_dev.json").read_text())
    c = doc["conditions"]
    assert c["intrinsics"]["width"] == 848 and c["params"] == S.dataclasses.asdict(
        S.br.load_recognition_config(S.CONFIG)["params"]) and len(c["hash"]) == 64
    assert c["search"] == [0.10, 10.0]


def test_the_search_window_b_is_scored_against_is_in_the_hash(tmp_path):
    import yaml
    raw = yaml.safe_load(S.CONFIG.read_text())
    raw["decision"]["c_search_half_m"], raw["decision"]["c_search_half_deg"] = 0.06, 6.0
    other = tmp_path / "recognition_bundled.yaml"
    other.write_text(yaml.safe_dump(raw))
    assert S.conditions(other)["hash"] != S.conditions()["hash"]


def test_a_b_candidate_matches_within_half_the_c_search_window():
    scene = next(s for s in S.catalogue("dev", ("BP",)) if s.stage == "B")

    class Fake:
        stage, reasons, shape_reasons, proposal_id = "B", (), (), "g0"
        face_centre_xy = (scene.pallet_xy[0] + 0.03, scene.pallet_xy[1])
        yaw_rad = S.math.radians(scene.pallet_yaw_deg + 4.0)

    assert S.score(scene, [Fake()], search=(0.10, 10.0))["ok"]
    assert not S.score(scene, [Fake()], search=(0.05, 6.0))["ok"]


def test_an_undetermined_scene_fails_when_the_pallet_is_confirmed():
    scene = next(s for s in S.catalogue("dev", ("BX",)) if s.expected == "undetermined")

    class Fake:
        stage, reasons, shape_reasons, proposal_id = "C", (), (), "g0"
        face_centre_xy, yaw_rad = scene.pallet_xy, S.math.radians(scene.pallet_yaw_deg)

    assert S.score(scene, [])["ok"]
    row = S.score(scene, [Fake()])
    assert row["n_true"] == 1 and not row["ok"]
