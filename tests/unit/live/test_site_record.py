"""The hand-written site files of a real survey (docs/plans/2026-12-03-real-survey-map.md 2.5, PR-B): the hashed site
record (start, three check marks, zone, tape tolerance) and the free site layout (pallets, drop slots, photos). The
loader checks the form only -- numbers, counts, names -- and the repository's template and example pass it."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
import yaml

from forklift_core.live import site_record as sr

REPO = Path(__file__).resolve().parents[3]
SITE = REPO / "config" / "real" / "site"

RECORD = {
    "kind": "site_record/1",
    "site": "hall-a",
    "date": "2026-12-10",
    "start_rear": [0.0, 0.0, 0.0],
    "marks": [
        {"id": "M1", "xy": [4.0, 0.0], "yaw_deg": 0.0},
        {"id": "M2", "xy": [4.0, -2.0], "yaw_deg": -90.0},
        {"id": "M3", "xy": [1.5, 1.5], "yaw_deg": 180.0},
    ],
    "zone": [-1.0, 6.0, -2.5, 2.5],
    "tape_tolerance_cm": 2.0,
}
LAYOUT = {
    "kind": "site_layout/1",
    "site": "hall-a",
    "pallets": [{"id": "P1", "type": "s10_pallet", "xy": [4.5, 1.0], "yaw_deg": 180.0, "depth_m": 0.4, "width_m": 0.3,
                 "surface_m": 0.13}],
    "drop_slots": [{"id": "D1", "xy": [4.0, -1.5], "yaw_deg": -90.0, "surface_m": 0.0}],
    "fixed_objects": [{"id": "F1", "xy": [2.5, -2.0], "size_m": 0.3}],
    "photos": ["photos/start.jpg"],
}


def _write(tmp_path, name, body):
    p = tmp_path / name
    p.write_text(yaml.safe_dump(body, sort_keys=False))
    return p


def _record(tmp_path, **change):
    return _write(tmp_path, "site_record.yaml", {**RECORD, **change})


def _layout(tmp_path, **change):
    return _write(tmp_path, "site_layout.yaml", {**LAYOUT, **change})


def test_a_well_formed_record_reads_in_metres_and_radians(tmp_path):
    p = _record(tmp_path)
    rec = sr.load_site_record(p)
    assert rec.site == "hall-a" and rec.start_rear == (0.0, 0.0, 0.0)
    assert [m.id for m in rec.marks] == ["M1", "M2", "M3"]
    assert rec.marks[1].pose == pytest.approx((4.0, -2.0, -math.pi / 2))
    assert rec.zone == (-1.0, 6.0, -2.5, 2.5) and rec.tape_tolerance_m == pytest.approx(0.02)
    assert rec.sha256 == sr.sha256_of(p)  # the registration's key: the file's bytes


@pytest.mark.parametrize(("change", "why"), [
    ({"kind": "site_record/2"}, "kind"),
    ({"site": ""}, "site"),
    ({"site": "hall a/1"}, "site"),
    ({"date": "10.12.2026"}, "date"),
    ({"start_rear": [0.0, 0.0]}, "start_rear"),
    ({"start_rear": [0.1, 0.0, 0.0]}, "start_rear"),  # the site frame's origin is the start by definition
    ({"marks": RECORD["marks"][:2]}, "marks"),
    ({"marks": [*RECORD["marks"], {"id": "M4", "xy": [2.0, -2.0], "yaw_deg": 0.0}]}, "marks"),
    ({"marks": [RECORD["marks"][0], RECORD["marks"][1], {**RECORD["marks"][2], "id": "M1"}]}, "mark_id"),
    ({"marks": [RECORD["marks"][0], RECORD["marks"][1], {**RECORD["marks"][2], "xy": [1.5, float("nan")]}]}, "mark"),
    ({"marks": [RECORD["marks"][0], RECORD["marks"][1], {**RECORD["marks"][2], "yaw_deg": "east"}]}, "mark"),
    ({"marks": [RECORD["marks"][0], RECORD["marks"][1], {**RECORD["marks"][2], "xy": [4.5, 0.3]}]}, "mark_spacing"),
    ({"marks": [RECORD["marks"][0], RECORD["marks"][1], {**RECORD["marks"][2], "xy": [0.5, 0.5]}]}, "mark_spacing"),
    ({"marks": [RECORD["marks"][0], RECORD["marks"][1], {**RECORD["marks"][2], "xy": [7.0, 0.0]}]}, "outside_zone"),
    ({"zone": RECORD["zone"][:3]}, "zone"),
    ({"zone": [-1.0, 6.0, -2.5, "x"]}, "zone"),
    ({"zone": [6.0, -1.0, -2.5, 2.5]}, "zone"),  # min above max
    ({"zone": [[-1.0, -2.5], [6.0, -2.5], [6.0, 2.5], [-1.0, 2.5]]}, "zone"),  # corners: not this form
    ({"zone": [1.0, 6.0, -2.5, 2.5]}, "outside_zone"),  # the start outside
    ({"tape_tolerance_cm": 0}, "tape_tolerance_cm"),
    ({"tape_tolerance_cm": 20}, "tape_tolerance_cm"),  # coarser than the site check's own limit
    ({"extra": 1}, "unknown_key"),
])
def test_a_malformed_record_is_refused_naming_what(tmp_path, change, why):
    with pytest.raises(sr.SiteFileRefused) as e:
        sr.load_site_record(_record(tmp_path, **change))
    assert e.value.what == why


def test_a_missing_key_or_a_non_mapping_is_refused(tmp_path):
    body = dict(RECORD)
    del body["zone"]
    with pytest.raises(sr.SiteFileRefused) as e:
        sr.load_site_record(_write(tmp_path, "r.yaml", body))
    assert e.value.what == "missing_key"
    p = tmp_path / "list.yaml"
    p.write_text("- 1\n")
    with pytest.raises(sr.SiteFileRefused) as e:
        sr.load_site_record(p)
    assert e.value.what == "not_a_mapping"


def test_a_well_formed_layout_reads_and_names_its_site(tmp_path):
    lay = sr.load_site_layout(_layout(tmp_path))
    assert lay.site == "hall-a"
    assert lay.pallets[0].id == "P1" and lay.pallets[0].pose == pytest.approx((4.5, 1.0, math.pi))
    assert (lay.pallets[0].depth_m, lay.pallets[0].width_m) == (0.4, 0.3)
    assert lay.drop_slots[0].pose == pytest.approx((4.0, -1.5, -math.pi / 2))
    assert (lay.pallets[0].surface_m, lay.drop_slots[0].surface_m) == (0.13, 0.0)  # 17-a
    assert lay.fixed_objects[0].xy == (2.5, -2.0) and lay.fixed_objects[0].size_m == 0.3
    assert lay.photos == ("photos/start.jpg",)


def test_an_empty_layout_is_allowed(tmp_path):
    lay = sr.load_site_layout(_layout(tmp_path, pallets=[], drop_slots=[], fixed_objects=[], photos=[]))
    assert lay.pallets == () and lay.drop_slots == ()


@pytest.mark.parametrize(("change", "why"), [
    ({"kind": "site_record/1"}, "kind"),
    ({"pallets": [{**LAYOUT["pallets"][0], "depth_m": 0}]}, "pallet"),
    ({"pallets": [{**LAYOUT["pallets"][0], "width_m": None}]}, "pallet"),
    ({"pallets": [{**LAYOUT["pallets"][0], "type": ""}]}, "pallet"),
    ({"pallets": [LAYOUT["pallets"][0], LAYOUT["pallets"][0]]}, "duplicate_id"),
    ({"drop_slots": [{"id": "P1", "xy": [1.0, 1.0], "yaw_deg": 0.0, "surface_m": 0.0}]}, "duplicate_id"),  # one name space
    ({"drop_slots": [{"id": "D1", "xy": [1.0], "yaw_deg": 0.0, "surface_m": 0.0}]}, "drop_slot"),
    # 17-a: the support's top height (m, 0 = floor) is required on both, finite and not below the floor
    ({"pallets": [{k: v for k, v in LAYOUT["pallets"][0].items() if k != "surface_m"}]}, "pallet"),
    ({"pallets": [{**LAYOUT["pallets"][0], "surface_m": -0.01}]}, "pallet"),
    ({"pallets": [{**LAYOUT["pallets"][0], "surface_m": float("nan")}]}, "pallet"),
    ({"drop_slots": [{"id": "D1", "xy": [4.0, -1.5], "yaw_deg": -90.0}]}, "drop_slot"),
    ({"drop_slots": [{**LAYOUT["drop_slots"][0], "surface_m": "floor"}]}, "drop_slot"),
    ({"fixed_objects": [{"id": "F1", "xy": [1.0, 1.0], "size_m": 0}]}, "fixed_object"),
    ({"fixed_objects": [{"id": "D1", "xy": [1.0, 1.0], "size_m": 0.2}]}, "duplicate_id"),
    ({"photos": ["/abs/p.jpg"]}, "photo"),
    ({"photos": ["../p.jpg"]}, "photo"),
    ({"pallets": None}, "pallets"),
])
def test_a_malformed_layout_is_refused_naming_what(tmp_path, change, why):
    with pytest.raises(sr.SiteFileRefused) as e:
        sr.load_site_layout(_layout(tmp_path, **change))
    assert e.value.what == why


def test_a_layout_of_another_site_is_refused_against_its_record(tmp_path):
    rec = sr.load_site_record(_record(tmp_path))
    lay = sr.load_site_layout(_layout(tmp_path, site="hall-b"))
    with pytest.raises(sr.SiteFileRefused) as e:
        sr.check_pair(rec, lay)
    assert e.value.what == "site_mismatch"
    outside = sr.load_site_layout(_layout(tmp_path, drop_slots=[{"id": "D1", "xy": [9.0, 0.0], "yaw_deg": 0.0, "surface_m": 0.0}]))
    with pytest.raises(sr.SiteFileRefused) as e:
        sr.check_pair(rec, outside)
    assert e.value.what == "outside_zone"
    post = sr.load_site_layout(_layout(tmp_path, fixed_objects=[{"id": "F9", "xy": [0.0, 3.0], "size_m": 0.2}]))
    with pytest.raises(sr.SiteFileRefused) as e:
        sr.check_pair(rec, post)
    assert e.value.what == "outside_zone"
    sr.check_pair(rec, sr.load_site_layout(_layout(tmp_path)))


def test_the_repository_template_and_example_pass():
    for name in ("example_site_record.yaml",):
        sr.load_site_record(SITE / name)
    rec = sr.load_site_record(SITE / "example_site_record.yaml")
    sr.check_pair(rec, sr.load_site_layout(SITE / "example_site_layout.yaml"))
    # the template is the example with blanks: it is refused until filled, by name, not by a crash
    for name in ("site_record.template.yaml", "site_layout.template.yaml"):
        text = (SITE / name).read_text()
        assert "FILL" in text


def test_the_line_preset_needs_only_the_site_and_the_date(tmp_path):
    """The field sheet's short form (lead 2026-12-03: hand work 10-15 min): the three marks at preset distances on the
    reference line, every mark facing +x -- nothing is measured, the site and the date are the only blanks."""
    text = (SITE / "line_site_record.template.yaml").read_text()
    assert text.count("FILL") == 2
    filled = tmp_path / "site_record.yaml"
    filled.write_text(text.replace("site: FILL", "site: lab-a").replace('date: "FILL"', 'date: "2026-12-10"'))
    rec = sr.load_site_record(filled)
    assert [(m.id, m.pose) for m in rec.marks] == [("M1", (1.0, 0.0, 0.0)), ("M2", (2.5, 0.0, 0.0)),
                                                   ("M3", (4.0, 0.0, 0.0))]


def test_the_fixed_objects_hash_follows_only_the_fixed_objects(tmp_path):
    """Plan 2.6: the build's person check is bound to the fixed objects (``fixed_objects_sha256``); pallets, drop slots
    and photos may change without a new build, the order the objects are written in does not matter."""
    base = sr.fixed_objects_sha256(sr.load_site_layout(_layout(tmp_path)))
    moved_pallet = [{**LAYOUT["pallets"][0], "xy": [4.0, 1.5]}]
    assert sr.fixed_objects_sha256(sr.load_site_layout(_layout(tmp_path, pallets=moved_pallet, photos=[]))) == base
    two = [{"id": "F2", "xy": [1.0, 2.0], "size_m": 0.2}, LAYOUT["fixed_objects"][0]]
    a = sr.fixed_objects_sha256(sr.load_site_layout(_layout(tmp_path, fixed_objects=two)))
    b = sr.fixed_objects_sha256(sr.load_site_layout(_layout(tmp_path, fixed_objects=two[::-1])))
    assert a == b != base
    bigger = [{**LAYOUT["fixed_objects"][0], "size_m": 0.35}]
    assert sr.fixed_objects_sha256(sr.load_site_layout(_layout(tmp_path, fixed_objects=bigger))) != base


def test_a_file_that_is_not_yaml_is_a_structured_refusal(tmp_path):
    """Codex code review P3: a half-typed line is a refusal naming the file, not a traceback."""
    p = tmp_path / "site_record.yaml"
    p.write_text("kind: site_record/1\nzone: [0, 5\n")
    with pytest.raises(sr.SiteFileRefused, match="unreadable"):
        sr.load_site_record(p)


def test_the_explore_preset_is_the_line_preset_with_the_explorer_zone(tmp_path):
    """The autonomous survey's template (plan 2026-10-27 A-v6 PR-4b): the same marks and blanks as the line form, the
    zone 8 x 5 m (-1..7 x -2.5..2.5) so the explorer's first plan from M3 has room ahead of the forks."""
    line = (SITE / "line_site_record.template.yaml").read_text()
    text = (SITE / "line_site_record_explore.template.yaml").read_text()
    assert text.count("FILL") == 2
    filled = tmp_path / "site_record.yaml"
    filled.write_text(text.replace("site: FILL", "site: lab-a").replace('date: "FILL"', 'date: "2026-12-12"'))
    rec, base = sr.load_site_record(filled), tmp_path / "line.yaml"
    base.write_text(line.replace("site: FILL", "site: lab-a").replace('date: "FILL"', 'date: "2026-12-12"'))
    plain = sr.load_site_record(base)
    assert [(m.id, m.pose) for m in rec.marks] == [(m.id, m.pose) for m in plain.marks]
    assert tuple(rec.zone) == (-1.0, 7.0, -2.5, 2.5) and tuple(plain.zone) == (-1.0, 5.5, -2.0, 2.0)
