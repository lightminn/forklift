"""The table the console page's [팔레트 찍기] is held to (console/web/test/goto.test.mjs) is what tools/hwday/pallet_go.py
makes of the same numbers now, and the text the page gives to copy is read back by it as those numbers."""

import importlib.util
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("websockets")
REPO = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location(
    "pallet_mark_cases", REPO / "tools" / "pallet_mark_cases.py"
)
pm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pm)
import pallet_go as pg  # noqa: E402 -- on the path the tool put there

TABLE = json.loads(pm.TABLE.read_text(encoding="utf-8"))


def _close(a, b):
    assert a == pytest.approx(b, abs=1e-9)


def test_the_table_is_what_pallet_go_makes_now():
    now = pm.table()
    assert now.keys() == TABLE.keys() and len(now["cases"]) == len(TABLE["cases"])
    for key in (
        "before_m",
        "axle_lens_m",
        "depth_m",
        "width_m",
        "truck_m",
        "spot_margin_m",
    ):
        _close(TABLE[key], now[key])
    for was, is_ in zip(TABLE["cases"], now["cases"], strict=True):
        for key in ("pallet", "goal", "box"):
            _close(was[key], is_[key])


def test_the_first_cases_by_hand():
    """Not by the same code: the lens 1.0 m before the face, the axle 0.959 m behind it, the deck 0.295 x 0.455."""
    at = {tuple(c["pallet"]): c for c in TABLE["cases"]}
    _close(at[(0.0, 0.0, 0.0)]["goal"], [-1.959, 0.0, 0.0])
    _close(at[(0.0, 0.0, 0.0)]["box"], [0.1475, 0.0, 0.0, 0.295, 0.455])
    _close(at[(3.6, -1.2, 90.0)]["goal"][:2], [3.6, -3.159])
    _close(at[(3.6, -1.2, 90.0)]["box"][:2], [3.6, -1.0525])


def test_the_truck_drawn_is_the_one_pallet_go_plans_with(tmp_path, monkeypatch):
    monkeypatch.setattr(pg.ir, "Amps", lambda runs: None)
    c = SimpleNamespace(counts=lambda: [0, 0])
    a = SimpleNamespace(
        repo=str(REPO),
        setup=pg.pl.setup(REPO),
        wheelbase_m=0.66,
        runs_dir=str(tmp_path), looks=tmp_path,
    )
    fp = pg.Go(c, None, a).footprint
    _close(TABLE["truck_m"], [fp.front_m, fp.rear_m, fp.half_width_m])


@pytest.mark.skipif(shutil.which("node") is None, reason="needs Node to run goto.js")
def test_the_copied_text_is_read_back_as_the_numbers_marked(monkeypatch):
    """Minus signs, trailing zeros: through pallet_go.py's own argument parser, up to where it would start."""
    js = (REPO / "console" / "web" / "js" / "goto.js").as_uri()
    code = (
        f'import {{ markArgs }} from "{js}";'
        "console.log(JSON.stringify(JSON.parse(process.argv[1]).map(markArgs)));"
    )
    pallets = [c["pallet"] for c in TABLE["cases"]]
    out = subprocess.run(
        [shutil.which("node"), "--input-type=module", "-e", code, json.dumps(pallets)],
        capture_output=True,
        text=True,
        timeout=60,
        check=True,
    )
    read = []
    parse = pg.argparse.ArgumentParser.parse_args

    class Parsed(Exception):
        pass

    def parsed(self, *args, **kwargs):
        read.append(parse(self, *args, **kwargs))
        raise Parsed

    monkeypatch.setattr(pg.argparse.ArgumentParser, "parse_args", parsed)
    for text, pallet in zip(json.loads(out.stdout), pallets, strict=True):
        assert re.fullmatch(r"--pallet( -?\d+\.\d+){3}", text)
        monkeypatch.setattr(sys, "argv", ["pallet_go.py", "go", *text.split()])
        with pytest.raises(Parsed):
            pg.main()
        assert read[-1].kind == "go"
        _close(read[-1].pallet, pallet)
