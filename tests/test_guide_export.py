"""assembly.bin (foldcell/real_cell/guide_export.py) round-trips and matches the step model and the app's reader."""

import io
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from foldcell.real_cell import build_guide as G
from foldcell.real_cell import guide_export as GE

ROOT = Path(__file__).resolve().parents[1]
_bin_path: Path = None
pytestmark = pytest.mark.skipif(not (G.CAD_DIR / G.MODELS / "plate.stl").exists(),
                                reason="CAD viewer models not built (cad/README.md)")


@pytest.fixture(scope="module")
def exported(tmp_path_factory):
    global _bin_path
    p = tmp_path_factory.mktemp("asm") / "assembly.bin"
    s = GE.export(p)
    _bin_path = p
    return s, GE.read(p), G.build()


def test_app_reads_this_version():
    src = (ROOT / "quest_app/app/src/main/cpp/asm_file.h").read_text()
    assert int(re.search(r"kVersion = (\d+)", src).group(1)) == GE.VERSION


@pytest.mark.skipif(shutil.which("clang++") is None, reason="no host clang++")
def test_app_parser_agrees(exported, tmp_path):
    """The app's own parser (asm_file.h), compiled on the Mac, sees what the Python reader sees."""
    _, d, _ = exported
    exe = tmp_path / "asm_file_driver"
    subprocess.run(["clang++", "-std=c++17", "-O1", "-I", str(ROOT / "quest_app/app/src/main/cpp"),
                    str(ROOT / "tests/cpp/asm_file_driver.cpp"), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe), str(_bin_path)], capture_output=True, text=True).stdout.splitlines()
    head = out[0].split()
    assert head[0] == "ok", out[:2]
    assert [int(x) for x in head[1:]] == [d["version"], len(d["meshes"]), sum(len(m) for m in d["meshes"]),
                                          len(d["images"]), len(d["steps"]), len(d["registration"])]
    g = out[1].split()
    assert int(g[3]) == d["grid"]["rows"] and int(g[5]) == d["step_list"] and int(g[6]) == d["font"]
    for line, st in zip([x for x in out if x.startswith("step ")], d["steps"]):
        v = line.split()
        assert [int(x) for x in v[1:7]] == [st["where"], st["panel"], st["picture"], len(st["insts"]), len(st["holes"]),
                                            len(st["checks"])]
        sx = sum(i["at"][1] + i["explode"][2] + i["mesh"] for i in st["insts"]) + sum(h["p"][0] + h["p"][1] for h in st["holes"])
        assert abs(float(v[7]) - sx) < 1e-3
    assert [x[6:] for x in out if x.startswith("title ")] == d["titles"]


def test_app_parser_rejects_truncated(exported, tmp_path):
    if shutil.which("clang++") is None:
        pytest.skip("no host clang++")
    exe = tmp_path / "asm_file_driver"
    subprocess.run(["clang++", "-std=c++17", "-O1", "-I", str(ROOT / "quest_app/app/src/main/cpp"),
                    str(ROOT / "tests/cpp/asm_file_driver.cpp"), "-o", str(exe)], check=True)
    cut = tmp_path / "cut.bin"
    cut.write_bytes(_bin_path.read_bytes()[:-1000])
    r = subprocess.run([str(exe), str(cut)], capture_output=True, text=True)
    assert r.returncode == 1 and r.stdout.startswith("error")


def test_round_trip_matches_model(exported):
    s, d, g = exported
    assert d["version"] == GE.VERSION and len(d["steps"]) == len(g.steps) == s["steps"]
    for st, ms in zip(d["steps"], g.steps):
        assert st["where"] == (0 if ms.where == "table" else 1)
        assert len(st["checks"]) == sum(c.kind == "touch" for c in ms.checks)
        for i in st["insts"]:
            assert 0 <= i["mesh"] < len(d["meshes"]) and i["role"] in (0, 1, 2)
        for k in ("panel", "picture"):
            assert -1 <= st[k] < len(d["images"])
        assert st["panel"] >= 0
    assert d["titles"] == [f"{x.index}. {x.title}" for x in g.steps]
    assert sum(len(st["holes"]) for st in d["steps"]) == G.board_screw_total(g)
    assert d["doc"]["summary"]["source_rev"] and d["doc"]["guide"]["sources"]["manual_text.py"]


def test_meshes_sit_in_the_cell(exported):
    _, d, _ = exported
    for m in d["meshes"]:
        assert len(m) % 3 == 0 and np.isfinite(m).all()
        assert (np.abs(m[:, :3]) < 2.0).all()                    # m: within the room around the table
        n = np.linalg.norm(m[:, 3:], axis=1)
        assert ((n > 0.99) & (n < 1.01) | (n == 0)).mean() > 0.99


def test_images_decode(exported):
    _, d, _ = exported
    for b in d["images"]:
        im = Image.open(io.BytesIO(b))
        im.load()
        assert im.width >= 64 and im.height >= 32


def test_grid_and_registration(exported):
    _, d, g = exported
    gr = d["grid"]
    for r, gr_r in zip(d["registration"], g.registration):
        x = gr["front"] - gr_r["rows_from_front"] * gr["pitch"]
        y = (1 if gr_r["board"] == "left" else -1) * gr_r["holes_from_seam"] * gr["pitch"]
        assert np.allclose(r["p"][:2], (x, y), atol=1e-5)
    assert gr["rows"] == 23 and gr["holes"] == 23                # 24 in boards, first hole 1 in from each edge
