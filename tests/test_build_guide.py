"""The assembly guide's step model (foldcell/real_cell/build_guide.py) against its sources.

Needs the CAD build outputs in cad/parts/viewer (see cad/README.md), or $FOLDCELL_CAD_DIR; skipped without them."""

import re

import numpy as np
import pytest

from foldcell.real_cell import build_guide as G
from foldcell.real_cell import layout as L

pytestmark = pytest.mark.skipif(not (G.CAD_DIR / G.MODELS / "plate.stl").exists(),
                                reason="CAD viewer models not built (cad/README.md)")


@pytest.fixture(scope="module")
def guide():
    return G.build()


@pytest.fixture(scope="module")
def manual():
    return G.read_manual()


def test_steps_are_the_manuals(guide, manual):
    ST, _, _ = manual
    assert [s.title for s in guide.steps] == [t[0] for t in ST]
    for s, (_, pics, need, do, notes) in zip(guide.steps, ST):
        assert s.pictures == list(pics) and s.need == list(need)
        assert [a.text for a in s.actions] == [G.plain(x.lstrip("!")) for x in do]
        bang = [G.plain(x[1:]) for x in [*do, *notes] if x.startswith("!")]
        assert s.warnings == bang


def test_board_screws_match_facts(guide, manual):
    """Holes found in the meshes give the manual's own total of board screws."""
    _, FACTS, _ = manual
    total = int(re.search(r"(\d+) in total", dict(FACTS)["Screws into the boards"]).group(1))
    assert G.board_screw_total(guide) == total


def test_need_list_counts_match_holes(guide):
    """Every board-screw line of a 'you need' list gets exactly as many holes as it names."""
    for s in guide.steps:
        for f in s.fasteners:
            if f.kind == "screw" and f.into == "board" and f.count:
                assert len(f.holes) == f.count, (s.index, f.text)


def test_holes_on_the_board_grid(guide):
    """Every board hole is over a breadboard hole: whole inches from the seam and the board edges."""
    for s in guide.steps:
        for p in s.parts:
            for x, y, z, kind in p.holes:
                assert kind in ("round", "slot")
                assert abs(x / G.IN - round(x / G.IN)) < 0.004 and abs(y / G.IN - round(y / G.IN)) < 0.004, (p.name, x, y)
                assert L.BOARDS["x"][0] < x < L.BOARDS["x"][1] and L.BOARDS["y"][0] < y < L.BOARDS["y"][1]
                assert 0.0 < z < 0.03


def test_each_part_installed_once(guide):
    seen = set()
    for s in guide.steps:
        for p in s.parts:
            if p.role == "install":
                k = (p.name, tuple(np.round(p.at, 6)), p.side)
                assert k not in seen, (s.index, k)
                seen.add(k)


def test_every_part_has_a_step(guide):
    """Everything in the finished cell is installed somewhere, except the room's table and the
    screw meshes (screws are drawn per hole from the fasteners)."""
    SH, _ = G.read_shots()
    furniture = set(G.read_globals()["TABLE"])
    have = {p.stem for p in (G.CAD_DIR / G.MODELS).glob("*.stl")}
    names = {p.name for s in guide.steps for p in s.parts if p.role == "install"}
    final = {e if isinstance(e, str) else e["n"] for e in SH["all"]["new"]}
    missing = sorted(n for n in final if n in have and n not in names and n not in furniture)
    assert missing == ["sys_screws"]


def test_one_sided_steps_and_mirrored_pairs(guide):
    by = {s.index: s for s in guide.steps}
    wrist = {p.name for p in by[8].parts}
    assert {"wristL_mount", "wristR_mount"} <= wrist
    left = by[11]
    assert all(not p.name.endswith("_R") and p.side in ("", "L") for p in left.parts)
    for p in left.parts:
        for h in p.holes:
            assert h[1] > 0


def test_bench_steps_place_nothing(guide):
    for s in guide.steps:
        if s.where == "bench":
            assert s.parts == [] and all(c.kind == "manual" for c in s.checks)


def test_touch_checks_are_board_holes(guide):
    for s in guide.steps:
        holes = [tuple(h[:3]) for p in s.parts for h in p.holes]
        for c in s.checks:
            if c.kind == "touch":
                assert tuple(c.point) in holes and c.tol > 0


def test_registration_holes_are_bare(guide):
    """The registration holes stay uncovered in every step: no part's footprint near the board
    comes within 15 mm of them (mesh vertices below 30 mm)."""
    pts = np.array([r["point"] for r in guide.registration])
    for s in guide.steps:
        for p in s.parts:
            if p.name in G.PROCEDURAL:
                continue
            v, _ = G.mesh_mm(p.name)
            v = v / 1000 + np.array(p.at)
            low = v[(v[:, 2] < 0.03) & (v[:, 2] > -0.002)]     # on the board top, not under the table
            if not len(low):
                continue
            d = np.linalg.norm(low[None, :, :2] - pts[:, None, :2], axis=2).min(1)
            assert (d > 0.015).all(), (s.index, p.name, d)


def test_parse_fasteners():
    f = G.parse_fasteners("12 screws 1/4-20 x 3/4 in")
    assert [(x.kind, x.thread, round(x.length_mm, 2), x.count) for x in f] == [("screw", "1/4-20", 19.05, 12)]
    f = G.parse_fasteners("3 M5 x 30 mm screws, nuts and washers")
    assert [(x.kind, x.thread, x.count) for x in f] == [("screw", "M5", 3), ("washer", None, 3), ("nut", "M5", 3)]
    assert f[0].length_mm == 30
    f = G.parse_fasteners("2 screws M4 x 12 mm with washers")
    assert [(x.kind, x.thread, x.length_mm) for x in f] == [("screw", "M4", 12.0), ("washer", None, None)]
    assert G.parse_fasteners("3 mm hex key") == [] and G.parse_fasteners("crimp tool and blue fork terminals") == []
    assert [x.kind for x in G.parse_fasteners("12 washers")] == ["washer"]


def test_grid_hole_counting():
    """The manual counts rows from a board edge, holes from the seam: row 4 from the back is the arm base line."""
    back = G.board_grid_hole(0, 0, True)[0] - (L.BOARDS["x"][1] - L.BOARDS["x"][0])
    assert np.isclose(back + 4 * G.IN, 0.0)        # step 5: base 4 in from the back edge, on x = 0
    assert np.allclose(G.board_grid_hole(3, 10, False)[1], -0.254)
