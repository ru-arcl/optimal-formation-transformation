"""Integrity of the built-in scenario data (optimal_formation/data/maps) and of maps.py."""
from __future__ import annotations

import doctest
import json
import re
import subprocess
import sys
from pathlib import Path

import pytest

from optimal_formation import maps
from optimal_formation.maps import (band_candidate_cells, band_holes, cell_id, generic_holes, id_cell,
                                    is_connected, list_maps, load_map)

REPO = Path(__file__).resolve().parents[1]
ALL = list_maps()
WITH_STAGES = [m for m in ALL if load_map(m).stages]
BAND = [m for m in ALL if load_map(m).holes.kind == "random_band"]

# id -> (rows, cols, hole kind, agents per stage)
EXPECTED = {
    "paper-example": (6, 7, "fixed", [6]),
    "uiuc": (21, 21, "none", [27, 27, 27, 27]),
    "uiuc2": (21, 21, "none", [8, 8, 8, 8]),
    "cambridge-champaign": (28, 72, "random_band", [155, 155]),
    "cambridge-champaign-video": (28, 72, "fixed", [155, 155]),
    "siebel-talbot": (28, 72, "random_band", [93, 93]),
    "urbana-maui": (28, 59, "random_band", [114, 114]),
    "champaign-pittsburgh": (28, 68, "random_band", [153, 153]),
    "evanston-cambridge": (30, 61, "random_band", [132, 132]),
    "minnesota-cambridge": (28, 67, "random_band", [146, 146]),
    "buffalo-boston": (30, 50, "random_band", [97, 97]),
    "test-start-end": (21, 21, "none", [40]),
    "generic-grid-21x21": (21, 21, "fixed", []),
    "example-graph2": (5, 6, "fixed", []),
}

# Graph.createGeneric2DGridGraphWithHoles(rows, cols, dc) after Math.random's generator was
# re-seeded with setSeed(1) / setSeed(3), recorded from the original code on JDK 17 (vertex ids).
JAVA_BAND = {
    (28, 72, 1): [870, 876, 897, 902, 903, 907, 909, 910, 911, 916, 919, 920, 947, 949, 952, 956, 960, 962,
                  968, 970, 973, 980, 993, 1000, 1007, 1023, 1025, 1031, 1044, 1048, 1056, 1065, 1080, 1091,
                  1092, 1094, 1095, 1101, 1110, 1111, 1115, 1133, 1138, 1142, 1144, 1146, 1150, 1153, 1155,
                  1161, 1167, 1170, 1213, 1217, 1220],
    (30, 50, 1): [606, 612, 633, 638, 639, 643, 645, 646, 647, 652, 655, 656, 661, 663, 666, 670, 674, 676,
                  682, 684, 687, 694, 707, 714, 715, 717, 721, 723, 736, 740, 748, 757, 761, 762, 764, 765,
                  771, 772, 780, 781, 785, 801, 803, 808, 809, 812, 814, 815, 816, 818, 820, 861, 865, 868],
    (28, 59, 3): [710, 716, 733, 740, 741, 757, 759, 762, 764, 773, 774, 778, 780, 786, 791, 796, 804, 814,
                  815, 819, 829, 833, 836, 837, 842, 845, 852, 856, 862, 869, 890, 891, 894, 895, 911, 919,
                  932, 940, 943, 947, 948, 950, 955, 956, 965, 979, 983, 997, 1002, 1007, 1013, 1014],
}


# --------------------------------------------------------------------------- inventory
def test_inventory():
    assert sorted(EXPECTED) == ALL


@pytest.mark.parametrize("mid", ALL)
def test_dimensions_and_counts(mid):
    m = load_map(mid)
    rows, cols, kind, ns = EXPECTED[mid]
    assert (m.id, m.rows, m.cols, m.holes.kind) == (mid, rows, cols, kind)
    assert [s.n for s in m.stages] == ns
    assert m.title and m.gui and m.source
    assert m.raw["schema_version"] == 1


# --------------------------------------------------------------------------- per-stage integrity
@pytest.mark.parametrize("mid", WITH_STAGES)
def test_stage_integrity(mid):
    m = load_map(mid)
    holes = set(m.hole_cells())
    for s in m.stages:
        assert len(s.starts) == len(s.goals) == s.n > 0
        for x, y in s.starts + s.goals:
            assert 0 <= x < m.cols and 0 <= y < m.rows
        assert len(set(s.starts)) == s.n, f"{s.name}: duplicate start"
        assert len(set(s.goals)) == s.n, f"{s.name}: duplicate goal"
        assert not holes & set(s.starts + s.goals), f"{s.name}: start/goal on a hole"
        assert s.source["method"] == s.name and s.source["file"].endswith("FormationControlSystem.java")


@pytest.mark.parametrize("mid", [m for m in WITH_STAGES if load_map(m).cycle])
def test_cycles_chain(mid):
    """The GUI loops the stages on one graph; goals of stage k are the starts of stage k+1."""
    st = load_map(mid).stages
    assert len(st) >= 2
    for k, s in enumerate(st):
        assert set(s.goals) == set(st[(k + 1) % len(st)].starts), (s.name, st[(k + 1) % len(st)].name)


@pytest.mark.parametrize("mid", BAND)
def test_band_never_hits_agents(mid):
    """No start/goal lies where the random band (original, with aliasing) could put a hole."""
    m = load_map(mid)
    p = m.holes.params
    cand = set(band_candidate_cells(m.rows, m.cols, "original", p["y_min"], p["y_count"], p["x_count"]))
    for s in m.stages:
        assert not cand & set(s.starts + s.goals)
    assert m.holes.source["method"].startswith("createGeneric2DGridGraphWithHoles")


@pytest.mark.parametrize("mid", [m for m in ALL if load_map(m).holes.kind == "fixed"])
def test_fixed_holes(mid):
    m = load_map(mid)
    cells = m.hole_cells()
    assert len(set(cells)) == len(cells) > 0
    assert all(0 <= x < m.cols and 0 <= y < m.rows for x, y in cells)
    assert is_connected(m.rows, m.cols, cells)


# --------------------------------------------------------------------------- specific facts
def test_paper_example():
    m = load_map("paper-example")
    assert m.hole_cells() == [(3, 1), (4, 1), (4, 2), (2, 3), (3, 5)]
    s = m.stage("createExampleGridSystem")
    assert s.starts == tuple((0, i) for i in range(6))
    assert s.goals == tuple((6, i) for i in range(6))
    assert len(m.vertices()) == 42 - 5


def test_generic_and_example2_patterns():
    assert load_map("generic-grid-21x21").hole_cells() == generic_holes(21, 21)
    assert len(generic_holes(21, 21)) == 23
    assert load_map("example-graph2").hole_cells() == [(2, 1), (3, 1), (3, 2), (1, 3)]


def test_name_inversion_quirks():
    """Method names do not always match the data (documented quirks)."""
    st = load_map("siebel-talbot").stage("doTalToSie")
    assert st.label == "SIEBEL -> TALBOT"
    assert min(y for _, y in st.starts) >= 18 and max(y for _, y in st.goals) <= 9  # bottom word -> top word
    ce = load_map("evanston-cambridge").stage("doCE")
    assert ce.label == "EVANSTON -> CAMBRIDGE"
    assert max(y for _, y in ce.starts) <= 9 and min(y for _, y in ce.goals) >= 20
    cc = load_map("cambridge-champaign")
    assert cc.gui["button"] == "CHAMPAIGN - CAMBRIDGE" and cc.stages[0].label.startswith("CAMBRIDGE")
    assert load_map("buffalo-boston").gui["exposed"] is False


def test_start_goal_overlaps():
    u = load_map("uiuc")
    utoc = u.stage("doUtoC")
    assert sum(s == g for s, g in utoc.pairs()) == 19
    assert set(u.stage("doUtoI").starts) & set(u.stage("doUtoI").goals) == {(10, 16)}


def test_instance_and_lookup():
    m = load_map("uiuc2")
    inst = m.instance("doItoU2")
    assert (inst.rows, inst.cols, inst.holes, inst.stage) == (21, 21, (), "doItoU2")
    assert inst.starts == m.stages[1].starts
    with pytest.raises(KeyError):
        m.stage("nope")
    with pytest.raises(KeyError):
        load_map("nope")
    with pytest.raises(ValueError):
        m.hole_cells(compat="bogus")


def test_id_helpers():
    assert cell_id(0, 0, 7) == 1 and cell_id(6, 5, 7) == 42
    assert id_cell(42, 7) == (6, 5)
    assert id_cell(cell_id(60, 12, 50), 50) == (10, 13)  # getId aliasing (no bounds check)


# --------------------------------------------------------------------------- band generator
@pytest.mark.parametrize("key", sorted(JAVA_BAND))
def test_band_holes_match_java(key):
    rows, cols, seed = key
    got = sorted(cell_id(x, y, cols) for x, y in band_holes(rows, cols, seed, compat="original"))
    assert got == JAVA_BAND[key]


def test_band_holes_fixed_vs_original():
    assert band_holes(28, 72, 7, compat="fixed") == band_holes(28, 72, 7, compat="original")
    orig = band_holes(30, 50, 1, compat="original")
    fixed = band_holes(30, 50, 1, compat="fixed")
    assert any(y == 17 for _, y in orig)                  # aliased into row 17 (issue Q8)
    assert all(12 <= y <= 16 and x < 50 for x, y in fixed)


@pytest.mark.parametrize("mid", BAND)
def test_band_holes_deterministic_and_valid(mid):
    m = load_map(mid)
    assert m.hole_cells() == m.hole_cells(seed=maps.DEFAULT_BAND_SEED)
    for seed in range(1, 6):
        for compat in ("fixed", "original"):
            h = m.hole_cells(seed=seed, compat=compat)
            assert h == m.hole_cells(seed=seed, compat=compat)
            assert 0 < len(h) <= m.holes.params["attempts"] and len(set(h)) == len(h)
            assert is_connected(m.rows, m.cols, h)
            for s in m.stages:
                assert not set(h) & set(s.starts + s.goals)


# --------------------------------------------------------------------------- video map
def test_video_map():
    v = load_map("cambridge-champaign-video")
    base = load_map("cambridge-champaign")
    assert [(s.name, s.starts, s.goals) for s in v.stages] == [(s.name, s.starts, s.goals) for s in base.stages]
    holes = v.hole_cells()
    assert len(holes) == 45 and all(12 <= y <= 16 for _, y in holes)
    assert is_connected(v.rows, v.cols, holes)
    assert v.expected["makespans"] == [28, 27]
    assert [(mt["stage"], mt["step"]) for mt in v.expected["meets"]] == [(0, 18), (1, 21)]


def test_video_states():
    """The per-step occupancy sets read off the video are consistent with unit moves."""
    nx = pytest.importorskip("networkx")
    v = load_map("cambridge-champaign-video")
    holes = set(v.hole_cells())
    legs = v.raw["video"]["legs"]
    assert [leg["makespan"] for leg in legs] == v.expected["makespans"]
    for li, leg in enumerate(legs):
        st = [frozenset(map(tuple, s)) for s in leg["states"]]
        assert len(st) == leg["makespan"] + 1 == len(leg["frames"])
        assert st[0] == set(v.stages[li].starts) and st[-1] == set(v.stages[li].goals)
        meets = {mt["step"] for mt in leg["meets"]}
        for t, s in enumerate(st):
            assert not s & holes
            assert len(s) == (154 if t in meets else 155)
        for t in range(1, len(st)):
            a, b = st[t - 1], st[t]
            if len(a) != len(b):
                continue  # around a meet; checked by the extraction tool with multiplicities
            g = nx.Graph()
            g.add_nodes_from((("a", c) for c in a), bipartite=0)
            g.add_nodes_from((("b", c) for c in b), bipartite=1)
            for x, y in a:
                for q in ((x, y), (x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                    if q in b:
                        g.add_edge(("a", (x, y)), ("b", q))
            mt = nx.bipartite.maximum_matching(g, top_nodes=[("a", c) for c in a])
            assert len(mt) // 2 == len(a), (li, t)


# --------------------------------------------------------------------------- hygiene / provenance
# built from pieces so that this file itself contains no local-looking path
LOCAL_PATH = "(" + "|".join(re.escape("/" + d + "/") for d in ("home", "tmp", "Users")) + ")"


def test_json_has_no_local_paths():
    for p in maps.MAPS_DIR.glob("*.json"):
        text = p.read_text(encoding="utf-8")
        assert not re.search(LOCAL_PATH, text), p.name
        assert json.loads(text)["id"] == p.stem


def test_doctests():
    assert doctest.testmod(maps).failed == 0


SRC = REPO / "original" / "java" / "src" / "projects" / "formation"


@pytest.mark.skipif(not (SRC / "system" / "FormationControlSystem.java").exists(),
                    reason="verbatim original sources not present")
def test_json_in_sync_with_original_sources():
    for mid in ALL:
        m = load_map(mid)
        for src in [m.source] + [s.source for s in m.stages]:
            if src.get("file", "").startswith("original/"):
                assert (REPO / src["file"]).exists(), src["file"]
    r = subprocess.run([sys.executable, str(REPO / "original" / "tools" / "extract_maps.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_build_graph_matches_graph_builders():
    graph = pytest.importorskip("optimal_formation.graph")
    from optimal_formation._java import JavaRandom

    def same(a, b):
        return a.vertex_ids() == b.vertex_ids() and a.adjacency() == b.adjacency()

    assert same(load_map("paper-example").build_graph(), graph.create_example_generic_2d_grid_graph())
    assert same(load_map("example-graph2").build_graph(), graph.create_example_generic_2d_grid_graph2())
    assert same(load_map("generic-grid-21x21").build_graph(), graph.create_generic_2d_grid_graph(21, 21))
    assert len(load_map("uiuc").build_graph()) == 441
    for mid in ("urbana-maui", "cambridge-champaign"):
        m = load_map(mid)
        for compat in ("original", "fixed"):
            ref = graph.create_generic_2d_grid_graph_with_band_holes(m.rows, m.cols, JavaRandom(3), compat=compat)
            assert same(m.build_graph(seed=3, compat=compat), ref), (mid, compat)
