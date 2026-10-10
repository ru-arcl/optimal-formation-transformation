"""Tests for optimal_formation.graph, .bfs and .matching.

Exactness against the original Java code (reference configuration, docs/DESIGN.md sec. 6):

* ``original/java/probe/GraphProbe.java`` drives the original ``Graph`` / ``BFS`` /
  ``FormationControlSystem`` classes (both the centralized and the distributed package) and
  prints adjacency iteration orders, random holes, random start/goal sets (``Math.random()``
  re-seeded like the golden recorder), all-pairs BFS paths and Lemma-6-style ``bfsStopper``
  searches on random digraphs built with ``addDirectedEdge`` / ``decrementEdgeCount`` /
  ``removeVertex``. Recorded outputs (sha256 of the canonical JSON; small ones verbatim) are
  in ``tests/fixtures/java_orders/graph_probe.json``.
* ``original/java/probe/MatcherProbe.java`` runs the reconstructed ``BipartiteMatcher`` stub in
  both tie-break modes on >= 600 random weight matrices with many ties
  (``tests/fixtures/java_orders/matcher.json``); the matrices are regenerated from their seeds.

Live variants (``pytest.mark.java``) need a JDK (see test_java_emulation.find_java_home) and
the compiled original code + stubs (``$ORIGINAL_CLASSES``, default ``original/java/classes``, which
the tests build with ``original/java/build.sh`` through ``java_bridge.ensure_built`` when it is
missing or stale).

Re-record (needs both)::

    original/java/build.sh && python tests/test_graph_bfs_matching.py record
"""
from __future__ import annotations

import hashlib
import itertools
import json
import os
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import pytest

ROOT = Path(__file__).resolve().parent.parent
for p in (str(ROOT), str(ROOT / "tests")):
    if p not in sys.path:
        sys.path.insert(0, p)

from optimal_formation._java import (  # noqa: E402
    JavaArrayIndexOutOfBoundsException,
    JavaNullPointerException,
    JavaRandom,
    OriginalCodeError,
    OriginalCodeHang,
    math_random_generator,
)
from optimal_formation.bfs import (  # noqa: E402
    bfs_stopper,
    bfs_stopper2,
    compute_all_pairs_shortest_paths,
    compute_shortest_paths,
    walk_parents,
)
from optimal_formation.graph import (  # noqa: E402
    Graph,
    StartGoalSets,
    create_2d_grid_graph,
    create_example_generic_2d_grid_graph,
    create_example_generic_2d_grid_graph2,
    create_generic_2d_grid_graph,
    create_generic_2d_grid_graph_with_band_holes,
    create_generic_2d_grid_graph_with_holes,
    grid_with_holes,
    random_grid_instance,
)
from optimal_formation.matching import BipartiteMatcher, max_weight_matching, min_cost_matching  # noqa: E402
from test_java_emulation import _bits, build_probe, find_java_home, run_java  # noqa: E402

FIXTURES = ROOT / "tests" / "fixtures" / "java_orders"
GENERATOR_VERSION = 1


def _original_classes() -> Optional[Path]:
    """Compiled original code + stubs: ``$ORIGINAL_CLASSES``, else ``original/java/classes``
    (output of ``original/java/build.sh``)."""
    p = Path(os.environ.get("ORIGINAL_CLASSES", str(ROOT / "original" / "java" / "classes")))
    return p if (p / "common" / "util" / "BipartiteMatcher.class").is_file() else None


# ---------------------------------------------------------------------------
# GraphProbe commands: generator and Python counterpart
# ---------------------------------------------------------------------------


def gen_dg_ops(r: JavaRandom, k: int, head_fan: int) -> Tuple[str, List[int], int]:
    """Random multi-digraph history on vertices 1..k (+ a Lemma-6-like head 0 with
    ``head_fan`` out-edges): addDirectedEdge / decrementEdgeCount / removeVertex.
    Decrements hit edges that are present, except (in ~1/7 of the histories) one
    decrement of a stale or unknown edge (the original then throws
    NullPointerException or silently keeps a stale count)."""
    ops: List[str] = []
    jcount: Dict[Tuple[int, int], int] = {}  # Java edgeCountMap (survives removeVertex)
    present = set()  # edges currently in the adjacency sets
    steps = r.next_int(4 * k + 1) + k
    invalid_at = r.next_int(steps) if r.next_int(7) == 0 else -1
    for step in range(steps):
        u = 19 if step == invalid_at else r.next_int(19)
        if u < 11 or not jcount:
            a, b = 1 + r.next_int(k), 1 + r.next_int(k)
            ops.append("e:%d:%d" % (a, b))
            jcount[(a, b)] = jcount.get((a, b), 0) + 1
            present.add((a, b))
        elif u < 18 or u == 19:
            pool = sorted(present) if (u < 18 and present) else sorted(jcount)
            if u == 19 and r.next_int(2):
                pool = [(1 + r.next_int(k), 1 + r.next_int(k))]
            a, b = pool[r.next_int(len(pool))]
            ops.append("d:%d:%d" % (a, b))
            c = jcount.get((a, b))
            if c is None or (c == 1 and not any(e[0] == a for e in present)):
                break  # Java throws here; nothing after it matters
            if c == 1:
                del jcount[(a, b)]
                present.discard((a, b))
            else:
                jcount[(a, b)] = c - 1
        else:
            x = 1 + r.next_int(k)
            ops.append("x:%d" % x)
            present = {e for e in present if x not in e}
    if head_fan:
        for _ in range(head_fan):
            ops.append("e:0:%d" % (1 + r.next_int(max(k, 1))))
    targets = sorted({1 + r.next_int(k) for _ in range(1 + r.next_int(min(k, 12)))})
    root = 0 if head_fan else 1 + r.next_int(k)
    return ",".join(ops), targets, root


def gen_commands(seed0: int, count: int) -> List[str]:
    cmds = ["example", "example2", "grid 1 1", "grid 1 5", "grid 5 1", "grid 2 2", "grid 6 7", "grid 21 21",
            "grid 28 72", "grid 30 50", "grid 17 33", "generic 21 21", "generic 12 16", "generic 5 6"]
    r = JavaRandom(seed0)
    for k in range(count):
        u = k % 7
        if u == 0:
            cmds.append("grid %d %d" % (1 + r.next_int(40), 1 + r.next_int(80)))
        elif u == 1:
            v = "cs" if r.next_int(2) else "ds"
            rows, cols = 2 + r.next_int(25), 2 + r.next_int(30)
            pct = [0.1, 0.2, 0.2, 0.35, 0.5][r.next_int(5)]
            cmds.append("holes %s %d %d %s %d" % (v, rows, cols, pct, r.next_int(1 << 30)))
            if not _terminates(cmds[-1]):
                cmds.pop()  # the original would loop forever
        elif u == 2:
            rows, cols = [(28, 72), (28, 59), (28, 68), (30, 61), (28, 67), (30, 50), (17, 20)][r.next_int(7)]
            cmds.append("band %d %d %d" % (rows, cols, r.next_int(1 << 30)))
        elif u == 3 or u == 4:
            v = "cs" if r.next_int(2) else "ds"
            rows, cols = 3 + r.next_int(20), 3 + r.next_int(20)
            if r.next_int(3) == 0:
                rows = cols = 21
            holes = r.next_int(2)
            nmax = max(1, (rows * cols) // (3 if v == "cs" else 4) // (2 if holes else 1))
            n = 1 + r.next_int(min(nmax, 40))
            apsp = 1 if (u == 4 or n <= 12) else 0
            cmds.append("inst %s %d %d %d %d %d %d" % (v, rows, cols, n, holes, r.next_int(1 << 30), apsp))
            if not _terminates(cmds[-1]):
                cmds.pop()  # the original would loop forever (rows/cols swap, Q7/Q11)
        elif u == 5:
            kk = 2 + r.next_int(30)
            ops, targets, root = gen_dg_ops(r, kk, r.next_int(3) and r.next_int(120))
            cmds.append("dg %d %s %s" % (root, ",".join(map(str, targets)), ops))
        else:
            kk = 2 + r.next_int(15)
            edges = []
            for _ in range(r.next_int(3 * kk) + kk):
                a, b = 1 + r.next_int(kk), 1 + r.next_int(kk)
                edges += ["e:%d:%d" % (a, b), "e:%d:%d" % (b, a)]
            m = 1 + r.next_int(min(kk, 6))
            srcs = [1 + r.next_int(kk) for _ in range(m)]
            tgts = sorted({1 + r.next_int(kk) for _ in range(m)})
            if len(tgts) == m and len(set(srcs)) == m:
                cmds.append("apsp %s %s %s" % (",".join(map(str, srcs)), ",".join(map(str, tgts)), ",".join(edges)))
    return cmds


def _terminates(cmd: str) -> bool:
    """Whether the original terminates on this command (else the probe would hang)."""
    try:
        run_python_command(cmd, raise_hang=True)
    except OriginalCodeHang:
        return False
    return True


def _graph_json(g: Graph) -> Dict[str, Any]:
    return {"vertices": sorted(g.vertex_ids()), "adj": [[k, v] for k, v in g.adjacency().items()]}


def _build_ops(ops: str) -> Graph:
    g = Graph()
    if ops:
        for op in ops.split(","):
            p = op.split(":")
            if p[0] == "e":
                g.add_directed_edge(int(p[1]), int(p[2]))
            elif p[0] == "d":
                g.decrement_edge_count(int(p[1]), int(p[2]))
            else:
                g.remove_vertex(int(p[1]))
    return g


def run_python_command(line: str, raise_hang: bool = False) -> Dict[str, Any]:
    """Python counterpart of one GraphProbe command (same JSON structure)."""
    a = line.split()
    out: Dict[str, Any] = {"cmd": " ".join(a)}
    rng: Optional[JavaRandom] = None
    try:
        cmd = a[0]
        if cmd in ("grid", "generic", "example", "example2"):
            if cmd == "grid":
                g = create_2d_grid_graph(int(a[1]), int(a[2]), compat="original")
            elif cmd == "generic":
                g = create_generic_2d_grid_graph(int(a[1]), int(a[2]), compat="original")
            elif cmd == "example":
                g = create_example_generic_2d_grid_graph()
            else:
                g = create_example_generic_2d_grid_graph2()
            out.update(_graph_json(g))
        elif cmd == "holes":
            rng = math_random_generator(int(a[5]))
            out.update(_graph_json(create_generic_2d_grid_graph_with_holes(
                int(a[2]), int(a[3]), float(a[4]), rng, compat="original")))
        elif cmd == "band":
            rng = math_random_generator(int(a[3]))
            out.update(_graph_json(create_generic_2d_grid_graph_with_band_holes(
                int(a[1]), int(a[2]), rng, compat="original")))
        elif cmd == "inst":
            cs = a[1] == "cs"
            rows, cols, n, holes, seed, apsp = int(a[2]), int(a[3]), int(a[4]), a[5] == "1", int(a[6]), a[7] == "1"
            rng = math_random_generator(seed)
            g, sg = random_grid_instance(rows, cols, n, holes=holes, rng=rng,
                                         variant="central" if cs else "distributed", compat="original")
            out["vertices"] = sorted(g.vertex_ids())
            out["startSet"] = sg.start_order()
            out["endSet"] = sg.goal_order()
            if cs:
                sources, targets = sg.start_order(), sg.goal_order()
            else:
                out["starts"], out["goals"] = list(sg.starts), list(sg.goals)
                sources, targets = sg.starts, sg.goals
            if apsp:
                out["pss"] = compute_all_pairs_shortest_paths(g, sources, targets, compat="original")
        elif cmd == "dg":
            g = _build_ops(a[3] if len(a) > 3 else "")
            out.update(_graph_json(g))
            root = int(a[1])
            targets = [int(t) for t in a[2].split(",")]
            first = bfs_stopper(g, root, targets)
            out["first"] = [] if first is None else [first]
            out["all"] = sorted(bfs_stopper2(g, root, targets, len(targets)))
        elif cmd == "apsp":
            g = _build_ops(a[3] if len(a) > 3 else "")
            out["pss"] = compute_all_pairs_shortest_paths(
                g, [int(x) for x in a[1].split(",")], [int(x) for x in a[2].split(",")], compat="original")
        else:
            raise ValueError(cmd)
    except OriginalCodeError as e:
        if raise_hang and isinstance(e, OriginalCodeHang):
            raise
        return {"error": e.java_name}
    if rng is not None:
        out["next"] = _bits(rng.random())
    return out


def normalize_java(rec: Dict[str, Any]) -> Dict[str, Any]:
    rec = dict(rec)
    cmd = rec.get("cmd", "").split()
    if "next" in rec and cmd and cmd[0] not in ("holes", "band", "inst"):
        del rec["next"]  # Math.random() not seeded for these commands
    if "all" in rec:
        rec["all"] = sorted(rec["all"])
    return rec


def digest(obj: Any) -> str:
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(",", ":")).encode()).hexdigest()[:24]


# ---------------------------------------------------------------------------
# Matcher matrices
# ---------------------------------------------------------------------------


def gen_matrix(seed: int) -> List[List[float]]:
    """Weight matrices like the call sites (10000 - path length), many with ties."""
    r = JavaRandom(seed * 104729 + 3)
    kind = seed % 6
    n = 1 + r.next_int(9) if seed % 4 == 0 else 2 + r.next_int(39)
    if seed % 50 == 7:
        n = 60 + r.next_int(21)
    if kind == 0:  # tie-heavy small path lengths
        cost = [[float(r.next_int(4)) for _ in range(n)] for _ in range(n)]
    elif kind == 1:  # Manhattan distances between random distinct grid cells (realistic)
        side = 3 + int((2 * n) ** 0.5) + 1
        cells: List[int] = []
        while len(cells) < 2 * n:
            c = r.next_int(side * side)
            if c not in cells:
                cells.append(c)
        s, t = cells[:n], cells[n:]
        cost = [[float(abs(a // side - b // side) + abs(a % side - b % side)) for b in t] for a in s]
    elif kind == 2:  # wide integer range
        cost = [[float(r.next_int(1000)) for _ in range(n)] for _ in range(n)]
    elif kind == 3:  # constant (every permutation optimal)
        c = float(r.next_int(50))
        cost = [[c] * n for _ in range(n)]
    elif kind == 4:  # real-valued, possibly negative weights
        cost = [[(r.next_int(20050000) - 50000) / 1000.0 for _ in range(n)] for _ in range(n)]
    else:  # block structure: two values only
        cost = [[float(2 * r.next_int(2)) for _ in range(n)] for _ in range(n)]
    return [[10000.0 - c for c in row] for row in cost]


def matcher_input(seeds: List[int]) -> str:
    parts = [str(len(seeds))]
    for s in seeds:
        m = gen_matrix(s)
        parts.append(str(len(m)))
        parts.extend(" ".join(repr(w) for w in row) for row in m)
    return "\n".join(parts) + "\n"


def parse_matcher_output(text: str) -> List[Tuple[List[int], List[int]]]:
    lines = [ln.split() for ln in text.splitlines() if ln.strip()]
    out = []
    for h, lx in zip(lines[0::2], lines[1::2]):
        assert h[0] == "H" and lx[0] == "L"
        out.append(([int(x) for x in h[1:]], [int(x) for x in lx[1:]]))
    return out


MATCHER_SEEDS = list(range(600))

# ---------------------------------------------------------------------------
# Fixture-based tests
# ---------------------------------------------------------------------------


def _load(name: str) -> Any:
    with open(FIXTURES / name) as f:
        return json.load(f)


def test_graph_probe_fixtures():
    data = _load("graph_probe.json")
    assert data["generator_version"] == GENERATOR_VERSION
    bad = []
    for rec in data["records"]:
        got = run_python_command(rec["cmd"])
        if digest(got) != rec["sha"] or ("out" in rec and got != rec["out"]):
            bad.append(rec["cmd"][:80])
    assert not bad, bad[:10]
    kinds = {r["cmd"].split()[0] for r in data["records"]}
    assert kinds >= {"grid", "generic", "example", "holes", "band", "inst", "dg", "apsp"}


def test_matcher_fixtures():
    data = _load("matcher.json")
    assert len(data["records"]) >= 500
    for rec in data["records"]:
        w = gen_matrix(rec["seed"])
        assert max_weight_matching(w, "hungarian") == rec["H"], rec["seed"]
        assert max_weight_matching(w, "lexmin") == rec["L"], rec["seed"]


def test_matcher_optimal_vs_scipy():
    scipy_opt = pytest.importorskip("scipy.optimize")
    import numpy as np

    ties = 0
    for seed in MATCHER_SEEDS:
        w = gen_matrix(seed)
        n = len(w)
        arr = np.array(w)
        rows, cols = scipy_opt.linear_sum_assignment(arr, maximize=True)
        best = arr[rows, cols].sum()
        for mode in ("hungarian", "lexmin"):
            m = max_weight_matching(w, mode)
            assert sorted(m) == list(range(n))
            assert abs(sum(w[i][m[i]] for i in range(n)) - best) <= 1e-6 * max(1.0, abs(best))
        if max_weight_matching(w, "hungarian") != max_weight_matching(w, "lexmin"):
            ties += 1
    assert ties > 50  # the corpus really exercises tie-breaking


def test_lexmin_is_lexicographically_smallest_bruteforce():
    for seed in MATCHER_SEEDS:
        w = gen_matrix(seed)
        n = len(w)
        if n > 7:
            continue
        best = max(sum(w[i][p[i]] for i in range(n)) for p in itertools.permutations(range(n)))
        lex = min(list(p) for p in itertools.permutations(range(n))
                  if abs(sum(w[i][p[i]] for i in range(n)) - best) <= 1e-9 * 20000)
        assert max_weight_matching(w, "lexmin") == lex


def test_matcher_api():
    bm = BipartiteMatcher(0)
    assert bm.get_matching() == [] and bm.get_matching("lexmin") == []
    with pytest.raises(ValueError):
        BipartiteMatcher(2).set_weight(0, 0, float("nan"))
    with pytest.raises(ValueError):
        BipartiteMatcher(1).get_matching("bogus")
    # constant matrix: hungarian gives the identity, lexmin too
    assert max_weight_matching([[1.0] * 4 for _ in range(4)]) == [0, 1, 2, 3]
    # min_cost_matching = original call pattern on path lengths
    assert min_cost_matching([[1, 2], [1, 5]]) == [1, 0]


# ---------------------------------------------------------------------------
# Unit tests: graph
# ---------------------------------------------------------------------------


def test_grid_ids_and_coords():
    g = create_2d_grid_graph(3, 4)
    assert g.get_id(0, 0) == 1 and g.get_id(3, 2) == 12
    assert g.xy(6) == (1, 1)
    assert len(g) == 12 and g.neighbors(1) == (2, 5)
    # cols = 72: id +- 72 share a HashSet bucket; insertion order (id-cols before id+cols) decides
    g72 = create_2d_grid_graph(3, 72)
    v = g72.get_id(5, 1)
    assert g72.neighbors(v) == (v - 72, v + 72, v - 1, v + 1)
    assert create_2d_grid_graph(3, 72, order="sorted").neighbors(v) == (v - 72, v - 1, v + 1, v + 72)


def test_example_graph_is_fig1():
    g = create_example_generic_2d_grid_graph()
    assert sorted(g.removed_cells()) == sorted([(3, 1), (4, 1), (4, 2), (2, 3), (3, 5)])
    assert grid_with_holes(6, 7, [(3, 1), (4, 1), (4, 2), (2, 3), (3, 5)]).adjacency() == g.adjacency()


def test_remove_vertex_deletes_empty_sets_and_recreates():
    g = Graph()
    g.add_directed_edge(1, 2)
    g.add_directed_edge(3, 2)
    g.add_directed_edge(2, 1)
    g.remove_vertex(2)
    assert not g.has_adjacency_set(1) and not g.has_adjacency_set(3)  # both became empty
    assert 2 not in g and 1 in g
    g.add_directed_edge(1, 4)  # fresh set
    assert g.neighbors(1) == (4,)
    # edge multiplicities (Lemma-6 DAG semantics)
    g.add_directed_edge(5, 6)
    g.add_directed_edge(5, 6)
    g.decrement_edge_count(5, 6)
    assert g.neighbors(5) == (6,)
    g.decrement_edge_count(5, 6)
    assert not g.has_adjacency_set(5)
    with pytest.raises(JavaNullPointerException):
        g.decrement_edge_count(5, 6)


def test_copy_evolves_identically():
    g = create_generic_2d_grid_graph(21, 21)
    h = g.copy()
    for vid in [5, 50, 200, 333]:
        g.remove_vertex(vid)
        h.remove_vertex(vid)
    assert g.adjacency() == h.adjacency() and g.vertex_ids() == h.vertex_ids()
    big = Graph()
    for t in range(1, 200):
        big.add_directed_edge(0, 64 * t)  # one giant tree bin
    c = big.copy()
    for t in range(1, 200, 3):
        big.remove_vertex(64 * t)
        c.remove_vertex(64 * t)
    assert big.neighbors(0) == c.neighbors(0)


def test_is_connected_without_vertex():
    g = create_2d_grid_graph(3, 3)
    assert g.is_connected_without_vertex(5)
    line = create_2d_grid_graph(1, 3)
    assert not line.is_connected_without_vertex(2)
    assert line.is_connected_without_vertex(1)
    iso = Graph()
    iso.add_vertex(7, (0, 0))
    assert iso.is_connected_without_vertex(7)
    with pytest.raises(JavaNullPointerException):
        iso.is_connected_without_vertex(7, compat="original")


def test_hole_generators():
    g = create_generic_2d_grid_graph_with_holes(21, 21, 0.2, math_random_generator(1))
    assert len(g) == 441 - 88
    # connected
    seen = {g.vertex_ids()[0]}
    stack = list(seen)
    while stack:
        v = stack.pop()
        for n in g.neighbors(v):
            if n not in seen:
                seen.add(n)
                stack.append(n)
    assert len(seen) == len(g)
    # removing every vertex: the last one is isolated -> NPE in the original (recorded on the JVM)
    with pytest.raises(JavaNullPointerException):
        create_generic_2d_grid_graph_with_holes(1, 2, 1.0, math_random_generator(1), compat="original")
    assert len(create_generic_2d_grid_graph_with_holes(2, 2, 1.0, math_random_generator(1), compat="fixed")) == 0
    # band: fixed == original on 72-column maps, differs (no aliasing) on narrower ones
    a = create_generic_2d_grid_graph_with_band_holes(28, 72, math_random_generator(5), compat="original")
    b = create_generic_2d_grid_graph_with_band_holes(28, 72, math_random_generator(5), compat="fixed")
    assert a.adjacency() == b.adjacency()
    c = create_generic_2d_grid_graph_with_band_holes(28, 50, math_random_generator(5), compat="fixed")
    assert all(12 <= y <= 16 for _, y in c.removed_cells())
    with pytest.raises(ValueError):
        create_generic_2d_grid_graph_with_holes(5, 5, 0.2, math_random_generator(1), compat="original", order="sorted")


def test_start_goal_sets_rules():
    g = create_example_generic_2d_grid_graph()
    cs = StartGoalSets(g, "central", compat="original")
    assert cs.add(0, 0, 6, 0)
    assert not cs.add(0, 0, 6, 1)  # start reused
    assert cs.add(6, 0, 0, 0)  # overlap S/T allowed in the centralized variant
    assert cs.add(1, 1, 1, 1)  # self pair allowed
    assert not cs.add(3, 1, 0, 1)  # hole
    assert cs.rejected == 2
    ds = StartGoalSets(g, "distributed", compat="original")
    assert ds.add(0, 0, 6, 0)
    assert not ds.add(6, 0, 0, 1)  # start is a goal
    assert ds.add(1, 1, 1, 1)
    # aliasing: x = cols wraps to the next row in original mode only
    al = StartGoalSets(g, "central", compat="original")
    assert al.add(7, 0, 0, 2)  # (7,0) aliases (0,1)
    assert al.starts == [g.get_id(0, 1)]
    fx = StartGoalSets(g, "central", compat="fixed")
    assert not fx.add(7, 0, 0, 2)
    st = StartGoalSets(g, "central", compat="fixed", strict=True)
    with pytest.raises(ValueError):
        st.add(3, 1, 0, 0)


def test_random_instance_fixed_equals_original_on_square_grids():
    for seed in range(5):
        for variant in ("central", "distributed"):
            g1, s1 = random_grid_instance(9, 9, 12, holes=True, seed=seed, variant=variant, compat="original")
            g2, s2 = random_grid_instance(9, 9, 12, holes=True, seed=seed, variant=variant, compat="fixed")
            assert g1.adjacency() == g2.adjacency()
            assert s1.starts == s2.starts and s1.goals == s2.goals
            assert s1.start_order() == s2.start_order()


def test_random_instance_infeasible():
    # distributed: S and T disjoint except self-pairs; each agent uses <= 2 of the 9 vertices,
    # so 5 agents always fit and 10 never do
    random_grid_instance(3, 3, 5, seed=1, variant="distributed", compat="original")
    with pytest.raises(OriginalCodeHang):
        random_grid_instance(3, 3, 10, seed=1, variant="distributed", compat="original")
    # non-square grid, original rows/cols swap: only x < rows, y < cols are drawn (Q7)
    with pytest.raises(OriginalCodeHang):
        random_grid_instance(2, 6, 5, seed=3, variant="central", compat="original")
    random_grid_instance(2, 6, 5, seed=3, variant="central", compat="fixed")
    with pytest.raises(ValueError):
        random_grid_instance(3, 3, 10, seed=1, variant="central", compat="fixed")
    # 9 vertices, 9 agents: feasible in the centralized variant (S and T may overlap)
    g, s = random_grid_instance(3, 3, 9, seed=1, variant="central", compat="fixed")
    assert sorted(s.starts) == list(range(1, 10)) and sorted(s.goals) == list(range(1, 10))


# ---------------------------------------------------------------------------
# Unit tests: BFS
# ---------------------------------------------------------------------------


def test_bfs_paths_are_shortest_and_follow_neighbor_order():
    g = create_example_generic_2d_grid_graph()
    s = g.get_id(0, 0)
    t = [g.get_id(6, y) for y in range(6)]
    paths = compute_shortest_paths(g, s, t)
    assert sorted(p[-1] for p in paths) == sorted(t)
    for p in paths:
        assert p[0] == s
        for a, b in zip(p, p[1:]):
            assert b in g.neighbors(a)
    nx = pytest.importorskip("networkx")
    G = nx.Graph([(a, b) for a, b in g.edges()])
    for p in paths:
        assert len(p) - 1 == nx.shortest_path_length(G, s, p[-1])


def test_bfs_source_is_target_and_stop_rules():
    g = create_2d_grid_graph(1, 4)  # 1 - 2 - 3 - 4
    ps = compute_shortest_paths(g, 2, [2, 4])
    assert ps == [[2], [2, 3, 4]]
    assert bfs_stopper(g, 1, [3, 4]) == [1, 2, 3]
    assert bfs_stopper(g, 1, [9]) is None
    assert bfs_stopper2(g, 1, [2, 3, 4], 2) == [[1, 2], [1, 2, 3]]
    assert walk_parents({1: 1, 2: 1, 3: 2}, 3) == [1, 2, 3]


def test_all_pairs_unreachable_target():
    g = Graph.from_edges([(1, 2), (3, 4)])
    with pytest.raises(JavaArrayIndexOutOfBoundsException):
        compute_all_pairs_shortest_paths(g, [1, 3], [2, 4], compat="original")
    pss = compute_all_pairs_shortest_paths(g, [1, 3], [2, 4], compat="fixed")
    assert pss == [[[1, 2], None], [None, [3, 4]]]


def test_bfs_missing_vertex_npe():
    g = Graph()
    g.add_directed_edge(1, 2)
    g.coords.pop(2)  # adjacency points at a non-vertex
    with pytest.raises(JavaNullPointerException):
        bfs_stopper(g, 1, [2])


# ---------------------------------------------------------------------------
# Live comparison with the original Java code
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def probe_cp(tmp_path_factory):
    jh = find_java_home()
    if jh is None:
        pytest.skip("no JDK found")
    if os.environ.get("ORIGINAL_CLASSES"):
        orig = _original_classes()
        if orig is None:
            pytest.fail("ORIGINAL_CLASSES=%s holds no compiled original code" % os.environ["ORIGINAL_CLASSES"])
    else:
        # build original/java/classes when missing or stale, as the differential tests do; a failed
        # build with a JDK present fails the test (java_bridge.JavaBuildError), it is never skipped
        from java_bridge import JavaUnavailable, ensure_built  # noqa: PLC0415

        try:
            ensure_built(str(jh / "bin" / "java"))
        except JavaUnavailable as e:
            pytest.skip(str(e))
        orig = _original_classes()
        assert orig is not None, "original/java/build.sh succeeded but left no classes"
    out = build_probe(tmp_path_factory.mktemp("probe"), orig)
    return "%s%s%s" % (out, os.pathsep, orig)


def run_graph_probe(cp: str, cmds: List[str]) -> List[Dict[str, Any]]:
    text = run_java(cp, ["GraphProbe"], "\n".join(cmds) + "\n")
    return [normalize_java(json.loads(line)) for line in text.splitlines() if line.strip()]


@pytest.mark.java
def test_live_graph_probe(probe_cp):
    cmds = gen_commands(777, 140)
    java = run_graph_probe(probe_cp, cmds)
    assert len(java) == len(cmds)
    bad = [c[:80] for c, j in zip(cmds, java) if run_python_command(c) != j]
    assert not bad, bad[:10]


@pytest.mark.java
def test_live_matcher(probe_cp):
    seeds = list(range(5000, 5150))
    got = parse_matcher_output(run_java(probe_cp, ["MatcherProbe"], matcher_input(seeds)))
    for s, (h, lx) in zip(seeds, got):
        w = gen_matrix(s)
        assert max_weight_matching(w, "hungarian") == h, s
        assert max_weight_matching(w, "lexmin") == lx, s


# ---------------------------------------------------------------------------
# Recording
# ---------------------------------------------------------------------------


def record() -> None:  # pragma: no cover - tool
    import tempfile

    orig = _original_classes()
    if orig is None:
        raise SystemExit("set ORIGINAL_CLASSES to the compiled original code + stubs")
    with tempfile.TemporaryDirectory() as tmp:
        cp = "%s%s%s" % (build_probe(Path(tmp), orig), os.pathsep, orig)
        cmds = gen_commands(2026, 700)
        java = run_graph_probe(cp, cmds)
        recs, bad = [], []
        for c, j in zip(cmds, java):
            py = run_python_command(c)
            if py != j:
                bad.append(c)
            rec: Dict[str, Any] = {"cmd": c, "sha": digest(j)}
            if len(json.dumps(j)) < 400:
                rec["out"] = j
            recs.append(rec)
        print("graph probe commands: %d, mismatches: %d %s" % (len(cmds), len(bad), [b[:60] for b in bad[:5]]))
        errors = sum(1 for j in java if "error" in j)
        print("java errors (expected for some dg/apsp histories): %d" % errors)
        with open(FIXTURES / "graph_probe.json", "w") as f:
            json.dump({"generator_version": GENERATOR_VERSION,
                       "jvm": "JDK 17.0.20.1, -XX:+UnlockExperimentalVMOptions -XX:hashCode=2",
                       "records": recs}, f, separators=(",", ":"))
        got = parse_matcher_output(run_java(cp, ["MatcherProbe"], matcher_input(MATCHER_SEEDS)))
        mrecs, mbad = [], []
        for s, (h, lx) in zip(MATCHER_SEEDS, got):
            w = gen_matrix(s)
            if max_weight_matching(w, "hungarian") != h or max_weight_matching(w, "lexmin") != lx:
                mbad.append(s)
            mrecs.append({"seed": s, "H": h, "L": lx})
        print("matrices: %d, mismatches: %d %s" % (len(mrecs), len(mbad), mbad[:10]))
        with open(FIXTURES / "matcher.json", "w") as f:
            json.dump({"generator_version": GENERATOR_VERSION,
                       "stub": "original/java/stubs/common/util/BipartiteMatcher.java (reconstruction)",
                       "records": mrecs}, f, separators=(",", ":"))
        if bad or mbad:
            raise SystemExit(1)


if __name__ == "__main__":  # pragma: no cover
    if sys.argv[1:] == ["record"]:
        record()
    else:
        print(__doc__)
