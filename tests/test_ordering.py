"""Tests for the CDC'13 vertex ordering ``d_c`` (``optimal_formation.ordering``; Lemma 7, Theorem 8).

Paper fixtures in ``tests/fixtures/paper`` are our transcriptions of the papers' figures and tables
(see ``tests/fixtures/paper/README.md``).
"""
from __future__ import annotations

import json
import random
from pathlib import Path as FsPath
from typing import List, Tuple

import pytest

from optimal_formation.graph import Graph, random_grid_instance
from optimal_formation.ordering import (
    check_respects_all,
    clusters,
    distance_values,
    lemma7_merge,
    path_distance_values,
    respects,
)
from optimal_formation.schedulers.distributed import shortest_path_set

PAPER = FsPath(__file__).resolve().parent / "fixtures" / "paper"


def fig1_Q() -> List[List[Tuple[int, int]]]:
    q = json.loads((PAPER / "fig1_graph.json").read_text())["unscheduled_paths_Q"]
    return [[tuple(c) for c in q[str(a)]] for a in range(1, 7)]


def test_path_distance_values() -> None:
    assert path_distance_values(["a", "b", "c"]) == {"a": 0, "b": 1, "c": 2}
    assert path_distance_values(["a", "b", "c"], length=lambda u, v: 3) == {"a": 0, "b": 3, "c": 6}
    assert path_distance_values(["a"]) == {"a": 0}
    with pytest.raises(ValueError):
        path_distance_values(["a", "b", "a"])


def test_fig1_clusters_and_dc() -> None:
    """CDC'12/13 Fig. 1: maximal clusters {q1, q2} and {q3, ..., q6} (CDC'13 Sec. IV); d_c exists
    and respects every d_i (Theorem 8)."""
    Q = fig1_Q()
    assert clusters(Q) == [[0, 1], [2, 3, 4, 5]]
    dc = distance_values(Q)
    check_respects_all(dc, Q)
    assert min(dc.values()) == 0
    for cl in clusters(Q):
        assert min(dc[u] for i in cl for u in Q[i]) == 0  # shift per cluster
    assert set(dc) == {u for q in Q for u in q}
    # q2 enters q1 at (0,0): d_c((0,1)) = d_c((0,0)) - 1
    assert dc[(0, 1)] == 0 and dc[(0, 0)] == 1 and dc[(6, 1)] == 8


def test_erratum_p2_negative_values() -> None:
    """Erratum P2: eq. (3) merging q4 into d5 at u* = (1,4) gives d_c((0,3)) = 1 + 0 - 2 = -1,
    contradicting d_c : V(Q_c) -> Z+ (Theorem 8); the shift fixes it."""
    Q = fig1_Q()
    raw = lemma7_merge(Q, [4, 3])  # start with d_5, merge q_4
    assert raw[(1, 4)] == 1 and raw[(0, 3)] == -1
    shifted = distance_values(Q)
    assert min(shifted.values()) == 0
    unshifted = distance_values(Q, shift=None)
    assert respects(unshifted, path_distance_values(Q[3]))
    gl = distance_values(Q, shift="global")
    assert min(gl.values()) == 0


def test_respects_definition() -> None:
    d = {"a": 0, "b": 1}
    assert respects({"a": 5, "b": 6, "c": 0}, d)
    assert not respects({"a": 5, "b": 7}, d)
    assert not respects({"a": 5}, d)
    assert respects({}, {})


def test_inconsistent_path_set_rejected() -> None:
    """Two paths sharing an edge in opposite directions (violates Property 5) have no d_c."""
    with pytest.raises(ValueError, match="no consistent vertex ordering"):
        distance_values([[1, 2, 3], [3, 2, 1]])
    # a non-shortest detour that contradicts another path's distances
    with pytest.raises(ValueError):
        distance_values([[1, 2, 3, 4], [1 + 10, 2, 4]])


def test_weighted_lengths() -> None:
    lengths = {frozenset((1, 2)): 2, frozenset((2, 3)): 5, frozenset((4, 2)): 1}
    L = lambda u, v: lengths[frozenset((u, v))]  # noqa: E731
    dc = distance_values([[1, 2, 3], [4, 2, 3]], length=L)
    assert dc == {1: 0, 2: 2, 3: 7, 4: 1}


def test_none_vertex_connects_paths() -> None:
    """None is a vertex label, including the sole intersection of two optimal paths."""
    from optimal_formation.schedulers.algorithm2 import algorithm2
    from optimal_formation.weighted import WeightedGraph, schedule_unit_capacity

    Q = [[1, None], [2, None, 3]]
    assert clusters(Q) == [[0, 1]]
    assert distance_values(Q) == {1: 0, None: 1, 2: 0, 3: 2}
    # Both schedulers must traverse the shared vertex and switch the parked agent's goal.
    expected = [[1, 2], [None, 2], [3, None]]
    assert algorithm2(Q).positions == expected
    g = WeightedGraph.from_edges([(1, None), (2, None), (None, 3)])
    assert schedule_unit_capacity(g, [1, 2], [None, 3], Q=Q).steps == expected


def test_cdc13_fig3() -> None:
    f = json.loads((PAPER / "cdc13_fig3_switch.json").read_text())
    Q = [f["Q"]["q1"], f["Q"]["q2"]]
    dc = distance_values(Q)
    assert [dc[v] for v in f["Q"]["q2"]] == [0, 1, 2, 3, 4, 5]


def _optimal_Q(rng: random.Random):
    rows, cols = rng.randint(2, 12), rng.randint(2, 12)
    holes = rng.random() < 0.5
    cells = rows * cols - (int(rows * cols * 0.2) if holes else 0)
    n = rng.randint(1, max(1, cells - 1))
    g, s = random_grid_instance(rows, cols, n, holes=holes, seed=rng.randint(1, 10 ** 6), compat="fixed")
    return g, shortest_path_set(g, s.starts, s.goals, "fixed", rng.choice(["hungarian", "lexmin"])).paths


def test_theorem8_random_optimal_path_sets() -> None:
    """Every distance-optimal shortest path set (Algorithm 1 output) admits d_c (Theorem 8),
    and the clusters partition the paths with no vertex shared across clusters."""
    rng = random.Random(8)
    for _ in range(300):
        g, Q = _optimal_Q(rng)
        dc = distance_values(Q)
        check_respects_all(dc, Q)
        assert all(v >= 0 for v in dc.values())
        cl = clusters(Q)
        assert sorted(i for c in cl for i in c) == list(range(len(Q)))
        owner = {}
        for k, c in enumerate(cl):
            for i in c:
                for u in Q[i]:
                    assert owner.setdefault(u, k) == k
        # d_c strictly increases along every path (what Algorithm 2 relies on)
        for q in Q:
            assert all(dc[b] == dc[a] + 1 for a, b in zip(q, q[1:]))


def test_clusters_custom_graph() -> None:
    g = Graph.from_edges([(1, 2), (2, 3), (4, 5)], order="sorted")
    assert g.neighbors(2) == (1, 3)
    assert clusters([[1, 2], [4, 5], [3, 2]]) == [[0, 2], [1]]
    assert clusters([]) == []
    assert distance_values([]) == {}


def test_doctests() -> None:
    import doctest

    import optimal_formation.ordering as mod

    assert doctest.testmod(mod).failed == 0
