"""Tests for CDC'13 Sec. VI (``optimal_formation.weighted``): integer edge lengths/capacities.

* Paper fixture ``cdc13_weighted_bounds.json`` (the Lemma-14 two-star instances): with c = 1 the
  schedule needs exactly ``l + (n-1) d_max`` (8, 10, 15, 12 -- the minimum found by our earlier
  ILP, so the bound is attained); with c = d (subdivision) the same instances take
  ``n + l - 1`` (7, 8, 13, 10), strictly less -- erratum P4: "necessary" holds only in the worst
  case.
* Random instances: both models are valid (independent validator) and within their bounds.
"""
from __future__ import annotations

import json
import random
from pathlib import Path as FsPath

import pytest

from optimal_formation.schedulers.algorithm2 import algorithm2
from optimal_formation.weighted import (
    EdgePoint,
    WeightedGraph,
    WeightedSchedule,
    check_schedule,
    dijkstra,
    schedule_subdivided,
    schedule_unit_capacity,
    schedule_weighted,
    subdivide,
    subdivided_bound,
    unit_capacity_bound,
    weighted_ell,
    weighted_shortest_path_set,
)

PAPER = FsPath(__file__).resolve().parent / "fixtures" / "paper"
INSTANCES = json.loads((PAPER / "cdc13_weighted_bounds.json").read_text())["instances"]


def fixture_graph(inst: dict, capacity_equals_length: bool = False) -> WeightedGraph:
    edges = []
    for a, b in inst["edges"]:
        d = inst["edge_length"][a + "|" + b]
        c = d if capacity_equals_length else inst["edge_capacity"][a + "|" + b]
        edges.append((a, b, d, c))
    return WeightedGraph.from_edges(edges, inst["vertices"])


@pytest.mark.parametrize("k", range(len(INSTANCES)))
def test_lemma14_instances_unit_capacity_attain_bound(k: int) -> None:
    inst = INSTANCES[k]
    g = fixture_graph(inst)
    S, T = inst["starts"], inst["goals"]
    assert g.d_max == inst["dmax"]
    assert weighted_ell(g, S, T) == inst["ell_weighted"]
    bound = unit_capacity_bound(g, S, T)
    assert bound == inst["claimed_bound"]
    sched = schedule_unit_capacity(g, S, T)
    assert check_schedule(g, sched, S, T) == []
    assert sched.makespan == bound  # = the ILP minimum: Cor. 15 is attained (Lemma 14 worst case)
    assert schedule_weighted(g, S, T).makespan == bound  # c = 1 < d: unit-capacity model


@pytest.mark.parametrize("k", range(len(INSTANCES)))
def test_erratum_p4_capacity_equals_length_is_faster(k: int) -> None:
    inst = INSTANCES[k]
    g = fixture_graph(inst, capacity_equals_length=True)
    S, T = inst["starts"], inst["goals"]
    sched = schedule_weighted(g, S, T)
    assert sched.model == "subdivided"
    assert check_schedule(g, sched, S, T) == []
    assert sched.makespan == subdivided_bound(g, S, T) == inst["n"] + inst["ell_weighted"] - 1
    assert sched.makespan < inst["claimed_bound"]  # l + (n-1) d_max is not necessary here


def test_subdivide_structure() -> None:
    g = WeightedGraph.from_edges([("a", "b", 3, 3), ("b", "c", 1, 1), ("a", "c", 2, 1)])
    unit, ids, back = subdivide(g)
    assert len(unit) == 3 + 2 + 0 + 1
    assert len(unit.edges()) == 2 * (3 + 1 + 2)
    assert back[ids["a"]] == "a"
    interior = sorted(p for p in back.values() if isinstance(p, EdgePoint))
    assert ("a", "b", 1) in interior and ("a", "b", 2) in interior and ("a", "c", 1) in interior
    assert not g.capacity_equals_length()


def test_graph_validation() -> None:
    g = WeightedGraph()
    with pytest.raises(ValueError):
        g.add_edge(1, 2, 2, 3)  # c > d
    with pytest.raises(ValueError):
        g.add_edge(1, 2, 0)
    with pytest.raises(ValueError):
        g.add_edge(1, 1, 1)


def test_unit_lengths_reduce_to_algorithm2() -> None:
    """With d = c = 1 everywhere the asynchronous scheduler is Algorithm 2."""
    rng = random.Random(3)
    for _ in range(100):
        g, S, T = _random_instance(rng, max_len=1)
        Q = weighted_shortest_path_set(g, S, T)
        a = schedule_unit_capacity(g, S, T, Q=Q)
        b = algorithm2(Q)
        assert a.steps == b.steps
        assert a.switches == b.switches


def test_weighted_algorithm1_is_optimal() -> None:
    scipy_opt = pytest.importorskip("scipy.optimize")
    nx = pytest.importorskip("networkx")
    rng = random.Random(5)
    for _ in range(60):
        g, S, T = _random_instance(rng, max_len=5)
        G = nx.Graph()
        for u, w, d, _ in g.edges():
            G.add_edge(u, w, weight=d)
        cost = [[nx.shortest_path_length(G, s, t, weight="weight") for t in T] for s in S]
        r, c = scipy_opt.linear_sum_assignment(cost)
        Q = weighted_shortest_path_set(g, S, T)
        assert [q[0] for q in Q] == list(S)
        assert sorted(q[-1] for q in Q) == sorted(T)
        lens = [sum(g.length(a, b) for a, b in zip(q, q[1:])) for q in Q]
        assert sum(lens) == sum(cost[i][j] for i, j in zip(r, c))
        dist, _ = dijkstra(g, S[0])
        assert all(dist[t] == cost[0][j] for j, t in enumerate(T))


def _random_instance(rng: random.Random, max_len: int = 4, nv_max: int = 30, cap: str = "one"):
    nv = rng.randint(2, nv_max)
    pairs = {}
    for v in range(1, nv):
        pairs[(rng.randint(max(0, v - rng.choice([1, 3, v])), v - 1), v)] = 1
    for _ in range(rng.choice([0, 1, 3, nv // 2])):
        a, b = sorted(rng.sample(range(nv), 2))
        pairs[(a, b)] = 1
    edges = []
    for a, b in pairs:
        d = rng.randint(1, max_len)
        c = 1 if cap == "one" else (d if cap == "length" else rng.randint(1, d))
        edges.append((a, b, d, c))
    g = WeightedGraph.from_edges(edges, range(nv))
    n = rng.randint(1, nv)
    if rng.random() < 0.5 and 2 * n <= nv:
        U = rng.sample(range(nv), 2 * n)
        return g, U[:n], U[n:]
    return g, rng.sample(range(nv), n), rng.sample(range(nv), n)


@pytest.mark.parametrize("cap", ["one", "length", "mixed"])
def test_random_valid_and_within_bounds(cap: str) -> None:
    rng = random.Random({"one": 21, "length": 22, "mixed": 23}[cap])
    for _ in range(300):
        g, S, T = _random_instance(rng, max_len=rng.choice([2, 3, 5]), cap=cap)
        tb = rng.choice(["low", "high"])
        sched = schedule_weighted(g, S, T, tie_break=tb)
        assert check_schedule(g, sched, S, T) == []
        if g.capacity_equals_length():  # always for cap="length"; also when every d(e) = 1
            assert sched.model == "subdivided"
            assert sched.makespan <= subdivided_bound(g, S, T)
        else:
            assert sched.model == "unit_capacity"
            assert sched.makespan <= unit_capacity_bound(g, S, T)  # Cor. 15 / Thm. 16
        # the c = 1 schedule is also valid (and within its bound) for any capacities
        s1 = schedule_unit_capacity(g, S, T, tie_break=tb)
        assert check_schedule(g, s1, S, T) == []
        assert s1.makespan <= unit_capacity_bound(g, S, T)


def test_subdivided_agents_may_wait_inside_edges() -> None:
    """c = d allows bumper-to-bumper queues inside an edge; the unit-capacity model does not."""
    g = WeightedGraph.from_edges([("a", "b", 3, 3), ("b", "c", 1, 1), ("b", "d", 1, 1)])
    S, T = ["a", "b"], ["c", "d"]
    s = schedule_subdivided(g, S, T)
    assert check_schedule(g, s, S, T) == []
    s1 = schedule_unit_capacity(g, S, T)
    assert check_schedule(g, s1, S, T) == []
    assert s.makespan <= subdivided_bound(g, S, T) and s1.makespan <= unit_capacity_bound(g, S, T)


def test_validator_catches_violations() -> None:
    g = WeightedGraph.from_edges([("a", "b", 2, 1), ("b", "c", 1, 1), ("a", "c", 1, 1)])
    ok = WeightedSchedule([["a"], [EdgePoint("a", "b", 1)], ["b"]], "unit_capacity")
    assert check_schedule(g, ok, ["a"], ["b"]) == []
    # same point seen from the other endpoint is the same point
    rev = WeightedSchedule([["b"], [EdgePoint("a", "b", 1)], ["a"]], "unit_capacity")
    assert check_schedule(g, rev, ["b"], ["a"]) == []
    wait = WeightedSchedule([["a"], [EdgePoint("a", "b", 1)], [EdgePoint("b", "a", 1)], ["b"]], "unit_capacity")
    assert any("waits inside" in e for e in check_schedule(g, wait, ["a"], ["b"]))
    assert check_schedule(g, WeightedSchedule(wait.steps, "subdivided"), ["a"], ["b"]) == []
    jump = WeightedSchedule([["a"], ["b"]], "unit_capacity")
    assert any("illegal" in e for e in check_schedule(g, jump, ["a"], ["b"]))
    meet = WeightedSchedule([["a", "b"], ["c", "c"]], "unit_capacity")
    assert any("both at" in e for e in check_schedule(g, meet, ["a", "b"], ["c", "c"]))
    head_on = WeightedSchedule([["a", "b"], [EdgePoint("a", "b", 1), EdgePoint("b", "a", 1)]], "subdivided")
    errs = check_schedule(g, head_on, ["a", "b"], ["a", "b"])
    assert any("both at" in e for e in errs) and any("head-on" in e for e in errs)
    g3 = WeightedGraph.from_edges([("a", "b", 3, 1), ("b", "c", 1, 1), ("a", "x", 1, 1)])
    two = WeightedSchedule([["x", "a"], ["a", EdgePoint("a", "b", 1)],
                            [EdgePoint("a", "b", 1), EdgePoint("a", "b", 2)]], "unit_capacity")
    assert any("capacity 1" in e for e in check_schedule(g3, two, ["x", "a"], ["a", "b"]))
    wrong_end = WeightedSchedule([["a"], ["c"]], "unit_capacity")
    assert "does not end on the goal set" in check_schedule(g, wrong_end, ["a"], ["b"])
    wrong_start = WeightedSchedule([["b"], ["c"]], "unit_capacity")
    assert "does not start at the starts" in check_schedule(g, wrong_start, ["a"], ["c"])


@pytest.mark.parametrize("model", ["unit_capacity", "subdivided"])
@pytest.mark.parametrize("steps, starts, goals, diagnostic", [
    ([["a"], [], ["b"]], ["a"], ["b"], "expected 1 agents, got 0"),
    ([["a"], ["a", "b"], ["a"]], ["a"], ["a"], "expected 1 agents, got 2"),
    ([["missing"]], ["missing"], ["missing"], "not a vertex"),
    ([["a"], [EdgePoint("a", "missing", 1)], ["b"]], ["a"], ["b"], "invalid interior point"),
    ([["a"], [EdgePoint("a", "b", 0)], ["a"]], ["a"], ["a"], "invalid interior point"),
    ([["a"], [EdgePoint("a", "b", 3)], ["b"]], ["a"], ["b"], "invalid interior point"),
    ([["a"], [EdgePoint("a", "b", 1.5)], ["b"]], ["a"], ["b"], "invalid interior point"),
    ([], ["a"], ["a"], "no initial state"),
    ([], [], [], "no initial state"),
])
def test_validator_rejects_invalid_states(model, steps, starts, goals, diagnostic) -> None:
    g = WeightedGraph.from_edges([("a", "b", 3, 3)])
    errs = check_schedule(g, WeightedSchedule(steps, model), starts, goals)
    assert any(diagnostic in error for error in errs)


def test_validator_requires_known_model() -> None:
    g = WeightedGraph.from_edges([("a", "b", 3, 3)])
    errs = check_schedule(g, WeightedSchedule([["a"]], "unknown"), ["a"], ["a"])
    assert any("unknown schedule model" in error for error in errs)


def test_validator_compares_goal_vertices_by_equality() -> None:
    class SameRepr:
        def __repr__(self):
            return "vertex"

    a, b = SameRepr(), SameRepr()
    g = WeightedGraph.from_edges([(a, b)])
    sched = WeightedSchedule([[b]], "unit_capacity")
    assert "does not end on the goal set" in check_schedule(g, sched, [b], [a])
    g = WeightedGraph.from_edges([], vertices=[1])
    sched = WeightedSchedule([[1]], "unit_capacity")
    assert check_schedule(g, sched, [True], [True]) == []


@pytest.mark.parametrize("capacity", [1, 3])
def test_empty_weighted_schedules_and_bounds(capacity: int) -> None:
    g = WeightedGraph.from_edges([("a", "b", 3, capacity)])
    for scheduler in (schedule_unit_capacity, schedule_subdivided, schedule_weighted):
        sched = scheduler(g, [], [])
        assert sched.steps == [[]] and sched.makespan == 0
        assert check_schedule(g, sched, [], []) == []
        assert subdivided_bound(g, [], []) == unit_capacity_bound(g, [], []) == 0
