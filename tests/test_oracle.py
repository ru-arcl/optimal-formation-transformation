"""Oracle tests: the planners and the fixed schedulers against independent code, on random instances.

Everything is checked with ``tests/independent.py`` (networkx BFS, scipy's
``linear_sum_assignment``, brute force, and an inline collision checker), never with
``optimal_formation.check``:

* Algorithm 1 (CDC'12 Sec. IV / CDC'13 Algorithm 1): every planned path is a shortest path, the
  endpoints are a bijection S -> T, and the total length equals the optimal assignment (scipy;
  brute force on tiny instances) -- for both planning copies and both ``order`` modes;
* Lemma 6 (CDC'12): each ``q_i`` of the output is a shortest path, inside the DAG left by
  ``q_i..q_n``, from a remaining start to a *standalone* goal, at minimum DAG distance among all
  (standalone goal, remaining start) pairs, and passes no other remaining start; strict Schedule 5
  on the output is collision-free;
* the fixed schedulers (``ordered_move``, ``schedule5``, ``algorithm2``, ``distributed``) are
  collision-free, move only along edges, end at the goals and move exactly the optimal total
  distance; ``schedule5`` and ``algorithm2`` finish within ``n + l - 1`` (CDC'12 Theorem 8,
  CDC'13 Theorem 11). For ``ordered_move`` and ``distributed`` that bound is not proven (the
  code's heuristics); it is asserted on these fixed seeds as a regression check.

Instances: grids (with random holes) and random connected networkx graphs (G(n,p), Watts-Strogatz,
Barabasi-Albert, trees, cycles, ladders, grids with holes); starts/goals may overlap (CDC'12 code)
or be disjoint (CDC'13). The default run is a few seconds; ``-m slow`` adds a much larger sweep.
"""
from __future__ import annotations

import random
from collections import Counter, deque
from typing import Dict, List, Sequence, Set, Tuple

import pytest

from independent import (
    brute_force_total,
    ell,
    makespan,
    optimal_total,
    random_connected_graph,
    random_endpoints,
    schedule_problems,
    to_nx,
    unit_moves,
)
from optimal_formation.graph import Graph, random_grid_instance
from optimal_formation.planning import plan
from optimal_formation.schedulers import algorithm2, distributed_schedule, ordered_move, schedule5

Path = List[int]
METHODS = ("ordered_move", "schedule5", "algorithm2", "distributed")


# ---------------------------------------------------------------------------
# Independent property checks
# ---------------------------------------------------------------------------


def check_path_set(G, paths: Sequence[Path], starts: Sequence[int], goals: Sequence[int]) -> None:
    import networkx as nx

    assert sorted(p[0] for p in paths) == sorted(starts)
    assert sorted(p[-1] for p in paths) == sorted(goals)
    for p in paths:
        assert all(G.has_edge(a, b) for a, b in zip(p, p[1:])), p
        assert len(p) - 1 == nx.shortest_path_length(G, p[0], p[-1]), "not a shortest path: %r" % (p,)


def _dag_distance_to_starts(edges: Counter, sources: Set[int], targets: Set[int]) -> int:
    """Length of the shortest directed path (edges with multiplicity > 0) from some vertex of
    ``targets`` to some vertex of ``sources``, walking edges backwards (CDC'12 Sec. V-A: BFS in
    the reversed DAG from the super source joined to the standalone goals)."""
    back: Dict[int, List[int]] = {}
    for (a, b), m in edges.items():
        if m > 0:
            back.setdefault(b, []).append(a)
    dist = {g: 0 for g in sources}
    dq = deque(sources)
    while dq:
        v = dq.popleft()
        if v in targets:
            return dist[v]
        for u in back.get(v, ()):
            if u not in dist:
                dist[u] = dist[v] + 1
                dq.append(u)
    raise AssertionError("no remaining start reachable from a standalone goal")


def check_lemma6_order(G, ordered: Sequence[Path], matched: Sequence[Path], goals: Sequence[int]) -> None:
    """CDC'12 Lemma 6 (and what Schedule 5 needs from it), verified from scratch."""
    assert sum(len(p) - 1 for p in ordered) == sum(len(p) - 1 for p in matched)
    # the edge multiset is preserved: Lemma 6 only re-pairs heads and tails inside the DAG
    assert Counter((a, b) for p in ordered for a, b in zip(p, p[1:])) == \
        Counter((a, b) for p in matched for a, b in zip(p, p[1:]))
    for i, q in enumerate(ordered):
        rest = ordered[i:]
        edges = Counter((a, b) for p in rest for a, b in zip(p, p[1:]))
        count = Counter(v for p in rest for v in p)
        remaining_starts = {p[0] for p in rest}
        standalone = {g for g in goals if count[g] == 1}
        assert q[-1] in standalone, "q_%d does not end at a standalone goal" % i
        assert q[0] in remaining_starts
        assert not (set(q[1:]) & remaining_starts), "q_%d passes another remaining start" % i
        assert all(edges[(a, b)] > 0 for a, b in zip(q, q[1:]))
        assert len(q) - 1 == _dag_distance_to_starts(edges, standalone, remaining_starts), \
            "q_%d is not at minimum DAG distance" % i
    # strict Schedule 5 (robot i departs at t = i) on the ordered paths: no collision
    T = max((i + len(p) - 1 for i, p in enumerate(ordered)), default=0)
    pos = [[p[min(max(t - i, 0), len(p) - 1)] for i, p in enumerate(ordered)] for t in range(T + 1)]
    assert not schedule_problems(G, pos), "Schedule 5 on the Lemma-6 order collides"


def run_method(method: str, g: Graph, starts: Sequence[int], goals: Sequence[int]):
    if method == "distributed":
        ps = plan(g, starts, goals, variant="distributed")
        return ps, distributed_schedule(ps.paths, compat="fixed", order=g.order, graph=g)
    ps = plan(g, starts, goals)
    if method == "ordered_move":
        return ps, ordered_move(ps.ordered_paths, compat="fixed", graph=g)
    if method == "schedule5":
        return ps, schedule5(ps.ordered_paths, graph=g)
    return ps, algorithm2(ps.paths, graph=g)


def check_instance(g: Graph, starts: Sequence[int], goals: Sequence[int], bound_failures: Dict[str, int]) -> None:
    G = to_nx(g.adjacency())
    opt = optimal_total(G, list(starts), list(goals))
    L = ell(G, list(starts), list(goals))
    n = len(starts)
    for method in METHODS:
        ps, sched = run_method(method, g, starts, goals)
        check_path_set(G, ps.paths, starts, goals)
        assert ps.total_length == opt, (method, ps.total_length, opt)
        if method != "distributed":
            check_lemma6_order(G, ps.ordered_paths, [p for p in ps.matched_paths if p is not None], goals)
        assert sched.terminated == "done", method
        probs = schedule_problems(G, sched.positions, starts, goals)
        assert not probs, (method, probs[:3])
        assert unit_moves(sched.positions) == opt, method
        if makespan(sched.positions) > n + L - 1:
            bound_failures[method] += 1


# ---------------------------------------------------------------------------
# Instance families
# ---------------------------------------------------------------------------


def grid_instances(seed: int, count: int, max_side: int) -> List[Tuple[Graph, List[int], List[int]]]:
    rng = random.Random(seed)
    out = []
    for _ in range(count):
        rows, cols = rng.randint(2, max_side), rng.randint(2, max_side)
        order = rng.choice(["java", "sorted"])
        holes = rng.random() < 0.7
        g, _ = random_grid_instance(rows, cols, 0, holes=holes, seed=rng.randrange(10 ** 6), order=order,
                                    hole_fraction=rng.choice([0.1, 0.2, 0.3]))
        vs = g.vertex_ids()
        disjoint = rng.random() < 0.5 and len(vs) >= 2
        n = rng.randint(1, max(1, int(len(vs) * (0.45 if disjoint else 0.7))))
        s, t = random_endpoints(rng, vs, n, disjoint)
        out.append((g, s, t))
    return out


def graph_instances(seed: int, count: int) -> List[Tuple[Graph, List[int], List[int]]]:
    rng = random.Random(seed)
    out = []
    for _ in range(count):
        _, edges = random_connected_graph(rng)
        g = Graph.from_edges(edges, order=rng.choice(["java", "sorted"]))
        vs = g.vertex_ids()
        disjoint = rng.random() < 0.5 and len(vs) >= 2
        n = rng.randint(1, max(1, len(vs) // 2 if disjoint else len(vs)))
        s, t = random_endpoints(rng, vs, n, disjoint)
        out.append((g, s, t))
    return out


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------


def _sweep(instances) -> Dict[str, int]:
    failures = {m: 0 for m in METHODS}
    for g, s, t in instances:
        check_instance(g, s, t, failures)
    return failures


def test_oracle_grids_with_holes() -> None:
    failures = _sweep(grid_instances(1, 300, 14))
    assert failures["schedule5"] == 0 and failures["algorithm2"] == 0, failures  # proven bounds
    assert failures == {m: 0 for m in METHODS}, failures  # empirical for ordered_move/distributed


def test_oracle_random_graphs() -> None:
    failures = _sweep(graph_instances(2, 600))
    assert failures["schedule5"] == 0 and failures["algorithm2"] == 0, failures
    assert failures == {m: 0 for m in METHODS}, failures


def test_brute_force_tiny_instances() -> None:
    """Tiny instances: the planned total equals the brute-force optimum over all n! assignments."""
    checked = 0
    for g, s, t in graph_instances(4, 400) + grid_instances(5, 150, 4):
        if len(s) > 6:
            continue
        G = to_nx(g.adjacency())
        best = brute_force_total(G, s, t)
        for variant in ("central", "distributed"):
            assert plan(g, s, t, variant=variant).total_length == best
        res_paths = plan(g, s, t).ordered_paths
        assert unit_moves(ordered_move(res_paths, graph=g).positions) == best
        checked += 1
    assert checked >= 200


def test_lemma6_on_matched_paths_in_both_orders() -> None:
    """The Lemma-6 property for both tie-break orders and both matcher modes."""
    rng = random.Random(6)
    for g, s, t in graph_instances(7, 80) + grid_instances(8, 40, 9):
        G = to_nx(g.adjacency())
        ps = plan(g, s, t, tiebreak=rng.choice(["hungarian", "lexmin"]))
        check_lemma6_order(G, ps.ordered_paths, [p for p in ps.matched_paths if p is not None], t)


@pytest.mark.slow
def test_oracle_large_sweep() -> None:
    failures = _sweep(grid_instances(11, 600, 21) + graph_instances(12, 4000))
    assert failures["schedule5"] == 0 and failures["algorithm2"] == 0, failures
    assert failures == {m: 0 for m in METHODS}, failures
