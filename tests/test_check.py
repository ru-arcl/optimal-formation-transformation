"""Tests for optimal_formation.check, the independent validators.

check.py must stay independent of the planner (it is the planner's oracle), so its own
assignment solver is compared with brute force and scipy, its BFS with networkx, and its module
imports are inspected.
"""
from __future__ import annotations

import ast
import random
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from optimal_formation import check  # noqa: E402
from optimal_formation.graph import Graph, create_2d_grid_graph  # noqa: E402


def test_check_is_independent_of_the_planner() -> None:
    tree = ast.parse((ROOT / "optimal_formation" / "check.py").read_text(encoding="utf-8"))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            imported.add((node.level, node.module or ""))
        elif isinstance(node, ast.Import):
            imported.update((0, a.name) for a in node.names)
    for level, mod in imported:
        assert level == 0, "check.py must not import package modules (%s)" % mod
        assert not mod.startswith("optimal_formation")


def test_meets_head_ons_non_unit() -> None:
    g = create_2d_grid_graph(2, 3)  # ids 1 2 3 / 4 5 6
    pos = [
        [1, 3, 5],
        [2, 2, 5],   # t=1: robots 0 and 1 meet at 2 (3->2 ok, 1->2 ok)
        [3, 1, 4],   # t=2: 0: 2->3, 1: 2->1, 2: 5->4
        [3, 4, 1],   # t=3: 1: 1->4, 2: 4->1 swap -> head-on
        [6, 4, 1],   # t=4: 0: 3->6 ok
        [6, 4, 3],   # t=5: 2: 1->3 non-unit
    ]
    assert check.find_meets(pos) == [[1, 0, 1, 2]]
    assert check.find_head_ons(pos) == [[3, 1, 2]]
    assert check.find_non_unit_moves(g, pos) == [[5, 2, 1, 3]]
    three = [[7, 7, 7]]
    assert check.find_meets(three) == [[0, 0, 1, 7], [0, 0, 2, 7]]


def test_path_problems() -> None:
    g = create_2d_grid_graph(2, 2)  # 1 2 / 3 4
    assert check.path_problems(g, [[1, 2, 4], [3]], starts=[1, 3], goals=[4, 3]) == []
    probs = check.path_problems(g, [[1, 4], [9], []], starts=[1, 2, 3])
    assert any("not an edge" in p for p in probs)
    assert any("not a vertex" in p for p in probs)
    assert any("empty" in p for p in probs)
    with pytest.raises(ValueError):
        check.validate_paths(g, [[1, 4]])
    # endpoints that are not a bijection onto the starts / goals
    probs = check.path_problems(g, [[1, 2, 4], [3]], starts=[1, 2], goals=[4, 3])
    assert probs == ["path starts are not a bijection onto the starts"]
    probs = check.path_problems(g, [[1, 2, 4], [3]], starts=[1, 3], goals=[4, 4])
    assert probs == ["path ends are not a bijection onto the goals"]
    with pytest.raises(ValueError, match="starts"):
        check.validate_paths(g, [[1, 2], [2, 4]], starts=[1, 3])
    assert check.is_shortest_path_set(g, [[1, 2, 4], [3]])
    assert not check.is_shortest_path_set(g, [[1, 2, 4, 3]])


def test_assignment_against_brute_force_and_scipy() -> None:
    np = pytest.importorskip("numpy")
    sopt = pytest.importorskip("scipy.optimize")
    rnd = random.Random(7)
    for _ in range(600):
        n = rnd.randint(0, 8)
        hi = rnd.choice([1, 3, 20, 1000])
        c = [[rnd.randint(-hi, hi) for _ in range(n)] for _ in range(n)]
        total, a = check.min_cost_assignment(c)
        assert sorted(a) == list(range(n))
        assert total == sum(c[i][a[i]] for i in range(n))
        assert total == check.brute_force_assignment(c)[0]
        if n:
            r, cc = sopt.linear_sum_assignment(np.array(c))
            assert total == int(np.array(c)[r, cc].sum())
    for n in (40, 120):
        c = [[rnd.randint(0, 30) for _ in range(n)] for _ in range(n)]
        r, cc = sopt.linear_sum_assignment(np.array(c))
        assert check.min_cost_assignment(c)[0] == int(np.array(c)[r, cc].sum())


def test_distances_against_networkx() -> None:
    nx = pytest.importorskip("networkx")
    g = create_2d_grid_graph(6, 7)
    for x, y in ((3, 1), (4, 1), (4, 2), (2, 3), (3, 5)):
        g.remove_vertex_rc(y, x)
    G = nx.Graph()
    for v in g.vertex_ids():
        for w in g.neighbors(v):
            G.add_edge(v, w)
    for s in g.vertex_ids()[:10]:
        assert check.bfs_distances(g, s) == dict(nx.single_source_shortest_path_length(G, s))
    S = [g.get_id(0, i) for i in range(6)]
    T = [g.get_id(6, i) for i in range(6)]
    assert check.optimal_total_distance(g, S, T) == 44  # CDC'12 Fig. 1
    assert check.optimal_total_distance(g, S, T, method="assignment") == 44
    assert check.ell(g, S, T) == 11


def test_check_schedule_report() -> None:
    g = create_2d_grid_graph(1, 4)  # 1 2 3 4
    pos = [[1, 2], [2, 3], [3, 4]]
    rep = check.check_schedule(g, pos, starts=[1, 2], goals=[3, 4])
    assert rep.ok and rep.collision_free and rep.distance_optimal
    assert rep.makespan == 2 and rep.total_distance == 4 and rep.optimal_distance == 4
    assert rep.within_bound  # 2 <= n + l - 1 = 2 + 3 - 1
    bad = check.check_schedule(g, [[1, 2], [2, 2]], starts=[1, 2], goals=[2, 3])
    assert not bad.ok and bad.meets and not bad.goals_reached


def test_check_schedule_negative_verdicts() -> None:
    """The verdicts other tests use as their oracle can also say no."""
    g = create_2d_grid_graph(1, 4)  # 1 2 3 4
    # a detour: 3 moves where 1 suffices
    rep = check.check_schedule(g, [[1], [2], [3], [2]], starts=[1], goals=[2])
    assert rep.total_distance == 3 and rep.optimal_distance == 1
    assert rep.distance_optimal is False and not rep.ok
    assert rep.collision_free and rep.goals_reached
    # n = 1, l = 2: the bound n + l - 1 = 2 is met exactly, one wait more misses it
    rep = check.check_schedule(g, [[1], [2], [3]], starts=[1], goals=[3])
    assert (rep.n, rep.ell, rep.makespan) == (1, 2, 2) and rep.within_bound is True
    rep = check.check_schedule(g, [[1], [1], [2], [3]], starts=[1], goals=[3])
    assert rep.makespan == 3 and rep.within_bound is False
    assert rep.distance_optimal is True and rep.ok  # the bound is not part of ok
    # two robots, n + l - 1 = 2 + 3 - 1 = 4 (l is the largest start-goal distance, 1 -> 4)
    wait = [[1, 2], [1, 2], [1, 3], [2, 4], [3, 4]]
    rep = check.check_schedule(g, wait, starts=[1, 2], goals=[3, 4])
    assert (rep.n, rep.ell, rep.makespan, rep.within_bound) == (2, 3, 4, True)
    rep = check.check_schedule(g, [[1, 2]] + wait, starts=[1, 2], goals=[3, 4])
    assert (rep.makespan, rep.within_bound) == (5, False)
    # a teleport 1 -> 3 is not a unit move, so the schedule is not ok (without the optimum, which
    # would also catch it: 1 unit move where 2 are needed)
    rep = check.check_schedule(g, [[1], [3]], starts=[1], goals=[3], optimal=False)
    assert rep.non_unit == [[1, 0, 1, 3]] and rep.distance_optimal is None and not rep.ok
    assert rep.collision_free and rep.starts_ok and rep.goals_reached
    # the first state is not the starts
    rep = check.check_schedule(g, [[2], [3]], starts=[1], goals=[3])
    assert rep.starts_ok is False and not rep.ok
    # trailing waits do not count towards the makespan (the last step with motion)
    rep = check.check_schedule(g, [[1], [2], [3], [3]], starts=[1], goals=[3])
    assert (rep.makespan, rep.total_distance) == (2, 2) and rep.ok
    # the empty instance: Theorem 8 is vacuous, as in Result.bound (0) and Result.summary()
    rep = check.check_schedule(g, [[]], starts=[], goals=[])
    assert (rep.n, rep.makespan, rep.within_bound) == (0, 0, True) and rep.ok


def test_ell_disconnected() -> None:
    g = Graph.from_edges([(1, 2), (3, 4)])
    assert check.ell(g, [1], [2]) == 1
    assert check.ell(g, [1], [2, 3]) is None  # 1 -> 3 is unreachable
    assert check.ell(g, [1, 3], [4]) is None
    rep = check.check_schedule(g, [[1, 3], [2, 4]], starts=[1, 3], goals=[2, 4], optimal=False)
    assert rep.ell is None and rep.within_bound is None and rep.ok


@pytest.mark.parametrize("positions, starts, goals, diagnostic", [
    ([[1], [1, 2], [1]], [1], [1], "expected 1 robots, got 2"),
    ([[1], [], [2]], [1], [2], "expected 1 robots, got 0"),
    ([[99], [99]], [99], [99], "not a vertex"),
    ([[1], [99], [1]], [1], [1], "not a vertex"),
    ([], [1], [1], "no initial state"),
    ([], [], [], "no initial state"),
])
def test_schedule_rejects_invalid_states(positions, starts, goals, diagnostic) -> None:
    """A vanished/extra robot or an off-graph wait cannot pass the planner's oracle."""
    g = Graph.from_edges([(1, 2)])
    rep = check.check_schedule(g, positions, starts, goals)
    assert not rep.ok
    assert any(diagnostic in problem for problem in rep.invalid_states)
    assert rep.distance_optimal is None and rep.within_bound is None
    if not positions:
        assert not rep.starts_ok and not rep.goals_reached
    # Structural validity does not depend on having an instance or enabling its optimum.
    assert not check.check_schedule(g, positions, optimal=False).ok


def test_stationary_and_empty_schedules_have_valid_states() -> None:
    for positions, starts in (([[1], [1]], [1]), ([[]], [])):
        rep = check.check_schedule({1: set()}, positions, starts, starts)
        assert rep.ok and rep.invalid_states == [] and rep.within_bound


def test_endpoint_checks_use_vertex_equality() -> None:
    class SameRepr:
        def __repr__(self):
            return "vertex"

    a, b = SameRepr(), SameRepr()
    graph = {a: {b}, b: {a}}
    rep = check.check_schedule(graph, [[b]], starts=[a], goals=[b], optimal=False)
    assert not rep.starts_ok and not rep.ok
    rep = check.check_schedule(graph, [[b]], starts=[b], goals=[a], optimal=False)
    assert not rep.goals_reached and not rep.ok
    assert check.path_problems(graph, [[b]], starts=[a], goals=[b]) == [
        "path starts are not a bijection onto the starts"]
    assert check.path_problems(graph, [[b]], starts=[b], goals=[a]) == [
        "path ends are not a bijection onto the goals"]
    # Equal hashable labels can have different representations; graph membership also uses ==.
    assert check.check_schedule({1: set()}, [[1]], starts=[True], goals=[True]).ok
    assert check.path_problems({1: set()}, [[1]], starts=[True], goals=[True]) == []


def test_schedule5_conflicts() -> None:
    # robot 0 parks on robot 1's path before robot 1 passes: not a Lemma-6 order
    paths = [[2, 3], [1, 2, 3, 4]]
    assert check.schedule5_conflicts(paths)
    assert check.schedule5_conflicts([[2, 3, 4], [1, 2, 3]]) == []  # robot 1 follows one step behind
    assert check.schedule5_conflicts([]) == []
    # a head-on only (no meet): positions [[1, 3], [2, 3], [3, 2]], robots 0 and 1 swap 2 <-> 3 at t = 2
    assert check.schedule5_conflicts([[1, 2, 3], [3, 2]]) == [[2, 0, 1]]
