"""Tests for optimal_formation.planning (CDC'12 Algorithm 1 + Lemma 6) and the centralized
schedulers (ordered_move, schedule5, legacy) beyond the golden records.

* Oracles independent of the planner: the optimal total distance from
  :mod:`optimal_formation.check` (own BFS + own assignment) and from scipy; collision checks from
  :mod:`optimal_formation.check`.
* Lemma 6: total length preserved, endpoints a bijection, every ``q_i`` a shortest path, strict
  Schedule 5 on the output collision-free with makespan <= n + l - 1.
* ``ordered_move``: ``fixed == original`` whenever the original run has no meet; ``fixed`` always
  collision-free and distance-optimal; ``original`` reproduces the Q1 meets.
* Error paths of ``compat="original"`` (Java exceptions) and ``"fixed"`` (``ValueError``).
"""
from __future__ import annotations

import sys
from pathlib import Path
from typing import List

import pytest

ROOT = Path(__file__).resolve().parent.parent
for _p in (str(ROOT), str(ROOT / "tests")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from optimal_formation import check  # noqa: E402
from optimal_formation._java import (  # noqa: E402
    JavaArrayIndexOutOfBoundsException,
    JavaNullPointerException,
    OriginalCodeError,
)
from optimal_formation.graph import (  # noqa: E402
    Graph,
    StartGoalSets,
    create_2d_grid_graph,
    create_example_generic_2d_grid_graph,
    random_grid_instance,
)
from optimal_formation.planning import (  # noqa: E402
    HEAD_ID,
    all_pairs_shortest_paths,
    build_directed_graph,
    lemma6_update,
    order_injected_paths,
    plan,
    shortest_path_set,
)
from optimal_formation.schedulers.legacy import legacy_greedy  # noqa: E402
from optimal_formation.schedulers.ordered_move import ordered_move  # noqa: E402
from optimal_formation.schedulers.schedule5 import schedule5  # noqa: E402

try:  # optional oracle
    import numpy as np
    from scipy.optimize import linear_sum_assignment
except ImportError:  # pragma: no cover
    linear_sum_assignment = None


def _instances():
    """(rows, cols, n, holes, seed) of random GUI-style instances (central generator)."""
    out = []
    for seed in range(1, 9):
        out.append((8, 8, 20, False, seed))
        out.append((8, 8, 30, True, seed))
        out.append((6, 6, 18, False, 100 + seed))
        out.append((12, 12, 60, seed % 2 == 0, 200 + seed))
    return out


INSTANCES = _instances()


def _scipy_optimum(g: Graph, S: List[int], T: List[int]) -> int:
    d = check.distance_matrix(g, S, T)
    a = np.array(d)
    r, c = linear_sum_assignment(a)
    return int(a[r, c].sum())


# ---------------------------------------------------------------------------
# Algorithm 1 + Lemma 6
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("rows,cols,n,holes,seed", INSTANCES)
def test_plan_properties(rows: int, cols: int, n: int, holes: bool, seed: int) -> None:
    g, sets = random_grid_instance(rows, cols, n, holes=holes, seed=seed, compat="original")
    ps = plan(g, sets, compat="original")
    S, T = ps.sources, ps.targets
    assert sorted(S) == sorted(sets.starts) and sorted(T) == sorted(sets.goals)
    # matched set: shortest paths with optimal total
    opt = check.optimal_total_distance(g, S, T)
    assert sum(len(p) - 1 for p in ps.matched_paths) == opt
    if linear_sum_assignment is not None:
        assert opt == _scipy_optimum(g, S, T)
    assert check.is_shortest_path_set(g, ps.matched_paths)
    # Lemma 6: same total, bijective endpoints, every q_i shortest, valid paths
    q = ps.ordered_paths
    assert q is not None and ps.total_length == opt
    check.validate_paths(g, q, S, T)
    assert check.is_shortest_path_set(g, q)
    # strict Schedule 5 is collision-free on the Lemma-6 order and within n + l - 1
    assert check.schedule5_conflicts(q) == []
    s5 = schedule5(q, graph=g)
    rep = s5.check(starts=S, goals=T)
    assert rep.ok and rep.distance_optimal and rep.within_bound
    # fixed mode plans identically
    ps_f = plan(g, sets, compat="fixed")
    assert ps_f.matched_paths == ps.matched_paths and ps_f.ordered_paths == q
    assert [it.as_dict() for it in ps_f.lemma6_trace] == [it.as_dict() for it in ps.lemma6_trace]


@pytest.mark.parametrize("rows,cols,n,holes,seed", INSTANCES)
def test_ordered_move_fixed_vs_original(rows: int, cols: int, n: int, holes: bool, seed: int) -> None:
    g, sets = random_grid_instance(rows, cols, n, holes=holes, seed=seed, compat="original")
    q = plan(g, sets, compat="original").paths
    orig = ordered_move(q, compat="original", graph=g)
    fixed = ordered_move(q, compat="fixed", graph=g)
    assert orig.terminated == "done" and fixed.terminated == "done"
    assert not orig.head_ons()
    if not orig.meets():
        assert fixed.positions == orig.positions and fixed.fcs_moves == orig.fcs_moves
        assert not fixed.events
    rep = fixed.check(starts=sets.starts, goals=sets.goals)
    assert rep.ok and rep.distance_optimal
    assert fixed.total_distance == orig.total_distance == sum(len(p) - 1 for p in q)


def test_ordered_move_meets_are_found_and_repaired() -> None:
    """Dense 6x6 instances (about 0.4% of them meet under orderedMove):
    the search must find original runs with a meet; fixed repairs every one of them."""
    met = 0
    for seed in range(1, 400):
        g, sets = random_grid_instance(6, 6, 18, seed=seed, compat="original")
        q = plan(g, sets, compat="original").paths
        orig = ordered_move(q, compat="original", graph=g)
        if not orig.meets():
            continue
        met += 1
        fixed = ordered_move(q, compat="fixed", graph=g)
        rep = fixed.check(starts=sets.starts, goals=sets.goals)
        assert rep.ok and rep.distance_optimal
        assert fixed.positions != orig.positions
        if met >= 3:
            break
    assert met >= 1


def test_fixed_ordered_move_any_order_of_an_optimal_set() -> None:
    """The fixed scheduler is deadlock-free for *any* order of a total-length-optimal path set
    (the union of its edges is acyclic), e.g. the matcher output before Lemma 6 in reverse."""
    for seed in range(1, 25):
        g, sets = random_grid_instance(7, 7, 20, seed=seed, compat="original")
        ps = plan(g, sets, compat="original")
        for paths in (ps.matched_paths, list(reversed(ps.matched_paths)), list(reversed(ps.ordered_paths))):
            s = ordered_move(paths, compat="fixed", graph=g)
            rep = s.check()
            assert s.terminated == "done" and rep.ok and rep.distance_optimal


def test_fixed_ordered_move_rejects_cyclic_input() -> None:
    """Two robots that want to swap (not a shortest path set): fixed refuses with ValueError,
    original keeps colliding / stalling as the Java code would."""
    g = create_2d_grid_graph(1, 2)
    with pytest.raises(ValueError) as ei:
        ordered_move([[1, 2], [2, 1]], compat="fixed", graph=g)
    assert ei.value.schedule.terminated == "no_progress"  # type: ignore[attr-defined]
    s = ordered_move([[1, 2], [2, 1]], compat="original", graph=g)
    assert s.head_ons() or s.meets() or s.terminated == "no_progress"


def test_sag_iterates_in_hashset_order_not_t_order() -> None:
    """Issue Q5: ``standAloneGoals`` is a HashSet<Vertex>; with >= 11 identity-hash-1 entries the
    bin is treeified and its order is no longer the T order. Checked on a recorded map leg."""
    from test_golden_central import replay  # noqa: PLC0415

    rec, g, legs, results = replay("map_CAtoCH__s1", "original")
    l6 = results[0].lemma6
    assert l6 is not None
    T = l6.targets
    differs = 0
    for it in l6.lemma6_trace:
        in_t_order = [t for t in T if t in set(it.sag)]
        assert sorted(in_t_order) == sorted(it.sag)
        differs += in_t_order != it.sag
    assert differs > 0


def test_zero_length_paths_and_last_wins() -> None:
    """A start that is also a goal gets ``[s]`` (FCS:3453-3461); several standalone goals that are
    still valid sources: the *last* one in SAG order is taken (TreeMap.put(0, ...), issue Q16)."""
    g = create_2d_grid_graph(1, 5)
    sets = StartGoalSets(g, "central", "original")
    for s in (1, 3, 5):
        sets.add_ids(s, s)  # every robot already at its goal
    ps = plan(g, sets, compat="original")
    assert all(p == [p[0]] for p in ps.matched_paths)
    assert [it.branch for it in ps.lemma6_trace] == ["zero"] * 3
    assert [it.path[0] for it in ps.lemma6_trace] == [it.sag[-1] for it in ps.lemma6_trace]
    s = ordered_move(ps.paths, compat="original", graph=g)
    assert s.positions == [[ps.paths[i][0] for i in range(3)]] and s.log == ["Total number of steps: 0"]


def test_lemma6_head_is_removed_and_counts() -> None:
    g = create_example_generic_2d_grid_graph()
    sets = StartGoalSets(g, "central", "original")
    for i in range(6):
        sets.add(0, i, 6, i)
    ps = plan(g, sets, compat="original")
    dg, count = build_directed_graph(ps.matched_paths)
    assert HEAD_ID not in dg
    assert sum(count.values()) == sum(len(p) for p in ps.matched_paths)
    # reversed edges: goal -> ... -> start
    p = ps.matched_paths[0]
    assert p[-2] in dg.neighbors(p[-1])
    assert ps.to_xy()[0][0] == g.xy(ps.paths[0][0])


def test_order_sorted_mode() -> None:
    for seed in range(1, 6):
        g, sets = random_grid_instance(9, 9, 25, seed=seed, compat="fixed", order="sorted")
        ps = plan(g, sets, compat="fixed")
        assert ps.sources == sorted(ps.sources) and ps.targets == sorted(ps.targets)
        for it in ps.lemma6_trace:
            assert it.sag == sorted(it.sag)
        assert check.schedule5_conflicts(ps.paths) == []
        rep = ordered_move(ps.paths, compat="fixed", graph=g).check(starts=sets.starts, goals=sets.goals)
        assert rep.ok and rep.distance_optimal
    with pytest.raises(ValueError):
        plan(g, sets, compat="original")  # original requires order="java"


def test_distributed_planning_copy() -> None:
    """``variant="distributed"``: S/T in addStartAndEnd call order, no Lemma 6 (DS FCS:80-86)."""
    g, sets = random_grid_instance(10, 10, 15, seed=3, variant="distributed", compat="original")
    ps = plan(g, sets, compat="original", variant="distributed")
    assert ps.sources == sets.starts and ps.targets == sets.goals
    assert ps.ordered_paths is None and ps.lemma6_trace == []
    assert ps.paths == ps.matched_paths


def test_tiebreak_modes_same_total() -> None:
    for seed in range(1, 6):
        g, sets = random_grid_instance(8, 8, 20, seed=seed, compat="original")
        a = plan(g, sets, compat="original", tiebreak="hungarian")
        b = plan(g, sets, compat="original", tiebreak="lexmin")
        assert a.total_length == b.total_length
    with pytest.raises(ValueError):
        plan(g, sets, tiebreak="random")


# ---------------------------------------------------------------------------
# Error paths
# ---------------------------------------------------------------------------


def _disconnected() -> Graph:
    g = create_2d_grid_graph(3, 3)
    for x, y in ((1, 0), (1, 1), (1, 2)):
        g.remove_vertex_rc(y, x)
    return g  # columns 0 and 2 are not connected


def test_unreachable_goal() -> None:
    g = _disconnected()
    S, T = [g.get_id(0, 0), g.get_id(0, 2)], [g.get_id(0, 1), g.get_id(2, 1)]
    with pytest.raises(JavaArrayIndexOutOfBoundsException):  # FCS:3439
        plan(g, S, T, compat="original")
    with pytest.raises(ValueError, match="not reachable"):
        plan(g, S, T, compat="fixed")


def test_more_goals_than_starts() -> None:
    g = create_2d_grid_graph(3, 3)
    with pytest.raises(JavaArrayIndexOutOfBoundsException):  # FCS:3440, pss is |S| x |S|
        all_pairs_shortest_paths(g, [1], [5, 9], compat="original")
    with pytest.raises(ValueError, match="as many goals"):
        plan(g, [1], [5, 9], compat="fixed")


def test_fewer_goals_than_starts() -> None:
    g = create_2d_grid_graph(3, 3)
    # the n x n matcher pairs a start with an empty column: null path -> NPE in buildDirectedGraph
    _, _, matched = shortest_path_set(g, [1, 2], [9], compat="original")
    assert matched.count(None) == 1
    with pytest.raises(JavaNullPointerException):
        plan(g, [1, 2], [9], compat="original")
    with pytest.raises(ValueError):
        plan(g, [1, 2], [9], compat="fixed")


def test_lemma6_on_invalid_input() -> None:
    """A path set that is not a set of DAG-consistent shortest paths: the extraction finds no
    source (AIOOBE at FCS:3319) or fails on an edge (NPE, Graph.java:107)."""
    g = create_2d_grid_graph(2, 2)  # ids 1 2 / 3 4
    paths = [[1, 2], [2, 1]]  # swap: cyclic DAG, every vertex has count 2 -> no standalone goal
    with pytest.raises(OriginalCodeError):
        lemma6_update(g, paths, [1, 2], [2, 1], compat="original")
    with pytest.raises(ValueError):
        lemma6_update(g, paths, [1, 2], [2, 1], compat="fixed")
    with pytest.raises(ValueError, match="not an edge"):
        lemma6_update(g, [[1, 4], [2, 3]], [1, 2], [4, 3], compat="fixed")


def test_fixed_rejects_duplicates_and_non_vertices() -> None:
    g = create_2d_grid_graph(3, 3)
    with pytest.raises(ValueError, match="distinct"):
        plan(g, [1, 1], [5, 9], compat="fixed")
    with pytest.raises(ValueError, match="not a vertex"):
        plan(g, [1, 99], [5, 9], compat="fixed")


def test_injected_q_lemma6() -> None:
    """CDC'13 Fig. 3: Lemma 6 turns Q as drawn into u1->v1->x2->v2 and u2->x1->u1->v1."""
    g = Graph.from_edges([(1, 2), (2, 3), (3, 4), (4, 5), (5, 6)],
                         coords={k: (k - 1, 0) for k in range(1, 7)})
    g.rows, g.cols = 1, 6
    ps = order_injected_paths(g, [[3, 4], [1, 2, 3, 4, 5, 6]], compat="original")
    assert sorted(map(tuple, ps.ordered_paths)) == [(1, 2, 3, 4), (3, 4, 5, 6)]
    s = ordered_move(ps.paths, compat="original", graph=g)
    assert s.makespan == 3 and s.collision_free


# ---------------------------------------------------------------------------
# Schedule 5 and the legacy pipeline
# ---------------------------------------------------------------------------


def test_schedule5_fig1() -> None:
    """Schedule 5 on Fig. 1 (CDC'12): collision-free, optimal distance 44, makespan <= n+l-1 = 16."""
    g = create_example_generic_2d_grid_graph()
    sets = StartGoalSets(g, "central", "original")
    for i in range(6):
        sets.add(0, i, 6, i)
    ps = plan(g, sets, compat="original")
    s = schedule5(ps.paths, graph=g)
    rep = s.check()
    assert rep.ok and s.total_distance == 44
    assert s.makespan == max(i + len(p) - 1 for i, p in enumerate(ps.paths)) <= 6 + 11 - 1
    assert s.xy_positions()[0][0] == g.xy(ps.paths[0][0])


@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_legacy_fixed_equals_original_when_it_terminates(seed: int) -> None:
    g, sets = random_grid_instance(8, 8, 12, seed=seed, compat="original")
    try:
        orig = legacy_greedy(g, sets, compat="original", max_steps=2000, idle_limit=300)
    except OriginalCodeError:
        with pytest.raises(ValueError):
            legacy_greedy(g, sets, compat="fixed", max_steps=2000, idle_limit=300)
        return
    if orig.terminated != "done":
        with pytest.raises(ValueError):
            legacy_greedy(g, sets, compat="fixed", max_steps=2000, idle_limit=300)
        return
    fixed = legacy_greedy(g, sets, compat="fixed", max_steps=2000, idle_limit=300)
    assert fixed.positions == orig.positions and fixed.events == orig.events
    rep = fixed.check(starts=sets.starts, goals=None)
    assert rep.collision_free and not rep.non_unit
    assert sorted(fixed.final_positions) == sorted(sets.goals)  # final formation is correct


def test_legacy_fixed_refuses_holes() -> None:
    g, sets = random_grid_instance(8, 8, 10, holes=True, seed=1, compat="original")
    with pytest.raises(ValueError, match="full rectangular grid"):
        legacy_greedy(g, sets, compat="fixed")


def test_legacy_sorted_order_runs() -> None:
    g, sets = random_grid_instance(8, 8, 10, seed=2, compat="fixed", order="sorted")
    try:
        s = legacy_greedy(g, sets, compat="fixed", max_steps=3000, idle_limit=300)
    except ValueError:
        return  # the prototype may livelock in any order; it must then say so
    assert s.terminated == "done" and s.collision_free
