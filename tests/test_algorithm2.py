"""Tests for CDC'13 Algorithm 2 (``optimal_formation.schedulers.algorithm2``).

Paper regressions (Fig. 3: 3 steps with one eager switch; Fig. 1 / Table I; CDC'12 Fig. 5:
exactly n + l - 1; CDC'12 Fig. 6), the P7 resolutions, and randomized oracle tests: an
independent collision checker, scipy's assignment optimum for the total distance, and the
Theorem 11 bound n + l - 1 (l over all start/goal pairs, CDC'13 eq. (4)).
"""
from __future__ import annotations

import json
import random
from collections import deque
from pathlib import Path as FsPath
from typing import Dict, Hashable, List, Sequence, Tuple

import pytest

from optimal_formation.graph import Graph, random_grid_instance
from optimal_formation.ordering import distance_values
from optimal_formation.schedulers.algorithm2 import algorithm2
from optimal_formation.schedulers.distributed import distributed_schedule, shortest_path_set

PAPER = FsPath(__file__).resolve().parent / "fixtures" / "paper"


def load(name: str) -> dict:
    return json.loads((PAPER / name).read_text())


# ---------------------------------------------------------------------------
# independent helpers
# ---------------------------------------------------------------------------


def adjacency(edges: Sequence[Tuple[Hashable, Hashable]]) -> Dict[Hashable, set]:
    adj: Dict[Hashable, set] = {}
    for a, b in edges:
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)
    return adj


def bfs_dist(adj: Dict[Hashable, set], s: Hashable) -> Dict[Hashable, int]:
    dist = {s: 0}
    q = deque([s])
    while q:
        v = q.popleft()
        for w in adj.get(v, ()):
            if w not in dist:
                dist[w] = dist[v] + 1
                q.append(w)
    return dist


def violations(adj: Dict[Hashable, set], steps: Sequence[Sequence[Hashable]]) -> List[tuple]:
    bad = []
    for t, pos in enumerate(steps):
        if len(set(pos)) != len(pos):
            bad.append(("meet", t))
        if t:
            prev = steps[t - 1]
            for i, (a, b) in enumerate(zip(prev, pos)):
                if a != b and b not in adj.get(a, ()):
                    bad.append(("jump", t, i))
            moves = {(a, b) for a, b in zip(prev, pos) if a != b}
            if any((b, a) in moves for a, b in moves):
                bad.append(("head_on", t))
    return bad


def check_run(adj, Q, res, starts, goals) -> None:
    assert violations(adj, res.steps) == []
    assert res.steps[0] == [q[0] for q in Q]
    assert sorted(map(repr, res.goals)) == sorted(map(repr, goals))
    assert res.total_moves == sum(len(q) - 1 for q in Q)  # no detours: distance optimal
    ell = 0
    for s in starts:
        d = bfs_dist(adj, s)
        ell = max([ell] + [d[g] for g in goals])
    assert res.makespan <= len(Q) + ell - 1


# ---------------------------------------------------------------------------
# paper
# ---------------------------------------------------------------------------


def test_cdc13_fig3_eager_switch_three_steps() -> None:
    """CDC'13 Fig. 3: Q cannot be scheduled as is; switching when a1 reaches v1 gives the
    schedule of the fixture in 3 steps (= optimum); the original's lazy Schedule 12 needs 4
    (issue Q3, golden paper_cdc13_fig3__distributed__q)."""
    f = load("cdc13_fig3_switch.json")
    Q = [f["Q"]["q1"], f["Q"]["q2"]]
    res = algorithm2(Q)
    assert res.makespan == 3
    assert res.trajectory(0) == f["after_switch_schedule"]["a1"]
    assert res.trajectory(1) == f["after_switch_schedule"]["a2"]
    assert res.switches == [(2, 0, 1, "v1")]
    check_run(adjacency(f["edges"]), Q, res, [q[0] for q in Q], [q[-1] for q in Q])
    ids = {v: k + 1 for k, v in enumerate(f["vertices"])}
    lazy = distributed_schedule([[ids[v] for v in q] for q in Q], compat="original")
    assert lazy.makespan == 4


def fig1() -> Tuple[List[List[Tuple[int, int]]], Dict, dict]:
    g = load("fig1_graph.json")
    Q = [[tuple(c) for c in g["unscheduled_paths_Q"][str(a)]] for a in range(1, 7)]
    adj = adjacency([(tuple(a), tuple(b)) for a, b in g["edges"]])
    table = {int(a): [tuple(c) for c in v] for a, v in load("table1_schedule.json")["schedule"].items()}
    return Q, adj, table


def test_table1_high_index_ties() -> None:
    """With the Fig. 1 paths and ties to the higher index, Algorithm 2 reproduces Table I cell for
    cell (CDC'13 Sec. IV); the only real tie is agents 4 and 6 wanting (2,4) at t=3."""
    Q, adj, table = fig1()
    res = algorithm2(Q, tie_break="high")
    assert [res.trajectory(i) for i in range(6)] == [table[a] for a in range(1, 7)]
    assert res.makespan == 8 and res.total_moves == 44
    check_run(adj, Q, res, [q[0] for q in Q], [q[-1] for q in Q])


def test_table1_low_index_ties() -> None:
    Q, adj, table = fig1()
    res = algorithm2(Q, tie_break="low")
    assert res.makespan == 8 and res.total_moves == 44
    assert [res.trajectory(i) for i in range(6)] != [table[a] for a in range(1, 7)]
    check_run(adj, Q, res, [q[0] for q in Q], [q[-1] for q in Q])


@pytest.mark.parametrize("k", range(6))
def test_cdc12_fig5_tight(k: int) -> None:
    """CDC'12 Fig. 5 (two stars joined by a path): every schedule needs n + l - 1 steps, and
    Algorithm 2 achieves exactly that (Theorem 11 is tight)."""
    inst = load("cdc12_fig5_two_stars.json")["instances"][k]
    edges = [tuple(e) for e in inst["edges"]]
    ids = {v: i + 1 for i, v in enumerate(inst["vertices"])}
    g = Graph.from_edges([(ids[a], ids[b]) for a, b in edges], order="sorted")
    S = [ids[v] for v in inst["starts"]]
    T = [ids[v] for v in inst["goals"]]
    Q = shortest_path_set(g, S, T).paths
    res = algorithm2(Q)
    n, ell = inst["n"], inst["ell"]
    assert res.makespan == n + ell - 1 == inst["expected_min_makespan"]
    check_run(adjacency([(ids[a], ids[b]) for a, b in edges]), Q, res, S, T)


def test_cdc12_fig6_solid_paths() -> None:
    """CDC'12 Fig. 6 / Prop. 9: the distance-optimal (solid) paths take 3 steps."""
    f = load("cdc12_fig6_counterexample.json")
    Q = [[tuple(c) for c in p] for p in f["solid_paths"]]
    adj = adjacency([(tuple(e["e"][0]), tuple(e["e"][1])) for e in f["edges"]])
    res = algorithm2(Q)
    assert res.makespan == f["paper_claims"]["solid_makespan"] == 3
    assert res.total_moves == f["paper_claims"]["solid_total"]
    check_run(adj, Q, res, [q[0] for q in Q], [q[-1] for q in Q])


# ---------------------------------------------------------------------------
# P7 resolutions
# ---------------------------------------------------------------------------


def test_parked_agents_keep_their_vertex() -> None:
    """Ambiguity 1: an agent on its tail is assigned before the candidates, so a candidate whose
    next vertex is that tail waits instead of being admitted (a meet). T junction 4-2, 1-2-3:
    q0 = 4->2 parks on 2 at t=1 while q1 = 1->2->3 still wants 2; the switch at t=2 then hands
    q1's remainder to agent 0 and agent 1 stops at 2."""
    Q = [[4, 2], [1, 2, 3]]
    res = algorithm2(Q)
    assert res.steps[1] == [2, 1]  # agent 1 wanted 2 (equal d_c) and waited
    assert res.switches == [(2, 0, 1, 2)]
    assert res.steps[-1] == [3, 2]
    check_run(adjacency([(1, 2), (2, 3), (2, 4)]), Q, res, [4, 1], [2, 3])


def test_zero_length_path_on_route_switches_at_start() -> None:
    """Ambiguity 2: an agent that starts on its goal (head = tail) on another path's route
    switches at t=1 instead of blocking it forever (the literal line 10 never fires for it)."""
    Q = [[2], [1, 2, 3]]  # path graph 1-2-3; both assignments cost 2
    res = algorithm2(Q)
    assert res.switches == [(1, 0, 1, 2)]
    assert res.steps == [[2, 1], [3, 2]]
    check_run(adjacency([(1, 2), (2, 3)]), Q, res, [2, 1], [2, 3])


def test_switch_partner_is_closest() -> None:
    """Ambiguity 3: with two paths yet to reach the parked agent's vertex, the closer one is
    switched with."""
    # path graph 1-2-3-4-5: q0 = [3] parked, q1 = [2, 3, 4] (closer), q2 = [1, 2, 3, 4, 5]
    Q = [[3], [2, 3, 4], [1, 2, 3, 4, 5]]
    dc = distance_values(Q)
    res = algorithm2(Q, dc=dc)
    assert res.switches[0] == (1, 0, 1, 3)
    check_run(adjacency([(1, 2), (2, 3), (3, 4), (4, 5)]), Q, res, [3, 2, 1], [3, 4, 5])


def test_switch_partner_tie_goes_to_lower_index() -> None:
    """Ambiguity 3, tie: two paths at the same distance from the parked agent's vertex -- the
    lower index is switched with. 3x3 grid, q0 = [5] parked at the centre, q1 = 4 -> 5 -> 6 and
    q2 = 2 -> 5 -> 8 both one step away; q1 switches at t = 1, then q2 with q1 at t = 2."""
    Q = [[5], [4, 5, 6], [2, 5, 8]]
    res = algorithm2(Q)
    assert res.switches[0] == (1, 0, 1, 5)
    assert res.switches == [(1, 0, 1, 5), (2, 1, 2, 5)]
    assert res.positions == [[5, 4, 2], [6, 5, 2], [6, 8, 5]]
    edges = [(1, 2), (2, 3), (4, 5), (5, 6), (7, 8), (8, 9), (1, 4), (4, 7), (2, 5), (5, 8), (3, 6), (6, 9)]
    check_run(adjacency(edges), Q, res, [5, 4, 2], [5, 6, 8])


def test_input_validation() -> None:
    with pytest.raises(ValueError):
        algorithm2([[1, 2], [1, 3]])  # duplicate heads
    with pytest.raises(ValueError):
        algorithm2([[1, 2], [3, 2]])  # duplicate tails
    with pytest.raises(ValueError):
        algorithm2([[1, 2]], tie_break="random")
    with pytest.raises(ValueError):
        algorithm2([[1, 2, 3], [4, 3, 2, 5]])  # opposite directions on edge 2-3: no d_c
    assert algorithm2([]).makespan == 0
    assert algorithm2([[7]]).steps == [[7]]


# ---------------------------------------------------------------------------
# randomized oracle tests
# ---------------------------------------------------------------------------


def _grid_case(rng: random.Random):
    rows, cols = rng.randint(2, 12), rng.randint(2, 12)
    holes = rng.random() < 0.5
    cells = rows * cols - (int(rows * cols * 0.2) if holes else 0)
    variant = rng.choice(["central", "distributed"])
    cap = cells if variant == "central" else max(1, cells // 2)
    n = rng.randint(1, max(1, cap - 1))
    try:
        g, s = random_grid_instance(rows, cols, n, holes=holes, seed=rng.randint(1, 10 ** 6),
                                    variant=variant, compat="fixed", order=rng.choice(["java", "sorted"]))
    except ValueError:
        return None
    return g, s.starts, s.goals


def _sparse_case(rng: random.Random):
    nv = rng.randint(2, 40)
    edges = []
    for v in range(2, nv + 1):
        edges.append((rng.randint(max(1, v - rng.choice([1, 2, 5, v])), v - 1), v))
    for _ in range(rng.choice([0, 1, 3, nv // 3])):
        a, b = rng.sample(range(1, nv + 1), 2)
        if (a, b) not in edges and (b, a) not in edges:
            edges.append((a, b))
    g = Graph.from_edges(edges, order="sorted")
    n = rng.randint(1, nv)
    return g, rng.sample(range(1, nv + 1), n), rng.sample(range(1, nv + 1), n)


@pytest.mark.parametrize("kind", ["grid", "sparse"])
def test_random_collision_free_optimal_within_bound(kind: str) -> None:
    scipy_opt = pytest.importorskip("scipy.optimize")
    rng = random.Random(11 if kind == "grid" else 12)
    ran = switched = 0
    for _ in range(400):
        case = _grid_case(rng) if kind == "grid" else _sparse_case(rng)
        if case is None:
            continue
        g, S, T = case
        Q = shortest_path_set(g, S, T, "fixed", rng.choice(["hungarian", "lexmin"])).paths
        adj = {v: set(g.neighbors(v)) for v in g.vertex_ids()}
        cost = [[bfs_dist(adj, s)[t] for t in T] for s in S]
        r, c = scipy_opt.linear_sum_assignment(cost)
        assert sum(len(q) - 1 for q in Q) == sum(cost[i][j] for i, j in zip(r, c))
        res = algorithm2(Q, tie_break=rng.choice(["low", "high"]))
        check_run(adj, Q, res, S, T)
        ran += 1
        switched += bool(res.switches)
    assert ran > 300 and switched > 30


@pytest.mark.slow
def test_dense_21x21_within_bound() -> None:
    for seed in range(1, 9):
        for n, holes, variant in [(150, True, "central"), (300, False, "central"), (200, False, "distributed")]:
            g, s = random_grid_instance(21, 21, n, holes=holes, seed=seed, variant=variant, compat="fixed")
            Q = shortest_path_set(g, s.starts, s.goals).paths
            res = algorithm2(Q, graph=g)
            adj = {v: set(g.neighbors(v)) for v in g.vertex_ids()}
            check_run(adj, Q, res, s.starts, s.goals)


def test_package_checker_agrees() -> None:
    """Cross-check with optimal_formation.check through the shared Schedule API."""
    g, s = random_grid_instance(8, 8, 20, holes=True, seed=3, variant="central", compat="fixed")
    Q = shortest_path_set(g, s.starts, s.goals).paths
    res = algorithm2(Q, graph=g)
    assert res.collision_free and not res.non_unit_moves()
    assert res.check().ok
