"""``compat="fixed"`` versus ``compat="original"`` on random instances (docs/DESIGN.md sec. 3).

The contract: wherever the original run is valid (terminates normally, no meet, no head-on, no
exception), the fixed mode returns *identical* output; wherever it is not, the fixed mode is
valid (collision-free, complete, distance-optimal) -- except ``legacy_greedy``, whose fixed mode
only promises to stop with ``ValueError`` instead of a Java exception or a livelock.

For each scheduler with an original implementation at least 300 seeded instances are run (grids
with and without holes generated exactly as the original GUI does, plus random connected
networkx graphs); validity is judged with the independent checker of ``tests/independent.py``.
The tests also assert that the instance mix really contains invalid original runs, so the
"else" branch is exercised.
"""
from __future__ import annotations

import random
from typing import Any, Dict, List, Sequence, Tuple

import pytest

from independent import optimal_total, random_connected_graph, random_endpoints, schedule_problems, to_nx, unit_moves
from optimal_formation._java import OriginalCodeError
from optimal_formation.graph import Graph, random_grid_instance
from optimal_formation.planning import plan
from optimal_formation.schedulers import distributed_schedule, legacy_greedy, ordered_move

#: Instances per scheduler (each family below adds up to at least this many).
N_INSTANCES = 300


def _original_valid(sched: Any, G: Any) -> bool:
    return sched.terminated == "done" and not schedule_problems(G, sched.positions)


def _assert_fixed_valid(fixed: Any, G: Any, starts: Sequence[int], goals: Sequence[int], label: str) -> None:
    assert fixed.terminated == "done", label
    probs = schedule_problems(G, fixed.positions, starts, goals)
    assert not probs, (label, probs[:3])
    assert unit_moves(fixed.positions) == optimal_total(G, list(starts), list(goals)), label


def _grid_instances(seed0: int, count: int, variant: str, density: float) -> List[Tuple[Graph, Any]]:
    """GUI-style instances (``createGridSystem2`` / ``createGridSystem``): square grids (the
    original's x/y swap, issue Q7, then draws the same instance in both modes), half of them
    with 20% random holes."""
    rng = random.Random(seed0)
    out = []
    for k in range(count):
        rows = rng.randint(3, 12)
        holes = rng.random() < 0.5
        cells = rows * rows - (int(rows * rows * 0.2) if holes else 0)
        n = rng.randint(1, max(1, int(cells * density)))
        try:
            out.append(random_grid_instance(rows, rows, n, holes=holes, seed=seed0 + k, variant=variant,
                                            compat="original"))
        except OriginalCodeError:  # the original's generator would hang (Q11/Q12); skip
            continue
    return out


def _graph_instances(seed0: int, count: int, disjoint: bool) -> List[Tuple[Graph, List[int], List[int]]]:
    rng = random.Random(seed0)
    out = []
    for _ in range(count):
        _, edges = random_connected_graph(rng)
        g = Graph.from_edges(edges)
        vs = g.vertex_ids()
        cap = len(vs) // 2 if disjoint else len(vs)
        n = rng.randint(1, max(1, cap))
        s, t = random_endpoints(rng, vs, n, disjoint)
        out.append((g, s, t))
    return out


# ---------------------------------------------------------------------------
# ordered_move (CDC'12 orderedMove)
# ---------------------------------------------------------------------------


def _ordered_move_pair(g: Graph, paths: List[List[int]], stats: Dict[str, int], label: str) -> None:
    G = to_nx(g.adjacency())
    orig = ordered_move(paths, compat="original", graph=g, idle_limit=5)
    fixed = ordered_move(paths, compat="fixed", graph=g)
    starts, goals = [p[0] for p in paths], [p[-1] for p in paths]
    if _original_valid(orig, G):
        stats["identical"] += 1
        assert fixed.positions == orig.positions, label
        assert fixed.fcs_moves == orig.fcs_moves and fixed.log == orig.log, label
        assert fixed.events == [], label
    else:
        stats["repaired"] += 1
        stats["meet" if orig.meets() else orig.terminated] += 1
    _assert_fixed_valid(fixed, G, starts, goals, label)


def test_ordered_move_fixed_vs_original() -> None:
    """Lemma-6 ordered paths (as the GUI runs them) and the same path sets in matcher order
    (not Lemma-6 ordered: the original often stalls, CDC'13 Fig. 3 style)."""
    stats = {"identical": 0, "repaired": 0, "meet": 0, "no_progress": 0, "step_cap": 0}
    count = 0
    for g, sets in _grid_instances(41000, 220, "central", 0.6):
        ps = plan(g, sets, compat="original")
        _ordered_move_pair(g, ps.ordered_paths, stats, "grid/lemma6 %r" % (g,))
        matched = [p for p in ps.matched_paths if p is not None]
        _ordered_move_pair(g, matched, stats, "grid/matched %r" % (g,))
        count += 1
    for g, s, t in _graph_instances(42000, 100, disjoint=False):
        ps = plan(g, s, t, compat="original")
        _ordered_move_pair(g, ps.ordered_paths, stats, "graph/lemma6")
        _ordered_move_pair(g, [p for p in ps.matched_paths if p is not None], stats, "graph/matched")
        count += 1
    assert count >= N_INSTANCES
    assert stats["identical"] >= N_INSTANCES and stats["meet"] >= 1 and stats["no_progress"] >= 50, stats


# ---------------------------------------------------------------------------
# distributed (CDC'13 Schedule 12 as coded)
# ---------------------------------------------------------------------------


def _distributed_pair(g: Graph, paths: List[List[int]], stats: Dict[str, int], label: str) -> None:
    G = to_nx(g.adjacency())
    starts, goals = [p[0] for p in paths], [p[-1] for p in paths]
    try:
        orig = distributed_schedule(paths, compat="original", graph=g)
        valid = _original_valid(orig, G)
    except OriginalCodeError:  # only after a double grant has corrupted the state
        orig, valid = None, False
    fixed = distributed_schedule(paths, compat="fixed", graph=g)
    if valid:
        stats["identical"] += 1
        assert fixed.positions == orig.positions, label
        assert fixed.events == orig.events and fixed.log == orig.log, label
        assert fixed.fcs_moves == orig.fcs_moves, label
    else:
        stats["repaired"] += 1
    _assert_fixed_valid(fixed, G, starts, goals, label)


def test_distributed_fixed_vs_original() -> None:
    stats = {"identical": 0, "repaired": 0}
    count = 0
    for g, sets in _grid_instances(43000, 260, "distributed", 0.45):
        ps = plan(g, sets, compat="original", variant="distributed")
        _distributed_pair(g, ps.paths, stats, "grid %r" % (g,))
        count += 1
    for g, s, t in _graph_instances(44000, 100, disjoint=True):
        ps = plan(g, s, t, compat="original", variant="distributed")
        _distributed_pair(g, ps.paths, stats, "graph")
        count += 1
    assert count >= N_INSTANCES
    assert stats["identical"] >= 0.9 * count and stats["repaired"] >= 1, stats


# ---------------------------------------------------------------------------
# legacy_greedy (pre-paper planPaths + move())
# ---------------------------------------------------------------------------


def test_legacy_fixed_vs_original() -> None:
    """Full grids only: the fixed mode refuses graphs with holes (the L-shaped planner walks
    through them). An invalid original run (NullPointerException, livelock, step cap) must
    become a ``ValueError``; the legacy prototype is not distance optimal, so a valid run is
    only checked for collisions, unit moves and completeness."""
    rng = random.Random(45000)
    stats = {"identical": 0, "exception": 0, "no_progress": 0, "step_cap": 0}
    for k in range(N_INSTANCES):
        rows = rng.randint(3, 9)
        n = rng.randint(1, rows * rows // 2)
        g, sets = random_grid_instance(rows, rows, n, seed=45000 + k, compat="original")
        G = to_nx(g.adjacency())
        try:
            orig = legacy_greedy(g, sets, compat="original", max_steps=500, idle_limit=60)
            valid = _original_valid(orig, G)
            why = orig.terminated
        except OriginalCodeError:
            orig, valid, why = None, False, "exception"
        if valid:
            stats["identical"] += 1
            fixed = legacy_greedy(g, sets, compat="fixed", max_steps=500, idle_limit=60)
            assert fixed.positions == orig.positions and fixed.events == orig.events
            assert fixed.terminated == "done" and fixed.log == orig.log
            assert not schedule_problems(G, fixed.positions, sets.starts)
        else:
            stats[why] += 1
            with pytest.raises(ValueError) as ei:
                legacy_greedy(g, sets, compat="fixed", max_steps=500, idle_limit=60)
            assert not isinstance(ei.value, OriginalCodeError)
    assert stats["identical"] >= 0.9 * N_INSTANCES and stats["exception"] >= 1, stats
